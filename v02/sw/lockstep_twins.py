"""
BRAAVOS v0.4.1 — Software-Configured Hardware Lockstep "Twins".

Transforms any 1-wire or 2-wire single-thread compiled BRAAVOS VLIW protocol
into a hardware-monitored Lockstep Twin pair on unmodified, frozen v0.4.1
silicon without any RTL modifications:

  1. Spatial + Temporal Duplication (1-Clock Staggered Barrel Execution):
       - Clones the source thread's 32-bit VLIW program (with an appended
         2-instruction hardware trap handler that asserts OE_ALL_HIZ, raises
         thread + HOST_IRQ / Byte-Engine event, and executes FLOW_HALT) and
         all per-thread CSRs onto Thread 0 (primary) and Thread 1 (shadow).
       - Schedules both twins on the symmetric 4-slot TDM wheel [0, 1, 0, 1]
         (exact 1-clock deterministic phase offset: T0 executes on cycle 2k,
         T1 executes on cycle 2k+1).
       - Uses a deterministic wheel-gated atomic launch sequence
         (wheel_en=0 -> G_CTRL start T0+T1 -> arm CLC/TCAM/LA -> wheel_en=1,
         which resets wheel_idx<=0 on the exact enable edge) to guarantee T0
         always leads T1 by +1 clock with ZERO startup skew and ZERO false
         alarms on cycle 0.

  2. Full 60 MHz Pin-CLC Mismatch Comparator (Pin-CLC 0):
       - 1-wire (primary uio[a], shadow uio[b]):
           4-LUT = prev_uio[a] ^ uio_s2[b]  (0x6666)
       - 2-wire (primary uio[a0], uio[a1]; shadow uio[b0], uio[b1]):
           4-LUT = (prev_uio[a0] ^ uio_s2[b0]) | (prev_uio[a1] ^ uio_s2[b1])
                   (0x6FF6)
       - Because T1 lags T0 by exactly 1 clock cycle, prev_uio[a] == uio_s2[b]
         holds on EVERY 60 MHz clock cycle during bug-free operation, including
         across every rising and falling edge.

  3. 1-Clock Wildcard TCAM Reflex Hi-Z Release, Trap, Timestamp & LA Trigger:
       - TCAM Rule 0 matches (clc_out_r[0] == 1 && tcam_state == 0):
           * Asserts ovr_hold_en=1, ovr_hold_oe=0 on primary pin a0
             (immediate latched hardware Hi-Z pin release bypassing TDM slots!)
           * Asserts act_trap_en=1 on primary thread T0 (jumps to trap handler
             -> OE_ALL_HIZ, HOST_IRQ + Byte-Engine wake, FLOW_HALT)
           * Asserts act_cap_ts=1 (captures exact 24-bit first-fault timestamp
             in TCAP_LO/HI with tcap_src = 0xA0)
           * Advances tcam_state 0 -> 1
       - TCAM Rule 1 matches (tcam_state == 1):
           * In 2-wire mode: asserts ovr_hold_en=1, ovr_hold_oe=0 on primary
             pin a1 (releases 2nd wire 1 clock later even on 1-cycle glitches)
           * In 1-wire mode: optionally releases shadow pin b0 to Hi-Z
           * Asserts act_trap_en=1 on shadow thread T1 (jumps to trap handler)
           * Advances tcam_state 1 -> 2 (terminal fault-latched state so the
             first-fault timestamp in TCAP is preserved intact!)
       - Pin-CLC 0 clc_fire[0] and TCAM tcam_trap_en wire directly into the
         60 MHz RLE Logic Analyzer's clc_tcam_event trigger input, capturing
         the live mismatch and Hi-Z release waveform into SRAM #4.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import os
import sys
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

_SW_DIR = os.path.dirname(os.path.abspath(__file__))
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402


# Default pin mappings (primary pins must be in uio[0..5] for prev_uio[5:0])
DEFAULT_1WIRE_PRIMARY_PINS: Tuple[int, ...] = (0,)
DEFAULT_1WIRE_SHADOW_PINS: Tuple[int, ...] = (1,)
DEFAULT_2WIRE_PRIMARY_PINS: Tuple[int, ...] = (0, 2)
DEFAULT_2WIRE_SHADOW_PINS: Tuple[int, ...] = (1, 3)

# TCAM_CTRL bitfields (braavos_v02_pin_fe.v)
TCAM_CTRL_EN = 1 << 0
TCAM_CTRL_SET_STATE = 1 << 3
TCAM_CTRL_CLR_OVR = 1 << 4
TCAM_CTRL_CLR_STAT = 1 << 5

# LA_CTRL bitfields (braavos_v02_la_fuzzer.v)
LA_CTRL_ARM = 1 << 0
LA_CTRL_STOP = 1 << 1
LA_CTRL_MODE_4CH = 1 << 2
LA_CTRL_TRIG_EN = 1 << 3
LA_CTRL_TRIG_CLC = 1 << 4
LA_CTRL_SRC_UO = 1 << 5
LA_CTRL_WRAP = 1 << 6


# Launch strategy identifier encoded in CompiledProtocol.metadata["launch_strategy"]
LAUNCH_STRATEGY_LOCKSTEP_TWINS = "lockstep_twins_phase_locked"


def _require_exact_int(value: Any, name: str, lo: Optional[int] = None, hi: Optional[int] = None) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} must be an exact int (not bool/float), got {value!r} ({type(value).__name__})")
    if lo is not None and value < lo:
        raise ValueError(f"{name}={value} out of range [{lo}, {hi}]")
    if hi is not None and value > hi:
        raise ValueError(f"{name}={value} out of range [{lo}, {hi}]")
    return value


def _circular_thread_gaps(wheel: Sequence[Any], tid: int) -> Tuple[int, ...]:
    """Return all circular issue gaps (in system clocks at div=0) for `tid` on `wheel`."""
    n = len(wheel)
    if n == 0:
        return ()
    idxs = [i for i, slot in enumerate(wheel) if not isinstance(slot, bool) and slot == tid]
    if not idxs:
        return ()
    return tuple(((idxs[(k + 1) % len(idxs)] - idxs[k]) % n) or n for k in range(len(idxs)))


@dataclass
class TwinThreadImage:
    """Cloned thread context compatible with `rp2350_loader.BraavosV02Loader`."""

    tid: int
    role: str
    words32: List[int]
    start_pc: int = 0
    trap_pc: int = 0
    div: int = 0
    shift: int = 0x077
    lanecfg: int = 0
    lanein0: int = 0
    lanein1: int = 0
    labels: Dict[str, int] = field(default_factory=dict)

    @property
    def insn_count(self) -> int:
        return len(self.words32)

    @property
    def words_u16(self) -> List[int]:
        out: List[int] = []
        for w in self.words32:
            out.append(w & 0xFFFF)
            out.append((w >> 16) & 0xFFFF)
        return out


@dataclass
class LockstepTwinBundle:
    """Loadable BRAAVOS v0.4.1 Lockstep Twin protocol bundle.

    Duck-type compatible with `v02/examples/protocols.py:ProtocolBundle` and
    `v02/sw/rp2350_loader.py:BraavosV02Loader.load_protocol`.
    """

    name: str
    description: str
    wheel: List[int]
    threads: Dict[int, TwinThreadImage]
    pinsel: List[Tuple[int, int, int, int]]
    clcs: List[Tuple[int, int, int, int]] = field(default_factory=list)
    tcam_rules: List[Tuple[int, int, int, int]] = field(default_factory=list)
    tcam_ctrl: Optional[int] = None
    crcs: List[Tuple[int, int, int, int]] = field(default_factory=list)
    be_words: List[int] = field(default_factory=list)
    ext_csr_writes: List[Tuple[int, int]] = field(default_factory=list)
    metadata: Dict[str, Any] = field(default_factory=dict)
    timing_reports: List[Any] = field(default_factory=list)

    # Lockstep Twin topology metadata
    primary_tid: int = 0
    shadow_tid: int = 1
    pin_pairs: Tuple[Tuple[int, int], ...] = ((0, 1),)
    lanes: Tuple[int, ...] = (0,)
    clc_idx: int = 0
    rule_base: int = 0
    trap_pc: int = 0
    arm_la: bool = True
    la_mode_4ch: bool = False

    @property
    def primary_pins(self) -> Tuple[int, ...]:
        return tuple(a for a, _ in self.pin_pairs)

    @property
    def shadow_pins(self) -> Tuple[int, ...]:
        return tuple(b for _, b in self.pin_pairs)

    @property
    def wire_count(self) -> int:
        return len(self.pin_pairs)

    @property
    def total_vliw_insns(self) -> int:
        return sum(t.insn_count for t in self.threads.values())

    @property
    def thread_mask(self) -> int:
        mask = 0
        for tid in self.threads:
            mask |= 1 << tid
        return mask

    @property
    def la_ctrl_arm_word(self) -> int:
        return (
            LA_CTRL_ARM
            | (LA_CTRL_MODE_4CH if self.la_mode_4ch else 0)
            | LA_CTRL_TRIG_EN
            | LA_CTRL_TRIG_CLC
        )

    def to_compiled_protocol(
        self,
        *,
        clock_hz: float = 60_000_000.0,
        timing_reports: Optional[Sequence[Any]] = None,
    ) -> Any:
        """Convert this LockstepTwinBundle into a validated `CompiledProtocol` image.

        The resulting image encodes `metadata["launch_strategy"] = "lockstep_twins_phase_locked"`,
        round-trips cleanly through `CompiledProtocol.to_json()` / `from_json()`, and launches
        with exact cycle-0 +1-clock stagger through `BraavosV02Loader.load_protocol(..., start=False)`
        + `commit_staged_protocol()` (as well as `start_twins_phase_locked()`).
        """
        repo_root = os.path.dirname(os.path.dirname(_SW_DIR))
        if repo_root not in sys.path:
            sys.path.insert(0, repo_root)
        from v02.compiler.backend import (  # local import avoids sw -> compiler cycle at module load
            CompiledProtocol,
            CompiledThread,
            _build_expected_csr_writes,
        )

        threads_out: Dict[int, CompiledThread] = {}
        for tid, tb in sorted(self.threads.items()):
            gaps = _circular_thread_gaps(self.wheel, tid)
            if not gaps:
                raise ValueError(f"Twin thread T{tid} has no slots in wheel {self.wheel}")
            if len(set(gaps)) != 1:
                raise ValueError(f"Twin thread T{tid} has nonuniform circular gaps {gaps} in wheel {self.wheel}")
            eff_step_clks = gaps[0] * (tb.div + 1)
            threads_out[tid] = CompiledThread(
                tid=tb.tid,
                role=tb.role,
                words32=list(tb.words32),
                words_u16=list(tb.words_u16),
                labels=dict(tb.labels),
                div=tb.div,
                shift=tb.shift,
                lanecfg=tb.lanecfg,
                lanein0=tb.lanein0,
                lanein1=tb.lanein1,
                start_pc=tb.start_pc,
                trap_pc=tb.trap_pc,
                wheel_period=gaps[0],
                step_clks=eff_step_clks,
                micro_ops_in=len(tb.words32),
            )

        ext_writes: List[Tuple[int, int]] = list(self.ext_csr_writes)
        if self.arm_la and not any(off == D.LA_CTRL for off, _ in ext_writes):
            ext_writes.append((D.LA_CTRL, self.la_ctrl_arm_word))

        csr_writes = _build_expected_csr_writes(
            wheel=self.wheel,
            threads=threads_out,
            pinsel=self.pinsel,
            crcs=self.crcs,
            clcs=self.clcs,
            tcam_rules=self.tcam_rules,
            tcam_ctrl=self.tcam_ctrl,
            ext_csr_writes=ext_writes,
        )

        meta = dict(self.metadata)
        meta["launch_strategy"] = LAUNCH_STRATEGY_LOCKSTEP_TWINS
        meta["lockstep_twins"] = {
            "enabled": True,
            "primary_tid": self.primary_tid,
            "shadow_tid": self.shadow_tid,
            "pin_pairs": [list(p) for p in self.pin_pairs],
            "lanes": list(self.lanes),
            "clc_idx": self.clc_idx,
            "rule_base": self.rule_base,
            "trap_pc": self.trap_pc,
            "arm_la": self.arm_la,
            "la_mode_4ch": self.la_mode_4ch,
        }

        preserved_reports = (
            list(timing_reports) if timing_reports is not None else list(self.timing_reports)
        )

        return CompiledProtocol(
            name=self.name,
            description=self.description,
            clock_hz=float(clock_hz),
            wheel=list(self.wheel),
            threads=threads_out,
            pinsel=list(self.pinsel),
            clcs=list(self.clcs),
            tcam_rules=list(self.tcam_rules),
            tcam_ctrl=self.tcam_ctrl,
            crcs=list(self.crcs),
            be_words=list(self.be_words),
            timing_reports=preserved_reports,
            metadata=meta,
            ext_csr_writes=ext_writes,
            csr_writes=csr_writes,
            clc_summaries=[
                f"CLC{self.clc_idx}: 60 MHz lockstep XOR comparator for pin_pairs={list(self.pin_pairs)}"
            ],
            tcam_summaries=[
                f"TCAM R{self.rule_base}: 1-clk Hi-Z release on primary pin + trap T{self.primary_tid} + TCAP timestamp",
                f"TCAM R{self.rule_base + 1}: follow-on Hi-Z release + trap T{self.shadow_tid} (terminal state 2)",
            ],
            wheel_rationale=(
                f"Symmetric {list(self.wheel)} wheel (T{self.primary_tid} primary, T{self.shadow_tid} shadow) "
                f"enforces exact +1-clock temporal stagger between twins."
            ),
        )


def clc_pin_source(pin: int, *, prev: bool = False) -> int:
    """Return the 4-bit `clc_src_bus` index for `uio_s2[pin]` or `prev_uio[pin]`.

    Hardware mux layout (`src/braavos_v02_pin_fe.v`):
      - 0..5   : uio_s2[0..5]
      - 6..11  : prev_uio[0..5]
      - 12     : uio_s2[6]
      - 13     : uio_s2[7]
      - 14     : clc_out_r[0]
      - 15     : 1'b1 (CLC_CONST1)
    """
    if isinstance(pin, bool) or not isinstance(pin, int):
        raise ValueError(f"pin must be an int, got {pin!r}")
    if prev:
        if not (0 <= pin <= 5):
            raise ValueError(
                f"Primary twin pin must be in uio[0..5] for prev_uio[5:0], got uio[{pin}]"
            )
        return D.CLC_PREV_UIO0 + pin
    if 0 <= pin <= 5:
        return D.CLC_UIO0 + pin
    if pin == 6:
        return D.CLC_UIO6
    if pin == 7:
        return D.CLC_UIO7
    raise ValueError(f"Shadow twin pin must be in uio[0..7], got uio[{pin}]")


def build_fault_trap_handler(*, raise_host_irq: bool = True) -> List[int]:
    """Assemble the 2-instruction hardware fault trap handler appended to both twins.

    Executed immediately upon TCAM `act_trap_en` redirect:
      0: OE_ALL_HIZ + FLOW_IRQ (raises thread IRQ, HOST_IRQ uo[6], wakes Byte Engine)
      1: OE_ALL_HIZ + FLOW_HALT (clears t_running, sets t_halted)
    """
    asm = V02Asm(origin=0)
    asm.irq(host_irq=1 if raise_host_irq else 0, oe="OE_ALL_HIZ")
    asm.halt(oe="OE_ALL_HIZ")
    return asm.assemble()


def build_twin_clc_config(
    pin_pairs: Sequence[Tuple[int, int]],
    *,
    clc_idx: int = 0,
    sustain: int = 1,
) -> Tuple[int, int, int, int]:
    """Build `(clc_idx, lut, in_cfg, cfg)` for 1-wire or 2-wire 60 MHz lockstep comparison.

    Because T0 leads T1 by +1 clock on wheel [0, 1, 0, 1], `prev_uio[primary]`
    matches `uio_s2[shadow]` on every single 60 MHz clock cycle during normal
    operation. Any divergence fires `clc_out_r[clc_idx]` on the very next cycle.
    """
    if clc_idx not in (0, 1):
        raise ValueError(
            f"Lockstep twin CLC must be 0 or 1 to feed tcam_key[15:14], got {clc_idx}"
        )
    if not (1 <= len(pin_pairs) <= 2):
        raise ValueError(f"Lockstep twins support 1 or 2 wire pairs, got {len(pin_pairs)}")
    if not (0 <= sustain <= 127):
        raise ValueError(f"sustain must be in [0, 127], got {sustain}")

    if len(pin_pairs) == 1:
        a0, b0 = pin_pairs[0]
        s0 = clc_pin_source(a0, prev=True)
        s1 = clc_pin_source(b0, prev=False)
        s2 = D.CLC_CONST1
        s3 = D.CLC_CONST1
        lut = D.make_lut4(lambda i0, i1, i2, i3: (i0 ^ i1))
    else:
        (a0, b0), (a1, b1) = pin_pairs[0], pin_pairs[1]
        s0 = clc_pin_source(a0, prev=True)
        s1 = clc_pin_source(b0, prev=False)
        s2 = clc_pin_source(a1, prev=True)
        s3 = clc_pin_source(b1, prev=False)
        lut = D.make_lut4(lambda i0, i1, i2, i3: (i0 ^ i1) | (i2 ^ i3))

    in_cfg = (s3 << 12) | (s2 << 8) | (s1 << 4) | s0
    # clc_cfg: [0] en=1, [7:1] sustain, [8] edge_only=0
    cfg = ((sustain & 0x7F) << 1) | 1
    return (clc_idx, lut, in_cfg, cfg)


def build_twin_tcam_rules(
    pin_pairs: Sequence[Tuple[int, int]],
    *,
    clc_idx: int = 0,
    primary_tid: int = 0,
    shadow_tid: int = 1,
    rule_base: int = 0,
    release_shadow_on_1wire: bool = True,
) -> Tuple[List[Tuple[int, int, int, int]], int]:
    """Build Wildcard TCAM Reflex rules and `TCAM_CTRL` word for 1-clock Hi-Z release.

    Uses the built-in 2-bit `tcam_state` mini-FSM (`tcam_key[13:12]`):
      - Rule `rule_base + 0`: matches `clc_out_r[clc_idx] == 1 && tcam_state == 0`
          * Latches `ovr_hold_en=1, ovr_hold_oe=0` on primary pin `a0` (Hi-Z!)
          * Traps `primary_tid`, captures 24-bit first-fault timestamp (`cap_ts=1`)
          * Transitions `tcam_state` 0 -> 1
      - Rule `rule_base + 1`: matches `tcam_state == 1` (guaranteed 1 clock later!)
          * 2-wire: latches `ovr_hold_en=1, ovr_hold_oe=0` on primary pin `a1`
          * 1-wire: latches Hi-Z on shadow pin `b0` (if `release_shadow_on_1wire`)
          * Traps `shadow_tid`, preserves Rule 0's exact first-fault timestamp (`cap_ts=0`)
          * Transitions `tcam_state` 1 -> 2 (terminal latched state)
    """
    if clc_idx not in (0, 1):
        raise ValueError(f"clc_idx must be 0 or 1, got {clc_idx}")
    if not (1 <= len(pin_pairs) <= 2):
        raise ValueError(f"pin_pairs must have length 1 or 2, got {len(pin_pairs)}")
    if not (0 <= rule_base <= D.NUM_TCAM_RULES - 2):
        raise ValueError(
            f"rule_base must allow 2 consecutive TCAM rules (0..{D.NUM_TCAM_RULES - 2}), got {rule_base}"
        )

    clc_bit = 1 << (14 + clc_idx)
    state_mask = 3 << 12

    a0, b0 = pin_pairs[0]
    rule0_val = clc_bit | (0 << 12)
    rule0_mask = clc_bit | state_mask
    rule0_act = D.pack_tcam_act(
        pin=a0,
        drv_en=1,
        out_val=0,
        oe_val=0,
        hold=1,
        clr_hold=0,
        next_state=1,
        upd_state=1,
        trap_en=1,
        trap_tid=primary_tid,
        cap_ts=1,
        en=1,
    )

    rule1_val = 1 << 12
    rule1_mask = state_mask
    if len(pin_pairs) == 2:
        a1, _b1 = pin_pairs[1]
        rule1_pin = a1
        rule1_drv = 1
    else:
        rule1_pin = b0
        rule1_drv = 1 if release_shadow_on_1wire else 0

    rule1_act = D.pack_tcam_act(
        pin=rule1_pin,
        drv_en=rule1_drv,
        out_val=0,
        oe_val=0,
        hold=1 if rule1_drv else 0,
        clr_hold=0,
        next_state=2,
        upd_state=1,
        trap_en=1,
        trap_tid=shadow_tid,
        cap_ts=0,
        en=1,
    )

    rules = [
        (rule_base, rule0_val, rule0_mask, rule0_act),
        (rule_base + 1, rule1_val, rule1_mask, rule1_act),
    ]
    # Enable TCAM, reset tcam_state=0, clear any stale overrides & sticky status
    tcam_ctrl = TCAM_CTRL_EN | TCAM_CTRL_SET_STATE | TCAM_CTRL_CLR_OVR | TCAM_CTRL_CLR_STAT
    return rules, tcam_ctrl


def _extract_source_thread_and_pins(
    source_bundle: Any,
    source_tid: int,
    primary_pins: Optional[Sequence[int]],
    lanes: Optional[Sequence[int]],
) -> Tuple[Any, Tuple[int, ...], Tuple[int, ...]]:
    """Extract `(src_thread, primary_pins, lanes)` from a bundle or single thread."""
    if hasattr(source_bundle, "threads") and hasattr(source_bundle, "pinsel"):
        if source_tid not in source_bundle.threads:
            raise ValueError(
                f"source_tid={source_tid} not present in bundle.threads={sorted(source_bundle.threads)}"
            )
        src_thr = source_bundle.threads[source_tid]
        inferred_entries = [
            (pin_idx, lane)
            for (pin_idx, en, tid, lane) in source_bundle.pinsel
            if en and tid == source_tid and 0 <= pin_idx <= 7
        ]
        if primary_pins is None:
            if not (1 <= len(inferred_entries) <= 2):
                raise ValueError(
                    f"Could not infer 1 or 2 uio primary pins for T{source_tid} from pinsel={source_bundle.pinsel}; "
                    f"pass primary_pins=... explicitly"
                )
            p_pins = tuple(p for p, _ in inferred_entries)
            p_lanes = tuple(l for _, l in inferred_entries) if lanes is None else tuple(lanes)
        else:
            p_pins = tuple(int(p) for p in primary_pins)
            if lanes is not None:
                p_lanes = tuple(int(l) for l in lanes)
            elif len(inferred_entries) == len(p_pins):
                p_lanes = tuple(l for _, l in inferred_entries)
            else:
                p_lanes = tuple(range(len(p_pins)))
        return src_thr, p_pins, p_lanes

    # Direct single-thread object (ThreadBundle / CompiledThread / TwinThreadImage)
    if not hasattr(source_bundle, "words32"):
        raise ValueError(
            "source_bundle must be a ProtocolBundle/CompiledProtocol or a ThreadBundle with .words32"
        )
    p_pins = (
        tuple(int(p) for p in primary_pins)
        if primary_pins is not None
        else DEFAULT_1WIRE_PRIMARY_PINS
    )
    p_lanes = tuple(int(l) for l in lanes) if lanes is not None else tuple(range(len(p_pins)))
    return source_bundle, p_pins, p_lanes


def _pick_shadow_pins(
    primary_pins: Tuple[int, ...],
    shadow_pins: Optional[Sequence[int]],
) -> Tuple[int, ...]:
    """Resolve and validate shadow pin indices."""
    n = len(primary_pins)
    if shadow_pins is not None:
        s_pins = tuple(int(p) for p in shadow_pins)
    elif primary_pins == DEFAULT_1WIRE_PRIMARY_PINS:
        s_pins = DEFAULT_1WIRE_SHADOW_PINS
    elif primary_pins == DEFAULT_2WIRE_PRIMARY_PINS:
        s_pins = DEFAULT_2WIRE_SHADOW_PINS
    else:
        used = set(primary_pins)
        picked: List[int] = []
        for cand in range(8):
            if cand not in used:
                picked.append(cand)
                used.add(cand)
                if len(picked) == n:
                    break
        s_pins = tuple(picked)

    if len(s_pins) != n:
        raise ValueError(
            f"shadow_pins length ({len(s_pins)}) must match primary_pins length ({n})"
        )
    all_pins = list(primary_pins) + list(s_pins)
    if len(set(all_pins)) != len(all_pins):
        raise ValueError(
            f"primary_pins={primary_pins} and shadow_pins={s_pins} must be disjoint"
        )
    for p in primary_pins:
        clc_pin_source(p, prev=True)
    for p in s_pins:
        clc_pin_source(p, prev=False)
    return s_pins


def build_twin_bundle(
    source_bundle: Any,
    *,
    source_tid: int = 0,
    primary_tid: int = 0,
    shadow_tid: int = 1,
    primary_pins: Optional[Sequence[int]] = None,
    shadow_pins: Optional[Sequence[int]] = None,
    lanes: Optional[Sequence[int]] = None,
    wheel: Optional[Sequence[int]] = None,
    clc_idx: int = 0,
    rule_base: int = 0,
    sustain: int = 1,
    raise_host_irq: bool = True,
    release_shadow_on_1wire: bool = True,
    arm_la: bool = True,
    la_mode_4ch: bool = False,
    allow_untimed_wheel_change: bool = False,
    name: Optional[str] = None,
    description: Optional[str] = None,
) -> LockstepTwinBundle:
    """Transform a 1-wire or 2-wire single-thread protocol into a Lockstep Twin bundle.

    Parameters
    ----------
    source_bundle : ProtocolBundle | CompiledProtocol | ThreadBundle
        Single-thread source protocol to clone into hardware lockstep.
    source_tid : int
        Thread ID to extract from `source_bundle.threads` (default 0).
    primary_tid : int
        Hardware thread ID for the leading primary twin (default 0).
    shadow_tid : int
        Hardware thread ID for the 1-clock-lagging shadow twin (default 1).
    primary_pins : sequence[int], optional
        1 or 2 `uio[0..5]` primary output pins (inferred from `pinsel` if omitted).
    shadow_pins : sequence[int], optional
        1 or 2 disjoint `uio[0..7]` shadow monitor pins (defaults: `(1,)` or `(1, 3)`).
    lanes : sequence[int], optional
        Thread lane index per wire (inferred from `pinsel` if omitted).
    wheel : sequence[int], optional
        Symmetric alternating TDM wheel of even length 2..8; defaults to
        `[primary_tid, shadow_tid, primary_tid, shadow_tid]`.
    clc_idx : int
        Pin-CLC comparator index (0 or 1; default 0).
    rule_base : int
        First Wildcard TCAM rule index (uses `rule_base` and `rule_base + 1`; default 0).
    sustain : int
        Pin-CLC sustain cycles (default 1 = immediate 1-cycle detection).
    raise_host_irq : bool
        If True, trap handler raises `HOST_IRQ` (`uo_out[6]`) in addition to thread IRQ.
    release_shadow_on_1wire : bool
        If True, TCAM Rule 1 also latches Hi-Z on the 1-wire shadow pin.
    arm_la : bool
        If True, `configure_twins_on_loader` arms the RLE LA on `clc_tcam_event`.
    la_mode_4ch : bool
        Use 4-ch / 12-bit RLE LA mode instead of 8-ch / 8-bit RLE mode.
    allow_untimed_wheel_change : bool
        Allow changing a compiled untimed protocol's wheel gap when it has no
        `timing_reports`. Always rejected if `source_bundle` has timed regions.
    """
    _require_exact_int(source_tid, "source_tid", 0, D.NUM_THREADS - 1)
    _require_exact_int(primary_tid, "primary_tid", 0, D.NUM_THREADS - 1)
    _require_exact_int(shadow_tid, "shadow_tid", 0, D.NUM_THREADS - 1)
    if primary_tid == shadow_tid:
        raise ValueError("primary_tid and shadow_tid must be distinct")

    src_thr, p_pins, p_lanes = _extract_source_thread_and_pins(
        source_bundle, source_tid, primary_pins, lanes
    )
    if not (1 <= len(p_pins) <= 2):
        raise ValueError(f"Lockstep twins support 1 or 2 wires, got {len(p_pins)} ({p_pins})")
    if len(p_lanes) != len(p_pins):
        raise ValueError(f"lanes length ({len(p_lanes)}) must match primary_pins ({len(p_pins)})")
    for ln in p_lanes:
        _require_exact_int(ln, "lane", 0, 3)

    s_pins = _pick_shadow_pins(p_pins, shadow_pins)
    pin_pairs = tuple(zip(p_pins, s_pins))

    # M12: Validate twin TDM wheel length (even, 2..WHEEL_MAX), exact int entries in 0..3,
    # and strict [primary_tid, shadow_tid, ...] alternation BEFORE building a bundle.
    if wheel is not None:
        raw_wheel = list(wheel)
    else:
        raw_wheel = [primary_tid, shadow_tid, primary_tid, shadow_tid]

    if len(raw_wheel) < 2 or len(raw_wheel) > D.WHEEL_MAX or (len(raw_wheel) % 2) != 0:
        raise ValueError(
            f"Twin TDM wheel must have even length in 2..{D.WHEEL_MAX}, got length {len(raw_wheel)} ({raw_wheel})"
        )
    twin_wheel: List[int] = []
    for idx, slot in enumerate(raw_wheel):
        twin_wheel.append(_require_exact_int(slot, f"wheel[{idx}]", 0, D.NUM_THREADS - 1))
    for i in range(0, len(twin_wheel), 2):
        if twin_wheel[i] != primary_tid or twin_wheel[i + 1] != shadow_tid:
            raise ValueError(
                f"Twin TDM wheel must alternate [{primary_tid}, {shadow_tid}, ...] for exact 1-clock phase offset, "
                f"got {twin_wheel}"
            )

    # H10: Guard against silently changing a protocol's per-thread TDM issue gap
    # (e.g. [0,1,2] gap=3 -> [0,1,0,1] gap=2 speeds up wire timing by 1.5x!).
    src_wheel = list(getattr(source_bundle, "wheel", []) or [])
    src_timing_reports = list(getattr(source_bundle, "timing_reports", None) or [])
    is_compiled_proto = (
        type(source_bundle).__name__ == "CompiledProtocol"
        or hasattr(source_bundle, "timing_reports")
    )
    preserved_timing_reports: List[Any] = []
    if src_wheel:
        src_gaps = _circular_thread_gaps(src_wheel, source_tid)
        twin_gaps = _circular_thread_gaps(twin_wheel, primary_tid)
        if set(src_gaps) != set(twin_gaps):
            if src_timing_reports:
                raise ValueError(
                    f"Cannot change timed protocol wheel from {src_wheel} (T{source_tid} issue gap={sorted(set(src_gaps))}) "
                    f"to twin wheel {twin_wheel} (T{primary_tid} issue gap={sorted(set(twin_gaps))}): "
                    f"changing wheel issue gap alters wire timing and invalidates {len(src_timing_reports)} timed region(s). "
                    f"Schedule/compile the protocol on the twin wheel first (or retime) before wrapping into lockstep twins."
                )
            if is_compiled_proto and not allow_untimed_wheel_change:
                raise ValueError(
                    f"Compiled protocol wheel {src_wheel} (T{source_tid} issue gap={sorted(set(src_gaps))}) "
                    f"differs from target twin wheel {twin_wheel} (T{primary_tid} issue gap={sorted(set(twin_gaps))}): "
                    f"schedule on the target twin wheel first (or pass allow_untimed_wheel_change=True for untimed images)."
                )
        else:
            preserved_timing_reports = list(src_timing_reports)

    # L6: Strictly validate source 32-bit instruction words (no bools, floats, negatives, or > 0xFFFFFFFF)
    base_words: List[int] = []
    for idx, w in enumerate(src_thr.words32):
        base_words.append(_require_exact_int(w, f"source words32[{idx}]", 0, 0xFFFFFFFF))

    trap_handler = build_fault_trap_handler(raise_host_irq=raise_host_irq)
    if len(base_words) + len(trap_handler) > D.THREAD_CODE:
        raise ValueError(
            f"Source program ({len(base_words)} insns) + trap handler ({len(trap_handler)} insns) "
            f"exceeds per-thread code depth {D.THREAD_CODE}"
        )

    trap_pc = len(base_words)
    twin_words = base_words + trap_handler
    src_labels = dict(getattr(src_thr, "labels", {}) or {})
    src_labels["__lockstep_trap__"] = trap_pc

    src_start_pc = _require_exact_int(getattr(src_thr, "start_pc", 0), "source start_pc", 0, D.THREAD_CODE - 1)
    src_div = _require_exact_int(getattr(src_thr, "div", 0), "source div", 0, 511)
    src_shift = _require_exact_int(getattr(src_thr, "shift", 0x077), "source shift", 0, 0xFFFF)
    src_lanecfg = _require_exact_int(getattr(src_thr, "lanecfg", 0), "source lanecfg", 0, 0xFFFF)
    src_lanein0 = _require_exact_int(getattr(src_thr, "lanein0", 0), "source lanein0", 0, 0xFFFF)
    src_lanein1 = _require_exact_int(getattr(src_thr, "lanein1", 0), "source lanein1", 0, 0xFFFF)

    t_primary = TwinThreadImage(
        tid=primary_tid,
        role=f"{getattr(src_thr, 'role', 'proto')}_primary_t{primary_tid}",
        words32=list(twin_words),
        start_pc=src_start_pc,
        trap_pc=trap_pc,
        div=src_div,
        shift=src_shift,
        lanecfg=src_lanecfg,
        lanein0=src_lanein0,
        lanein1=src_lanein1,
        labels=dict(src_labels),
    )
    t_shadow = TwinThreadImage(
        tid=shadow_tid,
        role=f"{getattr(src_thr, 'role', 'proto')}_shadow_t{shadow_tid}",
        words32=list(twin_words),
        start_pc=src_start_pc,
        trap_pc=trap_pc,
        div=src_div,
        shift=src_shift,
        lanecfg=src_lanecfg,
        lanein0=src_lanein0,
        lanein1=src_lanein1,
        labels=dict(src_labels),
    )

    pinsel: List[Tuple[int, int, int, int]] = []
    for (p_pin, s_pin), ln in zip(pin_pairs, p_lanes):
        pinsel.append((p_pin, 1, primary_tid, ln))
        pinsel.append((s_pin, 1, shadow_tid, ln))

    clc_entry = build_twin_clc_config(pin_pairs, clc_idx=clc_idx, sustain=sustain)
    tcam_rules, tcam_ctrl = build_twin_tcam_rules(
        pin_pairs,
        clc_idx=clc_idx,
        primary_tid=primary_tid,
        shadow_tid=shadow_tid,
        rule_base=rule_base,
        release_shadow_on_1wire=release_shadow_on_1wire,
    )

    # Mirror hardware open-drain mask (PIN_OD_MASK) onto shadow pins if present
    ext_csr_writes: List[Tuple[int, int]] = []
    for csr_off, csr_val in getattr(source_bundle, "ext_csr_writes", ()):
        if csr_off == D.PIN_OD_MASK:
            od = int(csr_val) & 0xFF
            for p_pin, s_pin in pin_pairs:
                if (od >> p_pin) & 1:
                    od |= 1 << s_pin
            ext_csr_writes.append((csr_off, od))
        else:
            ext_csr_writes.append((int(csr_off), int(csr_val)))

    src_name = getattr(source_bundle, "name", "protocol")
    src_desc = getattr(source_bundle, "description", "")
    meta = dict(getattr(source_bundle, "metadata", {}) or {})
    meta.update({
        "launch_strategy": LAUNCH_STRATEGY_LOCKSTEP_TWINS,
        "lockstep_twins": True,
        "wire_count": len(pin_pairs),
        "pin_pairs": [list(pair) for pair in pin_pairs],
        "lanes": list(p_lanes),
        "primary_tid": primary_tid,
        "shadow_tid": shadow_tid,
        "source_wheel": src_wheel,
        "twin_wheel": list(twin_wheel),
        "phase_offset_clks": 1,
        "clc_idx": clc_idx,
        "clc_lut": clc_entry[1],
        "clc_in_cfg": clc_entry[2],
        "clc_cfg": clc_entry[3],
        "tcam_rule_base": rule_base,
        "trap_pc": trap_pc,
        "arm_la": bool(arm_la),
    })

    return LockstepTwinBundle(
        name=name or f"{src_name}_lockstep_twins",
        description=description
        or f"Hardware Lockstep Twins ({len(pin_pairs)}-wire) wrapping {src_name}: {src_desc}".strip(": "),
        wheel=twin_wheel,
        threads={primary_tid: t_primary, shadow_tid: t_shadow},
        pinsel=pinsel,
        clcs=[clc_entry],
        tcam_rules=tcam_rules,
        tcam_ctrl=tcam_ctrl,
        crcs=list(getattr(source_bundle, "crcs", []) or []),
        be_words=list(getattr(source_bundle, "be_words", []) or []),
        ext_csr_writes=ext_csr_writes,
        metadata=meta,
        timing_reports=preserved_timing_reports,
        primary_tid=primary_tid,
        shadow_tid=shadow_tid,
        pin_pairs=pin_pairs,
        lanes=p_lanes,
        clc_idx=clc_idx,
        rule_base=rule_base,
        trap_pc=trap_pc,
        arm_la=bool(arm_la),
        la_mode_4ch=bool(la_mode_4ch),
    )


def start_twins_phase_locked(
    loader: Any,
    twin_bundle: LockstepTwinBundle,
    *,
    arm_la: Optional[bool] = None,
    reset_timer: bool = True,
) -> Dict[str, Any]:
    """Execute the deterministic wheel-gated launch sequence for Lockstep Twins.

    Why this sequence is required on frozen v0.4.1 silicon:
      Writing `TDM_CFG` (`0x80B4`) synchronously resets `wheel_idx <= 3'd0` and
      latches `wheel_en <= tdm_wdata[3]`. If `G_CTRL` starts T0+T1 while the
      wheel is already free-running (`wheel_en == 1`), `wheel_idx` is arbitrary
      at launch time and T1 could fetch before T0 (reversing the +1 clock skew).

    By gating the wheel OFF (`wheel_en=0`), starting T0 & T1 together while
    idle at their matching `T_LANECFG` output levels, arming CLC + TCAM + LA,
    and finally writing `TDM_CFG` with `wheel_en=1`, `wheel_idx` starts at
    exact slot 0 on the very first active cycle:
      - Cycle 0: `wheel_idx=0` -> T0 fetches first
      - Cycle 1: `wheel_idx=1` -> T1 fetches second (+1 clock exact lag)
      - Cycle 0..infinity: `prev_uio[primary] == uio_s2[shadow]` with 0 false trips!
    """
    tdm_cfg_en, _w0, _w1 = D.pack_wheel(twin_bundle.wheel)
    tdm_cfg_dis = tdm_cfg_en & ~(1 << 3)

    # 1. Freeze TDM wheel at wheel_idx = 0 before starting twin threads
    loader.write_reg(D.CSR_BASE + D.TDM_CFG, tdm_cfg_dis)

    # 2. Start primary + shadow threads simultaneously (both idle at start_pc,
    #    both holding identical T_LANECFG init_out/init_oe while wheel_en=0)
    loader.start_threads(
        twin_bundle.thread_mask,
        start_be=bool(twin_bundle.be_words),
        reset_timer=bool(reset_timer),
    )

    # 3. Clear any stale sticky CLC status, enable Pin-CLC comparator(s)
    loader.clear_clc_latched(0xF)
    for idx, lut, in_cfg, cfg in twin_bundle.clcs:
        loader.configure_clc(idx, lut, in_cfg, cfg)

    # 4. Enable TCAM Reflex with clean state=0, cleared overrides & sticky flags
    if twin_bundle.tcam_ctrl is not None:
        loader.write_reg(D.CSR_BASE + D.TCAM_CTRL, twin_bundle.tcam_ctrl)

    # 5. Optionally arm the 60 MHz RLE Logic Analyzer on clc_tcam_event
    do_la = twin_bundle.arm_la if arm_la is None else bool(arm_la)
    if do_la:
        loader.write_reg(D.CSR_BASE + D.LA_CTRL, twin_bundle.la_ctrl_arm_word)

    # 6. Atomically enable TDM wheel -> wheel_idx <= 0, wheel_en <= 1 on same posedge!
    loader.write_reg(D.CSR_BASE + D.TDM_CFG, tdm_cfg_en)

    # A12: Clear any staged commit state via the loader's public API (never mutate private _staged_* fields)
    if hasattr(loader, "clear_staged_state"):
        loader.clear_staged_state()

    return {
        "wheel": list(twin_bundle.wheel),
        "tdm_cfg_enabled": tdm_cfg_en,
        "thread_mask": twin_bundle.thread_mask,
        "la_armed": do_la,
        "phase_offset_clks": 1,
    }


def configure_twins_on_loader(
    loader: Any,
    twin_bundle: LockstepTwinBundle,
    *,
    tx_words: Optional[Sequence[int]] = None,
    arm_la: Optional[bool] = None,
    start: bool = True,
    clean_state: bool = True,
    reset_timer: bool = True,
) -> Dict[str, Any]:
    """Load and configure a `LockstepTwinBundle` on a `BraavosV02Loader` instance.

    Guarantees:
      - Zero power-on pin glitch (`T_LANECFG` written before `PINSEL`)
      - Identical initial TX FIFO contents pushed to BOTH `primary_tid` and `shadow_tid`
      - Deterministic cycle-0 +1 clock phase alignment via wheel-gated launch
      - Pin-CLC 0, TCAM Rules 0..1, and optional RLE LA armed before first fetch
    """
    # Stage code SRAMs, thread CSRs, PINSEL, inert CLCs, and TCAM rules safely
    loader.load_protocol(twin_bundle, start=False, clean_state=clean_state)

    # Push identical TX payload words into BOTH primary and shadow TX FIFOs
    pushed_count = 0
    if tx_words is not None:
        words_list = [int(w) & 0xFFFF for w in tx_words]
        if words_list:
            loader.push_tx(twin_bundle.primary_tid, words_list)
            loader.push_tx(twin_bundle.shadow_tid, words_list)
            pushed_count = len(words_list)

    launch_info: Optional[Dict[str, Any]] = None
    if start:
        launch_info = start_twins_phase_locked(
            loader,
            twin_bundle,
            arm_la=arm_la,
            reset_timer=reset_timer,
        )

    return {
        "bundle_name": twin_bundle.name,
        "wire_count": twin_bundle.wire_count,
        "pin_pairs": [list(pair) for pair in twin_bundle.pin_pairs],
        "tx_words_pushed_per_twin": pushed_count,
        "started": bool(start),
        "launch": launch_info,
    }


def read_twin_fault_report(loader: Any, twin_bundle: LockstepTwinBundle) -> Dict[str, Any]:
    """Read live lockstep fault telemetry from frozen v0.4.1 hardware CSRs."""
    clc_stat = loader.read_clc_status()
    tcam_stat = loader.read_tcam_status()
    tcam_ctrl_raw = loader.read_reg(D.CSR_BASE + D.TCAM_CTRL)
    ovr_mask = (tcam_ctrl_raw >> 8) & 0xFF
    tcap_ts, tcap_src = loader.read_tcap()
    la_stat = loader.read_la_status()
    t0_ctrl = loader.read_thread_ctrl(twin_bundle.primary_tid)
    t1_ctrl = loader.read_thread_ctrl(twin_bundle.shadow_tid)
    host_irq = loader.read_reg(D.CSR_BASE + D.HOST_IRQ) & 1

    clc_bit = 1 << twin_bundle.clc_idx
    rule0_bit = 1 << twin_bundle.rule_base
    primary_ovr_bits = all(((ovr_mask >> p) & 1) == 1 for p in twin_bundle.primary_pins)

    return {
        "fault_detected": bool((clc_stat["latched"] & clc_bit) and (tcam_stat["hit_mask"] & rule0_bit)),
        "clc_out": clc_stat["out"],
        "clc_latched": clc_stat["latched"],
        "tcam_hit_mask": tcam_stat["hit_mask"],
        "tcam_fire_cnt": tcam_stat["fire_cnt"],
        "tcam_state": tcam_stat["state"],
        "ovr_mask": ovr_mask,
        "primary_pins_released_hiz": primary_ovr_bits,
        "tcap_timestamp": tcap_ts,
        "tcap_src": tcap_src,
        "la_armed": bool(la_stat["armed"]),
        "la_running": bool(la_stat["running"]),
        "la_done": bool(la_stat["done"]),
        "la_total_cyc": la_stat["total_cyc"],
        "la_triggered": bool(la_stat["running"] or la_stat["done"] or la_stat["total_cyc"] > 0),
        "primary_running": bool(t0_ctrl & 1),
        "primary_halted": bool((t0_ctrl >> 1) & 1),
        "primary_irq": bool((t0_ctrl >> 6) & 1),
        "primary_trapped": bool((t0_ctrl >> 7) & 1),
        "shadow_running": bool(t1_ctrl & 1),
        "shadow_halted": bool((t1_ctrl >> 1) & 1),
        "shadow_irq": bool((t1_ctrl >> 6) & 1),
        "shadow_trapped": bool((t1_ctrl >> 7) & 1),
        "host_irq": bool(host_irq),
    }


def capture_loader_spi_writes(
    twin_bundle: LockstepTwinBundle,
    *,
    tx_words: Optional[Sequence[int]] = None,
    arm_la: Optional[bool] = None,
    start: bool = True,
    clean_state: bool = False,
    reset_timer: bool = True,
) -> List[Tuple[int, int]]:
    """Run `configure_twins_on_loader` against an in-memory SPI recorder and return `(addr, word16)` writes.

    This guarantees RTL testbenches and hardware bring-up scripts execute the
    exact CSR/SRAM write stream generated by `lockstep_twins.py` + `rp2350_loader.py`.
    """
    import rp2350_loader as L  # local import to keep module lightweight

    recorded: List[Tuple[int, int]] = []

    def _spi_handler(tx_bytes: bytes) -> bytes:
        cmd = tx_bytes[0]
        addr = (tx_bytes[1] << 8) | tx_bytes[2]
        if cmd == L.CMD_WRITE:
            n_words = (len(tx_bytes) - 3) // 2
            for i in range(n_words):
                val = (tx_bytes[3 + 2 * i] << 8) | tx_bytes[4 + 2 * i]
                recorded.append((addr + i, val))
        return bytes(len(tx_bytes))

    spi = L.SoftSPI(handler=_spi_handler)
    csn = L.Pin(L.TT_DBV3_CS_PIN, L.Pin.OUT, value=1)
    loader = L.BraavosV02Loader(spi=spi, csn=csn)
    configure_twins_on_loader(
        loader,
        twin_bundle,
        tx_words=tx_words,
        arm_la=arm_la,
        start=start,
        clean_state=clean_state,
        reset_timer=reset_timer,
    )
    return recorded


__all__ = [
    "DEFAULT_1WIRE_PRIMARY_PINS",
    "DEFAULT_1WIRE_SHADOW_PINS",
    "DEFAULT_2WIRE_PRIMARY_PINS",
    "DEFAULT_2WIRE_SHADOW_PINS",
    "TCAM_CTRL_EN",
    "TCAM_CTRL_SET_STATE",
    "TCAM_CTRL_CLR_OVR",
    "TCAM_CTRL_CLR_STAT",
    "LA_CTRL_ARM",
    "LA_CTRL_STOP",
    "LA_CTRL_MODE_4CH",
    "LA_CTRL_TRIG_EN",
    "LA_CTRL_TRIG_CLC",
    "LA_CTRL_SRC_UO",
    "LA_CTRL_WRAP",
    "LAUNCH_STRATEGY_LOCKSTEP_TWINS",
    "TwinThreadImage",
    "LockstepTwinBundle",
    "clc_pin_source",
    "build_fault_trap_handler",
    "build_twin_clc_config",
    "build_twin_tcam_rules",
    "build_twin_bundle",
    "start_twins_phase_locked",
    "configure_twins_on_loader",
    "read_twin_fault_report",
    "capture_loader_spi_writes",
]
