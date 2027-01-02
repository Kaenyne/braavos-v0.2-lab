"""
BRAAVOS v0.2 VLIW Protocol Compiler — Pass 2 (TDM Wheel Solver) & Pass 3 (DAG VLIW Bundle Packer).

Pass 2 — Automatic TDM Wheel & Per-Thread Divider Solver:
  Evaluates candidate TDM schedule wheels (`[0,1,2,3]`, `[0,1,2]`, `[0,0,0,0]`, `[0,1,0,2]`)
  against all threads' `at_rate`, `pulse`, `delay`, `oversample`, and `step_rate` timing
  constraints, solving for the `(wheel, per-thread div)` that minimizes timing error and
  satisfies all hard real-time budgets (e.g., auto-selecting `[0,1,2]` for 10BASE-T 10 Mbps
  and WS2812B 800 kHz, and `[0,1,2,3]` for UART/SPI/SWD/I2C).

Pass 3 — Dependence-Graph (DAG) VLIW Bundle Packer:
  Builds explicit per-basic-block dependence DAGs across all 7 hardware VLIW resource slots
  (`TX`, `RX`, `OE`, `SS`, `CRC`, `FLOW`, `DLY`), architectural data hazards (RAW/WAW/WAR),
  hardware combinational forwarding paths, and external-bus causal pin I/O order, then
  greedily packs independent micro-ops into minimal conflict-free 32-bit VLIW bundles.
  Also performs automatic `repeat` lowering (zero-overhead hardware `FLOW_RPT` when
  eligible vs `Y`/`X` register countdown loops when nested, branching, or >8 bundles).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from functools import lru_cache
import math
from typing import Any, Dict, FrozenSet, List, Optional, Sequence, Set, Tuple, Union

from .errors import ResourceError, SourceLoc, TimingError
from .frontend import Quantity
from .ir import (
    D,
    IRNode,
    LabelNode,
    MicroOp,
    OpBlockNode,
    ProtocolIR,
    RateMarkerNode,
    RepeatNode,
    ThreadIR,
)


# =============================================================================
# VLIW Bundle Representation
# =============================================================================
@dataclass
class VliwBundle:
    """One scheduled 32-bit VLIW instruction bundle across all 7 slots."""

    tx: str = "TX_NOP"
    rx: str = "RX_NOP"
    oe: str = "OE_KEEP"
    ss: str = "SS_NONE"
    crc: str = "CRC_NONE"
    flow: str = "FLOW_NEXT"
    dly: int = 0
    imm: Union[int, str] = 0
    imm_hi: int = 0
    # Compiler metadata
    ops: List[MicroOp] = field(default_factory=list)
    duration: Optional[Quantity] = None          # Pending duration to expand in Pass 4
    is_pure_delay: bool = False                  # True if bundle came from `delay <dur>`
    no_fold_prev: bool = False                   # True if bundle is a counted delay/pulse step that must not fold into prev
    rate_regions: Tuple[int, ...] = ()           # Active enclosing `at_rate` region IDs
    in_rpt_body: bool = False                    # True if bundle belongs to a hardware FLOW_RPT body
    branch_slot_absorbed: bool = False           # One-shot guard for timed-pulse trailing branch dly-=1 (BUG-W13C-01)
    is_timed_pulse_hold: bool = False            # True if continuation bundle of a timed pulse/shift_out
    loc: Optional[SourceLoc] = None

    def is_slot_free(self, slot: str) -> bool:
        if slot == "TX":
            return self.tx == "TX_NOP"
        if slot == "RX":
            return self.rx == "RX_NOP"
        if slot == "OE":
            return self.oe == "OE_KEEP"
        if slot == "SS":
            return self.ss == "SS_NONE"
        if slot == "CRC":
            return self.crc == "CRC_NONE"
        if slot == "FLOW":
            return self.flow == "FLOW_NEXT"
        return False

    def apply_op(self, op: MicroOp) -> None:
        if op.slot == "TX":
            self.tx = op.op
        elif op.slot == "RX":
            self.rx = op.op
        elif op.slot == "OE":
            self.oe = op.op
        elif op.slot == "SS":
            self.ss = op.op
        elif op.slot == "CRC":
            self.crc = op.op
        elif op.slot == "FLOW":
            self.flow = op.op
            self.imm = op.imm
            self.imm_hi = op.imm_hi
        elif op.slot == "DELAY":
            self.is_pure_delay = True
        if op.duration is not None:
            self.duration = op.duration
        if self.loc is None:
            self.loc = op.loc
        self.ops.append(op)

    def active_slot_count(self) -> int:
        c = 0
        if self.tx != "TX_NOP":
            c += 1
        if self.rx != "RX_NOP":
            c += 1
        if self.oe != "OE_KEEP":
            c += 1
        if self.ss != "SS_NONE":
            c += 1
        if self.crc != "CRC_NONE":
            c += 1
        if self.flow != "FLOW_NEXT":
            c += 1
        if self.dly != 0:
            c += 1
        return c

    def is_branch(self) -> bool:
        return self.flow in (
            "FLOW_JMP",
            "FLOW_JNZ_X",
            "FLOW_JNZ_Y",
            "FLOW_JPIN",
            "FLOW_JFLAG",
            "FLOW_HALT",
        )

    def is_wait(self) -> bool:
        if self.flow in ("FLOW_WAIT", "FLOW_PULL_WAIT", "FLOW_WAIT_60", "FLOW_WAIT_DPLL"):
            return True
        if self.flow == "FLOW_EVT" and isinstance(self.imm, int) and (self.imm & (1 << 9)) != 0:
            return True
        return False


@dataclass
class ScheduledItem:
    """Flat scheduled item: either a Label, RateMarker, or a VliwBundle."""

    kind: str  # "label", "bundle", "rate_start", "rate_end"
    label: Optional[str] = None
    is_trap: bool = False
    bundle: Optional[VliwBundle] = None
    rate_region_id: Optional[int] = None


# =============================================================================
# Dependence Graph (DAG) Construction & List Scheduling (Pass 3 Core)
# =============================================================================
@dataclass(frozen=True)
class DepEdge:
    src: int
    dst: int
    latency: int  # 0 = same-cycle or later, 1 = strictly later cycle
    reason: str


@dataclass
class DepGraph:
    ops: List[MicroOp]
    edges: List[DepEdge]
    pinned_groups: Dict[int, int]  # op_idx -> leader_idx (must occupy same cycle)


_OE_DISABLE_OPS = frozenset({"OE_L0_HIZ", "OE_L1_HIZ", "OE_DIFF_HIZ", "OE_ALL_HIZ", "TX_IDLE_DIFF", "SS_L1_HIZ"})


def _is_stalling_wait_op(op: MicroOp) -> bool:
    if op.op in ("FLOW_WAIT", "FLOW_PULL_WAIT", "FLOW_WAIT_60", "FLOW_WAIT_DPLL"):
        return True
    if op.op == "FLOW_EVT" and isinstance(op.imm, int) and (op.imm & (1 << 9)) != 0:
        return True
    return False


def _pin_lanes_in(res_set: FrozenSet[str], prefix: str) -> Set[int]:
    return {int(r[len(prefix):]) for r in res_set if r.startswith(prefix)}


def _is_comb_forwarded(u: MicroOp, v: MicroOp) -> bool:
    """Return True if BRAAVOS v0.2 EX stage forwards `u` to `v` combinationally in 1 cycle."""
    # OE_OP executes before TX_OP and SS_OP in the same EX cycle (rtl lines 394-489)
    if u.slot == "OE" and v.slot in ("TX", "SS"):
        if not (u.writes & v.writes):  # No WAW conflict on PIN_OE
            return True
    # CRC_TX reads pre-shift ex_tsr_bit in same EX cycle as TX_TSR / TX_DIFF_PEEK / TX_DIFF_SHIFT
    if u.slot == "TX" and v.op == "CRC_TX":
        return True
    # CRC_RX taps rx_samp_bit in same EX cycle as RX_SAMP_*
    if u.slot == "RX" and v.op == "CRC_RX":
        return True
    # JFLAG EOF / NOT_EOF evaluates next_eof from RX_SAMP_DIFF combinationally
    if u.op == "RX_SAMP_DIFF" and v.op == "FLOW_JFLAG" and v.imm_hi in (0, 1):
        return True
    # JFLAG ARB evaluates next_arb from RX_ARB_CHK combinationally
    if u.op == "RX_ARB_CHK" and v.op == "FLOW_JFLAG" and v.imm_hi == 2:
        return True
    # JFLAG TSR_HAS evaluates post-shift/autopull/pull next_txc combinationally
    if u.op in ("TX_TSR", "TX_TSR_INV", "TX_DIFF_SHIFT", "TX_PULL") and v.op == "FLOW_JFLAG" and v.imm_hi == 5:
        return True
    return False


def build_dep_graph(
    ops: List[MicroOp],
    prior_may_be_hiz: Optional[Set[int]] = None,
    prior_staged_out: Optional[Set[int]] = None,
    prior_hiz_with_staged: Optional[Set[int]] = None,
) -> DepGraph:
    """Construct the exact hardware dependence DAG for a straight-line MicroOp block."""
    n = len(ops)
    uid_to_idx = {op.uid: i for i, op in enumerate(ops)}
    init_hiz = set(prior_may_be_hiz) if prior_may_be_hiz else set()
    init_staged = set(prior_staged_out) if prior_staged_out else set()
    init_hiz_staged = set(prior_hiz_with_staged) if prior_hiz_with_staged else set()
    edges: List[DepEdge] = []
    pinned: Dict[int, int] = {}

    for j, vj in enumerate(ops):
        if vj.pin_same_cycle_with is not None and vj.pin_same_cycle_with in uid_to_idx:
            pinned[j] = uid_to_idx[vj.pin_same_cycle_with]

    wait_leaders: Set[int] = {leader for idx, leader in pinned.items() if _is_stalling_wait_op(ops[idx])}

    # Precompute exact per-instruction `hiz_with_staged` lane sets right BEFORE each op index `i`
    # so `enable_oe k; drive k=v` only inserts lat=1 when lane `k` is simultaneously Hi-Z AND holds
    # a previously staged output value (BUG-8E-06 / BUG-W13C-02), NOT on already-driven loops or
    # reset `init=hiz` differential Manchester loops (`eth_10baset_fd.bproto`).
    hiz_staged_before: List[Set[int]] = []
    cur_hiz = set(init_hiz)
    cur_staged = set(init_staged)
    cur_hiz_staged = set(init_hiz_staged)
    for op in ops:
        hiz_staged_before.append(set(cur_hiz_staged))
        out_l = _pin_lanes_in(op.writes, "PIN_OUT:")
        oe_l = _pin_lanes_in(op.writes, "PIN_OE:")
        if out_l:
            cur_staged.update(out_l)
            cur_hiz_staged.update(out_l & cur_hiz)
        if op.op in _OE_DISABLE_OPS or op.op == "TX_IDLE_DIFF":
            dis_l = oe_l if oe_l else ({0, 1} if op.op == "TX_IDLE_DIFF" else set())
            cur_hiz.update(dis_l)
            cur_hiz_staged.update(dis_l & cur_staged)
        elif oe_l:
            cur_hiz.difference_update(oe_l)
            cur_hiz_staged.difference_update(oe_l)

    for i in range(n):
        ui = ops[i]
        for j in range(i + 1, n):
            vj = ops[j]

            # 1. Pinned same-cycle group (e.g. CRC_TX with TX_DIFF_PEEK, CRC_RX / WAIT_DPLL with RX_SAMP_*)
            if pinned.get(j) == i:
                edges.append(DepEdge(i, j, 0, "pinned_same_cycle"))
                continue

            # 2. Pure DELAY or explicit duration anchors maintain strict temporal separation
            if ui.slot == "DELAY" or vj.slot == "DELAY":
                edges.append(DepEdge(i, j, 1, "delay_anchor"))
                continue
            if ui.duration is not None or vj.duration is not None:
                edges.append(DepEdge(i, j, 1, "timed_duration"))
                continue

            # 3. Hardware slot conflict (cannot occupy same VLIW slot)
            if ui.slot == vj.slot:
                edges.append(DepEdge(i, j, 1, f"slot_conflict:{ui.slot}"))
                continue

            # 4. Barrier / Wait / Branch ordering
            # Nothing may hoist across an earlier barrier (WAIT / PULL_WAIT / WAIT_DPLL / EVT / IRQ / HALT)
            if ui.is_barrier or ui.is_branch:
                edges.append(DepEdge(i, j, 1, "after_barrier"))
                continue

            # RTL suppresses ex_commit while any stalling wait stalls, so externally observable
            # pin I/O and architectural state mutations (FIFO, CRC_INIT, RX_CLR, etc.) BEFORE
            # a stalling wait (or its pinned leader) must commit on an earlier cycle!
            if (_is_stalling_wait_op(vj) or j in wait_leaders) and (
                ui.is_pin_out or ui.is_pin_in or bool(ui.writes)
            ):
                edges.append(DepEdge(i, j, 1, "io_before_wait"))
                continue

            # 5. Architectural data hazards (RAW / WAW / WAR)
            raw = ui.writes & vj.reads
            waw = ui.writes & vj.writes
            war = ui.reads & vj.writes
            if raw or waw or war:
                if _is_comb_forwarded(ui, vj):
                    edges.append(DepEdge(i, j, 0, "comb_forward"))
                else:
                    kind = "RAW" if raw else ("WAW" if waw else "WAR")
                    res = sorted(raw or waw or war)[0]
                    edges.append(DepEdge(i, j, 1, f"{kind}:{res}"))
                continue

            # 5b. Same-lane pin output (PIN_OUT:k) <-> output-enable (PIN_OE:k) ordering
            ui_out_lanes = _pin_lanes_in(ui.writes, "PIN_OUT:")
            ui_oe_lanes = _pin_lanes_in(ui.writes, "PIN_OE:")
            vj_out_lanes = _pin_lanes_in(vj.writes, "PIN_OUT:")
            vj_oe_lanes = _pin_lanes_in(vj.writes, "PIN_OE:")

            if ui_out_lanes & vj_oe_lanes:
                # Drive/shift on lane k followed by OE change on lane k:
                # - Disabling OE (tristate/release) must wait 1 cycle so driven level appears on the wire.
                # - Enabling OE cannot hoist before earlier drives, but may pack with the immediate drive.
                lat = 1 if vj.op in _OE_DISABLE_OPS else 0
                reason = "pin_out_before_hiz" if lat == 1 else "pin_out_before_oe_drv"
                edges.append(DepEdge(i, j, lat, reason))
                continue
            if ui_oe_lanes & vj_out_lanes:
                # OE change on lane k followed by drive/shift on lane k:
                # - Disabling OE followed by drive must wait 1 cycle so Hi-Z takes effect first.
                # - Enabling OE followed by drive uses hardware OE->TX comb forwarding (lat=0),
                #   EXCEPT when lane k is simultaneously Hi-Z AND already has a staged PIN_OUT value
                #   (so enabling OE exposes that staged level for 1 cycle before the next drive!).
                shared_lanes = ui_oe_lanes & vj_out_lanes
                exposes_staged = bool(shared_lanes & hiz_staged_before[i])
                if ui.op in _OE_DISABLE_OPS:
                    lat = 1
                    reason = "hiz_before_pin_out"
                elif exposes_staged:
                    lat = 1
                    reason = "oe_drv_exposes_staged_out"
                else:
                    lat = 0
                    reason = "oe_drv_before_pin_out"
                edges.append(DepEdge(i, j, lat, reason))
                continue

            # 6. External-bus causal pin I/O ordering
            if ui.is_pin_out and vj.is_pin_in:
                # Input sample cannot hoist before preceding output edge, CAN pack on that edge
                edges.append(DepEdge(i, j, 0, "io_out_to_in"))
                continue
            if ui.is_pin_in and vj.is_pin_out:
                # Subsequent output edge cannot move into or before earlier sample cycle
                edges.append(DepEdge(i, j, 1, "io_in_to_out"))
                continue
            if ui.is_pin_out and vj.is_pin_out:
                # Subsequent pin output cannot hoist before an earlier pin output, CAN pack on same cycle
                edges.append(DepEdge(i, j, 0, "io_out_to_out"))
                continue

            # 7. Branch / barrier at end of block stays at or after all preceding ops
            if vj.is_branch or vj.is_barrier:
                edges.append(DepEdge(i, j, 0, "end_of_block"))

    return DepGraph(ops=ops, edges=edges, pinned_groups=pinned)


def pack_block_dag(
    ops: List[MicroOp],
    prior_may_be_hiz: Optional[Set[int]] = None,
    prior_staged_out: Optional[Set[int]] = None,
    prior_hiz_with_staged: Optional[Set[int]] = None,
) -> Tuple[List[VliwBundle], DepGraph]:
    """Pack a straight-line list of `MicroOp`s into minimal conflict-free `VliwBundle`s using its DAG."""
    if not ops:
        return [], DepGraph(ops=[], edges=[], pinned_groups={})

    dag = build_dep_graph(
        ops,
        prior_may_be_hiz=prior_may_be_hiz,
        prior_staged_out=prior_staged_out,
        prior_hiz_with_staged=prior_hiz_with_staged,
    )
    n = len(ops)
    preds: List[List[Tuple[int, int]]] = [[] for _ in range(n)]
    for e in dag.edges:
        preds[e.dst].append((e.src, e.latency))

    # Map each leader op index to all companion ops pinned to execute in the same cycle (BUG-8E-02)
    pinned_children: Dict[int, List[int]] = {}
    for child_idx, leader_idx in dag.pinned_groups.items():
        pinned_children.setdefault(leader_idx, []).append(child_idx)

    cycle_of: List[int] = [0] * n
    bundles: List[VliwBundle] = []

    for j in range(n):
        vj = ops[j]
        # If pinned to an earlier op, schedule in that exact cycle
        if j in dag.pinned_groups:
            leader = dag.pinned_groups[j]
            c = cycle_of[leader]
            if not bundles[c].is_slot_free(vj.slot):
                raise ResourceError(
                    f"unresolvable VLIW slot conflict on {vj.slot} for pinned op {vj.op}",
                    vj.loc,
                )
            cycle_of[j] = c
            bundles[c].apply_op(vj)
            continue

        group = [j] + pinned_children.get(j, [])
        group_set = set(group)

        # Earliest feasible cycle respecting all DAG predecessor edges into ANY op in the pinned group
        min_c = 0
        for g_idx in group:
            for p_idx, lat in preds[g_idx]:
                if p_idx in group_set:
                    continue
                if p_idx < j:
                    cand = cycle_of[p_idx] + lat
                    if cand > min_c:
                        min_c = cand

        # If this op is a pure DELAY or timed op, place in its own fresh cycle
        if vj.slot == "DELAY" or vj.duration is not None:
            c = max(min_c, len(bundles))
            while len(bundles) <= c:
                bundles.append(VliwBundle())
            cycle_of[j] = c
            bundles[c].apply_op(vj)
            continue

        group_has_branch_or_barrier = any(ops[g].is_branch or ops[g].is_barrier for g in group)

        # Greedily find earliest cycle >= min_c where EVERY slot in the pinned group is free
        c = min_c
        while True:
            while len(bundles) <= c:
                bundles.append(VliwBundle())
            b = bundles[c]
            if (
                not b.is_pure_delay
                and b.duration is None
                and all(b.is_slot_free(ops[g].slot) for g in group)
            ):
                # Do not pack a non-branch op into a bundle that already has a branch/wait
                if not b.is_branch() and not b.is_wait():
                    break
                if group_has_branch_or_barrier:
                    break
            c += 1

        cycle_of[j] = c
        bundles[c].apply_op(vj)

    return bundles, dag


# =============================================================================
# Pass 2: Automatic TDM Wheel & Per-Thread Divider Solver
# =============================================================================
@dataclass
class WheelSolution:
    """Solved TDM wheel, per-thread dividers, and thread slot periods."""

    wheel: List[int]
    thread_wheel_period: Dict[int, int]     # tid -> average 60 MHz clocks between consecutive slots (div=0)
    thread_div: Dict[int, int]              # tid -> T_DIV register value
    thread_step_clks: Dict[int, int]        # tid -> nominal 60 MHz clocks per dly=0 instruction
    score_error_ns: float
    rationale: str
    thread_d_min: Dict[int, int] = field(default_factory=dict)
    thread_d_max: Dict[int, int] = field(default_factory=dict)
    thread_wheel_gaps: Dict[int, List[int]] = field(default_factory=dict)


_MAX_FINITE_CYCLES: float = 1e12


def _checked_finite_cycles(
    value: float,
    context: str,
    loc: Optional[SourceLoc] = None,
    source: Optional[str] = None,
) -> float:
    """Validate that a derived cycle/slot count is finite and within sane bounds before rounding (L1)."""
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise TimingError(f"{context}: expected numeric value, got {value!r}", loc, source)
    fval = float(value)
    if not math.isfinite(fval) or abs(fval) > _MAX_FINITE_CYCLES:
        raise TimingError(
            f"{context}: derived count {fval!r} is non-finite or exceeds bound {_MAX_FINITE_CYCLES:g}",
            loc,
            source,
        )
    return fval


def validate_wheel(
    wheel: Any,
    active_tids: Optional[Sequence[int]] = None,
    *,
    field_name: str = "wheel",
) -> List[int]:
    """Enforce identical hardware TDM wheel legality across scheduler, backend, and RTC (H9).

    Rules:
      - Must be a sequence (list/tuple), non-empty, length in [1, 8].
      - Every slot must be an exact `int` in [0, 3] (bool and float strictly rejected).
      - Every active thread ID in `active_tids` (if provided) must appear at least once.
    """
    if isinstance(wheel, (str, bytes)) or not isinstance(wheel, (list, tuple)):
        raise ValueError(f"{field_name}: expected list/tuple of thread IDs, got {type(wheel).__name__}")
    if not (1 <= len(wheel) <= D.WHEEL_MAX):
        raise ValueError(f"{field_name}: length {len(wheel)} out of hardware range [1, {D.WHEEL_MAX}]")
    out: List[int] = []
    for idx, s in enumerate(wheel):
        if isinstance(s, bool) or not isinstance(s, int):
            raise ValueError(
                f"{field_name}[{idx}]: expected integer thread ID in [0, {D.NUM_THREADS - 1}], "
                f"got {type(s).__name__} ({s!r})"
            )
        if not (0 <= s < D.NUM_THREADS):
            raise ValueError(
                f"{field_name}[{idx}]: thread ID {s} out of hardware range [0, {D.NUM_THREADS - 1}]"
            )
        out.append(s)
    if active_tids is not None:
        for tid in active_tids:
            if isinstance(tid, bool) or not isinstance(tid, int) or not (0 <= tid < D.NUM_THREADS):
                raise ValueError(f"{field_name}: invalid active thread ID {tid!r}")
            if tid not in out:
                raise ValueError(
                    f"{field_name}: active thread T{tid} has no slot in TDM wheel {out}"
                )
    return out


def wheel_gap_stats(wheel: Sequence[int], tid: int) -> Tuple[int, int, List[int]]:
    """Return circular wheel-gap statistics `(d_min, d_max, gaps)` for thread `tid`.

    Given a repeating TDM wheel of length `L` where thread `tid` occurs at sorted slot
    indices `p_0 < p_1 < ... < p_{w-1}`, the circular gaps (including wrap-around from
    the last occurrence back to the first) are:
        g_k = p_{k+1} - p_k          for 0 <= k < w - 1
        g_{w-1} = L - p_{w-1} + p_0  (wrap-around gap)

    `d_min = min(gaps)` governs pipeline branch-flush hazard freedom (`d_min >= 3`),
    while `d_max = max(gaps)` governs worst-case single-step edge latency
    `t_edge_max = d_max * (1 + div) / f_clk` and wheel jitter `(d_max - d_min) / f_clk`.
    """
    clean_wheel = validate_wheel(wheel, active_tids=(tid,), field_name="wheel")
    wlen = len(clean_wheel)
    positions = [i for i, s in enumerate(clean_wheel) if s == tid]
    if len(positions) == 1:
        gaps = [wlen]
    else:
        gaps = [
            ((positions[(k + 1) % len(positions)] - positions[k]) % wlen) or wlen
            for k in range(len(positions))
        ]
    return min(gaps), max(gaps), gaps


def _wheel_period_for_tid(wheel: Sequence[int], tid: int) -> Optional[int]:
    """Return nominal integer clock spacing for `tid` in `wheel`, or None if absent."""
    clean_wheel = validate_wheel(wheel, field_name="wheel")
    if tid not in clean_wheel:
        return None
    d_min, d_max, gaps = wheel_gap_stats(clean_wheel, tid)
    if d_min == d_max:
        return d_min
    return len(clean_wheel) // len(gaps)


def _thread_oversample_target_hz(
    tir: ThreadIR,
    proto_bitrate_hz: Optional[float],
) -> Optional[float]:
    """Resolve the bit rate target (Hz) for an oversampled thread (L8).

    Prefers explicit per-thread `at_rate` declarations (choosing the tightest / highest
    rate if multiple exist) and falls back to protocol-level `bitrate` when absent or
    when `at_rate` references `bitrate` / `bit_time`.
    """
    explicit_hz: List[float] = []
    for info in tir.rate_regions.values():
        if info.rate_qty.kind not in ("protocol_bitrate", "protocol_bit_time"):
            explicit_hz.append(info.rate_qty.to_hz())
    if explicit_hz:
        return max(explicit_hz)
    return proto_bitrate_hz


def _estimate_cfg_max_bundles(items: List[ScheduledItem]) -> int:
    """Compute worst-case per-path step/bundle count across forward `if/else` diamonds (Pass 2)."""
    merged = _peephole_merge_adjacent(items, div=1, wheel_d=4)
    n = len(merged)
    if n == 0:
        return 0
    lbl_pos: Dict[str, int] = {}
    for idx, it in enumerate(merged):
        if it.kind == "label" and it.label is not None:
            lbl_pos[it.label] = idx

    dp = [0] * (n + 1)
    for i in range(n - 1, -1, -1):
        it = merged[i]
        if it.kind != "bundle" or it.bundle is None:
            dp[i] = dp[i + 1]
            continue
        b = it.bundle
        if b.is_pure_delay and b.duration is not None and b.duration.kind in ("ticks", "slots"):
            w = max(1, int(round(b.duration.value)))
        else:
            w = 1
        if b.flow == "FLOW_JMP":
            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                dp[i] = w + dp[lbl_pos[b.imm]]
            else:
                dp[i] = w
        elif b.flow == "FLOW_HALT":
            dp[i] = w
        elif b.flow in ("FLOW_JPIN", "FLOW_JFLAG", "FLOW_JNZ_X", "FLOW_JNZ_Y"):
            fall = w + dp[i + 1]
            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                taken = w + dp[lbl_pos[b.imm]]
                dp[i] = max(fall, taken)
            else:
                dp[i] = max(fall, w)
        else:
            dp[i] = w + dp[i + 1]
    return dp[0]


def _collect_rate_and_duration_constraints(
    tir: ThreadIR,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
) -> Tuple[List[Tuple[float, int, bool, bool]], List[float]]:
    """Estimate (target_period_clks, min_bundles, has_sub_durations, has_branch) for `at_rate` regions."""
    rate_reqs: List[Tuple[float, int, bool, bool]] = []
    explicit_dur_ns: List[float] = []

    def _scan_nodes(
        nodes: List[IRNode],
        active_rate: Optional[int],
        rate_items: Dict[int, List[ScheduledItem]],
        rate_has_dur: Dict[int, bool],
    ) -> None:
        cur_r = active_rate
        for nd in nodes:
            if isinstance(nd, RateMarkerNode):
                if nd.is_start:
                    cur_r = nd.region_id
                    rate_items.setdefault(cur_r, [])
                    rate_has_dur.setdefault(cur_r, False)
                else:
                    cur_r = None
            elif isinstance(nd, LabelNode):
                if cur_r is not None:
                    rate_items[cur_r].append(ScheduledItem("label", label=nd.name, is_trap=nd.is_trap))
            elif isinstance(nd, OpBlockNode):
                packed, _ = pack_block_dag(nd.ops)
                for op in nd.ops:
                    if op.duration is not None and op.duration.kind == "time":
                        explicit_dur_ns.append(op.duration.to_ns())
                        if cur_r is not None:
                            rate_has_dur[cur_r] = True
                if cur_r is not None:
                    for b in packed:
                        rate_items[cur_r].append(ScheduledItem("bundle", bundle=b))
            elif isinstance(nd, RepeatNode):
                _scan_nodes(nd.body, cur_r, rate_items, rate_has_dur)
                if nd.rate_region_id is not None:
                    rid_r = nd.rate_region_id
                    items_r = rate_items.setdefault(rid_r, [])
                    has_nested_rpt = any(isinstance(ch, RepeatNode) for ch in nd.body)
                    b_cnt_r = sum(1 for it in items_r if it.kind == "bundle")
                    has_br_r = any(
                        it.kind == "bundle" and it.bundle is not None and it.bundle.is_branch()
                        for it in items_r
                    )
                    can_rpt = (
                        (nd.dynamic_counter is not None or (1 <= nd.count <= 127))
                        and not has_nested_rpt
                        and not has_br_r
                        and (1 <= b_cnt_r <= 8)
                    )
                    if not can_rpt:
                        # Pass 3 will emit a FLOW_JNZ_Y/X back-edge inside rate_start..rate_end (BUG-8E-04).
                        # If the body ends with a label or non-mergeable bundle, it consumes +1 full bundle.
                        last_it = items_r[-1] if items_r else None
                        can_merge_jnz = (
                            last_it is not None
                            and last_it.kind == "bundle"
                            and last_it.bundle is not None
                            and last_it.bundle.flow == "FLOW_NEXT"
                            and last_it.bundle.dly == 0
                            and not last_it.bundle.is_pure_delay
                        )
                        if can_merge_jnz:
                            assert last_it is not None and last_it.bundle is not None
                            last_it.bundle.flow = "FLOW_JNZ_Y"
                        else:
                            items_r.append(ScheduledItem("bundle", bundle=VliwBundle(flow="FLOW_JNZ_Y")))

    ri: Dict[int, List[ScheduledItem]] = {}
    rhd: Dict[int, bool] = {}
    _scan_nodes(tir.nodes, None, ri, rhd)

    for rid, info in tir.rate_regions.items():
        if info.rate_qty.kind == "protocol_bitrate":
            if proto_bitrate_hz is None:
                continue
            target_hz = proto_bitrate_hz
        elif info.rate_qty.kind == "protocol_bit_time":
            if proto_bitrate_hz is None:
                continue
            target_hz = proto_bitrate_hz
        else:
            target_hz = info.rate_qty.to_hz()
        target_clks = clock_hz / target_hz
        items_r = ri.get(rid, [])
        min_b = max(1, _estimate_cfg_max_bundles(items_r))
        has_br = any(
            it.kind == "bundle" and it.bundle is not None and it.bundle.is_branch()
            for it in items_r
        )
        rate_reqs.append((target_clks, min_b, rhd.get(rid, False), has_br))

    return rate_reqs, explicit_dur_ns


def _worst_slots_cycles_local(gaps: Sequence[int], num_slots: int) -> int:
    """Exact worst-case clock span of `num_slots` consecutive thread slots on circular `gaps`."""
    if num_slots <= 0 or not gaps:
        return 0
    w = len(gaps)
    wheel_len = sum(gaps)
    full_laps, rem = divmod(num_slots, w)
    best_rem = 0
    if rem > 0:
        for start in range(w):
            span = sum(gaps[(start + k) % w] for k in range(rem))
            if span > best_rem:
                best_rem = span
    return full_laps * wheel_len + best_rem


@lru_cache(maxsize=512)
def _find_min_dmax_arrangement(
    counts_tuple: Tuple[Tuple[int, int], ...],
    max_dmax_tuple: Tuple[Tuple[int, int], ...] = (),
    min_dmin_tuple: Tuple[Tuple[int, int], ...] = (),
) -> Optional[Tuple[int, ...]]:
    """Exact branch-and-bound synthesizer for the minimum-d_max circular TDM wheel (L <= 8).

    Given thread slot multiplicities `counts_tuple = ((tid, w_tid), ...)` with `sum(w) = L <= 8`,
    finds the circular arrangement (anchored with `slot[0] = counts_tuple[0][0]`) minimizing:
        (max_excess_over_ceil_L_div_w, sum_d_max, sum_jitter, wheel_tuple)
    subject to `d_max[t] <= max_dmax[t]` and `d_min[t] >= min_dmin[t]`.
    """
    L = sum(w for _, w in counts_tuple)
    if L < 1 or L > 8:
        return None
    tids = [t for t, _ in counts_tuple]
    counts = {t: w for t, w in counts_tuple}
    max_dmax = dict(max_dmax_tuple)
    min_dmin = dict(min_dmin_tuple)

    ideal_dmax = {t: (L + w - 1) // w for t, w in counts_tuple}
    ideal_dmin = {t: L // w for t, w in counts_tuple}
    ideal_jitter_sum = sum(0 if (L % w == 0) else 1 for _, w in counts_tuple)

    caps: Dict[int, int] = {}
    for t, w in counts_tuple:
        cap = max_dmax.get(t, L)
        if ideal_dmax[t] > cap:
            return None
        if ideal_dmin[t] < min_dmin.get(t, 1):
            return None
        caps[t] = cap

    # Fast single-thread case
    if len(counts_tuple) == 1:
        t0 = tids[0]
        return tuple([t0] * L)

    # Fix slot 0 to first thread (circular symmetry preserves all gaps!)
    anchor = tids[0]
    wheel = [0] * L
    wheel[0] = anchor
    rem = dict(counts)
    rem[anchor] -= 1
    first_pos: Dict[int, int] = {anchor: 0}
    last_pos: Dict[int, int] = {anchor: 0}

    best_key: Optional[Tuple[int, int, int, Tuple[int, ...]]] = None
    best_wheel: Optional[Tuple[int, ...]] = None
    found_provably_optimal = False

    def backtrack(pos: int) -> None:
        nonlocal best_key, best_wheel, found_provably_optimal
        if found_provably_optimal:
            return
        if pos == L:
            sum_dmax = 0
            sum_jitter = 0
            max_excess = 0
            for t in tids:
                dm, dx, _ = wheel_gap_stats(wheel, t)
                if dx > caps[t] or dm < min_dmin.get(t, 1):
                    return
                excess = dx - ideal_dmax[t]
                if excess > max_excess:
                    max_excess = excess
                sum_dmax += dx
                sum_jitter += dx - dm
            wt = tuple(wheel)
            key = (max_excess, sum_dmax, sum_jitter, wt)
            if best_key is None or key < best_key:
                best_key = key
                best_wheel = wt
                if max_excess == 0 and sum_jitter == ideal_jitter_sum:
                    found_provably_optimal = True
            return

        # Prune if any already-placed thread has already exceeded its cap or cannot close wrap-around
        for t in tids:
            if t in last_pos:
                gap_now = pos - last_pos[t]
                if rem[t] > 0:
                    if gap_now > caps[t]:
                        return
                else:
                    wrap_gap = (L - last_pos[t]) + first_pos[t]
                    if wrap_gap > caps[t] or wrap_gap < min_dmin.get(t, 1):
                        return

        for t in tids:
            if rem[t] == 0:
                continue
            prev_last = last_pos.get(t)
            had_first = t in first_pos
            if prev_last is not None:
                g = pos - prev_last
                if g > caps[t] or g < min_dmin.get(t, 1):
                    continue
            wheel[pos] = t
            rem[t] -= 1
            if not had_first:
                first_pos[t] = pos
            last_pos[t] = pos

            backtrack(pos + 1)

            rem[t] += 1
            if not had_first:
                del first_pos[t]
                del last_pos[t]
            else:
                assert prev_last is not None
                last_pos[t] = prev_last
            if found_provably_optimal:
                return

    backtrack(1)
    return best_wheel


def _enumerate_multiplicity_vectors(
    tids: Tuple[int, ...],
    L: int,
    max_per_tid: int,
) -> List[Tuple[Tuple[int, int], ...]]:
    """Enumerate all positive integer tuples `(w_0, ..., w_{k-1})` summing to `L` with `1 <= w_i <= max_per_tid`."""
    k = len(tids)
    out: List[Tuple[Tuple[int, int], ...]] = []
    cur: List[int] = []

    def rec(idx: int, rem: int) -> None:
        if idx == k - 1:
            if 1 <= rem <= max_per_tid:
                cur.append(rem)
                out.append(tuple(zip(tids, cur)))
                cur.pop()
            return
        left = k - 1 - idx
        hi = min(max_per_tid, rem - left)
        for w in range(1, hi + 1):
            cur.append(w)
            rec(idx + 1, rem - w)
            cur.pop()

    rec(0, L)
    return out


def synthesize_tdm_wheel(
    active_tids: Sequence[int],
    min_shares: Optional[Dict[int, float]] = None,
    max_d_max: Optional[Dict[int, int]] = None,
    min_d_min: Optional[Dict[int, int]] = None,
    max_len: int = 8,
) -> List[int]:
    """Synthesize the exact optimal TDM wheel of length `L in 1..max_len` (`<= 8`).

    Given per-thread minimum slot shares `w_i / L >= min_shares[i]` and hard circular
    maximum inter-slot gap deadlines `d_max(i) <= max_d_max[i]` (and optional minimum
    gap `d_min(i) >= min_d_min[i]`), returns the exact wheel minimizing
    `(sum(d_max), sum(d_max - d_min), L, wheel)`.

    Raises `TimingError` with sharp infeasibility diagnostics if no wheel of length
    `<= max_len` can satisfy all constraints.
    """
    tids = tuple(sorted(set(int(t) for t in active_tids)))
    if not tids or len(tids) > 4:
        raise TimingError(f"TDM wheel synthesis requires 1..4 active threads, got {list(tids)}")
    if not (1 <= max_len <= 8):
        raise TimingError(f"TDM wheel max_len {max_len} out of hardware range [1, 8]")

    shares = {t: float(min_shares.get(t, 0.0)) for t in tids} if min_shares else {t: 0.0 for t in tids}
    dmax_req = {t: int(max_d_max[t]) for t in tids if max_d_max and t in max_d_max}
    dmin_req = {t: int(min_d_min[t]) for t in tids if min_d_min and t in min_d_min}

    # Necessary utilization checks (Dual-Bound Theorem)
    share_sum = sum(shares.values())
    if share_sum > 1.0 + 1e-9:
        raise TimingError(
            f"infeasible TDM wheel: sum of minimum slot shares is {share_sum:.4f} > 1.0 "
            f"(shares={shares})"
        )
    if dmax_req:
        for t, dm in dmax_req.items():
            if dm < 1:
                raise TimingError(f"infeasible TDM wheel: thread {t} max_d_max={dm} < 1")
            if t in dmin_req and dmin_req[t] > dm:
                raise TimingError(
                    f"infeasible TDM wheel: thread {t} min_d_min={dmin_req[t]} > max_d_max={dm}"
                )
        recip_sum = sum(1.0 / dmax_req[t] for t in dmax_req)
        if recip_sum > 1.0 + 1e-9:
            raise TimingError(
                f"infeasible TDM wheel: sum(1/d_max) = {recip_sum:.4f} > 1.0 "
                f"(max_d_max={dmax_req})"
            )

    # Special single-thread padding when min_d_min > 1 (uses inactive thread slots for spacing)
    if len(tids) == 1 and dmin_req.get(tids[0], 1) > 1:
        t0 = tids[0]
        dm_lo = dmin_req[t0]
        dm_hi = dmax_req.get(t0, max_len)
        if dm_lo <= dm_hi and dm_lo <= max_len:
            others = [x for x in range(4) if x != t0]
            if dm_lo <= 4:
                wheel = [t0] + [others[k % len(others)] for k in range(dm_lo - 1)]
                if shares[t0] <= 1.0 / len(wheel) + 1e-9:
                    return wheel

    max_dmax_t = tuple(sorted(dmax_req.items()))
    min_dmin_t = tuple(sorted(dmin_req.items()))

    best_obj: Optional[Tuple[int, int, int, Tuple[int, ...]]] = None
    best_wheel: Optional[List[int]] = None

    for L in range(len(tids), max_len + 1):
        for counts_t in _enumerate_multiplicity_vectors(tids, L, max_per_tid=L):
            # Fast necessary checks on multiplicity vector
            ok = True
            for t, w in counts_t:
                if (w / L) + 1e-9 < shares[t]:
                    ok = False
                    break
                if t in dmax_req and ((L + w - 1) // w) > dmax_req[t]:
                    ok = False
                    break
                if t in dmin_req and (L // w) < dmin_req[t]:
                    ok = False
                    break
            if not ok:
                continue

            wt = _find_min_dmax_arrangement(counts_t, max_dmax_t, min_dmin_t)
            if wt is None:
                continue
            sum_dx = 0
            sum_jit = 0
            for t in tids:
                dm, dx, _ = wheel_gap_stats(wt, t)
                sum_dx += dx
                sum_jit += dx - dm
            obj = (sum_dx, sum_jit, L, wt)
            if best_obj is None or obj < best_obj:
                best_obj = obj
                best_wheel = list(wt)

    if best_wheel is None:
        raise TimingError(
            f"infeasible TDM wheel for L <= {max_len}: no schedule covers threads {list(tids)} "
            f"with min_shares={shares}, max_d_max={dmax_req}, min_d_min={dmin_req}"
        )
    return best_wheel


def _generate_synthesized_wheel_candidates(
    active_tids: List[int],
    allow_turbo_multi: bool = False,
    max_d_max: Optional[Dict[int, int]] = None,
) -> List[Tuple[List[int], int]]:
    """Generate canonical synthesized TDM wheel candidates across all lengths `L in 1..8`."""
    n_threads = len(active_tids)
    tids_tuple = tuple(active_tids)
    max_dmax_t = tuple(sorted(max_d_max.items())) if max_d_max else ()
    seen: Set[Tuple[int, ...]] = set()
    candidates: List[Tuple[List[int], int]] = []

    def _score_pen(wt: Sequence[int]) -> int:
        L_len = len(wt)
        d_mins = []
        jitters = []
        for t in active_tids:
            dm, dx, _ = wheel_gap_stats(wt, t)
            d_mins.append(dm)
            jitters.append(dx - dm)
        min_dm = min(d_mins)
        sum_jit = sum(jitters)
        if min_dm >= 3 and sum_jit == 0:
            return 2 + L_len
        if min_dm >= 2 and sum_jit == 0:
            return 10 + L_len
        if min_dm >= 2:
            return 20 + sum_jit * 4 + L_len
        return 40 + sum_jit * 4 + L_len

    def _add(wheel: Sequence[int], pen: Optional[int] = None) -> None:
        wt = tuple(wheel)
        if wt not in seen:
            seen.add(wt)
            candidates.append((list(wt), _score_pen(wt) if pen is None else pen))

    # Zero-bubble uniform canonical wheels (preserves exact baseline preferences)
    _add([0, 1, 2, 3], 0)
    if n_threads <= 3:
        _add([0, 1, 2], 1)

    # Synthesize optimal circular arrangements across all multiplicity vectors for L in n..8
    for L in range(max(2, n_threads), 9):
        max_w = L if (n_threads == 1 or allow_turbo_multi) else (L // 2)
        if max_w < 1:
            continue
        for counts_t in _enumerate_multiplicity_vectors(tids_tuple, L, max_per_tid=max_w):
            # Skip redundant scaled copies when gcd of counts > 1 (e.g. (2,2,2,2) == [0,1,2,3])
            g = 0
            for _, w in counts_t:
                g = math.gcd(g, w)
            if g > 1:
                continue
            wt = _find_min_dmax_arrangement(counts_t)
            if wt is not None:
                _add(wt)
            # Also synthesize Pareto-constrained arrangement honoring explicit max_d_max (BUG-9A-01)
            if max_dmax_t:
                wt_c = _find_min_dmax_arrangement(counts_t, max_dmax_t)
                if wt_c is not None:
                    _add(wt_c)

    if n_threads == 1:
        _add([0, 1, 0, 2], 40)
        _add([0, 0, 0, 0], 45)

    # Padded uniform zero-bubble wheels of length L in 5..8 using idle thread IDs
    # (e.g. [0,1,2,3,2] gives d_min=d_max=5 for active threads [0,1], hitting exact
    # 50 clks/bit = 1,200,000 bps with 0.00% error and 10x oversampling at 60 MHz).
    if n_threads < 4:
        idle_tids = [t for t in range(4) if t not in active_tids]
        for L in range(5, 9):
            pad_needed = L - n_threads
            padded = list(active_tids) + [idle_tids[k % len(idle_tids)] for k in range(pad_needed)]
            _add(padded, 15 + L)

    return candidates


def solve_tdm_wheel(
    pir: ProtocolIR,
    wheel_override: Optional[List[int]] = None,
    strict_rate_tol_pct: Optional[float] = None,
) -> WheelSolution:
    """Automatically solve for optimal TDM schedule wheel (L <= 8) and per-thread `T_DIV`."""
    clock_hz = pir.ast.clock_hz
    if not math.isfinite(clock_hz) or clock_hz <= 0.0:
        raise TimingError(f"invalid system clock {clock_hz!r} Hz: must be finite and > 0", pir.ast.loc, pir.source)
    proto_bitrate = pir.ast.bitrate_hz
    active_tids = sorted(pir.threads.keys())

    # Validate explicit per-thread step_rate and oversample physical ceilings upfront
    for tid, tir in pir.threads.items():
        if tir.decl.step_rate is not None:
            sr_hz = tir.decl.step_rate.to_hz()
            if not math.isfinite(sr_hz) or sr_hz <= 0.0:
                raise TimingError(
                    f"thread '{tir.decl.name}': invalid step_rate {sr_hz!r} Hz",
                    tir.decl.loc,
                    pir.source,
                )
            if sr_hz > clock_hz + 1e-6:
                raise TimingError(
                    f"thread '{tir.decl.name}': step_rate {sr_hz:g} Hz exceeds system clock {clock_hz:g} Hz",
                    tir.decl.loc,
                    pir.source,
                )
        if tir.decl.oversample is not None:
            if tir.decl.oversample < 1:
                raise TimingError(
                    f"thread '{tir.decl.name}': oversample must be >= 1, got {tir.decl.oversample}",
                    tir.decl.loc,
                    pir.source,
                )
            os_hz = _thread_oversample_target_hz(tir, proto_bitrate)
            if os_hz is not None and os_hz * tir.decl.oversample > clock_hz + 1e-6:
                raise TimingError(
                    f"thread '{tir.decl.name}': oversample={tir.decl.oversample} at {os_hz:g} Hz "
                    f"requires {os_hz * tir.decl.oversample:g} ticks/s > clock {clock_hz:g} Hz",
                    tir.decl.loc,
                    pir.source,
                )

    # Collect explicit per-thread TDM share / gap constraints
    explicit_shares: Dict[int, float] = {}
    explicit_max_gap: Dict[int, int] = {}
    for tid, tir in pir.threads.items():
        if tir.decl.min_share is not None:
            explicit_shares[tid] = tir.decl.min_share
        if tir.decl.max_gap is not None:
            explicit_max_gap[tid] = tir.decl.max_gap

    eff_override = wheel_override if wheel_override is not None else pir.ast.wheel

    if eff_override is not None:
        try:
            clean_override = validate_wheel(eff_override, active_tids=active_tids, field_name="wheel_override")
        except ValueError as exc:
            raise ResourceError(str(exc), pir.ast.loc, pir.source) from exc
        candidates: List[Tuple[List[int], int]] = [(clean_override, 0)]
    else:
        # Validate explicit share/gap feasibility upfront for sharp TimingError diagnostics
        seeded_wheel: Optional[List[int]] = None
        if explicit_shares or explicit_max_gap:
            seeded_wheel = synthesize_tdm_wheel(
                active_tids,
                min_shares=explicit_shares or None,
                max_d_max=explicit_max_gap or None,
                max_len=8,
            )
        allow_turbo_multi = any(s > 0.5 + 1e-9 for s in explicit_shares.values()) or any(
            g <= 2 for g in explicit_max_gap.values()
        )
        candidates = _generate_synthesized_wheel_candidates(
            active_tids,
            allow_turbo_multi=allow_turbo_multi,
            max_d_max=explicit_max_gap or None,
        )
        if seeded_wheel is not None and not any(w == seeded_wheel for w, _ in candidates):
            candidates.append((list(seeded_wheel), 25 + len(seeded_wheel)))

    # Pre-collect timing requirements per thread
    t_reqs: Dict[int, Tuple[List[Tuple[float, int, bool, bool]], List[float]]] = {}
    for tid, tir in pir.threads.items():
        t_reqs[tid] = _collect_rate_and_duration_constraints(tir, clock_hz, proto_bitrate)

    best: Optional[Tuple[Tuple[int, int, int, float, int], WheelSolution]] = None

    for wheel, pref_pen in candidates:
        periods: Dict[int, int] = {}
        avg_periods: Dict[int, float] = {}
        d_mins: Dict[int, int] = {}
        d_maxs: Dict[int, int] = {}
        wheel_gaps: Dict[int, List[int]] = {}
        valid_wheel = True
        for tid in active_tids:
            if tid not in wheel:
                valid_wheel = False
                break
            d_min, d_max, gaps = wheel_gap_stats(wheel, tid)
            # Enforce explicit per-thread min_share / max_gap when auto-synthesizing
            if eff_override is None:
                if tid in explicit_shares and (len(gaps) / len(wheel)) + 1e-9 < explicit_shares[tid]:
                    valid_wheel = False
                    break
                if tid in explicit_max_gap and d_max > explicit_max_gap[tid]:
                    valid_wheel = False
                    break
            d_mins[tid] = d_min
            d_maxs[tid] = d_max
            wheel_gaps[tid] = gaps
            avg_periods[tid] = float(d_min) if d_min == d_max else (len(wheel) / float(len(gaps)))
            periods[tid] = d_min if d_min == d_max else max(1, len(wheel) // len(gaps))
        if not valid_wheel:
            continue

        divs: Dict[int, int] = {}
        step_clks: Dict[int, int] = {}
        infeasible = 0
        step_infeasible = 0
        rate_err_gt_2pct = 0
        total_err_ns = 0.0

        # Check explicit min_share / max_gap against wheel_override too (raises TimingError via Pass 4 or here)
        if eff_override is not None:
            for tid in active_tids:
                if tid in explicit_shares and (len(wheel_gaps[tid]) / len(wheel)) + 1e-9 < explicit_shares[tid]:
                    raise TimingError(
                        f"thread '{pir.threads[tid].decl.name}': wheel {wheel} gives slot share "
                        f"{len(wheel_gaps[tid])}/{len(wheel)} ({100.0 * len(wheel_gaps[tid]) / len(wheel):.1f}%) "
                        f"< required min_share {100.0 * explicit_shares[tid]:.1f}%",
                        pir.threads[tid].decl.loc,
                        pir.source,
                    )
                if tid in explicit_max_gap and d_maxs[tid] > explicit_max_gap[tid]:
                    raise TimingError(
                        f"thread '{pir.threads[tid].decl.name}': wheel {wheel} has d_max = {d_maxs[tid]} "
                        f"> required max_gap = {explicit_max_gap[tid]} (gaps={wheel_gaps[tid]})",
                        pir.threads[tid].decl.loc,
                        pir.source,
                    )

        # Pass A: solve oversampled and explicit step_rate threads first (L8: per-thread at_rate target)
        matched_bit_clks_by_hz: List[Tuple[float, int]] = []
        for tid in active_tids:
            tir = pir.threads[tid]
            d = periods[tid]
            d_avg = avg_periods[tid]
            d_min = d_mins[tid]
            if tir.decl.div is not None:
                divs[tid] = tir.decl.div
            elif tir.decl.step_rate is not None:
                target_step = clock_hz / tir.decl.step_rate.to_hz()
                divs[tid] = max(0, int(round(target_step / d_avg)) - 1)
            elif tir.decl.oversample is not None:
                os_hz = _thread_oversample_target_hz(tir, proto_bitrate)
                if os_hz is not None:
                    M = tir.decl.oversample
                    # On wheels with a +2 clock self-slot (`_wheel_div_br_flush_slots == 1`) and div > 0,
                    # oversampled repeat pad+loop has up to (M - 2) taken branches/bit incurring +1 slot (L6)
                    div_br_fl = _wheel_div_br_flush_slots(wheel, tid, d_min)
                    os_branch_extra = (M - 2) * d * div_br_fl if M >= 4 else 0
                    target_step = max(float(d), (clock_hz / os_hz - os_branch_extra) / M)
                    divs[tid] = max(0, int(round(target_step / d)) - 1)
                    if divs[tid] == 0 and div_br_fl > 0:
                        # Recompute without div>0 stall if div==0
                        target_step0 = clock_hz / (os_hz * M)
                        divs[tid] = max(0, int(round(target_step0 / d)) - 1)
                    eff_bit_clks = d * (divs[tid] + 1) * M + (os_branch_extra if divs[tid] > 0 else 0)
                    os_target_clks = clock_hz / os_hz
                    # Only lock peer TX threads to this oversampled period when within +/-2% of target
                    if abs(eff_bit_clks - os_target_clks) <= os_target_clks * 0.02 + 1e-6:
                        matched_bit_clks_by_hz.append((os_hz, eff_bit_clks))

        # Pass B: solve remaining threads from `at_rate` / explicit durations
        for tid in active_tids:
            tir = pir.threads[tid]
            d = periods[tid]
            d_avg = avg_periods[tid]
            d_min = d_mins[tid]
            d_max = d_maxs[tid]
            gaps = wheel_gaps[tid]
            rate_reqs, exp_durs = t_reqs[tid]
            div_br_fl = _wheel_div_br_flush_slots(wheel, tid, d_min)

            if tid not in divs:
                if exp_durs:
                    # Explicit sub-bit pulse durations in ns (e.g. WS2812B 400/400/450 ns):
                    # Choose div=0 so hardware dly has finest slot resolution (d clocks)
                    divs[tid] = 0
                elif rate_reqs:
                    # Pick tightest `at_rate` requirement
                    target_clks, min_b, _, has_br = min(rate_reqs, key=lambda x: x[0] / max(1, x[1]))
                    # Match an oversampled peer thread sharing the same bit rate when possible
                    matched_div: Optional[int] = None
                    if min_b == 1:
                        for os_hz, mbc in matched_bit_clks_by_hz:
                            if abs(target_clks - (clock_hz / os_hz)) < 1e-3 and mbc % d == 0:
                                matched_div = max(0, (mbc // d) - 1)
                                break
                    if matched_div is not None:
                        divs[tid] = matched_div
                    else:
                        eff_d = d_max if d_max > d_min else d
                        br_pen = div_br_fl if has_br else 0
                        per_bundle = max(0.0, target_clks - br_pen * eff_d) / max(1, min_b)
                        cand_div = max(0, int(round(per_bundle / eff_d)) - 1)
                        if (
                            br_pen > 0
                            and cand_div > 0
                            and (min_b * (cand_div + 1) + br_pen) * eff_d > target_clks * 1.02 + 1e-6
                        ):
                            cand_div -= 1
                        divs[tid] = cand_div
                else:
                    divs[tid] = 0

            sc = d * (divs[tid] + 1)
            eff_sc = d_avg * (divs[tid] + 1)
            step_clks[tid] = int(round(eff_sc)) if d_min != d_max else sc

            # Score explicit step_rate accuracy (ensures 20 MHz step_rate prefers d=3 over d=4,
            # while never preferring jittered/bubble wheels over uniform wheels for divider rounding).
            if tir.decl.step_rate is not None:
                target_step = clock_hz / tir.decl.step_rate.to_hz()
                if d_avg > target_step * 1.05 + 1e-6:
                    # Hard ceiling: even div=0 on this wheel cannot achieve requested step_rate
                    infeasible += 1
                elif eff_sc > target_step * 1.05 + 1e-6:
                    step_infeasible += 1
                if d_max > d_min and (divs[tid] + 1) % len(gaps) != 0:
                    # Non-constant per-step cycle duration on a jittered wheel
                    step_infeasible += 1
                if abs(eff_sc - target_step) > target_step * 0.02 + 1e-6:
                    rate_err_gt_2pct += 1
                total_err_ns += abs(eff_sc - target_step) * (1e9 / clock_hz)

            # Score timing accuracy & feasibility on this wheel (including d_min flush and d_max edge bound)
            for target_clks, min_b, has_sub_dur, has_br in rate_reqs:
                edge_max_clks = d_max * (divs[tid] + 1)
                if divs[tid] == 0 and edge_max_clks > target_clks + 1e-6:
                    infeasible += 1
                elif divs[tid] > 0 and edge_max_clks > target_clks * 1.02 + 1e-6:
                    infeasible += 1

                if has_sub_dur and divs[tid] == 0:
                    # Bit period quantized to wheel slots `d`; fast wheels (d_min < 3) flush on every dly!=0
                    if d_min < 3 or d_max > d_min:
                        infeasible += 1
                    q_clks = round(target_clks / d) * d
                    err_clks = abs(q_clks - target_clks)
                    if min_b * d > target_clks + 1e-6 or q_clks > target_clks + 1e-6:
                        infeasible += 1
                    total_err_ns += err_clks * (1e9 / clock_hz)
                elif tir.decl.oversample is not None:
                    M = tir.decl.oversample
                    os_branch_extra = (M - 2) * d * div_br_fl if (divs[tid] > 0 and M >= 4) else 0
                    actual_bit_clks = eff_sc * M + os_branch_extra
                    err_clks = abs(actual_bit_clks - target_clks)
                    os_tol = 2.0 if strict_rate_tol_pct is None else min(2.0, strict_rate_tol_pct)
                    if (
                        min_b * eff_sc > actual_bit_clks + 1e-6
                        or (actual_bit_clks > target_clks * (1.0 + os_tol / 100.0) + 1e-6)
                        or (actual_bit_clks < target_clks * (1.0 - os_tol / 100.0) - 1e-6)
                    ):
                        infeasible += 1
                    total_err_ns += err_clks * (1e9 / clock_hz)
                else:
                    if d_min < 3 and has_br:
                        if divs[tid] == 0:
                            branch_pen_slots = ((3 - d_min) + d_min - 1) // d_min
                        else:
                            branch_pen_slots = div_br_fl
                    else:
                        branch_pen_slots = 0
                    est_slots = min_b * (divs[tid] + 1) + branch_pen_slots
                    actual_clks = est_slots * d_avg
                    worst_span = max(actual_clks, float(_worst_slots_cycles_local(gaps, est_slots)))
                    sym_baud_tol: Optional[float] = strict_rate_tol_pct
                    if tir.decl.oversample is not None:
                        sym_baud_tol = 2.0 if sym_baud_tol is None else min(sym_baud_tol, 2.0)
                    # Hard-deadline regions (no oversample & no explicit strict_rate_tol_pct) forbid
                    # any div==0 overshoot; symmetric baud-rate regions allow +/- sym_baud_tol%.
                    if sym_baud_tol is not None:
                        if worst_span > target_clks * (1.0 + sym_baud_tol / 100.0) + 1e-6:
                            infeasible += 1
                    elif (divs[tid] == 0 and worst_span > target_clks + 1e-6) or (
                        worst_span > target_clks * 1.02 + 1e-6
                    ):
                        infeasible += 1
                    if divs[tid] == 0 and (
                        worst_span <= target_clks + 1e-6
                        or (sym_baud_tol is not None and worst_span <= target_clks * (1.0 + sym_baud_tol / 100.0) + 1e-6)
                    ):
                        # Pass 3/4 automatically pads div==0 at_rate regions using hardware `dly`.
                        # In symmetric baud mode, pick the nearest slot multiple within tolerance;
                        # in hard-deadline mode, floor to the largest multiple <= target_clks.
                        if d_min == d_max:
                            if sym_baud_tol is not None:
                                near_k = max(est_slots, int(round(target_clks / d)))
                                near_clks = float(near_k * d)
                                if abs(near_clks - target_clks) <= target_clks * (sym_baud_tol / 100.0) + 1e-6:
                                    padded_clks = near_clks
                                else:
                                    padded_clks = max(worst_span, math.floor(target_clks / d + 1e-9) * d)
                            else:
                                padded_clks = max(worst_span, math.floor(target_clks / d + 1e-9) * d)
                        else:
                            k_pad = est_slots
                            max_pad_clks = (
                                target_clks * (1.0 + sym_baud_tol / 100.0) + 1e-6
                                if sym_baud_tol is not None
                                else target_clks + 1e-6
                            )
                            while _worst_slots_cycles_local(gaps, k_pad + 1) <= max_pad_clks:
                                k_pad += 1
                            padded_clks = float(_worst_slots_cycles_local(gaps, k_pad))
                        err_clks = abs(padded_clks - target_clks)
                    else:
                        err_clks = abs(worst_span - target_clks)
                    if err_clks > target_clks * 0.02 + 1e-6:
                        rate_err_gt_2pct += 1
                    if strict_rate_tol_pct is not None and err_clks > target_clks * (strict_rate_tol_pct / 100.0) + 1e-6:
                        infeasible += 1
                    total_err_ns += err_clks * (1e9 / clock_hz)

            for dur_ns in exp_durs:
                dur_clks = _checked_finite_cycles(
                    dur_ns * clock_hz / 1e9,
                    f"duration {dur_ns:g} ns at clock {clock_hz:g} Hz",
                    pir.ast.loc,
                    pir.source,
                )
                slot_q = d_avg if divs[tid] == 0 else eff_sc
                q_ratio = _checked_finite_cycles(
                    dur_clks / slot_q,
                    f"slot count for duration {dur_ns:g} ns",
                    pir.ast.loc,
                    pir.source,
                )
                q_clks = max(slot_q, round(q_ratio) * slot_q)
                total_err_ns += abs(q_clks - dur_clks) * (1e9 / clock_hz)

        # Rank: hard feasibility first, then wheel tier:
        #   0 = canonical symmetric zero-bubble uniform (d_min==d_max>=3, L<=4, accurate <=2%)
        #   1 = exact zero-bubble zero-jitter (d_min>=3, jitter=0, accurate <=2%, e.g. L=5..8 exact)
        #   2 = canonical symmetric zero-bubble uniform with >2% quantization (still beats jittered/bubble wheels!)
        #   3 = fast/asymmetric d_min>=2 (excluding coarse L>4 idle-padded)
        #   4 = turbo d_min==1 (or coarse L>4 idle-padded wheels with >2% rate error)
        # then soft step_rate quantization overshoot, timing error (quantized to 1e-6 ns), and preference penalty.
        min_dm_all = min(d_mins.values())
        max_jit_all = max(d_maxs[t] - d_mins[t] for t in active_tids)
        all_equal_spacing = len(set(d_maxs.values())) == 1
        is_idle_padded = len(wheel) > 4 and any(t not in active_tids for t in wheel)
        if min_dm_all >= 3 and max_jit_all == 0 and all_equal_spacing and len(wheel) <= 4 and rate_err_gt_2pct == 0:
            wheel_tier = 0
        elif min_dm_all >= 3 and max_jit_all == 0 and rate_err_gt_2pct == 0:
            wheel_tier = 1
        elif min_dm_all >= 3 and max_jit_all == 0 and all_equal_spacing and len(wheel) <= 4:
            wheel_tier = 2
        elif min_dm_all >= 2 and not (is_idle_padded and rate_err_gt_2pct > 0):
            wheel_tier = 3
        else:
            wheel_tier = 4
        if not math.isfinite(total_err_ns):
            raise TimingError(
                f"non-finite timing error ({total_err_ns!r} ns) at clock {clock_hz:g} Hz",
                pir.ast.loc,
                pir.source,
            )
        key = (infeasible, wheel_tier, step_infeasible, round(total_err_ns, 6), pref_pen)
        rationale = (
            f"wheel={wheel} selected (infeasible={infeasible}, "
            f"total_timing_err={total_err_ns:.2f} ns, divs={divs}, "
            f"d_min={d_mins}, d_max={d_maxs})"
        )
        sol = WheelSolution(
            wheel=wheel,
            thread_wheel_period=periods,
            thread_div=divs,
            thread_step_clks=step_clks,
            score_error_ns=total_err_ns,
            rationale=rationale,
            thread_d_min=d_mins,
            thread_d_max=d_maxs,
            thread_wheel_gaps=wheel_gaps,
        )
        if best is None or key < best[0]:
            best = (key, sol)

    if best is None:
        raise ResourceError(
            f"wheel override {eff_override} does not schedule all active threads {active_tids}",
            pir.ast.loc,
            pir.source,
        )
    return best[1]


# =============================================================================
# Duration & Delay Lowering Helper (Exact Hardware Slot/Loop Math)
# =============================================================================
def _resolve_duration_clks(
    qty: Quantity,
    clock_hz: float,
    wheel_d: int,
    step_clks: int,
    bit_clks: Optional[float],
) -> float:
    k = qty.kind
    if k == "time":
        val = qty.to_ns() * clock_hz / 1e9
    elif k == "cycles":
        val = qty.value
    elif k == "slots":
        val = qty.value * wheel_d
    elif k == "ticks":
        val = qty.value * step_clks
    elif k == "bits":
        if bit_clks is None:
            raise ResourceError("cannot resolve 'bits' duration without protocol bitrate", qty.loc)
        val = qty.value * bit_clks
    else:
        raise ResourceError(f"unsupported duration unit {qty.unit!r}", qty.loc)
    return _checked_finite_cycles(val, f"duration {qty}", qty.loc)


def _make_counter_delay(
    total_steps: int,
    reg: str,
    lbl_gen,
    hold_tx: str = "TX_NOP",
    hold_ss: str = "SS_NONE",
    dly_per_iter: int = 0,
    loc: Optional[SourceLoc] = None,
) -> List[ScheduledItem]:
    """Emit an exact `total_steps` countdown loop using register X or Y (`set_reg`, `L: jnz_reg L`)."""
    assert total_steps >= 2
    set_op = "FLOW_SET_X" if reg == "X" else "FLOW_SET_Y"
    jnz_op = "FLOW_JNZ_X" if reg == "X" else "FLOW_JNZ_Y"
    items: List[ScheduledItem] = []

    pure_dly = (hold_tx == "TX_NOP" and hold_ss == "SS_NONE")
    rem = total_steps
    while rem > 0:
        if rem == 1:
            items.append(
                ScheduledItem(
                    "bundle",
                    bundle=VliwBundle(
                        tx=hold_tx,
                        ss=hold_ss,
                        dly=dly_per_iter,
                        is_pure_delay=pure_dly,
                        no_fold_prev=True,
                        loc=loc,
                    ),
                )
            )
            rem = 0
        else:
            chunk = min(rem, 1025)  # imm 0..1023 -> 2..1025 steps!
            lbl = lbl_gen("dly")
            items.append(
                ScheduledItem(
                    "bundle",
                    bundle=VliwBundle(
                        tx=hold_tx,
                        ss=hold_ss,
                        flow=set_op,
                        imm=chunk - 2,
                        dly=dly_per_iter,
                        is_pure_delay=pure_dly,
                        no_fold_prev=True,
                        loc=loc,
                    ),
                )
            )
            items.append(ScheduledItem("label", label=lbl))
            items.append(
                ScheduledItem(
                    "bundle",
                    bundle=VliwBundle(
                        tx=hold_tx,
                        ss=hold_ss,
                        flow=jnz_op,
                        imm=lbl,
                        dly=dly_per_iter,
                        is_pure_delay=pure_dly,
                        no_fold_prev=True,
                        loc=loc,
                    ),
                )
            )
            rem -= chunk
    return items


def _wheel_dly_flush_bounds(
    wheel: Optional[Sequence[int]],
    tid: int,
    d_min: int,
    d_max: Optional[int] = None,
) -> Tuple[int, int]:
    """Exact `(min_flush, max_flush)` speculative IF/ID slots flushed by `dly > 0` across all `tid` slots."""
    if wheel and tid in wheel:
        L = len(wheel)
        flushes = [
            sum(1 for k in (1, 2) if wheel[(c + k) % L] == tid)
            for c in range(L)
            if wheel[c] == tid
        ]
        return min(flushes), max(flushes)
    max_fl = (((3 - d_min) + d_min - 1) // d_min) if d_min < 3 else 0
    eff_d_max = d_min if d_max is None else d_max
    min_fl = (((3 - eff_d_max) + eff_d_max - 1) // eff_d_max) if eff_d_max < 3 else 0
    return min_fl, max_fl


def _wheel_dly_flush_slots(wheel: Optional[Sequence[int]], tid: int, d_min: int) -> int:
    """Exact max speculative IF/ID slots flushed by `dly > 0` on `wheel` for `tid` (BUG-14B-02)."""
    return _wheel_dly_flush_bounds(wheel, tid, d_min)[1]


def _wheel_div_br_flush_bounds(
    wheel: Optional[Sequence[int]],
    tid: int,
    d_min: int,
    d_max: Optional[int] = None,
) -> Tuple[int, int]:
    """Exact `(min, max)` extra wheel slots incurred by `if_killed_by_ex` on a taken branch with `div > 0`."""
    if wheel and tid in wheel:
        L = len(wheel)
        fls = [1 if wheel[(c + 2) % L] == tid else 0 for c in range(L) if wheel[c] == tid]
        return min(fls), max(fls)
    eff_d_max = d_min if d_max is None else d_max
    return (1 if eff_d_max < 3 else 0), (1 if d_min < 3 else 0)


def _wheel_div_br_flush_slots(wheel: Optional[Sequence[int]], tid: int, d_min: int) -> int:
    """Exact max extra wheel slot incurred by `if_killed_by_ex` on a taken branch with `div > 0` (BUG-14B-01)."""
    return _wheel_div_br_flush_bounds(wheel, tid, d_min)[1]


def _jnz_loop_slot_bounds(wheel: Sequence[int], tid: int, div: int, k: int) -> Tuple[int, int]:
    """Exact `(min_slots, max_slots)` consumed by `k` taken back-edges of `jnz_reg` across all wheel phases."""
    L = len(wheel)
    pos = [c for c in range(L) if wheel[c] == tid]
    m = len(pos)
    if m == 0 or k <= 0:
        return 0, 0
    fl = [1 if wheel[(c + 2) % L] == tid else 0 for c in pos]
    s_step = 1 + div
    min_s = 10**12
    max_s = 0
    for start_i in range(m):
        cur = start_i
        tot = 0
        seen: Dict[int, Tuple[int, int]] = {}
        it = 0
        while it < k:
            if cur in seen:
                prev_it, prev_tot = seen[cur]
                cyc_len = it - prev_it
                cyc_slots = tot - prev_tot
                full = (k - it) // cyc_len
                if full > 0:
                    tot += full * cyc_slots
                    it += full * cyc_len
                    continue
            seen[cur] = (it, tot)
            cost = s_step + fl[cur]
            tot += cost
            cur = (cur + cost) % m
            it += 1
        if tot < min_s:
            min_s = tot
        if tot > max_s:
            max_s = tot
    return min_s, max_s


def _dly_loop_slot_bounds(wheel: Sequence[int], tid: int, iters: int, dly_val: int = 7) -> Tuple[int, int]:
    """Exact `(min_slots, max_slots)` consumed by `iters` `div=0` instructions each with `dly=dly_val`."""
    L = len(wheel)
    pos = [c for c in range(L) if wheel[c] == tid]
    m = len(pos)
    if m == 0 or iters <= 0:
        return 0, 0
    fl = [
        (1 if wheel[(c + 1) % L] == tid else 0) + (1 if wheel[(c + 2) % L] == tid else 0)
        for c in pos
    ]
    base = 1 + dly_val
    min_s = 10**12
    max_s = 0
    for start_i in range(m):
        cur = start_i
        tot = 0
        seen: Dict[int, Tuple[int, int]] = {}
        it = 0
        while it < iters:
            if cur in seen:
                prev_it, prev_tot = seen[cur]
                cyc_len = it - prev_it
                cyc_slots = tot - prev_tot
                full = (iters - it) // cyc_len
                if full > 0:
                    tot += full * cyc_slots
                    it += full * cyc_len
                    continue
            seen[cur] = (it, tot)
            cost = base + fl[cur]
            tot += cost
            cur = (cur + cost) % m
            it += 1
        if tot < min_s:
            min_s = tot
        if tot > max_s:
            max_s = tot
    return min_s, max_s


def _make_div_flush_aware_delay(
    steps: int,
    div: int,
    br_flush: int,
    reg: str,
    lbl_gen,
    *,
    hold_tx: str = "TX_NOP",
    hold_ss: str = "SS_NONE",
    br_flush_min: Optional[int] = None,
    wheel: Optional[Sequence[int]] = None,
    tid: int = 0,
    loc: Optional[SourceLoc] = None,
) -> List[ScheduledItem]:
    """Emit `>= steps` divider-steps on `div > 0` safely across all wheel phases.

    Uses exact finite-state wheel phase analysis (`_jnz_loop_slot_bounds`) when `wheel`
    is provided, or `br_flush_min` otherwise, so mixed-gap wheels where `br_flush` varies
    by phase (`0` vs `1`) NEVER under-delay and NEVER suffer systematic overshoot!
    """
    pure_dly = (hold_tx == "TX_NOP" and hold_ss == "SS_NONE")
    if steps <= 0:
        return []
    eff_min_fl = br_flush if br_flush_min is None else br_flush_min
    br_flush_varies = eff_min_fl != br_flush
    if br_flush <= 0:
        return _make_counter_delay(steps, reg, lbl_gen, hold_tx=hold_tx, hold_ss=hold_ss, dly_per_iter=0, loc=loc)
    # Small delays (<= 6 steps, or <= 12 steps when branch flush varies by phase):
    # straight-line bundles incur 0 taken branches -> exact step count on every wheel phase!
    if steps <= (12 if br_flush_varies else 6):
        return [
            ScheduledItem("bundle", bundle=VliwBundle(tx=hold_tx, ss=hold_ss, is_pure_delay=pure_dly, loc=loc))
            for _ in range(steps)
        ]
    # Larger delays: `set_reg k; L: jnz_reg L` costs `2*(1+div) + min_slots(k)` slots in the worst case.
    set_op = "FLOW_SET_X" if reg == "X" else "FLOW_SET_Y"
    jnz_op = "FLOW_JNZ_X" if reg == "X" else "FLOW_JNZ_Y"
    s_step = 1 + div
    s_iter = s_step + eff_min_fl
    target_slots = steps * s_step
    items: List[ScheduledItem] = []
    rem_slots = target_slots
    use_exact = bool(wheel and tid in wheel and br_flush_varies)
    while rem_slots >= 2 * s_step + s_iter:
        if use_exact and wheel is not None:
            budget_loop = rem_slots - 2 * s_step
            lo, hi = 1, min(1023, budget_loop // s_step)
            best_k = 0
            best_min_s = 0
            while lo <= hi:
                mid = (lo + hi) // 2
                ms, _ = _jnz_loop_slot_bounds(wheel, tid, div, mid)
                if ms <= budget_loop:
                    best_k = mid
                    best_min_s = ms
                    lo = mid + 1
                else:
                    hi = mid - 1
            k = best_k
            used_loop_slots = best_min_s
        else:
            k = min(1023, (rem_slots - 2 * s_step) // s_iter)
            used_loop_slots = k * s_iter
        if k <= 0:
            break
        lbl = lbl_gen("dly")
        items.append(
            ScheduledItem(
                "bundle",
                bundle=VliwBundle(
                    tx=hold_tx, ss=hold_ss, flow=set_op, imm=k,
                    is_pure_delay=pure_dly, no_fold_prev=True, loc=loc,
                ),
            )
        )
        items.append(ScheduledItem("label", label=lbl))
        items.append(
            ScheduledItem(
                "bundle",
                bundle=VliwBundle(
                    tx=hold_tx, ss=hold_ss, flow=jnz_op, imm=lbl,
                    is_pure_delay=pure_dly, no_fold_prev=True, loc=loc,
                ),
            )
        )
        rem_slots -= 2 * s_step + used_loop_slots
    rem_nops = max(0, (rem_slots + s_step - 1) // s_step) if rem_slots > 0 else 0
    for _ in range(rem_nops):
        items.append(
            ScheduledItem("bundle", bundle=VliwBundle(tx=hold_tx, ss=hold_ss, is_pure_delay=pure_dly, loc=loc))
        )
    return items


def _expand_timed_bundle(
    b: VliwBundle,
    prev_bundle: Optional[VliwBundle],
    clock_hz: float,
    wheel_d: int,
    div: int,
    bit_clks: Optional[float],
    free_regs: List[str],
    lbl_gen,
    d_min: int = 3,
    dly_flush_override: Optional[int] = None,
    dly_flush_min_override: Optional[int] = None,
    div_br_flush: int = 0,
    div_br_flush_min: Optional[int] = None,
    wheel_d_avg: Optional[float] = None,
    wheel: Optional[Sequence[int]] = None,
    tid: int = 0,
) -> Tuple[List[ScheduledItem], bool]:
    """Expand a `DELAY` or timed `pulse`/`shift_out ... for dur` bundle into exact hardware bundles.

    Returns `(emitted_items, folded_into_prev)`.
    """
    assert b.duration is not None
    eff_wd = float(wheel_d_avg) if (wheel_d_avg is not None and wheel_d_avg > 0.0) else float(wheel_d)
    step_clks = eff_wd * (1 + div)
    target_clks = _resolve_duration_clks(b.duration, clock_hz, eff_wd, step_clks, bit_clks)
    dly_flush_slots = (
        dly_flush_override
        if dly_flush_override is not None
        else ((((3 - d_min) + d_min - 1) // d_min) if d_min < 3 else 0)
    )
    dly_flush_min = dly_flush_slots if dly_flush_min_override is None else dly_flush_min_override
    # On mixed-gap non-uniform wheels where `ex_dly_flush` varies by slot (e.g. d_min < 3 <= d_max),
    # any `dly > 0` has phase-dependent slot cost (`1 + dly + flush(c)`), whereas `dly == 0` always
    # takes exactly 1 slot on every wheel phase (COMPILER-BUG-MIXED-GAP-DLY-UNDERDELAY).
    dly_flush_varies = dly_flush_min != dly_flush_slots

    def _emit_flush_aware_slots(
        rem_slots: int,
        *,
        hold_tx: str = "TX_NOP",
        hold_ss: str = "SS_NONE",
        is_pure: bool = False,
        is_pulse_hold: bool = False,
    ) -> List[ScheduledItem]:
        if dly_flush_varies:
            return [
                ScheduledItem(
                    "bundle",
                    bundle=VliwBundle(
                        tx=hold_tx,
                        ss=hold_ss,
                        dly=0,
                        is_pure_delay=is_pure,
                        is_timed_pulse_hold=is_pulse_hold,
                        loc=b.loc,
                    ),
                )
                for _ in range(rem_slots)
            ]
        seq: List[ScheduledItem] = []
        while rem_slots > 0:
            if rem_slots <= 1 + dly_flush_slots:
                seq.append(
                    ScheduledItem(
                        "bundle",
                        bundle=VliwBundle(
                            tx=hold_tx,
                            ss=hold_ss,
                            dly=0,
                            is_pure_delay=is_pure,
                            is_timed_pulse_hold=is_pulse_hold,
                            loc=b.loc,
                        ),
                    )
                )
                rem_slots -= 1
            else:
                dv = min(7, rem_slots - 1 - dly_flush_slots)
                seq.append(
                    ScheduledItem(
                        "bundle",
                        bundle=VliwBundle(
                            tx=hold_tx,
                            ss=hold_ss,
                            dly=dv,
                            is_pure_delay=is_pure,
                            is_timed_pulse_hold=is_pulse_hold,
                            loc=b.loc,
                        ),
                    )
                )
                rem_slots -= 1 + dv + dly_flush_slots
        return seq

    # Pure `delay <dur>`
    if b.is_pure_delay:
        if target_clks <= 0:
            return [], False
        if div == 0:
            # Never silently drop a positive explicit delay to 0 slots (COMPILER-BUG-SLOTS-DELAY-SILENT-DROP)
            if b.duration.kind in ("slots", "ticks"):
                slots = max(1, int(round(b.duration.value)))
            else:
                slots = max(1, int(round(target_clks / eff_wd)))
            # Fold into preceding bundle's `dly` field only if flush count is phase-invariant across all wheel slots
            if (
                not dly_flush_varies
                and prev_bundle is not None
                and not prev_bundle.is_branch()
                and not prev_bundle.is_wait()
            ):
                if prev_bundle.dly == 0:
                    add_dly = slots - dly_flush_slots
                    if 1 <= add_dly <= 7:
                        prev_bundle.dly += add_dly
                        return [], True
                elif prev_bundle.dly + slots <= 7:
                    prev_bundle.dly += slots
                    return [], True
            if slots <= 24:
                return _emit_flush_aware_slots(slots, is_pure=True), False
            # Large delay on div=0: 8-slot (`dly=7`) countdown loop + remainder (BUG-9A-03: never clobber live X/Y!)
            if not free_regs:
                raise ResourceError("no free counter register (X/Y) available for long delay", b.loc)
            reg = free_regs[0]
            if dly_flush_varies and wheel and tid in wheel:
                lo, hi = 2, max(2, slots // 8)
                best_it, best_ms = 0, 0
                while lo <= hi:
                    mid = (lo + hi) // 2
                    ms, _ = _dly_loop_slot_bounds(wheel, tid, mid, dly_val=7)
                    if ms <= slots:
                        best_it, best_ms = mid, ms
                        lo = mid + 1
                    else:
                        hi = mid - 1
                if best_it >= 2:
                    out = _make_counter_delay(best_it, reg, lbl_gen, dly_per_iter=7, loc=b.loc)
                    rem = slots - best_ms
                else:
                    out = []
                    rem = slots
            else:
                slot_per_iter = 8 + dly_flush_min
                iters = slots // slot_per_iter
                rem = slots % slot_per_iter
                out = _make_counter_delay(iters, reg, lbl_gen, dly_per_iter=7, loc=b.loc)
            if rem > 0:
                out.extend(_emit_flush_aware_slots(rem, is_pure=True))
            return out, False
        else:
            # Never silently drop or truncate explicit `delay K slots` / `delay M ticks` on div > 0!
            if b.duration.kind == "slots":
                exact_slots = max(1, int(round(b.duration.value)))
                steps = max(1, (exact_slots + div) // (1 + div))
            elif b.duration.kind == "ticks":
                steps = max(1, int(round(b.duration.value)))
            else:
                steps = max(1, int(round(target_clks / step_clks)))
            eff_min_fl = div_br_flush if div_br_flush_min is None else div_br_flush_min
            straight_cap = 12 if (eff_min_fl != div_br_flush) else 6
            if steps <= 2 or (div_br_flush > 0 and steps <= straight_cap):
                return [
                    ScheduledItem("bundle", bundle=VliwBundle(is_pure_delay=True, loc=b.loc))
                    for _ in range(steps)
                ], False
            if not free_regs:
                raise ResourceError("no free counter register (X/Y) available for long delay", b.loc)
            return _make_div_flush_aware_delay(
                steps, div, div_br_flush, free_regs[0], lbl_gen,
                br_flush_min=div_br_flush_min, wheel=wheel, tid=tid, loc=b.loc,
            ), False

    # Timed `pulse <pin>=<val> for <dur>` or `shift_out <pin> for <dur>`
    if not math.isfinite(target_clks) or target_clks < 1.0 - 1e-6:
        raise TimingError(
            f"timed pulse duration {b.duration} ({target_clks:.4f} clks) is shorter than 1 system clock cycle",
            b.loc,
        )
    is_shift = b.tx in ("TX_TSR", "TX_TSR_INV", "TX_DIFF_SHIFT")
    hold_tx = "TX_NOP" if is_shift else b.tx
    hold_ss = b.ss

    if div == 0:
        if b.duration.kind in ("slots", "ticks"):
            slots = max(1, int(round(b.duration.value)))
        else:
            ratio = _checked_finite_cycles(target_clks / eff_wd, f"pulse slots for {b.duration}", b.loc)
            # Break exact .5 ties downward on div==0 pulses so hard-deadline at_rate regions do not overshoot
            slots = max(1, int(math.ceil(ratio - 0.5 - 1e-9)))
        max_single = 8 + dly_flush_slots
        if slots == 1:
            nb = VliwBundle(
                tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc,
                flow=b.flow, dly=0, imm=b.imm, imm_hi=b.imm_hi,
                ops=list(b.ops), loc=b.loc,
            )
            return [ScheduledItem("bundle", bundle=nb)], False
        if not dly_flush_varies and slots <= max_single and slots > 1 + dly_flush_slots:
            nb = VliwBundle(
                tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc,
                flow=b.flow, dly=slots - 1 - dly_flush_slots, imm=b.imm, imm_hi=b.imm_hi,
                ops=list(b.ops), loc=b.loc,
            )
            return [ScheduledItem("bundle", bundle=nb)], False
        if slots <= 24:
            if dly_flush_varies or slots <= 1 + dly_flush_slots:
                first_dly = 0
                first_used = 1
            else:
                first_dly = min(7, slots - 1 - dly_flush_slots)
                first_used = 1 + first_dly + dly_flush_slots
            out = [
                ScheduledItem(
                    "bundle",
                    bundle=VliwBundle(
                        tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc,
                        flow=b.flow, dly=first_dly, imm=b.imm, imm_hi=b.imm_hi,
                        ops=list(b.ops), loc=b.loc,
                    ),
                )
            ]
            out.extend(
                _emit_flush_aware_slots(
                    slots - first_used,
                    hold_tx=hold_tx,
                    hold_ss=hold_ss,
                    is_pulse_hold=True,
                )
            )
            return out, False
        # Large timed pulse (> 24 slots, e.g. WS2812B 55.2 us reset): 8-slot loop!
        if not free_regs:
            raise ResourceError("no free counter register (X/Y) available for long pulse", b.loc)
        reg = free_regs[0]
        slot_per_iter = 8 + dly_flush_min
        if is_shift:
            # Shift once (8 + flush slots), then hold remainder
            out = [ScheduledItem("bundle", bundle=VliwBundle(tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc, dly=7, ops=list(b.ops), loc=b.loc))]
            rem_slots = slots - slot_per_iter
            iters = rem_slots // slot_per_iter
            rem = rem_slots % slot_per_iter
            if iters >= 2:
                out.extend(_make_counter_delay(iters, reg, lbl_gen, dly_per_iter=7, loc=b.loc))
            elif iters == 1:
                out.append(ScheduledItem("bundle", bundle=VliwBundle(dly=7, loc=b.loc)))
            if rem > 0:
                out.extend(_emit_flush_aware_slots(rem))
            return out, False
        if dly_flush_varies and wheel and tid in wheel:
            lo, hi = 2, max(2, slots // 8)
            best_it, best_ms = 0, 0
            while lo <= hi:
                mid = (lo + hi) // 2
                ms, _ = _dly_loop_slot_bounds(wheel, tid, mid, dly_val=7)
                if ms <= slots:
                    best_it, best_ms = mid, ms
                    lo = mid + 1
                else:
                    hi = mid - 1
            if best_it >= 2:
                out = _make_counter_delay(best_it, reg, lbl_gen, hold_tx=hold_tx, hold_ss=hold_ss, dly_per_iter=7, loc=b.loc)
                rem = slots - best_ms
            else:
                out = []
                rem = slots
        else:
            iters = slots // slot_per_iter
            rem = slots % slot_per_iter
            out = _make_counter_delay(iters, reg, lbl_gen, hold_tx=hold_tx, hold_ss=hold_ss, dly_per_iter=7, loc=b.loc)
        if rem > 0:
            out.extend(_emit_flush_aware_slots(rem, hold_tx=hold_tx, hold_ss=hold_ss))
        return out, False
    else:
        if b.duration.kind == "slots":
            exact_slots = max(1, int(round(b.duration.value)))
            steps = max(1, (exact_slots + div) // (1 + div))
        elif b.duration.kind == "ticks":
            steps = max(1, int(round(b.duration.value)))
        else:
            steps = max(1, int(round(target_clks / step_clks)))
        if steps == 1:
            nb = VliwBundle(
                tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc,
                flow=b.flow, dly=0, imm=b.imm, imm_hi=b.imm_hi,
                ops=list(b.ops), loc=b.loc,
            )
            return [ScheduledItem("bundle", bundle=nb)], False
        eff_min_fl = div_br_flush if div_br_flush_min is None else div_br_flush_min
        straight_cap = 12 if (eff_min_fl != div_br_flush) else 6
        if div_br_flush > 0 and steps <= straight_cap:
            if is_shift:
                out = [ScheduledItem("bundle", bundle=VliwBundle(tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc, ops=list(b.ops), loc=b.loc))]
                for _ in range(steps - 1):
                    out.append(ScheduledItem("bundle", bundle=VliwBundle(loc=b.loc)))
                return out, False
            return [
                ScheduledItem("bundle", bundle=VliwBundle(tx=hold_tx, ss=hold_ss, ops=list(b.ops) if i == 0 else [], loc=b.loc))
                for i in range(steps)
            ], False
        if not free_regs:
            raise ResourceError("no free counter register (X/Y) available for long pulse", b.loc)
        reg = free_regs[0]
        if is_shift:
            out = [ScheduledItem("bundle", bundle=VliwBundle(tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc, ops=list(b.ops), loc=b.loc))]
            if steps - 1 >= 2:
                out.extend(_make_div_flush_aware_delay(
                    steps - 1, div, div_br_flush, reg, lbl_gen,
                    br_flush_min=div_br_flush_min, wheel=wheel, tid=tid, loc=b.loc,
                ))
            elif steps - 1 == 1:
                out.append(ScheduledItem("bundle", bundle=VliwBundle(loc=b.loc)))
            return out, False
        return _make_div_flush_aware_delay(
            steps, div, div_br_flush, reg, lbl_gen,
            hold_tx=hold_tx, hold_ss=hold_ss, br_flush_min=div_br_flush_min, wheel=wheel, tid=tid, loc=b.loc,
        ), False


# =============================================================================
# Pass 3: Full Thread Scheduler (DAG Packing + Repeat Lowering + Peephole Merge)
# =============================================================================
@dataclass
class ScheduledThread:
    """Result of Pass 3 scheduling for one hardware thread."""

    tid: int
    items: List[ScheduledItem]
    div: int
    wheel_period: int
    step_clks: int
    micro_ops_in: int
    bundles_before_peephole: int
    bundles_out: int
    rpt_loops_used: int
    reg_loops_used: int
    dag_edges_total: int
    wheel: List[int] = field(default_factory=list)
    d_min: int = 0
    d_max: int = 0
    wheel_gaps: List[int] = field(default_factory=list)

    def __post_init__(self) -> None:
        if self.wheel and self.tid in self.wheel:
            dm, dx, gaps = wheel_gap_stats(self.wheel, self.tid)
            if self.d_min <= 0:
                self.d_min = dm
            if self.d_max <= 0:
                self.d_max = dx
            if not self.wheel_gaps:
                self.wheel_gaps = gaps
        else:
            if self.d_min <= 0:
                self.d_min = self.wheel_period
            if self.d_max <= 0:
                self.d_max = self.wheel_period
            if not self.wheel_gaps:
                self.wheel_gaps = [self.wheel_period]


def _items_have_branch_or_rpt(items: List[ScheduledItem]) -> bool:
    for it in items:
        if it.kind == "bundle" and it.bundle is not None:
            if it.bundle.is_branch() or it.bundle.flow == "FLOW_RPT":
                return True
    return False


def _items_bundle_count(items: List[ScheduledItem]) -> int:
    return sum(1 for it in items if it.kind == "bundle")


def _plan_dly_pad_nops(rem_slots: int, dly_flush_slots: int) -> List[int]:
    """Plan exact `dly` values of padding `nop` bundles needed for `rem_slots` on `div == 0`."""
    plan: List[int] = []
    left = rem_slots
    while left > 0:
        if left <= 1 + dly_flush_slots:
            plan.append(0)
            left -= 1
        else:
            dly_val = min(7, left - 1 - dly_flush_slots)
            plan.append(dly_val)
            left -= 1 + dly_val + dly_flush_slots
    return plan


def _is_pure_trailing_branch(branch_b: VliwBundle) -> bool:
    """Return True if `branch_b` is a single-slot pure-flow branch/halt/set/irq/evt with no other active slots."""
    if branch_b.dly != 0:
        return False
    if (
        branch_b.tx != "TX_NOP"
        or branch_b.rx != "RX_NOP"
        or branch_b.oe != "OE_KEEP"
        or branch_b.ss != "SS_NONE"
        or branch_b.crc != "CRC_NONE"
    ):
        return False
    if branch_b.flow in (
        "FLOW_JFLAG",
        "FLOW_JMP",
        "FLOW_JNZ_X",
        "FLOW_JNZ_Y",
        "FLOW_JPIN",
        "FLOW_HALT",
        "FLOW_SET_X",
        "FLOW_SET_Y",
        "FLOW_IRQ",
    ):
        return True
    if branch_b.flow == "FLOW_EVT" and isinstance(branch_b.imm, int) and (branch_b.imm & (1 << 9)) == 0:
        return True
    return False


def _has_merge_hazard(prev_b: VliwBundle, next_b: VliwBundle) -> bool:
    """Return True if packing `next_b` into `prev_b` would violate any hardware hazard or ordering rule."""
    # Explicit hardware check for JF_TX_EMPTY(3) / JF_TX_NEMPTY(4): reads pre-pop ex_txf_emp!
    if next_b.flow == "FLOW_JFLAG" and next_b.imm_hi in (3, 4):
        if prev_b.tx in ("TX_PULL", "TX_TSR", "TX_TSR_INV", "TX_DIFF_SHIFT"):
            return True
    if prev_b.is_wait() or prev_b.is_branch():
        return True
    for u in prev_b.ops:
        if u.is_barrier or u.is_branch:
            return True
        u_out_lanes = _pin_lanes_in(u.writes, "PIN_OUT:")
        u_oe_lanes = _pin_lanes_in(u.writes, "PIN_OE:")
        for v in next_b.ops:
            if _is_stalling_wait_op(v) and (
                u.is_pin_out or u.is_pin_in or bool(u.writes)
            ):
                return True
            if u.is_pin_in and v.is_pin_out:
                return True
            raw = u.writes & v.reads
            waw = u.writes & v.writes
            war = u.reads & v.writes
            if (raw or waw or war) and not _is_comb_forwarded(u, v):
                return True
            v_out_lanes = _pin_lanes_in(v.writes, "PIN_OUT:")
            v_oe_lanes = _pin_lanes_in(v.writes, "PIN_OE:")
            if (u_out_lanes & v_oe_lanes) and v.op in _OE_DISABLE_OPS:
                return True
            if (u_oe_lanes & v_out_lanes):
                return True
            # Keep FLOW_JPIN separate from a preceding write to the same lane
            if v.op == "FLOW_JPIN":
                jpin_lane = v.imm_hi & 0x3
                if jpin_lane in u_out_lanes or jpin_lane in u_oe_lanes:
                    return True
    return False


_LOOP_TAIL_BRANCH_FLOWS = frozenset({"FLOW_JFLAG", "FLOW_JMP", "FLOW_JNZ_X", "FLOW_JNZ_Y", "FLOW_HALT"})


def _can_merge_trailing_branch(
    prev_b: VliwBundle,
    branch_b: VliwBundle,
    *,
    allow_delay_tail_branch: bool = False,
) -> bool:
    """Check if a `FLOW_NEXT` bundle (`dly=0`) can pack safely with an adjacent pure-FLOW bundle."""
    if prev_b.in_rpt_body or branch_b.in_rpt_body:
        return False
    if getattr(prev_b, "branch_slot_absorbed", False):
        return False
    if prev_b.dly != 0 or branch_b.dly != 0:
        return False
    if prev_b.flow != "FLOW_NEXT":
        return False
    if branch_b.no_fold_prev or branch_b.is_pure_delay:
        return False
    if prev_b.is_pure_delay:
        # Never fold a delay step into pin-sensing / counter-setup ops (`jpin`, `set_x`, etc.).
        # Inside a `div == 0` `at_rate` region, a trailing 1-slot pure NOP remainder (`dly=0`)
        # holds the bus identically while executing a pure loop-closing branch (`jflag`/`jmp`/`jnz`/`halt`).
        is_pure_nop = (
            prev_b.tx == "TX_NOP"
            and prev_b.rx == "RX_NOP"
            and prev_b.oe == "OE_KEEP"
            and prev_b.ss == "SS_NONE"
            and prev_b.crc == "CRC_NONE"
            and not prev_b.ops
        )
        if not (allow_delay_tail_branch and is_pure_nop and branch_b.flow in _LOOP_TAIL_BRANCH_FLOWS):
            return False
    if not _is_pure_trailing_branch(branch_b):
        return False
    if _has_merge_hazard(prev_b, branch_b):
        return False
    return True


def _can_merge_disjoint_bundles(prev_b: VliwBundle, next_b: VliwBundle) -> bool:
    """Check if two adjacent `dly=0` non-timed bundles outside `at_rate`/`FLOW_RPT` can merge across slots."""
    if prev_b.in_rpt_body or next_b.in_rpt_body:
        return False
    if getattr(prev_b, "branch_slot_absorbed", False) or getattr(next_b, "branch_slot_absorbed", False):
        return False
    if prev_b.dly != 0 or next_b.dly != 0:
        return False
    if prev_b.is_pure_delay or next_b.is_pure_delay or prev_b.no_fold_prev or next_b.no_fold_prev:
        return False
    if prev_b.flow != "FLOW_NEXT" or next_b.is_wait() or next_b.flow == "FLOW_RPT":
        return False
    if not prev_b.ops or not next_b.ops:
        return False
    if any(op.duration is not None for op in prev_b.ops) or any(op.duration is not None for op in next_b.ops):
        return False
    # All non-FLOW slots must be pairwise disjoint
    if prev_b.tx != "TX_NOP" and next_b.tx != "TX_NOP":
        return False
    if prev_b.rx != "RX_NOP" and next_b.rx != "RX_NOP":
        return False
    if prev_b.oe != "OE_KEEP" and next_b.oe != "OE_KEEP":
        return False
    if prev_b.ss != "SS_NONE" and next_b.ss != "SS_NONE":
        return False
    if prev_b.crc != "CRC_NONE" and next_b.crc != "CRC_NONE":
        return False
    if _has_merge_hazard(prev_b, next_b):
        return False
    return True


def _merge_bundles_inplace(dst: VliwBundle, src: VliwBundle) -> None:
    if src.tx != "TX_NOP":
        dst.tx = src.tx
    if src.rx != "RX_NOP":
        dst.rx = src.rx
    if src.oe != "OE_KEEP":
        dst.oe = src.oe
    if src.ss != "SS_NONE":
        dst.ss = src.ss
    if src.crc != "CRC_NONE":
        dst.crc = src.crc
    if src.flow != "FLOW_NEXT":
        dst.flow = src.flow
        dst.imm = src.imm
        dst.imm_hi = src.imm_hi
    dst.ops.extend(src.ops)


def _peephole_merge_adjacent(
    items: List[ScheduledItem],
    div: int = 0,
    wheel_d: int = 4,
    allow_cross_slot: bool = False,
    d_min: Optional[int] = None,
) -> List[ScheduledItem]:
    """Merge safe adjacent bundles created across duration/repeat/control-flow boundaries.

    Never mutates or merges bundles belonging to a hardware `FLOW_RPT` body (which would
    corrupt `t_rpt_end` or inject post-loop control flow inside the loop body).
    """
    out: List[ScheduledItem] = []
    i = 0
    n = len(items)
    rpt_remaining = 0
    rate_depth = 0

    while i < n:
        cur = items[i]
        if cur.kind == "rate_start":
            rate_depth += 1
            out.append(cur)
            i += 1
            continue
        if cur.kind == "rate_end":
            rate_depth = max(0, rate_depth - 1)
            out.append(cur)
            i += 1
            continue

        if cur.kind == "bundle" and cur.bundle is not None:
            inside_rpt = (rpt_remaining > 0) or cur.bundle.in_rpt_body
            if rpt_remaining > 0:
                rpt_remaining -= 1
            if cur.bundle.flow == "FLOW_RPT" and isinstance(cur.bundle.imm, int):
                rpt_remaining = ((cur.bundle.imm >> 7) & 0x7) + 1

            if not inside_rpt and i + 1 < n:
                nxt = items[i + 1]
                if nxt.kind == "bundle" and nxt.bundle is not None and not nxt.bundle.in_rpt_body:
                    if _can_merge_trailing_branch(
                        cur.bundle,
                        nxt.bundle,
                        allow_delay_tail_branch=(div == 0 and rate_depth > 0),
                    ):
                        _merge_bundles_inplace(cur.bundle, nxt.bundle)
                        out.append(cur)
                        i += 2
                        continue
                    if allow_cross_slot and rate_depth == 0 and _can_merge_disjoint_bundles(cur.bundle, nxt.bundle):
                        _merge_bundles_inplace(cur.bundle, nxt.bundle)
                        out.append(cur)
                        i += 2
                        continue
                    # On uniform div==0 wheels (d_min >= 2), a trailing pure-flow branch immediately
                    # after a held timed-pulse `dly>=1` bundle executes with TX_NOP during the final
                    # held slots, preserving exact pulse/bit timing without stealing ticks from explicit `delay` ops.
                    eff_d_min = wheel_d if d_min is None else d_min
                    is_timed_pulse = (
                        not cur.bundle.is_pure_delay
                        and (
                            cur.bundle.is_timed_pulse_hold
                            or any(op.duration is not None for op in cur.bundle.ops)
                        )
                    )
                    if (
                        div == 0
                        and eff_d_min >= 2
                        and cur.bundle.flow == "FLOW_NEXT"
                        and cur.bundle.dly >= 1
                        and not cur.bundle.branch_slot_absorbed
                        and is_timed_pulse
                        and _is_pure_trailing_branch(nxt.bundle)
                        and nxt.bundle.is_branch()
                    ):
                        if eff_d_min >= 3:
                            cur.bundle.dly -= 1
                            cur.bundle.branch_slot_absorbed = True
                            out.append(cur)
                            out.append(nxt)
                            i += 2
                            continue
                        # Uniform d_min == 2: branch costs 2 slots (1 + 1 flush), dly>0 bundle costs 2 + dly slots.
                        # Target remaining slots for cur = (2 + cur.bundle.dly) - 2 = cur.bundle.dly.
                        rem_slots = cur.bundle.dly
                        if rem_slots == 1:
                            cur.bundle.dly = 0
                            cur.bundle.branch_slot_absorbed = True
                            out.append(cur)
                            out.append(nxt)
                            i += 2
                            continue
                        if rem_slots == 2:
                            # 2 slots on d_min==2 = two dly=0 bundles (dly=0 is 1 slot, dly=1 is 3 slots)
                            cur.bundle.dly = 0
                            cur.bundle.branch_slot_absorbed = True
                            hold_tx = (
                                "TX_NOP"
                                if cur.bundle.tx in ("TX_TSR", "TX_TSR_INV", "TX_DIFF_SHIFT")
                                else cur.bundle.tx
                            )
                            pad_b = VliwBundle(
                                tx=hold_tx,
                                ss=cur.bundle.ss,
                                dly=0,
                                branch_slot_absorbed=True,
                                is_timed_pulse_hold=True,
                                loc=cur.bundle.loc,
                            )
                            out.append(cur)
                            out.append(ScheduledItem("bundle", bundle=pad_b))
                            out.append(nxt)
                            i += 2
                            continue
                        if rem_slots >= 3:
                            cur.bundle.dly = rem_slots - 2
                            cur.bundle.branch_slot_absorbed = True
                            out.append(cur)
                            out.append(nxt)
                            i += 2
                            continue
        out.append(cur)
        i += 1
    return out


def _peephole_optimize_items(
    items: List[ScheduledItem],
    *,
    start_label: str,
    trap_label: Optional[str],
    div: int,
    wheel_d: int,
    preserve_cycle_timing: bool = False,
    d_min: Optional[int] = None,
) -> List[ScheduledItem]:
    """4-stage cross-bundle peephole optimizer preserving exact cycle & semantic behavior.

    1. Jump-to-jump threading (outside `at_rate`, `FLOW_RPT`, and cycle-timed threads)
    2. Unreferenced internal label pruning (preserves start, trap, and cycle-timed block labels)
    3. Unreachable dead-code elimination after unconditional `FLOW_JMP` / `FLOW_HALT` (always enabled)
    4. Cross-bundle multi-slot VLIW merging (outside `FLOW_RPT`, `at_rate`, and cycle-timed threads)
    """
    cur_items = list(items)
    keep_labels: Set[str] = {start_label}
    if trap_label is not None:
        keep_labels.add(trap_label)

    for _ in range(3):
        prev_len = len(cur_items)

        # 1. Jump-to-jump threading (skip on cycle-timed threads so branch-arm step counts never shift)
        if not preserve_cycle_timing:
            rate_depth = 0
            rpt_rem = 0
            trampoline: Dict[str, str] = {}
            for idx, it in enumerate(cur_items):
                if it.kind == "rate_start":
                    rate_depth += 1
                elif it.kind == "rate_end":
                    rate_depth = max(0, rate_depth - 1)
                elif it.kind == "bundle" and it.bundle is not None:
                    if rpt_rem > 0:
                        rpt_rem -= 1
                    if it.bundle.flow == "FLOW_RPT" and isinstance(it.bundle.imm, int):
                        rpt_rem = ((it.bundle.imm >> 7) & 0x7) + 1
                elif it.kind == "label" and it.label is not None and not it.is_trap and rate_depth == 0 and rpt_rem == 0:
                    # Find first bundle after this label without crossing a rate marker
                    j = idx + 1
                    crossed_rate = False
                    while j < len(cur_items) and cur_items[j].kind != "bundle":
                        if cur_items[j].kind in ("rate_start", "rate_end"):
                            crossed_rate = True
                            break
                        j += 1
                    if not crossed_rate and j < len(cur_items):
                        b = cur_items[j].bundle
                        if (
                            b is not None
                            and not b.in_rpt_body
                            and b.flow == "FLOW_JMP"
                            and isinstance(b.imm, str)
                            and b.imm != it.label
                            and _is_pure_trailing_branch(b)
                        ):
                            trampoline[it.label] = b.imm

            if trampoline:
                # Resolve transitive trampoline chains safely (guard against cycles)
                resolved_tramp: Dict[str, str] = {}
                for src_lbl, tgt_lbl in trampoline.items():
                    seen_l = {src_lbl}
                    cur_t = tgt_lbl
                    while cur_t in trampoline and trampoline[cur_t] not in seen_l:
                        seen_l.add(cur_t)
                        cur_t = trampoline[cur_t]
                    resolved_tramp[src_lbl] = cur_t

                rate_depth = 0
                for it in cur_items:
                    if it.kind == "rate_start":
                        rate_depth += 1
                    elif it.kind == "rate_end":
                        rate_depth = max(0, rate_depth - 1)
                    elif it.kind == "bundle" and it.bundle is not None and rate_depth == 0:
                        if isinstance(it.bundle.imm, str) and it.bundle.imm in resolved_tramp:
                            it.bundle.imm = resolved_tramp[it.bundle.imm]

        # 2. Prune unreferenced internal labels (skip on cycle-timed threads to preserve block boundaries)
        if not preserve_cycle_timing:
            refs: Set[str] = set(keep_labels)
            for it in cur_items:
                if it.kind == "bundle" and it.bundle is not None and isinstance(it.bundle.imm, str):
                    refs.add(it.bundle.imm)
            pruned: List[ScheduledItem] = []
            for it in cur_items:
                if it.kind == "label" and it.label is not None and not it.is_trap and it.label not in refs:
                    continue
                pruned.append(it)
        else:
            pruned = list(cur_items)

        # 3. Eliminate unreachable dead bundles after unconditional FLOW_JMP / FLOW_HALT
        dce_out: List[ScheduledItem] = []
        dead = False
        rpt_rem = 0
        for it in pruned:
            if it.kind == "label":
                dead = False
                dce_out.append(it)
            elif it.kind in ("rate_start", "rate_end"):
                dce_out.append(it)
            elif it.kind == "bundle" and it.bundle is not None:
                if dead:
                    continue
                inside_rpt = (rpt_rem > 0) or it.bundle.in_rpt_body
                if rpt_rem > 0:
                    rpt_rem -= 1
                if it.bundle.flow == "FLOW_RPT" and isinstance(it.bundle.imm, int):
                    rpt_rem = ((it.bundle.imm >> 7) & 0x7) + 1
                dce_out.append(it)
                if not inside_rpt and it.bundle.flow in ("FLOW_JMP", "FLOW_HALT"):
                    dead = True
            else:
                dce_out.append(it)

        # 4. Expanded cross-bundle adjacent VLIW merge (cross-slot disabled on cycle-timed threads)
        cur_items = _peephole_merge_adjacent(
            dce_out,
            div=div,
            wheel_d=wheel_d,
            allow_cross_slot=(not preserve_cycle_timing),
            d_min=d_min,
        )
        if len(cur_items) == prev_len:
            break

    return cur_items


def schedule_thread(
    tir: ThreadIR,
    wheel_sol: WheelSolution,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
) -> ScheduledThread:
    """Run Pass 3 (DAG VLIW packing + duration expansion + automatic `RPT` vs `X`/`Y` repeat lowering)."""
    tid = tir.tid
    wheel_d = wheel_sol.thread_wheel_period[tid]
    d_min = wheel_sol.thread_d_min.get(tid, wheel_d)
    d_max = wheel_sol.thread_d_max.get(tid, wheel_d)
    wheel_gaps = list(wheel_sol.thread_wheel_gaps.get(tid, [wheel_d]))
    div = wheel_sol.thread_div[tid]
    step_clks = wheel_sol.thread_step_clks[tid]

    # Exact bit period in clocks (matched to oversample if present, L8 per-thread at_rate aware)
    os_target_hz: Optional[float] = None
    bit_clks: Optional[float] = None
    if tir.decl.oversample is not None:
        os_target_hz = _thread_oversample_target_hz(tir, proto_bitrate_hz)
        bit_clks = float(step_clks * tir.decl.oversample)
    elif proto_bitrate_hz is not None:
        bit_clks = clock_hz / proto_bitrate_hz

    def _rate_target_clks(rqty: Quantity) -> float:
        if rqty.kind in ("protocol_bitrate", "protocol_bit_time") and bit_clks is not None:
            return bit_clks
        hz = rqty.to_hz()
        if (
            tir.decl.oversample is not None
            and bit_clks is not None
            and os_target_hz is not None
            and abs(hz - os_target_hz) / max(1.0, os_target_hz) < 1e-6
        ):
            return bit_clks
        return clock_hz / hz

    lbl_counter = [0]

    def lbl_gen(prefix: str) -> str:
        lbl_counter[0] += 1
        return f"__t{tid}_{prefix}_{lbl_counter[0]}"

    stats = {"rpt": 0, "reg": 0, "edges": 0}
    # Precompute lanes disabled by OE-disable / TX_IDLE_DIFF inside each loop (back-edge target label -> disabled lanes)
    # so loop-carried `tristate -> back-edge -> enable_oe; drive` preserves lat=1 while already-driven
    # differential Manchester loops (where OE is enabled before loop and never disabled inside) pack at lat=0!
    label_pos: Dict[str, int] = {}
    for idx_n, nd in enumerate(tir.nodes):
        if isinstance(nd, LabelNode):
            label_pos[nd.name] = idx_n

    def _collect_node_hiz_and_out(node_list: Sequence[IRNode]) -> Tuple[Set[int], Set[int]]:
        hiz_s: Set[int] = set()
        out_s: Set[int] = set()
        for sn in node_list:
            if isinstance(sn, OpBlockNode):
                for mop in sn.ops:
                    out_s.update(_pin_lanes_in(mop.writes, "PIN_OUT:"))
                    if mop.op in _OE_DISABLE_OPS or mop.op == "TX_IDLE_DIFF":
                        oe_l = _pin_lanes_in(mop.writes, "PIN_OE:")
                        hiz_s.update(oe_l if oe_l else ({0, 1} if mop.op == "TX_IDLE_DIFF" else set()))
            elif isinstance(sn, RepeatNode):
                sh, so = _collect_node_hiz_and_out(sn.body)
                hiz_s.update(sh)
                out_s.update(so)
        return hiz_s, out_s

    backedge_hiz_at_label: Dict[str, Set[int]] = {}
    backedge_out_at_label: Dict[str, Set[int]] = {}
    for idx_n, nd in enumerate(tir.nodes):
        if isinstance(nd, OpBlockNode):
            for mop in nd.ops:
                if mop.is_branch and isinstance(mop.imm, str) and mop.imm in label_pos:
                    tpos = label_pos[mop.imm]
                    if tpos <= idx_n:
                        lh, lo = _collect_node_hiz_and_out(tir.nodes[tpos : idx_n + 1])
                        backedge_hiz_at_label.setdefault(mop.imm, set()).update(lh)
                        backedge_out_at_label.setdefault(mop.imm, set()).update(lo)

    cur_may_be_hiz: Set[int] = {
        lane
        for lane, p in tir.lanes.lane_to_pin.items()
        if lane in tir.lanes.output_lanes and ((tir.lanes.init_oe >> lane) & 1) == 0
    }
    cur_staged_out: Set[int] = {
        lane
        for lane, p in tir.lanes.lane_to_pin.items()
        if lane in tir.lanes.output_lanes
        and (
            ((tir.lanes.init_oe >> lane) & 1) == 1
            or p.init in (0, 1, "0", "1")
        )
    }
    cur_hiz_with_staged: Set[int] = set()
    fwd_hiz_at_label: Dict[str, Set[int]] = {}
    fwd_staged_at_label: Dict[str, Set[int]] = {}
    fwd_hiz_staged_at_label: Dict[str, Set[int]] = {}
    wheel_d_avg = (sum(wheel_gaps) / float(len(wheel_gaps))) if wheel_gaps else float(wheel_d)
    min_dly_flush, exact_dly_flush = _wheel_dly_flush_bounds(wheel_sol.wheel, tid, d_min, d_max)
    min_div_br_flush, div_br_flush = (
        _wheel_div_br_flush_bounds(wheel_sol.wheel, tid, d_min, d_max) if div > 0 else (0, 0)
    )

    def _get_last_bundle(items: List[ScheduledItem], allow_cross_rate_end: bool = False) -> Optional[VliwBundle]:
        for it in reversed(items):
            if it.kind == "bundle":
                if it.bundle is not None and it.bundle.in_rpt_body:
                    return None
                return it.bundle
            if it.kind == "label":
                return None
            if it.kind == "rate_start":
                return None
            if it.kind == "rate_end" and not allow_cross_rate_end:
                return None
        return None

    def _schedule_nodes(nodes: List[IRNode], live_regs: Set[str], in_rpt_ancestor: bool) -> List[ScheduledItem]:
        out: List[ScheduledItem] = []
        fallthrough_live = True

        for nd in nodes:
            if isinstance(nd, LabelNode):
                if nd.name in fwd_hiz_at_label:
                    if not fallthrough_live:
                        cur_may_be_hiz.clear()
                        cur_staged_out.clear()
                        cur_hiz_with_staged.clear()
                    cur_may_be_hiz.update(fwd_hiz_at_label[nd.name])
                    cur_staged_out.update(fwd_staged_at_label[nd.name])
                    cur_hiz_with_staged.update(fwd_hiz_staged_at_label[nd.name])
                fallthrough_live = True
                if nd.name in backedge_hiz_at_label or nd.name in backedge_out_at_label:
                    lh = backedge_hiz_at_label.get(nd.name, set())
                    lo = backedge_out_at_label.get(nd.name, set())
                    cur_may_be_hiz.update(lh)
                    cur_staged_out.update(lo)
                    cur_hiz_with_staged.update(lh & cur_staged_out)
                out.append(ScheduledItem("label", label=nd.name, is_trap=nd.is_trap))

            elif isinstance(nd, RateMarkerNode):
                out.append(
                    ScheduledItem(
                        "rate_start" if nd.is_start else "rate_end",
                        rate_region_id=nd.region_id,
                    )
                )

            elif isinstance(nd, OpBlockNode):
                packed, dag = pack_block_dag(
                    nd.ops,
                    prior_may_be_hiz=cur_may_be_hiz,
                    prior_staged_out=cur_staged_out,
                    prior_hiz_with_staged=cur_hiz_with_staged,
                )
                for mop in nd.ops:
                    out_l = _pin_lanes_in(mop.writes, "PIN_OUT:")
                    oe_l = _pin_lanes_in(mop.writes, "PIN_OE:")
                    if out_l:
                        cur_staged_out.update(out_l)
                        cur_hiz_with_staged.update(out_l & cur_may_be_hiz)
                    if mop.op in _OE_DISABLE_OPS or mop.op == "TX_IDLE_DIFF":
                        dis_l = oe_l if oe_l else ({0, 1} if mop.op == "TX_IDLE_DIFF" else set())
                        cur_may_be_hiz.update(dis_l)
                        cur_hiz_with_staged.update(dis_l & cur_staged_out)
                    elif oe_l:
                        cur_may_be_hiz.difference_update(oe_l)
                        cur_hiz_with_staged.difference_update(oe_l)
                    if mop.is_branch and isinstance(mop.imm, str):
                        # Record CFG edge into forward label so if/else joins union both arms (BUG-W14D-01)
                        fwd_hiz_at_label.setdefault(mop.imm, set()).update(cur_may_be_hiz)
                        fwd_staged_at_label.setdefault(mop.imm, set()).update(cur_staged_out)
                        fwd_hiz_staged_at_label.setdefault(mop.imm, set()).update(cur_hiz_with_staged)
                    if mop.op in ("FLOW_JMP", "FLOW_HALT"):
                        fallthrough_live = False
                stats["edges"] += len(dag.edges)
                free_regs = [r for r in ("X", "Y") if r not in live_regs]

                for b in packed:
                    if b.duration is not None:
                        prev_b = _get_last_bundle(out)
                        expanded, folded = _expand_timed_bundle(
                            b,
                            prev_b,
                            clock_hz,
                            wheel_d,
                            div,
                            bit_clks,
                            free_regs,
                            lbl_gen,
                            d_min=d_min,
                            dly_flush_override=exact_dly_flush,
                            dly_flush_min_override=min_dly_flush,
                            div_br_flush=div_br_flush,
                            div_br_flush_min=min_div_br_flush,
                            wheel_d_avg=wheel_d_avg,
                            wheel=wheel_sol.wheel,
                            tid=tid,
                        )
                        if not folded:
                            out.extend(expanded)
                    else:
                        out.append(ScheduledItem("bundle", bundle=b))

            elif isinstance(nd, RepeatNode):
                # If a repeat body disables OE on a lane, on iteration 2+ that lane may be Hi-Z with staged output
                rh, ro = _collect_node_hiz_and_out(nd.body)
                if nd.dynamic_counter is not None or nd.count is None or nd.count == 0 or nd.count > 1:
                    cur_may_be_hiz.update(rh)
                    cur_staged_out.update(ro)
                    cur_hiz_with_staged.update(rh & cur_staged_out)
                # Dynamic `repeat <counter> { ... }` lowers directly to hardware FLOW_RPT(body_len, 0) using X!
                if nd.dynamic_counter is not None:
                    if in_rpt_ancestor:
                        raise ResourceError(
                            f"thread '{tir.decl.name}': dynamic repeat cannot be nested inside another hardware FLOW_RPT",
                            nd.loc,
                        )
                    cand_body = _schedule_nodes(nd.body, live_regs, in_rpt_ancestor=True)
                    cand_body = _peephole_merge_adjacent(cand_body, div=div, wheel_d=wheel_d, d_min=d_min)
                    b_cnt = _items_bundle_count(cand_body)
                    if not (1 <= b_cnt <= 8) or _items_have_branch_or_rpt(cand_body):
                        raise ResourceError(
                            f"thread '{tir.decl.name}': dynamic repeat body must pack into 1..8 branch-free bundles "
                            f"(got {b_cnt} bundles)",
                            nd.loc,
                        )
                    for bit in cand_body:
                        if bit.kind == "bundle" and bit.bundle is not None:
                            bit.bundle.in_rpt_body = True
                    rpt_imm = ((b_cnt - 1) & 0x7) << 7  # count == 0 -> hardware reads X[6:0]
                    rpt_zero_flush = not (d_min == 1 and div == 0 and b_cnt == 1)
                    prev_b = _get_last_bundle(out, allow_cross_rate_end=rpt_zero_flush)
                    if (
                        prev_b is not None
                        and prev_b.flow == "FLOW_NEXT"
                        and prev_b.dly == 0
                        and not prev_b.is_pure_delay
                    ):
                        prev_b.flow = "FLOW_RPT"
                        prev_b.imm = rpt_imm
                        prev_b.imm_hi = 0
                    else:
                        out.append(ScheduledItem("bundle", bundle=VliwBundle(flow="FLOW_RPT", imm=rpt_imm, loc=nd.loc)))
                    out.extend(cand_body)
                    stats["rpt"] += 1
                    continue

                # Check if inner body requires a rate-padding loop or 1-2 NOP steps (e.g. uart_rx / oversample=4 with div > 0)
                needs_rate_pad_loop = False
                rate_pad_steps = 0
                small_div_pad_nops = 0
                if nd.rate_region_id is not None:
                    rinfo = tir.rate_regions[nd.rate_region_id]
                    target_clks = _rate_target_clks(rinfo.rate_qty)
                    # Check dry-run body size (without polluting stats or OE state)
                    saved_stats = dict(stats)
                    saved_hiz = set(cur_may_be_hiz)
                    saved_staged = set(cur_staged_out)
                    saved_hiz_staged = set(cur_hiz_with_staged)
                    saved_fwd_hiz = {k: set(v) for k, v in fwd_hiz_at_label.items()}
                    saved_fwd_staged = {k: set(v) for k, v in fwd_staged_at_label.items()}
                    saved_fwd_hiz_staged = {k: set(v) for k, v in fwd_hiz_staged_at_label.items()}
                    dry_body = _schedule_nodes(nd.body, live_regs | {"Y"}, in_rpt_ancestor=False)
                    stats.update(saved_stats)
                    cur_may_be_hiz.clear()
                    cur_may_be_hiz.update(saved_hiz)
                    cur_staged_out.clear()
                    cur_staged_out.update(saved_staged)
                    cur_hiz_with_staged.clear()
                    cur_hiz_with_staged.update(saved_hiz_staged)
                    fwd_hiz_at_label.clear()
                    fwd_hiz_at_label.update(saved_fwd_hiz)
                    fwd_staged_at_label.clear()
                    fwd_staged_at_label.update(saved_fwd_staged)
                    fwd_hiz_staged_at_label.clear()
                    fwd_hiz_staged_at_label.update(saved_fwd_hiz_staged)
                    dry_b = _items_bundle_count(dry_body)
                    if div > 0 and target_clks > dry_b * step_clks + 0.5 * step_clks:
                        near_steps = int(round(target_clks / step_clks))
                        if near_steps * step_clks <= target_clks * 1.02 + 1e-6:
                            target_steps = near_steps
                        else:
                            target_steps = int(math.floor(target_clks / step_clks + 1e-9))
                        if target_steps - dry_b >= 3:
                            needs_rate_pad_loop = True
                            rate_pad_steps = target_steps
                        elif target_steps - dry_b >= 1:
                            # BUG-W13C-05: 1-2 step gap on div>0 needs direct NOP padding (never overshooting >2%!)
                            small_div_pad_nops = target_steps - dry_b

                def _has_dynamic_repeat(sub_nodes: List[IRNode]) -> bool:
                    for sn in sub_nodes:
                        if isinstance(sn, RepeatNode):
                            if sn.dynamic_counter is not None or _has_dynamic_repeat(sn.body):
                                return True
                    return False

                # Try scheduling body as zero-overhead RPT first if eligible (BUG-9A-02:
                # static repeat wrapping dynamic `repeat <counter>` must fall back to X/Y loop
                # so the inner dynamic repeat can use hardware FLOW_RPT!)
                can_try_rpt = (
                    (not in_rpt_ancestor)
                    and (not needs_rate_pad_loop)
                    and (1 <= nd.count <= 127)
                    and (not _has_dynamic_repeat(nd.body))
                )

                body_items: List[ScheduledItem] = []
                use_rpt = False
                pad_forced_loop = False
                if can_try_rpt:
                    saved_stats = dict(stats)
                    saved_hiz = set(cur_may_be_hiz)
                    saved_staged = set(cur_staged_out)
                    saved_hiz_staged = set(cur_hiz_with_staged)
                    saved_fwd_hiz = {k: set(v) for k, v in fwd_hiz_at_label.items()}
                    saved_fwd_staged = {k: set(v) for k, v in fwd_staged_at_label.items()}
                    saved_fwd_hiz_staged = {k: set(v) for k, v in fwd_hiz_staged_at_label.items()}
                    cand_body = _schedule_nodes(nd.body, live_regs, in_rpt_ancestor=True)
                    cand_body = _peephole_merge_adjacent(cand_body, div=div, wheel_d=wheel_d, d_min=d_min)
                    b_cnt = _items_bundle_count(cand_body)
                    if 1 <= b_cnt <= 8 and not _items_have_branch_or_rpt(cand_body):
                        # Also check if div == 0 or small div > 0 rate padding fits inside <=8 branch-free bundles
                        rpt_pad_fits = True
                        if nd.rate_region_id is not None and small_div_pad_nops > 0:
                            if b_cnt + small_div_pad_nops <= 8:
                                insert_pos = len(cand_body)
                                for k in range(len(cand_body) - 1, -1, -1):
                                    if cand_body[k].kind == "rate_end":
                                        insert_pos = k
                                        break
                                for _ in range(small_div_pad_nops):
                                    cand_body.insert(insert_pos, ScheduledItem("bundle", bundle=VliwBundle(loc=nd.loc)))
                                    insert_pos += 1
                                b_cnt = _items_bundle_count(cand_body)
                            else:
                                rpt_pad_fits = False
                        elif nd.rate_region_id is not None and div == 0:
                            rinfo = tir.rate_regions[nd.rate_region_id]
                            t_clks = _rate_target_clks(rinfo.rate_qty)
                            dly_flush_slots = (((3 - d_min) + d_min - 1) // d_min) if d_min < 3 else 0
                            cur_slots = sum(
                                1 + it.bundle.dly + (dly_flush_slots if it.bundle.dly != 0 else 0)
                                for it in cand_body
                                if it.kind == "bundle" and it.bundle
                            )
                            if d_min == d_max:
                                tgt_slots = int(math.floor(t_clks / wheel_d + 1e-9))
                            else:
                                # BUG-W13C-04: exact circular worst-case slot count on non-uniform wheels
                                tgt_slots = cur_slots
                                while _worst_slots_cycles_local(wheel_gaps, tgt_slots + 1) <= t_clks + 1e-6:
                                    tgt_slots += 1
                            rem_slots = tgt_slots - cur_slots
                            if rem_slots > 0:
                                # Plan flush-aware padding bundles before trailing rate_end (honoring d_min < 3 ex_dly_flush, BUG-8E-03)
                                insert_pos = len(cand_body)
                                for k in range(len(cand_body) - 1, -1, -1):
                                    if cand_body[k].kind == "rate_end":
                                        insert_pos = k
                                        break
                                last_b = _get_last_bundle(cand_body[:insert_pos])
                                orig_last_dly = last_b.dly if last_b is not None else 0
                                if last_b is not None and not last_b.is_branch() and not last_b.is_wait() and last_b.dly < 7:
                                    if last_b.dly == 0:
                                        if rem_slots > dly_flush_slots:
                                            add = min(rem_slots - dly_flush_slots, 7)
                                            last_b.dly += add
                                            rem_slots -= add + dly_flush_slots
                                    else:
                                        add = min(rem_slots, 7 - last_b.dly)
                                        last_b.dly += add
                                        rem_slots -= add
                                planned_nops = _plan_dly_pad_nops(rem_slots, dly_flush_slots)
                                if b_cnt + len(planned_nops) <= 8:
                                    for dly_v in planned_nops:
                                        cand_body.insert(insert_pos, ScheduledItem("bundle", bundle=VliwBundle(dly=dly_v, loc=nd.loc)))
                                        insert_pos += 1
                                    b_cnt = _items_bundle_count(cand_body)
                                else:
                                    # Padding does not fit in 8-word FLOW_RPT body: revert last_b.dly & fall back
                                    if last_b is not None:
                                        last_b.dly = orig_last_dly
                                    rpt_pad_fits = False
                        elif nd.rate_region_id is None and div == 0 and d_min == d_max:
                            # Inner `at_rate` regions inside a multi-statement `repeat` are padded by Pass 4,
                            # and all such padding MUST stay inside the hardware `FLOW_RPT` body (<= 8 words).
                            # Pre-compute the exact flush-aware padding words Pass 4 will need (covering both
                            # floor and round targets for non-strict / strict tolerance modes); if total > 8,
                            # cleanly fall back to an X/Y counter loop instead of overflowing `FLOW_RPT`.
                            dly_flush_slots = (((3 - d_min) + d_min - 1) // d_min) if d_min < 3 else 0
                            total_pad_words = 0
                            scan_i = 0
                            scan_n = len(cand_body)
                            while scan_i < scan_n:
                                sit = cand_body[scan_i]
                                if sit.kind == "rate_start" and sit.rate_region_id is not None:
                                    rid_in = sit.rate_region_id
                                    end_k = None
                                    for sk in range(scan_i + 1, scan_n):
                                        if cand_body[sk].kind == "rate_end" and cand_body[sk].rate_region_id == rid_in:
                                            end_k = sk
                                            break
                                    if end_k is None:
                                        scan_i += 1
                                        continue
                                    reg_slots = 0
                                    reg_last_b: Optional[VliwBundle] = None
                                    for sk in range(scan_i + 1, end_k):
                                        bit = cand_body[sk]
                                        if bit.kind == "bundle" and bit.bundle is not None:
                                            bb = bit.bundle
                                            reg_slots += 1 + bb.dly + (dly_flush_slots if bb.dly != 0 else 0)
                                            reg_last_b = bb
                                    t_clks_in = _rate_target_clks(tir.rate_regions[rid_in].rate_qty)
                                    if reg_slots * wheel_d < t_clks_in - 0.5 * wheel_d:
                                        floor_slots = int(math.floor(t_clks_in / wheel_d + 1e-9))
                                        round_slots = int(round(t_clks_in / wheel_d))
                                        worst_w = 0
                                        for want_slots in {floor_slots, round_slots}:
                                            rem_in = want_slots - reg_slots
                                            if rem_in <= 0:
                                                continue
                                            if (
                                                reg_last_b is not None
                                                and not reg_last_b.is_branch()
                                                and not reg_last_b.is_wait()
                                                and reg_last_b.dly < 7
                                            ):
                                                if reg_last_b.dly == 0:
                                                    if rem_in > dly_flush_slots:
                                                        add_in = min(rem_in - dly_flush_slots, 7)
                                                        rem_in -= add_in + dly_flush_slots
                                                else:
                                                    add_in = min(rem_in, 7 - reg_last_b.dly)
                                                    rem_in -= add_in
                                            w_need = len(_plan_dly_pad_nops(rem_in, dly_flush_slots))
                                            if w_need > worst_w:
                                                worst_w = w_need
                                        total_pad_words += worst_w
                                    scan_i = end_k + 1
                                else:
                                    scan_i += 1
                            if b_cnt + total_pad_words > 8:
                                rpt_pad_fits = False
                                pad_forced_loop = True
                        if rpt_pad_fits and 1 <= b_cnt <= 8 and not _items_have_branch_or_rpt(cand_body):
                            use_rpt = True
                            body_items = cand_body
                    if not use_rpt:
                        stats.update(saved_stats)
                        cur_may_be_hiz.clear()
                        cur_may_be_hiz.update(saved_hiz)
                        cur_staged_out.clear()
                        cur_staged_out.update(saved_staged)
                        cur_hiz_with_staged.clear()
                        cur_hiz_with_staged.update(saved_hiz_staged)
                        fwd_hiz_at_label.clear()
                        fwd_hiz_at_label.update(saved_fwd_hiz)
                        fwd_staged_at_label.clear()
                        fwd_staged_at_label.update(saved_fwd_staged)
                        fwd_hiz_staged_at_label.clear()
                        fwd_hiz_staged_at_label.update(saved_fwd_hiz_staged)

                if use_rpt:
                    b_cnt = _items_bundle_count(body_items)
                    for bit in body_items:
                        if bit.kind == "bundle" and bit.bundle is not None:
                            bit.bundle.in_rpt_body = True
                    rpt_imm = (((b_cnt - 1) & 0x7) << 7) | (nd.count & 0x7F)
                    # Pack FLOW_RPT into preceding bundle if its FLOW slot is free & dly == 0
                    rpt_zero_flush = not (d_min == 1 and div == 0 and b_cnt == 1)
                    prev_b = _get_last_bundle(out, allow_cross_rate_end=rpt_zero_flush)
                    if prev_b is not None and prev_b.flow == "FLOW_NEXT" and prev_b.dly == 0 and not prev_b.is_pure_delay:
                        prev_b.flow = "FLOW_RPT"
                        prev_b.imm = rpt_imm
                        prev_b.imm_hi = 0
                    else:
                        out.append(ScheduledItem("bundle", bundle=VliwBundle(flow="FLOW_RPT", imm=rpt_imm, loc=nd.loc)))
                    out.extend(body_items)
                    stats["rpt"] += 1
                else:
                    # Allocate Y (preferred for outer loops) or X (inner)
                    free_for_loop = [r for r in ("Y", "X") if r not in live_regs]
                    if not free_for_loop:
                        raise ResourceError(
                            f"thread '{tir.decl.name}': nested loops exhausted both hardware counter registers (X and Y)",
                            nd.loc,
                        )
                    reg = free_for_loop[0]
                    if nd.count > 1024:
                        raise ResourceError(
                            f"repeat count {nd.count} exceeds 10-bit loop counter limit (1024)",
                            nd.loc,
                        )
                    set_op = "FLOW_SET_Y" if reg == "Y" else "FLOW_SET_X"
                    jnz_op = "FLOW_JNZ_Y" if reg == "Y" else "FLOW_JNZ_X"

                    loop_lbl = lbl_gen("rpt")
                    body_items = _schedule_nodes(nd.body, live_regs | {reg}, in_rpt_ancestor=False)
                    body_items = _peephole_merge_adjacent(body_items, div=div, wheel_d=wheel_d, d_min=d_min)

                    # If this repeat wraps an `at_rate` needing step padding (e.g. uart_rx at 115200 baud):
                    if needs_rate_pad_loop:
                        other_regs = [r for r in ("X", "Y") if r not in (live_regs | {reg})]
                        if not other_regs:
                            raise ResourceError(
                                f"thread '{tir.decl.name}': no free register for at_rate padding inside repeat loop",
                                nd.loc,
                            )
                        pad_reg = other_regs[0]
                        pad_set = "FLOW_SET_X" if pad_reg == "X" else "FLOW_SET_Y"
                        pad_jnz = "FLOW_JNZ_X" if pad_reg == "X" else "FLOW_JNZ_Y"
                        b_cnt = _items_bundle_count(body_items)
                        # Find insertion point before rate_end
                        insert_pos = len(body_items)
                        for k in range(len(body_items) - 1, -1, -1):
                            if body_items[k].kind == "rate_end":
                                insert_pos = k
                                break
                        last_b = _get_last_bundle(body_items[:insert_pos])
                        pad_lbl = lbl_gen("rpad")
                        if div_br_flush > 0:
                            # Exact slot budget honoring `if_killed_by_ex` on both outer jnz_reg & inner pad_jnz (BUG-14B-04).
                            # Use the true protocol bitrate target (matching timing_verifier.py), not quantized oversample grid!
                            s_step = 1 + div
                            s_iter = s_step + div_br_flush
                            rinfo_pad = tir.rate_regions[nd.rate_region_id] if nd.rate_region_id is not None else None
                            if rinfo_pad is not None:
                                if rinfo_pad.rate_qty.kind in ("protocol_bitrate", "protocol_bit_time") and proto_bitrate_hz:
                                    real_t_clks = clock_hz / proto_bitrate_hz
                                else:
                                    real_t_clks = clock_hz / rinfo_pad.rate_qty.to_hz()
                            else:
                                real_t_clks = target_clks
                            budget_slots = int(math.floor((real_t_clks * 1.02 + 1e-6) / float(wheel_d_avg)))
                            rem_slots = budget_slots - b_cnt * s_step - (s_step + div_br_flush)
                            if last_b is not None and last_b.flow == "FLOW_NEXT" and last_b.dly == 0:
                                k_pad = (rem_slots - s_step) // s_iter if rem_slots >= s_step + s_iter else 0
                                if k_pad >= 1:
                                    last_b.flow = pad_set
                                    last_b.imm = min(1023, k_pad)
                                    body_items.insert(insert_pos, ScheduledItem("label", label=pad_lbl))
                                    body_items.insert(insert_pos + 1, ScheduledItem("bundle", bundle=VliwBundle(flow=pad_jnz, imm=pad_lbl, loc=nd.loc)))
                                    insert_pos += 2
                                    rem_slots -= min(1023, k_pad) * s_iter + s_step
                                extra_nops = max(0, rem_slots // s_step)
                                for _ in range(extra_nops):
                                    body_items.insert(insert_pos, ScheduledItem("bundle", bundle=VliwBundle(loc=nd.loc)))
                                    insert_pos += 1
                            else:
                                pad_steps_eff = max(0, rem_slots // s_step)
                                pad_seq = _make_div_flush_aware_delay(
                                    pad_steps_eff, div, div_br_flush, pad_reg, lbl_gen,
                                    br_flush_min=min_div_br_flush, loc=nd.loc,
                                )
                                for offset, pit in enumerate(pad_seq):
                                    body_items.insert(insert_pos + offset, pit)
                        else:
                            # Reserve 1 step for the enclosing `jnz_y` back-edge
                            pad_needed = rate_pad_steps - b_cnt - 1
                            if pad_needed >= 2:
                                if last_b is not None and last_b.flow == "FLOW_NEXT" and last_b.dly == 0:
                                    # Pack `set_x (pad_needed - 1)` directly into the preceding bundle
                                    last_b.flow = pad_set
                                    last_b.imm = pad_needed - 1
                                    body_items.insert(insert_pos, ScheduledItem("label", label=pad_lbl))
                                    body_items.insert(insert_pos + 1, ScheduledItem("bundle", bundle=VliwBundle(flow=pad_jnz, imm=pad_lbl, loc=nd.loc)))
                                else:
                                    pad_seq = _make_counter_delay(pad_needed, pad_reg, lbl_gen, loc=nd.loc)
                                    for offset, pit in enumerate(pad_seq):
                                        body_items.insert(insert_pos + offset, pit)

                    elif small_div_pad_nops >= 2:
                        # X/Y loop jnz_reg already consumes 1 step; add remaining NOP(s) before rate_end
                        insert_pos = len(body_items)
                        for k in range(len(body_items) - 1, -1, -1):
                            if body_items[k].kind == "rate_end":
                                insert_pos = k
                                break
                        for _ in range(small_div_pad_nops - 1):
                            body_items.insert(insert_pos, ScheduledItem("bundle", bundle=VliwBundle(loc=nd.loc)))
                            insert_pos += 1

                    # Emit `set_reg (count - 1)` — pack into preceding bundle if FLOW free & not a delay/branch
                    prev_b = _get_last_bundle(out, allow_cross_rate_end=True)
                    if prev_b is not None and prev_b.flow == "FLOW_NEXT" and prev_b.dly == 0 and not prev_b.is_pure_delay:
                        prev_b.flow = set_op
                        prev_b.imm = nd.count - 1
                    else:
                        out.append(ScheduledItem("bundle", bundle=VliwBundle(flow=set_op, imm=nd.count - 1, loc=nd.loc)))

                    out.append(ScheduledItem("label", label=loop_lbl))
                    # Place `jnz_reg` BEFORE trailing `rate_end` marker so Pass 4 accounts for it.
                    # Also do so when a multi-step `repeat` ends in an `at_rate` region (e.g., when
                    # `div == 0` padding overflowed `FLOW_RPT` into a counter loop), so the loop-back
                    # jump is budgeted as part of the trailing step instead of lengthening every round.
                    if nd.rate_region_id is not None or (
                        (pad_forced_loop or div == 0)
                        and bool(body_items)
                        and body_items[-1].kind == "rate_end"
                    ):
                        insert_pos = len(body_items)
                        for k in range(len(body_items) - 1, -1, -1):
                            if body_items[k].kind == "rate_end":
                                insert_pos = k
                                break
                        body_items.insert(insert_pos, ScheduledItem("bundle", bundle=VliwBundle(flow=jnz_op, imm=loop_lbl, loc=nd.loc)))
                        out.extend(body_items)
                    else:
                        out.extend(body_items)
                        out.append(ScheduledItem("bundle", bundle=VliwBundle(flow=jnz_op, imm=loop_lbl, loc=nd.loc)))
                    stats["reg"] += 1

        return out

    init_live_regs = set(tir.user_counter_regs)
    raw_items = _schedule_nodes(tir.nodes, live_regs=init_live_regs, in_rpt_ancestor=False)
    before_cnt = _items_bundle_count(raw_items)
    has_delay_bundle = any(
        it.kind == "bundle"
        and it.bundle is not None
        and (it.bundle.is_pure_delay or it.bundle.no_fold_prev or it.bundle.dly > 0)
        for it in raw_items
    )
    preserve_cycle_timing = (tir.decl.step_rate is not None) or has_delay_bundle
    merged_items = _peephole_optimize_items(
        raw_items,
        start_label=f"__t{tid}_start",
        trap_label=tir.trap_label,
        div=div,
        wheel_d=wheel_d,
        preserve_cycle_timing=preserve_cycle_timing,
        d_min=d_min,
    )
    after_cnt = _items_bundle_count(merged_items)

    return ScheduledThread(
        tid=tid,
        items=merged_items,
        div=div,
        wheel_period=wheel_d,
        step_clks=step_clks,
        micro_ops_in=tir.total_micro_ops,
        bundles_before_peephole=before_cnt,
        bundles_out=after_cnt,
        rpt_loops_used=stats["rpt"],
        reg_loops_used=stats["reg"],
        dag_edges_total=stats["edges"],
        wheel=list(wheel_sol.wheel),
        d_min=d_min,
        d_max=d_max,
        wheel_gaps=wheel_gaps,
    )


# =============================================================================
# Interference-Aware TDM Wheel Gap Analysis & Solver (v0.4.1)
# =============================================================================
def _validate_nonneg_int_strict(value: Any, name: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(f"{name} must be a non-negative integer, got {value!r}")
    return int(value)


def _validate_positive_int_strict(value: Any, name: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ValueError(f"{name} must be a positive integer, got {value!r}")
    return int(value)


def _validate_positive_finite_float_strict(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a positive finite number, got {value!r}")
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"{name} must be a positive finite number, got {value!r}")
    return val


@dataclass(frozen=True)
class WheelStealAnalysis:
    """Exact worst-case circular slot-gap analysis under periodic code-SRAM steals."""

    wheel: Tuple[int, ...]
    active_threads: Tuple[int, ...]
    steal_period: Optional[int]
    joint_period: int
    starved: bool
    starved_threads: Tuple[int, ...]
    starved_phases: Dict[int, Tuple[int, ...]]
    nominal_min_gap: Dict[int, int]
    nominal_max_gap: Dict[int, int]
    nominal_worst_gap: Optional[int]
    worst_surviving_gap_by_tid: Dict[int, Optional[int]]
    worst_surviving_gap: Optional[int]
    worst_surviving_gap_float: float
    min_surviving_slots_per_period: Dict[int, int]
    nominal_slots_per_period: Dict[int, int]
    surviving_rate_ratio: Dict[int, float]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "wheel": list(self.wheel),
            "active_threads": list(self.active_threads),
            "steal_period": self.steal_period,
            "joint_period": self.joint_period,
            "starved": self.starved,
            "starved_threads": list(self.starved_threads),
            "starved_phases": {str(k): list(v) for k, v in sorted(self.starved_phases.items())},
            "nominal_min_gap": {str(k): v for k, v in sorted(self.nominal_min_gap.items())},
            "nominal_max_gap": {str(k): v for k, v in sorted(self.nominal_max_gap.items())},
            "nominal_worst_gap": self.nominal_worst_gap,
            "worst_surviving_gap_by_tid": {
                str(k): v for k, v in sorted(self.worst_surviving_gap_by_tid.items())
            },
            "worst_surviving_gap": self.worst_surviving_gap,
            "min_surviving_slots_per_period": {
                str(k): v for k, v in sorted(self.min_surviving_slots_per_period.items())
            },
            "nominal_slots_per_period": {
                str(k): v for k, v in sorted(self.nominal_slots_per_period.items())
            },
            "surviving_rate_ratio": {
                str(k): round(v, 6) for k, v in sorted(self.surviving_rate_ratio.items())
            },
        }


def analyze_wheel_under_code_steals(
    wheel: Sequence[int],
    steal_period: Optional[int],
    active_threads: Optional[Sequence[int]] = None,
) -> WheelStealAnalysis:
    """Compute exact worst-case circular slot gap across all initial steal phases `0..p-1`.

    Models `braavos_v02_barrel_core.v` where `wheel_idx` advances unconditionally every
    clock while a periodic Host code-SRAM access (`host_code_en`) occurring every
    `steal_period = p` clocks (`t % p == phase`) steals the fetch slot at `wheel[t % L]`.

    Uses exact phase-coset equivalence modulo `g = gcd(L, p)`: shifting the timeline by
    `m * L` preserves `wheel[t % L]` while translating `phase` across its coset mod `g`,
    producing identical circular gap multisets for all phases congruent modulo `g`.

    Returns `worst_surviving_gap = None` (`worst_surviving_gap_float = math.inf`) and
    `starved = True` whenever ANY active thread loses all of its slots in ANY phase.
    """
    wheel_t = tuple(_validate_nonneg_int_strict(s, "wheel slot") for s in wheel)
    if not wheel_t:
        raise ValueError("wheel must be non-empty")
    L = len(wheel_t)

    if steal_period is not None:
        p = _validate_positive_int_strict(steal_period, "steal_period")
    else:
        p = None

    if active_threads is None:
        tids = tuple(sorted(set(wheel_t)))
    else:
        tids = tuple(sorted({_validate_nonneg_int_strict(t, "active thread id") for t in active_threads}))
        if not tids:
            raise ValueError("active_threads must be non-empty")

    tid_positions: Dict[int, List[int]] = {
        tid: [idx for idx, s in enumerate(wheel_t) if s == tid] for tid in tids
    }

    nominal_min_gap: Dict[int, int] = {}
    nominal_max_gap: Dict[int, int] = {}
    for tid in tids:
        if tid_positions[tid]:
            dm, dx, _ = wheel_gap_stats(wheel_t, tid)
            nominal_min_gap[tid] = dm
            nominal_max_gap[tid] = dx

    nominal_worst_gap: Optional[int] = (
        max(nominal_max_gap.values()) if len(nominal_max_gap) == len(tids) else None
    )

    # No periodic steals: return nominal circular gap bounds
    if p is None:
        starved_tids = tuple(tid for tid in tids if not tid_positions[tid])
        worst_by_tid: Dict[int, Optional[int]] = {
            tid: (nominal_max_gap[tid] if tid_positions[tid] else None) for tid in tids
        }
        nom_slots = {tid: len(tid_positions[tid]) for tid in tids}
        surv_slots = dict(nom_slots)
        surv_ratio = {tid: (1.0 if nom_slots[tid] > 0 else 0.0) for tid in tids}
        starved = bool(starved_tids)
        worst_gap = None if starved else max(nominal_max_gap.values())
        return WheelStealAnalysis(
            wheel=wheel_t,
            active_threads=tids,
            steal_period=None,
            joint_period=L,
            starved=starved,
            starved_threads=starved_tids,
            starved_phases={tid: () for tid in starved_tids},
            nominal_min_gap=nominal_min_gap,
            nominal_max_gap=nominal_max_gap,
            nominal_worst_gap=nominal_worst_gap,
            worst_surviving_gap_by_tid=worst_by_tid,
            worst_surviving_gap=worst_gap,
            worst_surviving_gap_float=math.inf if worst_gap is None else float(worst_gap),
            min_surviving_slots_per_period=surv_slots,
            nominal_slots_per_period=nom_slots,
            surviving_rate_ratio=surv_ratio,
        )

    M = math.lcm(L, p)
    g = math.gcd(L, p)
    reps = M // L

    nominal_slots_per_period = {tid: len(tid_positions[tid]) * reps for tid in tids}
    min_surviving_slots: Dict[int, int] = {tid: nominal_slots_per_period[tid] for tid in tids}
    worst_by_tid = {tid: 0 for tid in tids}
    starved_phases_map: Dict[int, List[int]] = {tid: [] for tid in tids}

    for tid in tids:
        pos_in_wheel = tid_positions[tid]
        if not pos_in_wheel:
            min_surviving_slots[tid] = 0
            worst_by_tid[tid] = None
            starved_phases_map[tid] = list(range(p))
            continue

        tid_worst = 0
        tid_min_surv = nominal_slots_per_period[tid]
        tid_starved_cosets: List[int] = []

        for r in range(g):
            surviving = [
                q * L + slot_idx
                for q in range(reps)
                for slot_idx in pos_in_wheel
                if (q * L + slot_idx) % p != r
            ]
            cnt = len(surviving)
            if cnt < tid_min_surv:
                tid_min_surv = cnt
            if cnt == 0:
                tid_starved_cosets.append(r)
            else:
                if cnt == 1:
                    phase_max = M
                else:
                    phase_max = M - surviving[-1] + surviving[0]
                    for k in range(cnt - 1):
                        gap = surviving[k + 1] - surviving[k]
                        if gap > phase_max:
                            phase_max = gap
                if phase_max > tid_worst:
                    tid_worst = phase_max

        min_surviving_slots[tid] = tid_min_surv
        if tid_starved_cosets:
            worst_by_tid[tid] = None
            phases: List[int] = []
            for r in tid_starved_cosets:
                phases.extend(range(r, p, g))
            phases.sort()
            starved_phases_map[tid] = phases
        else:
            worst_by_tid[tid] = tid_worst

    starved_threads = tuple(tid for tid in tids if worst_by_tid[tid] is None)
    starved = bool(starved_threads)
    starved_phases = {tid: tuple(starved_phases_map[tid]) for tid in starved_threads}
    surviving_rate_ratio = {
        tid: (
            (min_surviving_slots[tid] / nominal_slots_per_period[tid])
            if nominal_slots_per_period[tid] > 0
            else 0.0
        )
        for tid in tids
    }
    worst_surviving_gap: Optional[int] = (
        None if starved else max(v for v in worst_by_tid.values() if v is not None)
    )
    return WheelStealAnalysis(
        wheel=wheel_t,
        active_threads=tids,
        steal_period=p,
        joint_period=M,
        starved=starved,
        starved_threads=starved_threads,
        starved_phases=starved_phases,
        nominal_min_gap=nominal_min_gap,
        nominal_max_gap=nominal_max_gap,
        nominal_worst_gap=nominal_worst_gap,
        worst_surviving_gap_by_tid=worst_by_tid,
        worst_surviving_gap=worst_surviving_gap,
        worst_surviving_gap_float=math.inf if worst_surviving_gap is None else float(worst_surviving_gap),
        min_surviving_slots_per_period=min_surviving_slots,
        nominal_slots_per_period=nominal_slots_per_period,
        surviving_rate_ratio=surviving_rate_ratio,
    )


@dataclass(frozen=True)
class InterferenceWheelSolution:
    """Optimal TDM wheel minimizing `(worst_surviving_gap, nominal_max_gap, len)`."""

    wheel: Optional[List[int]]
    active_threads: Tuple[int, ...]
    steal_period: Optional[int]
    max_len: int
    feasible: bool
    worst_surviving_gap: Optional[int]
    worst_surviving_gap_float: float
    nominal_max_gap: Optional[int]
    nominal_min_gap: Optional[int]
    length: Optional[int]
    objective: Tuple[float, float, int]
    analysis: Optional[WheelStealAnalysis]
    candidates_evaluated: int

    def to_dict(self) -> Dict[str, Any]:
        return {
            "wheel": list(self.wheel) if self.wheel is not None else None,
            "active_threads": list(self.active_threads),
            "steal_period": self.steal_period,
            "max_len": self.max_len,
            "feasible": self.feasible,
            "worst_surviving_gap": self.worst_surviving_gap,
            "nominal_max_gap": self.nominal_max_gap,
            "nominal_min_gap": self.nominal_min_gap,
            "length": self.length,
            "objective": [
                self.worst_surviving_gap,
                self.nominal_max_gap,
                self.length,
            ],
            "candidates_evaluated": self.candidates_evaluated,
            "analysis": self.analysis.to_dict() if self.analysis is not None else None,
        }


@lru_cache(maxsize=64)
def _restricted_growth_wheels(num_threads: int, length: int) -> Tuple[Tuple[int, ...], ...]:
    """Enumerate all canonical surjective wheels of `length` over `0..num_threads-1`."""
    out: List[Tuple[int, ...]] = []
    cur = [0] * length

    def _rec(idx: int, nxt: int) -> None:
        if idx == length:
            if nxt == num_threads:
                out.append(tuple(cur))
            return
        rem = length - idx
        need = num_threads - nxt
        if rem < need:
            return
        if rem > need:
            for val in range(nxt):
                cur[idx] = val
                _rec(idx + 1, nxt)
        if nxt < num_threads:
            cur[idx] = nxt
            _rec(idx + 1, nxt + 1)

    _rec(0, 0)
    return tuple(out)


def solve_interference_tolerant_wheel(
    active_threads: Sequence[int],
    steal_period: Optional[int] = None,
    max_len: int = 8,
) -> InterferenceWheelSolution:
    """Exhaustively search valid TDM wheels (length `<= max_len`) to minimize:
        `(worst_surviving_gap, nominal_max_gap, len)`

    Tie-breaks (strictly after the primary 3-tuple objective) prefer larger `nominal_min_gap`
    (for pipeline hazard-free `d_min >= 3`), canonical leading prefix `active_threads`
    (selecting `[0,1,2,3,1,0,3,2]` over its cyclic shift `[0,1,2,0,3,2,1,3]`), and
    lexicographic order.

    Key results:
      - `active_threads=[0,1,2,3], steal_period=None` -> `[0,1,2,3]` `(worst=4, nominal=4, len=4)`
      - `active_threads=[0,1,2,3], steal_period=4`    -> `[0,1,2,3,1,0,3,2]` `(worst=8, nominal=5, len=8)`
        whereas `[0,1,2,3]` starves (`worst=inf`).
    """
    tids = tuple(sorted({_validate_nonneg_int_strict(t, "active thread id") for t in active_threads}))
    if not tids:
        raise ValueError("active_threads must be non-empty")
    max_len = _validate_positive_int_strict(max_len, "max_len")
    if max_len > 8:
        raise ValueError(f"max_len ({max_len}) exceeds BRAAVOS hardware TDM wheel limit of 8")
    if len(tids) > max_len:
        raise ValueError(f"active_threads count ({len(tids)}) exceeds max_len ({max_len})")
    if steal_period is not None:
        steal_period = _validate_positive_int_strict(steal_period, "steal_period")

    k = len(tids)
    best_key: Optional[Tuple[float, int, int, int, int, Tuple[int, ...]]] = None
    best_analysis: Optional[WheelStealAnalysis] = None
    evaluated = 0

    for L in range(k, max_len + 1):
        for rg in _restricted_growth_wheels(k, L):
            wheel_cand = tuple(tids[idx] for idx in rg)
            evaluated += 1
            analysis = analyze_wheel_under_code_steals(
                wheel_cand,
                steal_period,
                active_threads=tids,
            )
            if analysis.starved or analysis.worst_surviving_gap is None or analysis.nominal_worst_gap is None:
                continue
            nom_min = min(analysis.nominal_min_gap.values())
            prefix_rank = 0 if wheel_cand[:k] == tids else 1
            key = (
                float(analysis.worst_surviving_gap),
                int(analysis.nominal_worst_gap),
                L,
                -nom_min,
                prefix_rank,
                wheel_cand,
            )
            if best_key is None or key < best_key:
                best_key = key
                best_analysis = analysis

    if best_key is None or best_analysis is None:
        return InterferenceWheelSolution(
            wheel=None,
            active_threads=tids,
            steal_period=steal_period,
            max_len=max_len,
            feasible=False,
            worst_surviving_gap=None,
            worst_surviving_gap_float=math.inf,
            nominal_max_gap=None,
            nominal_min_gap=None,
            length=None,
            objective=(math.inf, math.inf, max_len),
            analysis=None,
            candidates_evaluated=evaluated,
        )

    assert best_analysis.worst_surviving_gap is not None
    assert best_analysis.nominal_worst_gap is not None
    nom_min = min(best_analysis.nominal_min_gap.values())
    w_list = list(best_analysis.wheel)
    return InterferenceWheelSolution(
        wheel=w_list,
        active_threads=tids,
        steal_period=steal_period,
        max_len=max_len,
        feasible=True,
        worst_surviving_gap=best_analysis.worst_surviving_gap,
        worst_surviving_gap_float=float(best_analysis.worst_surviving_gap),
        nominal_max_gap=best_analysis.nominal_worst_gap,
        nominal_min_gap=nom_min,
        length=len(w_list),
        objective=(
            float(best_analysis.worst_surviving_gap),
            float(best_analysis.nominal_worst_gap),
            len(w_list),
        ),
        analysis=best_analysis,
        candidates_evaluated=evaluated,
    )


# =============================================================================
# Cumulative 8-Bit Fractional-Remainder Pulse Scheduler & Prefix Verifier
# =============================================================================
@dataclass(frozen=True)
class PulseEdge:
    """One scheduled rising or falling edge on the discrete single-edge clock grid."""

    symbol_index: int
    edge_kind: str              # "rise", "fall", or "frame_end"
    bit_value: Optional[int]
    ideal_ns: float
    actual_clk: int
    actual_ns: float
    error_ns: float


@dataclass(frozen=True)
class PulseSegment:
    """One contiguous logic-level pulse segment quantized in system clocks."""

    symbol_index: int
    bit_value: int
    level: int                  # 1 (high) or 0 (low)
    clks: int
    ideal_ns: float
    actual_ns: float
    remainder_after: int        # 8-bit fractional remainder [0..255] after this segment


@dataclass(frozen=True)
class PulseScheduleResult:
    """Complete quantized waveform schedule for a concrete binary frame."""

    mode: str                   # "cumulative_q8" or "independent_round"
    bits: Tuple[int, ...]
    segments: Tuple[PulseSegment, ...]
    edges: Tuple[PulseEdge, ...]
    total_clks: int
    total_actual_ns: float
    total_ideal_ns: float
    strictly_ordered: bool
    max_abs_edge_err_ns: float
    max_abs_pulse_err_ns: float
    final_edge_drift_ns: float
    final_remainder: int

    def to_dict(self) -> Dict[str, Any]:
        return {
            "mode": self.mode,
            "frame_len": len(self.bits),
            "total_clks": self.total_clks,
            "total_actual_ns": round(self.total_actual_ns, 4),
            "total_ideal_ns": round(self.total_ideal_ns, 4),
            "strictly_ordered": self.strictly_ordered,
            "max_abs_edge_err_ns": round(self.max_abs_edge_err_ns, 4),
            "max_abs_pulse_err_ns": round(self.max_abs_pulse_err_ns, 4),
            "final_edge_drift_ns": round(self.final_edge_drift_ns, 4),
            "final_remainder": self.final_remainder,
        }


@dataclass(frozen=True)
class PulsePrefixCertificate:
    """Formal O(L^2) prefix-state certificate covering all 2^L binary frames of length L."""

    mode: str                   # "cumulative_q8" or "independent_round"
    certified: bool
    frame_len: int
    states_checked: int         # (L+1)*(L+2)//2 covering all (i, j) prefix 1-bit counts
    transitions_checked: int    # L*(L+1) covering both b=0 and b=1 from every (i<L, j)
    strictly_ordered: bool
    order_violations: int
    commutativity_verified: bool
    clock_hz: float
    grid_ns: float
    min_feature_ns: float
    err_ratio_limit: float
    edge_err_limit_ns: float
    nominal_max_edge_err_ns: float
    duty_margins: Tuple[float, ...]
    max_edge_err_by_duty: Dict[str, float]
    max_clk_duty_edge_err_ns: float
    max_feature_duty_edge_err_ns: float
    global_worst_edge_err_ns: float
    global_worst_err_ratio: float
    worst_state_info: Dict[str, Any]
    reason: str

    def to_dict(self) -> Dict[str, Any]:
        return {
            "mode": self.mode,
            "certified": self.certified,
            "frame_len": self.frame_len,
            "states_checked": self.states_checked,
            "transitions_checked": self.transitions_checked,
            "strictly_ordered": self.strictly_ordered,
            "order_violations": self.order_violations,
            "commutativity_verified": self.commutativity_verified,
            "clock_hz": self.clock_hz,
            "grid_ns": round(self.grid_ns, 6),
            "min_feature_ns": round(self.min_feature_ns, 4),
            "err_ratio_limit": self.err_ratio_limit,
            "edge_err_limit_ns": round(self.edge_err_limit_ns, 4),
            "nominal_max_edge_err_ns": round(self.nominal_max_edge_err_ns, 4),
            "duty_margins": list(self.duty_margins),
            "max_edge_err_by_duty": {
                k: round(v, 4) for k, v in self.max_edge_err_by_duty.items()
            },
            "max_clk_duty_edge_err_ns": round(self.max_clk_duty_edge_err_ns, 4),
            "max_feature_duty_edge_err_ns": round(self.max_feature_duty_edge_err_ns, 4),
            "global_worst_edge_err_ns": round(self.global_worst_edge_err_ns, 4),
            "global_worst_err_ratio": round(self.global_worst_err_ratio, 6),
            "worst_state_info": dict(self.worst_state_info),
            "reason": self.reason,
        }


class CumulativePulseScheduler:
    """Cumulative 8-bit fractional-remainder pulse scheduler for PWM & PPM protocols.

    Schedules arbitrary unlike duration pairs `(t0_hi_ns, t0_lo_ns)` and
    `(t1_hi_ns, t1_lo_ns)` on the BRAAVOS 60 MHz (`16.667 ns`) single-edge grid by
    quantizing durations in unsigned Q.8 fixed point (`1 clk = 256 sub-ticks`,
    `0.0651 ns/LSB`) and carrying the 8-bit fractional remainder across both
    intra-symbol edges and inter-symbol boundaries.

    Because Q.8 cumulative addition is commutative across symbol order, the entire
    exponential `2^L` bitstring space collapses to `(L+1)(L+2)/2` prefix states
    `(i, j)` (`i` total bits emitted, `j` of which are `1`-bits), enabling an exact
    formal certificate via `certify_cumulative_pulse_schedule()`.
    """

    def __init__(
        self,
        t0_hi_ns: float,
        t0_lo_ns: float,
        t1_hi_ns: float,
        t1_lo_ns: float,
        *,
        clock_hz: float = 60_000_000.0,
        grid_clks: int = 1,
        frac_bits: int = 8,
        init_rem: Optional[int] = None,
    ) -> None:
        self.t0_hi_ns = _validate_positive_finite_float_strict(t0_hi_ns, "t0_hi_ns")
        self.t0_lo_ns = _validate_positive_finite_float_strict(t0_lo_ns, "t0_lo_ns")
        self.t1_hi_ns = _validate_positive_finite_float_strict(t1_hi_ns, "t1_hi_ns")
        self.t1_lo_ns = _validate_positive_finite_float_strict(t1_lo_ns, "t1_lo_ns")
        self.clock_hz = _validate_positive_finite_float_strict(clock_hz, "clock_hz")
        self.grid_clks = _validate_positive_int_strict(grid_clks, "grid_clks")
        self.frac_bits = _validate_positive_int_strict(frac_bits, "frac_bits")
        if self.frac_bits > 16:
            raise ValueError(f"frac_bits must be in [1, 16], got {self.frac_bits}")

        self.scale = 1 << self.frac_bits
        self.mask = self.scale - 1
        if init_rem is None:
            self.init_rem = self.scale >> 1
        else:
            rem_i = _validate_nonneg_int_strict(init_rem, "init_rem")
            if rem_i >= self.scale:
                raise ValueError(f"init_rem ({rem_i}) must be < {self.scale}")
            self.init_rem = rem_i

        self.dt_ns = (float(self.grid_clks) * 1e9) / self.clock_hz
        self.t0_tot_ns = self.t0_hi_ns + self.t0_lo_ns
        self.t1_tot_ns = self.t1_hi_ns + self.t1_lo_ns
        self.min_feature_ns = min(self.t0_hi_ns, self.t0_lo_ns, self.t1_hi_ns, self.t1_lo_ns)

        # Period-preserving Q.8 quantization: guarantees symbol period error <= 0.5/256 clks
        fp0_tot = max(2, int(round((self.t0_tot_ns / self.dt_ns) * self.scale)))
        fp0_hi = max(1, int(round((self.t0_hi_ns / self.dt_ns) * self.scale)))
        fp0_lo = fp0_tot - fp0_hi
        if fp0_lo < 1:
            fp0_lo = max(1, int(round((self.t0_lo_ns / self.dt_ns) * self.scale)))
            fp0_tot = fp0_hi + fp0_lo

        fp1_tot = max(2, int(round((self.t1_tot_ns / self.dt_ns) * self.scale)))
        fp1_hi = max(1, int(round((self.t1_hi_ns / self.dt_ns) * self.scale)))
        fp1_lo = fp1_tot - fp1_hi
        if fp1_lo < 1:
            fp1_lo = max(1, int(round((self.t1_lo_ns / self.dt_ns) * self.scale)))
            fp1_tot = fp1_hi + fp1_lo

        self.fp0_hi = fp0_hi
        self.fp0_lo = fp0_lo
        self.fp0_tot = fp0_tot
        self.fp1_hi = fp1_hi
        self.fp1_lo = fp1_lo
        self.fp1_tot = fp1_tot

        # Independent interval rounding baseline ticks (minimum 1 grid step per phase)
        self.ind0_hi = max(1, int(round(self.t0_hi_ns / self.dt_ns)))
        self.ind0_lo = max(1, int(round(self.t0_lo_ns / self.dt_ns)))
        self.ind1_hi = max(1, int(round(self.t1_hi_ns / self.dt_ns)))
        self.ind1_lo = max(1, int(round(self.t1_lo_ns / self.dt_ns)))

    @property
    def coding_kind(self) -> str:
        if abs(self.t0_tot_ns - self.t1_tot_ns) <= 1e-6:
            return "pwm"
        if abs(self.t0_hi_ns - self.t1_hi_ns) <= 1e-6 or abs(self.t0_lo_ns - self.t1_lo_ns) <= 1e-6:
            return "ppm"
        return "asymmetric_pulse"

    def _validate_bits(self, bits: Sequence[int]) -> Tuple[int, ...]:
        out: List[int] = []
        for idx, b in enumerate(bits):
            if isinstance(b, bool):
                out.append(1 if b else 0)
            elif isinstance(b, int) and b in (0, 1):
                out.append(b)
            else:
                raise ValueError(f"bits[{idx}] must be 0 or 1, got {b!r}")
        return tuple(out)

    def schedule_bits(self, bits: Sequence[int]) -> PulseScheduleResult:
        """Schedule `bits` using cumulative 8-bit fractional-remainder carry."""
        bit_t = self._validate_bits(bits)
        rem = self.init_rem
        cur_tick = 0
        ideal_ns = 0.0
        segments: List[PulseSegment] = []
        edges: List[PulseEdge] = []
        strictly_ordered = True
        max_edge_err = 0.0
        max_pulse_err = 0.0

        for idx, b in enumerate(bit_t):
            rise_ns = cur_tick * self.dt_ns
            rise_err = rise_ns - ideal_ns
            if abs(rise_err) > max_edge_err:
                max_edge_err = abs(rise_err)
            edges.append(
                PulseEdge(
                    symbol_index=idx,
                    edge_kind="rise",
                    bit_value=b,
                    ideal_ns=ideal_ns,
                    actual_clk=cur_tick * self.grid_clks,
                    actual_ns=rise_ns,
                    error_ns=rise_err,
                )
            )

            fp_hi, fp_lo, t_hi, t_lo = (
                (self.fp1_hi, self.fp1_lo, self.t1_hi_ns, self.t1_lo_ns)
                if b == 1
                else (self.fp0_hi, self.fp0_lo, self.t0_hi_ns, self.t0_lo_ns)
            )

            acc_hi = rem + fp_hi
            q_hi = acc_hi >> self.frac_bits
            rem = acc_hi & self.mask
            if q_hi < 1:
                strictly_ordered = False
            hi_actual_ns = q_hi * self.dt_ns
            if abs(hi_actual_ns - t_hi) > max_pulse_err:
                max_pulse_err = abs(hi_actual_ns - t_hi)
            segments.append(
                PulseSegment(
                    symbol_index=idx,
                    bit_value=b,
                    level=1,
                    clks=q_hi * self.grid_clks,
                    ideal_ns=t_hi,
                    actual_ns=hi_actual_ns,
                    remainder_after=rem,
                )
            )

            cur_tick += q_hi
            ideal_ns += t_hi
            fall_ns = cur_tick * self.dt_ns
            fall_err = fall_ns - ideal_ns
            if abs(fall_err) > max_edge_err:
                max_edge_err = abs(fall_err)
            edges.append(
                PulseEdge(
                    symbol_index=idx,
                    edge_kind="fall",
                    bit_value=b,
                    ideal_ns=ideal_ns,
                    actual_clk=cur_tick * self.grid_clks,
                    actual_ns=fall_ns,
                    error_ns=fall_err,
                )
            )

            acc_lo = rem + fp_lo
            q_lo = acc_lo >> self.frac_bits
            rem = acc_lo & self.mask
            if q_lo < 1:
                strictly_ordered = False
            lo_actual_ns = q_lo * self.dt_ns
            if abs(lo_actual_ns - t_lo) > max_pulse_err:
                max_pulse_err = abs(lo_actual_ns - t_lo)
            segments.append(
                PulseSegment(
                    symbol_index=idx,
                    bit_value=b,
                    level=0,
                    clks=q_lo * self.grid_clks,
                    ideal_ns=t_lo,
                    actual_ns=lo_actual_ns,
                    remainder_after=rem,
                )
            )

            cur_tick += q_lo
            ideal_ns += t_lo

        end_ns = cur_tick * self.dt_ns
        end_err = end_ns - ideal_ns
        if abs(end_err) > max_edge_err:
            max_edge_err = abs(end_err)
        edges.append(
            PulseEdge(
                symbol_index=len(bit_t),
                edge_kind="frame_end",
                bit_value=None,
                ideal_ns=ideal_ns,
                actual_clk=cur_tick * self.grid_clks,
                actual_ns=end_ns,
                error_ns=end_err,
            )
        )

        return PulseScheduleResult(
            mode="cumulative_q8",
            bits=bit_t,
            segments=tuple(segments),
            edges=tuple(edges),
            total_clks=cur_tick * self.grid_clks,
            total_actual_ns=end_ns,
            total_ideal_ns=ideal_ns,
            strictly_ordered=strictly_ordered,
            max_abs_edge_err_ns=max_edge_err,
            max_abs_pulse_err_ns=max_pulse_err,
            final_edge_drift_ns=end_err,
            final_remainder=rem,
        )

    def schedule_bits_independent(self, bits: Sequence[int]) -> PulseScheduleResult:
        """Schedule `bits` using naive independent interval rounding (comparison baseline)."""
        bit_t = self._validate_bits(bits)
        cur_tick = 0
        ideal_ns = 0.0
        segments: List[PulseSegment] = []
        edges: List[PulseEdge] = []
        strictly_ordered = True
        max_edge_err = 0.0
        max_pulse_err = 0.0

        for idx, b in enumerate(bit_t):
            rise_ns = cur_tick * self.dt_ns
            rise_err = rise_ns - ideal_ns
            if abs(rise_err) > max_edge_err:
                max_edge_err = abs(rise_err)
            edges.append(
                PulseEdge(
                    symbol_index=idx,
                    edge_kind="rise",
                    bit_value=b,
                    ideal_ns=ideal_ns,
                    actual_clk=cur_tick * self.grid_clks,
                    actual_ns=rise_ns,
                    error_ns=rise_err,
                )
            )

            q_hi, q_lo, t_hi, t_lo = (
                (self.ind1_hi, self.ind1_lo, self.t1_hi_ns, self.t1_lo_ns)
                if b == 1
                else (self.ind0_hi, self.ind0_lo, self.t0_hi_ns, self.t0_lo_ns)
            )
            if q_hi < 1 or q_lo < 1:
                strictly_ordered = False

            hi_actual_ns = q_hi * self.dt_ns
            if abs(hi_actual_ns - t_hi) > max_pulse_err:
                max_pulse_err = abs(hi_actual_ns - t_hi)
            segments.append(
                PulseSegment(
                    symbol_index=idx,
                    bit_value=b,
                    level=1,
                    clks=q_hi * self.grid_clks,
                    ideal_ns=t_hi,
                    actual_ns=hi_actual_ns,
                    remainder_after=0,
                )
            )

            cur_tick += q_hi
            ideal_ns += t_hi
            fall_ns = cur_tick * self.dt_ns
            fall_err = fall_ns - ideal_ns
            if abs(fall_err) > max_edge_err:
                max_edge_err = abs(fall_err)
            edges.append(
                PulseEdge(
                    symbol_index=idx,
                    edge_kind="fall",
                    bit_value=b,
                    ideal_ns=ideal_ns,
                    actual_clk=cur_tick * self.grid_clks,
                    actual_ns=fall_ns,
                    error_ns=fall_err,
                )
            )

            lo_actual_ns = q_lo * self.dt_ns
            if abs(lo_actual_ns - t_lo) > max_pulse_err:
                max_pulse_err = abs(lo_actual_ns - t_lo)
            segments.append(
                PulseSegment(
                    symbol_index=idx,
                    bit_value=b,
                    level=0,
                    clks=q_lo * self.grid_clks,
                    ideal_ns=t_lo,
                    actual_ns=lo_actual_ns,
                    remainder_after=0,
                )
            )

            cur_tick += q_lo
            ideal_ns += t_lo

        end_ns = cur_tick * self.dt_ns
        end_err = end_ns - ideal_ns
        if abs(end_err) > max_edge_err:
            max_edge_err = abs(end_err)
        edges.append(
            PulseEdge(
                symbol_index=len(bit_t),
                edge_kind="frame_end",
                bit_value=None,
                ideal_ns=ideal_ns,
                actual_clk=cur_tick * self.grid_clks,
                actual_ns=end_ns,
                error_ns=end_err,
            )
        )

        return PulseScheduleResult(
            mode="independent_round",
            bits=bit_t,
            segments=tuple(segments),
            edges=tuple(edges),
            total_clks=cur_tick * self.grid_clks,
            total_actual_ns=end_ns,
            total_ideal_ns=ideal_ns,
            strictly_ordered=strictly_ordered,
            max_abs_edge_err_ns=max_edge_err,
            max_abs_pulse_err_ns=max_pulse_err,
            final_edge_drift_ns=end_err,
            final_remainder=0,
        )

    def certify(
        self,
        frame_len: int,
        *,
        err_ratio_limit: float = 0.4,
        duty_margins: Sequence[float] = (0.45, 0.50, 0.55),
    ) -> PulsePrefixCertificate:
        """Formally certify all `(i, j)` prefix states up to `frame_len`."""
        return certify_cumulative_pulse_schedule(
            self,
            frame_len,
            err_ratio_limit=err_ratio_limit,
            duty_margins=duty_margins,
        )

    def emit_bproto(
        self,
        bits: Sequence[int],
        *,
        protocol_name: str = "CUMULATIVE_PULSE",
        pin_name: str = "sig",
        uio_idx: int = 0,
        trailing_mark_clks: int = 1,
        use_independent: bool = False,
    ) -> str:
        """Emit a compilable `.bproto` program on the 60 MHz single-edge grid (`wheel = [0]`).

        When `trailing_mark_clks > 0`, appends a final rising marker pulse after the last
        symbol's low interval so the final frame-end rising edge is directly observable on
        a hardware wire pin trace.
        """
        sched = (
            self.schedule_bits_independent(bits)
            if use_independent
            else self.schedule_bits(bits)
        )
        if not sched.strictly_ordered:
            raise TimingError(
                f"cannot emit .bproto for non-strictly-ordered pulse schedule (min segment < 1 clk)"
            )
        clock_mhz = self.clock_hz / 1e6
        lines = [
            f"protocol {protocol_name} {{",
            f"    clock {clock_mhz:g} MHz;",
            "    wheel = [0];",
            "    pins {",
            f"        {pin_name}: uio[{uio_idx}] push_pull init=0;",
            "    }",
            "    thread pulse_tx [mode=tx] {",
        ]
        for seg in sched.segments:
            lines.append(f"        pulse {pin_name}={seg.level} for {seg.clks} clks;")
        if trailing_mark_clks > 0:
            lines.append(f"        pulse {pin_name}=1 for {trailing_mark_clks} clks;")
        lines.extend(
            [
                f"        drive {pin_name}=0;",
                "        halt;",
                "    }",
                "}",
            ]
        )
        return "\n".join(lines) + "\n"


def certify_cumulative_pulse_schedule(
    scheduler: CumulativePulseScheduler,
    frame_len: int,
    *,
    err_ratio_limit: float = 0.4,
    duty_margins: Sequence[float] = (0.45, 0.50, 0.55),
) -> PulsePrefixCertificate:
    """Formal prefix-state certificate verifier for `CumulativePulseScheduler`.

    Exploits commutativity of Q.8 cumulative remainder addition to exhaustively check
    ALL `(i, j)` prefix counts (`0 <= j <= i <= L`, where `j` is the count of `1`-bits
    in the first `i` symbols), certifying all `2^L` possible frames in `O(L^2)` time:
      1. Exact commutativity of `(C_rise, rem_rise)` across both `b=0` and `b=1` transitions.
      2. Strict edge ordering (`q_hi >= 1` and `q_lo >= 1`, so `t_rise < t_fall < t_next`).
      3. Global worst-case edge error `<= err_ratio_limit * min_feature_ns` (`0.4 * min_feature`)
         across BOTH nominal (`50%`) AND `45%–55%` duty/jitter margins (evaluating both
         clock-duty edge skew `(duty - 0.5) * T_clk` and pulse-edge duty/jitter shift
         `(duty - 0.5) * min_feature`).
    """
    L = _validate_positive_int_strict(frame_len, "frame_len")
    err_ratio_limit = _validate_positive_finite_float_strict(err_ratio_limit, "err_ratio_limit")
    duty_t = tuple(float(d) for d in duty_margins)
    if not duty_t:
        raise ValueError("duty_margins must be non-empty")
    for d in duty_t:
        if not math.isfinite(d) or not (0.0 < d < 1.0):
            raise ValueError(f"duty margin must be in (0, 1), got {d!r}")

    dt_ns = scheduler.dt_ns
    min_feat = scheduler.min_feature_ns
    err_limit_ns = err_ratio_limit * min_feat
    fb = scheduler.frac_bits
    mask = scheduler.mask
    init_rem = scheduler.init_rem

    states_checked = 0
    transitions_checked = 0
    order_violations = 0
    commutativity_ok = True

    nominal_max_err = 0.0
    max_clk_duty_err = 0.0
    max_feat_duty_err = 0.0
    max_by_duty: Dict[str, float] = {f"{d:.2f}": 0.0 for d in duty_t}
    worst_state_info: Dict[str, Any] = {}
    global_worst_err = 0.0

    def _record_edge(err_ns: float, edge_kind: str, i_cnt: int, j_cnt: int, bit_val: Optional[int]) -> None:
        nonlocal nominal_max_err, max_clk_duty_err, max_feat_duty_err, global_worst_err, worst_state_info
        abs_nom = abs(err_ns)
        if abs_nom > nominal_max_err:
            nominal_max_err = abs_nom
        for d in duty_t:
            delta = d - 0.50
            clk_err = abs(err_ns + (delta * dt_ns if edge_kind == "fall" else 0.0))
            feat_err = abs(err_ns + delta * min_feat)
            d_worst = max(abs_nom, clk_err, feat_err)
            d_key = f"{d:.2f}"
            if d_worst > max_by_duty[d_key]:
                max_by_duty[d_key] = d_worst
            if clk_err > max_clk_duty_err:
                max_clk_duty_err = clk_err
            if feat_err > max_feat_duty_err:
                max_feat_duty_err = feat_err
            if d_worst > global_worst_err:
                global_worst_err = d_worst
                worst_state_info = {
                    "i": i_cnt,
                    "j": j_cnt,
                    "bit": bit_val,
                    "edge_kind": edge_kind,
                    "duty": d,
                    "nominal_err_ns": round(err_ns, 4),
                    "worst_margin_err_ns": round(d_worst, 4),
                }

    for i in range(L + 1):
        for j in range(i + 1):
            states_checked += 1
            n0 = i - j
            n1 = j
            s_rise = n0 * scheduler.fp0_tot + n1 * scheduler.fp1_tot + init_rem
            c_rise = s_rise >> fb
            rem_rise = s_rise & mask
            t_rise_ideal = n0 * scheduler.t0_tot_ns + n1 * scheduler.t1_tot_ns
            rise_err = c_rise * dt_ns - t_rise_ideal
            _record_edge(rise_err, "frame_end" if i == L else "rise", i, j, None)

            if i == L:
                continue

            for b in (0, 1):
                transitions_checked += 1
                fp_hi, fp_lo, t_hi = (
                    (scheduler.fp1_hi, scheduler.fp1_lo, scheduler.t1_hi_ns)
                    if b == 1
                    else (scheduler.fp0_hi, scheduler.fp0_lo, scheduler.t0_hi_ns)
                )
                acc_hi = rem_rise + fp_hi
                q_hi = acc_hi >> fb
                rem_fall = acc_hi & mask
                c_fall = c_rise + q_hi

                acc_lo = rem_fall + fp_lo
                q_lo = acc_lo >> fb
                rem_next = acc_lo & mask
                c_next = c_fall + q_lo

                if q_hi < 1 or q_lo < 1 or not (c_rise < c_fall < c_next):
                    order_violations += 1

                # Verify exact commutativity against closed-form state (i+1, j+b)
                n0_nxt = (i + 1) - (j + b)
                n1_nxt = j + b
                s_next_ref = n0_nxt * scheduler.fp0_tot + n1_nxt * scheduler.fp1_tot + init_rem
                if c_next != (s_next_ref >> fb) or rem_next != (s_next_ref & mask):
                    commutativity_ok = False

                fall_err = c_fall * dt_ns - (t_rise_ideal + t_hi)
                _record_edge(fall_err, "fall", i, j, b)

    strictly_ordered = order_violations == 0
    global_ratio = global_worst_err / min_feat if min_feat > 0 else math.inf
    certified = (
        strictly_ordered
        and commutativity_ok
        and (global_worst_err <= err_limit_ns + 1e-9)
    )
    if certified:
        reason = (
            f"CERTIFIED: {states_checked} prefix states ({transitions_checked} transitions) "
            f"covering 2^{L} frames; strictly ordered, worst edge error "
            f"{global_worst_err:.3f} ns <= {err_limit_ns:.3f} ns "
            f"({global_ratio:.4f} <= {err_ratio_limit:.2f} * min_feature)"
        )
    else:
        reasons: List[str] = []
        if not strictly_ordered:
            reasons.append(f"{order_violations} edge-order violation(s)")
        if not commutativity_ok:
            reasons.append("prefix-state commutativity mismatch")
        if global_worst_err > err_limit_ns + 1e-9:
            reasons.append(
                f"worst edge error {global_worst_err:.3f} ns > limit {err_limit_ns:.3f} ns "
                f"({global_ratio:.4f} > {err_ratio_limit:.2f} * min_feature)"
            )
        reason = "REJECTED: " + "; ".join(reasons)

    return PulsePrefixCertificate(
        mode="cumulative_q8",
        certified=certified,
        frame_len=L,
        states_checked=states_checked,
        transitions_checked=transitions_checked,
        strictly_ordered=strictly_ordered,
        order_violations=order_violations,
        commutativity_verified=commutativity_ok,
        clock_hz=scheduler.clock_hz,
        grid_ns=dt_ns,
        min_feature_ns=min_feat,
        err_ratio_limit=err_ratio_limit,
        edge_err_limit_ns=err_limit_ns,
        nominal_max_edge_err_ns=nominal_max_err,
        duty_margins=duty_t,
        max_edge_err_by_duty=max_by_duty,
        max_clk_duty_edge_err_ns=max_clk_duty_err,
        max_feature_duty_edge_err_ns=max_feat_duty_err,
        global_worst_edge_err_ns=global_worst_err,
        global_worst_err_ratio=global_ratio,
        worst_state_info=worst_state_info,
        reason=reason,
    )


def certify_independent_pulse_schedule(
    scheduler: CumulativePulseScheduler,
    frame_len: int,
    *,
    err_ratio_limit: float = 0.4,
    duty_margins: Sequence[float] = (0.45, 0.50, 0.55),
) -> PulsePrefixCertificate:
    """Exact O(L^2) prefix-state evaluator for naive independent interval rounding.

    Provides an exact apples-to-apples formal baseline against
    `certify_cumulative_pulse_schedule()` across all `(i, j)` prefix states and
    nominal + `45%–55%` duty/jitter margins.
    """
    L = _validate_positive_int_strict(frame_len, "frame_len")
    err_ratio_limit = _validate_positive_finite_float_strict(err_ratio_limit, "err_ratio_limit")
    duty_t = tuple(float(d) for d in duty_margins)
    if not duty_t:
        raise ValueError("duty_margins must be non-empty")

    dt_ns = scheduler.dt_ns
    min_feat = scheduler.min_feature_ns
    err_limit_ns = err_ratio_limit * min_feat
    q0_tot = scheduler.ind0_hi + scheduler.ind0_lo
    q1_tot = scheduler.ind1_hi + scheduler.ind1_lo

    states_checked = 0
    transitions_checked = 0
    order_violations = 0
    nominal_max_err = 0.0
    max_clk_duty_err = 0.0
    max_feat_duty_err = 0.0
    max_by_duty: Dict[str, float] = {f"{d:.2f}": 0.0 for d in duty_t}
    worst_state_info: Dict[str, Any] = {}
    global_worst_err = 0.0

    def _record_edge(err_ns: float, edge_kind: str, i_cnt: int, j_cnt: int, bit_val: Optional[int]) -> None:
        nonlocal nominal_max_err, max_clk_duty_err, max_feat_duty_err, global_worst_err, worst_state_info
        abs_nom = abs(err_ns)
        if abs_nom > nominal_max_err:
            nominal_max_err = abs_nom
        for d in duty_t:
            delta = d - 0.50
            clk_err = abs(err_ns + (delta * dt_ns if edge_kind == "fall" else 0.0))
            feat_err = abs(err_ns + delta * min_feat)
            d_worst = max(abs_nom, clk_err, feat_err)
            d_key = f"{d:.2f}"
            if d_worst > max_by_duty[d_key]:
                max_by_duty[d_key] = d_worst
            if clk_err > max_clk_duty_err:
                max_clk_duty_err = clk_err
            if feat_err > max_feat_duty_err:
                max_feat_duty_err = feat_err
            if d_worst > global_worst_err:
                global_worst_err = d_worst
                worst_state_info = {
                    "i": i_cnt,
                    "j": j_cnt,
                    "bit": bit_val,
                    "edge_kind": edge_kind,
                    "duty": d,
                    "nominal_err_ns": round(err_ns, 4),
                    "worst_margin_err_ns": round(d_worst, 4),
                }

    for i in range(L + 1):
        for j in range(i + 1):
            states_checked += 1
            n0 = i - j
            n1 = j
            c_rise = n0 * q0_tot + n1 * q1_tot
            t_rise_ideal = n0 * scheduler.t0_tot_ns + n1 * scheduler.t1_tot_ns
            rise_err = c_rise * dt_ns - t_rise_ideal
            _record_edge(rise_err, "frame_end" if i == L else "rise", i, j, None)

            if i == L:
                continue

            for b in (0, 1):
                transitions_checked += 1
                q_hi, q_lo, t_hi = (
                    (scheduler.ind1_hi, scheduler.ind1_lo, scheduler.t1_hi_ns)
                    if b == 1
                    else (scheduler.ind0_hi, scheduler.ind0_lo, scheduler.t0_hi_ns)
                )
                if q_hi < 1 or q_lo < 1:
                    order_violations += 1
                c_fall = c_rise + q_hi
                fall_err = c_fall * dt_ns - (t_rise_ideal + t_hi)
                _record_edge(fall_err, "fall", i, j, b)

    strictly_ordered = order_violations == 0
    global_ratio = global_worst_err / min_feat if min_feat > 0 else math.inf
    certified = strictly_ordered and (global_worst_err <= err_limit_ns + 1e-9)
    reason = (
        f"CERTIFIED: worst edge error {global_worst_err:.3f} ns <= {err_limit_ns:.3f} ns"
        if certified
        else f"REJECTED: independent rounding drifted to {global_worst_err:.3f} ns > {err_limit_ns:.3f} ns ({global_ratio:.4f} * min_feature)"
    )
    return PulsePrefixCertificate(
        mode="independent_round",
        certified=certified,
        frame_len=L,
        states_checked=states_checked,
        transitions_checked=transitions_checked,
        strictly_ordered=strictly_ordered,
        order_violations=order_violations,
        commutativity_verified=True,
        clock_hz=scheduler.clock_hz,
        grid_ns=dt_ns,
        min_feature_ns=min_feat,
        err_ratio_limit=err_ratio_limit,
        edge_err_limit_ns=err_limit_ns,
        nominal_max_edge_err_ns=nominal_max_err,
        duty_margins=duty_t,
        max_edge_err_by_duty=max_by_duty,
        max_clk_duty_edge_err_ns=max_clk_duty_err,
        max_feature_duty_edge_err_ns=max_feat_duty_err,
        global_worst_edge_err_ns=global_worst_err,
        global_worst_err_ratio=global_ratio,
        worst_state_info=worst_state_info,
        reason=reason,
    )

