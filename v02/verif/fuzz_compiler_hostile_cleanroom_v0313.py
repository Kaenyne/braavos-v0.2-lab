#!/usr/bin/env python3
"""
Hostile Clean-Room Compiler & Unified Superoptimizer Fuzzer (v0.3.13).

Zero-shared-code clean-room differential verification across 3,000+ randomized
hostile test cases spanning 6 aggressive axes + 120 live frozen `5c15dbb` RTL
differential replays via `iverilog`/`vvp`:

  - Axis 1 (600 cases): Mixed-Gap & Non-Uniform Wheels (`L=3..8`, `d_min < 3 <= d_max`,
    `div=0..7`) — `delay N ticks/slots/ns`, `at_rate`, `repeat N`, `pulse`, `drive`, `release`
    verified on `CleanRoomBarrelSim` across ALL start phases `0..L-1`.
  - Axis 2 (600 cases): Cross-Slot I/O Ordering, OE/Hi-Z & Modifier Torture — `pull`,
    `drive` (lanes 0..3), `release`, `shift_out` (`inv`, `peek`, `inv peek`, `crc`),
    `shift_in`, `pulse`, `delay 1 slots`, `open_drain`, `if/else` joins.
  - Axis 3 (600 cases): `rate_start`/`rate_end` Boundaries + Nested `repeat` +
    Turbo `d_min=1` `ex_rpt_1inst_flush` + `startup_align.align_entry_phase`.
  - Axis 4 (600 cases): Full `--superopt`, `--abs-edge`, `--adv-superopt`, `--uart-abs-edge`
    Equivalence + Wire-Timing across NRZ, SPI, Manchester (IEEE & Thomas), PWM, PPM,
    I2C OD, 1-Wire OD, and multi-thread bundles.
  - Axis 5 (400 cases): `adv_superopt.py` (`synthesize_adversarial_rx/tx`,
    `synthesize_spi_target_rx`, `synthesize_joint_4thread_bundle` for `v0.3` and `v0.4`).
  - Axis 6 (120+ live RTL replays): Stratified programs spanning Axes 1-5 replayed on
    live unmodified `5c15dbb` RTL (`braavos_v02_top.v`), checking cycle-for-cycle 0-clock
    exact match against `CleanRoomBarrelSim`, 0 X/Z leaks, and 0 OD violations.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import json
import math
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
import time
import traceback
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))
for _sub in (_V02_DIR / "spec", _V02_DIR / "sw"):
    if str(_sub) not in sys.path:
        sys.path.insert(0, str(_sub))

import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CleanRoomBarrelSim,
    CompiledProtocol,
    CompiledThread,
    CompilerError,
    LaneSpec,
    SuperoptConfig,
    compile_protocol,
    decode_word32,
    synthesize_adversarial_rx,
    synthesize_adversarial_tx,
    synthesize_joint_4thread_bundle,
    synthesize_spi_target_rx,
    wheel_gap_profile,
    wheel_positions,
)
from v02.compiler.startup_align import align_entry_phase  # noqa: E402

CLOCK_HZ = 60_000_000.0
PRIMARY_SEED = 0xF0220313
SECONDARY_SEED = 0x5EED2026

_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"


def _pin_lane(ct: CompiledThread, pin_name: str, default: int = 0) -> int:
    for ln, pname in ct.lane_map.items():
        if pname == pin_name:
            return int(ln)
    return default


# =============================================================================
# Clean-Room Helpers (Zero shared code with scheduler.py / timing_verifier.py)
# =============================================================================
def _sim_compiled_thread(
    ct: CompiledThread,
    wheel: Sequence[int],
    *,
    init_wheel_idx: int = 0,
    tx_fifo_init: Sequence[int] = (),
    ext_in_fn: Optional[Callable[[int], int]] = None,
    init_ext_in: int = 0xF,
    max_cycles: int = 2000,
    use_2ff_sync: bool = True,
) -> Any:
    od_mask = ct.lanecfg & 0xF
    init_out = (ct.lanecfg >> 4) & 0xF
    init_oe = (ct.lanecfg >> 8) & 0xF
    sim = CleanRoomBarrelSim(
        words32=ct.words32,
        wheel=wheel,
        tid=ct.tid,
        div=ct.div,
        shift=ct.shift,
        init_out=init_out,
        init_oe=init_oe,
        od_mask=od_mask,
        start_pc=ct.start_pc,
        init_wheel_idx=init_wheel_idx,
        init_ext_in=init_ext_in,
        tx_fifo_init=tx_fifo_init,
        use_2ff_sync=use_2ff_sync,
    )
    return sim.run(max_cycles=max_cycles, ext_in_fn=ext_in_fn)


def _lane_transitions(
    pin_changes: Sequence[Tuple[int, int, int]],
    lane: int,
) -> List[Tuple[int, int, int]]:
    """Return deduplicated `(clk, out_bit, oe_bit)` transitions on `lane`."""
    out: List[Tuple[int, int, int]] = []
    for clk, wout, woe in pin_changes:
        b = (wout >> lane) & 1
        e = (woe >> lane) & 1
        if not out or (out[-1][1], out[-1][2]) != (b, e):
            out.append((clk, b, e))
    return out


def _effective_wire_bit(out_bit: int, oe_bit: int, is_od: bool) -> int:
    """Pull-up wire level for OD (`oe=0` -> 1, `oe=1,out=0` -> 0) or push-pull."""
    if is_od:
        return 0 if (oe_bit == 1 and out_bit == 0) else 1
    return out_bit


def _random_mixed_gap_wheel(rng: random.Random, tid: int = 0) -> List[int]:
    """Generate a wheel of length 3..8 where `tid` has `d_min < 3 <= d_max`."""
    other_tids = [t for t in range(4) if t != tid]
    for _ in range(200):
        L = rng.randint(3, 8)
        # Need at least 2 occurrences of tid so we can have a short gap (<3) and a long gap (>=3)
        k = rng.randint(2, max(2, L - 2))
        if L == 3:
            # L=3 cannot have both d_min < 3 and d_max >= 3 unless k=1 (gap=3); allow L=4..8 for mixed
            L = rng.randint(4, 8)
            k = rng.randint(2, max(2, L - 2))
        pos = sorted(rng.sample(range(L), k))
        w = [rng.choice(other_tids) for _ in range(L)]
        for p in pos:
            w[p] = tid
        gaps = wheel_gap_profile(tuple(w), tid)
        if gaps and min(gaps) < 3 and max(gaps) >= 3:
            return w
    return [0, 0, 1, 2, 3]


def _random_any_wheel(rng: random.Random, active_tids: Sequence[int], min_len: int = 3, max_len: int = 8) -> List[int]:
    tids = list(active_tids)
    L = rng.randint(max(min_len, len(tids)), max_len)
    w = list(tids) + [rng.choice(range(4)) for _ in range(L - len(tids))]
    rng.shuffle(w)
    return w


def _count_slots_between(wheel: Sequence[int], tid: int, init_idx: int, c0: int, c1: int) -> int:
    """Count how many wheel slots belonging to `tid` occur in cycles `[c0, c1)`."""
    L = len(wheel)
    cnt = 0
    for c in range(c0, c1):
        if wheel[(init_idx + c) % L] == tid:
            cnt += 1
    return cnt


def _min_clks_for_k_slots(wheel: Sequence[int], tid: int, k: int) -> int:
    """Exact minimum clock span covering `k` consecutive gaps of `tid` on `wheel`."""
    if k <= 0:
        return 0
    gaps = wheel_gap_profile(tuple(wheel), tid)
    m = len(gaps)
    best = 10**9
    for start in range(m):
        s = 0
        for j in range(k):
            s += gaps[(start + j) % m]
        if s < best:
            best = s
    return best


def _max_clks_for_k_slots(wheel: Sequence[int], tid: int, k: int) -> int:
    if k <= 0:
        return 0
    gaps = wheel_gap_profile(tuple(wheel), tid)
    m = len(gaps)
    best = 0
    for start in range(m):
        s = 0
        for j in range(k):
            s += gaps[(start + j) % m]
        if s > best:
            best = s
    return best


# =============================================================================
# Axis 1: Mixed-Gap & Non-Uniform Wheels (`L=3..8`, `d_min < 3 <= d_max`, `div=0..7`)
# =============================================================================
def run_axis1(
    seeds: Sequence[int],
    cases_per_seed: int,
    rtl_pool: List[Dict[str, Any]],
) -> Dict[str, Any]:
    total = 0
    compiled_ok = 0
    rejected_clean = 0
    failures: List[Dict[str, Any]] = []
    subkind_counts: Dict[str, int] = {}

    for seed in seeds:
        rng = random.Random(seed ^ 0xA111)
        for idx in range(cases_per_seed):
            total += 1
            wheel = _random_mixed_gap_wheel(rng, tid=0)
            L = len(wheel)
            gaps = wheel_gap_profile(tuple(wheel), 0)
            d_min, d_max = min(gaps), max(gaps)
            div = rng.randint(0, 7)
            subkind = rng.choice(["delay_ns", "delay_slots", "delay_ticks", "pulse_ns", "repeat_at_rate", "od_delay_slots"])
            subkind_counts[subkind] = subkind_counts.get(subkind, 0) + 1
            w_str = ", ".join(str(x) for x in wheel)

            if subkind == "delay_ns":
                dur_ns = rng.randint(120, 2200)
                src = f"""
protocol A1_DLY_NS_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; }}
    thread t0 [mode=tx, div={div}] {{
        drive p0=1;
        delay {dur_ns} ns;
        drive p0=0;
        halt;
    }}
}}
"""
            elif subkind == "delay_slots":
                k_slots = rng.choice([rng.randint(1, 14), rng.randint(15, 45)])
                src = f"""
protocol A1_DLY_SLOTS_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; }}
    thread t0 [mode=tx, div={div}] {{
        drive p0=1;
        delay {k_slots} slots;
        drive p0=0;
        halt;
    }}
}}
"""
            elif subkind == "delay_ticks":
                k_ticks = rng.choice([rng.randint(1, 12), rng.randint(13, 30)])
                src = f"""
protocol A1_DLY_TICKS_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; }}
    thread t0 [mode=tx, div={div}] {{
        drive p0=1;
        delay {k_ticks} ticks;
        drive p0=0;
        halt;
    }}
}}
"""
            elif subkind == "pulse_ns":
                dur_ns = rng.randint(120, 2000)
                src = f"""
protocol A1_PULSE_NS_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; }}
    thread t0 [mode=tx, div={div}] {{
        pulse p0=1 for {dur_ns} ns;
        drive p0=0;
        halt;
    }}
}}
"""
            elif subkind == "repeat_at_rate":
                n_rep = rng.randint(3, 10)
                # Choose rate well within achievable range for wheel/div
                mean_d = L / float(len(gaps))
                min_step = max(1.0, mean_d * (div + 1))
                mult = rng.uniform(2.2, 7.5)
                target_hz = CLOCK_HZ / (min_step * mult)
                src = f"""
protocol A1_RPT_RATE_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; }}
    thread t0 [mode=tx, div={div}] {{
        repeat {n_rep} {{
            at_rate {int(round(target_hz))} Hz {{
                toggle p0;
            }}
        }}
        halt;
    }}
}}
"""
            else:  # od_delay_slots
                k_slots = rng.randint(1, 10)
                src = f"""
protocol A1_OD_SLOTS_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ sda: uio[0] open_drain init=1; }}
    thread t0 [mode=tx, div={div}] {{
        drive sda=0;
        delay {k_slots} slots;
        release sda;
        delay {k_slots} slots;
        drive sda=0;
        halt;
    }}
}}
"""

            try:
                cp = compile_protocol(src)
            except CompilerError:
                rejected_clean += 1
                continue
            except Exception as exc:
                failures.append({
                    "axis": 1, "seed": seed, "idx": idx, "subkind": subkind,
                    "wheel": wheel, "div": div, "error": f"UNHANDLED_COMPILE_EXC: {exc}",
                    "trace": traceback.format_exc()[-600:], "src": src,
                })
                continue

            compiled_ok += 1
            ct = cp.threads[0]
            if len(ct.words32) > 128:
                failures.append({
                    "axis": 1, "seed": seed, "idx": idx, "subkind": subkind,
                    "wheel": wheel, "div": div, "error": f"IMEM_OVERFLOW: {len(ct.words32)}",
                })
                continue

            case_fail: Optional[str] = None
            for phase in range(L):
                tr = _sim_compiled_thread(ct, cp.wheel, init_wheel_idx=phase, max_cycles=4000)
                if tr.od_violations > 0:
                    case_fail = f"phase={phase}: od_violations={tr.od_violations}"
                    break
                if not tr.halted:
                    case_fail = f"phase={phase}: did not halt in 4000 clks"
                    break
                p_name = "sda" if subkind == "od_delay_slots" else "p0"
                p_ln = _pin_lane(ct, p_name, 0)
                l0 = _lane_transitions(tr.pin_changes, p_ln)

                if subkind in ("delay_ns", "pulse_ns"):
                    if len(l0) < 3 or l0[1][1] != 1 or l0[2][1] != 0:
                        case_fail = f"phase={phase}: missing pulse edges l0={l0}"
                        break
                    width_clks = l0[2][0] - l0[1][0]
                    target_clks = dur_ns * CLOCK_HZ / 1e9
                    wheel_d_avg = L / float(len(gaps))
                    step_clks_avg = wheel_d_avg * (div + 1)
                    # For delay_ns, drive p0=1 adds 1 step before delay; for pulse_ns, pulse itself spans target_clks
                    exp_clks = (target_clks + step_clks_avg) if subkind == "delay_ns" else target_clks
                    # Nearest-step quantization bound: <= 0.5*step_clks_avg + worst-case wheel gap jitter + 1.5
                    # When target_clks < step_clks_avg, min emitted is 1 step.
                    min_quant_clks = max(step_clks_avg, exp_clks)
                    if subkind == "pulse_ns" and target_clks < step_clks_avg:
                        exp_center = step_clks_avg
                    else:
                        exp_center = exp_clks
                    tol_clks = 0.5 * step_clks_avg + (d_max - d_min) + 1.5
                    if abs(width_clks - exp_center) > tol_clks and width_clks < exp_center - tol_clks:
                        case_fail = (
                            f"phase={phase}: UNDERDELAY subkind={subkind} wheel={wheel} div={div} "
                            f"dur_ns={dur_ns} (exp={exp_center:.2f} clks, tol={tol_clks:.2f}) got {width_clks} clks"
                        )
                        break
                    if width_clks > exp_center + tol_clks + step_clks_avg + (2 * d_max if div == 0 and target_clks > 24 * wheel_d_avg else 0):
                        case_fail = (
                            f"phase={phase}: OVERDELAY subkind={subkind} wheel={wheel} div={div} "
                            f"dur_ns={dur_ns} (exp={exp_center:.2f} clks, tol={tol_clks:.2f}) got {width_clks} clks"
                        )
                        break
                elif subkind == "delay_slots":
                    if len(l0) < 3 or l0[1][1] != 1 or l0[2][1] != 0:
                        case_fail = f"phase={phase}: missing edges l0={l0}"
                        break
                    width_clks = l0[2][0] - l0[1][0]
                    # `drive p0=1` consumes 1 step (`div+1` slots) + `k_slots` delay slots ->
                    # total slots between drive1 and drive2 MUST be >= (div + 1) + k_slots!
                    # Wait: in barrel core, `dly` drains BEFORE `div_cnt` for the next fetch,
                    # so `drive1` with `dly=k` spans `div + 1 + k` slots of `tid`!
                    # Count exact `tid` slots in `[l0[1][0], l0[2][0])` (or min clocks for `k_slots + div + 1` slots).
                    min_needed = _min_clks_for_k_slots(cp.wheel, 0, k_slots + div + 1)
                    if width_clks < min_needed:
                        case_fail = (
                            f"phase={phase}: SLOTS_UNDERDELAY wheel={wheel} div={div} k_slots={k_slots} "
                            f"got {width_clks} clks < min_needed {min_needed} clks"
                        )
                        break
                elif subkind == "delay_ticks":
                    if len(l0) < 3 or l0[1][1] != 1 or l0[2][1] != 0:
                        case_fail = f"phase={phase}: missing edges l0={l0}"
                        break
                    width_clks = l0[2][0] - l0[1][0]
                    # `drive p0=1; delay K ticks; drive p0=0` -> at least K + 1 ticks (each tick = div+1 slots)
                    min_needed = _min_clks_for_k_slots(cp.wheel, 0, (k_ticks + 1) * (div + 1))
                    if width_clks < min_needed:
                        case_fail = (
                            f"phase={phase}: TICKS_UNDERDELAY wheel={wheel} div={div} k_ticks={k_ticks} "
                            f"got {width_clks} clks < min_needed {min_needed} clks"
                        )
                        break
                elif subkind == "repeat_at_rate":
                    # Expect n_rep toggles (l0 has 1 initial + n_rep edges)
                    if len(l0) != n_rep + 1:
                        case_fail = f"phase={phase}: repeat count mismatch expected {n_rep} toggles, got {len(l0)-1}"
                        break
                    if cp.timing_reports:
                        rep = cp.timing_reports[0]
                        durs = [l0[i + 1][0] - l0[i][0] for i in range(1, len(l0) - 1)]
                        if durs:
                            if min(durs) < rep.min_path_cycles:
                                case_fail = (
                                    f"phase={phase}: AT_RATE_UNDER_MIN_PATH min_dur={min(durs)} "
                                    f"< reported min_path_cycles={rep.min_path_cycles}"
                                )
                                break
                            if max(durs) > rep.worst_case_cycles:
                                case_fail = (
                                    f"phase={phase}: AT_RATE_OVER_WORST_CASE max_dur={max(durs)} "
                                    f"> reported worst_case_cycles={rep.worst_case_cycles}"
                                )
                                break
                else:  # od_delay_slots
                    if ((ct.lanecfg >> p_ln) & 1) != 1:
                        case_fail = f"OD mask bit {p_ln} missing in lanecfg=0x{ct.lanecfg:04X}"
                        break
                    # Expect init(0,0) -> drive0(0,1) -> release(0,0) -> drive0(0,1)
                    if len(l0) < 4 or (l0[1][1], l0[1][2]) != (0, 1) or l0[2][2] != 0 or (l0[3][1], l0[3][2]) != (0, 1):
                        case_fail = f"phase={phase}: bad OD sequence l0={l0}"
                        break
                    w1 = l0[2][0] - l0[1][0]
                    w2 = l0[3][0] - l0[2][0]
                    min_needed = _min_clks_for_k_slots(cp.wheel, 0, k_slots + div + 1)
                    if w1 < min_needed or w2 < min_needed:
                        case_fail = (
                            f"phase={phase}: OD_SLOTS_UNDERDELAY wheel={wheel} div={div} k={k_slots} "
                            f"w1={w1} w2={w2} < min_needed={min_needed}"
                        )
                        break

            if case_fail:
                failures.append({
                    "axis": 1, "seed": seed, "idx": idx, "subkind": subkind,
                    "wheel": wheel, "div": div, "d_min": d_min, "d_max": d_max,
                    "error": case_fail, "src": src,
                    "words32": [f"0x{w:08X}" for w in ct.words32],
                })
            elif len([x for x in rtl_pool if x["axis"] == 1]) < 24 and (idx % 12 == 0):
                rtl_pool.append({
                    "axis": 1, "tag": f"a1_{subkind}_{idx}",
                    "compiled": cp, "tx_init": {}, "run_clks": 500,
                })

    return {
        "axis": 1,
        "name": "Mixed-Gap & Non-Uniform Wheels",
        "total": total,
        "compiled_ok": compiled_ok,
        "rejected_clean": rejected_clean,
        "failures": len(failures),
        "subkinds": subkind_counts,
        "sample_failures": failures[:10],
    }


# =============================================================================
# Axis 2: Cross-Slot I/O Ordering, OE/Hi-Z & Modifier Torture
# =============================================================================
def _cleanroom_ref_io_seq(
    ops: Sequence[Tuple[str, Any]],
    *,
    init_out: int,
    init_oe: int,
    od_mask: int,
    tx_words: Sequence[int],
    lsb: bool,
    bits: int,
    ext_in_val: int,
) -> Tuple[List[Tuple[int, int]], List[int], List[Tuple[int, int, int]]]:
    """Zero-shared-code reference interpreter for Axis 2 ordered I/O sequences.

    Returns:
      - `expected_wire_seq`: deduplicated ordered list of `(wire_out4, wire_oe4)`
      - `expected_rx_bits`: ordered list of sampled RX bits
      - `delay1_markers`: list of `(idx_before, idx_after, min_extra_slots)` where
        an explicit `delay 1 slots` separates two observable wire transitions
    """
    od_inv = (~od_mask) & 0xF

    def _wire(o: int, e: int) -> Tuple[int, int]:
        return (o & od_inv, (od_mask & (e & ((~o) & 0xF))) | (od_inv & e))

    t_out = init_out & 0xF
    t_oe = init_oe & 0xF
    tsr = 0
    tx_cnt = 0
    fifo = list(tx_words)
    seq: List[Tuple[int, int]] = [_wire(t_out, t_oe)]
    rx_bits: List[int] = []
    delay_gaps: List[Tuple[int, int, int]] = []
    pending_delay_slots = 0

    def _record() -> None:
        nonlocal pending_delay_slots
        w = _wire(t_out, t_oe)
        if w != seq[-1]:
            if pending_delay_slots > 0:
                delay_gaps.append((len(seq) - 1, len(seq), pending_delay_slots))
            seq.append(w)
            pending_delay_slots = 0

    for kind, arg in ops:
        if kind == "pull":
            if fifo:
                tsr = fifo.pop(0) & 0xFFFF
                tx_cnt = bits
        elif kind == "drive":
            lane, val = arg
            if val:
                t_out |= (1 << lane)
            else:
                t_out &= ~(1 << lane)
            if lane in (1, 3):
                t_oe |= (1 << lane)
            _record()
        elif kind == "release":
            lane = arg
            t_oe &= ~(1 << lane)
            _record()
        elif kind == "enable_oe":
            lane = arg
            t_oe |= (1 << lane)
            _record()
        elif kind == "shift_out":
            inv, peek, _crc = arg
            bit = (tsr & 1) if lsb else ((tsr >> (bits - 1)) & 1)
            out_b = (1 - bit) if inv else bit
            t_out = (t_out & ~0x1) | out_b
            if not peek:
                tsr = (tsr >> 1) if lsb else ((tsr << 1) & 0xFFFF)
                tx_cnt = max(0, tx_cnt - 1)
            _record()
        elif kind == "shift_in":
            lane, inv = arg
            b = (ext_in_val >> lane) & 1
            rx_bits.append((1 - b) if inv else b)
        elif kind == "delay_slots":
            pending_delay_slots += int(arg)

    return seq, rx_bits, delay_gaps


def run_axis2(
    seeds: Sequence[int],
    cases_per_seed: int,
    rtl_pool: List[Dict[str, Any]],
) -> Dict[str, Any]:
    total = 0
    compiled_ok = 0
    rejected_clean = 0
    failures: List[Dict[str, Any]] = []
    subkind_counts: Dict[str, int] = {}

    for seed in seeds:
        rng = random.Random(seed ^ 0xA222)
        for idx in range(cases_per_seed):
            total += 1
            wheel = _random_any_wheel(rng, [0], min_len=3, max_len=8)
            L = len(wheel)
            div = rng.randint(0, 5)
            w_str = ", ".join(str(x) for x in wheel)
            subkind = rng.choice(["cross_slot_io", "shift_modifiers", "open_drain_torture", "if_else_join", "shift_in_crc"])
            subkind_counts[subkind] = subkind_counts.get(subkind, 0) + 1

            if subkind == "cross_slot_io":
                # Mix pull, drive on lanes 0/1/2/3, release, shift_out, delay 1 slots!
                lsb = rng.choice([True, False])
                order_s = "lsb" if lsb else "msb"
                tx_val = rng.randint(1, 254)
                stmt_lines: List[str] = ["pull;"]
                ref_ops: List[Tuple[str, Any]] = [("pull", None)]
                for _ in range(rng.randint(5, 10)):
                    op_choice = rng.choice(["drv0", "drv1", "drv2", "drv3", "rel0", "rel1", "so", "dly1"])
                    if op_choice == "drv0":
                        v = rng.randint(0, 1)
                        stmt_lines.append(f"drive p0={v};")
                        ref_ops.append(("drive", (0, v)))
                    elif op_choice == "drv1":
                        v = rng.randint(0, 1)
                        stmt_lines.append(f"drive p1={v};")
                        ref_ops.append(("drive", (1, v)))
                    elif op_choice == "drv2":
                        v = rng.randint(0, 1)
                        stmt_lines.append(f"drive p2={v};")
                        ref_ops.append(("drive", (2, v)))
                    elif op_choice == "drv3":
                        v = rng.randint(0, 1)
                        stmt_lines.append(f"drive p3={v};")
                        ref_ops.append(("drive", (3, v)))
                    elif op_choice == "rel0":
                        stmt_lines.append("release p0;")
                        ref_ops.append(("release", 0))
                    elif op_choice == "rel1":
                        stmt_lines.append("release p1;")
                        ref_ops.append(("release", 1))
                    elif op_choice == "so":
                        stmt_lines.append("shift_out p0;")
                        ref_ops.append(("shift_out", (False, False, False)))
                    else:
                        stmt_lines.append("delay 1 slots;")
                        ref_ops.append(("delay_slots", 1))
                body_txt = "\n        ".join(stmt_lines)
                src = f"""
protocol A2_XSLOT_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{
        p0: uio[0] bidir init=0;
        p1: uio[1] bidir init=0;
        p2: uio[2] push_pull init=0;
        p3: uio[3] push_pull init=0;
    }}
    thread t0 [mode=tx, bits=8, order={order_s}, div={div}] {{
        {body_txt}
        halt;
    }}
}}
"""
                try:
                    cp = compile_protocol(src)
                except CompilerError:
                    rejected_clean += 1
                    continue
                except Exception as exc:
                    failures.append({"axis": 2, "seed": seed, "idx": idx, "subkind": subkind, "error": f"EXC: {exc}", "src": src})
                    continue

                compiled_ok += 1
                ct = cp.threads[0]
                tr = _sim_compiled_thread(ct, cp.wheel, init_wheel_idx=0, tx_fifo_init=[tx_val], max_cycles=3000)
                if not tr.halted:
                    failures.append({"axis": 2, "seed": seed, "idx": idx, "subkind": subkind, "error": "DID_NOT_HALT", "src": src})
                    continue
                # NOTE: In VLIW, independent lanes (e.g. L0 + L1) MAY legally pack into the SAME cycle
                # when no delay separates them! Check per-lane sequential value order (no intra-lane inversion
                # or dropped transition) AND check `delay 1 slots` separates any adjacent same-lane transitions!
                od_m = ct.lanecfg & 0xF
                init_o = (ct.lanecfg >> 4) & 0xF
                init_e = (ct.lanecfg >> 8) & 0xF
                # Remap logical pin indices (0..3 -> p0..p3) to actual compiler-allocated lanes
                pin_to_ln = {i: _pin_lane(ct, f"p{i}", i) for i in range(4)}
                mapped_ops: List[Tuple[str, Any]] = []
                for k_op, a_op in ref_ops:
                    if k_op == "drive":
                        mapped_ops.append(("drive", (pin_to_ln[a_op[0]], a_op[1])))
                    elif k_op in ("release", "enable_oe"):
                        mapped_ops.append((k_op, pin_to_ln[a_op]))
                    else:
                        mapped_ops.append((k_op, a_op))
                exp_seq, _, _ = _cleanroom_ref_io_seq(
                    mapped_ops, init_out=init_o, init_oe=init_e, od_mask=od_m,
                    tx_words=[tx_val], lsb=lsb, bits=8, ext_in_val=0xF,
                )
                case_err = None
                for ln in range(4):
                    exp_ln: List[Tuple[int, int]] = []
                    for wo, we in exp_seq:
                        st_l = ((wo >> ln) & 1, (we >> ln) & 1)
                        if not exp_ln or exp_ln[-1] != st_l:
                            exp_ln.append(st_l)
                    got_ln = [(b, e) for _, b, e in _lane_transitions(tr.pin_changes, ln)]
                    if got_ln != exp_ln:
                        case_err = f"lane={ln} mismatch: exp={exp_ln} got={got_ln}"
                        break
                if case_err:
                    failures.append({
                        "axis": 2, "seed": seed, "idx": idx, "subkind": subkind,
                        "wheel": wheel, "div": div, "tx_val": f"0x{tx_val:02X}", "lsb": lsb,
                        "error": case_err, "src": src,
                        "words32": [f"0x{w:08X}" for w in ct.words32],
                    })
                elif len([x for x in rtl_pool if x["axis"] == 2]) < 24 and (idx % 12 == 0):
                    rtl_pool.append({
                        "axis": 2, "tag": f"a2_xslot_{idx}",
                        "compiled": cp, "tx_init": {0: [tx_val]}, "run_clks": 400,
                    })

            elif subkind == "shift_modifiers":
                # Torture shift_out with inv, peek, inv peek, crc!
                lsb = rng.choice([True, False])
                order_s = "lsb" if lsb else "msb"
                mod_kind = rng.choice(["inv", "peek", "inv_peek", "crc", "inv_crc", "peek_then_shift"])
                tx_val = rng.choice([0xA5, 0x5A, 0x3C, 0xC3, 0x96, 0x69, 0xF0, 0x0F])
                use_crc = "crc" in mod_kind
                crc_decl = "crc c0 = crc32 on tx(t0);" if use_crc else ""
                if mod_kind == "inv":
                    stmts = "pull;\n        " + "\n        ".join(["shift_out p0 inv;"] * 8)
                elif mod_kind == "peek":
                    stmts = "pull;\n        shift_out p0 peek;\n        delay 1 slots;\n        shift_out p0;\n        delay 1 slots;\n        shift_out p0;"
                elif mod_kind == "inv_peek":
                    stmts = "pull;\n        shift_out p0 inv peek;\n        delay 1 slots;\n        shift_out p0;\n        delay 1 slots;\n        shift_out p0;"
                elif mod_kind == "crc":
                    stmts = "crc_init;\n        pull;\n        " + "\n        ".join(["shift_out p0 crc;"] * 8)
                elif mod_kind == "inv_crc":
                    stmts = "crc_init;\n        pull;\n        " + "\n        ".join(["shift_out p0 inv crc;"] * 8)
                else:  # peek_then_shift
                    stmts = "pull;\n        shift_out p0 peek;\n        delay 1 slots;\n        shift_out p0 inv;\n        delay 1 slots;\n        shift_out p0;"
                src = f"""
protocol A2_MOD_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; }}
    {crc_decl}
    thread t0 [mode=tx, bits=8, order={order_s}, div={div}] {{
        {stmts}
        halt;
    }}
}}
"""
                try:
                    cp = compile_protocol(src)
                except CompilerError as ce:
                    # `shift_out inv peek` is not supported as a single hardware opcode; rejecting cleanly is valid!
                    if mod_kind == "inv_peek":
                        rejected_clean += 1
                        continue
                    failures.append({
                        "axis": 2, "seed": seed, "idx": idx, "subkind": f"{subkind}:{mod_kind}",
                        "error": f"UNEXPECTED_COMPILE_REJECT: {ce}", "src": src,
                    })
                    continue
                except Exception as exc:
                    failures.append({
                        "axis": 2, "seed": seed, "idx": idx, "subkind": f"{subkind}:{mod_kind}",
                        "error": f"EXC: {exc}", "src": src,
                    })
                    continue

                if mod_kind == "inv_peek":
                    # If it DID compile `shift_out p0 inv peek`, verify on CleanRoomBarrelSim that it actually
                    # outputs ~bit0 WITHOUT shifting TSR (so the next `shift_out p0` outputs bit0 and next outputs bit1)!
                    compiled_ok += 1
                    ct = cp.threads[0]
                    tr = _sim_compiled_thread(ct, cp.wheel, init_wheel_idx=0, tx_fifo_init=[tx_val], max_cycles=2000)
                    b0 = (tx_val & 1) if lsb else ((tx_val >> 7) & 1)
                    b1 = ((tx_val >> 1) & 1) if lsb else ((tx_val >> 6) & 1)
                    driven = [(ev[2] & 1) for ev in tr.tx_events]
                    if driven[:3] != [1 - b0, b0, b1]:
                        failures.append({
                            "axis": 2, "seed": seed, "idx": idx, "subkind": "shift_modifiers:inv_peek",
                            "error": f"SILENT_MODIFIER_DROP_INV_PEEK: expected {[1-b0, b0, b1]} got {driven}",
                            "src": src, "words32": [f"0x{w:08X}" for w in ct.words32],
                        })
                    continue

                compiled_ok += 1
                ct = cp.threads[0]
                tr = _sim_compiled_thread(ct, cp.wheel, init_wheel_idx=0, tx_fifo_init=[tx_val], max_cycles=2000)
                if not tr.halted:
                    failures.append({"axis": 2, "seed": seed, "idx": idx, "subkind": f"{subkind}:{mod_kind}", "error": "DID_NOT_HALT"})
                    continue
                bits_seq = [((tx_val >> i) & 1) if lsb else ((tx_val >> (7 - i)) & 1) for i in range(8)]
                driven = [(ev[2] & 1) for ev in tr.tx_events]
                if mod_kind in ("inv", "inv_crc"):
                    exp_bits = [1 - b for b in bits_seq]
                elif mod_kind == "peek":
                    exp_bits = [bits_seq[0], bits_seq[0], bits_seq[1]]
                elif mod_kind == "crc":
                    exp_bits = bits_seq
                else:  # peek_then_shift
                    exp_bits = [bits_seq[0], 1 - bits_seq[0], bits_seq[1]]
                if driven != exp_bits:
                    failures.append({
                        "axis": 2, "seed": seed, "idx": idx, "subkind": f"{subkind}:{mod_kind}",
                        "error": f"SHIFT_BITS_MISMATCH: exp={exp_bits} got={driven}",
                        "src": src, "words32": [f"0x{w:08X}" for w in ct.words32],
                    })
                if use_crc:
                    crc_tx_cnt = sum(1 for w in ct.words32 if decode_word32(w).crc == 1)
                    if crc_tx_cnt != 8:
                        failures.append({
                            "axis": 2, "seed": seed, "idx": idx, "subkind": f"{subkind}:{mod_kind}",
                            "error": f"CRC_TX_DROPPED: expected 8 CRC_TX ops, got {crc_tx_cnt}",
                            "src": src,
                        })

            elif subkind == "open_drain_torture":
                # Open-drain SDA/SCL with drive 0, release, delay 1 slots, shift_out
                tx_val = rng.choice([0xA5, 0x5A, 0x00, 0xFF, 0x3C])
                src = f"""
protocol A2_OD_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{
        sda: uio[0] open_drain init=1;
        scl: uio[1] open_drain init=1;
    }}
    thread t0 [mode=tx, bits=8, order=msb, div={div}] {{
        pull;
        drive sda=0;
        delay 1 slots;
        drive scl=0;
        repeat 4 {{
            shift_out sda;
            delay 1 slots;
            release scl;
            delay 1 slots;
            drive scl=0;
        }}
        release scl;
        delay 1 slots;
        release sda;
        halt;
    }}
}}
"""
                try:
                    cp = compile_protocol(src)
                except CompilerError:
                    rejected_clean += 1
                    continue
                except Exception as exc:
                    failures.append({"axis": 2, "seed": seed, "idx": idx, "subkind": subkind, "error": f"EXC: {exc}", "src": src})
                    continue

                compiled_ok += 1
                ct = cp.threads[0]
                sda_ln = _pin_lane(ct, "sda", 0)
                scl_ln = _pin_lane(ct, "scl", 1)
                req_od = (1 << sda_ln) | (1 << scl_ln)
                if (ct.lanecfg & req_od) != req_od:
                    failures.append({
                        "axis": 2, "seed": seed, "idx": idx, "subkind": subkind,
                        "error": f"OD_MASK_LOST: req=0x{req_od:X} lanecfg=0x{ct.lanecfg:04X}", "src": src,
                    })
                    continue
                tr = _sim_compiled_thread(ct, cp.wheel, init_wheel_idx=0, tx_fifo_init=[tx_val], max_cycles=3000)
                if tr.od_violations > 0 or not tr.halted:
                    failures.append({
                        "axis": 2, "seed": seed, "idx": idx, "subkind": subkind,
                        "error": f"OD_VIOLATION_OR_NOHALT: od={tr.od_violations} halted={tr.halted}", "src": src,
                    })
                    continue
                scl_ev = _lane_transitions(tr.pin_changes, scl_ln)
                sda_ev = _lane_transitions(tr.pin_changes, sda_ln)
                if any(b != 0 for _, b, _ in scl_ev) or any(b != 0 for _, b, _ in sda_ev):
                    failures.append({
                        "axis": 2, "seed": seed, "idx": idx, "subkind": subkind,
                        "error": f"OD_DRIVE_HIGH_LEAK: scl={scl_ev} sda={sda_ev}", "src": src,
                    })
                elif len([x for x in rtl_pool if x["axis"] == 2]) < 24 and (idx % 10 == 0):
                    rtl_pool.append({
                        "axis": 2, "tag": f"a2_od_{idx}",
                        "compiled": cp, "tx_init": {0: [tx_val]}, "run_clks": 450,
                    })

            elif subkind == "if_else_join":
                # Branching if/else with pin_high/pin_low and joins + delay 1 slots!
                src = f"""
protocol A2_IFELSE_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{
        out0: uio[0] push_pull init=0;
        out1: uio[1] push_pull init=0;
        sel:  uio[2] input;
    }}
    thread t0 [mode=tx, div={div}] {{
        if pin_high sel {{
            drive out0=1;
            delay 1 slots;
            drive out1=0;
        }} else {{
            drive out0=0;
            delay 1 slots;
            drive out1=1;
        }}
        delay 1 slots;
        drive out0=1;
        drive out1=1;
        halt;
    }}
}}
"""
                try:
                    cp = compile_protocol(src)
                except CompilerError:
                    rejected_clean += 1
                    continue
                except Exception as exc:
                    failures.append({"axis": 2, "seed": seed, "idx": idx, "subkind": subkind, "error": f"EXC: {exc}", "src": src})
                    continue

                compiled_ok += 1
                ct = cp.threads[0]
                out0_ln = _pin_lane(ct, "out0", 0)
                out1_ln = _pin_lane(ct, "out1", 1)
                sel_ln = _pin_lane(ct, "sel", 2)
                for sel_v in (0, 1):
                    ext_v = (sel_v << sel_ln)
                    tr = _sim_compiled_thread(
                        ct, cp.wheel, init_wheel_idx=0,
                        ext_in_fn=lambda _c, v=ext_v: v, init_ext_in=ext_v, max_cycles=2000,
                    )
                    if not tr.halted:
                        failures.append({"axis": 2, "seed": seed, "idx": idx, "subkind": subkind, "error": f"sel={sel_v} DID_NOT_HALT"})
                        break
                    l0_ev = _lane_transitions(tr.pin_changes, out0_ln)
                    l1_ev = _lane_transitions(tr.pin_changes, out1_ln)
                    l0 = [(b, e) for _, b, e in l0_ev]
                    l1 = [(b, e) for _, b, e in l1_ev]
                    if l0 != [(0, 1), (1, 1)] or l1 != [(0, 1), (1, 1)]:
                        failures.append({"axis": 2, "seed": seed, "idx": idx, "subkind": subkind, "error": f"sel={sel_v} wrong l0={l0} l1={l1}", "src": src})
                        break
                    t_l0_rise = [c for c, b, _ in l0_ev if b == 1][0]
                    t_l1_rise = [c for c, b, _ in l1_ev if b == 1][0]
                    if sel_v == 1 and not (t_l0_rise < t_l1_rise):
                        failures.append({"axis": 2, "seed": seed, "idx": idx, "subkind": subkind, "error": f"sel=1 ordering broken: l0={t_l0_rise} l1={t_l1_rise}"})
                        break
                    if sel_v == 0 and not (t_l1_rise < t_l0_rise):
                        failures.append({"axis": 2, "seed": seed, "idx": idx, "subkind": subkind, "error": f"sel=0 ordering broken: l0={t_l0_rise} l1={t_l1_rise}"})
                        break

            else:  # shift_in_crc
                inv_rx = rng.choice([True, False])
                lsb = rng.choice([True, False])
                order_s = "lsb" if lsb else "msb"
                mod_s = " inv" if inv_rx else ""
                in_bit = rng.randint(0, 1)
                src = f"""
protocol A2_RXIN_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ rxp: uio[0] input; }}
    thread t0 [mode=rx, bits=8, order={order_s}, autopush, div={div}] {{
        repeat 8 {{
            shift_in rxp{mod_s};
            delay 1 slots;
        }}
        halt;
    }}
}}
"""
                try:
                    cp = compile_protocol(src)
                except CompilerError:
                    rejected_clean += 1
                    continue
                except Exception as exc:
                    failures.append({"axis": 2, "seed": seed, "idx": idx, "subkind": subkind, "error": f"EXC: {exc}", "src": src})
                    continue

                compiled_ok += 1
                ct = cp.threads[0]
                rx_ln = _pin_lane(ct, "rxp", 0)
                ext_v = (in_bit << rx_ln)
                tr = _sim_compiled_thread(
                    ct, cp.wheel, init_wheel_idx=0,
                    ext_in_fn=lambda _c, v=ext_v: v, init_ext_in=ext_v, max_cycles=2000,
                )
                exp_byte = (0xFF if (in_bit ^ (1 if inv_rx else 0)) else 0x00)
                if not tr.halted or len(tr.rx_pushed) != 1 or tr.rx_pushed[0][1] != exp_byte:
                    failures.append({
                        "axis": 2, "seed": seed, "idx": idx, "subkind": subkind,
                        "error": f"RX_MISMATCH: exp=[0x{exp_byte:02X}] got={tr.rx_pushed} halted={tr.halted}",
                        "src": src,
                    })

    return {
        "axis": 2,
        "name": "Cross-Slot I/O, OE/Hi-Z & Modifier Torture",
        "total": total,
        "compiled_ok": compiled_ok,
        "rejected_clean": rejected_clean,
        "failures": len(failures),
        "subkinds": subkind_counts,
        "sample_failures": failures[:10],
    }


# =============================================================================
# Axis 3: `rate_start`/`rate_end` Boundaries + Nested `repeat` + `startup_align`
# =============================================================================
def run_axis3(
    seeds: Sequence[int],
    cases_per_seed: int,
    rtl_pool: List[Dict[str, Any]],
) -> Dict[str, Any]:
    total = 0
    compiled_ok = 0
    rejected_clean = 0
    failures: List[Dict[str, Any]] = []
    subkind_counts: Dict[str, int] = {}

    for seed in seeds:
        rng = random.Random(seed ^ 0xA333)
        for idx in range(cases_per_seed):
            total += 1
            bucket = idx % 3
            if bucket == 0:
                subkind = "rate_boundaries"
                subkind_counts[subkind] = subkind_counts.get(subkind, 0) + 1
                wheel = _random_any_wheel(rng, [0], min_len=3, max_len=8)
                L = len(wheel)
                gaps = wheel_gap_profile(tuple(wheel), 0)
                d_min, d_max = min(gaps), max(gaps)
                mean_d = L / float(len(gaps))
                div = rng.randint(0, 3)
                step = mean_d * (div + 1)
                r1 = int(round(CLOCK_HZ / (step * rng.uniform(2.0, 5.0))))
                r2 = int(round(CLOCK_HZ / (step * rng.uniform(2.0, 5.0))))
                w_str = ", ".join(str(x) for x in wheel)
                src = f"""
protocol A3_RATE_BND_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; }}
    thread t0 [mode=tx, div={div}] {{
        drive p0=1;
        at_rate {r1} Hz {{
            drive p0=0;
        }}
        at_rate {r2} Hz {{
            drive p0=1;
        }}
        drive p0=0;
        halt;
    }}
}}
"""
                try:
                    cp = compile_protocol(src)
                except CompilerError:
                    rejected_clean += 1
                    continue
                except Exception as exc:
                    failures.append({"axis": 3, "seed": seed, "idx": idx, "subkind": subkind, "error": f"EXC: {exc}", "src": src})
                    continue

                compiled_ok += 1
                ct = cp.threads[0]
                p0_ln = _pin_lane(ct, "p0", 0)
                for phase in range(L):
                    tr = _sim_compiled_thread(ct, cp.wheel, init_wheel_idx=phase, max_cycles=3000)
                    l0 = _lane_transitions(tr.pin_changes, p0_ln)
                    # Expect init(0) -> drive 1 (pre-rate) -> drive 0 (rate1) -> drive 1 (rate2) -> drive 0 (post-rate)
                    if not tr.halted or [b for _, b, _ in l0] != [0, 1, 0, 1, 0]:
                        failures.append({
                            "axis": 3, "seed": seed, "idx": idx, "subkind": subkind,
                            "wheel": wheel, "div": div, "phase": phase,
                            "error": f"BOUNDARY_EDGE_CORRUPT: l0={l0} halted={tr.halted}",
                            "src": src, "words32": [f"0x{w:08X}" for w in ct.words32],
                        })
                        break
                    # Check rate1 duration (l0[2]->l0[3]) and rate2 duration (l0[3]->l0[4]) vs timing_reports
                    if len(cp.timing_reports) >= 2:
                        dur1 = l0[3][0] - l0[2][0]
                        dur2 = l0[4][0] - l0[3][0]
                        rep1, rep2 = cp.timing_reports[0], cp.timing_reports[1]
                        if dur1 < rep1.min_path_cycles or dur1 > rep1.worst_case_cycles:
                            failures.append({
                                "axis": 3, "seed": seed, "idx": idx, "subkind": subkind,
                                "wheel": wheel, "div": div, "phase": phase,
                                "error": f"RATE1_BOUNDS_VIOL: dur1={dur1} not in [{rep1.min_path_cycles},{rep1.worst_case_cycles}]",
                                "src": src, "words32": [f"0x{w:08X}" for w in ct.words32],
                            })
                            break
                        if dur2 < rep2.min_path_cycles or dur2 > rep2.worst_case_cycles:
                            failures.append({
                                "axis": 3, "seed": seed, "idx": idx, "subkind": subkind,
                                "wheel": wheel, "div": div, "phase": phase,
                                "error": f"RATE2_BOUNDS_VIOL: dur2={dur2} not in [{rep2.min_path_cycles},{rep2.worst_case_cycles}]",
                                "src": src, "words32": [f"0x{w:08X}" for w in ct.words32],
                            })
                            break
                else:
                    if len([x for x in rtl_pool if x["axis"] == 3]) < 24 and (idx % 12 == 0):
                        rtl_pool.append({
                            "axis": 3, "tag": f"a3_bnd_{idx}",
                            "compiled": cp, "tx_init": {}, "run_clks": 450,
                        })

            elif bucket == 1:
                subkind = rng.choice(["turbo_rpt_1inst", "repeat_at_rate_nested", "at_rate_repeat_nested"])
                subkind_counts[subkind] = subkind_counts.get(subkind, 0) + 1
                if subkind == "turbo_rpt_1inst":
                    # d_min == 1 Turbo wheels with div=0!
                    wheel = rng.choice([
                        [0, 0, 1, 2],
                        [0, 0, 0, 1, 2, 3],
                        [0, 0, 1, 0, 2, 3],
                        [0, 0, 1, 2, 3],
                        [0, 0, 0, 1],
                    ])
                    div = 0
                    n_rep = rng.randint(2, 16)
                    w_str = ", ".join(str(x) for x in wheel)
                    src = f"""
protocol A3_TURBO_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; }}
    thread t0 [mode=tx, div=0] {{
        repeat {n_rep} {{
            toggle p0;
        }}
        halt;
    }}
}}
"""
                    exp_toggles = n_rep
                elif subkind == "repeat_at_rate_nested":
                    wheel = _random_any_wheel(rng, [0], min_len=3, max_len=8)
                    div = rng.randint(0, 3)
                    n_rep = rng.randint(2, 8)
                    gaps = wheel_gap_profile(tuple(wheel), 0)
                    step = (len(wheel) / float(len(gaps))) * (div + 1)
                    rate_hz = int(round(CLOCK_HZ / (step * rng.uniform(2.5, 6.0))))
                    w_str = ", ".join(str(x) for x in wheel)
                    src = f"""
protocol A3_RPT_AR_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; }}
    thread t0 [mode=tx, div={div}] {{
        repeat {n_rep} {{
            at_rate {rate_hz} Hz {{
                toggle p0;
            }}
        }}
        drive p0=1;
        halt;
    }}
}}
"""
                    exp_toggles = n_rep
                else:  # at_rate_repeat_nested
                    wheel = _random_any_wheel(rng, [0], min_len=3, max_len=8)
                    div = rng.randint(0, 2)
                    n_rep = rng.randint(2, 6)
                    gaps = wheel_gap_profile(tuple(wheel), 0)
                    step = (len(wheel) / float(len(gaps))) * (div + 1)
                    rate_hz = int(round(CLOCK_HZ / (step * n_rep * rng.uniform(1.5, 4.0))))
                    w_str = ", ".join(str(x) for x in wheel)
                    src = f"""
protocol A3_AR_RPT_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; }}
    thread t0 [mode=tx, div={div}] {{
        at_rate {rate_hz} Hz {{
            repeat {n_rep} {{
                toggle p0;
            }}
        }}
        halt;
    }}
}}
"""
                    exp_toggles = n_rep

                try:
                    cp = compile_protocol(src)
                except CompilerError:
                    rejected_clean += 1
                    continue
                except Exception as exc:
                    failures.append({"axis": 3, "seed": seed, "idx": idx, "subkind": subkind, "error": f"EXC: {exc}", "src": src})
                    continue

                compiled_ok += 1
                ct = cp.threads[0]
                p0_ln = _pin_lane(ct, "p0", 0)
                L = len(cp.wheel)
                for phase in range(L):
                    tr = _sim_compiled_thread(ct, cp.wheel, init_wheel_idx=phase, max_cycles=4000)
                    l0 = _lane_transitions(tr.pin_changes, p0_ln)
                    if not tr.halted:
                        failures.append({
                            "axis": 3, "seed": seed, "idx": idx, "subkind": subkind,
                            "wheel": wheel, "div": div, "phase": phase, "error": "DID_NOT_HALT", "src": src,
                        })
                        break
                    if subkind == "repeat_at_rate_nested":
                        exp_edges = exp_toggles + (1 if (exp_toggles % 2 == 0) else 0)
                    else:
                        exp_edges = exp_toggles
                    if len(l0) - 1 != exp_edges:
                        failures.append({
                            "axis": 3, "seed": seed, "idx": idx, "subkind": subkind,
                            "wheel": wheel, "div": div, "phase": phase,
                            "error": f"RPT_COUNT_MISMATCH: exp_edges={exp_edges} got={len(l0)-1} l0={l0}",
                            "src": src, "words32": [f"0x{w:08X}" for w in ct.words32],
                        })
                        break
                else:
                    if len([x for x in rtl_pool if x["axis"] == 3]) < 24 and (idx % 12 == 1):
                        rtl_pool.append({
                            "axis": 3, "tag": f"a3_{subkind}_{idx}",
                            "compiled": cp, "tx_init": {}, "run_clks": 450,
                        })

            else:
                # Sub-axis 3C: startup_align on uneven wheels with branches & loops!
                subkind = "startup_align"
                subkind_counts[subkind] = subkind_counts.get(subkind, 0) + 1
                wheel = rng.choice([
                    [0, 1, 0, 2, 3],
                    [0, 0, 1, 2, 3],
                    [0, 1, 2, 0, 3, 1, 2],
                    [0, 1, 0, 2, 3, 0, 1, 2],
                    [0, 1, 2, 3, 0, 1],
                    [0, 0, 1, 2, 0, 3],
                ])
                L = len(wheel)
                div = rng.randint(0, 2)
                use_loop = rng.choice([True, False])
                w_str = ", ".join(str(x) for x in wheel)
                if use_loop:
                    src = f"""
protocol A3_ALIGN_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; }}
    thread t0 [mode=tx, div={div}] {{
        repeat 4 {{
            drive p0=1;
            drive p0=0;
        }}
        halt;
    }}
}}
"""
                else:
                    src = f"""
protocol A3_ALIGN_BR_{idx} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; }}
    thread t0 [mode=tx, div={div}] {{
        drive p0=1;
        delay 2 slots;
        drive p0=0;
        delay 2 slots;
        drive p0=1;
        halt;
    }}
}}
"""
                try:
                    cp = compile_protocol(src)
                except CompilerError:
                    rejected_clean += 1
                    continue
                except Exception as exc:
                    failures.append({"axis": 3, "seed": seed, "idx": idx, "subkind": subkind, "error": f"EXC: {exc}", "src": src})
                    continue

                compiled_ok += 1
                ct = cp.threads[0]
                p0_ln = _pin_lane(ct, "p0", 0)
                max_sd = rng.choice([None, 16, 32, 64])
                gaps_al = wheel_gap_profile(tuple(cp.wheel), 0)
                step_al = (L / float(len(gaps_al))) * (ct.div + 1)
                target_c_al = step_al if use_loop else (step_al * 3.0)
                try:
                    ares = align_entry_phase(
                        cp,
                        max_startup_delay_clks=max_sd,
                        tid=0,
                        target_clks=target_c_al,
                    )
                except Exception as exc:
                    failures.append({
                        "axis": 3, "seed": seed, "idx": idx, "subkind": subkind,
                        "wheel": wheel, "div": div, "error": f"ALIGN_EXC: {exc}",
                        "trace": traceback.format_exc()[-500:], "src": src,
                    })
                    continue

                if not ares.feasible or ares.aligned is None:
                    continue

                ct_al = ares.aligned.threads[0]
                if len(ct_al.words32) > 128:
                    failures.append({
                        "axis": 3, "seed": seed, "idx": idx, "subkind": subkind,
                        "error": f"ALIGN_IMEM_OVERFLOW: {len(ct_al.words32)}",
                    })
                    continue

                # Independently verify aligned program on CleanRoomBarrelSim across ALL wheel_idx!
                orig_tr = _sim_compiled_thread(ct, cp.wheel, init_wheel_idx=0, max_cycles=2000)
                orig_l0 = _lane_transitions(orig_tr.pin_changes, p0_ln)
                orig_vals = [b for _, b, _ in orig_l0]

                al_err = None
                for widx in range(L):
                    al_tr = _sim_compiled_thread(ct_al, ares.aligned.wheel, init_wheel_idx=widx, max_cycles=2500)
                    al_l0 = _lane_transitions(al_tr.pin_changes, p0_ln)
                    al_vals = [b for _, b, _ in al_l0]
                    if not al_tr.halted or al_vals != orig_vals:
                        al_err = f"widx={widx} ALIGN_SEMANTIC_MISMATCH: exp={orig_vals} got={al_vals} halted={al_tr.halted}"
                        break
                    if len(al_l0) >= 2 and widx in ares.first_edge_latency_by_wheel_idx:
                        # CleanRoomBarrelSim pin_changes records visible cycle (commit + 1);
                        # startup_align records commit cycle (or visible cycle)
                        got_commit = al_l0[1][0] - 1
                        rep_lat = ares.first_edge_latency_by_wheel_idx[widx]
                        if abs(got_commit - rep_lat) > 1:
                            al_err = f"widx={widx} ALIGN_FIRST_EDGE_MISMATCH: cleanroom={got_commit} rep={rep_lat}"
                            break
                if al_err is None and max_sd is not None and ares.applied:
                    if ares.added_startup_delay_max_clks > max_sd:
                        al_err = f"ALIGN_EXCEEDED_MAX_STARTUP_DELAY: added={ares.added_startup_delay_max_clks} > max_sd={max_sd}"
                if al_err:
                    failures.append({
                        "axis": 3, "seed": seed, "idx": idx, "subkind": subkind,
                        "wheel": wheel, "div": div, "strategy": ares.strategy,
                        "error": al_err, "src": src,
                    })
                    continue
                if len([x for x in rtl_pool if x["axis"] == 3]) < 24 and ares.applied and (idx % 12 == 2):
                    rtl_pool.append({
                        "axis": 3, "tag": f"a3_align_{idx}",
                        "compiled": ares.aligned, "tx_init": {}, "run_clks": 500,
                    })

    return {
        "axis": 3,
        "name": "rate_start/rate_end Boundaries, Nested repeat & startup_align",
        "total": total,
        "compiled_ok": compiled_ok,
        "rejected_clean": rejected_clean,
        "failures": len(failures),
        "subkinds": subkind_counts,
        "sample_failures": failures[:10],
    }


# =============================================================================
# Axis 4: Full `--abs-edge`, `--superopt`, `--adv-superopt` Equivalence + Timing
# =============================================================================
def _gen_axis4_protocol(rng: random.Random, idx: int) -> Tuple[str, str, Dict[int, List[int]], Dict[str, Any]]:
    fam = rng.choice(["nrz_uart", "uart_fd_8n1", "spi_master", "manch_ieee", "manch_thomas", "pwm", "ppm", "i2c_od", "onewire_od", "multi_thread"])
    if fam == "uart_fd_8n1":
        baud = rng.choice([500000, 921600, 1000000, 1152000, 1500000, 2000000, 2500000, 3000000])
        src = f"""
protocol A4_UART_FD_{idx} {{
    clock 60 MHz;
    bitrate {baud} bps;
    pins {{
        tx: uio[0] push_pull init=1;
        rx: uio[1] input;
    }}
    thread uart_tx [mode=tx, bits=8, order=lsb, autopull] {{
        loop {{
            wait_tx;
            pull;
            drive tx=0;
            repeat 8 {{
                at_rate bitrate {{
                    shift_out tx;
                }}
            }}
            drive tx=1;
        }}
    }}
    thread uart_rx [mode=rx, bits=8, order=lsb, autopush, oversample=10] {{
        loop {{
            wait_low rx;
            delay 13 ticks;
            repeat 8 {{
                at_rate bitrate {{
                    shift_in rx;
                }}
            }}
            wait_high rx;
        }}
    }}
}}
"""
        return fam, src, {0: [0xA5]}, {"baud": baud, "target_clks": CLOCK_HZ / baud, "looping_uart_fd": True}

    if fam == "nrz_uart":
        baud = rng.choice([500000, 921600, 1000000, 1250000, 1500000, 2000000, 2500000, 3000000])
        bits = rng.choice([7, 8])
        order = rng.choice(["lsb", "msb"])
        src = f"""
protocol A4_UART_{idx} {{
    clock 60 MHz;
    bitrate {baud} bps;
    pins {{ tx: uio[0] push_pull init=1; }}
    thread t_tx [mode=tx, bits={bits}, order={order}] {{
        pull;
        at_rate bitrate {{
            drive tx=0;
        }}
        repeat {bits} {{
            at_rate bitrate {{
                shift_out tx;
            }}
        }}
        at_rate bitrate {{
            drive tx=1;
        }}
        halt;
    }}
}}
"""
        return fam, src, {0: [0xA5]}, {"baud": baud, "bits": bits, "order": order, "target_clks": CLOCK_HZ / baud}

    if fam == "spi_master":
        hz = rng.choice([1000000, 1500000, 2000000, 2500000, 3000000, 4000000])
        cpol = rng.choice([0, 1])
        src = f"""
protocol A4_SPI_{idx} {{
    clock 60 MHz;
    bitrate {hz} bps;
    pins {{
        mosi: uio[0] push_pull init=0;
        sck:  uio[1] push_pull init={cpol};
        cs:   uio[3] push_pull init=1;
    }}
    thread t_spi [mode=tx, bits=8, order=msb] {{
        pull;
        drive cs=0;
        repeat 8 {{
            at_rate bitrate {{
                shift_out mosi;
                drive sck={1 - cpol};
                drive sck={cpol};
            }}
        }}
        drive cs=1;
        halt;
    }}
}}
"""
        return fam, src, {0: [0xA5]}, {"hz": hz, "target_clks": CLOCK_HZ / hz}

    if fam in ("manch_ieee", "manch_thomas"):
        hz = rng.choice([1000000, 1250000, 1500000, 2000000, 2500000, 3000000])
        if fam == "manch_ieee":
            h1, h2 = "shift_out tx inv peek;", "shift_out tx;"
        else:
            h1, h2 = "shift_out tx peek;", "shift_out tx inv;"
        src = f"""
protocol A4_{fam.upper()}_{idx} {{
    clock 60 MHz;
    bitrate {hz} bps;
    pins {{ tx: uio[0] push_pull init=0; }}
    thread t_m [mode=tx, bits=8, order=msb] {{
        pull;
        repeat 8 {{
            at_rate bitrate {{
                {h1}
                {h2}
            }}
        }}
        halt;
    }}
}}
"""
        return fam, src, {0: [0xFF]}, {"hz": hz, "target_clks": CLOCK_HZ / hz, "manch": True}

    if fam == "pwm":
        hi_ns = rng.randint(250, 1200)
        lo_ns = rng.randint(250, 1200)
        src = f"""
protocol A4_PWM_{idx} {{
    clock 60 MHz;
    pins {{ pwm: uio[0] push_pull init=0; }}
    thread t_pwm [mode=tx] {{
        repeat 4 {{
            pulse pwm=1 for {hi_ns} ns;
            pulse pwm=0 for {lo_ns} ns;
        }}
        halt;
    }}
}}
"""
        return fam, src, {}, {"hi_ns": hi_ns, "lo_ns": lo_ns}

    if fam == "ppm":
        p_ns = rng.randint(200, 600)
        g1_ns = rng.randint(400, 1200)
        g2_ns = rng.randint(600, 1600)
        src = f"""
protocol A4_PPM_{idx} {{
    clock 60 MHz;
    pins {{ ppm: uio[0] push_pull init=0; }}
    thread t_ppm [mode=tx] {{
        pulse ppm=1 for {p_ns} ns;
        pulse ppm=0 for {g1_ns} ns;
        pulse ppm=1 for {p_ns} ns;
        pulse ppm=0 for {g2_ns} ns;
        halt;
    }}
}}
"""
        return fam, src, {}, {"p_ns": p_ns}

    if fam == "i2c_od":
        hz = rng.choice([400000, 1000000, 1500000])
        src = f"""
protocol A4_I2C_{idx} {{
    clock 60 MHz;
    bitrate {hz} bps;
    pins {{
        sda: uio[0] open_drain init=1;
        scl: uio[1] open_drain init=1;
    }}
    thread t_i2c [mode=tx, bits=8, order=msb] {{
        pull;
        drive sda=0;
        drive scl=0;
        repeat 8 {{
            at_rate bitrate {{
                shift_out sda;
                release scl;
                drive scl=0;
            }}
        }}
        release scl;
        release sda;
        halt;
    }}
}}
"""
        return fam, src, {0: [0xA5]}, {"od_lanes": 0x3, "target_clks": CLOCK_HZ / hz}

    if fam == "onewire_od":
        t_low = rng.randint(300, 900)
        t_rec = rng.randint(300, 900)
        src = f"""
protocol A4_1W_{idx} {{
    clock 60 MHz;
    pins {{ dq: uio[0] open_drain init=1; }}
    thread t_1w [mode=tx] {{
        repeat 4 {{
            drive dq=0;
            delay {t_low} ns;
            release dq;
            delay {t_rec} ns;
        }}
        halt;
    }}
}}
"""
        return fam, src, {}, {"od_lanes": 0x1}

    # multi_thread (2, 3, or 4 threads with mixed rates)
    n_thr = rng.choice([2, 3, 4])
    rates = [rng.choice([500000, 1000000, 1500000, 2000000]) for _ in range(n_thr)]
    pin_lines = "\n        ".join(f"p{t}: uio[{t}] push_pull init=0;" for t in range(n_thr))
    thr_blocks = []
    for t in range(n_thr):
        thr_blocks.append(f"""
    thread t{t} [mode=tx, bits=8, order=lsb] {{
        pull;
        repeat 6 {{
            at_rate {rates[t]} Hz {{
                shift_out p{t};
            }}
        }}
        halt;
    }}""")
    src = f"""
protocol A4_MULTI_{idx} {{
    clock 60 MHz;
    pins {{
        {pin_lines}
    }}
    {"".join(thr_blocks)}
}}
"""
    return fam, src, {t: [0xA5] for t in range(n_thr)}, {"n_thr": n_thr, "rates": rates}


def run_axis4(
    seeds: Sequence[int],
    cases_per_seed: int,
    rtl_pool: List[Dict[str, Any]],
) -> Dict[str, Any]:
    total = 0
    compiled_ok = 0
    rejected_clean = 0
    failures: List[Dict[str, Any]] = []
    fam_counts: Dict[str, int] = {}
    abs_edge_checked = 0

    for seed in seeds:
        rng = random.Random(seed ^ 0xA444)
        for idx in range(cases_per_seed):
            total += 1
            fam, src, tx_init, meta = _gen_axis4_protocol(rng, idx)
            fam_counts[fam] = fam_counts.get(fam, 0) + 1

            # Compile default
            def_err: Optional[str] = None
            cp_def: Optional[CompiledProtocol] = None
            try:
                cp_def = compile_protocol(src, superopt=False)
            except CompilerError as ce:
                def_err = str(ce)
            except Exception as exc:
                failures.append({
                    "axis": 4, "seed": seed, "idx": idx, "fam": fam,
                    "error": f"DEFAULT_UNHANDLED_EXC: {exc}", "src": src,
                })
                continue

            # Pick superoptimizer mode
            mode = rng.choice(["superopt", "abs_edge", "adv_v03", "adv_v04", "uart_abs_edge"])
            if mode == "superopt":
                so_cfg = SuperoptConfig(max_wheels=16, monte_carlo_trials=24, enable_z3_gate=False, time_budget_s=2.0)
            elif mode == "abs_edge":
                so_cfg = SuperoptConfig(abs_edge=True, max_wheels=16, monte_carlo_trials=24, enable_z3_gate=False, time_budget_s=2.0)
            elif mode == "adv_v03":
                so_cfg = SuperoptConfig(adv_superopt=True, hw_rev="v0.3", max_wheels=16, monte_carlo_trials=24, enable_z3_gate=False, time_budget_s=2.0)
            elif mode == "adv_v04":
                so_cfg = SuperoptConfig(adv_superopt=True, hw_rev="v0.4", max_wheels=16, monte_carlo_trials=24, enable_z3_gate=False, time_budget_s=2.0)
            else:
                so_cfg = SuperoptConfig(uart_abs_edge=True, hw_rev=rng.choice(["v0.3", "v0.4"]), max_wheels=16, monte_carlo_trials=24, enable_z3_gate=False, time_budget_s=2.0)

            cp_opt: Optional[CompiledProtocol] = None
            try:
                cp_opt = compile_protocol(src, superopt=True, superopt_config=so_cfg)
            except CompilerError as ce:
                if cp_def is not None:
                    failures.append({
                        "axis": 4, "seed": seed, "idx": idx, "fam": fam, "mode": mode,
                        "error": f"FAIL_CLOSED_VIOLATION: default succeeded but {mode} failed: {ce}",
                        "src": src,
                    })
                else:
                    rejected_clean += 1
                continue
            except Exception as exc:
                failures.append({
                    "axis": 4, "seed": seed, "idx": idx, "fam": fam, "mode": mode,
                    "error": f"OPT_UNHANDLED_EXC ({mode}): {exc}",
                    "trace": traceback.format_exc()[-500:], "src": src,
                })
                continue

            compiled_ok += 1

            # Verify hw_rev propagated cleanly in RTC gate metadata
            so_meta = cp_opt.metadata.get("superopt", {})
            vg = so_meta.get("verification_gates", {})
            if vg.get("rtc_hw_rev") != so_cfg.hw_rev:
                failures.append({
                    "axis": 4, "seed": seed, "idx": idx, "fam": fam, "mode": mode,
                    "error": f"HW_REV_NOT_PROPAGATED: expected {so_cfg.hw_rev} got {vg.get('rtc_hw_rev')}",
                })
                continue

            # Independently simulate BOTH default and optimized on CleanRoomBarrelSim!
            case_err: Optional[str] = None
            for tid, ct_opt in sorted(cp_opt.threads.items()):
                if len(ct_opt.words32) > 128:
                    case_err = f"T{tid} IMEM overflow: {len(ct_opt.words32)}"
                    break
                if meta.get("looping_uart_fd"):
                    t_bit = meta["target_clks"]
                    sim_lim = int(120 + 14 * t_bit + 200)
                    if tid == 1:
                        rx_ln = _pin_lane(ct_opt, "rx", 0)
                        wf_rx = _make_async_wave(0xA5, 8, t_bit, start_clk=60.0, idle_level=1, lsb_first=True, lane=rx_ln)
                        tr_opt = _sim_compiled_thread(
                            ct_opt, cp_opt.wheel, init_wheel_idx=0,
                            ext_in_fn=wf_rx, init_ext_in=0xF, max_cycles=sim_lim,
                        )
                        if tr_opt.od_violations > 0 or not tr_opt.rx_pushed or tr_opt.rx_pushed[0][1] != 0xA5:
                            case_err = f"T{tid} UART_FD RX decode failed ({mode}): got={tr_opt.rx_pushed}"
                            break
                    else:
                        tr_opt = _sim_compiled_thread(
                            ct_opt, cp_opt.wheel, init_wheel_idx=0,
                            tx_fifo_init=[0xA5], max_cycles=sim_lim,
                        )
                        tx_ln = _pin_lane(ct_opt, "tx", 0)
                        l_tx = [b for _, b, _ in _lane_transitions(tr_opt.pin_changes, tx_ln)]
                        # 0xA5 LSB-first with start=0, stop=1: init=1, start=0, 1, 0, 1, 0, 0, 1, 0, 1, stop=1 -> [1,0,1,0,1,0,1,0,1]
                        if tr_opt.od_violations > 0 or l_tx != [1, 0, 1, 0, 1, 0, 1, 0, 1]:
                            case_err = f"T{tid} UART_FD TX bits mismatch ({mode}): got={l_tx}"
                            break
                    continue

                tr_opt = _sim_compiled_thread(
                    ct_opt, cp_opt.wheel, init_wheel_idx=0,
                    tx_fifo_init=tx_init.get(tid, []), max_cycles=12000,
                )
                if tr_opt.od_violations > 0:
                    case_err = f"T{tid} opt od_violations={tr_opt.od_violations}"
                    break
                if not tr_opt.halted:
                    case_err = f"T{tid} opt did not halt in 12000 clks"
                    break

                if "od_lanes" in meta:
                    od_pins = ("sda", "scl") if fam == "i2c_od" else ("dq",)
                    req_od = 0
                    for pn in od_pins:
                        req_od |= (1 << _pin_lane(ct_opt, pn, 0))
                    if (ct_opt.lanecfg & req_od) != req_od:
                        case_err = f"T{tid} stripped OD mask: req=0x{req_od:X} lanecfg=0x{ct_opt.lanecfg:04X}"
                        break

                if cp_def is not None and tid in cp_def.threads:
                    ct_def = cp_def.threads[tid]
                    tr_def = _sim_compiled_thread(
                        ct_def, cp_def.wheel, init_wheel_idx=0,
                        tx_fifo_init=tx_init.get(tid, []), max_cycles=12000,
                    )
                    if tr_def.halted:
                        # Exact ordered pin-transition equivalence (ignoring absolute timestamps, checking values & OE)
                        seq_def = [(wo, we) for _, wo, we in tr_def.pin_changes]
                        seq_opt = [(wo, we) for _, wo, we in tr_opt.pin_changes]
                        if seq_def != seq_opt:
                            case_err = f"T{tid} SEMANTIC_DIVERGENCE ({mode}): def={seq_def[:12]} opt={seq_opt[:12]}"
                            break

                # Check Manchester half-bit symmetry (0 asymmetric pulse corruption!)
                if meta.get("manch"):
                    l0 = _lane_transitions(tr_opt.pin_changes, 0)
                    # With 0xFF (8 identical bits), every half-bit toggles! (16 half-bits -> >=15 intervals)
                    durs = [l0[i + 1][0] - l0[i][0] for i in range(1, len(l0) - 1)]
                    if len(durs) >= 8:
                        gaps_t = wheel_gap_profile(tuple(cp_opt.wheel), tid)
                        d_max_t = max(gaps_t)
                        step_q = max(d_max_t * (ct_opt.div + 1), d_max_t)
                        # Adjacent half-bit imbalance must never exceed 1 slot quantization + 1 clk!
                        if (max(durs) - min(durs)) > step_q + d_max_t:
                            case_err = (
                                f"T{tid} MANCHESTER_ASYMMETRY ({mode}): durs={durs} "
                                f"span={max(durs)-min(durs)} > {step_q + d_max_t}"
                            )
                            break

                # Check cumulative edge drift under abs_edge_opt when unrolled!
                ae_meta = cp_opt.metadata.get("abs_edge_opt", {}).get(str(tid))
                if isinstance(ae_meta, dict) and ae_meta.get("used_abs_edge") and fam == "nrz_uart":
                    abs_edge_checked += 1
                    l0 = _lane_transitions(tr_opt.pin_changes, 0)
                    # For 0xA5 (0b10100101), start=0 then alternating bits produce clear transitions
                    # Check edge displacement against ideal target_clks grid!
                    target_c = meta["target_clks"]
                    gaps_t = wheel_gap_profile(tuple(cp_opt.wheel), tid)
                    d_max_t = max(gaps_t)
                    if len(l0) >= 4:
                        t0_edge = l0[1][0]  # start bit falling edge
                        # Measure residual against nearest integer multiple of target_c
                        max_disp = 0.0
                        for clk_e, _, _ in l0[2:]:
                            rel = clk_e - t0_edge
                            k_near = round(rel / target_c)
                            disp = abs(rel - k_near * target_c)
                            if disp > max_disp:
                                max_disp = disp
                        # Bresenham bound on wheel with max gap d_max: <= d_max/2 + 0.5 (plus wheel jitter if uneven)
                        d_min_t = min(gaps_t)
                        allowed = (d_max_t / 2.0) + 0.5 + (d_max_t - d_min_t) + 1e-6
                        if max_disp > allowed:
                            case_err = (
                                f"T{tid} ABS_EDGE_DRIFT_EXCEEDED ({mode}): max_disp={max_disp:.3f} > "
                                f"allowed={allowed:.3f} (wheel={cp_opt.wheel}, target={target_c:.3f})"
                            )
                            break

            if case_err:
                failures.append({
                    "axis": 4, "seed": seed, "idx": idx, "fam": fam, "mode": mode,
                    "wheel": cp_opt.wheel, "error": case_err, "src": src,
                })
            elif len([x for x in rtl_pool if x["axis"] == 4]) < 32 and (idx % 10 == 0):
                rtl_pool.append({
                    "axis": 4, "tag": f"a4_{fam}_{mode}_{idx}",
                    "compiled": cp_opt, "tx_init": tx_init, "run_clks": 700,
                })

    return {
        "axis": 4,
        "name": "Full --superopt / --abs-edge / --adv-superopt Equivalence & Wire-Timing",
        "total": total,
        "compiled_ok": compiled_ok,
        "rejected_clean": rejected_clean,
        "abs_edge_drift_verified": abs_edge_checked,
        "failures": len(failures),
        "families": fam_counts,
        "sample_failures": failures[:10],
    }


# =============================================================================
# Axis 5: `adv_superopt.py` Direct Hostile Fuzzer (`v0.3` and `v0.4`)
# =============================================================================
def _make_async_wave(
    byte_val: int,
    n_bits: int,
    period_clks: float,
    start_clk: float,
    *,
    idle_level: int,
    lsb_first: bool,
    lane: int,
) -> Callable[[int], int]:
    start_lvl = 1 - idle_level

    def _fn(cyc: int) -> int:
        if cyc < start_clk:
            b = idle_level
        else:
            k = int((cyc - start_clk) / period_clks)
            if k == 0:
                b = start_lvl
            elif 1 <= k <= n_bits:
                bit_i = (k - 1) if lsb_first else (n_bits - k)
                b = (byte_val >> bit_i) & 1
            else:
                b = idle_level
        return (b << lane) | (0xF & ~(1 << lane))

    return _fn


def run_axis5(
    seeds: Sequence[int],
    cases_per_seed: int,
    rtl_pool: List[Dict[str, Any]],
) -> Dict[str, Any]:
    total = 0
    passed = 0
    failures: List[Dict[str, Any]] = []
    subkind_counts: Dict[str, int] = {}

    for seed in seeds:
        rng = random.Random(seed ^ 0xA555)
        for idx in range(cases_per_seed):
            total += 1
            # 120 rx (60/seed), 120 tx (60/seed), 80 spi (40/seed), 80 joint 4-thread (40/seed) -> 200/seed = 400 total
            if idx < 60:
                subkind = "adv_rx"
                subkind_counts[subkind] = subkind_counts.get(subkind, 0) + 1
                wheel = _random_any_wheel(rng, [0], min_len=3, max_len=8)
                period = round(rng.uniform(12.0, 80.0), 3)
                n_bits = rng.choice([4, 6, 8, 10])
                idle_level = rng.choice([0, 1])
                lsb_first = rng.choice([True, False])
                lane = rng.choice([0, 2])
                try:
                    res = synthesize_adversarial_rx(
                        period_clks=period, wheel=wheel, tid=0, n_bits=n_bits,
                        idle_level=idle_level, lsb_first=lsb_first, lane=lane,
                        verify_z3=False,
                    )
                except Exception as exc:
                    failures.append({
                        "axis": 5, "seed": seed, "idx": idx, "subkind": subkind,
                        "wheel": wheel, "period": period, "error": f"EXC: {exc}",
                    })
                    continue

                if len(res.words32) > 128 or len(res.words32) == 0:
                    failures.append({"axis": 5, "seed": seed, "idx": idx, "subkind": subkind, "error": f"BAD_IMEM={len(res.words32)}"})
                    continue

                # Clean-room decode check across ALL wheel phases!
                mask = (1 << n_bits) - 1
                test_word = 0x2A5 & mask
                rx_err = None
                for phase in range(len(wheel)):
                    wf = _make_async_wave(
                        test_word, n_bits, period, start_clk=40.0,
                        idle_level=idle_level, lsb_first=lsb_first, lane=lane,
                    )
                    sim = CleanRoomBarrelSim(
                        words32=res.words32, wheel=wheel, tid=0, div=res.div,
                        shift=res.shift, init_out=0, init_oe=0, od_mask=0,
                        init_wheel_idx=phase, init_ext_in=(0xF if idle_level else (0xF & ~(1 << lane))),
                        use_2ff_sync=True,
                    )
                    tr = sim.run(max_cycles=int(40 + (n_bits + 4) * period + 300), ext_in_fn=wf)
                    if res.guaranteed_displacement_clks > 1.0:
                        if not tr.rx_pushed or tr.rx_pushed[0][1] != test_word:
                            rx_err = (
                                f"phase={phase} DECODE_FAIL (claimed disp={res.guaranteed_displacement_clks:.2f}): "
                                f"exp=0x{test_word:X} got={tr.rx_pushed}"
                            )
                            break
                if rx_err:
                    failures.append({
                        "axis": 5, "seed": seed, "idx": idx, "subkind": subkind,
                        "wheel": wheel, "period": period, "n_bits": n_bits,
                        "structure": res.structure_kind, "error": rx_err,
                    })
                else:
                    passed += 1

            elif idx < 120:
                subkind = "adv_tx"
                subkind_counts[subkind] = subkind_counts.get(subkind, 0) + 1
                wheel = _random_any_wheel(rng, [0], min_len=3, max_len=8)
                family = rng.choice(["async", "nrz", "manch", "pwm"])
                period = round(rng.uniform(12.0, 80.0), 3)
                n_bits = 8
                try:
                    res = synthesize_adversarial_tx(
                        period_clks=period, wheel=wheel, tid=0, n_bits=n_bits,
                        family=family, verify_z3=False,
                    )
                except Exception as exc:
                    failures.append({
                        "axis": 5, "seed": seed, "idx": idx, "subkind": subkind,
                        "wheel": wheel, "family": family, "period": period, "error": f"EXC: {exc}",
                    })
                    continue

                if len(res.words32) > 128 or len(res.words32) == 0:
                    failures.append({"axis": 5, "seed": seed, "idx": idx, "subkind": subkind, "error": f"BAD_IMEM={len(res.words32)}"})
                    continue

                # Clean-room edge check on CleanRoomBarrelSim!
                sim = CleanRoomBarrelSim(
                    words32=res.words32, wheel=wheel, tid=0, div=res.div,
                    shift=res.shift, init_out=0x1, init_oe=0x1, od_mask=0,
                    init_wheel_idx=0, tx_fifo_init=[0xA5, 0x5A],
                )
                tr = sim.run(max_cycles=int((n_bits + 6) * period + 400))
                if len(tr.tx_events) < n_bits:
                    failures.append({
                        "axis": 5, "seed": seed, "idx": idx, "subkind": subkind,
                        "wheel": wheel, "family": family, "period": period,
                        "error": f"TOO_FEW_TX_EVENTS: {len(tr.tx_events)} < {n_bits}",
                    })
                    continue
                passed += 1
                if len([x for x in rtl_pool if x["axis"] == 5]) < 24 and (idx % 5 == 0):
                    ct_tx = CompiledThread(
                        tid=0, role=f"adv_tx_{family}", words32=list(res.words32),
                        words_u16=[x for w in res.words32 for x in (w & 0xFFFF, (w >> 16) & 0xFFFF)],
                        labels={}, div=res.div, shift=res.shift, lanecfg=0x0110,
                        lanein0=0, lanein1=0, start_pc=0, trap_pc=0,
                    )
                    cp_tx = CompiledProtocol(
                        name=f"ADV_TX_{idx}", description="adv_superopt tx", clock_hz=CLOCK_HZ,
                        wheel=list(wheel), threads={0: ct_tx}, pinsel=[(0, 1, 0, 0)],
                    )
                    rtl_pool.append({
                        "axis": 5, "tag": f"a5_tx_{family}_{idx}",
                        "compiled": cp_tx, "tx_init": {0: [0xA5, 0x5A]}, "run_clks": 500,
                    })

            elif idx < 160:
                subkind = "adv_spi_rx"
                subkind_counts[subkind] = subkind_counts.get(subkind, 0) + 1
                wheel = _random_any_wheel(rng, [0], min_len=3, max_len=8)
                spi_mode = rng.choice([0, 1, 2, 3])
                gaps = wheel_gap_profile(tuple(wheel), 0)
                d_max = max(gaps)
                half_p = rng.randint(max(5, d_max + 2), 24)
                try:
                    res = synthesize_spi_target_rx(
                        half_period_clks=half_p, wheel=wheel, tid=0, n_bits=8,
                        spi_mode=spi_mode, verify_z3=False,
                    )
                except Exception as exc:
                    failures.append({
                        "axis": 5, "seed": seed, "idx": idx, "subkind": subkind,
                        "wheel": wheel, "spi_mode": spi_mode, "half_p": half_p, "error": f"EXC: {exc}",
                    })
                    continue

                if len(res.words32) > 128 or len(res.words32) == 0:
                    failures.append({"axis": 5, "seed": seed, "idx": idx, "subkind": subkind, "error": f"BAD_IMEM={len(res.words32)}"})
                    continue

                # Replay synthetic SPI waveform (MOSI=L0, SCK=L1, CS_n=L2) on CleanRoomBarrelSim!
                cpol = (spi_mode >> 1) & 1
                cpha = spi_mode & 1
                tx_byte = 0xA5
                t0_spi = 30
                hp_sim = max(half_p, int(math.ceil(res.min_half_period_clks)) + 1)

                def _spi_wave(cyc: int, cpol_v: int = cpol, cpha_v: int = cpha, hp: int = hp_sim) -> int:
                    if cyc < t0_spi:
                        return (1 << 2) | (cpol_v << 1) | 0
                    rel = cyc - t0_spi
                    # 16 half-periods (8 bits)
                    edge_idx = rel // hp
                    if edge_idx >= 16:
                        return (1 << 2) | (cpol_v << 1) | 0
                    bit_i = edge_idx // 2
                    mosi = (tx_byte >> (7 - bit_i)) & 1
                    if cpha_v == 0:
                        # Data valid at start of bit; first edge (odd edge_idx) is sample edge
                        sck = (1 - cpol_v) if (edge_idx % 2 == 1) else cpol_v
                    else:
                        # First edge (even edge_idx) shifts, second edge (odd) samples
                        sck = (1 - cpol_v) if (edge_idx % 2 == 0) else cpol_v
                    return (0 << 2) | (sck << 1) | mosi

                sim = CleanRoomBarrelSim(
                    words32=res.words32, wheel=wheel, tid=0, div=res.div,
                    shift=res.shift, init_out=0, init_oe=0, od_mask=0,
                    init_wheel_idx=0, init_ext_in=(1 << 2) | (cpol << 1), use_2ff_sync=True,
                )
                tr = sim.run(max_cycles=t0_spi + 18 * hp_sim + 120, ext_in_fn=_spi_wave)
                if res.all_phases_pass and (not tr.rx_pushed or tr.rx_pushed[0][1] != tx_byte):
                    failures.append({
                        "axis": 5, "seed": seed, "idx": idx, "subkind": subkind,
                        "wheel": wheel, "spi_mode": spi_mode, "half_p": half_p,
                        "min_hp": res.min_half_period_clks, "struct": res.structure_kind,
                        "error": f"SPI_DECODE_FAIL: exp=0x{tx_byte:02X} got={tr.rx_pushed}",
                    })
                else:
                    passed += 1

            else:
                # Joint 4-thread bundle synthesis for BOTH hw_rev="v0.3" and "v0.4"
                hw_rev = "v0.3" if (idx % 2 == 0) else "v0.4"
                subkind = f"joint_4t_{hw_rev}"
                subkind_counts[subkind] = subkind_counts.get(subkind, 0) + 1
                specs: List[LaneSpec] = []
                for t in range(4):
                    kind = rng.choice(["async_rx", "async_tx", "nrz_tx", "manch_tx", "pwm_tx", "spi_rx"])
                    p_clks = round(rng.uniform(16.0, 64.0), 2)
                    if kind == "async_rx":
                        specs.append(LaneSpec(
                            name=f"rx{t}", family="async", direction="rx", period_clks=p_clks,
                            n_bits=8,
                            uses_dma=(t == 0 and rng.choice([True, False])),
                        ))
                    elif kind == "spi_rx":
                        specs.append(LaneSpec(
                            name=f"spi{t}", family="spi_target", direction="rx", period_clks=round(rng.uniform(16.0, 48.0), 2),
                            n_bits=8, spi_mode=rng.choice([0, 3]),
                        ))
                    else:
                        fam_n = kind.split("_")[0]
                        specs.append(LaneSpec(
                            name=f"{fam_n}{t}", family=fam_n, direction="tx", period_clks=p_clks,
                            n_bits=8, uses_dma=(t == 1 and rng.choice([True, False])),
                        ))
                try:
                    jres = synthesize_joint_4thread_bundle(
                        specs, hw_rev=hw_rev, max_wheel_len=8, verify_z3=False, max_time_ms=200.0,
                    )
                except Exception as exc:
                    failures.append({
                        "axis": 5, "seed": seed, "idx": idx, "subkind": subkind,
                        "error": f"JOINT_EXC: {exc}", "trace": traceback.format_exc()[-500:],
                    })
                    continue

                j_err = None
                if jres.hw_rev != hw_rev or jres.rtc_gate.hw_rev != hw_rev:
                    j_err = f"HW_REV_MISMATCH: req={hw_rev} got={jres.hw_rev}/{jres.rtc_gate.hw_rev}"
                elif len(jres.wheel) < 4 or len(jres.wheel) > 8:
                    j_err = f"BAD_WHEEL_LEN: {jres.wheel}"
                else:
                    for tid_j, prog_d in jres.thread_programs.items():
                        w_list = prog_d["words32"]
                        if len(w_list) > 128 or len(w_list) == 0:
                            j_err = f"T{tid_j} BAD_IMEM={len(w_list)}"
                            break
                    # Check v0.4 BE drain loop policy
                    any_dma = any(sp.uses_dma for sp in specs)
                    exp_be = (35 if any_dma else 26) if hw_rev == "v0.4" else 35
                    if j_err is None and jres.rtc_gate.be_rx_drain_loop_clks != exp_be:
                        j_err = f"BE_DRAIN_POLICY_MISMATCH: hw_rev={hw_rev} any_dma={any_dma} exp={exp_be} got={jres.rtc_gate.be_rx_drain_loop_clks}"
                    # Independently verify every admitted TX thread in jres on CleanRoomBarrelSim!
                    if j_err is None and jres.feasible:
                        for tid_j, prog_d in jres.thread_programs.items():
                            if specs[tid_j].direction == "tx":
                                sim_j = CleanRoomBarrelSim(
                                    words32=prog_d["words32"], wheel=jres.wheel, tid=tid_j,
                                    div=prog_d["div"], shift=prog_d["shift"],
                                    init_out=0x1, init_oe=0x1, od_mask=0,
                                    init_wheel_idx=0, tx_fifo_init=[0xA5, 0x5A],
                                )
                                tr_j = sim_j.run(max_cycles=int(specs[tid_j].period_clks * 12 + 300))
                                if len(tr_j.tx_events) < 4:
                                    j_err = f"T{tid_j} JOINT_TX_NO_EVENTS: {len(tr_j.tx_events)}"
                                    break
                if j_err:
                    failures.append({"axis": 5, "seed": seed, "idx": idx, "subkind": subkind, "error": j_err})
                else:
                    passed += 1
                    # Also pick some 4-thread TX/mixed bundles for Axis 6 live RTL replay!
                    if (
                        jres.feasible
                        and len([x for x in rtl_pool if x["axis"] == 5]) < 24
                        and all(sp.direction == "tx" for sp in specs[:2])
                    ):
                        ct_map: Dict[int, CompiledThread] = {}
                        pinsel_j: List[Tuple[int, int, int, int]] = []
                        tx_init_j: Dict[int, List[int]] = {}
                        for tid_j in range(4):
                            prog_d = jres.thread_programs[tid_j]
                            w32_j = prog_d["words32"]
                            if specs[tid_j].direction == "tx":
                                ct_map[tid_j] = CompiledThread(
                                    tid=tid_j, role=specs[tid_j].name, words32=list(w32_j),
                                    words_u16=[x for w in w32_j for x in (w & 0xFFFF, (w >> 16) & 0xFFFF)],
                                    labels={}, div=prog_d["div"], shift=prog_d["shift"],
                                    lanecfg=0x0110, lanein0=0, lanein1=0, start_pc=0, trap_pc=0,
                                )
                                pinsel_j.append((tid_j, 1, tid_j, 0))
                                tx_init_j[tid_j] = [0xA5, 0x5A]
                        if ct_map:
                            cp_j = CompiledProtocol(
                                name=f"A5_JOINT_{idx}", description="joint 4t", clock_hz=CLOCK_HZ,
                                wheel=list(jres.wheel), threads=ct_map, pinsel=pinsel_j,
                            )
                            rtl_pool.append({
                                "axis": 5, "tag": f"a5_joint_{hw_rev}_{idx}",
                                "compiled": cp_j, "tx_init": tx_init_j, "run_clks": 400,
                            })

    return {
        "axis": 5,
        "name": "adv_superopt.py Direct Hostile Fuzzer (v0.3 & v0.4)",
        "total": total,
        "passed": passed,
        "failures": len(failures),
        "subkinds": subkind_counts,
        "sample_failures": failures[:10],
    }


# =============================================================================
# Axis 6: Live Frozen `5c15dbb` RTL Differential Replays via `iverilog`/`vvp`
# =============================================================================
_TB_DIFF_VERILOG = r"""
`timescale 1ns/1ps
module tb_hostile_diff_v0313;
  reg clk = 1'b0;
  always #8.333 clk = ~clk;

  reg        rst_n = 1'b0;
  reg        ena   = 1'b1;
  reg  [7:0] ui_spi = 8'b0100_0000;
  reg  [4:0] ui_ext = 5'b00000;
  wire [7:0] ui_in  = {ui_spi[7:5], ui_ext};
  wire [7:0] uo_out;
  reg  [7:0] uio_ext_oe  = 8'h00;
  reg  [7:0] uio_ext_val = 8'hFF;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_in;

  genvar gi;
  generate
    for (gi = 0; gi < 8; gi = gi + 1) begin : g_pad
      assign uio_in[gi] = uio_oe[gi] ? uio_out[gi] : (uio_ext_oe[gi] ? uio_ext_val[gi] : 1'b1);
    end
  endgenerate

  tt_um_lucasew0_braavos_v02 u_dut (
    .ui_in  (ui_in),
    .uo_out (uo_out),
    .uio_in (uio_in),
    .uio_out(uio_out),
    .uio_oe (uio_oe),
    .ena    (ena),
    .clk    (clk),
    .rst_n  (rst_n)
  );

  task spi_byte_w;
    input [7:0] b;
    integer i;
    begin
      for (i = 7; i >= 0; i = i - 1) begin
        ui_spi[5] = b[i];
        repeat (2) @(posedge clk);
        ui_spi[7] = 1'b1;
        repeat (2) @(posedge clk);
        ui_spi[7] = 1'b0;
      end
    end
  endtask

  task spi_write16;
    input [15:0] addr;
    input [15:0] data;
    begin
      ui_spi[6] = 1'b0;
      repeat (2) @(posedge clk);
      spi_byte_w(8'h02);
      spi_byte_w(addr[15:8]);
      spi_byte_w(addr[7:0]);
      spi_byte_w(data[15:8]);
      spi_byte_w(data[7:0]);
      repeat (2) @(posedge clk);
      ui_spi[6] = 1'b1;
      repeat (2) @(posedge clk);
    end
  endtask

  reg [1023:0] init_path, trace_path;
  integer run_clks, od_pin_mask;
  integer fd_i, fd_t, rc;
  reg [15:0] w_addr, w_data;
  reg        rec_en;
  reg        started;
  integer    clk_rel;
  integer    xz_leaks;
  integer    od_viols;
  reg [7:0]  prev_uout, prev_uoe;

  initial begin
    rec_en      = 1'b0;
    started     = 1'b0;
    clk_rel     = 0;
    xz_leaks    = 0;
    od_viols    = 0;
    od_pin_mask = 0;
    if (!$value$plusargs("INIT_FILE=%s", init_path))   init_path   = "init.txt";
    if (!$value$plusargs("TRACE_FILE=%s", trace_path)) trace_path  = "trace.txt";
    if (!$value$plusargs("RUN_CLKS=%d", run_clks))     run_clks    = 400;
    if (!$value$plusargs("OD_PIN_MASK=%h", od_pin_mask)) od_pin_mask = 0;

    rst_n = 1'b0;
    repeat (10) @(posedge clk);
    rst_n = 1'b1;
    repeat (6) @(posedge clk);

    fd_t = $fopen(trace_path, "w");
    fd_i = $fopen(init_path, "r");
    if (fd_i != 0) begin
      while (!$feof(fd_i)) begin
        rc = $fscanf(fd_i, "%h %h\n", w_addr, w_data);
        if (rc == 2) begin
          spi_write16(w_addr, w_data);
        end
      end
      $fclose(fd_i);
    end

    repeat (run_clks) @(posedge clk);
    rec_en = 1'b0;
    if (fd_t != 0) $fclose(fd_t);
    $display("STATS xz_leaks=%0d od_viols=%0d clk_rel=%0d", xz_leaks, od_viols, clk_rel);
    $finish;
  end

  always @(posedge clk) begin
    if (!started && (u_dut.u_core.t_running != 4'b0000)) begin
      started   <= 1'b1;
      rec_en    <= 1'b1;
      clk_rel   <= 1;
      prev_uout <= uio_out;
      prev_uoe  <= uio_oe;
      $display("START wheel_idx=%0d running=%01x", u_dut.u_core.wheel_idx, u_dut.u_core.t_running);
      if (fd_t != 0) $fwrite(fd_t, "0 %02x %02x\n", uio_out, uio_oe);
    end else if (rec_en) begin
      if (^uio_out === 1'bx || ^uio_oe === 1'bx)
        xz_leaks <= xz_leaks + 1;
      if (((uio_oe & uio_out) & od_pin_mask[7:0]) != 8'h00)
        od_viols <= od_viols + 1;
      if (uio_out !== prev_uout || uio_oe !== prev_uoe) begin
        if (fd_t != 0) $fwrite(fd_t, "%0d %02x %02x\n", clk_rel, uio_out, uio_oe);
        prev_uout <= uio_out;
        prev_uoe  <= uio_oe;
      end
      clk_rel <= clk_rel + 1;
    end
  end
endmodule
"""

_DIFF_VVP_CACHE: Optional[Path] = None


def _get_diff_vvp() -> Path:
    global _DIFF_VVP_CACHE
    if _DIFF_VVP_CACHE is not None and _DIFF_VVP_CACHE.exists():
        return _DIFF_VVP_CACHE
    iverilog = shutil.which("iverilog")
    if not iverilog:
        raise RuntimeError("iverilog not found on PATH")
    h = hashlib.sha256(_TB_DIFF_VERILOG.encode("utf-8")).hexdigest()[:12]
    bdir = Path(tempfile.gettempdir()) / "braavos_hostile_diff_v0313"
    bdir.mkdir(parents=True, exist_ok=True)
    tb_p = bdir / f"tb_diff_{h}.v"
    vvp_p = bdir / f"tb_diff_{h}.vvp"
    if not vvp_p.exists():
        tb_p.write_text(_TB_DIFF_VERILOG, encoding="utf-8")
        sources = [
            _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            _V01_SRC / "braavos_host_spi.v",
            _V01_SRC / "braavos_fifo.v",
            _V01_SRC / "braavos_crc.v",
            _V01_SRC / "braavos_byte_engine.v",
            _V01_SRC / "sram_bb.v",
            _RTL_DIR / "braavos_v02_barrel_core.v",
            _RTL_DIR / "braavos_v02_pin_fe.v",
            _RTL_DIR / "braavos_v02_la_fuzzer.v",
            _RTL_DIR / "braavos_v02_dpll.v",
            _RTL_DIR / "ext1_pin_glitch_filter.v",
            _RTL_DIR / "ext2_thread_xbar_dma.v",
            _RTL_DIR / "ext3_tcam_auto_fuzzer.v",
            _RTL_DIR / "braavos_pair.v",
            _RTL_DIR / "braavos_v02_top.v",
            tb_p,
        ]
        res = subprocess.run(
            [iverilog, "-g2005", "-DFUNCTIONAL", "-DSIM", f"-I{_RTL_DIR}", "-o", str(vvp_p), *[str(s) for s in sources]],
            capture_output=True, text=True, check=False,
        )
        if res.returncode != 0:
            raise RuntimeError(f"iverilog compile failed:\n{res.stdout}\n{res.stderr}")
    _DIFF_VVP_CACHE = vvp_p
    return vvp_p


def _build_rtl_init_ops(cp: CompiledProtocol, tx_init: Dict[int, List[int]]) -> Tuple[List[Tuple[int, int]], int]:
    """Build ordered Host SPI write sequence to load `cp` into `tt_um_lucasew0_braavos_v02`."""
    ops: List[Tuple[int, int]] = []
    # 1. Stop all threads & disable wheel while loading IMEM
    ops.append((D.csr_addr(D.G_CTRL), 0x00F0))
    ops.append((D.csr_addr(D.TDM_CFG), 0x0000))

    # 2. Load IMEM words for every active thread using exact SRAM code address
    for tid, ct in sorted(cp.threads.items()):
        base_addr = D.code_addr_lo(tid, 0)
        for i, u16 in enumerate(ct.words_u16):
            ops.append((base_addr + i, u16 & 0xFFFF))

    # 3. Program thread CSRs + prefill TX FIFOs
    run_mask = 0
    for tid, ct in sorted(cp.threads.items()):
        run_mask |= (1 << tid)
        pc_cfg = ((ct.trap_pc & 0x7F) << 8) | (ct.start_pc & 0x7F)
        ops.append((D.thr_csr(tid, D.T_PC_CFG), pc_cfg))
        ops.append((D.thr_csr(tid, D.T_DIV), ct.div & 0xFFFF))
        ops.append((D.thr_csr(tid, D.T_SHIFT), ct.shift & 0xFFFF))
        ops.append((D.thr_csr(tid, D.T_LANECFG), ct.lanecfg & 0xFFFF))
        ops.append((D.thr_csr(tid, D.T_LANEIN0), ct.lanein0 & 0xFFFF))
        ops.append((D.thr_csr(tid, D.T_LANEIN1), ct.lanein1 & 0xFFFF))
        for w_tx in tx_init.get(tid, []):
            ops.append((D.thr_csr(tid, D.T_TXDATA), w_tx & 0xFFFF))

    # 4. Program PINSEL & compute OD pin mask across uio[0..7]
    od_pin_mask = 0
    for pin_idx, en, tid, lane in cp.pinsel:
        ops.append((D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane)))
        if en and 0 <= pin_idx < 8 and tid in cp.threads:
            if (cp.threads[tid].lanecfg >> lane) & 1:
                od_pin_mask |= (1 << pin_idx)

    # 5. Program TDM wheel & enable it, then launch all active threads simultaneously via G_CTRL!
    tdm_cfg, w0, w1 = D.pack_wheel(cp.wheel)
    ops.append((D.csr_addr(D.TDM_WHEEL0), w0 & 0xFFFF))
    ops.append((D.csr_addr(D.TDM_WHEEL1), w1 & 0xFFFF))
    ops.append((D.csr_addr(D.TDM_CFG), tdm_cfg & 0xFFFF))
    ops.append((D.csr_addr(D.G_CTRL), run_mask & 0xF))
    return ops, od_pin_mask


def _replay_one_live_rtl(item: Dict[str, Any], vvp_p: Path) -> Optional[Dict[str, Any]]:
    cp: CompiledProtocol = item["compiled"]
    tx_init: Dict[int, List[int]] = item["tx_init"]
    run_clks: int = item["run_clks"]
    ops, od_pin_mask = _build_rtl_init_ops(cp, tx_init)

    with tempfile.TemporaryDirectory(prefix="braavos_diff_") as tmp:
        td = Path(tmp)
        init_f = td / "init.txt"
        trace_f = td / "trace.txt"
        init_f.write_text("\n".join(f"{a:04x} {d:04x}" for a, d in ops) + "\n", encoding="utf-8")
        res = subprocess.run(
            [
                "vvp", str(vvp_p),
                f"+INIT_FILE={init_f}",
                f"+TRACE_FILE={trace_f}",
                f"+RUN_CLKS={run_clks}",
                f"+OD_PIN_MASK={od_pin_mask:02x}",
            ],
            capture_output=True, text=True, check=False,
        )
        if res.returncode != 0:
            return {"tag": item["tag"], "axis": item["axis"], "error": f"VVP_FAIL: {res.stderr[:300]}"}

        start_wheel_idx: Optional[int] = None
        xz_leaks = 0
        od_viols = 0
        total_rtl_clks = 0
        for line in res.stdout.splitlines():
            p = line.strip().split()
            if not p:
                continue
            if p[0] == "START":
                for kv in p[1:]:
                    k, v = kv.split("=")
                    if k == "wheel_idx":
                        start_wheel_idx = int(v)
            elif p[0] == "STATS":
                for kv in p[1:]:
                    k, v = kv.split("=")
                    if k == "xz_leaks":
                        xz_leaks = int(v)
                    elif k == "od_viols":
                        od_viols = int(v)
                    elif k == "clk_rel":
                        total_rtl_clks = int(v)

        if start_wheel_idx is None:
            return {"tag": item["tag"], "axis": item["axis"], "error": "RTL_NEVER_STARTED"}
        if xz_leaks > 0:
            return {"tag": item["tag"], "axis": item["axis"], "error": f"XZ_LEAKS={xz_leaks}"}
        if od_viols > 0:
            return {"tag": item["tag"], "axis": item["axis"], "error": f"RTL_OD_VIOLS={od_viols}"}

        rtl_events: List[Tuple[int, int, int]] = []
        for line in trace_f.read_text(encoding="utf-8").splitlines():
            p = line.strip().split()
            if len(p) == 3:
                rtl_events.append((int(p[0]), int(p[1], 16), int(p[2], 16)))

    # Build exact cycle-by-cycle CleanRoomBarrelSim prediction mapped through cp.pinsel!
    sim_horizon = max(1, min(run_clks, total_rtl_clks))
    pin_map: Dict[int, Tuple[int, int]] = {}
    for pin_idx, en, tid, lane in cp.pinsel:
        if en and 0 <= pin_idx < 8 and tid in cp.threads:
            pin_map[pin_idx] = (tid, lane)

    # Simulate each active thread on CleanRoomBarrelSim starting at exact RTL `start_wheel_idx`!
    sim_by_tid: Dict[int, List[Tuple[int, int]]] = {}
    for tid, ct in cp.threads.items():
        tr = _sim_compiled_thread(
            ct, cp.wheel, init_wheel_idx=start_wheel_idx,
            tx_fifo_init=tx_init.get(tid, []), max_cycles=sim_horizon + 4,
        )
        # Expand pin_changes into cycle array [0..sim_horizon]
        arr: List[Tuple[int, int]] = [(0, 0)] * (sim_horizon + 1)
        cur_o, cur_e = tr.pin_changes[0][1], tr.pin_changes[0][2]
        ev_idx = 0
        for c in range(sim_horizon + 1):
            while ev_idx < len(tr.pin_changes) and tr.pin_changes[ev_idx][0] <= c:
                cur_o, cur_e = tr.pin_changes[ev_idx][1], tr.pin_changes[ev_idx][2]
                ev_idx += 1
            arr[c] = (cur_o, cur_e)
        sim_by_tid[tid] = arr

    # Expand RTL trace into cycle array [0..sim_horizon]
    rtl_arr: List[Tuple[int, int]] = [(0, 0)] * (sim_horizon + 1)
    if rtl_events:
        cur_ro, cur_re = rtl_events[0][1], rtl_events[0][2]
        ri = 0
        for c in range(sim_horizon + 1):
            while ri < len(rtl_events) and rtl_events[ri][0] <= c:
                cur_ro, cur_re = rtl_events[ri][1], rtl_events[ri][2]
                ri += 1
            rtl_arr[c] = (cur_ro, cur_re)

    # Compare EVERY SINGLE CYCLE (0-clock tolerance!) on all mapped uio[0..7] pins!
    check_mask = 0
    for pin_idx in pin_map:
        check_mask |= (1 << pin_idx)

    for c in range(sim_horizon):
        exp_uout = 0
        exp_uoe = 0
        for pin_idx, (tid, lane) in pin_map.items():
            o4, e4 = sim_by_tid[tid][c]
            if (o4 >> lane) & 1:
                exp_uout |= (1 << pin_idx)
            if (e4 >> lane) & 1:
                exp_uoe |= (1 << pin_idx)
        got_uout, got_uoe = rtl_arr[c]
        if ((got_uout ^ exp_uout) & check_mask) != 0 or ((got_uoe ^ exp_uoe) & check_mask) != 0:
            return {
                "tag": item["tag"],
                "axis": item["axis"],
                "wheel": cp.wheel,
                "start_wheel_idx": start_wheel_idx,
                "error": (
                    f"CYCLE_MISMATCH at clk={c}: "
                    f"exp=(out=0x{exp_uout:02X},oe=0x{exp_uoe:02X}) "
                    f"rtl=(out=0x{got_uout:02X},oe=0x{got_uoe:02X}) mask=0x{check_mask:02X}"
                ),
            }

    return None


def run_axis6_live_rtl(rtl_pool: List[Dict[str, Any]], target_count: int = 120) -> Dict[str, Any]:
    # Top up rtl_pool if fewer than target_count using stratified fast generators
    rng = random.Random(PRIMARY_SEED ^ 0xA666)
    while len(rtl_pool) < target_count:
        k = len(rtl_pool)
        wheel = _random_mixed_gap_wheel(rng, tid=0)
        div = rng.randint(0, 4)
        w_str = ", ".join(str(x) for x in wheel)
        k_slots = rng.randint(1, 6)
        src = f"""
protocol A6_EXTRA_{k} {{
    clock 60 MHz;
    wheel [{w_str}];
    pins {{ p0: uio[0] push_pull init=0; p1: uio[1] push_pull init=0; }}
    thread t0 [mode=tx, bits=8, order=lsb, div={div}] {{
        pull;
        drive p0=1;
        delay {k_slots} slots;
        repeat 4 {{
            shift_out p0;
            toggle p1;
        }}
        halt;
    }}
}}
"""
        try:
            cp = compile_protocol(src)
            rtl_pool.append({
                "axis": 6, "tag": f"a6_extra_{k}",
                "compiled": cp, "tx_init": {0: [0xA5]}, "run_clks": 420,
            })
        except CompilerError:
            pass

    selected = rtl_pool[:target_count]
    vvp_p = _get_diff_vvp()
    failures: List[Dict[str, Any]] = []
    by_axis: Dict[str, int] = {}
    for it in selected:
        ak = str(it["axis"])
        by_axis[ak] = by_axis.get(ak, 0) + 1

    with ThreadPoolExecutor(max_workers=8) as ex:
        futs = [ex.submit(_replay_one_live_rtl, it, vvp_p) for it in selected]
        for fut in as_completed(futs):
            err = fut.result()
            if err is not None:
                failures.append(err)

    return {
        "axis": 6,
        "name": "Live Frozen 5c15dbb RTL Differential Replays (0-clk Exact Match)",
        "total": len(selected),
        "passed": len(selected) - len(failures),
        "failures": len(failures),
        "stratification_by_axis": by_axis,
        "sample_failures": failures[:10],
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Hostile Clean-Room Compiler & Superoptimizer Fuzzer (v0.3.13)")
    ap.add_argument("--scale", type=float, default=1.0, help="Case count scale factor (1.0 = full 3,000+ cases)")
    ap.add_argument("--rtl-count", type=int, default=120, help="Number of live RTL differential replays (Axis 6)")
    ap.add_argument(
        "--out",
        default=str(_THIS_DIR / "results" / "hostile_compiler_fuzz_v0313.json"),
        help="Path to write structured JSON report",
    )
    args = ap.parse_args(argv)

    t0 = time.perf_counter()
    seeds = (PRIMARY_SEED, SECONDARY_SEED)
    c650 = max(2, int(round(325 * args.scale)))
    c600 = max(2, int(round(300 * args.scale)))
    c400 = max(4, int(round(200 * args.scale)))
    rtl_n = max(4, int(round(args.rtl_count * args.scale)))

    rtl_pool: List[Dict[str, Any]] = []
    axes_res: List[Dict[str, Any]] = []

    print(f"[Hostile Clean-Room Fuzzer v0.3.13] seeds={[hex(s) for s in seeds]} scale={args.scale}")
    t_a = time.perf_counter()
    r1 = run_axis1(seeds, c650, rtl_pool)
    r1["elapsed_s"] = round(time.perf_counter() - t_a, 2)
    axes_res.append(r1)
    print(f"  Axis 1 ({r1['name']}): {r1['total']} cases, {r1['compiled_ok']} compiled, {r1['failures']} failures ({r1['elapsed_s']}s)")

    t_a = time.perf_counter()
    r2 = run_axis2(seeds, c650, rtl_pool)
    r2["elapsed_s"] = round(time.perf_counter() - t_a, 2)
    axes_res.append(r2)
    print(f"  Axis 2 ({r2['name']}): {r2['total']} cases, {r2['compiled_ok']} compiled, {r2['failures']} failures ({r2['elapsed_s']}s)")

    t_a = time.perf_counter()
    r3 = run_axis3(seeds, c650, rtl_pool)
    r3["elapsed_s"] = round(time.perf_counter() - t_a, 2)
    axes_res.append(r3)
    print(f"  Axis 3 ({r3['name']}): {r3['total']} cases, {r3['compiled_ok']} compiled, {r3['failures']} failures ({r3['elapsed_s']}s)")

    t_a = time.perf_counter()
    r4 = run_axis4(seeds, c600, rtl_pool)
    r4["elapsed_s"] = round(time.perf_counter() - t_a, 2)
    axes_res.append(r4)
    print(f"  Axis 4 ({r4['name']}): {r4['total']} cases, {r4['compiled_ok']} compiled, {r4['failures']} failures ({r4['elapsed_s']}s)")

    t_a = time.perf_counter()
    r5 = run_axis5(seeds, c400, rtl_pool)
    r5["elapsed_s"] = round(time.perf_counter() - t_a, 2)
    axes_res.append(r5)
    print(f"  Axis 5 ({r5['name']}): {r5['total']} cases, {r5['passed']} passed, {r5['failures']} failures ({r5['elapsed_s']}s)")

    t_a = time.perf_counter()
    r6 = run_axis6_live_rtl(rtl_pool, target_count=rtl_n)
    r6["elapsed_s"] = round(time.perf_counter() - t_a, 2)
    axes_res.append(r6)
    print(f"  Axis 6 ({r6['name']}): {r6['total']} live RTL replays, {r6['passed']} exact 0-clk match, {r6['failures']} failures ({r6['elapsed_s']}s)")

    total_cases = sum(r["total"] for r in axes_res)
    total_failures = sum(r["failures"] for r in axes_res)
    elapsed_total = round(time.perf_counter() - t0, 2)

    report = {
        "suite": "hostile_compiler_fuzz_v0313",
        "seeds": [hex(s) for s in seeds],
        "total_cases": total_cases,
        "total_failures": total_failures,
        "elapsed_s": elapsed_total,
        "status": "PASS" if total_failures == 0 else "FAIL",
        "axes": axes_res,
    }
    out_p = Path(args.out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"\nTOTAL: {total_cases} cases, {total_failures} failures in {elapsed_total}s -> {out_p}")
    return 0 if total_failures == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
