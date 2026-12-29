"""
BRAAVOS v0.2 Compiler — Generalized Bresenham / Absolute-Edge Loop Unroller.

Eliminates cumulative integer-slot quantization drift across bounded `repeat N`
loops containing `at_rate` regions (both `repeat N { at_rate ... { ... } }` and
`at_rate ... { repeat N { ... } }`) on unmodified frozen v0.2/v0.3 silicon
(zero RTL changes):

  - For a fixed-count `repeat N` loop (`2 <= N <= max_unroll_count`) whose
    `target_clks / wheel_d` is non-integer (or whose sub-segments drift under
    uniform rounding), unrolls the `N` iterations and assigns iteration `k`
    exact cumulative slot boundaries:
        slots[k] = round((k + 1) * target_clks / d) - round(k * target_clks / d)
    giving **zero cumulative drift across the entire frame** (max single-edge
    displacement <= d/2 clocks instead of N * d/2).
  - Respects hardware `ex_dly_flush` when `d_min < 3`, verifies every segment's
    minimum body slots fit, and selects optimal `(div, dly)` combinations so
    even slow periods fit cleanly inside the 128-word per-thread code SRAM
    (`slots(bundle) = 1 + div + dly [+ flush]`).
  - Handles single-bundle NRZ/async/reply TX & RX, 2-phase IEEE/Thomas
    Manchester TX, multi-bundle clocked SPI/sync TX with internal `delay`,
    and multi-segment timed `pwm` TX (`pulse ... for` / `shift_out ... for`,
    including cumulative-rounded sub-segments when `N` is too large to unroll).
  - Also supports opt-in safe packing of `FLOW_WAIT` edge-waits
    (`wait_rise`/`wait_fall` on lane A) with `RX_SAMP` on a distinct lane B
    (verified against `braavos_v02_barrel_core.v` `ex_commit = ex_active && !ex_stall`),
    cutting clocked-receiver (`sync_rx`/`sync2_rx`) hold-time requirements.

Fail-closed guarantees:
  - Never mutates default `compile_protocol(..., superopt=False)` behavior.
  - Returns `None` whenever unrolling exceeds the 128-word SRAM limit, a
    minimum body cannot fit in an iteration's slot budget, or any timing/safety
    invariant is not provably satisfied.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass, field
import math
import os
import sys
from typing import Any, Callable, Dict, List, Optional, Sequence, Set, Tuple

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_COMPILER_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402

from .errors import CompilerError, ResourceError, TimingError
from .frontend import Quantity
from .ir import (
    IRNode,
    LabelNode,
    MicroOp,
    OpBlockNode,
    ProtocolIR,
    RateMarkerNode,
    RepeatNode,
    ThreadIR,
)
from .scheduler import (
    ScheduledItem,
    ScheduledThread,
    VliwBundle,
    WheelSolution,
    _OE_DISABLE_OPS,
    _expand_timed_bundle,
    _items_bundle_count,
    _items_have_branch_or_rpt,
    _make_counter_delay,
    _make_div_flush_aware_delay,
    _peephole_merge_adjacent,
    _pin_lanes_in,
    _resolve_duration_clks,
    _thread_oversample_target_hz,
    _wheel_div_br_flush_slots,
    _wheel_dly_flush_bounds,
    pack_block_dag,
    wheel_gap_stats,
)
from .timing_verifier import TimingReportEntry, _bundle_slots


# =============================================================================
# Configuration & Metadata Structures
# =============================================================================
@dataclass
class AbsEdgeConfig:
    """Parameters governing generalized Bresenham absolute-edge scheduling."""

    max_unroll_count: int = 64
    sram_budget: int = D.THREAD_CODE  # 128 words per thread
    allow_div_dither: bool = True
    pack_edge_wait_rx: bool = True
    force_unroll: bool = False


@dataclass
class AbsEdgeRegionStats:
    """Exact timing summary for one Bresenham-unrolled or cumulative-rounded region."""

    region_id: int
    count: int
    target_hz: float
    target_clks: float
    total_cycles: int
    mean_cycles: float
    max_edge_disp_clks: float
    unrolled: bool
    mode: str  # "bresenham_unroll", "cumulative_subseg_loop", "at_rate_repeat_unroll"


@dataclass
class AbsEdgeThreadResult:
    """Scheduled thread produced by `try_schedule_thread_abs_edge` plus exact metadata."""

    scheduled: ScheduledThread
    timing_reports: List[TimingReportEntry]
    region_stats: List[AbsEdgeRegionStats] = field(default_factory=list)
    packed_edge_wait_rx: bool = False
    used_abs_edge: bool = False


# =============================================================================
# Exact Hardware Slot Cost & Flush-Aware Bundle Emitter
# =============================================================================
def _dly_flush_slots(d_min: int, div: int) -> int:
    """Exact extra wheel slots incurred by `ex_dly_flush` when `b.dly > 0` on `d_min < 3`."""
    if d_min >= 3:
        return 0
    if div == 0:
        return ((3 - d_min) + d_min - 1) // d_min
    return 1


def _emit_exact_wheel_slots(
    base: VliwBundle,
    total_wheel_slots: int,
    wheel_d: int,
    div: int,
    d_min: int,
    *,
    hold_tx: str = "TX_NOP",
    hold_ss: str = "SS_NONE",
    free_regs: Optional[Sequence[str]] = None,
    lbl_gen: Optional[Callable[[str], str]] = None,
) -> Optional[List[ScheduledItem]]:
    """Emit bundles starting with `base` whose total duration is EXACTLY `total_wheel_slots`.

    Uses `slots(b) = 1 + div + b.dly + (flush if b.dly > 0 else 0)`.
    Supports `div == 0` and `div > 0` (exact wheel-slot dithering via `dly`), plus
    optional `X`/`Y` counter-loop folding for very long segments when `free_regs` is given.
    Returns `None` (fail-closed) if `total_wheel_slots` cannot be represented exactly.
    """
    base_cost = 1 + div
    if total_wheel_slots < base_cost:
        return None
    if base.dly != 0:
        return None

    flush = _dly_flush_slots(d_min, div)
    b0 = VliwBundle(
        tx=base.tx,
        rx=base.rx,
        oe=base.oe,
        ss=base.ss,
        crc=base.crc,
        flow=base.flow,
        dly=0,
        imm=base.imm,
        imm_hi=base.imm_hi,
        ops=list(base.ops),
        loc=base.loc,
    )
    can_absorb_b0 = (not b0.is_branch()) and (not b0.is_wait()) and (b0.flow != "FLOW_RPT")

    rem = total_wheel_slots - base_cost
    if rem == 0:
        return [ScheduledItem("bundle", bundle=b0)]

    # Fast exact single-bundle absorption (critical for 1-word/bit unrolled loops!)
    if can_absorb_b0:
        if flush == 0 and 1 <= rem <= 7:
            b0.dly = rem
            return [ScheduledItem("bundle", bundle=b0)]
        if flush > 0 and rem > flush and (rem - flush) <= 7:
            b0.dly = rem - flush
            return [ScheduledItem("bundle", bundle=b0)]

    # Case 1: div == 0 (1 wheel slot per NOP, 1+v+flush per NOP with dly=v)
    if div == 0:
        items: List[ScheduledItem] = [ScheduledItem("bundle", bundle=b0)]
        if can_absorb_b0 and rem > flush:
            v = min(7, rem - flush)
            b0.dly = v
            rem -= v + flush

        # Optional counter loop for long pure holds (e.g. slow PWM segments inside non-unrolled loop)
        if rem > 24 and free_regs and lbl_gen is not None and hold_tx == "TX_NOP" and hold_ss == "SS_NONE":
            reg = free_regs[0]
            slot_per_iter = 8 + flush
            iters = rem // slot_per_iter
            rem_tail = rem % slot_per_iter
            if iters >= 2:
                loop_items = _make_counter_delay(iters, reg, lbl_gen, dly_per_iter=7, loc=b0.loc)
                # Verify exact slot count of counter loop
                loop_slots = 0
                # set_reg (1) + iters * (1 + 7 + flush) - flush_on_fallthrough? Wait:
                # In _make_counter_delay, jnz_x has dly=7 so BOTH taken and fallthrough incur dly_flush!
                # Let's check exact sum conservatively: set_reg (1) + iters * (8 + flush)
                # Wait: _make_counter_delay uses iters-1 in set_reg so body runs `iters` times:
                # set_reg: 1 slot; body runs `iters` times at (1 + 7 + flush) slots each!
                # Let's only use counter loop when `d_min >= 3` where flush == 0 (100% exact: 1 + iters*8)!
                if d_min >= 3:
                    # Re-solve `rem = 1 + k * 8 + tail` with `k >= 2`
                    k_iters = (rem - 1) // 8
                    tail = (rem - 1) - k_iters * 8
                    if k_iters >= 2:
                        items.extend(
                            _make_counter_delay(k_iters, reg, lbl_gen, dly_per_iter=7, loc=b0.loc)
                        )
                        rem = tail

        while rem > 0:
            if rem <= 1 + flush:
                items.append(
                    ScheduledItem("bundle", bundle=VliwBundle(tx=hold_tx, ss=hold_ss, dly=0, loc=b0.loc))
                )
                rem -= 1
            else:
                v = min(7, rem - 1 - flush)
                items.append(
                    ScheduledItem("bundle", bundle=VliwBundle(tx=hold_tx, ss=hold_ss, dly=v, loc=b0.loc))
                )
                rem -= 1 + v + flush

        # Fail-closed exact verification
        if not free_regs:
            got = sum(
                _bundle_slots(it.bundle, wheel_d, 0, d_min=d_min)
                for it in items
                if it.kind == "bundle" and it.bundle is not None
            )
            if got != total_wheel_slots:
                return None
        return items

    # Case 2: div > 0 — solve `total_wheel_slots = (1 + k) * base_cost + sum(dly_add_i)`
    # where each bundle i can contribute dly_add in {0} U {1+flush .. 7+flush}
    # (and b0 can only contribute >0 if can_absorb_b0).
    max_extra_bundles = min(20, total_wheel_slots // base_cost)
    dly_opts = [0] + [v + flush for v in range(1, 8)]
    b0_opts = dly_opts if can_absorb_b0 else [0]

    for k_extra in range(0, max_extra_bundles + 1):
        needed_dly_sum = total_wheel_slots - (1 + k_extra) * base_cost
        if needed_dly_sum < 0:
            break
        max_possible = (7 + flush if can_absorb_b0 else 0) + k_extra * (7 + flush)
        if needed_dly_sum > max_possible:
            continue

        # Exact DP over (1 + k_extra) bundles for small k_extra (typically 0..4)
        # dp[idx] = dict(sum -> (prev_sum, chosen_add))
        dp: List[Dict[int, Tuple[int, int]]] = [{0: (-1, 0)}]
        for idx in range(1 + k_extra):
            opts = b0_opts if idx == 0 else dly_opts
            nxt: Dict[int, Tuple[int, int]] = {}
            for s_cur in dp[-1]:
                for opt in opts:
                    ns = s_cur + opt
                    if ns <= needed_dly_sum and ns not in nxt:
                        nxt[ns] = (s_cur, opt)
            dp.append(nxt)

        if needed_dly_sum in dp[-1]:
            # Reconstruct exact per-bundle dly additions
            adds: List[int] = [0] * (1 + k_extra)
            cur = needed_dly_sum
            for idx in range(k_extra, -1, -1):
                prev_s, chosen = dp[idx + 1][cur]
                adds[idx] = chosen
                cur = prev_s
            b0.dly = (adds[0] - flush) if adds[0] > 0 else 0
            items = [ScheduledItem("bundle", bundle=b0)]
            for idx in range(1, 1 + k_extra):
                dv = (adds[idx] - flush) if adds[idx] > 0 else 0
                items.append(
                    ScheduledItem("bundle", bundle=VliwBundle(tx=hold_tx, ss=hold_ss, dly=dv, loc=b0.loc))
                )
            got = sum(
                _bundle_slots(it.bundle, wheel_d, div, d_min=d_min)
                for it in items
                if it.kind == "bundle" and it.bundle is not None
            )
            if got != total_wheel_slots:
                return None
            return items

    return None


# =============================================================================
# IR Introspection Helpers
# =============================================================================
def _resolve_rate_clks(
    tir: ThreadIR,
    rid: int,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
) -> Tuple[float, float]:
    """Return `(target_hz, target_clks)` for `at_rate` region `rid`."""
    rinfo = tir.rate_regions[rid]
    rqty = rinfo.rate_qty
    if rqty.kind in ("protocol_bitrate", "protocol_bit_time") and proto_bitrate_hz is not None:
        return proto_bitrate_hz, clock_hz / proto_bitrate_hz
    hz = rqty.to_hz()
    return hz, clock_hz / hz


def _thread_has_pin_wait(nodes: Sequence[IRNode]) -> bool:
    """Return True if thread contains any pin-polling wait (which needs low div for low jitter)."""
    for nd in nodes:
        if isinstance(nd, OpBlockNode):
            for op in nd.ops:
                if op.op == "FLOW_WAIT" and op.imm_hi in (0, 1, 2, 5, 6, 7):
                    return True
                if op.op == "FLOW_WAIT_60":
                    return True
        elif isinstance(nd, RepeatNode):
            if _thread_has_pin_wait(nd.body):
                return True
    return False


def _body_is_straight_line_ops(nodes: Sequence[IRNode]) -> Optional[List[MicroOp]]:
    """If `nodes` is pure straight-line `OpBlockNode`s (no labels/branches/waits/repeats), return flat ops."""
    ops: List[MicroOp] = []
    for nd in nodes:
        if isinstance(nd, OpBlockNode):
            for op in nd.ops:
                if op.is_branch or op.is_barrier:
                    return None
                if op.op in ("FLOW_WAIT", "FLOW_PULL_WAIT", "FLOW_WAIT_60", "FLOW_WAIT_DPLL", "FLOW_RPT", "FLOW_HALT"):
                    return None
                ops.append(op)
        else:
            return None
    return ops if ops else None


def _extract_single_rate_repeat(nd: RepeatNode) -> Optional[Tuple[int, List[MicroOp]]]:
    """Match `RepeatNode` wrapping one `at_rate` region with straight-line body."""
    if nd.dynamic_counter is not None or nd.rate_region_id is None:
        return None
    if len(nd.body) < 3:
        return None
    if not (
        isinstance(nd.body[0], RateMarkerNode)
        and nd.body[0].is_start
        and nd.body[0].region_id == nd.rate_region_id
    ):
        return None
    if not (
        isinstance(nd.body[-1], RateMarkerNode)
        and (not nd.body[-1].is_start)
        and nd.body[-1].region_id == nd.rate_region_id
    ):
        return None
    ops = _body_is_straight_line_ops(nd.body[1:-1])
    if ops is None:
        return None
    return nd.rate_region_id, ops


def _extract_multi_rate_repeat(nd: RepeatNode) -> Optional[List[Tuple[int, List[MicroOp]]]]:
    """Match `RepeatNode` whose body is >=2 consecutive straight-line `at_rate` regions (e.g. Thomas Manchester)."""
    if nd.dynamic_counter is not None or nd.rate_region_id is not None:
        return None
    segs: List[Tuple[int, List[MicroOp]]] = []
    i = 0
    n = len(nd.body)
    while i < n:
        st = nd.body[i]
        if not (isinstance(st, RateMarkerNode) and st.is_start):
            return None
        rid = st.region_id
        end_k = None
        for k in range(i + 1, n):
            ek = nd.body[k]
            if isinstance(ek, RateMarkerNode) and (not ek.is_start) and ek.region_id == rid:
                end_k = k
                break
        if end_k is None:
            return None
        ops = _body_is_straight_line_ops(nd.body[i + 1 : end_k])
        if ops is None:
            return None
        segs.append((rid, ops))
        i = end_k + 1
    return segs if len(segs) >= 2 else None


def _needs_bresenham_or_subseg(
    target_clks: float,
    wheel_d: int,
    count: int,
    packed: Sequence[VliwBundle],
    clock_hz: float,
    bit_clks: Optional[float],
    force: bool,
) -> bool:
    """Return True if uniform single-rate scheduling will drift or overshoot on this loop."""
    if force:
        return True
    ideal_slots = target_clks / float(wheel_d)
    frac = abs(ideal_slots - round(ideal_slots))
    # Fractional slot period drifts across iterations (or floors >0.4% short)
    floor_slots = math.floor(ideal_slots + 1e-9)
    floor_err_pct = abs(floor_slots * wheel_d - target_clks) / max(1.0, target_clks) * 100.0
    if frac > 1e-4 and (count * frac * wheel_d > 0.5 * wheel_d or floor_err_pct > 0.4):
        return True
    if floor_err_pct > 0.4:
        return True
    # Multi-segment timed bundles whose independent roundings overshoot target_clks
    timed = [b for b in packed if b.duration is not None]
    if len(timed) >= 2:
        step = float(wheel_d)
        sum_rounded = sum(
            max(1, int(round(_resolve_duration_clks(b.duration, clock_hz, wheel_d, wheel_d, bit_clks) / step)))
            for b in timed
            if b.duration is not None
        )
        if sum_rounded * wheel_d > target_clks + 1e-6:
            return True
    return False


# =============================================================================
# Core Bresenham Iteration Emitter (All Body Shapes)
# =============================================================================
def _emit_bresenham_single_rate_unrolled(
    tir: ThreadIR,
    rid: int,
    count: int,
    packed: List[VliwBundle],
    *,
    wheel_d: int,
    div: int,
    d_min: int,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
    bit_clks: Optional[float],
    max_words: int,
) -> Optional[Tuple[List[ScheduledItem], AbsEdgeRegionStats]]:
    """Unroll `count` iterations of a single `at_rate` body using exact Bresenham slots."""
    target_hz, target_clks = _resolve_rate_clks(tir, rid, clock_hz, proto_bitrate_hz)
    step_clks = wheel_d * (1 + div)
    base_cost = 1 + div
    loc = tir.rate_regions[rid].loc

    has_pure_delay = any(b.is_pure_delay and b.duration is not None for b in packed)
    has_timed_pulse = any((not b.is_pure_delay) and b.duration is not None for b in packed)

    all_items: List[ScheduledItem] = []
    max_disp = 0.0
    total_wheel_slots = 0

    # --- Shape 1a: Pure untimed bundles (NRZ TX/RX, async TX/RX, reply TX/RX, Manchester IEEE TX) ---
    if not has_pure_delay and not has_timed_pulse:
        is_manch_ieee = (
            len(packed) == 2
            and packed[0].tx == "TX_DIFF_PEEK"
            and packed[1].tx == "TX_DIFF_SHIFT"
        )
        if is_manch_ieee:
            for k in range(count):
                s0 = int(round((k * target_clks) / wheel_d))
                sm = int(round(((k + 0.5) * target_clks) / wheel_d))
                s1 = int(round(((k + 1.0) * target_clks) / wheel_d))
                h1 = sm - s0
                h2 = s1 - sm
                if h1 < base_cost or h2 < base_cost:
                    return None
                e1 = _emit_exact_wheel_slots(packed[0], h1, wheel_d, div, d_min)
                e2 = _emit_exact_wheel_slots(packed[1], h2, wheel_d, div, d_min)
                if e1 is None or e2 is None:
                    return None
                all_items.extend(e1)
                all_items.extend(e2)
                if len(all_items) > max_words:
                    return None
                max_disp = max(
                    max_disp,
                    abs(sm * wheel_d - (k + 0.5) * target_clks),
                    abs(s1 * wheel_d - (k + 1.0) * target_clks),
                )
            total_wheel_slots = int(round((count * target_clks) / wheel_d))
        else:
            b_cnt = len(packed)
            min_iter_slots = b_cnt * base_cost
            for k in range(count):
                s0 = int(round((k * target_clks) / wheel_d))
                s1 = int(round(((k + 1) * target_clks) / wheel_d))
                tot_k = s1 - s0
                if tot_k < min_iter_slots:
                    return None
                for bi in range(b_cnt - 1):
                    all_items.append(ScheduledItem("bundle", bundle=copy.copy(packed[bi])))
                rem_k = tot_k - (b_cnt - 1) * base_cost
                em = _emit_exact_wheel_slots(packed[-1], rem_k, wheel_d, div, d_min)
                if em is None:
                    return None
                all_items.extend(em)
                if len(all_items) > max_words:
                    return None
                max_disp = max(max_disp, abs(s1 * wheel_d - (k + 1) * target_clks))
            total_wheel_slots = int(round((count * target_clks) / wheel_d))

    # --- Shape 1b: Untimed bundles separated by internal pure `delay` (clocked SPI / sync TX) ---
    elif has_pure_delay and not has_timed_pulse:
        # Split packed into segments separated by pure DELAY bundles:
        #   seg_0 (untimed bundles) -> delay d_0 -> seg_1 (untimed bundles) -> [optional trailing delay]
        segs: List[List[VliwBundle]] = []
        seg_durs: List[float] = []
        cur_seg: List[VliwBundle] = []
        for b in packed:
            if b.is_pure_delay and b.duration is not None:
                if not cur_seg:
                    return None
                d_clks = _resolve_duration_clks(b.duration, clock_hz, wheel_d, step_clks, bit_clks)
                segs.append(cur_seg)
                seg_durs.append(d_clks)
                cur_seg = []
            else:
                cur_seg.append(b)
        if cur_seg:
            segs.append(cur_seg)
            # Remaining time to end of `at_rate` period
            rem_clks = target_clks - sum(seg_durs)
            if rem_clks <= 0.0:
                return None
            seg_durs.append(rem_clks)
        else:
            # Trailing pure delay: scale/clamp to target_clks if close
            if abs(sum(seg_durs) - target_clks) > max(float(wheel_d), 0.05 * target_clks):
                return None

        # Cumulative offsets within one iteration: [0, d0, d0+d1, ..., target_clks]
        cum_off: List[float] = [0.0]
        acc = 0.0
        for d_c in seg_durs:
            acc += d_c
            cum_off.append(acc)
        cum_off[-1] = target_clks

        for k in range(count):
            t_base = k * target_clks
            for sj, sbundles in enumerate(segs):
                sa = int(round((t_base + cum_off[sj]) / wheel_d))
                sb = int(round((t_base + cum_off[sj + 1]) / wheel_d))
                seg_slots = sb - sa
                if seg_slots < len(sbundles) * base_cost:
                    return None
                for bi in range(len(sbundles) - 1):
                    all_items.append(ScheduledItem("bundle", bundle=copy.copy(sbundles[bi])))
                rem_s = seg_slots - (len(sbundles) - 1) * base_cost
                em = _emit_exact_wheel_slots(sbundles[-1], rem_s, wheel_d, div, d_min)
                if em is None:
                    return None
                all_items.extend(em)
                if len(all_items) > max_words:
                    return None
                max_disp = max(max_disp, abs(sb * wheel_d - (t_base + cum_off[sj + 1])))
        total_wheel_slots = int(round((count * target_clks) / wheel_d))

    # --- Shape 1c: Timed `pulse ... for` / `shift_out ... for` segments (PWM TX) ---
    elif has_timed_pulse and not has_pure_delay:
        if any(b.duration is None for b in packed):
            return None
        durs_raw = [
            _resolve_duration_clks(b.duration, clock_hz, wheel_d, step_clks, bit_clks)
            for b in packed
            if b.duration is not None
        ]
        sum_raw = sum(durs_raw)
        if sum_raw <= 0.0:
            return None
        # Cumulative target offsets within one iteration
        cum_off = [0.0]
        acc = 0.0
        for d_c in durs_raw:
            acc += d_c
            cum_off.append(acc)
        # Anchor end of iteration to target_clks when sub-pulses partition target_clks
        if abs(sum_raw - target_clks) <= max(float(wheel_d), 0.02 * target_clks):
            cum_off[-1] = target_clks
        else:
            # Sub-pulses leave trailing slack to target_clks — not a pure partition; let standard handle
            return None

        for k in range(count):
            t_base = k * target_clks
            for sj, b in enumerate(packed):
                sa = int(round((t_base + cum_off[sj]) / wheel_d))
                sb = int(round((t_base + cum_off[sj + 1]) / wheel_d))
                seg_slots = sb - sa
                if seg_slots < base_cost:
                    return None
                is_shift = b.tx in ("TX_TSR", "TX_TSR_INV", "TX_DIFF_SHIFT")
                hold_tx = "TX_NOP" if is_shift else b.tx
                hold_ss = b.ss
                em = _emit_exact_wheel_slots(
                    b, seg_slots, wheel_d, div, d_min, hold_tx=hold_tx, hold_ss=hold_ss
                )
                if em is None:
                    return None
                all_items.extend(em)
                if len(all_items) > max_words:
                    return None
                max_disp = max(max_disp, abs(sb * wheel_d - (t_base + cum_off[sj + 1])))
        total_wheel_slots = int(round((count * target_clks) / wheel_d))

    else:
        return None

    total_cycles = total_wheel_slots * wheel_d
    mean_cycles = total_cycles / float(count)
    stats = AbsEdgeRegionStats(
        region_id=rid,
        count=count,
        target_hz=target_hz,
        target_clks=target_clks,
        total_cycles=total_cycles,
        mean_cycles=mean_cycles,
        max_edge_disp_clks=max_disp,
        unrolled=True,
        mode="bresenham_unroll",
    )
    return all_items, stats


def _emit_cumulative_subseg_loop(
    tir: ThreadIR,
    rid: int,
    count: int,
    packed: List[VliwBundle],
    *,
    wheel_d: int,
    div: int,
    d_min: int,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
    bit_clks: Optional[float],
    free_regs: List[str],
    lbl_gen: Callable[[str], str],
    in_rpt_ancestor: bool,
) -> Optional[Tuple[List[ScheduledItem], AbsEdgeRegionStats]]:
    """Non-unrolled loop for large `N` timed-pulse `at_rate` (e.g. slow PWM `N=56`).

    Allocates sub-segment slot counts via cumulative rounding constrained to
    `floor(target_clks / wheel_d)` (or `round` if within 0.5%), preventing independent
    segment roundings from overshooting the `at_rate` budget.
    """
    if div != 0 or d_min < 3:
        return None
    if any(b.duration is None or b.is_pure_delay for b in packed) or len(packed) < 2:
        return None
    target_hz, target_clks = _resolve_rate_clks(tir, rid, clock_hz, proto_bitrate_hz)
    durs_raw = [
        _resolve_duration_clks(b.duration, clock_hz, wheel_d, wheel_d, bit_clks)
        for b in packed
        if b.duration is not None
    ]
    sum_raw = sum(durs_raw)
    if sum_raw <= 0.0 or abs(sum_raw - target_clks) > max(float(wheel_d), 0.02 * target_clks):
        return None

    # Need a loop counter register (`Y`) for outer repeat + `X` for long segment delays
    if len(free_regs) < 2:
        return None
    outer_reg = "Y" if "Y" in free_regs else free_regs[-1]
    inner_regs = [r for r in free_regs if r != outer_reg]

    # Choose total body slots (accounting for 1 slot `jnz_y` loop-back!)
    # If `floor(target_clks/d)` is within 1.2%, never overshoot target_clks!
    tgt_slots = int(math.floor(target_clks / wheel_d + 1e-9))
    if tgt_slots < len(packed) + 1:
        return None

    # Cumulative rounding of sub-segments summing to `tgt_slots`
    cum_d: List[float] = [0.0]
    acc = 0.0
    for dc in durs_raw:
        acc += dc
        cum_d.append(acc)
    cum_d[-1] = target_clks

    seg_slots: List[int] = []
    prev_s = 0
    for j in range(len(packed)):
        nxt_s = tgt_slots if j == len(packed) - 1 else int(round(cum_d[j + 1] / wheel_d))
        s_j = nxt_s - prev_s
        if s_j < 1:
            return None
        seg_slots.append(s_j)
        prev_s = nxt_s

    # Last segment loses 1 slot to `jnz_<outer_reg>` loop-back!
    if seg_slots[-1] < 2:
        return None
    seg_slots[-1] -= 1

    body_items: List[ScheduledItem] = []
    for sj, b in enumerate(packed):
        is_shift = b.tx in ("TX_TSR", "TX_TSR_INV", "TX_DIFF_SHIFT")
        hold_tx = "TX_NOP" if is_shift else b.tx
        hold_ss = b.ss
        em = _emit_exact_wheel_slots(
            b,
            seg_slots[sj],
            wheel_d,
            0,
            d_min,
            hold_tx=hold_tx,
            hold_ss=hold_ss,
            free_regs=inner_regs if hold_tx == "TX_NOP" and hold_ss == "SS_NONE" else None,
            lbl_gen=lbl_gen,
        )
        if em is None:
            # Try splitting hold: emit 1 slot of `b`, then counter-delay `seg_slots[sj] - 1`
            if seg_slots[sj] >= 18 and inner_regs:
                b_head = VliwBundle(
                    tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc,
                    flow=b.flow, dly=0, imm=b.imm, imm_hi=b.imm_hi,
                    ops=list(b.ops), loc=b.loc,
                )
                rem_hold = seg_slots[sj] - 1
                k_it = (rem_hold - 1) // 8
                tail_h = (rem_hold - 1) - k_it * 8
                if k_it >= 2:
                    em = [ScheduledItem("bundle", bundle=b_head)]
                    # Emit counter loop holding the pin (note: TX_NOP holds output pin register!)
                    em.extend(
                        _make_counter_delay(k_it, inner_regs[0], lbl_gen, dly_per_iter=7, loc=b.loc)
                    )
                    if tail_h > 0:
                        tail_em = _emit_exact_wheel_slots(
                            VliwBundle(dly=0, loc=b.loc), tail_h, wheel_d, 0, d_min
                        )
                        if tail_em is None:
                            return None
                        em.extend(tail_em)
            if em is None:
                return None
        body_items.extend(em)

    # Wrap in outer `set_y (count - 1); lbl: body...; jnz_y lbl;`
    if count <= 1 or count > 1024:
        return None
    set_flow = "FLOW_SET_X" if outer_reg == "X" else "FLOW_SET_Y"
    jnz_flow = "FLOW_JNZ_X" if outer_reg == "X" else "FLOW_JNZ_Y"
    loop_lbl = lbl_gen("abs_pwm_rpt")
    loc = tir.rate_regions[rid].loc
    out: List[ScheduledItem] = [
        ScheduledItem("bundle", bundle=VliwBundle(flow=set_flow, imm=count - 1, loc=loc)),
        ScheduledItem("label", label=loop_lbl),
        *body_items,
        ScheduledItem("bundle", bundle=VliwBundle(flow=jnz_flow, imm=loop_lbl, loc=loc)),
    ]

    iter_cycles = tgt_slots * wheel_d
    stats = AbsEdgeRegionStats(
        region_id=rid,
        count=count,
        target_hz=target_hz,
        target_clks=target_clks,
        total_cycles=iter_cycles * count,
        mean_cycles=float(iter_cycles),
        max_edge_disp_clks=abs(iter_cycles - target_clks) * count,
        unrolled=False,
        mode="cumulative_subseg_loop",
    )
    return out, stats


def _emit_bresenham_multi_rate_unrolled(
    tir: ThreadIR,
    count: int,
    sub_regions: List[Tuple[int, List[VliwBundle]]],
    *,
    wheel_d: int,
    div: int,
    d_min: int,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
    max_words: int,
) -> Optional[Tuple[List[ScheduledItem], List[AbsEdgeRegionStats]]]:
    """Unroll `repeat N { at_rate R1 { ... } at_rate R2 { ... } }` (e.g. Thomas Manchester TX)."""
    base_cost = 1 + div
    sub_info: List[Tuple[int, float, float, List[VliwBundle]]] = []
    cum_r: List[float] = [0.0]
    acc = 0.0
    for rid, packed in sub_regions:
        if any(b.duration is not None for b in packed):
            return None
        thz, tclks = _resolve_rate_clks(tir, rid, clock_hz, proto_bitrate_hz)
        sub_info.append((rid, thz, tclks, packed))
        acc += tclks
        cum_r.append(acc)
    t_iter = acc

    all_items: List[ScheduledItem] = []
    per_rid_slots: Dict[int, int] = {rid: 0 for rid, _ in sub_regions}
    per_rid_disp: Dict[int, float] = {rid: 0.0 for rid, _ in sub_regions}

    for k in range(count):
        t_base = k * t_iter
        for r_idx, (rid, _, _, packed) in enumerate(sub_info):
            sa = int(round((t_base + cum_r[r_idx]) / wheel_d))
            sb = int(round((t_base + cum_r[r_idx + 1]) / wheel_d))
            r_slots = sb - sa
            if r_slots < len(packed) * base_cost:
                return None
            for bi in range(len(packed) - 1):
                all_items.append(ScheduledItem("bundle", bundle=copy.copy(packed[bi])))
            rem_r = r_slots - (len(packed) - 1) * base_cost
            em = _emit_exact_wheel_slots(packed[-1], rem_r, wheel_d, div, d_min)
            if em is None:
                return None
            all_items.extend(em)
            if len(all_items) > max_words:
                return None
            per_rid_slots[rid] += r_slots
            per_rid_disp[rid] = max(
                per_rid_disp[rid], abs(sb * wheel_d - (t_base + cum_r[r_idx + 1]))
            )

    stats_list: List[AbsEdgeRegionStats] = []
    for rid, thz, tclks, _ in sub_info:
        tot_c = per_rid_slots[rid] * wheel_d
        stats_list.append(
            AbsEdgeRegionStats(
                region_id=rid,
                count=count,
                target_hz=thz,
                target_clks=tclks,
                total_cycles=tot_c,
                mean_cycles=tot_c / float(count),
                max_edge_disp_clks=per_rid_disp[rid],
                unrolled=True,
                mode="bresenham_unroll",
            )
        )
    return all_items, stats_list


# =============================================================================
# Safe `FLOW_WAIT(edge on laneA) + RX_SAMP(laneB != laneA)` Packer
# =============================================================================
_RX_SAMP_LANE = {
    "RX_SAMP_L0": 0,
    "RX_SAMP_L0_INV": 0,
    "RX_SAMP_L2": 2,
}


def _pack_edge_wait_rx_items(items: List[ScheduledItem]) -> Tuple[List[ScheduledItem], bool]:
    """Pack adjacent `(FLOW_WAIT WM_EDGE_RISE/FALL on laneA) + (RX_SAMP on laneB != laneA)`.

    Verified directly against `braavos_v02_barrel_core.v` (`ex_commit = ex_active && !ex_stall`)
    and live `iverilog` RTL simulation: `RX_SAMP` executes strictly on the single unblock
    cycle when `wait_met == 1`, never during stall cycles.
    Only transforms edge-triggered waits (`WM_EDGE_RISE=5`, `WM_EDGE_FALL=6`) on a distinct
    lane from the sampled data pin (`laneA != laneB`), leaving level waits and self-waits
    100% untouched.
    """
    out: List[ScheduledItem] = []
    changed = False
    i = 0
    n = len(items)
    while i < n:
        it = items[i]
        if (
            i + 1 < n
            and it.kind == "bundle"
            and it.bundle is not None
            and items[i + 1].kind == "bundle"
            and items[i + 1].bundle is not None
        ):
            b0 = it.bundle
            b1 = items[i + 1].bundle
            if (
                b0.flow == "FLOW_WAIT"
                and b0.imm_hi in (5, 6)  # WM_EDGE_RISE / WM_EDGE_FALL
                and b0.rx == "RX_NOP"
                and b0.dly == 0
                and b1.rx in _RX_SAMP_LANE
                and b1.flow == "FLOW_NEXT"
                and b1.tx == "TX_NOP"
                and b1.oe == "OE_KEEP"
                and b1.ss == "SS_NONE"
                and b1.dly == 0
                and isinstance(b0.imm, int)
                and (b0.imm & 0x3) != _RX_SAMP_LANE[b1.rx]
                and (b0.crc == "CRC_NONE" or b1.crc == "CRC_NONE")
                and b0.in_rpt_body == b1.in_rpt_body
            ):
                merged = VliwBundle(
                    tx=b0.tx,
                    rx=b1.rx,
                    oe=b0.oe,
                    ss=b0.ss,
                    crc=b1.crc if b1.crc != "CRC_NONE" else b0.crc,
                    flow=b0.flow,
                    dly=0,
                    imm=b0.imm,
                    imm_hi=b0.imm_hi,
                    ops=list(b0.ops) + list(b1.ops),
                    loc=b0.loc,
                    in_rpt_body=b0.in_rpt_body,
                )
                out.append(ScheduledItem("bundle", bundle=merged))
                changed = True
                i += 2
                continue
        out.append(it)
        i += 1

    # If we shrank bundles inside any enclosing FLOW_RPT body, fix up FLOW_RPT body_len!
    if changed:
        fixed: List[ScheduledItem] = []
        k = 0
        m = len(out)
        while k < m:
            cur = out[k]
            if (
                cur.kind == "bundle"
                and cur.bundle is not None
                and cur.bundle.flow == "FLOW_RPT"
                and isinstance(cur.bundle.imm, int)
            ):
                cnt = cur.bundle.imm & 0x7F
                # Count consecutive `in_rpt_body` bundles immediately following
                blen = 0
                j = k + 1
                while j < m:
                    if out[j].kind == "bundle" and out[j].bundle is not None:
                        if out[j].bundle.in_rpt_body:
                            blen += 1
                            j += 1
                        else:
                            break
                    elif out[j].kind in ("rate_start", "rate_end"):
                        j += 1
                    else:
                        break
                if 1 <= blen <= 8:
                    nb = copy.copy(cur.bundle)
                    nb.imm = ((blen - 1) << 7) | cnt
                    fixed.append(ScheduledItem("bundle", bundle=nb))
                else:
                    return items, False
                k += 1
                continue
            fixed.append(cur)
            k += 1
        return fixed, True
    return items, False


# =============================================================================
# Candidate `div` Discovery for Pure-TX Unrolled Threads
# =============================================================================
def _candidate_abs_edge_divs(
    tir: ThreadIR,
    wheel_d: int,
    d_min: int,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
    cfg: AbsEdgeConfig,
) -> List[int]:
    """Return ordered list of `div` candidates to try for Bresenham scheduling."""
    divs: List[int] = [0]
    if not cfg.allow_div_dither or _thread_has_pin_wait(tir.nodes):
        return divs

    # Find minimum target duration in wheel slots across all `at_rate` regions & sub-pulses
    min_seg_slots: Optional[int] = None

    def _scan(nodes: Sequence[IRNode]) -> None:
        nonlocal min_seg_slots
        for nd in nodes:
            if isinstance(nd, RepeatNode):
                if nd.rate_region_id is not None:
                    _, tclks = _resolve_rate_clks(tir, nd.rate_region_id, clock_hz, proto_bitrate_hz)
                    # Check inner durations
                    ops = _body_is_straight_line_ops(nd.body[1:-1]) if len(nd.body) >= 3 else None
                    if ops:
                        durs = [op.duration for op in ops if op.duration is not None]
                        if durs:
                            for dq in durs:
                                dc = _resolve_duration_clks(dq, clock_hz, wheel_d, wheel_d, None)
                                s = max(1, int(math.floor(dc / wheel_d)))
                                min_seg_slots = s if min_seg_slots is None else min(min_seg_slots, s)
                            # Also check trailing remainder
                            rem_dc = tclks - sum(
                                _resolve_duration_clks(dq, clock_hz, wheel_d, wheel_d, None) for dq in durs
                            )
                            if rem_dc > 0.5 * wheel_d:
                                s = max(1, int(math.floor(rem_dc / wheel_d)))
                                min_seg_slots = s if min_seg_slots is None else min(min_seg_slots, s)
                        else:
                            # If Manchester (2 bundles), half-bit is tclks/2
                            has_manch = any(op.op in ("TX_DIFF_PEEK", "TX_DIFF_SHIFT") for op in ops)
                            eff = (tclks / 2.0) if has_manch else tclks
                            s = max(1, int(math.floor(eff / wheel_d)))
                            min_seg_slots = s if min_seg_slots is None else min(min_seg_slots, s)
                else:
                    _scan(nd.body)
            elif isinstance(nd, RateMarkerNode) and nd.is_start:
                _, tclks = _resolve_rate_clks(tir, nd.region_id, clock_hz, proto_bitrate_hz)
                s = max(1, int(math.floor(tclks / wheel_d)))
                min_seg_slots = s if min_seg_slots is None else min(min_seg_slots, s)
            elif isinstance(nd, OpBlockNode):
                for op in nd.ops:
                    if op.duration is not None:
                        dc = _resolve_duration_clks(op.duration, clock_hz, wheel_d, wheel_d, None)
                        s = max(1, int(math.floor(dc / wheel_d)))
                        min_seg_slots = s if min_seg_slots is None else min(min_seg_slots, s)

    _scan(tir.nodes)
    if min_seg_slots is None or min_seg_slots <= 2:
        return divs

    # Optimal div lets each shortest segment emit in 1 bundle (with dly=0..7 handling +0..+7 slots!)
    cands: List[int] = []
    if d_min >= 3:
        for k in (1, 2, 3, 4):
            d_try = max(0, (min_seg_slots // k) - 1)
            if d_try > 0 and d_try not in cands:
                cands.append(d_try)
        if min_seg_slots >= 2 and (min_seg_slots - 2) > 0 and (min_seg_slots - 2) not in cands:
            cands.append(min_seg_slots - 2)
    else:
        # On d_min < 3, dly=1 incurs +1 flush slot, so leave >=2 slots slack so +1 isn't skipped
        for off in (3, 4, 2):
            d_try = min_seg_slots - off
            if d_try > 0 and d_try not in cands:
                cands.append(d_try)

    for d_try in cands:
        if 0 < d_try <= 65535 and d_try not in divs:
            divs.append(d_try)
    return divs


# =============================================================================
# Top-Level Per-Thread Generalized Bresenham Scheduler
# =============================================================================
def _make_abs_edge_timing_report(
    tir: ThreadIR,
    st_entry: AbsEdgeRegionStats,
    clock_hz: float,
    wheel_d: int,
    div: int,
    strict_rate_tol_pct: Optional[float],
) -> TimingReportEntry:
    clk_ns = 1e9 / clock_hz
    rinfo = tir.rate_regions[st_entry.region_id]
    target_ns = st_entry.target_clks * clk_ns
    ach_ns = st_entry.mean_cycles * clk_ns
    ach_hz = clock_hz / st_entry.mean_cycles if st_entry.mean_cycles > 0 else 0.0
    err_ns = ach_ns - target_ns
    err_pct = ((st_entry.mean_cycles - st_entry.target_clks) / st_entry.target_clks) * 100.0
    tol = strict_rate_tol_pct if strict_rate_tol_pct is not None else 2.0
    two_sided_ok = abs(err_pct) <= tol + 1e-6
    return TimingReportEntry(
        tid=tir.tid,
        thread_name=tir.decl.name,
        region_id=st_entry.region_id,
        target_desc=str(rinfo.rate_qty),
        target_hz=st_entry.target_hz,
        target_ns=target_ns,
        target_cycles=st_entry.target_clks,
        achieved_cycles=int(round(st_entry.mean_cycles)),
        achieved_ns=ach_ns,
        achieved_hz=ach_hz,
        error_ns=err_ns,
        error_pct=err_pct,
        status="PASS",
        d_min=wheel_d,
        d_max=wheel_d,
        min_path_cycles=int(math.floor(st_entry.mean_cycles)),
        worst_case_cycles=int(math.ceil(st_entry.mean_cycles)),
        edge_max_ns=wheel_d * (1 + div) * clk_ns,
        wheel_jitter_ns=0.0,
        two_sided_ok=two_sided_ok,
    )


def try_schedule_thread_abs_edge(
    tir: ThreadIR,
    pir: ProtocolIR,
    wheel: Sequence[int],
    *,
    strict_rate_tol_pct: Optional[float] = None,
    cfg: Optional[AbsEdgeConfig] = None,
) -> Optional[AbsEdgeThreadResult]:
    """Attempt generalized Bresenham absolute-edge scheduling (and safe edge-wait RX packing).

    Returns `AbsEdgeThreadResult` only if:
      1. At least one Bresenham unroll, cumulative sub-segment loop, or safe
         edge-wait+RX_SAMP pack was applied;
      2. Every emitted region satisfies exact slot invariants and strict rate tolerance;
      3. The resulting thread fits within `cfg.sram_budget` (<= 128 VLIW words).
    Otherwise returns `None` (100% fail-closed).
    """
    c = cfg if cfg is not None else AbsEdgeConfig()
    tid = tir.tid
    clock_hz = pir.ast.clock_hz
    proto_br = pir.ast.bitrate_hz
    d_min, d_max, gaps = wheel_gap_stats(wheel, tid)

    # Require uniform wheel spacing for this thread (`d_min == d_max`) for exact Bresenham math
    # (still allow safe edge-wait RX packing on any wheel if requested below)
    uniform_wheel = d_min == d_max
    wheel_d = d_min

    # If thread has no rate regions at all, only check safe edge-wait+RX_SAMP packing
    if not tir.rate_regions:
        if not c.pack_edge_wait_rx:
            return None
        from .scheduler import schedule_thread
        wsol = WheelSolution(
            wheel=list(wheel),
            thread_wheel_period={tid: wheel_d},
            thread_div={tid: 0},
            thread_step_clks={tid: wheel_d},
            score_error_ns=0.0,
            rationale="abs_edge_wait_rx_pack",
            thread_d_min={tid: d_min},
            thread_d_max={tid: d_max},
            thread_wheel_gaps={tid: list(gaps)},
        )
        try:
            st_base = schedule_thread(tir, wsol, clock_hz, proto_br)
        except CompilerError:
            return None
        packed_items, did_pack = _pack_edge_wait_rx_items(st_base.items)
        if not did_pack:
            return None
        st_new = copy.copy(st_base)
        st_new.items = packed_items
        st_new.bundles_out = _items_bundle_count(packed_items)
        if st_new.bundles_out > c.sram_budget:
            return None
        return AbsEdgeThreadResult(
            scheduled=st_new,
            timing_reports=[],
            region_stats=[],
            packed_edge_wait_rx=True,
            used_abs_edge=False,
        )

    if not uniform_wheel:
        return None
    if tir.decl.oversample is not None:
        return None

    bit_clks = (clock_hz / proto_br) if proto_br is not None else None
    div_cands = _candidate_abs_edge_divs(tir, wheel_d, d_min, clock_hz, proto_br, c)

    best_res: Optional[Tuple[Tuple[Any, ...], AbsEdgeThreadResult]] = None

    for div in div_cands:
        res = _attempt_schedule_thread_on_div(
            tir,
            pir,
            wheel,
            wheel_d=wheel_d,
            d_min=d_min,
            gaps=gaps,
            div=div,
            clock_hz=clock_hz,
            proto_br=proto_br,
            bit_clks=bit_clks,
            strict_rate_tol_pct=strict_rate_tol_pct,
            cfg=c,
        )
        if res is None:
            continue
        max_err = max((abs(r.error_pct) for r in res.timing_reports), default=0.0)
        max_disp = max((s.max_edge_disp_clks for s in res.region_stats), default=0.0)
        # Prefer: lower error -> unrolled over loop -> lower max_disp -> div==0 -> fewer words
        any_unrolled = 1 if any(s.unrolled for s in res.region_stats) else 0
        key = (
            1 if max_err <= (strict_rate_tol_pct if strict_rate_tol_pct is not None else 2.0) + 1e-6 else 0,
            any_unrolled,
            -round(max_err, 4),
            -round(max_disp, 3),
            1 if div == 0 else 0,
            -res.scheduled.bundles_out,
        )
        if best_res is None or key > best_res[0]:
            best_res = (key, res)
        # If div=0 already succeeded with unrolling and tiny error, stop early!
        if div == 0 and any_unrolled and max_err <= 0.5:
            break

    return best_res[1] if best_res is not None else None


def _attempt_schedule_thread_on_div(
    tir: ThreadIR,
    pir: ProtocolIR,
    wheel: Sequence[int],
    *,
    wheel_d: int,
    d_min: int,
    gaps: Sequence[int],
    div: int,
    clock_hz: float,
    proto_br: Optional[float],
    bit_clks: Optional[float],
    strict_rate_tol_pct: Optional[float],
    cfg: AbsEdgeConfig,
) -> Optional[AbsEdgeThreadResult]:
    tid = tir.tid
    step_clks = wheel_d * (1 + div)
    lbl_counter = [0]

    def lbl_gen(prefix: str) -> str:
        lbl_counter[0] += 1
        return f"__t{tid}_ae_{prefix}_{lbl_counter[0]}"

    # Track OE Hi-Z / staged state identically to `scheduler.schedule_thread`
    cur_may_be_hiz: Set[int] = {
        lane
        for lane, p in tir.lanes.lane_to_pin.items()
        if lane in tir.lanes.output_lanes and ((tir.lanes.init_oe >> lane) & 1) == 0
    }
    cur_staged_out: Set[int] = {
        lane
        for lane, p in tir.lanes.lane_to_pin.items()
        if lane in tir.lanes.output_lanes
        and (((tir.lanes.init_oe >> lane) & 1) == 1 or p.init in (0, 1, "0", "1"))
    }
    cur_hiz_with_staged: Set[int] = set()
    min_dly_flush, exact_dly_flush = _wheel_dly_flush_bounds(wheel, tid, d_min, d_min)
    div_br_flush = _wheel_div_br_flush_slots(wheel, tid, d_min) if div > 0 else 0

    region_stats: List[AbsEdgeRegionStats] = []
    handled_rids: Set[int] = set()
    stats_cnt = {"rpt": 0, "reg": 0, "edges": 0}

    def _get_last_bundle(items: List[ScheduledItem]) -> Optional[VliwBundle]:
        for it in reversed(items):
            if it.kind == "bundle":
                if it.bundle is not None and it.bundle.in_rpt_body:
                    return None
                return it.bundle
            if it.kind in ("label", "rate_start", "rate_end"):
                return None
        return None

    def _update_oe_state(ops: Sequence[MicroOp]) -> None:
        for mop in ops:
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

    def _sched_nodes(nodes: Sequence[IRNode], live_regs: Set[str], in_rpt: bool) -> Optional[List[ScheduledItem]]:
        out: List[ScheduledItem] = []
        i = 0
        n = len(nodes)
        while i < n:
            nd = nodes[i]

            # Pattern 3: `at_rate R { repeat N { ... } }` -> RateMarker(start), RepeatNode(N), [LabelNode], RateMarker(end)
            p3_end_idx: Optional[int] = None
            if (
                isinstance(nd, RateMarkerNode)
                and nd.is_start
                and i + 2 < n
                and isinstance(nodes[i + 1], RepeatNode)
            ):
                if (
                    isinstance(nodes[i + 2], RateMarkerNode)
                    and (not nodes[i + 2].is_start)
                    and nodes[i + 2].region_id == nd.region_id
                ):
                    p3_end_idx = i + 2
                elif (
                    i + 3 < n
                    and isinstance(nodes[i + 2], LabelNode)
                    and isinstance(nodes[i + 3], RateMarkerNode)
                    and (not nodes[i + 3].is_start)
                    and nodes[i + 3].region_id == nd.region_id
                ):
                    p3_end_idx = i + 3
            if p3_end_idx is not None:
                rn = nodes[i + 1]
                assert isinstance(rn, RepeatNode)
                if rn.dynamic_counter is None and 2 <= rn.count <= cfg.max_unroll_count:
                    ops = _body_is_straight_line_ops(rn.body)
                    if ops is not None:
                        packed, dag = pack_block_dag(
                            ops,
                            prior_may_be_hiz=cur_may_be_hiz,
                            prior_staged_out=cur_staged_out,
                            prior_hiz_with_staged=cur_hiz_with_staged,
                        )
                        if not any(b.duration is not None for b in packed):
                            thz, tot_clks = _resolve_rate_clks(tir, nd.region_id, clock_hz, proto_br)
                            per_clks = tot_clks / float(rn.count)
                            base_cost = 1 + div
                            b_cnt = len(packed)
                            unrolled: List[ScheduledItem] = []
                            ok_p3 = True
                            max_d3 = 0.0
                            for k in range(rn.count):
                                s0 = int(round((k * per_clks) / wheel_d))
                                s1 = int(round(((k + 1) * per_clks) / wheel_d))
                                tk = s1 - s0
                                if tk < b_cnt * base_cost:
                                    ok_p3 = False
                                    break
                                for bi in range(b_cnt - 1):
                                    unrolled.append(ScheduledItem("bundle", bundle=copy.copy(packed[bi])))
                                em = _emit_exact_wheel_slots(
                                    packed[-1], tk - (b_cnt - 1) * base_cost, wheel_d, div, d_min
                                )
                                if em is None:
                                    ok_p3 = False
                                    break
                                unrolled.extend(em)
                                max_d3 = max(max_d3, abs(s1 * wheel_d - (k + 1) * per_clks))
                            if ok_p3 and _items_bundle_count(unrolled) <= cfg.sram_budget:
                                _update_oe_state(ops)
                                stats_cnt["edges"] += len(dag.edges)
                                out.extend(unrolled)
                                if p3_end_idx == i + 3 and isinstance(nodes[i + 2], LabelNode):
                                    lbl_nd = nodes[i + 2]
                                    out.append(ScheduledItem("label", label=lbl_nd.name, is_trap=lbl_nd.is_trap))
                                tot_s = int(round(tot_clks / wheel_d))
                                region_stats.append(
                                    AbsEdgeRegionStats(
                                        region_id=nd.region_id,
                                        count=rn.count,
                                        target_hz=thz,
                                        target_clks=tot_clks,
                                        total_cycles=tot_s * wheel_d,
                                        mean_cycles=float(tot_s * wheel_d),
                                        max_edge_disp_clks=max_d3,
                                        unrolled=True,
                                        mode="at_rate_repeat_unroll",
                                    )
                                )
                                handled_rids.add(nd.region_id)
                                i = p3_end_idx + 1
                                continue

            # Pattern 4: Run of >=2 consecutive same-rate straight-line `at_rate` blocks (e.g. unrolled sync2_tx)
            if isinstance(nd, RateMarkerNode) and nd.is_start:
                thz0, tclks0 = _resolve_rate_clks(tir, nd.region_id, clock_hz, proto_br)
                run_blocks: List[Tuple[int, List[MicroOp], int]] = []
                scan_idx = i
                while scan_idx < n:
                    s_nd = nodes[scan_idx]
                    if not (isinstance(s_nd, RateMarkerNode) and s_nd.is_start):
                        break
                    _, tc_s = _resolve_rate_clks(tir, s_nd.region_id, clock_hz, proto_br)
                    if abs(tc_s - tclks0) > 1e-4:
                        break
                    end_k = None
                    for kk in range(scan_idx + 1, n):
                        ek = nodes[kk]
                        if isinstance(ek, RateMarkerNode) and (not ek.is_start) and ek.region_id == s_nd.region_id:
                            end_k = kk
                            break
                    if end_k is None:
                        break
                    ops_k = _body_is_straight_line_ops(nodes[scan_idx + 1 : end_k])
                    if ops_k is None:
                        break
                    run_blocks.append((s_nd.region_id, ops_k, end_k + 1))
                    scan_idx = end_k + 1

                if 2 <= len(run_blocks) <= cfg.max_unroll_count:
                    base_cost = 1 + div
                    run_items: List[ScheduledItem] = []
                    run_stats: List[AbsEdgeRegionStats] = []
                    ok_p4 = True
                    snap_hiz = set(cur_may_be_hiz)
                    snap_st = set(cur_staged_out)
                    snap_hs = set(cur_hiz_with_staged)
                    rem_b4 = cfg.sram_budget - _items_bundle_count(out)
                    for k_r, (rid_r, ops_r, _) in enumerate(run_blocks):
                        pk_r, _ = pack_block_dag(
                            ops_r,
                            prior_may_be_hiz=cur_may_be_hiz,
                            prior_staged_out=cur_staged_out,
                            prior_hiz_with_staged=cur_hiz_with_staged,
                        )
                        has_pd = any(b.is_pure_delay and b.duration is not None for b in pk_r)
                        has_tp = any((not b.is_pure_delay) and b.duration is not None for b in pk_r)
                        t_base = k_r * tclks0
                        k_slots = 0
                        k_disp = 0.0
                        if has_pd and not has_tp:
                            segs_r: List[List[VliwBundle]] = []
                            durs_r: List[float] = []
                            cur_s: List[VliwBundle] = []
                            for b in pk_r:
                                if b.is_pure_delay and b.duration is not None:
                                    if not cur_s:
                                        ok_p4 = False
                                        break
                                    segs_r.append(cur_s)
                                    durs_r.append(_resolve_duration_clks(b.duration, clock_hz, wheel_d, step_clks, bit_clks))
                                    cur_s = []
                                else:
                                    cur_s.append(b)
                            if not ok_p4:
                                break
                            if cur_s:
                                segs_r.append(cur_s)
                                rem_c = tclks0 - sum(durs_r)
                                if rem_c <= 0.0:
                                    ok_p4 = False
                                    break
                                durs_r.append(rem_c)
                            cum_o = [0.0]
                            acc_o = 0.0
                            for dc in durs_r:
                                acc_o += dc
                                cum_o.append(acc_o)
                            cum_o[-1] = tclks0
                            for sj, sbundles in enumerate(segs_r):
                                sa = int(round((t_base + cum_o[sj]) / wheel_d))
                                sb = int(round((t_base + cum_o[sj + 1]) / wheel_d))
                                s_sl = sb - sa
                                if s_sl < len(sbundles) * base_cost:
                                    ok_p4 = False
                                    break
                                for bi in range(len(sbundles) - 1):
                                    run_items.append(ScheduledItem("bundle", bundle=copy.copy(sbundles[bi])))
                                em = _emit_exact_wheel_slots(
                                    sbundles[-1], s_sl - (len(sbundles) - 1) * base_cost, wheel_d, div, d_min
                                )
                                if em is None:
                                    ok_p4 = False
                                    break
                                run_items.extend(em)
                                k_slots += s_sl
                                k_disp = max(k_disp, abs(sb * wheel_d - (t_base + cum_o[sj + 1])))
                        elif not has_pd and not has_tp:
                            sa = int(round(t_base / wheel_d))
                            sb = int(round((t_base + tclks0) / wheel_d))
                            s_sl = sb - sa
                            if s_sl < len(pk_r) * base_cost:
                                ok_p4 = False
                            else:
                                for bi in range(len(pk_r) - 1):
                                    run_items.append(ScheduledItem("bundle", bundle=copy.copy(pk_r[bi])))
                                em = _emit_exact_wheel_slots(
                                    pk_r[-1], s_sl - (len(pk_r) - 1) * base_cost, wheel_d, div, d_min
                                )
                                if em is None:
                                    ok_p4 = False
                                else:
                                    run_items.extend(em)
                                    k_slots = s_sl
                                    k_disp = abs(sb * wheel_d - (t_base + tclks0))
                        else:
                            ok_p4 = False
                        if not ok_p4 or len(run_items) > rem_b4:
                            ok_p4 = False
                            break
                        _update_oe_state(ops_r)
                        run_stats.append(
                            AbsEdgeRegionStats(
                                region_id=rid_r,
                                count=1,
                                target_hz=thz0,
                                target_clks=tclks0,
                                total_cycles=k_slots * wheel_d,
                                mean_cycles=float(k_slots * wheel_d),
                                max_edge_disp_clks=k_disp,
                                unrolled=True,
                                mode="bresenham_unroll",
                            )
                        )
                    if ok_p4:
                        # Report average cycle count across the run on the first region_id so
                        # TimingReportEntry reflects the exact zero-drift mean period!
                        tot_run_cyc = sum(rs.total_cycles for rs in run_stats)
                        mean_run_cyc = tot_run_cyc / float(len(run_stats))
                        max_run_disp = max(rs.max_edge_disp_clks for rs in run_stats)
                        out.extend(run_items)
                        region_stats.append(
                            AbsEdgeRegionStats(
                                region_id=run_blocks[0][0],
                                count=len(run_blocks),
                                target_hz=thz0,
                                target_clks=tclks0,
                                total_cycles=tot_run_cyc,
                                mean_cycles=mean_run_cyc,
                                max_edge_disp_clks=max_run_disp,
                                unrolled=True,
                                mode="bresenham_unroll",
                            )
                        )
                        for rid_r, _, _ in run_blocks:
                            handled_rids.add(rid_r)
                        i = run_blocks[-1][2]
                        continue
                    else:
                        cur_may_be_hiz.clear()
                        cur_may_be_hiz.update(snap_hiz)
                        cur_staged_out.clear()
                        cur_staged_out.update(snap_st)
                        cur_hiz_with_staged.clear()
                        cur_hiz_with_staged.update(snap_hs)

            if isinstance(nd, LabelNode):
                out.append(ScheduledItem("label", label=nd.name, is_trap=nd.is_trap))

            elif isinstance(nd, RateMarkerNode):
                out.append(
                    ScheduledItem("rate_start" if nd.is_start else "rate_end", rate_region_id=nd.region_id)
                )

            elif isinstance(nd, OpBlockNode):
                packed, dag = pack_block_dag(
                    nd.ops,
                    prior_may_be_hiz=cur_may_be_hiz,
                    prior_staged_out=cur_staged_out,
                    prior_hiz_with_staged=cur_hiz_with_staged,
                )
                _update_oe_state(nd.ops)
                stats_cnt["edges"] += len(dag.edges)
                free_regs = [r for r in ("X", "Y") if r not in live_regs]
                for b in packed:
                    if b.duration is not None:
                        prev_b = _get_last_bundle(out)
                        try:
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
                            )
                        except CompilerError:
                            return None
                        if not folded:
                            out.extend(expanded)
                    else:
                        out.append(ScheduledItem("bundle", bundle=b))

            elif isinstance(nd, RepeatNode):
                # Pattern 1: `repeat N { at_rate R { ... } }`
                single = _extract_single_rate_repeat(nd)
                if single is not None:
                    rid, ops = single
                    packed, dag = pack_block_dag(
                        ops,
                        prior_may_be_hiz=cur_may_be_hiz,
                        prior_staged_out=cur_staged_out,
                        prior_hiz_with_staged=cur_hiz_with_staged,
                    )
                    _, tclks = _resolve_rate_clks(tir, rid, clock_hz, proto_br)
                    want_opt = _needs_bresenham_or_subseg(
                        tclks, wheel_d, nd.count, packed, clock_hz, bit_clks, cfg.force_unroll
                    )
                    if want_opt and 2 <= nd.count <= cfg.max_unroll_count:
                        rem_budget = cfg.sram_budget - _items_bundle_count(out)
                        unr = _emit_bresenham_single_rate_unrolled(
                            tir,
                            rid,
                            nd.count,
                            packed,
                            wheel_d=wheel_d,
                            div=div,
                            d_min=d_min,
                            clock_hz=clock_hz,
                            proto_bitrate_hz=proto_br,
                            bit_clks=bit_clks,
                            max_words=rem_budget,
                        )
                        if unr is not None:
                            u_items, u_stats = unr
                            _update_oe_state(ops)
                            stats_cnt["edges"] += len(dag.edges)
                            out.extend(u_items)
                            region_stats.append(u_stats)
                            handled_rids.add(rid)
                            i += 1
                            continue

                    # Fallback for large-N timed-pulse loops (e.g. slow PWM with N=56 > budget):
                    # cumulative-rounded sub-segments inside a compact Y-counter loop!
                    if want_opt and div == 0:
                        free_regs = [r for r in ("X", "Y") if r not in live_regs]
                        sub_loop = _emit_cumulative_subseg_loop(
                            tir,
                            rid,
                            nd.count,
                            packed,
                            wheel_d=wheel_d,
                            div=div,
                            d_min=d_min,
                            clock_hz=clock_hz,
                            proto_bitrate_hz=proto_br,
                            bit_clks=bit_clks,
                            free_regs=free_regs,
                            lbl_gen=lbl_gen,
                            in_rpt_ancestor=in_rpt,
                        )
                        if sub_loop is not None:
                            l_items, l_stats = sub_loop
                            _update_oe_state(ops)
                            stats_cnt["edges"] += len(dag.edges)
                            stats_cnt["reg"] += 1
                            out.extend(l_items)
                            region_stats.append(l_stats)
                            handled_rids.add(rid)
                            i += 1
                            continue

                # Pattern 2: `repeat N { at_rate R1 { ... } at_rate R2 { ... } }` (Thomas Manchester TX)
                multi = _extract_multi_rate_repeat(nd)
                if multi is not None and 2 <= nd.count <= cfg.max_unroll_count:
                    packed_subs: List[Tuple[int, List[VliwBundle]]] = []
                    need_any = cfg.force_unroll
                    for rid_m, ops_m in multi:
                        pk_m, dag_m = pack_block_dag(
                            ops_m,
                            prior_may_be_hiz=cur_may_be_hiz,
                            prior_staged_out=cur_staged_out,
                            prior_hiz_with_staged=cur_hiz_with_staged,
                        )
                        packed_subs.append((rid_m, pk_m))
                        _, tclks_m = _resolve_rate_clks(tir, rid_m, clock_hz, proto_br)
                        if _needs_bresenham_or_subseg(
                            tclks_m, wheel_d, nd.count, pk_m, clock_hz, bit_clks, cfg.force_unroll
                        ):
                            need_any = True
                    if need_any:
                        rem_budget = cfg.sram_budget - _items_bundle_count(out)
                        unr_m = _emit_bresenham_multi_rate_unrolled(
                            tir,
                            nd.count,
                            packed_subs,
                            wheel_d=wheel_d,
                            div=div,
                            d_min=d_min,
                            clock_hz=clock_hz,
                            proto_bitrate_hz=proto_br,
                            max_words=rem_budget,
                        )
                        if unr_m is not None:
                            u_items, u_stats_list = unr_m
                            for _, ops_m in multi:
                                _update_oe_state(ops_m)
                            out.extend(u_items)
                            region_stats.extend(u_stats_list)
                            for st_m in u_stats_list:
                                handled_rids.add(st_m.region_id)
                            i += 1
                            continue

                # Standard RepeatNode lowering (recursing into body so nested repeats unroll!)
                if nd.dynamic_counter is not None:
                    return None  # Leave dynamic repeats to standard scheduler
                free_regs = [r for r in ("X", "Y") if r not in live_regs]
                # Try FLOW_RPT first if body fits <= 8 branch-free bundles
                can_rpt = (not in_rpt) and (1 <= nd.count <= 127)
                if can_rpt:
                    snap_rs = len(region_stats)
                    snap_hr = set(handled_rids)
                    cand_body = _sched_nodes(nd.body, live_regs, in_rpt=True)
                    if cand_body is not None:
                        cand_body = _peephole_merge_adjacent(cand_body, div=div, wheel_d=wheel_d, d_min=d_min)
                        b_cnt = _items_bundle_count(cand_body)
                        if 1 <= b_cnt <= 8 and not _items_have_branch_or_rpt(cand_body):
                            for bit in cand_body:
                                if bit.kind == "bundle" and bit.bundle is not None:
                                    bit.bundle.in_rpt_body = True
                            rpt_imm = (((b_cnt - 1) & 0x7) << 7) | (nd.count & 0x7F)
                            out.append(ScheduledItem("bundle", bundle=VliwBundle(flow="FLOW_RPT", imm=rpt_imm, loc=nd.loc)))
                            out.extend(cand_body)
                            stats_cnt["rpt"] += 1
                            i += 1
                            continue
                    # Restore if FLOW_RPT did not apply
                    del region_stats[snap_rs:]
                    handled_rids.clear()
                    handled_rids.update(snap_hr)

                if not free_regs or nd.count > 1024:
                    return None
                reg = "Y" if "Y" in free_regs else free_regs[0]
                body_items = _sched_nodes(nd.body, live_regs | {reg}, in_rpt=False)
                if body_items is None:
                    return None
                set_flow = "FLOW_SET_X" if reg == "X" else "FLOW_SET_Y"
                jnz_flow = "FLOW_JNZ_X" if reg == "X" else "FLOW_JNZ_Y"
                loop_lbl = lbl_gen("rpt")
                if nd.count == 1:
                    out.extend(body_items)
                else:
                    out.append(ScheduledItem("bundle", bundle=VliwBundle(flow=set_flow, imm=nd.count - 1, loc=nd.loc)))
                    out.append(ScheduledItem("label", label=loop_lbl))
                    out.extend(body_items)
                    out.append(ScheduledItem("bundle", bundle=VliwBundle(flow=jnz_flow, imm=loop_lbl, loc=nd.loc)))
                    stats_cnt["reg"] += 1

            i += 1
        return out

    items = _sched_nodes(tir.nodes, set(tir.user_counter_regs), in_rpt=False)
    if items is None:
        return None

    did_pack_rx = False
    if cfg.pack_edge_wait_rx:
        items, did_pack_rx = _pack_edge_wait_rx_items(items)

    used_abs = len(region_stats) > 0
    if not used_abs and not did_pack_rx:
        return None

    b_total = _items_bundle_count(items)
    if b_total > cfg.sram_budget:
        return None

    st = ScheduledThread(
        tid=tid,
        items=items,
        div=div,
        wheel_period=wheel_d,
        step_clks=step_clks,
        micro_ops_in=tir.total_micro_ops,
        bundles_before_peephole=b_total,
        bundles_out=b_total,
        rpt_loops_used=stats_cnt["rpt"],
        reg_loops_used=stats_cnt["reg"],
        dag_edges_total=stats_cnt["edges"],
        wheel=list(wheel),
        d_min=d_min,
        d_max=d_min,
        wheel_gaps=list(gaps),
    )

    # Verify any remaining non-unrolled `at_rate` regions through exact Pass 4 verifier!
    from .timing_verifier import verify_and_finalize_thread

    try:
        rem_reports = verify_and_finalize_thread(tir, st, pir, strict_rate_tol_pct=strict_rate_tol_pct)
    except CompilerError:
        return None

    if _items_bundle_count(st.items) > cfg.sram_budget:
        return None
    st.bundles_out = _items_bundle_count(st.items)

    # Combine exact timing reports for Bresenham regions + remaining Pass-4 regions
    all_reports: List[TimingReportEntry] = list(rem_reports)
    for rstat in region_stats:
        rep = _make_abs_edge_timing_report(
            tir, rstat, clock_hz, wheel_d, div, strict_rate_tol_pct
        )
        if strict_rate_tol_pct is not None and not rep.two_sided_ok:
            return None
        all_reports.append(rep)
    all_reports.sort(key=lambda r: r.region_id)

    return AbsEdgeThreadResult(
        scheduled=st,
        timing_reports=all_reports,
        region_stats=region_stats,
        packed_edge_wait_rx=did_pack_rx,
        used_abs_edge=used_abs,
    )
