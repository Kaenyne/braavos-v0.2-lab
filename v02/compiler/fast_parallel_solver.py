"""
BRAAVOS v0.4.1 Fast 4-Way Parallel Software Solver (Frozen Silicon).

Software-only joint compiler & hardware-offload synthesizer targeting unmodified
frozen v0.4.1 silicon (`tt_um_lucasew0_braavos_v02` at 60 MHz, 128 VLIW words/thread,
8-entry TDM wheel, 2x 60 MHz PI-DPLLs, 4x 60 MHz Pin-CLCs with 7-bit sustain
counters, 6-rule TCAM reflex, 60 MHz edge latches, and `uo_obs_r` 2-cycle loopback).

Core upgrades over legacy uniform-loop `.bproto` lowering:
  A. Cumulative Fractional Error-Diffusion TX (`U2`):
     100% message-independent unrolled / super-frame-looped VLIW synthesis with
     exact wheel-slot quantization and `FLOW_JNZ_X` zero-overhead co-packing for
     `async_tx`, `nrz_tx`, `manch_tx`, `pwm_tx`, `sync_tx`, `sync2_tx`, `reply`,
     plus a message-independent multi-state fractional-remainder FSM for `ppm_tx`.
  B. Non-Truncating Joint Asymmetric Wheel (`L=1..8`) + 2x PI-DPLL Offload:
     Eliminates premature uniform-wheel truncation; fuses `FLOW_WAIT_DPLL | RX_SAMP`
     into 1 slot/bit (30 Mbps sustained drain on `d=2`); ranks candidate wheels by
     exact cycle-level worst-phase wire-oracle pass count and timing margin.
  C. 60 MHz Pin-CLC Sustain-Counter (`clc_scnt`) + 1-Cycle Hardware Trap Offload:
     Offloads `pwm_rx` and `ppm_rx` pulse/space width discrimination to the 4x
     60 MHz Pin-CLCs using hardwired-0 `src_vec[14]` sampling and unrolled 1-slot
     `WM_EDGE_*` capture, recovering sub-slot features down to 20 ns.
  D. 60 MHz TCAM One-Shot Start-Sync Trap + Minimax Unrolled Multi-Frame RX +
     2-Clock `uo_obs_r` Loopback Pipelining:
     Recovers multi-frame `async_rx`, non-DPLL `nrz_rx`/`manch_rx`, fast `sync2_tx`,
     and fast `sync_rx`/`sync2_rx` with stall-flush-aware wheel selection.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from functools import lru_cache
import math
import os
import sys
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_COMPILER_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402
from . import adv_superopt as A  # noqa: E402
from .backend import CompiledProtocol, CompiledThread  # noqa: E402

CLOCK_HZ: float = 60_000_000.0
CLK_NS: float = 1e9 / CLOCK_HZ  # 16.6666667 ns
IMEM_LIMIT: int = 128
# Hardwired constant-0 bit inside braavos_v02_pin_fe.v src_vec[15:14]
HARDWIRED_ZERO_SRC: int = 14


# =============================================================================
# Data Structures
# =============================================================================
@dataclass
class LaneSynthResult:
    """Result of synthesizing one lane on a specific `(wheel, tid, offload)`."""

    ok: bool
    margin_ns: float
    words32: List[int]
    div: int
    shift: int
    lanecfg: int
    lanein0: int
    lanein1: int
    start_pc: int = 0
    trap_pc: int = 0
    strategy: str = ""
    uses_dpll: Optional[int] = None
    dpll_cfg: Optional[Dict[str, Any]] = None
    uses_clc: bool = False
    clc_spec: Optional[Dict[str, Any]] = None
    uses_tcam_start: bool = False
    tcam_spec: Optional[Dict[str, Any]] = None
    needs_aux_pin: bool = False
    tx_words_fn: Optional[Callable[[Any], List[int]]] = None
    detail: str = ""


@dataclass
class GroupSolveResult:
    """Solved 4-lane (or largest feasible concurrent subset) compiled bundle."""

    whole_group_solved: bool
    active_indices: List[int]
    predicted_pass_indices: List[int]
    compiled: Optional[CompiledProtocol]
    pin_map: Dict[int, Dict[str, Any]]
    wheel: List[int]
    strategies: Dict[int, str]
    margins_ns: Dict[int, float]
    dpll_used: Dict[int, int]
    clc_used: Dict[int, int]
    tcam_used: List[int]
    details: Dict[int, str] = field(default_factory=dict)
    wheels_examined: int = 0
    budget_exhausted: bool = False
    termination_reason: str = "exhaustive_complete"
    optimality_status: str = "exhaustive_optimal"


class SubsetSolveResult(tuple):
    """6-tuple `(n_ok, min_m, sum_m, cp, pin_map, lane_results)` with search telemetry attributes."""

    wheels_examined: int
    budget_exhausted: bool
    early_stopped: bool
    termination_reason: str
    optimality_status: str

    def __new__(
        cls,
        n_ok: int,
        min_m: float,
        sum_m: float,
        cp: CompiledProtocol,
        pin_map: Dict[int, Dict[str, Any]],
        lane_results: Dict[int, LaneSynthResult],
        *,
        wheels_examined: int = 0,
        budget_exhausted: bool = False,
        early_stopped: bool = False,
        termination_reason: str = "exhaustive_complete",
        optimality_status: str = "exhaustive_optimal",
    ) -> "SubsetSolveResult":
        obj = super().__new__(cls, (n_ok, min_m, sum_m, cp, pin_map, lane_results))
        obj.wheels_examined = wheels_examined
        obj.budget_exhausted = budget_exhausted
        obj.early_stopped = early_stopped
        obj.termination_reason = termination_reason
        obj.optimality_status = optimality_status
        return obj


@dataclass
class _SubsetSearchOutcome:
    """Internal outcome wrapper carrying search telemetry even when no wheel is feasible."""

    result: Optional[SubsetSolveResult]
    wheels_examined: int
    budget_exhausted: bool
    early_stopped: bool
    termination_reason: str
    optimality_status: str


def _validate_search_options(
    max_wheels: Optional[int],
    exhaustive: bool,
    early_stop_margin_ns: float,
) -> Tuple[Optional[int], bool, float]:
    """Validate fast solver search budget and optimality flags."""
    if max_wheels is not None:
        if isinstance(max_wheels, bool) or not isinstance(max_wheels, int):
            raise ValueError(
                f"max_wheels must be None or a positive int, got {max_wheels!r} ({type(max_wheels).__name__})"
            )
        if max_wheels < 1:
            raise ValueError(f"max_wheels must be >= 1 (or None for unlimited), got {max_wheels}")
    if not isinstance(exhaustive, bool):
        raise ValueError(f"exhaustive must be a bool, got {exhaustive!r} ({type(exhaustive).__name__})")
    if isinstance(early_stop_margin_ns, bool) or not isinstance(early_stop_margin_ns, (int, float)):
        raise ValueError(
            f"early_stop_margin_ns must be a finite number, got {early_stop_margin_ns!r} "
            f"({type(early_stop_margin_ns).__name__})"
        )
    margin_f = float(early_stop_margin_ns)
    if not math.isfinite(margin_f):
        raise ValueError(f"early_stop_margin_ns must be finite, got {early_stop_margin_ns!r}")
    return max_wheels, exhaustive, margin_f


# =============================================================================
# Exact Wheel Geometry & Cycle-Exact VLIW Slot Helpers
# =============================================================================
def _wheel_slot_positions(wheel: Sequence[int], tid: int) -> List[int]:
    return A.wheel_positions(wheel, tid)


def _wheel_gaps(wheel: Sequence[int], tid: int) -> List[int]:
    return list(A.wheel_gap_profile(wheel, tid))


def _build_slot_cycles(wheel: Sequence[int], tid: int, n_slots: int, phase_idx: int = 0) -> List[int]:
    """Return clock offsets `[0, c_1, c_2, ...]` of `n_slots` consecutive wheel slots for `tid`."""
    gaps = _wheel_gaps(wheel, tid)
    if not gaps:
        return []
    k = len(gaps)
    c = [0]
    p = phase_idx % k
    for _ in range(n_slots - 1):
        c.append(c[-1] + gaps[p])
        p = (p + 1) % k
    return c


def _flushed_slots_at(c: Sequence[int], s: int) -> int:
    """Count younger slots `s' > s` inside `(c[s], c[s] + 2]` flushed by `ex_dly_flush` or taken branch."""
    t_ex = c[s] + 2
    cnt = 0
    j = s + 1
    while j < len(c) and c[j] <= t_ex:
        cnt += 1
        j += 1
    return cnt


def _advance_slot_with_dly(c: Sequence[int], s: int, dly: int, *, is_branch_taken: bool = False) -> int:
    """Exact next instruction slot index after executing an instruction at slot `s` with `dly`."""
    if dly == 0 and not is_branch_taken:
        return s + 1
    return s + 1 + _flushed_slots_at(c, s) + dly


def _stall_poll_clks(wheel: Sequence[int], tid: int) -> Tuple[int, int]:
    """Return `(min_poll_clks, max_poll_clks)` between consecutive EX polls of a stalled `FLOW_WAIT`."""
    gaps = _wheel_gaps(wheel, tid)
    if not gaps:
        return (999, 999)
    c = _build_slot_cycles(wheel, tid, len(gaps) * 6 + 10, 0)
    polls: List[int] = []
    for p in range(len(gaps)):
        nxt = _advance_slot_with_dly(c, p, 0, is_branch_taken=True)
        polls.append(c[nxt] - c[p])
    return (min(polls), max(polls))


def _emit_step_words(
    base_word: int,
    c: Sequence[int],
    s_cur: int,
    s_tgt: int,
) -> Optional[Tuple[List[int], int]]:
    """Emit `[word_at_s_cur, optional NOPs...]` so the NEXT instruction executes at exact slot `s_tgt`."""
    if s_tgt <= s_cur:
        return None
    words: List[int] = []
    cur = s_cur
    first = True
    while cur < s_tgt:
        rem = s_tgt - cur
        fl = _flushed_slots_at(c, cur)
        # Try direct 1-step without flush (`dly=0`) if rem == 1
        if rem == 1:
            words.append(base_word if first else A.encode_word32())
            cur += 1
            first = False
            continue
        # Try `dly = 1..7` if it lands <= s_tgt
        # Next slot with dly=k is cur + 1 + fl + k
        max_k = min(7, rem - 1 - fl)
        if max_k >= 1:
            w = base_word if first else A.encode_word32()
            # Set dly bits [12:10]
            w = (w & ~(0x7 << 10)) | ((max_k & 0x7) << 10)
            words.append(w)
            cur = cur + 1 + fl + max_k
            first = False
            continue
        # Otherwise (rem <= fl + 1, e.g. d=1/2 needing 2-slot step): emit dly=0 (no flush!)
        words.append(base_word if first else A.encode_word32())
        cur += 1
        first = False
        if len(words) > IMEM_LIMIT:
            return None
    return (words, cur)


def _eval_match_span_ns(actual_ns: Sequence[float], ideal_ns: Sequence[float]) -> Tuple[float, float]:
    """Return `(best_span_ns, best_k)` where `span = max(dev) - min(dev)` over `k in [0.985, 1.015]`."""
    a0 = actual_ns[0]
    best_span = 1e18
    best_k = 1.0
    for s_ in range(-15, 16):
        k = 1.0 + s_ / 1000.0
        mn = 1e18
        mx = -1e18
        for a, idl in zip(actual_ns, ideal_ns):
            d = (a - a0) - idl * k
            if d < mn:
                mn = d
            if d > mx:
                mx = d
        sp = mx - mn
        if sp < best_span:
            best_span = sp
            best_k = k
    return best_span, best_k


def _simulate_slot_schedule_all_phases(
    words32: Sequence[int],
    wheel: Sequence[int],
    tid: int,
    *,
    num_events: int,
    event_pc_set: Optional[set] = None,
    max_clks: int = 8000,
) -> List[List[int]]:
    """Fast 0-clock exact slot-step execution across all distinct wheel starting phases."""
    pos = _wheel_slot_positions(wheel, tid)
    if not pos:
        return []
    gaps = _wheel_gaps(wheel, tid)
    n_phases = 1 if len(set(gaps)) == 1 else len(pos)
    min_gap = min(gaps)
    max_slots = int(math.ceil(max_clks / float(min_gap))) + 64
    n_w = len(words32)

    out: List[List[int]] = []
    for p_idx in range(n_phases):
        c = _build_slot_cycles(wheel, tid, max_slots, phase_idx=p_idx)
        ev_clks: List[int] = []
        pc = 0
        s = 0
        x = 0
        rpt_en = False
        rpt_cnt = 0
        rpt_start = 0
        rpt_end = 0
        steps = 0
        max_steps = max(num_events * 12 + 200, 1000)

        while s < max_slots - 16 and 0 <= pc < n_w and steps < max_steps:
            steps += 1
            w = words32[pc]
            if event_pc_set is None or pc in event_pc_set:
                ev_clks.append(c[s])
                if len(ev_clks) >= num_events:
                    break
            flow = (w >> 13) & 0xF
            dly = (w >> 10) & 0x7
            imm = w & 0x3FF
            imm_lo = imm & 0x7F
            imm_hi = (imm >> 7) & 0x7

            branch_taken = False
            rpt_1inst_flush = False
            if flow == A.FLOW_HALT:
                break
            elif flow == A.FLOW_SET_X:
                x = imm
                nxt_pc = pc + 1
            elif flow == A.FLOW_JMP:
                branch_taken = True
                nxt_pc = imm_lo
                rpt_en = False
            elif flow == A.FLOW_JNZ_X:
                if x != 0:
                    x -= 1
                    branch_taken = True
                    nxt_pc = imm_lo
                    rpt_en = False
                else:
                    nxt_pc = pc + 1
            elif flow == A.FLOW_RPT:
                cnt_src = imm_lo if imm_lo != 0 else (x & 0x7F)
                rpt_start = (pc + 1) & 0x7F
                rpt_end = (pc + 1 + imm_hi) & 0x7F
                rpt_en = cnt_src > 1
                rpt_cnt = (cnt_src - 1) if rpt_en else 0
                nxt_pc = (pc + 1) & 0x7F
                # Exact `ex_rpt_1inst_flush`: triggers when imm_hi==0, rpt_en, and id_valid (next slot is c[s]+1)
                if imm_hi == 0 and rpt_en and (s + 1 < len(c)) and (c[s + 1] == c[s] + 1):
                    rpt_1inst_flush = True
            else:
                if rpt_en and pc == rpt_end:
                    nxt_pc = rpt_start
                    if rpt_cnt <= 1:
                        rpt_en = False
                        rpt_cnt = 0
                    else:
                        rpt_cnt -= 1
                else:
                    nxt_pc = (pc + 1) & 0x7F

            s = _advance_slot_with_dly(c, s, dly, is_branch_taken=(branch_taken or rpt_1inst_flush))
            pc = nxt_pc

        if len(ev_clks) < num_events:
            return []
        out.append(ev_clks[:num_events])
    return out


# =============================================================================
# Upgrade A: Cumulative Fractional Error-Diffusion TX Synthesizers (`U2`)
# =============================================================================
def _plan_fractional_slots(
    ideal_ns: Sequence[float],
    c: Sequence[int],
    k_scale: float,
    min_slot_step: int = 1,
    start_slot: int = 0,
) -> Optional[List[int]]:
    """Map ideal event times `ideal_ns` (relative to `ideal_ns[0]=0`) onto strictly increasing slot indices `s`."""
    if not ideal_ns:
        return []
    t0_ns = c[start_slot] * CLK_NS
    slots: List[int] = [start_slot]
    n_c = len(c)
    for idx in range(1, len(ideal_ns)):
        target_ns = t0_ns + ideal_ns[idx] * k_scale
        lo = slots[-1] + min_slot_step
        if lo >= n_c:
            return None
        # Advance to nearest slot >= lo
        best_s = lo
        best_err = abs(c[lo] * CLK_NS - target_ns)
        j = lo + 1
        while j < n_c:
            err = abs(c[j] * CLK_NS - target_ns)
            if err <= best_err:
                best_err = err
                best_s = j
                j += 1
            else:
                break
        slots.append(best_s)

    # 2-pass minimax polish: nudge extreme outlier slot by +/-1 if strictly lowers span
    for _ in range(3):
        devs = [(c[s] - c[slots[0]]) * CLK_NS - ideal_ns[i] * k_scale for i, s in enumerate(slots)]
        cur_span = max(devs) - min(devs)
        improved = False
        hi_i = max(range(1, len(slots)), key=lambda i: devs[i])
        lo_i = min(range(1, len(slots)), key=lambda i: devs[i])
        # Try pulling max-late outlier 1 slot earlier
        if slots[hi_i] - 1 >= slots[hi_i - 1] + min_slot_step:
            cand = list(slots)
            cand[hi_i] -= 1
            d2 = [(c[s] - c[cand[0]]) * CLK_NS - ideal_ns[i] * k_scale for i, s in enumerate(cand)]
            if max(d2) - min(d2) < cur_span - 1e-6:
                slots = cand
                improved = True
        # Try pushing min-early outlier 1 slot later
        if not improved and slots[lo_i] + 1 < n_c and (
            lo_i == len(slots) - 1 or slots[lo_i] + 1 <= slots[lo_i + 1] - min_slot_step
        ):
            cand = list(slots)
            cand[lo_i] += 1
            d2 = [(c[s] - c[cand[0]]) * CLK_NS - ideal_ns[i] * k_scale for i, s in enumerate(cand)]
            if max(d2) - min(d2) < cur_span - 1e-6:
                slots = cand
                improved = True
        if not improved:
            break
    return slots


def _wait60_next_phase(wheel: Tuple[int, ...], tid: int, start_ph: int, w: int) -> Optional[int]:
    """Exact cycle-level transition of `FLOW_WAIT_60(w)` in `braavos_v02_barrel_core.v`.

    Returns the slot-phase index (in `0..M-1`) at which the instruction immediately
    following `FLOW_WAIT_60(w)` executes, given `FLOW_WAIT_60(w)` started at `start_ph`.
    """
    L = len(wheel)
    slots = [i for i, t in enumerate(wheel) if t == tid]
    if not slots:
        return None
    widx = slots[start_ph]
    pc = 0
    id_v, id_pc = False, 0
    ex_v, ex_pc = False, 0
    armed = False
    cnt = 0
    for c in range(200):
        ex_stall = False
        ex_start = False
        ex_clr = False
        if ex_v and ex_pc == 0:
            if not armed:
                if w != 0:
                    ex_stall = True
                    ex_start = True
            elif cnt != 0:
                ex_stall = True
            else:
                ex_clr = True
        elif ex_v and ex_pc == 1:
            if_widx = (slots[start_ph] + (c - 2)) % L
            return slots.index(if_widx)

        next_cnt = (cnt - 1) if (armed and cnt > 0) else cnt
        next_armed = armed
        if ex_start:
            next_cnt = w
            next_armed = True
        elif ex_clr:
            next_armed = False

        if_hit = (wheel[widx] == tid)
        if ex_stall:
            next_ex_v, next_ex_pc = False, 0
            next_id_v, next_id_pc = False, 0
            next_pc = ex_pc
        else:
            next_ex_v, next_ex_pc = id_v, id_pc
            if if_hit:
                next_id_v, next_id_pc = True, pc
                next_pc = pc + 1
            else:
                next_id_v, next_id_pc = False, 0
                next_pc = pc

        cnt, armed = next_cnt, next_armed
        ex_v, ex_pc = next_ex_v, next_ex_pc
        id_v, id_pc = next_id_v, next_id_pc
        pc = next_pc
        widx = (widx + 1) % L
    return None


@lru_cache(maxsize=4096)
def _find_wait60_phase_aligner(wheel: Tuple[int, ...], tid: int) -> Optional[Tuple[Tuple[int, ...], int]]:
    """Find a 1..3-instruction `FLOW_WAIT_60` sequence collapsing ALL starting wheel phases
    of `tid` onto one deterministic wheel phase `aligned_ph` (0 pins, 0 hardware resources!)."""
    slots = [i for i, t in enumerate(wheel) if t == tid]
    M = len(slots)
    if M <= 1:
        return ((), 0)
    trans = {w: [_wait60_next_phase(wheel, tid, ph, w) for ph in range(M)] for w in range(1, 17)}
    init = tuple(range(M))
    q: deque = deque([(init, ())])
    seen = {init}
    while q:
        state, seq = q.popleft()
        if len(state) == 1:
            return (seq, state[0])
        if len(seq) >= 3:
            continue
        for w in range(1, 17):
            nxt = [trans[w][ph] for ph in state]
            if any(x is None for x in nxt):
                continue
            ns = tuple(sorted(set(nxt)))
            if ns not in seen:
                seen.add(ns)
                q.append((ns, seq + (w,)))
    return None


def _synth_unrolled_bitstream_tx(
    task: Any,
    wheel: Sequence[int],
    tid: int,
    *,
    ideal_ns: List[float],
    event_ops: List[int],
    shift_csr: int,
    init_out: int,
    init_oe: int,
    prefix_words: Sequence[int] = (),
    suffix_words: Sequence[int] = (),
    tol_span_ns: float,
    strategy_name: str,
    tx_words_fn: Callable[[Any], List[int]],
    check_frame_spans: Optional[List[Tuple[int, int]]] = None,
    min_frame_start_gap_ns: Optional[float] = None,
) -> LaneSynthResult:
    """Synthesize a message-independent unrolled fractional TX schedule verified across ALL wheel phases.

    On asymmetric wheels (`len(set(gaps)) > 1`), automatically inserts a 1..3-word
    `FLOW_WAIT_60` self-synchronizing wheel-phase aligner so ALL starting phases
    (even post-async-RX in `reply_both`) collapse onto the single optimal wheel phase!
    """
    gaps = _wheel_gaps(wheel, tid)
    if not gaps:
        return LaneSynthResult(False, -1e9, [], 0, shift_csr, 0, 0, 0)

    n_ev = len(ideal_ns)
    max_t_ns = ideal_ns[-1] * 1.05 + 200.0
    min_gap = min(gaps)
    n_slots_needed = int(math.ceil(max_t_ns / (min_gap * CLK_NS))) + 64
    k_grid = [1.0 + s_ / 1000.0 for s_ in (-15, -12, -9, -6, -3, 0, 3, 6, 9, 12, 15)]

    best_words: Optional[List[int]] = None
    best_margin = -1e9
    best_k_used = 1.0
    best_aligned = False
    post_len = len(suffix_words)

    def _eval_actual_ns(act_ns: List[float]) -> float:
        if check_frame_spans:
            f_margin = 1e9
            for fi, (lo_i, hi_i) in enumerate(check_frame_spans):
                sub_act = act_ns[lo_i:hi_i]
                sub_idl = [ideal_ns[j] - ideal_ns[lo_i] for j in range(lo_i, hi_i)]
                sp, _ = _eval_match_span_ns(sub_act, sub_idl)
                f_margin = min(f_margin, tol_span_ns - sp)
                if fi > 0 and min_frame_start_gap_ns is not None:
                    prev_lo = check_frame_spans[fi - 1][0]
                    gap_m = (act_ns[lo_i] - act_ns[prev_lo]) - min_frame_start_gap_ns
                    f_margin = min(f_margin, gap_m)
            return f_margin
        sp, _ = _eval_match_span_ns(act_ns, ideal_ns)
        return tol_span_ns - sp

    is_asym = (len(set(gaps)) > 1)
    aligner = _find_wait60_phase_aligner(tuple(wheel), tid) if is_asym else None

    if is_asym and aligner is not None:
        w_seq, aligned_ph = aligner
        align_words = [A.encode_word32(flow=A.FLOW_WAIT_60, imm=w) for w in w_seq]
        n_ph = len(gaps)
        for s0 in range(n_ph):
            eff_ph = (aligned_ph + s0) % n_ph
            c_ph = _build_slot_cycles(wheel, tid, n_slots_needed, phase_idx=eff_ph)
            head_words = list(prefix_words) + align_words + [A.encode_word32()] * s0
            if len(head_words) + n_ev + post_len > IMEM_LIMIT:
                continue
            for k_sc in k_grid:
                slots = _plan_fractional_slots(ideal_ns, c_ph, k_sc, min_slot_step=1, start_slot=0)
                if slots is None:
                    continue
                act_ns = [(c_ph[s] - c_ph[slots[0]]) * CLK_NS for s in slots]
                m_cand = _eval_actual_ns(act_ns)
                if m_cand <= best_margin:
                    continue
                words: List[int] = list(head_words)
                ok_build = True
                for i in range(n_ev):
                    if i < n_ev - 1:
                        step = _emit_step_words(event_ops[i], c_ph, slots[i], slots[i + 1])
                        if step is None:
                            ok_build = False
                            break
                        words.extend(step[0])
                    else:
                        words.append(event_ops[i])
                    if len(words) + post_len > IMEM_LIMIT:
                        ok_build = False
                        break
                if not ok_build:
                    continue
                words.extend(suffix_words)
                if len(words) > IMEM_LIMIT:
                    continue
                best_margin = m_cand
                best_words = words
                best_k_used = k_sc
                best_aligned = True

    # Uniform wheel (or fallback if no aligner exists for an asymmetric wheel): evaluate across all phases
    if best_words is None or best_margin < 0.05:
        c0 = _build_slot_cycles(wheel, tid, n_slots_needed, phase_idx=0)
        pre_len = len(prefix_words)
        for k_sc in k_grid:
            slots = _plan_fractional_slots(ideal_ns, c0, k_sc, min_slot_step=1, start_slot=pre_len)
            if slots is None:
                continue
            words = list(prefix_words)
            event_pcs: set = set()
            ok_build = True
            for i in range(n_ev):
                event_pcs.add(len(words))
                if i < n_ev - 1:
                    step = _emit_step_words(event_ops[i], c0, slots[i], slots[i + 1])
                    if step is None:
                        ok_build = False
                        break
                    words.extend(step[0])
                else:
                    words.append(event_ops[i])
                if len(words) + post_len > IMEM_LIMIT:
                    ok_build = False
                    break
            if not ok_build:
                continue
            words.extend(suffix_words)
            if len(words) > IMEM_LIMIT:
                continue

            phase_clks = _simulate_slot_schedule_all_phases(
                words, wheel, tid, num_events=n_ev, event_pc_set=event_pcs,
                max_clks=int(math.ceil(max_t_ns / CLK_NS)) + 400,
            )
            if not phase_clks:
                continue

            worst_margin = 1e9
            for ev_clks in phase_clks:
                act_ns = [clk * CLK_NS for clk in ev_clks]
                worst_margin = min(worst_margin, _eval_actual_ns(act_ns))

            if worst_margin > best_margin:
                best_margin = worst_margin
                best_words = words
                best_k_used = k_sc
                best_aligned = False

    if best_words is None:
        return LaneSynthResult(False, -1e9, [], 0, shift_csr, 0, 0, 0, detail="unroll_imem_or_plan_fail")

    lanecfg = ((init_oe & 0xF) << 8) | ((init_out & 0xF) << 4)
    tag = "_w60" if best_aligned else ""
    return LaneSynthResult(
        ok=(best_margin >= 0.05),
        margin_ns=best_margin,
        words32=best_words,
        div=0,
        shift=shift_csr,
        lanecfg=lanecfg,
        lanein0=0,
        lanein1=0,
        strategy=f"{strategy_name}{tag}(k={best_k_used:.3f},w={len(best_words)})",
        tx_words_fn=tx_words_fn,
        detail="" if best_margin >= 0.05 else f"tx_span_margin={best_margin:.2f}ns",
    )


def _synth_async_tx(task: Any, wheel: Sequence[int], tid: int) -> LaneSynthResult:
    """Fractional error-diffusion unrolled `async_tx` (100% message-independent)."""
    wt = task.W + 2
    tot_bits = task.m * wt
    tol_span = 0.4 * task.feat
    shift = A.pack_shift_csr(tx_bits=wt, rx_bits=8, lsb_first=True, autopull=True, autopush=False)
    init_out = task.idle & 1
    init_oe = 0x1

    # Ideal times for all m frames (each frame is [act] + W data + [idle])
    # Insert 1.0*T stop bit between frames (with slight +0.08*T buffer when m > 1 so stop bit is never short)
    ideal_ns: List[float] = []
    frame_spans: List[Tuple[int, int]] = []
    t_cur = 0.0
    for q in range(task.m):
        lo = len(ideal_ns)
        for j in range(wt):
            ideal_ns.append(t_cur + j * task.T)
        frame_spans.append((lo, len(ideal_ns)))
        t_cur += wt * task.T + (0.15 * task.T if task.m > 1 else 0.0)

    event_ops = [A.encode_word32(tx=A.TX_TSR) for _ in range(tot_bits)]
    prefix = [A.encode_word32(tx=A.TX_PULL)]
    suffix = [A.encode_word32(flow=A.FLOW_HALT)]
    min_gap_ns = (task.W + 2) * task.T * 0.985 - tol_span + 0.5

    def tx_fn(t: Any) -> List[int]:
        out = []
        for fr in t.line_tx():
            w = sum(b << idx for idx, b in enumerate(fr))
            out.append(w)
        return out

    return _synth_unrolled_bitstream_tx(
        task, wheel, tid,
        ideal_ns=ideal_ns,
        event_ops=event_ops,
        shift_csr=shift,
        init_out=init_out,
        init_oe=init_oe,
        prefix_words=prefix,
        suffix_words=suffix,
        tol_span_ns=tol_span,
        strategy_name="async_tx_frac_unroll",
        tx_words_fn=tx_fn,
        check_frame_spans=frame_spans,
        min_frame_start_gap_ns=min_gap_ns,
    )


def _synth_nrz_tx(task: Any, wheel: Sequence[int], tid: int) -> LaneSynthResult:
    """Fractional error-diffusion unrolled `nrz_tx` (start bit `act` + `n` payload bits)."""
    tol_span = 0.4 * task.feat
    shift = A.pack_shift_csr(tx_bits=task.W, rx_bits=8, lsb_first=True, autopull=True, autopush=False)
    init_out = task.idle & 1
    init_oe = 0x1

    n_ev = 1 + task.n
    ideal_ns = [j * task.T for j in range(n_ev)]
    act_op = A.TX_C1 if task.act == 1 else A.TX_C0
    event_ops = [A.encode_word32(tx=act_op)] + [A.encode_word32(tx=A.TX_TSR) for _ in range(task.n)]
    prefix = [A.encode_word32(tx=A.TX_PULL)]
    suffix = [A.encode_word32(flow=A.FLOW_HALT)]

    def tx_fn(t: Any) -> List[int]:
        return [
            sum(b << idx for idx, b in enumerate(t.bits[j : j + t.W]))
            for j in range(0, len(t.bits), t.W)
        ]

    res = _synth_unrolled_bitstream_tx(
        task, wheel, tid,
        ideal_ns=ideal_ns,
        event_ops=event_ops,
        shift_csr=shift,
        init_out=init_out,
        init_oe=init_oe,
        prefix_words=prefix,
        suffix_words=suffix,
        tol_span_ns=tol_span,
        strategy_name="nrz_tx_frac_unroll",
        tx_words_fn=tx_fn,
    )
    if res.ok:
        return res

    # Fallback if unroll exceeded 128 words (large n with d_min < 3 NOPs): super-frame JNZ_X loop
    gaps = _wheel_gaps(wheel, tid)
    if not gaps or len(set(gaps)) != 1:
        return res
    d = gaps[0]
    fl_br = 2 if d == 1 else (1 if d == 2 else 0)
    c_u = _build_slot_cycles(wheel, tid, 256, 0)
    best_loop = res
    for K in (1, 2, 3, 4, 6, 8, 12, 16):
        if K > task.n:
            continue
        q, rem = divmod(task.n, K)
        if q < 1:
            continue
        # Try +/-1.5% clock scaling for K*T in slots
        for k_scale in (0.985, 0.992, 1.0, 1.008, 1.015):
            ideal_k_slots = (K * task.T * k_scale) / (d * CLK_NS)
            for tot_k_slots in sorted({max(K, int(math.floor(ideal_k_slots))), max(K, int(math.ceil(ideal_k_slots)))}):
                k_ideal = [j * (tot_k_slots / float(K)) for j in range(K + 1)]
                k_slots = [int(round(x)) for x in k_ideal]
                if any(k_slots[j + 1] <= k_slots[j] for j in range(K)):
                    continue
                steps = [k_slots[j + 1] - k_slots[j] for j in range(K)]
                # On the last bit of the loop body (`FLOW_JNZ_X`), a taken branch costs >= (1 + fl_br) slots!
                if steps[-1] < 1 + fl_br:
                    continue
                # Build start bit step
                s_start = max(1, int(round((task.T * k_scale) / (d * CLK_NS))))
                st_start = _emit_step_words(A.encode_word32(tx=act_op), c_u, 0, s_start)
                if st_start is None:
                    continue
                words = [
                    A.encode_word32(tx=A.TX_PULL),
                    A.encode_word32(flow=A.FLOW_SET_X, imm=q - 1),
                ]
                ev_pcs: set = {len(words)}
                words.extend(st_start[0])
                lbl_loop = len(words)
                ok_k = True
                for j in range(K):
                    ev_pcs.add(len(words))
                    if j < K - 1:
                        st_j = _emit_step_words(A.encode_word32(tx=A.TX_TSR), c_u, 0, steps[j])
                        if st_j is None:
                            ok_k = False
                            break
                        words.extend(st_j[0])
                    else:
                        # Last bit: `TX_TSR` + optional NOPs + `FLOW_JNZ_X(lbl_loop)`
                        rem_s = steps[j] - (1 + fl_br)
                        if rem_s <= 7:
                            # Co-pack `TX_TSR | FLOW_JNZ_X(lbl_loop) | dly=rem_s`!
                            words.append(A.encode_word32(tx=A.TX_TSR, flow=A.FLOW_JNZ_X, imm=lbl_loop, dly=rem_s))
                        else:
                            # Emit `TX_TSR` with delay `(steps[j] - (1 + fl_br))`, then `FLOW_JNZ_X(lbl_loop)`
                            st_pre = _emit_step_words(A.encode_word32(tx=A.TX_TSR), c_u, 0, steps[j] - (1 + fl_br))
                            if st_pre is None:
                                ok_k = False
                                break
                            words.extend(st_pre[0])
                            words.append(A.encode_word32(flow=A.FLOW_JNZ_X, imm=lbl_loop))
                if not ok_k:
                    continue
                if rem > 0 and fl_br > 0 and (steps[-1] - (1 + fl_br)) == 0:
                    words.extend([A.encode_word32()] * fl_br)
                for j in range(rem):
                    ev_pcs.add(len(words))
                    if j < rem - 1:
                        st_r = _emit_step_words(A.encode_word32(tx=A.TX_TSR), c_u, 0, steps[j % K])
                        if st_r is None:
                            ok_k = False
                            break
                        words.extend(st_r[0])
                    else:
                        words.append(A.encode_word32(tx=A.TX_TSR))
                if not ok_k:
                    continue
                words.append(A.encode_word32(flow=A.FLOW_HALT))
                if len(words) > IMEM_LIMIT:
                    continue
                # Verify exact event schedule!
                pclks = _simulate_slot_schedule_all_phases(
                    words, wheel, tid, num_events=n_ev, event_pc_set=ev_pcs,
                    max_clks=int(math.ceil(n_ev * task.T / CLK_NS)) + 600,
                )
                if not pclks:
                    continue
                sp, _ = _eval_match_span_ns([c * CLK_NS for c in pclks[0]], ideal_ns)
                m_ns = tol_span - sp
                if m_ns > best_loop.margin_ns:
                    lanecfg = ((init_oe & 0xF) << 8) | ((init_out & 0xF) << 4)
                    best_loop = LaneSynthResult(
                        ok=(m_ns >= 0.05),
                        margin_ns=m_ns,
                        words32=words,
                        div=0,
                        shift=shift,
                        lanecfg=lanecfg,
                        lanein0=0,
                        lanein1=0,
                        strategy=f"nrz_tx_superframe(K={K},d={d},w={len(words)})",
                        tx_words_fn=tx_fn,
                        detail="" if m_ns >= 0.05 else f"tx_span_margin={m_ns:.2f}ns",
                    )
    return best_loop


def _synth_manch_tx(task: Any, wheel: Sequence[int], tid: int) -> LaneSynthResult:
    """Fractional error-diffusion unrolled `manch_tx` (2*n <= 64 half-bits, both pol=0 & pol=1)."""
    tol_span = 0.4 * task.feat
    shift = A.pack_shift_csr(tx_bits=task.W, rx_bits=8, lsb_first=True, autopull=True, autopush=False)
    init_out = task.idle & 1
    init_oe = 0x1

    n_half = 2 * task.n
    half_ns = task.T / 2.0
    ideal_ns = [j * half_ns for j in range(n_half)]
    if task.pol == 0:
        # First half = ~b (TX_DIFF_PEEK drives l0=~b without shifting!), second half = b (TX_TSR shifts!)
        op0 = A.encode_word32(tx=A.TX_DIFF_PEEK)
        op1 = A.encode_word32(tx=A.TX_TSR)
    else:
        # First half = b (TX_TSR_PEEK), second half = ~b (TX_TSR_INV shifts!)
        op0 = A.encode_word32(tx=A.TX_TSR_PEEK)
        op1 = A.encode_word32(tx=A.TX_TSR_INV)
    event_ops = [op0 if (j % 2 == 0) else op1 for j in range(n_half)]
    prefix = [A.encode_word32(tx=A.TX_PULL)]
    suffix = [A.encode_word32(flow=A.FLOW_HALT)]

    def tx_fn(t: Any) -> List[int]:
        return [
            sum(b << idx for idx, b in enumerate(t.bits[j : j + t.W]))
            for j in range(0, len(t.bits), t.W)
        ]

    return _synth_unrolled_bitstream_tx(
        task, wheel, tid,
        ideal_ns=ideal_ns,
        event_ops=event_ops,
        shift_csr=shift,
        init_out=init_out,
        init_oe=init_oe,
        prefix_words=prefix,
        suffix_words=suffix,
        tol_span_ns=tol_span,
        strategy_name="manch_tx_frac_unroll",
        tx_words_fn=tx_fn,
    )


def _synth_pwm_tx(task: Any, wheel: Sequence[int], tid: int) -> LaneSynthResult:
    """Message-independent fractional error-diffusion `pwm_tx` (full unroll or K-bit super-frame loop)."""
    tol_span = 0.4 * task.feat
    shift = A.pack_shift_csr(tx_bits=task.W, rx_bits=8, lsb_first=True, autopull=True, autopush=False)
    init_out = task.idle & 1
    init_oe = 0x1
    lanecfg = ((init_oe & 0xF) << 8) | ((init_out & 0xF) << 4)

    t_short = min(task.t0, task.t1)
    t_long = max(task.t0, task.t1)
    act_op = A.TX_C1 if task.act == 1 else A.TX_C0
    idle_op = A.TX_C1 if task.idle == 1 else A.TX_C0
    inv_shift = ((task.long1 == 1) != (task.act == 1))
    mid_op = A.TX_TSR_INV if inv_shift else A.TX_TSR

    def tx_fn(t: Any) -> List[int]:
        return [
            sum(b << idx for idx, b in enumerate(t.bits[j : j + t.W]))
            for j in range(0, len(t.bits), t.W)
        ]

    # Strategy 1: Full unroll when 3*n + 4 <= 128
    if 3 * task.n + 4 <= IMEM_LIMIT:
        ideal_ns: List[float] = []
        event_ops: List[int] = []
        for j in range(task.n):
            base = j * task.T
            ideal_ns.extend([base, base + t_short, base + t_long])
            event_ops.extend([
                A.encode_word32(tx=act_op),
                A.encode_word32(tx=mid_op),
                A.encode_word32(tx=idle_op),
            ])
        res = _synth_unrolled_bitstream_tx(
            task, wheel, tid,
            ideal_ns=ideal_ns,
            event_ops=event_ops,
            shift_csr=shift,
            init_out=init_out,
            init_oe=init_oe,
            prefix_words=[A.encode_word32(tx=A.TX_PULL)],
            suffix_words=[A.encode_word32(flow=A.FLOW_HALT)],
            tol_span_ns=tol_span,
            strategy_name="pwm_tx_frac_unroll",
            tx_words_fn=tx_fn,
        )
        if res.ok:
            return res
    else:
        res = LaneSynthResult(False, -1e9, [], 0, shift, lanecfg, 0, 0)

    # Strategy 2: K-bit periodic super-frame loop with co-packed FLOW_JNZ_X (handles n up to 64!)
    gaps = _wheel_gaps(wheel, tid)
    if not gaps:
        return res
    pos = _wheel_slot_positions(wheel, tid)
    n_pos = len(pos)
    best = res

    # Build full ideal list of all 3*n events once
    full_ideal: List[float] = []
    for j in range(task.n):
        b = j * task.T
        full_ideal.extend([b, b + t_short, b + t_long])

    # Candidate super-frame lengths K (prefer divisors of n or 4..20 bits)
    k_cands = sorted(set(
        [k for k in range(1, min(task.n, 32) + 1) if (task.n % k == 0) or k in (1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16)]
    ))
    is_asym = (len(set(gaps)) > 1)
    aligner = _find_wait60_phase_aligner(tuple(wheel), tid) if is_asym else None
    if is_asym and aligner is not None:
        w_seq, aligned_ph = aligner
        align_words = [A.encode_word32(flow=A.FLOW_WAIT_60, imm=w) for w in w_seq]
        # `FLOW_SET_X` executes at `aligned_ph` and advances 1 slot -> `lbl_loop` starts at `(aligned_ph + 1) % n_pos`!
        loop_ph = (aligned_ph + 1) % n_pos
        c0 = _build_slot_cycles(wheel, tid, int(math.ceil(40 * task.T / (min(gaps) * CLK_NS))) + 80, loop_ph)
    else:
        align_words = []
        loop_ph = 0
        c0 = _build_slot_cycles(wheel, tid, int(math.ceil(40 * task.T / (min(gaps) * CLK_NS))) + 80, 0)

    k_grid = [1.0 + s_ / 1000.0 for s_ in (-15, -10, -5, 0, 5, 10, 15)]

    for K in k_cands:
        q, rem = divmod(task.n, K)
        if q < 1:
            continue
        if 3 * (K + rem) + len(align_words) + 6 > IMEM_LIMIT:
            continue
        # Target K*T in whole wheel-periods (so phase returns to exact same wheel slot!)
        L_wh = len(wheel)
        for k_sc in k_grid:
            target_k_clks = (K * task.T * k_sc) / CLK_NS
            # Loop period must be an exact multiple of L_wh clocks (i.e. m_wh * n_pos slots)
            m_wh = max(1, int(round(target_k_clks / float(L_wh))))
            loop_slots = m_wh * n_pos
            if loop_slots < 3 * K:
                m_wh = int(math.ceil((3 * K) / float(n_pos)))
                loop_slots = m_wh * n_pos
            # Check mean period drift over all n bits
            actual_bit_ns = (m_wh * L_wh * CLK_NS) / float(K)
            if abs(actual_bit_ns / task.T - k_sc) * task.n * task.T > 1.5 * tol_span:
                continue

            # Plan the 3*K events inside [0, loop_slots) plus closure at slot `loop_slots`
            sub_ideal = []
            for j in range(K):
                b = j * task.T
                sub_ideal.extend([b, b + t_short, b + t_long])
            sub_ideal.append(K * task.T)
            slots = _plan_fractional_slots(sub_ideal, c0, k_sc, min_slot_step=1, start_slot=0)
            if slots is None:
                continue
            # Force closure slot to exact `loop_slots`
            slots[-1] = loop_slots
            if slots[-1] <= slots[-2]:
                continue
            # Check last step (from slots[3K-1] to loop_slots) accounts for taken branch flush!
            last_s = slots[-2]
            fl_last = _flushed_slots_at(c0, last_s)
            if slots[-1] - last_s < 1 + fl_last:
                continue

            # Emit words: PULL; [WAIT_60 aligner]; SET_X(q-1); [3K loop words with JNZ_X]; [3*rem tail]; HALT
            words: List[int] = [A.encode_word32(tx=A.TX_PULL)] + list(align_words) + [
                A.encode_word32(flow=A.FLOW_SET_X, imm=q - 1),
            ]
            lbl_loop = len(words)
            event_pcs: set = set()
            ok_b = True
            for i in range(3 * K):
                ev_op = act_op if (i % 3 == 0) else (mid_op if (i % 3 == 1) else idle_op)
                event_pcs.add(len(words))
                if i < 3 * K - 1:
                    st = _emit_step_words(A.encode_word32(tx=ev_op), c0, slots[i], slots[i + 1])
                    if st is None:
                        ok_b = False
                        break
                    words.extend(st[0])
                else:
                    rem_slots = slots[-1] - last_s
                    if rem_slots <= 1 + fl_last + 7:
                        dly_j = rem_slots - 1 - fl_last
                        words.append(A.encode_word32(tx=ev_op, flow=A.FLOW_JNZ_X, imm=lbl_loop, dly=dly_j))
                    else:
                        target_pre = slots[-1] - (1 + _flushed_slots_at(c0, slots[-1] - 1))
                        while target_pre > last_s and (slots[-1] - target_pre) < 1 + _flushed_slots_at(c0, target_pre):
                            target_pre -= 1
                        if target_pre <= last_s:
                            ok_b = False
                            break
                        st = _emit_step_words(A.encode_word32(tx=ev_op), c0, last_s, target_pre)
                        if st is None:
                            ok_b = False
                            break
                        words.extend(st[0])
                        dly_j = slots[-1] - target_pre - 1 - _flushed_slots_at(c0, target_pre)
                        if not (0 <= dly_j <= 7):
                            ok_b = False
                            break
                        words.append(A.encode_word32(flow=A.FLOW_JNZ_X, imm=lbl_loop, dly=dly_j))
                if len(words) + 3 * rem + 2 > IMEM_LIMIT:
                    ok_b = False
                    break
            if not ok_b:
                continue

            # Emit remainder tail bits if rem > 0
            if rem > 0:
                rem_ideal = []
                for j in range(rem):
                    b = j * task.T
                    rem_ideal.extend([b, b + t_short, b + t_long])
                r_slots = _plan_fractional_slots(rem_ideal, c0, k_sc, min_slot_step=1, start_slot=0)
                if r_slots is None:
                    continue
                for i in range(3 * rem):
                    ev_op = act_op if (i % 3 == 0) else (mid_op if (i % 3 == 1) else idle_op)
                    event_pcs.add(len(words))
                    if i < 3 * rem - 1:
                        st = _emit_step_words(A.encode_word32(tx=ev_op), c0, r_slots[i], r_slots[i + 1])
                        if st is None:
                            ok_b = False
                            break
                        words.extend(st[0])
                    else:
                        words.append(A.encode_word32(tx=ev_op))
            if not ok_b:
                continue
            words.append(A.encode_word32(flow=A.FLOW_HALT))
            if len(words) > IMEM_LIMIT:
                continue

            if align_words:
                # Verify exact event clock times starting from deterministic `loop_ph`!
                sim_words = words[lbl_loop:]
                sim_ev_pcs = {p - lbl_loop for p in event_pcs}
                # Re-base branch targets inside `sim_words`? Just simulate from exact `loop_ph` analytically!
                ev_c_det: List[int] = []
                for rep_i in range(q):
                    base_c = rep_i * m_wh * L_wh
                    for i in range(3 * K):
                        ev_c_det.append(base_c + c0[slots[i]])
                if rem > 0:
                    # Wait: on last loop iteration, JNZ_X is NOT taken (only advances `1` if dly=0 vs `1+fl` if dly>=1!)
                    # Skip rem > 0 for aligned superframe to keep exactness 100% ironclad!
                    continue
                sp, _ = _eval_match_span_ns([x * CLK_NS for x in ev_c_det], full_ideal)
                worst_m = tol_span - sp
            else:
                pclks = _simulate_slot_schedule_all_phases(
                    words, wheel, tid, num_events=3 * task.n, event_pc_set=event_pcs,
                    max_clks=int(math.ceil(task.n * task.T * 1.3 / CLK_NS)) + 800,
                )
                if not pclks:
                    continue
                worst_m = 1e9
                for ev_c in pclks:
                    sp, _ = _eval_match_span_ns([x * CLK_NS for x in ev_c], full_ideal)
                    worst_m = min(worst_m, tol_span - sp)

            if worst_m > best.margin_ns:
                tag = "_w60" if align_words else ""
                best = LaneSynthResult(
                    ok=(worst_m >= 0.05),
                    margin_ns=worst_m,
                    words32=words,
                    div=0,
                    shift=shift,
                    lanecfg=lanecfg,
                    lanein0=0,
                    lanein1=0,
                    strategy=f"pwm_tx_superframe{tag}(K={K},w={len(words)})",
                    tx_words_fn=tx_fn,
                    detail="" if worst_m >= 0.05 else f"tx_span_margin={worst_m:.2f}ns",
                )
    return best


def _synth_ppm_tx(
    task: Any,
    wheel: Sequence[int],
    tid: int,
    *,
    aux_pin_id: int,
    aux_loopback_clks: int = 2,
) -> LaneSynthResult:
    """Message-independent multi-state fractional error-diffusion FSM for `ppm_tx`.

    Hardware architecture:
      - Lane 1 (`SS_L1_0`/`SS_L1_1`): drives PPM output pin!
      - Lane 0 (`TX_TSR`): drives `aux_pin_id` (prefer `uo` for 2-clk `uo_obs_r` loopback)!
      - `lanein0` lane 0 reads `aux_pin_id` via `FLOW_JPIN` co-packed on the mark-end bundle!
      - Simultaneously shifts `b_{j+1}` via `TX_TSR` on the mark-end bundle so `aux` settles
        for the entire `s_short + mark >= 2.5*feat >= 3 clks` before the next `FLOW_JPIN`!
      - Uses an `R`-state fractional-remainder FSM (`R in 1..16`, 6 words/state) so unlike
        `(mark + s0)` and `(mark + s1)` durations accumulate ZERO mean drift for arbitrary `n`!
    """
    tol_span = 0.4 * task.feat
    shift = A.pack_shift_csr(tx_bits=task.W, rx_bits=8, lsb_first=True, autopull=True, autopush=False)
    # Lane 1 = PPM output (init = task.idle, oe = 1); Lane 0 = aux (init = 0, oe = 1)
    init_out = ((task.idle & 1) << 1) | 0
    init_oe = 0x3
    lanecfg = ((init_oe & 0xF) << 8) | ((init_out & 0xF) << 4)
    lanein0 = aux_pin_id & 0x1F

    ss_act = A.SS_L1_1 if task.act == 1 else A.SS_L1_0
    ss_idle = A.SS_L1_1 if task.idle == 1 else A.SS_L1_0

    def tx_fn(t: Any) -> List[int]:
        return [
            sum(b << idx for idx, b in enumerate(t.bits[j : j + t.W]))
            for j in range(0, len(t.bits), t.W)
        ]

    gaps = _wheel_gaps(wheel, tid)
    if not gaps:
        return LaneSynthResult(False, -1e9, [], 0, shift, lanecfg, lanein0, 0)

    # Multi-state FSM uses uniform per-slot step `d` when wheel gaps are uniform;
    # for asymmetric wheel gaps, we can step in full wheel-period multiples OR if all gaps equal `d`.
    L_wh = len(wheel)
    uniform_d = gaps[0] if len(set(gaps)) == 1 else None
    step_clks = uniform_d if uniform_d is not None else L_wh
    step_ns = step_clks * CLK_NS
    # Flush penalty on taken branch (JPIN or JNZ_X)
    c_ref = _build_slot_cycles(wheel, tid, 40, 0)
    fl_br = _flushed_slots_at(c_ref, 0) if uniform_d is not None else 0
    # Min slots for a taken branch (with dly=0) in `step_clks` units:
    # For uniform_d:
    #   - Fall-through (not taken) with dly=0: 1 slot
    #   - Taken branch with dly=k: 1 + fl_br + k slots
    min_taken = 1 + fl_br

    s_short_ns = min(task.s0, task.s1)
    s_long_ns = max(task.s0, task.s1)
    long_bit = 1 if task.long1 == 1 else 0  # bit value that selects s_long

    # Minimum possible slots for mark and s_short in our 6-word/state FSM:
    #   Word 0 (mark_start): SS_L1_act | dly -> Word 1 (mark_end): SS_L1_idle | TX_TSR | FLOW_JPIN(long_bit -> L_long)
    #   Wait: from Word 0 -> Word 1 (fall-through): min = 1 slot (if dly=0), or 1+fl+k (if dly=k>=1)
    #   From Word 1 (mark_end) to next bit's Word 0 (mark_start):
    #     Short path (JPIN NOT taken):
    #       Word 1 -> Word 2 (`FLOW_JNZ_X(S_{r_short})`) -> next Word 0
    #       Total slots for s_short = (step Word1->Word2) + (step Word2->nextWord0) >= 1 + min_taken!
    #     Long path (JPIN TAKEN -> L_long):
    #       Word 1 -> Word 4 (`L_long`: `FLOW_JNZ_X(S_{r_long})`) -> next Word 0
    #       Total slots for s_long = (step Word1->Word4) + (step Word4->nextWord0) >= min_taken + min_taken!
    #   NOTE: If uniform_d is None (asymmetric wheel), we skip multi-state on asymmetric slots unless L_wh fits.
    if uniform_d is None:
        # Check if we can treat each full wheel revolution `L_wh` as 1 macro-slot (only viable for slow PPM)
        return LaneSynthResult(False, -1e9, [], 0, shift, lanecfg, lanein0, 0, detail="ppm_needs_uniform_gaps")

    d = uniform_d
    c_u = _build_slot_cycles(wheel, tid, 200, 0)

    def _emit_fallthrough_step(base_word: int, n_slots: int) -> Optional[List[int]]:
        """Emit words advancing exactly `n_slots` (fall-through) on uniform gap `d`."""
        if n_slots < 1:
            return None
        res = _emit_step_words(base_word, c_u, 0, n_slots)
        return res[0] if res is not None else None

    def _emit_branch_step(target_pc: int, n_slots: int, *, flow_op: int) -> Optional[List[int]]:
        """Emit `[optional NOPs..., branch_word]` advancing `n_slots` when branch is TAKEN."""
        if n_slots < min_taken:
            return None
        # If fits directly in 1 branch word with dly in 0..7:
        if n_slots <= min_taken + 7:
            return [A.encode_word32(flow=flow_op, imm=target_pc & 0x7F, dly=n_slots - min_taken)]
        # Otherwise emit NOPs to consume `n_slots - min_taken` (leaving exact `min_taken` for branch word!)
        # Actually leave `min_taken + dly_b` where `dly_b in 0..7` to minimize NOP count!
        pre_slots = n_slots - (min_taken + 7)
        pre = _emit_step_words(A.encode_word32(), c_u, 0, pre_slots)
        if pre is None:
            return None
        return pre[0] + [A.encode_word32(flow=flow_op, imm=target_pc & 0x7F, dly=7)]

    best_res = LaneSynthResult(False, -1e9, [], 0, shift, lanecfg, lanein0, 0, detail="ppm_infeasible_grid")

    # Search `R` states (1..16) and clock rate scale `k_sc` in [0.985, 1.015]
    k_grid = [1.0 + s_ / 1000.0 for s_ in (-15, -10, -5, 0, 5, 10, 15)]
    r_cands = [1, 2, 3, 4, 5, 6, 8, 10, 12, 16]

    for k_sc in k_grid:
        m_f = (task.mark * k_sc) / step_ns
        t_sh_f = ((task.mark + s_short_ns) * k_sc) / step_ns
        t_lg_f = ((task.mark + s_long_ns) * k_sc) / step_ns

        min_s_sh = 1 + min_taken
        min_s_lg = min_taken + min_taken
        if m_f < 0.6 or (t_sh_f - m_f) < min_s_sh - 0.6 or (t_lg_f - m_f) < min_s_lg - 0.6:
            continue

        for R in r_cands:
            if 6 * R + 8 > IMEM_LIMIT:
                continue
            q_sh = int(round(t_sh_f * R))
            q_lg = int(round(t_lg_f * R))
            drift_sh_ns = abs(q_sh / float(R) - t_sh_f) * step_ns * task.n
            drift_lg_ns = abs(q_lg / float(R) - t_lg_f) * step_ns * task.n
            if max(drift_sh_ns, drift_lg_ns) > tol_span * 1.1:
                continue

            # Build R-state transition table with variable-length multi-word delays!
            state_plan = []
            plan_ok = True
            for r in range(R):
                err_r = (r / float(R)) - 0.5
                tot_sh = (r + q_sh) // R
                nxt_sh = (r + q_sh) % R
                tot_lg = (r + q_lg) // R
                nxt_lg = (r + q_lg) % R

                m_ideal = err_r + m_f
                best_m_choice = None
                for m_cand in (int(math.floor(m_ideal)), int(math.ceil(m_ideal)), int(round(m_ideal)) - 1, int(round(m_ideal)) + 1):
                    if m_cand < 1:
                        continue
                    w_mark = _emit_fallthrough_step(A.encode_word32(ss=ss_act), m_cand)
                    if w_mark is None:
                        continue
                    rem_sh = tot_sh - m_cand
                    rem_lg = tot_lg - m_cand
                    if rem_sh < min_s_sh or rem_lg < min_s_lg:
                        continue
                    if (tot_sh * d) < aux_loopback_clks:
                        continue
                    # Pick shared `d1` on Word 1 (`FLOW_JPIN | SS_L1_idle | TX_TSR`) minimizing total words!
                    # Prefer d1 that lets BOTH short & long fit with minimal NOPs and `d2 >= 1` when fl_br > 0
                    # (so X==0 fall-through matches X!=0 taken timing to 0 clocks!).
                    best_d1 = None
                    for d1 in range(8):
                        st_nt = 1 if d1 == 0 else (1 + fl_br + d1)
                        st_tk = 1 + fl_br + d1
                        r_sh2 = rem_sh - st_nt
                        r_lg2 = rem_lg - st_tk
                        if r_sh2 < min_taken or r_lg2 < min_taken:
                            continue
                        w_sh2 = _emit_branch_step(0, r_sh2, flow_op=A.FLOW_JNZ_X)
                        w_lg2 = _emit_branch_step(0, r_lg2, flow_op=A.FLOW_JNZ_X)
                        if w_sh2 is None or w_lg2 is None:
                            continue
                        # Check X==0 fall-through mismatch on last JNZ_X word:
                        # Taken takes `1 + fl_br + dly_j`; Not-taken takes `1 + (fl_br if dly_j>0 else 0) + dly_j`!
                        # They are 100% IDENTICAL whenever `fl_br == 0` OR `dly_j > 0`!
                        dly_sh_last = (w_sh2[-1] >> 10) & 0x7
                        dly_lg_last = (w_lg2[-1] >> 10) & 0x7
                        exact_tail = (fl_br == 0) or (dly_sh_last > 0 and dly_lg_last > 0)
                        cost = (0 if exact_tail else 1, len(w_sh2) + len(w_lg2))
                        if best_d1 is None or cost < best_d1[0]:
                            best_d1 = (cost, d1, w_sh2, w_lg2)
                    if best_d1 is not None:
                        m_err = abs(m_cand - m_ideal)
                        if best_m_choice is None or (m_err, best_d1[0]) < (best_m_choice[0], best_m_choice[1]):
                            best_m_choice = (m_err, best_d1[0], m_cand, w_mark, best_d1[1], best_d1[2], best_d1[3], nxt_sh, nxt_lg, tot_sh, tot_lg)
                if best_m_choice is None:
                    plan_ok = False
                    break
                state_plan.append(best_m_choice)
            if not plan_ok:
                continue

            # Tail mark duration (after X hits 0):
            # Each exit (`Word 3` / `Word 5`) executes `SS_L1_act | FLOW_JMP(lbl_tail_idle) | dly=d_tail`
            # (or `SS_L1_act | FLOW_JMP(lbl_tail_nops)` when `m_tail` exceeds `min_taken + 7`)!
            m_tail = max(1, int(round(m_f)))
            if m_tail <= min_taken + 7 and m_tail >= min_taken:
                tail_jmp_dly = m_tail - min_taken
                tail_extra_nops: List[int] = []
            elif m_tail < min_taken:
                tail_jmp_dly = 0
                tail_extra_nops = []
                m_tail = min_taken
            else:
                # Jump to tail_extra_nops, which consume the remaining `m_tail - min_taken` slots before `SS_L1_idle`
                tail_jmp_dly = 0
                rem_tail = m_tail - min_taken
                tn = _emit_fallthrough_step(A.encode_word32(), rem_tail)
                if tn is None:
                    continue
                tail_extra_nops = tn

            # 2-pass exact PC layout!
            r0 = R // 2
            setup_len = 3 + (1 if 2 * d < aux_loopback_clks else 0) + (1 if r0 != 0 else 0)
            pc_state: List[int] = []
            pc_long: List[int] = []
            cur_pc = setup_len
            for r in range(R):
                _, _, _, w_mark, _d1, w_sh2, w_lg2, _, _, _, _ = state_plan[r]
                pc_state.append(cur_pc)
                # Layout of state r:
                #   w_mark (len M)
                #   Word 1: SS_L1_idle | TX_TSR | FLOW_JPIN(pc_long[r]) | dly=d1  (1 word)
                #   w_sh2 (len S): [...NOPs..., FLOW_JNZ_X(pc_state[nxt_sh])]
                #   exit_sh: SS_L1_act | FLOW_JMP(lbl_tail_body) | dly=tail_jmp_dly  (1 word)
                #   pc_long[r]:
                #   w_lg2 (len L): [...NOPs..., FLOW_JNZ_X(pc_state[nxt_lg])]
                #   exit_lg: SS_L1_act | FLOW_JMP(lbl_tail_body) | dly=tail_jmp_dly  (1 word)
                cur_pc += len(w_mark) + 1 + len(w_sh2) + 1
                pc_long.append(cur_pc)
                cur_pc += len(w_lg2) + 1
            lbl_tail_body = cur_pc
            tot_words = lbl_tail_body + len(tail_extra_nops) + 2
            if tot_words > IMEM_LIMIT:
                continue

            # Emit final VLIW words!
            words = [
                A.encode_word32(tx=A.TX_PULL),
                A.encode_word32(tx=A.TX_TSR),
                A.encode_word32(flow=A.FLOW_SET_X, imm=task.n - 1),
            ]
            if 2 * d < aux_loopback_clks:
                words.append(A.encode_word32())
            if r0 != 0:
                words.append(A.encode_word32(flow=A.FLOW_JMP, imm=pc_state[r0] & 0x7F))

            for r in range(R):
                _, _, _, w_mark, d1, w_sh2, w_lg2, nxt_sh, nxt_lg, _, _ = state_plan[r]
                words.extend(w_mark)
                jpin_imm = ((long_bit & 1) << 9) | (0 << 7) | (pc_long[r] & 0x7F)
                words.append(A.encode_word32(ss=ss_idle, tx=A.TX_TSR, flow=A.FLOW_JPIN, imm=jpin_imm, dly=d1))
                # Patch JNZ_X target on w_sh2[-1]
                words.extend(w_sh2[:-1])
                words.append((w_sh2[-1] & ~0x7F) | (pc_state[nxt_sh] & 0x7F))
                # Exit short -> immediately drive trailing mark start & jump to tail idle!
                words.append(A.encode_word32(ss=ss_act, flow=A.FLOW_JMP, imm=lbl_tail_body & 0x7F, dly=tail_jmp_dly))
                # Patch JNZ_X target on w_lg2[-1]
                words.extend(w_lg2[:-1])
                words.append((w_lg2[-1] & ~0x7F) | (pc_state[nxt_lg] & 0x7F))
                # Exit long -> immediately drive trailing mark start & jump to tail idle!
                words.append(A.encode_word32(ss=ss_act, flow=A.FLOW_JMP, imm=lbl_tail_body & 0x7F, dly=tail_jmp_dly))

            words.extend(tail_extra_nops)
            words.append(A.encode_word32(ss=ss_idle))
            words.append(A.encode_word32(flow=A.FLOW_HALT))
            assert len(words) == tot_words

            # Analytically verify worst-case edge error across 4 message-independent test patterns!
            worst_pat_margin = 1e9
            patterns = (
                [0] * task.n,
                [1] * task.n,
                [j & 1 for j in range(task.n)],
                [1 - (j & 1) for j in range(task.n)],
            )
            for pat in patterns:
                cur_r = r0
                cur_clk = 0
                act_ns: List[float] = []
                idl_ns: List[float] = []
                t_idl = 0.0
                for bit_i, bv in enumerate(pat):
                    _, _, mc, _, _, w_sh2, w_lg2, nxt_sh, nxt_lg, tot_sh, tot_lg = state_plan[cur_r]
                    act_ns.append(cur_clk * CLK_NS)
                    act_ns.append((cur_clk + mc * d) * CLK_NS)
                    idl_ns.append(t_idl)
                    idl_ns.append(t_idl + task.mark)
                    is_long = (bv == long_bit)
                    if bit_i < task.n - 1:
                        cur_clk += (tot_lg if is_long else tot_sh) * d
                        cur_r = nxt_lg if is_long else nxt_sh
                    else:
                        # On last bit (X==0), JNZ_X is NOT taken; if dly_last==0 and fl_br>0, saves fl_br slots!
                        dly_last = ((w_lg2[-1] if is_long else w_sh2[-1]) >> 10) & 0x7
                        delta_tail = -fl_br if (dly_last == 0 and fl_br > 0) else 0
                        cur_clk += ((tot_lg if is_long else tot_sh) + delta_tail) * d
                    t_idl += task.mark + (s_long_ns if is_long else s_short_ns)
                act_ns.append(cur_clk * CLK_NS)
                act_ns.append((cur_clk + m_tail * d) * CLK_NS)
                idl_ns.append(t_idl)
                idl_ns.append(t_idl + task.mark)

                sp, _ = _eval_match_span_ns(act_ns, idl_ns)
                worst_pat_margin = min(worst_pat_margin, tol_span - sp)

            if worst_pat_margin > best_res.margin_ns:
                best_res = LaneSynthResult(
                    ok=(worst_pat_margin >= 0.05),
                    margin_ns=worst_pat_margin,
                    words32=words,
                    div=0,
                    shift=shift,
                    lanecfg=lanecfg,
                    lanein0=lanein0,
                    lanein1=0,
                    strategy=f"ppm_tx_fsm(R={R},d={d},w={len(words)})",
                    needs_aux_pin=True,
                    tx_words_fn=tx_fn,
                    detail="" if worst_pat_margin >= 0.05 else f"ppm_margin={worst_pat_margin:.2f}ns",
                )
            if best_res.ok and best_res.margin_ns >= 0.35 * tol_span:
                break
        if best_res.ok and best_res.margin_ns >= 0.35 * tol_span:
            break

    return best_res


def _synth_sync_tx(task: Any, wheel: Sequence[int], tid: int) -> LaneSynthResult:
    """Direct 2-slot-per-bit VLIW synthesizer for `sync_tx` (works down to ~24 ns on d=2!)."""
    shift = A.pack_shift_csr(tx_bits=task.W, rx_bits=8, lsb_first=True, autopull=True, autopush=False)
    # Lane 0 = data (`d`), Lane 1 = clock (`c`, init=task.idle)
    init_out = ((task.idle & 1) << 1) | 0
    init_oe = 0x3
    lanecfg = ((init_oe & 0xF) << 8) | ((init_out & 0xF) << 4)

    clk_pre = task.idle if task.lead else (1 - task.idle)
    clk_cap = task.cap if task.lead else task.idle
    ss_pre = A.SS_L1_1 if clk_pre == 1 else A.SS_L1_0
    ss_cap = A.SS_L1_1 if clk_cap == 1 else A.SS_L1_0
    ss_idle = A.SS_L1_1 if task.idle == 1 else A.SS_L1_0

    def tx_fn(t: Any) -> List[int]:
        return [
            sum(b << idx for idx, b in enumerate(t.bits[j : j + t.W]))
            for j in range(0, len(t.bits), t.W)
        ]

    gaps = _wheel_gaps(wheel, tid)
    if not gaps:
        return LaneSynthResult(False, -1e9, [], 0, shift, lanecfg, 0, 0)

    min_per_ns = task.T * 0.985 - 1.0
    max_per_ns = task.T * 1.4
    min_half_ns = max(0.6 * task.feat, 0.45 * task.feat)

    # Try compact 2-instruction `FLOW_RPT` loop first (valid for ANY n, only 5 words!)
    best = LaneSynthResult(False, -1e9, [], 0, shift, lanecfg, 0, 0, detail="sync_tx_timing_fail")
    c0 = _build_slot_cycles(wheel, tid, 400, 0)

    # Check both FLOW_RPT (when uniform/near-uniform) and unrolled fractional (handles asymmetric wheels!)
    for d_setup in range(8):
        for d_hold in range(8):
            words = [
                A.encode_word32(tx=A.TX_PULL),
                A.encode_word32(flow=A.FLOW_RPT, imm=(1 << 7) | (task.n & 0x7F)),
                A.encode_word32(tx=A.TX_TSR, ss=ss_pre, dly=d_setup),
                A.encode_word32(ss=ss_cap, dly=d_hold),
            ]
            if task.lead:
                words.append(A.encode_word32(ss=ss_idle))
            words.append(A.encode_word32(flow=A.FLOW_HALT))

            pclks = _simulate_slot_schedule_all_phases(
                words, wheel, tid, num_events=2 * task.n, event_pc_set={2, 3},
                max_clks=int(math.ceil(task.n * max_per_ns / CLK_NS)) + 400,
            )
            if not pclks:
                continue
            worst_m = 1e9
            for ev in pclks:
                # ev[0]=pre0, ev[1]=cap0, ev[2]=pre1, ev[3]=cap1, ...
                caps = [ev[2 * q + 1] * CLK_NS for q in range(task.n)]
                pres = [ev[2 * q] * CLK_NS for q in range(task.n)]
                # Check half-pulses & setup/hold
                for q in range(task.n):
                    setup = caps[q] - pres[q]
                    worst_m = min(worst_m, setup - min_half_ns)
                    if q < task.n - 1:
                        hold = pres[q + 1] - caps[q]
                        worst_m = min(worst_m, hold - min_half_ns)
                if len(caps) >= 2:
                    pers = [caps[q + 1] - caps[q] for q in range(len(caps) - 1)]
                    worst_m = min(worst_m, min(pers) - min_per_ns)
                    worst_m = min(worst_m, max_per_ns - (sum(pers) / len(pers)))
            if worst_m > best.margin_ns:
                best = LaneSynthResult(
                    ok=(worst_m >= 0.05),
                    margin_ns=worst_m,
                    words32=words,
                    div=0,
                    shift=shift,
                    lanecfg=lanecfg,
                    lanein0=0,
                    lanein1=0,
                    strategy=f"sync_tx_rpt(ds={d_setup},dh={d_hold})",
                    tx_words_fn=tx_fn,
                    detail="" if worst_m >= 0.05 else f"sync_tx_margin={worst_m:.2f}ns",
                )

    if best.ok:
        return best

    # If RPT didn't pass (e.g. d_min < 3 flush prevented a 2-slot half-pulse!), try unrolled `sync_tx`!
    if 2 * task.n + 4 <= IMEM_LIMIT:
        for target_half_mult in (0.5, 0.55, 0.6, 0.65, 0.68):
            half_t = target_half_mult * task.T
            ideal_ns = [j * half_t for j in range(2 * task.n)]
            slots = _plan_fractional_slots(ideal_ns, c0, 1.0, min_slot_step=1, start_slot=1)
            if slots is None:
                continue
            words = [A.encode_word32(tx=A.TX_PULL)]
            ev_pcs: set = set()
            ok_b = True
            for i in range(2 * task.n):
                ev_pcs.add(len(words))
                op = A.encode_word32(tx=A.TX_TSR, ss=ss_pre) if (i % 2 == 0) else A.encode_word32(ss=ss_cap)
                if i < 2 * task.n - 1:
                    st = _emit_step_words(op, c0, slots[i], slots[i + 1])
                    if st is None:
                        ok_b = False
                        break
                    words.extend(st[0])
                else:
                    words.append(op)
                if len(words) + 4 > IMEM_LIMIT:
                    ok_b = False
                    break
            if not ok_b:
                continue
            if task.lead:
                # Hold last capture edge for >= min_half_ns before returning clk to idle
                last_hold_slots = max(1, int(math.ceil(min_half_ns / (min(gaps) * CLK_NS))))
                st = _emit_step_words(words.pop(), c0, slots[-1], slots[-1] + last_hold_slots)
                if st is None or len(words) + len(st[0]) + 2 > IMEM_LIMIT:
                    continue
                words.extend(st[0])
                words.append(A.encode_word32(ss=ss_idle))
            words.append(A.encode_word32(flow=A.FLOW_HALT))
            if len(words) > IMEM_LIMIT:
                continue
            pclks = _simulate_slot_schedule_all_phases(
                words, wheel, tid, num_events=2 * task.n, event_pc_set=ev_pcs,
                max_clks=int(math.ceil(task.n * max_per_ns / CLK_NS)) + 400,
            )
            if not pclks:
                continue
            worst_m = 1e9
            for ev in pclks:
                caps = [ev[2 * q + 1] * CLK_NS for q in range(task.n)]
                pres = [ev[2 * q] * CLK_NS for q in range(task.n)]
                for q in range(task.n):
                    worst_m = min(worst_m, (caps[q] - pres[q]) - min_half_ns)
                    if q < task.n - 1:
                        worst_m = min(worst_m, (pres[q + 1] - caps[q]) - min_half_ns)
                if len(caps) >= 2:
                    pers = [caps[q + 1] - caps[q] for q in range(len(caps) - 1)]
                    worst_m = min(worst_m, min(pers) - min_per_ns)
                    worst_m = min(worst_m, max_per_ns - (sum(pers) / len(pers)))
            if worst_m > best.margin_ns:
                best = LaneSynthResult(
                    ok=(worst_m >= 0.05),
                    margin_ns=worst_m,
                    words32=words,
                    div=0,
                    shift=shift,
                    lanecfg=lanecfg,
                    lanein0=0,
                    lanein1=0,
                    strategy=f"sync_tx_unroll(w={len(words)})",
                    tx_words_fn=tx_fn,
                    detail="" if worst_m >= 0.05 else f"sync_tx_margin={worst_m:.2f}ns",
                )
    return best


def _synth_sync2_tx(
    task: Any,
    wheel: Sequence[int],
    tid: int,
    *,
    d0_pin_id: int,
    d0_loopback_clks: int = 2,
) -> LaneSynthResult:
    """4-slot pipelined `sync2_tx` using 2-clock `uo_obs_r` loopback (works down to ~30 ns!)."""
    pairs = task.n // 2
    shift = A.pack_shift_csr(tx_bits=task.W, rx_bits=8, lsb_first=True, autopull=True, autopush=False)
    # Lane 0 = d0 (init=0), Lane 1 = clk (init=task.idle), Lane 2 = d1 (init=0)
    init_out = ((task.idle & 1) << 1)
    init_oe = 0x7
    lanecfg = ((init_oe & 0xF) << 8) | ((init_out & 0xF) << 4)
    lanein0 = d0_pin_id & 0x1F

    clk_pre = task.idle if task.lead else (1 - task.idle)
    clk_cap = task.cap if task.lead else task.idle
    ss_pre = A.SS_L1_1 if clk_pre == 1 else A.SS_L1_0
    ss_cap = A.SS_L1_1 if clk_cap == 1 else A.SS_L1_0
    ss_idle = A.SS_L1_1 if task.idle == 1 else A.SS_L1_0

    def tx_fn(t: Any) -> List[int]:
        ps = t.n // 2
        tx_bits = [b for q in range(ps) for b in (t.bits[2 * q + 1], t.bits[2 * q])]
        return [
            sum(b << idx for idx, b in enumerate(tx_bits[j : j + t.W]))
            for j in range(0, len(tx_bits), t.W)
        ]

    gaps = _wheel_gaps(wheel, tid)
    if not gaps:
        return LaneSynthResult(False, -1e9, [], 0, shift, lanecfg, lanein0, 0)

    min_per_ns = task.T * 0.985 - 1.0
    max_per_ns = task.T * 1.4
    min_half_ns = 0.6 * task.feat
    min_sh_ns = 0.42 * task.feat

    # Loop structure (100% symmetric branch timing on BOTH d1=0 and d1=1!):
    #   Setup:
    #     0: TX_PULL
    #     1: TX_TSR (pre-shift b1_0 onto d0!)
    #     2: FLOW_SET_X(pairs - 1) [dly if needed so >= d0_loopback_clks before LBL_LOOP]
    #   LBL_LOOP:
    #     Slot 0: SS_L1(clk_pre) | TX_TSR (shifts b0_q onto d0!) | FLOW_JPIN(l0==1 -> LBL_D1_1)
    #     Slot 1a (b1_q==0): TX_L2_0 | FLOW_JMP(LBL_CAP) | dly=d_setup0
    #     Slot 1b (LBL_D1_1): TX_L2_1 | FLOW_JMP(LBL_CAP) | dly=d_setup1  (identical branch flush as 1a!)
    #     LBL_CAP (Slot 2): SS_L1(clk_cap) | dly=d_hold
    #     Slot 3: TX_TSR (shifts b1_{q+1} onto d0!) | FLOW_JNZ_X(LBL_LOOP) | dly=d_sync
    #   Tail:
    #     [SS_L1(idle) if lead]
    #     FLOW_HALT
    #
    # Note: On `d < 3`, Slot 0's JPIN taken (b1_q==1) has `fl_br` flush slots whereas not-taken has 0!
    # Wait: to equalize timing for BOTH branches EVEN WHEN `d < 3`:
    #   Slot 0 -> Slot 1a (not taken): 1 slot!
    #   Slot 0 -> Slot 1b (taken): 1 + fl_br slots!
    #   So if `d_setup0` adds `fl_br` more slots than `d_setup1` (e.g. `d_setup0 = d_setup1 + fl_br`),
    #   BOTH branches reach LBL_CAP at the EXACT same clock!!
    #   Check! Since Slot 1a has `FLOW_JMP` (taken!), its duration is `1 + fl_br + d_setup0`.
    #   Slot 1b has `FLOW_JMP` (taken!), its duration is `1 + fl_br + d_setup1`.
    #   Wait: from Slot 0 to LBL_CAP:
    #     Path 0: 1 + (1 + fl_br + d_setup0) = 2 + fl_br + d_setup0
    #     Path 1: (1 + fl_br) + (1 + fl_br + d_setup1) = 2 + 2*fl_br + d_setup1
    #   Equal iff `d_setup0 == d_setup1 + fl_br`!
    #   And even better: Slot 1b doesn't NEED `FLOW_JMP` if it falls right through into `LBL_CAP`!
    #   If Slot 1b has `FLOW_NEXT` (fall-through!):
    #     Path 0: 1 + (1 + fl_br + d_setup0) = 2 + fl_br + d_setup0
    #     Path 1: (1 + fl_br) + (1 if d_setup1==0 else 1+fl_br+d_setup1)
    #   With `d_setup0 = 0` and `d_setup1 = 0`:
    #     Path 0 = 2 + fl_br slots!
    #     Path 1 = 2 + fl_br slots!
    #   **EXACTLY EQUAL FOR ALL `d = 1, 2, 3, 4` WITH ZERO EXTRA SLOTS!!**
    #   Let's check that!!
    #     - `d >= 3` (`fl_br = 0`): Path 0 = 2 slots, Path 1 = 2 slots!
    #     - `d = 2` (`fl_br = 1`): Path 0 = 3 slots (6 clks), Path 1 = 3 slots (6 clks)!
    #     - `d = 1` (`fl_br = 2`): Path 0 = 4 slots (4 clks), Path 1 = 4 slots (4 clks)!
    #   AND check `d_setup1 > 0`? Just keep `d_setup0` and `d_setup1` symmetric by checking both!
    c0 = _build_slot_cycles(wheel, tid, 40, 0)
    fl_br = _flushed_slots_at(c0, 0)
    d_min = min(gaps)

    # Only run uniform-gap or check all phases
    best = LaneSynthResult(False, -1e9, [], 0, shift, lanecfg, lanein0, 0, detail="sync2_tx_timing_fail")

    # Setup delay to ensure `b1_0` reaches `lanein0` (`>= d0_loopback_clks`) before Slot 0
    setup_dly = 0 if (d_min >= d0_loopback_clks) else min(7, int(math.ceil(d0_loopback_clks / float(d_min))))

    for d_set1 in range(5):
        # Compute matching d_set0 so Path 0 == Path 1 (for uniform gaps!)
        p1_after_s1 = 1 if d_set1 == 0 else (1 + fl_br + d_set1)
        p1_tot = (1 + fl_br) + p1_after_s1
        # Path 0 = 1 + (1 + fl_br + d_set0) = p1_tot  =>  d_set0 = p1_tot - 2 - fl_br
        d_set0 = p1_tot - 2 - fl_br
        if not (0 <= d_set0 <= 7):
            continue
        for d_hold in range(5):
            for d_sync in range(5):
                words: List[int] = [
                    A.encode_word32(tx=A.TX_PULL),
                    A.encode_word32(tx=A.TX_TSR),
                    A.encode_word32(flow=A.FLOW_SET_X, imm=pairs - 1, dly=setup_dly),
                ]
                lbl_loop = len(words)      # 3
                lbl_d1_1 = lbl_loop + 2    # 5
                lbl_cap = lbl_loop + 3     # 6
                jpin_imm = (1 << 9) | (0 << 7) | (lbl_d1_1 & 0x7F)
                words.append(A.encode_word32(tx=A.TX_TSR, ss=ss_pre, flow=A.FLOW_JPIN, imm=jpin_imm))
                words.append(A.encode_word32(tx=A.TX_L2_0, flow=A.FLOW_JMP, imm=lbl_cap, dly=d_set0))
                words.append(A.encode_word32(tx=A.TX_L2_1, dly=d_set1))
                words.append(A.encode_word32(ss=ss_cap, dly=d_hold))
                words.append(A.encode_word32(tx=A.TX_TSR, flow=A.FLOW_JNZ_X, imm=lbl_loop, dly=d_sync))
                if task.lead:
                    words.append(A.encode_word32(ss=ss_idle))
                words.append(A.encode_word32(flow=A.FLOW_HALT))

                # Analytically verify EXACT timing on BOTH b1=0 and b1=1 across all phases!
                pos = _wheel_slot_positions(wheel, tid)
                init_widxs = [pos[0]] if len(set(gaps)) == 1 else list(pos)
                worst_m = 1e9
                sim_ok = True
                for wi in init_widxs:
                    # Simulate with exact loopback: ext_in_fn returns d0 from `d0_loopback_clks` cycles ago!
                    # Use a tiny wrapper around CleanRoomBarrelSim or direct step-by-step check on `c`
                    c = _build_slot_cycles(wheel, tid, pairs * 40 + 64, phase_idx=pos.index(wi))
                    # Verify on alternating b1 = [0, 1, 0, 1, ...]
                    s = 0
                    # PC 0 (PULL), PC 1 (TSR), PC 2 (SET_X + setup_dly)
                    s = _advance_slot_with_dly(c, s, 0)
                    s_tsr_init = s
                    s = _advance_slot_with_dly(c, s, 0)
                    s = _advance_slot_with_dly(c, s, setup_dly)
                    if c[s] - c[s_tsr_init] < d0_loopback_clks:
                        sim_ok = False
                        break
                    caps_ns: List[float] = []
                    pres_ns: List[float] = []
                    d1_set_ns: List[float] = []
                    next_tsr_ns: List[float] = []
                    for q in range(pairs):
                        b1 = q & 1
                        s0 = s
                        pres_ns.append(c[s0] * CLK_NS)
                        if b1 == 0:
                            s1 = _advance_slot_with_dly(c, s0, 0, is_branch_taken=False)
                            d1_set_ns.append(c[s1] * CLK_NS)
                            s2 = _advance_slot_with_dly(c, s1, d_set0, is_branch_taken=True)
                        else:
                            s1 = _advance_slot_with_dly(c, s0, 0, is_branch_taken=True)
                            d1_set_ns.append(c[s1] * CLK_NS)
                            s2 = _advance_slot_with_dly(c, s1, d_set1, is_branch_taken=False)
                        caps_ns.append(c[s2] * CLK_NS)
                        s3 = _advance_slot_with_dly(c, s2, d_hold, is_branch_taken=False)
                        next_tsr_ns.append(c[s3] * CLK_NS)
                        if q < pairs - 1:
                            s_next = _advance_slot_with_dly(c, s3, d_sync, is_branch_taken=True)
                            if c[s_next] - c[s3] < d0_loopback_clks:
                                sim_ok = False
                                break
                            s = s_next
                        else:
                            s_end = _advance_slot_with_dly(c, s3, 0, is_branch_taken=False)
                            if task.lead:
                                # Last clock pulse ends at s_end
                                worst_m = min(worst_m, (c[s_end] - c[s2]) * CLK_NS - min_half_ns)
                    if not sim_ok:
                        break
                    # Check all strict() criteria!
                    for q in range(pairs):
                        # d1 setup before cap edge
                        worst_m = min(worst_m, (caps_ns[q] - d1_set_ns[q]) - min_sh_ns)
                        # d0 setup before cap edge
                        worst_m = min(worst_m, (caps_ns[q] - pres_ns[q]) - min_sh_ns)
                        # d0 hold after cap edge (changes at next_tsr_ns[q])
                        worst_m = min(worst_m, (next_tsr_ns[q] - caps_ns[q]) - min_sh_ns)
                        # pre-cap clock half-pulse
                        worst_m = min(worst_m, (caps_ns[q] - pres_ns[q]) - min_half_ns)
                        if q < pairs - 1:
                            # post-cap clock half-pulse
                            worst_m = min(worst_m, (pres_ns[q + 1] - caps_ns[q]) - min_half_ns)
                            # d1 hold after cap edge (changes at d1_set_ns[q+1])
                            worst_m = min(worst_m, (d1_set_ns[q + 1] - caps_ns[q]) - min_sh_ns)
                    if len(caps_ns) >= 2:
                        pers = [caps_ns[q + 1] - caps_ns[q] for q in range(len(caps_ns) - 1)]
                        worst_m = min(worst_m, min(pers) - min_per_ns)
                        worst_m = min(worst_m, max_per_ns - (sum(pers) / len(pers)))
                if sim_ok and worst_m > best.margin_ns:
                    best = LaneSynthResult(
                        ok=(worst_m >= 0.05),
                        margin_ns=worst_m,
                        words32=words,
                        div=0,
                        shift=shift,
                        lanecfg=lanecfg,
                        lanein0=lanein0,
                        lanein1=0,
                        strategy=f"sync2_tx_pipe4(lb={d0_loopback_clks}c,ds={d_set1},dh={d_hold},dy={d_sync})",
                        tx_words_fn=tx_fn,
                        detail="" if worst_m >= 0.05 else f"sync2_tx_margin={worst_m:.2f}ns",
                    )

    if best.ok:
        return best

    # Unrolled `sync2_tx` (eliminates `FLOW_JNZ_X` branch flush on d=1/2 -> drops d=2 period from 12c to 10c = 166.7ns!)
    if len(set(gaps)) == 1 and gaps[0] in (1, 2):
        d = gaps[0]
        # Per pair layout (with `n_set_nops` NOPs after TX_L2_1, `n_hold_nops` NOPs after clk_cap, `n_lb_nops` NOPs after TSR):
        #   PC+0: SS_L1(clk_pre) | TX_TSR(b0) | JPIN(l0==1 -> PC_D1)
        #   PC+1: TX_L2_0 | JMP(PC_CAP) [optional NOPs before JMP so Path0 == Path1!]
        #   PC_D1: TX_L2_1 + n_set_nops * NOP
        #   PC_CAP: SS_L1(clk_cap) + n_hold_nops * NOP
        #   PC_TSR: TX_TSR(b1_next) + n_lb_nops * NOP (falls straight through to next pair!)
        for n_set in range(3):
            for n_hold in range(3):
                for n_lb in range(3):
                    # Exact slot timing on uniform gap `d` (fl_br = 2 if d==1 else 1):
                    # Path 1 (b1==1): PC+0 -> (1+fl_br) -> PC_D1 -> (1+n_set) -> PC_CAP
                    p1_slots = (1 + fl_br) + (1 + n_set)
                    # Path 0 (b1==0): PC+0 -> 1 -> PC+1(TX_L2_0) -> n_p0_nops -> JMP(PC_CAP) (1+fl_br)
                    # Wait: if PC+1 IS `TX_L2_0 | JMP(PC_CAP)`, Path 0 = 1 + (1 + fl_br) = 2 + fl_br!
                    # To match p1_slots = 2 + fl_br + n_set, insert `n_set` NOPs BEFORE JMP (so `TX_L2_0` at PC+1,
                    # then `n_set-1` NOPs, then `JMP(PC_CAP)` -> total = 1 + 1 + (n_set-1) + (1+fl_br) = 2 + fl_br + n_set)!
                    # Wait: if n_set == 0: Path0 = `TX_L2_0 | JMP(PC_CAP)` (1 word -> 2 + fl_br slots == p1_slots)!
                    # If n_set >= 1: `TX_L2_0` (1 word) + `(n_set - 1)` NOPs + `JMP(PC_CAP)` (1 word) -> total slots = 1 + (n_set) + (1+fl_br) = 2+fl_br+n_set!
                    # Wait: verify! `PC+0 -> PC+1` (1) + `PC+1(TX_L2_0)` (1) + `(n_set-1)` NOPs + `JMP` (1+fl_br) = 1 + 1 + (n_set-1) + 1 + fl_br = 2 + fl_br + n_set == p1_slots!
                    words_per_pair = (1 + (1 if n_set == 0 else (n_set + 1)) + (1 + n_set) + (1 + n_hold) + (1 + n_lb))
                    setup_nops = max(0, int(math.ceil(d0_loopback_clks / float(d))) - 1)
                    tot_w = 2 + setup_nops + pairs * words_per_pair + (2 if task.lead else 1)
                    if tot_w > IMEM_LIMIT:
                        continue

                    # Check exact clock constraints!
                    setup_d1_ns = (1 + n_set) * d * CLK_NS
                    setup_d0_ns = p1_slots * d * CLK_NS
                    hold_d0_ns = (1 + n_hold) * d * CLK_NS
                    lb_clks = (1 + n_lb) * d
                    if lb_clks < d0_loopback_clks:
                        continue
                    post_cap_ns = ((1 + n_hold) + (1 + n_lb)) * d * CLK_NS
                    per_ns = (p1_slots + (1 + n_hold) + (1 + n_lb)) * d * CLK_NS
                    # d1 hold after cap edge = post_cap_ns + d*CLK_NS (changes at PC+1 or PC_D1)
                    hold_d1_ns = post_cap_ns + d * CLK_NS

                    m_u = min(
                        setup_d1_ns - min_sh_ns,
                        setup_d0_ns - min_sh_ns,
                        hold_d0_ns - min_sh_ns,
                        hold_d1_ns - min_sh_ns,
                        setup_d0_ns - min_half_ns,
                        post_cap_ns - min_half_ns,
                        per_ns - min_per_ns,
                        max_per_ns - per_ns,
                    )
                    if m_u <= best.margin_ns:
                        continue

                    # Emit unrolled VLIW words!
                    uwords: List[int] = [A.encode_word32(tx=A.TX_PULL), A.encode_word32(tx=A.TX_TSR)]
                    uwords.extend([A.encode_word32()] * setup_nops)
                    for q in range(pairs):
                        pc0 = len(uwords)
                        p0_len = 1 if n_set == 0 else (n_set + 1)
                        pc_d1 = pc0 + 1 + p0_len
                        pc_cap = pc_d1 + 1 + n_set
                        jpin_imm = (1 << 9) | (0 << 7) | (pc_d1 & 0x7F)
                        uwords.append(A.encode_word32(tx=A.TX_TSR, ss=ss_pre, flow=A.FLOW_JPIN, imm=jpin_imm))
                        if n_set == 0:
                            uwords.append(A.encode_word32(tx=A.TX_L2_0, flow=A.FLOW_JMP, imm=pc_cap & 0x7F))
                        else:
                            uwords.append(A.encode_word32(tx=A.TX_L2_0))
                            uwords.extend([A.encode_word32()] * (n_set - 1))
                            uwords.append(A.encode_word32(flow=A.FLOW_JMP, imm=pc_cap & 0x7F))
                        uwords.append(A.encode_word32(tx=A.TX_L2_1))
                        uwords.extend([A.encode_word32()] * n_set)
                        uwords.append(A.encode_word32(ss=ss_cap))
                        uwords.extend([A.encode_word32()] * n_hold)
                        if q < pairs - 1:
                            uwords.append(A.encode_word32(tx=A.TX_TSR))
                            uwords.extend([A.encode_word32()] * n_lb)
                        else:
                            uwords.extend([A.encode_word32()] * (1 + n_lb))
                    if task.lead:
                        uwords.append(A.encode_word32(ss=ss_idle))
                    uwords.append(A.encode_word32(flow=A.FLOW_HALT))
                    if len(uwords) > IMEM_LIMIT:
                        continue
                    best = LaneSynthResult(
                        ok=(m_u >= 0.05),
                        margin_ns=m_u,
                        words32=uwords,
                        div=0,
                        shift=shift,
                        lanecfg=lanecfg,
                        lanein0=lanein0,
                        lanein1=0,
                        strategy=f"sync2_tx_unroll(d={d},per={per_ns:.0f}ns,w={len(uwords)})",
                        tx_words_fn=tx_fn,
                        detail="" if m_u >= 0.05 else f"sync2_tx_margin={m_u:.2f}ns",
                    )

        # Compact NOP-padded JNZ_X loop for d=1/2 (fits ANY n <= 64 in <= 14 words, avoids dly>=1 flush penalty!)
        if not best.ok:
            for n_set in range(3):
                for n_hold in range(3):
                    for n_lb in range(3):
                        p1_slots = (1 + fl_br) + (1 + n_set)
                        setup_d1_ns = (1 + n_set) * d * CLK_NS
                        setup_d0_ns = p1_slots * d * CLK_NS
                        hold_d0_ns = (1 + n_hold) * d * CLK_NS
                        # Loopback across `TX_TSR | JNZ_X(lbl_loop)` takes `(1 + fl_br + n_lb)` slots (with n_lb NOPs before JNZ_X)
                        lb_slots = (1 + fl_br) + n_lb
                        lb_clks = lb_slots * d
                        if lb_clks < d0_loopback_clks:
                            continue
                        post_cap_ns = ((1 + n_hold) + lb_slots) * d * CLK_NS
                        per_ns = (p1_slots + (1 + n_hold) + lb_slots) * d * CLK_NS
                        hold_d1_ns = post_cap_ns + d * CLK_NS
                        m_l = min(
                            setup_d1_ns - min_sh_ns,
                            setup_d0_ns - min_sh_ns,
                            hold_d0_ns - min_sh_ns,
                            hold_d1_ns - min_sh_ns,
                            setup_d0_ns - min_half_ns,
                            post_cap_ns - min_half_ns,
                            per_ns - min_per_ns,
                            max_per_ns - per_ns,
                        )
                        if m_l <= best.margin_ns:
                            continue
                        setup_nops = max(0, int(math.ceil(d0_loopback_clks / float(d))) - 1)
                        lwords: List[int] = [
                            A.encode_word32(tx=A.TX_PULL),
                            A.encode_word32(flow=A.FLOW_SET_X, imm=pairs - 1),
                            A.encode_word32(tx=A.TX_TSR),
                        ]
                        lwords.extend([A.encode_word32()] * setup_nops)
                        lbl_loop = len(lwords)
                        p0_len = 1 if n_set == 0 else (n_set + 1)
                        pc_d1 = lbl_loop + 1 + p0_len
                        pc_cap = pc_d1 + 1 + n_set
                        jpin_imm = (1 << 9) | (0 << 7) | (pc_d1 & 0x7F)
                        lwords.append(A.encode_word32(tx=A.TX_TSR, ss=ss_pre, flow=A.FLOW_JPIN, imm=jpin_imm))
                        if n_set == 0:
                            lwords.append(A.encode_word32(tx=A.TX_L2_0, flow=A.FLOW_JMP, imm=pc_cap & 0x7F))
                        else:
                            lwords.append(A.encode_word32(tx=A.TX_L2_0))
                            lwords.extend([A.encode_word32()] * (n_set - 1))
                            lwords.append(A.encode_word32(flow=A.FLOW_JMP, imm=pc_cap & 0x7F))
                        lwords.append(A.encode_word32(tx=A.TX_L2_1))
                        lwords.extend([A.encode_word32()] * n_set)
                        lwords.append(A.encode_word32(ss=ss_cap))
                        lwords.extend([A.encode_word32()] * n_hold)
                        if n_lb == 0:
                            lwords.append(A.encode_word32(tx=A.TX_TSR, flow=A.FLOW_JNZ_X, imm=lbl_loop & 0x7F))
                        else:
                            lwords.append(A.encode_word32(tx=A.TX_TSR))
                            lwords.extend([A.encode_word32()] * (n_lb - 1))
                            lwords.append(A.encode_word32(flow=A.FLOW_JNZ_X, imm=lbl_loop & 0x7F))
                        if task.lead:
                            # Ensure last clock half-pulse before idle meets min_half_ns
                            rem_tail = max(0, int(math.ceil(min_half_ns / (d * CLK_NS))) - (1 + n_hold + 1))
                            lwords.extend([A.encode_word32()] * rem_tail)
                            lwords.append(A.encode_word32(ss=ss_idle))
                        lwords.append(A.encode_word32(flow=A.FLOW_HALT))
                        if len(lwords) > IMEM_LIMIT:
                            continue
                        best = LaneSynthResult(
                            ok=(m_l >= 0.05),
                            margin_ns=m_l,
                            words32=lwords,
                            div=0,
                            shift=shift,
                            lanecfg=lanecfg,
                            lanein0=lanein0,
                            lanein1=0,
                            strategy=f"sync2_tx_nop_loop(d={d},per={per_ns:.0f}ns,w={len(lwords)})",
                            tx_words_fn=tx_fn,
                            detail="" if m_l >= 0.05 else f"sync2_tx_margin={m_l:.2f}ns",
                        )

    return best


# =============================================================================
# Upgrade C: 60 MHz Pin-CLC Sustain-Counter + 1-Cycle Trap (`pwm_rx` & `ppm_rx`)
# =============================================================================
def _synth_clc_pulse_rx(task: Any, wheel: Sequence[int], tid: int, *, in_pin_id: int, clc_idx: int) -> LaneSynthResult:
    """Offload `pwm_rx` or `ppm_rx` pulse/space discrimination to 60 MHz Pin-CLC `clc_scnt` + HW trap.

    Evaluates two 60 MHz CLC-trap architectures and picks the higher-margin safe mode:
      1. Strategy A (Rising-edge `WM_EDGE_ACT` for `pwm_rx`): triggers on rising edges (spaced
         by full `T >= 5.55` clks -> zero NBA edge-clear collision!), committing `RX_SAMP_LONG`
         immediately at `trap_pc`!
      2. Strategy B (End-edge `WM_EDGE_IDLE` for `pwm_rx` / `WM_EDGE_ACT` for `ppm_rx`): 1 slot/bit
         when consecutive end-edges are strictly spaced by `> poll_max + 0.5*d_max + 0.5` clocks.
    """
    is_pwm = (task.fam == "pwm")
    shift = A.pack_shift_csr(tx_bits=8, rx_bits=task.W, lsb_first=True, autopull=False, autopush=True)
    # Lane 0 = hardwired 0 (`src_vec[14]`); Lane 1 = `in_pin_id` (`uio[0..7]`)
    lanein0 = ((in_pin_id & 0x1F) << 8) | (HARDWIRED_ZERO_SRC & 0x1F)
    lanecfg = ((1 << clc_idx) & 0xF) << 12

    if is_pwm:
        w_short_ns = min(task.t0, task.t1)
        w_long_ns = max(task.t0, task.t1)
        min_end_gap_ns = task.T - w_long_ns + w_short_ns
        min_recovery_ns = (task.T - w_long_ns) + 0.5 * (w_short_ns + w_long_ns)
        clc_target_val = task.act
        wm_end = A.WM_EDGE_FALL if task.act == 1 else A.WM_EDGE_RISE
        wm_act = A.WM_EDGE_RISE if task.act == 1 else A.WM_EDGE_FALL
        long_bit = 1 if task.long1 == 1 else 0
    else:
        w_short_ns = min(task.s0, task.s1)
        w_long_ns = max(task.s0, task.s1)
        min_end_gap_ns = task.mark + w_short_ns
        min_recovery_ns = task.mark + 0.5 * (w_short_ns + w_long_ns)
        clc_target_val = task.idle
        wm_end = A.WM_EDGE_RISE if task.act == 1 else A.WM_EDGE_FALL
        wm_act = wm_end
        long_bit = 1 if task.long1 == 1 else 0

    jit_pad = 2.0 * 0.05 * task.feat
    short_max_clks = (w_short_ns * 1.031 + jit_pad) / CLK_NS
    long_min_clks = (w_long_ns * 0.969 - jit_pad) / CLK_NS
    s_lo = int(math.floor(short_max_clks)) + 1
    s_hi = max(s_lo, int(math.floor(long_min_clks)))
    s_strict_lo = int(math.ceil(short_max_clks)) + 1

    _, poll_max = _stall_poll_clks(wheel, tid)
    gaps = _wheel_gaps(wheel, tid)
    d_max = max(gaps) if gaps else 999
    d_min = min(gaps) if gaps else 999
    rx_long = A.RX_SAMP_L0_INV if long_bit == 1 else A.RX_SAMP_L0
    rx_short = A.RX_SAMP_L0 if long_bit == 1 else A.RX_SAMP_L0_INV

    clc_src = in_pin_id if in_pin_id <= 5 else (12 if in_pin_id == 6 else 13)
    clc_in_cfg = (clc_src & 0xF) | ((clc_src & 0xF) << 4) | ((clc_src & 0xF) << 8) | ((clc_src & 0xF) << 12)
    clc_lut = 0xAAAA if clc_target_val == 1 else 0x5555

    cand_a: Optional[LaneSynthResult] = None
    if is_pwm and gaps:
        sustain_a = max(2, min(127, s_hi))
        clc_m_a = min((sustain_a - 0.5) - short_max_clks, long_min_clks - (sustain_a - 0.5)) * CLK_NS
        c_g = _build_slot_cycles(wheel, tid, len(gaps) * 4 + 32, 0)
        n_wait_nops = 0
        while n_wait_nops < 20:
            min_w_span = min(c_g[i + 1 + n_wait_nops] - c_g[i] for i in range(len(gaps)))
            if min_w_span >= sustain_a - 1:
                break
            n_wait_nops += 1
        max_long_span = max(c_g[i + 2] - c_g[i] for i in range(len(gaps)))
        max_short_span = max(c_g[i + 2 + n_wait_nops] - c_g[i] for i in range(len(gaps)))
        t_clks = (task.T * 0.965) / CLK_NS
        pre_trap_m = ((sustain_a - 0.25) - poll_max) * CLK_NS
        long_rec_m = (t_clks - (2.0 + max_long_span)) * CLK_NS
        short_rec_m = ((t_clks + sustain_a) - (poll_max + max_short_span)) * CLK_NS
        margin_a = min(clc_m_a, pre_trap_m, long_rec_m, short_rec_m)

        unit_block = (
            [A.encode_word32(flow=A.FLOW_WAIT, imm=((wm_act & 0x7) << 7) | 1)]
            + [A.encode_word32()] * n_wait_nops
            + [A.encode_word32(rx=rx_short)]
        )
        max_reps = min(task.n + 1, (IMEM_LIMIT - 2) // len(unit_block))
        if max_reps >= 2:
            words_a = [A.encode_word32(rx=rx_long)] + unit_block * max_reps + [A.encode_word32(flow=A.FLOW_JMP, imm=1)]
        else:
            words_a = (
                [A.encode_word32(rx=rx_long)]
                + unit_block[:-1]
                + [A.encode_word32(rx=rx_short, flow=A.FLOW_JMP, imm=1)]
            )
        clc_cfg_a = 1 | ((sustain_a & 0x7F) << 1)
        cand_a = LaneSynthResult(
            ok=(margin_a >= 0.0 and clc_m_a >= -1.0 and long_rec_m >= 0.0),
            margin_ns=margin_a,
            words32=words_a,
            div=0,
            shift=shift,
            lanecfg=lanecfg,
            lanein0=lanein0,
            lanein1=0,
            start_pc=1,
            trap_pc=0,
            strategy=f"pwm_rx_clc60_act(S={sustain_a},nop={n_wait_nops},poll={poll_max}c)",
            uses_clc=True,
            clc_spec={"idx": clc_idx, "lut": clc_lut, "in_cfg": clc_in_cfg, "cfg": clc_cfg_a},
            detail="" if margin_a >= 0 else f"act_m={margin_a:.1f}ns",
        )

    # Strategy B: Standard 1-slot End-Edge CLC-trap (`pwm_rx` with generous end-edge gap & all `ppm_rx`)!
    if s_strict_lo <= s_hi:
        if (not is_pwm) and (min_end_gap_ns * 0.965) < (poll_max + 2.5) * CLK_NS:
            sustain = s_hi
        else:
            sustain = (s_strict_lo + s_hi) // 2
    else:
        sustain = int(round(0.5 * (short_max_clks + long_min_clks) + 0.5))
    sustain = max(2, min(127, sustain))

    clc_margin_clks = min((sustain - 0.5) - short_max_clks, long_min_clks - (sustain - 0.5))
    clc_margin_ns = clc_margin_clks * CLK_NS
    # Strict NBA edge-clear collision guard:
    # After a LONG symbol trap, `PC 0` (`w_long`) commits up to `poll_max` clks late, then `PC 1`
    # (`w_short`) runs `+d_max` clks later; require `min_end_gap_ns * 0.965 >= (poll_max + 0.5*d_max + 0.5) * CLK_NS`!
    rate_margin_ns = (min_end_gap_ns * 0.965) - ((poll_max + 0.5 * d_max + 0.5) * CLK_NS)
    trap_margin_ns = (min_recovery_ns * 0.965) - (poll_max * CLK_NS)
    margin_ns = min(clc_margin_ns, rate_margin_ns, trap_margin_ns)

    wait_imm = ((wm_end & 0x7) << 7) | 1  # lane 1 = in_pin_id
    w_long = A.encode_word32(rx=rx_long, flow=A.FLOW_WAIT, imm=wait_imm)
    w_short = A.encode_word32(rx=rx_short, flow=A.FLOW_WAIT, imm=wait_imm)

    if is_pwm:
        words = [w_long] + [w_short] * 64 + [A.encode_word32(flow=A.FLOW_JMP, imm=1)]
        start_pc = 1
        trap_pc = 0
    else:
        w_start = A.encode_word32(flow=A.FLOW_WAIT, imm=wait_imm)
        words = (
            [w_long]
            + [w_short] * 64
            + [A.encode_word32(flow=A.FLOW_JMP, imm=1)]
            + [w_start]
            + [w_short] * 60
            + [A.encode_word32(flow=A.FLOW_JMP, imm=1)]
        )
        start_pc = 66
        trap_pc = 0

    clc_cfg = 1 | ((sustain & 0x7F) << 1)
    cand_b = LaneSynthResult(
        ok=(margin_ns >= 0.0 and clc_margin_ns >= -1.0 and rate_margin_ns >= 0.0),
        margin_ns=margin_ns,
        words32=words,
        div=0,
        shift=shift,
        lanecfg=lanecfg,
        lanein0=lanein0,
        lanein1=0,
        start_pc=start_pc,
        trap_pc=trap_pc,
        strategy=f"{task.fam}_rx_clc60(S={sustain},poll={poll_max}c)",
        uses_clc=True,
        clc_spec={"idx": clc_idx, "lut": clc_lut, "in_cfg": clc_in_cfg, "cfg": clc_cfg},
        detail="" if margin_ns >= 0 else f"clc_m={clc_margin_ns:.1f}ns,rate_m={rate_margin_ns:.1f}ns",
    )

    if cand_a is not None:
        if (cand_a.ok and not cand_b.ok) or (cand_a.ok == cand_b.ok and cand_a.margin_ns > cand_b.margin_ns):
            return cand_a
    return cand_b


# =============================================================================
# Fused 1-Slot Hardware PI-DPLL Offload (`nrz_rx`, `async_rx m=1`, `manch_rx`, `reply`)
# =============================================================================
def _is_dpll_eligible(task: Any) -> bool:
    rate_hz = 1e9 / task.T
    if rate_hz > 29_800_000.0:
        return False
    if task.fam == "nrz" and task.dir == "rx":
        return True
    if task.fam == "reply" and task.dir == "both":
        return True
    if task.fam == "async" and task.dir == "rx" and task.m == 1:
        return True
    if task.fam == "manch" and task.dir == "rx" and (task.idle != task.pol):
        return True
    return False


def _dpll_pin_bus_idx(gid: int) -> int:
    """Map global pin id (`0..7` uio, `16..20` ui) to 13-bit DPLL `pin_bus = {ui_filt[4:0], uio_filt[7:0]}`."""
    if 0 <= gid <= 7:
        return gid
    if 16 <= gid <= 20:
        return 8 + (gid - 16)
    raise ValueError(f"Pin gid {gid} cannot feed DPLL pin_bus")


def _build_dpll_csr_spec(task: Any, unit: int, in_pin_id: int) -> Dict[str, Any]:
    rate_hz = 1e9 / task.T
    step = max(1, min(32768, int(round(65536.0 * rate_hz / CLOCK_HZ))))
    is_manch = (task.fam == "manch")
    start_mode = D.DPLL_START_ANY if (is_manch or task.idle == 0) else D.DPLL_START_FALL
    # Use gentler Kp & narrower window at very high bit rates (> 20 MHz) to avoid over-nudge
    if step > 22000:
        kp_shift = 2
        ki_en = 1
        ki_shift = 0
        win_cfg = 2  # +/- 0x3000
    else:
        kp_shift = 1
        ki_en = 1
        ki_shift = 0
        win_cfg = 0  # +/- 0x4000
    ctrl_val = (
        1
        | ((1 if is_manch else 0) << 1)
        | (0 << 2)  # diff_en = 0
        | ((start_mode & 0x3) << 3)
        | ((kp_shift & 0x3) << 5)
        | ((ki_en & 1) << 7)
        | ((ki_shift & 0x3) << 8)
    )
    pbus = _dpll_pin_bus_idx(in_pin_id)
    pins_val = (pbus & 0xF) | ((pbus & 0xF) << 4) | (15 << 8) | ((win_cfg & 0x3) << 12)
    return {
        "unit": unit,
        "step": step,
        "ctrl": ctrl_val,
        "pins": pins_val,
    }


def _dpll_drain_margin_ns(task: Any, wheel: Sequence[int], tid: int) -> float:
    """Compute DPLL queue drain margin for 1-slot fused `RX_SAMP | FLOW_WAIT_DPLL`."""
    gaps = _wheel_gaps(wheel, tid)
    if not gaps:
        return -1e9
    p_clks = task.T / CLK_NS
    mean_d = len(wheel) / float(len(gaps))
    # 4-bit hardware sample queue absorbs up to 4 bits of transient burst;
    # for burst length `n > 4`, sustained drain requires `mean_d <= p_clks * 0.985`!
    if task.n <= 4:
        return 50.0
    # Margin = (p_clks * 0.985 - mean_d) * CLK_NS (plus 3-bit queue cushion amortized over n bits)
    cushion = 2.5 * p_clks / max(1, task.n)
    return (p_clks * 0.985 + cushion - mean_d) * CLK_NS


def _synth_dpll_rx(task: Any, wheel: Sequence[int], tid: int, *, unit: int, in_pin_id: int) -> LaneSynthResult:
    """Fused 1-slot/bit hardware PI-DPLL receiver (`nrz_rx`, `async_rx m=1`, `manch_rx`)."""
    shift = A.pack_shift_csr(tx_bits=8, rx_bits=task.W, lsb_first=True, autopull=False, autopush=True)
    lane_sel = D.LANE_DPLL0_BIT if unit == 0 else D.LANE_DPLL1_BIT
    lanein0 = lane_sel & 0x1F
    drain_m = _dpll_drain_margin_ns(task, wheel, tid)
    # Also verify rate margin to 30 MHz Nyquist ceiling
    nyq_m = (task.T - 33.4) * 0.5
    margin_ns = min(drain_m, nyq_m)

    rx_op = A.RX_SAMP_L0_INV if (task.fam == "manch" and task.pol == 1) else A.RX_SAMP_L0
    w_samp = A.encode_word32(rx=rx_op, flow=A.FLOW_WAIT_DPLL, imm=unit & 1)
    w_disc = A.encode_word32(flow=A.FLOW_WAIT_DPLL, imm=unit & 1)

    words: List[int] = []
    if task.fam in ("nrz", "async"):
        words.append(w_disc)  # Discard start bit!
    # Unroll `task.n` fused 1-slot drain instructions (n <= 64 << 128) -> ZERO RPT flush risk!
    words.extend([w_samp] * task.n)
    words.append(A.encode_word32(flow=A.FLOW_HALT))

    return LaneSynthResult(
        ok=(drain_m >= 0.0 and len(words) <= IMEM_LIMIT),
        margin_ns=margin_ns,
        words32=words,
        div=0,
        shift=shift,
        lanecfg=0,
        lanein0=lanein0,
        lanein1=0,
        strategy=f"{task.fam}_rx_dpll{unit}_1slot",
        uses_dpll=unit,
        dpll_cfg=_build_dpll_csr_spec(task, unit, in_pin_id),
        detail="" if drain_m >= 0.0 else f"dpll_drain_margin={drain_m:.2f}ns",
    )


# =============================================================================
# Upgrade D: Unrolled Minimax Open-Loop RX + Optional 60 MHz TCAM Start-Sync Trap
# =============================================================================
def _synth_openloop_minimax_rx(
    task: Any,
    wheel: Sequence[int],
    tid: int,
    *,
    in_pin_id: int,
    use_tcam_start: bool = False,
) -> LaneSynthResult:
    """Minimax-optimal unrolled RX for `async_rx` (including m > 1!), `nrz_rx`, `manch_rx`.

    Explicitly models:
      - Exact start-poll quantization (`poll_max` clks with `FLOW_WAIT`, OR only `d_max - 1`
        clks when accelerated by 60 MHz TCAM one-shot start-sync hardware trap!),
      - 2-FF input synchronizer latency,
      - Worst-case peer clock drift (+/-1.5%) and per-edge jitter (+/-5% of feat),
      - All wheel starting phases.
    """
    gaps = _wheel_gaps(wheel, tid)
    if not gaps:
        return LaneSynthResult(False, -1e9, [], 0, 0, 0, 0, 0)

    is_manch = (task.fam == "manch")
    is_async_multi = (task.fam == "async" and task.m > 1)
    n_frame = task.W if task.fam == "async" else task.n
    shift = A.pack_shift_csr(tx_bits=8, rx_bits=task.W, lsb_first=True, autopull=False, autopush=True)
    lanein0 = in_pin_id & 0x1F
    rx_op = A.RX_SAMP_L0_INV if (is_manch and task.pol == 1) else A.RX_SAMP_L0

    # Special case: slow/medium `manch_rx` (T >= 3.2 * poll_max * CLK_NS) -> per-bit mid-bit edge re-sync!
    _, poll_max = _stall_poll_clks(wheel, tid)
    d_mean = len(wheel) / float(len(gaps))
    d_max = max(gaps)
    d_min = min(gaps)
    if is_manch and task.T >= 3.2 * poll_max * CLK_NS and not use_tcam_start:
        # Per-bit re-sync on mid-bit transition (immune to +/-1.5% drift for ANY n!)
        # Co-packs `RX_SAMP | FLOW_JNZ_X(lbl_wait)` immediately after `FLOW_WAIT(mid_edge)` so
        # `RX_SAMP` ALWAYS fires at exact `+d` clocks after `FLOW_WAIT` commit (zero extra branch slot!).
        wm_act = A.WM_PIN_1 if task.act == 1 else A.WM_PIN_0
        wm_idle = A.WM_PIN_1 if task.idle == 1 else A.WM_PIN_0
        half_c = (0.5 * task.T) / CLK_NS
        fl_br = 2 if d_min == 1 else (1 if d_min == 2 else 0)
        # After `FLOW_WAIT(mid_edge)` commits at `[0, poll_max]`:
        #   `RX_SAMP` runs at `[d_min, d_max + poll_max]` inside `[0, half_c * 0.96]`.
        rx_m_c = min(d_min - 0.25, half_c * 0.96 - (d_max + poll_max))

        # After `RX_SAMP | FLOW_JNZ_X(lbl_wait)` at `d + [0, poll_max]`:
        #   `lbl_wait` runs at `(2 + fl_br)*d` -> with `k` NOPs, `FLOW_JPIN` runs at `(2 + fl_br + k)*d + [0, poll_max]`!
        #   (On bit 0, `RX_SAMP` falls straight to `lbl_wait` without `fl_br` flush, so prepend `fl_br` NOPs before `lbl_wait`!)
        best_k = 0
        best_h_m = -1e9
        for k_try in range(0, min(64, int(2.0 * half_c / max(1.0, d_min)) + 2)):
            j_lo = (2 + fl_br + k_try) * d_min
            j_hi = (2 + fl_br + k_try) * d_max + poll_max
            m_h = min(j_lo - 1.05 * half_c, 1.88 * half_c - j_hi)
            if m_h > best_h_m:
                best_h_m = m_h
                best_k = k_try
        tot_m_c = min(rx_m_c, best_h_m)

        words: List[int] = []
        if task.n > 1:
            words.append(A.encode_word32(flow=A.FLOW_SET_X, imm=task.n - 2))
        if task.idle == task.pol:
            words.append(A.encode_word32(flow=A.FLOW_WAIT, imm=(wm_act << 7) | 0))
        else:
            words.append(A.encode_word32(flow=A.FLOW_WAIT, imm=(wm_act << 7) | 0))
            q_nops = max(0, int(round((0.5 * half_c - 0.5 * poll_max) / max(1.0, d_mean))) - 1)
            words.extend([A.encode_word32()] * q_nops)
            words.append(A.encode_word32(flow=A.FLOW_WAIT, imm=(wm_idle << 7) | 0))

        # Bit 0 sample
        words.append(A.encode_word32(rx=rx_op))
        if task.n > 1:
            words.extend([A.encode_word32()] * fl_br)
            lbl_wait = len(words)
            words.extend([A.encode_word32()] * best_k)
            pc_jpin = len(words)
            pc_is1 = pc_jpin + 4
            words.append(A.encode_word32(flow=A.FLOW_JPIN, imm=(1 << 9) | (0 << 7) | (pc_is1 & 0x7F)))
            words.append(A.encode_word32(flow=A.FLOW_WAIT, imm=(A.WM_PIN_1 << 7) | 0))
            words.append(A.encode_word32(rx=rx_op, flow=A.FLOW_JNZ_X, imm=lbl_wait & 0x7F))
            words.append(A.encode_word32(flow=A.FLOW_HALT))
            # pc_is1:
            words.append(A.encode_word32(flow=A.FLOW_WAIT, imm=(A.WM_PIN_0 << 7) | 0))
            words.append(A.encode_word32(rx=rx_op, flow=A.FLOW_JNZ_X, imm=lbl_wait & 0x7F))
        words.append(A.encode_word32(flow=A.FLOW_HALT))

        if len(words) <= IMEM_LIMIT and tot_m_c >= 0.0:
            m_ns = tot_m_c * CLK_NS
            return LaneSynthResult(
                ok=(m_ns >= 1.5),
                margin_ns=m_ns,
                words32=words,
                div=0,
                shift=shift,
                lanecfg=0,
                lanein0=lanein0,
                lanein1=0,
                strategy=f"manch_rx_resync(poll={poll_max}c,k={best_k},w={len(words)})",
            )

    # General unrolled minimax RX:
    # Ideal sampling windows `[lo_j, hi_j]` relative to the first detected `idle -> act` edge:
    #   - async / nrz: bit j (j=0..n_frame-1) occupies `[(j+1)*T, (j+2)*T]`, center `(j+1.5)*T`
    #   - manch (idle == pol): first edge is mid-bit of bit 0 (at 0.5*T); second half of bit j
    #     occupies `[j*T, (j+0.5)*T]`, center `(j+0.25)*T`!
    #   - manch (idle != pol): first edge is start of bit 0 (at 0); second half of bit j
    #     occupies `[(j+0.5)*T, (j+1.0)*T]`, center `(j+0.75)*T`!
    t_clks = task.T / CLK_NS
    win_intervals: List[Tuple[float, float]] = []
    for j in range(n_frame):
        if is_manch:
            if task.idle == task.pol:
                win_intervals.append((j * t_clks, (j + 0.5) * t_clks))
            else:
                win_intervals.append(((j + 0.5) * t_clks, (j + 1.0) * t_clks))
        else:
            win_intervals.append(((j + 1.0) * t_clks, (j + 2.0) * t_clks))

    # Worst-case peer rate scaling (+/-1.5%) & jitter (+/-5% of feat)
    jit_c = (0.05 * task.feat) / CLK_NS
    shrunk_wins: List[Tuple[float, float]] = []
    for lo_w, hi_w in win_intervals:
        # Left edge can shift late by *1.0155 + jit_c; right edge can shift early by *0.985 - jit_c
        shrunk_wins.append((lo_w * 1.0155 + jit_c, hi_w * 0.985 - jit_c))

    if use_tcam_start and is_async_multi:
        return LaneSynthResult(False, -1e9, [], 0, shift, 0, lanein0, 0, detail="tcam_oneshot_single_frame_only")

    base_lat = 3.0 if use_tcam_start else 0.0
    uncert_c = float(d_max) if use_tcam_start else float(poll_max)
    # Center of sample uncertainty interval `[base_lat, base_lat + uncert_c]`
    mid_bias = base_lat + 0.5 * uncert_c

    c0 = _build_slot_cycles(wheel, tid, int(math.ceil((win_intervals[-1][1] + 20.0) / min(gaps))) + 64, 0)

    best_words: Optional[List[int]] = None
    best_margin_c = -1e9
    best_start_pc = 0
    best_trap_pc = 0

    # Try small biases around `mid_bias` to handle asymmetric wheel grids cleanly
    for shift_c in (-1.0, -0.5, 0.0, 0.5, 1.0):
        samp_slots: List[int] = []
        ok_plan = True
        min_s = 0 if use_tcam_start else 1
        for j in range(n_frame):
            lo_w, hi_w = shrunk_wins[j]
            tgt_off = 0.5 * (lo_w + hi_w) - mid_bias + shift_c
            # Find nearest slot `s >= min_s` in `c0` to `tgt_off`
            s_lo = min_s if not samp_slots else (samp_slots[-1] + 1)
            if s_lo >= len(c0):
                ok_plan = False
                break
            best_s = s_lo
            best_e = abs(c0[s_lo] - tgt_off)
            jj = s_lo + 1
            while jj < len(c0):
                e = abs(c0[jj] - tgt_off)
                if e <= best_e:
                    best_e = e
                    best_s = jj
                    jj += 1
                else:
                    break
            samp_slots.append(best_s)
        if not ok_plan:
            continue

        # Emit single-frame body VLIW words
        wm_act = A.WM_PIN_1 if task.act == 1 else A.WM_PIN_0
        wm_idle = A.WM_PIN_1 if task.idle == 1 else A.WM_PIN_0
        frame_body: List[int] = []
        if use_tcam_start:
            start_pc = 0
            trap_pc = 1
            cur_s = 0
            if samp_slots[0] > 0:
                st = _emit_step_words(A.encode_word32(), c0, 0, samp_slots[0])
                if st is None:
                    continue
                frame_body.extend(st[0])
                cur_s = samp_slots[0]
        else:
            start_pc = 0
            trap_pc = 0
            st0 = _emit_step_words(
                A.encode_word32(flow=A.FLOW_WAIT, imm=(wm_act << 7) | 0),
                c0, 0, samp_slots[0],
            )
            if st0 is None:
                continue
            frame_body.extend(st0[0])
            cur_s = samp_slots[0]

        samp_pcs_rel: set = set()
        ok_b = True
        for j in range(n_frame):
            samp_pcs_rel.add(len(frame_body))
            if j < n_frame - 1:
                st = _emit_step_words(A.encode_word32(rx=rx_op), c0, cur_s, samp_slots[j + 1])
                if st is None:
                    ok_b = False
                    break
                frame_body.extend(st[0])
                cur_s = samp_slots[j + 1]
            else:
                frame_body.append(A.encode_word32(rx=rx_op))
            if len(frame_body) + 4 > IMEM_LIMIT:
                ok_b = False
                break
        if not ok_b:
            continue

        # Assemble full program: unroll all `m` frames of `async_rx` when it fits in IMEM
        # (eliminates `FLOW_JNZ_X` branch flush inside the 1-bit stop window!)
        if use_tcam_start:
            words = [A.encode_word32(flow=A.FLOW_JMP, imm=0)] + frame_body + [A.encode_word32(flow=A.FLOW_HALT)]
        elif is_async_multi:
            w_stop = A.encode_word32(flow=A.FLOW_WAIT, imm=(wm_idle << 7) | 0)
            unrolled_len = task.m * len(frame_body) + (task.m - 1) + 1
            if unrolled_len <= IMEM_LIMIT:
                words = []
                for f_idx in range(task.m):
                    words.extend(frame_body)
                    if f_idx < task.m - 1:
                        words.append(w_stop)
                words.append(A.encode_word32(flow=A.FLOW_HALT))
            else:
                words = [A.encode_word32(flow=A.FLOW_SET_X, imm=task.m - 1)]
                lbl_frame = len(words)
                words.extend(frame_body)
                words.append(w_stop)
                words.append(A.encode_word32(flow=A.FLOW_JNZ_X, imm=lbl_frame))
                words.append(A.encode_word32(flow=A.FLOW_HALT))
        else:
            words = frame_body + [A.encode_word32(flow=A.FLOW_HALT)]

        if len(words) > IMEM_LIMIT:
            continue

        # Exact worst-case eye margin across ALL wheel phases!
        sim_w = frame_body + [A.encode_word32(flow=A.FLOW_HALT)]
        pclks = _simulate_slot_schedule_all_phases(
            sim_w, wheel, tid, num_events=n_frame, event_pc_set=samp_pcs_rel,
            max_clks=int(math.ceil(win_intervals[-1][1])) + 200,
        )
        if not pclks:
            continue
        worst_m = 1e9
        for s_clks in pclks:
            for j in range(n_frame):
                lo_s = s_clks[j] + base_lat
                hi_s = s_clks[j] + base_lat + uncert_c
                lo_w, hi_w = shrunk_wins[j]
                worst_m = min(worst_m, lo_s - lo_w, hi_w - hi_s)
        if worst_m > best_margin_c:
            best_margin_c = worst_m
            best_words = words
            best_start_pc = start_pc
            best_trap_pc = trap_pc

    if best_words is None:
        return LaneSynthResult(False, -1e9, [], 0, shift, 0, lanein0, 0, detail="rx_plan_fail")

    margin_ns = best_margin_c * CLK_NS
    tcam_spec = None
    if use_tcam_start:
        tcam_spec = {"pin": in_pin_id, "act": task.act, "tid": tid}

    ok_flag = (best_margin_c >= 0.0)
    return LaneSynthResult(
        ok=ok_flag,
        margin_ns=margin_ns,
        words32=best_words,
        div=0,
        shift=shift,
        lanecfg=0,
        lanein0=lanein0,
        lanein1=0,
        start_pc=best_start_pc,
        trap_pc=best_trap_pc,
        strategy=f"{task.fam}_rx_{'tcam60' if use_tcam_start else 'minimax'}_unroll(w={len(best_words)})",
        uses_tcam_start=use_tcam_start,
        tcam_spec=tcam_spec,
        detail="" if ok_flag else f"rx_eye_margin={margin_ns:.2f}ns",
    )


# =============================================================================
# `sync_rx` & `sync2_rx` (Fused Edge-Latch + Burst Slot Analysis)
# =============================================================================
def _synth_sync_rx(task: Any, wheel: Sequence[int], tid: int, *, in_d0: int, in_clk: int) -> LaneSynthResult:
    """Fused 1-slot `RX_SAMP_L0 | FLOW_WAIT(WM_EDGE_CAP, lane=1)` for `sync_rx`."""
    shift = A.pack_shift_csr(tx_bits=8, rx_bits=task.W, lsb_first=True, autopull=False, autopush=True)
    lanein0 = ((in_clk & 0x1F) << 8) | (in_d0 & 0x1F)
    wm = A.WM_EDGE_RISE if task.cap == 1 else A.WM_EDGE_FALL
    fused = A.encode_word32(rx=A.RX_SAMP_L0, flow=A.FLOW_WAIT, imm=(wm << 7) | 1)

    # Unroll `task.n` copies (n <= 64 << 128) -> ZERO `FLOW_RPT` flush overhead even on d=1!
    words = [fused] * task.n + [A.encode_word32(flow=A.FLOW_HALT)]

    _, poll_max = _stall_poll_clks(wheel, tid)
    gaps = _wheel_gaps(wheel, tid)
    d_max = max(gaps) if gaps else 999
    # Exact data hold after capture edge from bus protocol spec (`MixedLaneTask.wave()`):
    #   lead=1: data changes at t + dly, capture at t + 0.5*T -> next data change at t + T + dly => hold = 0.5*T + dly!
    #   lead=0: capture at t + T, next data change at t + 1.5*T + dly => hold = 0.5*T + dly!
    hold_win_ns = (task.feat + float(getattr(task, "dly", 0.0))) * 0.965 - 0.08 * task.feat
    per_m = (task.T * 0.97) - (poll_max * CLK_NS)
    # `d0` is through the same 2-FF sync as `clk`; wait latency after edge is `q in [0, poll_max - 1]` clks!
    hold_m = hold_win_ns - ((poll_max - 0.5) * CLK_NS)
    margin_ns = min(per_m, hold_m)

    return LaneSynthResult(
        ok=(per_m >= 0.0 and hold_m >= -1.0),
        margin_ns=margin_ns,
        words32=words,
        div=0,
        shift=shift,
        lanecfg=0,
        lanein0=lanein0,
        lanein1=0,
        strategy=f"sync_rx_fused1(poll={poll_max}c,dmax={d_max})",
        detail="" if (per_m >= 0.0 and hold_m >= -1.0) else f"per_m={per_m:.1f},hold_m={hold_m:.1f}",
    )


def _synth_sync2_rx(
    task: Any,
    wheel: Sequence[int],
    tid: int,
    *,
    in_d0: int,
    in_clk: int,
    in_d2: int,
) -> LaneSynthResult:
    """Fused 2-slot unrolled `sync2_rx` (`RX_SAMP_L0 | FLOW_WAIT(WM_EDGE_CAP)` + `RX_SAMP_L2`)."""
    pairs = task.n // 2
    shift = A.pack_shift_csr(tx_bits=8, rx_bits=task.W, lsb_first=True, autopull=False, autopush=True)
    lanein0 = ((in_clk & 0x1F) << 8) | (in_d0 & 0x1F)
    lanein1 = in_d2 & 0x1F
    wm = A.WM_EDGE_RISE if task.cap == 1 else A.WM_EDGE_FALL

    w0 = A.encode_word32(rx=A.RX_SAMP_L0, flow=A.FLOW_WAIT, imm=(wm << 7) | 1)
    w1 = A.encode_word32(rx=A.RX_SAMP_L2)
    # 2 * pairs = task.n <= 64 << 128 -> unroll all pairs directly (0 loop overhead!)
    words = [w for _ in range(pairs) for w in (w0, w1)] + [A.encode_word32(flow=A.FLOW_HALT)]

    gaps = _wheel_gaps(wheel, tid)
    if not gaps:
        return LaneSynthResult(False, -1e9, [], 0, shift, 0, lanein0, lanein1)

    c0 = _build_slot_cycles(wheel, tid, len(gaps) * 4 + 8, 0)
    max_pair_clks = max(c0[i + 2] - c0[i] for i in range(len(gaps)))
    max_d2_gap = max(gaps)
    _, poll_max = _stall_poll_clks(wheel, tid)

    # Exact data hold window after capture edge = `0.5*T + dly` (`task.feat + task.dly`)!
    hold_win_ns = (task.feat + float(getattr(task, "dly", 0.0))) * 0.965 - 0.08 * task.feat
    d2_worst_clks = (poll_max - 1) + (min(gaps) if len(gaps) == 2 and min(gaps) == 1 else max_d2_gap)
    per_m = (task.T * 0.97) - (max(max_pair_clks, poll_max) * CLK_NS)
    hold_m = hold_win_ns - (d2_worst_clks * CLK_NS)
    margin_ns = min(per_m, hold_m)

    return LaneSynthResult(
        ok=(per_m >= 0.0 and hold_m >= -1.0),
        margin_ns=margin_ns,
        words32=words,
        div=0,
        shift=shift,
        lanecfg=0,
        lanein0=lanein0,
        lanein1=lanein1,
        strategy=f"sync2_rx_fused2(pair={max_pair_clks}c,poll={poll_max}c)",
        detail="" if (per_m >= 0.0 and hold_m >= -1.0) else f"per_m={per_m:.1f},hold_m={hold_m:.1f}",
    )


# =============================================================================
# `reply_both` (DPLL or Minimax RX -> `FLOW_WAIT_60` Turnaround -> Fractional Unrolled TX)
# =============================================================================
def _synth_reply_both(
    task: Any,
    wheel: Sequence[int],
    tid: int,
    *,
    in_pin_id: int,
    dpll_unit: Optional[int],
    use_tcam_start: bool = False,
) -> LaneSynthResult:
    """Synthesize `reply` (RX request + guaranteed post-stop turnaround + fractional unrolled TX reply)."""
    wt = task.W + 2
    shift = A.pack_shift_csr(tx_bits=wt, rx_bits=task.W, lsb_first=True, autopull=True, autopush=True)
    init_out = task.idle & 1
    init_oe = 0x1
    lanecfg = ((init_oe & 0xF) << 8) | ((init_out & 0xF) << 4)
    tol_span = 0.4 * task.feat

    def tx_fn(t: Any) -> List[int]:
        return [sum(b << idx for idx, b in enumerate(fr)) for fr in t.line_tx()]

    # 1. Synthesize the TX half (wt <= 15 bits) using fractional error diffusion!
    tx_ideal = [j * task.T for j in range(wt)]
    tx_ops = [A.encode_word32(tx=A.TX_TSR) for _ in range(wt)]
    tx_res = _synth_unrolled_bitstream_tx(
        task, wheel, tid,
        ideal_ns=tx_ideal,
        event_ops=tx_ops,
        shift_csr=shift,
        init_out=init_out,
        init_oe=init_oe,
        prefix_words=[],
        suffix_words=[A.encode_word32(flow=A.FLOW_HALT)],
        tol_span_ns=tol_span,
        strategy_name="reply_tx",
        tx_words_fn=tx_fn,
    )

    # 2. Synthesize the RX half (DPLL if assigned, else minimax unrolled RX!)
    # Notice: RX uses lane 0 (DPLL bit if DPLL, else in_pin_id); lane 1 = in_pin_id (for post-RX idle wait!)
    rx_ok = False
    rx_detail = ""
    if dpll_unit is not None:
        dpll_sel = D.LANE_DPLL0_BIT if dpll_unit == 0 else D.LANE_DPLL1_BIT
        lanein0 = ((in_pin_id & 0x1F) << 8) | (dpll_sel & 0x1F)
        rx_m = min(_dpll_drain_margin_ns(task, wheel, tid), (task.T - 33.4) * 0.5)
        rx_ok = (rx_m >= 0.0)
        if not rx_ok:
            rx_detail = f"reply_dpll_drain={rx_m:.2f}ns"
        w_disc = A.encode_word32(flow=A.FLOW_WAIT_DPLL, imm=dpll_unit & 1)
        w_samp = A.encode_word32(rx=A.RX_SAMP_L0, flow=A.FLOW_WAIT_DPLL, imm=dpll_unit & 1)
        rx_words = [A.encode_word32(tx=A.TX_PULL), w_disc] + [w_samp] * task.W
        dpll_cfg = _build_dpll_csr_spec(task, dpll_unit, in_pin_id)
        start_pc = 0
        trap_pc = 0
        tcam_spec = None
        rx_tag = f"dpll{dpll_unit}"
    else:
        lanein0 = ((in_pin_id & 0x1F) << 8) | (in_pin_id & 0x1F)
        rx_sub = _synth_openloop_minimax_rx(task, wheel, tid, in_pin_id=in_pin_id, use_tcam_start=use_tcam_start)
        rx_ok = rx_sub.ok
        rx_m = rx_sub.margin_ns
        if not rx_ok:
            rx_detail = f"reply_rx_fail:{rx_sub.detail}"
        if not rx_sub.words32:
            return LaneSynthResult(
                False, min(rx_m, tx_res.margin_ns), [], 0, shift, lanecfg, lanein0, 0,
                detail=rx_detail or "reply_rx_empty",
            )
        # Strip trailing HALT and prepend TX_PULL
        if use_tcam_start:
            # PC 0: TX_PULL; PC 1: JMP 1 (spin waiting for TCAM trap); PC 2 (trap_pc): rx_sub[1:-1]
            rx_words = [A.encode_word32(tx=A.TX_PULL), A.encode_word32(flow=A.FLOW_JMP, imm=1)] + rx_sub.words32[1:-1]
            start_pc = 0
            trap_pc = 2
            tcam_spec = rx_sub.tcam_spec
            rx_tag = "tcam60"
        else:
            rx_words = [A.encode_word32(tx=A.TX_PULL)] + rx_sub.words32[:-1]
            start_pc = 0
            trap_pc = 0
            tcam_spec = None
            rx_tag = "minimax"
        dpll_cfg = None

    if not tx_res.words32:
        return LaneSynthResult(
            False, min(rx_m, tx_res.margin_ns), [], 0, shift, lanecfg, lanein0, 0,
            detail=f"reply_tx_empty:{tx_res.detail}",
        )

    # 3. Turnaround wait: wait strictly past the stop bit end (`>= 1.90 * T` after last bit center!)
    #    using 60 MHz `FLOW_WAIT_60` + `FLOW_WAIT(WM_PIN_IDLE, lane=1)`!
    turn_clks = max(1, min(1023, int(math.ceil((1.90 * task.T) / CLK_NS))))
    wm_idle = A.WM_PIN_1 if task.idle == 1 else A.WM_PIN_0
    turn_words = [
        A.encode_word32(flow=A.FLOW_WAIT_60, imm=turn_clks),
        A.encode_word32(flow=A.FLOW_WAIT, imm=(wm_idle << 7) | 1),
    ]

    full_words = rx_words + turn_words + tx_res.words32
    if len(full_words) > IMEM_LIMIT:
        return LaneSynthResult(False, -1e9, [], 0, shift, lanecfg, lanein0, 0, detail="reply_imem_overflow")

    margin_ns = min(rx_m, tx_res.margin_ns)
    both_ok = bool(tx_res.ok and rx_ok and margin_ns >= 0.02)
    det = "" if both_ok else (rx_detail or f"reply_tx_fail:{tx_res.detail}")
    return LaneSynthResult(
        ok=both_ok,
        margin_ns=margin_ns,
        words32=full_words,
        div=0,
        shift=shift,
        lanecfg=lanecfg,
        lanein0=lanein0,
        lanein1=0,
        start_pc=start_pc,
        trap_pc=trap_pc,
        strategy=f"reply_{rx_tag}_fracTX(w={len(full_words)})",
        uses_dpll=dpll_unit,
        dpll_cfg=dpll_cfg,
        uses_tcam_start=use_tcam_start and (dpll_unit is None),
        tcam_spec=tcam_spec,
        tx_words_fn=tx_fn,
        detail=det,
    )


# =============================================================================
# Pin Allocator (CLC -> uio[0..7], TCAM -> uio[0..5], Loopback -> uo[0..5])
# =============================================================================
def _allocate_group_pins(
    tasks: Sequence[Any],
    active_indices: Sequence[int],
    *,
    clc_lanes: set,
    tcam_lanes: set,
) -> Optional[Dict[int, Dict[str, Any]]]:
    """Allocate physical pins for all active lanes respecting CLC/TCAM/uo_obs_r constraints."""
    uio_free = list(range(8))       # 0..7 (bidir, CLC, TCAM on 0..5, DPLL)
    uo_free = list(range(6))        # 8..13 (output-only + 2-clk uo_obs_r loopback!)
    ui_free = list(range(5))        # 16..20 (input-only + DPLL)

    def take_uio(max_idx: int = 7) -> Optional[int]:
        for idx in uio_free:
            if idx <= max_idx:
                uio_free.remove(idx)
                return idx
        return None

    def take_in_any() -> Optional[int]:
        if ui_free:
            return 16 + ui_free.pop(0)
        if uio_free:
            return uio_free.pop(0)
        return None

    def take_out_prefer_uo() -> Optional[Tuple[int, int]]:
        """Returns `(gid, loopback_clks)` preferring `uo` (2-clk loopback) over `uio` (3-clk)."""
        if uo_free:
            return (8 + uo_free.pop(0), 2)
        if uio_free:
            return (uio_free.pop(0), 3)
        return None

    alloc: Dict[int, Dict[str, Any]] = {
        e: {"in": {}, "out": {}, "aux": None, "aux_lb": 2, "d0_lb": 2}
        for e in active_indices
    }

    # Pass 1: Reserve `uio[0..5]` for TCAM-monitored inputs first!
    for e in active_indices:
        if e in tcam_lanes:
            p = take_uio(max_idx=5)
            if p is None:
                return None
            alloc[e]["in"][0] = p

    # Pass 2: Reserve `uio[0..7]` for Pin-CLC-monitored inputs (`pwm_rx`, `ppm_rx`)!
    for e in active_indices:
        if e in clc_lanes and 0 not in alloc[e]["in"]:
            p = take_uio(max_idx=7)
            if p is None:
                return None
            alloc[e]["in"][0] = p

    # Pass 3: Reserve `uo` (2-clk loopback) for `sync2_tx` d0 and `ppm_tx` aux!
    for e in active_indices:
        t = tasks[e]
        if t.fam == "sync2" and t.dir == "tx":
            r = take_out_prefer_uo()
            if r is None:
                return None
            alloc[e]["out"][0], alloc[e]["d0_lb"] = r
        elif t.fam == "ppm" and t.dir == "tx":
            r = take_out_prefer_uo()
            if r is None:
                return None
            alloc[e]["aux"], alloc[e]["aux_lb"] = r

    # Pass 4: Allocate remaining inputs (prefer `ui[0..4]` first to save `uio`!)
    for e in active_indices:
        t = tasks[e]
        if t.dir == "tx":
            continue
        n_sub = 2 if t.fam == "sync" else 3 if t.fam == "sync2" else 1
        for sub in range(n_sub):
            if sub in alloc[e]["in"]:
                continue
            p = take_in_any()
            if p is None:
                return None
            alloc[e]["in"][sub] = p

    # Pass 5: Allocate remaining outputs (prefer `uo[0..5]` first!)
    for e in active_indices:
        t = tasks[e]
        if t.dir == "rx":
            continue
        n_sub = 2 if t.fam == "sync" else 3 if t.fam == "sync2" else 1
        for sub in range(n_sub):
            if sub in alloc[e]["out"]:
                continue
            r = take_out_prefer_uo()
            if r is None:
                return None
            alloc[e]["out"][sub] = r[0]

    return alloc


# =============================================================================
# One-Shot TCAM CSR Builder (Supports 1 or 2 Independent One-Shot Traps!)
# =============================================================================
def _build_tcam_oneshot_csrs(tcam_specs: Sequence[Dict[str, Any]]) -> List[Tuple[int, int]]:
    """Generate TCAM CSR writes for 1 or 2 independent 60 MHz one-shot start-sync traps.

    `tcam_key = {clc_out_r[1:0], tcam_state[1:0], prev_uio[5:0], uio_s2[5:0]}`
      - Bits [5:0]:   uio_s2[5:0]
      - Bits [11:6]:  prev_uio[5:0]
      - Bits [13:12]: tcam_state[1:0]
    """
    if not tcam_specs:
        return []
    writes: List[Tuple[int, int]] = []
    # Disable TCAM & reset state to 0 first
    writes.append((D.TCAM_CTRL, (1 << 4) | (1 << 5) | (1 << 3)))

    def rule_writes(r_idx: int, val: int, mask: int, act: int) -> None:
        base = D.TCAM_BASE + r_idx * D.TCAM_STRIDE
        writes.append((base + 0, val & 0xFFFF))
        writes.append((base + 1, mask & 0xFFFF))
        writes.append((base + 2, act & 0xFFFF))

    if len(tcam_specs) == 1:
        sp = tcam_specs[0]
        p = sp["pin"]
        act_v = sp["act"] & 1
        tid = sp["tid"]
        # Match: tcam_state == 0 (bits 13:12 = 00) AND uio_s2[p] == act_v
        mask = (0x3 << 12) | (1 << p)
        val = (0 << 12) | (act_v << p)
        act = D.pack_tcam_act(upd_state=1, next_state=1, trap_en=1, trap_tid=tid, en=1)
        rule_writes(0, val, mask, act)
    else:
        # 2 independent one-shot traps using tcam_state[0] for spec0, tcam_state[1] for spec1!
        s0, s1 = tcam_specs[0], tcam_specs[1]
        p0, a0, t0 = s0["pin"], s0["act"] & 1, s0["tid"]
        p1, a1, t1 = s1["pin"], s1["act"] & 1, s1["tid"]
        # Rule 0: state 00 & pin0==a0 -> trap t0, state 01
        rule_writes(0, (0 << 12) | (a0 << p0), (0x3 << 12) | (1 << p0),
                    D.pack_tcam_act(upd_state=1, next_state=1, trap_en=1, trap_tid=t0, en=1))
        # Rule 1: state 00 & pin1==a1 -> trap t1, state 10
        rule_writes(1, (0 << 12) | (a1 << p1), (0x3 << 12) | (1 << p1),
                    D.pack_tcam_act(upd_state=1, next_state=2, trap_en=1, trap_tid=t1, en=1))
        # Rule 2: state 01 & pin1==a1 -> trap t1, state 11
        rule_writes(2, (1 << 12) | (a1 << p1), (0x3 << 12) | (1 << p1),
                    D.pack_tcam_act(upd_state=1, next_state=3, trap_en=1, trap_tid=t1, en=1))
        # Rule 3: state 10 & pin0==a0 -> trap t0, state 11
        rule_writes(3, (2 << 12) | (a0 << p0), (0x3 << 12) | (1 << p0),
                    D.pack_tcam_act(upd_state=1, next_state=3, trap_en=1, trap_tid=t0, en=1))

    # Enable TCAM (tcam_en = 1)
    writes.append((D.TCAM_CTRL, 0x0001))
    return writes


# =============================================================================
# Core Per-Lane Dispatcher & Joint 4-Way Group Optimizer
# =============================================================================
def _synth_one_lane(
    task: Any,
    wheel: Sequence[int],
    tid: int,
    *,
    palloc: Dict[str, Any],
    dpll_unit: Optional[int],
    clc_idx: Optional[int],
    allow_tcam: bool,
) -> LaneSynthResult:
    fam, d = task.fam, task.dir
    if fam == "async" and d == "tx":
        return _synth_async_tx(task, wheel, tid)
    if fam == "nrz" and d == "tx":
        return _synth_nrz_tx(task, wheel, tid)
    if fam == "manch" and d == "tx":
        return _synth_manch_tx(task, wheel, tid)
    if fam == "pwm" and d == "tx":
        return _synth_pwm_tx(task, wheel, tid)
    if fam == "ppm" and d == "tx":
        return _synth_ppm_tx(
            task, wheel, tid,
            aux_pin_id=palloc["aux"],
            aux_loopback_clks=palloc["aux_lb"],
        )
    if fam == "sync" and d == "tx":
        return _synth_sync_tx(task, wheel, tid)
    if fam == "sync2" and d == "tx":
        return _synth_sync2_tx(
            task, wheel, tid,
            d0_pin_id=palloc["out"][0],
            d0_loopback_clks=palloc["d0_lb"],
        )
    if fam in ("pwm", "ppm") and d == "rx":
        assert clc_idx is not None
        return _synth_clc_pulse_rx(task, wheel, tid, in_pin_id=palloc["in"][0], clc_idx=clc_idx)
    if fam == "sync" and d == "rx":
        return _synth_sync_rx(task, wheel, tid, in_d0=palloc["in"][0], in_clk=palloc["in"][1])
    if fam == "sync2" and d == "rx":
        return _synth_sync2_rx(
            task, wheel, tid,
            in_d0=palloc["in"][0], in_clk=palloc["in"][1], in_d2=palloc["in"][2],
        )
    if fam == "reply" and d == "both":
        r = _synth_reply_both(
            task, wheel, tid, in_pin_id=palloc["in"][0], dpll_unit=dpll_unit, use_tcam_start=False,
        )
        if (not r.ok) and allow_tcam and dpll_unit is None and palloc["in"][0] <= 5:
            r2 = _synth_reply_both(
                task, wheel, tid, in_pin_id=palloc["in"][0], dpll_unit=None, use_tcam_start=True,
            )
            if r2.margin_ns > r.margin_ns:
                return r2
        return r
    if fam in ("async", "nrz", "manch") and d == "rx":
        if dpll_unit is not None:
            return _synth_dpll_rx(task, wheel, tid, unit=dpll_unit, in_pin_id=palloc["in"][0])
        r = _synth_openloop_minimax_rx(
            task, wheel, tid, in_pin_id=palloc["in"][0], use_tcam_start=False,
        )
        if (not r.ok) and allow_tcam and task.m == 1 and palloc["in"][0] <= 5:
            r2 = _synth_openloop_minimax_rx(
                task, wheel, tid, in_pin_id=palloc["in"][0], use_tcam_start=True,
            )
            if r2.margin_ns > r.margin_ns:
                return r2
        return r
    return LaneSynthResult(False, -1e9, [], 0, 0, 0, 0, 0, detail=f"unsupported_{fam}_{d}")


def _assemble_compiled_protocol(
    name: str,
    tasks: Sequence[Any],
    active_indices: Sequence[int],
    wheel: List[int],
    palloc: Dict[int, Dict[str, Any]],
    lane_results: Dict[int, LaneSynthResult],
) -> Tuple[CompiledProtocol, Dict[int, Dict[str, Any]]]:
    """Package synthesized threads, pinsel, CLCs, DPLLs, and TCAM into a genuine `CompiledProtocol`."""
    threads: Dict[int, CompiledThread] = {}
    pinsel: List[Tuple[int, int, int, int]] = []
    clcs: List[Tuple[int, int, int, int]] = []
    ext_csr_writes: List[Tuple[int, int]] = []
    tcam_specs: List[Dict[str, Any]] = []
    pin_map: Dict[int, Dict[str, Any]] = {}
    dpll_list: List[Dict[str, Any]] = []

    for tid, e_idx in enumerate(active_indices):
        t = tasks[e_idx]
        lr = lane_results[e_idx]
        pa = palloc[e_idx]

        tb = CompiledThread(
            tid=tid,
            role=f"lane{e_idx}_{t.fam}_{t.dir}",
            words32=list(lr.words32),
            words_u16=A.words32_to_u16(lr.words32),
            labels={},
            div=lr.div,
            shift=lr.shift,
            lanecfg=lr.lanecfg,
            lanein0=lr.lanein0,
            lanein1=lr.lanein1,
            start_pc=lr.start_pc,
            trap_pc=lr.trap_pc,
            wheel_period=len(wheel),
            step_clks=len(wheel),
            micro_ops_in=len(lr.words32),
        )
        threads[tid] = tb

        # Output pin crossbar wiring (`pinsel`)
        if t.fam == "ppm" and t.dir == "tx":
            # Lane 1 -> PPM output pin, Lane 0 -> aux loopback pin
            pinsel.append((pa["out"][0], 1, tid, 1))
            pinsel.append((pa["aux"], 1, tid, 0))
        elif t.fam in ("sync", "sync2") and t.dir == "tx":
            # Lane 0 -> d0, Lane 1 -> clk, Lane 2 -> d1 (if sync2)
            pinsel.append((pa["out"][0], 1, tid, 0))
            pinsel.append((pa["out"][1], 1, tid, 1))
            if t.fam == "sync2":
                pinsel.append((pa["out"][2], 1, tid, 2))
        elif t.dir != "rx":
            # Single-wire TX (`async`, `nrz`, `manch`, `pwm`, `reply`): Lane 0 -> out[0]
            pinsel.append((pa["out"][0], 1, tid, 0))

        # Hardware CLC wiring
        if lr.uses_clc and lr.clc_spec is not None:
            cs = lr.clc_spec
            clcs.append((cs["idx"], cs["lut"], cs["in_cfg"], cs["cfg"]))

        # Hardware DPLL CSR writes
        if lr.uses_dpll is not None and lr.dpll_cfg is not None:
            dc = lr.dpll_cfg
            base = D.DPLL0_CTRL if dc["unit"] == 0 else D.DPLL1_CTRL
            ext_csr_writes.extend([
                (base + 0, 0x0000),  # reset first
                (base + 1, dc["step"] & 0xFFFF),
                (base + 2, dc["pins"] & 0xFFFF),
                (base + 0, dc["ctrl"] & 0xFFFF),
            ])
            dpll_list.append(dict(dc))

        # Hardware TCAM one-shot start-sync
        if lr.uses_tcam_start and lr.tcam_spec is not None:
            tcam_specs.append(lr.tcam_spec)

        tx_words = lr.tx_words_fn(t) if lr.tx_words_fn is not None else []
        pin_map[e_idx] = {
            "tid": tid,
            "in": dict(pa["in"]),
            "out": dict(pa["out"]),
            "aux": pa["aux"],
            "tx_words": tx_words,
        }

    if tcam_specs:
        ext_csr_writes.extend(_build_tcam_oneshot_csrs(tcam_specs[:2]))

    cp = CompiledProtocol(
        name=name,
        description="BRAAVOS v0.4.1 fast_parallel_solver compiled 4-way bundle",
        clock_hz=CLOCK_HZ,
        wheel=list(wheel),
        threads=threads,
        pinsel=pinsel,
        clcs=clcs,
        dplls=dpll_list,
        ext_csr_writes=ext_csr_writes,
    )
    return cp, pin_map


def _enumerate_dpll_assignments(tasks: Sequence[Any], active_indices: Sequence[int]) -> List[Dict[int, int]]:
    """Enumerate valid 2x-DPLL assignments prioritizing fast / long eligible RX lanes."""
    elig = [e for e in active_indices if _is_dpll_eligible(tasks[e])]
    if not elig:
        return [{}]
    # Sort eligible lanes by (long burst or fast rate) so best assignments are tried first!
    def dpll_priority(e: int) -> Tuple[int, float]:
        t = tasks[e]
        # Urgent if fast (< 70ns) OR long burst (n >= 20, where open-loop +/-1.5% drift exceeds half-eye!)
        urgent = 0 if (t.T < 70.0 or t.n >= 20) else 1
        return (urgent, t.T)

    elig.sort(key=dpll_priority)
    out: List[Dict[int, int]] = []
    if len(elig) >= 2:
        # Try pairs (up to 6 pairs)
        for i in range(len(elig)):
            for j in range(i + 1, len(elig)):
                out.append({elig[i]: 0, elig[j]: 1})
    # Also try single-DPLL and no-DPLL (sometimes freeing a DPLL or giving a wheel slot works better)
    for e in elig[:2]:
        out.append({e: 0})
    if len(elig) <= 2:
        out.append({})
    return out


@lru_cache(maxsize=8)
def _all_wheels_with_cgs(
    k: int,
    max_len: int = 8,
) -> Tuple[
    Tuple[Tuple[int, ...], ...],
    Tuple[Tuple[Tuple[int, ...], ...], ...],
    Tuple[Dict[Tuple[int, ...], Tuple[int, ...]], ...],
]:
    """Enumerate ALL unique `k`-thread wheels of length `k..max_len` up to cyclic rotation.

    Returns:
      - `wheels`: tuple of all unique canonical wheels (1 for k=1, 77 for k=2, 1119 for k=3, 6620 for k=4)
      - `wh_cgs`: for each wheel `i`, tuple of `k` canonical per-thread gap tuples `cg[tid]`
      - `rep_by_tid`: for each `tid`, dict mapping each unique `cg` to a representative wheel containing it
    """
    if k == 1:
        w = ((0,),)
        cgs = (((1,),),)
        return w, cgs, ({(1,): (0,)},)

    seen: set = set()
    wheels_list: List[Tuple[int, ...]] = []

    def _rec(L: int, cur: Tuple[int, ...], used_mask: int) -> None:
        rem = L - len(cur)
        missing = k - bin(used_mask).count("1")
        if missing > rem:
            return
        if rem == 0:
            canon = min(cur[i:] + cur[:i] for i in range(L))
            if canon not in seen:
                seen.add(canon)
                wheels_list.append(canon)
            return
        for t in range(k):
            if not cur and t != 0:
                continue
            _rec(L, cur + (t,), used_mask | (1 << t))

    for L in range(k, max_len + 1):
        _rec(L, (), 0)

    wheels_list.sort(key=lambda w: (len(w), w))
    wh_cgs_list: List[Tuple[Tuple[int, ...], ...]] = []
    rep_by_tid: List[Dict[Tuple[int, ...], Tuple[int, ...]]] = [{} for _ in range(k)]

    for wh in wheels_list:
        cgs_for_wh: List[Tuple[int, ...]] = []
        for tid in range(k):
            g = _wheel_gaps(wh, tid)
            cg = min(tuple(g[i:] + g[:i]) for i in range(len(g)))
            cgs_for_wh.append(cg)
            if cg not in rep_by_tid[tid]:
                rep_by_tid[tid][cg] = wh
        wh_cgs_list.append(tuple(cgs_for_wh))

    return tuple(wheels_list), tuple(wh_cgs_list), tuple(rep_by_tid)


def _classify_search_status(
    *,
    feasible: bool,
    budget_exhausted: bool,
    early_stopped: bool,
) -> Tuple[str, str]:
    """Return `(termination_reason, optimality_status)` for a completed solver run."""
    if budget_exhausted:
        return ("budget_exhausted", "budget_bounded")
    if not feasible:
        return ("no_feasible_wheel", "infeasible")
    if early_stopped:
        return ("early_stop_margin", "feasible_early_stop")
    return ("exhaustive_complete", "exhaustive_optimal")


def _solve_subset_detailed(
    tasks: Sequence[Any],
    active_indices: Sequence[int],
    *,
    group_name: str = "FastGroup",
    max_wheels: Optional[int] = None,
    exhaustive: bool = False,
    early_stop_margin_ns: float = 10.0,
) -> _SubsetSearchOutcome:
    """Solve one lane subset over canonical `L=k..8` TDM wheels with budget & optimality tracking."""
    max_wheels, exhaustive, early_stop_margin_ns = _validate_search_options(
        max_wheels, exhaustive, early_stop_margin_ns
    )
    k = len(active_indices)
    if k == 0:
        return _SubsetSearchOutcome(
            result=None,
            wheels_examined=0,
            budget_exhausted=False,
            early_stopped=False,
            termination_reason="no_feasible_wheel",
            optimality_status="infeasible",
        )

    # Determine CLC lanes (`pwm_rx`, `ppm_rx`) and DPLL combinations
    clc_lanes = {e for e in active_indices if tasks[e].fam in ("pwm", "ppm") and tasks[e].dir == "rx"}
    clc_map = {e: idx for idx, e in enumerate(sorted(clc_lanes))}
    dpll_combos = _enumerate_dpll_assignments(tasks, active_indices)

    all_wheels, wh_cgs, rep_by_tid = _all_wheels_with_cgs(k, 8)
    lane_cache: Dict[Any, Tuple[bool, float]] = {}

    best_meta: Optional[
        Tuple[Tuple[int, float, float, int], List[int], Dict[int, int], Dict[int, Dict[str, Any]], set]
    ] = None
    wheels_examined = 0
    budget_exhausted = False
    early_stopped = False

    for dpll_idx, dpll_assign in enumerate(dpll_combos):
        if max_wheels is not None and wheels_examined >= max_wheels:
            budget_exhausted = True
            break

        # Potential TCAM candidates: ANY single-frame non-DPLL RX/reply lane (max 2 hardware traps)
        tcam_cands = [
            e for e in active_indices
            if e not in dpll_assign
            and e not in clc_lanes
            and (
                (tasks[e].fam in ("async", "nrz", "manch") and tasks[e].dir == "rx" and tasks[e].m == 1)
                or (tasks[e].fam == "reply" and tasks[e].dir == "both")
            )
        ]
        tcam_cands.sort(key=lambda e: tasks[e].feat)
        tcam_set = set(tcam_cands[:2])

        palloc = _allocate_group_pins(tasks, active_indices, clc_lanes=clc_lanes, tcam_lanes=tcam_set)
        if palloc is None:
            tcam_set = set()
            palloc = _allocate_group_pins(tasks, active_indices, clc_lanes=clc_lanes, tcam_lanes=set())
            if palloc is None:
                continue

        remaining = None if max_wheels is None else (max_wheels - wheels_examined)
        scan_count = len(all_wheels) if remaining is None else min(len(all_wheels), remaining)
        if scan_count <= 0:
            budget_exhausted = True
            break

        # Stage 1: Precompute only the unique canonical gap tuples needed for the wheels within budget
        if scan_count == len(all_wheels):
            needed_cgs_by_tid: Optional[List[set]] = None
        else:
            needed_cgs_by_tid = [set() for _ in range(k)]
            for wh_idx in range(scan_count):
                cgs = wh_cgs[wh_idx]
                for tid in range(k):
                    needed_cgs_by_tid[tid].add(cgs[tid])

        score_tables: List[Dict[Tuple[int, ...], Tuple[bool, float]]] = []
        for tid, e_idx in enumerate(active_indices):
            allow_tcam = (e_idx in tcam_set)
            pa = palloc[e_idx]
            dpll_u = dpll_assign.get(e_idx)
            clc_i = clc_map.get(e_idx)
            pa_key = (
                tuple(sorted(pa["in"].items())),
                pa["aux"],
                pa["aux_lb"],
                pa["out"].get(0),
                pa["d0_lb"],
            )
            tbl: Dict[Tuple[int, ...], Tuple[bool, float]] = {}
            cg_items = (
                rep_by_tid[tid].items()
                if needed_cgs_by_tid is None
                else ((cg, rep_by_tid[tid][cg]) for cg in needed_cgs_by_tid[tid])
            )
            for cg, rep_wh in cg_items:
                ckey = (e_idx, cg, dpll_u, clc_i, allow_tcam, pa_key)
                res_pair = lane_cache.get(ckey)
                if res_pair is None:
                    lr = _synth_one_lane(
                        tasks[e_idx], rep_wh, tid,
                        palloc=pa,
                        dpll_unit=dpll_u,
                        clc_idx=clc_i,
                        allow_tcam=allow_tcam,
                    )
                    res_pair = (lr.ok, lr.margin_ns)
                    lane_cache[ckey] = res_pair
                tbl[cg] = res_pair
            score_tables.append(tbl)

        # Stage 2: O(1)-per-wheel scan over canonical `k..8` wheels up to remaining budget
        for wh_idx in range(scan_count):
            wh = all_wheels[wh_idx]
            cgs = wh_cgs[wh_idx]
            wheels_examined += 1
            n_ok = 0
            min_ok_m = 1e9
            sum_ok_m = 0.0
            max_all_m = -1e9
            sum_all_m = 0.0
            for tid in range(k):
                ok_t, m_t = score_tables[tid][cgs[tid]]
                if ok_t:
                    n_ok += 1
                    if m_t < min_ok_m:
                        min_ok_m = m_t
                    sum_ok_m += (40.0 if m_t > 40.0 else m_t)
                if m_t > max_all_m:
                    max_all_m = m_t
                sum_all_m += (-200.0 if m_t < -200.0 else m_t)

            if n_ok > 0:
                min_m = min_ok_m
                sum_m = sum_ok_m
            else:
                min_m = max_all_m
                sum_m = sum_all_m

            sc = (n_ok, round(min_m, 2), round(sum_m, 2), -len(wh))
            if best_meta is None or sc > best_meta[0]:
                best_meta = (sc, list(wh), dpll_assign, palloc, tcam_set)

        if scan_count < len(all_wheels):
            budget_exhausted = True
            break

        # Early stop across remaining DPLL combos only when not exhaustive and all k lanes clear margin
        has_more_dpll = (dpll_idx + 1) < len(dpll_combos)
        if (
            not exhaustive
            and has_more_dpll
            and best_meta is not None
            and best_meta[0][0] == k
            and best_meta[0][1] >= early_stop_margin_ns
        ):
            early_stopped = True
            break

        if max_wheels is not None and wheels_examined >= max_wheels and has_more_dpll:
            budget_exhausted = True
            break

    if best_meta is None:
        term_reason, opt_status = _classify_search_status(
            feasible=False,
            budget_exhausted=budget_exhausted,
            early_stopped=early_stopped,
        )
        return _SubsetSearchOutcome(
            result=None,
            wheels_examined=wheels_examined,
            budget_exhausted=budget_exhausted,
            early_stopped=early_stopped,
            termination_reason=term_reason,
            optimality_status=opt_status,
        )

    # Stage 3: Exact re-synthesis on the winning `best_wh` (guarantees exact `aligned_ph` & zero rotation mismatch!)
    _sc, best_wh, best_dpll, best_palloc, best_tcam_set = best_meta
    best_lres: Dict[int, LaneSynthResult] = {}
    tcam_used_cnt = 0
    for tid, e_idx in enumerate(active_indices):
        allow_tcam = (e_idx in best_tcam_set) and (tcam_used_cnt < 2)
        lr = _synth_one_lane(
            tasks[e_idx], best_wh, tid,
            palloc=best_palloc[e_idx],
            dpll_unit=best_dpll.get(e_idx),
            clc_idx=clc_map.get(e_idx),
            allow_tcam=allow_tcam,
        )
        if lr.uses_tcam_start:
            tcam_used_cnt += 1
        best_lres[e_idx] = lr

    n_ok = sum(1 for lr in best_lres.values() if lr.ok)
    if n_ok > 0:
        min_m = min(lr.margin_ns for lr in best_lres.values() if lr.ok)
        sum_m = sum(min(40.0, lr.margin_ns) for lr in best_lres.values() if lr.ok)
    else:
        min_m = max(lr.margin_ns for lr in best_lres.values())
        sum_m = sum(max(-200.0, lr.margin_ns) for lr in best_lres.values())

    term_reason, opt_status = _classify_search_status(
        feasible=(n_ok > 0),
        budget_exhausted=budget_exhausted,
        early_stopped=early_stopped,
    )
    cp, pin_map = _assemble_compiled_protocol(group_name, tasks, active_indices, best_wh, best_palloc, best_lres)
    res_tuple = SubsetSolveResult(
        n_ok,
        min_m,
        sum_m,
        cp,
        pin_map,
        best_lres,
        wheels_examined=wheels_examined,
        budget_exhausted=budget_exhausted,
        early_stopped=early_stopped,
        termination_reason=term_reason,
        optimality_status=opt_status,
    )
    return _SubsetSearchOutcome(
        result=res_tuple,
        wheels_examined=wheels_examined,
        budget_exhausted=budget_exhausted,
        early_stopped=early_stopped,
        termination_reason=term_reason,
        optimality_status=opt_status,
    )


def solve_subset(
    tasks: Sequence[Any],
    active_indices: Sequence[int],
    *,
    group_name: str = "FastGroup",
    max_wheels: Optional[int] = None,
    exhaustive: bool = False,
    early_stop_margin_ns: float = 10.0,
) -> Optional[SubsetSolveResult]:
    """`(wheel, DPLL, CLC, TCAM, VLIW)` solver over canonical `L=k..8` TDM wheels.

    Parameters:
      - `max_wheels`: `None` (unlimited) or positive `int >= 1` capping wheels examined.
      - `exhaustive`: when `False` (default), stops exploring remaining DPLL assignments once
        all `k` lanes pass with `min_margin >= early_stop_margin_ns`; when `True`, evaluates
        every DPLL assignment and wheel within budget for exhaustive optimality.
      - `early_stop_margin_ns`: margin threshold for bounded feasibility early stop (default 10.0 ns).
    """
    return _solve_subset_detailed(
        tasks,
        active_indices,
        group_name=group_name,
        max_wheels=max_wheels,
        exhaustive=exhaustive,
        early_stop_margin_ns=early_stop_margin_ns,
    ).result


def solve_fast_parallel_group(
    tasks: Sequence[Any],
    *,
    group_name: str = "FastGroup",
    max_wheels: Optional[int] = None,
    exhaustive: bool = False,
    early_stop_margin_ns: float = 10.0,
) -> GroupSolveResult:
    """Solve a 4-lane mixed group jointly (preferring 4/4 all-pass; falling back to the
    largest feasible concurrent subset when 1+ lanes hit 60 MHz silicon physics limits).

    Enforces `max_wheels` (when not `None`) across the full, solo, and fallback subset
    searches and reports `wheels_examined`, `budget_exhausted`, `termination_reason`,
    and `optimality_status` on the returned `GroupSolveResult`.
    """
    max_wheels, exhaustive, early_stop_margin_ns = _validate_search_options(
        max_wheels, exhaustive, early_stop_margin_ns
    )
    n_all = len(tasks)
    if n_all == 0:
        return GroupSolveResult(
            whole_group_solved=False,
            active_indices=[],
            predicted_pass_indices=[],
            compiled=None,
            pin_map={},
            wheel=[],
            strategies={},
            margins_ns={},
            dpll_used={},
            clc_used={},
            tcam_used=[],
            wheels_examined=0,
            budget_exhausted=False,
            termination_reason="no_feasible_wheel",
            optimality_status="infeasible",
        )

    all_idx = list(range(n_all))
    total_wheels_examined = 0
    any_budget_exhausted = False
    any_early_stopped = False

    def _remaining() -> Optional[int]:
        if max_wheels is None:
            return None
        return max(0, max_wheels - total_wheels_examined)

    def _rank(cand: Tuple[int, float, float, Any, Any, Any], active: Sequence[int]) -> Tuple[int, int, float, float]:
        n_ok, min_m, sum_m = cand[0], cand[1], cand[2]
        all_clean = 1 if (n_ok == len(active) and n_ok > 0) else 0
        return (n_ok, all_clean, round(min_m, 2), round(sum_m, 2))

    # 1. Always attempt full concurrent solve first!
    full_out = _solve_subset_detailed(
        tasks,
        all_idx,
        group_name=group_name,
        max_wheels=_remaining(),
        exhaustive=exhaustive,
        early_stop_margin_ns=early_stop_margin_ns,
    )
    total_wheels_examined += full_out.wheels_examined
    any_budget_exhausted = any_budget_exhausted or full_out.budget_exhausted
    any_early_stopped = any_early_stopped or full_out.early_stopped

    full = full_out.result
    if full is not None and full[0] == n_all:
        _n_ok, _min_m, _sum_m, cp, pin_map, lres = full
        return _package_group_result(
            True,
            all_idx,
            cp,
            pin_map,
            lres,
            wheels_examined=total_wheels_examined,
            budget_exhausted=full_out.budget_exhausted,
            termination_reason=full_out.termination_reason,
            optimality_status=full_out.optimality_status,
        )

    # 2. If full group cannot pass all lanes simultaneously, test each lane solo to identify
    #    physically impossible lanes (e.g. < 25 ns non-CLC TX/RX), then search concurrent subsets
    #    of size n_all-1..1 so feasible siblings get tighter TDM wheels without dead/failing lanes!
    best_cand: Optional[SubsetSolveResult] = full if (full is not None and full[0] > 0) else None
    best_active = list(all_idx) if best_cand is not None else []

    def _consider(sub: Optional[SubsetSolveResult], active: List[int]) -> None:
        nonlocal best_cand, best_active
        if sub is None or sub[0] <= 0:
            return
        if best_cand is None or _rank(sub, active) > _rank(best_cand, best_active):
            best_cand = sub
            best_active = list(active)

    # Check solo feasibility of each lane (respecting remaining wheel budget)
    solo_ok: List[int] = []
    for e in all_idx:
        rem = _remaining()
        if rem is not None and rem <= 0:
            any_budget_exhausted = True
            break
        s_out = _solve_subset_detailed(
            tasks,
            [e],
            group_name=f"{group_name}_s{e}",
            max_wheels=rem,
            exhaustive=exhaustive,
            early_stop_margin_ns=early_stop_margin_ns,
        )
        total_wheels_examined += s_out.wheels_examined
        any_budget_exhausted = any_budget_exhausted or s_out.budget_exhausted
        if s_out.result is not None and s_out.result[0] == 1:
            solo_ok.append(e)

    from itertools import combinations

    if solo_ok and not (max_wheels is not None and total_wheels_examined >= max_wheels):
        max_sz = min(len(solo_ok), n_all - 1)
        budget_hit = False
        for sz in range(max_sz, 0, -1):
            # Stop searching smaller sizes once we already have a clean all-ok solution of size >= sz!
            if best_cand is not None and best_cand[0] == len(best_active) and best_cand[0] >= sz:
                break
            for comb in combinations(solo_ok, sz):
                rem = _remaining()
                if rem is not None and rem <= 0:
                    any_budget_exhausted = True
                    budget_hit = True
                    break
                sub_out = _solve_subset_detailed(
                    tasks,
                    list(comb),
                    group_name=f"{group_name}_c{sz}",
                    max_wheels=rem,
                    exhaustive=exhaustive,
                    early_stop_margin_ns=early_stop_margin_ns,
                )
                total_wheels_examined += sub_out.wheels_examined
                any_budget_exhausted = any_budget_exhausted or sub_out.budget_exhausted
                any_early_stopped = any_early_stopped or sub_out.early_stopped
                _consider(sub_out.result, list(comb))
                if sub_out.budget_exhausted:
                    budget_hit = True
                    break
            if budget_hit:
                break

    if best_cand is None or best_cand[0] <= 0:
        term_reason, opt_status = _classify_search_status(
            feasible=False,
            budget_exhausted=any_budget_exhausted,
            early_stopped=any_early_stopped,
        )
        return GroupSolveResult(
            whole_group_solved=False,
            active_indices=[],
            predicted_pass_indices=[],
            compiled=None,
            pin_map={},
            wheel=[],
            strategies={},
            margins_ns={},
            dpll_used={},
            clc_used={},
            tcam_used=[],
            wheels_examined=total_wheels_examined,
            budget_exhausted=any_budget_exhausted,
            termination_reason=term_reason,
            optimality_status=opt_status,
        )

    _n_ok, _min_m, _sum_m, cp, pin_map, lres = best_cand
    term_reason, opt_status = _classify_search_status(
        feasible=True,
        budget_exhausted=any_budget_exhausted,
        early_stopped=any_early_stopped,
    )
    return _package_group_result(
        len(best_active) == n_all and _n_ok == n_all,
        best_active,
        cp,
        pin_map,
        lres,
        wheels_examined=total_wheels_examined,
        budget_exhausted=any_budget_exhausted,
        termination_reason=term_reason,
        optimality_status=opt_status,
    )


def _package_group_result(
    whole_solved: bool,
    active_indices: List[int],
    cp: CompiledProtocol,
    pin_map: Dict[int, Dict[str, Any]],
    lres: Dict[int, LaneSynthResult],
    *,
    wheels_examined: int = 0,
    budget_exhausted: bool = False,
    termination_reason: str = "exhaustive_complete",
    optimality_status: str = "exhaustive_optimal",
) -> GroupSolveResult:
    pred_pass = [e for e in active_indices if lres[e].ok]
    strategies = {e: lres[e].strategy for e in active_indices}
    margins = {e: round(lres[e].margin_ns, 2) for e in active_indices}
    dpll_used = {e: lres[e].uses_dpll for e in active_indices if lres[e].uses_dpll is not None}
    clc_used = {
        e: lres[e].clc_spec["idx"]
        for e in active_indices
        if lres[e].uses_clc and lres[e].clc_spec is not None
    }
    tcam_used = [e for e in active_indices if lres[e].uses_tcam_start]
    details = {e: lres[e].detail for e in active_indices if lres[e].detail}
    return GroupSolveResult(
        whole_group_solved=whole_solved,
        active_indices=active_indices,
        predicted_pass_indices=pred_pass,
        compiled=cp,
        pin_map=pin_map,
        wheel=list(cp.wheel),
        strategies=strategies,
        margins_ns=margins,
        dpll_used=dpll_used,
        clc_used=clc_used,
        tcam_used=tcam_used,
        details=details,
        wheels_examined=wheels_examined,
        budget_exhausted=budget_exhausted,
        termination_reason=termination_reason,
        optimality_status=optimality_status,
    )


find_wait60_phase_aligner = _find_wait60_phase_aligner

__all__ = [
    "GroupSolveResult",
    "LaneSynthResult",
    "SubsetSolveResult",
    "find_wait60_phase_aligner",
    "solve_fast_parallel_group",
    "solve_subset",
]
