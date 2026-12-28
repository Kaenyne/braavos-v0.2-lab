"""
BRAAVOS v0.2 VLIW Protocol Compiler — Pass 4: Delay-Slot Scheduler & Static Timing/Safety Verifier.

Computes exact cycle counts of every path inside `at_rate` regions using the
exact BRAAVOS v0.2 hardware pipeline timing law:
    cycles(bundle) = wheel_period * (1 + div + bundle.dly)

Statically pads under-budget paths (inserting exact `dly` fields or `nop`s), and
statically rejects programs that:
  - Exceed any `at_rate` cycle budget (reporting exact overshoot in cycles and ns),
  - Exceed the 128-word per-thread code SRAM limit,
  - Exceed 4 Pin-CLC / 6 TCAM / 4 thread hardware limits,
  - Violate open-drain pin electrical safety.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
import sys
from typing import Dict, List, Optional, Sequence, Tuple

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_SW_DIR = os.path.join(os.path.dirname(_COMPILER_DIR), "sw")
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402

from .errors import PinSafetyError, ResourceError, TimingError
from .ir import ProtocolIR, RateRegionInfo, ThreadIR
from .scheduler import ScheduledItem, ScheduledThread, VliwBundle, wheel_gap_stats


@dataclass(frozen=True)
class TimingReportEntry:
    """Static timing verification result for one `at_rate` region."""

    tid: int
    thread_name: str
    region_id: int
    target_desc: str
    target_hz: float
    target_ns: float
    target_cycles: float
    achieved_cycles: int
    achieved_ns: float
    achieved_hz: float
    error_ns: float
    error_pct: float
    status: str = "PASS"
    d_min: int = 0
    d_max: int = 0
    min_path_cycles: int = 0
    worst_case_cycles: int = 0
    edge_max_ns: float = 0.0
    wheel_jitter_ns: float = 0.0
    two_sided_ok: bool = True


def worst_slots_cycles(gaps: Sequence[int], num_slots: int) -> int:
    """Exact worst-case clock span of `num_slots` consecutive thread slots on circular wheel `gaps`.

    For a single slot (`num_slots == 1`), returns `d_max = max(gaps)`.
    For a uniform wheel (`d_min == d_max == d`), returns `num_slots * d`.
    """
    if num_slots <= 0:
        return 0
    w = len(gaps)
    if w == 0:
        return 0
    wheel_len = sum(gaps)
    full_laps, rem = divmod(num_slots, w)
    best_rem = 0
    if rem > 0:
        for start in range(w):
            span = sum(gaps[(start + k) % w] for k in range(rem))
            if span > best_rem:
                best_rem = span
    return full_laps * wheel_len + best_rem

def best_slots_cycles(gaps: Sequence[int], num_slots: int) -> int:
    """Exact best-case (minimum) clock span of `num_slots` consecutive thread slots on circular wheel `gaps`.

    Dual of `worst_slots_cycles`:
      - For a single slot (`num_slots == 1`), returns `d_min = min(gaps)`.
      - For a uniform wheel (`d_min == d_max == d`), returns `num_slots * d`.
    """
    if num_slots <= 0:
        return 0
    w = len(gaps)
    if w == 0:
        return 0
    wheel_len = sum(gaps)
    full_laps, rem = divmod(num_slots, w)
    best_rem = 0
    if rem > 0:
        best_rem = min(
            sum(gaps[(start + k) % w] for k in range(rem))
            for start in range(w)
        )
    return full_laps * wheel_len + best_rem


def _is_rpt_1inst_flush(
    b: VliwBundle,
    div: int,
    eff_d_min: int,
    *,
    rpt_x_val: Optional[int] = None,
    conservative_dyn: bool = True,
) -> bool:
    """Return True iff RTL `ex_rpt_1inst_flush` can fire on `b` (barrel_core.v:725-726,749-754).

    In BRAAVOS v0.2 RTL, when `FLOW_RPT` has `body_len == 1` (`imm[9:7] == 0`) and `count > 1`
    (`ex_rpt_en_init`), executing on `div == 0` with a consecutive thread slot (`d_min == 1`)
    speculatively fetches `ex_pc + 1` into ID one clock before `FLOW_RPT` commits in EX,
    triggering `ex_rpt_1inst_flush` (`ex_flush_same = 1`, redirecting to `ex_pc + 1`).
    """
    if eff_d_min != 1 or div != 0 or b.flow != "FLOW_RPT" or not isinstance(b.imm, int):
        return False
    body_len = ((b.imm >> 7) & 0x7) + 1
    if body_len != 1:
        return False
    raw_count = b.imm & 0x7F
    if raw_count != 0:
        return raw_count > 1
    if rpt_x_val is not None:
        return rpt_x_val > 1
    return conservative_dyn


def _phase_flush_slots(
    gaps: Sequence[int],
    phi: int,
    div: int,
    *,
    is_rpt_1inst: bool = False,
) -> int:
    """Exact RTL flush-slot penalty when an instruction fetches at wheel phase `phi` of `gaps`.

    In `braavos_v02_barrel_core.v`:
      - Instruction fetched at `t_IF` commits in EX at `t_IF + 2`.
      - Next two thread slots occur at `c1 = gaps[phi]` and `c2 = c1 + gaps[(phi + 1) % w]`.
      - `is_rpt_1inst` (`div == 0`, 1-inst `FLOW_RPT`, `count > 1`): flushes iff `c1 == 1`,
        wasting each subsequent thread slot at offset `< 3`.
      - `div == 0` branch/delay flush: wastes every thread slot at offset `< 3`.
      - `div > 0` branch/delay flush: `if_killed_by_ex` gates one divider decrement iff
        the thread has a slot at offset `== 2` (`c1 == 2` or `c2 == 2`).
    """
    w = len(gaps)
    c1 = gaps[phi]
    c2 = c1 + gaps[(phi + 1) % w]
    if is_rpt_1inst:
        if div == 0 and c1 == 1:
            return (1 if c1 < 3 else 0) + (1 if c2 < 3 else 0)
        return 0
    if div == 0:
        return (1 if c1 < 3 else 0) + (1 if c2 < 3 else 0)
    return 1 if (c1 == 2 or c2 == 2) else 0


def _wheel_min_flush_slots(
    gaps: Sequence[int],
    div: int,
    *,
    is_rpt_1inst: bool = False,
) -> int:
    """Exact minimum flush-slot penalty across all wheel phases of circular `gaps`."""
    if not gaps:
        return 0
    return min(
        _phase_flush_slots(gaps, k, div, is_rpt_1inst=is_rpt_1inst)
        for k in range(len(gaps))
    )


def _wheel_max_flush_slots(
    gaps: Sequence[int],
    div: int,
    *,
    is_rpt_1inst: bool = False,
) -> int:
    """Exact maximum flush-slot penalty across all wheel phases of circular `gaps`.

    Dual of `_wheel_min_flush_slots`: returns 0 on non-uniform wheels with `div > 0`
    when no phase places a thread slot at clock offset `+2` (e.g., `gaps = [1, 5]`).
    """
    if not gaps:
        return 0
    return max(
        _phase_flush_slots(gaps, k, div, is_rpt_1inst=is_rpt_1inst)
        for k in range(len(gaps))
    )


def _bundle_slots(
    b: VliwBundle,
    wheel_d: int,
    div: int,
    *,
    branch_taken: bool = True,
    d_min: Optional[int] = None,
    gaps: Optional[Sequence[int]] = None,
    rpt_x_val: Optional[int] = None,
) -> int:
    """Exact BRAAVOS v0.2 RTL thread-slot count for one VLIW bundle (including d_min < 3 flush)."""
    eff_d_min = wheel_d if d_min is None else d_min
    slots = 1 + div + b.dly
    br_or_dly_flush = (b.is_branch() and branch_taken) or (b.dly != 0)
    rpt_flush = _is_rpt_1inst_flush(b, div, eff_d_min, rpt_x_val=rpt_x_val, conservative_dyn=True)
    flushes = br_or_dly_flush or rpt_flush
    if eff_d_min < 3 and flushes:
        if gaps:
            slots += _wheel_max_flush_slots(
                gaps, div, is_rpt_1inst=(not br_or_dly_flush and rpt_flush)
            )
        elif div == 0:
            # Next fetch occurs on first thread slot at or after clk 3 (RTL lines 702-718)
            slots += ((3 - eff_d_min) + eff_d_min - 1) // eff_d_min
        else:
            # On d_min < 3 with div > 0, ex_flush_same asserts if_killed_by_ex on the
            # same thread's slot at t=2, gating one t_div_cnt decrement (+1 thread slot = +wheel_d clks).
            slots += 1
    return slots


def _bundle_min_slots(
    b: VliwBundle,
    wheel_d: int,
    div: int,
    *,
    branch_taken: bool = True,
    d_min: Optional[int] = None,
    gaps: Optional[Sequence[int]] = None,
    rpt_x_val: Optional[int] = None,
) -> int:
    """Exact minimum BRAAVOS v0.2 RTL thread-slot count for one VLIW bundle across wheel phases."""
    eff_d_min = wheel_d if d_min is None else d_min
    slots = 1 + div + b.dly
    br_or_dly_flush = (b.is_branch() and branch_taken) or (b.dly != 0)
    rpt_flush = _is_rpt_1inst_flush(b, div, eff_d_min, rpt_x_val=rpt_x_val, conservative_dyn=False)
    if not (br_or_dly_flush or rpt_flush):
        return slots
    if gaps:
        slots += _wheel_min_flush_slots(gaps, div, is_rpt_1inst=(not br_or_dly_flush and rpt_flush))
    elif eff_d_min < 3:
        if div == 0:
            slots += ((3 - eff_d_min) + eff_d_min - 1) // eff_d_min
        else:
            slots += 1
    return slots


def _bundle_cycles(
    b: VliwBundle,
    wheel_d: int,
    div: int,
    *,
    branch_taken: bool = True,
    d_min: Optional[int] = None,
    gaps: Optional[Sequence[int]] = None,
    rpt_x_val: Optional[int] = None,
) -> int:
    """Exact BRAAVOS v0.2 RTL execution cycles for one VLIW bundle (L6 exact d_min < 3 model).

    Models both `div == 0` speculative IF/ID pipeline flushes (including `ex_rpt_1inst_flush`
    on `d_min == 1` 1-instruction `FLOW_RPT` headers) and `div > 0` `if_killed_by_ex`
    single-slot divider-decrement stalls (`+wheel_d` clocks on `[0,0,0,0]` or `[0,1,0,2]`).
    """
    return _bundle_slots(
        b,
        wheel_d,
        div,
        branch_taken=branch_taken,
        d_min=d_min,
        gaps=gaps,
        rpt_x_val=rpt_x_val,
    ) * wheel_d


_PhaseCell = Optional[Tuple[int, int]]
_PhaseMat = List[List[_PhaseCell]]


def _phase_step_bundle(
    gaps: Sequence[int],
    wheel_len: int,
    b: VliwBundle,
    div: int,
    *,
    branch_taken: bool,
    rpt_x_val: Optional[int] = None,
    conservative_dyn: bool = True,
) -> List[Tuple[int, int, int]]:
    """Exact phase transition `(phi_next, clks, slots)` for `b` from every wheel phase `phi`."""
    w = len(gaps)
    out: List[Tuple[int, int, int]] = []
    br_or_dly = (b.is_branch() and branch_taken) or (b.dly != 0)
    for phi in range(w):
        rpt_1inst = _is_rpt_1inst_flush(
            b, div, gaps[phi], rpt_x_val=rpt_x_val, conservative_dyn=conservative_dyn
        )
        if br_or_dly or rpt_1inst:
            extra = _phase_flush_slots(
                gaps, phi, div, is_rpt_1inst=(not br_or_dly and rpt_1inst)
            )
        else:
            extra = 0
        slots = 1 + div + b.dly + extra
        full, rem = divmod(slots, w)
        clks = full * wheel_len + sum(gaps[(phi + k) % w] for k in range(rem))
        out.append(((phi + slots) % w, clks, slots))
    return out


def _phase_mat_identity(w: int) -> _PhaseMat:
    mat: _PhaseMat = [[None] * w for _ in range(w)]
    for p in range(w):
        mat[p][p] = (0, 0)
    return mat


def _phase_mat_from_trans(trans: Sequence[Tuple[int, int, int]]) -> _PhaseMat:
    w = len(trans)
    mat: _PhaseMat = [[None] * w for _ in range(w)]
    for p, (p_next, clks, slots) in enumerate(trans):
        mat[p][p_next] = (clks, slots)
    return mat


def _phase_mat_merge(dst: _PhaseMat, src: _PhaseMat, *, is_max: bool) -> None:
    w = len(dst)
    for i in range(w):
        di = dst[i]
        si = src[i]
        for j in range(w):
            sc = si[j]
            if sc is None:
                continue
            dc = di[j]
            if dc is None:
                di[j] = sc
            elif is_max:
                di[j] = (max(dc[0], sc[0]), max(dc[1], sc[1]))
            else:
                di[j] = (min(dc[0], sc[0]), min(dc[1], sc[1]))


def _phase_mat_compose(a: _PhaseMat, b: _PhaseMat, *, is_max: bool) -> _PhaseMat:
    w = len(a)
    out: _PhaseMat = [[None] * w for _ in range(w)]
    for i in range(w):
        ai = a[i]
        oi = out[i]
        for k in range(w):
            ak = ai[k]
            if ak is None:
                continue
            bk = b[k]
            ac, as_ = ak
            for j in range(w):
                bj = bk[j]
                if bj is None:
                    continue
                cand = (ac + bj[0], as_ + bj[1])
                cur = oi[j]
                if cur is None:
                    oi[j] = cand
                elif is_max:
                    oi[j] = (max(cur[0], cand[0]), max(cur[1], cand[1]))
                else:
                    oi[j] = (min(cur[0], cand[0]), min(cur[1], cand[1]))
    return out


def _phase_mat_pow(base: _PhaseMat, count: int, *, is_max: bool) -> _PhaseMat:
    w = len(base)
    res = _phase_mat_identity(w)
    cur = base
    k = count
    while k > 0:
        if k & 1:
            res = _phase_mat_compose(res, cur, is_max=is_max)
        cur = _phase_mat_compose(cur, cur, is_max=is_max)
        k >>= 1
    return res


def _phase_dag_matrices(
    sub_items: List[ScheduledItem],
    gaps: Sequence[int],
    div: int,
) -> Tuple[_PhaseMat, _PhaseMat]:
    """Compute exact `(mat_min, mat_max)` wheel-phase transition matrices over an `at_rate` CFG."""
    w = len(gaps)
    n = len(sub_items)
    if n == 0:
        ident = _phase_mat_identity(w)
        return ident, _phase_mat_identity(w)
    wheel_len = sum(gaps)

    lbl_pos: Dict[str, int] = {}
    for idx, it in enumerate(sub_items):
        if it.kind == "label" and it.label is not None:
            lbl_pos[it.label] = idx

    const_reg_at: List[Dict[str, int]] = []
    cur_reg: Dict[str, int] = {}
    for it in sub_items:
        const_reg_at.append(dict(cur_reg))
        if it.kind == "bundle" and it.bundle is not None:
            b = it.bundle
            if b.flow == "FLOW_SET_X" and isinstance(b.imm, int):
                cur_reg["X"] = b.imm
            elif b.flow == "FLOW_SET_Y" and isinstance(b.imm, int):
                cur_reg["Y"] = b.imm
            elif b.flow == "FLOW_JNZ_X" and "X" in cur_reg:
                del cur_reg["X"]
            elif b.flow == "FLOW_JNZ_Y" and "Y" in cur_reg:
                del cur_reg["Y"]

    loop_collapse: Dict[int, Tuple[int, _PhaseMat, _PhaseMat]] = {}
    for idx, it in enumerate(sub_items):
        if it.kind != "bundle" or it.bundle is None:
            continue
        b = it.bundle
        if b.flow in ("FLOW_JNZ_X", "FLOW_JNZ_Y") and isinstance(b.imm, str) and b.imm in lbl_pos:
            reg = "X" if b.flow == "FLOW_JNZ_X" else "Y"
            t_idx = lbl_pos[b.imm]
            if t_idx <= idx and reg in const_reg_at[idx]:
                iters_taken = const_reg_at[idx][reg]
                m_taken = _phase_mat_from_trans(
                    _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=True)
                )
                m_fall = _phase_mat_from_trans(
                    _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=False)
                )
                inner = sub_items[t_idx:idx]
                inner_bundles = [x for x in inner if x.kind == "bundle" and x.bundle is not None]
                if not inner_bundles:
                    m_loop_max = _phase_mat_compose(
                        _phase_mat_pow(m_taken, iters_taken, is_max=True), m_fall, is_max=True
                    )
                    m_loop_min = _phase_mat_compose(
                        _phase_mat_pow(m_taken, iters_taken, is_max=False), m_fall, is_max=False
                    )
                else:
                    body_min, body_max = _phase_dag_matrices(inner, gaps, div)
                    iter_max = _phase_mat_compose(body_max, m_taken, is_max=True)
                    iter_min = _phase_mat_compose(body_min, m_taken, is_max=False)
                    m_loop_max = _phase_mat_compose(
                        _phase_mat_pow(iter_max, iters_taken, is_max=True),
                        _phase_mat_compose(body_max, m_fall, is_max=True),
                        is_max=True,
                    )
                    m_loop_min = _phase_mat_compose(
                        _phase_mat_pow(iter_min, iters_taken, is_max=False),
                        _phase_mat_compose(body_min, m_fall, is_max=False),
                        is_max=False,
                    )
                loop_collapse[t_idx] = (idx + 1, m_loop_min, m_loop_max)

    last_bundle_idx = -1
    for idx in range(n - 1, -1, -1):
        if sub_items[idx].kind == "bundle" and sub_items[idx].bundle is not None:
            last_bundle_idx = idx
            break

    edges: List[List[Tuple[int, _PhaseMat, _PhaseMat, bool]]] = [[] for _ in range(n)]
    ident = _phase_mat_identity(w)
    for i in range(n):
        if i in loop_collapse:
            nxt, m_min, m_max = loop_collapse[i]
            edges[i].append((nxt, m_min, m_max, False))
            continue

        it = sub_items[i]
        if it.kind != "bundle" or it.bundle is None:
            edges[i].append((i + 1, ident, ident, False))
            continue

        b = it.bundle
        if b.flow == "FLOW_RPT" and isinstance(b.imm, int):
            rpt_x = const_reg_at[i].get("X")
            m_hdr_max = _phase_mat_from_trans(
                _phase_step_bundle(
                    gaps, wheel_len, b, div, branch_taken=False, rpt_x_val=rpt_x, conservative_dyn=True
                )
            )
            m_hdr_min = _phase_mat_from_trans(
                _phase_step_bundle(
                    gaps, wheel_len, b, div, branch_taken=False, rpt_x_val=rpt_x, conservative_dyn=False
                )
            )
            body_len = ((b.imm >> 7) & 0x7) + 1
            raw_count = b.imm & 0x7F
            count = raw_count if raw_count != 0 else max(1, const_reg_at[i].get("X", 1))
            m_body = _phase_mat_identity(w)
            found = 0
            j = i + 1
            while j < n and found < body_len:
                if sub_items[j].kind == "bundle" and sub_items[j].bundle is not None:
                    bb = sub_items[j].bundle
                    m_bb = _phase_mat_from_trans(
                        _phase_step_bundle(gaps, wheel_len, bb, div, branch_taken=False)
                    )
                    m_body = _phase_mat_compose(m_body, m_bb, is_max=True)
                    found += 1
                j += 1
            m_rep = _phase_mat_pow(m_body, count, is_max=True)
            m_tot_max = _phase_mat_compose(m_hdr_max, m_rep, is_max=True)
            m_tot_min = _phase_mat_compose(m_hdr_min, m_rep, is_max=False)
            edges[i].append((j, m_tot_min, m_tot_max, False))
        elif b.flow == "FLOW_JMP":
            m_t = _phase_mat_from_trans(
                _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=True)
            )
            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                edges[i].append((lbl_pos[b.imm], m_t, m_t, False))
            else:
                edges[i].append((n, m_t, m_t, False))
        elif b.flow == "FLOW_HALT":
            m_t = _phase_mat_from_trans(
                _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=True)
            )
            edges[i].append((n, m_t, m_t, False))
        elif b.flow in ("FLOW_JPIN", "FLOW_JFLAG", "FLOW_JNZ_X", "FLOW_JNZ_Y"):
            m_fall = _phase_mat_from_trans(
                _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=False)
            )
            m_taken = _phase_mat_from_trans(
                _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=True)
            )
            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                edges[i].append((i + 1, m_fall, m_fall, False))
                edges[i].append((lbl_pos[b.imm], m_taken, m_taken, False))
            elif i == last_bundle_idx:
                edges[i].append((n, m_taken, m_taken, False))
                edges[i].append((i + 1, m_fall, m_fall, True))
            else:
                edges[i].append((i + 1, m_fall, m_fall, False))
                edges[i].append((n, m_taken, m_taken, True))
        else:
            m_n = _phase_mat_from_trans(
                _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=False)
            )
            edges[i].append((i + 1, m_n, m_n, False))

    dp_min: List[_PhaseMat] = [[[None] * w for _ in range(w)] for _ in range(n + 1)]
    dp_max: List[_PhaseMat] = [[[None] * w for _ in range(w)] for _ in range(n + 1)]
    dp_min[n] = _phase_mat_identity(w)
    dp_max[n] = _phase_mat_identity(w)

    for u in range(n - 1, -1, -1):
        out_edges = edges[u]
        if not out_edges:
            dp_min[u] = _phase_mat_identity(w)
            dp_max[u] = _phase_mat_identity(w)
            continue
        acc_max: _PhaseMat = [[None] * w for _ in range(w)]
        for v, _, m_max, _ in out_edges:
            _phase_mat_merge(acc_max, _phase_mat_compose(m_max, dp_max[v], is_max=True), is_max=True)
        dp_max[u] = acc_max

        normal_edges = [e for e in out_edges if not e[3]]
        use_min = normal_edges if normal_edges else out_edges
        acc_min: _PhaseMat = [[None] * w for _ in range(w)]
        for v, m_min, _, _ in use_min:
            _phase_mat_merge(acc_min, _phase_mat_compose(m_min, dp_min[v], is_max=False), is_max=False)
        dp_min[u] = acc_min

    return dp_min[0], dp_max[0]


def _compute_region_phase_bounds(
    sub_items: List[ScheduledItem],
    gaps: Sequence[int],
    div: int,
) -> Tuple[int, int, int, int, int]:
    """Compute phase-exact `(min_cycles, min_recurrent_cycles, max_cycles, min_slots, max_slots)` on circular `gaps`.

    Propagates the exact wheel phase `phi in 0..len(gaps)-1` across every bundle, counted
    loop, and `FLOW_RPT` body so phase-locked `div > 0` flush behavior (e.g., `gaps = [1, 5]`
    with 0 flushes vs `gaps = [2, 4]` with alternating phase-0 lock) is exact to the clock.
    `min_recurrent_cycles` is the minimum worst-case-path cycle span over steady-state
    recurrent wheel phases (phases lying on a directed cycle of the phase transition graph).
    """
    if not sub_items or not gaps:
        return 0, 0, 0, 0, 0
    mat_min, mat_max = _phase_dag_matrices(sub_items, gaps, div)
    w = len(gaps)
    row_max_clks: Dict[int, int] = {}
    row_max_slots: List[int] = []
    row_min_clks: List[int] = []
    row_min_slots: List[int] = []
    for phi in range(w):
        mx_cells = [c for c in mat_max[phi] if c is not None]
        if mx_cells:
            row_max_clks[phi] = max(c[0] for c in mx_cells)
            row_max_slots.append(max(c[1] for c in mx_cells))
        mn_cells = [c for c in mat_min[phi] if c is not None]
        if mn_cells:
            row_min_clks.append(min(c[0] for c in mn_cells))
            row_min_slots.append(min(c[1] for c in mn_cells))

    # Transitive closure of phase adjacency graph (w <= 8) to identify steady-state recurrent phases
    reach = [[mat_max[i][j] is not None for j in range(w)] for i in range(w)]
    for k in range(w):
        rk = reach[k]
        for i in range(w):
            if reach[i][k]:
                ri = reach[i]
                for j in range(w):
                    if rk[j]:
                        ri[j] = True
    rec_clks = [row_max_clks[p] for p in range(w) if reach[p][p] and p in row_max_clks]

    max_cycles = max(row_max_clks.values()) if row_max_clks else 0
    min_recurrent_cycles = (
        min(rec_clks) if rec_clks else (min(row_max_clks.values()) if row_max_clks else max_cycles)
    )
    max_slots = max(row_max_slots) if row_max_slots else 0
    min_cycles = min(row_min_clks) if row_min_clks else max_cycles
    min_slots = min(row_min_slots) if row_min_slots else max_slots
    return min_cycles, min_recurrent_cycles, max_cycles, min_slots, max_slots


def _compute_region_bounds_full(
    sub_items: List[ScheduledItem],
    wheel_d: int,
    div: int,
    *,
    d_min: Optional[int] = None,
    gaps: Optional[Sequence[int]] = None,
) -> Tuple[int, int, int, int]:
    """Compute exact CFG `(min_cycles, max_cycles, min_slots, max_slots)` across all paths in an `at_rate` span (L2).

    Handles:
      - Straight-line bundles (`d * (1 + div + dly)` + L6 fast-wheel flush)
      - Forward `if/else` diamonds (per-path min/max rather than summing both arms)
      - Zero-overhead hardware `FLOW_RPT(body_len, count)` loops (including `ex_rpt_1inst_flush`)
      - Counted internal `X`/`Y` delay or repeat loops (`FLOW_SET_X/Y N` + backward `FLOW_JNZ_X/Y L`)
      - Exact circular wheel-phase propagation on non-uniform wheels (`min(gaps) < max(gaps)`)
    """
    n = len(sub_items)
    if n == 0:
        return 0, 0, 0, 0

    if gaps and len(gaps) > 1 and min(gaps) < max(gaps):
        min_c, _, max_c, min_s, max_s = _compute_region_phase_bounds(sub_items, gaps, div)
        return min_c, max_c, min_s, max_s

    lbl_pos: Dict[str, int] = {}
    for idx, it in enumerate(sub_items):
        if it.kind == "label" and it.label is not None:
            lbl_pos[it.label] = idx

    # Forward pass to track constant register loads for internal counted loops (e.g. delay loops)
    const_reg_at: List[Dict[str, int]] = []
    cur_reg: Dict[str, int] = {}
    for idx, it in enumerate(sub_items):
        const_reg_at.append(dict(cur_reg))
        if it.kind == "bundle" and it.bundle is not None:
            b = it.bundle
            if b.flow == "FLOW_SET_X" and isinstance(b.imm, int):
                cur_reg["X"] = b.imm
            elif b.flow == "FLOW_SET_Y" and isinstance(b.imm, int):
                cur_reg["Y"] = b.imm
            elif b.flow == "FLOW_JNZ_X" and "X" in cur_reg:
                del cur_reg["X"]
            elif b.flow == "FLOW_JNZ_Y" and "Y" in cur_reg:
                del cur_reg["Y"]

    # Build forward-DAG weighted edges: node i -> list of (next_idx, min_clks, max_clks, max_slots, is_cold_exit)
    # Collapse internal counted backward loops (target_idx .. jnz_idx) into a single transition at target_idx.
    loop_collapse: Dict[int, Tuple[int, int, int, int, int]] = {}
    for idx, it in enumerate(sub_items):
        if it.kind != "bundle" or it.bundle is None:
            continue
        b = it.bundle
        if b.flow in ("FLOW_JNZ_X", "FLOW_JNZ_Y") and isinstance(b.imm, str) and b.imm in lbl_pos:
            reg = "X" if b.flow == "FLOW_JNZ_X" else "Y"
            t_idx = lbl_pos[b.imm]
            if t_idx <= idx and reg in const_reg_at[idx]:
                iters_taken = const_reg_at[idx][reg]
                c_taken = _bundle_cycles(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
                s_taken = _bundle_slots(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
                s_taken_min = _bundle_min_slots(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
                c_fall = _bundle_cycles(b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
                s_fall = _bundle_slots(b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
                s_fall_min = _bundle_min_slots(b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
                inner = sub_items[t_idx:idx]
                inner_bundles = [x for x in inner if x.kind == "bundle" and x.bundle is not None]
                if not inner_bundles:
                    # 1-bundle self-loop (`L: jnz_x L`)
                    min_s = iters_taken * s_taken_min + s_fall_min
                    min_c = min_s * wheel_d
                    max_c = iters_taken * c_taken + c_fall
                    max_s = iters_taken * s_taken + s_fall
                else:
                    _, b_max, b_min_slots, b_slots = _compute_region_bounds_full(
                        inner, wheel_d, div, d_min=d_min, gaps=gaps
                    )
                    min_s = (iters_taken + 1) * b_min_slots + iters_taken * s_taken_min + s_fall_min
                    min_c = min_s * wheel_d
                    max_c = (iters_taken + 1) * b_max + iters_taken * c_taken + c_fall
                    max_s = (iters_taken + 1) * b_slots + iters_taken * s_taken + s_fall
                loop_collapse[t_idx] = (idx + 1, min_c, max_c, min_s, max_s)

    # Identify indices of trailing bundles so loop-back conditional jumps at end of region are treated as hot
    last_bundle_idx = -1
    for idx in range(n - 1, -1, -1):
        if sub_items[idx].kind == "bundle" and sub_items[idx].bundle is not None:
            last_bundle_idx = idx
            break

    edges: List[List[Tuple[int, int, int, int, bool]]] = [[] for _ in range(n)]
    min_slot_edges: List[List[Tuple[int, int, bool]]] = [[] for _ in range(n)]
    for i in range(n):
        if i in loop_collapse:
            nxt, min_c, max_c, min_s, max_s = loop_collapse[i]
            edges[i].append((nxt, min_c, max_c, max_s, False))
            min_slot_edges[i].append((nxt, min_s, False))
            continue

        it = sub_items[i]
        if it.kind != "bundle" or it.bundle is None:
            edges[i].append((i + 1, 0, 0, 0, False))
            min_slot_edges[i].append((i + 1, 0, False))
            continue

        b = it.bundle
        if b.flow == "FLOW_RPT" and isinstance(b.imm, int):
            rpt_x = const_reg_at[i].get("X")
            c_hdr = _bundle_cycles(
                b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps, rpt_x_val=rpt_x
            )
            s_hdr = _bundle_slots(
                b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps, rpt_x_val=rpt_x
            )
            s_hdr_min = _bundle_min_slots(
                b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps, rpt_x_val=rpt_x
            )
            body_len = ((b.imm >> 7) & 0x7) + 1
            raw_count = b.imm & 0x7F
            count = raw_count if raw_count != 0 else max(1, const_reg_at[i].get("X", 1))
            body_clks = 0
            body_slots = 0
            body_min_slots = 0
            found = 0
            j = i + 1
            while j < n and found < body_len:
                if sub_items[j].kind == "bundle" and sub_items[j].bundle is not None:
                    bb = sub_items[j].bundle
                    body_clks += _bundle_cycles(bb, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
                    body_slots += _bundle_slots(bb, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
                    body_min_slots += _bundle_min_slots(
                        bb, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps
                    )
                    found += 1
                j += 1
            tot_c = c_hdr + count * body_clks
            tot_s = s_hdr + count * body_slots
            tot_min_s = s_hdr_min + count * body_min_slots
            tot_min_c = tot_min_s * wheel_d
            edges[i].append((j, tot_min_c, tot_c, tot_s, False))
            min_slot_edges[i].append((j, tot_min_s, False))
        elif b.flow == "FLOW_JMP":
            c_t = _bundle_cycles(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            s_t = _bundle_slots(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            s_t_min = _bundle_min_slots(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            c_t_min = s_t_min * wheel_d
            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                edges[i].append((lbl_pos[b.imm], c_t_min, c_t, s_t, False))
                min_slot_edges[i].append((lbl_pos[b.imm], s_t_min, False))
            else:
                edges[i].append((n, c_t_min, c_t, s_t, False))
                min_slot_edges[i].append((n, s_t_min, False))
        elif b.flow == "FLOW_HALT":
            c_t = _bundle_cycles(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            s_t = _bundle_slots(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            s_t_min = _bundle_min_slots(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            c_t_min = s_t_min * wheel_d
            edges[i].append((n, c_t_min, c_t, s_t, False))
            min_slot_edges[i].append((n, s_t_min, False))
        elif b.flow in ("FLOW_JPIN", "FLOW_JFLAG", "FLOW_JNZ_X", "FLOW_JNZ_Y"):
            c_fall = _bundle_cycles(b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
            s_fall = _bundle_slots(b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
            s_fall_min = _bundle_min_slots(b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
            c_fall_min = s_fall_min * wheel_d
            c_taken = _bundle_cycles(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            s_taken = _bundle_slots(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            s_taken_min = _bundle_min_slots(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            c_taken_min = s_taken_min * wheel_d

            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                # Internal forward conditional branch (e.g. if/else diamond)
                edges[i].append((i + 1, c_fall_min, c_fall, s_fall, False))
                edges[i].append((lbl_pos[b.imm], c_taken_min, c_taken, s_taken, False))
                min_slot_edges[i].append((i + 1, s_fall_min, False))
                min_slot_edges[i].append((lbl_pos[b.imm], s_taken_min, False))
            elif i == last_bundle_idx:
                # Trailing loop-back conditional jump (e.g. `do { at_rate ... } while cond;` or `jnz_y`)
                edges[i].append((n, c_taken_min, c_taken, s_taken, False))
                edges[i].append((i + 1, c_fall_min, c_fall, s_fall, True))
                min_slot_edges[i].append((n, s_taken_min, False))
                min_slot_edges[i].append((i + 1, s_fall_min, True))
            else:
                # Mid-region cold exit (e.g. `if eof { halt; }` jumping to out-of-line cold block)
                edges[i].append((i + 1, c_fall_min, c_fall, s_fall, False))
                edges[i].append((n, c_taken_min, c_taken, s_taken, True))
                min_slot_edges[i].append((i + 1, s_fall_min, False))
                min_slot_edges[i].append((n, s_taken_min, True))
        else:
            c_n = _bundle_cycles(b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
            s_n = _bundle_slots(b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
            s_n_min = _bundle_min_slots(b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
            c_n_min = s_n_min * wheel_d
            edges[i].append((i + 1, c_n_min, c_n, s_n, False))
            min_slot_edges[i].append((i + 1, s_n_min, False))

    # Backward DP over forward DAG (nodes 0..n)
    inf = 10**12
    dp_min = [inf] * (n + 1)
    dp_min_slots = [inf] * (n + 1)
    dp_max = [0] * (n + 1)
    dp_max_slots = [0] * (n + 1)
    dp_min[n] = 0
    dp_min_slots[n] = 0

    for u in range(n - 1, -1, -1):
        out_edges = edges[u]
        if not out_edges:
            dp_min[u] = 0
            dp_min_slots[u] = 0
            continue
        dp_max[u] = max(max_c + dp_max[v] for v, _, max_c, _, _ in out_edges)
        dp_max_slots[u] = max(max_s + dp_max_slots[v] for v, _, _, max_s, _ in out_edges)
        normal_edges = [e for e in out_edges if not e[4]]
        use_for_min = normal_edges if normal_edges else out_edges
        dp_min[u] = min(min_c + dp_min[v] for v, min_c, _, _, _ in use_for_min)

        ms_edges = min_slot_edges[u]
        ms_normal = [e for e in ms_edges if not e[2]]
        use_ms = ms_normal if ms_normal else ms_edges
        dp_min_slots[u] = min(ms + dp_min_slots[v] for v, ms, _ in use_ms)

    min_slots = dp_min_slots[0] if dp_min_slots[0] < inf else dp_max_slots[0]
    if gaps:
        min_cycles = best_slots_cycles(gaps, min_slots)
    else:
        min_cycles = dp_min[0] if dp_min[0] < inf else dp_max[0]
    return min_cycles, dp_max[0], min_slots, dp_max_slots[0]


def _compute_region_cycle_bounds(
    sub_items: List[ScheduledItem],
    wheel_d: int,
    div: int,
    *,
    d_min: Optional[int] = None,
    gaps: Optional[Sequence[int]] = None,
) -> Tuple[int, int, int]:
    """Compute exact CFG `(min_cycles, max_cycles, max_slots)` across all paths in an `at_rate` span (L2)."""
    min_c, max_c, _, max_s = _compute_region_bounds_full(
        sub_items, wheel_d, div, d_min=d_min, gaps=gaps
    )
    return min_c, max_c, max_s


def _compute_region_cycles(
    sub_items: List[ScheduledItem],
    wheel_d: int,
    div: int,
    *,
    d_min: Optional[int] = None,
    gaps: Optional[Sequence[int]] = None,
) -> int:
    """Compute exact worst-case per-path cycle count of a scheduled `at_rate` span."""
    _, max_cycles, _ = _compute_region_cycle_bounds(
        sub_items, wheel_d, div, d_min=d_min, gaps=gaps
    )
    return max_cycles


def _resolve_target_rate(
    rinfo: RateRegionInfo,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
) -> Tuple[float, float, float]:
    """Return `(target_hz, target_ns, target_cycles)` for a `RateRegionInfo`."""
    q = rinfo.rate_qty
    if q.kind in ("protocol_bitrate", "protocol_bit_time"):
        if proto_bitrate_hz is None:
            raise TimingError(
                "at_rate references protocol 'bitrate'/'bit_time', but none was declared",
                rinfo.loc,
            )
        hz = proto_bitrate_hz
    else:
        hz = q.to_hz()
    ns = 1e9 / hz
    cycles = clock_hz / hz
    return hz, ns, cycles


def verify_and_finalize_thread(
    tir: ThreadIR,
    st: ScheduledThread,
    pir: ProtocolIR,
    strict_rate_tol_pct: Optional[float] = None,
) -> List[TimingReportEntry]:
    """Run Pass 4 on one scheduled thread: pad/verify all `at_rate` regions & check hardware limits.

    Enforces the Dual-Bound Schedulability Theorem:
      1. Average Throughput Frontier: worst-case CFG path cycles <= target_cycles
         (exact integer quantization on div == 0, <= 2% baud-divider rounding on div > 0).
      2. Hard Edge-Deadline / Jitter Frontier: circular wheel gap statistics
         `(d_min, d_max, gaps) = wheel_gap_stats(wheel, tid)` enforce both worst-case
         single-step edge latency `t_edge_max = d_max * (1 + div) / f_clk` and exact
         circular worst-case slot span `worst_slots_cycles(gaps, max_slots)`.
    """
    clock_hz = pir.ast.clock_hz
    clk_ns = 1e9 / clock_hz
    wheel_d = st.wheel_period
    div = st.div
    if st.wheel and tir.tid in st.wheel:
        d_min, d_max, gaps = wheel_gap_stats(st.wheel, tir.tid)
    else:
        d_min = st.d_min if st.d_min > 0 else wheel_d
        d_max = st.d_max if st.d_max > 0 else wheel_d
        gaps = list(st.wheel_gaps) if st.wheel_gaps else [wheel_d]
    reports: List[TimingReportEntry] = []

    # 1. Verify and optionally pad each `at_rate` region
    # Scan for matching (rate_start, rate_end) pairs
    idx = 0
    while idx < len(st.items):
        it = st.items[idx]
        if it.kind == "rate_start" and it.rate_region_id is not None:
            rid = it.rate_region_id
            rinfo = tir.rate_regions[rid]
            # Find matching rate_end
            end_idx = None
            for k in range(idx + 1, len(st.items)):
                if st.items[k].kind == "rate_end" and st.items[k].rate_region_id == rid:
                    end_idx = k
                    break
            if end_idx is None:
                idx += 1
                continue

            target_hz, target_ns, target_cycles = _resolve_target_rate(
                rinfo, clock_hz, pir.ast.bitrate_hz
            )
            sub = st.items[idx + 1 : end_idx]
            non_uniform_wheel = bool(gaps and len(gaps) > 1 and d_max > d_min)
            if non_uniform_wheel:
                min_cycles, min_main_cycles, actual_cycles, _, max_slots = _compute_region_phase_bounds(
                    sub, gaps, div
                )
            else:
                min_cycles, actual_cycles, max_slots = _compute_region_cycle_bounds(
                    sub, wheel_d, div, d_min=d_min, gaps=gaps
                )
                min_main_cycles = actual_cycles

            eff_two_sided_tol: Optional[float] = strict_rate_tol_pct
            if tir.decl.oversample is not None:
                os_tol = 2.0 if eff_two_sided_tol is None else min(eff_two_sided_tol, 2.0)
                eff_two_sided_tol = os_tol
            sym_baud_mode = eff_two_sided_tol is not None

            # Pad under-budget regions when div == 0 (using `dly` / `nop`).
            # Hard-deadline regions never pad above target_cycles; symmetric baud-rate regions
            # round to the nearest slot multiple if it stays within +/- eff_two_sided_tol%.
            if div == 0 and d_min == d_max and actual_cycles < target_cycles - 0.5 * wheel_d:
                if sym_baud_mode:
                    assert eff_two_sided_tol is not None
                    near_slots = int(round(target_cycles / wheel_d))
                    near_clks = float(near_slots * wheel_d)
                    if abs(near_clks - target_cycles) <= target_cycles * (eff_two_sided_tol / 100.0) + 1e-6:
                        desired_slots = near_slots
                    else:
                        desired_slots = int(math.floor(target_cycles / wheel_d + 1e-9))
                else:
                    desired_slots = int(math.floor(target_cycles / wheel_d + 1e-9))
                actual_slots = actual_cycles // wheel_d
                rem_slots = desired_slots - actual_slots
                dly_flush_slots = (((3 - d_min) + d_min - 1) // d_min) if d_min < 3 else 0
                if rem_slots > 0:
                    def _absorb_dly(bundle: VliwBundle, slots_left: int) -> int:
                        if bundle.dly >= 7 or slots_left <= 0:
                            return slots_left
                        if bundle.dly == 0:
                            # If bundle already incurs ex_rpt_1inst_flush, ex_dly_flush replaces it (no double flush)
                            eff_flush = 0 if _is_rpt_1inst_flush(bundle, div, d_min) else dly_flush_slots
                            # Turning dly 0 -> k >= 1 incurs dly_flush_slots on d_min < 3 (BUG-8E-03)
                            if slots_left <= eff_flush:
                                return slots_left
                            add = min(slots_left - eff_flush, 7)
                            bundle.dly += add
                            return slots_left - (add + eff_flush)
                        add = min(slots_left, 7 - bundle.dly)
                        bundle.dly += add
                        return slots_left - add

                    # Insert padding before any trailing branch/wait if the region ends with one
                    insert_at = end_idx
                    last_bundle_k: Optional[int] = None
                    for k in range(end_idx - 1, idx, -1):
                        if st.items[k].kind == "bundle" and st.items[k].bundle is not None:
                            last_bundle_k = k
                            break
                    if last_bundle_k is not None:
                        lb = st.items[last_bundle_k].bundle
                        assert lb is not None
                        if lb.flow == "FLOW_RPT":
                            # Never insert NOPs after FLOW_RPT (would shift/corrupt its repeat body)
                            if lb.dly < 7:
                                rem_slots = _absorb_dly(lb, rem_slots)
                            insert_at = last_bundle_k
                        elif not lb.is_branch() and not lb.is_wait() and lb.dly < 7:
                            rem_slots = _absorb_dly(lb, rem_slots)
                        elif lb.is_branch():
                            has_side_effect = (
                                lb.tx != "TX_NOP"
                                or lb.rx != "RX_NOP"
                                or lb.oe != "OE_KEEP"
                                or lb.ss != "SS_NONE"
                                or lb.crc != "CRC_NONE"
                            )
                            if has_side_effect:
                                # Split merged branch to the end so padding executes AFTER the I/O op
                                pure_br = VliwBundle(
                                    flow=lb.flow,
                                    imm=lb.imm,
                                    imm_hi=lb.imm_hi,
                                    loc=lb.loc,
                                )
                                lb.flow = "FLOW_NEXT"
                                lb.imm = 0
                                lb.imm_hi = 0
                                st.items.insert(last_bundle_k + 1, ScheduledItem("bundle", bundle=pure_br))
                                end_idx += 1
                                # Split branch itself consumes 1 slot
                                rem_slots -= 1
                                if rem_slots > 0 and lb.dly < 7:
                                    rem_slots = _absorb_dly(lb, rem_slots)
                                insert_at = last_bundle_k + 1
                            else:
                                insert_at = last_bundle_k
                    # Emit any remaining delay slots as `nop dly=...`, honoring d_min < 3 ex_dly_flush (BUG-8E-03)
                    while rem_slots > 0:
                        if rem_slots <= 1 + dly_flush_slots:
                            st.items.insert(
                                insert_at,
                                ScheduledItem("bundle", bundle=VliwBundle(dly=0, loc=rinfo.loc)),
                            )
                            rem_slots -= 1
                        else:
                            dly_val = min(7, rem_slots - 1 - dly_flush_slots)
                            st.items.insert(
                                insert_at,
                                ScheduledItem("bundle", bundle=VliwBundle(dly=dly_val, loc=rinfo.loc)),
                            )
                            rem_slots -= 1 + dly_val + dly_flush_slots
                        insert_at += 1
                        end_idx += 1
                    sub = st.items[idx + 1 : end_idx]
                    min_cycles, actual_cycles, max_slots = _compute_region_cycle_bounds(
                        sub, wheel_d, div, d_min=d_min, gaps=gaps
                    )
                    min_main_cycles = actual_cycles

            # Dual-Bound Check 1 & 2: Hard Edge-Deadline (`d_max`) & Worst-Case CFG Path Budget
            max_over_pct = eff_two_sided_tol if eff_two_sided_tol is not None else 2.0
            edge_max_clks = d_max * (1 + div)
            edge_max_ns = edge_max_clks * clk_ns
            wheel_jitter_ns = (d_max - d_min) * clk_ns
            worst_span_clks = (
                actual_cycles
                if non_uniform_wheel
                else max(actual_cycles, worst_slots_cycles(gaps, max_slots))
            )

            edge_overshoot = edge_max_clks - target_cycles
            edge_overshoot_pct = (edge_overshoot / target_cycles) * 100.0 if target_cycles > 0 else 0.0
            edge_violated = (
                (not sym_baud_mode and div == 0 and edge_overshoot > 1e-6)
                or (edge_overshoot > 1e-6 and edge_overshoot_pct > max_over_pct + 1e-6)
            )
            if d_max > d_min and edge_violated:
                raise TimingError(
                    f"thread '{tir.decl.name}': hard edge-deadline violated on non-uniform wheel "
                    f"(d_max = {d_max} > {target_cycles:g} cycles; d_min = {d_min}, gaps = {gaps}, "
                    f"t_edge_max = {edge_max_ns:.1f} ns > {target_ns:.1f} ns, "
                    f"wheel jitter J_wheel = {wheel_jitter_ns:.1f} ns)",
                    rinfo.loc,
                    pir.source,
                )

            overshoot_clks = actual_cycles - target_cycles
            overshoot_pct = (overshoot_clks / target_cycles) * 100.0 if target_cycles > 0 else 0.0
            budget_exceeded = (
                (not sym_baud_mode and div == 0 and overshoot_clks > 1e-6)
                or (overshoot_clks > 1e-6 and overshoot_pct > max_over_pct + 1e-6)
            )
            if budget_exceeded:
                overshoot_ns = overshoot_clks * clk_ns
                actual_ns = actual_cycles * clk_ns
                raise TimingError(
                    f"thread '{tir.decl.name}': at_rate {rinfo.rate_qty} budget is "
                    f"{target_cycles:.2f} cycles ({target_ns:.1f} ns), but scheduled path requires "
                    f"{actual_cycles} cycles ({actual_ns:.1f} ns) — overshoot of "
                    f"+{overshoot_clks:.2f} cycles (+{overshoot_ns:.1f} ns, +{overshoot_pct:.1f}%)",
                    rinfo.loc,
                    pir.source,
                )

            if edge_violated:
                raise TimingError(
                    f"thread '{tir.decl.name}': hard edge-deadline violated on non-uniform wheel "
                    f"(d_max = {d_max} > {target_cycles:g} cycles; d_min = {d_min}, gaps = {gaps}, "
                    f"t_edge_max = {edge_max_ns:.1f} ns > {target_ns:.1f} ns, "
                    f"wheel jitter J_wheel = {wheel_jitter_ns:.1f} ns)",
                    rinfo.loc,
                    pir.source,
                )

            span_overshoot = worst_span_clks - target_cycles
            span_overshoot_pct = (span_overshoot / target_cycles) * 100.0 if target_cycles > 0 else 0.0
            span_violated = (
                (d_max > d_min)
                and (
                    (not sym_baud_mode and div == 0 and span_overshoot > 1e-6)
                    or (span_overshoot > 1e-6 and span_overshoot_pct > max_over_pct + 1e-6)
                )
            )
            if span_violated:
                raise TimingError(
                    f"thread '{tir.decl.name}': worst-case circular wheel span exceeds at_rate "
                    f"{rinfo.rate_qty} deadline ({worst_span_clks} > {target_cycles:.2f} cycles; "
                    f"d_max = {d_max}, d_min = {d_min}, gaps = {gaps}, "
                    f"wheel jitter J_wheel = {wheel_jitter_ns:.1f} ns)",
                    rinfo.loc,
                    pir.source,
                )

            # BUG-W13C-04: on non-uniform wheels, floor wheel_d under-reports achieved cycles;
            # use exact circular worst-case span for reported rate & two-sided accuracy check.
            if d_max > d_min and max_slots > 0:
                actual_cycles = worst_span_clks
            achieved_ns = actual_cycles * clk_ns
            achieved_hz = clock_hz / actual_cycles if actual_cycles > 0 else 0.0
            err_ns = achieved_ns - target_ns
            err_pct = (err_ns / target_ns) * 100.0 if target_ns > 0 else 0.0

            # Dual-Bound Check 3: Two-sided exact-rate verification for async/oversampled
            # threads (always +/-2% on oversample) or explicit strict_rate_tol_pct callers.
            # On non-uniform wheels, enforce +/-tol across the full reachable phase span
            # `[min_main_cycles, actual_cycles]` so fast-phase under-runs are never masked.
            min_main_err_pct = (
                ((min_main_cycles - target_cycles) / target_cycles) * 100.0
                if target_cycles > 0
                else 0.0
            )
            worst_abs_err_pct = max(abs(err_pct), abs(min_main_err_pct)) if non_uniform_wheel else abs(err_pct)
            two_sided_ok = worst_abs_err_pct <= (eff_two_sided_tol if eff_two_sided_tol is not None else 2.0) + 1e-6
            if eff_two_sided_tol is not None and worst_abs_err_pct > eff_two_sided_tol + 1e-6:
                if non_uniform_wheel and abs(min_main_err_pct) > abs(err_pct):
                    min_hz = clock_hz / min_main_cycles if min_main_cycles > 0 else 0.0
                    raise TimingError(
                        f"thread '{tir.decl.name}': at_rate {rinfo.rate_qty} two-sided exact-rate "
                        f"tolerance (+/-{eff_two_sided_tol:.2f}%) violated on non-uniform wheel: target is "
                        f"{target_cycles:.2f} cycles ({target_hz:.1f} Hz), but fastest reachable wheel "
                        f"phase runs at {min_main_cycles} cycles ({min_hz:.1f} Hz, error "
                        f"{min_main_err_pct:+.2f}%; phase range [{min_main_cycles}, {actual_cycles}] "
                        f"cycles on gaps={gaps})",
                        rinfo.loc,
                        pir.source,
                    )
                raise TimingError(
                    f"thread '{tir.decl.name}': at_rate {rinfo.rate_qty} two-sided exact-rate "
                    f"tolerance (+/-{eff_two_sided_tol:.2f}%) violated: target is "
                    f"{target_cycles:.2f} cycles ({target_hz:.1f} Hz), but emitted schedule runs "
                    f"at {actual_cycles} cycles ({achieved_hz:.1f} Hz, error {err_pct:+.2f}%)",
                    rinfo.loc,
                    pir.source,
                )
            if tir.decl.oversample is not None:
                os_M = tir.decl.oversample
                os_max_br_flush = (
                    _wheel_max_flush_slots(gaps, div)
                    if gaps
                    else (1 if (d_min < 3 and div > 0) else 0)
                )
                os_branch_extra_slots = (os_M - 2) * os_max_br_flush if (div > 0 and os_M >= 4) else 0
                os_bit_slots = (div + 1) * os_M + (os_branch_extra_slots if div > 0 else 0)
                avg_d = (sum(gaps) / len(gaps)) if gaps else float(wheel_d)
                os_tick_clks = avg_d * (div + 1)
                os_worst_bit_clks = float(worst_slots_cycles(gaps, os_bit_slots)) if gaps else (avg_d * os_bit_slots)
                os_best_bit_clks = float(best_slots_cycles(gaps, os_bit_slots)) if gaps else (avg_d * os_bit_slots)
                os_worst_err_pct = (
                    ((os_worst_bit_clks - target_cycles) / target_cycles) * 100.0 if target_cycles > 0 else 0.0
                )
                os_best_err_pct = (
                    ((os_best_bit_clks - target_cycles) / target_cycles) * 100.0 if target_cycles > 0 else 0.0
                )
                # Outward-sound check over exact circular wheel span [best_slots_cycles, worst_slots_cycles]
                if abs(os_worst_err_pct) >= abs(os_best_err_pct):
                    os_tick_bit_clks = os_worst_bit_clks
                    os_tick_err_pct = os_worst_err_pct
                else:
                    os_tick_bit_clks = os_best_bit_clks
                    os_tick_err_pct = os_best_err_pct
                if abs(os_tick_err_pct) > eff_two_sided_tol + 1e-6:
                    raise TimingError(
                        f"thread '{tir.decl.name}': oversample={os_M} tick grid ({os_tick_clks:g} clks/tick, "
                        f"{os_tick_bit_clks:g} clks/bit, {os_tick_err_pct:+.2f}%) violates +/-{eff_two_sided_tol:.2f}% "
                        f"tolerance for target {target_cycles:.2f} clks/bit ({target_hz:.1f} Hz)",
                        rinfo.loc,
                        pir.source,
                    )

            reports.append(
                TimingReportEntry(
                    tid=tir.tid,
                    thread_name=tir.decl.name,
                    region_id=rid,
                    target_desc=str(rinfo.rate_qty),
                    target_hz=target_hz,
                    target_ns=target_ns,
                    target_cycles=target_cycles,
                    achieved_cycles=actual_cycles,
                    achieved_ns=achieved_ns,
                    achieved_hz=achieved_hz,
                    error_ns=err_ns,
                    error_pct=err_pct,
                    status="PASS",
                    d_min=d_min,
                    d_max=d_max,
                    min_path_cycles=min_cycles,
                    worst_case_cycles=worst_span_clks,
                    edge_max_ns=edge_max_ns,
                    wheel_jitter_ns=wheel_jitter_ns,
                    two_sided_ok=two_sided_ok,
                )
            )
            idx = end_idx + 1
            continue
        idx += 1

    # 2. Recount final bundles & enforce 128-word per-thread code SRAM limit
    bundles = [it.bundle for it in st.items if it.kind == "bundle" and it.bundle is not None]
    st.bundles_out = len(bundles)

    if len(bundles) == 0:
        raise ResourceError(
            f"thread '{tir.decl.name}' produced 0 instructions",
            tir.decl.loc,
            pir.source,
        )
    if len(bundles) > D.THREAD_CODE:
        raise ResourceError(
            f"thread '{tir.decl.name}' requires {len(bundles)} VLIW words, "
            f"exceeding {D.THREAD_CODE}-word per-thread code SRAM limit "
            f"(overflow by +{len(bundles) - D.THREAD_CODE} words)",
            tir.decl.loc,
            pir.source,
        )

    # 3. Validate hardware field ranges & double-check open-drain invariants on emitted bundles
    if not (0 <= st.div <= 0xFFFF):
        raise ResourceError(
            f"thread '{tir.decl.name}' divider {st.div} out of 16-bit T_DIV range [0, 65535]",
            tir.decl.loc,
            pir.source,
        )

    for lane, p in tir.lanes.lane_to_pin.items():
        if lane in tir.lanes.output_lanes and p.mode == "open_drain":
            if not ((tir.lanes.od_mask >> lane) & 1):
                raise PinSafetyError(
                    f"internal open-drain invariant failed: lane {lane} ('{p.name}') missing od_mask bit",
                    p.loc,
                    pir.source,
                )

    for b in bundles:
        if not (0 <= b.dly <= 7):
            raise ResourceError(f"bundle delay {b.dly} out of 3-bit range [0, 7]", b.loc, pir.source)
        if isinstance(b.imm, int) and not (0 <= b.imm <= 0x3FF):
            raise ResourceError(f"bundle immediate {b.imm} out of 10-bit range [0, 1023]", b.loc, pir.source)

    return reports


def verify_protocol(
    pir: ProtocolIR,
    scheduled: Dict[int, ScheduledThread],
    strict_rate_tol_pct: Optional[float] = None,
) -> List[TimingReportEntry]:
    """Run Pass 4 verification across all threads and global hardware limits."""
    if len(scheduled) > D.NUM_THREADS:
        raise ResourceError(
            f"protocol uses {len(scheduled)} threads, exceeding hardware limit of {D.NUM_THREADS}",
            pir.ast.loc,
            pir.source,
        )
    if len(pir.frontend.clcs) > D.NUM_CLCS:
        raise ResourceError(
            f"protocol uses {len(pir.frontend.clcs)} Pin-CLCs, exceeding hardware limit of {D.NUM_CLCS}",
            pir.ast.loc,
            pir.source,
        )
    if len(pir.frontend.tcam_rules) > D.NUM_TCAM_RULES:
        raise ResourceError(
            f"protocol uses {len(pir.frontend.tcam_rules)} TCAM rules, exceeding hardware limit of {D.NUM_TCAM_RULES}",
            pir.ast.loc,
            pir.source,
        )

    all_reports: List[TimingReportEntry] = []
    for tid in sorted(scheduled.keys()):
        all_reports.extend(
            verify_and_finalize_thread(
                pir.threads[tid],
                scheduled[tid],
                pir,
                strict_rate_tol_pct=strict_rate_tol_pct,
            )
        )
    return all_reports
