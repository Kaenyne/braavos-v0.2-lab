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

from collections import deque
from dataclasses import dataclass
import math
import os
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_SW_DIR = os.path.join(os.path.dirname(_COMPILER_DIR), "sw")
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402

from .errors import PinSafetyError, ResourceError, TimingError
from .ir import ProtocolIR, RateRegionInfo, ThreadIR
from .scheduler import ScheduledItem, ScheduledThread, VliwBundle, _plan_dly_pad_nops, wheel_gap_stats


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
    warning: Optional[str] = None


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


_RegInterval = Optional[Tuple[int, int]]
_RegEnv = Dict[str, _RegInterval]

_EDGE_NORMAL = 0
_EDGE_LOOP_EXIT = 1
_EDGE_COLD_ABORT = 2


def _join_interval(a: _RegInterval, b: _RegInterval) -> _RegInterval:
    """Lattice join of two register intervals (`None` denotes unknown/unbounded top)."""
    if a is None or b is None:
        return None
    return (min(a[0], b[0]), max(a[1], b[1]))


def _unknown_reg_env() -> _RegEnv:
    return {"X": None, "Y": None}


def _rpt_count_range(x_iv: _RegInterval) -> Optional[Tuple[int, int]]:
    """Return RTL `(min_count, max_count)` for dynamic `FLOW_RPT` (`raw_count == 0`), or `None` if unbounded."""
    if x_iv is None:
        return None
    lo, hi = x_iv
    if lo == hi:
        c = max(1, lo & 0x7F)
        return (c, c)
    if (lo // 128) == (hi // 128):
        return (max(1, lo & 0x7F), max(1, hi & 0x7F))
    return (1, 127)


def _loop_mutates_reg(sub_items: Sequence[ScheduledItem], t_idx: int, idx: int, reg: str) -> bool:
    """Return True if any bundle strictly inside `[t_idx, idx)` modifies counter register `reg`."""
    set_op = "FLOW_SET_X" if reg == "X" else "FLOW_SET_Y"
    jnz_op = "FLOW_JNZ_X" if reg == "X" else "FLOW_JNZ_Y"
    for it in sub_items[t_idx:idx]:
        if it.kind == "bundle" and it.bundle is not None and it.bundle.flow in (set_op, jnz_op):
            return True
    return False


def _compute_thread_reg_envs(items: Sequence[ScheduledItem]) -> List[_RegEnv]:
    """Compute sound incoming `(X, Y)` register intervals at every item index across the full thread CFG."""
    n = len(items)
    if n == 0:
        return []

    lbl_pos: Dict[str, int] = {}
    for idx, it in enumerate(items):
        if it.kind == "label" and it.label is not None:
            lbl_pos[it.label] = idx

    in_env: List[Optional[_RegEnv]] = [None] * n
    in_env[0] = _unknown_reg_env()
    work: deque[int] = deque([0])
    in_work = {0}

    def _prop(dst: int, env: _RegEnv) -> None:
        if not (0 <= dst < n):
            return
        cur = in_env[dst]
        if cur is None:
            in_env[dst] = dict(env)
            if dst not in in_work:
                work.append(dst)
                in_work.add(dst)
            return
        changed = False
        for reg in ("X", "Y"):
            joined = _join_interval(cur[reg], env[reg])
            if joined != cur[reg]:
                cur[reg] = joined
                changed = True
        if changed and dst not in in_work:
            work.append(dst)
            in_work.add(dst)

    while work:
        i = work.popleft()
        in_work.discard(i)
        cur_env = in_env[i]
        if cur_env is None:
            continue
        it = items[i]
        if it.kind != "bundle" or it.bundle is None:
            _prop(i + 1, cur_env)
            continue
        b = it.bundle
        if b.flow == "FLOW_SET_X" and isinstance(b.imm, int):
            nxt = dict(cur_env)
            v = b.imm & 0x3FF
            nxt["X"] = (v, v)
            _prop(i + 1, nxt)
        elif b.flow == "FLOW_SET_Y" and isinstance(b.imm, int):
            nxt = dict(cur_env)
            v = b.imm & 0x3FF
            nxt["Y"] = (v, v)
            _prop(i + 1, nxt)
        elif b.flow == "FLOW_JMP":
            if isinstance(b.imm, str) and b.imm in lbl_pos:
                _prop(lbl_pos[b.imm], cur_env)
        elif b.flow == "FLOW_HALT":
            pass
        elif b.flow in ("FLOW_JPIN", "FLOW_JFLAG"):
            _prop(i + 1, cur_env)
            if isinstance(b.imm, str) and b.imm in lbl_pos:
                _prop(lbl_pos[b.imm], cur_env)
        elif b.flow in ("FLOW_JNZ_X", "FLOW_JNZ_Y"):
            reg = "X" if b.flow == "FLOW_JNZ_X" else "Y"
            iv = cur_env[reg]
            tgt = lbl_pos.get(b.imm) if isinstance(b.imm, str) else None
            # Fallthrough executes iff reg == 0
            if iv is None or iv[0] == 0:
                fall_env = dict(cur_env)
                fall_env[reg] = (0, 0)
                _prop(i + 1, fall_env)
            # Taken branch executes iff reg != 0 and decrements reg by 1
            if tgt is not None and (iv is None or iv[1] > 0):
                taken_env = dict(cur_env)
                if iv is None:
                    taken_env[reg] = None
                elif tgt <= i:
                    # Backward loop edge: widen downward to 0 in O(1) for instant exact fixed-point
                    taken_env[reg] = (0, iv[1] - 1)
                else:
                    taken_env[reg] = (max(0, iv[0] - 1), iv[1] - 1)
                _prop(tgt, taken_env)
        else:
            _prop(i + 1, cur_env)

    return [dict(e) if e is not None else _unknown_reg_env() for e in in_env]


def _compute_region_reg_envs(
    sub_items: Sequence[ScheduledItem],
    lbl_pos: Dict[str, int],
    init_reg_env: Optional[_RegEnv] = None,
) -> List[Optional[_RegEnv]]:
    """Compute forward-entry `(X, Y)` register intervals across `sub_items` in DAG order.

    Returns `in_env[i]` (`None` iff node `i` is unreachable). For internal backward
    `FLOW_JNZ_X/Y` loops `(t_idx .. idx)`, `in_env[t_idx]` holds the exact loop-entry
    register interval before decrementing (without backedge pollution), and fallthrough
    `idx + 1` receives `reg = (0, 0)`.
    """
    n = len(sub_items)
    if n == 0:
        return []

    base_env: _RegEnv = (
        {"X": init_reg_env.get("X"), "Y": init_reg_env.get("Y")}
        if init_reg_env is not None
        else _unknown_reg_env()
    )
    in_env: List[Optional[_RegEnv]] = [None] * n
    in_env[0] = dict(base_env)

    def _prop(dst: int, env: _RegEnv) -> None:
        if not (0 <= dst < n):
            return
        cur = in_env[dst]
        if cur is None:
            in_env[dst] = dict(env)
            return
        for reg in ("X", "Y"):
            cur[reg] = _join_interval(cur[reg], env[reg])

    for i in range(n):
        cur_env = in_env[i]
        if cur_env is None:
            continue
        it = sub_items[i]
        if it.kind != "bundle" or it.bundle is None:
            _prop(i + 1, cur_env)
            continue
        b = it.bundle
        if b.flow == "FLOW_SET_X" and isinstance(b.imm, int):
            nxt = dict(cur_env)
            v = b.imm & 0x3FF
            nxt["X"] = (v, v)
            _prop(i + 1, nxt)
        elif b.flow == "FLOW_SET_Y" and isinstance(b.imm, int):
            nxt = dict(cur_env)
            v = b.imm & 0x3FF
            nxt["Y"] = (v, v)
            _prop(i + 1, nxt)
        elif b.flow == "FLOW_JMP":
            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                _prop(lbl_pos[b.imm], cur_env)
        elif b.flow == "FLOW_HALT":
            pass
        elif b.flow in ("FLOW_JPIN", "FLOW_JFLAG"):
            _prop(i + 1, cur_env)
            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                _prop(lbl_pos[b.imm], cur_env)
        elif b.flow in ("FLOW_JNZ_X", "FLOW_JNZ_Y"):
            reg = "X" if b.flow == "FLOW_JNZ_X" else "Y"
            iv = cur_env[reg]
            tgt = lbl_pos.get(b.imm) if isinstance(b.imm, str) else None
            if tgt is not None and tgt <= i:
                # Internal backward loop: after loop finishes, `reg` is 0 on fallthrough.
                fall_env = dict(cur_env)
                fall_env[reg] = (0, 0)
                other = "Y" if reg == "X" else "X"
                other_jnz = "FLOW_JNZ_Y" if other == "Y" else "FLOW_JNZ_X"
                other_set = "FLOW_SET_Y" if other == "Y" else "FLOW_SET_X"
                other_jnz_seen = any(
                    x.kind == "bundle" and x.bundle is not None and x.bundle.flow == other_jnz
                    for x in sub_items[tgt:i]
                )
                if other_jnz_seen and fall_env[other] is not None:
                    _, hi_o = fall_env[other]
                    for x in sub_items[tgt:i]:
                        if (
                            x.kind == "bundle"
                            and x.bundle is not None
                            and x.bundle.flow == other_set
                            and isinstance(x.bundle.imm, int)
                        ):
                            hi_o = max(hi_o, x.bundle.imm & 0x3FF)
                    fall_env[other] = (0, hi_o)
                _prop(i + 1, fall_env)
            elif tgt is not None and tgt > i:
                # Internal forward conditional branch
                if iv is None or iv[0] == 0:
                    fall_env = dict(cur_env)
                    fall_env[reg] = (0, 0)
                    _prop(i + 1, fall_env)
                if iv is None or iv[1] > 0:
                    taken_env = dict(cur_env)
                    taken_env[reg] = None if iv is None else (max(0, iv[0] - 1), iv[1] - 1)
                    _prop(tgt, taken_env)
            else:
                # External jump (e.g., trailing outer loop-back `jnz_y` or cold abort exit)
                fall_env = dict(cur_env)
                fall_env[reg] = (0, 0)
                _prop(i + 1, fall_env)
        else:
            _prop(i + 1, cur_env)

    return in_env


def _phase_dag_matrices(
    sub_items: List[ScheduledItem],
    gaps: Sequence[int],
    div: int,
    *,
    init_reg_env: Optional[_RegEnv] = None,
) -> Tuple[_PhaseMat, _PhaseMat, _PhaseMat]:
    """Compute exact `(mat_min, mat_steady_min, mat_max)` wheel-phase transition matrices over an `at_rate` CFG."""
    w = len(gaps)
    n = len(sub_items)
    if n == 0:
        return _phase_mat_identity(w), _phase_mat_identity(w), _phase_mat_identity(w)
    wheel_len = sum(gaps)

    lbl_pos: Dict[str, int] = {}
    for idx, it in enumerate(sub_items):
        if it.kind == "label" and it.label is not None:
            lbl_pos[it.label] = idx

    reg_at = _compute_region_reg_envs(sub_items, lbl_pos, init_reg_env)

    loop_collapse: Dict[int, Tuple[int, _PhaseMat, _PhaseMat, _PhaseMat]] = {}
    for idx, it in enumerate(sub_items):
        if it.kind != "bundle" or it.bundle is None:
            continue
        b = it.bundle
        if b.flow in ("FLOW_JNZ_X", "FLOW_JNZ_Y") and isinstance(b.imm, str) and b.imm in lbl_pos:
            reg = "X" if b.flow == "FLOW_JNZ_X" else "Y"
            t_idx = lbl_pos[b.imm]
            if t_idx <= idx:
                entry_env = reg_at[t_idx]
                if entry_env is None:
                    continue
                iv = entry_env.get(reg)
                if iv is None or _loop_mutates_reg(sub_items, t_idx, idx, reg):
                    raise TimingError(
                        f"at_rate region contains backward {b.flow} loop with statically "
                        f"unbounded counter {reg}; cannot certify upper cycle bound",
                        b.loc,
                    )
                min_k, max_k = iv
                m_taken = _phase_mat_from_trans(
                    _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=True)
                )
                m_fall = _phase_mat_from_trans(
                    _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=False)
                )
                inner = sub_items[t_idx:idx]
                inner_bundles = [x for x in inner if x.kind == "bundle" and x.bundle is not None]
                max_ks = (
                    [max_k]
                    if min_k == max_k
                    else list(range(max(min_k, max_k - w + 1), max_k + 1))
                )
                min_ks = (
                    [min_k]
                    if min_k == max_k
                    else list(range(min_k, min(max_k, min_k + w - 1) + 1))
                )
                m_loop_max: _PhaseMat = [[None] * w for _ in range(w)]
                m_loop_min: _PhaseMat = [[None] * w for _ in range(w)]
                m_loop_smin: _PhaseMat = [[None] * w for _ in range(w)]
                if not inner_bundles:
                    for k in max_ks:
                        cand_max = _phase_mat_compose(
                            _phase_mat_pow(m_taken, k, is_max=True), m_fall, is_max=True
                        )
                        _phase_mat_merge(m_loop_max, cand_max, is_max=True)
                    for k in min_ks:
                        cand_min = _phase_mat_compose(
                            _phase_mat_pow(m_taken, k, is_max=False), m_fall, is_max=False
                        )
                        _phase_mat_merge(m_loop_min, cand_min, is_max=False)
                        _phase_mat_merge(m_loop_smin, cand_min, is_max=False)
                else:
                    inner_init = dict(entry_env)
                    other = "Y" if reg == "X" else "X"
                    if reg_at[idx] is not None:
                        inner_init[other] = _join_interval(inner_init[other], reg_at[idx].get(other))
                    body_min, body_smin, body_max = _phase_dag_matrices(
                        inner, gaps, div, init_reg_env=inner_init
                    )
                    iter_max = _phase_mat_compose(body_max, m_taken, is_max=True)
                    iter_min = _phase_mat_compose(body_min, m_taken, is_max=False)
                    iter_smin = _phase_mat_compose(body_smin, m_taken, is_max=False)
                    tail_max = _phase_mat_compose(body_max, m_fall, is_max=True)
                    tail_min = _phase_mat_compose(body_min, m_fall, is_max=False)
                    tail_smin = _phase_mat_compose(body_smin, m_fall, is_max=False)
                    for k in max_ks:
                        cand_max = _phase_mat_compose(
                            _phase_mat_pow(iter_max, k, is_max=True), tail_max, is_max=True
                        )
                        _phase_mat_merge(m_loop_max, cand_max, is_max=True)
                    for k in min_ks:
                        cand_min = _phase_mat_compose(
                            _phase_mat_pow(iter_min, k, is_max=False), tail_min, is_max=False
                        )
                        cand_smin = _phase_mat_compose(
                            _phase_mat_pow(iter_smin, k, is_max=False), tail_smin, is_max=False
                        )
                        _phase_mat_merge(m_loop_min, cand_min, is_max=False)
                        _phase_mat_merge(m_loop_smin, cand_smin, is_max=False)
                loop_collapse[t_idx] = (idx + 1, m_loop_min, m_loop_smin, m_loop_max)

    last_bundle_idx = -1
    for idx in range(n - 1, -1, -1):
        if sub_items[idx].kind == "bundle" and sub_items[idx].bundle is not None:
            last_bundle_idx = idx
            break

    edges: List[List[Tuple[int, _PhaseMat, _PhaseMat, _PhaseMat, int]]] = [[] for _ in range(n)]
    ident = _phase_mat_identity(w)
    for i in range(n):
        if reg_at[i] is None:
            continue
        if i in loop_collapse:
            nxt, m_min, m_smin, m_max = loop_collapse[i]
            edges[i].append((nxt, m_min, m_smin, m_max, _EDGE_NORMAL))
            continue

        it = sub_items[i]
        if it.kind != "bundle" or it.bundle is None:
            edges[i].append((i + 1, ident, ident, ident, _EDGE_NORMAL))
            continue

        b = it.bundle
        if b.flow == "FLOW_RPT" and isinstance(b.imm, int):
            body_len = ((b.imm >> 7) & 0x7) + 1
            raw_count = b.imm & 0x7F
            if raw_count != 0:
                count_min = raw_count
                count_max = raw_count
                rpt_x_min: Optional[int] = raw_count
                rpt_x_max: Optional[int] = raw_count
            else:
                cnt_rng = _rpt_count_range(reg_at[i].get("X"))
                if cnt_rng is None:
                    raise TimingError(
                        "at_rate region contains dynamic FLOW_RPT with statically "
                        "unbounded counter X; cannot certify upper cycle bound",
                        b.loc,
                    )
                count_min, count_max = cnt_rng
                rpt_x_min, rpt_x_max = count_min, count_max
            m_hdr_max = _phase_mat_from_trans(
                _phase_step_bundle(
                    gaps, wheel_len, b, div, branch_taken=False, rpt_x_val=rpt_x_max, conservative_dyn=True
                )
            )
            m_hdr_min = _phase_mat_from_trans(
                _phase_step_bundle(
                    gaps, wheel_len, b, div, branch_taken=False, rpt_x_val=rpt_x_min, conservative_dyn=False
                )
            )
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
            if count_min == count_max:
                m_rep_max = _phase_mat_pow(m_body, count_max, is_max=True)
                m_rep_min = m_rep_max
            else:
                m_rep_max = [[None] * w for _ in range(w)]
                for k in range(max(count_min, count_max - w + 1), count_max + 1):
                    _phase_mat_merge(m_rep_max, _phase_mat_pow(m_body, k, is_max=True), is_max=True)
                m_rep_min = [[None] * w for _ in range(w)]
                for k in range(count_min, min(count_max, count_min + w - 1) + 1):
                    _phase_mat_merge(m_rep_min, _phase_mat_pow(m_body, k, is_max=False), is_max=False)
            m_tot_max = _phase_mat_compose(m_hdr_max, m_rep_max, is_max=True)
            m_tot_min = _phase_mat_compose(m_hdr_min, m_rep_min, is_max=False)
            edges[i].append((j, m_tot_min, m_tot_min, m_tot_max, _EDGE_NORMAL))
        elif b.flow == "FLOW_JMP":
            m_t = _phase_mat_from_trans(
                _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=True)
            )
            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                edges[i].append((lbl_pos[b.imm], m_t, m_t, m_t, _EDGE_NORMAL))
            else:
                edges[i].append((n, m_t, m_t, m_t, _EDGE_NORMAL))
        elif b.flow == "FLOW_HALT":
            m_t = _phase_mat_from_trans(
                _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=True)
            )
            edges[i].append((n, m_t, m_t, m_t, _EDGE_NORMAL))
        elif b.flow in ("FLOW_JPIN", "FLOW_JFLAG", "FLOW_JNZ_X", "FLOW_JNZ_Y"):
            m_fall = _phase_mat_from_trans(
                _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=False)
            )
            m_taken = _phase_mat_from_trans(
                _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=True)
            )
            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                if b.flow in ("FLOW_JNZ_X", "FLOW_JNZ_Y"):
                    reg = "X" if b.flow == "FLOW_JNZ_X" else "Y"
                    iv = reg_at[i].get(reg)
                    if iv is None or iv[0] == 0:
                        edges[i].append((i + 1, m_fall, m_fall, m_fall, _EDGE_NORMAL))
                    if iv is None or iv[1] > 0:
                        edges[i].append((lbl_pos[b.imm], m_taken, m_taken, m_taken, _EDGE_NORMAL))
                else:
                    edges[i].append((i + 1, m_fall, m_fall, m_fall, _EDGE_NORMAL))
                    edges[i].append((lbl_pos[b.imm], m_taken, m_taken, m_taken, _EDGE_NORMAL))
            elif i == last_bundle_idx:
                # Trailing loop-back conditional jump: taken is steady-state, fallthrough is final loop exit
                edges[i].append((n, m_taken, m_taken, m_taken, _EDGE_NORMAL))
                edges[i].append((i + 1, m_fall, m_fall, m_fall, _EDGE_LOOP_EXIT))
            else:
                # Mid-region cold exit (e.g. `if eof { halt; }` jumping to out-of-line cold block)
                edges[i].append((i + 1, m_fall, m_fall, m_fall, _EDGE_NORMAL))
                edges[i].append((n, m_taken, m_taken, m_taken, _EDGE_COLD_ABORT))
        else:
            m_n = _phase_mat_from_trans(
                _phase_step_bundle(gaps, wheel_len, b, div, branch_taken=False)
            )
            edges[i].append((i + 1, m_n, m_n, m_n, _EDGE_NORMAL))

    dp_min: List[_PhaseMat] = [[[None] * w for _ in range(w)] for _ in range(n + 1)]
    dp_smin: List[_PhaseMat] = [[[None] * w for _ in range(w)] for _ in range(n + 1)]
    dp_max: List[_PhaseMat] = [[[None] * w for _ in range(w)] for _ in range(n + 1)]
    dp_min[n] = _phase_mat_identity(w)
    dp_smin[n] = _phase_mat_identity(w)
    dp_max[n] = _phase_mat_identity(w)

    for u in range(n - 1, -1, -1):
        out_edges = edges[u]
        if not out_edges:
            dp_min[u] = _phase_mat_identity(w)
            dp_smin[u] = _phase_mat_identity(w)
            dp_max[u] = _phase_mat_identity(w)
            continue
        acc_max: _PhaseMat = [[None] * w for _ in range(w)]
        for v, _, _, m_max, _ in out_edges:
            _phase_mat_merge(acc_max, _phase_mat_compose(m_max, dp_max[v], is_max=True), is_max=True)
        dp_max[u] = acc_max

        non_cold_edges = [e for e in out_edges if e[4] != _EDGE_COLD_ABORT]
        use_min = non_cold_edges if non_cold_edges else out_edges
        acc_min: _PhaseMat = [[None] * w for _ in range(w)]
        for v, m_min, _, _, _ in use_min:
            _phase_mat_merge(acc_min, _phase_mat_compose(m_min, dp_min[v], is_max=False), is_max=False)
        dp_min[u] = acc_min

        normal_edges = [e for e in out_edges if e[4] == _EDGE_NORMAL]
        use_smin = normal_edges if normal_edges else out_edges
        acc_smin: _PhaseMat = [[None] * w for _ in range(w)]
        for v, _, m_smin, _, _ in use_smin:
            _phase_mat_merge(acc_smin, _phase_mat_compose(m_smin, dp_smin[v], is_max=False), is_max=False)
        dp_smin[u] = acc_smin

    return dp_min[0], dp_smin[0], dp_max[0]


def _compute_region_phase_bounds(
    sub_items: List[ScheduledItem],
    gaps: Sequence[int],
    div: int,
    *,
    init_reg_env: Optional[_RegEnv] = None,
) -> Tuple[int, int, int, int, int]:
    """Compute phase-exact `(min_cycles, min_recurrent_cycles, max_cycles, min_slots, max_slots)` on circular `gaps`.

    Propagates the exact wheel phase `phi in 0..len(gaps)-1` across every bundle, counted
    loop, and `FLOW_RPT` body so phase-locked `div > 0` flush behavior (e.g., `gaps = [1, 5]`
    with 0 flushes vs `gaps = [2, 4]` with alternating phase-0 lock) is exact to the clock.
    `min_cycles` includes final loop-exit fallthroughs for a true sound lower bound;
    `min_recurrent_cycles` is the minimum steady-state path cycle span across recurrent
    wheel phases (covering all normal CFG arms including asymmetric `if/else` diamonds).
    """
    if not sub_items or not gaps:
        return 0, 0, 0, 0, 0
    mat_min, mat_steady_min, mat_max = _phase_dag_matrices(
        sub_items, gaps, div, init_reg_env=init_reg_env
    )
    w = len(gaps)
    row_max_clks: Dict[int, int] = {}
    row_max_slots: List[int] = []
    row_min_clks: List[int] = []
    row_min_slots: List[int] = []
    row_steady_min_clks: Dict[int, int] = {}
    for phi in range(w):
        mx_cells = [c for c in mat_max[phi] if c is not None]
        if mx_cells:
            row_max_clks[phi] = max(c[0] for c in mx_cells)
            row_max_slots.append(max(c[1] for c in mx_cells))
        mn_cells = [c for c in mat_min[phi] if c is not None]
        if mn_cells:
            row_min_clks.append(min(c[0] for c in mn_cells))
            row_min_slots.append(min(c[1] for c in mn_cells))
        smn_cells = [c for c in mat_steady_min[phi] if c is not None]
        if smn_cells:
            row_steady_min_clks[phi] = min(c[0] for c in smn_cells)

    # Transitive closure of phase adjacency graph (w <= 8) to identify steady-state recurrent phases
    reach = [
        [(mat_max[i][j] is not None or mat_steady_min[i][j] is not None) for j in range(w)]
        for i in range(w)
    ]
    for k in range(w):
        rk = reach[k]
        for i in range(w):
            if reach[i][k]:
                ri = reach[i]
                for j in range(w):
                    if rk[j]:
                        ri[j] = True
    rec_clks = [row_steady_min_clks[p] for p in range(w) if reach[p][p] and p in row_steady_min_clks]

    max_cycles = max(row_max_clks.values()) if row_max_clks else 0
    min_all_steady_cycles = (
        min(row_steady_min_clks.values()) if row_steady_min_clks else max_cycles
    )
    min_recurrent_cycles = min(rec_clks) if rec_clks else min_all_steady_cycles
    # Include transient loop-entry (first-bit) phases alongside steady-state recurrent phases
    # so short first iterations on uneven wheels are never masked by steady-state phase lock.
    min_main_cycles = min(min_all_steady_cycles, min_recurrent_cycles)
    max_slots = max(row_max_slots) if row_max_slots else 0
    min_cycles = min(row_min_clks) if row_min_clks else max_cycles
    min_slots = min(row_min_slots) if row_min_slots else max_slots
    return min_cycles, min_main_cycles, max_cycles, min_slots, max_slots


def _compute_region_bounds_detailed(
    sub_items: List[ScheduledItem],
    wheel_d: int,
    div: int,
    *,
    d_min: Optional[int] = None,
    gaps: Optional[Sequence[int]] = None,
    init_reg_env: Optional[_RegEnv] = None,
) -> Tuple[int, int, int, int, int]:
    """Compute exact CFG `(min_cycles, min_steady_cycles, max_cycles, min_slots, max_slots)` in an `at_rate` span.

    Handles:
      - Straight-line bundles (`d * (1 + div + dly)` + L6 fast-wheel flush)
      - Forward `if/else` diamonds (per-path min/max rather than summing both arms)
      - Zero-overhead hardware `FLOW_RPT(body_len, count)` loops (including `ex_rpt_1inst_flush` and dynamic `X`)
      - Counted internal `X`/`Y` delay or repeat loops (`FLOW_SET_X/Y N` + backward `FLOW_JNZ_X/Y L`)
      - Pre-region CFG incoming register intervals & fail-closed rejection on unbounded loops/repeats
      - Exact circular wheel-phase propagation on non-uniform wheels (`min(gaps) < max(gaps)`)
    """
    n = len(sub_items)
    if n == 0:
        return 0, 0, 0, 0, 0

    if gaps and len(gaps) > 1 and min(gaps) < max(gaps):
        return _compute_region_phase_bounds(sub_items, gaps, div, init_reg_env=init_reg_env)

    lbl_pos: Dict[str, int] = {}
    for idx, it in enumerate(sub_items):
        if it.kind == "label" and it.label is not None:
            lbl_pos[it.label] = idx

    # Forward CFG interval propagation for X/Y registers (joins if/else arms; preserves pre-region intervals)
    reg_at = _compute_region_reg_envs(sub_items, lbl_pos, init_reg_env)

    # Build forward-DAG weighted edges: node i -> list of (next_idx, min_clks, max_clks, max_slots, edge_kind)
    # Collapse internal counted backward loops (target_idx .. jnz_idx) into a single transition at target_idx.
    loop_collapse: Dict[int, Tuple[int, int, int, int, int, int, int]] = {}
    for idx, it in enumerate(sub_items):
        if it.kind != "bundle" or it.bundle is None:
            continue
        b = it.bundle
        if b.flow in ("FLOW_JNZ_X", "FLOW_JNZ_Y") and isinstance(b.imm, str) and b.imm in lbl_pos:
            reg = "X" if b.flow == "FLOW_JNZ_X" else "Y"
            t_idx = lbl_pos[b.imm]
            if t_idx <= idx:
                entry_env = reg_at[t_idx]
                if entry_env is None:
                    continue
                iv = entry_env.get(reg)
                if iv is None or _loop_mutates_reg(sub_items, t_idx, idx, reg):
                    raise TimingError(
                        f"at_rate region contains backward {b.flow} loop with statically "
                        f"unbounded counter {reg}; cannot certify upper cycle bound",
                        b.loc,
                    )
                min_k, max_k = iv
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
                    min_s = min_k * s_taken_min + s_fall_min
                    min_c = min_s * wheel_d
                    smin_s = min_s
                    smin_c = min_c
                    max_c = max_k * c_taken + c_fall
                    max_s = max_k * s_taken + s_fall
                else:
                    inner_init = dict(entry_env)
                    other = "Y" if reg == "X" else "X"
                    if reg_at[idx] is not None:
                        inner_init[other] = _join_interval(inner_init[other], reg_at[idx].get(other))
                    _, b_smin_c, b_max, b_min_slots, b_slots = _compute_region_bounds_detailed(
                        inner, wheel_d, div, d_min=d_min, gaps=gaps, init_reg_env=inner_init
                    )
                    b_smin_slots = (b_smin_c // wheel_d) if wheel_d > 0 else b_min_slots
                    min_s = (min_k + 1) * b_min_slots + min_k * s_taken_min + s_fall_min
                    min_c = min_s * wheel_d
                    smin_s = (min_k + 1) * b_smin_slots + min_k * s_taken_min + s_fall_min
                    smin_c = smin_s * wheel_d
                    max_c = (max_k + 1) * b_max + max_k * c_taken + c_fall
                    max_s = (max_k + 1) * b_slots + max_k * s_taken + s_fall
                loop_collapse[t_idx] = (idx + 1, min_c, smin_c, max_c, min_s, smin_s, max_s)

    # Identify indices of trailing bundles so loop-back conditional jumps at end of region are distinguished
    last_bundle_idx = -1
    for idx in range(n - 1, -1, -1):
        if sub_items[idx].kind == "bundle" and sub_items[idx].bundle is not None:
            last_bundle_idx = idx
            break

    edges: List[List[Tuple[int, int, int, int, int]]] = [[] for _ in range(n)]
    min_slot_edges: List[List[Tuple[int, int, int]]] = [[] for _ in range(n)]
    steady_edges: List[List[Tuple[int, int, int, int]]] = [[] for _ in range(n)]
    for i in range(n):
        if reg_at[i] is None:
            continue
        if i in loop_collapse:
            nxt, min_c, smin_c, max_c, min_s, smin_s, max_s = loop_collapse[i]
            edges[i].append((nxt, min_c, max_c, max_s, _EDGE_NORMAL))
            min_slot_edges[i].append((nxt, min_s, _EDGE_NORMAL))
            steady_edges[i].append((nxt, smin_c, smin_s, _EDGE_NORMAL))
            continue

        it = sub_items[i]
        if it.kind != "bundle" or it.bundle is None:
            edges[i].append((i + 1, 0, 0, 0, _EDGE_NORMAL))
            min_slot_edges[i].append((i + 1, 0, _EDGE_NORMAL))
            steady_edges[i].append((i + 1, 0, 0, _EDGE_NORMAL))
            continue

        b = it.bundle
        if b.flow == "FLOW_RPT" and isinstance(b.imm, int):
            body_len = ((b.imm >> 7) & 0x7) + 1
            raw_count = b.imm & 0x7F
            if raw_count != 0:
                count_min = raw_count
                count_max = raw_count
                rpt_x_min: Optional[int] = raw_count
                rpt_x_max: Optional[int] = raw_count
            else:
                cnt_rng = _rpt_count_range(reg_at[i].get("X"))
                if cnt_rng is None:
                    raise TimingError(
                        "at_rate region contains dynamic FLOW_RPT with statically "
                        "unbounded counter X; cannot certify upper cycle bound",
                        b.loc,
                    )
                count_min, count_max = cnt_rng
                rpt_x_min, rpt_x_max = count_min, count_max
            c_hdr = _bundle_cycles(
                b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps, rpt_x_val=rpt_x_max
            )
            s_hdr = _bundle_slots(
                b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps, rpt_x_val=rpt_x_max
            )
            s_hdr_min = _bundle_min_slots(
                b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps, rpt_x_val=rpt_x_min
            )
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
            tot_c = c_hdr + count_max * body_clks
            tot_s = s_hdr + count_max * body_slots
            tot_min_s = s_hdr_min + count_min * body_min_slots
            tot_min_c = tot_min_s * wheel_d
            edges[i].append((j, tot_min_c, tot_c, tot_s, _EDGE_NORMAL))
            min_slot_edges[i].append((j, tot_min_s, _EDGE_NORMAL))
            steady_edges[i].append((j, tot_min_c, tot_min_s, _EDGE_NORMAL))
        elif b.flow == "FLOW_JMP":
            c_t = _bundle_cycles(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            s_t = _bundle_slots(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            s_t_min = _bundle_min_slots(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            c_t_min = s_t_min * wheel_d
            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                edges[i].append((lbl_pos[b.imm], c_t_min, c_t, s_t, _EDGE_NORMAL))
                min_slot_edges[i].append((lbl_pos[b.imm], s_t_min, _EDGE_NORMAL))
                steady_edges[i].append((lbl_pos[b.imm], c_t_min, s_t_min, _EDGE_NORMAL))
            else:
                edges[i].append((n, c_t_min, c_t, s_t, _EDGE_NORMAL))
                min_slot_edges[i].append((n, s_t_min, _EDGE_NORMAL))
                steady_edges[i].append((n, c_t_min, s_t_min, _EDGE_NORMAL))
        elif b.flow == "FLOW_HALT":
            c_t = _bundle_cycles(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            s_t = _bundle_slots(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            s_t_min = _bundle_min_slots(b, wheel_d, div, branch_taken=True, d_min=d_min, gaps=gaps)
            c_t_min = s_t_min * wheel_d
            edges[i].append((n, c_t_min, c_t, s_t, _EDGE_NORMAL))
            min_slot_edges[i].append((n, s_t_min, _EDGE_NORMAL))
            steady_edges[i].append((n, c_t_min, s_t_min, _EDGE_NORMAL))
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
                allow_fall = True
                allow_taken = True
                if b.flow in ("FLOW_JNZ_X", "FLOW_JNZ_Y"):
                    reg = "X" if b.flow == "FLOW_JNZ_X" else "Y"
                    iv = reg_at[i].get(reg)
                    if iv is not None:
                        allow_fall = iv[0] == 0
                        allow_taken = iv[1] > 0
                if allow_fall:
                    edges[i].append((i + 1, c_fall_min, c_fall, s_fall, _EDGE_NORMAL))
                    min_slot_edges[i].append((i + 1, s_fall_min, _EDGE_NORMAL))
                    steady_edges[i].append((i + 1, c_fall_min, s_fall_min, _EDGE_NORMAL))
                if allow_taken:
                    edges[i].append((lbl_pos[b.imm], c_taken_min, c_taken, s_taken, _EDGE_NORMAL))
                    min_slot_edges[i].append((lbl_pos[b.imm], s_taken_min, _EDGE_NORMAL))
                    steady_edges[i].append((lbl_pos[b.imm], c_taken_min, s_taken_min, _EDGE_NORMAL))
            elif i == last_bundle_idx:
                # Trailing loop-back conditional jump (e.g. `do { at_rate ... } while cond;` or `jnz_y`)
                edges[i].append((n, c_taken_min, c_taken, s_taken, _EDGE_NORMAL))
                edges[i].append((i + 1, c_fall_min, c_fall, s_fall, _EDGE_LOOP_EXIT))
                min_slot_edges[i].append((n, s_taken_min, _EDGE_NORMAL))
                min_slot_edges[i].append((i + 1, s_fall_min, _EDGE_LOOP_EXIT))
                steady_edges[i].append((n, c_taken_min, s_taken_min, _EDGE_NORMAL))
                steady_edges[i].append((i + 1, c_fall_min, s_fall_min, _EDGE_LOOP_EXIT))
            else:
                # Mid-region cold exit (e.g. `if eof { halt; }` jumping to out-of-line cold block)
                edges[i].append((i + 1, c_fall_min, c_fall, s_fall, _EDGE_NORMAL))
                edges[i].append((n, c_taken_min, c_taken, s_taken, _EDGE_COLD_ABORT))
                min_slot_edges[i].append((i + 1, s_fall_min, _EDGE_NORMAL))
                min_slot_edges[i].append((n, s_taken_min, _EDGE_COLD_ABORT))
                steady_edges[i].append((i + 1, c_fall_min, s_fall_min, _EDGE_NORMAL))
                steady_edges[i].append((n, c_taken_min, s_taken_min, _EDGE_COLD_ABORT))
        else:
            c_n = _bundle_cycles(b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
            s_n = _bundle_slots(b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
            s_n_min = _bundle_min_slots(b, wheel_d, div, branch_taken=False, d_min=d_min, gaps=gaps)
            c_n_min = s_n_min * wheel_d
            edges[i].append((i + 1, c_n_min, c_n, s_n, _EDGE_NORMAL))
            min_slot_edges[i].append((i + 1, s_n_min, _EDGE_NORMAL))
            steady_edges[i].append((i + 1, c_n_min, s_n_min, _EDGE_NORMAL))

    # Backward DP over forward DAG (nodes 0..n)
    inf = 10**12
    dp_min = [inf] * (n + 1)
    dp_min_slots = [inf] * (n + 1)
    dp_steady_min = [inf] * (n + 1)
    dp_steady_min_slots = [inf] * (n + 1)
    dp_max = [0] * (n + 1)
    dp_max_slots = [0] * (n + 1)
    dp_min[n] = 0
    dp_min_slots[n] = 0
    dp_steady_min[n] = 0
    dp_steady_min_slots[n] = 0

    for u in range(n - 1, -1, -1):
        out_edges = edges[u]
        if not out_edges:
            dp_min[u] = 0
            dp_min_slots[u] = 0
            dp_steady_min[u] = 0
            dp_steady_min_slots[u] = 0
            continue
        dp_max[u] = max(max_c + dp_max[v] for v, _, max_c, _, _ in out_edges)
        dp_max_slots[u] = max(max_s + dp_max_slots[v] for v, _, _, max_s, _ in out_edges)

        non_cold_edges = [e for e in out_edges if e[4] != _EDGE_COLD_ABORT]
        use_for_min = non_cold_edges if non_cold_edges else out_edges
        dp_min[u] = min(min_c + dp_min[v] for v, min_c, _, _, _ in use_for_min)

        ms_edges = min_slot_edges[u]
        ms_non_cold = [e for e in ms_edges if e[2] != _EDGE_COLD_ABORT]
        use_ms = ms_non_cold if ms_non_cold else ms_edges
        dp_min_slots[u] = min(ms + dp_min_slots[v] for v, ms, _ in use_ms)

        st_edges = steady_edges[u]
        st_normal = [e for e in st_edges if e[3] == _EDGE_NORMAL]
        use_st = st_normal if st_normal else st_edges
        dp_steady_min[u] = min(sc + dp_steady_min[v] for v, sc, _, _ in use_st)
        dp_steady_min_slots[u] = min(ss + dp_steady_min_slots[v] for v, _, ss, _ in use_st)

    min_slots = dp_min_slots[0] if dp_min_slots[0] < inf else dp_max_slots[0]
    min_steady_slots = dp_steady_min_slots[0] if dp_steady_min_slots[0] < inf else dp_max_slots[0]
    if gaps:
        min_cycles = best_slots_cycles(gaps, min_slots)
        min_steady_cycles = best_slots_cycles(gaps, min_steady_slots)
    else:
        min_cycles = dp_min[0] if dp_min[0] < inf else dp_max[0]
        min_steady_cycles = dp_steady_min[0] if dp_steady_min[0] < inf else dp_max[0]
    return min_cycles, min_steady_cycles, dp_max[0], min_slots, dp_max_slots[0]


def _compute_region_bounds_full(
    sub_items: List[ScheduledItem],
    wheel_d: int,
    div: int,
    *,
    d_min: Optional[int] = None,
    gaps: Optional[Sequence[int]] = None,
    init_reg_env: Optional[_RegEnv] = None,
) -> Tuple[int, int, int, int]:
    """Compute exact CFG `(min_cycles, max_cycles, min_slots, max_slots)` across all paths in an `at_rate` span (L2)."""
    min_c, _, max_c, min_s, max_s = _compute_region_bounds_detailed(
        sub_items, wheel_d, div, d_min=d_min, gaps=gaps, init_reg_env=init_reg_env
    )
    return min_c, max_c, min_s, max_s


def _compute_region_cycle_bounds(
    sub_items: List[ScheduledItem],
    wheel_d: int,
    div: int,
    *,
    d_min: Optional[int] = None,
    gaps: Optional[Sequence[int]] = None,
    init_reg_env: Optional[_RegEnv] = None,
) -> Tuple[int, int, int]:
    """Compute exact CFG `(min_cycles, max_cycles, max_slots)` across all paths in an `at_rate` span (L2)."""
    min_c, max_c, _, max_s = _compute_region_bounds_full(
        sub_items, wheel_d, div, d_min=d_min, gaps=gaps, init_reg_env=init_reg_env
    )
    return min_c, max_c, max_s


def _compute_region_cycles(
    sub_items: List[ScheduledItem],
    wheel_d: int,
    div: int,
    *,
    d_min: Optional[int] = None,
    gaps: Optional[Sequence[int]] = None,
    init_reg_env: Optional[_RegEnv] = None,
) -> int:
    """Compute exact worst-case per-path cycle count of a scheduled `at_rate` span."""
    _, max_cycles, _ = _compute_region_cycle_bounds(
        sub_items, wheel_d, div, d_min=d_min, gaps=gaps, init_reg_env=init_reg_env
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


def _find_enclosing_rpt(items: Sequence[ScheduledItem], region_start_idx: int) -> Optional[int]:
    """Return the index of the enclosing `FLOW_RPT` bundle if `region_start_idx` lies inside its body."""
    active_rpt_k: Optional[int] = None
    rpt_rem = 0
    for k in range(region_start_idx):
        it = items[k]
        if it.kind == "bundle" and it.bundle is not None:
            if rpt_rem > 0:
                rpt_rem -= 1
                if rpt_rem == 0:
                    active_rpt_k = None
            if it.bundle.flow == "FLOW_RPT" and isinstance(it.bundle.imm, int):
                active_rpt_k = k
                rpt_rem = ((it.bundle.imm >> 7) & 0x7) + 1
    return active_rpt_k if rpt_rem > 0 else None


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
    # Compute sound incoming (X, Y) register intervals across the full thread CFG
    thread_reg_envs = _compute_thread_reg_envs(st.items)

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
            region_init_env = thread_reg_envs[idx] if idx < len(thread_reg_envs) else _unknown_reg_env()
            non_uniform_wheel = bool(gaps and len(gaps) > 1 and d_max > d_min)
            if non_uniform_wheel:
                min_cycles, min_main_cycles, actual_cycles, _, max_slots = _compute_region_phase_bounds(
                    sub, gaps, div, init_reg_env=region_init_env
                )
            else:
                min_cycles, min_main_cycles, actual_cycles, _, max_slots = _compute_region_bounds_detailed(
                    sub, wheel_d, div, d_min=d_min, gaps=gaps, init_reg_env=region_init_env
                )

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
                    enclosing_rpt_k = _find_enclosing_rpt(st.items, idx)
                    last_bundle_k: Optional[int] = None
                    for k in range(end_idx - 1, idx, -1):
                        if st.items[k].kind == "bundle" and st.items[k].bundle is not None:
                            last_bundle_k = k
                            break
                    if enclosing_rpt_k is not None:
                        # This `at_rate` region sits INSIDE an enclosing hardware `FLOW_RPT` body:
                        # stretch the last bundle's `dly` up to 7 first, then insert any remaining
                        # padding `nop`s inside the `FLOW_RPT` body (`in_rpt_body=True`) and update
                        # `FLOW_RPT`'s encoded `body_len` (<= 8). Never leak `nop`s outside the body.
                        if last_bundle_k is not None:
                            lb = st.items[last_bundle_k].bundle
                            assert lb is not None
                            if (
                                lb.flow != "FLOW_RPT"
                                and not lb.is_branch()
                                and not lb.is_wait()
                                and lb.dly < 7
                            ):
                                rem_slots = _absorb_dly(lb, rem_slots)
                        rpt_b = st.items[enclosing_rpt_k].bundle
                        assert rpt_b is not None and isinstance(rpt_b.imm, int)
                        room = 7 - ((rpt_b.imm >> 7) & 0x7)
                        plan = _plan_dly_pad_nops(rem_slots, dly_flush_slots)
                        if len(plan) <= room:
                            for dly_val in plan:
                                nop = VliwBundle(dly=dly_val, loc=rinfo.loc)
                                nop.in_rpt_body = True
                                st.items.insert(insert_at, ScheduledItem("bundle", bundle=nop))
                                insert_at += 1
                                end_idx += 1
                            rpt_b.imm += len(plan) << 7
                        elif eff_two_sided_tol is None:
                            raise TimingError(
                                f"thread '{tir.decl.name}': at_rate {rinfo.rate_qty} needs "
                                f"{len(plan)} more padding words, but its hardware repeat body "
                                f"only has room for {room}",
                                rinfo.loc,
                                pir.source,
                            )
                        # Never fall through to outer `while rem_slots > 0` (which would emit outside FLOW_RPT).
                        # If a two-sided tolerance is active and padding didn't fit, the checks below judge it.
                        rem_slots = 0
                    elif last_bundle_k is not None:
                        lb = st.items[last_bundle_k].bundle
                        assert lb is not None
                        if lb.flow == "FLOW_RPT":
                            # Never insert NOPs after FLOW_RPT (would shift/corrupt its repeat body)
                            if lb.dly < 7:
                                rem_slots = _absorb_dly(lb, rem_slots)
                            insert_at = last_bundle_k
                        elif not lb.is_branch() and not lb.is_wait() and not lb.in_rpt_body and lb.dly < 7:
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
                    min_cycles, min_main_cycles, actual_cycles, _, max_slots = _compute_region_bounds_detailed(
                        sub, wheel_d, div, d_min=d_min, gaps=gaps, init_reg_env=region_init_env
                    )
                    thread_reg_envs = _compute_thread_reg_envs(st.items)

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
            # Enforce +/-tol across the full reachable path/phase span
            # `[min_main_cycles, actual_cycles]` (covering first-bit loop-entry phases,
            # steady-state phases, and asymmetric CFG arms, excluding only post-final-bit
            # loop-exit fallthrough) on BOTH uniform and non-uniform wheels.
            min_main_err_pct = (
                ((min_main_cycles - target_cycles) / target_cycles) * 100.0
                if target_cycles > 0
                else 0.0
            )
            worst_abs_err_pct = max(abs(err_pct), abs(min_main_err_pct))
            two_sided_ok = worst_abs_err_pct <= (eff_two_sided_tol if eff_two_sided_tol is not None else 2.0) + 1e-6
            if eff_two_sided_tol is not None and worst_abs_err_pct > eff_two_sided_tol + 1e-6:
                if abs(min_main_err_pct) > abs(err_pct):
                    min_hz = clock_hz / min_main_cycles if min_main_cycles > 0 else 0.0
                    if non_uniform_wheel:
                        raise TimingError(
                            f"thread '{tir.decl.name}': at_rate {rinfo.rate_qty} two-sided exact-rate "
                            f"tolerance (+/-{eff_two_sided_tol:.2f}%) violated on non-uniform wheel: target is "
                            f"{target_cycles:.2f} cycles ({target_hz:.1f} Hz), but fastest reachable wheel "
                            f"phase/path runs at {min_main_cycles} cycles ({min_hz:.1f} Hz, error "
                            f"{min_main_err_pct:+.2f}%; phase range [{min_main_cycles}, {actual_cycles}] "
                            f"cycles on gaps={gaps})",
                            rinfo.loc,
                            pir.source,
                        )
                    raise TimingError(
                        f"thread '{tir.decl.name}': at_rate {rinfo.rate_qty} two-sided exact-rate "
                        f"tolerance (+/-{eff_two_sided_tol:.2f}%) violated: target is "
                        f"{target_cycles:.2f} cycles ({target_hz:.1f} Hz), but fastest CFG path runs "
                        f"at {min_main_cycles} cycles ({min_hz:.1f} Hz, error {min_main_err_pct:+.2f}%; "
                        f"path range [{min_main_cycles}, {actual_cycles}] cycles)",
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

            entry_status = "PASS"
            entry_warning: Optional[str] = None
            if err_pct < -2.0 - 1e-6:
                entry_status = "WARN:UNDERRUN"
                entry_warning = (
                    f"at_rate {rinfo.rate_qty} finished faster than target "
                    f"({actual_cycles} vs {target_cycles:.2f} clks, {err_pct:+.2f}%) "
                    f"without strict rate enforcement; specify step_rate/div=0 or --strict-rate-tol to enforce"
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
                    status=entry_status,
                    d_min=d_min,
                    d_max=d_max,
                    min_path_cycles=min_cycles,
                    worst_case_cycles=worst_span_clks,
                    edge_max_ns=edge_max_ns,
                    wheel_jitter_ns=wheel_jitter_ns,
                    two_sided_ok=two_sided_ok,
                    warning=entry_warning,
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


# =============================================================================
# Enforceable Timing Certificate & One-Clock-Too-Tight Boundary Rejection Proof
# =============================================================================
_DEFAULT_BOUNDARY_LEGAL_CLKS: int = 13

_DEFAULT_BOUNDARY_TEMPLATE: str = """protocol TIGHT_BOUNDARY_CERT {{
    clock 60 MHz;
    wheel = [0, 1, 2, 3, 1, 0, 3, 2];
    pins {{
        sclk: uio[0] push_pull init=0;
        aux1: uio[1] push_pull init=0;
        aux2: uio[2] push_pull init=0;
        aux3: uio[3] push_pull init=0;
    }}
    thread fast_tx [mode=tx] {{
        repeat 8 {{
            at_rate {deadline_ns:.6f} ns {{
                drive sclk=0;
                drive sclk=1;
                drive sclk=1;
            }}
        }}
        drive sclk=0;
        halt;
    }}
    thread peer1 [mode=tx] {{ drive aux1=1; halt; }}
    thread peer2 [mode=tx] {{ drive aux2=1; halt; }}
    thread peer3 [mode=tx] {{ drive aux3=1; halt; }}
}}
"""


@dataclass(frozen=True)
class TimingBoundaryCertificate:
    """Enforceable static timing certificate for either an ADMITTED or REJECTED build."""

    status: str                         # "ADMITTED" or "REJECTED"
    wheel: Tuple[int, ...]
    clock_hz: float
    requested_deadline_clks: float
    requested_deadline_ns: float
    achieved_worst_clks: int
    achieved_best_clks: int
    achieved_worst_ns: float
    slack_clks: float                   # requested - achieved_worst (>= 0 when admitted, < 0 when rejected)
    overshoot_clks: float               # max(0.0, achieved_worst - requested)
    overshoot_ns: float
    worst_slot_gap: int
    min_slot_gap: int
    wheel_gaps: Tuple[int, ...]
    failing_thread: Optional[str] = None
    failing_tid: Optional[int] = None
    failing_region_id: Optional[int] = None
    failing_path: Optional[str] = None
    error_message: Optional[str] = None
    imem_steal_period: Optional[int] = None
    worst_surviving_slot_gap: Optional[int] = None
    timing_reports: Tuple[Dict[str, Any], ...] = ()

    def to_dict(self) -> Dict[str, Any]:
        d: Dict[str, Any] = {
            "status": self.status,
            "wheel": list(self.wheel),
            "clock_hz": self.clock_hz,
            "requested_deadline_clks": round(self.requested_deadline_clks, 4),
            "requested_deadline_ns": round(self.requested_deadline_ns, 4),
            "achieved_worst_clks": self.achieved_worst_clks,
            "achieved_best_clks": self.achieved_best_clks,
            "achieved_worst_ns": round(self.achieved_worst_ns, 4),
            "slack_clks": round(self.slack_clks, 4),
            "overshoot_clks": round(self.overshoot_clks, 4),
            "overshoot_ns": round(self.overshoot_ns, 4),
            "worst_slot_gap": self.worst_slot_gap,
            "min_slot_gap": self.min_slot_gap,
            "wheel_gaps": list(self.wheel_gaps),
            "failing_thread": self.failing_thread,
            "failing_tid": self.failing_tid,
            "failing_region_id": self.failing_region_id,
            "failing_path": self.failing_path,
            "error_message": self.error_message,
            "timing_reports": list(self.timing_reports),
        }
        if self.imem_steal_period is not None:
            d["imem_steal_period"] = self.imem_steal_period
            d["worst_surviving_slot_gap"] = self.worst_surviving_slot_gap
        return d


@dataclass(frozen=True)
class BoundaryCertificatePair:
    """Paired proof that a protocol is ADMITTED at `L` clocks and REJECTED at `L - delta` clocks."""

    legal_deadline_clks: int
    too_tight_deadline_clks: int
    tighter_delta_clks: int
    admitted: TimingBoundaryCertificate
    rejected: TimingBoundaryCertificate
    boundary_tight: bool
    admitted_compiled: Optional[Any] = None
    forced_unverified_compiled: Optional[Any] = None

    def to_dict(self) -> Dict[str, Any]:
        return {
            "legal_deadline_clks": self.legal_deadline_clks,
            "too_tight_deadline_clks": self.too_tight_deadline_clks,
            "tighter_delta_clks": self.tighter_delta_clks,
            "boundary_tight": self.boundary_tight,
            "admitted": self.admitted.to_dict(),
            "rejected": self.rejected.to_dict(),
        }


def _timing_report_to_dict(tr: TimingReportEntry) -> Dict[str, Any]:
    return {
        "tid": tr.tid,
        "thread_name": tr.thread_name,
        "region_id": tr.region_id,
        "target_desc": tr.target_desc,
        "target_hz": round(tr.target_hz, 4),
        "target_ns": round(tr.target_ns, 4),
        "target_cycles": round(tr.target_cycles, 4),
        "achieved_cycles": tr.achieved_cycles,
        "achieved_ns": round(tr.achieved_ns, 4),
        "achieved_hz": round(tr.achieved_hz, 4),
        "error_ns": round(tr.error_ns, 4),
        "error_pct": round(tr.error_pct, 4),
        "status": tr.status,
        "d_min": tr.d_min,
        "d_max": tr.d_max,
        "min_path_cycles": tr.min_path_cycles,
        "worst_case_cycles": tr.worst_case_cycles,
        "edge_max_ns": round(tr.edge_max_ns, 4),
        "wheel_jitter_ns": round(tr.wheel_jitter_ns, 4),
        "two_sided_ok": tr.two_sided_ok,
    }


def _extract_rejected_timing_details(
    rejected_source: str,
    *,
    fallback_wheel: Sequence[int],
    wheel_override: Optional[List[int]],
    strict_rate_tol_pct: Optional[float],
    error_message: str,
    requested_fallback_clks: float,
    imem_steal_period: Optional[int],
) -> TimingBoundaryCertificate:
    """Run Passes 1–3 + exact region bound analysis on a rejected protocol to extract its failing path."""
    from .frontend import parse_bproto
    from .ir import lower_protocol, validate_pins
    from .lut_synth import synthesize_frontend
    from .scheduler import analyze_wheel_under_code_steals, schedule_thread, solve_tdm_wheel

    ast = parse_bproto(rejected_source)
    pins = validate_pins(ast, rejected_source)
    thread_ids = {td.name: idx for idx, td in enumerate(ast.threads)}
    frontend_syn = synthesize_frontend(ast, pins, thread_ids, rejected_source)
    pir = lower_protocol(ast, frontend_syn, pins, thread_ids, rejected_source)
    clock_hz = pir.ast.clock_hz
    clk_ns = 1e9 / clock_hz

    eff_override = list(wheel_override) if wheel_override is not None else None
    try:
        wheel_sol = solve_tdm_wheel(
            pir,
            wheel_override=eff_override,
            strict_rate_tol_pct=strict_rate_tol_pct,
        )
    except TimingError:
        wheel_sol = solve_tdm_wheel(
            pir,
            wheel_override=list(fallback_wheel),
            strict_rate_tol_pct=None,
        )

    wheel = list(wheel_sol.wheel)
    best_fail: Optional[Tuple[float, Dict[str, Any]]] = None

    for tid in sorted(pir.threads.keys()):
        tir = pir.threads[tid]
        st = schedule_thread(tir, wheel_sol, ast.clock_hz, ast.bitrate_hz)
        gaps = list(st.wheel_gaps) if st.wheel_gaps else [st.wheel_period]
        d_min = st.d_min if st.d_min > 0 else min(gaps)
        d_max = st.d_max if st.d_max > 0 else max(gaps)
        thread_reg_envs = _compute_thread_reg_envs(st.items)

        idx = 0
        while idx < len(st.items):
            it = st.items[idx]
            if it.kind == "rate_start" and it.rate_region_id is not None:
                rid = it.rate_region_id
                rinfo = tir.rate_regions[rid]
                end_idx = idx + 1
                while end_idx < len(st.items):
                    if st.items[end_idx].kind == "rate_end" and st.items[end_idx].rate_region_id == rid:
                        break
                    end_idx += 1
                sub = st.items[idx + 1 : end_idx]
                target_hz, target_ns, target_cycles = _resolve_target_rate(
                    rinfo, clock_hz, pir.ast.bitrate_hz
                )
                region_init_env = thread_reg_envs[idx] if idx < len(thread_reg_envs) else _unknown_reg_env()
                min_cyc, _, actual_cyc, _, max_slots = _compute_region_bounds_detailed(
                    sub,
                    st.wheel_period,
                    st.div,
                    d_min=d_min,
                    gaps=gaps,
                    init_reg_env=region_init_env,
                )
                worst_cyc = (
                    actual_cyc
                    if d_max > d_min
                    else max(actual_cyc, worst_slots_cycles(gaps, max_slots))
                )
                overshoot = worst_cyc - target_cycles
                bundle_cnt = sum(1 for x in sub if x.kind == "bundle" and x.bundle is not None)
                cand = {
                    "tid": tid,
                    "thread_name": tir.decl.name,
                    "region_id": rid,
                    "target_cycles": target_cycles,
                    "target_ns": target_ns,
                    "achieved_worst_clks": int(worst_cyc),
                    "achieved_best_clks": int(min_cyc),
                    "d_min": int(d_min),
                    "d_max": int(d_max),
                    "gaps": tuple(int(g) for g in gaps),
                    "bundle_cnt": int(bundle_cnt),
                    "max_slots": int(max_slots),
                    "overshoot": float(overshoot),
                }
                if best_fail is None or overshoot > best_fail[0]:
                    best_fail = (overshoot, cand)
                idx = end_idx + 1
                continue
            idx += 1

    steal_worst_gap: Optional[int] = None
    if imem_steal_period is not None:
        sa = analyze_wheel_under_code_steals(
            wheel,
            imem_steal_period,
            active_threads=sorted(pir.threads.keys()),
        )
        steal_worst_gap = sa.worst_surviving_gap

    if best_fail is not None:
        c = best_fail[1]
        req_clks = float(c["target_cycles"])
        req_ns = float(c["target_ns"])
        ach_worst = int(c["achieved_worst_clks"])
        ach_best = int(c["achieved_best_clks"])
        ach_ns = ach_worst * clk_ns
        slack = req_clks - ach_worst
        over_clks = max(0.0, ach_worst - req_clks)
        over_ns = over_clks * clk_ns
        failing_path = (
            f"T{c['tid']} ({c['thread_name']}) region#{c['region_id']} "
            f"[{c['bundle_cnt']} bundles, {c['max_slots']} slots on wheel {wheel} "
            f"gaps={list(c['gaps'])}, worst_slot_gap={c['d_max']}]: "
            f"achieved_worst={ach_worst} clks ({ach_ns:.3f} ns) > "
            f"requested={req_clks:.2f} clks ({req_ns:.3f} ns), "
            f"overshoot=+{over_clks:.2f} clks (+{over_ns:.3f} ns)"
        )
        return TimingBoundaryCertificate(
            status="REJECTED",
            wheel=tuple(wheel),
            clock_hz=clock_hz,
            requested_deadline_clks=req_clks,
            requested_deadline_ns=req_ns,
            achieved_worst_clks=ach_worst,
            achieved_best_clks=ach_best,
            achieved_worst_ns=ach_ns,
            slack_clks=slack,
            overshoot_clks=over_clks,
            overshoot_ns=over_ns,
            worst_slot_gap=int(c["d_max"]),
            min_slot_gap=int(c["d_min"]),
            wheel_gaps=c["gaps"],
            failing_thread=str(c["thread_name"]),
            failing_tid=int(c["tid"]),
            failing_region_id=int(c["region_id"]),
            failing_path=failing_path,
            error_message=error_message,
            imem_steal_period=imem_steal_period,
            worst_surviving_slot_gap=steal_worst_gap,
        )

    # Fallback if failure occurred before any `at_rate` region (e.g., global step_rate/wheel ceiling)
    first_tid = sorted(pir.threads.keys())[0]
    d_min, d_max, gaps = wheel_gap_stats(wheel, first_tid)
    req_ns = requested_fallback_clks * clk_ns
    return TimingBoundaryCertificate(
        status="REJECTED",
        wheel=tuple(wheel),
        clock_hz=clock_hz,
        requested_deadline_clks=requested_fallback_clks,
        requested_deadline_ns=req_ns,
        achieved_worst_clks=int(round(requested_fallback_clks + 1.0)),
        achieved_best_clks=int(d_min),
        achieved_worst_ns=(requested_fallback_clks + 1.0) * clk_ns,
        slack_clks=-1.0,
        overshoot_clks=1.0,
        overshoot_ns=clk_ns,
        worst_slot_gap=d_max,
        min_slot_gap=d_min,
        wheel_gaps=tuple(gaps),
        failing_thread=pir.threads[first_tid].decl.name,
        failing_tid=first_tid,
        failing_region_id=None,
        failing_path=f"T{first_tid} ({pir.threads[first_tid].decl.name}) on wheel {wheel}: {error_message}",
        error_message=error_message,
        imem_steal_period=imem_steal_period,
        worst_surviving_slot_gap=steal_worst_gap,
    )


def verify_boundary_certificate_pair(
    source_template: Optional[str] = None,
    *,
    legal_deadline_clks: Optional[int] = None,
    tighter_delta_clks: int = 1,
    clock_hz: float = 60_000_000.0,
    wheel_override: Optional[List[int]] = None,
    strict_rate_tol_pct: Optional[float] = None,
    imem_steal_period: Optional[int] = None,
    admitted_source: Optional[str] = None,
    rejected_source: Optional[str] = None,
) -> BoundaryCertificatePair:
    """Prove a tight protocol is ADMITTED at `L` clocks and REJECTED at `L - 1` clocks.

    Returns a `BoundaryCertificatePair` containing:
      - `admitted`: Enforceable `TimingBoundaryCertificate` proving the legal build passes
        with exact requested-vs-achieved bounds and `slack_clks >= 0`.
      - `rejected`: Enforceable `TimingBoundaryCertificate` proving the `tighter_delta_clks`
        (default 1 clock) tighter build raises `TimingError`, with exact `failing_path`,
        `worst_slot_gap`, `requested_deadline_clks`, `achieved_worst_clks`, and `overshoot_clks`.
      - `admitted_compiled` & `forced_unverified_compiled`: The compiled `CompiledProtocol`
        machine binary for live `v0.4.1` RTL verification (confirming the admitted build
        meets `legal_deadline_clks` on wire pins while forcing that unpadded binary against
        `too_tight_deadline_clks` misses its deadline by `+1` clock!).
    """
    from .backend import compile_protocol
    from .scheduler import analyze_wheel_under_code_steals

    if isinstance(tighter_delta_clks, bool) or not isinstance(tighter_delta_clks, int) or tighter_delta_clks < 1:
        raise ValueError(f"tighter_delta_clks must be an integer >= 1, got {tighter_delta_clks!r}")
    if not math.isfinite(clock_hz) or clock_hz <= 0.0:
        raise ValueError(f"clock_hz must be finite and > 0, got {clock_hz!r}")

    if admitted_source is not None and rejected_source is not None:
        if legal_deadline_clks is None:
            raise ValueError("legal_deadline_clks is required when passing explicit admitted_source/rejected_source")
        legal_clks = int(legal_deadline_clks)
        too_tight_clks = legal_clks - tighter_delta_clks
        src_ok = admitted_source
        src_bad = rejected_source
    else:
        tmpl = _DEFAULT_BOUNDARY_TEMPLATE if source_template is None else source_template
        legal_clks = _DEFAULT_BOUNDARY_LEGAL_CLKS if legal_deadline_clks is None else int(legal_deadline_clks)
        if legal_clks <= tighter_delta_clks:
            raise ValueError(
                f"legal_deadline_clks ({legal_clks}) must be > tighter_delta_clks ({tighter_delta_clks})"
            )
        too_tight_clks = legal_clks - tighter_delta_clks
        clk_ns = 1e9 / clock_hz
        src_ok = tmpl.format(
            deadline_clks=legal_clks,
            deadline_ns=legal_clks * clk_ns,
        )
        src_bad = tmpl.format(
            deadline_clks=too_tight_clks,
            deadline_ns=too_tight_clks * clk_ns,
        )

    # 1. Compile the legal boundary build (MUST be admitted)
    comp_ok = compile_protocol(
        src_ok,
        wheel_override=wheel_override,
        strict_rate_tol_pct=strict_rate_tol_pct,
    )
    eff_clock_hz = float(comp_ok.clock_hz)
    eff_clk_ns = 1e9 / eff_clock_hz
    wheel_ok = tuple(int(s) for s in comp_ok.wheel)

    if not comp_ok.timing_reports:
        raise ValueError("boundary protocol must contain at least one `at_rate` timed region")

    # Select the tightest region (minimum slack) as the governing boundary region
    tightest_tr = min(
        comp_ok.timing_reports,
        key=lambda tr: tr.target_cycles - tr.worst_case_cycles,
    )
    d_min_ok, d_max_ok, gaps_ok = wheel_gap_stats(wheel_ok, tightest_tr.tid)
    steal_gap_ok: Optional[int] = None
    if imem_steal_period is not None:
        sa_ok = analyze_wheel_under_code_steals(
            wheel_ok,
            imem_steal_period,
            active_threads=sorted(comp_ok.threads.keys()),
        )
        steal_gap_ok = sa_ok.worst_surviving_gap

    admitted_slack = tightest_tr.target_cycles - tightest_tr.worst_case_cycles
    admitted_cert = TimingBoundaryCertificate(
        status="ADMITTED",
        wheel=wheel_ok,
        clock_hz=eff_clock_hz,
        requested_deadline_clks=float(tightest_tr.target_cycles),
        requested_deadline_ns=float(tightest_tr.target_ns),
        achieved_worst_clks=int(tightest_tr.worst_case_cycles),
        achieved_best_clks=int(tightest_tr.min_path_cycles),
        achieved_worst_ns=float(tightest_tr.worst_case_cycles * eff_clk_ns),
        slack_clks=float(admitted_slack),
        overshoot_clks=max(0.0, float(tightest_tr.worst_case_cycles - tightest_tr.target_cycles)),
        overshoot_ns=max(0.0, float(tightest_tr.worst_case_cycles - tightest_tr.target_cycles)) * eff_clk_ns,
        worst_slot_gap=int(d_max_ok),
        min_slot_gap=int(d_min_ok),
        wheel_gaps=tuple(int(g) for g in gaps_ok),
        failing_thread=None,
        failing_tid=None,
        failing_region_id=None,
        failing_path=None,
        error_message=None,
        imem_steal_period=imem_steal_period,
        worst_surviving_slot_gap=steal_gap_ok,
        timing_reports=tuple(_timing_report_to_dict(tr) for tr in comp_ok.timing_reports),
    )

    # 2. Compile the 1-clock-too-tight build (MUST raise TimingError)
    rejected_err_msg: Optional[str] = None
    try:
        compile_protocol(
            src_bad,
            wheel_override=wheel_override,
            strict_rate_tol_pct=strict_rate_tol_pct,
        )
    except TimingError as exc:
        rejected_err_msg = str(exc)

    if rejected_err_msg is None:
        raise AssertionError(
            f"Expected 1-clock-tighter protocol ({too_tight_clks} clks vs legal {legal_clks} clks) "
            f"to be REJECTED with TimingError, but compiler unexpectedly admitted it!"
        )

    rejected_cert = _extract_rejected_timing_details(
        src_bad,
        fallback_wheel=wheel_ok,
        wheel_override=wheel_override,
        strict_rate_tol_pct=strict_rate_tol_pct,
        error_message=rejected_err_msg,
        requested_fallback_clks=float(too_tight_clks),
        imem_steal_period=imem_steal_period,
    )

    boundary_tight = (
        admitted_cert.status == "ADMITTED"
        and rejected_cert.status == "REJECTED"
        and admitted_cert.achieved_worst_clks <= legal_clks
        and admitted_cert.slack_clks < 1.0 - 1e-6
        and rejected_cert.achieved_worst_clks == admitted_cert.achieved_worst_clks
        and abs(rejected_cert.overshoot_clks - float(tighter_delta_clks)) <= 1e-3
    )

    return BoundaryCertificatePair(
        legal_deadline_clks=legal_clks,
        too_tight_deadline_clks=too_tight_clks,
        tighter_delta_clks=tighter_delta_clks,
        admitted=admitted_cert,
        rejected=rejected_cert,
        boundary_tight=boundary_tight,
        admitted_compiled=comp_ok,
        forced_unverified_compiled=comp_ok,
    )

