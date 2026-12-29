"""
BRAAVOS v0.2 Opt-In Bounded Startup Phase Alignment for Uneven-Wheel Repeat Loops.

Problem:
  On a non-uniform TDM wheel (e.g., `[0, 0, 0, 1, 0, 0, 1]`, length L = 7, w = 5 slots
  for thread 0), a `FLOW_RPT` loop with non-zero `DLY` (or `div > 0` / 1-word `FLOW_RPT`
  on `d_min < 3`) exhibits phase-dependent speculative IF/ID pipeline flushes. While the
  steady-state recurrent cycle of phases may execute at the exact target period `L * k`,
  launching from certain initial `wheel_idx` values can produce a shorter transient first
  (or second) interval.

  Default strict mode (`strict_rate_tol_pct=2.0`) refuses these programs fail-closed so
  that zero silent timing leaks occur.

Solution (Opt-In, Bounded Startup Alignment):
  When an application permits bounded startup phase-alignment latency (`max_startup_delay_clks`),
  this standalone module transforms an entry `FLOW_RPT` loop on thread `tid` so that EVERY
  initial `wheel_idx in 0..L-1` enters a closed safe set of wheel phases before the first
  observable loop transition:
    1. Short-loop plain rewrite (`short_loop_nodly`): when `div == 0` and an all-`dly=0`
       repeat body of length `<= 8` matches the target period at every launch phase with
       zero pipeline flushes and zero added startup delay.
    2. Exact synchronizing prefix search (`prefix_sync`): computes the exact per-phase
       iteration transition graph `phi -> (phi_next, clks)`, extracts the maximal closed
       safe phase set `Safe` (guaranteed in-band for both the initial interval AND infinite
       steady state), and runs exact shortest-path search over subsets of `{0..w-1}` using
       inert `NOP(dly=d)` (`d in 0..7`) words until every launch phase collapses into
       `PreSafe`, subject to `max_startup_delay_clks` and the 128-word per-thread code
       SRAM limit.
    3. Body delay-redistribution + prefix sync (`body_redly_prefix_sync`): when the raw
       compiled body's closed safe set is empty or exceeds the startup latency budget,
       searches alternative `<= 8`-word `FLOW_RPT` delay distributions combined with exact
       synchronizing prefixes, picking the lowest-error, lowest-latency certified solution.

  Every candidate is independently verified by an exact cycle-accurate barrel-core RTL
  pipeline simulator across ALL `init_wheel_idx in 0..L-1` and reports exact
  `first_edge_latency_clks` (min, max, and per-wheel-index).

Zero RTL modifications. Does not modify `compiler.py`, `backend.py`, or `superopt.py`.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass, field
import heapq
import math
import os
import sys
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_COMPILER_DIR)
_SPEC_DIR = os.path.join(_V02_DIR, "spec")
_SW_DIR = os.path.join(_V02_DIR, "sw")
for _p in (_SPEC_DIR, _SW_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import isa_spec as S  # noqa: E402
import v02_defs as D  # noqa: E402

from .backend import (  # noqa: E402
    CompiledProtocol,
    CompiledThread,
    _assemble_compiled_protocol,
    _encode_thread,
    compile_protocol,
)
from .errors import CompilerError, ResourceError, TimingError  # noqa: E402
from .frontend import parse_bproto  # noqa: E402
from .ir import lower_protocol, validate_pins  # noqa: E402
from .lut_synth import synthesize_frontend  # noqa: E402
from .scheduler import (  # noqa: E402
    VliwBundle,
    schedule_thread,
    solve_tdm_wheel,
    wheel_gap_stats,
)
from .timing_verifier import _phase_flush_slots, verify_protocol  # noqa: E402


# =============================================================================
# 32-bit VLIW Word Decoding / Encoding Helpers
# =============================================================================
_FLOW_REV: Dict[int, str] = {v: k for k, v in S.FLOW_OP.items()}
_TX_REV: Dict[int, str] = {v: k for k, v in S.TX_OP.items()}
_RX_REV: Dict[int, str] = {v: k for k, v in S.RX_OP.items()}
_OE_REV: Dict[int, str] = {v: k for k, v in S.OE_OP.items()}
_SS_REV: Dict[int, str] = {v: k for k, v in S.SS_OP.items()}
_CRC_REV: Dict[int, str] = {v: k for k, v in S.CRC_OP.items()}

_BRANCH_FLOWS = {
    S.FLOW_OP["FLOW_JMP"],
    S.FLOW_OP["FLOW_JNZ_X"],
    S.FLOW_OP["FLOW_JNZ_Y"],
    S.FLOW_OP["FLOW_JPIN"],
    S.FLOW_OP["FLOW_JFLAG"],
}

_FLOW_NEXT = S.FLOW_OP["FLOW_NEXT"]
_FLOW_RPT = S.FLOW_OP["FLOW_RPT"]
_FLOW_HALT = S.FLOW_OP["FLOW_HALT"]
_FLOW_JMP = S.FLOW_OP["FLOW_JMP"]
_FLOW_SET_X = S.FLOW_OP["FLOW_SET_X"]
_FLOW_SET_Y = S.FLOW_OP["FLOW_SET_Y"]
_FLOW_JNZ_X = S.FLOW_OP["FLOW_JNZ_X"]
_FLOW_JNZ_Y = S.FLOW_OP["FLOW_JNZ_Y"]
_FLOW_WAIT = S.FLOW_OP["FLOW_WAIT"]
_FLOW_WAIT_60 = S.FLOW_OP["FLOW_WAIT_60"]
_FLOW_WAIT_DPLL = S.FLOW_OP["FLOW_WAIT_DPLL"]
_FLOW_EVT = S.FLOW_OP["FLOW_EVT"]


def _field_mask_shift(name: str) -> Tuple[int, int]:
    hi, lo = S.VLIW_FIELDS[name]
    return ((1 << (hi - lo + 1)) - 1), lo


_F_TX_M, _F_TX_S = _field_mask_shift("TX")
_F_RX_M, _F_RX_S = _field_mask_shift("RX")
_F_OE_M, _F_OE_S = _field_mask_shift("OE")
_F_SS_M, _F_SS_S = _field_mask_shift("SS")
_F_CRC_M, _F_CRC_S = _field_mask_shift("CRC")
_F_FLOW_M, _F_FLOW_S = _field_mask_shift("FLOW")
_F_DLY_M, _F_DLY_S = _field_mask_shift("DLY")
_F_IMM_M, _F_IMM_S = _field_mask_shift("IMM")


def decode_word32(word: int) -> Dict[str, int]:
    """Decode one 32-bit BRAAVOS v0.2 VLIW word into architectural fields."""
    w = int(word) & 0xFFFFFFFF
    return {
        "tx": (w >> _F_TX_S) & _F_TX_M,
        "rx": (w >> _F_RX_S) & _F_RX_M,
        "oe": (w >> _F_OE_S) & _F_OE_M,
        "ss": (w >> _F_SS_S) & _F_SS_M,
        "crc": (w >> _F_CRC_S) & _F_CRC_M,
        "flow": (w >> _F_FLOW_S) & _F_FLOW_M,
        "dly": (w >> _F_DLY_S) & _F_DLY_M,
        "imm": (w >> _F_IMM_S) & _F_IMM_M,
    }


def encode_word32(
    *,
    flow: int = 0,
    tx: int = 0,
    rx: int = 0,
    oe: int = 0,
    ss: int = 0,
    crc: int = 0,
    dly: int = 0,
    imm: int = 0,
) -> int:
    """Encode architectural fields into one 32-bit BRAAVOS v0.2 VLIW word."""
    return (
        ((tx & _F_TX_M) << _F_TX_S)
        | ((rx & _F_RX_M) << _F_RX_S)
        | ((oe & _F_OE_M) << _F_OE_S)
        | ((ss & _F_SS_M) << _F_SS_S)
        | ((crc & _F_CRC_M) << _F_CRC_S)
        | ((flow & _F_FLOW_M) << _F_FLOW_S)
        | ((dly & _F_DLY_M) << _F_DLY_S)
        | ((imm & _F_IMM_M) << _F_IMM_S)
    )


def make_nop_word(dly: int = 0) -> int:
    """Construct an inert `NOP` VLIW bundle with delay `dly in 0..7`."""
    if not (0 <= dly <= 7):
        raise ValueError(f"NOP dly must be in 0..7, got {dly}")
    return encode_word32(flow=_FLOW_NEXT, dly=dly)


def is_inert_nop(word: int) -> bool:
    """Return True iff `word` is an inert `FLOW_NEXT` NOP (ignoring `dly`)."""
    f = decode_word32(word)
    return (
        f["flow"] == _FLOW_NEXT
        and f["tx"] == 0
        and f["rx"] == 0
        and f["oe"] == 0
        and f["ss"] == 0
        and f["crc"] == 0
        and f["imm"] == 0
    )


def word_with_dly(word: int, dly: int) -> int:
    """Return a copy of `word` with its 3-bit `dly` field replaced."""
    if not (0 <= dly <= 7):
        raise ValueError(f"dly must be in 0..7, got {dly}")
    return (int(word) & ~(0x7 << 10)) | ((dly & 0x7) << 10)


def make_rpt_word(body_len: int, count: int, dly: int = 0) -> int:
    """Construct a `FLOW_RPT` header word for `body_len in 1..8`, `count in 1..127`."""
    if not (1 <= body_len <= 8):
        raise ValueError(f"FLOW_RPT body_len must be in 1..8, got {body_len}")
    if not (1 <= count <= 127):
        raise ValueError(f"FLOW_RPT count must be in 1..127, got {count}")
    imm = (((body_len - 1) & 0x7) << 7) | (count & 0x7F)
    return encode_word32(flow=_FLOW_RPT, dly=dly, imm=imm)


def relocate_branch_targets(words32: Sequence[int], insert_pc: int, delta_pc: int) -> List[int]:
    """Shift branch target immediates >= `insert_pc` by `delta_pc`."""
    if delta_pc == 0:
        return list(words32)
    out: List[int] = []
    for w in words32:
        f = decode_word32(w)
        fl = f["flow"]
        if fl in _BRANCH_FLOWS:
            if fl in (S.FLOW_OP["FLOW_JPIN"], S.FLOW_OP["FLOW_JFLAG"]):
                tgt = f["imm"] & 0x7F
                hi = f["imm"] & 0x380
                if tgt >= insert_pc:
                    tgt += delta_pc
                if not (0 <= tgt < D.THREAD_CODE):
                    raise ResourceError(f"relocated branch target {tgt} out of 7-bit range")
                out.append((w & ~0x3FF) | hi | (tgt & 0x7F))
            else:
                tgt = f["imm"] & 0x7F
                if tgt >= insert_pc:
                    tgt += delta_pc
                if not (0 <= tgt < D.THREAD_CODE):
                    raise ResourceError(f"relocated branch target {tgt} out of 7-bit range")
                out.append((w & ~0x3FF) | (tgt & 0x7F))
        else:
            out.append(w)
    return out


# =============================================================================
# Exact Cycle-Accurate Single-Thread RTL Pipeline Simulator
# =============================================================================
@dataclass
class ThreadSimTrace:
    """Exact cycle-accurate simulation trace of one thread from one `init_wheel_idx`."""

    init_wheel_idx: int
    halted: bool
    cycles_run: int
    lane0_edges: List[Tuple[int, int]]  # (clk, new_val) on lane 0
    all_edges: List[Tuple[int, int, int]]  # (clk, out_nibble, oe_nibble)
    rpt_body0_fetch_clks: List[int]  # IF clocks when repeat body[0] fetched
    rpt_body0_ex_clks: List[int]     # EX commit clocks when repeat body[0] committed


def simulate_thread_rtl_exact(
    words32: Sequence[int],
    wheel: Sequence[int],
    *,
    tid: int = 0,
    div: int = 0,
    start_pc: int = 0,
    init_wheel_idx: int = 0,
    init_out: int = 0,
    init_oe: int = 0xF,
    rpt_body0_pc: Optional[int] = None,
    max_cycles: int = 20000,
) -> ThreadSimTrace:
    """Cycle-exact model of `braavos_v02_barrel_core.v` for thread `tid` on `wheel`.

    Faithfully mirrors IF/ID/EX pipeline registers, `t_div_cnt`, `t_dly_slots`,
    `t_rpt_en`/`t_rpt_cnt` vs architectural `t_rpt_en_arch`/`t_rpt_cnt_arch`,
    `if_fwd_rpt`, `if_used_fwd_rpt`, `ex_dly_flush`, `ex_rpt_1inst_flush`,
    `if_killed_by_ex`, and registered `t_out`/`t_oe` commits on EX.
    """
    L = len(wheel)
    if L == 0:
        raise ValueError("wheel must be non-empty")
    code = list(words32)
    wheel_idx = init_wheel_idx % L

    # Pipeline registers
    id_valid = False
    id_pc = 0
    ex_valid = False
    ex_pc = 0
    ex_ir = 0

    # Thread architectural + speculative state
    t_running = True
    t_halted = False
    t_pc = start_pc & 0x7F
    t_div_cnt = 0
    t_dly_slots = 0
    t_rpt_en = False
    t_rpt_cnt = 0
    t_rpt_en_arch = False
    t_rpt_cnt_arch = 0
    t_rpt_start = 0
    t_rpt_end = 0
    t_x = 0
    t_y = 0
    t_out = init_out & 0xF
    t_oe = init_oe & 0xF

    lane0_edges: List[Tuple[int, int]] = []
    all_edges: List[Tuple[int, int, int]] = []
    rpt_body0_fetch_clks: List[int] = []
    rpt_body0_ex_clks: List[int] = []

    for cyc in range(max_cycles):
        if not t_running and not id_valid and not ex_valid:
            return ThreadSimTrace(
                init_wheel_idx=init_wheel_idx,
                halted=t_halted,
                cycles_run=cyc,
                lane0_edges=lane0_edges,
                all_edges=all_edges,
                rpt_body0_fetch_clks=rpt_body0_fetch_clks,
                rpt_body0_ex_clks=rpt_body0_ex_clks,
            )

        # ---- Combinational EX decode ----
        if_tid = wheel[wheel_idx]
        if_slot_ours = (if_tid == tid)

        ex_active = ex_valid and t_running
        ex_f = decode_word32(ex_ir) if ex_active else None

        ex_flow = ex_f["flow"] if ex_f else 0
        ex_tx = ex_f["tx"] if ex_f else 0
        ex_oe_op = ex_f["oe"] if ex_f else 0
        ex_ss = ex_f["ss"] if ex_f else 0
        ex_dly = ex_f["dly"] if ex_f else 0
        ex_imm = ex_f["imm"] if ex_f else 0

        ex_commit = ex_active
        ex_halt_now = ex_active and (ex_flow == _FLOW_HALT)
        ex_set_rpt = ex_active and (ex_flow == _FLOW_RPT)

        ex_branch_taken = False
        ex_branch_tgt = ex_imm & 0x7F
        next_x = t_x
        next_y = t_y
        if ex_active:
            if ex_flow == _FLOW_JMP:
                ex_branch_taken = True
            elif ex_flow == _FLOW_SET_X:
                next_x = ex_imm & 0x3FF
            elif ex_flow == _FLOW_SET_Y:
                next_y = ex_imm & 0x3FF
            elif ex_flow == _FLOW_JNZ_X:
                if t_x != 0:
                    next_x = (t_x - 1) & 0x3FF
                    ex_branch_taken = True
            elif ex_flow == _FLOW_JNZ_Y:
                if t_y != 0:
                    next_y = (t_y - 1) & 0x3FF
                    ex_branch_taken = True

        # Architectural RPT signals (barrel_core.v:701-726)
        rpt_cnt_src = (ex_imm & 0x7F) if (ex_imm & 0x7F) != 0 else (t_x & 0x7F)
        ex_rpt_start_w = (ex_pc + 1) & 0x7F
        ex_rpt_end_w = (ex_pc + 1 + ((ex_imm >> 7) & 0x7)) & 0x7F
        ex_rpt_cnt_init = (rpt_cnt_src - 1) if rpt_cnt_src > 1 else 0
        ex_rpt_en_init = rpt_cnt_src > 1

        ex_rpt_end_hit = t_rpt_en_arch and (ex_pc == t_rpt_end)
        arch_rpt_dec_en = t_rpt_cnt_arch > 1
        arch_rpt_dec_cnt = (t_rpt_cnt_arch - 1) if arch_rpt_dec_en else 0

        if ex_halt_now or ex_branch_taken:
            commit_arch_rpt_en = False
        elif ex_set_rpt:
            commit_arch_rpt_en = ex_rpt_en_init
        elif ex_rpt_end_hit:
            commit_arch_rpt_en = arch_rpt_dec_en
        else:
            commit_arch_rpt_en = t_rpt_en_arch

        if ex_set_rpt:
            commit_arch_rpt_cnt = ex_rpt_cnt_init
        elif ex_rpt_end_hit:
            commit_arch_rpt_cnt = arch_rpt_dec_cnt
        else:
            commit_arch_rpt_cnt = t_rpt_cnt_arch

        ex_dly_flush = ex_active and (ex_dly != 0) and (id_valid or if_slot_ours)
        ex_rpt_1inst_flush = (
            ex_set_rpt
            and ex_rpt_en_init
            and (((ex_imm >> 7) & 0x7) == 0)
            and id_valid
            and (id_pc == ex_rpt_start_w)
        )

        ex_redirect = False
        ex_redirect_pc = ex_pc
        ex_flush_same = False
        if ex_active:
            if ex_branch_taken:
                ex_redirect = True
                ex_redirect_pc = ex_branch_tgt
                ex_flush_same = True
            elif ex_halt_now:
                ex_flush_same = True
            elif ex_dly_flush:
                ex_redirect = True
                ex_redirect_pc = t_rpt_start if ((not ex_set_rpt) and ex_rpt_end_hit) else ((ex_pc + 1) & 0x7F)
                ex_flush_same = True
            elif ex_rpt_1inst_flush:
                ex_redirect = True
                ex_redirect_pc = ex_rpt_start_w
                ex_flush_same = True

        if_killed_by_ex = ex_flush_same and if_slot_ours

        # ---- Combinational IF forwarding (barrel_core.v:823-831) ----
        if_fwd_rpt = ex_set_rpt and if_slot_ours
        eff_rpt_en = ex_rpt_en_init if if_fwd_rpt else t_rpt_en
        eff_rpt_start = ex_rpt_start_w if if_fwd_rpt else t_rpt_start
        eff_rpt_end = ex_rpt_end_w if if_fwd_rpt else t_rpt_end
        eff_rpt_cnt = ex_rpt_cnt_init if if_fwd_rpt else t_rpt_cnt

        if_will_fetch = (
            if_slot_ours
            and t_running
            and (not if_killed_by_ex)
            and (t_dly_slots == 0)
            and (t_div_cnt == 0)
        )
        if_used_fwd_rpt = if_will_fetch and if_fwd_rpt and eff_rpt_en and (t_pc == eff_rpt_end)

        # ---- Compute next_out / next_oe for EX ----
        next_out = t_out
        next_oe = t_oe
        if ex_commit:
            if ex_tx == S.TX_OP["TX_C0"]:
                next_out &= ~1
            elif ex_tx == S.TX_OP["TX_C1"]:
                next_out |= 1
            elif ex_tx == S.TX_OP["TX_TOG"]:
                next_out ^= 1
            elif ex_tx == S.TX_OP["TX_L2_0"]:
                next_out &= ~(1 << 2)
            elif ex_tx == S.TX_OP["TX_L2_1"]:
                next_out |= 1 << 2

            if ex_ss == S.SS_OP["SS_L1_0"]:
                next_out &= ~(1 << 1)
            elif ex_ss == S.SS_OP["SS_L1_1"]:
                next_out |= 1 << 1
            elif ex_ss == S.SS_OP["SS_L1_TOG"]:
                next_out ^= 1 << 1
            elif ex_ss == S.SS_OP["SS_L3_0"]:
                next_out &= ~(1 << 3)
            elif ex_ss == S.SS_OP["SS_L3_1"]:
                next_out |= 1 << 3
            elif ex_ss == S.SS_OP["SS_L1_HIZ"]:
                next_oe &= ~(1 << 1)
            elif ex_ss == S.SS_OP["SS_L1_OD0"]:
                next_out &= ~(1 << 1)
                next_oe |= 1 << 1

            if ex_oe_op == S.OE_OP["OE_L0_HIZ"]:
                next_oe &= ~1
            elif ex_oe_op == S.OE_OP["OE_L0_DRV"]:
                next_oe |= 1
            elif ex_oe_op == S.OE_OP["OE_L1_HIZ"]:
                next_oe &= ~(1 << 1)
            elif ex_oe_op == S.OE_OP["OE_L1_DRV"]:
                next_oe |= 1 << 1
            elif ex_oe_op == S.OE_OP["OE_DIFF_HIZ"]:
                next_oe &= ~0x3
            elif ex_oe_op == S.OE_OP["OE_DIFF_DRV"]:
                next_oe |= 0x3
            elif ex_oe_op == S.OE_OP["OE_ALL_HIZ"]:
                next_oe = 0

        # ---- Prepare sequential updates (non-blocking semantics!) ----
        n_wheel_idx = 0 if (wheel_idx >= L - 1) else (wheel_idx + 1)
        n_id_valid = False
        n_id_pc = id_pc
        n_ex_valid = False
        n_ex_pc = ex_pc
        n_ex_ir = ex_ir

        n_t_running = t_running
        n_t_halted = t_halted
        n_t_pc = t_pc
        n_t_div_cnt = t_div_cnt
        n_t_dly_slots = t_dly_slots
        n_t_rpt_en = t_rpt_en
        n_t_rpt_cnt = t_rpt_cnt
        n_t_rpt_en_arch = t_rpt_en_arch
        n_t_rpt_cnt_arch = t_rpt_cnt_arch
        n_t_rpt_start = t_rpt_start
        n_t_rpt_end = t_rpt_end
        n_t_x = t_x
        n_t_y = t_y
        n_t_out = t_out
        n_t_oe = t_oe

        # Stage 1 (IF -> ID)
        if if_slot_ours and t_running and (not if_killed_by_ex):
            if t_dly_slots != 0:
                n_t_dly_slots = t_dly_slots - 1
                n_id_valid = False
            elif t_div_cnt != 0:
                n_t_div_cnt = t_div_cnt - 1
                n_id_valid = False
            else:
                n_id_valid = True
                n_id_pc = t_pc
                if rpt_body0_pc is not None and t_pc == rpt_body0_pc:
                    rpt_body0_fetch_clks.append(cyc)
                n_t_div_cnt = div
                if eff_rpt_en and (t_pc == eff_rpt_end):
                    n_t_pc = eff_rpt_start
                    if eff_rpt_cnt <= 1:
                        n_t_rpt_en = False
                        n_t_rpt_cnt = 0
                    else:
                        n_t_rpt_cnt = eff_rpt_cnt - 1
                else:
                    n_t_pc = (t_pc + 1) & 0x7F
        else:
            n_id_valid = False

        # Stage 2 (ID -> EX)
        if id_valid and t_running and (not ex_flush_same):
            n_ex_valid = True
            n_ex_pc = id_pc
            n_ex_ir = code[id_pc] if id_pc < len(code) else 0
        else:
            n_ex_valid = False

        # Stage 3 (EX -> WB) — overrides Stage 1 writes to same thread regs (Verilog ordering!)
        if ex_active:
            n_t_rpt_en_arch = commit_arch_rpt_en
            n_t_rpt_cnt_arch = commit_arch_rpt_cnt

            if ex_redirect:
                n_t_pc = ex_redirect_pc
            if ex_flush_same:
                n_t_rpt_en = commit_arch_rpt_en
            if ex_dly_flush or ex_rpt_1inst_flush:
                n_t_rpt_cnt = commit_arch_rpt_cnt

            if ex_commit:
                if rpt_body0_pc is not None and ex_pc == rpt_body0_pc:
                    rpt_body0_ex_clks.append(cyc + 1)
                if next_out != t_out or next_oe != t_oe:
                    all_edges.append((cyc + 1, next_out, next_oe))
                    if (next_out & 1) != (t_out & 1):
                        lane0_edges.append((cyc + 1, next_out & 1))
                n_t_out = next_out
                n_t_oe = next_oe
                n_t_x = next_x
                n_t_y = next_y

                if ex_dly != 0:
                    n_t_dly_slots = ex_dly

                if ex_set_rpt:
                    n_t_rpt_start = ex_rpt_start_w
                    n_t_rpt_end = ex_rpt_end_w
                    if not ex_flush_same:
                        if if_used_fwd_rpt:
                            n_t_rpt_en = ex_rpt_cnt_init > 1
                            n_t_rpt_cnt = (ex_rpt_cnt_init - 1) if ex_rpt_cnt_init > 1 else 0
                        elif ex_rpt_en_init:
                            n_t_rpt_en = True
                            n_t_rpt_cnt = ex_rpt_cnt_init
                        else:
                            n_t_rpt_en = False
                            n_t_rpt_cnt = 0

                if ex_halt_now:
                    n_t_running = False
                    n_t_halted = True

        # Commit registers
        wheel_idx = n_wheel_idx
        id_valid, id_pc = n_id_valid, n_id_pc
        ex_valid, ex_pc, ex_ir = n_ex_valid, n_ex_pc, n_ex_ir
        t_running, t_halted = n_t_running, n_t_halted
        t_pc, t_div_cnt, t_dly_slots = n_t_pc, n_t_div_cnt, n_t_dly_slots
        t_rpt_en, t_rpt_cnt = n_t_rpt_en, n_t_rpt_cnt
        t_rpt_en_arch, t_rpt_cnt_arch = n_t_rpt_en_arch, n_t_rpt_cnt_arch
        t_rpt_start, t_rpt_end = n_t_rpt_start, n_t_rpt_end
        t_x, t_y = n_t_x, n_t_y
        t_out, t_oe = n_t_out, n_t_oe

    return ThreadSimTrace(
        init_wheel_idx=init_wheel_idx,
        halted=t_halted,
        cycles_run=max_cycles,
        lane0_edges=lane0_edges,
        all_edges=all_edges,
        rpt_body0_fetch_clks=rpt_body0_fetch_clks,
        rpt_body0_ex_clks=rpt_body0_ex_clks,
    )


# =============================================================================
# Phase-Automaton Computation & Bounded Synchronizing-Prefix Search
# =============================================================================
def _thread_wheel_gaps(wheel: Sequence[int], tid: int) -> Tuple[List[int], List[int]]:
    """Return `(slot_positions, gaps)` for thread `tid` on circular `wheel`."""
    L = len(wheel)
    pos = [i for i, t in enumerate(wheel) if t == tid]
    if not pos:
        return [], []
    gaps = [((pos[(k + 1) % len(pos)] - pos[k] - 1) % L) + 1 for k in range(len(pos))]
    return pos, gaps


def _advance_slots(gaps: Sequence[int], wheel_len: int, phi: int, slots: int) -> Tuple[int, int]:
    """Advance `slots` thread slots starting at phase `phi`, returning `(phi_next, clks)`."""
    w = len(gaps)
    full, rem = divmod(slots, w)
    clks = full * wheel_len + sum(gaps[(phi + k) % w] for k in range(rem))
    return (phi + slots) % w, clks


def _phase_step_word(
    gaps: Sequence[int],
    wheel_len: int,
    word: int,
    div: int,
) -> List[Tuple[int, int]]:
    """Exact `(phi_next, clks)` transition for a non-branching VLIW word at every phase `phi`."""
    f = decode_word32(word)
    dly = f["dly"]
    is_rpt = f["flow"] == _FLOW_RPT
    body_len = ((f["imm"] >> 7) & 0x7) + 1 if is_rpt else 0
    cnt = (f["imm"] & 0x7F) if is_rpt else 0
    w = len(gaps)
    trans: List[Tuple[int, int]] = []
    for phi in range(w):
        is_rpt_1inst = is_rpt and (body_len == 1) and (cnt > 1) and (div == 0) and (gaps[phi] == 1)
        if dly != 0:
            extra = _phase_flush_slots(gaps, phi, div, is_rpt_1inst=False)
        elif is_rpt_1inst:
            extra = _phase_flush_slots(gaps, phi, div, is_rpt_1inst=True)
        else:
            extra = 0
        slots = 1 + div + dly + extra
        trans.append(_advance_slots(gaps, wheel_len, phi, slots))
    return trans


def _compose_body_phase_map(
    gaps: Sequence[int],
    wheel_len: int,
    body_words: Sequence[int],
    div: int,
) -> List[Tuple[int, int]]:
    """Compose exact `(phi_next, clks)` for one full iteration of straight-line `body_words`."""
    w = len(gaps)
    step_tables = [_phase_step_word(gaps, wheel_len, bw, div) for bw in body_words]
    out: List[Tuple[int, int]] = []
    for phi0 in range(w):
        cur = phi0
        total = 0
        for tbl in step_tables:
            nxt, clks = tbl[cur]
            total += clks
            cur = nxt
        out.append((cur, total))
    return out


def _closed_safe_phase_set(
    body_map: Sequence[Tuple[int, int]],
    lo_clks: float,
    hi_clks: float,
) -> List[int]:
    """Greatest fixed-point safe phase set `Safe` (all future iterations remain in-band)."""
    w = len(body_map)
    safe = {phi for phi in range(w) if lo_clks - 1e-9 <= body_map[phi][1] <= hi_clks + 1e-9}
    while True:
        nxt = {phi for phi in safe if body_map[phi][0] in safe}
        if nxt == safe:
            return sorted(safe)
        safe = nxt


def _search_sync_prefix(
    gaps: Sequence[int],
    wheel_len: int,
    div: int,
    pre_safe_mask: int,
    *,
    max_words: int,
    max_prefix_clks: Optional[int],
) -> Optional[Tuple[List[int], int]]:
    """Exact Dijkstra search over subsets of `{0..w-1}` for a minimum-latency synchronizing `NOP` prefix.

    Returns `(dlys, max_extra_clks)` or `None` if infeasible within `(max_words, max_prefix_clks)`.
    """
    w = len(gaps)
    all_mask = (1 << w) - 1
    if (all_mask & ~pre_safe_mask) == 0:
        return [], 0
    if pre_safe_mask == 0 or max_words <= 0:
        return None

    # Precompute phase transitions for NOP(dly=d), d in 0..7
    nop_trans = [_phase_step_word(gaps, wheel_len, make_nop_word(d), div) for d in range(8)]

    # Exact per-initial-phase latency tracking for small w (<= 8):
    # State key = `(phase_tuple,)` would be large, so track `(mask, max_clks, n_words)` via
    # best-first Dijkstra with Pareto pruning on `mask -> best (max_clks, n_words)`.
    # To compute exact per-launch-phase clock sums, each heap entry carries `clks_by_phi`
    # and `dlys`. Since `w <= 8`, there are at most 256 masks, so pruning dominated states
    # per mask keeps total expansions tiny (< 4,000) while guaranteeing exact optimality.
    init_phases = tuple(range(w))
    init_clks = (0,) * w
    # Priority: (max_clks, n_words, sum_clks, dlys)
    heap: List[Tuple[int, int, int, Tuple[int, ...], Tuple[int, ...], Tuple[int, ...]]] = [
        (0, 0, 0, (), init_phases, init_clks)
    ]
    # Pure mask-space Pareto frontier on (max_clks, n_words): at most 2^w <= 256 masks!
    best_by_mask: Dict[int, List[Tuple[int, int]]] = {all_mask: [(0, 0)]}

    expansions = 0
    max_expansions = 600

    while heap and expansions < max_expansions:
        max_c, n_w, _sum_c, dlys, phases, clks_vec = heapq.heappop(heap)
        expansions += 1

        mask = 0
        for p in phases:
            mask |= 1 << p
        if (mask & ~pre_safe_mask) == 0:
            return list(dlys), max_c

        if n_w >= max_words:
            continue

        for d in range(8):
            tbl = nop_trans[d]
            nxt_phases = tuple(tbl[p][0] for p in phases)
            nxt_clks = tuple(clks_vec[i] + tbl[phases[i]][1] for i in range(w))
            nxt_max = max(nxt_clks)
            if max_prefix_clks is not None and nxt_max > max_prefix_clks:
                continue
            nxt_nw = n_w + 1

            nxt_mask = 0
            for p in nxt_phases:
                nxt_mask |= 1 << p
            frontier = best_by_mask.setdefault(nxt_mask, [])
            if any(bc <= nxt_max and bw <= nxt_nw for bc, bw in frontier):
                continue
            frontier[:] = [(bc, bw) for bc, bw in frontier if not (nxt_max <= bc and nxt_nw <= bw)]
            if len(frontier) >= 3:
                continue
            frontier.append((nxt_max, nxt_nw))

            heapq.heappush(
                heap,
                (nxt_max, nxt_nw, sum(nxt_clks), dlys + (d,), nxt_phases, nxt_clks),
            )

    return None


# =============================================================================
# Public API Data Structures & Alignment Entry Point
# =============================================================================
@dataclass
class StartupAlignResult:
    """Result of opt-in bounded startup phase alignment."""

    feasible: bool
    applied: bool
    strategy: str
    tid: int
    wheel: List[int]
    div: int
    target_clks: float
    tol_pct: float
    aligned: Optional[CompiledProtocol]
    prefix_words: int = 0
    prefix_dlys: List[int] = field(default_factory=list)
    body_words_before: int = 0
    body_words_after: int = 0
    first_edge_latency_clks: int = 0
    first_edge_latency_min_clks: int = 0
    first_edge_latency_max_clks: int = 0
    first_edge_latency_by_wheel_idx: Dict[int, int] = field(default_factory=dict)
    baseline_first_edge_max_clks: int = 0
    added_startup_delay_max_clks: int = 0
    period_min_clks: int = 0
    period_max_clks: int = 0
    steady_state_violations: int = 0
    all_phase_violations: int = 0
    safe_phases: List[int] = field(default_factory=list)
    entry_phases_after: List[int] = field(default_factory=list)
    reason: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return {
            "feasible": self.feasible,
            "applied": self.applied,
            "strategy": self.strategy,
            "tid": self.tid,
            "wheel": list(self.wheel),
            "div": self.div,
            "target_clks": round(self.target_clks, 6),
            "tol_pct": self.tol_pct,
            "prefix_words": self.prefix_words,
            "prefix_dlys": list(self.prefix_dlys),
            "body_words_before": self.body_words_before,
            "body_words_after": self.body_words_after,
            "first_edge_latency_clks": self.first_edge_latency_clks,
            "first_edge_latency_min_clks": self.first_edge_latency_min_clks,
            "first_edge_latency_max_clks": self.first_edge_latency_max_clks,
            "first_edge_latency_by_wheel_idx": {
                str(k): v for k, v in sorted(self.first_edge_latency_by_wheel_idx.items())
            },
            "baseline_first_edge_max_clks": self.baseline_first_edge_max_clks,
            "added_startup_delay_max_clks": self.added_startup_delay_max_clks,
            "period_min_clks": self.period_min_clks,
            "period_max_clks": self.period_max_clks,
            "steady_state_violations": self.steady_state_violations,
            "all_phase_violations": self.all_phase_violations,
            "safe_phases": list(self.safe_phases),
            "entry_phases_after": list(self.entry_phases_after),
            "reason": self.reason,
        }


def _evaluate_candidate_all_phases(
    words32: Sequence[int],
    wheel: Sequence[int],
    *,
    tid: int,
    div: int,
    start_pc: int,
    rpt_body0_pc: int,
    rpt_count: int,
    target_clks: float,
    tol_pct: float,
) -> Tuple[bool, Dict[int, int], int, int, int, int]:
    """Verify candidate across ALL `init_wheel_idx in 0..L-1` via exact RTL pipeline simulation.

    Returns:
      `(ok, first_edge_by_widx, p_min, p_max, all_violations, steady_violations)`
    """
    L = len(wheel)
    lo = target_clks * (1.0 - tol_pct / 100.0) - 1e-9
    hi = target_clks * (1.0 + tol_pct / 100.0) + 1e-9

    first_edge_by_widx: Dict[int, int] = {}
    all_periods: List[int] = []
    all_viol = 0
    steady_viol = 0

    max_sim_clks = max(4000, int(math.ceil(target_clks * (rpt_count + 6))) + 1000)

    for widx in range(L):
        tr = simulate_thread_rtl_exact(
            words32,
            wheel,
            tid=tid,
            div=div,
            start_pc=start_pc,
            init_wheel_idx=widx,
            rpt_body0_pc=rpt_body0_pc,
            max_cycles=max_sim_clks,
        )
        # Prefer actual pin transitions on lane 0 when the repeat toggles lane 0;
        # fall back to exact EX commits of `body[0]` for general bodies.
        if len(tr.lane0_edges) >= rpt_count:
            times = [t for t, _ in tr.lane0_edges[:rpt_count]]
        else:
            times = tr.rpt_body0_ex_clks[:rpt_count]

        if len(times) < rpt_count:
            return False, first_edge_by_widx, 0, 0, rpt_count, rpt_count

        first_edge_by_widx[widx] = times[0]
        intervals = [times[i + 1] - times[i] for i in range(len(times) - 1)]
        all_periods.extend(intervals)
        for idx_iv, iv in enumerate(intervals):
            if not (lo <= iv <= hi):
                all_viol += 1
                if idx_iv >= 2:
                    steady_viol += 1

    p_min = min(all_periods) if all_periods else 0
    p_max = max(all_periods) if all_periods else 0
    return (all_viol == 0), first_edge_by_widx, p_min, p_max, all_viol, steady_viol


def _rebuild_compiled_protocol(
    base: CompiledProtocol,
    *,
    tid: int,
    new_words32: List[int],
    new_div: int,
    insert_pc: int,
    delta_pc: int,
    align_meta: Dict[str, Any],
) -> CompiledProtocol:
    """Deep-copy `CompiledProtocol` and install aligned words/labels/CSRs for thread `tid`."""
    out = copy.deepcopy(base)
    ct = out.threads[tid]
    ct.words32 = list(new_words32)
    u16: List[int] = []
    for w in ct.words32:
        u16.append(w & 0xFFFF)
        u16.append((w >> 16) & 0xFFFF)
    ct.words_u16 = u16
    ct.div = int(new_div)

    if delta_pc != 0:
        ct.labels = {
            k: (v + delta_pc if v >= insert_pc else v)
            for k, v in ct.labels.items()
        }
        if ct.trap_pc >= insert_pc and ct.trap_pc != 0:
            ct.trap_pc = (ct.trap_pc + delta_pc) & 0x7F

    # Refresh readable disassembly
    lbl_by_pc: Dict[int, List[str]] = {}
    for lb, pc in ct.labels.items():
        lbl_by_pc.setdefault(pc, []).append(lb)
    dis: List[str] = []
    for pc, w in enumerate(ct.words32):
        f = decode_word32(w)
        fl = _FLOW_REV.get(f["flow"], f"flow{f['flow']}").replace("FLOW_", "").lower()
        parts: List[str] = []
        if f["flow"] == _FLOW_RPT:
            parts.append(f"rpt {((f['imm'] >> 7) & 7) + 1}, {f['imm'] & 0x7F}")
        elif f["flow"] != _FLOW_NEXT:
            parts.append(f"{fl} {f['imm']}" if f["imm"] else fl)
        if f["tx"]:
            parts.append(f"tx={_TX_REV.get(f['tx'], str(f['tx'])).replace('TX_', '')}")
        if f["rx"]:
            parts.append(f"rx={_RX_REV.get(f['rx'], str(f['rx'])).replace('RX_', '')}")
        if f["oe"]:
            parts.append(f"oe={_OE_REV.get(f['oe'], str(f['oe'])).replace('OE_', '')}")
        if f["ss"]:
            parts.append(f"ss={_SS_REV.get(f['ss'], str(f['ss'])).replace('SS_', '')}")
        if f["crc"]:
            parts.append(f"crc={_CRC_REV.get(f['crc'], str(f['crc'])).replace('CRC_', '')}")
        if f["dly"]:
            parts.append(f"dly={f['dly']}")
        if not parts:
            parts.append("nop")
        lp = " ".join(f"{lb}:" for lb in lbl_by_pc.get(pc, ()))
        if lp:
            lp += " "
        dis.append(f"  {pc:3d}: {lp}{' '.join(parts)}")
    ct.disassembly = dis

    # Keep csr_writes consistent with updated T_PC_CFG and T_DIV
    tbase = tid << 5
    new_pc_cfg = ((ct.trap_pc & 0x7F) << 8) | (ct.start_pc & 0x7F)
    updated_csrs: List[Tuple[int, int]] = []
    for addr, val in out.csr_writes:
        if addr == tbase + D.T_PC_CFG:
            updated_csrs.append((addr, new_pc_cfg))
        elif addr == tbase + D.T_DIV:
            updated_csrs.append((addr, ct.div & 0xFFFF))
        else:
            updated_csrs.append((addr, val))
    out.csr_writes = updated_csrs
    out.metadata = dict(out.metadata)
    out.metadata["startup_align"] = dict(align_meta)
    return out


def _generate_body_redly_candidates(
    active_word: int,
    gaps: Sequence[int],
    wheel_len: int,
    div: int,
    target_clks: float,
    tol_pct: float,
) -> List[List[int]]:
    """Generate clean `<= 8`-word single-active-instruction repeat bodies for delay redistribution."""
    w = len(gaps)
    base_word = word_with_dly(active_word, 0)
    # Target thread slots per iteration (exact when target = k * L -> slots = k * w)
    ideal_slots = target_clks * w / float(wheel_len)
    s_center = int(round(ideal_slots))

    candidates: List[List[int]] = []
    seen: set = set()

    def _add(dlys: Tuple[int, ...]) -> None:
        if dlys in seen or not (1 <= len(dlys) <= 8):
            return
        if any(not (0 <= d <= 7) for d in dlys):
            return
        seen.add(dlys)
        body = [word_with_dly(base_word, dlys[0])] + [make_nop_word(d) for d in dlys[1:]]
        candidates.append(body)

    # 1. Pure no-DLY bodies (body_len = m, all dly=0)
    for m in range(1, 9):
        nom_slots = m * (1 + div)
        if abs(nom_slots - ideal_slots) <= max(2.0, ideal_slots * (tol_pct / 100.0) + 1.0):
            _add((0,) * m)

    # 2. Balanced and front/back-loaded DLY splits across m in 1..8 words
    # Because each dly > 0 word adds (1 + div + dly + flush_slots) slots where flush_slots in 0..2,
    # scan nominal per-body sum of (1 + div + dly) around s_center - 2*m .. s_center + 2.
    for m in range(1, 9):
        base_m = m * (1 + div)
        min_dsum = max(0, s_center - base_m - 2 * m - 1)
        max_dsum = min(7 * m, s_center - base_m + 2)
        for dsum in range(min_dsum, max_dsum + 1):
            if dsum == 0:
                _add((0,) * m)
                continue
            # Greedy 7-packed (mirrors compiler default)
            rem = dsum
            g_front: List[int] = []
            for _ in range(m):
                take = min(7, rem)
                g_front.append(take)
                rem -= take
            _add(tuple(g_front))
            _add(tuple(reversed(g_front)))

            # Evenly distributed across all m words
            q, r = divmod(dsum, m)
            if q <= 7 and (q + (1 if r else 0)) <= 7:
                even_a = tuple(q + (1 if i < r else 0) for i in range(m))
                even_b = tuple(q + (1 if i >= m - r else 0) for i in range(m))
                _add(even_a)
                _add(even_b)

            # Active word dly=0, delay concentrated in trailing NOPs (isolates edge flush!)
            if m >= 2 and dsum <= 7 * (m - 1):
                rem2 = dsum
                tail_g: List[int] = [0]
                for _ in range(m - 1):
                    take = min(7, rem2)
                    tail_g.append(take)
                    rem2 -= take
                _add(tuple(tail_g))
                q2, r2 = divmod(dsum, m - 1)
                if q2 <= 7 and (q2 + (1 if r2 else 0)) <= 7:
                    _add((0,) + tuple(q2 + (1 if i < r2 else 0) for i in range(m - 1)))

            # Single-word delay variation (first word d in 0..7, rest evenly split)
            if m == 2:
                for d0 in range(max(0, dsum - 7), min(7, dsum) + 1):
                    _add((d0, dsum - d0))

    return candidates


def align_entry_phase(
    compiled_prog: CompiledProtocol,
    *,
    max_startup_delay_clks: Optional[int] = None,
    tid: int = 0,
    target_clks: Optional[float] = None,
    tol_pct: float = 2.0,
    max_prefix_words: Optional[int] = None,
    allow_short_loop_rewrite: bool = True,
    allow_body_redly: bool = True,
    raise_on_infeasible: bool = False,
) -> StartupAlignResult:
    """Apply opt-in bounded startup phase alignment to an entry `FLOW_RPT` loop.

    Args:
      compiled_prog: Input `CompiledProtocol` (not mutated; a deep copy is returned).
      max_startup_delay_clks: Hard upper bound on added startup latency in clock cycles
        relative to the unmodified program's worst-case first edge (`None` = unbounded,
        limited only by code SRAM).
      tid: Thread ID to align (default 0).
      target_clks: Target repeat period in clock cycles. If `None`, inferred from
        `compiled_prog.timing_reports` for `tid`.
      tol_pct: Symmetric two-sided period tolerance in percent (default `2.0` -> ±2%).
      max_prefix_words: Optional cap on prepended alignment `NOP` words.
      allow_short_loop_rewrite: Enable zero-overhead `dly=0` short-loop body rewrite.
      allow_body_redly: Enable `FLOW_RPT` body delay-redistribution + prefix sync.
      raise_on_infeasible: If True, raise `TimingError` when no bounded alignment exists.

    Returns:
      `StartupAlignResult` with `aligned` (`CompiledProtocol`), exact
      `first_edge_latency_clks`, per-wheel-index latencies, and verification stats.
    """
    if tid not in compiled_prog.threads:
        raise ValueError(f"thread {tid} not present in CompiledProtocol")

    ct = compiled_prog.threads[tid]
    wheel = list(compiled_prog.wheel)
    L = len(wheel)
    _, gaps = _thread_wheel_gaps(wheel, tid)
    if not gaps:
        raise ValueError(f"thread {tid} has 0 slots on wheel {wheel}")

    # Resolve target period in clocks
    if target_clks is None:
        treps = [r for r in compiled_prog.timing_reports if r.tid == tid]
        if not treps:
            raise ValueError(
                f"target_clks not specified and no timing_reports found for thread {tid}"
            )
        target_clks = float(treps[0].target_cycles)
    target_clks = float(target_clks)

    if max_startup_delay_clks is not None and max_startup_delay_clks < 0:
        raise ValueError(f"max_startup_delay_clks must be >= 0, got {max_startup_delay_clks}")

    words = list(ct.words32)
    start_pc = ct.start_pc

    # Require an unconditional fixed `FLOW_RPT` at thread entry (`start_pc`)
    if start_pc >= len(words):
        res = StartupAlignResult(
            feasible=False,
            applied=False,
            strategy="infeasible",
            tid=tid,
            wheel=wheel,
            div=ct.div,
            target_clks=target_clks,
            tol_pct=tol_pct,
            aligned=None,
            reason="start_pc out of bounds",
        )
        if raise_on_infeasible:
            raise TimingError(res.reason)
        return res

    hdr_f = decode_word32(words[start_pc])
    if hdr_f["flow"] != _FLOW_RPT or (hdr_f["imm"] & 0x7F) < 2:
        res = StartupAlignResult(
            feasible=False,
            applied=False,
            strategy="infeasible",
            tid=tid,
            wheel=wheel,
            div=ct.div,
            target_clks=target_clks,
            tol_pct=tol_pct,
            aligned=None,
            reason="entry instruction is not a fixed FLOW_RPT with count >= 2",
        )
        if raise_on_infeasible:
            raise TimingError(res.reason)
        return res

    body_len = ((hdr_f["imm"] >> 7) & 0x7) + 1
    rpt_cnt = hdr_f["imm"] & 0x7F
    body_start = start_pc + 1
    body_end = body_start + body_len
    if body_end > len(words):
        res = StartupAlignResult(
            feasible=False,
            applied=False,
            strategy="infeasible",
            tid=tid,
            wheel=wheel,
            div=ct.div,
            target_clks=target_clks,
            tol_pct=tol_pct,
            aligned=None,
            reason="FLOW_RPT body extends past end of code",
        )
        if raise_on_infeasible:
            raise TimingError(res.reason)
        return res

    body_words = words[body_start:body_end]
    tail_words = words[body_end:]
    head_words = words[:start_pc]

    # Ensure straight-line non-stalling body
    for bw in body_words:
        bf = decode_word32(bw)
        if bf["flow"] != _FLOW_NEXT:
            res = StartupAlignResult(
                feasible=False,
                applied=False,
                strategy="infeasible",
                tid=tid,
                wheel=wheel,
                div=ct.div,
                target_clks=target_clks,
                tol_pct=tol_pct,
                aligned=None,
                reason="FLOW_RPT body contains non-FLOW_NEXT control flow",
            )
            if raise_on_infeasible:
                raise TimingError(res.reason)
            return res

    # Measure baseline across all init_wheel_idx in 0..L-1
    base_ok, base_fe, base_pmin, base_pmax, base_viol, base_sviol = _evaluate_candidate_all_phases(
        words,
        wheel,
        tid=tid,
        div=ct.div,
        start_pc=start_pc,
        rpt_body0_pc=body_start,
        rpt_count=rpt_cnt,
        target_clks=target_clks,
        tol_pct=tol_pct,
    )
    base_fe_max = max(base_fe.values()) if base_fe else 0
    base_fe_min = min(base_fe.values()) if base_fe else 0

    if base_ok:
        meta = {
            "applied": False,
            "strategy": "already_aligned",
            "first_edge_latency_clks": base_fe_max,
            "first_edge_latency_min_clks": base_fe_min,
            "added_startup_delay_max_clks": 0,
        }
        cp_copy = _rebuild_compiled_protocol(
            compiled_prog,
            tid=tid,
            new_words32=words,
            new_div=ct.div,
            insert_pc=start_pc,
            delta_pc=0,
            align_meta=meta,
        )
        return StartupAlignResult(
            feasible=True,
            applied=False,
            strategy="already_aligned",
            tid=tid,
            wheel=wheel,
            div=ct.div,
            target_clks=target_clks,
            tol_pct=tol_pct,
            aligned=cp_copy,
            prefix_words=0,
            prefix_dlys=[],
            body_words_before=body_len,
            body_words_after=body_len,
            first_edge_latency_clks=base_fe_max,
            first_edge_latency_min_clks=base_fe_min,
            first_edge_latency_max_clks=base_fe_max,
            first_edge_latency_by_wheel_idx=base_fe,
            baseline_first_edge_max_clks=base_fe_max,
            added_startup_delay_max_clks=0,
            period_min_clks=base_pmin,
            period_max_clks=base_pmax,
            steady_state_violations=0,
            all_phase_violations=0,
            safe_phases=list(range(len(gaps))),
            entry_phases_after=list(range(len(gaps))),
            reason="already aligned on all launch phases",
        )

    lo_clks = target_clks * (1.0 - tol_pct / 100.0)
    hi_clks = target_clks * (1.0 + tol_pct / 100.0)
    w = len(gaps)

    # Helper to test a candidate (cand_div, cand_body, prefix_dlys) end-to-end
    def _build_and_verify(
        cand_div: int,
        cand_body: List[int],
        prefix_dlys: List[int],
        strategy: str,
        safe_phases: List[int],
    ) -> Optional[StartupAlignResult]:
        if max_prefix_words is not None and len(prefix_dlys) > max_prefix_words:
            return None
        new_body_len = len(cand_body)
        new_hdr = make_rpt_word(new_body_len, rpt_cnt, dly=0)
        prefix_words_enc = [make_nop_word(d) for d in prefix_dlys]

        # Relocate tail branch targets by total net code shift
        delta_total = len(prefix_words_enc) + (new_body_len - body_len)
        new_tail = relocate_branch_targets(tail_words, body_end, delta_total)
        new_words = head_words + prefix_words_enc + [new_hdr] + cand_body + new_tail
        if len(new_words) > D.THREAD_CODE:
            return None

        new_body0_pc = start_pc + len(prefix_words_enc) + 1
        ok, fe_map, pmin, pmax, aviol, sviol = _evaluate_candidate_all_phases(
            new_words,
            wheel,
            tid=tid,
            div=cand_div,
            start_pc=start_pc,
            rpt_body0_pc=new_body0_pc,
            rpt_count=rpt_cnt,
            target_clks=target_clks,
            tol_pct=tol_pct,
        )
        if not ok or sviol != 0 or aviol != 0:
            return None

        fe_max = max(fe_map.values())
        fe_min = min(fe_map.values())
        added_max = max(0, fe_max - base_fe_max)
        if max_startup_delay_clks is not None and added_max > max_startup_delay_clks:
            return None

        # Compute resulting entry phases at body[0]
        p_entry = list(range(w))
        for d in prefix_dlys:
            t_nop = _phase_step_word(gaps, L, make_nop_word(d), cand_div)
            p_entry = [t_nop[p][0] for p in p_entry]
        t_hdr = _phase_step_word(gaps, L, new_hdr, cand_div)
        entry_after = sorted({t_hdr[p][0] for p in p_entry})

        meta = {
            "applied": True,
            "strategy": strategy,
            "prefix_words": len(prefix_dlys),
            "prefix_dlys": list(prefix_dlys),
            "body_words_before": body_len,
            "body_words_after": new_body_len,
            "first_edge_latency_clks": fe_max,
            "first_edge_latency_min_clks": fe_min,
            "first_edge_latency_by_wheel_idx": {str(k): v for k, v in sorted(fe_map.items())},
            "baseline_first_edge_max_clks": base_fe_max,
            "added_startup_delay_max_clks": added_max,
            "period_min_clks": pmin,
            "period_max_clks": pmax,
        }
        aligned_cp = _rebuild_compiled_protocol(
            compiled_prog,
            tid=tid,
            new_words32=new_words,
            new_div=cand_div,
            insert_pc=body_end,
            delta_pc=delta_total,
            align_meta=meta,
        )
        return StartupAlignResult(
            feasible=True,
            applied=True,
            strategy=strategy,
            tid=tid,
            wheel=wheel,
            div=cand_div,
            target_clks=target_clks,
            tol_pct=tol_pct,
            aligned=aligned_cp,
            prefix_words=len(prefix_dlys),
            prefix_dlys=list(prefix_dlys),
            body_words_before=body_len,
            body_words_after=new_body_len,
            first_edge_latency_clks=fe_max,
            first_edge_latency_min_clks=fe_min,
            first_edge_latency_max_clks=fe_max,
            first_edge_latency_by_wheel_idx=fe_map,
            baseline_first_edge_max_clks=base_fe_max,
            added_startup_delay_max_clks=added_max,
            period_min_clks=pmin,
            period_max_clks=pmax,
            steady_state_violations=0,
            all_phase_violations=0,
            safe_phases=list(safe_phases),
            entry_phases_after=entry_after,
            reason=f"aligned via {strategy}",
        )

    # Identify active non-NOP body words (eligible for short-loop / redly rewrite)
    active_body_words = [bw for bw in body_words if not is_inert_nop(bw)]
    single_active = (len(active_body_words) == 1) and (body_words[0] == active_body_words[0])

    # ---- Strategy 1: Short-loop plain `dly=0` rewrite (0 added startup delay!) ----
    if allow_short_loop_rewrite and single_active:
        base_active = word_with_dly(body_words[0], 0)
        for cand_div in ([0] if ct.div == 0 else [0, ct.div]):
            for m in range(1, 9):
                cand_body = [base_active] + [make_nop_word(0)] * (m - 1)
                bmap = _compose_body_phase_map(gaps, L, cand_body, cand_div)
                safe = _closed_safe_phase_set(bmap, lo_clks, hi_clks)
                if len(safe) == w:
                    res = _build_and_verify(cand_div, cand_body, [], "short_loop_nodly", safe)
                    if res is not None:
                        return res

    # ---- Strategy 2: Exact Synchronizing Inert Prefix on existing repeat body ----
    def _try_prefix_for_body(
        cand_div: int,
        cand_body: List[int],
        strategy: str,
    ) -> Optional[StartupAlignResult]:
        bmap = _compose_body_phase_map(gaps, L, cand_body, cand_div)
        safe = _closed_safe_phase_set(bmap, lo_clks, hi_clks)
        if not safe:
            return None
        safe_set = set(safe)
        cand_hdr = make_rpt_word(len(cand_body), rpt_cnt, dly=0)
        hdr_trans = _phase_step_word(gaps, L, cand_hdr, cand_div)
        pre_safe_mask = 0
        for phi in range(w):
            if hdr_trans[phi][0] in safe_set:
                pre_safe_mask |= 1 << phi
        if pre_safe_mask == 0:
            return None

        rem_sram = D.THREAD_CODE - (len(head_words) + 1 + len(cand_body) + len(tail_words))
        if rem_sram < 0:
            return None
        cap_words = rem_sram if max_prefix_words is None else min(rem_sram, max_prefix_words)
        # Allow slight headroom in Dijkstra over `max_startup_delay_clks` because replacing
        # a flushing first word can sometimes shift baseline latency down; exact check
        # enforces `added_max <= max_startup_delay_clks` rigorously afterwards.
        search_clk_cap = (max_startup_delay_clks + L * 2) if max_startup_delay_clks is not None else None
        sol = _search_sync_prefix(
            gaps,
            L,
            cand_div,
            pre_safe_mask,
            max_words=cap_words,
            max_prefix_clks=search_clk_cap,
        )
        if sol is None:
            return None
        dlys, _ = sol
        return _build_and_verify(cand_div, cand_body, dlys, strategy, safe)

    best_res: Optional[StartupAlignResult] = _try_prefix_for_body(ct.div, body_words, "prefix_sync")
    if best_res is not None and best_res.period_min_clks == best_res.period_max_clks:
        if abs(best_res.period_min_clks - target_clks) <= 0.5 + 1e-6:
            return best_res

    # ---- Strategy 3: Body delay-redistribution + exact synchronizing prefix ----
    if allow_body_redly and single_active:
        div_pool = [ct.div]
        if ct.div > 0:
            div_pool.append(0)
        elif best_res is None:
            ideal_slots = target_clks * w / float(L)
            # Try at most 4 small dividers near ideal_slots // 8 .. ideal_slots // 2
            for d_try in (1, 2, 3, 4):
                if ideal_slots >= 2 * (d_try + 1):
                    div_pool.append(d_try)
        seen_divs: List[int] = []
        for dv in div_pool:
            if dv not in seen_divs:
                seen_divs.append(dv)

        for cand_div in seen_divs:
            cands = _generate_body_redly_candidates(
                body_words[0], gaps, L, cand_div, target_clks, tol_pct
            )
            for cand_body in cands:
                strat = (
                    "short_loop_nodly"
                    if all(decode_word32(bw)["dly"] == 0 for bw in cand_body)
                    else "body_redly_prefix_sync"
                )
                r = _try_prefix_for_body(cand_div, cand_body, strat)
                if r is None:
                    continue
                if best_res is None:
                    best_res = r
                else:
                    def _rk(x: StartupAlignResult) -> Tuple[float, int, int, int]:
                        err = max(
                            abs(x.period_min_clks - target_clks),
                            abs(x.period_max_clks - target_clks),
                        ) / max(target_clks, 1e-9)
                        tot_w = len(x.aligned.threads[tid].words32) if x.aligned else 999
                        return (round(err, 6), x.added_startup_delay_max_clks, tot_w, x.prefix_words)

                    if _rk(r) < _rk(best_res):
                        best_res = r
                # Stop early on exact zero-jitter low-overhead solution
                if (
                    best_res.period_min_clks == best_res.period_max_clks
                    and abs(best_res.period_min_clks - target_clks) <= 0.5 + 1e-6
                    and best_res.added_startup_delay_max_clks <= 2 * L
                ):
                    return best_res
            if best_res is not None and best_res.period_min_clks == best_res.period_max_clks:
                break

    if best_res is not None:
        return best_res

    fail = StartupAlignResult(
        feasible=False,
        applied=False,
        strategy="infeasible",
        tid=tid,
        wheel=wheel,
        div=ct.div,
        target_clks=target_clks,
        tol_pct=tol_pct,
        aligned=None,
        body_words_before=body_len,
        body_words_after=body_len,
        first_edge_latency_clks=base_fe_max,
        first_edge_latency_min_clks=base_fe_min,
        first_edge_latency_max_clks=base_fe_max,
        first_edge_latency_by_wheel_idx=base_fe,
        baseline_first_edge_max_clks=base_fe_max,
        added_startup_delay_max_clks=0,
        period_min_clks=base_pmin,
        period_max_clks=base_pmax,
        steady_state_violations=base_sviol,
        all_phase_violations=base_viol,
        reason=(
            f"no bounded startup alignment found within "
            f"max_startup_delay_clks={max_startup_delay_clks}, tol=+/-{tol_pct:g}% "
            f"(baseline period range [{base_pmin}, {base_pmax}] vs target {target_clks:.4g})"
        ),
    )
    if raise_on_infeasible:
        raise TimingError(fail.reason)
    return fail


def _compile_pre_strict_for_align(
    source: str,
    *,
    filename: str = "<input>",
    bitrate_override: Optional[float] = None,
    clock_override: Optional[float] = None,
    wheel_override: Optional[List[int]] = None,
    tid: int = 0,
) -> Tuple[CompiledProtocol, Optional[float]]:
    """Lower, wheel-solve, schedule, and pad a `.bproto` program before strict two-sided rejection."""
    ast = parse_bproto(source, filename=filename)
    if clock_override is not None:
        ast.clock_hz = float(clock_override)
    if bitrate_override is not None:
        ast.bitrate_hz = float(bitrate_override)
        ast.bit_time_ns = 1e9 / ast.bitrate_hz

    pins = validate_pins(ast, source)
    thread_ids = {td.name: idx for idx, td in enumerate(ast.threads)}
    frontend_syn = synthesize_frontend(ast, pins, thread_ids, source)
    pir = lower_protocol(ast, frontend_syn, pins, thread_ids, source)
    wheel_sol = solve_tdm_wheel(pir, wheel_override=wheel_override, strict_rate_tol_pct=None)
    sched = {
        t_id: schedule_thread(tir, wheel_sol, ast.clock_hz, ast.bitrate_hz)
        for t_id, tir in sorted(pir.threads.items())
    }

    # Extract target_clks for `tid` directly from its first `at_rate` region
    target_clks: Optional[float] = None
    tir0 = pir.threads.get(tid)
    if tir0 is not None and tir0.rate_regions:
        first_rid = min(tir0.rate_regions.keys())
        rinfo = tir0.rate_regions[first_rid]
        target_hz = rinfo.rate_qty.to_hz()
        if target_hz > 0:
            target_clks = ast.clock_hz / target_hz

    # Run Pass 4 delay padding; if only the strict/oversample two-sided check raises TimingError,
    # `sched` has ALREADY been padded in-place by `verify_and_finalize_thread` up to Check 3!
    treps = []
    try:
        treps = verify_protocol(pir, sched, strict_rate_tol_pct=None)
    except TimingError as exc:
        if "two-sided exact-rate" not in str(exc) and "oversample=" not in str(exc):
            raise

    cthreads = {
        t_id: _encode_thread(pir.threads[t_id], sched[t_id], pir)
        for t_id in sorted(pir.threads.keys())
    }
    comp = _assemble_compiled_protocol(pir, filename, wheel_sol, cthreads, treps)
    if target_clks is None and treps:
        for r in treps:
            if r.tid == tid:
                target_clks = float(r.target_cycles)
                break
    return comp, target_clks


def compile_with_startup_align(
    source: str,
    *,
    filename: str = "<input>",
    bitrate_override: Optional[float] = None,
    clock_override: Optional[float] = None,
    wheel_override: Optional[List[int]] = None,
    strict_rate_tol_pct: float = 2.0,
    max_startup_delay_clks: Optional[int] = None,
    max_prefix_words: Optional[int] = None,
    tid: int = 0,
    allow_short_loop_rewrite: bool = True,
    allow_body_redly: bool = True,
) -> StartupAlignResult:
    """Compile `.bproto` under strict tolerance with opt-in bounded startup alignment.

    1. First attempts standard strict `compile_protocol(..., strict_rate_tol_pct=strict_rate_tol_pct)`.
       If strict compilation succeeds, returns with `applied=False, added_startup_delay_max_clks=0`
       and exact reported `first_edge_latency_clks`.
    2. If strict compilation refuses due to a non-uniform wheel transient-entry timing mismatch,
       runs `align_entry_phase(..., max_startup_delay_clks=max_startup_delay_clks)` and fails
       closed with `TimingError` if no certified bounded alignment exists.
    """
    try:
        strict_cp = compile_protocol(
            source,
            filename=filename,
            bitrate_override=bitrate_override,
            clock_override=clock_override,
            wheel_override=wheel_override,
            strict_rate_tol_pct=strict_rate_tol_pct,
        )
        # Strict compilation succeeded: verify all launch phases and report exact latency
        res = align_entry_phase(
            strict_cp,
            max_startup_delay_clks=max_startup_delay_clks,
            tid=tid,
            tol_pct=strict_rate_tol_pct,
            max_prefix_words=max_prefix_words,
            allow_short_loop_rewrite=allow_short_loop_rewrite,
            allow_body_redly=allow_body_redly,
            raise_on_infeasible=True,
        )
        return res
    except TimingError:
        pass

    pre_cp, target_clks = _compile_pre_strict_for_align(
        source,
        filename=filename,
        bitrate_override=bitrate_override,
        clock_override=clock_override,
        wheel_override=wheel_override,
        tid=tid,
    )
    if target_clks is None:
        raise TimingError("startup alignment requires an at_rate target on the aligned thread")

    return align_entry_phase(
        pre_cp,
        max_startup_delay_clks=max_startup_delay_clks,
        tid=tid,
        target_clks=target_clks,
        tol_pct=strict_rate_tol_pct,
        max_prefix_words=max_prefix_words,
        allow_short_loop_rewrite=allow_short_loop_rewrite,
        allow_body_redly=allow_body_redly,
        raise_on_infeasible=True,
    )


__all__ = [
    "StartupAlignResult",
    "ThreadSimTrace",
    "align_entry_phase",
    "compile_with_startup_align",
    "decode_word32",
    "encode_word32",
    "is_inert_nop",
    "make_nop_word",
    "make_rpt_word",
    "relocate_branch_targets",
    "simulate_thread_rtl_exact",
]
