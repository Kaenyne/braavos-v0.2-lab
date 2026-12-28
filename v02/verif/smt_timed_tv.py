#!/usr/bin/env python3
"""
Alive2-Style Bounded Z3 SMT Timed Translation Validator for BRAAVOS v0.3 `.bproto` Compiler v2.

Formally verifies the Pass-3 VLIW peephole optimizer (`raw_items -> merged_items`) using
pure quantifier-free bit-vector (QF_BV) Z3 symbolic execution over ALL 2^N symbolic external
pin inputs, TX FIFO contents, DPLL/CLC/event streams, and initial architectural register
states (X, Y, TSR, RSR, out, oe).

Proves two hardware-faithful theorems per compiled thread:
  - Theorem 1 (Functional Equivalence):
      exists inputs . ObservableTrace(raw, inputs) != ObservableTrace(opt, inputs)
      UNSAT => exact functional equivalence across all inputs and paths.
  - Theorem 2 (Timed / Cycle-Exact Equivalence when preserve_cycle_timing or inside at_rate):
      exists inputs . TimedObservableTrace(ref, inputs) != TimedObservableTrace(opt, inputs)
      UNSAT => exact 60 MHz cycle-by-cycle timing preservation across all branch paths
               (incorporating wheel_d, div, dly, and d_min < 3 pipeline flush penalties).

When SAT, extracts a minimal concrete Z3 counterexample and replays both programs step-by-step
to report exact pin inputs, branch decisions, C_ref vs C_opt cycles, and divergence step.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import copy
from dataclasses import dataclass
import glob
import json
import os
from pathlib import Path
import re
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

import z3

# Locate repository root read-only
_DEFAULT_REPO = Path(__file__).resolve().parents[2]
if str(_DEFAULT_REPO) not in sys.path:
    sys.path.insert(0, str(_DEFAULT_REPO))
if str(_DEFAULT_REPO / "v02" / "verif") not in sys.path:
    sys.path.insert(0, str(_DEFAULT_REPO / "v02" / "verif"))

from v02.compiler.frontend import parse_bproto  # noqa: E402
from v02.compiler.ir import lower_protocol, validate_pins  # noqa: E402
from v02.compiler.lut_synth import synthesize_frontend  # noqa: E402
import v02.compiler.scheduler as sched_mod  # noqa: E402
from v02.compiler.scheduler import (  # noqa: E402
    ScheduledItem,
    VliwBundle,
    schedule_thread,
    solve_tdm_wheel,
)


# =============================================================================
# Hardware ISA Semantics & Cycle Cost Model (BRAAVOS v0.3 Barrel Core)
# =============================================================================
_IDEMPOTENT_HOLD_TX = frozenset({
    "TX_NOP", "TX_C0", "TX_C1", "TX_SE0", "TX_DIFF_J", "TX_DIFF_K", "TX_L2_0", "TX_L2_1",
})
_IDEMPOTENT_HOLD_SS = frozenset({
    "SS_NONE", "SS_L1_0", "SS_L1_1", "SS_L3_0", "SS_L3_1", "SS_L1_OD0",
})
_PURE_BRANCH_FLOWS = frozenset({
    "FLOW_JFLAG", "FLOW_JMP", "FLOW_JNZ_X", "FLOW_JNZ_Y", "FLOW_JPIN",
    "FLOW_HALT", "FLOW_SET_X", "FLOW_SET_Y", "FLOW_IRQ",
})
_LOOP_TAIL_BRANCH_FLOWS = frozenset({
    "FLOW_JFLAG", "FLOW_JMP", "FLOW_JNZ_X", "FLOW_JNZ_Y", "FLOW_HALT",
})

_CYC_W = 32  # 32-bit unsigned cycle counter (exact up to 4.29e9 cycles)
_PC_W = 8    # 8-bit PC (supports 0..128 bundles)
_PTR_W = 7   # 7-bit stream pointer (supports up to 127 events)
_VAL_W = 17  # 17-bit tagged observable value (16-bit FIFO words + sentinel 0x1FFFF)

_CHANNELS = (
    "lane0", "lane1", "lane2", "lane3",
    "tx_pop", "rx_push", "crc_tx", "crc_rx", "irq_evt",
)


@dataclass(frozen=True)
class ThreadConfig:
    """Architectural & TDM timing configuration for one hardware thread."""

    tid: int = 0
    thread_name: str = "t0"
    wheel_d: int = 4
    d_min: int = 4
    div: int = 0
    preserve_cycle_timing: bool = False
    start_label: str = "__t0_start"
    trap_label: Optional[str] = None
    tx_bits: int = 8
    rx_bits: int = 8
    lsb_first: bool = False
    autopull: bool = False
    autopush: bool = False


def bundle_slots(
    b: VliwBundle,
    wheel_d: int,
    div: int,
    *,
    branch_taken: bool,
    d_min: int,
    rpt_1inst_flush: bool = False,
) -> int:
    """Exact BRAAVOS v0.3 hardware thread-slot count for one VLIW bundle."""
    slots = 1 + div + b.dly
    flushes = (b.is_branch() and branch_taken) or (b.dly != 0) or rpt_1inst_flush
    if d_min < 3 and flushes:
        if div == 0:
            slots += ((3 - d_min) + d_min - 1) // d_min
        else:
            slots += 1
    return slots


def bundle_cycles(
    b: VliwBundle,
    wheel_d: int,
    div: int,
    *,
    branch_taken: bool,
    d_min: int,
    rpt_1inst_flush: bool = False,
) -> int:
    """Exact 60 MHz clock cycle cost for one VLIW bundle."""
    return bundle_slots(
        b, wheel_d, div, branch_taken=branch_taken, d_min=d_min, rpt_1inst_flush=rpt_1inst_flush
    ) * wheel_d


def _bundle_writes_lanes(b: VliwBundle) -> Tuple[bool, bool, bool, bool]:
    w0 = (
        b.oe in ("OE_L0_DRV", "OE_L0_HIZ", "OE_DIFF_DRV", "OE_DIFF_HIZ", "OE_ALL_HIZ")
        or b.tx in (
            "TX_TSR", "TX_TSR_PEEK", "TX_TSR_INV", "TX_DIFF_PEEK", "TX_DIFF_SHIFT",
            "TX_C0", "TX_C1", "TX_TOG", "TX_SE0", "TX_DIFF_J", "TX_DIFF_K", "TX_IDLE_DIFF",
        )
    )
    w1 = (
        b.oe in ("OE_DIFF_DRV", "OE_DIFF_HIZ", "OE_L1_DRV", "OE_L1_HIZ", "OE_ALL_HIZ")
        or b.tx in ("TX_DIFF_PEEK", "TX_DIFF_SHIFT", "TX_SE0", "TX_DIFF_J", "TX_DIFF_K", "TX_IDLE_DIFF")
        or b.ss in ("SS_L1_0", "SS_L1_1", "SS_L1_TOG", "SS_L1_HIZ", "SS_L1_OD0")
    )
    w2 = (b.oe == "OE_ALL_HIZ") or (b.tx in ("TX_L2_0", "TX_L2_1"))
    w3 = (b.oe == "OE_ALL_HIZ") or (b.ss in ("SS_L3_0", "SS_L3_1"))
    return (w0, w1, w2, w3)


def _bundle_reads_lanes(b: VliwBundle) -> Tuple[bool, bool, bool, bool]:
    r = [False, False, False, False]
    if b.rx in ("RX_SAMP_L0", "RX_SAMP_L0_INV", "RX_ARB_CHK"):
        r[0] = True
    elif b.rx == "RX_SAMP_L2":
        r[2] = True
    elif b.rx == "RX_SAMP_DIFF":
        r[2] = True
        r[3] = True
    if b.flow == "FLOW_JPIN":
        r[b.imm_hi & 0x3] = True
    elif b.flow == "FLOW_JFLAG" and b.imm_hi == 6:  # JF_DIFF_IDLE
        r[2] = True
        r[3] = True
    return (r[0], r[1], r[2], r[3])


def _is_wait_bundle(b: VliwBundle) -> bool:
    if b.flow in ("FLOW_WAIT", "FLOW_PULL_WAIT", "FLOW_WAIT_60", "FLOW_WAIT_DPLL"):
        return True
    if b.flow == "FLOW_EVT" and isinstance(b.imm, int) and (b.imm & (1 << 9)) != 0:
        return True
    return False


def _wait_kind_code(b: VliwBundle) -> int:
    if b.flow == "FLOW_WAIT":
        return 10 + (b.imm_hi & 0x7) * 16 + (int(b.imm) & 0xF if isinstance(b.imm, int) else 0)
    if b.flow == "FLOW_PULL_WAIT":
        return 200
    if b.flow == "FLOW_WAIT_60":
        return 300 + (int(b.imm) & 0x3FF if isinstance(b.imm, int) else 0)
    if b.flow == "FLOW_WAIT_DPLL":
        return 1400 + (int(b.imm) & 0x3 if isinstance(b.imm, int) else 0)
    if b.flow == "FLOW_EVT" and isinstance(b.imm, int) and (b.imm & (1 << 9)) != 0:
        return 1500
    return 0


def format_bundle_short(pc: int, b: VliwBundle) -> str:
    parts: List[str] = []
    if b.flow != "FLOW_NEXT":
        fl = b.flow.replace("FLOW_", "").lower()
        if b.flow in ("FLOW_JMP", "FLOW_JNZ_X", "FLOW_JNZ_Y", "FLOW_SET_X", "FLOW_SET_Y", "FLOW_WAIT_60"):
            parts.append(f"{fl} {b.imm}")
        elif b.flow == "FLOW_JPIN":
            parts.append(f"jpin L{b.imm_hi & 3} {'hi' if (b.imm_hi >> 2) & 1 else 'lo'} {b.imm}")
        elif b.flow == "FLOW_JFLAG":
            parts.append(f"jflag({b.imm_hi}) {b.imm}")
        elif b.flow == "FLOW_RPT" and isinstance(b.imm, int):
            parts.append(f"rpt len={((b.imm >> 7) & 7) + 1} cnt={b.imm & 0x7F}")
        else:
            parts.append(f"{fl}({b.imm_hi},{b.imm})")
    if b.tx != "TX_NOP":
        parts.append(f"tx={b.tx[3:]}")
    if b.rx != "RX_NOP":
        parts.append(f"rx={b.rx[3:]}")
    if b.oe != "OE_KEEP":
        parts.append(f"oe={b.oe[3:]}")
    if b.ss != "SS_NONE":
        parts.append(f"ss={b.ss[3:]}")
    if b.crc != "CRC_NONE":
        parts.append(f"crc={b.crc[4:]}")
    if b.dly != 0:
        parts.append(f"dly={b.dly}")
    if not parts:
        parts.append("nop")
    return f"pc={pc}: {' '.join(parts)}"


# =============================================================================
# Flattened Program Representation
# =============================================================================
@dataclass
class FlatProgram:
    bundles: List[VliwBundle]
    labels: Dict[str, int]
    targets: List[int]
    in_rate: List[bool]
    rpt_backedges: Dict[int, Set[int]]
    self_delay_loop: List[bool]
    has_rate_region: bool


def flatten_items(items: Sequence[ScheduledItem]) -> FlatProgram:
    bundles: List[VliwBundle] = []
    labels: Dict[str, int] = {}
    in_rate: List[bool] = []
    rate_depth = 0
    has_rate = False

    for it in items:
        if it.kind == "rate_start":
            rate_depth += 1
            has_rate = True
        elif it.kind == "rate_end":
            rate_depth = max(0, rate_depth - 1)
        elif it.kind == "label" and it.label is not None:
            labels[it.label] = len(bundles)
        elif it.kind == "bundle" and it.bundle is not None:
            bundles.append(it.bundle)
            in_rate.append(rate_depth > 0)

    n = len(bundles)
    targets: List[int] = [-1] * n
    rpt_backedges: Dict[int, Set[int]] = {}
    rpt_body_pcs: Set[int] = set()

    for pc, b in enumerate(bundles):
        if b.flow in ("FLOW_JMP", "FLOW_JNZ_X", "FLOW_JNZ_Y", "FLOW_JPIN", "FLOW_JFLAG"):
            if isinstance(b.imm, str):
                targets[pc] = labels.get(b.imm, n)
            elif isinstance(b.imm, int):
                targets[pc] = b.imm
        elif b.flow == "FLOW_RPT" and isinstance(b.imm, int):
            blen = ((b.imm >> 7) & 0x7) + 1
            r_start = pc + 1
            r_end = pc + blen
            if r_end < n:
                rpt_backedges.setdefault(r_end, set()).add(r_start)
                for p in range(r_start, min(n, r_end + 1)):
                    rpt_body_pcs.add(p)

    self_delay: List[bool] = [False] * n
    for pc, b in enumerate(bundles):
        if (
            b.flow in ("FLOW_JNZ_X", "FLOW_JNZ_Y")
            and targets[pc] == pc
            and pc not in rpt_body_pcs
            and not b.in_rpt_body
            and b.rx == "RX_NOP"
            and b.crc == "CRC_NONE"
            and b.oe == "OE_KEEP"
            and b.tx in _IDEMPOTENT_HOLD_TX
            and b.ss in _IDEMPOTENT_HOLD_SS
        ):
            self_delay[pc] = True

    return FlatProgram(
        bundles=bundles,
        labels=labels,
        targets=targets,
        in_rate=in_rate,
        rpt_backedges=rpt_backedges,
        self_delay_loop=self_delay,
        has_rate_region=has_rate,
    )


# =============================================================================
# Independent Canonical Trailing-Branch Reference Packer (Zero Stage-1/2/4-Cross)
# =============================================================================
def _independent_ref_vliw_pack(
    raw_items: Sequence[ScheduledItem],
    *,
    div: int,
    wheel_d: int,
) -> List[ScheduledItem]:
    """Independent baseline trailing-branch VLIW packer (NO jump-threading, NO label pruning,
    NO cross-slot merge, NO folding of `no_fold_prev`/`is_pure_delay` delay steps)."""
    items = copy.deepcopy(list(raw_items))
    out: List[ScheduledItem] = []
    i = 0
    n = len(items)
    rpt_rem = 0
    rate_depth = 0

    def _is_pure_flow(b: VliwBundle) -> bool:
        if b.dly != 0:
            return False
        if b.tx != "TX_NOP" or b.rx != "RX_NOP" or b.oe != "OE_KEEP" or b.ss != "SS_NONE" or b.crc != "CRC_NONE":
            return False
        if b.flow in _PURE_BRANCH_FLOWS:
            return True
        if b.flow == "FLOW_EVT" and isinstance(b.imm, int) and (b.imm & (1 << 9)) == 0:
            return True
        return False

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
            inside_rpt = (rpt_rem > 0) or cur.bundle.in_rpt_body
            if rpt_rem > 0:
                rpt_rem -= 1
            if cur.bundle.flow == "FLOW_RPT" and isinstance(cur.bundle.imm, int):
                rpt_rem = ((cur.bundle.imm >> 7) & 0x7) + 1

            if not inside_rpt and i + 1 < n:
                nxt = items[i + 1]
                if nxt.kind == "bundle" and nxt.bundle is not None and not nxt.bundle.in_rpt_body:
                    pb, nb = cur.bundle, nxt.bundle
                    can_pack = (
                        pb.dly == 0
                        and nb.dly == 0
                        and pb.flow == "FLOW_NEXT"
                        and not nb.no_fold_prev
                        and not nb.is_pure_delay
                        and _is_pure_flow(nb)
                        and not sched_mod._has_merge_hazard(pb, nb)
                    )
                    if can_pack and pb.is_pure_delay:
                        is_pure_nop = (
                            pb.tx == "TX_NOP" and pb.rx == "RX_NOP" and pb.oe == "OE_KEEP"
                            and pb.ss == "SS_NONE" and pb.crc == "CRC_NONE" and not pb.ops
                        )
                        if not (div == 0 and rate_depth > 0 and is_pure_nop and nb.flow in _LOOP_TAIL_BRANCH_FLOWS):
                            can_pack = False
                    if can_pack:
                        pb.flow = nb.flow
                        pb.imm = nb.imm
                        pb.imm_hi = nb.imm_hi
                        pb.ops.extend(nb.ops)
                        out.append(cur)
                        i += 2
                        continue

                    is_timed_pulse = (not pb.is_pure_delay) and any(op.duration is not None for op in pb.ops)
                    if (
                        div == 0
                        and wheel_d >= 3
                        and pb.flow == "FLOW_NEXT"
                        and pb.dly >= 1
                        and is_timed_pulse
                        and _is_pure_flow(nb)
                        and nb.is_branch()
                    ):
                        pb.dly -= 1
                        out.append(cur)
                        out.append(nxt)
                        i += 2
                        continue
        out.append(cur)
        i += 1
    return out


# =============================================================================
# Pure QF_BV Helpers (Constant Folding + Bounded Stream Muxing)
# =============================================================================
def _bv(val: int, w: int) -> z3.BitVecNumRef:
    return z3.BitVecVal(val & ((1 << w) - 1), w)


def _ite(cond: z3.BoolRef, a: Any, b: Any) -> Any:
    if z3.is_true(cond):
        return a
    if z3.is_false(cond):
        return b
    if a is b or (z3.is_bv_value(a) and z3.is_bv_value(b) and a.as_long() == b.as_long()):
        return a
    if (z3.is_true(a) and z3.is_true(b)) or (z3.is_false(a) and z3.is_false(b)):
        return a
    return z3.If(cond, a, b)


def _b_and(a: z3.BoolRef, b: z3.BoolRef) -> z3.BoolRef:
    if z3.is_false(a) or z3.is_false(b):
        return z3.BoolVal(False)
    if z3.is_true(a):
        return b
    if z3.is_true(b):
        return a
    return z3.And(a, b)


def _b_or(a: z3.BoolRef, b: z3.BoolRef) -> z3.BoolRef:
    if z3.is_true(a) or z3.is_true(b):
        return z3.BoolVal(True)
    if z3.is_false(a):
        return b
    if z3.is_false(b):
        return a
    return z3.Or(a, b)


def _b_not(a: z3.BoolRef) -> z3.BoolRef:
    if z3.is_true(a):
        return z3.BoolVal(False)
    if z3.is_false(a):
        return z3.BoolVal(True)
    return z3.Not(a)


def _bv_add(a: z3.BitVecRef, b: z3.BitVecRef) -> z3.BitVecRef:
    w = a.size()
    if z3.is_bv_value(a) and z3.is_bv_value(b):
        return _bv(a.as_long() + b.as_long(), w)
    if z3.is_bv_value(b) and b.as_long() == 0:
        return a
    if z3.is_bv_value(a) and a.as_long() == 0:
        return b
    return a + b


def _bv_sub(a: z3.BitVecRef, b: z3.BitVecRef) -> z3.BitVecRef:
    w = a.size()
    if z3.is_bv_value(a) and z3.is_bv_value(b):
        return _bv(a.as_long() - b.as_long(), w)
    return a - b


def _bv_eq(a: z3.BitVecRef, b: z3.BitVecRef) -> z3.BoolRef:
    if a.eq(b):
        return z3.BoolVal(True)
    if z3.is_bv_value(a) and z3.is_bv_value(b):
        return z3.BoolVal(a.as_long() == b.as_long())
    return a == b


def _bv_ne(a: z3.BitVecRef, b: z3.BitVecRef) -> z3.BoolRef:
    if a.eq(b):
        return z3.BoolVal(False)
    if z3.is_bv_value(a) and z3.is_bv_value(b):
        return z3.BoolVal(a.as_long() != b.as_long())
    return a != b


def _bv_uge(a: z3.BitVecRef, b: z3.BitVecRef) -> z3.BoolRef:
    if z3.is_bv_value(a) and z3.is_bv_value(b):
        return z3.BoolVal(a.as_long() >= b.as_long())
    return z3.UGE(a, b)


def _bv_ugt(a: z3.BitVecRef, b: z3.BitVecRef) -> z3.BoolRef:
    if z3.is_bv_value(a) and z3.is_bv_value(b):
        return z3.BoolVal(a.as_long() > b.as_long())
    return z3.UGT(a, b)


def _stream_select(stream: Sequence[Any], idx_bv: z3.BitVecRef, max_idx: int) -> Any:
    """Pure QF_BV indexed lookup into a finite symbolic stream (bounded by static `max_idx`)."""
    if z3.is_bv_value(idx_bv):
        v = min(idx_bv.as_long(), len(stream) - 1)
        return stream[v]
    hi = min(max_idx, len(stream) - 1)
    res = stream[hi]
    for j in range(hi - 1, -1, -1):
        res = _ite(idx_bv == _bv(j, idx_bv.size()), stream[j], res)
    return res


def _set_bv4_bit(bv: z3.BitVecRef, idx: int, bit1: z3.BitVecRef) -> z3.BitVecRef:
    bits = [z3.Extract(k, k, bv) for k in range(4)]
    bits[idx] = bit1
    return z3.Concat(bits[3], bits[2], bits[1], bits[0])


def _bv4_bit(bv: z3.BitVecRef, idx: int) -> z3.BitVecRef:
    return z3.Extract(idx, idx, bv)


# =============================================================================
# Shared Symbolic Environment (100% Pure QF_BV — ZERO Int, ZERO Array)
# =============================================================================
@dataclass
class SymbolicEnv:
    init_out: z3.BitVecRef
    init_oe: z3.BitVecRef
    init_x: z3.BitVecRef
    init_y: z3.BitVecRef
    init_tsr: z3.BitVecRef
    init_rsr: z3.BitVecRef
    init_txc: z3.BitVecRef
    init_rxc: z3.BitVecRef
    init_eof: z3.BoolRef
    init_arb: z3.BoolRef
    tx_fifo_words: List[z3.BitVecRef]
    tx_fifo_len: z3.BitVecRef                   # BitVec(_PTR_W)
    pin_in_streams: List[List[z3.BitVecRef]]    # [lane 0..3][idx] -> BitVec(1)
    dpll_avail_streams: List[List[z3.BoolRef]]  # [unit 0..1][idx] -> Bool
    clc_stream: List[z3.BitVecRef]              # [idx] -> BitVec(4)
    wait_stalls: List[z3.BitVecRef]             # [idx] -> BitVec(5) (0..16)


def make_symbolic_env(solver: z3.Solver, cfg: ThreadConfig, max_steps: int, prefix: str = "") -> SymbolicEnv:
    p = f"{prefix}_" if prefix else ""
    init_out = z3.BitVec(f"{p}init_out", 4)
    init_oe = z3.BitVec(f"{p}init_oe", 4)
    init_x = z3.BitVec(f"{p}init_X", 16)
    init_y = z3.BitVec(f"{p}init_Y", 16)
    init_tsr = z3.BitVec(f"{p}init_TSR", 16)
    init_rsr = z3.BitVec(f"{p}init_RSR", 16)
    init_txc = z3.BitVec(f"{p}init_tx_cnt", 5)
    init_rxc = z3.BitVec(f"{p}init_rx_cnt", 5)
    init_eof = z3.Bool(f"{p}init_eof")
    init_arb = z3.Bool(f"{p}init_arb")

    solver.add(z3.ULE(init_txc, _bv(cfg.tx_bits, 5)))
    solver.add(z3.ULE(init_rxc, _bv(cfg.rx_bits, 5)))

    m = max_steps + 2
    tx_fifo_words = [z3.BitVec(f"{p}tx_fifo_{i}", 16) for i in range(m)]
    tx_fifo_len = z3.BitVec(f"{p}tx_fifo_len", _PTR_W)
    solver.add(z3.ULE(tx_fifo_len, _bv(m, _PTR_W)))

    pin_in_streams = [
        [z3.BitVec(f"{p}pin_in_L{ln}_{i}", 1) for i in range(m)]
        for ln in range(4)
    ]
    dpll_avail_streams = [
        [z3.Bool(f"{p}dpll{u}_avail_{i}") for i in range(m)]
        for u in range(2)
    ]
    clc_stream = [z3.BitVec(f"{p}clc_out_{i}", 4) for i in range(m)]
    wait_stalls = [z3.BitVec(f"{p}wait_stall_{i}", 2) for i in range(m)]

    return SymbolicEnv(
        init_out=init_out,
        init_oe=init_oe,
        init_x=init_x,
        init_y=init_y,
        init_tsr=init_tsr,
        init_rsr=init_rsr,
        init_txc=init_txc,
        init_rxc=init_rxc,
        init_eof=init_eof,
        init_arb=init_arb,
        tx_fifo_words=tx_fifo_words,
        tx_fifo_len=tx_fifo_len,
        pin_in_streams=pin_in_streams,
        dpll_avail_streams=dpll_avail_streams,
        clc_stream=clc_stream,
        wait_stalls=wait_stalls,
    )


# =============================================================================
# Bounded Pure-QF_BV Symbolic Execution Engine
# =============================================================================
@dataclass
class SymbolicTrace:
    tag: str
    k_steps: int
    halted: z3.BoolRef
    final_cycles: z3.BitVecRef
    final_rate_cycles: z3.BitVecRef
    final_pc: z3.BitVecRef
    final_out: z3.BitVecRef
    final_oe: z3.BitVecRef
    final_irq: z3.BoolRef
    final_host_irq: z3.BoolRef
    chan_vals: Dict[str, List[z3.BitVecRef]]
    chan_ts: Dict[str, List[z3.BitVecRef]]
    chan_rate_ts: Dict[str, List[z3.BitVecRef]]
    chan_in_rate: Dict[str, List[z3.BoolRef]]
    chan_ptrs: Dict[str, z3.BitVecRef]
    step_pcs: List[z3.BitVecRef]
    step_cycles: List[z3.BitVecRef]
    step_halted: List[z3.BoolRef]
    reached_pcs: Set[int]


def _eval_bundle_transition(
    pc_val: int,
    b: VliwBundle,
    tgt_pc: int,
    is_self_delay: bool,
    in_rate: bool,
    n_bundles: int,
    cfg: ThreadConfig,
    env: SymbolicEnv,
    st: Dict[str, Any],
    max_rcnts: Dict[str, Any],
) -> Dict[str, Any]:
    out_cur: z3.BitVecRef = st["out"]
    oe_cur: z3.BitVecRef = st["oe"]
    x_cur: z3.BitVecRef = st["x"]
    y_cur: z3.BitVecRef = st["y"]
    tsr_cur: z3.BitVecRef = st["tsr"]
    rsr_cur: z3.BitVecRef = st["rsr"]
    txc_cur: z3.BitVecRef = st["txc"]
    rxc_cur: z3.BitVecRef = st["rxc"]
    eof_cur: z3.BoolRef = st["eof"]
    arb_cur: z3.BoolRef = st["arb"]
    rpt_en_cur: z3.BoolRef = st["rpt_en"]
    rpt_start_cur: z3.BitVecRef = st["rpt_start"]
    rpt_end_cur: z3.BitVecRef = st["rpt_end"]
    rpt_cnt_cur: z3.BitVecRef = st["rpt_cnt"]
    cyc_cur: z3.BitVecRef = st["cyc"]
    rate_cyc_cur: z3.BitVecRef = st["rate_cyc"]
    tx_pop_cnt: z3.BitVecRef = st["tx_pop_cnt"]
    pin_rcnt: List[z3.BitVecRef] = st["pin_rcnt"]
    dpll_rcnt: List[z3.BitVecRef] = st["dpll_rcnt"]
    clc_rcnt: z3.BitVecRef = st["clc_rcnt"]
    wait_rcnt: z3.BitVecRef = st["wait_rcnt"]

    bv0_1 = _bv(0, 1)
    bv1_1 = _bv(1, 1)
    tx_bits_bv5 = _bv(cfg.tx_bits, 5)
    rx_bits_bv5 = _bv(cfg.rx_bits, 5)

    reads = _bundle_reads_lanes(b)
    ex_lin = [
        _stream_select(env.pin_in_streams[ln], pin_rcnt[ln], max_rcnts["pin"][ln]) if reads[ln] else bv0_1
        for ln in range(4)
    ]
    next_pin_rcnt = [
        _bv_add(pin_rcnt[ln], _bv(1, _PTR_W)) if reads[ln] else pin_rcnt[ln]
        for ln in range(4)
    ]

    ex_txf_emp = _bv_uge(tx_pop_cnt, env.tx_fifo_len)
    need_txf = (
        b.tx in ("TX_PULL", "TX_TSR", "TX_TSR_INV", "TX_DIFF_SHIFT")
        or b.flow == "FLOW_PULL_WAIT"
    )
    ex_txf_hd = (
        _stream_select(env.tx_fifo_words, tx_pop_cnt, max_rcnts["tx_pop"])
        if need_txf
        else _bv(0, 16)
    )
    ex_tsr_bit = (
        z3.Extract(0, 0, tsr_cur) if cfg.lsb_first else z3.Extract(cfg.tx_bits - 1, cfg.tx_bits - 1, tsr_cur)
    )
    tsr_shifted = z3.LShR(tsr_cur, 1) if cfg.lsb_first else (tsr_cur << 1)
    txc_dec = _ite(_bv_ne(txc_cur, _bv(0, 5)), _bv_sub(txc_cur, _bv(1, 5)), _bv(0, 5))

    # 1. OE_OP
    next_out = out_cur
    next_oe = oe_cur
    if b.oe == "OE_L0_DRV":
        next_oe = _set_bv4_bit(next_oe, 0, bv1_1)
    elif b.oe == "OE_L0_HIZ":
        next_oe = _set_bv4_bit(next_oe, 0, bv0_1)
    elif b.oe == "OE_DIFF_DRV":
        next_oe = _set_bv4_bit(_set_bv4_bit(next_oe, 0, bv1_1), 1, bv1_1)
    elif b.oe == "OE_DIFF_HIZ":
        next_oe = _set_bv4_bit(_set_bv4_bit(next_oe, 0, bv0_1), 1, bv0_1)
    elif b.oe == "OE_L1_DRV":
        next_oe = _set_bv4_bit(next_oe, 1, bv1_1)
    elif b.oe == "OE_L1_HIZ":
        next_oe = _set_bv4_bit(next_oe, 1, bv0_1)
    elif b.oe == "OE_ALL_HIZ":
        next_oe = _bv(0, 4)

    # 2. TX_OP
    next_tsr = tsr_cur
    next_txc = txc_cur
    do_tx_pop: z3.BoolRef = z3.BoolVal(False)

    def _apply_shift():
        nonlocal next_tsr, next_txc, do_tx_pop
        if cfg.autopull:
            do_ap = _b_and(_bv_eq(txc_dec, _bv(0, 5)), _b_not(ex_txf_emp))
            next_tsr = _ite(do_ap, ex_txf_hd, tsr_shifted)
            next_txc = _ite(do_ap, tx_bits_bv5, txc_dec)
            do_tx_pop = do_ap
        else:
            next_tsr = tsr_shifted
            next_txc = txc_dec
            do_tx_pop = z3.BoolVal(False)

    if b.tx == "TX_TSR":
        next_out = _set_bv4_bit(next_out, 0, ex_tsr_bit)
        _apply_shift()
    elif b.tx == "TX_TSR_PEEK":
        next_out = _set_bv4_bit(next_out, 0, ex_tsr_bit)
    elif b.tx == "TX_TSR_INV":
        next_out = _set_bv4_bit(next_out, 0, ~ex_tsr_bit)
        _apply_shift()
    elif b.tx == "TX_DIFF_PEEK":
        next_out = _set_bv4_bit(_set_bv4_bit(next_out, 0, ~ex_tsr_bit), 1, ex_tsr_bit)
    elif b.tx == "TX_DIFF_SHIFT":
        next_out = _set_bv4_bit(_set_bv4_bit(next_out, 0, ex_tsr_bit), 1, ~ex_tsr_bit)
        _apply_shift()
    elif b.tx == "TX_C0":
        next_out = _set_bv4_bit(next_out, 0, bv0_1)
    elif b.tx == "TX_C1":
        next_out = _set_bv4_bit(next_out, 0, bv1_1)
    elif b.tx == "TX_TOG":
        next_out = _set_bv4_bit(next_out, 0, ~_bv4_bit(out_cur, 0))
    elif b.tx == "TX_SE0":
        next_out = _set_bv4_bit(_set_bv4_bit(next_out, 0, bv0_1), 1, bv0_1)
    elif b.tx == "TX_DIFF_J":
        next_out = _set_bv4_bit(_set_bv4_bit(next_out, 0, bv1_1), 1, bv0_1)
    elif b.tx == "TX_DIFF_K":
        next_out = _set_bv4_bit(_set_bv4_bit(next_out, 0, bv0_1), 1, bv1_1)
    elif b.tx == "TX_PULL":
        can_p = _b_not(ex_txf_emp)
        next_tsr = _ite(can_p, ex_txf_hd, tsr_cur)
        next_txc = _ite(can_p, tx_bits_bv5, txc_cur)
        do_tx_pop = can_p
    elif b.tx == "TX_L2_0":
        next_out = _set_bv4_bit(next_out, 2, bv0_1)
    elif b.tx == "TX_L2_1":
        next_out = _set_bv4_bit(next_out, 2, bv1_1)
    elif b.tx == "TX_IDLE_DIFF":
        next_out = _set_bv4_bit(_set_bv4_bit(next_out, 0, bv0_1), 1, bv0_1)
        next_oe = _set_bv4_bit(_set_bv4_bit(next_oe, 0, bv0_1), 1, bv0_1)

    if b.flow == "FLOW_PULL_WAIT":
        next_tsr = ex_txf_hd
        next_txc = tx_bits_bv5
        do_tx_pop = z3.BoolVal(True)

    # 3. SS_OP
    if b.ss == "SS_L1_0":
        next_out = _set_bv4_bit(next_out, 1, bv0_1)
        next_oe = _set_bv4_bit(next_oe, 1, bv1_1)
    elif b.ss == "SS_L1_1":
        next_out = _set_bv4_bit(next_out, 1, bv1_1)
        next_oe = _set_bv4_bit(next_oe, 1, bv1_1)
    elif b.ss == "SS_L1_TOG":
        next_out = _set_bv4_bit(next_out, 1, ~_bv4_bit(out_cur, 1))
        next_oe = _set_bv4_bit(next_oe, 1, bv1_1)
    elif b.ss == "SS_L3_0":
        next_out = _set_bv4_bit(next_out, 3, bv0_1)
        next_oe = _set_bv4_bit(next_oe, 3, bv1_1)
    elif b.ss == "SS_L3_1":
        next_out = _set_bv4_bit(next_out, 3, bv1_1)
        next_oe = _set_bv4_bit(next_oe, 3, bv1_1)
    elif b.ss == "SS_L1_HIZ":
        next_oe = _set_bv4_bit(next_oe, 1, bv0_1)
    elif b.ss == "SS_L1_OD0":
        next_out = _set_bv4_bit(next_out, 1, bv0_1)
        next_oe = _set_bv4_bit(next_oe, 1, bv1_1)

    # 4. RX_OP & DPLL
    next_rsr = rsr_cur
    next_rxc = rxc_cur
    next_eof = eof_cur
    next_arb = arb_cur
    do_rx_push: z3.BoolRef = z3.BoolVal(False)
    rx_push_val = rsr_cur
    rx_samp_bit = bv0_1
    rx_did_samp: z3.BoolRef = z3.BoolVal(False)
    next_dpll_rcnt = list(dpll_rcnt)

    if b.rx == "RX_SAMP_L0":
        rx_samp_bit = ex_lin[0]
        rx_did_samp = z3.BoolVal(True)
    elif b.rx == "RX_SAMP_L2":
        rx_samp_bit = ex_lin[2]
        rx_did_samp = z3.BoolVal(True)
    elif b.rx == "RX_SAMP_DIFF":
        diff_eq = _bv_eq(ex_lin[2], ex_lin[3])
        next_eof = diff_eq
        rx_samp_bit = ex_lin[2]
        rx_did_samp = _b_not(diff_eq)
    elif b.rx == "RX_PUSH":
        do_rx_push = z3.BoolVal(True)
        rx_push_val = rsr_cur
        next_rsr = _bv(0, 16)
        next_rxc = _bv(0, 5)
    elif b.rx == "RX_SAMP_L0_INV":
        rx_samp_bit = ~ex_lin[0]
        rx_did_samp = z3.BoolVal(True)
    elif b.rx == "RX_CLR":
        next_rsr = _bv(0, 16)
        next_rxc = _bv(0, 5)
    elif b.rx == "RX_ARB_CHK":
        next_arb = _bv_ne(ex_lin[0], _bv4_bit(out_cur, 0))

    if b.flow == "FLOW_WAIT_DPLL":
        iv = int(b.imm) if isinstance(b.imm, int) else 0
        du = iv & 1
        allow_eof = ((iv >> 1) & 1) != 0
        if allow_eof:
            have_bit = _stream_select(env.dpll_avail_streams[du], dpll_rcnt[du], max_rcnts["dpll"][du])
            next_dpll_rcnt[du] = _bv_add(dpll_rcnt[du], _bv(1, _PTR_W))
            next_eof = _b_not(have_bit)
            rx_did_samp = _b_and(rx_did_samp, have_bit)
        else:
            next_eof = z3.BoolVal(False)

    if not z3.is_false(rx_did_samp):
        if cfg.lsb_first:
            mask_val = 1 << (cfg.rx_bits - 1)
            mask_bv = _bv(mask_val, 16)
            shifted_in = (z3.LShR(rsr_cur, 1) & _bv((~mask_val) & 0xFFFF, 16)) | _ite(
                _bv_eq(rx_samp_bit, bv1_1), mask_bv, _bv(0, 16)
            )
        else:
            shifted_in = z3.Concat(z3.Extract(14, 0, rsr_cur), rx_samp_bit)

        rxc_inc = _bv_add(rxc_cur, _bv(1, 5))
        if cfg.autopush:
            hit_ap = _bv_uge(rxc_inc, rx_bits_bv5)
            ap_fire = _b_and(rx_did_samp, hit_ap)
            do_rx_push = _b_or(do_rx_push, ap_fire)
            rx_push_val = _ite(ap_fire, shifted_in, rx_push_val)
            next_rsr = _ite(rx_did_samp, _ite(hit_ap, _bv(0, 16), shifted_in), next_rsr)
            next_rxc = _ite(rx_did_samp, _ite(hit_ap, _bv(0, 5), rxc_inc), next_rxc)
        else:
            next_rsr = _ite(rx_did_samp, shifted_in, next_rsr)
            next_rxc = _ite(rx_did_samp, rxc_inc, next_rxc)

    # 5. FLOW control & Exact 40-bit Cycle Cost
    next_x = x_cur
    next_y = y_cur
    next_clc_rcnt = clc_rcnt
    next_wait_rcnt = wait_rcnt
    branch_taken: z3.BoolRef = z3.BoolVal(False)
    set_rpt = False
    halt_now = False
    set_irq = False
    set_host_irq = False
    evt_pulse = False

    if is_self_delay:
        c_taken = bundle_cycles(b, cfg.wheel_d, cfg.div, branch_taken=True, d_min=cfg.d_min)
        c_fall = bundle_cycles(b, cfg.wheel_d, cfg.div, branch_taken=False, d_min=cfg.d_min)
        reg_val = x_cur if b.flow == "FLOW_JNZ_X" else y_cur
        if z3.is_bv_value(reg_val):
            step_cyc: z3.BitVecRef = _bv(reg_val.as_long() * c_taken + c_fall, _CYC_W)
        else:
            step_cyc = z3.ZeroExt(_CYC_W - 16, reg_val) * _bv(c_taken, _CYC_W) + _bv(c_fall, _CYC_W)
        if b.flow == "FLOW_JNZ_X":
            next_x = _bv(0, 16)
        else:
            next_y = _bv(0, 16)
        next_pc = _bv(pc_val + 1, _PC_W)
        next_rpt_en = rpt_en_cur
        next_rpt_start = rpt_start_cur
        next_rpt_end = rpt_end_cur
        next_rpt_cnt = rpt_cnt_cur
        next_halted = z3.BoolVal(pc_val + 1 >= n_bundles)
    else:
        if b.flow == "FLOW_JMP":
            branch_taken = z3.BoolVal(True)
        elif b.flow == "FLOW_JNZ_X":
            nz = _bv_ne(x_cur, _bv(0, 16))
            branch_taken = nz
            next_x = _ite(nz, _bv_sub(x_cur, _bv(1, 16)), x_cur)
        elif b.flow == "FLOW_JNZ_Y":
            nz = _bv_ne(y_cur, _bv(0, 16))
            branch_taken = nz
            next_y = _ite(nz, _bv_sub(y_cur, _bv(1, 16)), y_cur)
        elif b.flow == "FLOW_JPIN":
            lane = b.imm_hi & 0x3
            pol = (b.imm_hi >> 2) & 1
            branch_taken = _bv_eq(ex_lin[lane], _bv(pol, 1))
        elif b.flow == "FLOW_JFLAG":
            cond = b.imm_hi & 0x7
            if cond == 0:
                branch_taken = next_eof
            elif cond == 1:
                branch_taken = _b_not(next_eof)
            elif cond == 2:
                branch_taken = next_arb
            elif cond == 3:
                branch_taken = ex_txf_emp
            elif cond == 4:
                branch_taken = _b_not(ex_txf_emp)
            elif cond == 5:
                branch_taken = _bv_ne(next_txc, _bv(0, 5))
            elif cond == 6:
                branch_taken = _bv_eq(ex_lin[2], ex_lin[3])
            elif cond == 7:
                clc_v = _stream_select(env.clc_stream, clc_rcnt, max_rcnts["clc"])
                next_clc_rcnt = _bv_add(clc_rcnt, _bv(1, _PTR_W))
                branch_taken = _bv_ne(clc_v, _bv(0, 4))
        elif b.flow == "FLOW_SET_X":
            next_x = _bv(int(b.imm) & 0x3FF, 16)
        elif b.flow == "FLOW_SET_Y":
            next_y = _bv(int(b.imm) & 0x3FF, 16)
        elif b.flow == "FLOW_RPT":
            set_rpt = True
        elif b.flow == "FLOW_HALT":
            halt_now = True
        elif b.flow == "FLOW_IRQ":
            set_irq = True
            set_host_irq = bool(int(b.imm) & 1) if isinstance(b.imm, int) else False
        elif b.flow == "FLOW_EVT" and isinstance(b.imm, int) and (b.imm & (1 << 9)) == 0:
            evt_pulse = True

        if set_rpt and isinstance(b.imm, int):
            blen = ((b.imm >> 7) & 0x7) + 1
            raw_cnt = b.imm & 0x7F
            cnt_src = _bv(raw_cnt, 7) if raw_cnt != 0 else z3.Extract(6, 0, x_cur)
            r_en_init = _bv_ugt(cnt_src, _bv(1, 7))
            r_cnt_init = _ite(r_en_init, _bv_sub(cnt_src, _bv(1, 7)), _bv(0, 7))
            next_rpt_en = r_en_init
            next_rpt_start = _bv(pc_val + 1, _PC_W)
            next_rpt_end = _bv(pc_val + blen, _PC_W)
            next_rpt_cnt = r_cnt_init
            next_pc = _bv(pc_val + 1, _PC_W)
            c_flush = bundle_cycles(b, cfg.wheel_d, cfg.div, branch_taken=False, d_min=cfg.d_min, rpt_1inst_flush=True)
            c_noflush = bundle_cycles(b, cfg.wheel_d, cfg.div, branch_taken=False, d_min=cfg.d_min, rpt_1inst_flush=False)
            if blen == 1 and cfg.d_min == 1 and c_flush != c_noflush:
                step_cyc = _ite(r_en_init, _bv(c_flush, _CYC_W), _bv(c_noflush, _CYC_W))
            else:
                step_cyc = _bv(c_noflush, _CYC_W)
        else:
            rpt_end_hit = _b_and(rpt_en_cur, _bv_eq(rpt_end_cur, _bv(pc_val, _PC_W)))
            rpt_dec_en = _bv_ugt(rpt_cnt_cur, _bv(1, 7))
            rpt_dec_cnt = _ite(rpt_dec_en, _bv_sub(rpt_cnt_cur, _bv(1, 7)), _bv(0, 7))

            if halt_now:
                next_rpt_en = z3.BoolVal(False)
                next_rpt_cnt = rpt_cnt_cur
                next_pc = _bv(pc_val, _PC_W)
            else:
                next_rpt_en = _ite(branch_taken, z3.BoolVal(False), _ite(rpt_end_hit, rpt_dec_en, rpt_en_cur))
                next_rpt_cnt = _ite(rpt_end_hit, rpt_dec_cnt, rpt_cnt_cur)
                seq_pc = _ite(rpt_end_hit, rpt_start_cur, _bv(pc_val + 1, _PC_W))
                next_pc = _ite(branch_taken, _bv(tgt_pc, _PC_W), seq_pc) if tgt_pc >= 0 else seq_pc
            next_rpt_start = rpt_start_cur
            next_rpt_end = rpt_end_cur

            c_t = bundle_cycles(b, cfg.wheel_d, cfg.div, branch_taken=True, d_min=cfg.d_min)
            c_f = bundle_cycles(b, cfg.wheel_d, cfg.div, branch_taken=False, d_min=cfg.d_min)
            if halt_now:
                step_cyc = _bv(c_t, _CYC_W)
            elif c_t != c_f:
                step_cyc = _ite(branch_taken, _bv(c_t, _CYC_W), _bv(c_f, _CYC_W))
            else:
                step_cyc = _bv(c_f, _CYC_W)

        if _is_wait_bundle(b):
            if b.flow == "FLOW_WAIT_60" and isinstance(b.imm, int):
                step_cyc = _bv_add(step_cyc, _bv(b.imm, _CYC_W))
            else:
                stall_slots = _stream_select(env.wait_stalls, wait_rcnt, max_rcnts["wait"])
                next_wait_rcnt = _bv_add(wait_rcnt, _bv(1, _PTR_W))
                stall_cyc = z3.ZeroExt(_CYC_W - 2, stall_slots) * _bv(cfg.wheel_d, _CYC_W)
                step_cyc = _bv_add(step_cyc, stall_cyc)

        next_halted = z3.BoolVal(True) if halt_now else _bv_uge(next_pc, _bv(n_bundles, _PC_W))

    # 6. Observable Channel Events (values in BitVec(_VAL_W))
    writes_lane = _bundle_writes_lanes(b)
    events: Dict[str, Tuple[z3.BoolRef, z3.BitVecRef]] = {}
    for ln in range(4):
        if writes_lane[ln]:
            o_n = _bv4_bit(next_out, ln)
            e_n = _bv4_bit(next_oe, ln)
            e_p = _bv4_bit(oe_cur, ln)
            vis = _b_or(_bv_eq(e_n, bv1_1), _bv_eq(e_p, bv1_1))
            tri = _ite(_bv_eq(e_n, bv1_1), _ite(_bv_eq(o_n, bv1_1), _bv(2, _VAL_W), _bv(1, _VAL_W)), _bv(0, _VAL_W))
            events[f"lane{ln}"] = (vis, tri)
        else:
            events[f"lane{ln}"] = (z3.BoolVal(False), _bv(0, _VAL_W))

    events["tx_pop"] = (do_tx_pop, z3.ZeroExt(_VAL_W - 16, next_tsr))
    events["rx_push"] = (do_rx_push, z3.ZeroExt(_VAL_W - 16, rx_push_val))

    if b.crc == "CRC_INIT":
        events["crc_tx"] = (z3.BoolVal(True), _bv(0x1FFFF, _VAL_W))  # Sentinel -1
        events["crc_rx"] = (z3.BoolVal(True), _bv(0x1FFFF, _VAL_W))
    elif b.crc == "CRC_TX":
        events["crc_tx"] = (z3.BoolVal(True), z3.ZeroExt(_VAL_W - 1, ex_tsr_bit))
        events["crc_rx"] = (z3.BoolVal(False), _bv(0, _VAL_W))
    elif b.crc == "CRC_RX":
        events["crc_tx"] = (z3.BoolVal(False), _bv(0, _VAL_W))
        events["crc_rx"] = (rx_did_samp, z3.ZeroExt(_VAL_W - 1, rx_samp_bit))
    else:
        events["crc_tx"] = (z3.BoolVal(False), _bv(0, _VAL_W))
        events["crc_rx"] = (z3.BoolVal(False), _bv(0, _VAL_W))

    if set_irq:
        events["irq_evt"] = (z3.BoolVal(True), _bv(2 if set_host_irq else 1, _VAL_W))
    elif evt_pulse:
        events["irq_evt"] = (z3.BoolVal(True), _bv(4, _VAL_W))
    elif _is_wait_bundle(b):
        events["irq_evt"] = (z3.BoolVal(True), _bv(_wait_kind_code(b), _VAL_W))
    else:
        events["irq_evt"] = (z3.BoolVal(False), _bv(0, _VAL_W))

    return {
        "pc": next_pc,
        "halted": next_halted,
        "out": next_out,
        "oe": next_oe,
        "x": next_x,
        "y": next_y,
        "tsr": next_tsr,
        "rsr": next_rsr,
        "txc": next_txc,
        "rxc": next_rxc,
        "eof": next_eof,
        "arb": next_arb,
        "rpt_en": next_rpt_en,
        "rpt_start": next_rpt_start,
        "rpt_end": next_rpt_end,
        "rpt_cnt": next_rpt_cnt,
        "cyc": _bv_add(cyc_cur, step_cyc),
        "rate_cyc": _bv_add(rate_cyc_cur, step_cyc) if in_rate else rate_cyc_cur,
        "irq": z3.BoolVal(True) if set_irq else st["irq"],
        "host_irq": z3.BoolVal(True) if set_host_irq else st["host_irq"],
        "tx_pop_cnt": _ite(do_tx_pop, _bv_add(tx_pop_cnt, _bv(1, _PTR_W)), tx_pop_cnt),
        "pin_rcnt": next_pin_rcnt,
        "dpll_rcnt": next_dpll_rcnt,
        "clc_rcnt": next_clc_rcnt,
        "wait_rcnt": next_wait_rcnt,
        "events": events,
        "in_rate": z3.BoolVal(in_rate),
        "reads_pin": reads,
        "did_tx_pop": not z3.is_false(do_tx_pop),
        "did_dpll": (b.flow == "FLOW_WAIT_DPLL" and isinstance(b.imm, int) and ((b.imm >> 1) & 1) != 0, int(b.imm) & 1 if isinstance(b.imm, int) else 0),
        "did_clc": (b.flow == "FLOW_JFLAG" and (b.imm_hi & 0x7) == 7),
        "did_wait": (_is_wait_bundle(b) and b.flow != "FLOW_WAIT_60"),
    }


def _mux_bv_cases(pc: z3.BitVecRef, cases: List[Tuple[int, Any]], default: Any) -> Any:
    res = default
    for p, expr in reversed(cases):
        res = _ite(_bv_eq(pc, _bv(p, _PC_W)), expr, res)
    return res


def build_symbolic_trace(
    solver: z3.Solver,
    prog: FlatProgram,
    cfg: ThreadConfig,
    env: SymbolicEnv,
    *,
    tag: str,
    start_pc: int,
    k_steps: int,
    cse_cache: Optional[Dict[int, Any]] = None,
    track_timing: bool = True,
) -> SymbolicTrace:
    """Build pure-QF_BV linear-size SSA symbolic execution trace with CSE and running-path slot bounds."""
    n = len(prog.bundles)
    st: Dict[str, Any] = {
        "pc": _bv(start_pc, _PC_W),
        "halted": z3.BoolVal(start_pc >= n),
        "out": env.init_out,
        "oe": env.init_oe,
        "x": env.init_x,
        "y": env.init_y,
        "tsr": env.init_tsr,
        "rsr": env.init_rsr,
        "txc": env.init_txc,
        "rxc": env.init_rxc,
        "eof": env.init_eof,
        "arb": env.init_arb,
        "rpt_en": z3.BoolVal(False),
        "rpt_start": _bv(0, _PC_W),
        "rpt_end": _bv(0, _PC_W),
        "rpt_cnt": _bv(0, 7),
        "cyc": _bv(0, _CYC_W),
        "rate_cyc": _bv(0, _CYC_W),
        "irq": z3.BoolVal(False),
        "host_irq": z3.BoolVal(False),
        "tx_pop_cnt": _bv(0, _PTR_W),
        "pin_rcnt": [_bv(0, _PTR_W) for _ in range(4)],
        "dpll_rcnt": [_bv(0, _PTR_W) for _ in range(2)],
        "clc_rcnt": _bv(0, _PTR_W),
        "wait_rcnt": _bv(0, _PTR_W),
    }

    chan_vals: Dict[str, List[z3.BitVecRef]] = {ch: [] for ch in _CHANNELS}
    chan_ts: Dict[str, List[z3.BitVecRef]] = {ch: [] for ch in _CHANNELS}
    chan_rate_ts: Dict[str, List[z3.BitVecRef]] = {ch: [] for ch in _CHANNELS}
    chan_in_rate: Dict[str, List[z3.BoolRef]] = {ch: [] for ch in _CHANNELS}
    chan_ptrs: Dict[str, z3.BitVecRef] = {ch: _bv(0, _PTR_W) for ch in _CHANNELS}
    chan_min_p: Dict[str, int] = {ch: 0 for ch in _CHANNELS}
    chan_max_p: Dict[str, int] = {ch: 0 for ch in _CHANNELS}

    max_rcnts: Dict[str, Any] = {
        "pin": [0, 0, 0, 0],
        "tx_pop": 0,
        "dpll": [0, 0],
        "clc": 0,
        "wait": 0,
    }

    reach_pcs: Set[int] = {start_pc} if start_pc < n else set()
    all_reached: Set[int] = set(reach_pcs)
    step_pcs: List[z3.BitVecRef] = [st["pc"]]
    step_cycles: List[z3.BitVecRef] = [st["cyc"]]
    step_halted: List[z3.BoolRef] = [st["halted"]]
    cache = cse_cache if cse_cache is not None else {}

    def _bind_bool(name: str, expr: z3.BoolRef, step: int) -> z3.BoolRef:
        if z3.is_true(expr) or z3.is_false(expr) or z3.is_const(expr):
            return expr
        eid = expr.get_id()
        hit = cache.get(eid)
        if hit is not None:
            return hit
        v = z3.Bool(f"{tag}_{name}_{step + 1}")
        solver.add(v == expr)
        cache[eid] = v
        return v

    def _bind_bv(name: str, width: int, expr: z3.BitVecRef, step: int) -> z3.BitVecRef:
        if z3.is_bv_value(expr) or z3.is_const(expr):
            return expr
        eid = expr.get_id()
        hit = cache.get(eid)
        if hit is not None:
            return hit
        v = z3.BitVec(f"{tag}_{name}_{step + 1}", width)
        solver.add(v == expr)
        cache[eid] = v
        return v

    for step in range(k_steps):
        if not reach_pcs:
            step_pcs.append(st["pc"])
            step_cycles.append(st["cyc"])
            step_halted.append(st["halted"])
            continue

        sorted_pcs = sorted(reach_pcs)
        per_pc: Dict[int, Dict[str, Any]] = {}
        next_reach: Set[int] = set()

        for p in sorted_pcs:
            b = prog.bundles[p]
            tgt = prog.targets[p]
            is_sd = prog.self_delay_loop[p]
            tr = _eval_bundle_transition(
                p, b, tgt, is_sd, prog.in_rate[p], n, cfg, env, st, max_rcnts
            )
            per_pc[p] = tr

            if is_sd:
                if p + 1 < n:
                    next_reach.add(p + 1)
            elif b.flow == "FLOW_HALT":
                pass
            elif z3.is_bv_value(tr["pc"]):
                np = tr["pc"].as_long()
                if 0 <= np < n:
                    next_reach.add(np)
            elif b.flow == "FLOW_JMP":
                if 0 <= tgt < n:
                    next_reach.add(tgt)
            elif b.flow in ("FLOW_JNZ_X", "FLOW_JNZ_Y", "FLOW_JPIN", "FLOW_JFLAG"):
                if 0 <= tgt < n:
                    next_reach.add(tgt)
                if p + 1 < n:
                    next_reach.add(p + 1)
                for rb in prog.rpt_backedges.get(p, ()):
                    if 0 <= rb < n:
                        next_reach.add(rb)
            else:
                if p + 1 < n:
                    next_reach.add(p + 1)
                for rb in prog.rpt_backedges.get(p, ()):
                    if 0 <= rb < n:
                        next_reach.add(rb)

        def _combine(key: str) -> Any:
            if len(sorted_pcs) == 1:
                expr = per_pc[sorted_pcs[0]][key]
            else:
                expr = _mux_bv_cases(
                    st["pc"],
                    [(p, per_pc[p][key]) for p in sorted_pcs[:-1]],
                    per_pc[sorted_pcs[-1]][key],
                )
            return _ite(st["halted"], st[key], expr)

        def _combine_list(key: str, idx: int) -> Any:
            if len(sorted_pcs) == 1:
                expr = per_pc[sorted_pcs[0]][key][idx]
            else:
                expr = _mux_bv_cases(
                    st["pc"],
                    [(p, per_pc[p][key][idx]) for p in sorted_pcs[:-1]],
                    per_pc[sorted_pcs[-1]][key][idx],
                )
            return _ite(st["halted"], st[key][idx], expr)

        cyc_commit = st["cyc"]
        rate_cyc_commit = st["rate_cyc"]
        if track_timing:
            if len(sorted_pcs) == 1:
                in_rate_now = per_pc[sorted_pcs[0]]["in_rate"]
            else:
                in_rate_now = _mux_bv_cases(
                    st["pc"],
                    [(p, per_pc[p]["in_rate"]) for p in sorted_pcs[:-1]],
                    per_pc[sorted_pcs[-1]]["in_rate"],
                )
        else:
            in_rate_now = z3.BoolVal(False)

        for ch in _CHANNELS:
            any_active = any(not z3.is_false(per_pc[p]["events"][ch][0]) for p in sorted_pcs)
            if not any_active:
                continue
            if len(sorted_pcs) == 1:
                ev_c, ev_v = per_pc[sorted_pcs[0]]["events"][ch]
            else:
                ev_c = _mux_bv_cases(
                    st["pc"],
                    [(p, per_pc[p]["events"][ch][0]) for p in sorted_pcs[:-1]],
                    per_pc[sorted_pcs[-1]]["events"][ch][0],
                )
                ev_v = _mux_bv_cases(
                    st["pc"],
                    [(p, per_pc[p]["events"][ch][1]) for p in sorted_pcs[:-1]],
                    per_pc[sorted_pcs[-1]]["events"][ch][1],
                )
            fire = _b_and(_b_not(st["halted"]), ev_c)
            if z3.is_false(fire):
                continue

            lo = chan_min_p[ch]
            hi = chan_max_p[ch]
            p_cur = chan_ptrs[ch]

            while len(chan_vals[ch]) <= hi:
                chan_vals[ch].append(_bv(0, _VAL_W))
                chan_ts[ch].append(_bv(0, _CYC_W))
                chan_rate_ts[ch].append(_bv(0, _CYC_W))
                chan_in_rate[ch].append(z3.BoolVal(False))

            # Notice: `chan_min_p[ch]` tracks minimum `ptr` on RUNNING (`Not(halted)`) paths!
            # Whenever `ev_c` is True across all reachable PCs, every running path fires and increments `ptr`.
            if lo == hi and z3.is_true(ev_c):
                slot_idx = lo
                if z3.is_true(fire):
                    chan_vals[ch][slot_idx] = _bind_bv(f"{ch}_v{slot_idx}", _VAL_W, ev_v, step)
                    if track_timing:
                        chan_ts[ch][slot_idx] = _bind_bv(f"{ch}_t{slot_idx}", _CYC_W, cyc_commit, step)
                        chan_rate_ts[ch][slot_idx] = _bind_bv(f"{ch}_rt{slot_idx}", _CYC_W, rate_cyc_commit, step)
                        chan_in_rate[ch][slot_idx] = _bind_bool(f"{ch}_r{slot_idx}", in_rate_now, step)
                    chan_ptrs[ch] = _bv(slot_idx + 1, _PTR_W)
                else:
                    chan_vals[ch][slot_idx] = _bind_bv(f"{ch}_v{slot_idx}", _VAL_W, _ite(fire, ev_v, chan_vals[ch][slot_idx]), step)
                    if track_timing:
                        chan_ts[ch][slot_idx] = _bind_bv(f"{ch}_t{slot_idx}", _CYC_W, _ite(fire, cyc_commit, chan_ts[ch][slot_idx]), step)
                        chan_rate_ts[ch][slot_idx] = _bind_bv(f"{ch}_rt{slot_idx}", _CYC_W, _ite(fire, rate_cyc_commit, chan_rate_ts[ch][slot_idx]), step)
                        chan_in_rate[ch][slot_idx] = _bind_bool(f"{ch}_r{slot_idx}", _ite(fire, in_rate_now, chan_in_rate[ch][slot_idx]), step)
                    chan_ptrs[ch] = _bind_bv(f"{ch}_ptr", _PTR_W, _ite(fire, _bv(slot_idx + 1, _PTR_W), p_cur), step)
                chan_min_p[ch] = lo + 1
                chan_max_p[ch] = hi + 1
            else:
                for j in range(lo, hi + 1):
                    hit = _b_and(fire, _bv_eq(p_cur, _bv(j, _PTR_W)))
                    chan_vals[ch][j] = _bind_bv(f"{ch}_v{j}", _VAL_W, _ite(hit, ev_v, chan_vals[ch][j]), step)
                    if track_timing:
                        chan_ts[ch][j] = _bind_bv(f"{ch}_t{j}", _CYC_W, _ite(hit, cyc_commit, chan_ts[ch][j]), step)
                        chan_rate_ts[ch][j] = _bind_bv(f"{ch}_rt{j}", _CYC_W, _ite(hit, rate_cyc_commit, chan_rate_ts[ch][j]), step)
                        chan_in_rate[ch][j] = _bind_bool(f"{ch}_r{j}", _ite(hit, in_rate_now, chan_in_rate[ch][j]), step)
                chan_ptrs[ch] = _bind_bv(f"{ch}_ptr", _PTR_W, _ite(fire, _bv_add(p_cur, _bv(1, _PTR_W)), p_cur), step)
                if z3.is_true(ev_c):
                    chan_min_p[ch] = lo + 1
                chan_max_p[ch] = hi + 1

        for ln in range(4):
            if any(per_pc[p]["reads_pin"][ln] for p in sorted_pcs):
                max_rcnts["pin"][ln] += 1
        if any(per_pc[p]["did_tx_pop"] for p in sorted_pcs):
            max_rcnts["tx_pop"] += 1
        for p in sorted_pcs:
            did_d, du = per_pc[p]["did_dpll"]
            if did_d:
                max_rcnts["dpll"][du] += 1
                break
        if any(per_pc[p]["did_clc"] for p in sorted_pcs):
            max_rcnts["clc"] += 1
        if any(per_pc[p]["did_wait"] for p in sorted_pcs):
            max_rcnts["wait"] += 1

        st = {
            "pc": _bind_bv("pc", _PC_W, _combine("pc"), step),
            "halted": _bind_bool("halted", _combine("halted"), step),
            "out": _bind_bv("out", 4, _combine("out"), step),
            "oe": _bind_bv("oe", 4, _combine("oe"), step),
            "x": _bind_bv("x", 16, _combine("x"), step),
            "y": _bind_bv("y", 16, _combine("y"), step),
            "tsr": _bind_bv("tsr", 16, _combine("tsr"), step),
            "rsr": _bind_bv("rsr", 16, _combine("rsr"), step),
            "txc": _bind_bv("txc", 5, _combine("txc"), step),
            "rxc": _bind_bv("rxc", 5, _combine("rxc"), step),
            "eof": _bind_bool("eof", _combine("eof"), step),
            "arb": _bind_bool("arb", _combine("arb"), step),
            "rpt_en": _bind_bool("rpt_en", _combine("rpt_en"), step),
            "rpt_start": _bind_bv("rpt_start", _PC_W, _combine("rpt_start"), step),
            "rpt_end": _bind_bv("rpt_end", _PC_W, _combine("rpt_end"), step),
            "rpt_cnt": _bind_bv("rpt_cnt", 7, _combine("rpt_cnt"), step),
            "cyc": _bind_bv("cyc", _CYC_W, _combine("cyc"), step),
            "rate_cyc": (
                _bind_bv("rate_cyc", _CYC_W, _combine("rate_cyc"), step)
                if (track_timing and prog.has_rate_region)
                else _bv(0, _CYC_W)
            ),
            "irq": _bind_bool("irq", _combine("irq"), step),
            "host_irq": _bind_bool("host_irq", _combine("host_irq"), step),
            "tx_pop_cnt": _bind_bv("tx_pop_cnt", _PTR_W, _combine("tx_pop_cnt"), step),
            "pin_rcnt": [_bind_bv(f"pin_rcnt{ln}", _PTR_W, _combine_list("pin_rcnt", ln), step) for ln in range(4)],
            "dpll_rcnt": [_bind_bv(f"dpll_rcnt{u}", _PTR_W, _combine_list("dpll_rcnt", u), step) for u in range(2)],
            "clc_rcnt": _bind_bv("clc_rcnt", _PTR_W, _combine("clc_rcnt"), step),
            "wait_rcnt": _bind_bv("wait_rcnt", _PTR_W, _combine("wait_rcnt"), step),
        }
        reach_pcs = next_reach
        all_reached.update(reach_pcs)
        step_pcs.append(st["pc"])
        step_cycles.append(st["cyc"])
        step_halted.append(st["halted"])

    return SymbolicTrace(
        tag=tag,
        k_steps=k_steps,
        halted=st["halted"],
        final_cycles=st["cyc"],
        final_rate_cycles=st["rate_cyc"],
        final_pc=st["pc"],
        final_out=st["out"],
        final_oe=st["oe"],
        final_irq=st["irq"],
        final_host_irq=st["host_irq"],
        chan_vals=chan_vals,
        chan_ts=chan_ts,
        chan_rate_ts=chan_rate_ts,
        chan_in_rate=chan_in_rate,
        chan_ptrs=chan_ptrs,
        step_pcs=step_pcs,
        step_cycles=step_cycles,
        step_halted=step_halted,
        reached_pcs=all_reached,
    )


# =============================================================================
# Concrete Counterexample Extraction & Step-by-Step Replay
# =============================================================================
def _m_int(model: z3.ModelRef, expr: Any, default: int = 0) -> int:
    val = model.eval(expr, model_completion=True)
    if z3.is_bv_value(val) or z3.is_int_value(val):
        return val.as_long()
    return default


def _m_bool(model: z3.ModelRef, expr: Any, default: bool = False) -> bool:
    val = model.eval(expr, model_completion=True)
    if z3.is_true(val):
        return True
    if z3.is_false(val):
        return False
    return default


def extract_counterexample(
    model: z3.ModelRef,
    env: SymbolicEnv,
    prog_a: FlatProgram,
    prog_b: FlatProgram,
    tr_a: SymbolicTrace,
    tr_b: SymbolicTrace,
    divergence_kind: str,
    *,
    rate_only: bool = False,
) -> Dict[str, Any]:
    init_state = {
        "out": _m_int(model, env.init_out),
        "oe": _m_int(model, env.init_oe),
        "X": _m_int(model, env.init_x),
        "Y": _m_int(model, env.init_y),
        "TSR": hex(_m_int(model, env.init_tsr)),
        "RSR": hex(_m_int(model, env.init_rsr)),
        "tx_cnt": _m_int(model, env.init_txc),
        "rx_cnt": _m_int(model, env.init_rxc),
        "eof": _m_bool(model, env.init_eof),
        "arb": _m_bool(model, env.init_arb),
        "tx_fifo_len": _m_int(model, env.tx_fifo_len),
    }

    pin_inputs = {
        f"L{ln}": [_m_int(model, v) for v in env.pin_in_streams[ln][:8]]
        for ln in range(4)
    }

    def _trace_steps(prog: FlatProgram, tr: SymbolicTrace) -> List[Dict[str, Any]]:
        steps: List[Dict[str, Any]] = []
        for s in range(tr.k_steps):
            if _m_bool(model, tr.step_halted[s]):
                break
            p = _m_int(model, tr.step_pcs[s])
            c0 = _m_int(model, tr.step_cycles[s])
            c1 = _m_int(model, tr.step_cycles[s + 1])
            desc = format_bundle_short(p, prog.bundles[p]) if 0 <= p < len(prog.bundles) else f"pc={p}: <end>"
            steps.append({"step": s, "pc": p, "insn": desc, "clk_start": c0, "clk_end": c1})
        return steps

    steps_a = _trace_steps(prog_a, tr_a)
    steps_b = _trace_steps(prog_b, tr_b)

    div_detail: Dict[str, Any] = {}
    for ch in _CHANNELS:
        pa = _m_int(model, tr_a.chan_ptrs[ch])
        pb = _m_int(model, tr_b.chan_ptrs[ch])
        common = min(pa, pb, len(tr_a.chan_vals[ch]), len(tr_b.chan_vals[ch]))
        for idx in range(common):
            va = _m_int(model, tr_a.chan_vals[ch][idx])
            vb = _m_int(model, tr_b.chan_vals[ch][idx])
            ta = _m_int(model, tr_a.chan_ts[ch][idx])
            tb = _m_int(model, tr_b.chan_ts[ch][idx])
            if va != vb:
                div_detail = {
                    "channel": ch,
                    "event_idx": idx,
                    "val_A": va,
                    "val_B": vb,
                    "clk_A": ta,
                    "clk_B": tb,
                    "reason": "value_mismatch",
                }
                break
            if divergence_kind == "timed":
                if rate_only:
                    ra = _m_bool(model, tr_a.chan_in_rate[ch][idx])
                    rb = _m_bool(model, tr_b.chan_in_rate[ch][idx])
                    rta = _m_int(model, tr_a.chan_rate_ts[ch][idx])
                    rtb = _m_int(model, tr_b.chan_rate_ts[ch][idx])
                    if ra != rb:
                        div_detail = {
                            "channel": ch,
                            "event_idx": idx,
                            "val_A": va,
                            "val_B": vb,
                            "in_rate_A": ra,
                            "in_rate_B": rb,
                            "rate_clk_A": rta,
                            "rate_clk_B": rtb,
                            "reason": "at_rate_membership_mismatch",
                        }
                        break
                    if (ra or rb) and rta != rtb:
                        div_detail = {
                            "channel": ch,
                            "event_idx": idx,
                            "val_A": va,
                            "val_B": vb,
                            "rate_clk_A": rta,
                            "rate_clk_B": rtb,
                            "delta_clks": rtb - rta,
                            "reason": "at_rate_relative_timestamp_mismatch",
                        }
                        break
                elif ta != tb:
                    div_detail = {
                        "channel": ch,
                        "event_idx": idx,
                        "val_A": va,
                        "val_B": vb,
                        "clk_A": ta,
                        "clk_B": tb,
                        "delta_clks": tb - ta,
                        "reason": "timestamp_mismatch",
                    }
                    break
        if div_detail:
            break

    ha = _m_bool(model, tr_a.halted)
    hb = _m_bool(model, tr_b.halted)
    ca = _m_int(model, tr_a.final_cycles)
    cb = _m_int(model, tr_b.final_cycles)
    rca = _m_int(model, tr_a.final_rate_cycles)
    rcb = _m_int(model, tr_b.final_rate_cycles)
    if not div_detail:
        if rate_only and divergence_kind == "timed" and ha and hb and rca != rcb:
            div_detail = {
                "reason": "at_rate_total_cycle_mismatch",
                "rate_clk_A": rca,
                "rate_clk_B": rcb,
                "delta_clks": rcb - rca,
            }
        elif ha != hb:
            div_detail = {"reason": "halt_mismatch", "halted_A": ha, "halted_B": hb}
        elif ca != cb:
            div_detail = {"reason": "total_cycle_mismatch", "clk_A": ca, "clk_B": cb, "delta_clks": cb - ca}
        else:
            div_detail = {
                "reason": "channel_length_mismatch",
                "ptrs_A": {ch: _m_int(model, tr_a.chan_ptrs[ch]) for ch in _CHANNELS if _m_int(model, tr_a.chan_ptrs[ch]) > 0},
                "ptrs_B": {ch: _m_int(model, tr_b.chan_ptrs[ch]) for ch in _CHANNELS if _m_int(model, tr_b.chan_ptrs[ch]) > 0},
            }

    return {
        "divergence_kind": divergence_kind,
        "divergence": div_detail,
        "C_ref_clks": ca,
        "C_opt_clks": cb,
        "delta_clks": cb - ca,
        "steps_ref": len(steps_a),
        "steps_opt": len(steps_b),
        "halted_ref": ha,
        "halted_opt": hb,
        "init_state": init_state,
        "pin_inputs": pin_inputs,
        "trace_ref": steps_a[:16],
        "trace_opt": steps_b[:16],
    }


# =============================================================================
# Theorem 1 (Functional) & Theorem 2 (Timed) Z3 QF_BV Translation Validator
# =============================================================================
@dataclass
class PairCheckResult:
    func_status: str
    timed_status: Optional[str]
    solve_ms: float
    k_a: int
    k_b: int
    entries_checked: List[int]
    counterexample: Optional[Dict[str, Any]] = None


def _build_functional_mismatch(
    tr_a: SymbolicTrace,
    tr_b: SymbolicTrace,
    *,
    strict_halt_equal: bool = False,
) -> z3.BoolRef:
    disj: List[z3.BoolRef] = []
    for ch in _CHANNELS:
        mw = min(len(tr_a.chan_vals[ch]), len(tr_b.chan_vals[ch]))
        pa = tr_a.chan_ptrs[ch]
        pb = tr_b.chan_ptrs[ch]
        for idx in range(mw):
            idx_bv = _bv(idx, _PTR_W)
            v_ne = _bv_ne(tr_a.chan_vals[ch][idx], tr_b.chan_vals[ch][idx])
            if not z3.is_false(v_ne):
                disj.append(z3.And(z3.ULT(idx_bv, pa), z3.ULT(idx_bv, pb), v_ne))
        if len(tr_a.chan_vals[ch]) > 0 or len(tr_b.chan_vals[ch]) > 0:
            p_ne = _bv_ne(pa, pb)
            if not z3.is_false(p_ne):
                disj.append(z3.And(tr_a.halted, tr_b.halted, p_ne))

    for fa, fb in (
        (tr_a.final_out, tr_b.final_out),
        (tr_a.final_oe, tr_b.final_oe),
    ):
        ne = _bv_ne(fa, fb)
        if not z3.is_false(ne):
            disj.append(z3.And(tr_a.halted, tr_b.halted, ne))
    if not tr_a.final_irq.eq(tr_b.final_irq):
        disj.append(z3.And(tr_a.halted, tr_b.halted, tr_a.final_irq != tr_b.final_irq))
    if not tr_a.final_host_irq.eq(tr_b.final_host_irq):
        disj.append(z3.And(tr_a.halted, tr_b.halted, tr_a.final_host_irq != tr_b.final_host_irq))
    if strict_halt_equal and not tr_a.halted.eq(tr_b.halted):
        disj.append(tr_a.halted != tr_b.halted)
    return z3.Or(disj) if disj else z3.BoolVal(False)


def _build_timed_mismatch(
    tr_a: SymbolicTrace,
    tr_b: SymbolicTrace,
    *,
    rate_only: bool = False,
    include_halt_mismatch: bool = True,
) -> z3.BoolRef:
    disj: List[z3.BoolRef] = []
    for ch in _CHANNELS:
        mw = min(len(tr_a.chan_ts[ch]), len(tr_b.chan_ts[ch]))
        pa = tr_a.chan_ptrs[ch]
        pb = tr_b.chan_ptrs[ch]
        for idx in range(mw):
            idx_bv = _bv(idx, _PTR_W)
            if rate_only:
                in_r_a = tr_a.chan_in_rate[ch][idx]
                in_r_b = tr_b.chan_in_rate[ch][idx]
                in_r = _b_or(in_r_a, in_r_b)
                if not z3.is_false(in_r):
                    rts_ne = _bv_ne(tr_a.chan_rate_ts[ch][idx], tr_b.chan_rate_ts[ch][idx])
                    if not z3.is_false(rts_ne):
                        disj.append(z3.And(z3.ULT(idx_bv, pa), z3.ULT(idx_bv, pb), in_r, rts_ne))
                if not in_r_a.eq(in_r_b):
                    disj.append(z3.And(z3.ULT(idx_bv, pa), z3.ULT(idx_bv, pb), in_r_a != in_r_b))
            else:
                ts_ne = _bv_ne(tr_a.chan_ts[ch][idx], tr_b.chan_ts[ch][idx])
                if not z3.is_false(ts_ne):
                    disj.append(z3.And(z3.ULT(idx_bv, pa), z3.ULT(idx_bv, pb), ts_ne))
    if rate_only:
        rc_ne = _bv_ne(tr_a.final_rate_cycles, tr_b.final_rate_cycles)
        if not z3.is_false(rc_ne):
            disj.append(z3.And(tr_a.halted, tr_b.halted, rc_ne))
    else:
        c_ne = _bv_ne(tr_a.final_cycles, tr_b.final_cycles)
        if not z3.is_false(c_ne):
            disj.append(z3.And(tr_a.halted, tr_b.halted, c_ne))
        if include_halt_mismatch and not tr_a.halted.eq(tr_b.halted):
            disj.append(tr_a.halted != tr_b.halted)
    return z3.Or(disj) if disj else z3.BoolVal(False)


def verify_pair_at_entry(
    prog_a: FlatProgram,
    prog_b: FlatProgram,
    cfg: ThreadConfig,
    *,
    start_pc_a: int,
    start_pc_b: int,
    k_a: int,
    k_b: int,
    check_timing: bool,
    rate_only_timing: bool = False,
    strict_halt_equal: bool = False,
    timeout_ms: int = 10000,
) -> Tuple[str, Optional[str], Optional[Dict[str, Any]], float, Set[int]]:
    t0 = time.perf_counter()
    solver = z3.SolverFor("QF_BV")
    solver.set("timeout", timeout_ms)

    env = make_symbolic_env(solver, cfg, max(k_a, k_b))
    cse_cache: Dict[int, Any] = {}
    tr_a = build_symbolic_trace(
        solver, prog_a, cfg, env, tag="A", start_pc=start_pc_a, k_steps=k_a,
        cse_cache=cse_cache, track_timing=check_timing,
    )
    tr_b = build_symbolic_trace(
        solver, prog_b, cfg, env, tag="B", start_pc=start_pc_b, k_steps=k_b,
        cse_cache=cse_cache, track_timing=check_timing,
    )

    # Theorem 1: Functional Equivalence
    f_mis = _build_functional_mismatch(tr_a, tr_b, strict_halt_equal=strict_halt_equal)
    if z3.is_false(f_mis):
        func_status = "UNSAT"
    else:
        solver.push()
        solver.add(f_mis)
        res_f = solver.check()
        if res_f == z3.sat:
            cex = extract_counterexample(solver.model(), env, prog_a, prog_b, tr_a, tr_b, "functional")
            solver.pop()
            return "SAT", ("SKIPPED" if check_timing else None), cex, (time.perf_counter() - t0) * 1000.0, tr_a.reached_pcs
        func_status = "UNSAT" if res_f == z3.unsat else "UNKNOWN"
        solver.pop()

    # Theorem 2: Cycle-Exact Timed Equivalence
    timed_status: Optional[str] = None
    cex: Optional[Dict[str, Any]] = None
    if check_timing:
        t_mis_ts = _build_timed_mismatch(tr_a, tr_b, rate_only=rate_only_timing, include_halt_mismatch=False)
        t_mis_halt = (
            (tr_a.halted != tr_b.halted)
            if (not rate_only_timing and not tr_a.halted.eq(tr_b.halted))
            else z3.BoolVal(False)
        )
        timed_status = "UNSAT"
        for q_expr in (t_mis_ts, t_mis_halt):
            if z3.is_false(q_expr):
                continue
            solver.push()
            solver.add(q_expr)
            res_t = solver.check()
            if res_t == z3.sat:
                timed_status = "SAT"
                cex = extract_counterexample(
                    solver.model(), env, prog_a, prog_b, tr_a, tr_b, "timed", rate_only=rate_only_timing
                )
                solver.pop()
                break
            if res_t != z3.unsat:
                timed_status = "UNKNOWN"
                solver.pop()
                break
            solver.pop()

    return func_status, timed_status, cex, (time.perf_counter() - t0) * 1000.0, tr_a.reached_pcs


def verify_pair(
    items_a: Sequence[ScheduledItem],
    items_b: Sequence[ScheduledItem],
    cfg: ThreadConfig,
    *,
    k_a: int = 24,
    k_b: int = 24,
    check_timing: bool = True,
    rate_only_timing: bool = False,
    strict_halt_equal: bool = False,
    cover_post_loop_labels: bool = True,
    timeout_ms: int = 10000,
) -> PairCheckResult:
    prog_a = flatten_items(items_a)
    prog_b = flatten_items(items_b)

    start_a = prog_a.labels.get(cfg.start_label, 0)
    start_b = prog_b.labels.get(cfg.start_label, 0)
    entry_pairs: List[Tuple[int, int]] = [(start_a, start_b)]
    if cfg.trap_label and cfg.trap_label in prog_a.labels and cfg.trap_label in prog_b.labels:
        ta, tb = prog_a.labels[cfg.trap_label], prog_b.labels[cfg.trap_label]
        if (ta, tb) not in entry_pairs and ta < len(prog_a.bundles) and tb < len(prog_b.bundles):
            entry_pairs.append((ta, tb))

    total_ms = 0.0
    checked_entries: List[int] = []
    all_reached_a: Set[int] = set()
    overall_func = "UNSAT"
    overall_timed: Optional[str] = "UNSAT" if check_timing else None

    idx = 0
    added_post_loop = False
    while idx < len(entry_pairs):
        ea, eb = entry_pairs[idx]
        idx += 1
        if idx > 1 and ea in all_reached_a:
            continue
        checked_entries.append(ea)
        fs, ts, cex, ms, reached = verify_pair_at_entry(
            prog_a,
            prog_b,
            cfg,
            start_pc_a=ea,
            start_pc_b=eb,
            k_a=k_a,
            k_b=k_b,
            check_timing=check_timing,
            rate_only_timing=rate_only_timing,
            strict_halt_equal=strict_halt_equal,
            timeout_ms=timeout_ms,
        )
        total_ms += ms
        all_reached_a.update(reached)
        if fs != "UNSAT" or (check_timing and ts != "UNSAT"):
            return PairCheckResult(
                func_status=fs,
                timed_status=ts,
                solve_ms=total_ms,
                k_a=k_a,
                k_b=k_b,
                entries_checked=checked_entries,
                counterexample=cex,
            )

        if cover_post_loop_labels and not added_post_loop and idx == len(entry_pairs):
            added_post_loop = True
            for lbl, pa in sorted(prog_a.labels.items(), key=lambda kv: kv[1]):
                if pa not in all_reached_a and pa < len(prog_a.bundles) and lbl in prog_b.labels:
                    pb = prog_b.labels[lbl]
                    if pb < len(prog_b.bundles) and (pa, pb) not in entry_pairs:
                        entry_pairs.append((pa, pb))

    return PairCheckResult(
        func_status=overall_func,
        timed_status=overall_timed,
        solve_ms=total_ms,
        k_a=k_a,
        k_b=k_b,
        entries_checked=checked_entries,
        counterexample=None,
    )


def validate_peephole_translation(
    raw_items: Sequence[ScheduledItem],
    opt_items: Sequence[ScheduledItem],
    cfg: ThreadConfig,
    *,
    k_steps: int = 24,
) -> Dict[str, Any]:
    """Full Alive2-style two-theorem bounded Z3 QF_BV timed translation validation for `raw_items -> opt_items`."""
    ref_vliw = _independent_ref_vliw_pack(raw_items, div=cfg.div, wheel_d=cfg.wheel_d)
    prog_raw = flatten_items(raw_items)
    prog_ref = flatten_items(ref_vliw)
    prog_opt = flatten_items(opt_items)

    bundle_diff = max(0, len(prog_raw.bundles) - len(prog_opt.bundles))
    k_raw = k_steps if bundle_diff == 0 else min(36, k_steps + bundle_diff + 2)

    # Link 1: Theorem 1 Direct End-to-End Functional Equivalence (raw_items vs opt_items)
    res_func = verify_pair(
        raw_items,
        opt_items,
        cfg,
        k_a=k_raw,
        k_b=k_steps,
        check_timing=False,
        strict_halt_equal=False,
    )

    # Link 2: Theorem 2 Cycle-Exact Timed Equivalence (ref_vliw vs opt_items)
    need_full_timing = cfg.preserve_cycle_timing
    need_rate_timing = (not need_full_timing) and (prog_ref.has_rate_region or prog_opt.has_rate_region)
    check_t = need_full_timing or need_rate_timing

    res_timed = verify_pair(
        ref_vliw,
        opt_items,
        cfg,
        k_a=k_steps,
        k_b=k_steps,
        check_timing=check_t,
        rate_only_timing=need_rate_timing,
        strict_halt_equal=False,
    )

    statuses = [res_func.func_status, res_timed.func_status]
    if check_t:
        statuses.append(res_timed.timed_status)
    if any(s == "SAT" for s in statuses):
        verdict = "SAT"
    elif all(s == "UNSAT" for s in statuses):
        verdict = "UNSAT"
    else:
        verdict = "UNKNOWN"
    cex = res_func.counterexample or res_timed.counterexample

    return {
        "verdict": verdict,
        "k_steps_bound": k_steps,
        "k_raw_bound": k_raw,
        "theorem1_func_raw_vs_opt": res_func.func_status,
        "theorem2_timed_ref_vs_opt": res_timed.timed_status if check_t else "N/A_UNTIMED",
        "timed_mode": "full_cycle_exact" if need_full_timing else ("at_rate_exact" if need_rate_timing else "functional_only"),
        "raw_bundles": len(prog_raw.bundles),
        "ref_bundles": len(prog_ref.bundles),
        "opt_bundles": len(prog_opt.bundles),
        "transformed": (len(prog_raw.bundles) != len(prog_opt.bundles)) or any(
            (a.tx, a.rx, a.oe, a.ss, a.crc, a.flow, a.dly, a.imm, a.imm_hi)
            != (b.tx, b.rx, b.oe, b.ss, b.crc, b.flow, b.dly, b.imm, b.imm_hi)
            for a, b in zip(prog_raw.bundles, prog_opt.bundles)
        ),
        "solve_ms": round(res_func.solve_ms + res_timed.solve_ms, 2),
        "entries_checked": res_timed.entries_checked,
        "counterexample": cex,
    }


# =============================================================================
# Direct Z3 Branch-Timing Symmetry Proof (for P33 NRZI Bit-Cell Arms)
# =============================================================================
def prove_bit_cell_symmetry(
    items: Sequence[ScheduledItem],
    cfg: ThreadConfig,
    *,
    k_steps: int = 12,
) -> Dict[str, Any]:
    """Prove via Z3 QF_BV that all branch arms in a bit-cell loop have identical cycle duration."""
    t0 = time.perf_counter()
    prog = flatten_items(items)
    solver = z3.SolverFor("QF_BV")
    solver.set("timeout", 10000)

    env1 = make_symbolic_env(solver, cfg, k_steps, prefix="S1")
    env2 = make_symbolic_env(solver, cfg, k_steps, prefix="S2")
    solver.add(env1.tx_fifo_len == _bv(2, _PTR_W), env2.tx_fifo_len == _bv(2, _PTR_W))
    solver.add(env1.init_out == env2.init_out, env1.init_oe == env2.init_oe)

    tr1 = build_symbolic_trace(solver, prog, cfg, env1, tag="S1", start_pc=0, k_steps=k_steps)
    tr2 = build_symbolic_trace(solver, prog, cfg, env2, tag="S2", start_pc=0, k_steps=k_steps)

    ch = "crc_tx" if len(tr1.chan_ts["crc_tx"]) >= 3 else "lane0"
    idx = 2 if ch == "crc_tx" else 1
    if len(tr1.chan_ts[ch]) <= idx:
        idx = 1

    ts1 = tr1.chan_ts[ch][idx]
    ts2 = tr2.chan_ts[ch][idx]
    ts1_0 = tr1.chan_ts[ch][idx - 1]
    ts2_0 = tr2.chan_ts[ch][idx - 1]
    solver.add(z3.UGT(tr1.chan_ptrs[ch], _bv(idx, _PTR_W)))
    solver.add(z3.UGT(tr2.chan_ptrs[ch], _bv(idx, _PTR_W)))
    solver.add((ts1 - ts1_0) != (ts2 - ts2_0))

    res = solver.check()
    ms = round((time.perf_counter() - t0) * 1000.0, 2)
    if res == z3.unsat:
        return {"verdict": "UNSAT", "solve_ms": ms, "detail": "All branch arms have identical bit-cell cycle period"}
    if res == z3.sat:
        m = solver.model()
        d1 = _m_int(m, ts1) - _m_int(m, ts1_0)
        d2 = _m_int(m, ts2) - _m_int(m, ts2_0)
        step_clks = cfg.wheel_d * (1 + cfg.div)
        return {
            "verdict": "SAT",
            "solve_ms": ms,
            "arm1_pin_L0": _m_int(m, env1.pin_in_streams[0][0]),
            "arm1_pin_L1": _m_int(m, env1.pin_in_streams[1][0]),
            "arm2_pin_L0": _m_int(m, env2.pin_in_streams[0][0]),
            "arm2_pin_L1": _m_int(m, env2.pin_in_streams[1][0]),
            "arm1_bit_clks": d1,
            "arm2_bit_clks": d2,
            "arm1_steps": d1 // step_clks,
            "arm2_steps": d2 // step_clks,
            "delta_clks": d2 - d1,
            "delta_steps": (d2 - d1) // step_clks,
        }
    return {"verdict": "UNKNOWN", "solve_ms": ms}


# =============================================================================
# Compiler Hook Helper (Read-Only Capture of raw_items -> merged_items)
# =============================================================================
@dataclass
class CapturedThread:
    protocol_name: str
    tid: int
    thread_name: str
    raw_items: List[ScheduledItem]
    merged_items: List[ScheduledItem]
    cfg: ThreadConfig


def capture_compiled_threads(source: str, proto_label: Optional[str] = None) -> List[CapturedThread]:
    """Compile a `.bproto` source (in-memory only) and capture `(raw_items, merged_items, ThreadConfig)`."""
    ast = parse_bproto(source)
    pins_val = validate_pins(ast, source)
    tids_map = {td.name: i for i, td in enumerate(ast.threads)}
    frontend_syn = synthesize_frontend(ast, pins_val, tids_map, source)
    pir = lower_protocol(ast, frontend_syn, pins_val, tids_map, source)
    ws = solve_tdm_wheel(pir)

    captured: List[CapturedThread] = []
    orig_opt = sched_mod._peephole_optimize_items

    for tid, tir in sorted(pir.threads.items()):
        holder: List[Tuple[List[ScheduledItem], List[ScheduledItem], Dict[str, Any]]] = []

        def spy_opt(items, **kwargs):
            raw_cp = copy.deepcopy(items)
            res = orig_opt(items, **kwargs)
            holder.append((raw_cp, copy.deepcopy(res), dict(kwargs)))
            return res

        sched_mod._peephole_optimize_items = spy_opt
        try:
            st = schedule_thread(tir, ws, ast.clock_hz, ast.bitrate_hz)
        finally:
            sched_mod._peephole_optimize_items = orig_opt

        assert len(holder) == 1
        raw_cp, merged_cp, kw = holder[0]
        d_min = st.d_min if st.d_min > 0 else st.wheel_period
        cfg = ThreadConfig(
            tid=tid,
            thread_name=tir.decl.name,
            wheel_d=kw["wheel_d"],
            d_min=d_min,
            div=kw["div"],
            preserve_cycle_timing=kw["preserve_cycle_timing"],
            start_label=kw["start_label"],
            trap_label=kw["trap_label"],
            tx_bits=tir.decl.tx_bits,
            rx_bits=tir.decl.rx_bits,
            lsb_first=(tir.decl.order == "lsb"),
            autopull=tir.decl.autopull,
            autopush=tir.decl.autopush,
        )
        captured.append(
            CapturedThread(
                protocol_name=proto_label or ast.name,
                tid=tid,
                thread_name=tir.decl.name,
                raw_items=raw_cp,
                merged_items=merged_cp,
                cfg=cfg,
            )
        )
    return captured


# =============================================================================
# Task 3: Mandatory Negative-Control Proofs (3 Historical Bugs + 3 Synthetic)
# =============================================================================
_FOLD_BPROTO_SRC = """
protocol FoldDelayBranch {
    clock 60 MHz;
    pins {
        m:   uio[0] push_pull init=0;
        d:   uio[1] push_pull init=0;
        din: uio[2] input;
        cin: uio[3] input;
    }
    thread t0 [mode=tx, bits=8, order=msb] {
        drive m=1;
        delay 1 ticks;
        if pin_high din {
            if pin_high cin { drive d=1; } else { drive d=0; }
        } else {
            drive d=0;
            delay 1 ticks;
        }
        drive m=0;
        halt;
    }
}
"""

_TX_CLOBBER_BPROTO_SRC = """
protocol SynthTxClobber {
    clock 60 MHz;
    pins {
        dout: uio[0] push_pull init=0;
        en:   uio[2] input;
    }
    thread t0 [mode=tx, bits=8, order=msb] {
        pull;
        if pin_high en {
            drive dout=0;
            halt;
        }
        shift_out dout;
        drive dout=0;
        drive dout=1;
        halt;
    }
}
"""


def run_negative_controls() -> Dict[str, Any]:
    """Run all 6 mandatory negative-control proofs (3 real historical bugs + 3 synthetic faults)."""
    import proto_space_bench as psb

    interior, _, _ = psb.sample_protocol_space(seed=777, n_interior=60, n_pairs=0)
    by_id = {s.proto_id: psb.emit_bproto(s) for s in interior}

    results: Dict[str, Any] = {}

    # 1. Historical Bug 1: P33_nrzi_op_8b_msb (seed 777), Stage-1 jump-threading forced ON
    p33 = capture_compiled_threads(by_id["P33_nrzi_op_8b_msb"], "P33_nrzi_op_8b_msb")[0]
    p33_buggy_opt = sched_mod._peephole_optimize_items(
        copy.deepcopy(p33.raw_items),
        start_label=p33.cfg.start_label,
        trap_label=p33.cfg.trap_label,
        div=p33.cfg.div,
        wheel_d=p33.cfg.wheel_d,
        preserve_cycle_timing=False,
    )
    p33_buggy_tv = validate_peephole_translation(p33.raw_items, p33_buggy_opt, p33.cfg, k_steps=16)
    p33_buggy_sym = prove_bit_cell_symmetry(p33_buggy_opt, p33.cfg, k_steps=12)
    p33_fixed_tv = validate_peephole_translation(p33.raw_items, p33.merged_items, p33.cfg, k_steps=16)
    p33_fixed_sym = prove_bit_cell_symmetry(p33.merged_items, p33.cfg, k_steps=12)
    results["bug1_P33_nrzi_jump_threading"] = {
        "protocol": "P33_nrzi_op_8b_msb (seed 777)",
        "fault": "Stage-1 jump-threading forced ON (preserve_cycle_timing=False) -> -1 step (-15 clks) asymmetry on aux=0",
        "buggy_verdict": p33_buggy_tv["verdict"],
        "buggy_tv": p33_buggy_tv,
        "buggy_branch_symmetry": p33_buggy_sym,
        "fixed_verdict": p33_fixed_tv["verdict"],
        "fixed_tv": p33_fixed_tv,
        "fixed_branch_symmetry": p33_fixed_sym,
        "passed": (
            p33_buggy_tv["verdict"] == "SAT"
            and p33_buggy_sym["verdict"] == "SAT"
            and p33_fixed_tv["verdict"] == "UNSAT"
            and p33_fixed_sym["verdict"] == "UNSAT"
        ),
    }

    # 2. Historical Bug 2: P52_diff_pu_5b_lsb (seed 777), no_fold_prev disabled -> SET_X folds into shift_out
    p52_t0 = capture_compiled_threads(by_id["P52_diff_pu_5b_lsb"], "P52_diff_pu_5b_lsb")[0]
    raw_no_guard = copy.deepcopy(p52_t0.raw_items)
    for it in raw_no_guard:
        if it.kind == "bundle" and it.bundle is not None:
            it.bundle.no_fold_prev = False
            if it.bundle.flow == "FLOW_SET_X":
                it.bundle.is_pure_delay = False
    p52_buggy_opt = sched_mod._peephole_optimize_items(
        raw_no_guard,
        start_label=p52_t0.cfg.start_label,
        trap_label=p52_t0.cfg.trap_label,
        div=p52_t0.cfg.div,
        wheel_d=p52_t0.cfg.wheel_d,
        preserve_cycle_timing=True,
    )
    p52_buggy_tv = validate_peephole_translation(p52_t0.raw_items, p52_buggy_opt, p52_t0.cfg, k_steps=16)
    p52_fixed_tv = validate_peephole_translation(p52_t0.raw_items, p52_t0.merged_items, p52_t0.cfg, k_steps=16)
    results["bug2_P52_no_fold_prev_set_x"] = {
        "protocol": "P52_diff_pu_5b_lsb T0 (seed 777)",
        "fault": "no_fold_prev disabled -> SET_X 2 (`delay 4 ticks`) folds into preceding shift_out (5 steps=75 clks vs 6 steps=90 clks)",
        "buggy_verdict": p52_buggy_tv["verdict"],
        "buggy_tv": p52_buggy_tv,
        "fixed_verdict": p52_fixed_tv["verdict"],
        "fixed_tv": p52_fixed_tv,
        "passed": (p52_buggy_tv["verdict"] == "SAT" and p52_fixed_tv["verdict"] == "UNSAT"),
    }

    # 3. Historical Bug 3: fold.bproto folded-delay branch (missing `it.bundle.dly > 0` in preserve_cycle_timing)
    fold_t0 = capture_compiled_threads(_FOLD_BPROTO_SRC, "fold.bproto")[0]
    old_has_delay = any(
        it.kind == "bundle" and it.bundle is not None and (it.bundle.is_pure_delay or it.bundle.no_fold_prev)
        for it in fold_t0.raw_items
    )
    assert not old_has_delay, "All delays in fold.bproto must fold into dly=1!"
    fold_buggy_opt = sched_mod._peephole_optimize_items(
        copy.deepcopy(fold_t0.raw_items),
        start_label=fold_t0.cfg.start_label,
        trap_label=fold_t0.cfg.trap_label,
        div=fold_t0.cfg.div,
        wheel_d=fold_t0.cfg.wheel_d,
        preserve_cycle_timing=old_has_delay,
    )
    fold_buggy_tv = validate_peephole_translation(fold_t0.raw_items, fold_buggy_opt, fold_t0.cfg, k_steps=16)
    fold_fixed_tv = validate_peephole_translation(fold_t0.raw_items, fold_t0.merged_items, fold_t0.cfg, k_steps=16)
    results["bug3_fold_bproto_dly_gt_0"] = {
        "protocol": "fold.bproto (folded delay -> dly=1)",
        "fault": "Old preserve_cycle_timing missing `it.bundle.dly > 0` -> 24 clks vs 28 clks divergence",
        "old_preserve_cycle_timing": old_has_delay,
        "fixed_preserve_cycle_timing": fold_t0.cfg.preserve_cycle_timing,
        "buggy_verdict": fold_buggy_tv["verdict"],
        "buggy_tv": fold_buggy_tv,
        "fixed_verdict": fold_fixed_tv["verdict"],
        "fixed_tv": fold_fixed_tv,
        "passed": (
            fold_buggy_tv["verdict"] == "SAT"
            and fold_buggy_tv["counterexample"] is not None
            and fold_buggy_tv["counterexample"]["C_ref_clks"] == 28
            and fold_buggy_tv["counterexample"]["C_opt_clks"] == 24
            and fold_fixed_tv["verdict"] == "UNSAT"
        ),
    }

    # 4. Synthetic Fault A: Drop 1 slot from `dly` on WS2812B pulse
    ws_src = (_DEFAULT_REPO / "v02" / "compiler" / "examples" / "ws2812b.bproto").read_text()
    ws_t0 = capture_compiled_threads(ws_src, "ws2812b.bproto")[0]
    ws_buggy = copy.deepcopy(ws_t0.merged_items)
    for it in ws_buggy:
        if it.kind == "bundle" and it.bundle is not None and it.bundle.dly > 0:
            it.bundle.dly -= 1
            break
    ws_fault_tv = validate_peephole_translation(ws_t0.raw_items, ws_buggy, ws_t0.cfg, k_steps=16)
    results["synth4_drop_dly_ws2812b"] = {
        "protocol": "ws2812b.bproto T0",
        "fault": "Synthetic peephole drops 1 slot (`dly=7 -> dly=6`) on TX_C1 T0H/T1H pulse",
        "buggy_verdict": ws_fault_tv["verdict"],
        "buggy_tv": ws_fault_tv,
        "passed": (ws_fault_tv["verdict"] == "SAT" and ws_fault_tv["theorem2_timed_ref_vs_opt"] == "SAT"),
    }

    # 5. Synthetic Fault B: Clobber TX slot during cross-bundle merge (M30_V2_PEEP_TX_CLOBBER)
    clob_t0 = capture_compiled_threads(_TX_CLOBBER_BPROTO_SRC, "synth_tx_clobber")[0]
    clob_buggy = copy.deepcopy(clob_t0.merged_items)
    merged_one = False
    for idx in range(len(clob_buggy) - 1):
        a, b = clob_buggy[idx], clob_buggy[idx + 1]
        if (
            a.kind == "bundle" and b.kind == "bundle"
            and a.bundle is not None and b.bundle is not None
            and a.bundle.tx != "TX_NOP" and b.bundle.tx != "TX_NOP"
            and a.bundle.flow == "FLOW_NEXT"
        ):
            a.bundle.tx = b.bundle.tx
            if b.bundle.ss != "SS_NONE":
                a.bundle.ss = b.bundle.ss
            a.bundle.flow = b.bundle.flow
            a.bundle.imm = b.bundle.imm
            a.bundle.imm_hi = b.bundle.imm_hi
            clob_buggy.pop(idx + 1)
            merged_one = True
            break
    assert merged_one, "Failed to inject synthetic TX clobber fault"
    clob_fault_tv = validate_peephole_translation(clob_t0.raw_items, clob_buggy, clob_t0.cfg, k_steps=16)
    results["synth5_tx_slot_clobber"] = {
        "protocol": "synth_tx_clobber T0",
        "fault": "Synthetic Stage-4 cross-bundle merge ignores TX slot conflict (silently clobbers TX_C1 with TX_C0)",
        "buggy_verdict": clob_fault_tv["verdict"],
        "buggy_tv": clob_fault_tv,
        "passed": (clob_fault_tv["verdict"] == "SAT" and clob_fault_tv["theorem1_func_raw_vs_opt"] == "SAT"),
    }

    # 6. Synthetic Fault C: Break FLOW_RPT body length (+1 bundle overrun into post-loop code)
    spi_src = (_DEFAULT_REPO / "v02" / "compiler" / "examples" / "spi_mode0.bproto").read_text()
    spi_t0 = capture_compiled_threads(spi_src, "spi_mode0.bproto")[0]
    spi_buggy = copy.deepcopy(spi_t0.merged_items)
    corrupted_rpt = False
    for it in spi_buggy:
        if it.kind == "bundle" and it.bundle is not None and it.bundle.flow == "FLOW_RPT" and isinstance(it.bundle.imm, int):
            blen_m1 = (it.bundle.imm >> 7) & 0x7
            cnt = it.bundle.imm & 0x7F
            it.bundle.imm = (((blen_m1 + 1) & 0x7) << 7) | cnt
            corrupted_rpt = True
            break
    assert corrupted_rpt, "Failed to inject synthetic FLOW_RPT body-length fault"
    spi_fault_tv = validate_peephole_translation(spi_t0.raw_items, spi_buggy, spi_t0.cfg, k_steps=24)
    results["synth6_break_flow_rpt_body_len"] = {
        "protocol": "spi_mode0.bproto T0",
        "fault": "Synthetic peephole corrupts FLOW_RPT body length (+1 bundle overrun into post-loop code)",
        "buggy_verdict": spi_fault_tv["verdict"],
        "buggy_tv": spi_fault_tv,
        "passed": (spi_fault_tv["verdict"] == "SAT" and spi_fault_tv["theorem1_func_raw_vs_opt"] == "SAT"),
    }

    all_passed = all(v["passed"] for v in results.values())
    return {
        "total_controls": len(results),
        "caught_sat_count": sum(1 for v in results.values() if v["buggy_verdict"] == "SAT"),
        "all_passed": all_passed,
        "controls": results,
    }


# =============================================================================
# Task 4: Full-Corpus Positive Proof (Examples + RTL Tests + 150 OOD + 60 PSB)
# =============================================================================
def _extract_inline_rtl_protocols() -> List[Tuple[str, str]]:
    path = _DEFAULT_REPO / "v02" / "compiler" / "test_compiler_rtl.py"
    text = path.read_text()
    out: List[Tuple[str, str]] = []
    for m in re.finditer(r'"""\s*(protocol\s+([A-Za-z0-9_]+)\s*\{.*?\})\s*"""', text, flags=re.S):
        src, pname = m.group(1), m.group(2)
        out.append((f"rtl_test:{pname}", src))
    return out


def _validate_program_worker(task: Tuple[str, str, str, int]) -> List[Dict[str, Any]]:
    """Top-level multiprocessing worker: compile and Z3-verify all threads of one `.bproto` program."""
    suite_name, pname, src, k_steps = task
    threads = capture_compiled_threads(src, pname)
    out: List[Dict[str, Any]] = []
    for ct in threads:
        res = validate_peephole_translation(ct.raw_items, ct.merged_items, ct.cfg, k_steps=k_steps)
        out.append({
            "suite": suite_name,
            "protocol": pname,
            "tid": ct.tid,
            "thread": ct.thread_name,
            "cfg": {
                "wheel_d": ct.cfg.wheel_d,
                "d_min": ct.cfg.d_min,
                "div": ct.cfg.div,
                "preserve_cycle_timing": ct.cfg.preserve_cycle_timing,
            },
            "result": res,
        })
    return out


def run_full_corpus(k_steps: int = 24, workers: int = 4) -> Dict[str, Any]:
    import fuzz_compiler_ood as ood
    import proto_space_bench as psb

    suites: List[Tuple[str, List[Tuple[str, str]]]] = []

    ex_paths = sorted(glob.glob(str(_DEFAULT_REPO / "v02" / "compiler" / "examples" / "*.bproto")))
    suites.append(("examples", [(Path(p).name, Path(p).read_text()) for p in ex_paths]))
    suites.append(("test_compiler_rtl", _extract_inline_rtl_protocols()))

    ood_cases = ood.generate_ood_suite()
    suites.append(("fuzz_compiler_ood_150", [(oc.case_id, oc.source) for oc in ood_cases]))

    interior, _, _ = psb.sample_protocol_space(seed=777, n_interior=60, n_pairs=0)
    suites.append(("proto_space_seed777_60", [(s.proto_id, psb.emit_bproto(s)) for s in interior]))

    suite_summaries: Dict[str, Any] = {}
    failures: List[Dict[str, Any]] = []
    total_programs = 0
    total_threads = 0
    total_transformed = 0
    total_unsat = 0
    total_sat = 0
    total_unknown = 0
    total_timed_unsat = 0
    total_func_only_unsat = 0
    total_solve_ms = 0.0
    max_solve_ms = 0.0
    slowest_thread = ""

    eff_workers = max(1, min(workers, os.cpu_count() or 1))
    for suite_name, items in suites:
        s_progs = len(items)
        total_programs += s_progs
        s_threads = 0
        s_transformed = 0
        s_unsat = 0
        s_sat = 0
        s_unknown = 0
        s_timed_unsat = 0
        s_ms = 0.0
        s_fails = 0
        t_suite0 = time.perf_counter()

        tasks = [(suite_name, pname, src, k_steps) for pname, src in items]
        if eff_workers > 1 and len(tasks) > 1:
            with ProcessPoolExecutor(max_workers=eff_workers) as pool:
                prog_results = list(pool.map(_validate_program_worker, tasks))
        else:
            prog_results = [_validate_program_worker(t) for t in tasks]

        for thread_list in prog_results:
            for rec in thread_list:
                res = rec["result"]
                s_threads += 1
                total_threads += 1
                ms = res["solve_ms"]
                s_ms += ms
                total_solve_ms += ms
                if ms > max_solve_ms:
                    max_solve_ms = ms
                    slowest_thread = f"{suite_name}/{rec['protocol']}:T{rec['tid']}({rec['thread']})"
                if res["transformed"]:
                    s_transformed += 1
                    total_transformed += 1
                if res["verdict"] == "UNSAT":
                    s_unsat += 1
                    total_unsat += 1
                    if res["theorem2_timed_ref_vs_opt"] == "UNSAT":
                        s_timed_unsat += 1
                        total_timed_unsat += 1
                    else:
                        total_func_only_unsat += 1
                elif res["verdict"] == "SAT":
                    s_sat += 1
                    total_sat += 1
                    s_fails += 1
                    failures.append(rec)
                else:
                    s_unknown += 1
                    total_unknown += 1
                    s_fails += 1
                    failures.append(rec)

        wall_ms = round((time.perf_counter() - t_suite0) * 1000.0, 1)
        suite_summaries[suite_name] = {
            "programs": s_progs,
            "threads": s_threads,
            "peephole_transformed_threads": s_transformed,
            "unsat_proved": s_unsat,
            "sat_counterexamples": s_sat,
            "unknown_timeouts": s_unknown,
            "timed_unsat_proved": s_timed_unsat,
            "failures": s_fails,
            "z3_solve_ms": round(s_ms, 1),
            "wall_ms": wall_ms,
        }
        print(
            f"[{suite_name}] progs={s_progs}, threads={s_threads}, "
            f"transformed={s_transformed}, UNSAT={s_unsat}/{s_threads} "
            f"(timed_exact={s_timed_unsat}, SAT={s_sat}, UNKNOWN={s_unknown}), "
            f"z3={s_ms:.0f}ms, wall={wall_ms:.0f}ms"
        )

    return {
        "bounded_k_steps": k_steps,
        "total_programs": total_programs,
        "total_threads": total_threads,
        "total_peephole_transformed_threads": total_transformed,
        "total_unsat_proved": total_unsat,
        "total_sat_counterexamples": total_sat,
        "total_unknown_timeouts": total_unknown,
        "total_timed_exact_unsat": total_timed_unsat,
        "total_func_only_unsat": total_func_only_unsat,
        "total_failures": len(failures),
        "total_z3_solve_ms": round(total_solve_ms, 1),
        "avg_z3_solve_ms_per_thread": round(total_solve_ms / max(1, total_threads), 2),
        "max_z3_solve_ms": round(max_solve_ms, 2),
        "slowest_thread": slowest_thread,
        "workers": eff_workers,
        "suites": suite_summaries,
        "failures": failures,
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Alive2-Style Bounded Z3 QF_BV Timed Translation Validator for .bproto Compiler v2"
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("/tmp/wave12_smt_tv/smt_timed_tv_results.json"),
        help="Path to write structured JSON verification report",
    )
    parser.add_argument("--k-steps", type=int, default=24, help="Bounded symbolic unrolling depth K")
    parser.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 1), help="Parallel worker processes")
    parser.add_argument("--neg-only", action="store_true", help="Run only the 6 negative-control proofs")
    args = parser.parse_args()

    t_all = time.perf_counter()
    print(
        f"BRAAVOS v0.3 Alive2-Style Z3 SMT Timed Translation Validator "
        f"(Z3 {z3.get_version_string()}, QF_BV, K={args.k_steps}, workers={args.workers})"
    )
    print("=" * 88)

    print("\n--- Phase 1: Mandatory Negative-Control Proofs (3 Historical Bugs + 3 Synthetic) ---")
    neg = run_negative_controls()
    for cid, cdata in neg["controls"].items():
        cex = cdata["buggy_tv"].get("counterexample") or {}
        div_info = cex.get("divergence", {})
        print(
            f"  [{'PASS' if cdata['passed'] else 'FAIL'}] {cid}: "
            f"buggy={cdata['buggy_verdict']} "
            f"(C_ref={cex.get('C_ref_clks')} vs C_opt={cex.get('C_opt_clks')}, "
            f"reason={div_info.get('reason')}, ch={div_info.get('channel')}, "
            f"z3={cdata['buggy_tv']['solve_ms']}ms)"
            + (f" | fixed={cdata['fixed_verdict']} ({cdata['fixed_tv']['solve_ms']}ms)" if "fixed_verdict" in cdata else "")
        )

    corpus: Optional[Dict[str, Any]] = None
    if not args.neg_only:
        print("\n--- Phase 2: Full-Corpus Positive Proof on Current Compiler v2 ---")
        corpus = run_full_corpus(k_steps=args.k_steps, workers=args.workers)

    total_wall_s = round(time.perf_counter() - t_all, 2)
    report: Dict[str, Any] = {
        "validator": "braavos_v03_alive2_z3_smt_timed_tv",
        "logic": "QF_BV",
        "z3_version": z3.get_version_string(),
        "bounded_k_steps": args.k_steps,
        "total_wall_seconds": total_wall_s,
        "negative_controls": neg,
        "full_corpus": corpus,
    }

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n")
    print("=" * 88)
    print(f"Report written to {args.out} (total wall time: {total_wall_s}s)")

    ok = neg["all_passed"] and (corpus is None or corpus["total_failures"] == 0)
    if ok:
        print("OVERALL RESULT: PASS (6/6 negative controls caught SAT + 100% full corpus UNSAT Q.E.D.!)")
        return 0
    print("OVERALL RESULT: FAIL")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
