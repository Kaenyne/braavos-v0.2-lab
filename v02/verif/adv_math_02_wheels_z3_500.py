#!/usr/bin/env python3
"""
Track 14B: Fast / Uneven Wheel & Pipeline-Hazard Attack
(500+ Deep Z3 QF_BV Timed Translation Validation Proofs + 100+ Live v0.3.3 RTL Runs)

Attacks BRAAVOS v0.3.3's programmable 1-8 slot barrel TDM wheel and 3-stage pipeline
(IF/ID/EX) across 5 targeted adversarial hazard families (540 distinct `.bproto` programs):
  - F1 (108 progs): Ultra-fast d_min in {1, 2} wheels ([0], [0,1], [0,0,1], [0,1,0,2], [0,0,0,1])
                    with delay, pulse, repeat (FLOW_RPT), dly > 0, div in {0,1,2,3,7}, branches.
  - F2 (108 progs): Asymmetric L = 5, 6, 7, 8 wheels ([0,1,0,2,3], [0,1,2,0,1,3], [0,1,0,2,0,1,3],
                    [0,1,0,2,0,3,1,2], [0,1,0,2,3,2,3,2], [0,0,1,2,0,1,2,3]) with multi-thread
                    at_rate deadlines + div == 0 and div > 0.
  - F3 (108 progs): Deep nested control flow (repeat inside do..while, if pin/flag diamonds inside
                    at_rate, counter dec_nz, dynamic repeat, break + dead tails, pulse + branch)
                    stressing peephole branch merging & FLOW_RPT lowering.
  - F4 (108 progs): Pin-I/O + FIFO + Wait/Barrier + CRC interleavings (shift_out, drive, toggle,
                    enable_oe, tristate, release, push, pull, wait_rise/fall/high/low, emit_event/
                    wait_event, crc_init + crc tap) checking BUG-9A-04 & ex_commit hazards.
  - F5 (108 progs): Razor-edge frequency/divider quantization (60 MHz / N odd primes & near-boundary
                    rates with strict_rate_tol_pct=2.0) checking TimingError fail-closed accuracy
                    AND independent 3-stage 32-bit VLIW cycle counting (0 silent off-rate leaks).

Verification layers:
  1. Deep Z3 QF_BV Timed Translation Validation (K >= 48 minimum, K = 64 on all transformed/peephole
     threads) across ALL compiled threads (target >= 500 compiled threads).
  2. Independent cycle-exact 3-stage pipeline (IF/ID/EX) 32-bit VLIW simulator modeling exact
     hardware ex_dly_flush, if_killed_by_ex, ex_rpt_1inst_flush, and uneven wheel phase.
  3. Live v0.3.3 RTL in single-build iverilog + cocotb (isolated in /tmp/adv_math_02_sim/) on
     >= 100 (110) of the nastiest compiled programs spanning all 5 families:
       - Bit-exact functional check vs ref_interp.py (pin waveforms, RX FIFOs, CRC0/CRC1, halts)
       - Cycle-exact (+/-0 clk) pin transition edge-timestamp check vs 3-stage VLIW hardware model
       - Physical wire timing contract check vs compiler timing_reports and AST delay/pulse specs.

Usage:
  python3 v02/verif/adv_math_02_wheels_z3_500.py
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import copy
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import z3

# Portable repository root resolution
REPO_ROOT = Path(os.environ.get("BRAAVOS_REPO_ROOT", str(Path(__file__).resolve().parents[2])))
V02_DIR = REPO_ROOT / "v02"
SW_DIR = V02_DIR / "sw"
SPEC_DIR = V02_DIR / "spec"
VERIF_DIR = V02_DIR / "verif"

for _p in (str(REPO_ROOT), str(SW_DIR), str(SPEC_DIR), str(VERIF_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import isa_spec as S  # noqa: E402
import rp2350_loader as L  # noqa: E402
import smt_timed_tv as tv  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    CompiledThread,
    CompilerError,
    TimingError,
    compile_protocol,
    parse_bproto,
    wheel_gap_stats,
)
from v02.compiler.ref_interp import interpret_protocol  # noqa: E402
import v02.compiler.scheduler as sched_mod  # noqa: E402
from v02.compiler.scheduler import ScheduledItem, VliwBundle  # noqa: E402


SIM_WORK_DIR = Path("/tmp/adv_math_02_sim")


# =============================================================================
# Independent 32-bit VLIW Decoder & True Cycle-Exact 3-Stage (IF/ID/EX) Sim
# =============================================================================
_TX_REV = {v: k for k, v in S.TX_OP.items()}
_RX_REV = {v: k for k, v in S.RX_OP.items()}
_OE_REV = {v: k for k, v in S.OE_OP.items()}
_SS_REV = {v: k for k, v in S.SS_OP.items()}
_CRC_REV = {v: k for k, v in S.CRC_OP.items()}
_FLOW_REV = {v: k for k, v in S.FLOW_OP.items()}


@dataclass(frozen=True)
class DecodedInsn:
    pc: int
    word: int
    tx: str
    rx: str
    oe: str
    ss: str
    crc: str
    flow: str
    dly: int
    imm: int
    imm_hi: int
    imm_lo: int


def indep_decode_vliw(words32: Sequence[int]) -> List[DecodedInsn]:
    """Decode raw 32-bit VLIW machine words directly from isa_spec bitfields."""
    out: List[DecodedInsn] = []
    for pc, w in enumerate(words32):
        w &= 0xFFFFFFFF
        imm = w & 0x3FF
        out.append(
            DecodedInsn(
                pc=pc,
                word=w,
                tx=_TX_REV[(w >> 28) & 0xF],
                rx=_RX_REV[(w >> 25) & 0x7],
                oe=_OE_REV[(w >> 22) & 0x7],
                ss=_SS_REV[(w >> 19) & 0x7],
                crc=_CRC_REV[(w >> 17) & 0x3],
                flow=_FLOW_REV[(w >> 13) & 0xF],
                dly=(w >> 10) & 0x7,
                imm=imm,
                imm_hi=(imm >> 7) & 0x7,
                imm_lo=imm & 0x7F,
            )
        )
    return out


def _decode_lanein_sel(lanein0: int, lanein1: int) -> List[int]:
    return [
        lanein0 & 0x1F,
        (lanein0 >> 8) & 0x1F,
        lanein1 & 0x1F,
        (lanein1 >> 8) & 0x1F,
    ]


def sim_3stage_vliw_protocol(
    cp: CompiledProtocol,
    *,
    tx_fifos: Optional[Dict[int, Sequence[int]]] = None,
    static_uio: Optional[Dict[int, int]] = None,
    static_ui: Optional[Dict[int, int]] = None,
    init_wheel_idx: int = 0,
    max_clks: int = 4000,
    stop_when_all_halted: bool = True,
    dynamic_ui_events: Optional[List[Tuple[int, int, int]]] = None,
    dynamic_uio_events: Optional[List[Tuple[int, int, int]]] = None,
) -> Dict[str, Any]:
    """Cycle-exact 3-stage (IF/ID/EX) multi-thread simulator of braavos_v02_barrel_core.v.

    Faithfully models:
      - Programmable 1..8 slot TDM wheel with exact starting phase `init_wheel_idx`
      - 3-stage pipeline IF -> ID -> EX with exact `ex_dly_flush`, `ex_rpt_1inst_flush`,
        `ex_branch_taken`, `ex_stall`, `ex_flush_same`, `if_killed_by_ex`
      - EX-to-IF RPT forwarding (`if_fwd_rpt`, `if_used_fwd_rpt`) and speculative vs arch RPT state
      - `t_dly_slots`, `t_div_cnt`, `t_edge_rise`, `t_edge_fall`, `t_wake_pend`, `FLOW_WAIT`,
        `FLOW_EVT`, `FLOW_PULL_WAIT`, `TX`/`RX`/`OE`/`SS`/`FLOW` commit gating (`ex_commit`)
      - Pin crossbar (`pinsel`) & wired-AND `tb_v02` loopback (`uio_in`)
    """
    wheel = list(cp.wheel)
    w_len = len(wheel)
    wheel_idx = init_wheel_idx % w_len

    # Decode instruction memories per thread
    imem: Dict[int, List[DecodedInsn]] = {}
    for tid, ct in cp.threads.items():
        imem[tid] = indep_decode_vliw(ct.words32)

    # Pin crossbar map: pin_idx (0..7 for uio, 8..13 for uo) -> (en, tid, lane)
    pinsel_map: Dict[int, Tuple[int, int, int]] = {}
    for pin_idx, en, tid, lane in cp.pinsel:
        pinsel_map[pin_idx] = (en, tid, lane)

    # Crossbar wake map from ext_csr_writes (EXT2_XBAR_ROUTE = 0x120, EXT2_XBAR_CTRL = 0x121)
    xbar_route_val = 0
    xbar_action_val = 0
    for csr_off, csr_val in cp.ext_csr_writes:
        if csr_off == D.EXT2_XBAR_ROUTE:
            xbar_route_val = csr_val & 0xFFFF
        elif csr_off == D.EXT2_XBAR_CTRL:
            xbar_action_val = (csr_val >> 4) & 0xFF
    xbar_wake_dst: Dict[int, List[int]] = {t: [] for t in range(4)}
    for dst_tid in range(4):
        act = (xbar_action_val >> (dst_tid * 2)) & 0x3
        if act in (0, 3):  # EXT2_ACT_WAKE or EXT2_ACT_WAKE_DMA
            src_mask = (xbar_route_val >> (dst_tid * 4)) & 0xF
            for src_tid in range(4):
                if (src_mask >> src_tid) & 1:
                    xbar_wake_dst[src_tid].append(dst_tid)

    # Per-thread architectural state
    running = [tid in cp.threads for tid in range(4)]
    halted = [False] * 4
    pc = [cp.threads[t].start_pc if t in cp.threads else 0 for t in range(4)]
    div_cfg = [cp.threads[t].div if t in cp.threads else 0 for t in range(4)]
    div_cnt = [0] * 4
    dly_slots = [0] * 4
    tx_bits = [((cp.threads[t].shift & 0xF) + 1) if t in cp.threads else 8 for t in range(4)]
    rx_bits = [(((cp.threads[t].shift >> 4) & 0xF) + 1) if t in cp.threads else 8 for t in range(4)]
    lsb_first = [bool((cp.threads[t].shift >> 8) & 1) if t in cp.threads else False for t in range(4)]
    autopull = [bool((cp.threads[t].shift >> 9) & 1) if t in cp.threads else False for t in range(4)]
    autopush = [bool((cp.threads[t].shift >> 10) & 1) if t in cp.threads else False for t in range(4)]
    od_mask_thr = [(cp.threads[t].lanecfg & 0xF) if t in cp.threads else 0 for t in range(4)]
    t_out = [((cp.threads[t].lanecfg >> 4) & 0xF) if t in cp.threads else 0 for t in range(4)]
    t_oe = [((cp.threads[t].lanecfg >> 8) & 0xF) if t in cp.threads else 0 for t in range(4)]
    lanein_sel = [
        _decode_lanein_sel(cp.threads[t].lanein0, cp.threads[t].lanein1) if t in cp.threads else [0, 0, 0, 0]
        for t in range(4)
    ]

    tsr = [0] * 4
    tx_cnt = [0] * 4
    rsr = [0] * 4
    rx_cnt = [0] * 4
    reg_x = [0] * 4
    reg_y = [0] * 4
    flag_eof = [False] * 4
    flag_arb = [False] * 4
    rpt_en = [False] * 4
    rpt_start = [0] * 4
    rpt_end = [0] * 4
    rpt_cnt = [0] * 4
    rpt_en_arch = [False] * 4
    rpt_cnt_arch = [0] * 4
    prev_in = [0] * 4
    edge_rise = [0] * 4
    edge_fall = [0] * 4
    wake_pend = [False] * 4
    xbar_wake_pipe = [False] * 4

    tx_q: List[List[int]] = [list((tx_fifos or {}).get(t, ())) for t in range(4)]
    tx_idx = [0] * 4
    rx_fifo: List[List[int]] = [[] for _ in range(4)]

    # Pipeline regs
    id_valid = False
    id_tid = 0
    id_pc = 0
    ex_valid = False
    ex_tid = 0
    ex_pc = 0
    ex_ins: Optional[DecodedInsn] = None

    # External pin stimulus state
    ext_ui = 0
    for idx_u, val_u in (static_ui or {}).items():
        if val_u & 1:
            ext_ui |= 1 << idx_u
    ext_uio_oe = 0
    ext_uio_val = 0
    for idx_u, val_u in (static_uio or {}).items():
        ext_uio_oe |= 1 << idx_u
        if val_u & 1:
            ext_uio_val |= 1 << idx_u

    dyn_ui_map: Dict[int, List[Tuple[int, int]]] = {}
    for c_at, idx_u, val_u in (dynamic_ui_events or []):
        dyn_ui_map.setdefault(c_at, []).append((idx_u, val_u))
    dyn_uio_map: Dict[int, List[Tuple[int, int]]] = {}
    for c_at, idx_u, val_u in (dynamic_uio_events or []):
        dyn_uio_map.setdefault(c_at, []).append((idx_u, val_u))

    def _compute_chip_pins() -> Tuple[int, int, int]:
        """Compute (uio_out, uio_oe, uo_out) from current t_out / t_oe / pinsel_map."""
        u_out = 0
        u_oe = 0
        uo = 0
        for p_idx, (en, tid, lane) in pinsel_map.items():
            if not en:
                continue
            ov = (t_out[tid] >> lane) & 1
            oe = (t_oe[tid] >> lane) & 1
            if (od_mask_thr[tid] >> lane) & 1:
                oe = 1 if (oe and not ov) else 0
                ov = 0
            if p_idx < 8:
                if ov:
                    u_out |= 1 << p_idx
                if oe:
                    u_oe |= 1 << p_idx
            else:
                if ov:
                    uo |= 1 << (p_idx - 8)
        return u_out, u_oe, uo

    def _pin_state_str(u_out: int, u_oe: int, p_idx: int) -> str:
        if not ((u_oe >> p_idx) & 1):
            return "Z"
        return "1" if ((u_out >> p_idx) & 1) else "0"

    # Track per-uio-pin transitions and per-thread TX/RX shift bit events
    pin_transitions: Dict[int, List[Tuple[int, str]]] = {}
    u_out0, u_oe0, uo0 = _compute_chip_pins()
    for p_idx in range(8):
        if p_idx in pinsel_map and pinsel_map[p_idx][0]:
            pin_transitions[p_idx] = [(0, _pin_state_str(u_out0, u_oe0, p_idx))]

    bit_events: Dict[int, List[Tuple[int, str, int]]] = {t: [] for t in cp.threads}
    ex_commit_count: Dict[int, int] = {t: 0 for t in cp.threads}

    # Pre-initialize prev_in to initial steady-state pin values (just like RTL before G_CTRL!)
    chip_drv0 = (u_oe0 & u_out0) | ((~u_oe0) & 0xFF)
    ext_drv0 = (ext_uio_oe & ext_uio_val) | ((~ext_uio_oe) & 0xFF)
    uio_in0 = chip_drv0 & ext_drv0
    for t in range(4):
        li = 0
        for ln in range(4):
            sel = lanein_sel[t][ln]
            if sel < 8:
                b = (uio_in0 >> sel) & 1
            elif sel < 16:
                b = (uo0 >> (sel - 8)) & 1
            else:
                b = (ext_ui >> (sel - 16)) & 1
            li |= b << ln
        prev_in[t] = li

    for clk in range(max_clks):
        # Apply scheduled dynamic pin stimulus transitions at start of cycle
        if clk in dyn_ui_map:
            for idx_u, val_u in dyn_ui_map[clk]:
                if val_u & 1:
                    ext_ui |= 1 << idx_u
                else:
                    ext_ui &= ~(1 << idx_u)
        if clk in dyn_uio_map:
            for idx_u, val_u in dyn_uio_map[clk]:
                ext_uio_oe |= 1 << idx_u
                if val_u & 1:
                    ext_uio_val |= 1 << idx_u
                else:
                    ext_uio_val &= ~(1 << idx_u)

        u_out_cur, u_oe_cur, uo_cur = _compute_chip_pins()
        chip_drv = (u_oe_cur & u_out_cur) | ((~u_oe_cur) & 0xFF)
        ext_drv = (ext_uio_oe & ext_uio_val) | ((~ext_uio_oe) & 0xFF)
        uio_in = chip_drv & ext_drv

        # Compute lane_in per thread
        lane_in = [0] * 4
        for t in range(4):
            li = 0
            for ln in range(4):
                sel = lanein_sel[t][ln]
                if sel < 8:
                    b = (uio_in >> sel) & 1
                elif sel < 16:
                    b = (uo_cur >> (sel - 8)) & 1
                else:
                    b = (ext_ui >> (sel - 16)) & 1
                li |= b << ln
            lane_in[t] = li

        # ---- Stage 3 combinational (EX) ----
        ex_active = ex_valid and running[ex_tid] and (ex_ins is not None)
        ex_stall = False
        ex_branch_taken = False
        ex_branch_tgt = 0
        ex_halt_now = False
        ex_set_rpt = False
        ex_rpt_en_init = False
        ex_rpt_start_w = 0
        ex_rpt_end_w = 0
        ex_rpt_cnt_init = 0
        ex_redirect = False
        ex_redirect_pc = ex_pc
        ex_flush_same = False
        ex_dly_flush = False
        ex_rpt_1inst_flush = False

        next_out = t_out[ex_tid]
        next_oe = t_oe[ex_tid]
        next_tsr = tsr[ex_tid]
        next_txc = tx_cnt[ex_tid]
        next_rsr = rsr[ex_tid]
        next_rxc = rx_cnt[ex_tid]
        next_eof = flag_eof[ex_tid]
        next_arb = flag_arb[ex_tid]
        next_x = reg_x[ex_tid]
        next_y = reg_y[ex_tid]
        do_tx_pop = False
        do_rx_push = False
        rx_push_val = rsr[ex_tid]
        did_tx_shift = False
        did_rx_samp = False
        emit_evt_tid: Optional[int] = None

        if_tid = wheel[wheel_idx]

        if ex_active:
            ins = ex_ins
            assert ins is not None
            tid = ex_tid
            lin = lane_in[tid]
            txf_emp = tx_idx[tid] >= len(tx_q[tid])
            txf_hd = tx_q[tid][tx_idx[tid]] if not txf_emp else 0
            tb = tx_bits[tid]
            rb = rx_bits[tid]
            lf = lsb_first[tid]

            tsr_bit = (tsr[tid] & 1) if lf else ((tsr[tid] >> (tb - 1)) & 1)
            tsr_shifted = (tsr[tid] >> 1) if lf else ((tsr[tid] << 1) & 0xFFFF)
            txc_dec = (tx_cnt[tid] - 1) if tx_cnt[tid] != 0 else 0

            # 1. OE
            if ins.oe == "OE_L0_DRV":
                next_oe |= 1 << 0
            elif ins.oe == "OE_L0_HIZ":
                next_oe &= ~(1 << 0)
            elif ins.oe == "OE_DIFF_DRV":
                next_oe |= 0x3
            elif ins.oe == "OE_DIFF_HIZ":
                next_oe &= ~0x3
            elif ins.oe == "OE_L1_DRV":
                next_oe |= 1 << 1
            elif ins.oe == "OE_L1_HIZ":
                next_oe &= ~(1 << 1)
            elif ins.oe == "OE_ALL_HIZ":
                next_oe = 0

            # 2. TX
            def _do_shift_tx():
                nonlocal next_tsr, next_txc, do_tx_pop, did_tx_shift
                did_tx_shift = True
                if autopull[tid] and txc_dec == 0 and not txf_emp:
                    next_tsr = txf_hd
                    next_txc = tb
                    do_tx_pop = True
                else:
                    next_tsr = tsr_shifted
                    next_txc = txc_dec

            if ins.tx == "TX_TSR":
                next_out = (next_out & ~1) | tsr_bit
                _do_shift_tx()
            elif ins.tx == "TX_TSR_PEEK":
                next_out = (next_out & ~1) | tsr_bit
            elif ins.tx == "TX_TSR_INV":
                next_out = (next_out & ~1) | (1 ^ tsr_bit)
                _do_shift_tx()
            elif ins.tx == "TX_DIFF_PEEK":
                next_out = (next_out & ~0x3) | (1 ^ tsr_bit) | (tsr_bit << 1)
            elif ins.tx == "TX_DIFF_SHIFT":
                next_out = (next_out & ~0x3) | tsr_bit | ((1 ^ tsr_bit) << 1)
                _do_shift_tx()
            elif ins.tx == "TX_C0":
                next_out &= ~1
            elif ins.tx == "TX_C1":
                next_out |= 1
            elif ins.tx == "TX_TOG":
                next_out ^= 1
            elif ins.tx == "TX_SE0":
                next_out &= ~0x3
            elif ins.tx == "TX_DIFF_J":
                next_out = (next_out & ~0x3) | 0x1
            elif ins.tx == "TX_DIFF_K":
                next_out = (next_out & ~0x3) | 0x2
            elif ins.tx == "TX_PULL":
                if not txf_emp:
                    next_tsr = txf_hd
                    next_txc = tb
                    do_tx_pop = True
            elif ins.tx == "TX_L2_0":
                next_out &= ~(1 << 2)
            elif ins.tx == "TX_L2_1":
                next_out |= 1 << 2
            elif ins.tx == "TX_IDLE_DIFF":
                next_out &= ~0x3
                next_oe &= ~0x3

            # 3. SS
            if ins.ss == "SS_L1_0":
                next_out &= ~(1 << 1)
                next_oe |= 1 << 1
            elif ins.ss == "SS_L1_1":
                next_out |= 1 << 1
                next_oe |= 1 << 1
            elif ins.ss == "SS_L1_TOG":
                next_out ^= 1 << 1
                next_oe |= 1 << 1
            elif ins.ss == "SS_L1_HIZ":
                next_oe &= ~(1 << 1)
            elif ins.ss == "SS_L1_OD0":
                next_out &= ~(1 << 1)
                next_oe |= 1 << 1
            elif ins.ss == "SS_L3_0":
                next_out &= ~(1 << 3)
                next_oe |= 1 << 3
            elif ins.ss == "SS_L3_1":
                next_out |= 1 << 3
                next_oe |= 1 << 3

            # 4. RX
            rx_samp_bit = 0
            if ins.rx == "RX_SAMP_L0":
                rx_samp_bit = lin & 1
                did_rx_samp = True
            elif ins.rx == "RX_SAMP_L2":
                rx_samp_bit = (lin >> 2) & 1
                did_rx_samp = True
            elif ins.rx == "RX_SAMP_DIFF":
                b2 = (lin >> 2) & 1
                b3 = (lin >> 3) & 1
                next_eof = (b2 == b3)
                rx_samp_bit = b2
                did_rx_samp = not next_eof
            elif ins.rx == "RX_PUSH":
                do_rx_push = True
                rx_push_val = rsr[tid]
                next_rsr = 0
                next_rxc = 0
            elif ins.rx == "RX_SAMP_L0_INV":
                rx_samp_bit = 1 ^ (lin & 1)
                did_rx_samp = True
            elif ins.rx == "RX_CLR":
                next_rsr = 0
                next_rxc = 0
            elif ins.rx == "RX_ARB_CHK":
                next_arb = ((lin & 1) != (t_out[tid] & 1))

            if did_rx_samp:
                if lf:
                    mask = 1 << (rb - 1)
                    shifted_in = ((rsr[tid] >> 1) & (~mask & 0xFFFF)) | (mask if rx_samp_bit else 0)
                else:
                    shifted_in = ((rsr[tid] << 1) | rx_samp_bit) & 0xFFFF
                rxc_inc = rx_cnt[tid] + 1
                if autopush[tid] and rxc_inc >= rb:
                    do_rx_push = True
                    rx_push_val = shifted_in
                    next_rsr = 0
                    next_rxc = 0
                else:
                    next_rsr = shifted_in
                    next_rxc = rxc_inc

            # 5. FLOW
            if ins.flow == "FLOW_JMP":
                ex_branch_taken = True
                ex_branch_tgt = ins.imm_lo
            elif ins.flow == "FLOW_JNZ_X":
                if reg_x[tid] != 0:
                    next_x = (reg_x[tid] - 1) & 0xFFFF
                    ex_branch_taken = True
                    ex_branch_tgt = ins.imm_lo
            elif ins.flow == "FLOW_JNZ_Y":
                if reg_y[tid] != 0:
                    next_y = (reg_y[tid] - 1) & 0xFFFF
                    ex_branch_taken = True
                    ex_branch_tgt = ins.imm_lo
            elif ins.flow == "FLOW_JPIN":
                ln = ins.imm_hi & 0x3
                pol = (ins.imm_hi >> 2) & 1
                if ((lin >> ln) & 1) == pol:
                    ex_branch_taken = True
                    ex_branch_tgt = ins.imm_lo
            elif ins.flow == "FLOW_JFLAG":
                cond = ins.imm_hi & 0x7
                take = False
                if cond == 0:
                    take = next_eof
                elif cond == 1:
                    take = not next_eof
                elif cond == 2:
                    take = next_arb
                elif cond == 3:
                    take = txf_emp
                elif cond == 4:
                    take = not txf_emp
                elif cond == 5:
                    take = next_txc != 0
                elif cond == 6:
                    take = ((lin >> 2) & 1) == ((lin >> 3) & 1)
                if take:
                    ex_branch_taken = True
                    ex_branch_tgt = ins.imm_lo
            elif ins.flow == "FLOW_SET_X":
                next_x = ins.imm & 0x3FF
            elif ins.flow == "FLOW_SET_Y":
                next_y = ins.imm & 0x3FF
            elif ins.flow == "FLOW_RPT":
                ex_set_rpt = True
                blen_m1 = (ins.imm >> 7) & 0x7
                raw_cnt = ins.imm & 0x7F
                cnt_src = raw_cnt if raw_cnt != 0 else (reg_x[tid] & 0x7F)
                ex_rpt_en_init = cnt_src > 1
                ex_rpt_cnt_init = (cnt_src - 1) if ex_rpt_en_init else 0
                ex_rpt_start_w = (ex_pc + 1) & 0x7F
                ex_rpt_end_w = (ex_pc + 1 + blen_m1) & 0x7F
            elif ins.flow == "FLOW_HALT":
                ex_halt_now = True
            elif ins.flow == "FLOW_PULL_WAIT":
                if txf_emp:
                    ex_stall = True
                else:
                    next_tsr = txf_hd
                    next_txc = tb
                    do_tx_pop = True
            elif ins.flow == "FLOW_WAIT":
                wm = ins.imm_hi & 0x7
                ln = ins.imm & 0x3
                cond_met = False
                if wm == 0:    # WM_PIN_LOW
                    cond_met = ((lin >> ln) & 1) == 0
                elif wm == 1:  # WM_PIN_HIGH
                    cond_met = ((lin >> ln) & 1) == 1
                elif wm == 2:  # WM_EDGE_RISE
                    cond_met = ((edge_rise[tid] >> ln) & 1) == 1
                elif wm == 3:  # WM_EDGE_FALL
                    cond_met = ((edge_fall[tid] >> ln) & 1) == 1
                elif wm == 4:  # WM_DIFF_ACT
                    cond_met = ((lin >> 2) & 1) != ((lin >> 3) & 1)
                elif wm == 5:  # WM_DIFF_IDLE
                    cond_met = ((lin >> 2) & 1) == ((lin >> 3) & 1)
                elif wm == 6:  # WM_TXF_NEMP
                    cond_met = not txf_emp
                if not cond_met:
                    ex_stall = True
            elif ins.flow == "FLOW_EVT":
                if (ins.imm >> 9) & 1:  # wait_event
                    if not wake_pend[tid]:
                        ex_stall = True
                else:
                    emit_evt_tid = tid

            ex_rpt_end_hit = rpt_en_arch[tid] and (ex_pc == rpt_end[tid])
            ex_dly_flush = (ins.dly != 0) and ((id_valid and id_tid == tid) or (if_tid == tid))
            ex_rpt_1inst_flush = (
                ex_set_rpt
                and ex_rpt_en_init
                and (((ins.imm >> 7) & 0x7) == 0)
                and id_valid
                and (id_tid == tid)
                and (id_pc == ex_rpt_start_w)
            )

            if ex_stall:
                ex_redirect = True
                ex_redirect_pc = ex_pc
                ex_flush_same = True
            elif ex_branch_taken:
                ex_redirect = True
                ex_redirect_pc = ex_branch_tgt
                ex_flush_same = True
            elif ex_halt_now:
                ex_flush_same = True
            elif ex_dly_flush:
                ex_redirect = True
                ex_redirect_pc = rpt_start[tid] if ((not ex_set_rpt) and ex_rpt_end_hit) else ((ex_pc + 1) & 0x7F)
                ex_flush_same = True
            elif ex_rpt_1inst_flush:
                ex_redirect = True
                ex_redirect_pc = ex_rpt_start_w
                ex_flush_same = True

        ex_commit = ex_active and (not ex_stall)
        if_killed_by_ex = ex_flush_same and (ex_tid == if_tid)
        if_fwd_rpt = ex_set_rpt and (ex_tid == if_tid)
        eff_rpt_en = ex_rpt_en_init if if_fwd_rpt else rpt_en[if_tid]
        eff_rpt_start = ex_rpt_start_w if if_fwd_rpt else rpt_start[if_tid]
        eff_rpt_end = ex_rpt_end_w if if_fwd_rpt else rpt_end[if_tid]
        eff_rpt_cnt = ex_rpt_cnt_init if if_fwd_rpt else rpt_cnt[if_tid]
        if_will_fetch = (
            running[if_tid]
            and (not if_killed_by_ex)
            and (dly_slots[if_tid] == 0)
            and (div_cnt[if_tid] == 0)
        )
        if_used_fwd_rpt = if_will_fetch and if_fwd_rpt and eff_rpt_en and (pc[if_tid] == eff_rpt_end)

        # ---- Sequential updates at posedge clk ----
        # Advance wheel
        wheel_idx = (wheel_idx + 1) % w_len

        # Edge detectors & registered xbar_wake -> wake_pend (60 MHz background)
        for t in range(4):
            edge_rise[t] |= lane_in[t] & (~prev_in[t] & 0xF)
            edge_fall[t] |= (~lane_in[t] & 0xF) & prev_in[t]
            prev_in[t] = lane_in[t]
            if xbar_wake_pipe[t]:
                wake_pend[t] = True
        next_xbar_wake = [False] * 4

        # Stage 2 -> Stage 3 (EX)
        next_ex_valid = False
        next_ex_tid = ex_tid
        next_ex_pc = ex_pc
        next_ex_ins = ex_ins
        if id_valid and running[id_tid] and not (ex_flush_same and ex_tid == id_tid):
            next_ex_valid = True
            next_ex_tid = id_tid
            next_ex_pc = id_pc
            t_mem = imem.get(id_tid, [])
            next_ex_ins = t_mem[id_pc] if 0 <= id_pc < len(t_mem) else None

        # Stage 1 -> Stage 2 (ID)
        next_id_valid = False
        next_id_tid = id_tid
        next_id_pc = id_pc
        if running[if_tid] and (not if_killed_by_ex):
            if dly_slots[if_tid] != 0:
                dly_slots[if_tid] -= 1
            elif div_cnt[if_tid] != 0:
                div_cnt[if_tid] -= 1
            else:
                next_id_valid = True
                next_id_tid = if_tid
                next_id_pc = pc[if_tid]
                div_cnt[if_tid] = div_cfg[if_tid]
                if eff_rpt_en and (pc[if_tid] == eff_rpt_end):
                    pc[if_tid] = eff_rpt_start
                    if eff_rpt_cnt <= 1:
                        rpt_en[if_tid] = False
                        rpt_cnt[if_tid] = 0
                    else:
                        rpt_cnt[if_tid] = eff_rpt_cnt - 1
                else:
                    pc[if_tid] = (pc[if_tid] + 1) & 0x7F

        # Stage 3 -> WB (EX commit / redirect / flush)
        if ex_active:
            tid = ex_tid
            ins = ex_ins
            assert ins is not None
            ex_rpt_end_hit = rpt_en_arch[tid] and (ex_pc == rpt_end[tid])
            arch_dec_en = rpt_cnt_arch[tid] > 1
            arch_dec_cnt = (rpt_cnt_arch[tid] - 1) if arch_dec_en else 0

            commit_arch_en = (
                False
                if (ex_halt_now or ex_branch_taken)
                else (ex_rpt_en_init if ex_set_rpt else (arch_dec_en if ex_rpt_end_hit else rpt_en_arch[tid]))
            )
            commit_arch_cnt = (
                ex_rpt_cnt_init
                if ex_set_rpt
                else (arch_dec_cnt if ex_rpt_end_hit else rpt_cnt_arch[tid])
            )
            next_arch_en = rpt_en_arch[tid] if ex_stall else commit_arch_en
            next_arch_cnt = rpt_cnt_arch[tid] if ex_stall else commit_arch_cnt
            rpt_en_arch[tid] = next_arch_en
            rpt_cnt_arch[tid] = next_arch_cnt

            if ex_redirect:
                pc[tid] = ex_redirect_pc
            if ex_flush_same:
                rpt_en[tid] = next_arch_en
            if ex_stall or ex_dly_flush or ex_rpt_1inst_flush:
                rpt_cnt[tid] = next_arch_cnt

            if ex_commit:
                ex_commit_count[tid] = ex_commit_count.get(tid, 0) + 1
                t_out[tid] = next_out & 0xF
                t_oe[tid] = next_oe & 0xF
                tsr[tid] = next_tsr & 0xFFFF
                tx_cnt[tid] = next_txc
                rsr[tid] = next_rsr & 0xFFFF
                rx_cnt[tid] = next_rxc
                flag_eof[tid] = next_eof
                flag_arb[tid] = next_arb
                reg_x[tid] = next_x & 0xFFFF
                reg_y[tid] = next_y & 0xFFFF
                if do_tx_pop:
                    tx_idx[tid] += 1
                if do_rx_push:
                    rx_fifo[tid].append(rx_push_val)
                if did_tx_shift:
                    bit_events[tid].append((clk + 1, "tx", ex_pc))
                if did_rx_samp:
                    bit_events[tid].append((clk + 1, "rx", ex_pc))
                if ins.flow == "FLOW_WAIT" and (ins.imm_hi & 0x7) == 2:
                    edge_rise[tid] &= ~(1 << (ins.imm & 0x3))
                if ins.flow == "FLOW_WAIT" and (ins.imm_hi & 0x7) == 3:
                    edge_fall[tid] &= ~(1 << (ins.imm & 0x3))
                if ins.flow == "FLOW_EVT" and ((ins.imm >> 9) & 1):
                    wake_pend[tid] = False
                if emit_evt_tid is not None:
                    for dt in xbar_wake_dst.get(emit_evt_tid, ()):
                        next_xbar_wake[dt] = True
                if ins.dly != 0:
                    dly_slots[tid] = ins.dly
                if ex_set_rpt:
                    rpt_start[tid] = ex_rpt_start_w
                    rpt_end[tid] = ex_rpt_end_w
                    if not ex_flush_same:
                        if if_used_fwd_rpt:
                            rpt_en[tid] = ex_rpt_cnt_init > 1
                            rpt_cnt[tid] = (ex_rpt_cnt_init - 1) if ex_rpt_cnt_init > 1 else 0
                        elif ex_rpt_en_init:
                            rpt_en[tid] = True
                            rpt_cnt[tid] = ex_rpt_cnt_init
                        else:
                            rpt_en[tid] = False
                            rpt_cnt[tid] = 0
                if ex_halt_now:
                    running[tid] = False
                    halted[tid] = True
                    rpt_en[tid] = False

        xbar_wake_pipe = next_xbar_wake
        id_valid, id_tid, id_pc = next_id_valid, next_id_tid, next_id_pc
        ex_valid, ex_tid, ex_pc, ex_ins = next_ex_valid, next_ex_tid, next_ex_pc, next_ex_ins

        # Sample pin outputs after posedge clk (matches RisingEdge capture after commit)
        u_out_new, u_oe_new, _ = _compute_chip_pins()
        for p_idx, tr_list in pin_transitions.items():
            ns = _pin_state_str(u_out_new, u_oe_new, p_idx)
            if ns != tr_list[-1][1]:
                tr_list.append((clk + 1, ns))

        if stop_when_all_halted and all(halted[t] for t in cp.threads):
            break

    # Compute per-thread intra-loop TX/RX bit deltas
    tx_deltas_by_tid: Dict[int, List[int]] = {}
    rx_deltas_by_tid: Dict[int, List[int]] = {}
    for tid, evts in bit_events.items():
        tx_d = [
            evts[i + 1][0] - evts[i][0]
            for i in range(len(evts) - 1)
            if evts[i][1] == "tx" and evts[i + 1][1] == "tx" and evts[i][2] == evts[i + 1][2]
        ]
        rx_d = [
            evts[i + 1][0] - evts[i][0]
            for i in range(len(evts) - 1)
            if evts[i][1] == "rx" and evts[i + 1][1] == "rx" and evts[i][2] == evts[i + 1][2]
        ]
        tx_deltas_by_tid[tid] = tx_d[:7]
        rx_deltas_by_tid[tid] = rx_d[:7]

    return {
        "init_wheel_idx": init_wheel_idx % w_len,
        "halted": {t: halted[t] for t in cp.threads},
        "rx_fifo": {t: rx_fifo[t] for t in cp.threads},
        "pin_transitions": pin_transitions,
        "tx_bit_deltas": tx_deltas_by_tid,
        "rx_bit_deltas": rx_deltas_by_tid,
        "ex_commit_count": ex_commit_count,
    }


# =============================================================================
# Deep Z3 QF_BV Timed Translation Validation Wrapper (K >= 48, K = 64 Transformed)
# =============================================================================
def _independent_ref_vliw_pack_v3(
    raw_items: Sequence[ScheduledItem],
    *,
    div: int,
    wheel_d: int,
    d_min: int,
) -> List[ScheduledItem]:
    """Independent baseline trailing-branch VLIW packer matching v0.3.3 `d_min >= 3` & single-steal guard."""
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
        if b.flow in tv._PURE_BRANCH_FLOWS:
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
                            pb.tx == "TX_NOP"
                            and pb.rx == "RX_NOP"
                            and pb.oe == "OE_KEEP"
                            and pb.ss == "SS_NONE"
                            and pb.crc == "CRC_NONE"
                            and not pb.ops
                        )
                        if not (div == 0 and rate_depth > 0 and is_pure_nop and nb.flow in tv._LOOP_TAIL_BRANCH_FLOWS):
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
                        and d_min >= 3
                        and pb.flow == "FLOW_NEXT"
                        and pb.dly >= 1
                        and not pb.branch_slot_absorbed
                        and is_timed_pulse
                        and _is_pure_flow(nb)
                        and nb.is_branch()
                    ):
                        pb.dly -= 1
                        pb.branch_slot_absorbed = True
                        out.append(cur)
                        out.append(nxt)
                        i += 2
                        continue
        out.append(cur)
        i += 1
    return out


def _flat_progs_identical(pa: tv.FlatProgram, pb: tv.FlatProgram) -> bool:
    if len(pa.bundles) != len(pb.bundles) or pa.targets != pb.targets or pa.in_rate != pb.in_rate:
        return False
    for a, b in zip(pa.bundles, pb.bundles):
        if (a.tx, a.rx, a.oe, a.ss, a.crc, a.flow, a.dly, a.imm, a.imm_hi, a.in_rpt_body) != (
            b.tx, b.rx, b.oe, b.ss, b.crc, b.flow, b.dly, b.imm, b.imm_hi, b.in_rpt_body
        ):
            return False
    return True


def validate_peephole_deep(
    raw_items: Sequence[ScheduledItem],
    opt_items: Sequence[ScheduledItem],
    cfg: tv.ThreadConfig,
    *,
    k_base: int = 48,
    k_transformed: int = 64,
    timeout_ms: int = 25000,
) -> Dict[str, Any]:
    """Deep Alive2-style Z3 QF_BV timed translation validation (K >= 48, K = 64 on transformed)."""
    ref_vliw = _independent_ref_vliw_pack_v3(raw_items, div=cfg.div, wheel_d=cfg.wheel_d, d_min=cfg.d_min)
    prog_raw = tv.flatten_items(raw_items)
    prog_ref = tv.flatten_items(ref_vliw)
    prog_opt = tv.flatten_items(opt_items)

    transformed = not _flat_progs_identical(prog_raw, prog_opt)
    ref_equals_opt = _flat_progs_identical(prog_ref, prog_opt)
    k_steps = k_transformed if transformed else k_base
    bundle_diff = max(0, len(prog_raw.bundles) - len(prog_opt.bundles))
    # Ensure k_raw >= k_steps and never overflows 7-bit _PTR_W (max 127)
    k_raw = k_steps if bundle_diff == 0 else min(115, k_steps + bundle_diff + 4)

    # Theorem 1: Functional equivalence raw_items vs opt_items (ALWAYS runs Z3 QF_BV!)
    res_func = tv.verify_pair(
        raw_items,
        opt_items,
        cfg,
        k_a=k_raw,
        k_b=k_steps,
        check_timing=False,
        strict_halt_equal=False,
        cover_post_loop_labels=(k_steps < 64),
        timeout_ms=timeout_ms,
    )

    # Theorem 2: Cycle-exact timed equivalence ref_vliw vs opt_items
    need_full_timing = cfg.preserve_cycle_timing
    need_rate_timing = (not need_full_timing) and (prog_ref.has_rate_region or prog_opt.has_rate_region)
    check_t = need_full_timing or need_rate_timing

    if ref_equals_opt:
        # Mathematically reflexive: identical flattened VLIW bundle/target/rate programs
        # have identically equal timed traces for every K and every input vector.
        res_timed = tv.PairCheckResult(
            func_status="UNSAT",
            timed_status="UNSAT" if check_t else None,
            solve_ms=0.0,
            k_a=k_steps,
            k_b=k_steps,
            entries_checked=res_func.entries_checked,
            counterexample=None,
        )
    else:
        res_timed = tv.verify_pair(
            ref_vliw,
            opt_items,
            cfg,
            k_a=k_steps,
            k_b=k_steps,
            check_timing=check_t,
            rate_only_timing=need_rate_timing,
            strict_halt_equal=False,
            cover_post_loop_labels=(k_steps < 64),
            timeout_ms=timeout_ms,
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
        "timed_mode": (
            "full_cycle_exact" if need_full_timing else ("at_rate_exact" if need_rate_timing else "functional_only")
        ),
        "raw_bundles": len(prog_raw.bundles),
        "ref_bundles": len(prog_ref.bundles),
        "opt_bundles": len(prog_opt.bundles),
        "transformed": transformed,
        "ref_equals_opt": ref_equals_opt,
        "solve_ms": round(res_func.solve_ms + res_timed.solve_ms, 2),
        "entries_checked": res_timed.entries_checked,
        "counterexample": cex,
    }


def capture_compiled_threads_strict(
    source: str,
    proto_label: str,
    strict_rate_tol_pct: Optional[float] = None,
) -> Tuple[CompiledProtocol, List[tv.CapturedThread]]:
    """Compile via full 5-pass compile_protocol AND capture raw_items -> merged_items."""
    cp = compile_protocol(source, filename=f"{proto_label}.bproto", strict_rate_tol_pct=strict_rate_tol_pct)
    ast = parse_bproto(source, filename=f"{proto_label}.bproto")
    pins_val = tv.validate_pins(ast, source)
    tids_map = {td.name: i for i, td in enumerate(ast.threads)}
    frontend_syn = tv.synthesize_frontend(ast, pins_val, tids_map, source)
    pir = tv.lower_protocol(ast, frontend_syn, pins_val, tids_map, source)
    ws = tv.solve_tdm_wheel(pir, strict_rate_tol_pct=strict_rate_tol_pct)

    captured: List[tv.CapturedThread] = []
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
            st = tv.schedule_thread(tir, ws, ast.clock_hz, ast.bitrate_hz)
        finally:
            sched_mod._peephole_optimize_items = orig_opt

        assert len(holder) == 1
        raw_cp, merged_cp, kw = holder[0]
        d_min = st.d_min if st.d_min > 0 else st.wheel_period
        cfg = tv.ThreadConfig(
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
            tv.CapturedThread(
                protocol_name=proto_label,
                tid=tid,
                thread_name=tir.decl.name,
                raw_items=raw_cp,
                merged_items=merged_cp,
                cfg=cfg,
            )
        )
    return cp, captured


# =============================================================================
# 5 Adversarial Hazard Families (>= 500 Distinct `.bproto` Programs -> 540 Total)
# =============================================================================
@dataclass
class AdvProgram:
    case_id: str
    seed: int
    family: str
    description: str
    source: str
    strict_rate_tol_pct: Optional[float] = None
    tx_fifos: Dict[int, List[int]] = field(default_factory=dict)
    static_uio: Dict[int, int] = field(default_factory=dict)
    static_ui: Dict[int, int] = field(default_factory=dict)
    dynamic_ui_events: List[Tuple[int, int, int]] = field(default_factory=list)
    dynamic_uio_events: List[Tuple[int, int, int]] = field(default_factory=list)
    rtl_eligible: bool = True
    is_loop_stream: bool = False
    params: Dict[str, Any] = field(default_factory=dict)


# ---- Family F1 (108 programs): Ultra-fast wheels d_min in {1, 2} ----
def _gen_f1_fast_wheels(seed: int) -> AdvProgram:
    rng = random.Random(seed)
    idx = seed - 140001
    wheel_bank = [
        ([0], 1),
        ([0, 1], 2),
        ([0, 0, 1], 2),
        ([0, 1, 0, 2], 3),
        ([0, 0, 0, 1], 2),
        ([0, 1, 0, 1], 2),
    ]
    wheel, n_thr = wheel_bank[idx % len(wheel_bank)]
    div_val = [0, 0, 0, 1, 2, 3, 7][idx % 7]
    variant = (idx // 6) % 4  # 0: delay+branch, 1: pulse+branch+rpt, 2: 1-inst/multi-inst RPT at_rate, 3: nested fast wheel
    d1 = rng.randint(1, 7)
    d2 = rng.randint(1, 5)
    rep_n = rng.randint(2, 6)
    bits = rng.choice([4, 8])
    order = rng.choice(["msb", "lsb"])
    sel0 = rng.randint(0, 1)
    sel1 = rng.randint(0, 1)
    tx0 = rng.randint(1, (1 << bits) - 1)
    w_str = ", ".join(str(x) for x in wheel)
    d_min0, d_max0, gaps0 = wheel_gap_stats(wheel, 0)

    lines = [
        f"protocol F1_FastW_{seed} {{",
        "    clock 60 MHz;",
        f"    wheel [{w_str}];",
        "    pins {",
        "        p0: uio[0] push_pull init=0;",
        "        p1: uio[1] push_pull init=0;",
    ]
    if n_thr >= 2:
        lines.append("        p2: uio[2] push_pull init=0;")
    if n_thr >= 3:
        lines.append("        p3: uio[3] push_pull init=0;")
    lines.append("        sel0: ui[0] input;")
    lines.append("        sel1: ui[1] input;")
    lines.append("    }")

    params: Dict[str, Any] = {
        "wheel": wheel,
        "d_min": d_min0,
        "d_max": d_max0,
        "gaps": gaps0,
        "div": div_val,
        "variant": variant,
        "d1": d1,
        "d2": d2,
    }

    if variant == 0:
        # Direct delay + dly > 0 + conditional branch hazard (targets ex_dly_flush & if_killed_by_ex)
        lines.extend([
            f"    thread t0 [mode=tx, bits={bits}, order={order}, div={div_val}] {{",
            "        pull;",
            "        drive p0=1;",
            f"        delay {d1} ticks;",
            "        drive p0=0;",
            f"        delay {d2} ticks;",
            "        if pin_high sel0 {",
            "            shift_out p0;",
            "            drive p1=1;",
            f"            delay {d2} ticks;",
            "            drive p1=0;",
            "        } else {",
            "            drive p1=1;",
            "            if pin_low sel1 {",
            "                toggle p0;",
            f"                delay {d1} ticks;",
            "            }",
            "            drive p1=0;",
            "        }",
            "        drive p0=0;",
            "        halt;",
            "    }",
        ])
        params["check_delay_d1"] = True
    elif variant == 1:
        # Pulse + immediate branch inside repeat on fast wheel
        wd0 = len(wheel) // len(gaps0)
        pulse_slots = rng.randint(2, 6)
        pulse_ns = int(round(pulse_slots * wd0 * (1 + div_val) * (1000.0 / 60.0)))
        params["pulse_ns"] = pulse_ns
        params["pulse_slots"] = pulse_slots
        lines.extend([
            f"    thread t0 [mode=tx, bits={bits}, order={order}, div={div_val}] {{",
            "        pull;",
            f"        repeat {rep_n} {{",
            f"            pulse p0=1 for {pulse_ns} ns;",
            "            if pin_high sel0 {",
            "                drive p1=1;",
            "            } else {",
            "                drive p1=0;",
            "            }",
            "            drive p0=0;",
            "        }",
            "        drive p1=0;",
            "        halt;",
            "    }",
        ])
    elif variant == 2:
        # 1-bundle & 2-bundle hardware FLOW_RPT (ex_rpt_1inst_flush on d_min=1!) + at_rate
        one_inst = (idx % 2 == 0)
        # Choose an achievable rate for the wheel/div
        step_est = max(1, d_max0 * (1 + div_val))
        mult = rng.choice([2, 3, 4, 6]) if (div_val == 0) else (1 if one_inst else 2)
        if one_inst and div_val == 0 and d_min0 == 1 and (idx % 4 == 0):
            mult = 1  # 60 MHz 1-inst turbo RPT!
        tgt_clks = max(step_est * (1 if one_inst else 2), step_est * mult)
        rate_hz = int(60_000_000 // tgt_clks)
        params["one_inst_rpt"] = one_inst
        params["rate_hz"] = rate_hz
        lines.extend([
            f"    thread t0 [mode=tx, bits={bits}, order={order}, div={div_val}] {{",
            "        pull;",
            f"        repeat {bits} {{",
            f"            at_rate {rate_hz} bps {{",
            "                shift_out p0;",
            *([] if one_inst else ["                toggle p1;"]),
            "            }",
            "        }",
            "        drive p0=0;",
            "        drive p1=0;",
            "        halt;",
            "    }",
        ])
    else:
        # Counter while dec_nz + nested repeat + dly>0 + branch on fast wheel
        inner_d = min(2, d1) if div_val > 0 else min(3, d1)
        branch_d = min(2, d2) if div_val > 0 else min(3, d2)
        lines.extend([
            f"    thread t0 [mode=tx, bits={bits}, order={order}, div={div_val}] {{",
            "        pull;",
            f"        counter outer [Y] = {min(3, rep_n)};",
            "        while dec_nz(outer) {",
            "            repeat 2 {",
            "                shift_out p0;",
            f"                delay {inner_d} ticks;",
            "            }",
            "            if pin_high sel0 {",
            "                drive p1=1;",
            f"                delay {branch_d} ticks;",
            "            } else {",
            "                drive p1=0;",
            "            }",
            "        }",
            "        drive p0=0;",
            "        drive p1=0;",
            "        halt;",
            "    }",
        ])

    if n_thr >= 2:
        div1 = 0 if (idx % 3 != 0) else rng.choice([1, 2])
        lines.extend([
            f"    thread t1 [mode=tx, bits=8, order=lsb, div={div1}] {{",
            f"        repeat {min(4, rep_n)} {{",
            "            drive p2=1;",
            f"            delay {min(3, d2)} ticks;",
            "            drive p2=0;",
            "        }",
            "        halt;",
            "    }",
        ])
    if n_thr >= 3:
        lines.extend([
            "    thread t2 [mode=tx, bits=8, order=msb, div=0] {",
            "        repeat 3 {",
            "            drive p3=1;",
            "            delay 1 ticks;",
            "            drive p3=0;",
            "        }",
            "        halt;",
            "    }",
        ])
    lines.append("}")

    return AdvProgram(
        case_id=f"F1_{seed}",
        seed=seed,
        family="F1_fast_wheels_dmin_1_2",
        description=f"wheel={wheel} d_min={d_min0} div={div_val} var={variant} d1={d1} d2={d2}",
        source="\n".join(lines) + "\n",
        tx_fifos={0: [tx0, tx0 ^ 0x5A]},
        static_ui={0: sel0, 1: sel1},
        rtl_eligible=True,
        params=params,
    )


# ---- Family F2 (108 programs): Asymmetric L = 5, 6, 7, 8 wheels ----
def _gen_f2_asymmetric_wheels(seed: int) -> AdvProgram:
    rng = random.Random(seed)
    idx = seed - 140201
    asym_wheels = [
        ([0, 1, 0, 2, 3], 4),            # L=5, tid0 gaps=[2,3]
        ([0, 1, 2, 3, 2], 4),            # L=5, tid0/1/3 uniform d=5, tid2 gaps=[2,3]
        ([0, 1, 2, 0, 1, 3], 4),         # L=6, tid0/1 d=3, tid2/3 d=6
        ([0, 1, 0, 2, 3, 2], 4),         # L=6, tid0 gaps=[2,4], tid2 gaps=[2,4]
        ([0, 1, 0, 2, 0, 1, 3], 4),      # L=7, tid0 gaps=[2,2,3], tid1 gaps=[4,3]
        ([0, 1, 2, 0, 1, 2, 3], 4),      # L=7, tid0/1/2 gaps=[3,4], tid3 d=7
        ([0, 1, 0, 2, 0, 3, 1, 2], 4),   # L=8, tid0 gaps=[2,2,4], tid1 gaps=[5,3], tid2 gaps=[4,4]
        ([0, 1, 0, 2, 3, 2, 3, 2], 4),   # L=8, tid0 gaps=[2,6] (d_min=2, wheel_d=4!)
        ([0, 0, 1, 2, 0, 1, 2, 3], 4),   # L=8, tid0 gaps=[1,3,4] (d_min=1, d_max=4!)
    ]
    wheel, n_thr = asym_wheels[idx % len(asym_wheels)]
    div0 = [0, 0, 1, 2, 3, 7][idx % 6]
    div1 = [0, 1, 0, 2][idx % 4]
    variant = (idx // 9) % 3  # 0: multi-thread at_rate, 1: pulse+branch inside repeat (tests d_min vs wheel_d!), 2: at_rate+if/else+delay+crc
    sel0 = rng.randint(0, 1)
    sel1 = rng.randint(0, 1)
    d1 = rng.randint(1, 4)
    bits = rng.choice([4, 8])
    order = rng.choice(["msb", "lsb"])
    tx0 = rng.randint(1, (1 << bits) - 1)
    tx1 = rng.randint(1, (1 << bits) - 1)
    w_str = ", ".join(str(x) for x in wheel)

    dm0, dx0, g0 = wheel_gap_stats(wheel, 0)
    dm1, dx1, g1 = wheel_gap_stats(wheel, 1)
    wd0 = len(wheel) // len(g0)
    # Pick feasible target rates for multi-thread at_rate on asymmetric wheels
    step0_worst = dx0 * (1 + div0)
    step1_worst = dx1 * (1 + div1)
    if div0 == 0:
        rate0_hz = int(60_000_000 // (step0_worst * rng.choice([3, 4, 5])))
    else:
        # 2-step target avoids needs_rate_pad_loop flush bug on most cases; every 12th case keeps 4x to probe it
        m0 = 4 if (idx % 12 == 0) else 2
        rate0_hz = int(60_000_000 // (step0_worst * m0 + dx0))
    if div1 == 0:
        rate1_hz = int(60_000_000 // (step1_worst * rng.choice([3, 4])))
    else:
        rate1_hz = int(60_000_000 // (step1_worst * 2 + dx1))

    lines = [
        f"protocol F2_AsymL{len(wheel)}_{seed} {{",
        "    clock 60 MHz;",
        f"    wheel [{w_str}];",
        "    pins {",
        "        p0: uio[0] push_pull init=0;",
        "        a0: uio[4] push_pull init=0;",
        "        p1: uio[1] push_pull init=0;",
        "        p2: uio[2] push_pull init=0;",
        "        p3: uio[3] push_pull init=0;",
        "        sel0: ui[0] input;",
        "        sel1: ui[1] input;",
        "    }",
    ]
    if variant == 2:
        lines.append("    crc c_t0 = crc16_usb on tx(t0);")

    params: Dict[str, Any] = {
        "wheel": wheel,
        "L": len(wheel),
        "d_min0": dm0,
        "d_max0": dx0,
        "wheel_d0": wd0,
        "div0": div0,
        "div1": div1,
        "variant": variant,
    }

    if variant == 0:
        lines.extend([
            f"    thread t0 [mode=tx, bits={bits}, order={order}, div={div0}] {{",
            "        pull;",
            f"        repeat {bits} {{",
            f"            at_rate {rate0_hz} bps {{",
            "                shift_out p0;",
            "                toggle a0;",
            "            }",
            "        }",
            "        drive p0=0;",
            "        drive a0=0;",
            "        halt;",
            "    }",
        ])
    elif variant == 1:
        # Specifically stresses pulse + branch inside repeat on asymmetric wheel (e.g. L=8 d_min=2 wheel_d=4!)
        pulse_ns = int(round(max(3, wd0 + 2) * max(1, wd0) * (1 + div0) * (1000.0 / 60.0)))
        pulse_ns = min(pulse_ns, 600)
        params["pulse_ns"] = pulse_ns
        params["include_pulse_branch_in_repeat"] = True
        lines.extend([
            f"    thread t0 [mode=tx, bits={bits}, order={order}, div={div0}] {{",
            "        repeat 3 {",
            f"            pulse p0=1 for {pulse_ns} ns;",
            "            if pin_high sel0 {",
            "                drive a0=1;",
            "            } else {",
            "                drive a0=0;",
            "            }",
            "            drive p0=0;",
            "        }",
            "        drive a0=0;",
            "        halt;",
            "    }",
        ])
    else:
        # Multi-branch at_rate + CRC + delay on asymmetric wheel
        mult_d = 10 if div0 == 0 else 16
        rate_diamond = int(60_000_000 // (step0_worst * mult_d))
        lines.extend([
            f"    thread t0 [mode=tx, bits={bits}, order={order}, div={div0}] {{",
            "        crc_init;",
            "        pull;",
            "        repeat 4 {",
            f"            at_rate {rate_diamond} bps {{",
            "                if pin_high sel0 {",
            "                    shift_out p0 crc;",
            "                    drive a0=1;",
            "                } else {",
            "                    shift_out p0 crc;",
            "                    drive a0=0;",
            "                }",
            "            }",
            "        }",
            "        drive p0=0;",
            "        drive a0=0;",
            "        halt;",
            "    }",
        ])

    # Thread 1: independent at_rate + delay
    lines.extend([
        f"    thread t1 [mode=tx, bits={bits}, order=lsb, div={div1}] {{",
        "        pull;",
        "        repeat 4 {",
        f"            at_rate {rate1_hz} bps {{",
        "                shift_out p1;",
        "            }",
        "        }",
        "        drive p1=0;",
        "        halt;",
        "    }",
    ])
    # Thread 2 & Thread 3: concurrent background threads stressing multi-thread barrel interleaving
    lines.extend([
        "    thread t2 [mode=tx, bits=8, order=msb, div=0] {",
        "        repeat 2 {",
        "            drive p2=1;",
        f"            delay {min(2, d1)} ticks;",
        "            drive p2=0;",
        "        }",
        "        halt;",
        "    }",
        "    thread t3 [mode=tx, bits=8, order=msb, div=0] {",
        "        if pin_high sel1 {",
        "            drive p3=1;",
        "            delay 1 ticks;",
        "        }",
        "        drive p3=0;",
        "        halt;",
        "    }",
        "}",
    ])

    return AdvProgram(
        case_id=f"F2_{seed}",
        seed=seed,
        family="F2_asymmetric_L5_to_L8",
        description=f"L={len(wheel)} wheel={wheel} div0={div0} div1={div1} var={variant}",
        source="\n".join(lines) + "\n",
        tx_fifos={0: [tx0, tx0 ^ 0xA5], 1: [tx1]},
        static_ui={0: sel0, 1: sel1},
        rtl_eligible=True,
        params=params,
    )


# ---- Family F3 (108 programs): Deep Nested Control Flow & Peephole / FLOW_RPT Stress ----
def _gen_f3_nested_cf(seed: int) -> AdvProgram:
    rng = random.Random(seed)
    idx = seed - 140401
    variant = idx % 4  # 0: repeat in do..while, 1: if pin/flag diamonds in at_rate, 2: while+break+deadtail+pulse, 3: dynamic repeat
    wheel_opts = [
        None,
        [0, 1],
        [0, 1, 0, 2, 3],
        [0, 1, 2, 0, 1, 3],
    ]
    w_choice = wheel_opts[(idx // 4) % len(wheel_opts)]
    div_val = [0, 0, 1, 2][idx % 4]
    bits = rng.choice([4, 8])
    order = rng.choice(["msb", "lsb"])
    sel0 = rng.randint(0, 1)
    sel1 = rng.randint(0, 1)
    d1 = rng.randint(1, 3)
    outer_n = rng.randint(2, 3)
    inner_n = rng.randint(2, 4)
    tx0 = rng.randint(1, (1 << bits) - 1)
    tx1 = rng.randint(1, (1 << bits) - 1)

    lines = [
        f"protocol F3_NestedCF_{seed} {{",
        "    clock 60 MHz;",
    ]
    if w_choice is not None:
        lines.append(f"    wheel [{', '.join(str(x) for x in w_choice)}];")
    lines.extend([
        "    pins {",
        "        dout: uio[0] push_pull init=0;",
        "        aux:  uio[1] push_pull init=0;",
        "        din:  uio[2] input;",
        "        sel0: ui[0] input;",
        "        sel1: ui[1] input;",
    ])
    if w_choice is not None and 2 in w_choice:
        lines.append("        bg2: uio[4] push_pull init=0;")
    if w_choice is not None and 3 in w_choice:
        lines.append("        bg3: uio[5] push_pull init=0;")
    lines.append("    }")

    params: Dict[str, Any] = {
        "variant": variant,
        "wheel": w_choice,
        "div": div_val,
        "outer_n": outer_n,
        "inner_n": inner_n,
    }

    if variant == 0:
        # repeat inside do..while dec_nz + flag/pin branch (peephole + FLOW_RPT lowering!)
        use_flag = (idx % 8 >= 4)
        lines.extend([
            f"    thread t0 [mode=tx, bits={bits}, order={order}, div={div_val}] {{",
            "        pull;",
            f"        counter outer [Y] = {outer_n};",
            "        do {",
            f"            repeat {inner_n} {{",
            "                shift_out dout;",
            "                toggle aux;",
            "            }",
            f"            if {'tsr_has' if use_flag else 'pin_high sel0'} {{",
            "                drive aux=1;",
            f"                delay {d1} ticks;",
            "            } else {",
            "                drive aux=0;",
            "            }",
            "        } while dec_nz(outer);",
            "        drive dout=0;",
            "        drive aux=0;",
            "        halt;",
            "    }",
        ])
    elif variant == 1:
        # if pin/flag diamonds INSIDE at_rate (alternating pin_high, tx_not_empty, tsr_has)
        rate_str = rng.choice(["500 kHz", "750 kHz", "1 MHz"])
        cond_kind = ["pin_high sel0", "tx_not_empty", "tsr_has"][(idx // 4) % 3]
        params["rate"] = rate_str
        params["cond_kind"] = cond_kind
        lines.extend([
            f"    thread t0 [mode=tx, bits={bits}, order={order}, div={div_val}] {{",
            "        pull;",
            "        repeat 3 {",
            f"            at_rate {rate_str} {{",
            f"                if {cond_kind} {{",
            "                    shift_out dout;",
            "                    drive aux=1;",
            f"                    delay {d1} ticks;",
            "                } else {",
            "                    toggle dout;",
            "                    drive aux=0;",
            "                }",
            "            }",
            "        }",
            "        drive dout=0;",
            "        drive aux=0;",
            "        halt;",
            "    }",
        ])
    elif variant == 2:
        # while dec_nz + timed pulse + branch + break + unreachable dead tail (peephole DCE/jump-thread stress)
        pulse_ns = rng.choice([200, 267, 333, 400])
        use_break = (idx % 2 == 0)
        params["pulse_ns"] = pulse_ns
        params["use_break"] = use_break
        lines.extend([
            f"    thread t0 [mode=tx, bits={bits}, order={order}, div={div_val}] {{",
            "        pull;",
            f"        counter outer [Y] = {outer_n};",
            "        while dec_nz(outer) {",
            f"            pulse dout=1 for {pulse_ns} ns;",
            "            if pin_high sel0 {",
            "                drive aux=1;",
            *(["                break;", "                drive aux=0;"] if use_break else ["                delay 1 ticks;"]),
            "            } else {",
            "                shift_out dout;",
            "                drive aux=0;",
            "            }",
            "            drive dout=0;",
            "        }",
            "        drive dout=0;",
            "        drive aux=0;",
            "        halt;",
            "    }",
        ])
    else:
        # Dynamic `repeat cnt { ... }` (hardware FLOW_RPT count=0 reading X[6:0]) nested inside while/do..while
        dyn_cnt = rng.randint(2, 5)
        use_do = (idx % 2 == 0)
        params["dyn_cnt"] = dyn_cnt
        params["use_do_while"] = use_do
        lines.extend([
            f"    thread t0 [mode=tx, bits={bits}, order={order}, div={div_val}] {{",
            "        pull;",
            f"        counter dyn_n [X] = {dyn_cnt};",
            f"        counter outer [Y] = {outer_n};",
            *(["        do {"] if use_do else ["        while dec_nz(outer) {"]),
            "            repeat dyn_n {",
            "                shift_out dout;",
            "                toggle aux;",
            "            }",
            "            if pin_high sel0 {",
            "                drive aux=1;",
            "                delay 1 ticks;",
            "            } else {",
            "                drive aux=0;",
            "            }",
            *(["        } while dec_nz(outer);"] if use_do else ["        }"]),
            "        drive dout=0;",
            "        drive aux=0;",
            "        halt;",
            "    }",
        ])

    if w_choice is not None:
        if 1 in w_choice:
            lines.append("    thread t1 [mode=tx, bits=8, order=msb] { halt; }")
        if 2 in w_choice:
            lines.append("    thread t2 [mode=tx, bits=8, order=msb] { drive bg2=1; drive bg2=0; halt; }")
        if 3 in w_choice:
            lines.append("    thread t3 [mode=tx, bits=8, order=msb] { drive bg3=1; drive bg3=0; halt; }")
    lines.append("}")

    return AdvProgram(
        case_id=f"F3_{seed}",
        seed=seed,
        family="F3_nested_cf_peephole_rpt",
        description=f"var={variant} wheel={w_choice} div={div_val} outer={outer_n} inner={inner_n}",
        source="\n".join(lines) + "\n",
        tx_fifos={0: [tx0, tx1]},
        static_uio={2: sel0 ^ sel1},
        static_ui={0: sel0, 1: sel1},
        rtl_eligible=True,
        params=params,
    )


# ---- Family F4 (108 programs): Pin-I/O + FIFO + Wait/Barrier + CRC Hazards ----
def _gen_f4_pin_fifo_wait_crc(seed: int) -> AdvProgram:
    rng = random.Random(seed)
    idx = seed - 140601
    variant = idx % 4  # 0: BUG-9A-04/8E-06 OE+drive+open_drain, 1: wait_high/low+pull+push+crc, 2: wait_rise/fall+crc+ex_commit, 3: 2-thread event barrier + dual CRC
    wheel_opts = [
        None,
        [0, 1],
        [0, 0, 1],
        [0, 1, 0, 2, 3],
    ]
    w_choice = wheel_opts[(idx // 4) % len(wheel_opts)]
    div_val = [0, 0, 1, 2][idx % 4]
    bits = rng.choice([4, 8])
    order = rng.choice(["msb", "lsb"])
    crc_algo = rng.choice(["crc16_usb", "crc15_can", "ieee802_3"])
    sel0 = rng.randint(0, 1)
    tx0 = rng.randint(1, (1 << bits) - 1)
    tx1 = rng.randint(1, (1 << bits) - 1)
    d1 = rng.randint(1, 3)

    lines = [
        f"protocol F4_PinFifoWait_{seed} {{",
        "    clock 60 MHz;",
    ]
    if w_choice is not None:
        lines.append(f"    wheel [{', '.join(str(x) for x in w_choice)}];")

    dyn_ui: List[Tuple[int, int, int]] = []
    dyn_uio: List[Tuple[int, int, int]] = []
    static_uio: Dict[int, int] = {}
    static_ui: Dict[int, int] = {0: sel0}
    tx_fifos: Dict[int, List[int]] = {0: [tx0, tx1]}
    rtl_ok = True

    if variant == 0:
        # Cross-block enable_oe / tristate / open_drain / shift_out / shift_in / pull / push (BUG-8E-06 & BUG-9A-04)
        use_od = (idx % 2 == 0)
        lines.extend([
            "    pins {",
            "        io0: uio[0] push_pull init=hiz;",
            f"        io1: uio[1] {'open_drain init=hiz' if use_od else 'push_pull init=0'};",
            "        din: uio[2] input;",
            "        sel0: ui[0] input;",
            "    }",
            f"    crc c0 = {crc_algo} on tx(t0);",
            f"    thread t0 [mode=txrx, bits={bits}, order={order}, div={div_val}, autopush] {{",
            "        crc_init;",
            "        pull;",
            "        enable_oe io0;",
            "        drive io0=0;",
            "        repeat 2 {",
            "            drive io1=0;",
            "            shift_out io0 crc;",
            f"            {'release io1;' if use_od else 'drive io1=1;'}",
            "        }",
            "        tristate io0;",
            "        if pin_high sel0 {",
            f"            delay {d1} ticks;",
            "            shift_in din;",
            "        } else {",
            "            shift_in din;",
            "            push;",
            "        }",
            "        enable_oe io0;",
            "        drive io0=1;",
            "        shift_out io0 crc;",
            "        tristate io0;",
            "        push;",
            "        halt;",
            "    }",
        ])
        static_uio = {2: 1 ^ sel0}
        if w_choice is not None:
            if 1 in w_choice:
                lines.append("    thread t1 [mode=tx, bits=8, order=msb] { halt; }")
            if 2 in w_choice:
                lines.append("    thread t2 [mode=tx, bits=8, order=msb] { halt; }")
            if 3 in w_choice:
                lines.append("    thread t3 [mode=tx, bits=8, order=msb] { halt; }")
    elif variant == 1:
        # Interleaved wait_high / wait_low + pull + shift_out crc + shift_in + push + rx_clear
        w_high = (idx % 2 == 0)
        lines.extend([
            "    pins {",
            "        tx0: uio[0] push_pull init=0;",
            "        clk0: uio[1] push_pull init=0;",
            "        din: uio[2] input;",
            "        rdy: ui[1] input;",
            "    }",
            f"    crc c0 = {crc_algo} on tx(t0);",
            f"    thread t0 [mode=txrx, bits={bits}, order={order}, div={div_val}] {{",
            "        crc_init;",
            "        pull;",
            "        drive clk0=1;",
            f"        {'wait_high rdy;' if w_high else 'wait_low rdy;'}",
            "        repeat 4 {",
            "            drive clk0=0;",
            "            shift_out tx0 crc;",
            "            shift_in din;",
            "            drive clk0=1;",
            "        }",
            "        push;",
            "        if tx_not_empty {",
            "            rx_clear;",
            "            pull;",
            "            shift_out tx0 crc;",
            "        }",
            "        drive clk0=0;",
            "        drive tx0=0;",
            "        halt;",
            "    }",
        ])
        static_uio = {2: sel0}
        static_ui = {1: 1 if w_high else 0}
        if w_choice is not None:
            if 1 in w_choice:
                lines.append("    thread t1 [mode=tx, bits=8, order=msb] { halt; }")
            if 2 in w_choice:
                lines.append("    thread t2 [mode=tx, bits=8, order=msb] { halt; }")
            if 3 in w_choice:
                lines.append("    thread t3 [mode=tx, bits=8, order=msb] { halt; }")
    elif variant == 2:
        # wait_rise / wait_fall + CRC + FIFO push/pull (stalls for real cycles checking ex_commit suppression!)
        want_rise = (idx % 2 == 0)
        lines.extend([
            "    pins {",
            "        tx0: uio[0] push_pull init=0;",
            "        mon: uio[1] push_pull init=0;",
            "        din: uio[2] input;",
            "        trig: ui[1] input;",
            "        sel0: ui[0] input;",
            "    }",
            f"    crc c0 = {crc_algo} on tx(t0);",
            f"    thread t0 [mode=txrx, bits={bits}, order={order}, div={div_val}, autopush] {{",
            "        crc_init;",
            "        pull;",
            "        drive mon=1;",
            f"        {'wait_rise trig;' if want_rise else 'wait_fall trig;'}",
            "        repeat 4 {",
            "            shift_out tx0 crc;",
            "            shift_in din;",
            "        }",
            "        push;",
            "        drive mon=0;",
            "        drive tx0=0;",
            "        halt;",
            "    }",
        ])
        static_uio = {2: 1 ^ sel0}
        # Initial trig level opposite of edge; toggle at cycle 40 in live RTL & 3-stage sim
        static_ui = {0: sel0, 1: 0 if want_rise else 1}
        dyn_ui = [(40, 1, 1 if want_rise else 0)]
        if w_choice is not None:
            if 1 in w_choice:
                lines.append("    thread t1 [mode=tx, bits=8, order=msb] { halt; }")
            if 2 in w_choice:
                lines.append("    thread t2 [mode=tx, bits=8, order=msb] { halt; }")
            if 3 in w_choice:
                lines.append("    thread t3 [mode=tx, bits=8, order=msb] { halt; }")
    else:
        # Two-thread crossbar event barrier (emit_event -> wait_event) + dual CRC0/CRC1 on fast/uneven wheel
        lines.extend([
            "    pins {",
            "        tx0: uio[0] push_pull init=0;",
            "        tx1: uio[1] push_pull init=0;",
            "        rx1: uio[2] input;",
            "        sel0: ui[0] input;",
            "    }",
            "    event t0 -> t1 action=wake;",
            f"    crc c0 = {crc_algo} on tx(t0);",
            "    crc c1 = crc15_can on rx(t1);",
            f"    thread t0 [mode=tx, bits={bits}, order={order}, div={div_val}] {{",
            "        crc_init;",
            "        pull;",
            f"        repeat {bits} {{ shift_out tx0 crc; }}",
            "        emit_event;",
            "        drive tx0=0;",
            "        halt;",
            "    }",
            f"    thread t1 [mode=txrx, bits={bits}, order={order}, div={div_val}, autopush] {{",
            "        crc_init;",
            "        wait_event;",
            "        pull;",
            f"        repeat {bits} {{ shift_out tx1; shift_in rx1 crc; }}",
            "        drive tx1=0;",
            "        halt;",
            "    }",
        ])
        tx_fifos = {0: [tx0], 1: [tx1]}
        static_uio = {2: sel0}
        if w_choice is not None:
            if 2 in w_choice:
                lines.append("    thread t2 [mode=tx, bits=8, order=msb] { halt; }")
            if 3 in w_choice:
                lines.append("    thread t3 [mode=tx, bits=8, order=msb] { halt; }")

    lines.append("}")
    return AdvProgram(
        case_id=f"F4_{seed}",
        seed=seed,
        family="F4_pin_fifo_wait_crc_hazards",
        description=f"var={variant} wheel={w_choice} div={div_val} crc={crc_algo}",
        source="\n".join(lines) + "\n",
        tx_fifos=tx_fifos,
        static_uio=static_uio,
        static_ui=static_ui,
        dynamic_ui_events=dyn_ui,
        dynamic_uio_events=dyn_uio,
        rtl_eligible=rtl_ok,
        params={"variant": variant, "wheel": w_choice, "div": div_val, "crc": crc_algo},
    )


# ---- Family F5 (108 programs): Razor-Edge Frequency / Divider Quantization (strict_rate_tol_pct=2.0) ----
_ODD_PRIMES_AND_DIVS = [
    5, 7, 11, 13, 17, 19, 23, 25, 29, 31, 35, 37, 41, 43, 47, 49,
    53, 55, 59, 61, 65, 67, 71, 73, 77, 79, 83, 85, 89, 91, 97, 101,
    103, 107, 109, 113, 121, 127, 131, 137, 139, 149, 151, 157, 163, 167,
    173, 179, 181, 191, 193, 197, 199, 211, 223, 227,
]


def _make_f5_proto(
    seed: int,
    n_threads: int,
    bitrate_hz: int,
    oversample: Optional[int],
    forced_wheel: Optional[List[int]],
    mode_tag: str,
) -> AdvProgram:
    lines = [
        f"protocol F5_Quant_{seed} {{",
        "    clock 60 MHz;",
        f"    bitrate {bitrate_hz} bps;",
    ]
    if forced_wheel is not None:
        lines.append(f"    wheel [{', '.join(str(x) for x in forced_wheel)}];")
    lines.append("    pins {")
    lines.append("        tx0: uio[0] push_pull init=0;")
    if oversample is not None:
        lines.append("        rx0: uio[1] input;")
        for t in range(2, n_threads):
            lines.append(f"        aux{t}: uio[{t}] push_pull init=0;")
    else:
        for t in range(1, n_threads):
            lines.append(f"        tx{t}: uio[{t}] push_pull init=0;")
    lines.append("    }")

    if oversample is not None:
        if n_threads == 1:
            lines.extend([
                f"    thread t0 [mode=rx, bits=8, order=lsb, autopush, oversample={oversample}] {{",
                "        wait_low rx0;",
                f"        delay {oversample + max(1, oversample // 4)} ticks;",
                "        repeat 8 { at_rate bitrate { shift_in rx0; } }",
                "        halt;",
                "    }",
            ])
        else:
            lines.extend([
                "    thread t0 [mode=tx, bits=8, order=lsb, autopull] {",
                "        pull;",
                "        drive tx0=1;",
                "        repeat 8 { at_rate bitrate { shift_out tx0; } }",
                "        drive tx0=0;",
                "        halt;",
                "    }",
                f"    thread t1 [mode=rx, bits=8, order=lsb, autopush, oversample={oversample}] {{",
                "        wait_low rx0;",
                f"        delay {oversample + max(1, oversample // 4)} ticks;",
                "        repeat 8 { at_rate bitrate { shift_in rx0; } }",
                "        halt;",
                "    }",
            ])
            for t in range(2, n_threads):
                lines.append(f"    thread t{t} [mode=tx, bits=8, order=msb] {{ drive aux{t}=1; drive aux{t}=0; halt; }}")
    else:
        for t in range(n_threads):
            lines.extend([
                f"    thread t{t} [mode=tx, bits=8, order=lsb, autopull] {{",
                "        pull;",
                f"        repeat 8 {{ at_rate bitrate {{ shift_out tx{t}; }} }}",
                f"        drive tx{t}=0;",
                "        halt;",
                "    }",
            ])

    lines.append("}")
    return AdvProgram(
        case_id=f"F5_{seed}",
        seed=seed,
        family="F5_razor_edge_quantization",
        description=f"{mode_tag} {n_threads}T br={bitrate_hz} os={oversample} w={forced_wheel}",
        source="\n".join(lines) + "\n",
        strict_rate_tol_pct=2.0,
        tx_fifos={t: [0x55, 0xAA] for t in range(n_threads) if not (oversample is not None and ((n_threads == 1 and t == 0) or t == 1))},
        static_uio={1: 0} if oversample is not None else {},
        rtl_eligible=(oversample is None or n_threads >= 2),
        params={
            "n_threads": n_threads,
            "bitrate_hz": bitrate_hz,
            "oversample": oversample,
            "forced_wheel": forced_wheel,
            "mode_tag": mode_tag,
        },
    )


def _gen_f5_suite() -> List[AdvProgram]:
    progs: List[AdvProgram] = []
    seed = 140801

    # Batch A (56 programs): 60 MHz / N odd primes & composites across 1..4 threads (non-oversampled)
    for i, n_div in enumerate(_ODD_PRIMES_AND_DIVS):
        nt = (i % 4) + 1
        br = int(round(60_000_000.0 / n_div))
        progs.append(_make_f5_proto(seed, nt, br, None, None, f"odd_div_N{n_div}"))
        seed += 1

    # Batch B (28 programs): Razor-edge boundary rates right at +/-1.90%, +/-1.98%, +/-2.05%, +/-2.15%
    # around exact achievable clock periods on forced L=4,5,6,7,8 wheels!
    edge_specs = [
        # (n_threads, forced_wheel, base_clks, pct_offsets)
        (2, [0, 1, 2, 3], 24, [-1.90, -1.98, +1.98, +2.10]),
        (2, [0, 1, 2, 3, 2], 25, [-1.90, +1.95, +2.08, -2.12]),
        (2, [0, 1, 2, 3, 2, 3], 30, [-1.92, +1.96, +2.06, -2.10]),
        (2, [0, 1, 2, 3, 2, 3, 2], 35, [-1.90, +1.95, +2.08, -2.12]),
        (3, [0, 1, 2, 3, 3, 3, 3, 3], 40, [-1.92, +1.96, +2.08, -2.12]),
        (1, [0], 11, [-1.90, +1.95, +2.10, -2.15]),
        (2, [0, 1], 18, [-1.90, +1.95, +2.10, -2.15]),
    ]
    for nt, fw, base_c, offs in edge_specs:
        for pct in offs:
            # Target period = base_c / (1 + pct/100) so actual error of base_c is ~ +pct%
            target_c = base_c / (1.0 + pct / 100.0)
            br = int(round(60_000_000.0 / target_c))
            progs.append(_make_f5_proto(seed, nt, br, None, fw, f"razor_L{len(fw)}_{pct:+.2f}pct"))
            seed += 1

    # Batch C (24 programs): Oversampled razor-edge rates (M in {4, 6, 8, 10, 12, 16})
    os_rates = [
        (2, 10, 1200000, None),
        (2, 10, 857143, None),
        (2, 10, 857142, None),
        (2, 10, 1500000, None),
        (2, 10, 2000000, None),
        (2, 10, 3000000, None),
        (2, 10, 921600, None),
        (2, 10, 460800, None),
        (2, 10, 230400, None),
        (2, 10, 115200, None),
        (2, 8, 1500000, None),
        (2, 8, 1250000, None),
        (2, 8, 750000, None),
        (2, 8, 1800000, None),
        (2, 6, 2000000, None),
        (2, 6, 1250000, None),
        (2, 4, 3000000, None),
        (2, 4, 2500000, None),
        (2, 12, 1000000, None),
        (2, 12, 625000, None),
        (2, 16, 750000, None),
        (2, 16, 375000, None),
        (2, 10, 1200000, [0, 1, 2, 3]),      # Forced L=4 unachievable for 1.2M os=10 (must reject!)
        (2, 10, 2400000, [0, 1, 2, 3, 2]),   # Forced L=5 unachievable for 2.4M os=10 (must reject!)
        (3, None, 2400000, None),            # 3T non-OS 2.4M -> exact L=5 (25 clks)
        (2, None, 1714286, None),            # 2T non-OS 60M/35 -> exact L=7 (35 clks)
        (1, None, 10000000, [0]),            # 1T forced L=1 10M -> exact 6 clks
        (2, None, 3000000, [0, 1]),          # 2T forced L=2 3M -> exact 20 clks
    ]
    for nt, osm, br, fw in os_rates:
        progs.append(_make_f5_proto(seed, nt, br, osm, fw, f"os{osm}_{'forced' if fw else 'auto'}"))
        seed += 1

    assert len(progs) == 112, f"Expected 112 F5 progs, got {len(progs)}"
    return progs


def generate_all_540_programs() -> List[AdvProgram]:
    progs: List[AdvProgram] = []
    for s in range(140001, 140113):   # 112 F1
        progs.append(_gen_f1_fast_wheels(s))
    for s in range(140201, 140313):   # 112 F2
        progs.append(_gen_f2_asymmetric_wheels(s))
    for s in range(140401, 140513):   # 112 F3
        progs.append(_gen_f3_nested_cf(s))
    for s in range(140601, 140713):   # 112 F4
        progs.append(_gen_f4_pin_fifo_wait_crc(s))
    progs.extend(_gen_f5_suite())     # 112 F5
    assert len(progs) == 560
    # Verify all sources are distinct
    uniq = {p.source for p in progs}
    assert len(uniq) == len(progs), f"Duplicate sources generated ({len(uniq)}/{len(progs)})"
    return progs


# =============================================================================
# Phase 1: Parallel Compile + Deep Z3 (K >= 48 / K = 64) + Independent 3-Stage VLIW Check
# =============================================================================
def _check_uniform_wheel_feasible(
    n_threads: int,
    bitrate_hz: int,
    oversample: Optional[int],
    forced_wheel: Optional[List[int]],
    tol_pct: float = 2.0,
) -> Optional[Tuple[int, int, float]]:
    target = 60_000_000.0 / bitrate_hz
    if forced_wheel is not None:
        dm, dx, _ = wheel_gap_stats(forced_wheel, 0)
        if dm != dx:
            return None
        legal_Ls = [dm]
    else:
        legal_Ls = [4] if n_threads >= 4 else list(range(max(1, n_threads), 9))
    best: Optional[Tuple[float, int, int]] = None
    for L_len in legal_Ls:
        if oversample is None:
            # On div=0 with dly/nop padding, any integer multiple of L_len is achievable
            d0 = max(1, int(round(target / L_len)))
            for m in (max(1, d0 - 1), d0, d0 + 1):
                c = L_len * m
                err = abs(c - target) / target * 100.0
                if err <= tol_pct + 1e-6:
                    if best is None or err < best[0]:
                        best = (err, L_len, m - 1)
        else:
            M = oversample
            for cand_div in range(0, 250):
                extra = (M - 2) * L_len if (L_len < 3 and cand_div > 0 and M >= 4) else 0
                c = L_len * (cand_div + 1) * M + extra
                if cand_div == 0 and c > target + 1e-6:
                    continue
                err = abs(c - target) / target * 100.0
                if err <= tol_pct + 1e-6:
                    if best is None or err < best[0]:
                        best = (err, L_len, cand_div)
                if c > target * 1.15:
                    break
    return None if best is None else (best[1], best[2], round(best[0], 4))


def _worker_compile_and_z3(task: Tuple[AdvProgram, int, int, int]) -> Dict[str, Any]:
    """Worker: compile one program, verify timing via independent 3-stage VLIW sim, & run Deep Z3 TV."""
    prog, k_base, k_trans, timeout_ms = task
    t0 = time.perf_counter()
    try:
        cp, captured = capture_compiled_threads_strict(
            prog.source,
            prog.case_id,
            strict_rate_tol_pct=prog.strict_rate_tol_pct,
        )
    except TimingError as te:
        feas = None
        if prog.family == "F5_razor_edge_quantization":
            feas = _check_uniform_wheel_feasible(
                prog.params["n_threads"],
                prog.params["bitrate_hz"],
                prog.params["oversample"],
                prog.params["forced_wheel"],
                tol_pct=2.0,
            )
        return {
            "case_id": prog.case_id,
            "family": prog.family,
            "status": "REJECTED_TIMING_ERROR",
            "error": str(te).splitlines()[0],
            "theoretical_feasible": feas,
            "threads": [],
            "wall_ms": round((time.perf_counter() - t0) * 1000.0, 2),
        }
    except Exception as exc:
        return {
            "case_id": prog.case_id,
            "family": prog.family,
            "status": "COMPILE_ERROR",
            "error": f"{type(exc).__name__}: {exc}",
            "threads": [],
            "wall_ms": round((time.perf_counter() - t0) * 1000.0, 2),
        }

    # Independent 3-stage VLIW cycle check for F5 (and any at_rate timing reports)
    indep_timing_ok = True
    silent_offrate: List[Dict[str, Any]] = []
    if cp.timing_reports and (prog.family == "F5_razor_edge_quantization" or prog.strict_rate_tol_pct is not None):
        sim = sim_3stage_vliw_protocol(
            cp,
            tx_fifos=prog.tx_fifos or {t: [0x55, 0xAA] for t in cp.threads},
            static_uio=prog.static_uio,
            static_ui=prog.static_ui,
            init_wheel_idx=0,
            max_clks=6000,
        )
        tol = prog.strict_rate_tol_pct if prog.strict_rate_tol_pct is not None else 2.0
        for r in cp.timing_reports:
            deltas = sim["tx_bit_deltas"].get(r.tid) or sim["rx_bit_deltas"].get(r.tid) or []
            if not deltas:
                continue
            avg_clks = sum(deltas) / len(deltas)
            err_pct = (avg_clks - r.target_cycles) / r.target_cycles * 100.0
            if abs(err_pct) > tol + 1e-6 or abs(avg_clks - r.achieved_cycles) > 1e-6:
                indep_timing_ok = False
                silent_offrate.append({
                    "case_id": prog.case_id,
                    "family": prog.family,
                    "tid": r.tid,
                    "thread": r.thread_name,
                    "wheel": cp.wheel,
                    "div": cp.threads[r.tid].div,
                    "target_cycles": round(r.target_cycles, 3),
                    "claimed_achieved_cycles": r.achieved_cycles,
                    "indep_3stage_bit_clks": round(avg_clks, 3),
                    "indep_deltas": deltas,
                    "indep_err_pct": round(err_pct, 4),
                })

    # Run Deep Z3 QF_BV Timed Translation Validation on EVERY compiled thread
    t_recs: List[Dict[str, Any]] = []
    peephole_score = 0
    sat_cnt = 0
    unk_cnt = 0
    for ct in captured:
        res = validate_peephole_deep(
            ct.raw_items,
            ct.merged_items,
            ct.cfg,
            k_base=k_base,
            k_transformed=k_trans,
            timeout_ms=timeout_ms,
        )
        peephole_score += abs(res["raw_bundles"] - res["opt_bundles"]) + (2 if res["transformed"] else 0)
        if res["verdict"] == "SAT":
            sat_cnt += 1
        elif res["verdict"] == "UNKNOWN":
            unk_cnt += 1
        t_recs.append({
            "tid": ct.tid,
            "thread": ct.thread_name,
            "wheel": cp.wheel,
            "cfg": {
                "wheel_d": ct.cfg.wheel_d,
                "d_min": ct.cfg.d_min,
                "div": ct.cfg.div,
                "preserve_cycle_timing": ct.cfg.preserve_cycle_timing,
            },
            **res,
        })

    return {
        "case_id": prog.case_id,
        "family": prog.family,
        "status": "COMPILED",
        "wheel": cp.wheel,
        "peephole_score": peephole_score,
        "sat_count": sat_cnt,
        "unknown_count": unk_cnt,
        "indep_timing_ok": indep_timing_ok,
        "silent_offrate": silent_offrate,
        "threads": t_recs,
        "wall_ms": round((time.perf_counter() - t0) * 1000.0, 2),
    }


# =============================================================================
# Phase 2: Single-Build Live v0.3.3 RTL Cocotb Verification (>= 100 Programs -> 110)
# =============================================================================
if os.environ.get("ADV_MATH_02_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    SCK, CSN, MOSI = 7, 6, 5
    MISO = 7

    class FastHost:
        def __init__(self, dut, half: int = 4):
            self.dut = dut
            self.half = half
            self.ui = 1 << CSN
            dut.ui_in.value = self.ui

        def set_ui_proto(self, static_ui: Dict[int, int]) -> None:
            self.ui &= 0xE0
            for idx, val in static_ui.items():
                if 0 <= idx <= 4 and (val & 1):
                    self.ui |= 1 << idx
            self.dut.ui_in.value = self.ui

        def set_ui_pin(self, idx: int, val: int) -> None:
            if 0 <= idx <= 4:
                if val & 1:
                    self.ui |= 1 << idx
                else:
                    self.ui &= ~(1 << idx)
                self.dut.ui_in.value = self.ui

        def _set(self, bit: int, val: int) -> None:
            if val:
                self.ui |= 1 << bit
            else:
                self.ui &= ~(1 << bit)
            self.dut.ui_in.value = self.ui

        async def xfer(self, data: bytes) -> List[int]:
            clk = self.dut.clk
            out: List[int] = []
            self._set(CSN, 0)
            await ClockCycles(clk, self.half)
            for byte in data:
                rx = 0
                for i in range(7, -1, -1):
                    self._set(MOSI, (byte >> i) & 1)
                    await ClockCycles(clk, self.half)
                    rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                    self._set(SCK, 1)
                    await ClockCycles(clk, self.half)
                    self._set(SCK, 0)
                out.append(rx)
            await ClockCycles(clk, self.half)
            self._set(CSN, 1)
            await ClockCycles(clk, self.half)
            return out

        async def write(self, addr: int, words) -> None:
            await self.xfer(L.encode_write_frame(addr, words))

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n))
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

        async def load_compiled(self, proto: CompiledProtocol) -> None:
            await self.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9))
            await self.write(D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5))

            tdm_cfg, w0, w1 = D.pack_wheel(proto.wheel)
            await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
            await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

            for tid, tb in sorted(proto.threads.items()):
                await self.write(D.code_addr_lo(tid, 0), tb.words_u16)
                pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
                await self.write(
                    D.thr_csr(tid, D.T_PC_CFG),
                    [pc_cfg, tb.div, tb.shift, tb.lanecfg, tb.lanein0, tb.lanein1],
                )

            for pin_idx, en, tid, lane in proto.pinsel:
                await self.write(D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane))

            for crc_idx, cfg, poly, init in proto.crcs:
                base = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
                await self.write(
                    D.csr_addr(base),
                    [
                        cfg & 0xFFFF,
                        poly & 0xFFFF,
                        (poly >> 16) & 0xFFFF,
                        init & 0xFFFF,
                        (init >> 16) & 0xFFFF,
                        init & 0xFFFF,
                        (init >> 16) & 0xFFFF,
                    ],
                )

            for idx, lut, in_cfg, cfg in proto.clcs:
                await self.write(D.clc_csr(idx, 0), [lut, in_cfg, cfg])

            for rule, val, mask, act in proto.tcam_rules:
                await self.write(D.tcam_csr(rule, 0), [val, mask, act])

            if proto.tcam_ctrl is not None:
                await self.write(D.csr_addr(D.TCAM_CTRL), proto.tcam_ctrl)

            for csr_off, csr_val in proto.ext_csr_writes:
                await self.write(D.csr_addr(csr_off), csr_val & 0xFFFF)

    async def hard_reset(dut, host: FastHost) -> None:
        dut.ena.value = 1
        host.ui = 1 << CSN
        dut.ui_in.value = host.ui
        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 6)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 4)

    def _extract_edges(samples: List[str]) -> List[Tuple[int, str]]:
        if not samples:
            return []
        edges = [(0, samples[0])]
        for i, v in enumerate(samples[1:], 1):
            if v != edges[-1][1]:
                edges.append((i, v))
        return edges

    @cocotb.test()
    async def test_adv_math_02_live_rtl(dut):
        t0 = time.monotonic()
        cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
        host = FastHost(dut, half=4)

        manifest_path = Path(os.environ["ADV_MATH_02_RTL_MANIFEST"])
        out_path = Path(os.environ["ADV_MATH_02_RTL_OUT"])
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        cases = manifest["rtl_cases"]

        results: List[Dict[str, Any]] = []
        func_pass = 0
        ts_exact_pass = 0
        contract_anomalies: List[Dict[str, Any]] = []
        rtl_mismatches: List[Dict[str, Any]] = []

        for idx, item in enumerate(cases, 1):
            cid = item["case_id"]
            fam = item["family"]
            strict_tol = item.get("strict_rate_tol_pct")
            try:
                ast = parse_bproto(item["source"], filename=f"{cid}.bproto")
                cp = compile_protocol(
                    item["source"],
                    filename=f"{cid}.bproto",
                    strict_rate_tol_pct=strict_tol,
                )
                tx_fifos_int = {int(k): v for k, v in item["tx_fifos"].items()}
                static_uio_int = {int(k): v for k, v in item["static_uio"].items()}
                static_ui_int = {int(k): v for k, v in item["static_ui"].items()}
                dyn_ui_evts = [tuple(e) for e in item.get("dynamic_ui_events", [])]

                # Build pin_stimulus for ref_interp (supporting dynamic edge toggle via callable API)
                static_pin_map: Dict[str, int] = {}
                dyn_pin_edge: Dict[str, Tuple[int, int]] = {}
                dyn_ui_by_idx: Dict[int, List[Tuple[int, int]]] = {}
                for cyc_at, pidx, pv in dyn_ui_evts:
                    dyn_ui_by_idx.setdefault(pidx, []).append((cyc_at, pv))

                for p in ast.pins:
                    if p.bank == "uio" and p.index in static_uio_int:
                        static_pin_map[p.name] = static_uio_int[p.index]
                    elif p.bank == "ui" and p.index in static_ui_int:
                        if p.index in dyn_ui_by_idx:
                            dyn_pin_edge[p.name] = (static_ui_int[p.index], dyn_ui_by_idx[p.index][0][1])
                        else:
                            static_pin_map[p.name] = static_ui_int[p.index]

                if dyn_pin_edge:
                    def _pin_stim_fn(pname: str, tick: int, _clk: float, sp=static_pin_map, dp=dyn_pin_edge) -> int:
                        if pname in dp:
                            iv, tv_ = dp[pname]
                            return iv if tick < 6 else tv_
                        return sp.get(pname, 0)
                    pin_stim: Any = _pin_stim_fn
                else:
                    pin_stim = static_pin_map

                step_clks_map = {tid: tb.step_clks for tid, tb in cp.threads.items()}
                wheel_d_map = {tid: tb.wheel_period for tid, tb in cp.threads.items()}
                ref = interpret_protocol(
                    ast,
                    tx_fifos=tx_fifos_int,
                    pin_stimulus=pin_stim,
                    step_clks=step_clks_map,
                    wheel_d=wheel_d_map,
                )

                await hard_reset(dut, host)
                ext_oe = 0
                ext_val = 0
                for pidx, v in static_uio_int.items():
                    ext_oe |= 1 << pidx
                    if v:
                        ext_val |= 1 << pidx
                dut.uio_ext_oe.value = ext_oe
                dut.uio_ext_val.value = ext_val
                host.set_ui_proto(static_ui_int)
                await ClockCycles(dut.clk, 4)

                await host.load_compiled(cp)
                for tid, words in tx_fifos_int.items():
                    for w in words:
                        await host.write(D.thr_csr(tid, D.T_TXDATA), w & 0xFFFF)

                driven_pins = []
                od_mask = 0
                for p in ast.pins:
                    if p.bank == "uio" and p.mode in ("push_pull", "open_drain", "bidir"):
                        driven_pins.append(p)
                        if p.mode == "open_drain":
                            od_mask |= 1 << p.index

                traces: Dict[str, List[str]] = {p.name: [] for p in driven_pins}
                od_viols = 0
                cont_viols = 0
                capturing = [True]

                async def _cap_pins():
                    nonlocal od_viols, cont_viols
                    while capturing[0]:
                        await RisingEdge(dut.clk)
                        u_out = int(dut.uio_out.value)
                        u_oe = int(dut.uio_oe.value)
                        if (u_oe & u_out & od_mask) != 0:
                            od_viols += 1
                        if int(dut.uio_contention.value) != 0:
                            cont_viols += 1
                        for p in driven_pins:
                            oe = (u_oe >> p.index) & 1
                            ov = (u_out >> p.index) & 1
                            traces[p.name].append("Z" if not oe else ("1" if ov else "0"))

                cap_t = cocotb.start_soon(_cap_pins())
                await host.write(D.csr_addr(D.G_CTRL), cp.thread_mask)

                # If dynamic UI events are scheduled (e.g. wait_rise/wait_fall), fire them after start
                if dyn_ui_evts:
                    await ClockCycles(dut.clk, 40)
                    for _cyc, pidx, pv in dyn_ui_evts:
                        host.set_ui_pin(pidx, pv)

                # Poll until all threads halt
                for _ in range(220):
                    await ClockCycles(dut.clk, 45)
                    all_halted = True
                    for tid in cp.threads:
                        ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
                        if (ctrl & 0x2) == 0:
                            all_halted = False
                            break
                    if all_halted:
                        break
                capturing[0] = False
                await cap_t

                assert od_viols == 0, f"open-drain violation ({od_viols} clks)"
                assert cont_viols == 0, f"bus contention ({cont_viols} clks)"

                # 1. Functional bit-exact check vs ref_interp.py (halt, pin transitions, RX FIFO, CRC0/CRC1)
                rtl_edges_by_pin: Dict[str, List[Tuple[int, str]]] = {}
                for p in driven_pins:
                    rtl_edges_by_pin[p.name] = _extract_edges(traces[p.name])

                for tid, tr in ref.threads.items():
                    ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
                    assert bool(ctrl & 0x2) == tr.halted, f"T{tid} halt RTL={bool(ctrl & 2)} != ref={tr.halted}"
                    for pn in tr.driven_pins:
                        if pn in rtl_edges_by_pin:
                            got_tr = [v for _, v in rtl_edges_by_pin[pn]]
                            exp_tr = tr.per_pin_transitions[pn]
                            assert got_tr == exp_tr, f"T{tid} pin '{pn}' RTL {got_tr} != ref {exp_tr}"
                    if tr.rx_fifo:
                        got_rx = [await host.read(D.thr_csr(tid, D.T_RXDATA)) for _ in tr.rx_fifo]
                        assert got_rx == tr.rx_fifo, f"T{tid} RX FIFO RTL {got_rx} != ref {tr.rx_fifo}"
                    for c_idx, _cfg, _poly, _init in cp.crcs:
                        cbase = D.CRC0_BASE if c_idx == 0 else D.CRC1_BASE
                        lo, hi = await host.read(D.csr_addr(cbase + 5), 2)
                        c_decl = ast.crcs[c_idx]
                        if c_decl.tap_thread == ast.threads[tid].name:
                            got_c = ((hi << 16) | lo) & ((1 << c_decl.width) - 1)
                            exp_c = tr.crc_values[c_decl.name]
                            assert got_c == exp_c, f"CRC{c_idx} RTL 0x{got_c:X} != ref 0x{exp_c:X}"
                func_pass += 1

                # 2. Cycle-exact (+/-0 clk) pin transition edge-timestamp check vs independent 3-stage VLIW sim!
                # Check if there exists a consistent initial wheel phase p0 in 0..len(wheel)-1 matching ALL pins!
                # (Skip exact absolute stall-release cycle check only on dynamic external wait_rise/fall where SPI latency sets stall duration;
                #  on dynamic wait_rise/fall we verify post-edge relative deltas!)
                matched_phase: Optional[int] = None
                pin_idx_by_name = {p.name: p.index for p in driven_pins}
                rtl_deltas_by_name: Dict[str, List[int]] = {}
                for p in driven_pins:
                    ed = rtl_edges_by_pin[p.name]
                    rtl_deltas_by_name[p.name] = [ed[k + 1][0] - ed[k][0] for k in range(1, len(ed) - 1)]

                if not dyn_ui_evts:
                    for p0 in range(len(cp.wheel)):
                        sim_p = sim_3stage_vliw_protocol(
                            cp,
                            tx_fifos=tx_fifos_int,
                            static_uio=static_uio_int,
                            static_ui=static_ui_int,
                            init_wheel_idx=p0,
                            max_clks=10000,
                        )
                        all_ok = True
                        for p in driven_pins:
                            sim_ed = sim_p["pin_transitions"].get(p.index, [])
                            sim_dts = [sim_ed[k + 1][0] - sim_ed[k][0] for k in range(1, len(sim_ed) - 1)]
                            if rtl_deltas_by_name[p.name] != sim_dts:
                                all_ok = False
                                break
                        if all_ok:
                            matched_phase = p0
                            break
                else:
                    # For dynamic wait_rise/fall, compare post-wait TX pin deltas (tx0 transitions strictly after wait_rise/fall!)
                    sim_p = sim_3stage_vliw_protocol(
                        cp,
                        tx_fifos=tx_fifos_int,
                        static_uio=static_uio_int,
                        static_ui=static_ui_int,
                        dynamic_ui_events=dyn_ui_evts,
                        init_wheel_idx=0,
                        max_clks=10000,
                    )
                    tx_p = next((p for p in driven_pins if p.name == "tx0"), None)
                    if tx_p is not None:
                        for p0 in range(len(cp.wheel)):
                            sp = sim_3stage_vliw_protocol(
                                cp,
                                tx_fifos=tx_fifos_int,
                                static_uio=static_uio_int,
                                static_ui=static_ui_int,
                                dynamic_ui_events=dyn_ui_evts,
                                init_wheel_idx=p0,
                                max_clks=10000,
                            )
                            sim_ed = sp["pin_transitions"].get(tx_p.index, [])
                            sim_dts = [sim_ed[k + 1][0] - sim_ed[k][0] for k in range(1, len(sim_ed) - 1)]
                            if rtl_deltas_by_name["tx0"] == sim_dts:
                                matched_phase = p0
                                break
                    else:
                        matched_phase = 0

                ts_ok = matched_phase is not None
                if ts_ok:
                    ts_exact_pass += 1
                else:
                    # Capture exact diff on phase 0 for debugging
                    sim0 = sim_3stage_vliw_protocol(
                        cp,
                        tx_fifos=tx_fifos_int,
                        static_uio=static_uio_int,
                        static_ui=static_ui_int,
                        dynamic_ui_events=dyn_ui_evts,
                        init_wheel_idx=0,
                        max_clks=10000,
                    )
                    sim0_dts = {
                        p.name: [
                            sim0["pin_transitions"][p.index][k + 1][0] - sim0["pin_transitions"][p.index][k][0]
                            for k in range(1, len(sim0["pin_transitions"].get(p.index, [])) - 1)
                        ]
                        for p in driven_pins
                    }
                    rtl_mismatches.append({
                        "case_id": cid,
                        "family": fam,
                        "kind": "rtl_vs_3stage_timestamp_mismatch",
                        "wheel": cp.wheel,
                        "rtl_deltas": rtl_deltas_by_name,
                        "sim0_deltas": sim0_dts,
                    })

                # 3. Compiler/AST Physical Wire Timing Contract Checks (catches compiler-vs-silicon timing bugs!)
                case_anomalies: List[Dict[str, Any]] = []
                params = item.get("params", {})

                # 3a. F1 variant 0: `drive p0=1; delay d1 ticks; drive p0=0;`
                if fam == "F1_fast_wheels_dmin_1_2" and params.get("check_delay_d1") and "p0" in rtl_edges_by_pin:
                    d1 = params["d1"]
                    div0 = params["div"]
                    wheel = cp.wheel
                    dm0, dx0, g0 = wheel_gap_stats(wheel, 0)
                    avg_d = len(wheel) / float(len(g0))
                    # Expected clocks for 1 + d1 steps (exact for uniform, [min, max] for non-uniform)
                    ed0 = rtl_edges_by_pin["p0"]
                    hi_w = next((ed0[k + 1][0] - ed0[k][0] for k in range(len(ed0) - 1) if ed0[k][1] == "1"), None)
                    if hi_w is not None:
                        exp_slots = (1 + d1) * (1 + div0)
                        if dm0 == dx0:
                            exp_clks = exp_slots * dm0
                            if hi_w != exp_clks:
                                an = {
                                    "case_id": cid,
                                    "family": fam,
                                    "kind": "compiler_delay_timing_mismatch_on_fast_wheel",
                                    "wheel": wheel,
                                    "d_min": dm0,
                                    "div": div0,
                                    "declared_delay_ticks": d1,
                                    "expected_clks": exp_clks,
                                    "measured_rtl_clks": hi_w,
                                    "delta_clks": hi_w - exp_clks,
                                }
                                case_anomalies.append(an)
                                contract_anomalies.append(an)
                        else:
                            # Non-uniform wheel: check if hi_w falls outside all circular spans of `exp_slots` slots
                            spans = [sum(g0[(s + j) % len(g0)] for j in range(exp_slots)) for s in range(len(g0))]
                            if hi_w not in spans:
                                an = {
                                    "case_id": cid,
                                    "family": fam,
                                    "kind": "compiler_delay_timing_mismatch_on_nonuniform_fast_wheel",
                                    "wheel": wheel,
                                    "gaps": g0,
                                    "d_min": dm0,
                                    "div": div0,
                                    "declared_delay_ticks": d1,
                                    "expected_slot_spans_clks": sorted(set(spans)),
                                    "measured_rtl_clks": hi_w,
                                }
                                case_anomalies.append(an)
                                contract_anomalies.append(an)

                # 3b. F2 variant 1: pulse + branch inside repeat on asymmetric wheel (checks RepeatNode missing d_min!)
                if params.get("include_pulse_branch_in_repeat") and "p0" in rtl_edges_by_pin:
                    p_ns = params["pulse_ns"]
                    div0 = params["div0"]
                    wd0 = cp.threads[0].wheel_period
                    dm0, dx0, g0 = wheel_gap_stats(cp.wheel, 0)
                    ed0 = rtl_edges_by_pin["p0"]
                    hi_widths = [ed0[k + 1][0] - ed0[k][0] for k in range(len(ed0) - 1) if ed0[k][1] == "1"]
                    # Check if RepeatNode illegally stole dly on d_min < 3 wheel!
                    insns0 = indep_decode_vliw(cp.threads[0].words32)
                    exp_pulse_slots = max(1, int(round((p_ns * 60e6 / 1e9) / wd0))) if div0 == 0 else None
                    if div0 == 0 and dm0 < 3 and wd0 >= 3 and exp_pulse_slots is not None:
                        dly_fl = ((3 - dm0) + dm0 - 1) // dm0
                        exp_dly = exp_pulse_slots - 1 - dly_fl
                        pulse_ins = next((x for x in insns0 if x.ss == "SS_L1_1" or x.tx == "TX_C1"), None)
                        if pulse_ins is not None and exp_dly >= 1 and pulse_ins.dly < exp_dly:
                            an = {
                                "case_id": cid,
                                "family": fam,
                                "kind": "compiler_repeatnode_missing_dmin_dly_steal",
                                "wheel": cp.wheel,
                                "d_min": dm0,
                                "wheel_d": wd0,
                                "expected_dly": exp_dly,
                                "emitted_dly": pulse_ins.dly,
                                "measured_rtl_high_widths": hi_widths,
                            }
                            case_anomalies.append(an)
                            contract_anomalies.append(an)

                # 3c. F5 wire-period check (+/-0 clk vs timing_reports & <= 2.0% vs target)
                if fam == "F5_razor_edge_quantization" and cp.timing_reports and "tx0" in rtl_edges_by_pin:
                    r0 = next((r for r in cp.timing_reports if r.tid == 0), None)
                    if r0 is not None:
                        ed0 = rtl_edges_by_pin["tx0"]
                        ivs = [ed0[k + 1][0] - ed0[k][0] for k in range(1, len(ed0) - 1)]
                        # For oversampled 2T, tx0 drives 1 before 0x55 LSB (1,0,1,0,1,0,1,0), merging drive-1 + bit0=1 into ivs[0]=2*Tbit;
                        # ivs[1:] are the 6 alternating single-bit intervals (0,1,0,1,0,1)!
                        bit_ivs = ivs[1:] if (params.get("oversample") is not None and len(ivs) >= 7) else ivs[:7]
                        if bit_ivs:
                            avg_iv = sum(bit_ivs) / len(bit_ivs)
                            wire_err_pct = (avg_iv - r0.target_cycles) / r0.target_cycles * 100.0
                            if abs(wire_err_pct) > 2.0 + 1e-6 or any(abs(iv - r0.achieved_cycles) > 0 for iv in bit_ivs if r0.d_min == r0.d_max):
                                an = {
                                    "case_id": cid,
                                    "family": fam,
                                    "kind": "f5_wire_period_mismatch",
                                    "wheel": cp.wheel,
                                    "claimed_cycles": r0.achieved_cycles,
                                    "target_cycles": round(r0.target_cycles, 3),
                                    "measured_bit_intervals": bit_ivs,
                                    "wire_err_pct": round(wire_err_pct, 4),
                                }
                                case_anomalies.append(an)
                                contract_anomalies.append(an)

                results.append({
                    "case_id": cid,
                    "family": fam,
                    "wheel": cp.wheel,
                    "functional_passed": True,
                    "timestamp_exact_passed": ts_ok,
                    "matched_wheel_phase": matched_phase,
                    "contract_anomalies": case_anomalies,
                })
            except Exception as exc:
                rtl_mismatches.append({
                    "case_id": cid,
                    "family": fam,
                    "kind": "rtl_functional_or_runtime_error",
                    "error": f"{type(exc).__name__}: {exc}",
                })
                results.append({
                    "case_id": cid,
                    "family": fam,
                    "functional_passed": False,
                    "timestamp_exact_passed": False,
                    "error": f"{type(exc).__name__}: {exc}",
                })
                dut._log.error(f"[RTL FAIL] {cid}: {exc}")

            if idx % 20 == 0 or idx == len(cases):
                dut._log.info(
                    f"[Live RTL] {idx}/{len(cases)} | func_pass={func_pass}, "
                    f"ts_exact={ts_exact_pass}, contract_anomalies={len(contract_anomalies)}"
                )

        by_fam_rtl: Dict[str, Dict[str, int]] = {}
        for r in results:
            f = by_fam_rtl.setdefault(r["family"], {"total": 0, "func_pass": 0, "ts_exact_pass": 0, "contract_anomalies": 0})
            f["total"] += 1
            if r.get("functional_passed"):
                f["func_pass"] += 1
            if r.get("timestamp_exact_passed"):
                f["ts_exact_pass"] += 1
            f["contract_anomalies"] += len(r.get("contract_anomalies", []))

        rtl_doc = {
            "wall_time_s": round(time.monotonic() - t0, 2),
            "total_live_rtl_runs": len(cases),
            "functional_passed": func_pass,
            "timestamp_exact_passed": ts_exact_pass,
            "rtl_pipeline_or_functional_mismatches_count": len(rtl_mismatches),
            "compiler_timing_contract_anomalies_count": len(contract_anomalies),
            "by_family": by_fam_rtl,
            "rtl_mismatches": rtl_mismatches,
            "compiler_timing_contract_anomalies": contract_anomalies,
            "cases": results,
        }
        out_path.write_text(json.dumps(rtl_doc, indent=2) + "\n", encoding="utf-8")


# =============================================================================
# Standalone Isolated Makefile Generator for /tmp/adv_math_02_sim/
# =============================================================================
def _run_live_rtl_isolated(selected_progs: List[AdvProgram]) -> Dict[str, Any]:
    SIM_WORK_DIR.mkdir(parents=True, exist_ok=True)
    manifest_path = SIM_WORK_DIR / "rtl_manifest.json"
    rtl_out_path = SIM_WORK_DIR / "rtl_results.json"
    if rtl_out_path.exists():
        rtl_out_path.unlink()

    manifest = {
        "rtl_cases": [
            {
                "case_id": p.case_id,
                "seed": p.seed,
                "family": p.family,
                "description": p.description,
                "source": p.source,
                "strict_rate_tol_pct": p.strict_rate_tol_pct,
                "tx_fifos": {str(k): v for k, v in p.tx_fifos.items()},
                "static_uio": {str(k): v for k, v in p.static_uio.items()},
                "static_ui": {str(k): v for k, v in p.static_ui.items()},
                "dynamic_ui_events": [list(e) for e in p.dynamic_ui_events],
                "params": p.params,
            }
            for p in selected_progs
        ]
    }
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    # Write isolated Makefile inside /tmp/adv_math_02_sim/ so v02/test/ is NEVER written to!
    mk_content = f"""SIM ?= icarus
TOPLEVEL_LANG ?= verilog
REPO_ROOT = {REPO_ROOT}
V01_SRC   = $(REPO_ROOT)/src
V02_RTL   = $(REPO_ROOT)/v02/rtl
SRAM_DIR  = $(REPO_ROOT)/test/sram_model

VERILOG_SOURCES += \\
\t$(SRAM_DIR)/RM_IHPSG13_1P_512x16_c2_bm_bist.v \\
\t$(SRAM_DIR)/RM_IHPSG13_1P_core_behavioral_bm_bist.v \\
\t$(V01_SRC)/braavos_host_spi.v \\
\t$(V01_SRC)/braavos_fifo.v \\
\t$(V01_SRC)/braavos_crc.v \\
\t$(V01_SRC)/braavos_byte_engine.v \\
\t$(V01_SRC)/sram_bb.v \\
\t$(V02_RTL)/braavos_v02_barrel_core.v \\
\t$(V02_RTL)/braavos_v02_pin_fe.v \\
\t$(V02_RTL)/braavos_v02_la_fuzzer.v \\
\t$(V02_RTL)/braavos_v02_dpll.v \\
\t$(V02_RTL)/ext1_pin_glitch_filter.v \\
\t$(V02_RTL)/ext2_thread_xbar_dma.v \\
\t$(V02_RTL)/ext3_tcam_auto_fuzzer.v \\
\t$(V02_RTL)/braavos_pair.v \\
\t$(V02_RTL)/braavos_v02_top.v \\
\t$(REPO_ROOT)/v02/test/tb_v02.v

COMPILE_ARGS += -g2005 -DFUNCTIONAL -DSIM -I$(V02_RTL)
SIM_BUILD = {SIM_WORK_DIR}/sim_build
RESULTS_XML = {SIM_WORK_DIR}/results.xml
TOPLEVEL = tb_v02
COCOTB_TEST_MODULES = adv_math_02_wheels_z3_500

include $(shell cocotb-config --makefiles)/Makefile.sim
"""
    (SIM_WORK_DIR / "Makefile").write_text(mk_content, encoding="utf-8")

    env = os.environ.copy()
    env["BRAAVOS_REPO_ROOT"] = str(REPO_ROOT)
    env["ADV_MATH_02_COCOTB"] = "1"
    env["ADV_MATH_02_RTL_MANIFEST"] = str(manifest_path)
    env["ADV_MATH_02_RTL_OUT"] = str(rtl_out_path)
    env["COCOTB_RESULTS_FILE"] = str(SIM_WORK_DIR / "results.xml")
    env["PYTHONPATH"] = os.pathsep.join(
        [
            str(REPO_ROOT / "v02" / "verif"),
            str(REPO_ROOT / "v02" / "compiler"),
            str(REPO_ROOT / "v02" / "sw"),
            str(REPO_ROOT / "v02" / "spec"),
            str(REPO_ROOT),
            env.get("PYTHONPATH", ""),
        ]
    )

    proc = subprocess.run(
        ["make", "-C", str(SIM_WORK_DIR)],
        env=env,
        text=True,
        capture_output=True,
    )
    if proc.returncode != 0 or not rtl_out_path.exists():
        raise RuntimeError(
            f"Live RTL cocotb failed (rc={proc.returncode}):\n"
            f"STDOUT:\n{proc.stdout[-2500:]}\nSTDERR:\n{proc.stderr[-2500:]}"
        )
    return json.loads(rtl_out_path.read_text(encoding="utf-8"))


# =============================================================================
# Bug / Finding Distiller
# =============================================================================
def distill_findings(
    z3_summary: Dict[str, Any],
    f5_summary: Dict[str, Any],
    rtl_doc: Optional[Dict[str, Any]],
    f2_rate_pad_rejects: Optional[List[Dict[str, Any]]] = None,
) -> List[Dict[str, Any]]:
    findings: List[Dict[str, Any]] = []

    if z3_summary["sat_threads"] > 0:
        findings.append({
            "finding_id": "ADV02-Z3-SAT",
            "category": "Z3_PEEPHOLE_TRANSLATION_VALIDATION_SAT",
            "severity": "HIGH",
            "count": z3_summary["sat_threads"],
            "sample_cases": [c["case_id"] for c in z3_summary["sat_counterexamples"][:5]],
        })

    if f5_summary["silent_offrate_leaks_count"] > 0:
        findings.append({
            "finding_id": "ADV02-F5-OFFRATE",
            "category": "SILENT_OFF_RATE_LEAK",
            "severity": "HIGH",
            "count": f5_summary["silent_offrate_leaks_count"],
            "sample_cases": f5_summary["silent_offrate_leaks"][:5],
        })

    if f2_rate_pad_rejects:
        findings.append({
            "finding_id": "BUG-14B-04",
            "category": "COMPILER_RATE_PAD_LOOP_SELF_OVERSHOOT_DMIN_LT_3_DIV_GT_0",
            "severity": "MEDIUM (Pass-3 vs Pass-4 Self-Overshoot on Asymmetric d_min < 3 Wheels)",
            "location": "v02/compiler/scheduler.py:2424-2455 (`needs_rate_pad_loop` on `div > 0` & `d_min < 3`)",
            "title": "`RepeatNode` rate-padding loop (`needs_rate_pad_loop`) on `d_min < 3, div > 0` ignores `if_killed_by_ex` (+1 slot per taken `jnz_x`/`jnz_y`), causing Pass-3 padding to overshoot the `at_rate` deadline and fail Pass-4 with TimingError",
            "affected_f2_cases_count": len(f2_rate_pad_rejects),
            "sample_evidence": f2_rate_pad_rejects[:5],
        })

    if rtl_doc is not None:
        anoms = rtl_doc.get("compiler_timing_contract_anomalies", [])
        div_gt0_dmin_lt3 = [a for a in anoms if a.get("kind") == "compiler_delay_timing_mismatch_on_fast_wheel" and a.get("div", 0) > 0]
        if div_gt0_dmin_lt3:
            findings.append({
                "finding_id": "BUG-14B-01",
                "category": "COMPILER_DELAY_OVERSHOOT_FAST_WHEEL_DIV_GT_0",
                "severity": "MEDIUM (Live RTL Confirmed)",
                "location": "v02/compiler/scheduler.py:_expand_timed_bundle (div > 0 -> _make_counter_delay)",
                "title": "`delay N ticks` (N >= 3) on `d_min < 3` fast wheels with `div > 0` ignores `if_killed_by_ex` (+1 slot per taken JNZ), overshooting delay width by +(N-2) slots on live silicon",
                "affected_rtl_cases_count": len(div_gt0_dmin_lt3),
                "sample_evidence": div_gt0_dmin_lt3[:4],
            })

        nonunif_flush = [a for a in anoms if a.get("kind") == "compiler_delay_timing_mismatch_on_nonuniform_fast_wheel"]
        if nonunif_flush:
            findings.append({
                "finding_id": "BUG-14B-02",
                "category": "COMPILER_DLY_FLUSH_MODEL_OVERCOUNT_NONUNIFORM_DMIN_LT_3",
                "severity": "MEDIUM (Live RTL Confirmed)",
                "location": "v02/compiler/scheduler.py:_expand_timed_bundle (`dly_flush_slots = ceil((3 - d_min)/d_min)`)",
                "title": "On asymmetric fast wheels (e.g. `[0,0,1]` gaps=[1,2] or `[0,1,0,2,3]` gaps=[2,3]), hardware pipeline flush count is phase-dependent `#{k in {c+1,c+2}: wheel[k%L]==tid}` (always 1 on `[0,0,1]`, 0 or 1 on `[0,1,0,2,3]`), whereas `_expand_timed_bundle` assumes worst-case `ceil((3-d_min)/d_min)` (2 on `[0,0,1]`), causing systematic `delay` undershoot",
                "affected_rtl_cases_count": len(nonunif_flush),
                "sample_evidence": nonunif_flush[:4],
            })

        rpt_dmin_steal = [a for a in anoms if a.get("kind") == "compiler_repeatnode_missing_dmin_dly_steal"]
        if rpt_dmin_steal:
            findings.append({
                "finding_id": "BUG-14B-03",
                "category": "COMPILER_REPEATNODE_MISSING_DMIN_ARG",
                "severity": "MEDIUM (Live RTL Confirmed)",
                "location": "v02/compiler/scheduler.py:2221 & 2421 (`_peephole_merge_adjacent(..., div=div, wheel_d=wheel_d)` missing `d_min=d_min`)",
                "title": "Inside `RepeatNode` (dynamic repeat and X/Y fallback loop), `_peephole_merge_adjacent()` is called without `d_min=d_min`; on asymmetric wheels with `d_min < 3` and `wheel_d >= 3` (e.g. `[0,1,0,2,3,2,3,2]`, `d_min=2, wheel_d=4`), timed pulses before branches erroneously decrement `dly -= 1`",
                "affected_rtl_cases_count": len(rpt_dmin_steal),
                "sample_evidence": rpt_dmin_steal[:4],
            })

        if rtl_doc.get("rtl_pipeline_or_functional_mismatches_count", 0) > 0:
            findings.append({
                "finding_id": "ADV02-RTL-MISMATCH",
                "category": "LIVE_RTL_MISMATCH",
                "severity": "HIGH",
                "count": rtl_doc["rtl_pipeline_or_functional_mismatches_count"],
                "sample_evidence": rtl_doc["rtl_mismatches"][:5],
            })

    return findings


# =============================================================================
# Main CLI Orchestrator
# =============================================================================
def main() -> int:
    parser = argparse.ArgumentParser(
        description="Track 14B: Fast/Uneven Wheel & Pipeline-Hazard Attack (500+ Deep Z3 + 100+ Live RTL)"
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=REPO_ROOT / "v02" / "verif" / "adv_math_02_wheels_z3_500_results.json",
    )
    parser.add_argument("--k-base", type=int, default=48, help="Minimum Z3 bounded unrolling depth K")
    parser.add_argument("--k-transformed", type=int, default=64, help="Deep Z3 K on peephole-transformed threads")
    parser.add_argument("--timeout-ms", type=int, default=20000, help="Per-entry Z3 solver timeout (ms)")
    parser.add_argument("--workers", type=int, default=4, help="Parallel Z3 workers (max 4)")
    parser.add_argument("--rtl-count", type=int, default=110, help="Number of nastiest compiled programs for live RTL")
    parser.add_argument("--skip-rtl", action="store_true")
    args = parser.parse_args()

    t_start = time.perf_counter()
    eff_workers = max(1, min(4, args.workers, os.cpu_count() or 1))
    print("=" * 92)
    print(
        f"BRAAVOS v0.3.3 Track 14B: Fast/Uneven Wheel & Pipeline-Hazard Attack "
        f"(Z3 {z3.get_version_string()}, K_min={args.k_base}, K_trans={args.k_transformed}, workers={eff_workers})"
    )
    print("=" * 92)

    progs = generate_all_540_programs()
    prog_by_id = {p.case_id: p for p in progs}
    print(f"[Gen] Generated {len(progs)} distinct adversarial .bproto programs across 5 hazard families.")

    # Phase 1: Parallel Compile + Deep Z3 + F5 Independent 3-Stage VLIW Check
    t_z3_0 = time.perf_counter()
    tasks = [(p, args.k_base, args.k_transformed, args.timeout_ms) for p in progs]
    raw_results: List[Dict[str, Any]] = []
    if eff_workers > 1:
        with ProcessPoolExecutor(max_workers=eff_workers) as pool:
            for done_i, r_item in enumerate(pool.map(_worker_compile_and_z3, tasks), 1):
                raw_results.append(r_item)
                if done_i % 60 == 0 or done_i == len(tasks):
                    print(
                        f"  [Z3 Progress] {done_i}/{len(tasks)} programs ({time.perf_counter() - t_z3_0:.1f}s elapsed)",
                        flush=True,
                    )
    else:
        for done_i, t in enumerate(tasks, 1):
            raw_results.append(_worker_compile_and_z3(t))
            if done_i % 60 == 0 or done_i == len(tasks):
                print(
                    f"  [Z3 Progress] {done_i}/{len(tasks)} programs ({time.perf_counter() - t_z3_0:.1f}s elapsed)",
                    flush=True,
                )
    z3_wall_s = round(time.perf_counter() - t_z3_0, 2)

    by_family: Dict[str, Dict[str, Any]] = {}
    compiled_progs: List[AdvProgram] = []
    score_by_id: Dict[str, Tuple[int, int, int]] = {}
    compile_errors: List[Dict[str, Any]] = []
    sat_counterexamples: List[Dict[str, Any]] = []
    unknown_cases: List[Dict[str, Any]] = []
    f5_silent_offrate: List[Dict[str, Any]] = []
    f5_false_rejects: List[Dict[str, Any]] = []
    f2_rate_pad_rejects: List[Dict[str, Any]] = []

    tot_compiled = 0
    tot_rejected_timing = 0
    tot_compile_err = 0
    tot_threads = 0
    tot_transformed = 0
    tot_k48 = 0
    tot_k64 = 0
    tot_unsat = 0
    tot_timed_unsat = 0
    tot_sat = 0
    tot_unknown = 0
    tot_z3_ms = 0.0
    max_z3_ms = 0.0
    slowest_thread = ""

    for rec in raw_results:
        fam = by_family.setdefault(
            rec["family"],
            {
                "programs_generated": 0,
                "compiled_ok": 0,
                "rejected_timing_error": 0,
                "compile_errors": 0,
                "threads_proved": 0,
                "transformed_threads": 0,
                "k48_threads": 0,
                "k64_threads": 0,
                "unsat_threads": 0,
                "timed_exact_unsat_threads": 0,
                "sat_threads": 0,
                "unknown_threads": 0,
                "z3_solve_ms": 0.0,
            },
        )
        fam["programs_generated"] += 1
        st = rec["status"]
        if st == "REJECTED_TIMING_ERROR":
            tot_rejected_timing += 1
            fam["rejected_timing_error"] += 1
            if rec["family"] == "F5_razor_edge_quantization" and rec.get("theoretical_feasible") is not None:
                f5_false_rejects.append({
                    "case_id": rec["case_id"],
                    "error": rec["error"],
                    "theoretical_feasible": rec["theoretical_feasible"],
                })
            elif rec["family"] == "F2_asymmetric_L5_to_L8":
                p_obj = prog_by_id[rec["case_id"]]
                f2_rate_pad_rejects.append({
                    "case_id": rec["case_id"],
                    "wheel": p_obj.params.get("wheel"),
                    "div0": p_obj.params.get("div0"),
                    "d_min0": p_obj.params.get("d_min0"),
                    "error": rec["error"],
                })
            continue
        if st == "COMPILE_ERROR":
            tot_compile_err += 1
            fam["compile_errors"] += 1
            compile_errors.append(rec)
            continue

        tot_compiled += 1
        fam["compiled_ok"] += 1
        p_obj = prog_by_id[rec["case_id"]]
        compiled_progs.append(p_obj)
        if rec.get("silent_offrate"):
            f5_silent_offrate.extend(rec["silent_offrate"])

        # Priority score for selecting nastiest RTL candidates
        has_dmin_lt3 = any(tr["cfg"]["d_min"] < 3 for tr in rec["threads"])
        has_asym_L58 = len(rec["wheel"]) >= 5
        score_by_id[rec["case_id"]] = (
            rec["sat_count"] * 100 + (20 if has_dmin_lt3 else 0) + (15 if has_asym_L58 else 0),
            rec["peephole_score"],
            p_obj.seed,
        )

        for tr in rec["threads"]:
            tot_threads += 1
            fam["threads_proved"] += 1
            ms = tr["solve_ms"]
            tot_z3_ms += ms
            fam["z3_solve_ms"] = round(fam["z3_solve_ms"] + ms, 2)
            if ms > max_z3_ms:
                max_z3_ms = ms
                slowest_thread = f"{rec['case_id']}:T{tr['tid']}({tr['thread']})"
            if tr["transformed"]:
                tot_transformed += 1
                fam["transformed_threads"] += 1
            if tr["k_steps_bound"] >= args.k_transformed:
                tot_k64 += 1
                fam["k64_threads"] += 1
            else:
                tot_k48 += 1
                fam["k48_threads"] += 1

            v = tr["verdict"]
            if v == "UNSAT":
                tot_unsat += 1
                fam["unsat_threads"] += 1
                if tr["theorem2_timed_ref_vs_opt"] == "UNSAT":
                    tot_timed_unsat += 1
                    fam["timed_exact_unsat_threads"] += 1
            elif v == "SAT":
                tot_sat += 1
                fam["sat_threads"] += 1
                sat_counterexamples.append({
                    "case_id": rec["case_id"],
                    "family": rec["family"],
                    "tid": tr["tid"],
                    "thread": tr["thread"],
                    "wheel": tr["wheel"],
                    "cfg": tr["cfg"],
                    "k_steps": tr["k_steps_bound"],
                    "theorem1_func": tr["theorem1_func_raw_vs_opt"],
                    "theorem2_timed": tr["theorem2_timed_ref_vs_opt"],
                    "counterexample": tr["counterexample"],
                    "source": p_obj.source,
                })
            else:
                tot_unknown += 1
                fam["unknown_threads"] += 1
                unknown_cases.append({
                    "case_id": rec["case_id"],
                    "family": rec["family"],
                    "tid": tr["tid"],
                    "thread": tr["thread"],
                    "wheel": tr["wheel"],
                    "k_steps": tr["k_steps_bound"],
                    "solve_ms": tr["solve_ms"],
                })

    print(
        f"\n[Phase 1: Deep Z3 QF_BV] Programs: generated={len(progs)}, compiled={tot_compiled}, "
        f"rejected_timing={tot_rejected_timing}, compile_err={tot_compile_err}"
    )
    print(
        f"  Threads proved: {tot_threads} (transformed/K={args.k_transformed}: {tot_transformed}/{tot_k64}, "
        f"K={args.k_base}: {tot_k48})"
    )
    print(
        f"  Verdicts: UNSAT={tot_unsat}/{tot_threads} (timed_exact={tot_timed_unsat}), "
        f"SAT={tot_sat}, UNKNOWN={tot_unknown} | Z3={tot_z3_ms/1000:.1f}s cpu, wall={z3_wall_s}s"
    )
    for fname, fd in sorted(by_family.items()):
        print(
            f"    {fname:<32s}: comp={fd['compiled_ok']}/{fd['programs_generated']} "
            f"rej={fd['rejected_timing_error']} thr={fd['threads_proved']} "
            f"trans(K64)={fd['transformed_threads']} UNSAT={fd['unsat_threads']} "
            f"SAT={fd['sat_threads']} UNK={fd['unknown_threads']}"
        )
    print(
        f"  [F5 Quantization] silent_offrate_leaks={len(f5_silent_offrate)}, "
        f"false_reject_suboptimal={len(f5_false_rejects)}"
    )

    z3_summary = {
        "k_base": args.k_base,
        "k_transformed": args.k_transformed,
        "timeout_ms": args.timeout_ms,
        "workers": eff_workers,
        "wall_seconds": z3_wall_s,
        "total_programs_generated": len(progs),
        "compiled_programs": tot_compiled,
        "rejected_timing_programs": tot_rejected_timing,
        "unexpected_compile_errors_count": tot_compile_err,
        "unexpected_compile_errors": compile_errors,
        "total_threads_proved": tot_threads,
        "transformed_threads": tot_transformed,
        "k48_threads": tot_k48,
        "k64_threads": tot_k64,
        "unsat_threads": tot_unsat,
        "timed_exact_unsat_threads": tot_timed_unsat,
        "sat_threads": tot_sat,
        "unknown_threads": tot_unknown,
        "total_z3_solve_ms": round(tot_z3_ms, 2),
        "avg_z3_solve_ms_per_thread": round(tot_z3_ms / max(1, tot_threads), 2),
        "max_z3_solve_ms": round(max_z3_ms, 2),
        "slowest_thread": slowest_thread,
        "by_family": by_family,
        "sat_counterexamples": sat_counterexamples,
        "unknown_cases": unknown_cases,
    }

    f5_fam = by_family.get("F5_razor_edge_quantization", {})
    f5_summary = {
        "total_programs": f5_fam.get("programs_generated", 0),
        "compiled_ok": f5_fam.get("compiled_ok", 0),
        "rejected_timing_error": f5_fam.get("rejected_timing_error", 0),
        "silent_offrate_leaks_count": len(f5_silent_offrate),
        "silent_offrate_leaks": f5_silent_offrate,
        "false_reject_suboptimal_count": len(f5_false_rejects),
        "false_reject_suboptimal": f5_false_rejects,
    }

    # Select >= 100 (110) nastiest compiled programs spanning ALL 5 families for Live RTL!
    rtl_doc: Optional[Dict[str, Any]] = None
    if not args.skip_rtl:
        selected_rtl: List[AdvProgram] = []
        fams_ordered = sorted(by_family.keys())
        per_fam_quota = max(20, args.rtl_count // len(fams_ordered))
        for fname in fams_ordered:
            cands = [p for p in compiled_progs if p.family == fname and p.rtl_eligible]
            # Sort for diversity across variants & highest hazard score (d_min < 3, L=5..8, peephole score)
            cands.sort(
                key=lambda p: (
                    score_by_id.get(p.case_id, (0, 0, 0))[0],
                    score_by_id.get(p.case_id, (0, 0, 0))[1],
                    p.seed % 11,
                ),
                reverse=True,
            )
            # Round-robin across variant buckets (then diverse wheels/divs inside each variant!)
            # so EVERY hazard sub-family (e.g. F1 var=0 div>0 & [0,0,1], F2 var=1 L=8, etc.) is guaranteed coverage!
            buckets: Dict[Any, List[AdvProgram]] = {}
            for c in cands:
                bk = (c.params.get("variant"), c.params.get("div", c.params.get("div0", 0)) > 0)
                buckets.setdefault(bk, []).append(c)
            picked: List[AdvProgram] = []
            b_keys = sorted(buckets.keys(), key=lambda x: (str(x[0]), x[1]))
            while len(picked) < per_fam_quota and any(buckets.values()):
                for bk in b_keys:
                    if buckets[bk] and len(picked) < per_fam_quota:
                        picked.append(buckets[bk].pop(0))
            selected_rtl.extend(picked)

        chosen_ids = {p.case_id for p in selected_rtl}
        if len(selected_rtl) < args.rtl_count:
            rest = [p for p in compiled_progs if p.case_id not in chosen_ids and p.rtl_eligible]
            rest.sort(key=lambda p: score_by_id.get(p.case_id, (0, 0, 0)), reverse=True)
            selected_rtl.extend(rest[: args.rtl_count - len(selected_rtl)])

        print(
            f"\n[Phase 2: Live v0.3.3 RTL] Running single-build iverilog + cocotb in {SIM_WORK_DIR} "
            f"on {len(selected_rtl)} nastiest compiled programs spanning all 5 families..."
        )
        rtl_doc = _run_live_rtl_isolated(selected_rtl)
        print(
            f"  Live RTL Complete ({rtl_doc['wall_time_s']}s): "
            f"functional={rtl_doc['functional_passed']}/{rtl_doc['total_live_rtl_runs']} PASS, "
            f"cycle_exact_timestamps={rtl_doc['timestamp_exact_passed']}/{rtl_doc['total_live_rtl_runs']} PASS, "
            f"rtl_mismatches={rtl_doc['rtl_pipeline_or_functional_mismatches_count']}, "
            f"compiler_timing_contract_anomalies={rtl_doc['compiler_timing_contract_anomalies_count']}"
        )
        for fname, fd in sorted(rtl_doc["by_family"].items()):
            print(
                f"    {fname:<32s}: func={fd['func_pass']}/{fd['total']} "
                f"ts_exact={fd['ts_exact_pass']}/{fd['total']} "
                f"contract_anomalies={fd['contract_anomalies']}"
            )

    findings = distill_findings(z3_summary, f5_summary, rtl_doc, f2_rate_pad_rejects=f2_rate_pad_rejects)
    total_wall_s = round(time.perf_counter() - t_start, 2)

    final_report = {
        "campaign": "Track 14B: BRAAVOS v0.3.3 Fast/Uneven Wheel & Pipeline-Hazard Attack (500+ Deep Z3 + 100+ Live RTL)",
        "z3_version": z3.get_version_string(),
        "logic": "QF_BV",
        "total_wall_seconds": total_wall_s,
        "z3_timed_translation_validation": z3_summary,
        "f5_quantization_audit": f5_summary,
        "live_rtl_v033_verification": rtl_doc,
        "discovered_findings_count": len(findings),
        "discovered_findings": findings,
    }

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(final_report, indent=2) + "\n", encoding="utf-8")

    print("\n" + "=" * 92)
    print(f"Track 14B finished in {total_wall_s}s. Report saved to {args.out}")
    print(f"Discovered findings: {len(findings)}")
    for f in findings:
        print(f"  * {f['finding_id']} [{f['severity']}]: {f.get('title', f['category'])}")
    print("=" * 92)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
