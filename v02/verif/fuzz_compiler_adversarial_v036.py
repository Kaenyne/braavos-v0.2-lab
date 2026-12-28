"""BRAAVOS v0.3.6 Aggressive Compiler CFG/OE/Hi-Z & Non-Uniform Wheel Adversarial Fuzzer.

Two adversarial fuzzing axes targeting the 5-pass VLIW compiler and static timing verifier:

  Axis 1 — Multi-Pin CFG / OE / Hi-Z / Side-Set / Forward-Join Differential Fuzzer:
    - Generates >= 560 randomized legal `.bproto` programs mixing 2..4 pins across
      push_pull, open_drain, bidir, init=hiz/0/1/default, differential pairs,
      drive, toggle, release, drive_diff, drive_se0, idle_diff, enable_oe, tristate,
      delay, static/dynamic repeat loops, conditional if/else diamonds with forward joins
      (including asymmetric OE/Hi-Z/staged-out arms), do..while backedges, wait, and arb_check.
    - Runs uncollapsed cycle-by-cycle `(out, oe)` pin-sequence verification comparing
      `v02/compiler/ref_interp.py` semantics against an independent RTL-faithful bit-accurate
      32-bit VLIW barrel-core simulator (`BarrelCoreSim`), checking:
        * Exact per-pin observable transition order (never collapsing Z or staged levels)
        * Zero open-drain push-pull 1 violations (`!(oe & out)`) on every cycle
        * Zero unintended early OE=1 on init=hiz / bidir / tristated pins across all 4 lanes
        * Zero lost staged drive values across forward branch joins or loop backedges
        * Zero collateral tristate (`OE_ALL_HIZ`) on unrelated active pins
    - Runs >= 48 gnarliest compiled programs LIVE on frozen v0.3.3 RTL (`iverilog` + `cocotb`)
      and checks exact cycle-for-cycle `(uio_out, uio_oe)` agreement.

  Axis 2 — Non-Uniform Wheel & `div` Timing Boundary Fuzzer:
    - Generates >= 1,120 randomized timing configurations across arbitrary non-uniform
      wheels L=1..8 (including ugly gap patterns [1,5], [1,1,6], [1,2,5], [1,3,4],
      [2,4], [2,2,3], [1,1,1,5], [3,2,2], [1,7]), div=0..16, dly=0..7, FLOW_RPT
      (body_len=1..4, count=1..10), oversample=1..8, strict_rate_tol_pct on/off,
      and multi-block loops & branches.
    - Measures exact cycle spacing across ALL L wheel start phases using `BarrelCoreSim`
      (modeling exact `if_killed_by_ex`, `ex_dly_flush`, `ex_rpt_1inst_flush`, `div`
      tick counter, and `wheel_idx` wrap per `braavos_v02_barrel_core.v`).
    - Strictly checks BOTH timing-verifier bounds:
        * `actual_max <= timing_verifier.worst_case_cycles`
        * `actual_min >= timing_verifier.min_path_cycles`
    - Runs >= 48 tightest/ugliest compiled configs LIVE on frozen v0.3.3 RTL (`iverilog` + `cocotb`)
      to confirm exact clock-for-clock (`+-0` clks) agreement.

Runnable via `python3 v02/verif/fuzz_compiler_adversarial_v036.py` and `pytest`.
Saves structured results + minimal `.bproto` reproducers to:
    `v02/verif/results/fuzz_compiler_adversarial_v036.json`
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Deque, Dict, List, Optional, Sequence, Set, Tuple

_VERIF_DIR = Path(__file__).resolve().parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"

for _p in (str(_REPO_ROOT), str(_VERIF_DIR), str(_SW_DIR), str(_SPEC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    CompilerError,
    compile_protocol,
    parse_bproto,
)
from v02.compiler.ref_interp import interpret_protocol  # noqa: E402
from v02.compiler.scheduler import wheel_gap_stats  # noqa: E402

RESULTS_DIR = _VERIF_DIR / "results"
RESULTS_JSON = RESULTS_DIR / "fuzz_compiler_adversarial_v036.json"
CLOCK_HZ = 60_000_000.0

# =============================================================================
# Independent RTL-Faithful Bit-Accurate VLIW Barrel-Core Simulator
# (Directly executes 32-bit VLIW words per v02/rtl/braavos_v02_barrel_core.v)
# =============================================================================
TX_NOP = 0
TX_TSR = 1
TX_TSR_PEEK = 2
TX_TSR_INV = 3
TX_DIFF_PEEK = 4
TX_DIFF_SHIFT = 5
TX_C0 = 6
TX_C1 = 7
TX_TOG = 8
TX_SE0 = 9
TX_DIFF_J = 10
TX_DIFF_K = 11
TX_PULL = 12
TX_L2_0 = 13
TX_L2_1 = 14
TX_IDLE_DIFF = 15

RX_NOP = 0
RX_SAMP_L0 = 1
RX_SAMP_L2 = 2
RX_SAMP_DIFF = 3
RX_PUSH = 4
RX_SAMP_L0_INV = 5
RX_CLR = 6
RX_ARB_CHK = 7

OE_KEEP = 0
OE_L0_DRV = 1
OE_L0_HIZ = 2
OE_DIFF_DRV = 3
OE_DIFF_HIZ = 4
OE_L1_DRV = 5
OE_L1_HIZ = 6
OE_ALL_HIZ = 7

SS_NONE = 0
SS_L1_0 = 1
SS_L1_1 = 2
SS_L1_TOG = 3
SS_L3_0 = 4
SS_L3_1 = 5
SS_L1_HIZ = 6
SS_L1_OD0 = 7

FLOW_NEXT = 0
FLOW_JMP = 1
FLOW_JNZ_X = 2
FLOW_JNZ_Y = 3
FLOW_JPIN = 4
FLOW_JFLAG = 5
FLOW_RPT = 6
FLOW_WAIT = 7
FLOW_SET_X = 8
FLOW_SET_Y = 9
FLOW_IRQ = 10
FLOW_PULL_WAIT = 11
FLOW_HALT = 12
FLOW_WAIT_60 = 13
FLOW_WAIT_DPLL = 14
FLOW_EVT = 15

JF_EOF = 0
JF_NOT_EOF = 1
JF_ARB = 2
JF_TX_EMPTY = 3
JF_TX_NEMPTY = 4
JF_TSR_HAS = 5
JF_DIFF_IDLE = 6
JF_CLC_HIT = 7

WM_PIN_0 = 0
WM_PIN_1 = 1
WM_DIFF_ACT = 2
WM_TX_NEMPTY = 3
WM_CLC = 4
WM_EDGE_RISE = 5
WM_EDGE_FALL = 6
WM_DIFF_IDLE = 7


@dataclass
class CommitRecord:
    cycle: int
    tid: int
    pc: int
    word32: int
    t_out_after: int
    t_oe_after: int
    uio_out_after: int
    uio_oe_after: int


@dataclass
class SimResult:
    halted: Dict[int, bool]
    timed_out: bool
    cycles_run: int
    uio_out_trace: List[int]
    uio_oe_trace: List[int]
    commits: List[CommitRecord]
    od_violations: int
    flag_arb: Dict[int, bool]
    flag_eof: Dict[int, bool]
    rx_fifos: Dict[int, List[int]]


def _decode_word32(w: int) -> Tuple[int, int, int, int, int, int, int, int]:
    tx = (w >> 28) & 0xF
    rx = (w >> 25) & 0x7
    oe = (w >> 22) & 0x7
    ss = (w >> 19) & 0x7
    crc = (w >> 17) & 0x3
    flow = (w >> 13) & 0xF
    dly = (w >> 10) & 0x7
    imm = w & 0x3FF
    return tx, rx, oe, ss, crc, flow, dly, imm


def simulate_compiled_rtl_exact(
    cp: CompiledProtocol,
    *,
    init_wheel_idx: int = 0,
    static_ui: Optional[Dict[int, int]] = None,
    static_uio_ext_oe: int = 0,
    static_uio_ext_val: int = 0,
    static_uio_ext_low: int = 0,
    tx_fifos: Optional[Dict[int, Sequence[int]]] = None,
    od_uio_mask: int = 0,
    max_cycles: int = 12000,
    start_tids: Optional[Sequence[int]] = None,
) -> SimResult:
    """Bit-accurate, cycle-accurate simulator of `braavos_v02_barrel_core.v` + `braavos_v02_pin_fe.v`."""
    wheel = list(cp.wheel)
    wheel_len = len(wheel)
    assert 1 <= wheel_len <= 8
    wheel_len_m1 = wheel_len - 1
    wheel_idx = init_wheel_idx % wheel_len

    code: List[List[int]] = [[0] * 128 for _ in range(4)]
    t_div = [0] * 4
    t_div_cnt = [0] * 4
    t_shift = [0x077] * 4
    t_lanecfg = [0] * 4
    t_lanein0 = [0] * 4
    t_lanein1 = [0] * 4
    t_start_pc = [0] * 4
    t_pc = [0] * 4
    t_tsr = [0] * 4
    t_rsr = [0] * 4
    t_tx_cnt = [0] * 4
    t_rx_cnt = [0] * 4
    t_x = [0] * 4
    t_y = [0] * 4
    t_out = [0] * 4
    t_oe = [0] * 4
    t_dly_slots = [0] * 4
    t_wait60 = [0] * 4
    t_wait60_armed = [False] * 4
    t_rpt_start = [0] * 4
    t_rpt_end = [0] * 4
    t_rpt_cnt = [0] * 4
    t_rpt_cnt_arch = [0] * 4
    t_rpt_en = [False] * 4
    t_rpt_en_arch = [False] * 4
    t_prev_in = [0] * 4
    t_edge_rise = [0] * 4
    t_edge_fall = [0] * 4
    t_running = [False] * 4
    t_halted = [False] * 4
    t_flag_eof = [False] * 4
    t_flag_arb = [False] * 4
    t_wake_pend = [False] * 4

    tx_q: List[Deque[int]] = [deque() for _ in range(4)]
    rx_q: List[List[int]] = [[] for _ in range(4)]

    for tid, tb in cp.threads.items():
        for i, w in enumerate(tb.words32[:128]):
            code[tid][i] = w & 0xFFFFFFFF
        t_div[tid] = tb.div & 0xFFFF
        t_shift[tid] = tb.shift & 0x7FF
        t_lanecfg[tid] = tb.lanecfg & 0xFFFF
        t_lanein0[tid] = (((tb.lanein0 >> 8) & 0x1F) << 5) | (tb.lanein0 & 0x1F)
        t_lanein1[tid] = (((tb.lanein1 >> 8) & 0x1F) << 5) | (tb.lanein1 & 0x1F)
        t_start_pc[tid] = tb.start_pc & 0x7F
        t_out[tid] = (tb.lanecfg >> 4) & 0xF
        t_oe[tid] = (tb.lanecfg >> 8) & 0xF

    if tx_fifos:
        for tid, words in tx_fifos.items():
            for w in words:
                tx_q[tid].append(int(w) & 0xFFFF)

    pinsel_en = [0] * 14
    pinsel_tid = [0] * 14
    pinsel_lane = [0] * 14
    for pin_idx, en, tid, lane in cp.pinsel:
        if 0 <= pin_idx < 14:
            pinsel_en[pin_idx] = en & 1
            pinsel_tid[pin_idx] = tid & 3
            pinsel_lane[pin_idx] = lane & 3

    def _compute_pins() -> Tuple[int, int, int, int, int]:
        lo_flat = 0
        loe_flat = 0
        for gf in range(4):
            od_m = t_lanecfg[gf] & 0xF
            l_out = t_out[gf] & (~od_m & 0xF)
            l_oe = (od_m & (t_oe[gf] & (~t_out[gf] & 0xF))) | ((~od_m & 0xF) & t_oe[gf])
            lo_flat |= (l_out & 0xF) << (gf * 4)
            loe_flat |= (l_oe & 0xF) << (gf * 4)
        u_out = 0
        u_oe = 0
        for gp in range(8):
            if pinsel_en[gp]:
                idx4 = (pinsel_tid[gp] << 2) | pinsel_lane[gp]
                if (lo_flat >> idx4) & 1:
                    u_out |= 1 << gp
                if (loe_flat >> idx4) & 1:
                    u_oe |= 1 << gp
        uo_p = 0
        for gp in range(8, 14):
            bidx = gp - 8
            if pinsel_en[gp]:
                idx4 = (pinsel_tid[gp] << 2) | pinsel_lane[gp]
                xb_out = (lo_flat >> idx4) & 1
                xb_oe = (loe_flat >> idx4) & 1
                val = xb_out if xb_oe else 1
                if val:
                    uo_p |= 1 << bidx
        return lo_flat, loe_flat, u_out, u_oe, uo_p

    ui_val = 0
    if static_ui:
        for idx, v in static_ui.items():
            if 0 <= idx <= 4 and (v & 1):
                ui_val |= 1 << idx
    ui_s1 = ui_val
    ui_s2 = ui_val

    _, _, init_u_out, init_u_oe, init_uo_p = _compute_pins()
    chip_drv0 = (init_u_oe & init_u_out) | ((~init_u_oe) & 0xFF)
    ext_drv0 = (static_uio_ext_oe & static_uio_ext_val) | (
        ((~static_uio_ext_oe) & 0xFF) & ((~static_uio_ext_low) & 0xFF)
    )
    uio_in0 = chip_drv0 & ext_drv0
    uio_s1 = uio_in0
    uio_s2 = uio_in0
    uo_obs_r = init_uo_p

    active_tids = list(start_tids) if start_tids is not None else sorted(cp.threads.keys())
    for tid in active_tids:
        t_running[tid] = True
        t_halted[tid] = False
        t_pc[tid] = t_start_pc[tid]
        t_div_cnt[tid] = 0
        t_dly_slots[tid] = 0
        t_out[tid] = (t_lanecfg[tid] >> 4) & 0xF
        t_oe[tid] = (t_lanecfg[tid] >> 8) & 0xF

    id_valid = False
    id_tid = 0
    id_pc = 0
    id_ir = 0

    ex_valid = False
    ex_tid = 0
    ex_pc = 0
    ex_ir = 0

    uio_out_trace: List[int] = []
    uio_oe_trace: List[int] = []
    commits: List[CommitRecord] = []
    od_violations = 0
    timed_out = False

    _, _, cur_u_out, cur_u_oe, _ = _compute_pins()
    uio_out_trace.append(cur_u_out)
    uio_oe_trace.append(cur_u_oe)
    if (cur_u_oe & cur_u_out & od_uio_mask) != 0:
        od_violations += 1

    src_vec0 = ((ui_s2 & 0x1F) << 16) | ((uo_obs_r & 0x3F) << 8) | (uio_s2 & 0xFF)
    for tid in range(4):
        l_in = 0
        sels = [
            t_lanein0[tid] & 0x1F,
            (t_lanein0[tid] >> 5) & 0x1F,
            t_lanein1[tid] & 0x1F,
            (t_lanein1[tid] >> 5) & 0x1F,
        ]
        for ln, sel in enumerate(sels):
            if (src_vec0 >> sel) & 1:
                l_in |= 1 << ln
        t_prev_in[tid] = l_in

    cyc = 0
    while cyc < max_cycles:
        if all(t_halted[t] for t in active_tids) and not id_valid and not ex_valid:
            break

        _, _, cur_u_out, cur_u_oe, cur_uo_p = _compute_pins()
        chip_drv = (cur_u_oe & cur_u_out) | ((~cur_u_oe) & 0xFF)
        ext_drv = (static_uio_ext_oe & static_uio_ext_val) | (
            ((~static_uio_ext_oe) & 0xFF) & ((~static_uio_ext_low) & 0xFF)
        )
        cur_uio_in = chip_drv & ext_drv

        src_vec = ((ui_s2 & 0x1F) << 16) | ((uo_obs_r & 0x3F) << 8) | (uio_s2 & 0xFF)

        lane_in = [0] * 4
        for tid in range(4):
            sels = [
                t_lanein0[tid] & 0x1F,
                (t_lanein0[tid] >> 5) & 0x1F,
                t_lanein1[tid] & 0x1F,
                (t_lanein1[tid] >> 5) & 0x1F,
            ]
            lv = 0
            for ln, sel in enumerate(sels):
                if (src_vec >> sel) & 1:
                    lv |= 1 << ln
            lane_in[tid] = lv

        if_tid = wheel[wheel_idx]
        if_slot_valid = 0 <= if_tid < 4

        ex_tx, ex_rx, ex_oe, ex_ss, ex_crc, ex_flow, ex_dly, ex_imm = _decode_word32(ex_ir)
        ex_active = ex_valid and t_running[ex_tid]

        ex_lin = lane_in[ex_tid]
        ex_shift_cfg = t_shift[ex_tid]
        ex_tx_bm1 = ex_shift_cfg & 0xF
        ex_rx_bm1 = (ex_shift_cfg >> 4) & 0xF
        ex_lsb = bool((ex_shift_cfg >> 8) & 1)
        ex_autopull = bool((ex_shift_cfg >> 9) & 1)
        ex_autopush = bool((ex_shift_cfg >> 10) & 1)

        ex_tsr_cur = t_tsr[ex_tid]
        ex_rsr_cur = t_rsr[ex_tid]
        ex_txc_cur = t_tx_cnt[ex_tid]
        ex_rxc_cur = t_rx_cnt[ex_tid]
        ex_x_cur = t_x[ex_tid]
        ex_y_cur = t_y[ex_tid]
        ex_out_cur = t_out[ex_tid]
        ex_oe_cur = t_oe[ex_tid]
        ex_txf_emp = len(tx_q[ex_tid]) == 0
        ex_txf_hd = tx_q[ex_tid][0] if not ex_txf_emp else 0
        ex_erise = t_edge_rise[ex_tid]
        ex_efall = t_edge_fall[ex_tid]
        ex_wait60_cur = t_wait60[ex_tid]

        ex_tsr_bit = (ex_tsr_cur & 1) if ex_lsb else ((ex_tsr_cur >> ex_tx_bm1) & 1)

        wm = (ex_imm >> 7) & 0x7
        if wm == WM_PIN_0:
            wait_met = ((ex_lin >> (ex_imm & 3)) & 1) == 0
        elif wm == WM_PIN_1:
            wait_met = ((ex_lin >> (ex_imm & 3)) & 1) == 1
        elif wm == WM_DIFF_ACT:
            wait_met = ((ex_lin >> 2) & 1) != ((ex_lin >> 3) & 1)
        elif wm == WM_TX_NEMPTY:
            wait_met = not ex_txf_emp
        elif wm == WM_CLC:
            wait_met = False
        elif wm == WM_EDGE_RISE:
            wait_met = bool((ex_erise >> (ex_imm & 3)) & 1)
        elif wm == WM_EDGE_FALL:
            wait_met = bool((ex_efall >> (ex_imm & 3)) & 1)
        else:
            wait_met = ((ex_lin >> 2) & 1) == ((ex_lin >> 3) & 1)

        ex_stall = False
        ex_start_wait60 = False
        ex_clr_wait60 = False
        if ex_active:
            if ex_flow == FLOW_WAIT and not wait_met:
                ex_stall = True
            elif ex_flow == FLOW_PULL_WAIT and ex_txf_emp:
                ex_stall = True
            elif ex_flow == FLOW_WAIT_60:
                if not t_wait60_armed[ex_tid]:
                    if ex_imm != 0:
                        ex_stall = True
                        ex_start_wait60 = True
                elif ex_wait60_cur != 0:
                    ex_stall = True
                else:
                    ex_clr_wait60 = True
            elif ex_flow == FLOW_EVT and ((ex_imm >> 9) & 1) and not t_wake_pend[ex_tid]:
                ex_stall = True

        ex_commit = ex_active and not ex_stall

        next_out = ex_out_cur
        next_oe = ex_oe_cur
        next_tsr = ex_tsr_cur
        next_txc = ex_txc_cur
        do_tx_pop = False

        tsr_shifted = (ex_tsr_cur >> 1) if ex_lsb else ((ex_tsr_cur << 1) & 0xFFFF)
        txc_dec = (ex_txc_cur - 1) if ex_txc_cur != 0 else 0

        if ex_oe == OE_L0_DRV:
            next_oe |= 0x1
        elif ex_oe == OE_L0_HIZ:
            next_oe &= ~0x1
        elif ex_oe == OE_DIFF_DRV:
            next_oe |= 0x3
        elif ex_oe == OE_DIFF_HIZ:
            next_oe &= ~0x3
        elif ex_oe == OE_L1_DRV:
            next_oe |= 0x2
        elif ex_oe == OE_L1_HIZ:
            next_oe &= ~0x2
        elif ex_oe == OE_ALL_HIZ:
            next_oe = 0

        if ex_tx == TX_TSR:
            next_out = (next_out & ~0x1) | ex_tsr_bit
            if txc_dec == 0 and ex_autopull and not ex_txf_emp:
                next_tsr = ex_txf_hd
                next_txc = ex_tx_bm1 + 1
                do_tx_pop = True
            else:
                next_tsr = tsr_shifted
                next_txc = txc_dec
        elif ex_tx == TX_TSR_PEEK:
            next_out = (next_out & ~0x1) | ex_tsr_bit
        elif ex_tx == TX_TSR_INV:
            next_out = (next_out & ~0x1) | (1 ^ ex_tsr_bit)
            if txc_dec == 0 and ex_autopull and not ex_txf_emp:
                next_tsr = ex_txf_hd
                next_txc = ex_tx_bm1 + 1
                do_tx_pop = True
            else:
                next_tsr = tsr_shifted
                next_txc = txc_dec
        elif ex_tx == TX_DIFF_PEEK:
            next_out = (next_out & ~0x3) | ((ex_tsr_bit << 1) | (1 ^ ex_tsr_bit))
        elif ex_tx == TX_DIFF_SHIFT:
            next_out = (next_out & ~0x3) | (((1 ^ ex_tsr_bit) << 1) | ex_tsr_bit)
            if txc_dec == 0 and ex_autopull and not ex_txf_emp:
                next_tsr = ex_txf_hd
                next_txc = ex_tx_bm1 + 1
                do_tx_pop = True
            else:
                next_tsr = tsr_shifted
                next_txc = txc_dec
        elif ex_tx == TX_C0:
            next_out &= ~0x1
        elif ex_tx == TX_C1:
            next_out |= 0x1
        elif ex_tx == TX_TOG:
            next_out = (next_out & ~0x1) | (1 ^ (ex_out_cur & 1))
        elif ex_tx == TX_SE0:
            next_out &= ~0x3
        elif ex_tx == TX_DIFF_J:
            next_out = (next_out & ~0x3) | 0x1
        elif ex_tx == TX_DIFF_K:
            next_out = (next_out & ~0x3) | 0x2
        elif ex_tx == TX_PULL:
            if not ex_txf_emp:
                next_tsr = ex_txf_hd
                next_txc = ex_tx_bm1 + 1
                do_tx_pop = True
        elif ex_tx == TX_L2_0:
            next_out &= ~0x4
        elif ex_tx == TX_L2_1:
            next_out |= 0x4
        elif ex_tx == TX_IDLE_DIFF:
            next_out &= ~0x3
            next_oe &= ~0x3

        if ex_flow == FLOW_PULL_WAIT and not ex_txf_emp:
            next_tsr = ex_txf_hd
            next_txc = ex_tx_bm1 + 1
            do_tx_pop = True

        if ex_ss == SS_L1_0:
            next_out &= ~0x2
            next_oe |= 0x2
        elif ex_ss == SS_L1_1:
            next_out |= 0x2
            next_oe |= 0x2
        elif ex_ss == SS_L1_TOG:
            next_out = (next_out & ~0x2) | ((1 ^ ((ex_out_cur >> 1) & 1)) << 1)
            next_oe |= 0x2
        elif ex_ss == SS_L3_0:
            next_out &= ~0x8
            next_oe |= 0x8
        elif ex_ss == SS_L3_1:
            next_out |= 0x8
            next_oe |= 0x8
        elif ex_ss == SS_L1_HIZ:
            next_oe &= ~0x2
        elif ex_ss == SS_L1_OD0:
            next_out &= ~0x2
            next_oe |= 0x2

        next_rsr = ex_rsr_cur
        next_rxc = ex_rxc_cur
        next_eof = t_flag_eof[ex_tid]
        next_arb = t_flag_arb[ex_tid]
        do_rx_push = False
        rx_push_val = ex_rsr_cur
        rx_samp_bit = 0
        rx_did_samp = False
        rsr_lsb_mask = 1 << ex_rx_bm1
        rx_target_cnt = ex_rx_bm1 + 1

        if ex_rx == RX_SAMP_L0:
            rx_samp_bit = ex_lin & 1
            rx_did_samp = True
        elif ex_rx == RX_SAMP_L2:
            rx_samp_bit = (ex_lin >> 2) & 1
            rx_did_samp = True
        elif ex_rx == RX_SAMP_DIFF:
            if ((ex_lin >> 2) & 1) == ((ex_lin >> 3) & 1):
                next_eof = True
            else:
                next_eof = False
                rx_samp_bit = (ex_lin >> 2) & 1
                rx_did_samp = True
        elif ex_rx == RX_PUSH:
            do_rx_push = True
            rx_push_val = ex_rsr_cur
            next_rsr = 0
            next_rxc = 0
        elif ex_rx == RX_SAMP_L0_INV:
            rx_samp_bit = 1 ^ (ex_lin & 1)
            rx_did_samp = True
        elif ex_rx == RX_CLR:
            next_rsr = 0
            next_rxc = 0
        elif ex_rx == RX_ARB_CHK:
            next_arb = (ex_lin & 1) != (ex_out_cur & 1)

        if rx_did_samp:
            if ex_lsb:
                next_rsr = ((ex_rsr_cur >> 1) & (~rsr_lsb_mask & 0xFFFF)) | (rsr_lsb_mask if rx_samp_bit else 0)
            else:
                next_rsr = ((ex_rsr_cur << 1) | rx_samp_bit) & 0xFFFF
            if (ex_rxc_cur + 1) >= rx_target_cnt and ex_autopush:
                do_rx_push = True
                rx_push_val = next_rsr
                next_rsr = 0
                next_rxc = 0
            else:
                next_rxc = ex_rxc_cur + 1

        jf_code = (ex_imm >> 7) & 0x7
        if jf_code == JF_EOF:
            jflag_hit = next_eof
        elif jf_code == JF_NOT_EOF:
            jflag_hit = not next_eof
        elif jf_code == JF_ARB:
            jflag_hit = next_arb
        elif jf_code == JF_TX_EMPTY:
            jflag_hit = ex_txf_emp
        elif jf_code == JF_TX_NEMPTY:
            jflag_hit = not ex_txf_emp
        elif jf_code == JF_TSR_HAS:
            jflag_hit = next_txc != 0
        elif jf_code == JF_DIFF_IDLE:
            jflag_hit = ((ex_lin >> 2) & 1) == ((ex_lin >> 3) & 1)
        else:
            jflag_hit = False

        ex_branch_taken = False
        ex_branch_tgt = ex_imm & 0x7F
        next_x = ex_x_cur
        next_y = ex_y_cur
        ex_set_rpt = False
        ex_halt_now = False

        if ex_commit:
            if ex_flow == FLOW_JMP:
                ex_branch_taken = True
            elif ex_flow == FLOW_JNZ_X:
                if ex_x_cur != 0:
                    next_x = (ex_x_cur - 1) & 0xFFFF
                    ex_branch_taken = True
            elif ex_flow == FLOW_JNZ_Y:
                if ex_y_cur != 0:
                    next_y = (ex_y_cur - 1) & 0xFFFF
                    ex_branch_taken = True
            elif ex_flow == FLOW_JPIN:
                lane_sel = (ex_imm >> 7) & 0x3
                pol = (ex_imm >> 9) & 0x1
                if ((ex_lin >> lane_sel) & 1) == pol:
                    ex_branch_taken = True
            elif ex_flow == FLOW_JFLAG:
                if jflag_hit:
                    ex_branch_taken = True
            elif ex_flow == FLOW_SET_X:
                next_x = ex_imm & 0x3FF
            elif ex_flow == FLOW_SET_Y:
                next_y = ex_imm & 0x3FF

        if ex_active:
            ex_set_rpt = ex_flow == FLOW_RPT
            ex_halt_now = ex_flow == FLOW_HALT

        rpt_cnt_src = (ex_imm & 0x7F) if (ex_imm & 0x7F) != 0 else (ex_x_cur & 0x7F)
        ex_rpt_start_w = (ex_pc + 1) & 0x7F
        ex_rpt_end_w = (ex_pc + 1 + ((ex_imm >> 7) & 0x7)) & 0x7F
        ex_rpt_cnt_init = (rpt_cnt_src - 1) if rpt_cnt_src > 1 else 0
        ex_rpt_en_init = rpt_cnt_src > 1

        arch_rpt_en_cur = t_rpt_en_arch[ex_tid]
        arch_rpt_cnt_cur = t_rpt_cnt_arch[ex_tid]
        ex_rpt_start_cur = t_rpt_start[ex_tid]
        ex_rpt_end_hit = arch_rpt_en_cur and (ex_pc == t_rpt_end[ex_tid])
        arch_rpt_dec_en = arch_rpt_cnt_cur > 1
        arch_rpt_dec_cnt = (arch_rpt_cnt_cur - 1) if arch_rpt_dec_en else 0

        if ex_halt_now or ex_branch_taken:
            commit_arch_rpt_en = False
        elif ex_set_rpt:
            commit_arch_rpt_en = ex_rpt_en_init
        elif ex_rpt_end_hit:
            commit_arch_rpt_en = arch_rpt_dec_en
        else:
            commit_arch_rpt_en = arch_rpt_en_cur

        if ex_set_rpt:
            commit_arch_rpt_cnt = ex_rpt_cnt_init
        elif ex_rpt_end_hit:
            commit_arch_rpt_cnt = arch_rpt_dec_cnt
        else:
            commit_arch_rpt_cnt = arch_rpt_cnt_cur

        next_arch_rpt_en = arch_rpt_en_cur if ex_stall else commit_arch_rpt_en
        next_arch_rpt_cnt = arch_rpt_cnt_cur if ex_stall else commit_arch_rpt_cnt

        ex_dly_flush = (ex_dly != 0) and ((id_valid and (id_tid == ex_tid)) or (if_tid == ex_tid))
        ex_rpt_1inst_flush = (
            ex_set_rpt
            and ex_rpt_en_init
            and (((ex_imm >> 7) & 0x7) == 0)
            and id_valid
            and (id_tid == ex_tid)
            and (id_pc == ex_rpt_start_w)
        )

        ex_redirect = False
        ex_redirect_pc = ex_pc
        ex_flush_same = False
        if ex_active:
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
                ex_redirect_pc = ex_rpt_start_cur if ((not ex_set_rpt) and ex_rpt_end_hit) else ((ex_pc + 1) & 0x7F)
                ex_flush_same = True
            elif ex_rpt_1inst_flush:
                ex_redirect = True
                ex_redirect_pc = ex_rpt_start_w
                ex_flush_same = True

        if_killed_by_ex = ex_flush_same and (ex_tid == if_tid)
        if_fwd_rpt = ex_set_rpt and (ex_tid == if_tid)
        eff_rpt_en = ex_rpt_en_init if if_fwd_rpt else (t_rpt_en[if_tid] if if_slot_valid else False)
        eff_rpt_start = ex_rpt_start_w if if_fwd_rpt else (t_rpt_start[if_tid] if if_slot_valid else 0)
        eff_rpt_end = ex_rpt_end_w if if_fwd_rpt else (t_rpt_end[if_tid] if if_slot_valid else 0)
        eff_rpt_cnt = ex_rpt_cnt_init if if_fwd_rpt else (t_rpt_cnt[if_tid] if if_slot_valid else 0)

        if_will_fetch = (
            if_slot_valid
            and t_running[if_tid]
            and (not if_killed_by_ex)
            and (t_dly_slots[if_tid] == 0)
            and (t_div_cnt[if_tid] == 0)
        )
        if_used_fwd_rpt = if_will_fetch and if_fwd_rpt and eff_rpt_en and (t_pc[if_tid] == eff_rpt_end)

        nxt_wheel_idx = 0 if wheel_idx >= wheel_len_m1 else (wheel_idx + 1)
        nxt_uio_s1 = cur_uio_in
        nxt_uio_s2 = uio_s1
        nxt_ui_s1 = ui_val
        nxt_ui_s2 = ui_s1
        nxt_uo_obs_r = cur_uo_p

        nxt_prev_in = list(lane_in)
        nxt_edge_rise = [
            t_edge_rise[k] | (lane_in[k] & (~t_prev_in[k] & 0xF)) for k in range(4)
        ]
        nxt_edge_fall = [
            t_edge_fall[k] | ((~lane_in[k] & 0xF) & t_prev_in[k]) for k in range(4)
        ]
        nxt_wait60 = [max(0, t_wait60[k] - 1) for k in range(4)]

        nxt_id_valid = False
        nxt_id_tid = id_tid
        nxt_id_pc = id_pc
        nxt_id_ir = id_ir
        if if_slot_valid and t_running[if_tid] and not if_killed_by_ex:
            if t_dly_slots[if_tid] != 0:
                t_dly_slots[if_tid] -= 1
                nxt_id_valid = False
            elif t_div_cnt[if_tid] != 0:
                t_div_cnt[if_tid] -= 1
                nxt_id_valid = False
            else:
                nxt_id_valid = True
                nxt_id_tid = if_tid
                nxt_id_pc = t_pc[if_tid]
                nxt_id_ir = code[if_tid][t_pc[if_tid]]
                t_div_cnt[if_tid] = t_div[if_tid]
                if eff_rpt_en and (t_pc[if_tid] == eff_rpt_end):
                    t_pc[if_tid] = eff_rpt_start
                    if eff_rpt_cnt <= 1:
                        t_rpt_en[if_tid] = False
                        t_rpt_cnt[if_tid] = 0
                    else:
                        t_rpt_cnt[if_tid] = eff_rpt_cnt - 1
                else:
                    t_pc[if_tid] = (t_pc[if_tid] + 1) & 0x7F
        else:
            nxt_id_valid = False

        if id_valid and t_running[id_tid] and not (ex_flush_same and ex_tid == id_tid):
            nxt_ex_valid = True
            nxt_ex_tid = id_tid
            nxt_ex_pc = id_pc
            nxt_ex_ir = id_ir
        else:
            nxt_ex_valid = False
            nxt_ex_tid = ex_tid
            nxt_ex_pc = ex_pc
            nxt_ex_ir = ex_ir

        if ex_active:
            if ex_start_wait60:
                nxt_wait60[ex_tid] = ex_imm
                t_wait60_armed[ex_tid] = True
            elif ex_clr_wait60:
                t_wait60_armed[ex_tid] = False

            t_rpt_en_arch[ex_tid] = next_arch_rpt_en
            t_rpt_cnt_arch[ex_tid] = next_arch_rpt_cnt

            if ex_redirect:
                t_pc[ex_tid] = ex_redirect_pc
            if ex_flush_same:
                t_rpt_en[ex_tid] = next_arch_rpt_en
            if ex_stall or ex_dly_flush or ex_rpt_1inst_flush:
                t_rpt_cnt[ex_tid] = next_arch_rpt_cnt

            if ex_commit:
                t_out[ex_tid] = next_out & 0xF
                t_oe[ex_tid] = next_oe & 0xF
                t_tsr[ex_tid] = next_tsr & 0xFFFF
                t_tx_cnt[ex_tid] = next_txc & 0x1F
                t_rsr[ex_tid] = next_rsr & 0xFFFF
                t_rx_cnt[ex_tid] = next_rxc & 0x1F
                t_flag_eof[ex_tid] = next_eof
                t_flag_arb[ex_tid] = next_arb
                t_x[ex_tid] = next_x & 0xFFFF
                t_y[ex_tid] = next_y & 0xFFFF

                if do_tx_pop and tx_q[ex_tid]:
                    tx_q[ex_tid].popleft()
                if do_rx_push:
                    rx_q[ex_tid].append(rx_push_val & 0xFFFF)

                if ex_flow == FLOW_WAIT and wm == WM_EDGE_RISE:
                    nxt_edge_rise[ex_tid] &= ~(1 << (ex_imm & 3))
                if ex_flow == FLOW_WAIT and wm == WM_EDGE_FALL:
                    nxt_edge_fall[ex_tid] &= ~(1 << (ex_imm & 3))

                if ex_dly != 0:
                    t_dly_slots[ex_tid] = ex_dly

                if ex_set_rpt:
                    t_rpt_start[ex_tid] = ex_rpt_start_w
                    t_rpt_end[ex_tid] = ex_rpt_end_w
                    if not ex_flush_same:
                        if if_used_fwd_rpt:
                            t_rpt_en[ex_tid] = ex_rpt_cnt_init > 1
                            t_rpt_cnt[ex_tid] = (ex_rpt_cnt_init - 1) if ex_rpt_cnt_init > 1 else 0
                        elif ex_rpt_en_init:
                            t_rpt_en[ex_tid] = True
                            t_rpt_cnt[ex_tid] = ex_rpt_cnt_init
                        else:
                            t_rpt_en[ex_tid] = False
                            t_rpt_cnt[ex_tid] = 0

                if ex_halt_now:
                    t_running[ex_tid] = False
                    t_halted[ex_tid] = True
                    t_rpt_en[ex_tid] = False

                _, _, post_u_out, post_u_oe, _ = _compute_pins()
                commits.append(
                    CommitRecord(
                        cycle=cyc + 1,
                        tid=ex_tid,
                        pc=ex_pc,
                        word32=ex_ir,
                        t_out_after=t_out[ex_tid],
                        t_oe_after=t_oe[ex_tid],
                        uio_out_after=post_u_out,
                        uio_oe_after=post_u_oe,
                    )
                )

        wheel_idx = nxt_wheel_idx
        uio_s1 = nxt_uio_s1
        uio_s2 = nxt_uio_s2
        ui_s1 = nxt_ui_s1
        ui_s2 = nxt_ui_s2
        uo_obs_r = nxt_uo_obs_r
        t_prev_in = nxt_prev_in
        t_edge_rise = nxt_edge_rise
        t_edge_fall = nxt_edge_fall
        t_wait60 = nxt_wait60
        id_valid, id_tid, id_pc, id_ir = nxt_id_valid, nxt_id_tid, nxt_id_pc, nxt_id_ir
        ex_valid, ex_tid, ex_pc, ex_ir = nxt_ex_valid, nxt_ex_tid, nxt_ex_pc, nxt_ex_ir

        _, _, post_u_out, post_u_oe, _ = _compute_pins()
        uio_out_trace.append(post_u_out)
        uio_oe_trace.append(post_u_oe)
        if (post_u_oe & post_u_out & od_uio_mask) != 0:
            od_violations += 1

        cyc += 1
    else:
        if not all(t_halted[t] for t in active_tids):
            timed_out = True

    return SimResult(
        halted={t: t_halted[t] for t in active_tids},
        timed_out=timed_out,
        cycles_run=cyc,
        uio_out_trace=uio_out_trace,
        uio_oe_trace=uio_oe_trace,
        commits=commits,
        od_violations=od_violations,
        flag_arb={t: t_flag_arb[t] for t in active_tids},
        flag_eof={t: t_flag_eof[t] for t in active_tids},
        rx_fifos={t: list(rx_q[t]) for t in active_tids},
    )


def extract_pin_state_edges(
    uio_out_trace: Sequence[int],
    uio_oe_trace: Sequence[int],
    pin_idx: int,
) -> List[Tuple[int, str]]:
    """Extract uncollapsed `(cycle, state)` edge list ('0', '1', 'Z') for `uio[pin_idx]`."""
    edges: List[Tuple[int, str]] = []
    for cyc, (uo, uoe) in enumerate(zip(uio_out_trace, uio_oe_trace)):
        oe = (uoe >> pin_idx) & 1
        ov = (uo >> pin_idx) & 1
        st = "Z" if not oe else ("1" if ov else "0")
        if not edges or edges[-1][1] != st:
            edges.append((cyc, st))
    return edges


# =============================================================================
# AXIS 1 — Multi-Pin CFG / OE / Hi-Z / Side-Set / Forward-Join Differential Fuzzer
# =============================================================================
@dataclass
class Axis1Case:
    case_id: str
    family: str
    source: str
    static_ui: Dict[int, int] = field(default_factory=dict)
    static_uio_ext_low: int = 0
    tx_fifos: Dict[int, List[int]] = field(default_factory=dict)
    wheel_override: Optional[List[int]] = None
    notes: str = ""


def _fmt_pin_decl(name: str, uio_idx: int, mode: str, init: Optional[str]) -> str:
    init_str = f" init={init}" if init is not None else ""
    return f"        {name}: uio[{uio_idx}] {mode}{init_str};"


def _gen_axis1_suite(seed: int = 20260361, target_count: int = 580) -> List[Axis1Case]:
    """Generate >= 580 diverse randomized multi-pin CFG/OE/Hi-Z/side-set/forward-join programs."""
    rng = random.Random(seed)
    cases: List[Axis1Case] = []
    cid_num = 0

    def _add(
        fam: str,
        src: str,
        static_ui: Optional[Dict[int, int]] = None,
        ext_low: int = 0,
        tx_fifos: Optional[Dict[int, List[int]]] = None,
        wheel: Optional[List[int]] = None,
        notes: str = "",
    ) -> None:
        nonlocal cid_num
        cid_num += 1
        cases.append(
            Axis1Case(
                case_id=f"A1_{fam}_{cid_num:04d}",
                family=fam,
                source=src,
                static_ui=dict(static_ui or {}),
                static_uio_ext_low=ext_low,
                tx_fifos=dict(tx_fifos or {}),
                wheel_override=wheel,
                notes=notes,
            )
        )

    # ------------------------------------------------------------------
    # Family F1A (80 cases): Lane-1 / Lane-3 Side-Set Hi-Z Staging & Early-OE Stress
    # Tests linear staging -> delay -> enable_oe, non-linear staging, bidir, and open_drain.
    # ------------------------------------------------------------------
    for i in range(80):
        npins = rng.choice([2, 3, 4])
        pnames = [f"p{k}" for k in range(npins)]
        modes = [rng.choice(["push_pull", "open_drain", "bidir"]) for _ in range(npins)]
        inits = [
            (rng.choice([None, "hiz", "0"]) if modes[k] == "open_drain" else rng.choice([None, "hiz", "0", "1"]))
            for k in range(npins)
        ]
        # Force p1 to be init=hiz or bidir to stress Lane-1 side-set OE deferral & safety
        modes[1] = rng.choice(["bidir", "push_pull"])
        inits[1] = "hiz"
        # Ensure p2/p3 are enabled if driven so they compile cleanly (unless testing fail-closed)
        for k in range(2, npins):
            modes[k] = "push_pull"
            inits[k] = rng.choice(["0", "1"])

        p_decls = [_fmt_pin_decl(pnames[k], k, modes[k], inits[k]) for k in range(npins)]
        p_decls.append("        sel: ui[0] input;")

        v1 = rng.choice([0, 1])
        body: List[str] = []
        if modes[0] == "open_drain":
            body.extend(["        drive p0 = 0;", "        release p0;"])
        else:
            body.extend(["        enable_oe p0;", f"        drive p0 = {rng.choice([0, 1])};"])
        # Linear Lane-1 Hi-Z staging separated by delay and p0 toggle before enable_oe p1
        body.append(f"        drive p1 = {v1};")
        body.append(f"        delay {rng.randint(1, 3)} ticks;")
        if modes[0] != "open_drain":
            body.append("        toggle p0;")
        else:
            body.append("        drive p0 = 0;")
        if i % 4 != 0:
            # Linear enable_oe p1 -> should defer cleanly and NOT assert OE=1 before delay!
            body.append("        enable_oe p1;")
            body.append(f"        drive p1 = {1 - v1};")
        else:
            # Non-deferrable (no enable_oe) -> compiler MUST reject fail-closed with PinSafetyError!
            body.append("        delay 1 ticks;")
        for k in range(2, npins):
            body.append(f"        drive {pnames[k]} = {rng.choice([0, 1])};")
        body.append("        halt;")

        src = (
            f"protocol a1_f1a_{i} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n" + "\n".join(p_decls) + "\n    }\n"
            f"    thread main {{\n" + "\n".join(body) + "\n    }\n"
            f"}}\n"
        )
        _add("F1A_sideset_oe", src, static_ui={0: rng.choice([0, 1])})

    # ------------------------------------------------------------------
    # Family F1B (90 cases): Forward-Join Asymmetric OE / Hi-Z / Staged-Out Diamonds
    # ------------------------------------------------------------------
    for i in range(90):
        npins = rng.choice([2, 3])
        m0 = rng.choice(["push_pull", "bidir"])
        ini0 = rng.choice([None, "0", "1", "hiz"])
        m1 = rng.choice(["push_pull", "open_drain"])
        ini1 = rng.choice([None, "0", "1"]) if m1 == "push_pull" else rng.choice([None, "0", "hiz"])
        p_decls = [
            _fmt_pin_decl("a", 0, m0, ini0),
            _fmt_pin_decl("b", 1, m1, ini1),
        ]
        if npins == 3:
            p_decls.append(_fmt_pin_decl("c", 2, "push_pull", rng.choice(["0", "1"])))
        p_decls.append("        in0: ui[0] input;")
        p_decls.append("        in1: ui[1] input;")

        sel0 = rng.choice([0, 1])
        sel1 = rng.choice([0, 1])
        v_stage = rng.choice([0, 1])
        v_after = 1 - v_stage
        variant = i % 5

        body = []
        if variant == 0:
            body.extend([
                f"        drive a = {v_stage};",
                "        if pin_high in0 {",
                "            tristate a;",
                f"            drive a = {v_stage};",
                "        } else {",
                f"            drive b = {0 if m1 == 'open_drain' else rng.choice([0, 1])};",
                "        }",
                "        enable_oe a;",
                f"        drive a = {v_after};",
            ])
        elif variant == 1:
            body.extend([
                "        if pin_high in0 {",
                "            enable_oe a;",
                f"            drive a = {v_stage};",
                "        } else {",
                "            tristate a;",
                f"            drive a = {v_stage};",
                "        }",
                "        enable_oe a;",
                f"        drive a = {v_after};",
            ])
        elif variant == 2:
            body.extend([
                "        tristate a;",
                "        if pin_high in0 {",
                "            if pin_high in1 {",
                f"                drive a = {v_stage};",
                "            } else {",
                "                drive b = 0;",
                "                halt;",
                "            }",
                "        } else {",
                f"            drive a = {1 - v_stage};",
                "        }",
                "        enable_oe a;",
                f"        drive a = {v_after};",
            ])
        elif variant == 3:
            body.extend([
                f"        drive a = {v_stage};",
                "        if pin_high in0 {",
                "            tristate a;",
                "        }",
                "        enable_oe a;",
                f"        drive a = {v_after};",
            ])
        else:
            # Pre-init staged value across asymmetric if/else without prior explicit drive!
            body.extend([
                "        if pin_high in0 {",
                "            tristate a;",
                "        } else {",
                "            drive b = 0;",
                "        }",
                "        enable_oe a;",
                f"        drive a = {1 if ini0 in (None, '0', 'hiz') else 0};",
            ])
        if npins == 3:
            body.append(f"        drive c = {rng.choice([0, 1])};")
        body.append("        halt;")

        src = (
            f"protocol a1_f1b_{i} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n" + "\n".join(p_decls) + "\n    }\n"
            f"    thread main {{\n" + "\n".join(body) + "\n    }\n"
            f"}}\n"
        )
        _add("F1B_fwd_join", src, static_ui={0: sel0, 1: sel1})

    # ------------------------------------------------------------------
    # Family F1C (100 cases): Init-Staged, Dynamic Repeat Backedge, & can_try_rpt Fallback
    # Targets BUG-P2A-01 (p.init int/None), BUG-P2A-03 (dynamic repeat), BUG-P2A-04 (dry-run fallback)
    # ------------------------------------------------------------------
    for i in range(100):
        variant = i % 5
        ini0 = rng.choice([None, "0", "1", "hiz"])
        m0 = "push_pull"
        p_decls = [
            _fmt_pin_decl("a", 0, m0, ini0),
            _fmt_pin_decl("b", 1, "push_pull", rng.choice([None, "0", "1"])),
            "        in0: ui[0] input;",
        ]
        body = []
        if variant == 0:
            # Init-staged value (init=0, init=1, or default init=None) -> tristate -> enable_oe -> drive opposite
            ini_eff = rng.choice([None, "0", "1"])
            p_decls[0] = _fmt_pin_decl("a", 0, "push_pull", ini_eff)
            drv_v = 0 if ini_eff == "1" else 1
            body.extend([
                "        tristate a;",
                "        enable_oe a;",
                f"        drive a = {drv_v};",
                "        drive b = 1;",
            ])
        elif variant == 1:
            # Dynamic repeat `repeat n` on init=hiz with loop-carried staged value!
            p_decls[0] = _fmt_pin_decl("a", 0, "push_pull", "hiz")
            cnt = rng.randint(2, 4)
            v0 = rng.choice([0, 1])
            body.extend([
                f"        counter n[X] = {cnt};",
                "        repeat n {",
                "            enable_oe a;",
                f"            drive a = {v0};",
                f"            drive a = {1 - v0};",
                "            tristate a;",
                "        }",
            ])
        elif variant == 2:
            # Staged value before `repeat` that falls back from can_try_rpt to X/Y loop (via if/else or >8 bundles)
            p_decls[0] = _fmt_pin_decl("a", 0, "push_pull", "hiz")
            v_stage = rng.choice([0, 1])
            cnt = rng.randint(1, 3)
            body.extend([
                f"        drive a = {v_stage};",
                f"        repeat {cnt} {{",
                "            enable_oe a;",
                f"            drive a = {1 - v_stage};",
                "            if pin_high in0 {",
                "                drive b = 1;",
                "            } else {",
                "                drive b = 0;",
                "            }",
                "        }",
            ])
        elif variant == 3:
            # Static repeat (>8 bundles) fallback with staged value before repeat
            p_decls[0] = _fmt_pin_decl("a", 0, "push_pull", "hiz")
            body.extend([
                "        drive a = 1;",
                "        repeat 2 {",
                "            enable_oe a;",
                "            drive a = 0;",
                "            drive a = 1;",
                "            drive a = 0;",
                "            drive a = 1;",
                "            drive a = 0;",
                "            drive a = 1;",
                "            drive a = 0;",
                "            drive a = 1;",
                "            tristate a;",
                "        }",
            ])
        else:
            # do..while backedge with tristate & staged drive
            p_decls[0] = _fmt_pin_decl("a", 0, "push_pull", "hiz")
            body.extend([
                f"        counter k = {rng.randint(2, 3)};",
                "        drive a = 0;",
                "        do {",
                "            enable_oe a;",
                "            drive a = 1;",
                "            drive b = 1;",
                "            tristate a;",
                "            drive a = 0;",
                "            drive b = 0;",
                "        } while dec_nz(k);",
            ])
        body.append("        halt;")

        src = (
            f"protocol a1_f1c_{i} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n" + "\n".join(p_decls) + "\n    }\n"
            f"    thread main {{\n" + "\n".join(body) + "\n    }\n"
            f"}}\n"
        )
        _add("F1C_init_loop_staged", src, static_ui={0: rng.choice([0, 1])})

    # ------------------------------------------------------------------
    # Family F1D (70 cases): Multi-Pin Lane-2 Tristate (OE_ALL_HIZ) & Differential Pairs
    # ------------------------------------------------------------------
    for i in range(70):
        variant = i % 3
        if variant == 0:
            # 3-4 pins where p2 is bound to Lane 2 (via shift_in) and calls `tristate p2`!
            # Targets BUG-P2A-02 (OE_ALL_HIZ collateral tristate of p0, p1, p3)!
            npins = rng.choice([3, 4])
            p_decls = [
                _fmt_pin_decl("p0", 0, "push_pull", rng.choice(["0", "1"])),
                _fmt_pin_decl("p1", 1, "push_pull", rng.choice(["0", "1"])),
                _fmt_pin_decl("p2", 2, "bidir", rng.choice(["0", "1"])),
            ]
            if npins == 4:
                p_decls.append(_fmt_pin_decl("p3", 3, "push_pull", rng.choice(["0", "1"])))
            body = [
                "        pull;",
                "        shift_out p0;",
                "        toggle p1;",
                "        shift_in p2;",
                "        tristate p2;",
                "        delay 2 ticks;",
                f"        drive p0 = {rng.choice([0, 1])};",
                "        halt;",
            ]
            src = (
                f"protocol a1_f1d_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n" + "\n".join(p_decls) + "\n    }\n"
                f"    thread main {{\n" + "\n".join(body) + "\n    }\n"
                f"}}\n"
            )
            _add("F1D_diff_multipin", src, tx_fifos={0: [rng.randint(0, 255)]})
        elif variant == 1:
            ini_d = rng.choice(["hiz", "0", "1", None])
            p_decls = [
                _fmt_pin_decl("dp", 0, "push_pull", ini_d),
                _fmt_pin_decl("dn", 1, "push_pull", ini_d),
                _fmt_pin_decl("aux", 2, "push_pull", rng.choice(["0", "1"])),
                "        in0: ui[0] input;",
            ]
            body = [
                "        drive_diff j dp, dn;",
                "        enable_oe dp, dn;",
                "        drive_diff k dp, dn;",
                "        drive aux = 1;",
                "        if pin_high in0 {",
                "            idle_diff dp, dn;",
                "            drive_diff j dp, dn;",
                "        } else {",
                "            drive_se0 dp, dn;",
                "            tristate dp, dn;",
                "        }",
                "        enable_oe dp, dn;",
                "        drive_diff k dp, dn;",
                "        idle_diff dp, dn;",
                "        halt;",
            ]
            src = (
                f"protocol a1_f1d_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n" + "\n".join(p_decls) + "\n    }\n"
                f"    thread main {{\n" + "\n".join(body) + "\n    }\n"
                f"}}\n"
            )
            _add("F1D_diff_multipin", src, static_ui={0: rng.choice([0, 1])})
        else:
            p_decls = [
                _fmt_pin_decl("dp", 0, "open_drain", "hiz"),
                _fmt_pin_decl("dn", 1, "push_pull", "0"),
                _fmt_pin_decl("aux", 2, "push_pull", "1"),
            ]
            body = [
                "        drive_diff j dp, dn;",
                "        drive_diff k dp, dn;",
                "        drive_se0 dp, dn;",
                "        drive aux = 0;",
                "        halt;",
            ]
            src = (
                f"protocol a1_f1d_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n" + "\n".join(p_decls) + "\n    }\n"
                f"    thread main {{\n" + "\n".join(body) + "\n    }\n"
                f"}}\n"
            )
            _add("F1D_diff_multipin", src)

    # ------------------------------------------------------------------
    # Family F1E (70 cases): Open-Drain + arb_check + wait + release
    # ------------------------------------------------------------------
    for i in range(70):
        npins = rng.choice([2, 3])
        scl_mode = rng.choice(["open_drain", "push_pull"])
        p_decls = [
            _fmt_pin_decl("sda", 0, "open_drain", rng.choice([None, "hiz", "0"])),
            _fmt_pin_decl("scl", 1, scl_mode, rng.choice([None, "hiz", "0"]) if scl_mode == "open_drain" else rng.choice(["0", "1"])),
        ]
        if npins == 3:
            p_decls.append(_fmt_pin_decl("dbg", 2, "push_pull", rng.choice(["0", "1"])))
        p_decls.append("        in0: ui[0] input;")

        ext_low = 0x1 if (i % 3 == 0) else 0x0
        in0_v = rng.choice([0, 1])
        wait_stmt = "wait_high in0;" if in0_v == 1 else "wait_low in0;"

        body = [
            f"        {wait_stmt}",
            "        drive sda = 0;",
            "        delay 1 ticks;",
            "        release sda;",
            "        delay 1 ticks;",
            "        arb_check sda;",
            "        if arb_lost {",
            "            drive scl = 0;",
            "            release sda;",
        ]
        if npins == 3:
            body.append("            drive dbg = 1;")
        body.extend([
            "        } else {",
            "            drive sda = 0;",
            f"            {'release scl;' if scl_mode == 'open_drain' else 'drive scl = 1;'}",
        ])
        if npins == 3:
            body.append("            drive dbg = 0;")
        body.extend([
            "        }",
            "        release sda;",
            "        halt;",
        ])

        src = (
            f"protocol a1_f1e_{i} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n" + "\n".join(p_decls) + "\n    }\n"
            f"    thread main {{\n" + "\n".join(body) + "\n    }\n"
            f"}}\n"
        )
        _add("F1E_od_arb_wait", src, static_ui={0: in0_v}, ext_low=ext_low)

    # ------------------------------------------------------------------
    # Family F1F (remaining >= 170 cases): Pure Randomized Legal Multi-Pin CFG Fuzz
    # Generates valid 2..4 pin programs with high compile yield.
    # ------------------------------------------------------------------
    rem = max(170, target_count - len(cases))
    for i in range(rem):
        npins = rng.choice([2, 3, 4])
        pnames = [f"p{k}" for k in range(npins)]
        # Keep p0 (Lane 0) arbitrarily push_pull/bidir/open_drain; p1 open_drain or push_pull; p2/p3 push_pull init 0/1
        m0 = rng.choice(["push_pull", "bidir", "open_drain"])
        m1 = rng.choice(["push_pull", "open_drain"])
        modes = [m0, m1] + ["push_pull"] * (npins - 2)
        inits: List[Optional[str]] = [
            rng.choice([None, "hiz", "0"]) if m0 == "open_drain" else rng.choice([None, "hiz", "0", "1"]),
            rng.choice([None, "hiz", "0"]) if m1 == "open_drain" else rng.choice([None, "0", "1"]),
        ] + [rng.choice(["0", "1"]) for _ in range(npins - 2)]

        p_decls = [_fmt_pin_decl(pnames[k], k, modes[k], inits[k]) for k in range(npins)]
        p_decls.append("        in0: ui[0] input;")
        in0_v = rng.choice([0, 1])

        def _rand_stmt(indent: str) -> str:
            k = rng.randrange(npins)
            pn = pnames[k]
            m = modes[k]
            choices = ["drive0", "delay"]
            if m != "open_drain":
                choices.append("drive1")
            if m == "open_drain":
                choices.append("release")
            if k == 0 and m != "open_drain":
                choices.extend(["toggle", "enable_oe", "tristate", "release"])
            if k == 1 and m == "push_pull":
                choices.append("toggle")
            op = rng.choice(choices)
            if op == "drive0":
                return f"{indent}drive {pn} = 0;"
            if op == "drive1":
                return f"{indent}drive {pn} = 1;"
            if op == "release":
                return f"{indent}release {pn};"
            if op == "toggle":
                return f"{indent}toggle {pn};"
            if op == "enable_oe":
                return f"{indent}enable_oe {pn};"
            if op == "tristate":
                return f"{indent}tristate {pn};"
            return f"{indent}delay {rng.randint(1, 3)} ticks;"

        body = []
        if rng.random() < 0.35:
            body.append(f"        {'wait_high in0;' if in0_v == 1 else 'wait_low in0;'}")
        for _ in range(rng.randint(2, 5)):
            kind = rng.choice(["seq", "if_else", "repeat", "seq"])
            if kind == "seq":
                for _ in range(rng.randint(2, 4)):
                    body.append(_rand_stmt("        "))
            elif kind == "if_else":
                cond = "pin_high in0" if rng.random() < 0.5 else "pin_low in0"
                body.append(f"        if {cond} {{")
                for _ in range(rng.randint(1, 3)):
                    body.append(_rand_stmt("            "))
                if rng.random() < 0.75:
                    body.append("        } else {")
                    for _ in range(rng.randint(1, 3)):
                        body.append(_rand_stmt("            "))
                body.append("        }")
            elif kind == "repeat":
                cnt = rng.randint(2, 4)
                body.append(f"        repeat {cnt} {{")
                for _ in range(rng.randint(1, 3)):
                    body.append(_rand_stmt("            "))
                body.append("        }")
        body.append("        halt;")

        src = (
            f"protocol a1_f1f_{i} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n" + "\n".join(p_decls) + "\n    }\n"
            f"    thread main {{\n" + "\n".join(body) + "\n    }\n"
            f"}}\n"
        )
        _add("F1F_random_cfg", src, static_ui={0: in0_v})

    return cases


def evaluate_axis1_case(case: Axis1Case) -> Dict[str, Any]:
    """Compile and run uncollapsed differential verification for one Axis 1 case."""
    try:
        ast = parse_bproto(case.source, filename=f"{case.case_id}.bproto")
        cp = compile_protocol(
            case.source,
            filename=f"{case.case_id}.bproto",
            wheel_override=case.wheel_override,
        )
    except CompilerError as exc:
        return {
            "case_id": case.case_id,
            "family": case.family,
            "compiled": False,
            "error_type": type(exc).__name__,
            "error": str(exc),
        }

    pin_stim: Dict[str, int] = {}
    od_uio_mask = 0
    uio_pins = []
    for p in ast.pins:
        if p.bank == "ui" and p.index in case.static_ui:
            pin_stim[p.name] = case.static_ui[p.index]
        elif p.bank == "uio":
            uio_pins.append(p)
            if p.mode == "open_drain":
                od_uio_mask |= 1 << p.index
                if (case.static_uio_ext_low >> p.index) & 1:
                    pin_stim[p.name] = 0

    step_clks_map = {tid: tb.step_clks for tid, tb in cp.threads.items()}
    wheel_d_map = {tid: tb.wheel_period for tid, tb in cp.threads.items()}
    ref = interpret_protocol(
        ast,
        tx_fifos=case.tx_fifos,
        pin_stimulus=pin_stim,
        step_clks=step_clks_map,
        wheel_d=wheel_d_map,
    )

    sim = simulate_compiled_rtl_exact(
        cp,
        init_wheel_idx=0,
        static_ui=case.static_ui,
        static_uio_ext_low=case.static_uio_ext_low,
        tx_fifos=case.tx_fifos,
        od_uio_mask=od_uio_mask,
        max_cycles=8000,
    )

    anomalies: List[Dict[str, Any]] = []
    intentional_notes: List[Dict[str, Any]] = []
    if sim.timed_out:
        anomalies.append({"kind": "SIM_TIMEOUT", "detail": f"did not halt within {sim.cycles_run} cycles"})
    if sim.od_violations > 0:
        anomalies.append({"kind": "OD_PUSH_PULL_1", "detail": f"open-drain !(oe & out) violated on {sim.od_violations} cycles"})

    tr = ref.threads[0]
    tb = cp.threads[0]
    if sim.halted.get(0, False) != tr.halted:
        anomalies.append({"kind": "HALT_MISMATCH", "detail": f"sim={sim.halted.get(0)} ref={tr.halted}"})
    if sim.flag_arb.get(0, False) != tr.flag_arb:
        anomalies.append({"kind": "ARB_FLAG_MISMATCH", "detail": f"sim={sim.flag_arb.get(0)} ref={tr.flag_arb}"})

    pin_by_name = {p.name: p for p in ast.pins}
    lane_of_pin = {pn: ln for ln, pn in tb.lane_map.items()}

    for pn in tr.driven_pins:
        p = pin_by_name[pn]
        if p.bank != "uio":
            continue
        ref_trans = tr.per_pin_transitions[pn]
        sim_edges = extract_pin_state_edges(sim.uio_out_trace, sim.uio_oe_trace, p.index)
        sim_trans = [st for _, st in sim_edges]

        if sim_trans != ref_trans:
            lane = lane_of_pin.get(pn, -1)
            # `scheduler.py` intentionally packs the first `enable_oe` + `drive` from
            # reset `init=hiz` (required by e.g. `eth_10baset_fd.bproto` preamble start)
            # so the bus transitions cleanly `Z -> 1` without a spurious 1-cycle reset-0
            # glitch. Classify exact initial-0 elision explicitly as `intentional_reset_hiz_pack`.
            if (
                (p.init == "hiz" or (p.init is None and p.mode == "bidir"))
                and ref_trans[:3] == ["Z", "0", "1"]
                and sim_trans == ["Z"] + ref_trans[2:]
            ):
                intentional_notes.append(
                    {
                        "kind": "intentional_reset_hiz_pack",
                        "legacy_tag": "RESET_HIZ_ENABLE_OE_PACKED_WITH_DRIVE",
                        "pin": pn,
                        "uio_idx": p.index,
                        "lane": lane,
                        "mode": p.mode,
                        "init": p.init,
                        "rationale": (
                            "scheduler.py intentionally packs first enable_oe + drive from reset "
                            "init=hiz (for eth_10baset_fd.bproto) so the pin transitions Z -> 1 "
                            "directly without a spurious reset-latch 0 pulse."
                        ),
                        "ref_transitions": ref_trans,
                        "sim_transitions": sim_trans,
                    }
                )
                continue

            if ref_trans == ["Z"] and any(s != "Z" for s in sim_trans):
                kind = f"EARLY_OE_ON_HIZ_LANE_{lane}"
            elif "Z" in sim_trans and "Z" not in ref_trans:
                kind = f"COLLATERAL_TRISTATE_OE_ALL_HIZ_LANE_{lane}"
            elif (
                len(ref_trans) > len(sim_trans)
                and any(
                    ref_trans[k] == "Z"
                    and k + 2 < len(ref_trans)
                    and ref_trans[k + 1] != "Z"
                    and ref_trans[k + 2] != "Z"
                    for k in range(len(ref_trans))
                )
            ):
                # Distinguish specific root causes cleanly
                if "repeat n" in case.source:
                    kind = "LOST_STAGED_VALUE_DYNAMIC_REPEAT"
                elif "repeat " in case.source and ("if " in case.source or case.source.count("drive ") >= 9):
                    kind = "LOST_STAGED_VALUE_RPT_DRYRUN_FALLBACK"
                elif p.init in (0, 1, None) and p.mode == "push_pull" and "tristate" in case.source and "enable_oe" in case.source and case.source.index("tristate") < case.source.index("enable_oe"):
                    kind = "LOST_STAGED_VALUE_INIT_INT_OR_NONE"
                else:
                    kind = f"LOST_STAGED_VALUE_LANE_{lane}"
            else:
                kind = f"PIN_TRANSITION_MISMATCH_LANE_{lane}"

            anomalies.append(
                {
                    "kind": kind,
                    "pin": pn,
                    "uio_idx": p.index,
                    "lane": lane,
                    "mode": p.mode,
                    "init": p.init,
                    "ref_transitions": ref_trans,
                    "sim_transitions": sim_trans,
                    "sim_edges": sim_edges[:20],
                }
            )
        else:
            # Verify no early OE=1 happened BEFORE a delay or intervening pin event on another pin!
            if p.mode != "open_drain" and ref_trans and ref_trans[0] == "Z" and len(ref_trans) > 1:
                ref_first_oe1 = next((ev for ev in tr.pin_events if ev.pin == pn and ev.oe == 1), None)
                if ref_first_oe1 is not None:
                    # Any other pin event that happened strictly BEFORE ref_first_oe1 (separated by delay)
                    # must NOT occur strictly AFTER sim's first OE=1 cycle!
                    sim_first_oe1_cyc = next((c for c, s in sim_edges if s != "Z"), None)
                    if sim_first_oe1_cyc is not None:
                        # Check if sim asserted OE=1 before minimum elapsed delay ticks in ref_interp
                        # (ref_first_oe1.clk_cycle includes explicit `delay` ticks before `enable_oe`!)
                        if "delay " in case.source and f"enable_oe {pn}" in case.source:
                            src_before_en = case.source.split(f"enable_oe {pn}")[0]
                            if f"drive {pn}" in src_before_en:
                                after_drv = src_before_en.split(f"drive {pn}")[-1]
                                if "delay " in after_drv:
                                    # Extract delay ticks between staged drive and enable_oe
                                    # If OE=1 asserted on or before the delay completed, that's early OE!
                                    sim_oe_commit = next(
                                        (c for c in sim.commits if (c.uio_oe_after >> p.index) & 1),
                                        None,
                                    )
                                    # Check if ANY subsequent commit after sim_oe_commit carries dly > 0 from that delay
                                    # (already verified: deferred SS_L1 comes AFTER the dly bundle!)
                                    if sim_oe_commit is not None and sim_oe_commit.cycle < 3 + tb.step_clks:
                                        anomalies.append(
                                            {
                                                "kind": f"EARLY_OE_BEFORE_DELAY_LANE_{lane_of_pin.get(pn, -1)}",
                                                "pin": pn,
                                                "sim_first_oe1_cycle": sim_first_oe1_cyc,
                                                "ref_first_oe1_clk": ref_first_oe1.clk_cycle,
                                            }
                                        )

    return {
        "case_id": case.case_id,
        "family": case.family,
        "compiled": True,
        "passed": len(anomalies) == 0,
        "anomalies": anomalies,
        "intentional_notes": intentional_notes,
        "wheel": list(cp.wheel),
        "div": tb.div,
        "lane_map": dict(tb.lane_map),
        "disassembly": list(tb.disassembly),
        "cycles_run": sim.cycles_run,
        "sim_edges_by_pin": {
            p.name: extract_pin_state_edges(sim.uio_out_trace, sim.uio_oe_trace, p.index)
            for p in uio_pins
        },
        "ref_transitions_by_pin": dict(tr.per_pin_transitions),
    }


# =============================================================================
# AXIS 2 — Non-Uniform Wheel & `div` Timing Boundary Fuzzer
# =============================================================================
UGLY_NONUNIFORM_WHEELS: List[Tuple[str, List[int]]] = [
    ("gap_1_5", [0, 0, 1, 1, 1, 1]),
    ("gap_1_1_6", [0, 0, 0, 1, 1, 1, 1, 1]),
    ("gap_1_2_5", [0, 0, 1, 0, 1, 1, 1, 1]),
    ("gap_1_3_4", [0, 0, 1, 1, 0, 1, 1, 1]),
    ("gap_2_4", [0, 1, 0, 1, 1, 1]),
    ("gap_2_2_3", [0, 1, 0, 1, 0, 1, 1]),
    ("gap_1_1_1_5", [0, 0, 0, 0, 1, 1, 1, 1]),
    ("gap_3_2_2", [0, 1, 1, 0, 1, 0, 1]),
    ("gap_1_7", [0, 0, 1, 1, 1, 1, 1, 1]),
    ("gap_1_2_2", [0, 0, 1, 0, 1]),
    ("gap_1_4", [0, 0, 1, 1, 1]),
    ("gap_2_3", [0, 1, 0, 1, 1]),
    ("gap_1_2_3", [0, 0, 1, 0, 1, 1]),
    ("gap_1_1_2_4", [0, 0, 0, 1, 0, 1, 1, 1]),
    ("gap_1_3_3", [0, 0, 1, 1, 0, 1, 1]),
    ("gap_2_5", [0, 1, 0, 1, 1, 1, 1]),
]

UNIFORM_WHEELS: List[Tuple[str, List[int]]] = [
    ("uni_d1", [0]),
    ("uni_d2", [0, 1]),
    ("uni_d3", [0, 1, 2]),
    ("uni_d4", [0, 1, 2, 3]),
    ("uni_d5", [0, 1, 2, 3, 1]),
    ("uni_d6", [0, 1, 2, 3, 1, 2]),
    ("uni_d7", [0, 1, 2, 3, 1, 2, 3]),
    ("uni_d8", [0, 1, 2, 3, 1, 2, 3, 1]),
]


@dataclass
class Axis2Case:
    case_id: str
    family: str
    source: str
    wheel_name: str
    wheel: List[int]
    strict_rate_tol_pct: Optional[float] = None
    static_ui: Dict[int, int] = field(default_factory=dict)
    measure_mode: str = "single_shot"  # "single_shot" or "loop_iters"
    expected_iters: int = 1
    meta: Dict[str, Any] = field(default_factory=dict)


def _rand_wheel(rng: random.Random) -> Tuple[str, List[int]]:
    r = rng.random()
    if r < 0.65:
        return rng.choice(UGLY_NONUNIFORM_WHEELS)
    if r < 0.85:
        L = rng.randint(2, 8)
        n0 = rng.randint(1, L)
        pos = sorted(rng.sample(range(L), n0))
        w = [1] * L
        for p in pos:
            w[p] = 0
        _, _, gaps = wheel_gap_stats(w, 0)
        return f"rand_{'_'.join(str(g) for g in gaps)}", w
    return rng.choice(UNIFORM_WHEELS)


def _gen_axis2_suite(seed: int = 20260362, target_count: int = 1140) -> List[Axis2Case]:
    """Generate >= 1,140 randomized non-uniform wheel / div / dly / RPT / oversample timing configs."""
    rng = random.Random(seed)
    cases: List[Axis2Case] = []
    cid_num = 0

    def _add(
        fam: str,
        src: str,
        wname: str,
        wheel: List[int],
        strict_tol: Optional[float],
        static_ui: Dict[int, int],
        measure_mode: str,
        expected_iters: int,
        meta: Dict[str, Any],
    ) -> None:
        nonlocal cid_num
        cid_num += 1
        cases.append(
            Axis2Case(
                case_id=f"A2_{fam}_{cid_num:04d}",
                family=fam,
                source=src,
                wheel_name=wname,
                wheel=list(wheel),
                strict_rate_tol_pct=strict_tol,
                static_ui=dict(static_ui),
                measure_mode=measure_mode,
                expected_iters=expected_iters,
                meta=dict(meta),
            )
        )

    def _step_rate_for_div(wheel: List[int], target_div: int) -> float:
        d_min, d_max, gaps = wheel_gap_stats(wheel, 0)
        wd = len(wheel) // len(gaps) if d_max > d_min else d_min
        step_clks = max(1, wd * (1 + target_div))
        return CLOCK_HZ / step_clks

    # ------------------------------------------------------------------
    # Family F2A (260 cases): Single-shot `at_rate` with dly=0..7 & div=0..16 on ugly wheels
    # ------------------------------------------------------------------
    for i in range(260):
        wname, wheel = _rand_wheel(rng)
        d_min, d_max, gaps = wheel_gap_stats(wheel, 0)
        div_tgt = 0 if rng.random() < 0.5 else rng.randint(1, 16)
        n_toggles = rng.randint(1, 4)
        dly_ticks = rng.randint(0, 7)
        strict_tol = rng.choice([None, None, None, 2.0])

        avg_d = sum(gaps) / len(gaps)
        est_slots = (n_toggles + 2) * (1 + div_tgt) + (dly_ticks * (1 + div_tgt) + 3 if dly_ticks > 0 else 0) + 4
        est_clks = max(d_max * (1 + div_tgt) + 4, int(math.ceil(est_slots * avg_d * rng.uniform(1.1, 1.8))))
        target_hz = CLOCK_HZ / est_clks

        thread_attr = f" [step_rate={_step_rate_for_div(wheel, div_tgt):.3f} Hz]" if div_tgt > 0 else " [step_rate=60 MHz]"
        inner = ["            toggle sig;"]
        if dly_ticks > 0:
            inner.append(f"            delay {dly_ticks} {'slots' if div_tgt == 0 else 'ticks'};")
        for _ in range(n_toggles - 1):
            inner.append("            toggle sig;")

        src = (
            f"protocol a2_f2a_{i} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        sig: uio[0] push_pull init=0;\n"
            f"        done: uio[1] push_pull init=0;\n"
            f"    }}\n"
            f"    thread main{thread_attr} {{\n"
            f"        at_rate {target_hz:.3f} Hz {{\n"
            + "\n".join(inner) + "\n"
            f"        }}\n"
            f"        drive done = 1;\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        _add(
            "F2A_dly_div", src, wname, wheel, strict_tol, {}, "single_shot", 1,
            {"div_tgt": div_tgt, "dly_ticks": dly_ticks, "n_toggles": n_toggles, "gaps": gaps},
        )

    # ------------------------------------------------------------------
    # Family F2B (280 cases): `FLOW_RPT` inside `at_rate` (static, dynamic X, & hoisted across rate_start!)
    # ------------------------------------------------------------------
    for i in range(280):
        wname, wheel = _rand_wheel(rng)
        d_min, d_max, gaps = wheel_gap_stats(wheel, 0)
        div_tgt = 0 if rng.random() < 0.55 else rng.randint(1, 12)
        body_len = rng.randint(1, 4)
        rpt_cnt = rng.randint(1, 10)
        body_dly = rng.choice([0, 0, 1, 2, 3, 5, 7]) if div_tgt == 0 else 0
        mode_tag = "static"
        if i % 8 == 0:
            mode_tag = "dynamic_x"
        elif i % 8 == 1:
            mode_tag = "hoisted_rpt"
        strict_tol = rng.choice([None, None, None, 2.0])

        avg_d = sum(gaps) / len(gaps)
        est_body_slots = body_len * (1 + div_tgt) + (body_dly + 3 if body_dly > 0 else 0)
        eff_cnt_for_budget = 1 if mode_tag in ("dynamic_x", "hoisted_rpt") else rpt_cnt
        est_slots = (1 + div_tgt + 3) + eff_cnt_for_budget * est_body_slots + 3
        est_clks = max(d_max * (1 + div_tgt) + 4, int(math.ceil(est_slots * avg_d * rng.uniform(1.1, 1.7))))
        target_hz = CLOCK_HZ / est_clks

        thread_attr = f" [step_rate={_step_rate_for_div(wheel, div_tgt):.3f} Hz]" if div_tgt > 0 else " [step_rate=60 MHz]"
        rpt_body = ["                toggle sig;"] * body_len
        if body_dly > 0:
            rpt_body.append(f"                delay {body_dly} slots;")

        pre_lines: List[str] = []
        extra_pin = ""
        if mode_tag == "dynamic_x":
            pre_lines = [f"        counter n[X] = {max(2, rpt_cnt)};"]
            rpt_hdr = "repeat n"
        elif mode_tag == "hoisted_rpt":
            pre_lines = ["        drive aux = 1;"]
            extra_pin = "        aux: uio[2] push_pull init=0;\n"
            rpt_hdr = f"repeat {max(2, rpt_cnt)}"
        else:
            rpt_hdr = f"repeat {rpt_cnt}"

        src = (
            f"protocol a2_f2b_{i} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        sig: uio[0] push_pull init=0;\n"
            f"        done: uio[1] push_pull init=0;\n"
            f"{extra_pin}"
            f"    }}\n"
            f"    thread main{thread_attr} {{\n"
            + ("\n".join(pre_lines) + "\n" if pre_lines else "")
            + f"        at_rate {target_hz:.3f} Hz {{\n"
            f"            {rpt_hdr} {{\n"
            + "\n".join(rpt_body) + "\n"
            f"            }}\n"
            f"        }}\n"
            f"        drive done = 1;\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        _add(
            "F2B_rpt_inside", src, wname, wheel, strict_tol, {}, "single_shot", 1,
            {"div_tgt": div_tgt, "body_len": body_len, "rpt_cnt": rpt_cnt,
             "body_dly": body_dly, "mode_tag": mode_tag, "gaps": gaps},
        )

    # ------------------------------------------------------------------
    # Family F2C (240 cases): Looped `at_rate` (`repeat K { at_rate ... }` & `do { at_rate ... } while dec_nz`)
    # ------------------------------------------------------------------
    for i in range(240):
        wname, wheel = _rand_wheel(rng)
        d_min, d_max, gaps = wheel_gap_stats(wheel, 0)
        div_tgt = 0 if rng.random() < 0.5 else rng.randint(1, 16)
        iters = rng.randint(3, 8)
        n_toggles = rng.randint(1, 3)
        use_do_while = (i % 2 == 0)
        add_if_branch = (i % 3 == 0)
        strict_tol = rng.choice([None, None, None, 2.0])
        in0_v = rng.choice([0, 1])

        avg_d = sum(gaps) / len(gaps)
        est_slots = (n_toggles + (4 if add_if_branch else 1)) * (1 + div_tgt) + 4
        est_clks = max(d_max * (1 + div_tgt) + 4, int(math.ceil(est_slots * avg_d * rng.uniform(1.1, 1.65))))
        target_hz = CLOCK_HZ / est_clks

        thread_attr = f" [step_rate={_step_rate_for_div(wheel, div_tgt):.3f} Hz]" if div_tgt > 0 else " [step_rate=60 MHz]"
        inner = ["                toggle sig;"]
        for _ in range(n_toggles - 1):
            inner.append("                toggle aux;")
        if add_if_branch:
            inner.extend([
                "                if pin_high in0 {",
                "                    drive aux = 1;",
                "                    drive aux = 0;",
                "                } else {",
                "                    drive aux = 0;",
                "                }",
            ])

        if use_do_while:
            loop_code = (
                f"        counter c = {iters - 1};\n"
                f"        do {{\n"
                f"            at_rate {target_hz:.3f} Hz {{\n"
                + "\n".join(inner) + "\n"
                f"            }}\n"
                f"        }} while dec_nz(c);\n"
            )
        else:
            loop_code = (
                f"        repeat {iters} {{\n"
                f"            at_rate {target_hz:.3f} Hz {{\n"
                + "\n".join(inner) + "\n"
                f"            }}\n"
                f"        }}\n"
            )

        src = (
            f"protocol a2_f2c_{i} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        sig: uio[0] push_pull init=0;\n"
            f"        aux: uio[1] push_pull init=0;\n"
            f"        done: uio[2] push_pull init=0;\n"
            f"        in0: ui[0] input;\n"
            f"    }}\n"
            f"    thread main{thread_attr} {{\n"
            + loop_code +
            f"        drive done = 1;\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        _add(
            "F2C_loop_at_rate", src, wname, wheel, strict_tol, {0: in0_v}, "loop_iters", iters,
            {"div_tgt": div_tgt, "iters": iters, "do_while": use_do_while,
             "has_if": add_if_branch, "gaps": gaps},
        )

    # ------------------------------------------------------------------
    # Family F2D (180 cases): Oversample = 1..8 + strict_rate_tol_pct on non-uniform wheels
    # ------------------------------------------------------------------
    for i in range(180):
        wname, wheel = _rand_wheel(rng)
        d_min, d_max, gaps = wheel_gap_stats(wheel, 0)
        os_m = rng.randint(1, 8)
        div_tgt = rng.randint(0, 14)
        avg_d = sum(gaps) / len(gaps)
        bit_clks = max(4.0, avg_d * (1 + div_tgt) * os_m)
        jitter_fac = rng.choice([1.0, 1.004, 0.996, 1.012, 0.988])
        bitrate_hz = (CLOCK_HZ / bit_clks) * jitter_fac
        strict_tol = rng.choice([None, 2.0, 1.0])
        iters = rng.randint(3, 6)

        src = (
            f"protocol a2_f2d_{i} {{\n"
            f"    clock 60 MHz;\n"
            f"    bitrate {bitrate_hz:.3f} Hz;\n"
            f"    pins {{\n"
            f"        sig: uio[0] push_pull init=0;\n"
            f"        done: uio[1] push_pull init=0;\n"
            f"    }}\n"
            f"    thread main [oversample={os_m}] {{\n"
            f"        repeat {iters} {{\n"
            f"            at_rate bitrate {{\n"
            f"                toggle sig;\n"
            f"            }}\n"
            f"        }}\n"
            f"        drive done = 1;\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        _add(
            "F2D_oversample", src, wname, wheel, strict_tol, {}, "loop_iters", iters,
            {"oversample": os_m, "div_tgt": div_tgt, "bitrate_hz": bitrate_hz, "gaps": gaps},
        )

    # ------------------------------------------------------------------
    # Family F2E (180 cases): Multi-block CFG branches, counted loops, if/else counter overwrites
    # Targets BUG-P2A-07 (if/else linear const_reg_at), BUG-P2A-08 (pre-at_rate counter),
    # BUG-P2A-10 (strict_tol asymmetric arms on uniform wheels), plus general pulse+branch!
    # ------------------------------------------------------------------
    for i in range(180):
        wname, wheel = _rand_wheel(rng)
        d_min, d_max, gaps = wheel_gap_stats(wheel, 0)
        div_tgt = 0 if rng.random() < 0.6 else rng.randint(1, 8)
        variant = i % 5
        avg_d = sum(gaps) / len(gaps)

        if variant == 0:
            # BUG-P2A-07: if/else setting c=hi vs c=lo inside at_rate before do..while!
            c_hi = rng.randint(5, 10)
            c_lo = rng.randint(1, 2)
            est_slots = (4 + (c_lo + 1) * 2) * (1 + div_tgt) + 3
            est_clks = max(d_max * (1 + div_tgt) + 4, int(math.ceil(est_slots * avg_d * 1.25)))
            target_hz = CLOCK_HZ / est_clks
            thread_attr = f" [step_rate={_step_rate_for_div(wheel, div_tgt):.3f} Hz]" if div_tgt > 0 else " [step_rate=60 MHz]"
            src = (
                f"protocol a2_f2e_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        sig: uio[0] push_pull init=0;\n"
                f"        done: uio[1] push_pull init=0;\n"
                f"        in0: ui[0] input;\n"
                f"    }}\n"
                f"    thread main{thread_attr} {{\n"
                f"        counter c[X] = 0;\n"
                f"        at_rate {target_hz:.3f} Hz {{\n"
                f"            if pin_high in0 {{\n"
                f"                set c = {c_hi};\n"
                f"            }} else {{\n"
                f"                set c = {c_lo};\n"
                f"            }}\n"
                f"            do {{\n"
                f"                toggle sig;\n"
                f"            }} while dec_nz(c);\n"
                f"        }}\n"
                f"        drive done = 1;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            _add("F2E_branch_loop", src, wname, wheel, None, {0: 1}, "single_shot", 1,
                 {"variant": "ifelse_counter_overwrite", "c_hi": c_hi, "c_lo": c_lo, "gaps": gaps})
        elif variant == 1:
            # BUG-P2A-08: pre-at_rate counter used in do..while inside at_rate!
            c_val = rng.randint(4, 9)
            est_slots = 3 * (1 + div_tgt) + 2
            est_clks = max(d_max * (1 + div_tgt) + 4, int(math.ceil(est_slots * avg_d * 1.3)))
            target_hz = CLOCK_HZ / est_clks
            thread_attr = f" [step_rate={_step_rate_for_div(wheel, div_tgt):.3f} Hz]" if div_tgt > 0 else " [step_rate=60 MHz]"
            src = (
                f"protocol a2_f2e_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        sig: uio[0] push_pull init=0;\n"
                f"        done: uio[1] push_pull init=0;\n"
                f"    }}\n"
                f"    thread main{thread_attr} {{\n"
                f"        counter c = {c_val};\n"
                f"        at_rate {target_hz:.3f} Hz {{\n"
                f"            do {{\n"
                f"                toggle sig;\n"
                f"            }} while dec_nz(c);\n"
                f"        }}\n"
                f"        drive done = 1;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            _add("F2E_branch_loop", src, wname, wheel, None, {}, "single_shot", 1,
                 {"variant": "pre_at_rate_dowhile_counter", "c_val": c_val, "gaps": gaps})
        else:
            # Pulse + asymmetric if/else diamond inside at_rate (with optional strict_rate_tol_pct!)
            in0_v = rng.choice([0, 1])
            pulse_slots = rng.randint(1, 6)
            arm1_extra = rng.randint(2, 4)
            arm2_extra = 0
            strict_tol = 2.0 if (variant == 2) else None
            # For variant==2 on uniform wheels, target exact longest arm so strict_tol tests shorter arm!
            if variant == 2:
                wname, wheel = rng.choice(UNIFORM_WHEELS[2:6])
                d_min, d_max, gaps = wheel_gap_stats(wheel, 0)
                avg_d = sum(gaps) / len(gaps)
                div_tgt = rng.randint(1, 5)
                long_steps = 1 + arm1_extra
                est_clks = int(round(long_steps * (1 + div_tgt) * avg_d))
            else:
                est_slots = (2 + pulse_slots + arm1_extra + 3) * (1 + div_tgt)
                est_clks = max(d_max * (1 + div_tgt) + 4, int(math.ceil(est_slots * avg_d * rng.uniform(1.1, 1.6))))
            target_hz = CLOCK_HZ / max(1, est_clks)
            thread_attr = f" [step_rate={_step_rate_for_div(wheel, div_tgt):.3f} Hz]" if div_tgt > 0 else " [step_rate=60 MHz]"
            arm1 = "\n".join(["                toggle sig;"] * arm1_extra)
            pulse_unit = "slots" if div_tgt == 0 else "ticks"

            src = (
                f"protocol a2_f2e_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        sig: uio[0] push_pull init=0;\n"
                f"        aux: uio[1] push_pull init=0;\n"
                f"        done: uio[2] push_pull init=0;\n"
                f"        in0: ui[0] input;\n"
                f"    }}\n"
                f"    thread main{thread_attr} {{\n"
                f"        at_rate {target_hz:.3f} Hz {{\n"
                f"            pulse sig = 1 for {pulse_slots} {pulse_unit};\n"
                f"            if pin_high in0 {{\n"
                f"{arm1}\n"
                f"            }} else {{\n"
                f"                drive aux = 1;\n"
                f"            }}\n"
                f"        }}\n"
                f"        drive done = 1;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            _add("F2E_branch_loop", src, wname, wheel, strict_tol, {0: in0_v}, "single_shot", 1,
                 {"variant": "pulse_if_else", "div_tgt": div_tgt, "pulse_slots": pulse_slots, "gaps": gaps})

    # ------------------------------------------------------------------
    # Family F2F (120 cases): Two-step `repeat { at_rate R { drive sig=1; } at_rate R { drive sig=0; } }`
    # with explicit `step_rate` (div=0 and div>0, <=8 and >8 padded words, strict_tol on/off)
    # ------------------------------------------------------------------
    for i in range(120):
        wname, wheel = _rand_wheel(rng) if (i % 3 == 0) else rng.choice(UNIFORM_WHEELS[:6])
        d_min, d_max, gaps = wheel_gap_stats(wheel, 0)
        div_tgt = 0 if (i % 5 != 0) else rng.randint(1, 6)
        iters = rng.randint(3, 6)
        strict_tol = rng.choice([None, None, 2.0])
        avg_d = sum(gaps) / len(gaps)
        if div_tgt == 0:
            est_clks = rng.randint(max(12, d_max * 2 + 4), 240)
        else:
            est_clks = max(d_max * (1 + div_tgt) + 4, int(math.ceil((3 * (1 + div_tgt) + 2) * avg_d * rng.uniform(1.0, 1.8))))
        target_hz = CLOCK_HZ / est_clks
        thread_attr = f" [step_rate={_step_rate_for_div(wheel, div_tgt):.3f} Hz]" if div_tgt > 0 else " [step_rate=60 MHz]"

        src = (
            f"protocol a2_f2f_{i} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        sig: uio[0] push_pull init=0;\n"
            f"        done: uio[1] push_pull init=0;\n"
            f"    }}\n"
            f"    thread main{thread_attr} {{\n"
            f"        repeat {iters} {{\n"
            f"            at_rate {target_hz:.6f} Hz {{ drive sig = 1; }}\n"
            f"            at_rate {target_hz:.6f} Hz {{ drive sig = 0; }}\n"
            f"        }}\n"
            f"        drive done = 1;\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        _add(
            "F2F_repeat_two_step", src, wname, wheel, strict_tol, {}, "loop_iters", 2 * iters,
            {"div_tgt": div_tgt, "iters": iters, "gaps": gaps, "check_exact_edges": True},
        )

    return cases


def _first_rate_pc(case: Axis2Case, cp: CompiledProtocol) -> int:
    """Return the PC of the first bundle inside `at_rate` for single-shot measurement."""
    tb = cp.threads[0]
    if not tb.words32:
        return 0
    tag = case.meta.get("mode_tag") or case.meta.get("variant")
    if tag in ("dynamic_x", "ifelse_counter_overwrite", "pre_at_rate_dowhile_counter"):
        tx0, rx0, oe0, ss0, _, fl0, _, _ = _decode_word32(tb.words32[0])
        if fl0 in (FLOW_SET_X, FLOW_SET_Y) and tx0 == TX_NOP and rx0 == RX_NOP and oe0 == OE_KEEP and ss0 == SS_NONE:
            return 1
    if tag == "hoisted_rpt":
        # PC=0 is `drive aux = 1` (with hoisted FLOW_RPT!) which is BEFORE `rate_start`;
        # PC=1 is the first bundle inside `at_rate`!
        return 1 if len(tb.words32) > 1 else 0
    return 0


def _measure_axis2_cycles_from_sim(
    case: Axis2Case,
    cp: CompiledProtocol,
    sim: SimResult,
) -> Tuple[List[int], List[int], int]:
    """Return `(all_spans, steady_spans, header_offset_clks)` measured from commit/edge cycles.

    `header_offset_clks = first_sig_edge - t_first_rate_pc` (0 when PC=first_rate_pc itself
    toggles `sig`, or the exact pre-edge header duration when `at_rate` begins with `FLOW_RPT`
    or `jpin` before the first toggle of `sig`).
    """
    tb = cp.threads[0]
    done_idx = 1
    for pin_idx, en, tid, lane in cp.pinsel:
        if en and tid == 0 and tb.lane_map.get(lane) == "done":
            done_idx = pin_idx
            break

    sig_edges = extract_pin_state_edges(sim.uio_out_trace, sim.uio_oe_trace, 0)
    done_edges = extract_pin_state_edges(sim.uio_out_trace, sim.uio_oe_trace, done_idx)
    t_done = next((cyc for cyc, st in done_edges if st == "1"), None)

    if case.measure_mode == "loop_iters":
        tog_cycs = [cyc for cyc, _ in sig_edges[1:]]
        if not tog_cycs or t_done is None:
            return [], [], 0
        steady = [tog_cycs[k + 1] - tog_cycs[k] for k in range(len(tog_cycs) - 1)]
        final_span = t_done - tog_cycs[-1]
        return steady + [final_span], steady, 0
    else:
        first_pc = _first_rate_pc(case, cp)
        t_start = next((c.cycle for c in sim.commits if c.tid == 0 and c.pc == first_pc), None)
        if t_start is None or t_done is None:
            return [], [], 0
        t_first_sig = sig_edges[1][0] if len(sig_edges) > 1 else t_start
        hdr_off = t_first_sig - t_start
        span = t_done - t_start
        return [span], [span], hdr_off


def evaluate_axis2_case(case: Axis2Case) -> Dict[str, Any]:
    """Compile and evaluate one Axis 2 timing boundary case across ALL L wheel start phases."""
    try:
        cp = compile_protocol(
            case.source,
            filename=f"{case.case_id}.bproto",
            wheel_override=case.wheel,
            strict_rate_tol_pct=case.strict_rate_tol_pct,
        )
    except CompilerError as exc:
        return {
            "case_id": case.case_id,
            "family": case.family,
            "wheel_name": case.wheel_name,
            "wheel": list(case.wheel),
            "compiled": False,
            "error_type": type(exc).__name__,
            "error": str(exc),
        }

    assert cp.timing_reports, f"{case.case_id} compiled without timing_reports!"
    tr = cp.timing_reports[0]
    rep_min_path = min(r.min_path_cycles for r in cp.timing_reports)
    rep_worst_case = max(r.worst_case_cycles for r in cp.timing_reports)
    tb = cp.threads[0]
    L = len(cp.wheel)

    in0_vals = [0, 1] if (0 in case.static_ui) else [None]
    all_spans: List[int] = []
    steady_spans: List[int] = []
    phase_details: List[Dict[str, Any]] = []
    timed_out_any = False
    lost_edge_phases: List[int] = []

    for in0_v in in0_vals:
        sui = {0: in0_v} if in0_v is not None else {}
        for phi in range(L):
            sim = simulate_compiled_rtl_exact(
                cp,
                init_wheel_idx=phi,
                static_ui=sui,
                max_cycles=20000,
            )
            if sim.timed_out:
                timed_out_any = True
            spans, s_spans, hdr_off = _measure_axis2_cycles_from_sim(case, cp, sim)
            if case.meta.get("check_exact_edges") and len(spans) != case.expected_iters:
                lost_edge_phases.append(len(spans))
            all_spans.extend(spans)
            steady_spans.extend(s_spans)
            phase_details.append(
                {
                    "wheel_idx0": phi,
                    "in0": in0_v,
                    "spans": spans,
                    "steady_spans": s_spans,
                    "header_offset_clks": hdr_off,
                }
            )

    actual_max = max(all_spans) if all_spans else 0
    actual_min = min(all_spans) if all_spans else 0
    steady_max = max(steady_spans) if steady_spans else actual_max
    steady_min = min(steady_spans) if steady_spans else actual_min

    anomalies: List[Dict[str, Any]] = []
    if lost_edge_phases:
        anomalies.append(
            {
                "kind": "REPEAT_LOST_PULSES",
                "category": "UPPER_BOUND_FALSE_PASS",
                "expected_edges": case.expected_iters,
                "observed_edge_counts": lost_edge_phases,
            }
        )
    if timed_out_any or not all_spans:
        anomalies.append({"kind": "SIM_TIMEOUT_OR_EMPTY", "detail": f"timed_out={timed_out_any}, spans={len(all_spans)}"})
    else:
        if actual_max > rep_worst_case:
            tag = case.meta.get("mode_tag") or case.meta.get("variant") or "general"
            sub_kind = {
                "dynamic_x": "UPPER_BOUND_FALSE_PASS_DYNAMIC_RPT_X",
                "hoisted_rpt": "UPPER_BOUND_FALSE_PASS_HOISTED_RPT",
                "ifelse_counter_overwrite": "UPPER_BOUND_FALSE_PASS_IFELSE_CONST_REG",
                "pre_at_rate_dowhile_counter": "UPPER_BOUND_FALSE_PASS_EXT_DOWHILE_COUNTER",
            }.get(tag, "UPPER_BOUND_FALSE_PASS_OTHER")
            anomalies.append(
                {
                    "kind": sub_kind,
                    "category": "UPPER_BOUND_FALSE_PASS",
                    "actual_max": actual_max,
                    "reported_worst_case_cycles": rep_worst_case,
                    "overshoot_clks": actual_max - rep_worst_case,
                    "steady_max": steady_max,
                }
            )
        if actual_min < rep_min_path:
            anomalies.append(
                {
                    "kind": "LOWER_BOUND_OVERESTIMATE_LOOP_EXIT",
                    "category": "LOWER_BOUND_OVERESTIMATE",
                    "actual_min": actual_min,
                    "reported_min_path_cycles": rep_min_path,
                    "undershoot_clks": rep_min_path - actual_min,
                    "steady_min": steady_min,
                    "final_iter_only": (steady_min >= rep_min_path),
                }
            )
        if case.strict_rate_tol_pct is not None and tr.target_cycles > 0:
            worst_err = max(
                abs((actual_max - tr.target_cycles) / tr.target_cycles) * 100.0,
                abs((steady_min - tr.target_cycles) / tr.target_cycles) * 100.0,
            )
            if worst_err > case.strict_rate_tol_pct + 0.05:
                anomalies.append(
                    {
                        "kind": "STRICT_TOL_ACTUAL_BREACH",
                        "category": "STRICT_TOL_ACTUAL_BREACH",
                        "strict_rate_tol_pct": case.strict_rate_tol_pct,
                        "actual_worst_err_pct": round(worst_err, 4),
                        "target_cycles": round(tr.target_cycles, 3),
                        "actual_min": actual_min,
                        "steady_min": steady_min,
                        "actual_max": actual_max,
                    }
                )

    return {
        "case_id": case.case_id,
        "family": case.family,
        "wheel_name": case.wheel_name,
        "wheel": list(cp.wheel),
        "compiled": True,
        "passed": len(anomalies) == 0,
        "anomalies": anomalies,
        "div": tb.div,
        "d_min": tr.d_min,
        "d_max": tr.d_max,
        "target_cycles": round(tr.target_cycles, 4),
        "reported_min_path_cycles": rep_min_path,
        "reported_worst_case_cycles": rep_worst_case,
        "reported_achieved_cycles": tr.achieved_cycles,
        "actual_min": actual_min,
        "actual_max": actual_max,
        "steady_min": steady_min,
        "steady_max": steady_max,
        "rpt_loops_used": tb.rpt_loops_used,
        "reg_loops_used": tb.reg_loops_used,
        "dly_used": [((w >> 10) & 0x7) for w in tb.words32],
        "disassembly": list(tb.disassembly),
        "phase_details": phase_details,
        "meta": case.meta,
    }


# =============================================================================
# Single-Build Live v0.3.3 RTL Verification (iverilog + cocotb)
# =============================================================================
if os.environ.get("FUZZ_V036_COCOTB") == "1":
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

    @cocotb.test()
    async def test_fuzz_v036_live_rtl(dut):
        cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
        host = FastHost(dut, half=4)

        manifest_path = Path(os.environ["FUZZ_V036_RTL_MANIFEST"])
        out_path = Path(os.environ["FUZZ_V036_RTL_OUT"])
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

        a1_out: List[Dict[str, Any]] = []
        a2_out: List[Dict[str, Any]] = []

        # ----- Axis 1 Live RTL -----
        for item in manifest["axis1_cases"]:
            cid = item["case_id"]
            ast = parse_bproto(item["source"], filename=f"{cid}.bproto")
            cp = compile_protocol(
                item["source"],
                filename=f"{cid}.bproto",
                wheel_override=item.get("wheel_override"),
            )
            static_ui = {int(k): int(v) for k, v in item.get("static_ui", {}).items()}
            ext_low = int(item.get("static_uio_ext_low", 0))
            tx_fifos = {int(k): list(v) for k, v in item.get("tx_fifos", {}).items()}

            await hard_reset(dut, host)
            dut.uio_ext_low.value = ext_low
            host.set_ui_proto(static_ui)
            await ClockCycles(dut.clk, 4)
            await host.load_compiled(cp)
            for tid, words in tx_fifos.items():
                for w in words:
                    await host.write(D.thr_csr(tid, D.T_TXDATA), w & 0xFFFF)

            uio_pins = [p for p in ast.pins if p.bank == "uio"]
            od_mask = sum((1 << p.index) for p in uio_pins if p.mode == "open_drain")

            rtl_u_out: List[int] = []
            rtl_u_oe: List[int] = []
            od_viols = 0
            capturing = [True]

            async def _cap():
                nonlocal od_viols
                while capturing[0]:
                    await RisingEdge(dut.clk)
                    uo = int(dut.uio_out.value)
                    uoe = int(dut.uio_oe.value)
                    if (uoe & uo & od_mask) != 0:
                        od_viols += 1
                    rtl_u_out.append(uo)
                    rtl_u_oe.append(uoe)

            cap_t = cocotb.start_soon(_cap())
            await host.write(D.csr_addr(D.G_CTRL), cp.thread_mask)

            halted_rtl = False
            for _ in range(180):
                await ClockCycles(dut.clk, 30)
                ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
                if ctrl & 0x2:
                    halted_rtl = True
                    break
            capturing[0] = False
            await cap_t

            rtl_edges = {
                p.name: extract_pin_state_edges(rtl_u_out, rtl_u_oe, p.index)
                for p in uio_pins
            }
            rtl_trans = {pn: [st for _, st in es] for pn, es in rtl_edges.items()}

            def _rel_deltas(edges_map: Dict[str, List[Tuple[int, str]]]) -> Dict[str, List[Tuple[int, str]]]:
                first_change = None
                for es in edges_map.values():
                    if len(es) > 1:
                        c1 = es[1][0]
                        if first_change is None or c1 < first_change:
                            first_change = c1
                if first_change is None:
                    return {pn: [(0, es[0][1])] if es else [] for pn, es in edges_map.items()}
                out_m: Dict[str, List[Tuple[int, str]]] = {}
                for pn, es in edges_map.items():
                    if not es:
                        out_m[pn] = []
                    else:
                        out_m[pn] = [(0, es[0][1])] + [(c - first_change, st) for c, st in es[1:]]
                return out_m

            rtl_rel = _rel_deltas(rtl_edges)
            sim_matched_exact = False
            sim_matched_trans = False
            for phi in range(len(cp.wheel)):
                sim = simulate_compiled_rtl_exact(
                    cp,
                    init_wheel_idx=phi,
                    static_ui=static_ui,
                    static_uio_ext_low=ext_low,
                    tx_fifos=tx_fifos,
                    od_uio_mask=od_mask,
                    max_cycles=8000,
                )
                sim_edges = {
                    p.name: extract_pin_state_edges(sim.uio_out_trace, sim.uio_oe_trace, p.index)
                    for p in uio_pins
                }
                sim_trans = {pn: [st for _, st in es] for pn, es in sim_edges.items()}
                if sim_trans == rtl_trans:
                    sim_matched_trans = True
                if _rel_deltas(sim_edges) == rtl_rel:
                    sim_matched_exact = True
                    break

            pin_stim: Dict[str, int] = {}
            for p in ast.pins:
                if p.bank == "ui" and p.index in static_ui:
                    pin_stim[p.name] = static_ui[p.index]
                elif p.bank == "uio" and p.mode == "open_drain" and ((ext_low >> p.index) & 1):
                    pin_stim[p.name] = 0
            ref = interpret_protocol(
                ast,
                tx_fifos=tx_fifos,
                pin_stimulus=pin_stim,
                step_clks={0: cp.threads[0].step_clks},
                wheel_d={0: cp.threads[0].wheel_period},
            )
            ref_tr = ref.threads[0]
            pin_by_name_rtl = {p.name: p for p in ast.pins}
            ref_mismatches = []
            intentional_rtl_packs = []
            for pn in ref_tr.driven_pins:
                if pn in rtl_trans and rtl_trans[pn] != ref_tr.per_pin_transitions[pn]:
                    p_obj = pin_by_name_rtl[pn]
                    ref_t = ref_tr.per_pin_transitions[pn]
                    rtl_t = rtl_trans[pn]
                    if (
                        (p_obj.init == "hiz" or (p_obj.init is None and p_obj.mode == "bidir"))
                        and ref_t[:3] == ["Z", "0", "1"]
                        and rtl_t == ["Z"] + ref_t[2:]
                    ):
                        intentional_rtl_packs.append(
                            {"kind": "intentional_reset_hiz_pack", "pin": pn, "rtl": rtl_t, "ref": ref_t}
                        )
                    else:
                        ref_mismatches.append(
                            {"pin": pn, "rtl": rtl_t, "ref": ref_t}
                        )

            a1_out.append(
                {
                    "case_id": cid,
                    "family": item["family"],
                    "halted": halted_rtl,
                    "od_violations": od_viols,
                    "sim_rtl_exact_match": sim_matched_exact,
                    "sim_rtl_trans_match": sim_matched_trans,
                    "rtl_matches_ref": (len(ref_mismatches) == 0 and halted_rtl == ref_tr.halted and od_viols == 0),
                    "ref_mismatches": ref_mismatches,
                    "intentional_reset_hiz_packs": intentional_rtl_packs,
                    "rtl_transitions": rtl_trans,
                }
            )

        # ----- Axis 2 Live RTL -----
        for item in manifest["axis2_cases"]:
            cid = item["case_id"]
            cp = compile_protocol(
                item["source"],
                filename=f"{cid}.bproto",
                wheel_override=item["wheel"],
                strict_rate_tol_pct=item.get("strict_rate_tol_pct"),
            )
            tr = cp.timing_reports[0]
            tb = cp.threads[0]
            static_ui = {int(k): int(v) for k, v in item.get("static_ui", {}).items()}
            case_obj = Axis2Case(
                case_id=cid,
                family=item["family"],
                source=item["source"],
                wheel_name="",
                wheel=list(item["wheel"]),
                strict_rate_tol_pct=item.get("strict_rate_tol_pct"),
                static_ui=static_ui,
                measure_mode=item["measure_mode"],
                meta=dict(item.get("meta", {})),
            )

            await hard_reset(dut, host)
            host.set_ui_proto(static_ui)
            await ClockCycles(dut.clk, 4)
            await host.load_compiled(cp)

            rtl_u_out = []
            rtl_u_oe = []
            capturing = [True]

            async def _cap2():
                while capturing[0]:
                    await RisingEdge(dut.clk)
                    rtl_u_out.append(int(dut.uio_out.value))
                    rtl_u_oe.append(int(dut.uio_oe.value))

            cap_t = cocotb.start_soon(_cap2())
            await host.write(D.csr_addr(D.G_CTRL), cp.thread_mask)

            halted_rtl = False
            for _ in range(300):
                await ClockCycles(dut.clk, 40)
                ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
                if ctrl & 0x2:
                    halted_rtl = True
                    break
            capturing[0] = False
            await cap_t

            done_idx = 1
            for pin_idx, en, tid, lane in cp.pinsel:
                if en and tid == 0 and tb.lane_map.get(lane) == "done":
                    done_idx = pin_idx
                    break

            sig_edges = extract_pin_state_edges(rtl_u_out, rtl_u_oe, 0)
            done_edges = extract_pin_state_edges(rtl_u_out, rtl_u_oe, done_idx)
            t_done = next((cyc for cyc, st in done_edges if st == "1"), None)
            tog_cycs = [cyc for cyc, _ in sig_edges[1:]]

            if item["measure_mode"] == "loop_iters":
                rtl_wire_spans = [tog_cycs[k + 1] - tog_cycs[k] for k in range(len(tog_cycs) - 1)]
                if tog_cycs and t_done is not None:
                    rtl_wire_spans.append(t_done - tog_cycs[-1])
            else:
                rtl_wire_spans = [t_done - tog_cycs[0]] if (tog_cycs and t_done is not None) else []

            exact_clock_match = False
            matched_phi = None
            rtl_full_spans: List[int] = list(rtl_wire_spans)
            for phi in range(len(cp.wheel)):
                sim = simulate_compiled_rtl_exact(
                    cp, init_wheel_idx=phi, static_ui=static_ui, max_cycles=20000
                )
                s_sig = extract_pin_state_edges(sim.uio_out_trace, sim.uio_oe_trace, 0)
                s_done = extract_pin_state_edges(sim.uio_out_trace, sim.uio_oe_trace, done_idx)
                s_t_done = next((cyc for cyc, st in s_done if st == "1"), None)
                s_togs = [cyc for cyc, _ in s_sig[1:]]
                if item["measure_mode"] == "loop_iters":
                    s_wire_spans = [s_togs[k + 1] - s_togs[k] for k in range(len(s_togs) - 1)]
                    if s_togs and s_t_done is not None:
                        s_wire_spans.append(s_t_done - s_togs[-1])
                else:
                    s_wire_spans = [s_t_done - s_togs[0]] if (s_togs and s_t_done is not None) else []

                if s_wire_spans == rtl_wire_spans and len(rtl_wire_spans) > 0:
                    exact_clock_match = True
                    matched_phi = phi
                    # Add verified header offset (0 for loop_iters, or exact PC=start -> first sig edge for single_shot)
                    full_s, _, hdr_off = _measure_axis2_cycles_from_sim(case_obj, cp, sim)
                    if item["measure_mode"] == "single_shot" and rtl_wire_spans:
                        rtl_full_spans = [rtl_wire_spans[0] + hdr_off]
                        assert rtl_full_spans == full_s
                    break

            a2_out.append(
                {
                    "case_id": cid,
                    "family": item["family"],
                    "wheel": list(cp.wheel),
                    "div": tb.div,
                    "halted": halted_rtl,
                    "rtl_wire_spans": rtl_wire_spans,
                    "rtl_full_spans": rtl_full_spans,
                    "sim_exact_0clk_match": exact_clock_match,
                    "matched_phi": matched_phi,
                    "reported_min_path_cycles": min(r.min_path_cycles for r in cp.timing_reports),
                    "reported_worst_case_cycles": max(r.worst_case_cycles for r in cp.timing_reports),
                    "rtl_upper_violation": bool(rtl_full_spans and max(rtl_full_spans) > max(r.worst_case_cycles for r in cp.timing_reports)),
                    "rtl_lower_violation": bool(rtl_full_spans and min(rtl_full_spans) < min(r.min_path_cycles for r in cp.timing_reports)),
                }
            )

        out_path.write_text(
            json.dumps({"axis1_rtl": a1_out, "axis2_rtl": a2_out}, indent=2) + "\n",
            encoding="utf-8",
        )


def run_live_rtl_batch(
    axis1_selected: Sequence[Axis1Case],
    axis2_selected: Sequence[Axis2Case],
) -> Dict[str, Any]:
    """Run single-build iverilog + cocotb live RTL verification in a temp workspace."""
    work_dir = Path(tempfile.gettempdir()) / f"fuzz_compiler_adv_v036_{os.getpid()}"
    if work_dir.exists():
        shutil.rmtree(work_dir)
    work_dir.mkdir(parents=True, exist_ok=True)

    manifest_path = work_dir / "manifest.json"
    rtl_out_path = work_dir / "rtl_out.json"

    manifest = {
        "axis1_cases": [
            {
                "case_id": c.case_id,
                "family": c.family,
                "source": c.source,
                "static_ui": {str(k): v for k, v in c.static_ui.items()},
                "static_uio_ext_low": c.static_uio_ext_low,
                "tx_fifos": {str(k): v for k, v in c.tx_fifos.items()},
                "wheel_override": c.wheel_override,
            }
            for c in axis1_selected
        ],
        "axis2_cases": [
            {
                "case_id": c.case_id,
                "family": c.family,
                "source": c.source,
                "wheel": list(c.wheel),
                "strict_rate_tol_pct": c.strict_rate_tol_pct,
                "static_ui": {str(k): v for k, v in c.static_ui.items()},
                "measure_mode": c.measure_mode,
                "meta": c.meta,
            }
            for c in axis2_selected
        ],
    }
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    mk_content = f"""SIM ?= icarus
TOPLEVEL_LANG ?= verilog
REPO_ROOT = {_REPO_ROOT}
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
SIM_BUILD = {work_dir}/sim_build
RESULTS_XML = {work_dir}/results.xml
TOPLEVEL = tb_v02
COCOTB_TEST_MODULES = fuzz_compiler_adversarial_v036

include $(shell cocotb-config --makefiles)/Makefile.sim
"""
    (work_dir / "Makefile").write_text(mk_content, encoding="utf-8")

    env = os.environ.copy()
    env["FUZZ_V036_COCOTB"] = "1"
    env["FUZZ_V036_RTL_MANIFEST"] = str(manifest_path)
    env["FUZZ_V036_RTL_OUT"] = str(rtl_out_path)
    env["COCOTB_RESULTS_FILE"] = str(work_dir / "results.xml")
    env["PYTHONPATH"] = os.pathsep.join(
        [
            str(_VERIF_DIR),
            str(_V02_DIR / "compiler"),
            str(_SW_DIR),
            str(_SPEC_DIR),
            str(_REPO_ROOT),
            env.get("PYTHONPATH", ""),
        ]
    )

    try:
        proc = subprocess.run(
            ["make", "-C", str(work_dir)],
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
    finally:
        shutil.rmtree(work_dir, ignore_errors=True)


# =============================================================================
# Full Campaign Driver & Bug Distiller
# =============================================================================
def _pick_live_cases_axis1(
    cases: Sequence[Axis1Case],
    results: Sequence[Dict[str, Any]],
    count: int = 48,
) -> List[Axis1Case]:
    """Select >= 48 gnarliest compiled Axis 1 programs (all distinct bug classes + clean stress)."""
    case_map = {c.case_id: c for c in cases}
    selected_ids: List[str] = []

    kind_counts: Dict[str, int] = {}
    for r in results:
        if not r.get("compiled"):
            continue
        for a in r.get("anomalies", []):
            k = a["kind"]
            if kind_counts.get(k, 0) < 3 and r["case_id"] not in selected_ids:
                selected_ids.append(r["case_id"])
                kind_counts[k] = kind_counts.get(k, 0) + 1

    by_fam: Dict[str, List[Dict[str, Any]]] = {}
    for r in results:
        if r.get("compiled") and r.get("passed") and r["case_id"] not in selected_ids:
            by_fam.setdefault(r["family"], []).append(r)
    for fam in by_fam:
        by_fam[fam].sort(key=lambda x: len(x.get("disassembly", [])), reverse=True)

    fams = sorted(by_fam.keys())
    idx = 0
    while len(selected_ids) < count and fams:
        progressed = False
        for fam in fams:
            if idx < len(by_fam[fam]) and len(selected_ids) < count:
                selected_ids.append(by_fam[fam][idx]["case_id"])
                progressed = True
        if not progressed:
            break
        idx += 1

    for r in results:
        if len(selected_ids) >= count:
            break
        if r.get("compiled") and r["case_id"] not in selected_ids:
            selected_ids.append(r["case_id"])

    return [case_map[cid] for cid in selected_ids]


def _pick_live_cases_axis2(
    cases: Sequence[Axis2Case],
    results: Sequence[Dict[str, Any]],
    count: int = 48,
) -> List[Axis2Case]:
    """Select >= 48 tightest/ugliest compiled Axis 2 configs (all bug classes + tightest non-uniform)."""
    case_map = {c.case_id: c for c in cases}
    selected_ids: List[str] = []

    kind_counts: Dict[str, int] = {}
    for r in results:
        if not r.get("compiled"):
            continue
        if r.get("actual_max", 0) <= 0 or r.get("actual_max", 0) > 2500:
            continue
        for a in r.get("anomalies", []):
            k = a["kind"]
            if kind_counts.get(k, 0) < 3 and r["case_id"] not in selected_ids:
                selected_ids.append(r["case_id"])
                kind_counts[k] = kind_counts.get(k, 0) + 1

    cands = [
        r
        for r in results
        if r.get("compiled")
        and r.get("passed")
        and r["case_id"] not in selected_ids
        and r.get("actual_max", 0) > 0
        and r.get("actual_max", 0) <= 2500
    ]
    cands.sort(
        key=lambda r: (
            0 if r.get("d_max", 0) > r.get("d_min", 0) else 1,
            abs(r.get("reported_worst_case_cycles", 0) - r.get("actual_max", 0)),
            -(r.get("rpt_loops_used", 0) + (1 if any(d > 0 for d in r.get("dly_used", [])) else 0)),
            r["case_id"],
        )
    )
    seen_wheels: Dict[str, int] = {}
    for r in cands:
        if len(selected_ids) >= count:
            break
        wn = r["wheel_name"]
        if seen_wheels.get(wn, 0) < 3:
            selected_ids.append(r["case_id"])
            seen_wheels[wn] = seen_wheels.get(wn, 0) + 1
    for r in cands:
        if len(selected_ids) >= count:
            break
        if r["case_id"] not in selected_ids:
            selected_ids.append(r["case_id"])

    return [case_map[cid] for cid in selected_ids]


def run_full_campaign(
    *,
    axis1_count: int = 580,
    axis2_count: int = 1140,
    rtl_a1_count: int = 48,
    rtl_a2_count: int = 48,
    run_rtl: bool = True,
    save_json: bool = True,
    seed_a1: int = 20260361,
    seed_a2: int = 20260362,
) -> Dict[str, Any]:
    """Execute Axis 1 + Axis 2 + Live RTL verification and write structured JSON report."""
    t0 = time.monotonic()

    # ----- Axis 1 -----
    a1_cases = _gen_axis1_suite(seed=seed_a1, target_count=axis1_count)
    a1_results = [evaluate_axis1_case(c) for c in a1_cases]
    a1_case_map = {c.case_id: c for c in a1_cases}

    a1_compiled = [r for r in a1_results if r.get("compiled")]
    a1_failed = [r for r in a1_compiled if not r.get("passed")]
    a1_passed = [r for r in a1_compiled if r.get("passed")]
    a1_intentional_pack = [r for r in a1_compiled if r.get("intentional_notes")]

    a1_bugs_by_kind: Dict[str, List[Dict[str, Any]]] = {}
    for r in a1_failed:
        for a in r["anomalies"]:
            a1_bugs_by_kind.setdefault(a["kind"], []).append(
                {
                    "case_id": r["case_id"],
                    "family": r["family"],
                    "anomaly": a,
                    "lane_map": r["lane_map"],
                    "disassembly": r["disassembly"],
                    "source": a1_case_map[r["case_id"]].source,
                    "static_ui": a1_case_map[r["case_id"]].static_ui,
                    "static_uio_ext_low": a1_case_map[r["case_id"]].static_uio_ext_low,
                    "tx_fifos": a1_case_map[r["case_id"]].tx_fifos,
                }
            )

    a1_minimal_reproducers: Dict[str, Dict[str, Any]] = {}
    for kind, items in sorted(a1_bugs_by_kind.items()):
        items.sort(key=lambda x: len(x["source"]))
        a1_minimal_reproducers[kind] = {
            "count": len(items),
            "sample_case_ids": [x["case_id"] for x in items[:5]],
            "minimal_reproducer": items[0],
        }

    # ----- Axis 2 -----
    a2_cases = _gen_axis2_suite(seed=seed_a2, target_count=axis2_count)
    a2_results = [evaluate_axis2_case(c) for c in a2_cases]
    a2_case_map = {c.case_id: c for c in a2_cases}

    a2_compiled = [r for r in a2_results if r.get("compiled")]
    a2_failed = [r for r in a2_compiled if not r.get("passed")]
    a2_passed = [r for r in a2_compiled if r.get("passed")]

    a2_bugs_by_kind: Dict[str, List[Dict[str, Any]]] = {}
    upper_count = 0
    lower_count = 0
    strict_count = 0
    for r in a2_failed:
        for a in r["anomalies"]:
            cat = a.get("category", a["kind"])
            if cat == "UPPER_BOUND_FALSE_PASS":
                upper_count += 1
            elif cat == "LOWER_BOUND_OVERESTIMATE":
                lower_count += 1
            elif cat == "STRICT_TOL_ACTUAL_BREACH":
                strict_count += 1
            a2_bugs_by_kind.setdefault(a["kind"], []).append(
                {
                    "case_id": r["case_id"],
                    "family": r["family"],
                    "wheel_name": r["wheel_name"],
                    "wheel": r["wheel"],
                    "div": r["div"],
                    "d_min": r["d_min"],
                    "d_max": r["d_max"],
                    "strict_rate_tol_pct": a2_case_map[r["case_id"]].strict_rate_tol_pct,
                    "anomaly": a,
                    "reported_min_path_cycles": r["reported_min_path_cycles"],
                    "reported_worst_case_cycles": r["reported_worst_case_cycles"],
                    "actual_min": r["actual_min"],
                    "actual_max": r["actual_max"],
                    "steady_min": r["steady_min"],
                    "steady_max": r["steady_max"],
                    "disassembly": r["disassembly"],
                    "source": a2_case_map[r["case_id"]].source,
                }
            )

    a2_minimal_reproducers: Dict[str, Dict[str, Any]] = {}
    for kind, items in sorted(a2_bugs_by_kind.items()):
        items.sort(key=lambda x: len(x["source"]))
        a2_minimal_reproducers[kind] = {
            "count": len(items),
            "sample_case_ids": [x["case_id"] for x in items[:5]],
            "minimal_reproducer": items[0],
        }

    # ----- Live v0.3.3 RTL Verification (iverilog + cocotb) -----
    rtl_doc: Dict[str, Any] = {"axis1_rtl": [], "axis2_rtl": []}
    if run_rtl:
        a1_sel = _pick_live_cases_axis1(a1_cases, a1_results, count=rtl_a1_count)
        a2_sel = _pick_live_cases_axis2(a2_cases, a2_results, count=rtl_a2_count)
        rtl_doc = run_live_rtl_batch(a1_sel, a2_sel)

    a1_rtl = rtl_doc["axis1_rtl"]
    a2_rtl = rtl_doc["axis2_rtl"]

    elapsed_s = round(time.monotonic() - t0, 2)
    report: Dict[str, Any] = {
        "campaign": "v0.3.6-polish Adversarial Compiler & Timing Fuzzer (Post-Fix Verification)",
        "elapsed_seconds": elapsed_s,
        "axis1_cfg_oe_hiz": {
            "generated_total": len(a1_cases),
            "compiled_total": len(a1_compiled),
            "rejected_total": len(a1_cases) - len(a1_compiled),
            "passed_total": len(a1_passed),
            "failed_total": len(a1_failed),
            "od_hardware_violations": sum(
                1 for r in a1_failed if any(a["kind"] == "OD_PUSH_PULL_1" for a in r["anomalies"])
            ),
            "intentional_reset_hiz_pack": {
                "count": len(a1_intentional_pack),
                "rationale": (
                    "scheduler.py intentionally packs first enable_oe + drive from reset "
                    "init=hiz (required by eth_10baset_fd.bproto) so the bus transitions "
                    "cleanly Z -> 1 without emitting a spurious reset-latch 0 pulse."
                ),
                "case_ids": [r["case_id"] for r in a1_intentional_pack],
            },
            "bug_kind_counts": {k: v["count"] for k, v in a1_minimal_reproducers.items()},
            "minimal_reproducers": a1_minimal_reproducers,
            "live_rtl": {
                "executed_total": len(a1_rtl),
                "sim_rtl_exact_matches": sum(1 for x in a1_rtl if x["sim_rtl_exact_match"]),
                "sim_rtl_trans_matches": sum(1 for x in a1_rtl if x["sim_rtl_trans_match"]),
                "rtl_od_violations": sum(x["od_violations"] for x in a1_rtl),
                "rtl_matches_ref_total": sum(1 for x in a1_rtl if x["rtl_matches_ref"]),
                "rtl_ref_mismatches_total": sum(1 for x in a1_rtl if not x["rtl_matches_ref"]),
                "rtl_intentional_reset_hiz_packs": sum(
                    1 for x in a1_rtl if x.get("intentional_reset_hiz_packs")
                ),
                "cases": a1_rtl,
            },
        },
        "axis2_wheel_div_timing": {
            "generated_total": len(a2_cases),
            "compiled_total": len(a2_compiled),
            "rejected_total": len(a2_cases) - len(a2_compiled),
            "passed_total": len(a2_passed),
            "failed_total": len(a2_failed),
            "upper_bound_false_passes": upper_count,
            "lower_bound_overestimates": lower_count,
            "strict_tol_breaches": strict_count,
            "bug_kind_counts": {k: v["count"] for k, v in a2_minimal_reproducers.items()},
            "minimal_reproducers": a2_minimal_reproducers,
            "live_rtl": {
                "executed_total": len(a2_rtl),
                "sim_rtl_0clk_exact_matches": sum(1 for x in a2_rtl if x["sim_exact_0clk_match"]),
                "rtl_upper_violations": sum(1 for x in a2_rtl if x["rtl_upper_violation"]),
                "rtl_lower_violations": sum(1 for x in a2_rtl if x["rtl_lower_violation"]),
                "cases": a2_rtl,
            },
        },
    }

    if save_json:
        RESULTS_DIR.mkdir(parents=True, exist_ok=True)
        RESULTS_JSON.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    return report


# =============================================================================
# Pytest Entry Points (guarded off during cocotb invocation)
# =============================================================================
if os.environ.get("FUZZ_V036_COCOTB") != "1":
    _CACHED_REPORT: Optional[Dict[str, Any]] = None

    def _get_report() -> Dict[str, Any]:
        global _CACHED_REPORT
        if _CACHED_REPORT is None:
            _CACHED_REPORT = run_full_campaign(
                axis1_count=580,
                axis2_count=1140,
                rtl_a1_count=48,
                rtl_a2_count=48,
                run_rtl=True,
                save_json=True,
            )
        return _CACHED_REPORT

    def test_live_rtl_oracle_exact_fidelity():
        """Verify our independent BarrelCoreSim matches frozen v0.3.3 RTL +-0 clocks on all live runs."""
        rep = _get_report()
        a1_rtl = rep["axis1_cfg_oe_hiz"]["live_rtl"]
        a2_rtl = rep["axis2_wheel_div_timing"]["live_rtl"]
        assert a1_rtl["executed_total"] >= 40
        assert a2_rtl["executed_total"] >= 40
        assert a1_rtl["rtl_od_violations"] == 0, "Hardware open-drain violation observed in live RTL!"
        assert a1_rtl["rtl_ref_mismatches_total"] == 0, (
            f"Axis 1 live RTL != ref_interp on {a1_rtl['rtl_ref_mismatches_total']} cases"
        )
        assert a1_rtl["sim_rtl_exact_matches"] == a1_rtl["executed_total"], (
            f"Axis 1 BarrelCoreSim != live RTL on {a1_rtl['executed_total'] - a1_rtl['sim_rtl_exact_matches']} cases"
        )
        assert a2_rtl["sim_rtl_0clk_exact_matches"] == a2_rtl["executed_total"], (
            f"Axis 2 BarrelCoreSim != live RTL (+-0 clks) on {a2_rtl['executed_total'] - a2_rtl['sim_rtl_0clk_exact_matches']} cases"
        )
        assert a2_rtl["rtl_upper_violations"] == 0
        assert a2_rtl["rtl_lower_violations"] == 0

    def test_axis1_cfg_oe_hiz_zero_compiler_bugs():
        """Axis 1: >= 500 multi-pin CFG/OE/Hi-Z/side-set/forward-join programs with 0 real compiler bugs."""
        rep = _get_report()
        a1 = rep["axis1_cfg_oe_hiz"]
        assert a1["generated_total"] >= 500
        assert a1["od_hardware_violations"] == 0
        assert a1["failed_total"] == 0, (
            f"Axis 1 found {a1['failed_total']} compiler mismatches across "
            f"{a1['bug_kind_counts']} (see {RESULTS_JSON.name})"
        )
        assert a1["bug_kind_counts"] == {}

    def test_axis2_wheel_div_timing_zero_bound_violations():
        """Axis 2: >= 1,000 non-uniform wheel/div/RPT/dly/oversample configs with 0 bound mismatches."""
        rep = _get_report()
        a2 = rep["axis2_wheel_div_timing"]
        assert a2["generated_total"] >= 1000
        assert a2["failed_total"] == 0
        assert a2["upper_bound_false_passes"] == 0, (
            f"Axis 2 found {a2['upper_bound_false_passes']} upper-bound false passes "
            f"across {a2['bug_kind_counts']} (see {RESULTS_JSON.name})"
        )
        assert a2["lower_bound_overestimates"] == 0, (
            f"Axis 2 found {a2['lower_bound_overestimates']} lower-bound overestimates (see {RESULTS_JSON.name})"
        )
        assert a2["strict_tol_breaches"] == 0, (
            f"Axis 2 found {a2['strict_tol_breaches']} strict_rate_tol_pct breaches (see {RESULTS_JSON.name})"
        )


def _print_summary(rep: Dict[str, Any]) -> None:
    a1 = rep["axis1_cfg_oe_hiz"]
    a2 = rep["axis2_wheel_div_timing"]
    print("=" * 78)
    print(f"BRAAVOS v0.3.6 Adversarial Compiler & Timing Fuzzer ({rep['elapsed_seconds']}s)")
    print("=" * 78)
    print(
        f"[Axis 1 — CFG/OE/Hi-Z/Side-Set] generated={a1['generated_total']} "
        f"compiled={a1['compiled_total']} passed={a1['passed_total']} failed={a1['failed_total']} "
        f"intentional_reset_hiz_pack={a1['intentional_reset_hiz_pack']['count']} "
        f"od_hw_viols={a1['od_hardware_violations']}"
    )
    if a1["bug_kind_counts"]:
        print("  Axis 1 bug classes:")
        for k, cnt in sorted(a1["bug_kind_counts"].items()):
            print(f"    - {k}: {cnt}")
    r1 = a1["live_rtl"]
    print(
        f"  Axis 1 Live RTL: {r1['executed_total']} run | "
        f"sim==RTL exact: {r1['sim_rtl_exact_matches']}/{r1['executed_total']} | "
        f"RTL==ref: {r1['rtl_matches_ref_total']}/{r1['executed_total']} | "
        f"OD viols: {r1['rtl_od_violations']}"
    )
    print("-" * 78)
    print(
        f"[Axis 2 — Non-Uniform Wheel/div Timing] generated={a2['generated_total']} "
        f"compiled={a2['compiled_total']} passed={a2['passed_total']} failed={a2['failed_total']} "
        f"(upper={a2['upper_bound_false_passes']}, lower={a2['lower_bound_overestimates']}, "
        f"strict_tol={a2['strict_tol_breaches']})"
    )
    if a2["bug_kind_counts"]:
        print("  Axis 2 bug classes:")
        for k, cnt in sorted(a2["bug_kind_counts"].items()):
            print(f"    - {k}: {cnt}")
    r2 = a2["live_rtl"]
    print(
        f"  Axis 2 Live RTL: {r2['executed_total']} run | "
        f"sim==RTL +-0clk exact: {r2['sim_rtl_0clk_exact_matches']}/{r2['executed_total']} | "
        f"RTL upper viols: {r2['rtl_upper_violations']} | RTL lower viols: {r2['rtl_lower_violations']}"
    )
    print(f"\nResults saved to: {RESULTS_JSON.name}")


if __name__ == "__main__":
    report = run_full_campaign(
        axis1_count=580,
        axis2_count=1140,
        rtl_a1_count=48,
        rtl_a2_count=48,
        run_rtl=True,
        save_json=True,
    )
    _print_summary(report)
    a1 = report["axis1_cfg_oe_hiz"]
    a2 = report["axis2_wheel_div_timing"]
    bad = (
        a1["failed_total"]
        + a1["od_hardware_violations"]
        + a1["live_rtl"]["rtl_od_violations"]
        + a1["live_rtl"]["rtl_ref_mismatches_total"]
        + (a1["live_rtl"]["executed_total"] - a1["live_rtl"]["sim_rtl_exact_matches"])
        + a2["failed_total"]
        + a2["upper_bound_false_passes"]
        + a2["lower_bound_overestimates"]
        + a2["strict_tol_breaches"]
        + a2["live_rtl"]["rtl_upper_violations"]
        + a2["live_rtl"]["rtl_lower_violations"]
        + (a2["live_rtl"]["executed_total"] - a2["live_rtl"]["sim_rtl_0clk_exact_matches"])
    )
    raise SystemExit(1 if bad > 0 else 0)
