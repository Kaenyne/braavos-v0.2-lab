#!/usr/bin/env python3
"""Constrained-Random Multi-Thread Differential Fuzzer for BRAAVOS v0.2 Hybrid.

Pairs an independent cycle-accurate Python Golden Model of:
  - `braavos_v02_barrel_core` (4 threads, 8-entry TDM wheel, 4-stage pipeline,
    32-bit VLIW bundle, zero-overhead RPT + EX-to-IF forwarding, dynamic OE,
    hardware open-drain enforcement, 4x16 TX/RX FIFOs, CRC taps)
  - `braavos_v02_pin_fe` (crossbar, 4x LUT4 Pin-CLC + sustain + trap,
    6-rule Wildcard TCAM + priority + pulse/hold overrides + mini-FSM + trap,
    24-bit timestamp counter & event capture)

against live `iverilog` + `cocotb` simulation using the real IHP SRAM models
(`RM_IHPSG13_1P_512x16_c2_bm_bist`) across 100+ randomized multi-thread programs
exercising:
  - All TDM wheels: [0,1,2,3], [0,1,2], [0,1,0,2], [0,0,0,0] Turbo, and 6-8 slot wheels
  - Zero-overhead hardware RPT loops (including d=1 Turbo EX-to-IF forwarding!)
  - Dynamic per-instruction OE switching & hardware open-drain enforcement
  - All TX/RX/OE/SS/CRC/FLOW opcodes (DIFF_PEEK, DIFF_SHIFT, SAMP_DIFF, ARB_CHK,
    JNZ_X/Y, JPIN, JFLAG, WAIT, WAIT_60, PULL_WAIT, IRQ, HALT, dly)
  - 4x LUT4 Pin-CLC traps & sustain counters
  - 6-Rule Wildcard TCAM priority, pulse/hold pin overrides, mini-FSM, & thread traps
"""

from __future__ import annotations

import argparse
import json
import os
import random
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"
for _p in (str(_SW_DIR), str(_SPEC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import isa_spec as S  # noqa: E402
import v02_defs as D  # noqa: E402


# =============================================================================
# Independent Cycle-Accurate Golden Model
# =============================================================================
class FifoModel:
    """4 x 16-bit synchronous FWFT FIFO matching src/braavos_fifo.v."""

    def __init__(self) -> None:
        self.mem = [0, 0, 0, 0]
        self.rp = 0
        self.wp = 0
        self.cnt = 0

    def reset(self) -> None:
        self.rp = 0
        self.wp = 0
        self.cnt = 0

    @property
    def empty(self) -> int:
        return 1 if self.cnt == 0 else 0

    @property
    def full(self) -> int:
        return 1 if self.cnt == 4 else 0

    @property
    def head(self) -> int:
        return self.mem[self.rp] & 0xFFFF

    def step(self, push: int, wdata: int, pop: int, rst: int = 0) -> None:
        do_push = 1 if (push and self.cnt != 4) else 0
        do_pop = 1 if (pop and self.cnt != 0) else 0
        if do_push:
            self.mem[self.wp] = wdata & 0xFFFF
        if rst:
            self.rp = 0
            self.wp = 0
            self.cnt = 0
        else:
            if do_push:
                self.wp = (self.wp + 1) & 3
            if do_pop:
                self.rp = (self.rp + 1) & 3
            self.cnt = (self.cnt + do_push - do_pop) & 7


class V02BarrelPinFeGoldenModel:
    """Independent cycle-accurate model of braavos_v02_barrel_core + braavos_v02_pin_fe."""

    def __init__(self) -> None:
        self.code_lo = [0] * 512
        self.code_hi = [0] * 512
        self.code_lo_dout = 0
        self.code_hi_dout = 0
        self.txf = [FifoModel() for _ in range(4)]
        self.rxf = [FifoModel() for _ in range(4)]
        self.clc_scnt_wrap_erratum_hits = 0
        self.reset()

    def reset(self) -> None:
        # TDM wheel
        self.wheel_len_m1 = 3
        self.wheel_en = 1
        self.wheel0 = 0x7654
        self.wheel1 = 0x0000
        self.wheel_idx = 0

        # Pipeline registers
        self.id_valid = 0
        self.id_tid = 0
        self.id_pc = 0
        self.ex_valid = 0
        self.ex_tid = 0
        self.ex_pc = 0
        self.ex_ir = 0

        # WB pulses
        self.tx_crc_v = 0
        self.tx_crc_bit = 0
        self.rx_crc_v = 0
        self.rx_crc_bit = 0
        self.crc_init_tx = 0
        self.crc_init_rx = 0
        self.core_host_irq_pulse = 0

        # Per-thread state
        self.t_running = [0] * 4
        self.t_halted = [0] * 4
        self.t_irq = [0] * 4
        self.t_trap = [0] * 4
        self.t_flag_eof = [0] * 4
        self.t_flag_arb = [0] * 4
        self.t_rpt_en = [0] * 4
        self.t_rpt_en_arch = [0] * 4
        self.t_wait60_armed = [0] * 4
        self.t_wake_pend = [0] * 4

        self.t_pc = [0] * 4
        self.t_start_pc = [0] * 4
        self.t_trap_pc = [0] * 4
        self.t_div = [0] * 4
        self.t_div_cnt = [0] * 4
        self.t_shift = [0x077] * 4
        self.t_lanecfg = [0] * 4
        self.t_lanein0 = [0] * 4
        self.t_lanein1 = [0] * 4
        self.t_tsr = [0] * 4
        self.t_rsr = [0] * 4
        self.t_tx_cnt = [0] * 4
        self.t_rx_cnt = [0] * 4
        self.t_x = [0] * 4
        self.t_y = [0] * 4
        self.t_out = [0] * 4
        self.t_oe = [0] * 4
        self.t_dly_slots = [0] * 4
        self.t_wait60 = [0] * 4
        self.t_rpt_start = [0] * 4
        self.t_rpt_end = [0] * 4
        self.t_rpt_cnt = [0] * 4
        self.t_rpt_cnt_arch = [0] * 4
        self.t_prev_in = [0] * 4
        self.t_edge_rise = [0] * 4
        self.t_edge_fall = [0] * 4

        for i in range(4):
            self.txf[i].reset()
            self.rxf[i].reset()

        # Pin Front-End state
        self.pinsel = [0] * 14
        self.prev_uio = 0
        self.uo_obs_r = 0
        self.clc_lut = [0] * 4
        self.clc_in_cfg = [0] * 4
        self.clc_cfg = [0] * 4
        self.clc_scnt = [0] * 4
        self.clc_out_r = 0
        self.clc_latched = 0
        self.clc_fire_r = 0

        self.tcam_en = 0
        self.tcam_state = 0
        self.tcam_val = [0] * 6
        self.tcam_mask = [0] * 6
        self.tcam_act = [0] * 6
        self.tcam_hit_mask = 0
        self.tcam_fire_cnt = 0
        self.ovr_hold_en = 0
        self.ovr_hold_out = 0
        self.ovr_hold_oe = 0
        self.ovr_pulse_en = 0
        self.ovr_pulse_out = 0
        self.ovr_pulse_oe = 0
        self.tcam_trap_en_o = 0
        self.tcam_trap_tid_o = 0

        self.timer = 0
        self.tcap = 0
        self.tcap_src = 0

    def _cur_slot_enc(self) -> int:
        idx = self.wheel_idx & 7
        if idx < 4:
            return (self.wheel0 >> (idx * 4)) & 0x7
        return (self.wheel1 >> ((idx - 4) * 4)) & 0x7

    def eval_comb(
        self,
        ui_s2: int,
        uio_s2: int,
        dpll_avail: int = 0,
        dpll_eof: int = 0,
        dpll_in: int = 0,
        xbar_wake: int = 0,
        xbar_start: int = 0,
        xbar_trap: int = 0,
        g_start: int = 0,
        host_code_en: int = 0,
        host_code_we: int = 0,
        host_code_hi: int = 0,
        host_code_addr: int = 0,
    ) -> Dict[str, int]:
        # 1. Core lane_out_flat / lane_oe_flat (open-drain enforced)
        lane_out_flat = 0
        lane_oe_flat = 0
        lane_in_sel_flat = 0
        for gf in range(4):
            od_m = self.t_lanecfg[gf] & 0xF
            tout = self.t_out[gf] & 0xF
            toe = self.t_oe[gf] & 0xF
            lo = tout & (~od_m & 0xF)
            loe = (od_m & (toe & (~tout & 0xF))) | ((~od_m & 0xF) & toe)
            lane_out_flat |= lo << (gf * 4)
            lane_oe_flat |= loe << (gf * 4)
            sel20 = ((self.t_lanein1[gf] & 0x3FF) << 10) | (self.t_lanein0[gf] & 0x3FF)
            lane_in_sel_flat |= sel20 << (gf * 20)

        # 2. Pin-FE crossbar outputs & inputs
        xbar_out = 0
        xbar_oe = 0
        for gp in range(14):
            en = (self.pinsel[gp] >> 4) & 1
            idx = self.pinsel[gp] & 0xF
            if en:
                if (lane_out_flat >> idx) & 1:
                    xbar_out |= 1 << gp
                if (lane_oe_flat >> idx) & 1:
                    xbar_oe |= 1 << gp

        en_hi = 0
        for k in range(6):
            if (self.pinsel[8 + k] >> 4) & 1:
                en_hi |= 1 << k
        x_hi_out = (xbar_out >> 8) & 0x3F
        x_hi_oe = (xbar_oe >> 8) & 0x3F
        fe_uo_proto = (x_hi_out & x_hi_oe) | ((~x_hi_oe & 0x3F) & en_hi)

        src_vec = (
            ((dpll_in & 0xFF) << 24)
            | ((ui_s2 & 0x1F) << 16)
            | ((self.uo_obs_r & 0x3F) << 8)
            | (uio_s2 & 0xFF)
        )
        lane_in_flat = 0
        for gl in range(16):
            sel = (lane_in_sel_flat >> (gl * 5)) & 0x1F
            if (src_vec >> sel) & 1:
                lane_in_flat |= 1 << gl

        # 3. Pin-FE final uio_out / uio_oe (pulse > hold > xbar)
        fe_uio_out = 0
        fe_uio_oe = 0
        for go in range(8):
            if (self.ovr_pulse_en >> go) & 1:
                o_b = (self.ovr_pulse_out >> go) & 1
                oe_b = (self.ovr_pulse_oe >> go) & 1
            elif (self.ovr_hold_en >> go) & 1:
                o_b = (self.ovr_hold_out >> go) & 1
                oe_b = (self.ovr_hold_oe >> go) & 1
            else:
                o_b = (xbar_out >> go) & 1
                oe_b = (xbar_oe >> go) & 1
            fe_uio_out |= o_b << go
            fe_uio_oe |= oe_b << go

        # 4. Pin-CLC combinational raw outputs
        clc_src_bus = (
            (1 << 15)
            | ((self.clc_out_r & 1) << 14)
            | (((uio_s2 >> 7) & 1) << 13)
            | (((uio_s2 >> 6) & 1) << 12)
            | ((self.prev_uio & 0x3F) << 6)
            | (uio_s2 & 0x3F)
        )
        clc_raw = 0
        for gc in range(4):
            cfg = self.clc_in_cfg[gc]
            s0 = (cfg >> 0) & 0xF
            s1 = (cfg >> 4) & 0xF
            s2 = (cfg >> 8) & 0xF
            s3 = (cfg >> 12) & 0xF
            lut_idx = (
                (((clc_src_bus >> s3) & 1) << 3)
                | (((clc_src_bus >> s2) & 1) << 2)
                | (((clc_src_bus >> s1) & 1) << 1)
                | ((clc_src_bus >> s0) & 1)
            )
            if (self.clc_cfg[gc] & 1) and ((self.clc_lut[gc] >> lut_idx) & 1):
                clc_raw |= 1 << gc

        # 5. TCAM combinational match + 6:1 priority encoder
        tcam_key = (
            ((self.clc_out_r & 0x3) << 14)
            | ((self.tcam_state & 0x3) << 12)
            | ((self.prev_uio & 0x3F) << 6)
            | (uio_s2 & 0x3F)
        )
        tcam_win = 0
        tcam_win_idx = 0
        tcam_win_act = 0
        for gr in range(6):
            if self.tcam_en and ((self.tcam_act[gr] >> 15) & 1):
                if ((tcam_key ^ self.tcam_val[gr]) & self.tcam_mask[gr]) == 0:
                    tcam_win = 1
                    tcam_win_idx = gr
                    tcam_win_act = self.tcam_act[gr]
                    break

        # 6. Core trap_req
        trap_req = [0] * 4
        for gt in range(4):
            clc_hit = (self.clc_fire_r & ((self.t_lanecfg[gt] >> 12) & 0xF)) != 0
            tcam_hit = bool(self.tcam_trap_en_o and (self.tcam_trap_tid_o == gt))
            xbar_hit = bool((xbar_trap >> gt) & 1)
            trap_req[gt] = 1 if (self.t_running[gt] and (clc_hit or tcam_hit or xbar_hit)) else 0

        # 7. Core EX stage combinational decode & execution
        ex_ir = self.ex_ir
        ex_tx = (ex_ir >> 28) & 0xF
        ex_rx = (ex_ir >> 25) & 0x7
        ex_oe = (ex_ir >> 22) & 0x7
        ex_ss = (ex_ir >> 19) & 0x7
        ex_crc = (ex_ir >> 17) & 0x3
        ex_flow = (ex_ir >> 13) & 0xF
        ex_dly = (ex_ir >> 10) & 0x7
        ex_imm = ex_ir & 0x3FF

        eff_start = (g_start | xbar_start) & 0xF
        ex_tid = self.ex_tid
        ex_active = (
            1
            if (
                self.ex_valid
                and self.t_running[ex_tid]
                and not trap_req[ex_tid]
                and not ((eff_start >> ex_tid) & 1)
            )
            else 0
        )

        ex_lin = (lane_in_flat >> (ex_tid * 4)) & 0xF
        ex_shift_cfg = self.t_shift[ex_tid]
        ex_tx_bm1 = ex_shift_cfg & 0xF
        ex_rx_bm1 = (ex_shift_cfg >> 4) & 0xF
        ex_lsb = (ex_shift_cfg >> 8) & 1
        ex_autopull = (ex_shift_cfg >> 9) & 1
        ex_autopush = (ex_shift_cfg >> 10) & 1

        ex_tsr_cur = self.t_tsr[ex_tid]
        ex_rsr_cur = self.t_rsr[ex_tid]
        ex_txc_cur = self.t_tx_cnt[ex_tid]
        ex_rxc_cur = self.t_rx_cnt[ex_tid]
        ex_x_cur = self.t_x[ex_tid]
        ex_y_cur = self.t_y[ex_tid]
        ex_out_cur = self.t_out[ex_tid]
        ex_oe_cur = self.t_oe[ex_tid]
        ex_txf_hd = self.txf[ex_tid].head
        ex_txf_emp = self.txf[ex_tid].empty
        ex_erise = self.t_edge_rise[ex_tid]
        ex_efall = self.t_edge_fall[ex_tid]
        ex_clc_mask = (self.t_lanecfg[ex_tid] >> 12) & 0xF

        ex_tsr_bit = (ex_tsr_cur & 1) if ex_lsb else ((ex_tsr_cur >> ex_tx_bm1) & 1)

        # Wait evaluation
        wm = (ex_imm >> 7) & 0x7
        if wm == D.WM_PIN_0:
            wait_met = 1 if (((ex_lin >> (ex_imm & 3)) & 1) == 0) else 0
        elif wm == D.WM_PIN_1:
            wait_met = 1 if (((ex_lin >> (ex_imm & 3)) & 1) == 1) else 0
        elif wm == D.WM_DIFF_ACT:
            wait_met = 1 if (((ex_lin >> 2) & 1) != ((ex_lin >> 3) & 1)) else 0
        elif wm == D.WM_TX_NEMPTY:
            wait_met = 1 - ex_txf_emp
        elif wm == D.WM_CLC:
            wait_met = 1 if ((self.clc_out_r & (ex_imm & 0xF)) != 0) else 0
        elif wm == D.WM_EDGE_RISE:
            wait_met = (ex_erise >> (ex_imm & 3)) & 1
        elif wm == D.WM_EDGE_FALL:
            wait_met = (ex_efall >> (ex_imm & 3)) & 1
        else:  # WM_DIFF_IDLE
            wait_met = 1 if (((ex_lin >> 2) & 1) == ((ex_lin >> 3) & 1)) else 0

        ex_dpll_u = ex_imm & 1
        ex_dpll_have_bit = (dpll_avail >> ex_dpll_u) & 1
        ex_dpll_is_eof = 1 if (((ex_imm >> 1) & 1) and not ex_dpll_have_bit and ((dpll_eof >> ex_dpll_u) & 1)) else 0
        ex_wake_ready = 1 if (self.t_wake_pend[ex_tid] or ((xbar_wake >> ex_tid) & 1)) else 0

        ex_stall = 0
        ex_start_wait60 = 0
        ex_clr_wait60 = 0
        if ex_active:
            if ex_flow == D.FLOW_WAIT and not wait_met:
                ex_stall = 1
            elif ex_flow == D.FLOW_PULL_WAIT and ex_txf_emp:
                ex_stall = 1
            elif ex_flow == D.FLOW_WAIT_60:
                if not self.t_wait60_armed[ex_tid]:
                    if ex_imm != 0:
                        ex_stall = 1
                        ex_start_wait60 = 1
                elif self.t_wait60[ex_tid] != 0:
                    ex_stall = 1
                else:
                    ex_clr_wait60 = 1
            elif ex_flow == D.FLOW_WAIT_DPLL and not (ex_dpll_have_bit or ex_dpll_is_eof):
                ex_stall = 1
            elif ex_flow == D.FLOW_EVT and ((ex_imm >> 9) & 1) and not ex_wake_ready:
                ex_stall = 1

        ex_commit = 1 if (ex_active and not ex_stall) else 0

        # Next TX / OE / SS / TSR
        next_out = ex_out_cur
        next_oe = ex_oe_cur
        next_tsr = ex_tsr_cur
        next_txc = ex_txc_cur
        do_tx_pop = 0

        tsr_shifted = (ex_tsr_cur >> 1) if ex_lsb else ((ex_tsr_cur << 1) & 0xFFFF)
        txc_dec = (ex_txc_cur - 1) if ex_txc_cur != 0 else 0

        if ex_oe == D.OE_L0_DRV:
            next_oe |= 0x1
        elif ex_oe == D.OE_L0_HIZ:
            next_oe &= ~0x1
        elif ex_oe == D.OE_DIFF_DRV:
            next_oe |= 0x3
        elif ex_oe == D.OE_DIFF_HIZ:
            next_oe &= ~0x3
        elif ex_oe == D.OE_L1_DRV:
            next_oe |= 0x2
        elif ex_oe == D.OE_L1_HIZ:
            next_oe &= ~0x2
        elif ex_oe == D.OE_ALL_HIZ:
            next_oe = 0

        def set_bit(val: int, b: int, v: int) -> int:
            return (val | (1 << b)) if v else (val & ~(1 << b))

        if ex_tx == D.TX_TSR:
            next_out = set_bit(next_out, 0, ex_tsr_bit)
            if txc_dec == 0 and ex_autopull and not ex_txf_emp:
                next_tsr = ex_txf_hd
                next_txc = ex_tx_bm1 + 1
                do_tx_pop = 1
            else:
                next_tsr = tsr_shifted
                next_txc = txc_dec
        elif ex_tx == D.TX_TSR_PEEK:
            next_out = set_bit(next_out, 0, ex_tsr_bit)
        elif ex_tx == D.TX_TSR_INV:
            next_out = set_bit(next_out, 0, 1 - ex_tsr_bit)
            if txc_dec == 0 and ex_autopull and not ex_txf_emp:
                next_tsr = ex_txf_hd
                next_txc = ex_tx_bm1 + 1
                do_tx_pop = 1
            else:
                next_tsr = tsr_shifted
                next_txc = txc_dec
        elif ex_tx == D.TX_DIFF_PEEK:
            next_out = set_bit(next_out, 0, 1 - ex_tsr_bit)
            next_out = set_bit(next_out, 1, ex_tsr_bit)
        elif ex_tx == D.TX_DIFF_SHIFT:
            next_out = set_bit(next_out, 0, ex_tsr_bit)
            next_out = set_bit(next_out, 1, 1 - ex_tsr_bit)
            if txc_dec == 0 and ex_autopull and not ex_txf_emp:
                next_tsr = ex_txf_hd
                next_txc = ex_tx_bm1 + 1
                do_tx_pop = 1
            else:
                next_tsr = tsr_shifted
                next_txc = txc_dec
        elif ex_tx == D.TX_C0:
            next_out = set_bit(next_out, 0, 0)
        elif ex_tx == D.TX_C1:
            next_out = set_bit(next_out, 0, 1)
        elif ex_tx == D.TX_TOG:
            next_out = set_bit(next_out, 0, 1 - (ex_out_cur & 1))
        elif ex_tx == D.TX_SE0:
            next_out &= ~0x3
        elif ex_tx == D.TX_DIFF_J:
            next_out = (next_out & ~0x3) | 0x1
        elif ex_tx == D.TX_DIFF_K:
            next_out = (next_out & ~0x3) | 0x2
        elif ex_tx == D.TX_PULL:
            if not ex_txf_emp:
                next_tsr = ex_txf_hd
                next_txc = ex_tx_bm1 + 1
                do_tx_pop = 1
        elif ex_tx == D.TX_L2_0:
            next_out = set_bit(next_out, 2, 0)
        elif ex_tx == D.TX_L2_1:
            next_out = set_bit(next_out, 2, 1)
        elif ex_tx == D.TX_IDLE_DIFF:
            next_out &= ~0x3
            next_oe &= ~0x3

        if ex_flow == D.FLOW_PULL_WAIT and not ex_txf_emp:
            next_tsr = ex_txf_hd
            next_txc = ex_tx_bm1 + 1
            do_tx_pop = 1

        if ex_ss == D.SS_L1_0:
            next_out = set_bit(next_out, 1, 0)
            next_oe = set_bit(next_oe, 1, 1)
        elif ex_ss == D.SS_L1_1:
            next_out = set_bit(next_out, 1, 1)
            next_oe = set_bit(next_oe, 1, 1)
        elif ex_ss == D.SS_L1_TOG:
            next_out = set_bit(next_out, 1, 1 - ((ex_out_cur >> 1) & 1))
            next_oe = set_bit(next_oe, 1, 1)
        elif ex_ss == D.SS_L3_0:
            next_out = set_bit(next_out, 3, 0)
            next_oe = set_bit(next_oe, 3, 1)
        elif ex_ss == D.SS_L3_1:
            next_out = set_bit(next_out, 3, 1)
            next_oe = set_bit(next_oe, 3, 1)
        elif ex_ss == D.SS_L1_HIZ:
            next_oe = set_bit(next_oe, 1, 0)
        elif ex_ss == D.SS_L1_OD0:
            next_out = set_bit(next_out, 1, 0)
            next_oe = set_bit(next_oe, 1, 1)

        next_out &= 0xF
        next_oe &= 0xF

        # Next RX / RSR / EOF / ARB
        next_rsr = ex_rsr_cur
        next_rxc = ex_rxc_cur
        next_eof = self.t_flag_eof[ex_tid]
        next_arb = self.t_flag_arb[ex_tid]
        do_rx_push = 0
        rx_push_val = ex_rsr_cur
        rx_samp_bit = 0
        rx_did_samp = 0

        rsr_lsb_mask = (1 << ex_rx_bm1) & 0xFFFF
        rx_target_cnt = ex_rx_bm1 + 1

        if ex_rx == D.RX_SAMP_L0:
            rx_samp_bit = ex_lin & 1
            rx_did_samp = 1
        elif ex_rx == D.RX_SAMP_L2:
            rx_samp_bit = (ex_lin >> 2) & 1
            rx_did_samp = 1
        elif ex_rx == D.RX_SAMP_DIFF:
            if ((ex_lin >> 2) & 1) == ((ex_lin >> 3) & 1):
                next_eof = 1
            else:
                next_eof = 0
                rx_samp_bit = (ex_lin >> 2) & 1
                rx_did_samp = 1
        elif ex_rx == D.RX_PUSH:
            do_rx_push = 1
            rx_push_val = ex_rsr_cur
            next_rsr = 0
            next_rxc = 0
        elif ex_rx == D.RX_SAMP_L0_INV:
            rx_samp_bit = 1 - (ex_lin & 1)
            rx_did_samp = 1
        elif ex_rx == D.RX_CLR:
            next_rsr = 0
            next_rxc = 0
        elif ex_rx == D.RX_ARB_CHK:
            next_arb = 1 if ((ex_lin & 1) != (ex_out_cur & 1)) else 0

        if ex_flow == D.FLOW_WAIT_DPLL:
            if ex_dpll_have_bit:
                next_eof = 0
            elif ex_dpll_is_eof:
                next_eof = 1
                rx_did_samp = 0

        if rx_did_samp:
            if ex_lsb:
                next_rsr = ((ex_rsr_cur >> 1) & (~rsr_lsb_mask & 0xFFFF)) | (rsr_lsb_mask if rx_samp_bit else 0)
            else:
                next_rsr = ((ex_rsr_cur << 1) | rx_samp_bit) & 0xFFFF
            if ((ex_rxc_cur + 1) & 0x1F) >= rx_target_cnt and ex_autopush:
                do_rx_push = 1
                rx_push_val = next_rsr
                next_rsr = 0
                next_rxc = 0
            else:
                next_rxc = (ex_rxc_cur + 1) & 0x1F

        # JFLAG & FLOW
        jf = (ex_imm >> 7) & 0x7
        if jf == D.JF_EOF:
            jflag_hit = next_eof
        elif jf == D.JF_NOT_EOF:
            jflag_hit = 1 - next_eof
        elif jf == D.JF_ARB:
            jflag_hit = next_arb
        elif jf == D.JF_TX_EMPTY:
            jflag_hit = ex_txf_emp
        elif jf == D.JF_TX_NEMPTY:
            jflag_hit = 1 - ex_txf_emp
        elif jf == D.JF_TSR_HAS:
            jflag_hit = 1 if next_txc != 0 else 0
        elif jf == D.JF_DIFF_IDLE:
            jflag_hit = 1 if (((ex_lin >> 2) & 1) == ((ex_lin >> 3) & 1)) else 0
        else:  # JF_CLC_HIT
            jflag_hit = 1 if ((self.clc_out_r & ex_clc_mask) != 0) else 0

        ex_branch_taken = 0
        ex_branch_tgt = ex_imm & 0x7F
        next_x = ex_x_cur
        next_y = ex_y_cur
        ex_set_rpt = 0
        ex_set_irq = 0
        ex_set_host_irq = 0
        ex_halt_now = 0

        if ex_commit:
            if ex_flow == D.FLOW_JMP:
                ex_branch_taken = 1
            elif ex_flow == D.FLOW_JNZ_X:
                if ex_x_cur != 0:
                    next_x = (ex_x_cur - 1) & 0xFFFF
                    ex_branch_taken = 1
            elif ex_flow == D.FLOW_JNZ_Y:
                if ex_y_cur != 0:
                    next_y = (ex_y_cur - 1) & 0xFFFF
                    ex_branch_taken = 1
            elif ex_flow == D.FLOW_JPIN:
                if ((ex_lin >> ((ex_imm >> 7) & 3)) & 1) == ((ex_imm >> 9) & 1):
                    ex_branch_taken = 1
            elif ex_flow == D.FLOW_JFLAG:
                if jflag_hit:
                    ex_branch_taken = 1
            elif ex_flow == D.FLOW_SET_X:
                next_x = ex_imm & 0x3FF
            elif ex_flow == D.FLOW_SET_Y:
                next_y = ex_imm & 0x3FF
            elif ex_flow == D.FLOW_IRQ:
                ex_set_irq = 1
                ex_set_host_irq = ex_imm & 1

        if ex_active:
            ex_set_rpt = 1 if ex_flow == D.FLOW_RPT else 0
            ex_halt_now = 1 if ex_flow == D.FLOW_HALT else 0

        dpll_pop = 0
        t_evt_pulse_o = 0
        if ex_commit:
            if ex_flow == D.FLOW_WAIT_DPLL and ex_dpll_have_bit:
                dpll_pop |= 1 << ex_dpll_u
            if ex_flow == D.FLOW_EVT and not ((ex_imm >> 9) & 1):
                t_evt_pulse_o |= 1 << ex_tid

        # Architectural FLOW_RPT parameters and rollback controls
        rpt_cnt_src = (ex_imm & 0x7F) if (ex_imm & 0x7F) != 0 else (ex_x_cur & 0x7F)
        ex_rpt_start_w = (self.ex_pc + 1) & 0x7F
        ex_rpt_end_w = (self.ex_pc + 1 + ((ex_imm >> 7) & 7)) & 0x7F
        ex_rpt_cnt_init = (rpt_cnt_src - 1) if rpt_cnt_src > 1 else 0
        ex_rpt_en_init = 1 if rpt_cnt_src > 1 else 0

        arch_rpt_en_cur = self.t_rpt_en_arch[ex_tid]
        arch_rpt_cnt_cur = self.t_rpt_cnt_arch[ex_tid]
        ex_rpt_start_cur = self.t_rpt_start[ex_tid]
        ex_rpt_end_hit = 1 if (arch_rpt_en_cur and (self.ex_pc == self.t_rpt_end[ex_tid])) else 0
        arch_rpt_dec_en = 1 if (arch_rpt_cnt_cur > 1) else 0
        arch_rpt_dec_cnt = ((arch_rpt_cnt_cur - 1) & 0x7F) if arch_rpt_dec_en else 0

        if ex_halt_now or ex_branch_taken:
            commit_arch_rpt_en = 0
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

        # Redirect / flush
        slot_enc = self._cur_slot_enc()
        if_slot_valid = (slot_enc >> 2) & 1
        if_tid = slot_enc & 3

        ex_dly_flush = 1 if (ex_dly != 0 and ((self.id_valid and self.id_tid == ex_tid) or (if_tid == ex_tid))) else 0
        ex_rpt_1inst_flush = 1 if (
            ex_set_rpt and ex_rpt_en_init and (((ex_imm >> 7) & 7) == 0)
            and self.id_valid and (self.id_tid == ex_tid) and (self.id_pc == ex_rpt_start_w)
        ) else 0

        ex_redirect = 0
        ex_redirect_pc = self.ex_pc
        ex_flush_same = 0
        if ex_active:
            if ex_stall:
                ex_redirect = 1
                ex_redirect_pc = self.ex_pc
                ex_flush_same = 1
            elif ex_branch_taken:
                ex_redirect = 1
                ex_redirect_pc = ex_branch_tgt
                ex_flush_same = 1
            elif ex_halt_now:
                ex_flush_same = 1
            elif ex_dly_flush:
                ex_redirect = 1
                ex_redirect_pc = ex_rpt_start_cur if ((not ex_set_rpt) and ex_rpt_end_hit) else ((self.ex_pc + 1) & 0x7F)
                ex_flush_same = 1
            elif ex_rpt_1inst_flush:
                ex_redirect = 1
                ex_redirect_pc = ex_rpt_start_w
                ex_flush_same = 1

        if_killed_by_ex = 1 if (ex_flush_same and (ex_tid == if_tid)) else 0
        if_can_fetch = (
            1
            if (self.wheel_en and any(self.t_running) and not host_code_en)
            else 0
        )

        t_running_bits = sum((self.t_running[i] & 1) << i for i in range(4))
        t_irq_bits = sum((self.t_irq[i] & 1) << i for i in range(4))
        t_rxa_bits = sum((1 - self.rxf[i].empty) << i for i in range(4))
        t_txs_bits = sum((1 - self.txf[i].full) << i for i in range(4))

        return {
            # Observable top outputs
            "fe_uio_out": fe_uio_out,
            "fe_uio_oe": fe_uio_oe,
            "fe_uo_proto": fe_uo_proto,
            "lane_out_flat": lane_out_flat,
            "lane_oe_flat": lane_oe_flat,
            "lane_in_flat": lane_in_flat,
            "t_running_o": t_running_bits,
            "t_irq_o": t_irq_bits,
            "t_rx_avail_o": t_rxa_bits,
            "t_tx_space_o": t_txs_bits,
            "clc_out_o": self.clc_out_r,
            "clc_fire_o": self.clc_fire_r,
            "tcam_trap_en_o": self.tcam_trap_en_o,
            "tcam_trap_tid_o": self.tcam_trap_tid_o,
            "timer_o": self.timer,
            "tx_crc_v": self.tx_crc_v,
            "tx_crc_bit": self.tx_crc_bit,
            "rx_crc_v": self.rx_crc_v,
            "rx_crc_bit": self.rx_crc_bit,
            "crc_init_tx": self.crc_init_tx,
            "crc_init_rx": self.crc_init_rx,
            "core_host_irq_pulse": self.core_host_irq_pulse,
            "dpll_pop": dpll_pop,
            "t_evt_pulse_o": t_evt_pulse_o,
            # Internals for step()
            "_ex_dpll_have_bit": ex_dpll_have_bit,
            "_ex_dpll_is_eof": ex_dpll_is_eof,
            "_clc_raw": clc_raw,
            "_tcam_win": tcam_win,
            "_tcam_win_idx": tcam_win_idx,
            "_tcam_win_act": tcam_win_act,
            "_trap_req": trap_req,
            "_if_slot_valid": if_slot_valid,
            "_if_tid": if_tid,
            "_if_killed_by_ex": if_killed_by_ex,
            "_if_can_fetch": if_can_fetch,
            "_ex_active": ex_active,
            "_ex_stall": ex_stall,
            "_ex_commit": ex_commit,
            "_ex_start_wait60": ex_start_wait60,
            "_ex_clr_wait60": ex_clr_wait60,
            "_ex_redirect": ex_redirect,
            "_ex_redirect_pc": ex_redirect_pc,
            "_ex_flush_same": ex_flush_same,
            "_ex_dly_flush": ex_dly_flush,
            "_ex_rpt_1inst_flush": ex_rpt_1inst_flush,
            "_next_arch_rpt_en": next_arch_rpt_en,
            "_next_arch_rpt_cnt": next_arch_rpt_cnt,
            "_ex_branch_taken": ex_branch_taken,
            "_ex_set_rpt": ex_set_rpt,
            "_ex_set_irq": ex_set_irq,
            "_ex_set_host_irq": ex_set_host_irq,
            "_ex_halt_now": ex_halt_now,
            "_ex_tx": ex_tx,
            "_ex_rx": ex_rx,
            "_ex_crc": ex_crc,
            "_ex_flow": ex_flow,
            "_ex_dly": ex_dly,
            "_ex_imm": ex_imm,
            "_ex_tsr_bit": ex_tsr_bit,
            "_next_out": next_out,
            "_next_oe": next_oe,
            "_next_tsr": next_tsr,
            "_next_txc": next_txc,
            "_do_tx_pop": do_tx_pop,
            "_next_rsr": next_rsr,
            "_next_rxc": next_rxc,
            "_next_eof": next_eof,
            "_next_arb": next_arb,
            "_do_rx_push": do_rx_push,
            "_rx_push_val": rx_push_val,
            "_rx_samp_bit": rx_samp_bit,
            "_rx_did_samp": rx_did_samp,
            "_next_x": next_x,
            "_next_y": next_y,
        }

    def read_tcsr(self, tid: int, addr: int) -> int:
        if addr == D.T_CTRL:
            return (
                ((self.t_pc[tid] & 0x7F) << 8)
                | (self.t_trap[tid] << 7)
                | (self.t_irq[tid] << 6)
                | (self.rxf[tid].full << 5)
                | (self.rxf[tid].empty << 4)
                | (self.txf[tid].full << 3)
                | (self.txf[tid].empty << 2)
                | (self.t_halted[tid] << 1)
                | self.t_running[tid]
            )
        if addr == D.T_XREG:
            return self.t_x[tid] & 0xFFFF
        if addr == D.T_YREG:
            return self.t_y[tid] & 0xFFFF
        if addr == D.T_STATUS:
            return (
                (self.t_trap[tid] << 15)
                | (self.t_irq[tid] << 14)
                | (self.t_flag_arb[tid] << 13)
                | (self.t_flag_eof[tid] << 12)
                | (self.t_wait60_armed[tid] << 11)
                | (self.t_rpt_en[tid] << 10)
                | ((self.t_rx_cnt[tid] & 0x1F) << 5)
                | (self.t_tx_cnt[tid] & 0x1F)
            )
        if addr == D.T_RXDATA:
            return self.rxf[tid].head
        if addr == D.T_TXDATA:
            return ((self.txf[tid].cnt & 7) << 3) | (self.rxf[tid].cnt & 7)
        return 0

    def read_fe_csr(self, ca: int) -> int:
        if ca == D.CLC_STAT:
            return ((self.clc_latched & 0xF) << 4) | (self.clc_out_r & 0xF)
        if ca == D.TCAM_CTRL:
            return (((self.ovr_hold_en | self.ovr_pulse_en) & 0xFF) << 8) | ((self.tcam_state & 3) << 1) | self.tcam_en
        if ca == D.TCAM_STAT:
            return ((self.tcam_state & 3) << 14) | ((self.tcam_fire_cnt & 0xFF) << 6) | (self.tcam_hit_mask & 0x3F)
        if ca == D.TCAP_LO:
            return self.tcap & 0xFFFF
        if ca == D.TCAP_HI:
            return ((self.tcap_src & 0xFF) << 8) | ((self.tcap >> 16) & 0xFF)
        return 0

    def step(
        self,
        ui_s2: int = 0,
        uio_s2: int = 0,
        dpll_avail: int = 0,
        dpll_eof: int = 0,
        dpll_in: int = 0,
        xbar_wake: int = 0,
        xbar_start: int = 0,
        xbar_trap: int = 0,
        tcsr_we: int = 0,
        tcsr_re: int = 0,
        tcsr_tid: int = 0,
        tcsr_addr: int = 0,
        tcsr_wdata: int = 0,
        tdm_we: int = 0,
        tdm_addr: int = 0,
        tdm_wdata: int = 0,
        fe_csr_we: int = 0,
        fe_ca: int = 0,
        fe_csr_wdata: int = 0,
        g_start: int = 0,
        g_stop: int = 0,
        tmr_rst: int = 0,
        host_code_en: int = 0,
        host_code_we: int = 0,
        host_code_hi: int = 0,
        host_code_addr: int = 0,
        host_code_din: int = 0,
        rst: int = 0,
        comb: Optional[Dict[str, int]] = None,
    ) -> None:
        if rst:
            self.reset()
            return

        c = comb if comb is not None else self.eval_comb(
            ui_s2=ui_s2, uio_s2=uio_s2,
            dpll_avail=dpll_avail, dpll_eof=dpll_eof, dpll_in=dpll_in,
            xbar_wake=xbar_wake, xbar_start=xbar_start, xbar_trap=xbar_trap, g_start=g_start,
            host_code_en=host_code_en, host_code_we=host_code_we,
            host_code_hi=host_code_hi, host_code_addr=host_code_addr,
        )

        # Snapshot pre-edge values needed for simultaneous NBA updates
        old_id_valid = self.id_valid
        old_id_tid = self.id_tid
        old_id_pc = self.id_pc
        old_id_ir = ((self.code_hi_dout & 0xFFFF) << 16) | (self.code_lo_dout & 0xFFFF)
        old_ex_tid = self.ex_tid
        old_ex_pc = self.ex_pc
        old_ex_x = self.t_x[old_ex_tid]
        old_t_running = list(self.t_running)
        old_t_pc = list(self.t_pc)
        old_t_div_cnt = list(self.t_div_cnt)
        old_t_dly = list(self.t_dly_slots)
        old_t_rpt_en = list(self.t_rpt_en)
        old_t_rpt_start = list(self.t_rpt_start)
        old_t_rpt_end = list(self.t_rpt_end)
        old_t_rpt_cnt = list(self.t_rpt_cnt)
        old_t_prev_in = list(self.t_prev_in)
        old_t_erise = list(self.t_edge_rise)
        old_t_efall = list(self.t_edge_fall)
        old_t_wait60 = list(self.t_wait60)
        old_t_wake_pend = list(self.t_wake_pend)
        old_t_trap_pc = list(self.t_trap_pc)
        old_t_start_pc = list(self.t_start_pc)
        old_t_lanecfg = list(self.t_lanecfg)
        old_t_div = list(self.t_div)
        old_timer = self.timer
        old_clc_out_r = self.clc_out_r
        old_clc_latched = self.clc_latched
        eff_start = (g_start | xbar_start) & 0xF

        # -----------------------------------------------------------------
        # 1. Code SRAM synchronous update
        # -----------------------------------------------------------------
        if_tid = c["_if_tid"]
        if_can_fetch = c["_if_can_fetch"]
        sram_addr = host_code_addr if host_code_en else ((if_tid << 7) | (old_t_pc[if_tid] & 0x7F))
        lo_men = ((not host_code_hi) or (not host_code_we)) if host_code_en else bool(if_can_fetch)
        lo_wen = bool(host_code_en and host_code_we and (not host_code_hi))
        hi_men = (bool(host_code_hi) or (not host_code_we)) if host_code_en else bool(if_can_fetch)
        hi_wen = bool(host_code_en and host_code_we and host_code_hi)
        if lo_men:
            if lo_wen:
                self.code_lo[sram_addr & 0x1FF] = host_code_din & 0xFFFF
            else:
                self.code_lo_dout = self.code_lo[sram_addr & 0x1FF]
        if hi_men:
            if hi_wen:
                self.code_hi[sram_addr & 0x1FF] = host_code_din & 0xFFFF
            else:
                self.code_hi_dout = self.code_hi[sram_addr & 0x1FF]

        # -----------------------------------------------------------------
        # 2. Per-thread TX / RX FIFOs
        # -----------------------------------------------------------------
        for gf in range(4):
            csr_tx_push = 1 if (tcsr_we and tcsr_tid == gf and tcsr_addr == D.T_TXDATA) else 0
            csr_rx_pop = 1 if (tcsr_re and tcsr_tid == gf and tcsr_addr == D.T_RXDATA) else 0
            tx_pop = 1 if (c["_ex_commit"] and old_ex_tid == gf and c["_do_tx_pop"]) else 0
            rx_push = 1 if (c["_ex_commit"] and old_ex_tid == gf and c["_do_rx_push"]) else 0
            self.txf[gf].step(csr_tx_push, tcsr_wdata, tx_pop, rst=0)
            self.rxf[gf].step(rx_push, c["_rx_push_val"], csr_rx_pop, rst=((eff_start >> gf) & 1))

        # -----------------------------------------------------------------
        # 3. Barrel Core sequential updates (exact Verilog NBA order!)
        # -----------------------------------------------------------------
        self.tx_crc_v = 0
        self.rx_crc_v = 0
        self.crc_init_tx = 0
        self.crc_init_rx = 0
        self.core_host_irq_pulse = 0

        if self.wheel_en:
            if self.wheel_idx >= self.wheel_len_m1:
                self.wheel_idx = 0
            else:
                self.wheel_idx = (self.wheel_idx + 1) & 7

        lane_in_flat = c["lane_in_flat"]
        for i in range(4):
            self.t_wake_pend[i] = old_t_wake_pend[i] | ((xbar_wake >> i) & 1)
            lin = (lane_in_flat >> (i * 4)) & 0xF
            self.t_prev_in[i] = lin
            self.t_edge_rise[i] = old_t_erise[i] | (lin & (~old_t_prev_in[i] & 0xF))
            self.t_edge_fall[i] = old_t_efall[i] | ((~lin & 0xF) & old_t_prev_in[i])
            if old_t_wait60[i] != 0:
                self.t_wait60[i] = (old_t_wait60[i] - 1) & 0x3FF

        # EX-to-IF RPT forwarding wires
        ex_imm = c["_ex_imm"]
        rpt_cnt_src = (ex_imm & 0x7F) if (ex_imm & 0x7F) != 0 else (old_ex_x & 0x7F)
        ex_rpt_start_w = (old_ex_pc + 1) & 0x7F
        ex_rpt_end_w = (old_ex_pc + 1 + ((ex_imm >> 7) & 7)) & 0x7F
        ex_rpt_cnt_init = (rpt_cnt_src - 1) if rpt_cnt_src > 1 else 0
        ex_rpt_en_init = 1 if rpt_cnt_src > 1 else 0
        if_fwd_rpt = 1 if (c["_ex_set_rpt"] and (old_ex_tid == if_tid)) else 0
        eff_rpt_en = ex_rpt_en_init if if_fwd_rpt else old_t_rpt_en[if_tid]
        eff_rpt_start = ex_rpt_start_w if if_fwd_rpt else old_t_rpt_start[if_tid]
        eff_rpt_end = ex_rpt_end_w if if_fwd_rpt else old_t_rpt_end[if_tid]
        eff_rpt_cnt = ex_rpt_cnt_init if if_fwd_rpt else old_t_rpt_cnt[if_tid]
        trap_req = c["_trap_req"]
        if_will_fetch = (
            self.wheel_en
            and c["_if_slot_valid"]
            and old_t_running[if_tid]
            and (not host_code_en)
            and (not trap_req[if_tid])
            and (not ((eff_start >> if_tid) & 1))
            and (not c["_if_killed_by_ex"])
            and (old_t_dly[if_tid] == 0)
            and (old_t_div_cnt[if_tid] == 0)
        )
        if_used_fwd_rpt = bool(if_will_fetch and if_fwd_rpt and eff_rpt_en and (old_t_pc[if_tid] == eff_rpt_end))

        # Stage 1 (IF -> ID)
        if (
            self.wheel_en
            and c["_if_slot_valid"]
            and old_t_running[if_tid]
            and (not host_code_en)
            and (not trap_req[if_tid])
            and (not ((eff_start >> if_tid) & 1))
            and (not c["_if_killed_by_ex"])
        ):
            if old_t_dly[if_tid] != 0:
                self.t_dly_slots[if_tid] = (old_t_dly[if_tid] - 1) & 7
                self.id_valid = 0
            elif old_t_div_cnt[if_tid] != 0:
                self.t_div_cnt[if_tid] = (old_t_div_cnt[if_tid] - 1) & 0xFFFF
                self.id_valid = 0
            else:
                self.id_valid = 1
                self.id_tid = if_tid
                self.id_pc = old_t_pc[if_tid]
                self.t_div_cnt[if_tid] = old_t_div[if_tid]
                if eff_rpt_en and (old_t_pc[if_tid] == eff_rpt_end):
                    self.t_pc[if_tid] = eff_rpt_start
                    if eff_rpt_cnt <= 1:
                        self.t_rpt_en[if_tid] = 0
                        self.t_rpt_cnt[if_tid] = 0
                    else:
                        self.t_rpt_cnt[if_tid] = (eff_rpt_cnt - 1) & 0x7F
                else:
                    self.t_pc[if_tid] = (old_t_pc[if_tid] + 1) & 0x7F
        else:
            self.id_valid = 0

        # Stage 2 (ID -> EX)
        if (
            old_id_valid
            and old_t_running[old_id_tid]
            and (not trap_req[old_id_tid])
            and (not ((eff_start >> old_id_tid) & 1))
            and not (c["_ex_flush_same"] and old_ex_tid == old_id_tid)
        ):
            self.ex_valid = 1
            self.ex_tid = old_id_tid
            self.ex_pc = old_id_pc
            self.ex_ir = old_id_ir
        else:
            self.ex_valid = 0

        # Stage 3 (EX -> WB)
        if c["_ex_active"]:
            if c["_ex_start_wait60"]:
                self.t_wait60[old_ex_tid] = ex_imm & 0x3FF
                self.t_wait60_armed[old_ex_tid] = 1
            elif c["_ex_clr_wait60"]:
                self.t_wait60_armed[old_ex_tid] = 0

            self.t_rpt_en_arch[old_ex_tid] = c["_next_arch_rpt_en"]
            self.t_rpt_cnt_arch[old_ex_tid] = c["_next_arch_rpt_cnt"]

            if c["_ex_redirect"]:
                self.t_pc[old_ex_tid] = c["_ex_redirect_pc"]

            if c["_ex_flush_same"]:
                self.t_rpt_en[old_ex_tid] = c["_next_arch_rpt_en"]
            if c["_ex_stall"] or c["_ex_dly_flush"] or c["_ex_rpt_1inst_flush"]:
                self.t_rpt_cnt[old_ex_tid] = c["_next_arch_rpt_cnt"]

            if c["_ex_commit"]:
                self.t_out[old_ex_tid] = c["_next_out"]
                self.t_oe[old_ex_tid] = c["_next_oe"]
                self.t_tsr[old_ex_tid] = c["_next_tsr"]
                self.t_tx_cnt[old_ex_tid] = c["_next_txc"]
                self.t_rsr[old_ex_tid] = c["_next_rsr"]
                self.t_rx_cnt[old_ex_tid] = c["_next_rxc"]
                self.t_flag_eof[old_ex_tid] = c["_next_eof"]
                self.t_flag_arb[old_ex_tid] = c["_next_arb"]
                self.t_x[old_ex_tid] = c["_next_x"]
                self.t_y[old_ex_tid] = c["_next_y"]

                if c["_ex_flow"] == D.FLOW_WAIT and ((ex_imm >> 7) & 7) == D.WM_EDGE_RISE:
                    self.t_edge_rise[old_ex_tid] &= ~(1 << (ex_imm & 3))
                if c["_ex_flow"] == D.FLOW_WAIT and ((ex_imm >> 7) & 7) == D.WM_EDGE_FALL:
                    self.t_edge_fall[old_ex_tid] &= ~(1 << (ex_imm & 3))
                if c["_ex_flow"] == D.FLOW_EVT and ((ex_imm >> 9) & 1):
                    self.t_wake_pend[old_ex_tid] = 0

                if c["_ex_dly"] != 0:
                    self.t_dly_slots[old_ex_tid] = c["_ex_dly"]

                if c["_ex_set_rpt"]:
                    self.t_rpt_start[old_ex_tid] = ex_rpt_start_w
                    self.t_rpt_end[old_ex_tid] = ex_rpt_end_w
                    if not c["_ex_flush_same"]:
                        if if_used_fwd_rpt:
                            self.t_rpt_en[old_ex_tid] = 1 if ex_rpt_cnt_init > 1 else 0
                            self.t_rpt_cnt[old_ex_tid] = (ex_rpt_cnt_init - 1) if ex_rpt_cnt_init > 1 else 0
                        elif ex_rpt_en_init:
                            self.t_rpt_en[old_ex_tid] = 1
                            self.t_rpt_cnt[old_ex_tid] = ex_rpt_cnt_init
                        else:
                            self.t_rpt_en[old_ex_tid] = 0
                            self.t_rpt_cnt[old_ex_tid] = 0

                if c["_ex_set_irq"]:
                    self.t_irq[old_ex_tid] = 1
                    if c["_ex_set_host_irq"]:
                        self.core_host_irq_pulse = 1

                if c["_ex_halt_now"]:
                    self.t_running[old_ex_tid] = 0
                    self.t_halted[old_ex_tid] = 1
                    self.t_rpt_en[old_ex_tid] = 0

                if c["_ex_crc"] == D.CRC_TX:
                    self.tx_crc_v |= 1 << old_ex_tid
                    if c["_ex_tsr_bit"]:
                        self.tx_crc_bit |= 1 << old_ex_tid
                    else:
                        self.tx_crc_bit &= ~(1 << old_ex_tid)
                elif c["_ex_crc"] == D.CRC_RX:
                    if c["_rx_did_samp"]:
                        self.rx_crc_v |= 1 << old_ex_tid
                        if c["_rx_samp_bit"]:
                            self.rx_crc_bit |= 1 << old_ex_tid
                        else:
                            self.rx_crc_bit &= ~(1 << old_ex_tid)
                elif c["_ex_crc"] == D.CRC_INIT:
                    self.crc_init_tx |= 1 << old_ex_tid
                    self.crc_init_rx |= 1 << old_ex_tid

        # 1-Cycle Hardware Trap Override
        for i in range(4):
            if trap_req[i]:
                self.t_trap[i] = 1
                self.t_pc[i] = old_t_trap_pc[i]
                self.t_rpt_en[i] = 0
                self.t_rpt_cnt[i] = 0
                self.t_rpt_en_arch[i] = 0
                self.t_rpt_cnt_arch[i] = 0
                self.t_dly_slots[i] = 0
                self.t_wait60[i] = 0
                self.t_wait60_armed[i] = 0

        # Global Start / Stop (eff_start = g_start | xbar_start)
        for i in range(4):
            if (g_stop >> i) & 1:
                self.t_running[i] = 0
            if (eff_start >> i) & 1:
                self.t_running[i] = 1
                self.t_halted[i] = 0
                self.t_irq[i] = 0
                self.t_trap[i] = 0
                self.t_flag_eof[i] = 0
                self.t_flag_arb[i] = 0
                self.t_pc[i] = old_t_start_pc[i]
                self.t_div_cnt[i] = 0
                self.t_dly_slots[i] = 0
                self.t_wait60[i] = 0
                self.t_wait60_armed[i] = 0
                self.t_wake_pend[i] = 0
                self.t_rpt_en[i] = 0
                self.t_rpt_cnt[i] = 0
                self.t_rpt_en_arch[i] = 0
                self.t_rpt_cnt_arch[i] = 0
                self.t_tsr[i] = 0
                self.t_rsr[i] = 0
                self.t_tx_cnt[i] = 0
                self.t_rx_cnt[i] = 0
                self.t_out[i] = (old_t_lanecfg[i] >> 4) & 0xF
                self.t_oe[i] = (old_t_lanecfg[i] >> 8) & 0xF
                self.t_edge_rise[i] = 0
                self.t_edge_fall[i] = 0

        # TDM CSR writes
        if tdm_we:
            if tdm_addr == 0:
                self.wheel_len_m1 = tdm_wdata & 7
                self.wheel_en = (tdm_wdata >> 3) & 1
                self.wheel_idx = 0
            elif tdm_addr == 1:
                self.wheel0 = tdm_wdata & 0xFFFF
            elif tdm_addr == 2:
                self.wheel1 = tdm_wdata & 0xFFFF

        # Thread CSR writes
        if tcsr_we:
            if tcsr_addr == D.T_CTRL:
                self.t_running[tcsr_tid] = tcsr_wdata & 1
                if (tcsr_wdata >> 6) & 1:
                    self.t_irq[tcsr_tid] = 1 if (c["_ex_set_irq"] and old_ex_tid == tcsr_tid) else 0
                if (tcsr_wdata >> 7) & 1:
                    self.t_trap[tcsr_tid] = 1 if (trap_req[tcsr_tid] and not ((eff_start >> tcsr_tid) & 1)) else 0
            elif tcsr_addr == D.T_PC_CFG:
                self.t_start_pc[tcsr_tid] = tcsr_wdata & 0x7F
                self.t_trap_pc[tcsr_tid] = (tcsr_wdata >> 8) & 0x7F
            elif tcsr_addr == D.T_DIV:
                self.t_div[tcsr_tid] = tcsr_wdata & 0xFFFF
            elif tcsr_addr == D.T_SHIFT:
                self.t_shift[tcsr_tid] = tcsr_wdata & 0x7FF
            elif tcsr_addr == D.T_LANECFG:
                self.t_lanecfg[tcsr_tid] = tcsr_wdata & 0xFFFF
                if not old_t_running[tcsr_tid]:
                    self.t_out[tcsr_tid] = (tcsr_wdata >> 4) & 0xF
                    self.t_oe[tcsr_tid] = (tcsr_wdata >> 8) & 0xF
            elif tcsr_addr == D.T_LANEIN0:
                self.t_lanein0[tcsr_tid] = (((tcsr_wdata >> 8) & 0x1F) << 5) | (tcsr_wdata & 0x1F)
            elif tcsr_addr == D.T_LANEIN1:
                self.t_lanein1[tcsr_tid] = (((tcsr_wdata >> 8) & 0x1F) << 5) | (tcsr_wdata & 0x1F)
            elif tcsr_addr == D.T_XREG:
                self.t_x[tcsr_tid] = tcsr_wdata & 0xFFFF
            elif tcsr_addr == D.T_YREG:
                self.t_y[tcsr_tid] = tcsr_wdata & 0xFFFF

        # -----------------------------------------------------------------
        # 4. Pin Front-End sequential updates (exact Verilog NBA order!)
        # -----------------------------------------------------------------
        self.prev_uio = uio_s2 & 0x3F
        self.uo_obs_r = c["fe_uo_proto"] & 0x3F
        self.ovr_pulse_en = 0
        self.tcam_trap_en_o = 0
        self.clc_fire_r = 0

        if tmr_rst:
            self.timer = 0
        else:
            self.timer = (old_timer + 1) & 0xFFFFFF

        clc_raw = c["_clc_raw"]
        for i in range(4):
            en_c = self.clc_cfg[i] & 1
            sustain = (self.clc_cfg[i] >> 1) & 0x7F
            if not en_c:
                self.clc_scnt[i] = 0
                self.clc_out_r &= ~(1 << i)
            elif (clc_raw >> i) & 1:
                # 8-bit saturating sustain compare (ERRATA_V02_PIN_FE_CLC_SCNT_WRAP fixed in v0.2.0-rc.1)
                if sustain <= 1 or (self.clc_scnt[i] + 1) >= sustain:
                    self.clc_out_r |= 1 << i
                    if not ((old_clc_out_r >> i) & 1):
                        self.clc_fire_r |= 1 << i
                        self.clc_latched |= 1 << i
                        self.tcap = old_timer
                        self.tcap_src = 0xC0 | (1 << i)
                    if self.clc_scnt[i] != 0x7F:
                        self.clc_scnt[i] = (self.clc_scnt[i] + 1) & 0x7F
                else:
                    self.clc_scnt[i] = (self.clc_scnt[i] + 1) & 0x7F
                    self.clc_out_r &= ~(1 << i)
            else:
                self.clc_scnt[i] = 0
                self.clc_out_r &= ~(1 << i)

        if c["_tcam_win"]:
            widx = c["_tcam_win_idx"]
            wact = c["_tcam_win_act"]
            wpin = wact & 7
            self.tcam_hit_mask |= 1 << widx
            if self.tcam_fire_cnt != 0xFF:
                self.tcam_fire_cnt = (self.tcam_fire_cnt + 1) & 0xFF
            if (wact >> 3) & 1:  # drv_en
                oval = (wact >> 4) & 1
                oeval = (wact >> 5) & 1
                if (wact >> 6) & 1:  # hold
                    self.ovr_hold_en |= 1 << wpin
                    self.ovr_hold_out = (self.ovr_hold_out | (1 << wpin)) if oval else (self.ovr_hold_out & ~(1 << wpin))
                    self.ovr_hold_oe = (self.ovr_hold_oe | (1 << wpin)) if oeval else (self.ovr_hold_oe & ~(1 << wpin))
                else:
                    self.ovr_pulse_en |= 1 << wpin
                    self.ovr_pulse_out = (self.ovr_pulse_out | (1 << wpin)) if oval else (self.ovr_pulse_out & ~(1 << wpin))
                    self.ovr_pulse_oe = (self.ovr_pulse_oe | (1 << wpin)) if oeval else (self.ovr_pulse_oe & ~(1 << wpin))
            if (wact >> 7) & 1:  # clr_hold
                self.ovr_hold_en &= ~(1 << wpin)
            if (wact >> 10) & 1:  # upd_state
                self.tcam_state = (wact >> 8) & 3
            if (wact >> 11) & 1:  # trap_en
                self.tcam_trap_en_o = 1
                self.tcam_trap_tid_o = (wact >> 12) & 3
            if (wact >> 14) & 1:  # cap_ts
                self.tcap = old_timer
                self.tcap_src = (0x14 << 3) | (widx & 7)

        if fe_csr_we:
            if D.PINSEL_BASE <= fe_ca <= 0x08F:
                self.pinsel[fe_ca - D.PINSEL_BASE] = fe_csr_wdata & 0x1F
            elif fe_ca == D.TMR_LO:
                self.timer = (self.timer & 0xFF0000) | (fe_csr_wdata & 0xFFFF)
            elif fe_ca == D.TMR_HI:
                self.timer = (self.timer & 0x00FFFF) | ((fe_csr_wdata & 0xFF) << 16)
            elif 0x0C0 <= fe_ca <= 0x0CE:
                cidx = (fe_ca >> 2) & 3
                creg = fe_ca & 3
                if creg == 0:
                    self.clc_lut[cidx] = fe_csr_wdata & 0xFFFF
                elif creg == 1:
                    self.clc_in_cfg[cidx] = fe_csr_wdata & 0xFFFF
                elif creg == 2:
                    self.clc_cfg[cidx] = fe_csr_wdata & 0x1FF
                    self.clc_scnt[cidx] = 0
                    self.clc_out_r &= ~(1 << cidx)
            elif fe_ca == D.CLC_STAT:
                self.clc_latched = ((old_clc_latched & ~((fe_csr_wdata >> 4) & 0xF)) | self.clc_fire_r) & 0xF
            elif 0x0D0 <= fe_ca <= 0x0E7:
                ridx = (fe_ca - 0x0D0) >> 2
                rreg = fe_ca & 3
                if rreg == 0:
                    self.tcam_val[ridx] = fe_csr_wdata & 0xFFFF
                elif rreg == 1:
                    self.tcam_mask[ridx] = fe_csr_wdata & 0xFFFF
                elif rreg == 2:
                    self.tcam_act[ridx] = fe_csr_wdata & 0xFFFF
            elif fe_ca == D.TCAM_CTRL:
                self.tcam_en = fe_csr_wdata & 1
                if (fe_csr_wdata >> 3) & 1:
                    self.tcam_state = (fe_csr_wdata >> 1) & 3
                if (fe_csr_wdata >> 4) & 1:
                    self.ovr_hold_en = 0
                    self.ovr_pulse_en = 0
                if (fe_csr_wdata >> 5) & 1:
                    self.tcam_hit_mask = (1 << c["_tcam_win_idx"]) if c["_tcam_win"] else 0
                    self.tcam_fire_cnt = 1 if c["_tcam_win"] else 0


# =============================================================================
# Constrained-Random Multi-Thread Program & Scenario Generator
# =============================================================================
WHEEL_PRESETS = [
    [0, 1, 2, 3],
    [0, 1, 2],
    [0, 1, 0, 2],
    [0, 0, 0, 0],
    [0, 1, 2, 3, 0, 1],
    [0, 2, None, 1, 3],
]


def gen_random_thread_prog(rng: random.Random, prog_len: int, turbo: bool) -> List[int]:
    """Generate a valid constrained-random 32-bit VLIW program for one thread."""
    words: List[int] = []
    # Leave last 2 slots for a clean trap handler (drive L2_1, HALT)
    body_len = prog_len - 2
    for pc in range(body_len):
        tx = rng.choices(
            [D.TX_NOP, D.TX_TSR, D.TX_TSR_PEEK, D.TX_TSR_INV, D.TX_DIFF_PEEK, D.TX_DIFF_SHIFT,
             D.TX_C0, D.TX_C1, D.TX_TOG, D.TX_SE0, D.TX_DIFF_J, D.TX_DIFF_K, D.TX_PULL,
             D.TX_L2_0, D.TX_L2_1, D.TX_IDLE_DIFF],
            weights=[5, 4, 2, 2, 3, 3, 2, 2, 3, 2, 2, 2, 3, 1, 1, 2],
            k=1,
        )[0]
        rx = rng.choices(
            [D.RX_NOP, D.RX_SAMP_L0, D.RX_SAMP_L2, D.RX_SAMP_DIFF, D.RX_PUSH,
             D.RX_SAMP_L0_INV, D.RX_CLR, D.RX_ARB_CHK],
            weights=[6, 3, 3, 3, 2, 2, 1, 2],
            k=1,
        )[0]
        oe = rng.choices(
            [D.OE_KEEP, D.OE_L0_DRV, D.OE_L0_HIZ, D.OE_DIFF_DRV, D.OE_DIFF_HIZ,
             D.OE_L1_DRV, D.OE_L1_HIZ, D.OE_ALL_HIZ],
            weights=[5, 3, 3, 3, 2, 2, 2, 1],
            k=1,
        )[0]
        ss = rng.choices(
            [D.SS_NONE, D.SS_L1_0, D.SS_L1_1, D.SS_L1_TOG, D.SS_L3_0, D.SS_L3_1,
             D.SS_L1_HIZ, D.SS_L1_OD0],
            weights=[8, 2, 2, 2, 2, 2, 2, 1],
            k=1,
        )[0]
        crc = rng.choices([D.CRC_NONE, D.CRC_TX, D.CRC_RX, D.CRC_INIT], weights=[7, 3, 3, 1], k=1)[0]
        dly = rng.choices([0, 1, 2], weights=[8, 2, 1], k=1)[0]

        flow = rng.choices(
            [D.FLOW_NEXT, D.FLOW_JMP, D.FLOW_JNZ_X, D.FLOW_JNZ_Y, D.FLOW_JPIN,
             D.FLOW_JFLAG, D.FLOW_RPT, D.FLOW_WAIT, D.FLOW_SET_X, D.FLOW_SET_Y,
             D.FLOW_IRQ, D.FLOW_PULL_WAIT, D.FLOW_HALT, D.FLOW_WAIT_60,
             D.FLOW_WAIT_DPLL, D.FLOW_EVT],
            weights=[12, 2, 3, 3, 3, 4, 4, 2, 3, 3, 2, 1, 1, 2, 3, 3],
            k=1,
        )[0]
        imm = 0
        if flow in (D.FLOW_JMP, D.FLOW_JNZ_X, D.FLOW_JNZ_Y):
            imm = rng.randint(0, body_len - 1)
        elif flow == D.FLOW_JPIN:
            tgt = rng.randint(0, body_len - 1)
            lane = rng.randint(0, 3)
            lvl = rng.randint(0, 1)
            imm = (lvl << 9) | (lane << 7) | tgt
        elif flow == D.FLOW_JFLAG:
            tgt = rng.randint(0, body_len - 1)
            cond = rng.randint(0, 7)
            imm = (cond << 7) | tgt
        elif flow == D.FLOW_RPT:
            # Keep body safely inside body_len (1-inst Turbo and dly>0 are both valid)
            max_bl = min(4, max(1, body_len - pc - 1))
            bl = rng.randint(1, max_bl)
            cnt = rng.choice([0, 1, 2, 3, 4, 5])
            imm = (((bl - 1) & 7) << 7) | (cnt & 0x7F)
        elif flow == D.FLOW_WAIT:
            wm = rng.randint(0, 7)
            arg = rng.randint(0, 3) if wm != D.WM_CLC else rng.randint(1, 0xF)
            imm = (wm << 7) | arg
        elif flow in (D.FLOW_SET_X, D.FLOW_SET_Y):
            imm = rng.randint(0, 6)
        elif flow == D.FLOW_IRQ:
            imm = rng.randint(0, 1)
        elif flow == D.FLOW_WAIT_60:
            imm = rng.randint(0, 6)
        elif flow == D.FLOW_WAIT_DPLL:
            unit = rng.randint(0, 1)
            break_eof = rng.randint(0, 1)
            imm = (break_eof << 1) | unit
        elif flow == D.FLOW_EVT:
            wait_mode = rng.randint(0, 1)
            imm = (wait_mode << 9) | rng.randint(0, 0xF)
        elif flow == D.FLOW_HALT:
            # Avoid halting too early at pc==0
            if pc < 4:
                flow = D.FLOW_NEXT

        words.append(S.encode_vliw(tx=tx, rx=rx, oe=oe, ss=ss, crc=crc, flow=flow, dly=dly, imm=imm))

    # Trap handler at body_len..body_len+1
    words.append(S.encode_vliw(tx=D.TX_L2_1, oe=D.OE_ALL_HIZ, flow=D.FLOW_IRQ, imm=1))
    words.append(S.encode_vliw(flow=D.FLOW_HALT))
    return words


def gen_rpt_rollback_stress_prog(rng: random.Random, prog_len: int, mode: int) -> List[int]:
    """Generate targeted FLOW_RPT + wait/delay/1-inst rollback stress programs."""
    words: List[int] = [
        S.encode_vliw(tx=D.TX_C0, oe=D.OE_L0_DRV),
    ]
    kind = mode % 6
    if kind == 0:
        # 8-pass RPT ending in FLOW_WAIT (edge wait)
        words.append(S.encode_vliw(flow=D.FLOW_RPT, imm=((2 - 1) << 7) | 8))
        words.append(S.encode_vliw(tx=D.TX_TOG))
        words.append(S.encode_vliw(flow=D.FLOW_WAIT, imm=(D.WM_EDGE_RISE << 7) | 1))
    elif kind == 1:
        # 3-pass 1-instruction RPT body (plain + stalling variant)
        words.append(S.encode_vliw(flow=D.FLOW_RPT, imm=((1 - 1) << 7) | 3))
        words.append(S.encode_vliw(tx=D.TX_TOG))
        words.append(S.encode_vliw(flow=D.FLOW_RPT, imm=((1 - 1) << 7) | 3))
        words.append(S.encode_vliw(tx=D.TX_TOG, flow=D.FLOW_WAIT, imm=(D.WM_EDGE_RISE << 7) | 0))
    elif kind == 2:
        # 3-pass RPT with dly > 0 on rpt_end AND on FLOW_RPT itself
        words.append(S.encode_vliw(flow=D.FLOW_RPT, dly=1, imm=((2 - 1) << 7) | 3))
        words.append(S.encode_vliw(tx=D.TX_C1))
        words.append(S.encode_vliw(tx=D.TX_C0, dly=2))
        words.append(S.encode_vliw(flow=D.FLOW_RPT, imm=((1 - 1) << 7) | 3))
        words.append(S.encode_vliw(tx=D.TX_TOG, dly=2))
    elif kind == 3:
        # 4-pass RPT ending in FLOW_WAIT_60
        words.append(S.encode_vliw(flow=D.FLOW_RPT, imm=((2 - 1) << 7) | 4))
        words.append(S.encode_vliw(tx=D.TX_TOG))
        words.append(S.encode_vliw(flow=D.FLOW_WAIT_60, imm=3))
    elif kind == 4:
        # 4-pass RPT ending in FLOW_WAIT_DPLL
        words.append(S.encode_vliw(flow=D.FLOW_RPT, imm=((2 - 1) << 7) | 4))
        words.append(S.encode_vliw(tx=D.TX_TOG))
        words.append(S.encode_vliw(rx=D.RX_SAMP_L0, flow=D.FLOW_WAIT_DPLL, imm=(1 << 1) | 0))
    else:
        # 4-pass RPT ending in FLOW_EVT wait_evt
        words.append(S.encode_vliw(flow=D.FLOW_RPT, imm=((2 - 1) << 7) | 4))
        words.append(S.encode_vliw(tx=D.TX_TOG))
        words.append(S.encode_vliw(flow=D.FLOW_EVT, imm=(1 << 9)))

    # Pad remainder with random body instructions + trap handler
    tail_len = max(4, prog_len - len(words))
    words.extend(gen_random_thread_prog(rng, tail_len, turbo=False))
    return words[:prog_len]


def gen_random_scenario(rng: random.Random, idx: int) -> Dict[str, object]:
    # Cycle through all wheel presets deterministically + random mix
    rpt_stress_wheels = [[0, 1, 2, 3], [0, 1, 2], [0, 1, 0, 2], [0, 0, 0, 0]]
    if idx < 12:
        wheel = rpt_stress_wheels[idx % 4]
    else:
        wheel = WHEEL_PRESETS[idx % len(WHEEL_PRESETS)]
    turbo = (wheel == [0, 0, 0, 0])
    active_tids = sorted({s for s in wheel if s is not None})
    prog_len = rng.randint(14, 24)

    def pick_lane_in() -> int:
        if rng.random() < 0.25:
            return rng.randint(24, 31)  # DPLL0/1 bit/last/eof/locked sources
        return rng.randint(0, 7)

    threads = {}
    for tid in range(4):
        if idx < 12:
            prog = gen_rpt_rollback_stress_prog(rng, prog_len, mode=(idx + tid))
        else:
            prog = gen_random_thread_prog(rng, prog_len, turbo=turbo)
        tx_bm1 = rng.choice([3, 7, 15])
        rx_bm1 = rng.choice([3, 7, 15])
        lsb = rng.randint(0, 1)
        autopull = rng.randint(0, 1)
        autopush = rng.randint(0, 1)
        shift_cfg = tx_bm1 | (rx_bm1 << 4) | (lsb << 8) | (autopull << 9) | (autopush << 10)
        # 50% of threads enable open-drain on some or all lanes
        od_mask = rng.choice([0x0, 0xF, 0x3, 0x5, 0xA])
        init_out = rng.randint(0, 0xF)
        init_oe = rng.randint(0, 0xF)
        trap_clc = rng.choice([0x0, 0x1, 0x3, 0xF])
        lanecfg = od_mask | (init_out << 4) | (init_oe << 8) | (trap_clc << 12)
        lanein0 = (pick_lane_in() << 8) | pick_lane_in()
        lanein1 = (pick_lane_in() << 8) | pick_lane_in()
        div = rng.choice([0, 0, 0, 1, 2])
        tx_init = [rng.randint(0, 0xFFFF) for _ in range(rng.randint(1, 4))]
        threads[tid] = {
            "prog": prog,
            "trap_pc": prog_len - 2,
            "div": div,
            "shift": shift_cfg,
            "lanecfg": lanecfg,
            "lanein0": lanein0,
            "lanein1": lanein1,
            "x_init": rng.randint(0, 5),
            "y_init": rng.randint(0, 5),
            "tx_init": tx_init,
        }

    # Pin crossbar: map uio[0..7] & uo[0..5] across active threads
    pinsel = []
    for p in range(14):
        en = 1 if (p < 8 or rng.random() < 0.7) else 0
        tid = rng.choice(active_tids)
        lane = p & 3
        pinsel.append(D.pinsel_val(en, tid, lane))

    # 4x Pin-CLC configs
    clcs = []
    for c in range(4):
        en = 1 if rng.random() < 0.7 else 0
        sustain = rng.choice([0, 1, 2, 3])
        lut = rng.randint(1, 0xFFFE)
        in_cfg = sum((rng.randint(0, 15) << (4 * k)) for k in range(4))
        clcs.append((lut, in_cfg, en | (sustain << 1)))

    # 6-Rule Wildcard TCAM configs (some enabled, mix of hold & pulse, trap, state)
    tcam_rules = []
    for r in range(6):
        ren = 1 if rng.random() < 0.6 else 0
        val = rng.randint(0, 0xFFFF)
        # Keep masks sparse (2-4 bits) so wildcard rules actually hit during fuzzing!
        mask = 0
        for _ in range(rng.randint(2, 4)):
            mask |= 1 << rng.randint(0, 15)
        pin = rng.randint(0, 7)
        drv_en = rng.randint(0, 1)
        out_val = rng.randint(0, 1)
        oe_val = rng.randint(0, 1)
        # If target pin maps to an OD lane, optionally test OD-safe or push-pull
        hold = rng.randint(0, 1)
        clr_hold = rng.randint(0, 1) if not hold else 0
        upd_state = rng.randint(0, 1)
        next_state = rng.randint(0, 3)
        trap_en = 1 if rng.random() < 0.25 else 0
        trap_tid = rng.choice(active_tids)
        cap_ts = rng.randint(0, 1)
        act = D.pack_tcam_act(
            pin=pin, drv_en=drv_en, out_val=out_val, oe_val=oe_val,
            hold=hold, clr_hold=clr_hold, next_state=next_state,
            upd_state=upd_state, trap_en=trap_en, trap_tid=trap_tid,
            cap_ts=cap_ts, en=ren,
        )
        tcam_rules.append((val, mask, act))

    return {
        "wheel": wheel,
        "active_tids": active_tids,
        "threads": threads,
        "pinsel": pinsel,
        "clcs": clcs,
        "tcam_en": 1 if rng.random() < 0.8 else 0,
        "tcam_rules": tcam_rules,
    }


# =============================================================================
# Testbench Verilog Wrapper (braavos_v02_barrel_core + braavos_v02_pin_fe)
# =============================================================================
TB_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_fuzz_v02_barrel (
    input  wire        clk,
    input  wire        rst,
    input  wire        tmr_rst,

    input  wire        tcsr_we,
    input  wire        tcsr_re,
    input  wire [1:0]  tcsr_tid,
    input  wire [4:0]  tcsr_addr,
    input  wire [15:0] tcsr_wdata,
    output wire [15:0] tcsr_rdata,

    input  wire        tdm_we,
    input  wire [1:0]  tdm_addr,
    input  wire [15:0] tdm_wdata,
    output wire [15:0] tdm_rdata,

    input  wire        fe_csr_we,
    input  wire [8:0]  fe_ca,
    input  wire [15:0] fe_csr_wdata,
    output wire [15:0] fe_csr_rdata,

    input  wire [3:0]  g_start,
    input  wire [3:0]  g_stop,

    input  wire        host_code_en,
    input  wire        host_code_we,
    input  wire        host_code_hi,
    input  wire [8:0]  host_code_addr,
    input  wire [15:0] host_code_din,

    input  wire [7:0]  ui_s2,
    input  wire [7:0]  uio_s2,

    input  wire [1:0]  dpll_avail,
    input  wire [1:0]  dpll_eof,
    input  wire [7:0]  dpll_in,
    input  wire [3:0]  xbar_wake,
    input  wire [3:0]  xbar_start,
    input  wire [3:0]  xbar_trap,

    output wire [7:0]  fe_uio_out,
    output wire [7:0]  fe_uio_oe,
    output wire [5:0]  fe_uo_proto,
    output wire [15:0] lane_out_flat,
    output wire [15:0] lane_oe_flat,
    output wire [15:0] lane_in_flat,
    output wire [3:0]  t_running_o,
    output wire [3:0]  t_irq_o,
    output wire [3:0]  t_rx_avail_o,
    output wire [3:0]  t_tx_space_o,
    output wire [3:0]  clc_out_o,
    output wire [3:0]  clc_fire_o,
    output wire        tcam_trap_en_o,
    output wire [1:0]  tcam_trap_tid_o,
    output wire [23:0] timer_o,
    output wire [3:0]  tx_crc_v,
    output wire [3:0]  tx_crc_bit,
    output wire [3:0]  rx_crc_v,
    output wire [3:0]  rx_crc_bit,
    output wire [3:0]  crc_init_tx,
    output wire [3:0]  crc_init_rx,
    output wire        core_host_irq_pulse,
    output wire [1:0]  dpll_pop,
    output wire [3:0]  t_evt_pulse_o
);

  wire [79:0] lane_in_sel_flat;
  wire [15:0] code_lo_dout, code_hi_dout;
  wire        fe_csr_hit;
  wire [3:0]  dma_tx_full_nc, dma_rx_empty_nc;
  wire [63:0] dma_rx_rdata_nc;
  wire [5:0]  tcam_hit_pulse_nc;

  braavos_v02_barrel_core u_core (
      .clk(clk), .rst(rst),
      .tcsr_we(tcsr_we), .tcsr_re(tcsr_re),
      .tcsr_tid(tcsr_tid), .tcsr_addr(tcsr_addr),
      .tcsr_wdata(tcsr_wdata), .tcsr_rdata(tcsr_rdata),
      .tdm_we(tdm_we), .tdm_addr(tdm_addr),
      .tdm_wdata(tdm_wdata), .tdm_rdata(tdm_rdata),
      .g_start(g_start), .g_stop(g_stop), .t_running_o(t_running_o),
      .host_code_en(host_code_en), .host_code_we(host_code_we),
      .host_code_hi(host_code_hi), .host_code_addr(host_code_addr),
      .host_code_din(host_code_din),
      .code_lo_dout(code_lo_dout), .code_hi_dout(code_hi_dout),
      .lane_in_flat(lane_in_flat), .lane_out_flat(lane_out_flat),
      .lane_oe_flat(lane_oe_flat), .lane_in_sel_flat(lane_in_sel_flat),
      .clc_out(clc_out_o), .clc_fire(clc_fire_o),
      .tcam_trap_en(tcam_trap_en_o), .tcam_trap_tid(tcam_trap_tid_o),
      .tx_crc_v(tx_crc_v), .tx_crc_bit(tx_crc_bit),
      .rx_crc_v(rx_crc_v), .rx_crc_bit(rx_crc_bit),
      .crc_init_tx(crc_init_tx), .crc_init_rx(crc_init_rx),
      .t_irq_o(t_irq_o), .t_rx_avail_o(t_rx_avail_o),
      .t_tx_space_o(t_tx_space_o), .core_host_irq_pulse(core_host_irq_pulse),
      .dpll_avail(dpll_avail), .dpll_eof(dpll_eof), .dpll_pop(dpll_pop),
      .t_evt_pulse_o(t_evt_pulse_o),
      .xbar_wake(xbar_wake), .xbar_start(xbar_start), .xbar_trap(xbar_trap),
      .dma_tx_push(4'd0), .dma_tx_wdata(16'd0), .dma_tx_full(dma_tx_full_nc),
      .dma_rx_pop(4'd0), .dma_rx_empty(dma_rx_empty_nc), .dma_rx_rdata_flat(dma_rx_rdata_nc),
      .rxf_flush_i(4'd0), .txf_flush_i(4'd0), .txf_cnt_o()
  );

  braavos_v02_pin_fe u_pin_fe (
      .clk(clk), .rst(rst), .tmr_rst(tmr_rst),
      .ui_s2(ui_s2), .uio_s2(uio_s2), .dpll_in(dpll_in),
      .lane_out_flat(lane_out_flat), .lane_oe_flat(lane_oe_flat),
      .lane_in_sel_flat(lane_in_sel_flat), .lane_in_flat(lane_in_flat),
      .csr_we(fe_csr_we), .ca(fe_ca), .csr_wdata(fe_csr_wdata),
      .csr_rdata(fe_csr_rdata), .csr_hit(fe_csr_hit),
      .clc_out_o(clc_out_o), .clc_fire_o(clc_fire_o),
      .tcam_trap_en_o(tcam_trap_en_o), .tcam_trap_tid_o(tcam_trap_tid_o),
      .tcam_hit_pulse_o(tcam_hit_pulse_nc),
      .timer_o(timer_o),
      .fe_uio_out(fe_uio_out), .fe_uio_oe(fe_uio_oe), .fe_uo_proto(fe_uo_proto)
  );

endmodule
"""


# =============================================================================
# Cocotb Entrypoint (runs inside vvp when invoked as COCOTB_TEST_MODULES)
# =============================================================================
if os.environ.get("FUZZ_V02_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ReadOnly, RisingEdge

    CHECKED_SIGNALS = [
        "fe_uio_out", "fe_uio_oe", "fe_uo_proto",
        "lane_out_flat", "lane_oe_flat", "lane_in_flat",
        "t_running_o", "t_irq_o", "t_rx_avail_o", "t_tx_space_o",
        "clc_out_o", "clc_fire_o", "tcam_trap_en_o", "tcam_trap_tid_o",
        "timer_o", "tx_crc_v", "tx_crc_bit", "rx_crc_v", "rx_crc_bit",
        "crc_init_tx", "crc_init_rx", "core_host_irq_pulse",
        "dpll_pop", "t_evt_pulse_o",
    ]

    @cocotb.test()
    async def test_differential_fuzz_v02_barrel(dut):
        seed = int(os.environ.get("FUZZ_SEED", "202602"))
        n_progs = int(os.environ.get("FUZZ_PROGRAMS", "140"))
        cycles_per_prog = int(os.environ.get("FUZZ_CYCLES", "120"))
        out_json = Path(os.environ["FUZZ_OUT_JSON"])

        rng = random.Random(seed)
        cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())

        model = V02BarrelPinFeGoldenModel()
        total_cycles = 0
        total_signal_checks = 0
        total_ex_commits = 0
        od_lane_checks = 0
        od_violations = 0
        clc_fires = 0
        tcam_traps = 0
        tcam_fires = 0
        rpt_commits = 0
        wait_dpll_commits = 0
        dpll_pops_observed = 0
        dpll_eofs_observed = 0
        evt_emits_observed = 0
        evt_waits_committed = 0
        xbar_traps_observed = 0
        xbar_starts_observed = 0
        csr_checks = 0
        rx_fifo_words = 0
        wheel_counts: Dict[str, int] = {}
        mismatches: List[Dict[str, object]] = []

        async def tick(
            ui_s2: int = 0,
            uio_s2: int = 0,
            dpll_avail: int = 0,
            dpll_eof: int = 0,
            dpll_in: int = 0,
            xbar_wake: int = 0,
            xbar_start: int = 0,
            xbar_trap: int = 0,
            tcsr_we: int = 0,
            tcsr_re: int = 0,
            tcsr_tid: int = 0,
            tcsr_addr: int = 0,
            tcsr_wdata: int = 0,
            tdm_we: int = 0,
            tdm_addr: int = 0,
            tdm_wdata: int = 0,
            fe_csr_we: int = 0,
            fe_ca: int = 0,
            fe_csr_wdata: int = 0,
            g_start: int = 0,
            g_stop: int = 0,
            tmr_rst: int = 0,
            host_code_en: int = 0,
            host_code_we: int = 0,
            host_code_hi: int = 0,
            host_code_addr: int = 0,
            host_code_din: int = 0,
            rst: int = 0,
            check: bool = True,
            prog_idx: int = -1,
            cyc_idx: int = -1,
        ) -> Tuple[int, int]:
            nonlocal total_cycles, total_signal_checks, total_ex_commits
            nonlocal od_lane_checks, od_violations, clc_fires, tcam_traps, tcam_fires, rpt_commits
            nonlocal wait_dpll_commits, dpll_pops_observed, dpll_eofs_observed
            nonlocal evt_emits_observed, evt_waits_committed, xbar_traps_observed, xbar_starts_observed

            dut.rst.value = rst
            dut.tmr_rst.value = tmr_rst
            dut.tcsr_we.value = tcsr_we
            dut.tcsr_re.value = tcsr_re
            dut.tcsr_tid.value = tcsr_tid
            dut.tcsr_addr.value = tcsr_addr
            dut.tcsr_wdata.value = tcsr_wdata
            dut.tdm_we.value = tdm_we
            dut.tdm_addr.value = tdm_addr
            dut.tdm_wdata.value = tdm_wdata
            dut.fe_csr_we.value = fe_csr_we
            dut.fe_ca.value = fe_ca
            dut.fe_csr_wdata.value = fe_csr_wdata
            dut.g_start.value = g_start
            dut.g_stop.value = g_stop
            dut.host_code_en.value = host_code_en
            dut.host_code_we.value = host_code_we
            dut.host_code_hi.value = host_code_hi
            dut.host_code_addr.value = host_code_addr
            dut.host_code_din.value = host_code_din
            dut.ui_s2.value = ui_s2 & 0xFF
            dut.uio_s2.value = uio_s2 & 0xFF
            dut.dpll_avail.value = dpll_avail & 0x3
            dut.dpll_eof.value = dpll_eof & 0x3
            dut.dpll_in.value = dpll_in & 0xFF
            dut.xbar_wake.value = xbar_wake & 0xF
            dut.xbar_start.value = xbar_start & 0xF
            dut.xbar_trap.value = xbar_trap & 0xF

            await ReadOnly()
            comb = model.eval_comb(
                ui_s2=ui_s2, uio_s2=uio_s2,
                dpll_avail=dpll_avail, dpll_eof=dpll_eof, dpll_in=dpll_in,
                xbar_wake=xbar_wake, xbar_start=xbar_start, xbar_trap=xbar_trap, g_start=g_start,
                host_code_en=host_code_en, host_code_we=host_code_we,
                host_code_hi=host_code_hi, host_code_addr=host_code_addr,
            )
            tcsr_rd = int(dut.tcsr_rdata.value) if dut.tcsr_rdata.value.is_resolvable else -1
            fe_rd = int(dut.fe_csr_rdata.value) if dut.fe_csr_rdata.value.is_resolvable else -1

            if check and not rst:
                total_cycles += 1
                if comb["_ex_commit"]:
                    total_ex_commits += 1
                    if comb["_ex_set_rpt"]:
                        rpt_commits += 1
                    if comb["_ex_flow"] == D.FLOW_WAIT_DPLL:
                        wait_dpll_commits += 1
                        if comb["_ex_dpll_is_eof"]:
                            dpll_eofs_observed += 1
                    if comb["_ex_flow"] == D.FLOW_EVT and ((comb["_ex_imm"] >> 9) & 1):
                        evt_waits_committed += 1
                if comb["dpll_pop"]:
                    dpll_pops_observed += bin(comb["dpll_pop"]).count("1")
                if comb["t_evt_pulse_o"]:
                    evt_emits_observed += bin(comb["t_evt_pulse_o"]).count("1")
                if xbar_trap:
                    xbar_traps_observed += bin(xbar_trap).count("1")
                if xbar_start:
                    xbar_starts_observed += bin(xbar_start).count("1")
                if comb["clc_fire_o"]:
                    clc_fires += bin(comb["clc_fire_o"]).count("1")
                if comb["tcam_trap_en_o"]:
                    tcam_traps += 1
                if comb["_tcam_win"]:
                    tcam_fires += 1

                # Open-drain hardware invariant across all 16 core lanes
                dut_lout = int(dut.lane_out_flat.value)
                dut_loe = int(dut.lane_oe_flat.value)
                for tid in range(4):
                    od_m = model.t_lanecfg[tid] & 0xF
                    for lk in range(4):
                        if (od_m >> lk) & 1:
                            od_lane_checks += 1
                            idx_bit = tid * 4 + lk
                            if ((dut_loe >> idx_bit) & 1) and ((dut_lout >> idx_bit) & 1):
                                od_violations += 1

                for sig in CHECKED_SIGNALS:
                    total_signal_checks += 1
                    got_v = int(getattr(dut, sig).value)
                    exp_v = comb[sig]
                    if got_v != exp_v:
                        if len(mismatches) < 25:
                            mismatches.append({
                                "program": prog_idx,
                                "cycle": cyc_idx,
                                "signal": sig,
                                "rtl": hex(got_v),
                                "golden": hex(exp_v),
                                "wheel_idx": model.wheel_idx,
                                "ex_tid": model.ex_tid,
                                "ex_pc": model.ex_pc,
                                "ex_ir": hex(model.ex_ir),
                            })

            await RisingEdge(dut.clk)
            model.step(
                ui_s2=ui_s2, uio_s2=uio_s2,
                dpll_avail=dpll_avail, dpll_eof=dpll_eof, dpll_in=dpll_in,
                xbar_wake=xbar_wake, xbar_start=xbar_start, xbar_trap=xbar_trap,
                tcsr_we=tcsr_we, tcsr_re=tcsr_re, tcsr_tid=tcsr_tid, tcsr_addr=tcsr_addr, tcsr_wdata=tcsr_wdata,
                tdm_we=tdm_we, tdm_addr=tdm_addr, tdm_wdata=tdm_wdata,
                fe_csr_we=fe_csr_we, fe_ca=fe_ca, fe_csr_wdata=fe_csr_wdata,
                g_start=g_start, g_stop=g_stop, tmr_rst=tmr_rst,
                host_code_en=host_code_en, host_code_we=host_code_we,
                host_code_hi=host_code_hi, host_code_addr=host_code_addr, host_code_din=host_code_din,
                rst=rst, comb=comb,
            )
            return tcsr_rd, fe_rd

        for p_idx in range(n_progs):
            sc = gen_random_scenario(rng, p_idx)
            wkey = str(sc["wheel"])
            wheel_counts[wkey] = wheel_counts.get(wkey, 0) + 1

            # Reset 2 cycles
            for _ in range(2):
                await tick(rst=1, check=False)

            # Program TDM wheel
            tdm_cfg, w0, w1 = D.pack_wheel(sc["wheel"])
            await tick(tdm_we=1, tdm_addr=1, tdm_wdata=w0, check=False)
            await tick(tdm_we=1, tdm_addr=2, tdm_wdata=w1, check=False)
            await tick(tdm_we=1, tdm_addr=0, tdm_wdata=tdm_cfg, check=False)

            # Load programs into real IHP code SRAM #1/#2 via host_code_* port & configure threads
            for tid in sc["active_tids"]:
                tcfg = sc["threads"][tid]
                for pc, w32 in enumerate(tcfg["prog"]):
                    addr9 = (tid << 7) | pc
                    await tick(host_code_en=1, host_code_we=1, host_code_hi=0,
                               host_code_addr=addr9, host_code_din=w32 & 0xFFFF, check=False)
                    await tick(host_code_en=1, host_code_we=1, host_code_hi=1,
                               host_code_addr=addr9, host_code_din=(w32 >> 16) & 0xFFFF, check=False)
                for reg, val in [
                    (D.T_PC_CFG, (tcfg["trap_pc"] << 8) | 0),
                    (D.T_DIV, tcfg["div"]),
                    (D.T_SHIFT, tcfg["shift"]),
                    (D.T_LANECFG, tcfg["lanecfg"]),
                    (D.T_LANEIN0, tcfg["lanein0"]),
                    (D.T_LANEIN1, tcfg["lanein1"]),
                    (D.T_XREG, tcfg["x_init"]),
                    (D.T_YREG, tcfg["y_init"]),
                ]:
                    await tick(tcsr_we=1, tcsr_tid=tid, tcsr_addr=reg, tcsr_wdata=val, check=False)
                for txw in tcfg["tx_init"]:
                    await tick(tcsr_we=1, tcsr_tid=tid, tcsr_addr=D.T_TXDATA, tcsr_wdata=txw, check=False)

            # Configure crossbar, Pin-CLC, and TCAM
            for p_i, pv in enumerate(sc["pinsel"]):
                await tick(fe_csr_we=1, fe_ca=D.PINSEL_BASE + p_i, fe_csr_wdata=pv, check=False)
            for c_i, (clut, cin, ccfg) in enumerate(sc["clcs"]):
                base = D.CLC_BASE + c_i * D.CLC_STRIDE
                await tick(fe_csr_we=1, fe_ca=base + 0, fe_csr_wdata=clut, check=False)
                await tick(fe_csr_we=1, fe_ca=base + 1, fe_csr_wdata=cin, check=False)
                await tick(fe_csr_we=1, fe_ca=base + 2, fe_csr_wdata=ccfg, check=False)
            for r_i, (tv, tm, ta) in enumerate(sc["tcam_rules"]):
                base = D.TCAM_BASE + r_i * D.TCAM_STRIDE
                await tick(fe_csr_we=1, fe_ca=base + 0, fe_csr_wdata=tv, check=False)
                await tick(fe_csr_we=1, fe_ca=base + 1, fe_csr_wdata=tm, check=False)
                await tick(fe_csr_we=1, fe_ca=base + 2, fe_csr_wdata=ta, check=False)
            await tick(fe_csr_we=1, fe_ca=D.TCAM_CTRL, fe_csr_wdata=(1 << 3) | sc["tcam_en"], check=False)

            # Start all active threads simultaneously!
            start_mask = sum(1 << t for t in sc["active_tids"])
            await tick(g_start=start_mask, check=True, prog_idx=p_idx, cyc_idx=0)

            # Run cycles_per_prog cycles with randomized external pins + DPLL/xbar + live TX refills
            for cyc in range(1, cycles_per_prog + 1):
                ui_v = rng.randint(0, 0xFF)
                uio_v = rng.randint(0, 0xFF)
                d_avail = rng.randint(0, 3) if rng.random() < 0.55 else 0
                d_eof = rng.randint(0, 3) if rng.random() < 0.25 else 0
                d_in = rng.randint(0, 0xFF)
                x_wake = sum((1 << t) for t in range(4) if rng.random() < 0.14)
                x_start = sum((1 << t) for t in sc["active_tids"] if rng.random() < 0.02)
                x_trap = sum((1 << t) for t in sc["active_tids"] if rng.random() < 0.02)
                t_we = 0
                t_tid = 0
                t_addr = 0
                t_wdata = 0
                if rng.random() < 0.08:
                    t_we = 1
                    t_tid = rng.choice(sc["active_tids"])
                    t_addr = D.T_TXDATA
                    t_wdata = rng.randint(0, 0xFFFF)
                await tick(
                    ui_s2=ui_v, uio_s2=uio_v,
                    dpll_avail=d_avail, dpll_eof=d_eof, dpll_in=d_in,
                    xbar_wake=x_wake, xbar_start=x_start, xbar_trap=x_trap,
                    tcsr_we=t_we, tcsr_tid=t_tid, tcsr_addr=t_addr, tcsr_wdata=t_wdata,
                    check=True, prog_idx=p_idx, cyc_idx=cyc,
                )

            # Stop all threads & audit CSRs + drain RX FIFOs
            await tick(g_stop=0xF, check=True, prog_idx=p_idx, cyc_idx=cycles_per_prog + 1)

            for tid in sc["active_tids"]:
                for reg in (D.T_CTRL, D.T_XREG, D.T_YREG, D.T_STATUS, D.T_TXDATA):
                    exp_r = model.read_tcsr(tid, reg)
                    got_r, _ = await tick(tcsr_tid=tid, tcsr_addr=reg, check=False)
                    csr_checks += 1
                    if got_r != exp_r and len(mismatches) < 25:
                        mismatches.append({
                            "program": p_idx, "cycle": "CSR_AUDIT",
                            "signal": f"T{tid}_CSR_{reg:#x}", "rtl": hex(got_r), "golden": hex(exp_r),
                        })
                # Drain RX FIFO words
                while not model.rxf[tid].empty:
                    exp_w = model.rxf[tid].head
                    got_w, _ = await tick(tcsr_re=1, tcsr_tid=tid, tcsr_addr=D.T_RXDATA, check=False)
                    rx_fifo_words += 1
                    if got_w != exp_w and len(mismatches) < 25:
                        mismatches.append({
                            "program": p_idx, "cycle": "RX_FIFO",
                            "signal": f"T{tid}_RXDATA", "rtl": hex(got_w), "golden": hex(exp_w),
                        })

            for ca in (D.CLC_STAT, D.TCAM_CTRL, D.TCAM_STAT, D.TCAP_LO, D.TCAP_HI):
                exp_f = model.read_fe_csr(ca)
                _, got_f = await tick(fe_ca=ca, check=False)
                csr_checks += 1
                if got_f != exp_f and len(mismatches) < 25:
                    mismatches.append({
                        "program": p_idx, "cycle": "FE_CSR_AUDIT",
                        "signal": f"FE_CSR_{ca:#x}", "rtl": hex(got_f), "golden": hex(exp_f),
                    })

            if mismatches:
                break

        summary = {
            "seed": seed,
            "programs_target": n_progs,
            "programs_completed": p_idx + 1 if not mismatches else p_idx,
            "cycles_per_program": cycles_per_prog,
            "total_cycles_verified": total_cycles,
            "total_signal_checks": total_signal_checks,
            "total_ex_instructions_committed": total_ex_commits,
            "rpt_instructions_committed": rpt_commits,
            "wait_dpll_commits": wait_dpll_commits,
            "dpll_pops_observed": dpll_pops_observed,
            "dpll_eofs_observed": dpll_eofs_observed,
            "evt_emits_observed": evt_emits_observed,
            "evt_waits_committed": evt_waits_committed,
            "xbar_traps_observed": xbar_traps_observed,
            "xbar_starts_observed": xbar_starts_observed,
            "od_lane_cycle_checks": od_lane_checks,
            "od_violations": od_violations,
            "clc_fires_observed": clc_fires,
            "tcam_fires_observed": tcam_fires,
            "tcam_traps_observed": tcam_traps,
            "csr_audits_verified": csr_checks,
            "rx_fifo_words_verified": rx_fifo_words,
            "wheel_distribution": wheel_counts,
            "clc_scnt_wrap_erratum_hits": model.clc_scnt_wrap_erratum_hits,
            "discovered_rtl_errata": [
                {
                    "id": "ERRATA_V02_PIN_FE_CLC_SCNT_WRAP",
                    "file": "v02/rtl/braavos_v02_pin_fe.v",
                    "line": 305,
                    "severity": "medium",
                    "summary": "7-bit addition `clc_scnt[i] + 7'd1 >= clc_cfg[i][7:1]` wraps from 7'h7F (127) to 7'd0 when sustain >= 2, causing clc_out_r[i] to drop low for `sustain` cycles and spuriously re-fire clc_fire_r[i] every 128 cycles on a steady-high input.",
                    "recommended_fix": "Widen comparison to 8-bit: `({1'b0, clc_scnt[i]} + 8'd1 >= {1'b0, clc_cfg[i][7:1]})` or add `(clc_scnt[i] == 7'h7F) ||`.",
                    "observed_hits": model.clc_scnt_wrap_erratum_hits,
                }
            ] if model.clc_scnt_wrap_erratum_hits > 0 else [],
            "mismatch_count": len(mismatches),
            "mismatches": mismatches,
            "passed": (len(mismatches) == 0 and od_violations == 0),
        }
        out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        assert od_violations == 0, f"Open-drain violation detected ({od_violations})!"
        assert not mismatches, f"Differential mismatch: {mismatches[0]}"


# =============================================================================
# CLI Runner
# =============================================================================
def run_fuzzer(
    v02_rtl: Path,
    v01_src: Path,
    sram_dir: Path,
    programs: int = 152,
    cycles: int = 120,
    seed: int = 202602,
    json_out: Optional[Path] = None,
) -> Dict[str, object]:
    t0 = time.monotonic()
    tmp_dir = Path(tempfile.mkdtemp(prefix="braavos_v02_fuzz_"))
    try:
        tb_v = tmp_dir / "tb_fuzz_v02_barrel.v"
        tb_v.write_text(TB_VERILOG, encoding="utf-8")
        out_json = json_out or (tmp_dir / "fuzz_v02_results.json")

        sources = [
            sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            v01_src / "braavos_fifo.v",
            v02_rtl / "braavos_v02_barrel_core.v",
            v02_rtl / "braavos_v02_pin_fe.v",
            tb_v,
        ]
        vvp_path = tmp_dir / "sim.vvp"
        compile_cmd = [
            "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
            f"-I{v02_rtl}", "-s", "tb_fuzz_v02_barrel",
            "-o", str(vvp_path),
            *[str(s) for s in sources],
        ]
        cp = subprocess.run(compile_cmd, capture_output=True, text=True)
        if cp.returncode != 0:
            raise RuntimeError(f"iverilog failed:\n{cp.stdout}\n{cp.stderr}")

        def ccfg(*a: str) -> str:
            return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *a], text=True).strip()

        vpi_entry = ccfg("--lib-entry", "vpi", "icarus")
        libpython = ccfg("--libpython")
        pygpi_ep = ccfg("--pygpi-entry-point")
        pybin = ccfg("--python-bin")

        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = pybin
        env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
        env["FUZZ_V02_COCOTB"] = "1"
        env["FUZZ_SEED"] = str(seed)
        env["FUZZ_PROGRAMS"] = str(programs)
        env["FUZZ_CYCLES"] = str(cycles)
        env["FUZZ_OUT_JSON"] = str(out_json)
        env["COCOTB_TEST_MODULES"] = "fuzz_v02_barrel"
        env["COCOTB_TOPLEVEL"] = "tb_fuzz_v02_barrel"
        env["COCOTB_RESULTS_FILE"] = str(tmp_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "WARNING"
        env["PYTHONPATH"] = f"{_THIS_DIR}:{_SW_DIR}:{_SPEC_DIR}:{env.get('PYTHONPATH', '')}"

        rp = subprocess.run(
            ["vvp", "-m", vpi_entry, str(vvp_path)],
            cwd=tmp_dir, env=env, capture_output=True, text=True, timeout=180,
        )
        elapsed = round(time.monotonic() - t0, 2)
        if not out_json.exists():
            raise RuntimeError(f"Fuzzer did not emit JSON (rc={rp.returncode}):\n{rp.stdout[-800:]}\n{rp.stderr[-800:]}")
        data = json.loads(out_json.read_text(encoding="utf-8"))
        data["elapsed_s"] = elapsed
        data["vvp_rc"] = rp.returncode
        out_json.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        return data
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


def main() -> int:
    repo_root = _V02_DIR.parent
    ap = argparse.ArgumentParser(description="BRAAVOS v0.2 Multi-Thread Differential Fuzzer")
    ap.add_argument("--v02-rtl", type=Path, default=_V02_DIR / "rtl")
    ap.add_argument("--v01-src", type=Path, default=repo_root / "src")
    ap.add_argument("--sram-dir", type=Path, default=repo_root / "test" / "sram_model")
    ap.add_argument("--programs", type=int, default=152)
    ap.add_argument("--cycles", type=int, default=120)
    ap.add_argument("--seed", type=int, default=202602)
    ap.add_argument("--json-out", type=Path, default=_THIS_DIR / "fuzz_v02_results.json")
    args = ap.parse_args()

    res = run_fuzzer(
        v02_rtl=args.v02_rtl,
        v01_src=args.v01_src,
        sram_dir=args.sram_dir,
        programs=args.programs,
        cycles=args.cycles,
        seed=args.seed,
        json_out=args.json_out,
    )
    print(
        f"[FUZZ v0.2] {'PASS' if res['passed'] else 'FAIL'} | "
        f"programs={res['programs_completed']}/{res['programs_target']} "
        f"cycles={res['total_cycles_verified']:,} "
        f"checks={res['total_signal_checks']:,} "
        f"ex_commits={res['total_ex_instructions_committed']:,} "
        f"rpt={res['rpt_instructions_committed']} "
        f"wait_dpll={res['wait_dpll_commits']} (pops={res['dpll_pops_observed']}, eofs={res['dpll_eofs_observed']}) "
        f"evt={res['evt_emits_observed']}/{res['evt_waits_committed']} "
        f"od_checks={res['od_lane_cycle_checks']:,} (viol={res['od_violations']}) "
        f"clc_fires={res['clc_fires_observed']} tcam_fires={res['tcam_fires_observed']} "
        f"csr={res['csr_audits_verified']} rxf={res['rx_fifo_words_verified']} "
        f"mismatches={res['mismatch_count']} ({res['elapsed_s']}s)"
    )
    if not res["passed"]:
        print("First mismatch:", res["mismatches"][0] if res["mismatches"] else "unknown")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
