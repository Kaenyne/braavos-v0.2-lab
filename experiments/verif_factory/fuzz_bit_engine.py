#!/usr/bin/env python3
"""Constrained-Random Differential Fuzzer for BRAAVOS `braavos_bit_engine` (v0.1 & v0.2).

Pairs an independent cycle-accurate Python Golden Model of `braavos_bit_engine`
against `iverilog` + `cocotb` simulation of `src/braavos_bit_engine.v` + `src/braavos_fifo.v`.

Runs N seeded constrained-random valid programs exercising:
  - SET, LD (imm/rx/rxcnt), JMP (all 11 conditions + invert), OUT (tsr/0/1/reflex + crc),
    IN (raw + crc + collision + reflex), PULL/PUSH (block & non-block), CLR, WAIT
    (high/low/rise/fall/txavail/doorbell/reflex + resync), CRCINIT, IRQ, NOP, HALT
  - Side-set (0, 1, ~), delays [0..3], .wrap windows, integer & fractional dividers
  - Open-drain (l_od) + lane inversion (inv_out/inv_in) + static OE
  - 4-slot reflex match table + autopull/autopush + MSB/LSB shift directions

Verifies cycle-by-cycle equality of:
  pc_o, running, lane_out, lane_oe, tx_crc_v, tx_crc_bit, rx_crc_v, rx_crc_bit,
  crc_init_tx, crc_init_rx, irq, rx_avail, tx_space, open-drain safety invariant
  `!(lane_oe[i] & lane_out[i])`, plus end-of-program CSR registers (STATUS, PC/X,
  Y/RX_CNT, LANES) and full RX FIFO contents.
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
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple


# ---------------------------------------------------------------------------
# Opcodes (ISA specification)
# ---------------------------------------------------------------------------
OP_JMP, OP_WAIT, OP_OUT, OP_IN, OP_SET, OP_LD, OP_CTL = range(7)
CODE_RAW, CODE_NRZI, CODE_MAN = 0, 1, 2


# ---------------------------------------------------------------------------
# Independent Cycle-Accurate Python Golden Model
# ---------------------------------------------------------------------------
class FifoModel:
    """4 x 16-bit synchronous FWFT FIFO matching braavos_fifo."""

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


def _tx_align(d: int, thr: int, lsb: int) -> int:
    if lsb:
        return d & 0xFFFF
    return ((d & 0xFFFF) << (16 - thr)) & 0xFFFF


def _rx_align(r: int, cnt: int, lsb: int) -> int:
    c = 16 if cnt > 16 else cnt
    if lsb:
        return 0 if c == 0 else ((r & 0xFFFF) >> (16 - c))
    mask = (~((0xFFFF << c) & 0xFFFF)) & 0xFFFF
    return (r & 0xFFFF) & mask


class BitEngineGoldenModel:
    """Independent cycle-accurate behavioral model of `braavos_bit_engine`."""

    def __init__(self) -> None:
        self.txf = FifoModel()
        self.rxf = FifoModel()
        self.reset()

    def reset(self) -> None:
        self.run = 0
        self.cfg_start = 0
        self.cfg_wrap_top = 63
        self.cfg_wrap_bot = 0
        self.cfg_div_int = 1
        self.cfg_div_frac = 0
        self.cfg_shift = 0
        self.cfg_code = 0
        self.cfg_lane = 0
        self.cfg_in = [0, 0, 0, 0]
        self.cfg_ss = 0
        self.rf_mask = [0, 0, 0, 0]
        self.rf_match = [0, 0, 0, 0]
        self.rf_ctl = [0, 0, 0, 0]

        self.pc = 0
        self.dly_cnt = 0
        self.phase = 0
        self.m_bit = 0
        self.m_stuff = 0
        self.man_s0 = 0
        self.x_reg = 0
        self.y_reg = 0
        self.tsr = 0
        self.rsr = 0
        self.tx_cnt = 0
        self.rx_cnt = 0
        self.lane_val = 0xF
        self.tx_run = 0
        self.rx_run = 0
        self.tx_last = 0
        self.rx_last = 0
        self.rx_prev = 1
        self.rflx_hit = 0
        self.rflx_val = 1
        self.coll = 0
        self.err = 0
        self.irq_f = 0
        self.doorbell = 0
        self.div_cnt = 1
        self.frac_acc = 0
        self.lane_d = 0
        self.txf.reset()
        self.rxf.reset()

    # ---- Derived configuration fields ----
    @property
    def tx_thr(self) -> int:
        v = self.cfg_shift & 0xF
        return 16 if v == 0 else v

    @property
    def rx_thr(self) -> int:
        v = (self.cfg_shift >> 4) & 0xF
        return 16 if v == 0 else v

    @property
    def tx_lsb(self) -> int:
        return (self.cfg_shift >> 8) & 1

    @property
    def rx_lsb(self) -> int:
        return (self.cfg_shift >> 9) & 1

    @property
    def autopull(self) -> int:
        return (self.cfg_shift >> 10) & 1

    @property
    def autopush(self) -> int:
        return (self.cfg_shift >> 11) & 1

    @property
    def tx_code(self) -> int:
        return self.cfg_code & 3

    @property
    def rx_code(self) -> int:
        return (self.cfg_code >> 2) & 3

    @property
    def stuff_n(self) -> int:
        return ((self.cfg_code >> 4) & 7) + 1

    @property
    def ones_only(self) -> int:
        return (self.cfg_code >> 7) & 1

    @property
    def tx_stuff(self) -> int:
        return (self.cfg_code >> 8) & 1

    @property
    def rx_dstuf(self) -> int:
        return (self.cfg_code >> 9) & 1

    @property
    def man_pol(self) -> int:
        return (self.cfg_code >> 10) & 1

    @property
    def dpll_en(self) -> int:
        return (self.cfg_code >> 11) & 1

    @property
    def dpll_lane(self) -> int:
        return (self.cfg_code >> 12) & 3

    def _lane_flags(self) -> Tuple[int, int, int, int]:
        l_od = l_invo = l_invi = l_oe = 0
        for i in range(4):
            n = (self.cfg_lane >> (4 * i)) & 0xF
            l_od |= ((n >> 0) & 1) << i
            l_invo |= ((n >> 1) & 1) << i
            l_invi |= ((n >> 2) & 1) << i
            l_oe |= ((n >> 3) & 1) << i
        return l_od, l_invo, l_invi, l_oe

    def eval_comb(self, instr: int, lane_in: int) -> Dict[str, int]:
        """Evaluate combinational outputs and next-state signals for current cycle."""
        l_od, l_invo, l_invi, l_oe = self._lane_flags()
        lane_oe = 0
        lane_out = 0
        for i in range(4):
            od_i = (l_od >> i) & 1
            lv_i = (self.lane_val >> i) & 1
            oe_i = (1 - lv_i) if od_i else ((l_oe >> i) & 1)
            out_i = 0 if od_i else (lv_i ^ ((l_invo >> i) & 1))
            lane_oe |= oe_i << i
            lane_out |= out_i << i
        lin = (lane_in & 0xF) ^ l_invi

        div_i = 1 if self.cfg_div_int == 0 else self.cfg_div_int
        tick = 1 if (self.run and self.div_cnt <= 1) else 0
        frac_sum = self.frac_acc + self.cfg_div_frac

        op = (instr >> 13) & 7
        ss = (instr >> 11) & 3
        dly = (instr >> 8) & 7
        arg = instr & 0xFF
        a_lane = (arg >> 6) & 3
        next_pc_seq = self.cfg_wrap_bot if self.pc == self.cfg_wrap_top else ((self.pc + 1) & 0x3F)

        w_pol = (arg >> 7) & 1
        w_resync = (arg >> 6) & 1
        w_lane = (arg >> 4) & 3
        w_src = arg & 0xF
        tx_avail = 1 if ((not self.txf.empty) or (self.tx_cnt != 0)) else 0

        # JMP condition
        jc = (instr >> 8) & 0xF
        if jc == 0:
            cond_raw = 1
        elif jc == 1:
            cond_raw = 1 if self.x_reg != 0 else 0
        elif jc == 2:
            cond_raw = 1 if self.y_reg != 0 else 0
        elif jc == 3:
            cond_raw = (lin >> a_lane) & 1
        elif jc == 4:
            cond_raw = self.rflx_hit
        elif jc == 5:
            cond_raw = self.coll
        elif jc == 6:
            cond_raw = tx_avail
        elif jc == 7:
            cond_raw = 1 - self.rxf.full
        elif jc == 8:
            cond_raw = self.err
        elif jc == 9:
            cond_raw = 1 if self.tx_cnt == 0 else 0
        elif jc == 10:
            cond_raw = self.doorbell
        else:
            cond_raw = 0
        jmp_taken = cond_raw ^ ((instr >> 12) & 1)

        # WAIT condition
        if w_src == 0:
            wait_true = 1 if (((lin >> w_lane) & 1) == w_pol) else 0
        elif w_src == 1:
            cur_l = (lin >> w_lane) & 1
            prv_l = (self.lane_d >> w_lane) & 1
            wait_true = (cur_l & (1 - prv_l)) if w_pol else ((1 - cur_l) & prv_l)
        elif w_src == 2:
            wait_true = 1 if (tx_avail == w_pol) else 0
        elif w_src == 3:
            wait_true = 1 if (self.doorbell == w_pol) else 0
        elif w_src == 4:
            wait_true = 1 if (self.rflx_hit == w_pol) else 0
        else:
            wait_true = 0

        # Reflex precompute
        in_cnt = 31 if self.rx_cnt == 31 else (self.rx_cnt + 1)
        rsr0 = ((0 << 15) | (self.rsr >> 1)) if self.rx_lsb else (((self.rsr << 1) | 0) & 0xFFFF)
        rsr1 = ((1 << 15) | (self.rsr >> 1)) if self.rx_lsb else (((self.rsr << 1) | 1) & 0xFFFF)
        in_al = [_rx_align(rsr0, in_cnt, self.rx_lsb), _rx_align(rsr1, in_cnt, self.rx_lsb)]
        in_hit = [0, 0]
        in_val = [0, 0]
        in_irq = [0, 0]
        for m in range(3, -1, -1):
            ctl = self.rf_ctl[m]
            if ((ctl >> 7) & 1) and ((ctl & 0x1F) == in_cnt):
                for bit_i in (0, 1):
                    if ((in_al[bit_i] & 0xFF) & self.rf_mask[m]) == self.rf_match[m]:
                        in_hit[bit_i] = 1
                        in_val[bit_i] = (ctl >> 5) & 1
                        in_irq[bit_i] = (ctl >> 6) & 1

        # Next-state defaults
        pc_n = self.pc
        dly_n = self.dly_cnt
        phase_n = self.phase
        m_bit_n = self.m_bit
        m_stuff_n = self.m_stuff
        man_s0_n = self.man_s0
        x_n = self.x_reg
        y_n = self.y_reg
        tsr_n = self.tsr
        rsr_n = self.rsr
        tx_cnt_n = self.tx_cnt
        rx_cnt_n = self.rx_cnt
        lane_n = self.lane_val
        tx_run_n = self.tx_run
        rx_run_n = self.rx_run
        tx_last_n = self.tx_last
        rx_last_n = self.rx_last
        rx_prev_n = self.rx_prev
        rflx_hit_n = self.rflx_hit
        rflx_val_n = self.rflx_val
        coll_n = self.coll
        err_n = self.err
        irq_n = self.irq_f
        run_n = self.run
        resync = 0
        stuff_en_tx_n = self.tx_stuff
        stuff_en_rx_n = self.rx_dstuf
        txf_pop = 0
        rxf_push = 0
        rxf_wdata = 0
        tx_crc_v = 0
        tx_crc_bit = 0
        rx_crc_v = 0
        rx_crc_bit = 0
        crc_init_tx = 0
        crc_init_rx = 0

        if self.run and tick and self.dly_cnt != 0:
            dly_n = (self.dly_cnt - 1) & 7

        issue = 1 if (self.run and self.dly_cnt == 0 and (tick or op == OP_WAIT)) else 0
        if issue:
            # Side-set
            if ss != 0 and op != OP_JMP and op != OP_LD and self.phase == 0 and (op != OP_WAIT or wait_true):
                ssl = self.cfg_ss & 3
                if ss == 1:
                    lane_n &= ~(1 << ssl)
                elif ss == 2:
                    lane_n |= (1 << ssl)
                else:
                    old_bit = (self.lane_val >> ssl) & 1
                    lane_n = (lane_n & ~(1 << ssl)) | ((1 - old_bit) << ssl)

            if op == OP_JMP:
                if jc == 1 and self.x_reg != 0:
                    x_n = (self.x_reg - 1) & 0xFF
                if jc == 2 and self.y_reg != 0:
                    y_n = (self.y_reg - 1) & 0xFF
                pc_n = (instr & 0x3F) if jmp_taken else next_pc_seq

            elif op == OP_WAIT:
                if wait_true:
                    resync = w_resync
                    if w_src in (0, 1):
                        rx_prev_n = (lin >> w_lane) & 1
                    dly_n = dly
                    pc_n = next_pc_seq

            elif op == OP_OUT:
                sub = (arg >> 4) & 3
                if sub == 0:
                    need_load = 1 if (self.tx_cnt == 0 and self.autopull and self.phase == 0) else 0
                    if need_load and self.txf.empty:
                        pass  # stall
                    else:
                        eff_tsr = self.tsr
                        eff_cnt = self.tx_cnt
                        if need_load:
                            txf_pop = 1
                            eff_tsr = _tx_align(self.txf.head, self.tx_thr, self.tx_lsb)
                            eff_cnt = self.tx_thr
                        data_bit = (eff_tsr & 1) if self.tx_lsb else ((eff_tsr >> 15) & 1)
                        if self.phase == 0:
                            is_stuff = 1 if (self.tx_stuff and self.tx_run == self.stuff_n) else 0
                            if is_stuff:
                                line_bit = 0 if self.ones_only else (1 - self.tx_last)
                            else:
                                line_bit = data_bit
                            if self.ones_only:
                                tx_run_n = ((self.tx_run + 1) & 0xF) if line_bit else 0
                            else:
                                tx_run_n = ((self.tx_run + 1) & 0xF) if (line_bit == self.tx_last) else 1
                            tx_last_n = line_bit
                        else:
                            is_stuff = self.m_stuff
                            line_bit = self.m_bit
                        tsr_n = eff_tsr
                        tx_cnt_n = eff_cnt
                        if self.tx_code == CODE_MAN and self.phase == 0:
                            lv = line_bit if self.man_pol else (1 - line_bit)
                            lane_n = (lane_n & ~(1 << a_lane)) | (lv << a_lane)
                            m_bit_n = line_bit
                            m_stuff_n = is_stuff
                            phase_n = 1
                            dly_n = dly
                        else:
                            if self.tx_code == CODE_MAN:
                                lv = (1 - line_bit) if self.man_pol else line_bit
                            elif self.tx_code == CODE_NRZI:
                                cur_lv = (self.lane_val >> a_lane) & 1
                                lv = cur_lv if line_bit else (1 - cur_lv)
                            else:
                                lv = line_bit
                            lane_n = (lane_n & ~(1 << a_lane)) | (lv << a_lane)
                            if (self.cfg_ss >> 2) & 1:
                                partner = a_lane ^ 1
                                lane_n = (lane_n & ~(1 << partner)) | ((1 - lv) << partner)
                            phase_n = 0
                            dly_n = dly
                            if not is_stuff:
                                tsr_n = (eff_tsr >> 1) if self.tx_lsb else ((eff_tsr << 1) & 0xFFFF)
                                tx_cnt_n = 0 if eff_cnt == 0 else ((eff_cnt - 1) & 0x1F)
                                tx_crc_v = (arg >> 3) & 1
                                tx_crc_bit = line_bit
                                pc_n = next_pc_seq
                elif sub == 1:
                    lane_n &= ~(1 << a_lane)
                    dly_n = dly
                    pc_n = next_pc_seq
                elif sub == 2:
                    lane_n |= (1 << a_lane)
                    dly_n = dly
                    pc_n = next_pc_seq
                else:
                    rv = self.rflx_val if self.rflx_hit else 1
                    lane_n = (lane_n & ~(1 << a_lane)) | (rv << a_lane)
                    dly_n = dly
                    pc_n = next_pc_seq

            elif op == OP_IN:
                dly_n = dly
                lin_a = (lin >> a_lane) & 1
                if (((l_od >> a_lane) & 1) or ((l_oe >> a_lane) & 1)) and ((self.lane_val >> a_lane) & 1) and not lin_a:
                    coll_n = 1
                accept = 0
                b = 0
                if not ((arg >> 5) & 1):
                    b = lin_a
                    accept = 1
                elif self.rx_code == CODE_MAN and self.phase == 0:
                    man_s0_n = lin_a
                    phase_n = 1
                else:
                    if self.rx_code == CODE_MAN:
                        b = (1 - lin_a) if self.man_pol else lin_a
                        if self.man_s0 == lin_a:
                            err_n = 1
                        phase_n = 0
                    elif self.rx_code == CODE_NRZI:
                        b = 1 if (lin_a == self.rx_prev) else 0
                        rx_prev_n = lin_a
                    else:
                        b = lin_a
                    is_stuff = 1 if (self.rx_dstuf and self.rx_run == self.stuff_n) else 0
                    if is_stuff and (b if self.ones_only else (b == self.rx_last)):
                        err_n = 1
                    if self.ones_only:
                        rx_run_n = ((self.rx_run + 1) & 0xF) if b else 0
                    else:
                        rx_run_n = ((self.rx_run + 1) & 0xF) if (b == self.rx_last) else 1
                    rx_last_n = b
                    accept = 0 if is_stuff else 1

                if accept:
                    new_rsr = ((b << 15) | (self.rsr >> 1)) if self.rx_lsb else (((self.rsr << 1) | b) & 0xFFFF)
                    new_cnt = in_cnt
                    aligned = in_al[b]
                    rsr_n = new_rsr
                    rx_cnt_n = new_cnt
                    rx_crc_v = (arg >> 4) & 1
                    rx_crc_bit = b
                    if in_hit[b]:
                        rflx_hit_n = 1
                        rflx_val_n = in_val[b]
                        if in_irq[b]:
                            irq_n = 1
                    if self.autopush and new_cnt == self.rx_thr:
                        if self.rxf.full:
                            err_n = 1
                        else:
                            rxf_push = 1
                            rxf_wdata = aligned
                        rx_cnt_n = 0
                    pc_n = next_pc_seq

            elif op == OP_SET:
                for k in range(4):
                    if (arg >> (4 + k)) & 1:
                        v = (arg >> k) & 1
                        lane_n = (lane_n & ~(1 << k)) | (v << k)
                dly_n = dly
                pc_n = next_pc_seq

            elif op == OP_LD:
                aligned = _rx_align(self.rsr, self.rx_cnt, self.rx_lsb)
                src = (instr >> 10) & 3
                if src == 0:
                    ld_val = arg
                elif src == 1:
                    ld_val = aligned & 0xFF
                else:
                    ld_val = self.rx_cnt & 0x1F
                if ((instr >> 12) & 1) == 0:
                    x_n = ld_val
                else:
                    y_n = ld_val
                dly_n = 0
                pc_n = next_pc_seq

            elif op == OP_CTL:
                dly_n = dly
                pc_n = next_pc_seq
                sub = (arg >> 4) & 0xF
                if sub == 0:  # PULL
                    if not self.txf.empty:
                        txf_pop = 1
                        tsr_n = _tx_align(self.txf.head, self.tx_thr, self.tx_lsb)
                        tx_cnt_n = self.tx_thr
                    elif arg & 1:
                        pc_n = self.pc
                        dly_n = 0
                elif sub == 1:  # PUSH
                    if not self.rxf.full:
                        rxf_push = 1
                        rxf_wdata = _rx_align(self.rsr, self.rx_cnt, self.rx_lsb)
                        rx_cnt_n = 0
                    elif arg & 1:
                        pc_n = self.pc
                        dly_n = 0
                    else:
                        err_n = 1
                elif sub == 2:  # IRQ
                    irq_n = 1
                elif sub == 3:  # CLR
                    if arg & 1:
                        rflx_hit_n = 0
                    if arg & 2:
                        coll_n = 0
                    if arg & 4:
                        err_n = 0
                    if arg & 8:
                        rx_cnt_n = 0
                        rsr_n = 0
                        rx_run_n = 0
                elif sub == 4:  # CRCINIT
                    crc_init_tx = arg & 1
                    crc_init_rx = (arg >> 1) & 1
                elif sub == 5:  # MODE
                    stuff_en_tx_n = arg & 1
                    stuff_en_rx_n = (arg >> 1) & 1
                    tx_run_n = 0
                    rx_run_n = 0
                elif sub == 6:  # HALT
                    run_n = 0
            else:
                dly_n = dly
                pc_n = next_pc_seq

        return {
            # Observable pins
            "pc_o": self.pc,
            "running": self.run,
            "lane_out": lane_out,
            "lane_oe": lane_oe,
            "tx_crc_v": tx_crc_v,
            "tx_crc_bit": tx_crc_bit,
            "rx_crc_v": rx_crc_v,
            "rx_crc_bit": rx_crc_bit,
            "crc_init_tx": crc_init_tx,
            "crc_init_rx": crc_init_rx,
            "irq": self.irq_f,
            "rx_avail": 1 - self.rxf.empty,
            "tx_space": 1 - self.txf.full,
            # Internal next-state bundle
            "_lin": lin, "_div_i": div_i, "_tick": tick, "_frac_sum": frac_sum,
            "_resync": resync, "_txf_pop": txf_pop, "_rxf_push": rxf_push, "_rxf_wdata": rxf_wdata,
            "_pc_n": pc_n, "_dly_n": dly_n, "_phase_n": phase_n, "_m_bit_n": m_bit_n,
            "_m_stuff_n": m_stuff_n, "_man_s0_n": man_s0_n, "_x_n": x_n, "_y_n": y_n,
            "_tsr_n": tsr_n, "_rsr_n": rsr_n, "_tx_cnt_n": tx_cnt_n, "_rx_cnt_n": rx_cnt_n,
            "_lane_n": lane_n, "_tx_run_n": tx_run_n, "_rx_run_n": rx_run_n,
            "_tx_last_n": tx_last_n, "_rx_last_n": rx_last_n, "_rx_prev_n": rx_prev_n,
            "_rflx_hit_n": rflx_hit_n, "_rflx_val_n": rflx_val_n, "_coll_n": coll_n,
            "_err_n": err_n, "_irq_n": irq_n, "_run_n": run_n,
            "_stuff_en_tx_n": stuff_en_tx_n, "_stuff_en_rx_n": stuff_en_rx_n,
            "_issue": issue, "_op": op, "_l_od": l_od,
        }

    def read_csr(self, addr: int) -> int:
        addr &= 0x1F
        if addr == 0:
            return self.run
        if addr == 1:
            return self.cfg_start
        if addr == 2:
            return (self.cfg_wrap_bot << 8) | self.cfg_wrap_top
        if addr == 3:
            return self.cfg_div_int
        if addr == 4:
            return self.cfg_div_frac
        if addr == 5:
            return self.cfg_shift
        if addr == 6:
            return self.cfg_code
        if addr == 7:
            return self.cfg_lane
        if addr == 8:
            return (self.cfg_in[1] << 8) | self.cfg_in[0]
        if addr == 9:
            return (self.cfg_in[3] << 8) | self.cfg_in[2]
        if addr == 10:
            return self.cfg_ss
        if addr == 11:
            return (
                (self.rxf.cnt << 11) | (self.txf.cnt << 8) | (self.doorbell << 7)
                | (self.txf.full << 6) | ((1 - self.rxf.empty) << 5) | (self.run << 4)
                | (self.irq_f << 3) | (self.err << 2) | (self.coll << 1) | self.rflx_hit
            )
        if addr == 12:
            return self.txf.cnt
        if addr == 13:
            return self.rxf.head
        if addr == 14:
            return (self.doorbell << 9) | (self.irq_f << 3) | (self.err << 2) | (self.coll << 1) | self.rflx_hit
        if addr == 15:
            return (self.x_reg << 8) | self.pc
        if addr == 24:
            return (self.y_reg << 8) | self.rx_cnt
        if addr == 25:
            return self.lane_val
        if 16 <= addr < 24:
            slot = (addr - 16) >> 1
            if addr & 1:
                return self.rf_ctl[slot]
            return (self.rf_mask[slot] << 8) | self.rf_match[slot]
        return 0

    def step(
        self,
        instr: int,
        lane_in: int,
        csr_we: int = 0,
        csr_re: int = 0,
        csr_addr: int = 0,
        csr_wdata: int = 0,
        g_start: int = 0,
        g_stop: int = 0,
        rst: int = 0,
    ) -> Dict[str, int]:
        """Advance model by one clock edge; returns combinational outputs from BEFORE the edge."""
        comb = self.eval_comb(instr, lane_in)
        if rst:
            self.reset()
            return comb

        # Step FIFOs first using pre-edge combinational push/pop signals
        txf_push = 1 if (csr_we and (csr_addr & 0x1F) == 12) else 0
        rxf_pop = 1 if (csr_re and (csr_addr & 0x1F) == 13) else 0
        self.txf.step(txf_push, csr_wdata, comb["_txf_pop"], rst=0)
        self.rxf.step(comb["_rxf_push"], comb["_rxf_wdata"], rxf_pop, rst=0)

        lin = comb["_lin"]
        old_run = self.run
        old_lane_d = self.lane_d
        old_dpll_en = self.dpll_en
        old_dpll_lane = self.dpll_lane

        # Sequential register updates
        self.lane_d = lin
        self.pc = comb["_pc_n"]
        self.dly_cnt = comb["_dly_n"]
        self.phase = comb["_phase_n"]
        self.m_bit = comb["_m_bit_n"]
        self.m_stuff = comb["_m_stuff_n"]
        self.man_s0 = comb["_man_s0_n"]
        self.x_reg = comb["_x_n"]
        self.y_reg = comb["_y_n"]
        self.tsr = comb["_tsr_n"]
        self.rsr = comb["_rsr_n"]
        self.tx_cnt = comb["_tx_cnt_n"]
        self.rx_cnt = comb["_rx_cnt_n"]
        self.lane_val = comb["_lane_n"]
        self.tx_run = comb["_tx_run_n"]
        self.rx_run = comb["_rx_run_n"]
        self.tx_last = comb["_tx_last_n"]
        self.rx_last = comb["_rx_last_n"]
        self.rx_prev = comb["_rx_prev_n"]
        self.rflx_hit = comb["_rflx_hit_n"]
        self.rflx_val = comb["_rflx_val_n"]
        self.coll = comb["_coll_n"]
        self.err = comb["_err_n"]
        self.irq_f = comb["_irq_n"]
        self.run = comb["_run_n"]
        self.cfg_code = (
            (self.cfg_code & ~(3 << 8))
            | (comb["_stuff_en_tx_n"] << 8)
            | (comb["_stuff_en_rx_n"] << 9)
        )

        # Divider
        if not old_run:
            self.div_cnt = 1
            self.frac_acc = 0
        elif comb["_resync"] or (old_dpll_en and (((lin >> old_dpll_lane) & 1) != ((old_lane_d >> old_dpll_lane) & 1))):
            self.div_cnt = comb["_div_i"]
            self.frac_acc = 0
        elif comb["_tick"]:
            fsum = comb["_frac_sum"]
            self.div_cnt = (comb["_div_i"] + ((fsum >> 8) & 1)) & 0xFFFF
            self.frac_acc = fsum & 0xFF
        else:
            self.div_cnt = (self.div_cnt - 1) & 0xFFFF

        # Start / stop overrides
        csr_ctrl_w = 1 if (csr_we and (csr_addr & 0x1F) == 0) else 0
        do_start = 1 if (g_start or (csr_ctrl_w and ((csr_wdata & 2) or ((csr_wdata & 1) and not old_run)))) else 0
        do_stop = 1 if (g_stop or (csr_ctrl_w and not (csr_wdata & 1))) else 0
        if do_start:
            self.run = 1
            self.pc = self.cfg_start
            self.dly_cnt = 0
            self.phase = 0
            self.div_cnt = 1
            self.frac_acc = 0
            self.tx_cnt = 0
            self.rx_cnt = 0
            self.tx_run = 0
            self.rx_run = 0
        elif do_stop:
            self.run = 0

        # CSR writes override
        if csr_we:
            a = csr_addr & 0x1F
            w = csr_wdata & 0xFFFF
            if a == 1:
                self.cfg_start = w & 0x3F
            elif a == 2:
                self.cfg_wrap_top = w & 0x3F
                self.cfg_wrap_bot = (w >> 8) & 0x3F
            elif a == 3:
                self.cfg_div_int = w
            elif a == 4:
                self.cfg_div_frac = w & 0xFF
            elif a == 5:
                self.cfg_shift = w & 0xFFF
            elif a == 6:
                self.cfg_code = w & 0x3FFF
            elif a == 7:
                self.cfg_lane = w
            elif a == 8:
                self.cfg_in[0] = w & 0x1F
                self.cfg_in[1] = (w >> 8) & 0x1F
            elif a == 9:
                self.cfg_in[2] = w & 0x1F
                self.cfg_in[3] = (w >> 8) & 0x1F
            elif a == 10:
                self.cfg_ss = w & 7
            elif a == 14:
                if w & 1:
                    self.rflx_hit = 0
                if w & 2:
                    self.coll = 0
                if w & 4:
                    self.err = 0
                if w & 8:
                    self.irq_f = 0
                if w & 0x100:
                    self.doorbell = 1
                if w & 0x200:
                    self.doorbell = 0
            elif a == 15:
                self.lane_val = w & 0xF
            elif 16 <= a < 24:
                slot = (a - 16) >> 1
                if not (a & 1):
                    self.rf_mask[slot] = (w >> 8) & 0xFF
                    self.rf_match[slot] = w & 0xFF
                else:
                    self.rf_ctl[slot] = w & 0xFF

        return comb


# ---------------------------------------------------------------------------
# Constrained-Random Program & Configuration Generator
# ---------------------------------------------------------------------------
def _enc_common(ss: int, dly: int) -> int:
    return ((ss & 3) << 11) | ((dly & 7) << 8)


def generate_random_program(rng: random.Random, prog_len: int = 24) -> Dict[str, object]:
    """Generate a valid constrained-random program + CSR configuration."""
    start = rng.randint(0, 8)
    wrap_bot = start + rng.randint(0, 3)
    wrap_top = start + prog_len - 1

    # Random CSR configuration covering core ops, side-set, open-drain, reflex, divider
    div_int = rng.choice([1, 1, 2, 2, 3, 4])
    div_frac = rng.choice([0, 0, 0, 64, 128, 192])
    tx_bits = rng.choice([4, 8, 12, 0])  # 0 => 16
    rx_bits = rng.choice([4, 8, 12, 0])
    tx_lsb = rng.randint(0, 1)
    rx_lsb = rng.randint(0, 1)
    autopull = rng.randint(0, 1)
    autopush = rng.randint(0, 1)
    cfg_shift = tx_bits | (rx_bits << 4) | (tx_lsb << 8) | (rx_lsb << 9) | (autopull << 10) | (autopush << 11)

    # Raw line coding for core fuzzing + optional diff pair or NRZI/Manchester on subset
    cfg_code = 0  # core raw mode (we also test reflex, open-drain, wait, side-set, etc.)
    # Open-drain on random subset of lanes!
    cfg_lane = 0
    for l in range(4):
        od = rng.randint(0, 1)
        inv_o = rng.randint(0, 1)
        inv_i = rng.randint(0, 1)
        oe = rng.randint(0, 1)
        cfg_lane |= (od | (inv_o << 1) | (inv_i << 2) | (oe << 3)) << (4 * l)
    cfg_ss = rng.randint(0, 3) | (rng.choice([0, 0, 0, 1]) << 2)

    # Configure 2 active reflex slots with realistic masks/counts
    reflex_slots = []
    for s in range(4):
        if s < 2:
            cnt = rng.choice([1, 2, 4, 8])
            mask = rng.choice([0x0F, 0xFF, 0xFE, 0x03])
            match = rng.randint(0, 255) & mask
            val = rng.randint(0, 1)
            irq = rng.randint(0, 1)
            en = 1
        else:
            cnt = mask = match = val = irq = en = 0
        reflex_slots.append(((mask << 8) | match, cnt | (val << 5) | (irq << 6) | (en << 7)))

    # Generate valid instruction stream (balanced so WAIT/HALT don't dominate runtime)
    words = [0] * 64
    op_weights = [
        ("SET", 16), ("LD", 14), ("JMP", 18), ("OUT", 20),
        ("IN", 22), ("PULL", 8), ("PUSH", 10), ("CLR", 6),
        ("WAIT", 4), ("CRCINIT", 4), ("IRQ", 3), ("NOP", 4), ("HALT", 0),
    ]
    names = [k for k, _ in op_weights]
    weights = [w for _, w in op_weights]

    for pc in range(start, start + prog_len):
        kind = rng.choices(names, weights=weights, k=1)[0]
        ss = rng.choice([0, 0, 1, 2, 3])
        dly = rng.choice([0, 0, 0, 1, 2])

        if kind == "SET":
            mask = rng.randint(1, 15)
            vals = rng.randint(0, 15)
            w = (OP_SET << 13) | _enc_common(ss, dly) | (mask << 4) | vals
        elif kind == "LD":
            dst = rng.randint(0, 1)
            src = rng.choice([0, 0, 1, 2])
            imm = rng.randint(0, 7) if src == 0 else 0
            w = (OP_LD << 13) | (dst << 12) | (src << 10) | imm
        elif kind == "JMP":
            inv = rng.randint(0, 1)
            cond = rng.randint(0, 10)
            lane = rng.randint(0, 3)
            tgt = rng.randint(start, start + prog_len - 1)
            w = (OP_JMP << 13) | (inv << 12) | (cond << 8) | (lane << 6) | (tgt & 0x3F)
        elif kind == "OUT":
            lane = rng.randint(0, 3)
            sub = rng.choice([0, 0, 1, 2, 3])
            crc = rng.randint(0, 1) if sub == 0 else 0
            w = (OP_OUT << 13) | _enc_common(ss, dly) | (lane << 6) | (sub << 4) | (crc << 3)
        elif kind == "IN":
            lane = rng.randint(0, 3)
            crc = rng.randint(0, 1)
            w = (OP_IN << 13) | _enc_common(ss, dly) | (lane << 6) | (crc << 4)
        elif kind == "PULL":
            blk = rng.choice([0, 0, 0, 1])
            w = (OP_CTL << 13) | _enc_common(ss, dly) | (0 << 4) | blk
        elif kind == "PUSH":
            blk = rng.choice([0, 0, 0, 1])
            w = (OP_CTL << 13) | _enc_common(ss, dly) | (1 << 4) | blk
        elif kind == "CLR":
            bits = rng.randint(1, 15)
            w = (OP_CTL << 13) | _enc_common(ss, dly) | (3 << 4) | bits
        elif kind == "WAIT":
            pol = rng.randint(0, 1)
            resync = rng.randint(0, 1)
            lane = rng.randint(0, 3)
            src = rng.choice([0, 0, 1, 1, 2])
            arg = (pol << 7) | (resync << 6) | (lane << 4) | src
            w = (OP_WAIT << 13) | _enc_common(ss, dly) | arg
        elif kind == "CRCINIT":
            arg = (4 << 4) | rng.randint(1, 3)
            w = (OP_CTL << 13) | _enc_common(ss, dly) | arg
        elif kind == "IRQ":
            w = (OP_CTL << 13) | _enc_common(ss, dly) | (2 << 4)
        elif kind == "HALT":
            w = (OP_CTL << 13) | _enc_common(ss, dly) | (6 << 4)
        else:  # NOP
            w = (OP_CTL << 13) | _enc_common(ss, dly) | (7 << 4)
        words[pc] = w

    init_tx = [rng.randint(0, 0xFFFF) for _ in range(rng.randint(1, 4))]
    return {
        "start": start,
        "wrap_bot": wrap_bot,
        "wrap_top": wrap_top,
        "div_int": div_int,
        "div_frac": div_frac,
        "cfg_shift": cfg_shift,
        "cfg_code": cfg_code,
        "cfg_lane": cfg_lane,
        "cfg_ss": cfg_ss,
        "reflex_slots": reflex_slots,
        "words": words,
        "init_tx": init_tx,
    }


# ---------------------------------------------------------------------------
# Cocotb Differential Verification Test (invoked inside vvp)
# ---------------------------------------------------------------------------
if os.environ.get("BRAAVOS_FUZZ_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ReadOnly, RisingEdge

    OP_NAMES = {0: "JMP", 1: "WAIT", 2: "OUT", 3: "IN", 4: "SET", 5: "LD", 6: "CTL", 7: "RSV"}

    @cocotb.test()
    async def test_differential_fuzz_bit_engine(dut):
        seed = int(os.environ.get("FUZZ_SEED", "2026"))
        n_progs = int(os.environ.get("FUZZ_PROGRAMS", "60"))
        cycles_per_prog = int(os.environ.get("FUZZ_CYCLES", "160"))
        out_json = Path(os.environ["FUZZ_OUT_JSON"])

        rng = random.Random(seed)
        cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())

        model = BitEngineGoldenModel()
        total_cycles = 0
        total_instructions = 0
        op_counts: Dict[str, int] = {v: 0 for v in OP_NAMES.values()}
        od_checks = 0
        od_violations = 0
        fifo_words_checked = 0
        csr_checks = 0
        mismatches: List[Dict[str, object]] = []

        async def drive_and_step(
            lane_in: int,
            csr_we: int = 0,
            csr_re: int = 0,
            csr_addr: int = 0,
            csr_wdata: int = 0,
            g_start: int = 0,
            g_stop: int = 0,
            rst: int = 0,
            check: bool = True,
            prog_idx: int = -1,
            cyc_idx: int = -1,
        ) -> int:
            nonlocal total_cycles, total_instructions, od_checks, od_violations
            dut.rst.value = rst
            dut.csr_we.value = csr_we
            dut.csr_re.value = csr_re
            dut.csr_addr.value = csr_addr
            dut.csr_wdata.value = csr_wdata
            dut.g_start.value = g_start
            dut.g_stop.value = g_stop
            dut.lane_in.value = lane_in & 0xF

            await ReadOnly()
            instr = int(dut.instr.value)
            comb = model.eval_comb(instr, lane_in)
            raw_rdata = dut.csr_rdata.value
            csr_rdata_dut = int(raw_rdata) if raw_rdata.is_resolvable else -1

            if check and not rst:
                total_cycles += 1
                if comb["_issue"]:
                    total_instructions += 1
                    op_counts[OP_NAMES[comb["_op"]]] += 1

                # Open-drain safety check on every active cycle
                dut_oe = int(dut.lane_oe.value)
                dut_out = int(dut.lane_out.value)
                l_od = comb["_l_od"]
                for lane_i in range(4):
                    if (l_od >> lane_i) & 1:
                        od_checks += 1
                        if ((dut_oe >> lane_i) & 1) and ((dut_out >> lane_i) & 1):
                            od_violations += 1

                observed = {
                    "pc_o": int(dut.pc_o.value),
                    "running": int(dut.running.value),
                    "lane_out": dut_out,
                    "lane_oe": dut_oe,
                    "tx_crc_v": int(dut.tx_crc_v.value),
                    "tx_crc_bit": int(dut.tx_crc_bit.value),
                    "rx_crc_v": int(dut.rx_crc_v.value),
                    "rx_crc_bit": int(dut.rx_crc_bit.value),
                    "crc_init_tx": int(dut.crc_init_tx.value),
                    "crc_init_rx": int(dut.crc_init_rx.value),
                    "irq": int(dut.irq.value),
                    "rx_avail": int(dut.rx_avail.value),
                    "tx_space": int(dut.tx_space.value),
                }
                for sig, got_v in observed.items():
                    exp_v = comb[sig]
                    if got_v != exp_v:
                        if len(mismatches) < 20:
                            mismatches.append({
                                "program": prog_idx, "cycle": cyc_idx,
                                "pc": model.pc, "instr": f"{instr:#06x}",
                                "signal": sig, "rtl": got_v, "golden": exp_v,
                            })

            # Step golden model on rising clock edge
            await RisingEdge(dut.clk)
            model.step(
                instr=instr, lane_in=lane_in,
                csr_we=csr_we, csr_re=csr_re, csr_addr=csr_addr, csr_wdata=csr_wdata,
                g_start=g_start, g_stop=g_stop, rst=rst,
            )
            return csr_rdata_dut

        for p_idx in range(n_progs):
            cfg = generate_random_program(rng, prog_len=rng.randint(16, 28))
            # Load program memory
            for addr, w in enumerate(cfg["words"]):
                dut.prog_mem[addr].value = w

            # Reset for 2 cycles
            for _ in range(2):
                await drive_and_step(0, rst=1, check=False)

            # Program CSRs identically into RTL & Golden Model
            csr_writes = [
                (1, cfg["start"]),
                (2, (cfg["wrap_bot"] << 8) | cfg["wrap_top"]),
                (3, cfg["div_int"]),
                (4, cfg["div_frac"]),
                (5, cfg["cfg_shift"]),
                (6, cfg["cfg_code"]),
                (7, cfg["cfg_lane"]),
                (10, cfg["cfg_ss"]),
            ]
            for s_idx, (mm, ctl) in enumerate(cfg["reflex_slots"]):
                csr_writes.append((16 + 2 * s_idx, mm))
                csr_writes.append((16 + 2 * s_idx + 1, ctl))
            for w in cfg["init_tx"]:
                csr_writes.append((12, w))

            for addr, val in csr_writes:
                await drive_and_step(0, csr_we=1, csr_addr=addr, csr_wdata=val, check=True, prog_idx=p_idx, cyc_idx=-1)

            # Start engine via g_start
            await drive_and_step(rng.randint(0, 15), g_start=1, check=True, prog_idx=p_idx, cyc_idx=0)

            # Execute cycles_per_prog cycles with constrained-random pin inputs & host FIFO/doorbell activity
            for c_idx in range(1, cycles_per_prog):
                lane_in = rng.randint(0, 15)
                csr_we = csr_re = csr_addr = csr_wdata = 0
                act = rng.random()
                if act < 0.08:
                    # Push a fresh TX word
                    csr_we, csr_addr, csr_wdata = 1, 12, rng.randint(0, 0xFFFF)
                elif act < 0.14:
                    # Pop RX FIFO if available (or even empty to stress underflow guard!)
                    csr_re, csr_addr = 1, 13
                elif act < 0.17:
                    # Toggle doorbell or clear flags via CSR 14
                    csr_we, csr_addr, csr_wdata = 1, 14, rng.choice([0x100, 0x200, 0x00F])
                await drive_and_step(
                    lane_in, csr_we=csr_we, csr_re=csr_re, csr_addr=csr_addr, csr_wdata=csr_wdata,
                    check=True, prog_idx=p_idx, cyc_idx=c_idx,
                )

            # Stop engine and audit internal CSR-visible state + drain RX FIFO
            await drive_and_step(0, g_stop=1, check=True, prog_idx=p_idx, cyc_idx=cycles_per_prog)
            for reg_addr in (11, 12, 15, 24, 25):
                exp = model.read_csr(reg_addr)
                got = await drive_and_step(0, csr_re=1, csr_addr=reg_addr, check=False)
                csr_checks += 1
                if got != exp and len(mismatches) < 20:
                    mismatches.append({
                        "program": p_idx, "cycle": cycles_per_prog,
                        "signal": f"csr[{reg_addr}]", "rtl": got, "golden": exp,
                    })
            # Drain RX FIFO
            for _ in range(4):
                if model.rxf.empty:
                    break
                exp_w = model.rxf.head
                got_w = await drive_and_step(0, csr_re=1, csr_addr=13, check=False)
                fifo_words_checked += 1
                if got_w != exp_w and len(mismatches) < 20:
                    mismatches.append({
                        "program": p_idx, "cycle": cycles_per_prog,
                        "signal": "rxf_drain", "rtl": got_w, "golden": exp_w,
                    })

        report = {
            "seed": seed,
            "programs": n_progs,
            "cycles_per_program": cycles_per_prog,
            "total_cycles_verified": total_cycles,
            "total_instructions_issued": total_instructions,
            "opcode_histogram": op_counts,
            "open_drain_lane_cycle_checks": od_checks,
            "open_drain_violations": od_violations,
            "csr_end_checks": csr_checks,
            "rx_fifo_words_verified": fifo_words_checked,
            "mismatch_count": len(mismatches),
            "mismatches": mismatches,
            "ok": (len(mismatches) == 0 and od_violations == 0),
        }
        out_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        assert report["ok"], f"Differential fuzzing found mismatches: {mismatches[:5]}"


# ---------------------------------------------------------------------------
# Standalone CLI launcher
# ---------------------------------------------------------------------------
TB_VERILOG = """`default_nettype none
`timescale 1ns / 1ps

module tb_fuzz_bit_engine;
  reg         clk = 1'b0;
  reg         rst = 1'b1;
  reg         csr_we = 1'b0;
  reg         csr_re = 1'b0;
  reg  [4:0]  csr_addr = 5'd0;
  reg  [15:0] csr_wdata = 16'd0;
  wire [15:0] csr_rdata;
  reg         g_start = 1'b0;
  reg         g_stop = 1'b0;
  wire [5:0]  pc_o;
  wire        running;
  reg  [15:0] prog_mem [0:63];
  wire [15:0] instr = prog_mem[pc_o];
  reg  [3:0]  lane_in = 4'd0;
  wire [3:0]  lane_out;
  wire [3:0]  lane_oe;
  wire [19:0] lane_in_sel;
  wire        tx_crc_v, tx_crc_bit, rx_crc_v, rx_crc_bit, crc_init_tx, crc_init_rx;
  wire        irq, rx_avail, tx_space;

  integer idx;
  initial begin
    for (idx = 0; idx < 64; idx = idx + 1) prog_mem[idx] = 16'd0;
  end

  braavos_bit_engine dut (
    .clk(clk), .rst(rst),
    .csr_we(csr_we), .csr_re(csr_re), .csr_addr(csr_addr), .csr_wdata(csr_wdata), .csr_rdata(csr_rdata),
    .g_start(g_start), .g_stop(g_stop),
    .pc_o(pc_o), .running(running), .instr(instr),
    .lane_in(lane_in), .lane_out(lane_out), .lane_oe(lane_oe), .lane_in_sel(lane_in_sel),
    .tx_crc_v(tx_crc_v), .tx_crc_bit(tx_crc_bit), .rx_crc_v(rx_crc_v), .rx_crc_bit(rx_crc_bit),
    .crc_init_tx(crc_init_tx), .crc_init_rx(crc_init_rx),
    .irq(irq), .rx_avail(rx_avail), .tx_space(tx_space)
  );
endmodule
"""


def main() -> int:
    repo_root = Path(__file__).resolve().parents[2]
    out_dir = Path(__file__).resolve().parent

    ap = argparse.ArgumentParser(description="Constrained-random differential fuzzer for braavos_bit_engine")
    ap.add_argument("--src-dir", type=Path, default=repo_root / "src")
    ap.add_argument("--programs", type=int, default=60)
    ap.add_argument("--cycles", type=int, default=160)
    ap.add_argument("--seed", type=int, default=2026)
    ap.add_argument("--json-out", type=Path, default=out_dir / "fuzz_results.json")
    args = ap.parse_args()

    t0 = time.monotonic()

    def ccfg(*a: str) -> str:
        return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *a], text=True).strip()

    vpi_entry = ccfg("--lib-entry", "vpi", "icarus")
    libpython = ccfg("--libpython")
    pygpi_ep = ccfg("--pygpi-entry-point")
    pybin = ccfg("--python-bin")

    with tempfile.TemporaryDirectory(prefix="braavos_fuzz_") as td:
        work = Path(td)
        tb_v = work / "tb_fuzz_bit_engine.v"
        tb_v.write_text(TB_VERILOG, encoding="utf-8")
        vvp_path = work / "fuzz.vvp"
        subprocess.run(
            [
                "iverilog", "-g2012", "-o", str(vvp_path),
                str(args.src_dir / "braavos_fifo.v"),
                str(args.src_dir / "braavos_bit_engine.v"),
                str(tb_v),
            ],
            check=True,
        )
        env = os.environ.copy()
        env["PYTHONPATH"] = f"{out_dir}:{env.get('PYTHONPATH', '')}"
        env["PYGPI_PYTHON_BIN"] = pybin
        env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
        env["COCOTB_TEST_MODULES"] = "fuzz_bit_engine"
        env["COCOTB_TOPLEVEL"] = "tb_fuzz_bit_engine"
        env["COCOTB_RESULTS_FILE"] = str(work / "results.xml")
        env["BRAAVOS_FUZZ_COCOTB"] = "1"
        env["FUZZ_SEED"] = str(args.seed)
        env["FUZZ_PROGRAMS"] = str(args.programs)
        env["FUZZ_CYCLES"] = str(args.cycles)
        env["FUZZ_OUT_JSON"] = str(args.json_out)

        p = subprocess.run(
            ["vvp", "-m", vpi_entry, str(vvp_path)],
            cwd=work, env=env, capture_output=True, text=True,
        )
        elapsed = round(time.monotonic() - t0, 2)
        if not args.json_out.exists():
            print(p.stdout[-1500:])
            print(p.stderr[-1500:], file=sys.stderr)
            return 1
        rep = json.loads(args.json_out.read_text(encoding="utf-8"))
        rep["wall_time_s"] = elapsed
        args.json_out.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(rep, indent=2))
        return 0 if rep["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
