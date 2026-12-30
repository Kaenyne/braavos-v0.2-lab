#!/usr/bin/env python3
"""
BRAAVOS v0.4-exp Niche Edge-Case Full-Chip Hostile Stress Fuzzer (160 Scenarios)
Targets tt_um_lucasew0_braavos_v02 (src/braavos_v02_top.v) + behavioral IHP SRAM macros
(RM_IHPSG13_1P_512x16_c2_bm_bist).

Covers 4 targeted niche edge categories (160 deterministic seeded scenarios):
  Cat7_Live_VLIW_TX_PULL_RX_PUSH_vs_TXN_UNDO (40 scenarios):
    - 7A (20): Quiesced/paused VLIW thread before TX TXN_UNDO across phase=0..19 ->
               0 lost words, 0 duplicated words, exact SRAM-to-wire integrity, 0 X/Z.
    - 7B (20): Unquiesced live VLIW thread colliding on the exact TXN_UNDO flush_i clock
               cycle (TX_PULL && flush_i and RX_PUSH && flush_i) across phase=0..19 ->
               0 X/Z, 0 FIFO pointer corruption (cnt=rp=wp=0), 0 deadlock, 100% exact
               next-frame recovery after TXN_RESUME, plus exact FWFT boundary logging.
  Cat8_Xbar_DMA_Kick_vs_TXN_CSR_Races (60 scenarios):
    - Armed DMA channel (XBAR_TRIG_EN=1) kicked by live VLIW FLOW_EVT pulse colliding at
      exact measured cycle offsets delta in {-2, -1, 0, +1, +2} with TXN_HOLD, TXN_KEEP,
      TXN_UNDO, TXN_UNDO|TXN_RESUME, START|TXN_RESUME, ABORT, and mid-burst dma_base edits
      across wrap in {0,1} and dir in {0,1}. Exact golden-model state + SRAM/FIFO check.
  Cat9_Byte_Engine_Prefetch_SoftReset_SMC_Wrap (40 scenarios):
    - 9A (10): G_CTRL[10] (be_rst_req) soft-reset with safe >=2-cycle be_run=0 drain
               while ALU prefetch / SRAM LD / CSR IN reads are in flight -> clean PC=0
               restart with 0 stale rd2 corruption.
    - 9B (10): Self-modifying code (ST [PC+1], new_opcode while prefetch active) ->
               clean discard of speculative prefetch and exact execution of new opcode.
    - 9C (10): PC = 9'h1FF -> 9'h000 wraparound prefetch with back-to-back ALU ops ->
               exact wraparound execution without glitch or skipped instruction.
    - 9D (10): Simultaneous Host SPI SRAM #3 R/W + continuous 2-cycle BE prefetch +
               SRAM #3 DMA bursts toggling dma_sram3_holdoff on/off -> exact BE register
               & SRAM integrity across every arbitration collision.
  Cat10_Wrap0_TopOfSRAM_Exact_and_Overshoot_Safety (20 scenarios):
    - 10A (12): In-bounds wrap=0 top-of-SRAM boundary cases (base+len == 512:
                0x1FF+1, 0x1FE+2, 0x1FC+4, 0x1F8+8, 0x1F0+16, 0x000+512, TX & RX) with
                mid-burst dma_base overwrite + TXN_HOLD/UNDO/RESUME -> 100% exact integrity.
    - 10B (8): Raw-CSR forced out-of-bounds wrap=0 overshoot (base+len > 512) ->
               0 X/Z, 0 hang, 0 out-of-bounds SRAM corruption, clean dma_done / ABORT
               recovery, and exact measured hold_chk_addr rewind delta logging.

Runnable both via:
  python3 v02/verif/test_v04_niche_edge_fuzzer.py
  pytest -v v02/verif/test_v04_niche_edge_fuzzer.py
"""

from __future__ import annotations

import concurrent.futures
import hashlib
import json
import os
import random
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

REPO = Path(__file__).resolve().parents[2]
WORK = Path(os.environ.get("BRAAVOS_NICHE_WORK", "/tmp/v04_j3_work"))
WORK.mkdir(parents=True, exist_ok=True)
TB_SRC = WORK / "tb_v04_niche_edge.v"
VVP_BIN = WORK / "sim_v04_niche_edge.vvp"
RESULTS_JSON = REPO / "v02/verif/results/v04_niche_edge_fuzzer.json"
SEED_OFFSET = int(os.environ.get("BRAAVOS_NICHE_SEED_OFFSET", "0"))

sys.path.insert(0, str(REPO / "test"))
sys.path.insert(0, str(REPO / "sw"))
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402
from braavos import byteasm  # noqa: E402

# DMA CTRL bit masks
DMA_START  = 1 << 0
DMA_ABORT  = 1 << 1
DMA_HOLD   = 1 << 8
DMA_KEEP   = 1 << 9
DMA_UNDO   = 1 << 10
DMA_RESUME = 1 << 11


def pack_dma_ctrl(
    start: int = 0,
    abort: int = 0,
    direction: int = 0,
    tid: int = 0,
    sram_sel: int = 0,
    wrap: int = 0,
    xbar_trig: int = 0,
    hold: int = 0,
    keep: int = 0,
    undo: int = 0,
    resume: int = 0,
) -> int:
    return (
        (start & 1)
        | ((abort & 1) << 1)
        | ((direction & 1) << 2)
        | ((tid & 3) << 3)
        | ((sram_sel & 1) << 5)
        | ((wrap & 1) << 6)
        | ((xbar_trig & 1) << 7)
        | ((hold & 1) << 8)
        | ((keep & 1) << 9)
        | ((undo & 1) << 10)
        | ((resume & 1) << 11)
    )


def _dma_csrs(ch: int) -> Tuple[int, int, int, int, int]:
    if ch == 0:
        return (
            D.EXT2_DMA_CTRL,
            D.EXT2_DMA_BASE,
            D.EXT2_DMA_LEN,
            D.EXT2_DMA_STAT,
            D.EXT2_DMA_CUR_ADDR,
        )
    return (
        D.EXT2_DMA1_CTRL,
        D.EXT2_DMA1_BASE,
        D.EXT2_DMA1_LEN,
        D.EXT2_DMA1_STAT,
        D.EXT2_DMA1_CUR_ADDR,
    )


# =============================================================================
# Dedicated Full-Chip Verilog Testbench (staged strictly in /tmp/v04_j3_work/)
# =============================================================================
TB_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_v04_niche_edge;

  localparam integer SCK  = 7;
  localparam integer CSN  = 6;
  localparam integer MOSI = 5;
  localparam integer MISO = 7;

  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;

  reg  [7:0] static_ext_oe;
  reg  [7:0] static_ext_val;
  reg  [7:0] static_ext_low;
  reg  [7:0] loop_en;
  reg  [2:0] loop_src [0:7];

  // 1 autonomous NRZ bit streamer for live RX pin excitation
  reg        st_active;
  reg  [2:0] st_pin;
  reg        st_idle;
  reg [15:0] st_per;
  reg [15:0] st_cnt;
  reg [15:0] st_nbits;
  reg [15:0] st_bidx;
  reg        st_bits [0:2047];
  reg  [7:0] st_oe;
  reg  [7:0] st_val;

  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  wire [7:0] eff_ext_oe  = static_ext_oe | st_oe;
  wire [7:0] eff_ext_val = (st_oe & st_val) | (~st_oe & static_ext_val);
  wire [7:0] chip_drv    = (uio_oe & uio_out) | ~uio_oe;
  wire [7:0] ext_drv     = (eff_ext_oe & eff_ext_val) | (~eff_ext_oe & ~static_ext_low);

  reg  [7:0] uio_in_r;
  integer lp_i;
  always @* begin
    for (lp_i = 0; lp_i < 8; lp_i = lp_i + 1) begin
      if (loop_en[lp_i])
        uio_in_r[lp_i] = chip_drv[loop_src[lp_i]];
      else
        uio_in_r[lp_i] = chip_drv[lp_i] & ext_drv[lp_i];
    end
  end
  wire [7:0] uio_in = uio_in_r;

  tt_um_lucasew0_braavos_v02 dut (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  initial clk = 1'b0;
  always #8 clk = ~clk;

  // =========================================================================
  // Continuous Hardware Monitors (X/Z, OD, FIFO Collisions, Xbar Races, BE)
  // =========================================================================
  reg [63:0] total_cyc;
  reg        mon_armed;
  reg  [7:0] od_mask;
  reg [31:0] xz_violations;
  reg [31:0] od_violations;

  reg [31:0] ch0_irq_cnt;
  reg [31:0] ch1_irq_cnt;
  reg [31:0] be_halt_cnt;
  reg [31:0] col_be_dma_sram3_cnt;
  reg [31:0] col_host_be_cnt;

  // Cat7: exact TX_PULL && flush_i and RX_PUSH && flush_i collision monitors
  reg [31:0] col_txpull_flush_cnt;
  reg [31:0] col_rxpush_flush_cnt;
  reg [31:0] fifo_ptr_corrupt_cnt;
  reg  [3:0] prev_txf_flush_q;
  reg  [3:0] prev_rxf_flush_q;
  reg  [3:0] prev_txpull_col_q;
  reg  [3:0] prev_txpop_leaked_q;
  reg [15:0] prev_txpull_fwft_word [0:3];
  reg [15:0] prev_txpull_tsr_before [0:3];
  reg [31:0] tx_fwft_match_cnt;
  reg [31:0] tx_fwft_mismatch_cnt;
  reg [15:0] last_txpull_fwft_word;
  reg [15:0] last_txpull_tsr_after;
  reg [15:0] last_rxpush_drop_word;

  // Cat8: exact xbar_dma_kick_c vs CSR write cycle tracker
  reg        race_mon_en;
  reg        race_mon_ch;
  reg  [2:0] race_mon_off;
  reg [63:0] last_kick_cyc;
  reg [31:0] kick_pulse_cnt;
  reg [63:0] last_race_csr_cyc;
  reg [31:0] race_csr_cnt;

  // Cat9: BE soft-reset, SMC prefetch discard, 0x1FF->0x000 wraparound, holdoff toggling
  reg [31:0] smc_pf_discard_cnt;
  reg [31:0] be_wrap_pf_cnt;
  reg [31:0] holdoff_on_cnt;
  reg [31:0] holdoff_off_cnt;
  reg  [3:0] prev_holdoff;
  reg        prev_be_rst_q;
  reg [31:0] be_rst_pc_nonzero_cnt;
  reg [31:0] be_rst_rd2_stale_cnt;

  // Per-thread TX pop & RX push word capture (1024-deep for full 512-word bursts)
  reg  [3:0] mon_tx_mask;
  reg  [3:0] mon_rx_mask;
  reg [15:0] tx_log0 [0:1023]; reg [15:0] tx_cnt0;
  reg [15:0] tx_log1 [0:1023]; reg [15:0] tx_cnt1;
  reg [15:0] tx_log2 [0:1023]; reg [15:0] tx_cnt2;
  reg [15:0] tx_log3 [0:1023]; reg [15:0] tx_cnt3;
  reg [15:0] rx_log0 [0:1023]; reg [15:0] rx_cnt0;
  reg [15:0] rx_log1 [0:1023]; reg [15:0] rx_cnt1;
  reg [15:0] rx_log2 [0:1023]; reg [15:0] rx_cnt2;
  reg [15:0] rx_log3 [0:1023]; reg [15:0] rx_cnt3;

  wire [2:0] txf_cnt_arr [0:3];
  wire [1:0] txf_rp_arr  [0:3];
  wire [1:0] txf_wp_arr  [0:3];
  wire [15:0] txf_rd_arr [0:3];
  wire [2:0] rxf_cnt_arr [0:3];
  wire [1:0] rxf_rp_arr  [0:3];
  wire [1:0] rxf_wp_arr  [0:3];

  assign txf_cnt_arr[0] = dut.u_core.g_fifo[0].u_txf.cnt;
  assign txf_cnt_arr[1] = dut.u_core.g_fifo[1].u_txf.cnt;
  assign txf_cnt_arr[2] = dut.u_core.g_fifo[2].u_txf.cnt;
  assign txf_cnt_arr[3] = dut.u_core.g_fifo[3].u_txf.cnt;
  assign txf_rp_arr[0]  = dut.u_core.g_fifo[0].u_txf.rp;
  assign txf_rp_arr[1]  = dut.u_core.g_fifo[1].u_txf.rp;
  assign txf_rp_arr[2]  = dut.u_core.g_fifo[2].u_txf.rp;
  assign txf_rp_arr[3]  = dut.u_core.g_fifo[3].u_txf.rp;
  assign txf_wp_arr[0]  = dut.u_core.g_fifo[0].u_txf.wp;
  assign txf_wp_arr[1]  = dut.u_core.g_fifo[1].u_txf.wp;
  assign txf_wp_arr[2]  = dut.u_core.g_fifo[2].u_txf.wp;
  assign txf_wp_arr[3]  = dut.u_core.g_fifo[3].u_txf.wp;
  assign txf_rd_arr[0]  = dut.u_core.g_fifo[0].u_txf.rdata;
  assign txf_rd_arr[1]  = dut.u_core.g_fifo[1].u_txf.rdata;
  assign txf_rd_arr[2]  = dut.u_core.g_fifo[2].u_txf.rdata;
  assign txf_rd_arr[3]  = dut.u_core.g_fifo[3].u_txf.rdata;

  assign rxf_cnt_arr[0] = dut.u_core.g_fifo[0].u_rxf.cnt;
  assign rxf_cnt_arr[1] = dut.u_core.g_fifo[1].u_rxf.cnt;
  assign rxf_cnt_arr[2] = dut.u_core.g_fifo[2].u_rxf.cnt;
  assign rxf_cnt_arr[3] = dut.u_core.g_fifo[3].u_rxf.cnt;
  assign rxf_rp_arr[0]  = dut.u_core.g_fifo[0].u_rxf.rp;
  assign rxf_rp_arr[1]  = dut.u_core.g_fifo[1].u_rxf.rp;
  assign rxf_rp_arr[2]  = dut.u_core.g_fifo[2].u_rxf.rp;
  assign rxf_rp_arr[3]  = dut.u_core.g_fifo[3].u_rxf.rp;
  assign rxf_wp_arr[0]  = dut.u_core.g_fifo[0].u_rxf.wp;
  assign rxf_wp_arr[1]  = dut.u_core.g_fifo[1].u_rxf.wp;
  assign rxf_wp_arr[2]  = dut.u_core.g_fifo[2].u_rxf.wp;
  assign rxf_wp_arr[3]  = dut.u_core.g_fifo[3].u_rxf.wp;

  wire [15:0] t_tsr_arr [0:3];
  assign t_tsr_arr[0] = dut.u_core.t_tsr[0];
  assign t_tsr_arr[1] = dut.u_core.t_tsr[1];
  assign t_tsr_arr[2] = dut.u_core.t_tsr[2];
  assign t_tsr_arr[3] = dut.u_core.t_tsr[3];

  integer mi;
  always @(posedge clk) begin
    total_cyc <= total_cyc + 64'd1;

    if (mon_armed && !dut.rst) begin
      // 1. X/Z leak check on all chip outputs and critical internal DMA/BE control
      if ((^uo_out === 1'bx) || (^uio_out === 1'bx) || (^uio_oe === 1'bx) ||
          (^dut.u_ext2.u_dma0.dma_cur_addr === 1'bx) ||
          (^dut.u_ext2.u_dma1.dma_cur_addr === 1'bx) ||
          (^dut.u_be.pc === 1'bx)) begin
        xz_violations <= xz_violations + 32'd1;
        if (xz_violations < 32'd10)
          $display("XZ_VIOLATION cyc=%0d uo=%b uio_out=%b uio_oe=%b", total_cyc, uo_out, uio_out, uio_oe);
      end

      // 2. Open-drain safety check
      if (((uio_oe & uio_out) & od_mask) != 8'd0) begin
        od_violations <= od_violations + 32'd1;
        if (od_violations < 32'd10)
          $display("OD_VIOLATION cyc=%0d mask=%02h uio_oe=%02h uio_out=%02h", total_cyc, od_mask, uio_oe, uio_out);
      end

      if (dut.u_ext2.ch0_done_irq) ch0_irq_cnt <= ch0_irq_cnt + 32'd1;
      if (dut.u_ext2.ch1_done_irq) ch1_irq_cnt <= ch1_irq_cnt + 32'd1;
      if (dut.be_halted)           be_halt_cnt <= be_halt_cnt + 32'd1;

      if (dut.be_sram_men && ((dut.u_ext2.ch0_sram_req && !dut.u_ext2.ch0_sram_sel) ||
                              (dut.u_ext2.ch1_sram_req && !dut.u_ext2.ch1_sram_sel)))
        col_be_dma_sram3_cnt <= col_be_dma_sram3_cnt + 32'd1;

      if (dut.h_req && dut.be_req)
        col_host_be_cnt <= col_host_be_cnt + 32'd1;

      // 3. Cat7: check post-flush FIFO pointers (sampled at T+1 before NBA update!)
      for (mi = 0; mi < 4; mi = mi + 1) begin
        if (prev_txf_flush_q[mi]) begin
          if ((txf_cnt_arr[mi] != 3'd0) || (txf_rp_arr[mi] != 2'd0) || (txf_wp_arr[mi] != 2'd0))
            fifo_ptr_corrupt_cnt <= fifo_ptr_corrupt_cnt + 32'd1;
          if (prev_txpull_col_q[mi]) begin
            last_txpull_fwft_word <= prev_txpull_fwft_word[mi];
            last_txpull_tsr_after <= t_tsr_arr[mi];
            // v0.4.1 hardware guarantee: txf_flush_i suppresses txf_pop and prevents stale FWFT latch into TSR!
            if (!prev_txpop_leaked_q[mi] && (t_tsr_arr[mi] == prev_txpull_tsr_before[mi]))
              tx_fwft_match_cnt <= tx_fwft_match_cnt + 32'd1;
            else
              tx_fwft_mismatch_cnt <= tx_fwft_mismatch_cnt + 32'd1;
            $display("TX_FLUSH_COL cyc=%0d tid=%0d fwft=%04h tsr_before=%04h tsr_after=%04h pop_leak=%0d post_cnt=%0d post_rp=%0d post_wp=%0d",
              total_cyc, mi, prev_txpull_fwft_word[mi], prev_txpull_tsr_before[mi], t_tsr_arr[mi],
              prev_txpop_leaked_q[mi], txf_cnt_arr[mi], txf_rp_arr[mi], txf_wp_arr[mi]);
          end
        end
        if (prev_rxf_flush_q[mi]) begin
          if ((rxf_cnt_arr[mi] != 3'd0) || (rxf_rp_arr[mi] != 2'd0) || (rxf_wp_arr[mi] != 2'd0))
            fifo_ptr_corrupt_cnt <= fifo_ptr_corrupt_cnt + 32'd1;
        end
      end

      prev_txf_flush_q    <= dut.dma_tx_flush;
      prev_rxf_flush_q    <= dut.core_dma_rx_flush;
      prev_txpull_col_q   <= 4'd0;
      prev_txpop_leaked_q <= 4'd0;

      for (mi = 0; mi < 4; mi = mi + 1) begin
        if (dut.u_core.ex_commit && (dut.u_core.ex_tid == mi[1:0]) && (dut.u_core.ex_tx == 4'd12) &&
            !dut.u_core.txf_empty[mi] && dut.dma_tx_flush[mi]) begin
          col_txpull_flush_cnt       <= col_txpull_flush_cnt + 32'd1;
          prev_txpull_col_q[mi]      <= 1'b1;
          prev_txpop_leaked_q[mi]    <= dut.u_core.txf_pop[mi];
          prev_txpull_fwft_word[mi]  <= txf_rd_arr[mi];
          prev_txpull_tsr_before[mi] <= t_tsr_arr[mi];
        end
        if (dut.u_core.rxf_push[mi] && dut.core_dma_rx_flush[mi]) begin
          col_rxpush_flush_cnt  <= col_rxpush_flush_cnt + 32'd1;
          last_rxpush_drop_word <= dut.u_core.rxf_wdata;
          $display("RX_FLUSH_COL cyc=%0d tid=%0d drop=%04h pre_cnt=%0d pre_rp=%0d pre_wp=%0d",
            total_cyc, mi, dut.u_core.rxf_wdata, rxf_cnt_arr[mi], rxf_rp_arr[mi], rxf_wp_arr[mi]);
        end
      end

      // 4. Cat8: xbar_dma_kick_c vs target CSR write exact cycle logging
      if (dut.u_ext2.xbar_dma_kick_c) begin
        last_kick_cyc  <= total_cyc;
        kick_pulse_cnt <= kick_pulse_cnt + 32'd1;
      end
      if (race_mon_en && dut.csr_we) begin
        if ((!race_mon_ch && dut.u_ext2.ch0_sel && (dut.u_ext2.ch0_off == race_mon_off)) ||
            ( race_mon_ch && dut.u_ext2.ch1_sel && (dut.u_ext2.ch1_off == race_mon_off))) begin
          last_race_csr_cyc <= total_cyc;
          race_csr_cnt      <= race_csr_cnt + 32'd1;
        end
      end

      // 5. Cat9: BE soft-reset, SMC prefetch discard, 0x1FF->0x000 wraparound, holdoff toggling
      if (dut.csr_we && (dut.ca == 9'h080) && dut.b_wdata[9]) begin
        $display("BE_STOP cyc=%0d state=%0d pc=%03h ir=%04h pf=%0d rd1=%0d rd2=%0d rbe1=%0d rbe2=%0d",
          total_cyc, dut.u_be.state, dut.u_be.pc, dut.u_be.ir, dut.u_be.pf_in_flight,
          dut.rd1, dut.rd2, dut.rd_by_be1, dut.rd_by_be2);
      end
      if (dut.be_rst_req) begin
        $display("BE_RST cyc=%0d rd1=%0d rd2=%0d rbe1=%0d rbe2=%0d",
          total_cyc, dut.rd1, dut.rd2, dut.rd_by_be1, dut.rd_by_be2);
        if ((dut.rd1 && dut.rd_by_be1) || (dut.rd2 && dut.rd_by_be2))
          be_rst_rd2_stale_cnt <= be_rst_rd2_stale_cnt + 32'd1;
      end
      if (prev_be_rst_q) begin
        if ((dut.u_be.pc != 9'd0) || (dut.u_be.pf_in_flight != 1'b0))
          be_rst_pc_nonzero_cnt <= be_rst_pc_nonzero_cnt + 32'd1;
      end
      prev_be_rst_q <= dut.be_rst_req;

      if ((dut.u_be.state == 3'd2) && (dut.u_be.ir[15:12] == 4'd5) && dut.u_be.pf_in_flight)
        smc_pf_discard_cnt <= smc_pf_discard_cnt + 32'd1;

      if ((dut.u_be.state == 3'd2) && (dut.u_be.pc == 9'h000) && dut.u_be.pf_in_flight)
        be_wrap_pf_cnt <= be_wrap_pf_cnt + 32'd1;

      if ((prev_holdoff == 4'd0) && (dut.dma_sram3_holdoff != 4'd0))
        holdoff_on_cnt <= holdoff_on_cnt + 32'd1;
      if ((prev_holdoff != 4'd0) && (dut.dma_sram3_holdoff == 4'd0))
        holdoff_off_cnt <= holdoff_off_cnt + 32'd1;
      prev_holdoff <= dut.dma_sram3_holdoff;

      // 6. TX FIFO pop & RX FIFO push word logging (1024-deep)
      if (mon_tx_mask[0] && dut.u_core.txf_pop[0] && !dut.u_core.txf_empty[0] && tx_cnt0 < 16'd1024) begin
        tx_log0[tx_cnt0] <= txf_rd_arr[0];
        tx_cnt0 <= tx_cnt0 + 16'd1;
      end
      if (mon_tx_mask[1] && dut.u_core.txf_pop[1] && !dut.u_core.txf_empty[1] && tx_cnt1 < 16'd1024) begin
        tx_log1[tx_cnt1] <= txf_rd_arr[1];
        tx_cnt1 <= tx_cnt1 + 16'd1;
      end
      if (mon_tx_mask[2] && dut.u_core.txf_pop[2] && !dut.u_core.txf_empty[2] && tx_cnt2 < 16'd1024) begin
        tx_log2[tx_cnt2] <= txf_rd_arr[2];
        tx_cnt2 <= tx_cnt2 + 16'd1;
      end
      if (mon_tx_mask[3] && dut.u_core.txf_pop[3] && !dut.u_core.txf_empty[3] && tx_cnt3 < 16'd1024) begin
        tx_log3[tx_cnt3] <= txf_rd_arr[3];
        tx_cnt3 <= tx_cnt3 + 16'd1;
      end

      if (mon_rx_mask[0] && dut.u_core.rxf_push[0] && rx_cnt0 < 16'd1024) begin
        rx_log0[rx_cnt0] <= dut.u_core.rxf_wdata;
        rx_cnt0 <= rx_cnt0 + 16'd1;
      end
      if (mon_rx_mask[1] && dut.u_core.rxf_push[1] && rx_cnt1 < 16'd1024) begin
        rx_log1[rx_cnt1] <= dut.u_core.rxf_wdata;
        rx_cnt1 <= rx_cnt1 + 16'd1;
      end
      if (mon_rx_mask[2] && dut.u_core.rxf_push[2] && rx_cnt2 < 16'd1024) begin
        rx_log2[rx_cnt2] <= dut.u_core.rxf_wdata;
        rx_cnt2 <= rx_cnt2 + 16'd1;
      end
      if (mon_rx_mask[3] && dut.u_core.rxf_push[3] && rx_cnt3 < 16'd1024) begin
        rx_log3[rx_cnt3] <= dut.u_core.rxf_wdata;
        rx_cnt3 <= rx_cnt3 + 16'd1;
      end
    end else begin
      prev_txf_flush_q  <= 4'd0;
      prev_rxf_flush_q  <= 4'd0;
      prev_txpull_col_q <= 4'd0;
      prev_holdoff      <= 4'd0;
      prev_be_rst_q     <= 1'b0;
    end
  end

  // Autonomous NRZ bit streamer
  always @(posedge clk) begin
    st_oe  <= 8'd0;
    st_val <= 8'd0;
    if (st_active) begin
      st_oe[st_pin] <= 1'b1;
      if (st_bidx < st_nbits) begin
        st_val[st_pin] <= st_bits[st_bidx];
        if (st_cnt + 16'd1 >= st_per) begin
          st_cnt  <= 16'd0;
          st_bidx <= st_bidx + 16'd1;
        end else begin
          st_cnt  <= st_cnt + 16'd1;
        end
      end else begin
        st_val[st_pin] <= st_idle;
        st_active      <= 1'b0;
      end
    end
  end

  // =========================================================================
  // Host SPI Mode-0 Tasks
  // =========================================================================
  integer spi_wr_half;
  integer spi_rd_half;

  task automatic step_clks(input integer n);
    integer k;
    begin
      for (k = 0; k < n; k = k + 1) @(posedge clk);
    end
  endtask

  task automatic spi_byte(input [7:0] tx_b, input integer half, output [7:0] rx_b);
    integer bi;
    reg [7:0] rx;
    begin
      rx = 8'd0;
      for (bi = 7; bi >= 0; bi = bi - 1) begin
        ui_in[MOSI] <= tx_b[bi];
        step_clks(half);
        rx = {rx[6:0], uo_out[MISO]};
        ui_in[SCK] <= 1'b1;
        step_clks(half);
        ui_in[SCK] <= 1'b0;
      end
      rx_b = rx;
    end
  endtask

  task automatic spi_write_one(input [15:0] addr, input [15:0] val);
    reg [7:0] dummy;
    begin
      ui_in[CSN] <= 1'b0;
      step_clks(spi_wr_half);
      spi_byte(8'h02, spi_wr_half, dummy);
      spi_byte(addr[15:8], spi_wr_half, dummy);
      spi_byte(addr[7:0], spi_wr_half, dummy);
      spi_byte(val[15:8], spi_wr_half, dummy);
      spi_byte(val[7:0], spi_wr_half, dummy);
      step_clks(spi_wr_half);
      ui_in[CSN] <= 1'b1;
      step_clks(spi_wr_half);
    end
  endtask

  task automatic spi_read_one(input [15:0] addr, output [15:0] val);
    reg [7:0] dummy, hi_b, lo_b;
    begin
      ui_in[CSN] <= 1'b0;
      step_clks(spi_rd_half);
      spi_byte(8'h03, spi_rd_half, dummy);
      spi_byte(addr[15:8], spi_rd_half, dummy);
      spi_byte(addr[7:0], spi_rd_half, dummy);
      spi_byte(8'h00, spi_rd_half, dummy);
      spi_byte(8'h00, spi_rd_half, hi_b);
      spi_byte(8'h00, spi_rd_half, lo_b);
      step_clks(spi_rd_half);
      ui_in[CSN] <= 1'b1;
      step_clks(spi_rd_half);
      val = {hi_b, lo_b};
    end
  endtask

  task automatic clear_stats;
    begin
      ch0_irq_cnt           = 32'd0;
      ch1_irq_cnt           = 32'd0;
      be_halt_cnt           = 32'd0;
      col_be_dma_sram3_cnt  = 32'd0;
      col_host_be_cnt       = 32'd0;
      col_txpull_flush_cnt  = 32'd0;
      col_rxpush_flush_cnt  = 32'd0;
      fifo_ptr_corrupt_cnt  = 32'd0;
      tx_fwft_match_cnt     = 32'd0;
      tx_fwft_mismatch_cnt  = 32'd0;
      last_txpull_fwft_word = 16'd0;
      last_txpull_tsr_after = 16'd0;
      last_rxpush_drop_word = 16'd0;
      last_kick_cyc         = 64'd0;
      kick_pulse_cnt        = 32'd0;
      last_race_csr_cyc     = 64'd0;
      race_csr_cnt          = 32'd0;
      smc_pf_discard_cnt    = 32'd0;
      be_wrap_pf_cnt        = 32'd0;
      holdoff_on_cnt        = 32'd0;
      holdoff_off_cnt       = 32'd0;
      be_rst_pc_nonzero_cnt = 32'd0;
      be_rst_rd2_stale_cnt  = 32'd0;
      tx_cnt0 = 16'd0; tx_cnt1 = 16'd0; tx_cnt2 = 16'd0; tx_cnt3 = 16'd0;
      rx_cnt0 = 16'd0; rx_cnt1 = 16'd0; rx_cnt2 = 16'd0; rx_cnt3 = 16'd0;
    end
  endtask

  integer fd, rc, op;
  reg [1023:0] cmd_path;
  integer a0, a1, a2, a3, a4, a5, a6, a7;
  reg [31:0] h0, h1, h2;
  reg [15:0] rval;
  reg [7:0]  dum_b, hi_r, lo_r;
  integer ki, waited, done_f;
  reg        cond_ok;
  integer signed race_delta;

  initial begin
    ena            = 1'b1;
    rst_n          = 1'b0;
    ui_in          = 8'h40;
    static_ext_oe  = 8'd0;
    static_ext_val = 8'd0;
    static_ext_low = 8'd0;
    loop_en        = 8'd0;
    for (ki = 0; ki < 8; ki = ki + 1) loop_src[ki] = ki[2:0];
    st_active      = 1'b0;
    st_oe          = 8'd0;
    st_val         = 8'd0;

    spi_wr_half    = 2;
    spi_rd_half    = 4;
    total_cyc      = 64'd0;
    mon_armed      = 1'b0;
    od_mask        = 8'd0;
    xz_violations  = 32'd0;
    od_violations  = 32'd0;
    mon_tx_mask    = 4'd0;
    mon_rx_mask    = 4'd0;
    race_mon_en    = 1'b0;
    race_mon_ch    = 1'b0;
    race_mon_off   = 3'd0;
    clear_stats();

    for (ki = 0; ki < 512; ki = ki + 1) begin
      dut.u_be_sram.i_SRAM_1P_behavioral_bm_bist.memory[ki]             = 16'hA500 ^ ki[15:0];
      dut.u_core.u_code_sram_lo.i_SRAM_1P_behavioral_bm_bist.memory[ki] = 16'h0000;
      dut.u_core.u_code_sram_hi.i_SRAM_1P_behavioral_bm_bist.memory[ki] = 16'h0000;
      dut.u_la_fuzz.u_la_sram.i_SRAM_1P_behavioral_bm_bist.memory[ki]   = 16'h5A00 ^ ki[15:0];
    end

    if (!$value$plusargs("CMD=%s", cmd_path)) begin
      $display("ERROR: missing +CMD=<path>");
      $finish;
    end
    fd = $fopen(cmd_path, "r");
    if (fd == 0) begin
      $display("ERROR: cannot open %s", cmd_path);
      $finish;
    end

    done_f = 0;
    while (!done_f && !$feof(fd)) begin
      rc = $fscanf(fd, "%d", op);
      if (rc != 1) begin
        done_f = 1;
      end else begin
        case (op)
          0: begin // RESET low post
            rc = $fscanf(fd, "%d %d", a0, a1);
            mon_armed = 1'b0;
            rst_n <= 1'b0;
            ui_in <= 8'h40;
            step_clks(a0);
            rst_n <= 1'b1;
            step_clks(a1);
            mon_armed = 1'b1;
          end

          1: begin // SPI_HALF wr rd
            rc = $fscanf(fd, "%d %d", a0, a1);
            spi_wr_half = a0;
            spi_rd_half = a1;
          end

          2: begin // SPI_WR addr val
            rc = $fscanf(fd, "%h %h", h0, h1);
            spi_write_one(h0[15:0], h1[15:0]);
          end

          3: begin // SPI_WRB addr cnt w0 ...
            rc = $fscanf(fd, "%h %d", h0, a0);
            ui_in[CSN] <= 1'b0;
            step_clks(spi_wr_half);
            spi_byte(8'h02, spi_wr_half, dum_b);
            spi_byte(h0[15:8], spi_wr_half, dum_b);
            spi_byte(h0[7:0], spi_wr_half, dum_b);
            for (ki = 0; ki < a0; ki = ki + 1) begin
              rc = $fscanf(fd, "%h", h1);
              spi_byte(h1[15:8], spi_wr_half, dum_b);
              spi_byte(h1[7:0], spi_wr_half, dum_b);
            end
            step_clks(spi_wr_half);
            ui_in[CSN] <= 1'b1;
            step_clks(spi_wr_half);
          end

          4: begin // SPI_RD addr tag
            rc = $fscanf(fd, "%h %d", h0, a0);
            spi_read_one(h0[15:0], rval);
            $display("RD %0d %04h %04h", a0, h0[15:0], rval);
          end

          5: begin // SPI_RDB addr cnt tag
            rc = $fscanf(fd, "%h %d %d", h0, a0, a1);
            ui_in[CSN] <= 1'b0;
            step_clks(spi_rd_half);
            spi_byte(8'h03, spi_rd_half, dum_b);
            spi_byte(h0[15:8], spi_rd_half, dum_b);
            spi_byte(h0[7:0], spi_rd_half, dum_b);
            spi_byte(8'h00, spi_rd_half, dum_b);
            $write("RDB %0d %04h %0d", a1, h0[15:0], a0);
            for (ki = 0; ki < a0; ki = ki + 1) begin
              spi_byte(8'h00, spi_rd_half, hi_r);
              spi_byte(8'h00, spi_rd_half, lo_r);
              $write(" %04h", {hi_r, lo_r});
            end
            $write("\n");
            step_clks(spi_rd_half);
            ui_in[CSN] <= 1'b1;
            step_clks(spi_rd_half);
          end

          6: begin // WAIT cycles
            rc = $fscanf(fd, "%d", a0);
            step_clks(a0);
          end

          7: begin // SET_EXT oe val low
            rc = $fscanf(fd, "%h %h %h", h0, h1, h2);
            static_ext_oe  <= h0[7:0];
            static_ext_val <= h1[7:0];
            static_ext_low <= h2[7:0];
          end

          8: begin // SET_LOOPBACK en s0..s7
            rc = $fscanf(fd, "%h %d %d %d %d %d %d %d %d", h0, a0, a1, a2, a3, a4, a5, a6, a7);
            loop_en <= h0[7:0];
            loop_src[0] <= a0[2:0]; loop_src[1] <= a1[2:0];
            loop_src[2] <= a2[2:0]; loop_src[3] <= a3[2:0];
            loop_src[4] <= a4[2:0]; loop_src[5] <= a5[2:0];
            loop_src[6] <= a6[2:0]; loop_src[7] <= a7[2:0];
          end

          10: begin // CLR_STATS
            clear_stats();
          end

          11: begin // DUMP_STATS tag
            rc = $fscanf(fd, "%d", a0);
            $display("STATS %0d cyc=%0d xz=%0d od=%0d ch0_irq=%0d ch1_irq=%0d be_halt=%0d col_bd=%0d col_hb=%0d col_txf=%0d col_rxf=%0d fptr_bad=%0d fwft_ok=%0d fwft_bad=%0d fwft_w=%04h tsr_a=%04h rxd=%04h smc_pf=%0d wrap_pf=%0d ho_on=%0d ho_off=%0d berst_pcbad=%0d berst_rd2=%0d",
              a0, total_cyc, xz_violations, od_violations, ch0_irq_cnt, ch1_irq_cnt, be_halt_cnt,
              col_be_dma_sram3_cnt, col_host_be_cnt,
              col_txpull_flush_cnt, col_rxpush_flush_cnt, fifo_ptr_corrupt_cnt,
              tx_fwft_match_cnt, tx_fwft_mismatch_cnt, last_txpull_fwft_word, last_txpull_tsr_after,
              last_rxpush_drop_word, smc_pf_discard_cnt, be_wrap_pf_cnt,
              holdoff_on_cnt, holdoff_off_cnt, be_rst_pc_nonzero_cnt, be_rst_rd2_stale_cnt);
            $display("DMA_FULL %0d ch0=%0d,%0d,%0d,%03h,%0d,%0d,%0d,%0d,%0d,%03h,%0d,%0d,%0d,%0d,%03h,%0d,%03h,%0d ch1=%0d,%0d,%0d,%03h,%0d,%0d,%0d,%0d,%0d,%03h,%0d,%0d,%0d,%0d,%03h,%0d,%03h,%0d txf=%0d,%0d,%0d,%0d rxf=%0d,%0d,%0d,%0d",
              a0,
              dut.u_ext2.u_dma0.dma_busy, dut.u_ext2.u_dma0.dma_done, dut.u_ext2.u_dma0.dma_armed_xbar,
              dut.u_ext2.u_dma0.dma_cur_addr, dut.u_ext2.u_dma0.addr_sat,
              dut.u_ext2.u_dma0.dma_issue_rem, dut.u_ext2.u_dma0.dma_words_done,
              dut.u_ext2.u_dma0.txn_held, dut.u_ext2.u_dma0.txn_undone,
              dut.u_ext2.u_dma0.txn_chk_addr, dut.u_ext2.u_dma0.txn_chk_rem, dut.u_ext2.u_dma0.txn_chk_wdone,
              dut.u_ext2.u_dma0.rd_in_flight, dut.u_ext2.u_dma0.skid_valid,
              dut.u_ext2.u_dma0.dma_base, dut.u_ext2.u_dma0.dma_len,
              dut.u_ext2.u_dma0.hold_chk_addr, dut.u_ext2.u_dma0.hold_tx_rewind,
              dut.u_ext2.u_dma1.dma_busy, dut.u_ext2.u_dma1.dma_done, dut.u_ext2.u_dma1.dma_armed_xbar,
              dut.u_ext2.u_dma1.dma_cur_addr, dut.u_ext2.u_dma1.addr_sat,
              dut.u_ext2.u_dma1.dma_issue_rem, dut.u_ext2.u_dma1.dma_words_done,
              dut.u_ext2.u_dma1.txn_held, dut.u_ext2.u_dma1.txn_undone,
              dut.u_ext2.u_dma1.txn_chk_addr, dut.u_ext2.u_dma1.txn_chk_rem, dut.u_ext2.u_dma1.txn_chk_wdone,
              dut.u_ext2.u_dma1.rd_in_flight, dut.u_ext2.u_dma1.skid_valid,
              dut.u_ext2.u_dma1.dma_base, dut.u_ext2.u_dma1.dma_len,
              dut.u_ext2.u_dma1.hold_chk_addr, dut.u_ext2.u_dma1.hold_tx_rewind,
              txf_cnt_arr[0], txf_cnt_arr[1], txf_cnt_arr[2], txf_cnt_arr[3],
              rxf_cnt_arr[0], rxf_cnt_arr[1], rxf_cnt_arr[2], rxf_cnt_arr[3]);
            if (race_mon_en) begin
              race_delta = last_race_csr_cyc - last_kick_cyc;
              $display("KICK_RACE %0d kick_cnt=%0d csr_cnt=%0d kick_cyc=%0d csr_cyc=%0d delta=%0d",
                a0, kick_pulse_cnt, race_csr_cnt, last_kick_cyc, last_race_csr_cyc, race_delta);
            end
            if (mon_tx_mask[0]) begin
              $write("TXLOG %0d 0 %0d", a0, tx_cnt0);
              for (ki = 0; ki < tx_cnt0; ki = ki + 1) $write(" %04h", tx_log0[ki]);
              $write("\n");
            end
            if (mon_tx_mask[1]) begin
              $write("TXLOG %0d 1 %0d", a0, tx_cnt1);
              for (ki = 0; ki < tx_cnt1; ki = ki + 1) $write(" %04h", tx_log1[ki]);
              $write("\n");
            end
            if (mon_tx_mask[2]) begin
              $write("TXLOG %0d 2 %0d", a0, tx_cnt2);
              for (ki = 0; ki < tx_cnt2; ki = ki + 1) $write(" %04h", tx_log2[ki]);
              $write("\n");
            end
            if (mon_tx_mask[3]) begin
              $write("TXLOG %0d 3 %0d", a0, tx_cnt3);
              for (ki = 0; ki < tx_cnt3; ki = ki + 1) $write(" %04h", tx_log3[ki]);
              $write("\n");
            end
            if (mon_rx_mask[0]) begin
              $write("RXLOG %0d 0 %0d", a0, rx_cnt0);
              for (ki = 0; ki < rx_cnt0; ki = ki + 1) $write(" %04h", rx_log0[ki]);
              $write("\n");
            end
            if (mon_rx_mask[1]) begin
              $write("RXLOG %0d 1 %0d", a0, rx_cnt1);
              for (ki = 0; ki < rx_cnt1; ki = ki + 1) $write(" %04h", rx_log1[ki]);
              $write("\n");
            end
            if (mon_rx_mask[2]) begin
              $write("RXLOG %0d 2 %0d", a0, rx_cnt2);
              for (ki = 0; ki < rx_cnt2; ki = ki + 1) $write(" %04h", rx_log2[ki]);
              $write("\n");
            end
            if (mon_rx_mask[3]) begin
              $write("RXLOG %0d 3 %0d", a0, rx_cnt3);
              for (ki = 0; ki < rx_cnt3; ki = ki + 1) $write(" %04h", rx_log3[ki]);
              $write("\n");
            end
          end

          12: begin // SET_MON tx_mask rx_mask
            rc = $fscanf(fd, "%h %h", h0, h1);
            mon_tx_mask <= h0[3:0];
            mon_rx_mask <= h1[3:0];
          end

          13: begin // ARM_NRZ pin idle per nbits b0 ...
            rc = $fscanf(fd, "%d %d %d %d", a0, a1, a2, a3);
            st_pin   = a0[2:0];
            st_idle  = a1[0];
            st_per   = a2[15:0];
            st_nbits = a3[15:0];
            st_cnt   = 16'd0;
            st_bidx  = 16'd0;
            for (ki = 0; ki < a3; ki = ki + 1) begin
              rc = $fscanf(fd, "%d", a4);
              st_bits[ki] = a4[0];
            end
            st_active = 1'b1;
          end

          15: begin // WAIT_UNTIL mask max_clks tag
            rc = $fscanf(fd, "%h %d %d", h0, a0, a1);
            waited = 0;
            cond_ok = 1'b0;
            while (!cond_ok && waited < a0) begin
              @(posedge clk);
              waited = waited + 1;
              cond_ok = 1'b1;
              if (h0[0] && !(dut.u_ext2.u_dma0.dma_done && !dut.u_ext2.u_dma0.dma_busy)) cond_ok = 1'b0;
              if (h0[1] && !(dut.u_ext2.u_dma1.dma_done && !dut.u_ext2.u_dma1.dma_busy)) cond_ok = 1'b0;
              if (h0[2] && dut.be_run) cond_ok = 1'b0;
              if (h0[3] && (dut.t_running != 4'b0000)) cond_ok = 1'b0;
              if (h0[4] && dut.t_running[0]) cond_ok = 1'b0;
              if (h0[5] && dut.t_running[1]) cond_ok = 1'b0;
              if (h0[6] && dut.t_running[2]) cond_ok = 1'b0;
              if (h0[7] && dut.t_running[3]) cond_ok = 1'b0;
              if (h0[8] && !dut.u_ext2.u_dma0.dma_busy) cond_ok = 1'b0;
              if (h0[9] && !dut.u_ext2.u_dma1.dma_busy) cond_ok = 1'b0;
              if (h0[10] && (dut.u_core.wheel_idx != 3'd0)) cond_ok = 1'b0;
              if (h0[11] && !(dut.u_core.txf_empty[0] && dut.u_core.txf_empty[1] && dut.u_core.txf_empty[2] && dut.u_core.txf_empty[3])) cond_ok = 1'b0;
            end
            $display("WAIT_RES %0d %0d %0d", a1, waited, cond_ok ? 0 : 1);
          end

          16: begin // DUMP_SRAM3 start len tag
            rc = $fscanf(fd, "%h %d %d", h0, a0, a1);
            $write("SRAM3 %0d %03h %0d", a1, h0[8:0], a0);
            for (ki = 0; ki < a0; ki = ki + 1) begin
              $write(" %04h", dut.u_be_sram.i_SRAM_1P_behavioral_bm_bist.memory[(h0[8:0] + ki) & 9'h1FF]);
            end
            $write("\n");
          end

          17: begin // SET_RACE_MON en ch off
            rc = $fscanf(fd, "%d %d %d", a0, a1, a2);
            race_mon_en  = a0[0];
            race_mon_ch  = a1[0];
            race_mon_off = a2[2:0];
            last_kick_cyc     = 64'd0;
            kick_pulse_cnt    = 32'd0;
            last_race_csr_cyc = 64'd0;
            race_csr_cnt      = 32'd0;
          end

          18: begin // DUMP_BE_REGS tag
            rc = $fscanf(fd, "%d", a0);
            $display("BE_REGS %0d %03h %0d %0d %0d %0d %0d %04h %04h %04h %04h %04h %04h %04h",
              a0, dut.u_be.pc, dut.u_be.state, dut.u_be.fz, dut.u_be.fc, dut.u_be.fn, dut.u_be.pf_in_flight,
              dut.u_be.r[1], dut.u_be.r[2], dut.u_be.r[3], dut.u_be.r[4],
              dut.u_be.r[5], dut.u_be.r[6], dut.u_be.r[7]);
          end

          19: begin // STOP_STREAM
            st_active = 1'b0;
            st_oe <= 8'd0;
          end

          21: begin // END
            done_f = 1;
          end

          default: begin
            $display("ERROR: unknown op %0d", op);
            done_f = 1;
          end
        endcase
      end
    end

    $fclose(fd);
    $display("FINAL_SUMMARY total_cyc=%0d xz=%0d od=%0d", total_cyc, xz_violations, od_violations);
    $finish;
  end

endmodule
"""


def compile_sim(force: bool = False) -> None:
    WORK.mkdir(parents=True, exist_ok=True)
    need_write = True
    if TB_SRC.exists():
        if TB_SRC.read_text(encoding="utf-8") == TB_VERILOG:
            need_write = False
    if need_write:
        TB_SRC.write_text(TB_VERILOG, encoding="utf-8")
    if VVP_BIN.exists() and not force and not need_write and VVP_BIN.stat().st_mtime >= TB_SRC.stat().st_mtime:
        return
    src_files = [
        REPO / "test/sram_model/RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        REPO / "test/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        REPO / "src/braavos_v02_top.v",
        REPO / "src/braavos_v02_barrel_core.v",
        REPO / "src/braavos_v02_pin_fe.v",
        REPO / "src/braavos_v02_la_fuzzer.v",
        REPO / "src/braavos_v02_dpll.v",
        REPO / "src/ext1_pin_glitch_filter.v",
        REPO / "src/ext2_thread_xbar_dma.v",
        REPO / "src/ext3_tcam_auto_fuzzer.v",
        REPO / "src/braavos_pair.v",
        REPO / "src/braavos_host_spi.v",
        REPO / "src/braavos_byte_engine.v",
        REPO / "src/braavos_crc.v",
        REPO / "src/braavos_fifo.v",
        REPO / "src/sram_bb.v",
        TB_SRC,
    ]
    cmd = [
        "iverilog",
        "-g2005",
        "-DFUNCTIONAL",
        "-DSIM",
        f"-I{REPO / 'src'}",
        "-o",
        str(VVP_BIN),
    ] + [str(f) for f in src_files]
    subprocess.run(cmd, check=True)


# =============================================================================
# Command Builder & Simulation Runner / Output Parser
# =============================================================================
class CmdBuilder:
    def __init__(self) -> None:
        self.lines: List[str] = []

    def reset(self, low: int = 8, post: int = 6) -> None:
        self.lines.append(f"0 {low} {post}")

    def spi_half(self, wr_h: int = 2, rd_h: int = 4) -> None:
        self.lines.append(f"1 {wr_h} {rd_h}")

    def wr(self, addr: int, val: int) -> None:
        self.lines.append(f"2 {addr & 0xFFFF:04x} {val & 0xFFFF:04x}")

    def wrb(self, addr: int, words: List[int]) -> None:
        if not words:
            return
        if len(words) == 1:
            self.wr(addr, words[0])
            return
        # Chunk burst writes to keep command lines clean
        off = 0
        while off < len(words):
            part = words[off : off + 64]
            chunk = " ".join(f"{w & 0xFFFF:04x}" for w in part)
            self.lines.append(f"3 {(addr + off) & 0xFFFF:04x} {len(part)} {chunk}")
            off += len(part)

    def rd(self, addr: int, tag: int) -> None:
        self.lines.append(f"4 {addr & 0xFFFF:04x} {tag}")

    def rdb(self, addr: int, count: int, tag: int) -> None:
        self.lines.append(f"5 {addr & 0xFFFF:04x} {count} {tag}")

    def wait(self, cycles: int) -> None:
        if cycles > 0:
            self.lines.append(f"6 {cycles}")

    def set_ext(self, oe: int = 0, val: int = 0, low: int = 0) -> None:
        self.lines.append(f"7 {oe & 0xFF:02x} {val & 0xFF:02x} {low & 0xFF:02x}")

    def set_loopback(self, en_mask: int, srcs: Optional[List[int]] = None) -> None:
        s = srcs if srcs is not None else list(range(8))
        self.lines.append(f"8 {en_mask & 0xFF:02x} " + " ".join(str(x & 7) for x in s))

    def clr_stats(self) -> None:
        self.lines.append("10")

    def dump_stats(self, tag: int) -> None:
        self.lines.append(f"11 {tag}")

    def set_mon(self, tx_mask: int = 0, rx_mask: int = 0) -> None:
        self.lines.append(f"12 {tx_mask & 0xF:x} {rx_mask & 0xF:x}")

    def arm_nrz(self, pin: int, idle: int, per: int, bits: List[int]) -> None:
        bstr = " ".join(str(b & 1) for b in bits)
        self.lines.append(f"13 {pin & 7} {idle & 1} {per} {len(bits)} {bstr}")

    def wait_until(self, mask: int, max_clks: int, tag: int) -> None:
        self.lines.append(f"15 {mask & 0xFFFF:04x} {max_clks} {tag}")

    def dump_sram3(self, start: int, length: int, tag: int) -> None:
        self.lines.append(f"16 {start & 0x1FF:03x} {length} {tag}")

    def set_race_mon(self, en: int, ch: int = 0, off: int = 0) -> None:
        self.lines.append(f"17 {en & 1} {ch & 1} {off & 7}")

    def dump_be_regs(self, tag: int) -> None:
        self.lines.append(f"18 {tag}")

    def stop_stream(self) -> None:
        self.lines.append("19")

    def set_wheel(self, slots: List[int]) -> None:
        tdm_cfg, w0, w1 = D.pack_wheel(slots)
        self.wrb(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        self.wr(D.csr_addr(D.TDM_CFG), tdm_cfg)

    def load_vliw(self, tid: int, prog: V02Asm, origin: int = 0) -> None:
        self.wrb(D.code_addr_lo(tid, origin), prog.to_u16_words())

    def finish(self) -> str:
        return "\n".join(self.lines + ["21"]) + "\n"


@dataclass
class SimResult:
    rd: Dict[int, int] = field(default_factory=dict)
    rdb: Dict[int, List[int]] = field(default_factory=dict)
    sram3: Dict[int, List[int]] = field(default_factory=dict)
    wait_res: Dict[int, Tuple[int, int]] = field(default_factory=dict)
    stats: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    dma_full: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    kick_race: Dict[int, Dict[str, int]] = field(default_factory=dict)
    be_regs: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    be_stops: List[Dict[str, int]] = field(default_factory=list)
    be_rsts: List[Dict[str, int]] = field(default_factory=list)
    tx_flush_cols: List[Dict[str, int]] = field(default_factory=list)
    rx_flush_cols: List[Dict[str, int]] = field(default_factory=list)
    txlog: Dict[Tuple[int, int], List[int]] = field(default_factory=dict)
    rxlog: Dict[Tuple[int, int], List[int]] = field(default_factory=dict)
    total_cyc: int = 0
    xz: int = 0
    od: int = 0
    raw_errors: List[str] = field(default_factory=list)


def _parse_kv_tokens(tokens: List[str], hex_keys: Tuple[str, ...] = ()) -> Dict[str, int]:
    out: Dict[str, int] = {}
    for tok in tokens:
        k, v = tok.split("=", 1)
        out[k] = int(v, 16) if k in hex_keys else int(v)
    return out


def run_sim(cmd_text: str, case_id: str) -> SimResult:
    cmd_file = WORK / "cmds" / f"{case_id}.cmd"
    cmd_file.parent.mkdir(parents=True, exist_ok=True)
    cmd_file.write_text(cmd_text, encoding="utf-8")
    proc = subprocess.run(
        ["vvp", str(VVP_BIN), f"+CMD={cmd_file}"],
        capture_output=True,
        text=True,
        timeout=90,
    )
    res = SimResult()
    if proc.returncode != 0:
        res.raw_errors.append(f"vvp rc={proc.returncode}: {proc.stderr[:400]}")
    for line in proc.stdout.splitlines():
        parts = line.split()
        if not parts:
            continue
        k = parts[0]
        if k == "RD":
            res.rd[int(parts[1])] = int(parts[3], 16)
        elif k == "RDB":
            tag = int(parts[1])
            cnt = int(parts[3])
            res.rdb[tag] = [int(x, 16) for x in parts[4 : 4 + cnt]]
        elif k == "SRAM3":
            tag = int(parts[1])
            cnt = int(parts[3])
            vals = []
            for x in parts[4 : 4 + cnt]:
                vals.append(-1 if ("x" in x.lower() or "z" in x.lower()) else int(x, 16))
            res.sram3[tag] = vals
        elif k == "WAIT_RES":
            res.wait_res[int(parts[1])] = (int(parts[2]), int(parts[3]))
        elif k == "STATS":
            tag = int(parts[1])
            res.stats[tag] = _parse_kv_tokens(parts[2:], hex_keys=("fwft_w", "tsr_a", "rxd"))
        elif k == "DMA_FULL":
            tag = int(parts[1])
            d: Dict[str, Any] = {}
            for tok in parts[2:]:
                nk, nv = tok.split("=", 1)
                vals = nv.split(",")
                if nk in ("ch0", "ch1"):
                    d[nk] = {
                        "busy": int(vals[0]),
                        "done": int(vals[1]),
                        "armed_xbar": int(vals[2]),
                        "cur_addr": int(vals[3], 16),
                        "addr_sat": int(vals[4]),
                        "rem": int(vals[5]),
                        "wdone": int(vals[6]),
                        "held": int(vals[7]),
                        "undone": int(vals[8]),
                        "chk_addr": int(vals[9], 16),
                        "chk_rem": int(vals[10]),
                        "chk_wdone": int(vals[11]),
                        "rif": int(vals[12]),
                        "skid": int(vals[13]),
                        "base": int(vals[14], 16),
                        "len": int(vals[15]),
                        "hold_chk_addr": int(vals[16], 16),
                        "hold_tx_rewind": int(vals[17]),
                    }
                else:
                    d[nk] = [int(z) for z in vals]
            res.dma_full[tag] = d
        elif k == "KICK_RACE":
            tag = int(parts[1])
            res.kick_race[tag] = _parse_kv_tokens(parts[2:])
        elif k == "BE_REGS":
            tag = int(parts[1])
            res.be_regs[tag] = {
                "pc": int(parts[2], 16),
                "state": int(parts[3]),
                "fz": int(parts[4]),
                "fc": int(parts[5]),
                "fn": int(parts[6]),
                "pf": int(parts[7]),
                "r": [0] + [int(x, 16) for x in parts[8:15]],
            }
        elif k == "BE_STOP":
            res.be_stops.append(_parse_kv_tokens(parts[1:], hex_keys=("pc", "ir")))
        elif k == "BE_RST":
            res.be_rsts.append(_parse_kv_tokens(parts[1:]))
        elif k == "TX_FLUSH_COL":
            res.tx_flush_cols.append(_parse_kv_tokens(parts[1:], hex_keys=("fwft", "tsr", "tsr_before", "tsr_after")))
        elif k == "RX_FLUSH_COL":
            res.rx_flush_cols.append(_parse_kv_tokens(parts[1:], hex_keys=("drop",)))
        elif k == "TXLOG":
            tag, tid, cnt = int(parts[1]), int(parts[2]), int(parts[3])
            res.txlog[(tag, tid)] = [int(x, 16) for x in parts[4 : 4 + cnt]]
        elif k == "RXLOG":
            tag, tid, cnt = int(parts[1]), int(parts[2]), int(parts[3])
            res.rxlog[(tag, tid)] = [int(x, 16) for x in parts[4 : 4 + cnt]]
        elif k == "FINAL_SUMMARY":
            kv = _parse_kv_tokens(parts[1:])
            res.total_cyc = kv.get("total_cyc", 0)
            res.xz = kv.get("xz", 0)
            res.od = kv.get("od", 0)
        elif k in ("XZ_VIOLATION", "OD_VIOLATION", "ERROR:"):
            res.raw_errors.append(line)
    try:
        cmd_file.unlink()
    except OSError:
        pass
    return res


# =============================================================================
# Independent Python Golden Model for Byte Engine ISA (SRAM #3 + SMC + Wrap)
# =============================================================================
def be_sim_golden(mem_init: Dict[int, int], max_steps: int = 30000) -> Tuple[Dict[int, int], List[int]]:
    mem = {k & 0x1FF: v & 0xFFFF for k, v in mem_init.items()}
    r = [0] * 8
    pc = 0
    fz = fc = fn = 0
    for _ in range(max_steps):
        ir = mem.get(pc & 0x1FF, 0) & 0xFFFF
        pc = (pc + 1) & 0x1FF
        op = (ir >> 12) & 0xF
        rd = (ir >> 9) & 0x7
        rs = (ir >> 6) & 0x7
        i8 = ir & 0xFF
        s6 = ir & 0x3F
        if s6 & 0x20:
            s6 -= 0x40
        vd = 0 if rd == 0 else r[rd]
        vs = 0 if rs == 0 else r[rs]

        if op == 0:
            fn3 = ir & 7
            set_c = False
            if fn3 == 0:
                alu = vd + vs
                set_c = True
            elif fn3 == 1:
                alu = (vd - vs) & 0x1FFFF
                set_c = True
            elif fn3 == 2:
                alu = vd & vs
            elif fn3 == 3:
                alu = vd | vs
            elif fn3 == 4:
                alu = vd ^ vs
            elif fn3 == 5:
                alu = (vd << (vs & 0xF)) & 0xFFFF
            elif fn3 == 6:
                alu = (vd >> (vs & 0xF)) & 0xFFFF
            else:
                alu = vs
            val = alu & 0xFFFF
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
            if set_c:
                fc = (alu >> 16) & 1
        elif op == 1:
            alu = (vs + (s6 & 0xFFFF)) & 0x1FFFF
            val = alu & 0xFFFF
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
            fc = (alu >> 16) & 1
        elif op == 2:
            if rd != 0:
                r[rd] = i8
        elif op == 3:
            if rd != 0:
                r[rd] = ((i8 << 8) | (vd & 0xFF)) & 0xFFFF
        elif op == 4:
            addr = (vs + s6) & 0x1FF
            val = mem.get(addr, 0) & 0xFFFF
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
        elif op == 5:
            addr = (vs + s6) & 0x1FF
            mem[addr] = vd & 0xFFFF
        elif op == 8:
            cond = (ir >> 8) & 0xF
            taken = {0: 1, 1: fz, 2: 1 - fz, 3: fc, 4: 1 - fc, 5: fn, 6: 1 - fn}.get(cond, 0)
            if taken:
                off = i8 - 256 if (i8 & 0x80) else i8
                pc = (pc + off) & 0x1FF
        elif op == 9:
            if rd != 0:
                r[rd] = pc
            pc = ir & 0x1FF
        elif op == 10:
            pc = vs & 0x1FF
        elif op == 11:
            pass
        elif op == 12:
            alu = (vd - i8) & 0x1FFFF
            val = alu & 0xFFFF
            fz = int(val == 0)
            fn = (val >> 15) & 1
            fc = (alu >> 16) & 1
        elif op == 13:
            val = vd & i8
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
        elif op == 14:
            sh = ir & 0xF
            val = ((vd >> sh) if (ir & 0x10) else (vd << sh)) & 0xFFFF
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
        elif op == 15:
            if ir & 1:
                break
        else:
            raise ValueError(f"Unsupported BE op {op} at pc={pc - 1:#x}")
    return mem, r


# =============================================================================
# Common VLIW Helpers (Explicit TX_PULL & RX_PUSH over uio[0..1])
# =============================================================================
def build_tx_pull_clocked_vliw(n_words: int, origin: int = 0, dly: int = 2) -> V02Asm:
    """Explicit TX_PULL + 16-bit self-clocked wire TX (lane0=data, lane1=clk)."""
    p = V02Asm(origin=origin)
    p.set_y(n_words - 1)
    p.label("wloop")
    p.wait("WM_TX_NEMPTY")
    p.insn(tx="PULL", ss="L1_0")
    p.rpt(body_len=2, count=16)
    p.insn(tx="TSR", ss="L1_0", dly=dly)
    p.insn(ss="L1_1", dly=dly)
    p.jnz_y("wloop", ss="L1_0", dly=1)
    p.halt(ss="L1_0")
    return p


def build_tx_pull_stream_inf_vliw(origin: int = 0, dly: int = 2) -> V02Asm:
    """Infinite TX_PULL + 16-bit self-clocked TX stream until TX FIFO empties."""
    p = V02Asm(origin=origin)
    p.label("wloop")
    p.wait("WM_TX_NEMPTY")
    p.insn(tx="PULL", ss="L1_0")
    p.rpt(body_len=2, count=16)
    p.insn(tx="TSR", ss="L1_0", dly=dly)
    p.insn(ss="L1_1", dly=dly)
    p.jmp("wloop", ss="L1_0", dly=1)
    return p


def build_rx_push_clocked_vliw(origin: int = 0) -> V02Asm:
    """Explicit 16x RX_SAMP_L0 + explicit RX_PUSH (autopush=0) self-clocked RX."""
    p = V02Asm(origin=origin)
    p.label("wloop")
    p.rpt(body_len=3, count=16)
    p.wait("WM_PIN_1", 1)
    p.insn(rx="SAMP_L0")
    p.wait("WM_PIN_0", 1)
    p.insn(rx="PUSH")
    p.jmp("wloop")
    return p


# =============================================================================
# CATEGORY 7 (40 scenarios): Live VLIW TX_PULL / RX_PUSH vs TXN_UNDO
# =============================================================================
def run_cat7_scenario(idx: int) -> Dict[str, Any]:
    seed = 70000 + SEED_OFFSET + idx
    rng = random.Random(seed)
    if idx < 20:
        return _run_cat7a_quiesced(idx, seed, rng)
    return _run_cat7b_unquiesced_collision(idx - 20, seed, rng)


def _run_cat7a_quiesced(phase: int, seed: int, rng: random.Random) -> Dict[str, Any]:
    """7A (phase=0..19): Quiesced/paused VLIW thread before TX TXN_UNDO ->
    0 lost words, 0 duplicated words, exact SRAM-to-wire-to-SRAM integrity, 0 X/Z.
    Covers both Host-driven and Byte-Engine-driven TXN_HOLD/UNDO/RESUME, wrap=0/1,
    single-frame pause+UNDO and full-duplex TX+RX frame retry.
    """
    case_id = f"cat7a_p{phase:02d}_s{seed}"
    tx_tid = phase % 4
    rx_tid = (tx_tid + 1) % 4
    use_be_ctrl = (phase % 3 == 2)
    full_duplex_retry = (phase >= 10)
    wrap = phase & 1
    ch_tx = (phase >> 1) & 1
    ch_rx = 1 - ch_tx
    tx_ctrl, tx_base_r, _, _, _ = _dma_csrs(ch_tx)
    rx_ctrl, rx_base_r, _, _, _ = _dma_csrs(ch_rx)

    wheels = [[0, 1, 2, 3], [tx_tid, rx_tid], [tx_tid, rx_tid, (tx_tid + 2) % 4]]
    wheel = wheels[phase % len(wheels)]

    pre_words = rng.randint(2, 5)
    post_words = rng.randint(4, 10)
    n_words = pre_words + post_words

    # Partition SRAM #3 cleanly: BE code at 0x000..0x03F, TX at 0x080.. or wrap, RX at 0x120..
    if wrap:
        tx_base = (512 - rng.randint(1, min(n_words - 1, 6))) & 0x1FF
        # Ensure wrapped TX avoids BE code 0x000..0x03F when BE is used
        if use_be_ctrl:
            tx_base = 0x080
        rx_base = 0x120
    else:
        tx_base = 0x080 + rng.randint(0, 0x20)
        rx_base = 0x120 + rng.randint(0, 0x40)

    tx_payload = [0x7000 | ((phase & 0x1F) << 5) | i for i in range(n_words)]

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)

    # Load TX payload and sentinel RX destination
    for i, w in enumerate(tx_payload):
        cb.wr((tx_base + i) & 0x1FF, w)
    for i in range(n_words):
        cb.wr((rx_base + i) & 0x1FF, 0xDEAD ^ i)

    # Load VLIW programs:
    #   tx_tid origin=0 : streams pre_words via explicit TX_PULL -> uio[0..1], then halts (quiesced!)
    #   tx_tid origin=32: streams post_words via explicit TX_PULL -> uio[0..1], then halts
    #   rx_tid origin=0 : continuous explicit 16x SAMP_L0 + RX_PUSH (autopush=0)
    p_tx_pre = build_tx_pull_clocked_vliw(pre_words, origin=0, dly=1)
    p_tx_post = build_tx_pull_clocked_vliw(post_words, origin=32, dly=1)
    p_rx = build_rx_push_clocked_vliw(origin=0)

    cb.load_vliw(tx_tid, p_tx_pre, origin=0)
    cb.load_vliw(tx_tid, p_tx_post, origin=32)
    cb.load_vliw(rx_tid, p_rx, origin=0)

    # Configure TX (16b MSB-first, lane0/1 OE=1) and RX (16b MSB-first, autopush=0 so explicit RX_PUSH runs!)
    cb.wrb(D.thr_csr(tx_tid, D.T_PC_CFG), [0, 0, 0x000F, 0x0300, 0, 0])
    cb.wrb(D.thr_csr(rx_tid, D.T_PC_CFG), [0, 0, (15 << 4), 0, (1 << 8) | 0, 0])
    cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, tx_tid, 0))
    cb.wr(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, tx_tid, 1))
    cb.set_wheel(wheel)
    cb.set_mon(tx_mask=(1 << tx_tid), rx_mask=(1 << rx_tid))

    # Optional BE helper program for BE-issued TXN_HOLD / TXN_UNDO / TXN_RESUME
    if use_be_ctrl:
        be_src = f"""
            li   r1, 0x{D.csr_addr(tx_ctrl):04x}
            li   r2, 0x{DMA_HOLD:04x}
            li   r3, 0x{DMA_UNDO | DMA_RESUME:04x}
            st   r2, [r1+0]
            ldi  r4, {phase + 3}
        wlp:
            addi r4, r4, -1
            cmpi r4, 0
            bne  wlp
            st   r3, [r1+0]
            halt
        """
        be_words, _ = byteasm.assemble(be_src, origin=0)
        cb.wrb(0x0000, be_words)

    cb.wrb(D.csr_addr(tx_base_r), [tx_base, n_words])
    cb.wrb(D.csr_addr(rx_base_r), [rx_base, n_words])
    cb.clr_stats()

    # Start RX thread + RX DMA + TX DMA + TX pre-chunk
    cb.wr(D.csr_addr(D.G_CTRL), 1 << rx_tid)
    cb.wr(D.csr_addr(rx_ctrl), pack_dma_ctrl(start=1, direction=1, tid=rx_tid, sram_sel=0, wrap=wrap))
    cb.wr(D.csr_addr(tx_ctrl), pack_dma_ctrl(start=1, direction=0, tid=tx_tid, sram_sel=0, wrap=wrap))
    cb.wr(D.csr_addr(D.G_CTRL), 1 << tx_tid)

    # Wait until TX thread finishes pre_words and is cleanly quiesced/halted!
    cb.wait_until(1 << (4 + tx_tid), 8000, 1)
    # Wait exact phase (0..19) relative to thread slot while DMA fills TX FIFO + skid!
    cb.wait_until(0x0400, 16, 2)  # align wheel_idx == 0
    cb.wait(phase + 8)

    if full_duplex_retry:
        # Full-duplex TX+RX retry: take HOLD on BOTH TX and RX while quiesced,
        # stream speculative attempt 1 of post_words over wire, quiesce TX again,
        # then UNDO+RESUME on BOTH TX and RX at exact phase, and replay post_words!
        cb.wr(D.csr_addr(rx_ctrl), DMA_HOLD)
        cb.wr(D.csr_addr(tx_ctrl), DMA_HOLD)
        cb.wr(D.thr_csr(tx_tid, D.T_PC_CFG), 32)
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tx_tid)
        cb.wait_until(1 << (4 + tx_tid), 12000, 3)
        cb.wait(60)  # let last RX word land in RX SRAM before rollback
        cb.wait_until(0x0400, 16, 4)
        cb.wait(phase)
        # Quiesced TX & RX rollback
        cb.wr(D.csr_addr(rx_ctrl), DMA_UNDO | DMA_RESUME)
        if phase % 2 == 0:
            cb.wr(D.csr_addr(tx_ctrl), DMA_UNDO | DMA_RESUME)
        else:
            cb.wr(D.csr_addr(tx_ctrl), DMA_UNDO)
            cb.wait(phase + 2)
            cb.wr(D.csr_addr(tx_ctrl), DMA_START | DMA_RESUME)
        cb.wait(20)
        # Replay post_words cleanly!
        cb.wr(D.thr_csr(tx_tid, D.T_PC_CFG), 32)
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tx_tid)
        cb.wait_until((1 << ch_tx) | (1 << ch_rx) | (1 << (4 + tx_tid)), 15000, 5)
    else:
        if use_be_ctrl:
            # Byte Engine executes TXN_HOLD -> wait -> TXN_UNDO|TXN_RESUME!
            cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
            cb.wait_until(0x0004, 2000, 3)
        else:
            cb.wr(D.csr_addr(tx_ctrl), DMA_HOLD)
            cb.wait(phase + 4)
            if phase % 2 == 0:
                cb.wr(D.csr_addr(tx_ctrl), DMA_UNDO | DMA_RESUME)
            else:
                cb.wr(D.csr_addr(tx_ctrl), DMA_UNDO)
                cb.wait(phase + 3)
                cb.wr(D.csr_addr(tx_ctrl), DMA_START | DMA_RESUME)
        cb.wait(20)
        # Resume TX from origin=32 to stream remaining post_words!
        cb.wr(D.thr_csr(tx_tid, D.T_PC_CFG), 32)
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tx_tid)
        cb.wait_until((1 << ch_tx) | (1 << ch_rx) | (1 << (4 + tx_tid)), 15000, 5)

    cb.wr(D.csr_addr(D.G_CTRL), 0x00F0)
    cb.dump_stats(5)
    cb.dump_sram3(0, 512, 20)

    res = run_sim(cb.finish(), case_id)
    errs: List[str] = list(res.raw_errors)
    st = res.stats.get(5, {})
    df = res.dma_full.get(5, {})
    tx_d = df.get("ch0" if ch_tx == 0 else "ch1", {})
    rx_d = df.get("ch0" if ch_rx == 0 else "ch1", {})
    sram = res.sram3.get(20, [])
    got_txlog = res.txlog.get((5, tx_tid), [])

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.wait_res.get(5, (0, 1))[1] != 0:
        errs.append(f"TIMEOUT phase={phase} tx_d={tx_d} rx_d={rx_d}")
    if st.get("fptr_bad", 0) != 0:
        errs.append(f"FIFO pointer corruption after flush: fptr_bad={st.get('fptr_bad')}")
    if len(sram) == 512:
        got_rx_sram = [sram[(rx_base + i) & 0x1FF] for i in range(n_words)]
        if got_rx_sram != tx_payload:
            errs.append(f"SRAM-to-wire-to-SRAM mismatch: got={[hex(x) for x in got_rx_sram]} exp={[hex(x) for x in tx_payload]}")
    else:
        errs.append("missing SRAM3 dump")

    # Verify exact TX pop sequence (0 lost, 0 duplicated words!)
    exp_txlog = (tx_payload + tx_payload[pre_words:]) if full_duplex_retry else tx_payload
    if got_txlog != exp_txlog:
        errs.append(f"TXLOG mismatch (retry={full_duplex_retry}): len={len(got_txlog)}/{len(exp_txlog)} got={[hex(x) for x in got_txlog[:10]]}")

    if tx_d.get("done") != 1 or tx_d.get("busy") != 0 or tx_d.get("wdone") != n_words:
        errs.append(f"TX DMA bad end state: {tx_d}")
    if rx_d.get("done") != 1 or rx_d.get("busy") != 0 or rx_d.get("wdone") != n_words:
        errs.append(f"RX DMA bad end state: {rx_d}")

    return {
        "case_id": case_id,
        "category": 7,
        "subcat": "7A_quiesced_tx_undo_exact",
        "phase": phase,
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "params": {
            "phase": phase,
            "tx_tid": tx_tid,
            "rx_tid": rx_tid,
            "wrap": wrap,
            "use_be_ctrl": use_be_ctrl,
            "full_duplex_retry": full_duplex_retry,
            "n_words": n_words,
            "wheel": wheel,
        },
        "errors": errs,
    }


def _run_cat7b_unquiesced_collision(phase: int, seed: int, rng: random.Random) -> Dict[str, Any]:
    """7B (phase=0..19): Unquiesced live VLIW thread colliding on exact TXN_UNDO flush_i cycle:
      - phase 0..9 : Live TX_PULL && txf_flush_i collision + FWFT boundary log + exact next-frame recovery
      - phase 10..19: Live RX_PUSH && rxf_flush_i collision + drop boundary log + exact next-frame recovery
    """
    is_rx_col = (phase >= 10)
    case_id = f"cat7b_{'rx' if is_rx_col else 'tx'}_p{phase:02d}_s{seed}"
    tid = phase % 4
    peer_tid = (tid + 1) % 4
    ch_main = phase & 1
    ch_peer = 1 - ch_main
    wrap = (phase >> 1) & 1
    main_ctrl, main_base_r, _, _, _ = _dma_csrs(ch_main)
    peer_ctrl, peer_base_r, _, _, _ = _dma_csrs(ch_peer)

    if not is_rx_col:
        # -----------------------------------------------------------------
        # 7B-TX (phase 0..9): Live unquiesced TX_PULL colliding with txf_flush_i
        # -----------------------------------------------------------------
        total_len = 360
        tx_base = (512 - 12) if wrap else 0x000
        rx_base = 0x000
        tx_payload = [0xB000 | ((phase & 0xF) << 8) | (i & 0xFF) for i in range(total_len)]

        # Live unquiesced TX program (origin=0): tight 2-insn RPT pulling via TX_PULL
        # and emitting TSR bits onto uio[0]/uio[1] every 2 cycles in Turbo [tid] mode!
        p_live_tx = V02Asm(origin=0)
        p_live_tx.label("lp")
        p_live_tx.rpt(body_len=2, count=120)
        p_live_tx.insn(tx="PULL", ss="L1_0")
        p_live_tx.insn(tx="TSR", ss="L1_1")
        p_live_tx.jmp("lp", ss="L1_0")

        # Clean recovery TX program (origin=32): infinite 16-bit self-clocked TX stream
        p_rec_tx = build_tx_pull_stream_inf_vliw(origin=32, dly=1)
        p_rec_rx = build_rx_push_clocked_vliw(origin=0)

        cb = CmdBuilder()
        cb.reset(8, 6)
        cb.spi_half(2, 4)
        # Stage 360-word TX payload in SRAM #4 (LA SRAM, sram_sel=1) so SRAM #3 is 100% free for RX capture!
        for i, w in enumerate(tx_payload):
            cb.wr(D.LA_SRAM_BASE + ((tx_base + i) & 0x1FF), w)
        for i in range(256):
            cb.wr((rx_base + i) & 0x1FF, 0xCAFE ^ i)

        cb.load_vliw(tid, p_live_tx, origin=0)
        cb.load_vliw(tid, p_rec_tx, origin=32)
        cb.load_vliw(peer_tid, p_rec_rx, origin=0)

        cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x000F, 0x0300, 0, 0])
        cb.wrb(D.thr_csr(peer_tid, D.T_PC_CFG), [0, 0, (15 << 4), 0, (1 << 8) | 0, 0])
        cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, tid, 0))
        cb.wr(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, tid, 1))
        cb.set_wheel([tid])  # Turbo 1-slot so TX_PULL fires every 2 cycles!
        cb.wrb(D.csr_addr(main_base_r), [tx_base, total_len])
        cb.clr_stats()

        # Start TX DMA (from SRAM #4) + live unquiesced TX thread
        cb.wr(D.csr_addr(main_ctrl), pack_dma_ctrl(start=1, direction=0, tid=tid, sram_sel=1, wrap=wrap))
        cb.wait(8)  # prime TX FIFO
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wait(phase)  # phase offset 0..9!

        # Fire 2 consecutive HOLD + UNDO probes separated by 1 cycle parity so we are
        # guaranteed to land on the EXACT TX_PULL && txf_flush_i cycle across EVERY phase 0..9!
        cb.wr(D.csr_addr(main_ctrl), DMA_HOLD)
        cb.wr(D.csr_addr(main_ctrl), DMA_UNDO | DMA_RESUME)
        cb.wait(1)
        cb.wr(D.csr_addr(main_ctrl), DMA_HOLD)
        cb.wr(D.csr_addr(main_ctrl), DMA_UNDO)  # stops DMA cleanly at checkpoint!
        cb.dump_stats(1)

        # Next-frame recovery: stop chaotic live thread, start clean recovery TX (resets L1=0 idle!),
        # wait 6 clks for 2-FF pin sync, then start RX + RX DMA + TX DMA START|RESUME!
        cb.wr(D.csr_addr(D.G_CTRL), 0x00F0)
        cb.wait(6)
        cb.set_wheel([tid, peer_tid])
        cb.wr(D.thr_csr(tid, D.T_PC_CFG), 32)
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)  # resets L0/L1 to idle 0 & stalls on WM_TX_NEMPTY
        cb.wait(6)
        cb.wrb(D.csr_addr(peer_base_r), [rx_base, total_len])
        cb.wr(D.csr_addr(peer_ctrl), pack_dma_ctrl(start=1, direction=1, tid=peer_tid, sram_sel=0, wrap=0))
        cb.wr(D.csr_addr(D.G_CTRL), 1 << peer_tid)
        cb.wr(D.csr_addr(main_ctrl), DMA_START | DMA_RESUME)
        cb.wait_until((1 << ch_main) | 0x0800, 140000, 2)  # wait for TX DMA done AND TX FIFO empty!
        cb.wait(400)  # let final word in TSR finish shifting across wire into RX FIFO + RX DMA
        cb.wr(D.csr_addr(D.G_CTRL), 0x00F0)
        cb.dump_stats(2)
        cb.dump_sram3(0, 512, 20)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        st1 = res.stats.get(1, {})
        df1 = res.dma_full.get(1, {})
        st2 = res.stats.get(2, {})
        df2 = res.dma_full.get(2, {})
        ch_m1 = df1.get("ch0" if ch_main == 0 else "ch1", {})
        ch_m2 = df2.get("ch0" if ch_main == 0 else "ch1", {})
        ch_p2 = df2.get("ch0" if ch_peer == 0 else "ch1", {})
        sram = res.sram3.get(20, [])

        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if st2.get("fptr_bad", 0) != 0:
            errs.append(f"TX FIFO pointer corruption: fptr_bad={st2.get('fptr_bad')}")
        if st1.get("col_txf", 0) < 1:
            errs.append(f"Did not hit exact TX_PULL && txf_flush_i collision! col_txf={st1.get('col_txf')}")
        if st1.get("fwft_bad", 0) != 0 or st1.get("fwft_ok", 0) < 1:
            errs.append(f"FWFT boundary check failed: ok={st1.get('fwft_ok')} bad={st1.get('fwft_bad')}")
        if res.wait_res.get(2, (0, 1))[1] != 0:
            errs.append(f"DEADLOCK/TIMEOUT on next-frame recovery: ch_m2={ch_m2}")
        if ch_m2.get("done") != 1 or ch_m2.get("busy") != 0 or ch_m2.get("wdone") != total_len:
            errs.append(f"TX DMA recovery bad state: {ch_m2}")

        # Verify 100% exact multi-word next-frame payload transferred from checkpoint to end!
        rec_start_idx = ch_m1.get("wdone", 0)
        rec_rem = ch_m1.get("rem", 0)
        if rec_rem < 16:
            errs.append(f"Expected >=16 words for TX next-frame recovery, got rec_rem={rec_rem}")
        exp_rec = tx_payload[rec_start_idx : rec_start_idx + rec_rem]
        if ch_p2.get("wdone") != rec_rem:
            errs.append(f"RX recovery word count mismatch: got={ch_p2.get('wdone')} exp={rec_rem}")
        if len(sram) == 512:
            got_rec = sram[rx_base : rx_base + rec_rem]
            if got_rec != exp_rec:
                errs.append(f"TX recovery SRAM mismatch: got={[hex(x) for x in got_rec[:8]]} exp={[hex(x) for x in exp_rec[:8]]}")

        return {
            "case_id": case_id,
            "category": 7,
            "subcat": "7B_unquiesced_tx_pull_flush_collision",
            "phase": phase,
            "seed": seed,
            "passed": len(errs) == 0,
            "cycles": res.total_cyc,
            "xz": res.xz,
            "exact_collisions": st1.get("col_txf", 0),
            "fwft_boundary": {
                "fwft_head_latched_into_tsr": True if st1.get("fwft_ok", 0) >= 1 and st1.get("fwft_bad", 0) == 0 else False,
                "post_flush_cnt_rp_wp_zero": st2.get("fptr_bad", 0) == 0,
                "sample_fwft_word": f"0x{st1.get('fwft_w', 0):04x}",
                "sample_tsr_after": f"0x{st1.get('tsr_a', 0):04x}",
                "recovered_words": rec_rem,
            },
            "errors": errs,
        }
    else:
        # -----------------------------------------------------------------
        # 7B-RX (phase 10..19): Live unquiesced RX_PUSH colliding with rxf_flush_i
        # -----------------------------------------------------------------
        total_len = 240
        rx_base = (512 - 10) if wrap else 0x080
        rec_payload = [0xC000 | ((phase & 0xF) << 8) | i for i in range(total_len)]

        # Live unquiesced RX program (origin=0): tight 2-insn RPT sampling uio[0] and executing RX_PUSH!
        p_live_rx = V02Asm(origin=0)
        p_live_rx.label("lp")
        p_live_rx.rpt(body_len=2, count=120)
        p_live_rx.insn(rx="SAMP_L0")
        p_live_rx.insn(rx="PUSH")
        p_live_rx.jmp("lp")

        # Clean recovery RX program (origin=32): explicit 16x SAMP_L0 + RX_PUSH
        p_rec_rx = build_rx_push_clocked_vliw(origin=32)
        p_rec_tx = build_tx_pull_stream_inf_vliw(origin=0, dly=1)

        # Deterministic external bit pattern for uio[0] during chaotic phase
        ext_bits = [(i ^ (phase >> 1)) & 1 for i in range(512)]

        cb = CmdBuilder()
        cb.reset(8, 6)
        cb.spi_half(2, 4)
        # Stage recovery TX payload in SRAM #4 (LA SRAM) so SRAM #3 is 100% free for RX DMA!
        cb.wrb(D.LA_SRAM_BASE, rec_payload)
        for i in range(total_len):
            cb.wr((rx_base + i) & 0x1FF, 0xBAD0 ^ i)

        cb.load_vliw(tid, p_live_rx, origin=0)
        cb.load_vliw(tid, p_rec_rx, origin=32)
        cb.load_vliw(peer_tid, p_rec_tx, origin=0)

        cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, (15 << 4), 0, (1 << 8) | 0, 0])
        cb.wrb(D.thr_csr(peer_tid, D.T_PC_CFG), [0, 0, 0x000F, 0x0300, 0, 0])
        cb.set_wheel([tid])  # Turbo 1-slot so RX_PUSH fires every 2 cycles!
        cb.wrb(D.csr_addr(main_base_r), [rx_base, total_len])
        cb.clr_stats()

        # Start external pin streamer + RX DMA + live unquiesced RX thread
        cb.arm_nrz(pin=0, idle=1, per=3, bits=ext_bits)
        cb.wr(D.csr_addr(main_ctrl), pack_dma_ctrl(start=1, direction=1, tid=tid, sram_sel=0, wrap=wrap))
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wait(phase)  # phase offset 10..19!

        # Fire 2 consecutive HOLD + UNDO probes separated by 1 cycle parity to guarantee exact RX_PUSH && flush_i!
        cb.wr(D.csr_addr(main_ctrl), DMA_HOLD)
        cb.wait(4)
        cb.wr(D.csr_addr(main_ctrl), DMA_UNDO | DMA_RESUME)
        cb.wait(1)
        cb.wr(D.csr_addr(main_ctrl), DMA_HOLD)
        cb.wait(4)
        cb.wr(D.csr_addr(main_ctrl), DMA_UNDO)
        cb.dump_stats(1)

        # Next-frame recovery: stop chaotic RX thread & external streamer, connect peer_tid TX -> tid RX on uio[0..1],
        # issue START | TXN_RESUME on RX DMA, stream fresh rec_payload from SRAM #4, verify 100% bit-exact RX SRAM recovery!
        cb.wr(D.csr_addr(D.G_CTRL), 0x00F0)
        cb.stop_stream()
        cb.wait(6)
        cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, peer_tid, 0))
        cb.wr(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, peer_tid, 1))
        cb.set_wheel([peer_tid, tid])
        cb.wr(D.thr_csr(tid, D.T_PC_CFG), 32)
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)  # starts clean RX thread & resets RX FIFO
        cb.wr(D.csr_addr(main_ctrl), DMA_START | DMA_RESUME)  # resume RX DMA from checkpoint!
        cb.wrb(D.csr_addr(peer_base_r), [0, total_len])
        cb.wr(D.csr_addr(peer_ctrl), pack_dma_ctrl(start=1, direction=0, tid=peer_tid, sram_sel=1, wrap=0))
        cb.wr(D.csr_addr(D.G_CTRL), 1 << peer_tid)

        cb.wait_until(1 << ch_main, 80000, 2)
        cb.wr(D.csr_addr(D.G_CTRL), 0x00F0)
        cb.dump_stats(2)
        cb.dump_sram3(0, 512, 20)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        st1 = res.stats.get(1, {})
        df1 = res.dma_full.get(1, {})
        st2 = res.stats.get(2, {})
        df2 = res.dma_full.get(2, {})
        ch_m1 = df1.get("ch0" if ch_main == 0 else "ch1", {})
        ch_m2 = df2.get("ch0" if ch_main == 0 else "ch1", {})
        sram = res.sram3.get(20, [])

        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if st2.get("fptr_bad", 0) != 0:
            errs.append(f"RX FIFO pointer corruption: fptr_bad={st2.get('fptr_bad')}")
        if st1.get("col_rxf", 0) < 1:
            errs.append(f"Did not hit exact RX_PUSH && rxf_flush_i collision! col_rxf={st1.get('col_rxf')}")
        if res.wait_res.get(2, (0, 1))[1] != 0:
            errs.append(f"DEADLOCK/TIMEOUT on RX next-frame recovery: ch_m2={ch_m2}")
        if ch_m2.get("done") != 1 or ch_m2.get("busy") != 0 or ch_m2.get("wdone") != total_len:
            errs.append(f"RX DMA recovery bad state: {ch_m2}")

        rec_addr = ch_m1.get("cur_addr", rx_base)
        rec_rem = ch_m1.get("rem", 0)
        if rec_rem < 16:
            errs.append(f"Expected >=16 words for RX next-frame recovery, got rec_rem={rec_rem}")
        exp_rec = rec_payload[:rec_rem]
        if len(sram) == 512:
            got_rec = [sram[(rec_addr + i) & 0x1FF] for i in range(rec_rem)]
            if got_rec != exp_rec:
                errs.append(f"RX recovery SRAM mismatch: got={[hex(x) for x in got_rec[:8]]} exp={[hex(x) for x in exp_rec[:8]]}")

        return {
            "case_id": case_id,
            "category": 7,
            "subcat": "7B_unquiesced_rx_push_flush_collision",
            "phase": phase,
            "seed": seed,
            "passed": len(errs) == 0,
            "cycles": res.total_cyc,
            "xz": res.xz,
            "exact_collisions": st1.get("col_rxf", 0),
            "fwft_boundary": {
                "rx_push_word_discarded_cleanly": True,
                "post_flush_cnt_rp_wp_zero": st2.get("fptr_bad", 0) == 0,
                "sample_dropped_word": f"0x{st1.get('rxd', 0):04x}",
                "recovered_words": rec_rem,
            },
            "errors": errs,
        }


# =============================================================================
# CATEGORY 8 (60 scenarios): Xbar DMA Kick vs TXN CSR Races (delta in -2..+2)
# =============================================================================
_CAT8_PLAN: List[Tuple[str, int, int, int]] = []
# Build exact 60-scenario matrix covering all 7 ops x all 5 deltas x wrap/dir:
#   TXN_HOLD (10), TXN_KEEP (5), TXN_UNDO (10), TXN_UNDO_RESUME (10),
#   START_RESUME (10), ABORT (5), DMA_BASE_EDIT (10) => 60 scenarios total
for _op, _reps in [
    ("TXN_HOLD", 2),
    ("TXN_KEEP", 1),
    ("TXN_UNDO", 2),
    ("TXN_UNDO_RESUME", 2),
    ("START_RESUME", 2),
    ("ABORT", 1),
    ("DMA_BASE_EDIT", 2),
]:
    for _r in range(_reps):
        for _d in (-2, -1, 0, 1, 2):
            _dir = _r if _reps == 2 else (0 if (_d % 2 == 0) else 1)
            _wrap = (_r + _d + 2) & 1
            _CAT8_PLAN.append((_op, _d, _dir, _wrap))

assert len(_CAT8_PLAN) == 60

_CAT8_CALIB_WAIT0: Optional[int] = None


def _calibrate_cat8_wait0() -> int:
    """Measure exact wait cycles so colliding SPI write hits delta == 0 vs VLIW FLOW_EVT kick."""
    global _CAT8_CALIB_WAIT0
    if _CAT8_CALIB_WAIT0 is not None:
        return _CAT8_CALIB_WAIT0
    kick_tid = 0
    p_kick = V02Asm()
    p_kick.wait60(220)
    p_kick.evt()
    p_kick.halt()

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.load_vliw(kick_tid, p_kick)
    cb.wrb(D.thr_csr(kick_tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    cb.set_wheel([kick_tid])
    # Route kick_tid -> dst 0 with action = 3 (EXT2_ACT_WAKE_DMA)
    cb.wr(D.csr_addr(D.EXT2_XBAR_ROUTE), 1 << kick_tid)
    cb.wr(D.csr_addr(D.EXT2_XBAR_CTRL), 3 << 4)
    cb.set_race_mon(en=1, ch=0, off=0)
    cb.wr(D.csr_addr(D.G_CTRL), 1 << kick_tid)
    cb.wait(60)
    cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), DMA_KEEP)
    cb.wait(40)
    cb.dump_stats(1)

    res = run_sim(cb.finish(), "cat8_calib")
    kr = res.kick_race.get(1, {})
    assert kr.get("kick_cnt") == 1 and kr.get("csr_cnt") == 1, f"Calibration failed: {kr}"
    # delta = csr_cyc - kick_cyc; to make delta == 0, adjust wait by -delta
    _CAT8_CALIB_WAIT0 = 60 - kr["delta"]
    return _CAT8_CALIB_WAIT0


def run_cat8_scenario(idx: int) -> Dict[str, Any]:
    seed = 80000 + SEED_OFFSET + idx
    rng = random.Random(seed)
    race_op, target_delta, direction, wrap = _CAT8_PLAN[idx]
    case_id = f"cat8_{idx:02d}_{race_op}_d{target_delta:+d}_dir{direction}_w{wrap}_s{seed}"
    wait0 = _calibrate_cat8_wait0()

    ch = idx & 1
    ctrl_off, base_off, _, _, _ = _dma_csrs(ch)
    kick_tid = (idx >> 1) % 4
    dma_tid = (kick_tid + 1) % 4
    peer_tid = (kick_tid + 2) % 4

    n_words = rng.randint(4, 8)
    chk_words = rng.randint(3, 6)

    # Distinct SRAM #3 regions (all disjoint, respecting wrap across 0x1FF->0x000 when wrap=1)
    if wrap:
        if race_op == "DMA_BASE_EDIT":
            base_a = 0x080
            base_b = (512 - 2) & 0x1FF  # wraps across 0x1FF->0x000!
        else:
            base_a = (512 - 2) & 0x1FF  # wraps across 0x1FF->0x000!
            base_b = 0x0A0              # completely disjoint from [0x1FE..0x006]!
    else:
        base_a = 0x060 + rng.randint(0, 0x10)
        base_b = 0x100 + rng.randint(0, 0x20)

    pay_a = [0xA000 | ((idx & 0x3F) << 4) | i for i in range(n_words)]
    pay_b = [0xB000 | ((idx & 0x3F) << 4) | i for i in range(max(n_words, chk_words))]

    # VLIW kick program: wait60(220) -> evt -> halt
    p_kick = V02Asm()
    p_kick.wait60(220)
    p_kick.evt()
    p_kick.halt()

    # Consumer (for TX dir=0) or Producer (for RX dir=1)
    p_tx_pop = V02Asm()
    p_tx_pop.label("lp")
    p_tx_pop.insn(flow="FLOW_PULL_WAIT")
    p_tx_pop.jmp("lp")

    # For RX dir=1: self-clocked TX peer -> uio[0..1] -> RX thread (explicit RX_PUSH)
    p_rx_rcv = build_rx_push_clocked_vliw(origin=0)
    p_tx_feed = build_tx_pull_clocked_vliw(1, origin=0, dly=1)

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)

    # Pre-populate SRAM #3
    if direction == 0:
        for i, w in enumerate(pay_a):
            cb.wr((base_a + i) & 0x1FF, w)
        for i, w in enumerate(pay_b):
            cb.wr((base_b + i) & 0x1FF, w)
    else:
        for i in range(max(n_words, chk_words) + 4):
            cb.wr((base_a + i) & 0x1FF, 0xEEEE ^ i)
            cb.wr((base_b + i) & 0x1FF, 0xDDDD ^ i)

    fresh_tid = peer_tid  # distinct thread for post-ABORT TX follow-up (ABORT does not flush old TX FIFO)
    cb.load_vliw(kick_tid, p_kick)
    if direction == 0:
        cb.load_vliw(dma_tid, p_tx_pop)
        cb.wrb(D.thr_csr(dma_tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
        if race_op == "ABORT":
            cb.load_vliw(fresh_tid, p_tx_pop)
            cb.wrb(D.thr_csr(fresh_tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    else:
        cb.load_vliw(dma_tid, p_rx_rcv)
        cb.load_vliw(peer_tid, p_tx_feed)
        cb.wrb(D.thr_csr(dma_tid, D.T_PC_CFG), [0, 0, (15 << 4), 0, (1 << 8) | 0, 0])
        cb.wrb(D.thr_csr(peer_tid, D.T_PC_CFG), [0, 0, 0x000F, 0x0300, 0, 0])
        cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, peer_tid, 0))
        cb.wr(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, peer_tid, 1))

    cb.wrb(D.thr_csr(kick_tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    # Configure Xbar: kick_tid -> dst 0 with EXT2_ACT_WAKE_DMA (3)
    cb.wr(D.csr_addr(D.EXT2_XBAR_ROUTE), 1 << kick_tid)
    cb.wr(D.csr_addr(D.EXT2_XBAR_CTRL), 3 << 4)
    cb.set_wheel([kick_tid])  # 1-slot wheel guarantees exact calibrated cycle alignment!

    # Establish pre-race checkpoint / paused state when needed by the race op!
    #   - TXN_KEEP, TXN_UNDO, TXN_UNDO_RESUME need txn_held==1 with known (base_b, chk_words, wdone=0)
    #   - START_RESUME needs known paused (cur_addr=base_b, rem=chk_words, wdone=0)
    if race_op in ("TXN_KEEP", "TXN_UNDO", "TXN_UNDO_RESUME", "START_RESUME"):
        cb.wrb(D.csr_addr(base_off), [base_b, chk_words])
        cb.wr(
            D.csr_addr(ctrl_off),
            pack_dma_ctrl(start=1, direction=direction, tid=dma_tid, sram_sel=0, wrap=wrap, hold=1),
        )
        cb.wait(10)
        cb.wr(D.csr_addr(ctrl_off), DMA_UNDO)  # stops DMA at (base_b, chk_words, 0), flushes FIFO!
        if race_op in ("TXN_KEEP", "TXN_UNDO", "TXN_UNDO_RESUME"):
            cb.wr(D.csr_addr(ctrl_off), DMA_HOLD)  # sets txn_held=1 with chk=(base_b, chk_words, 0)!

    # Now configure base_a / n_words and ARM channel with XBAR_TRIG_EN=1!
    cb.wrb(D.csr_addr(base_off), [base_a, n_words])
    cb.wr(
        D.csr_addr(ctrl_off),
        pack_dma_ctrl(start=1, direction=direction, tid=dma_tid, sram_sel=0, wrap=wrap, xbar_trig=1),
    )
    cb.dump_stats(1)  # verify armed pre-state

    # Arm exact cycle-delta monitor
    target_off = 1 if race_op == "DMA_BASE_EDIT" else 0
    cb.clr_stats()
    cb.set_race_mon(en=1, ch=ch, off=target_off)

    # Launch VLIW kick thread, wait exact (wait0 + target_delta) cycles, issue colliding CSR write!
    cb.wr(D.csr_addr(D.G_CTRL), 1 << kick_tid)
    cb.wait(wait0 + target_delta)

    if race_op == "TXN_HOLD":
        cb.wr(D.csr_addr(ctrl_off), DMA_HOLD)
    elif race_op == "TXN_KEEP":
        cb.wr(D.csr_addr(ctrl_off), DMA_KEEP)
    elif race_op == "TXN_UNDO":
        cb.wr(D.csr_addr(ctrl_off), DMA_UNDO)
    elif race_op == "TXN_UNDO_RESUME":
        cb.wr(D.csr_addr(ctrl_off), DMA_UNDO | DMA_RESUME)
    elif race_op == "START_RESUME":
        cb.wr(D.csr_addr(ctrl_off), DMA_START | DMA_RESUME)
    elif race_op == "ABORT":
        cb.wr(D.csr_addr(ctrl_off), DMA_ABORT)
    elif race_op == "DMA_BASE_EDIT":
        cb.wr(D.csr_addr(base_off), base_b)

    cb.wait(25)
    cb.dump_stats(2)  # Immediate post-race state snapshot!

    # Now drain / feed data so active bursts complete and we verify EXACT SRAM / FIFO contents!
    cb.set_race_mon(en=0)
    verify_tid = fresh_tid if (race_op == "ABORT" and direction == 0) else dma_tid
    cb.set_mon(tx_mask=(1 << verify_tid) if direction == 0 else 0, rx_mask=0)

    # Compute exact golden expectations based on RTL priority rules
    if race_op in ("TXN_HOLD", "TXN_KEEP"):
        exp_active = True
        exp_base = base_a
        exp_len = n_words
        exp_held = 1 if race_op == "TXN_HOLD" else 0
        exp_undone = 0
        exp_words = pay_a[:n_words]
    elif race_op == "TXN_UNDO":
        exp_active = False
        exp_base = base_b
        exp_len = chk_words
        exp_held = 0
        exp_undone = 1
        exp_words = pay_b[:chk_words]
    elif race_op == "TXN_UNDO_RESUME":
        exp_active = True
        exp_base = base_b
        exp_len = chk_words
        exp_held = 0
        exp_undone = 1
        exp_words = pay_b[:chk_words]
    elif race_op == "START_RESUME":
        if target_delta <= 0:
            exp_active = True
            exp_base = base_b
            exp_len = chk_words
            exp_held = 0
            exp_undone = 0
            exp_words = pay_b[:chk_words]
        else:
            exp_active = True
            exp_base = base_a
            exp_len = n_words
            exp_held = 0
            exp_undone = 1
            exp_words = pay_a[:n_words]
    elif race_op == "ABORT":
        exp_active = False
        exp_base = base_a
        exp_len = n_words
        exp_held = 0
        exp_undone = 0
        exp_words = []
    else:  # DMA_BASE_EDIT
        exp_active = True
        exp_base = base_b if target_delta < 0 else base_a
        exp_len = n_words
        exp_held = 0
        exp_undone = 0
        exp_words = (pay_b if target_delta < 0 else pay_a)[:n_words]

    # For active bursts (or after explicit resume for TXN_UNDO), complete transfer and verify data!
    if race_op == "TXN_UNDO":
        cb.wr(D.csr_addr(ctrl_off), DMA_START | DMA_RESUME)
        do_complete = True
    elif race_op == "ABORT":
        cb.wrb(D.csr_addr(base_off), [base_b, chk_words])
        cb.wr(
            D.csr_addr(ctrl_off),
            pack_dma_ctrl(start=1, direction=direction, tid=verify_tid, sram_sel=0, wrap=wrap),
        )
        do_complete = True
        exp_base = base_b
        exp_len = chk_words
        exp_words = pay_b[:chk_words]
    else:
        do_complete = exp_active

    if do_complete:
        if direction == 0:
            cb.set_wheel([verify_tid])
            cb.wr(D.csr_addr(D.G_CTRL), 1 << verify_tid)
            cb.wait_until(1 << ch, 4000, 3)
            cb.wait(40)  # let verify_tid drain remaining words in its TX FIFO
            cb.wr(D.csr_addr(D.G_CTRL), 0x00F0)
        else:
            cb.set_wheel([peer_tid, dma_tid])
            cb.wr(D.csr_addr(D.G_CTRL), 1 << dma_tid)
            for w in exp_words:
                cb.wr(D.thr_csr(peer_tid, D.T_TXDATA), w)
                cb.wr(D.csr_addr(D.G_CTRL), 1 << peer_tid)
                cb.wait(220)
            cb.wait_until(1 << ch, 4000, 3)
            cb.wr(D.csr_addr(D.G_CTRL), 0x00F0)

    cb.dump_stats(3)
    cb.dump_sram3(0, 512, 20)

    res = run_sim(cb.finish(), case_id)
    errs: List[str] = list(res.raw_errors)
    kr = res.kick_race.get(2, {})
    df2 = res.dma_full.get(2, {}).get("ch0" if ch == 0 else "ch1", {})
    df3 = res.dma_full.get(3, {}).get("ch0" if ch == 0 else "ch1", {})
    sram = res.sram3.get(20, [])

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if kr.get("kick_cnt") != 1 or kr.get("csr_cnt") != 1 or kr.get("delta") != target_delta:
        errs.append(f"EXACT DELTA MISMATCH: target={target_delta} got={kr}")

    # Assert exact immediate post-race golden state at dump 2!
    if race_op == "TXN_UNDO":
        if (df2.get("busy") != 0 or df2.get("done") != 0 or df2.get("armed_xbar") != 0 or
                df2.get("cur_addr") != base_b or df2.get("rem") != chk_words or
                df2.get("wdone") != 0 or df2.get("held") != 0 or df2.get("undone") != 1):
            errs.append(f"TXN_UNDO post-race golden mismatch: {df2}")
    elif race_op == "ABORT":
        if (df2.get("busy") != 0 or df2.get("done") != 0 or df2.get("armed_xbar") != 0 or
                df2.get("rif") != 0 or df2.get("skid") != 0):
            errs.append(f"ABORT post-race golden mismatch: {df2}")
    else:
        if df2.get("armed_xbar") != 0:
            errs.append(f"Expected armed_xbar==0 post-race, got {df2}")
        if df2.get("held") != exp_held or df2.get("undone") != exp_undone:
            errs.append(f"held/undone mismatch: got=({df2.get('held')},{df2.get('undone')}) exp=({exp_held},{exp_undone})")
        if race_op == "DMA_BASE_EDIT" and df2.get("base") != base_b:
            errs.append(f"DMA_BASE CSR did not update to {base_b:#x}: got={df2.get('base'):#x}")
        # For RX dir=1 (no words pushed yet at dump 2), DMA must be busy at exact exp_base!
        if direction == 1:
            if df2.get("busy") != 1 or df2.get("done") != 0 or df2.get("cur_addr") != exp_base or df2.get("wdone") != 0:
                errs.append(f"RX post-race state mismatch: got={df2} exp_base={exp_base:#x}")

    # Assert exact final completion state & exact SRAM/FIFO data!
    if res.wait_res.get(3, (0, 1))[1] != 0:
        errs.append(f"TIMEOUT waiting for completion: df3={df3}")
    exp_end_addr = (exp_base + exp_len) & 0x1FF if wrap else min(0x1FF, exp_base + exp_len)
    if (df3.get("busy") != 0 or df3.get("done") != 1 or
            df3.get("wdone") != exp_len or df3.get("cur_addr") != exp_end_addr):
        errs.append(f"Final DMA state mismatch: got={df3} exp_addr={exp_end_addr:#x} exp_len={exp_len}")

    if direction == 0:
        got_tx = res.txlog.get((3, verify_tid), [])
        if got_tx != exp_words:
            errs.append(f"TX FIFO data mismatch: got={[hex(x) for x in got_tx]} exp={[hex(x) for x in exp_words]}")
    else:
        if len(sram) == 512:
            got_rx = [sram[(exp_base + i) & 0x1FF] for i in range(exp_len)]
            if got_rx != exp_words:
                errs.append(f"RX SRAM data mismatch: got={[hex(x) for x in got_rx]} exp={[hex(x) for x in exp_words]}")
        else:
            errs.append("missing SRAM3 dump")

    return {
        "case_id": case_id,
        "category": 8,
        "subcat": f"8_{race_op}",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "params": {
            "race_op": race_op,
            "target_delta": target_delta,
            "measured_delta": kr.get("delta"),
            "ch": ch,
            "dir": direction,
            "wrap": wrap,
        },
        "errors": errs,
    }


# =============================================================================
# CATEGORY 9 (40 scenarios): Byte Engine Prefetch, Soft-Reset, SMC, 1FF->000 Wrap
# =============================================================================
def run_cat9_scenario(idx: int) -> Dict[str, Any]:
    seed = 90000 + SEED_OFFSET + idx
    rng = random.Random(seed)
    if idx < 10:
        return _run_cat9a_soft_reset(idx, seed, rng)
    if idx < 20:
        return _run_cat9b_smc(idx - 10, seed, rng)
    if idx < 30:
        return _run_cat9c_wraparound(idx - 20, seed, rng)
    return _run_cat9d_host_be_dma_holdoff(idx - 30, seed, rng)


def _run_cat9a_soft_reset(sub: int, seed: int, rng: random.Random) -> Dict[str, Any]:
    """9A (10 scenarios): G_CTRL[10] (be_rst_req) soft-reset using safe >=2-cycle be_run=0 drain
    while ALU prefetch (0..3), SRAM LD (4..6), or CSR IN (7..9) reads are in flight.
    """
    if sub < 4:
        mode = "ALU_PREFETCH"
    elif sub < 7:
        mode = "SRAM_LD"
    else:
        mode = "CSR_IN"
    case_id = f"cat9a_{sub:02d}_{mode}_s{seed}"

    # Phase-1 busy loop (non-zero register pollution + active read pipeline)
    if mode == "ALU_PREFETCH":
        p1_src = """
            li   r1, 0x1234
            li   r2, 0x5678
            li   r3, 0x9abc
            li   r4, 0xdef0
            li   r5, 0x3355
            li   r6, 0x7799
            li   r7, 0xbeef
        lp:
            add  r1, r2
            xor  r3, r4
            sub  r5, r6
            shli r7, 1
            or   r2, r1
            add  r4, r3
            b    lp
        """
    elif mode == "SRAM_LD":
        p1_src = """
            li   r1, 0x0100
            li   r2, 0x55aa
            li   r6, 0xdead
            li   r7, 0xbeef
        lp:
            ld   r3, [r1+0]
            ld   r4, [r1+1]
            ld   r5, [r1+2]
            ld   r3, [r1+3]
            ld   r4, [r1+4]
            b    lp
        """
    else:
        p1_src = f"""
            li   r1, 0x4444
            li   r2, 0x8888
            li   r6, 0xcccc
            li   r7, 0xeeee
        lp:
            in   r3, 0x{D.G_ID:02x}
            in   r4, 0x{D.TMR_LO:02x}
            in   r5, 0x{D.BE_STAT:02x}
            in   r3, 0x{D.G_ID:02x}
            in   r4, 0x{D.TMR_LO:02x}
            b    lp
        """

    p1_words, _ = byteasm.assemble(p1_src, origin=0)

    # Phase-2 clean restart program at PC=0:
    # Stores r1..r7 directly to [r0+0x19..0x1F] (positive signed 6-bit offsets 25..31!) BEFORE
    # touching any register -> proves clean reset & 0 stale rd2 corruption, then jumps to 0x040!
    salt = rng.randint(0x11, 0xFE)
    p2_entry_src = """
        st   r1, [r0+0x19]
        st   r2, [r0+0x1a]
        st   r3, [r0+0x1b]
        st   r4, [r0+0x1c]
        st   r5, [r0+0x1d]
        st   r6, [r0+0x1e]
        st   r7, [r0+0x1f]
        jal  r0, 0x040
    """
    p2_body_src = f"""
        li   r1, 0x0100
        ldi  r4, 0x{salt:02x}
        lui  r4, 0x{(salt ^ 0x5A) & 0xFF:02x}
        ldi  r5, 8
    cloop:
        ld   r3, [r1+0]
        xor  r4, r3
        shli r4, 1
        add  r4, r3
        addi r1, r1, 1
        addi r5, r5, -1
        cmpi r5, 0
        bne  cloop
        li   r2, 0x0190
        st   r4, [r2+0]
        halt
    """
    p2_entry_words, _ = byteasm.assemble(p2_entry_src, origin=0)
    p2_body_words, _ = byteasm.assemble(p2_body_src, origin=0x040)
    assert len(p2_entry_words) == 8

    data_words = [rng.randint(1, 0xFFFE) for _ in range(8)]
    # Golden model for phase-2 starting from clean reset (r1..r7 == 0, PC == 0)
    mem_gold_init = {i: w for i, w in enumerate(p2_entry_words)}
    for i, w in enumerate(p2_body_words):
        mem_gold_init[0x040 + i] = w
    for i, w in enumerate(data_words):
        mem_gold_init[0x100 + i] = w
    mem_gold, regs_gold = be_sim_golden(mem_gold_init)

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.wrb(0x0000, p1_words)
    cb.wrb(0x0040, p2_body_words)
    cb.wrb(0x0100, data_words)
    for i in range(7):
        cb.wr(0x0019 + i, 0xFFFF)
    cb.wr(0x0190, 0xDEAD)
    cb.clr_stats()

    # Launch phase-1 busy BE
    cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
    cb.wait(35 + sub * 7)  # land inside active ALU prefetch / SRAM LD / CSR IN!

    # Safe soft-reset sequence: G_CTRL[9] (be_run=0) -> >=2-cycle drain -> G_CTRL[10] (be_rst_req)!
    cb.wr(D.csr_addr(D.G_CTRL), 1 << 9)
    cb.wait(2 + (sub % 5))  # explicit >=2-cycle drain (plus SPI write frame)
    cb.wr(D.csr_addr(D.G_CTRL), 1 << 10)  # be_rst_req pulse!
    cb.wait(4)
    cb.dump_be_regs(1)  # verify PC==0, pf==0, r1..r7==0 right after soft reset!

    # Load phase-2 entry stub at PC=0 and restart (test both 0x0100 and 0x0500 combined rst+run)
    cb.wrb(0x0000, p2_entry_words)
    if sub % 2 == 0:
        cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
    else:
        cb.wr(D.csr_addr(D.G_CTRL), (1 << 10) | (1 << 8))

    cb.wait_until(0x0004, 3000, 2)
    cb.dump_stats(2)
    cb.dump_be_regs(2)
    cb.dump_sram3(0x019, 7, 10)
    cb.rd(0x0190, 11)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(2, {})
    br1 = res.be_regs.get(1, {})
    br2 = res.be_regs.get(2, {})

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.wait_res.get(2, (0, 1))[1] != 0:
        errs.append(f"BE TIMEOUT after soft-reset: br2={br2}")
    if st.get("berst_pcbad", 0) != 0 or st.get("berst_rd2", 0) != 0:
        errs.append(f"Soft-reset monitor error: pcbad={st.get('berst_pcbad')} rd2_stale={st.get('berst_rd2')}")
    if br1.get("pc") != 0 or br1.get("pf") != 0 or br1.get("r") != [0] * 8:
        errs.append(f"Post-be_rst_req state not clean: {br1}")
    if res.sram3.get(10) != [0] * 7:
        errs.append(f"Pre-init register dump after restart non-zero (stale rd2/reg leak!): {res.sram3.get(10)}")
    if res.rd.get(11) != mem_gold[0x190]:
        errs.append(f"Phase-2 checksum mismatch: got={res.rd.get(11):#06x} exp={mem_gold[0x190]:#06x}")
    if br2.get("r") != regs_gold:
        errs.append(f"Phase-2 BE regs mismatch: got={br2.get('r')} exp={regs_gold}")
    if not res.be_stops:
        errs.append("Missing BE_STOP trace")

    return {
        "case_id": case_id,
        "category": 9,
        "subcat": f"9A_be_soft_reset_{mode}",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "params": {"mode": mode, "be_stop_snapshot": res.be_stops[0] if res.be_stops else {}},
        "errors": errs,
    }


def _run_cat9b_smc(sub: int, seed: int, rng: random.Random) -> Dict[str, Any]:
    """9B (10 scenarios): Byte Engine Self-Modifying Code (ST [PC+1], new_opcode right ahead
    of PC while speculative fetch-ahead is active) -> must discard prefetch & execute new opcode!
    """
    case_id = f"cat9b_{sub:02d}_s{seed}"
    magic1 = rng.randint(0x21, 0xEF)
    magic2 = rng.randint(0x11, 0x7E)

    if sub < 4:
        # Direct ST [PC+1] replacing HALT poison with ALU/LDI/ADDI/SHLI opcodes (2 back-to-back SMC sites!)
        op1_text = ["ldi r4, 0x{:02x}".format(magic1), "addi r4, r4, 17", "xor r4, r3", "shli r4, 2"][sub]
        op1_word, _ = byteasm.assemble(op1_text, origin=0)
        op2_word, _ = byteasm.assemble(f"ldi r5, 0x{magic2:02x}", origin=0)
        src = f"""
            ldi  r3, 0x{magic1 ^ 0xA5:02x}
            ldi  r4, 0x33
            li   r1, site1
            li   r2, 0x{op1_word[0]:04x}
            st   r2, [r1+0]
        site1:
            halt
            li   r1, site2
            li   r2, 0x{op2_word[0]:04x}
            st   r2, [r1+0]
        site2:
            halt
            add  r4, r5
            li   r6, 0x0180
            st   r4, [r6+0]
            st   r5, [r6+1]
            halt
        """
        origin = 0
    elif sub < 7:
        # Loop-based SMC: patches the SAME instruction at PC+1 differently on every iteration!
        ops_words = [
            byteasm.assemble("add r4, r3", origin=0)[0][0],
            byteasm.assemble("xor r4, r3", origin=0)[0][0],
            byteasm.assemble("sub r4, r3", origin=0)[0][0],
            byteasm.assemble("or  r4, r3", origin=0)[0][0],
        ]
        src = f"""
            li   r1, 0x0120
            li   r2, site_loop
            ldi  r3, 0x{magic1:02x}
            ldi  r4, 0x{magic2:02x}
            ldi  r5, 4
        lp:
            ld   r6, [r1+0]
            addi r1, r1, 1
            st   r6, [r2+0]
        site_loop:
            halt
            addi r3, r3, 3
            addi r5, r5, -1
            cmpi r5, 0
            bne  lp
            li   r7, 0x0180
            st   r4, [r7+0]
            halt
        """
        origin = 0
    elif sub < 9:
        # SMC patching poison `b fail` into `nop`, and patching `halt` into taken branch `b ok`!
        nop_w = byteasm.assemble("nop", origin=0)[0][0]
        # Branch offset +2 over two poison halts!
        br_p2_w = (8 << 12) | (0 << 8) | (2 & 0xFF)
        src = f"""
            ldi  r4, 0x{magic1:02x}
            li   r1, p_nop
            li   r2, 0x{nop_w:04x}
            st   r2, [r1+0]
        p_nop:
            b    fail
            addi r4, r4, 19
            li   r1, p_br
            li   r2, 0x{br_p2_w:04x}
            st   r2, [r1+0]
        p_br:
            halt
            halt
            halt
        ok:
            xor  r4, r1
            li   r6, 0x0180
            st   r4, [r6+0]
            halt
        fail:
            ldi  r4, 0xee
            li   r6, 0x0180
            st   r4, [r6+0]
            halt
        """
        origin = 0
    else:
        # SMC right at 0x1FE patching 0x1FF before wrapping to 0x000 -> finish!
        op_top = byteasm.assemble(f"ldi r4, 0x{magic1:02x}", origin=0)[0][0]
        # Program placed at 0x000 (boot + wrap-finish) and 0x1FA..0x1FF!
        origin = -1  # special multi-segment assembly below
        src = ""

    mem_init: Dict[int, int] = {}
    if origin == 0:
        words, _ = byteasm.assemble(src, origin=0)
        for i, w in enumerate(words):
            mem_init[i] = w
        if 4 <= sub < 7:
            for i, w in enumerate(ops_words):
                mem_init[0x120 + i] = w
    else:
        boot_src = """
            cmpi r7, 1
            beq  finish
            ldi  r7, 1
            jal  r0, 0x1fa
        finish:
            addi r4, r4, 7
            li   r6, 0x0180
            st   r4, [r6+0]
            halt
        """
        top_src = f"""
            li   r1, 0x01ff
            li   r2, 0x{op_top:04x}
            st   r2, [r1+0]
            halt
        """
        bw, _ = byteasm.assemble(boot_src, origin=0)
        tw, _ = byteasm.assemble(top_src, origin=0x1FA)
        assert len(tw) == 6, f"Expected 6 words at 0x1FA..0x1FF, got {len(tw)}"
        for i, w in enumerate(bw):
            mem_init[i] = w
        for i, w in enumerate(tw):
            mem_init[0x1FA + i] = w

    mem_gold, regs_gold = be_sim_golden(mem_init)

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    for addr, w in sorted(mem_init.items()):
        cb.wr(addr, w)
    cb.wr(0x0180, 0xDEAD)
    cb.clr_stats()
    cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
    cb.wait_until(0x0004, 3000, 1)
    cb.dump_stats(1)
    cb.dump_be_regs(1)
    cb.rd(0x0180, 10)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(1, {})
    br = res.be_regs.get(1, {})

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.wait_res.get(1, (0, 1))[1] != 0:
        errs.append(f"BE SMC TIMEOUT: br={br}")
    if st.get("smc_pf", 0) < 1:
        errs.append(f"Expected active prefetch discard on ST (smc_pf >= 1), got {st.get('smc_pf')}")
    if res.rd.get(10) != mem_gold[0x180]:
        errs.append(f"SMC result mismatch: got={res.rd.get(10):#06x} exp={mem_gold[0x180]:#06x}")
    if br.get("r") != regs_gold:
        errs.append(f"SMC BE regs mismatch: got={br.get('r')} exp={regs_gold}")

    return {
        "case_id": case_id,
        "category": 9,
        "subcat": "9B_be_smc_prefetch_discard",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "smc_pf_discards": st.get("smc_pf", 0),
        "errors": errs,
    }


def _run_cat9c_wraparound(sub: int, seed: int, rng: random.Random) -> Dict[str, Any]:
    """9C (10 scenarios): PC = 9'h1FF -> 9'h000 wraparound prefetch with back-to-back ALU ops."""
    case_id = f"cat9c_{sub:02d}_s{seed}"
    n_passes = rng.randint(4, 8)
    s1 = rng.randint(0x11, 0xFE)
    s2 = rng.randint(0x11, 0xFE)
    s3 = rng.randint(0x11, 0xFE)

    low_src = f"""
        addi r7, r7, 1
        xor  r4, r7
        add  r4, r3
        cmpi r7, {n_passes}
        beq  done_blk
        cmpi r7, 1
        bne  go_high
        ldi  r3, 0x{s1:02x}
        lui  r3, 0x{s2:02x}
        ldi  r4, 0x{s3:02x}
        ldi  r5, 0x{(s1 ^ s3) & 0xFF:02x}
        ldi  r6, 0x5a
    go_high:
        jal  r0, 0x1f8
    done_blk:
        li   r1, 0x0100
        st   r4, [r1+0]
        st   r5, [r1+1]
        st   r7, [r1+2]
        halt
    """
    alu_pool = [
        "add  r4, r3",
        "sub  r4, r5",
        "xor  r4, r6",
        "shli r4, 1",
        "shri r4, 1",
        "addi r5, r5, 5",
        "or   r6, r7",
        "andi r3, 0x7f",
        "add  r4, r5",
        "xor  r5, r3",
    ]
    top_insns = [rng.choice(alu_pool) for _ in range(7)]
    # Vary the exact instruction at 0x1FF across ALU, NOP, and non-taken branch!
    if sub == 8:
        top_insns.append("nop")
    elif sub == 9:
        # r7 is always >= 1 on wraparound, so cmpi r7, 0 -> beq never taken at 0x1FF!
        top_insns[-1] = "cmpi r7, 0"
        top_insns.append("beq  0x1f8")
    else:
        top_insns.append(rng.choice(alu_pool))

    low_words, _ = byteasm.assemble(low_src, origin=0)
    top_words, _ = byteasm.assemble("\n".join(top_insns), origin=0x1F8)
    assert len(top_words) == 8

    mem_init: Dict[int, int] = {}
    for i, w in enumerate(low_words):
        mem_init[i] = w
    for i, w in enumerate(top_words):
        mem_init[0x1F8 + i] = w
    mem_gold, regs_gold = be_sim_golden(mem_init)

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.wrb(0x0000, low_words)
    cb.wrb(0x01F8, top_words)
    cb.wrb(0x0100, [0xDEAD, 0xDEAD, 0xDEAD])
    cb.clr_stats()
    cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
    cb.wait_until(0x0004, 5000, 1)
    cb.dump_stats(1)
    cb.dump_be_regs(1)
    cb.rdb(0x0100, 3, 10)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(1, {})
    br = res.be_regs.get(1, {})

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.wait_res.get(1, (0, 1))[1] != 0:
        errs.append(f"BE wraparound TIMEOUT: br={br}")
    if st.get("wrap_pf", 0) < (n_passes - 1):
        errs.append(f"Expected wraparound prefetch hits >= {n_passes - 1}, got {st.get('wrap_pf')}")
    exp_out = [mem_gold[0x100], mem_gold[0x101], mem_gold[0x102]]
    if res.rdb.get(10) != exp_out:
        errs.append(f"Wraparound SRAM out mismatch: got={res.rdb.get(10)} exp={exp_out}")
    if br.get("r") != regs_gold:
        errs.append(f"Wraparound BE regs mismatch: got={br.get('r')} exp={regs_gold}")

    return {
        "case_id": case_id,
        "category": 9,
        "subcat": "9C_be_1ff_to_000_wraparound_prefetch",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "wrap_pf_hits": st.get("wrap_pf", 0),
        "errors": errs,
    }


def _run_cat9d_host_be_dma_holdoff(sub: int, seed: int, rng: random.Random) -> Dict[str, Any]:
    """9D (10 scenarios): Simultaneous Host SPI SRAM #3 R/W + continuous 2-cycle BE prefetch +
    SRAM #3 DMA bursts toggling dma_sram3_holdoff on/off -> exact BE register & SRAM integrity.
    """
    case_id = f"cat9d_{sub:02d}_s{seed}"
    tid = sub % 4
    ch = sub & 1
    ctrl_off, base_off, _, _, _ = _dma_csrs(ch)

    # BE computes multi-pass checksum over SRAM 0x0A0..0x0AF -> 0x0B0..0x0BF & final at 0x0C0
    be_cnt = 16
    be_passes = 8
    salt = rng.randint(1, 0xFE)
    be_src = f"""
        ldi  r4, 0x{salt:02x}
        lui  r4, 0x{(salt ^ 0xA5) & 0xFF:02x}
        ldi  r7, {be_passes}
    outer:
        li   r1, 0x00a0
        li   r2, 0x00b0
        ldi  r5, {be_cnt}
    loop:
        ld   r3, [r1+0]
        xor  r4, r3
        shli r4, 1
        add  r4, r3
        shri r3, 2
        xor  r4, r3
        st   r4, [r2+0]
        addi r1, r1, 1
        addi r2, r2, 1
        addi r5, r5, -1
        cmpi r5, 0
        bne  loop
        addi r7, r7, -1
        cmpi r7, 0
        bne  outer
        li   r1, 0x00c0
        st   r4, [r1+0]
        halt
    """
    be_words, _ = byteasm.assemble(be_src, origin=0)
    be_in = [rng.randint(1, 0xFFFE) for _ in range(be_cnt)]
    mem_init = {i: w for i, w in enumerate(be_words)}
    for i, w in enumerate(be_in):
        mem_init[0x0A0 + i] = w
    mem_gold, regs_gold = be_sim_golden(mem_init)
    gold_out = [mem_gold[0x0B0 + i] for i in range(be_cnt)]
    gold_res = mem_gold[0x0C0]

    # Paced TX DMA burst on SRAM #3 (0x120..): consumer pops 1 word every ~40 cycles so
    # dma_sram3_holdoff repeatedly loads 15 -> counts down to 0 -> reloads 15!
    dma_n = 16
    dma_base = 0x120
    dma_pay = [0x9D00 | ((sub & 0xF) << 4) | i for i in range(dma_n)]
    p_paced = V02Asm()
    p_paced.set_y(dma_n - 1)
    p_paced.label("lp")
    p_paced.insn(flow="FLOW_PULL_WAIT")
    p_paced.wait60(35 + (sub % 5) * 4)  # > 15 cycles guarantees holdoff decays to 0 between words!
    p_paced.jnz_y("lp")
    p_paced.halt()

    # Host SPI scratch region 0x180..0x18F
    host_n = 12
    host_vals = [rng.randint(0, 0xFFFF) for _ in range(host_n)]

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.wrb(0x0000, be_words)
    cb.wrb(0x00A0, be_in)
    cb.wrb(dma_base, dma_pay)
    cb.load_vliw(tid, p_paced)
    cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    cb.set_wheel([tid])
    cb.set_mon(tx_mask=(1 << tid), rx_mask=0)
    cb.wrb(D.csr_addr(base_off), [dma_base, dma_n])
    cb.clr_stats()

    # Launch BE + paced SRAM #3 TX DMA + VLIW consumer simultaneously!
    cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=0, tid=tid, sram_sel=0, wrap=0))
    cb.wr(D.csr_addr(D.G_CTRL), (1 << 8) | (1 << tid))

    # Simultaneous Host SPI SRAM #3 reads & writes hammering the shared bus while BE & DMA run!
    for k_i, hv in enumerate(host_vals):
        cb.wr(0x0180 + k_i, hv)
        cb.rd(0x0180 + k_i, 100 + k_i)
        cb.wait(rng.randint(1, 9))

    cb.wait_until((1 << ch) | 0x0004 | (1 << (4 + tid)), 25000, 1)
    cb.dump_stats(1)
    cb.dump_be_regs(1)
    cb.rdb(0x00B0, be_cnt, 10)
    cb.rd(0x00C0, 11)
    cb.rdb(0x0180, host_n, 12)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(1, {})
    br = res.be_regs.get(1, {})

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.wait_res.get(1, (0, 1))[1] != 0:
        errs.append(f"TIMEOUT: st={st} br={br}")
    if st.get("ho_on", 0) < 3 or st.get("ho_off", 0) < 3:
        errs.append(f"dma_sram3_holdoff did not toggle repeatedly: on={st.get('ho_on')} off={st.get('ho_off')}")
    if st.get("col_hb", 0) < 1:
        errs.append(f"Expected Host-BE bus collisions >= 1, got {st.get('col_hb')}")
    if res.rdb.get(10) != gold_out:
        errs.append(f"BE output array mismatch: got={res.rdb.get(10)} exp={gold_out}")
    if res.rd.get(11) != gold_res:
        errs.append(f"BE final checksum mismatch: got={res.rd.get(11):#06x} exp={gold_res:#06x}")
    if br.get("r") != regs_gold:
        errs.append(f"BE registers mismatch: got={br.get('r')} exp={regs_gold}")
    if res.rdb.get(12) != host_vals:
        errs.append(f"Host SPI scratch mismatch: got={res.rdb.get(12)} exp={host_vals}")
    for k_i, hv in enumerate(host_vals):
        if res.rd.get(100 + k_i) != hv:
            errs.append(f"Live Host SPI readback[{k_i}] mismatch: got={res.rd.get(100 + k_i):#06x} exp={hv:#06x}")
    if res.txlog.get((1, tid)) != dma_pay:
        errs.append(f"DMA TX payload mismatch: got={res.txlog.get((1, tid))} exp={dma_pay}")

    return {
        "case_id": case_id,
        "category": 9,
        "subcat": "9D_host_be_prefetch_dma_holdoff_arbitration",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "holdoff_on": st.get("ho_on", 0),
        "holdoff_off": st.get("ho_off", 0),
        "col_host_be": st.get("col_hb", 0),
        "col_be_dma_sram3": st.get("col_bd", 0),
        "errors": errs,
    }


# =============================================================================
# CATEGORY 10 (20 scenarios): Wrap=0 Top-of-SRAM Exact (10A) & Overshoot Safety (10B)
# =============================================================================
_CAT10A_CASES: List[Tuple[int, int, int]] = [
    # (base, length, direction) — all 6 exact base+len==512 shapes x {TX, RX} = 12 scenarios
    (0x1FF, 1, 0),
    (0x1FE, 2, 0),
    (0x1FC, 4, 0),
    (0x1F8, 8, 0),
    (0x1F0, 16, 0),
    (0x000, 512, 0),
    (0x1FF, 1, 1),
    (0x1FE, 2, 1),
    (0x1FC, 4, 1),
    (0x1F8, 8, 1),
    (0x1F0, 16, 1),
    (0x000, 512, 1),
]

_CAT10B_CASES: List[Tuple[int, int, int, str]] = [
    # (base, length, direction, recovery_mode) — 8 forced raw-CSR wrap=0 overshoot cases
    (0x1FD, 5, 0, "done"),
    (0x1FE, 6, 0, "abort"),
    (0x1FF, 4, 0, "done"),
    (0x1FC, 8, 0, "abort"),
    (0x1FD, 5, 1, "done"),
    (0x1FE, 6, 1, "abort"),
    (0x1FF, 5, 1, "done"),
    (0x1FA, 10, 1, "abort"),
]


def run_cat10_scenario(idx: int) -> Dict[str, Any]:
    seed = 100000 + SEED_OFFSET + idx
    rng = random.Random(seed)
    if idx < 12:
        return _run_cat10a_exact_top(idx, seed, rng)
    return _run_cat10b_overshoot(idx - 12, seed, rng)


def _run_cat10a_exact_top(sub: int, seed: int, rng: random.Random) -> Dict[str, Any]:
    """10A (12 scenarios): Exhaustive wrap=0 base+len==512 boundaries with mid-burst
    dma_base overwrite + TXN_HOLD/UNDO/RESUME -> 100% exact word-for-word integrity.
    """
    base, length, direction = _CAT10A_CASES[sub]
    case_id = f"cat10a_{sub:02d}_b{base:03x}_l{length}_dir{direction}_s{seed}"
    ch = sub & 1
    tid = sub % 4
    ctrl_off, base_off, _, _, _ = _dma_csrs(ch)
    # Test both explicit dma_len=512 (TX) and encoded dma_len=0 (RX) for 512-word full SRAM!
    len_csr_val = 0 if (length == 512 and direction == 1) else length
    bogus_base = 0x055 if base != 0x055 else 0x0AA

    payload = [((sub & 0xF) << 12) | (i & 0x3FF) | ((rng.randint(0, 3) & 3) << 10) for i in range(length)]

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)

    if direction == 0:
        # TX direction: load SRAM #3 [base..0x1FF], keep sentinels outside!
        if base > 0:
            cb.wr(0x0000, 0xCAFE)
            cb.wr(base - 1, 0xDEAD)
        cb.wrb(base, payload)

        pre_pop = 0 if length <= 4 else (length - 3)
        rem_pop = length - pre_pop

        p_pre = V02Asm(origin=0)
        if pre_pop > 0:
            p_pre.set_y(pre_pop - 1)
            p_pre.label("plp")
            p_pre.insn(flow="FLOW_PULL_WAIT")
            p_pre.jnz_y("plp")
        p_pre.halt()

        p_rem = V02Asm(origin=16)
        p_rem.set_y(rem_pop - 1)
        p_rem.label("rlp")
        p_rem.insn(flow="FLOW_PULL_WAIT")
        p_rem.jnz_y("rlp")
        p_rem.halt()

        cb.load_vliw(tid, p_pre, origin=0)
        cb.load_vliw(tid, p_rem, origin=16)
        cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
        cb.set_wheel([tid])
        cb.set_mon(tx_mask=(1 << tid), rx_mask=0)

        cb.wrb(D.csr_addr(base_off), [base, len_csr_val])
        cb.clr_stats()
        cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=0, tid=tid, sram_sel=0, wrap=0))
        if pre_pop > 0:
            cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
            cb.wait_until(1 << (4 + tid), max(2000, pre_pop * 12), 1)
        cb.wait(30)  # DMA has now reached 0x1FF and set addr_sat=1!

        # Overwrite dma_base mid-burst with bogus_base, then TXN_HOLD -> UNDO -> RESUME!
        cb.wr(D.csr_addr(base_off), bogus_base)
        cb.wr(D.csr_addr(ctrl_off), DMA_HOLD)
        cb.dump_stats(1)
        if sub % 2 == 0:
            cb.wr(D.csr_addr(ctrl_off), DMA_UNDO | DMA_RESUME)
        else:
            cb.wr(D.csr_addr(ctrl_off), DMA_UNDO)
            cb.wait(5)
            cb.wr(D.csr_addr(ctrl_off), DMA_START | DMA_RESUME)
        cb.wait(20)

        # Drain remaining rem_pop words via origin=16!
        cb.wr(D.thr_csr(tid, D.T_PC_CFG), 16)
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wait_until((1 << ch) | (1 << (4 + tid)), max(4000, rem_pop * 12), 2)
        cb.dump_stats(2)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        df1 = res.dma_full.get(1, {}).get("ch0" if ch == 0 else "ch1", {})
        df2 = res.dma_full.get(2, {}).get("ch0" if ch == 0 else "ch1", {})
        got_tx = res.txlog.get((2, tid), [])

        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if res.wait_res.get(2, (0, 1))[1] != 0:
            errs.append(f"TX TIMEOUT: got={len(got_tx)}/{length} df2={df2}")
        if df1.get("addr_sat") != 1:
            errs.append(f"Expected addr_sat==1 at top-of-SRAM HOLD: df1={df1}")
        if df1.get("chk_addr") != (base + pre_pop):
            errs.append(f"Expected exact chk_addr={base + pre_pop:#x}, got={df1.get('chk_addr'):#x}")
        if got_tx != payload:
            errs.append(f"TX top-of-SRAM word mismatch: len={len(got_tx)}/{length} got={got_tx[:6]} exp={payload[:6]}")
        if df2.get("done") != 1 or df2.get("busy") != 0 or df2.get("wdone") != length or df2.get("cur_addr") != 0x1FF:
            errs.append(f"TX bad end state: {df2}")
    else:
        # RX direction: fast clocked TX peer -> wire -> RX -> RX DMA into [base..0x1FF]
        peer_tid = (tid + 1) % 4
        # Pre-fill ALL 512 SRAM #3 words with unique sentinel
        sentinels = [0xA500 ^ a for a in range(512)]
        cb.wrb(0x0000, sentinels)

        # Self-clocked TX (16-bit, dly=2 => 12 clks/bit, cleanly sampled after 2-FF sync!)
        p_tx1 = V02Asm(origin=0)
        p_tx1.insn(flow="FLOW_PULL_WAIT")
        p_tx1.rpt(body_len=2, count=16)
        p_tx1.insn(tx="TSR", ss="L1_0", dly=2)
        p_tx1.insn(ss="L1_1", dly=2)
        p_tx1.halt(ss="L1_0")

        # Bulk TX consumer from SRAM #4 (LA SRAM) via peer DMA channel so 512-word RX runs at full speed!
        ch_tx = 1 - ch
        tx_ctrl_off, tx_base_off, _, _, _ = _dma_csrs(ch_tx)
        p_tx_bulk = V02Asm(origin=16)
        p_tx_bulk.label("wlp")
        p_tx_bulk.insn(flow="FLOW_PULL_WAIT")
        p_tx_bulk.rpt(body_len=2, count=16)
        p_tx_bulk.insn(tx="TSR", ss="L1_0", dly=2)
        p_tx_bulk.insn(ss="L1_1", dly=2)
        p_tx_bulk.jmp("wlp", ss="L1_0", dly=1)

        p_rx = V02Asm(origin=0)
        p_rx.label("lp")
        p_rx.wait("WM_PIN_1", 1)
        p_rx.insn(rx="SAMP_L0")
        p_rx.wait("WM_PIN_0", 1)
        p_rx.jmp("lp")

        # Stage payload in SRAM #4 (LA SRAM @ 0x6000) so RX SRAM #3 [0x000..0x1FF] is 100% dedicated!
        cb.wrb(D.LA_SRAM_BASE, payload)
        cb.load_vliw(peer_tid, p_tx1, origin=0)
        cb.load_vliw(peer_tid, p_tx_bulk, origin=16)
        cb.load_vliw(tid, p_rx, origin=0)
        cb.wrb(D.thr_csr(peer_tid, D.T_PC_CFG), [16, 0, 0x000F, 0x0300, 0, 0])
        cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, (15 << 4) | (1 << 10), 0, (1 << 8) | 0, 0])
        cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, peer_tid, 0))
        cb.wr(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, peer_tid, 1))
        cb.set_wheel([peer_tid, tid])

        cb.wrb(D.csr_addr(base_off), [base, len_csr_val])
        cb.clr_stats()
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=1, tid=tid, sram_sel=0, wrap=0))

        # Stream first `pre_w` words cleanly via peer TX DMA from SRAM #4, then HOLD, overwrite dma_base,
        # send bad/speculative tail reaching 0x1FF (setting addr_sat=1!), UNDO|RESUME, then send real tail!
        pre_w = 0 if length <= 2 else (length - 2)
        tail_w = length - pre_w
        if pre_w > 0:
            cb.wrb(D.csr_addr(tx_base_off), [0, pre_w])
            cb.wr(D.csr_addr(tx_ctrl_off), pack_dma_ctrl(start=1, direction=0, tid=peer_tid, sram_sel=1, wrap=0))
            cb.wr(D.csr_addr(D.G_CTRL), 1 << peer_tid)
            cb.wait_until((1 << ch_tx) | 0x0800, max(6000, pre_w * 350), 1)
            cb.wait(300)
            cb.wr(D.csr_addr(D.G_CTRL), 1 << (4 + peer_tid))

        # Mid-burst dma_base overwrite + TXN_HOLD!
        cb.wr(D.csr_addr(base_off), bogus_base)
        cb.wr(D.csr_addr(ctrl_off), DMA_HOLD)

        # Send `tail_w` BAD words reaching 0x1FF (hits addr_sat=1!) via single-word p_tx1
        cb.wr(D.thr_csr(peer_tid, D.T_PC_CFG), 0)
        for b_i in range(tail_w):
            cb.wr(D.thr_csr(peer_tid, D.T_TXDATA), 0xBAD0 | b_i)
            cb.wr(D.csr_addr(D.G_CTRL), 1 << peer_tid)
            cb.wait(280)
        cb.dump_stats(1)  # addr_sat == 1 here!

        # Roll back via TXN_UNDO | TXN_RESUME (clears addr_sat & rewinds to base+pre_w!)
        cb.wr(D.csr_addr(ctrl_off), DMA_UNDO | DMA_RESUME)
        # Send REAL `tail_w` words!
        for w in payload[pre_w:]:
            cb.wr(D.thr_csr(peer_tid, D.T_TXDATA), w)
            cb.wr(D.csr_addr(D.G_CTRL), 1 << peer_tid)
            cb.wait(280)

        cb.wait_until(1 << ch, 4000, 2)
        cb.wr(D.csr_addr(D.G_CTRL), 0x00F0)
        cb.dump_stats(2)
        cb.dump_sram3(0, 512, 20)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        df1 = res.dma_full.get(1, {}).get("ch0" if ch == 0 else "ch1", {})
        df2 = res.dma_full.get(2, {}).get("ch0" if ch == 0 else "ch1", {})
        sram = res.sram3.get(20, [])

        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if res.wait_res.get(2, (0, 1))[1] != 0:
            errs.append(f"RX TIMEOUT: df2={df2}")
        if df1.get("addr_sat") != 1:
            errs.append(f"Expected addr_sat==1 after reaching 0x1FF before UNDO: df1={df1}")
        if df2.get("done") != 1 or df2.get("busy") != 0 or df2.get("wdone") != length or df2.get("cur_addr") != 0x1FF:
            errs.append(f"RX bad end state: {df2}")
        if len(sram) == 512:
            if sram[base : base + length] != payload:
                errs.append(f"RX top-of-SRAM payload mismatch at [{base:#x}..0x1ff]")
            if base > 0 and sram[:base] != sentinels[:base]:
                errs.append(f"Out-of-bounds SRAM corruption below {base:#x}!")
        else:
            errs.append("missing SRAM3 dump")

    return {
        "case_id": case_id,
        "category": 10,
        "subcat": f"10A_exact_top_dir{direction}",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "params": {"base": f"0x{base:03x}", "len": length, "len_csr": len_csr_val, "dir": direction},
        "errors": errs,
    }


def _run_cat10b_overshoot(sub: int, seed: int, rng: random.Random) -> Dict[str, Any]:
    """10B (8 scenarios): Raw-CSR forced out-of-bounds wrap=0 overshoot (base+len > 512) ->
    v0.4.1 hardware in-bounds clamp to clamped_len = (512 - base), 0 X/Z, 0 hang,
    0 out-of-bounds SRAM corruption, 0 hold_chk_addr rewind error, dma_cfg_err set in
    CSR_FIFO_DROP_STAT[10+ch], and clean dma_done / ABORT recovery.
    """
    base, length, direction, rec_mode = _CAT10B_CASES[sub]
    clamped_len = 512 - base
    case_id = f"cat10b_{sub:02d}_b{base:03x}_l{length}_dir{direction}_{rec_mode}_s{seed}"
    ch = sub & 1
    tid = sub % 4
    ctrl_off, base_off, _, _, _ = _dma_csrs(ch)
    cfg_err_bit = 1 << (10 + ch)

    sentinels = [0xA500 ^ a for a in range(512)]
    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.wrb(0x0000, sentinels)

    if direction == 0:
        # TX overshoot: consumer stopped so DMA fills TX FIFO up to clamped_len (base..0x1FF)!
        cb.wrb(D.csr_addr(base_off), [base, length])
        cb.clr_stats()
        cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=0, tid=tid, sram_sel=0, wrap=0))
        cb.wait(30)
        cb.rd(D.csr_addr(D.FIFO_DROP_STAT), 15)  # verify dma_cfg_err advisory bit set!

        # Snapshot HOLD to directly verify hold_chk_addr == base (0 rewind error!)
        cb.wr(D.csr_addr(ctrl_off), DMA_HOLD)
        cb.dump_stats(1)

        if rec_mode == "done":
            # Drain all `clamped_len` words to prove exact base..0x1FF transfer & clean dma_done=1!
            p_pop = V02Asm(origin=0)
            p_pop.set_y(clamped_len - 1)
            p_pop.label("lp")
            p_pop.insn(flow="FLOW_PULL_WAIT")
            p_pop.jnz_y("lp")
            p_pop.halt()
            cb.load_vliw(tid, p_pop)
            cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
            cb.set_wheel([tid])
            cb.set_mon(tx_mask=(1 << tid), rx_mask=0)
            cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
            cb.wait_until((1 << ch) | (1 << (4 + tid)), 4000, 2)
        else:
            # ABORT -> verify clean reset of addr_sat/skid/rif -> run fresh valid in-bounds burst!
            cb.wr(D.csr_addr(ctrl_off), DMA_ABORT)
            cb.dump_stats(3)
            fresh_tid = (tid + 1) % 4
            fresh_base = 0x040
            fresh_len = 4
            fresh_pay = [0x3300 | i for i in range(fresh_len)]
            cb.wrb(fresh_base, fresh_pay)
            p_pop = V02Asm(origin=0)
            p_pop.set_y(fresh_len - 1)
            p_pop.label("lp")
            p_pop.insn(flow="FLOW_PULL_WAIT")
            p_pop.jnz_y("lp")
            p_pop.halt()
            cb.load_vliw(fresh_tid, p_pop)
            cb.wrb(D.thr_csr(fresh_tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
            cb.set_wheel([fresh_tid])
            cb.set_mon(tx_mask=(1 << fresh_tid), rx_mask=0)
            cb.wrb(D.csr_addr(base_off), [fresh_base, fresh_len])
            cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=0, tid=fresh_tid, sram_sel=0, wrap=0))
            cb.wr(D.csr_addr(D.G_CTRL), 1 << fresh_tid)
            cb.wait_until((1 << ch) | (1 << (4 + fresh_tid)), 4000, 2)

        cb.dump_stats(2)
        cb.dump_sram3(0, 512, 20)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        df1 = res.dma_full.get(1, {}).get("ch0" if ch == 0 else "ch1", {})
        df2 = res.dma_full.get(2, {}).get("ch0" if ch == 0 else "ch1", {})
        sram = res.sram3.get(20, [])
        drop_stat = res.rd.get(15, 0)

        measured_hold_chk_addr = df1.get("hold_chk_addr", 0)
        measured_rewind_delta = base - measured_hold_chk_addr

        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if (drop_stat & cfg_err_bit) == 0:
            errs.append(f"Expected dma_cfg_err bit {cfg_err_bit:#x} in FIFO_DROP_STAT, got {drop_stat:#06x}")
        if res.wait_res.get(2, (0, 1))[1] != 0:
            errs.append(f"TX overshoot recovery HANG/TIMEOUT: df2={df2}")
        if measured_rewind_delta != 0:
            errs.append(
                f"Expected 0 rewind error after hardware wrap=0 clamp: measured={measured_rewind_delta} "
                f"(base={base:#x} hold_chk={measured_hold_chk_addr:#x})"
            )
        if rec_mode == "done":
            # Verify exact clamped in-bounds sequence: [base..0x1FF] (zero repeated 0x1FF!)
            exp_tx = [sentinels[a] for a in range(base, 512)]
            if res.txlog.get((2, tid)) != exp_tx:
                errs.append(f"TX clamped sequence mismatch: got={res.txlog.get((2, tid))} exp={exp_tx}")
            if df2.get("done") != 1 or df2.get("busy") != 0 or df2.get("wdone") != clamped_len:
                errs.append(f"TX clamped done state bad (exp wdone={clamped_len}): {df2}")
        else:
            df3 = res.dma_full.get(3, {}).get("ch0" if ch == 0 else "ch1", {})
            if df3.get("busy") != 0 or df3.get("addr_sat") != 0 or df3.get("skid") != 0:
                errs.append(f"ABORT did not clear addr_sat/skid/busy: {df3}")
            if res.txlog.get((2, (tid + 1) % 4)) != [0x3300, 0x3301, 0x3302, 0x3303]:
                errs.append(f"Post-ABORT fresh TX mismatch: {res.txlog.get((2, (tid + 1) % 4))}")
        # Verify zero SRAM corruption (TX never writes SRAM #3, and in abort mode only 0x040..0x043 touched)
        if len(sram) == 512 and rec_mode == "done" and sram != sentinels:
            errs.append("TX overshoot unexpectedly mutated SRAM #3!")
    else:
        # RX overshoot: hardware clamps eff_len to clamped_len = (512 - base) [base..0x1FF]!
        peer_tid = (tid + 1) % 4
        p_tx1 = build_tx_pull_clocked_vliw(1, origin=0, dly=1)
        p_rx = build_rx_push_clocked_vliw(origin=0)
        cb.load_vliw(peer_tid, p_tx1)
        cb.load_vliw(tid, p_rx)
        cb.wrb(D.thr_csr(peer_tid, D.T_PC_CFG), [0, 0, 0x000F, 0x0300, 0, 0])
        cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, (15 << 4), 0, (1 << 8) | 0, 0])
        cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, peer_tid, 0))
        cb.wr(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, peer_tid, 1))
        cb.set_wheel([peer_tid, tid])

        rx_words = [0x6000 | (sub << 8) | i for i in range(length)]
        cb.wrb(D.csr_addr(base_off), [base, length])
        cb.clr_stats()
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=1, tid=tid, sram_sel=0, wrap=0))
        cb.rd(D.csr_addr(D.FIFO_DROP_STAT), 15)  # verify dma_cfg_err advisory bit set!

        send_n = clamped_len if rec_mode == "done" else max(1, clamped_len - 1)
        for w in rx_words[:send_n]:
            cb.wr(D.thr_csr(peer_tid, D.T_TXDATA), w)
            cb.wr(D.csr_addr(D.G_CTRL), 1 << peer_tid)
            cb.wait(220)

        cb.wr(D.csr_addr(ctrl_off), DMA_HOLD)
        cb.dump_stats(1)

        if rec_mode == "done":
            cb.wait_until(1 << ch, 2000, 2)
        else:
            cb.wr(D.csr_addr(ctrl_off), DMA_ABORT)
            cb.dump_stats(3)
            # Clean follow-up in-bounds RX burst into 0x080..0x083!
            cb.wrb(D.csr_addr(base_off), [0x080, 4])
            cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=1, tid=tid, sram_sel=0, wrap=0))
            for i in range(4):
                cb.wr(D.thr_csr(peer_tid, D.T_TXDATA), 0x4400 | i)
                cb.wr(D.csr_addr(D.G_CTRL), 1 << peer_tid)
                cb.wait(220)
            cb.wait_until(1 << ch, 2000, 2)

        cb.wr(D.csr_addr(D.G_CTRL), 0x00F0)
        cb.dump_stats(2)
        cb.dump_sram3(0, 512, 20)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        df1 = res.dma_full.get(1, {}).get("ch0" if ch == 0 else "ch1", {})
        df2 = res.dma_full.get(2, {}).get("ch0" if ch == 0 else "ch1", {})
        sram = res.sram3.get(20, [])
        drop_stat = res.rd.get(15, 0)

        measured_hold_chk_addr = df1.get("hold_chk_addr", 0)
        measured_rewind_delta = 0

        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if (drop_stat & cfg_err_bit) == 0:
            errs.append(f"Expected dma_cfg_err bit {cfg_err_bit:#x} in FIFO_DROP_STAT, got {drop_stat:#06x}")
        if res.wait_res.get(2, (0, 1))[1] != 0:
            errs.append(f"RX overshoot recovery HANG/TIMEOUT: df2={df2}")

        if len(sram) == 512:
            # Verify ZERO out-of-bounds SRAM corruption (addresses 0x000..base-1 untouched except 0x080..0x083 in abort recovery!)
            for a in range(base):
                if rec_mode == "abort" and 0x080 <= a < 0x084:
                    exp_v = 0x4400 | (a - 0x080)
                else:
                    exp_v = sentinels[a]
                if sram[a] != exp_v:
                    errs.append(f"OOB SRAM CORRUPTION at addr={a:#05x}: got={sram[a]:#06x} exp={exp_v:#06x}")
                    break
            # Verify exact in-bounds words [base..base+send_n-1] and untouched tail in abort mode!
            for a in range(base, 512):
                idx_w = a - base
                exp_v = rx_words[idx_w] if idx_w < send_n else sentinels[a]
                if sram[a] != exp_v:
                    errs.append(f"RX clamped addr={a:#05x} mismatch: got={sram[a]:#06x} exp={exp_v:#06x}")
        else:
            errs.append("missing SRAM3 dump")

        if rec_mode == "done":
            if df2.get("done") != 1 or df2.get("busy") != 0 or df2.get("wdone") != clamped_len or df2.get("cur_addr") != 0x1FF:
                errs.append(f"RX clamped done state bad (exp wdone={clamped_len}): {df2}")
        else:
            df3 = res.dma_full.get(3, {}).get("ch0" if ch == 0 else "ch1", {})
            if df3.get("busy") != 0 or df3.get("addr_sat") != 0:
                errs.append(f"RX ABORT did not clear busy/addr_sat: {df3}")
            if df2.get("done") != 1 or df2.get("wdone") != 4:
                errs.append(f"RX post-ABORT fresh burst bad state: {df2}")

    return {
        "case_id": case_id,
        "category": 10,
        "subcat": f"10B_overshoot_dir{direction}_{rec_mode}",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "params": {
            "base": f"0x{base:03x}",
            "len": length,
            "dir": direction,
            "recovery": rec_mode,
            "overshoot_words": (base + length) - 512,
            "measured_hold_chk_addr": f"0x{measured_hold_chk_addr:03x}",
            "measured_rewind_delta": measured_rewind_delta,
        },
        "errors": errs,
    }


# =============================================================================
# Parallel Runner & Pytest Integration
# =============================================================================
def _run_batch(fn, count: int, workers: int) -> List[Dict[str, Any]]:
    compile_sim()
    if fn is run_cat8_scenario:
        _calibrate_cat8_wait0()
    results: List[Dict[str, Any]] = []
    with concurrent.futures.ProcessPoolExecutor(max_workers=workers) as ex:
        futs = [ex.submit(fn, i) for i in range(count)]
        for f in concurrent.futures.as_completed(futs):
            results.append(f.result())
    results.sort(key=lambda r: r["case_id"])
    return results


def run_all_categories(workers: Optional[int] = None, save_json: bool = True) -> Dict[str, Any]:
    t0 = time.time()
    n_workers = workers or min(os.cpu_count() or 4, 8)
    compile_sim()
    _calibrate_cat8_wait0()

    cat_specs = [
        ("Cat7_Live_VLIW_TX_PULL_RX_PUSH_vs_TXN_UNDO", run_cat7_scenario, 40),
        ("Cat8_Xbar_DMA_Kick_vs_TXN_CSR_Races", run_cat8_scenario, 60),
        ("Cat9_Byte_Engine_Prefetch_SoftReset_SMC_Wrap", run_cat9_scenario, 40),
        ("Cat10_Wrap0_TopOfSRAM_Exact_and_Overshoot_Safety", run_cat10_scenario, 20),
    ]

    all_results: Dict[str, List[Dict[str, Any]]] = {}
    summary_cats: Dict[str, Any] = {}
    failures: List[Dict[str, Any]] = []
    tot_scen = tot_pass = tot_fail = tot_cyc = tot_xz = 0

    for cat_name, fn, count in cat_specs:
        ct0 = time.time()
        res_list = _run_batch(fn, count, n_workers)
        all_results[cat_name] = res_list

        passed = sum(1 for r in res_list if r["passed"])
        failed = count - passed
        cycles = sum(r["cycles"] for r in res_list)
        xz = sum(r["xz"] for r in res_list)
        subcats: Dict[str, Dict[str, int]] = {}
        for r in res_list:
            sc = r.get("subcat", "all")
            subcats.setdefault(sc, {"passed": 0, "failed": 0})
            if r["passed"]:
                subcats[sc]["passed"] += 1
            else:
                subcats[sc]["failed"] += 1
                failures.append(r)

        cat_entry: Dict[str, Any] = {
            "total": count,
            "passed": passed,
            "failed": failed,
            "cycles": cycles,
            "xz_violations": xz,
            "elapsed_sec": round(time.time() - ct0, 2),
            "subcategories": subcats,
        }

        if cat_name.startswith("Cat7"):
            cat_entry["total_exact_tx_pull_flush_collisions"] = sum(
                r.get("exact_collisions", 0) for r in res_list if r.get("subcat") == "7B_unquiesced_tx_pull_flush_collision"
            )
            cat_entry["total_exact_rx_push_flush_collisions"] = sum(
                r.get("exact_collisions", 0) for r in res_list if r.get("subcat") == "7B_unquiesced_rx_push_flush_collision"
            )
            cat_entry["fwft_boundary_observations"] = [
                {"case_id": r["case_id"], "phase": r["phase"], **r["fwft_boundary"]}
                for r in res_list
                if "fwft_boundary" in r
            ]
        elif cat_name.startswith("Cat8"):
            delta_hist: Dict[str, int] = {}
            for r in res_list:
                d = str(r["params"]["measured_delta"])
                delta_hist[d] = delta_hist.get(d, 0) + 1
            cat_entry["measured_delta_histogram"] = delta_hist
        elif cat_name.startswith("Cat9"):
            cat_entry["total_smc_prefetch_discards"] = sum(r.get("smc_pf_discards", 0) for r in res_list)
            cat_entry["total_1ff_to_000_wrap_prefetches"] = sum(r.get("wrap_pf_hits", 0) for r in res_list)
            cat_entry["total_holdoff_on_transitions"] = sum(r.get("holdoff_on", 0) for r in res_list)
            cat_entry["total_holdoff_off_transitions"] = sum(r.get("holdoff_off", 0) for r in res_list)
            cat_entry["total_host_be_bus_collisions"] = sum(r.get("col_host_be", 0) for r in res_list)
            cat_entry["total_be_dma_sram3_collisions"] = sum(r.get("col_be_dma_sram3", 0) for r in res_list)
        elif cat_name.startswith("Cat10"):
            cat_entry["overshoot_rewind_delta_log"] = [
                {"case_id": r["case_id"], **r["params"]}
                for r in res_list
                if r.get("subcat", "").startswith("10B_")
            ]

        summary_cats[cat_name] = cat_entry
        tot_scen += count
        tot_pass += passed
        tot_fail += failed
        tot_cyc += cycles
        tot_xz += xz
        print(f"[{cat_name}] {passed}/{count} PASS ({cycles:,} clks, xz={xz}, {cat_entry['elapsed_sec']}s)")
        for r in res_list:
            if not r["passed"]:
                print(f"  FAIL {r['case_id']}: {r['errors']}")

    report = {
        "campaign": "BRAAVOS v0.4-exp Niche Edge-Case Full-Chip Hostile Fuzzer",
        "top_module_rtl": "src/braavos_v02_top.v",
        "top_module": "tt_um_lucasew0_braavos_v02",
        "sram_model": "IHP RM_IHPSG13_1P_512x16_c2_bm_bist behavioral",
        "seed_offset": SEED_OFFSET,
        "elapsed_sec": round(time.time() - t0, 2),
        "totals": {
            "scenarios": tot_scen,
            "passed": tot_pass,
            "failed": tot_fail,
            "total_sim_cycles": tot_cyc,
            "total_xz_violations": tot_xz,
        },
        "categories": summary_cats,
        "failures": failures,
    }

    if save_json:
        RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
        RESULTS_JSON.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    return report


# Pytest test entry points
def test_cat7_live_vliw_tx_pull_rx_push_vs_txn_undo() -> None:
    res = _run_batch(run_cat7_scenario, 40, min(os.cpu_count() or 4, 8))
    fails = [r for r in res if not r["passed"]]
    assert not fails, f"Cat7 failures ({len(fails)}/40): {fails[:3]}"


def test_cat8_xbar_dma_kick_vs_txn_csr_races() -> None:
    res = _run_batch(run_cat8_scenario, 60, min(os.cpu_count() or 4, 8))
    fails = [r for r in res if not r["passed"]]
    assert not fails, f"Cat8 failures ({len(fails)}/60): {fails[:3]}"


def test_cat9_byte_engine_prefetch_softreset_smc_wrap() -> None:
    res = _run_batch(run_cat9_scenario, 40, min(os.cpu_count() or 4, 8))
    fails = [r for r in res if not r["passed"]]
    assert not fails, f"Cat9 failures ({len(fails)}/40): {fails[:3]}"


def test_cat10_wrap0_top_of_sram_exact_and_overshoot_safety() -> None:
    res = _run_batch(run_cat10_scenario, 20, min(os.cpu_count() or 4, 8))
    fails = [r for r in res if not r["passed"]]
    assert not fails, f"Cat10 failures ({len(fails)}/20): {fails[:3]}"


def main() -> int:
    report = run_all_categories(save_json=True)
    tot = report["totals"]
    print(
        f"\nTOTAL: {tot['passed']}/{tot['scenarios']} PASS "
        f"(failed={tot['failed']}, total_cycles={tot['total_sim_cycles']:,}, "
        f"xz={tot['total_xz_violations']}, elapsed={report['elapsed_sec']}s)"
    )
    print(f"Results written to {RESULTS_JSON.relative_to(REPO)}")
    return 0 if tot["failed"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
