#!/usr/bin/env python3
"""
BRAAVOS v0.4.1 Deep Hostile SoC & Hardware-Contract Boundary Fuzzer (500 Scenarios, Cat11-Cat16)

Targets frozen v0.4.1 live Verilog RTL (`tt_um_lucasew0_braavos_v02` in `src/braavos_v02_top.v`)
with behavioral IHP 512x16 SRAM macros (`RM_IHPSG13_1P_512x16_c2_bm_bist`).
Compiles the unified Verilog testbench ONCE into a temporary build directory and executes all
500 deterministic seeded scenarios in parallel across available CPU cores.

Categories (500 total scenarios):
  Cat11 (100): Multi-master SRAM #3 storm + Dual-DMA HOLD/KEEP/UNDO + live Byte Engine +
               Host SPI bursts + same-cycle TX_PULL/FLOW_PULL_WAIT vs TXN_UNDO +
               CSR_FIFO_DROP_STAT W1C set-wins-over-clear under overflow/underflow.
  Cat12  (80): Adversarial CSR_PIN_OD_MASK post-mux clamp under simultaneous VLIW push-pull,
               TCAM hold/pulse overrides, LA Glitch Fuzzer, Ext3 Autonomous Fuzzer, live
               mask toggles, and mid-override resets — 0 high-drive OD violations on every cycle.
  Cat13  (80): Logic Analyzer wrap-mode chaos — exact boundary pointer stops (509/510/511/0/1/2),
               multi-wrap history rotation, open final RLE runs, max-run splits, concurrent
               CLC/TCAM/Ext3/pattern triggers, and uo_proto capture verification.
  Cat14  (80): Byte Engine soft-reset drain races — asserting BE reset during in-flight SRAM
               reads/prefetches, branches/redirects, Host SPI bursts, and active Dual-DMA
               transfers; verifying clean drain, 0 stale writeback, and exact post-reset execution.
  Cat15  (80): Timer 24-bit low-word rollover (0x00FFFF->0x010000) & full wrap (0xFFFFFF->0x000000)
               + simultaneous TCAP event capture + high-low-high tear-free readout +
               live-RTL BraavosV02Loader `start=False` inert staging & hot 4-thread -> 1-thread
               bundle replacement with zero stale CLC/TCAM/DMA/pin/OD-mask leakage.
  Cat16  (80): Unmapped address boundary probes + long SPI auto-increment bursts crossing every
               0x1000 window boundary (including 0xFFFF->0x0000 wrap) + simultaneous
               start/stop/trap + TCAM clear-vs-hit + CLC reconfig-while-firing precedence checks.

ZERO oracle weakening: any hardware or loader contract violation fails loud with exact seed,
category, parameters, and failure details recorded to:
  v02/verif/results/v041_deep_hostile_fuzzer.json

Usage:
  python3 v02/verif/test_v041_deep_hostile_fuzzer.py
  pytest -q v02/verif/test_v041_deep_hostile_fuzzer.py
"""

from __future__ import annotations

import concurrent.futures
import hashlib
import json
import os
import random
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

REPO = Path(__file__).resolve().parents[2]
WORK = Path(
    os.environ.get(
        "BRAAVOS_V041_DEEP_WORK",
        os.path.join(tempfile.gettempdir(), "braavos_v041_deep_hostile_work"),
    )
)
WORK.mkdir(parents=True, exist_ok=True)
TB_SRC = WORK / "tb_v041_deep_hostile.v"
VVP_BIN = WORK / "sim_v041_deep_hostile.vvp"
HASH_FILE = WORK / "tb_v041_deep_hostile.sha256"
RESULTS_JSON = REPO / "v02/verif/results/v041_deep_hostile_fuzzer.json"
SEED_OFFSET = int(os.environ.get("BRAAVOS_V041_DEEP_SEED_OFFSET", "0"))

for _p in (
    str(REPO / "v02/sw"),
    str(REPO / "v02/examples"),
    str(REPO / "sw"),
    str(REPO / "test"),
):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402
from braavos import byteasm  # noqa: E402
import rp2350_loader as L  # noqa: E402
from protocols import ProtocolBundle, ThreadBundle  # noqa: E402

# DMA CTRL bit masks
DMA_START = 1 << 0
DMA_ABORT = 1 << 1
DMA_HOLD = 1 << 8
DMA_KEEP = 1 << 9
DMA_UNDO = 1 << 10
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


# =============================================================================
# Unified Full-Chip Verilog Testbench (Batch File + Live Interactive SPI Bridge)
# =============================================================================
TB_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_v041_deep_hostile;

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

  // Pulse generator for periodic 60 MHz pin excitation (Cat15/Cat16)
  reg        pg_active;
  reg  [2:0] pg_pin;
  reg [15:0] pg_width;
  reg [15:0] pg_period;
  reg [15:0] pg_cnt;
  reg [15:0] pg_rem;
  reg        pg_val;
  reg  [7:0] pg_oe;
  reg  [7:0] pg_out;

  // Dedicated LA pattern driver (Cat13)
  reg  [7:0] la_drv_oe;
  reg  [7:0] la_drv_val;

  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  wire [7:0] eff_ext_oe  = static_ext_oe | pg_oe | la_drv_oe;
  wire [7:0] eff_ext_val = (la_drv_oe & la_drv_val) |
                           (~la_drv_oe & ((pg_oe & pg_out) | (~pg_oe & static_ext_val)));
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
  // Continuous Hardware Contract Monitors
  // =========================================================================
  reg [63:0] total_cyc;
  reg        mon_armed;
  reg        od_rst_watch;
  reg  [7:0] sticky_od_mask;
  reg [31:0] xz_violations;
  reg [31:0] od_violations;
  reg [31:0] od_clamp_intercepts;
  reg [31:0] od_low_drives;
  reg [31:0] od_unmasked_highs;

  // Cat11 monitors
  reg [31:0] ch0_irq_cnt;
  reg [31:0] ch1_irq_cnt;
  reg [31:0] be_halt_cnt;
  reg [31:0] col_be_dma_sram3_cnt;
  reg [31:0] col_host_be_cnt;
  reg [31:0] col_txpull_flush_cnt;
  reg [31:0] tx_pull_pop_leak_cnt;
  reg [31:0] tx_pull_tsr_corrupt_cnt;
  reg [31:0] fifo_ptr_corrupt_cnt;
  reg [31:0] w1c_drop_race_hit_cnt;
  reg [31:0] w1c_drop_race_lost_cnt;

  reg  [3:0] prev_txf_flush_q;
  reg  [3:0] prev_rxf_flush_q;
  reg  [3:0] prev_txpull_col_q;
  reg  [3:0] prev_txpop_leaked_q;
  reg [15:0] prev_txpull_tsr_before [0:3];
  reg [11:0] prev_w1c_race_bits;

  // Cat13 independent raw sample stream recorder
  reg        la_obs_en;
  reg        la_obs_active;
  reg  [7:0] la_obs_cur_samp;
  reg [15:0] la_obs_cur_len;
  reg  [7:0] la_obs_samps [0:4095];
  reg [15:0] la_obs_lens  [0:4095];
  integer    la_obs_cnt;

  // Cat14 BE soft-reset drain monitors
  reg [31:0] be_rst_seen_cnt;
  reg [31:0] be_rst_while_rd1_cnt;
  reg [31:0] be_rst_while_rd2_cnt;
  reg [31:0] be_rst_while_pf_cnt;
  reg [31:0] be_rst_while_mwait_cnt;
  reg [31:0] be_rst_while_br_cnt;
  reg [31:0] be_rst_while_dma_cnt;
  reg [31:0] be_rst_zombie_gnt_cnt;
  reg [31:0] be_rst_stale_rvalid_cnt;
  reg [31:0] be_rst_pc_nonzero_cnt;
  reg  [2:0] be_rst_post_watch;

  // Cat15 timer & pin toggle monitors
  reg [31:0] pin_toggle_cnt [0:7];
  reg  [7:0] prev_uio_out_mon;
  reg  [7:0] prev_uio_oe_mon;
  reg [31:0] tcap_update_cnt;
  reg [31:0] tmr_rollover_evt_cnt;

  // Cat16 precedence monitors
  reg [31:0] prec_start_stop_hits;
  reg [31:0] prec_start_stop_bad;
  reg [31:0] prec_start_trap_hits;
  reg [31:0] prec_start_trap_bad;
  reg [31:0] prec_stop_trap_hits;
  reg [31:0] prec_stop_trap_bad;
  reg [31:0] prec_tctrl_trap_w1c_hits;
  reg [31:0] prec_tctrl_trap_w1c_bad;
  reg [31:0] prec_tctrl_irq_w1c_hits;
  reg [31:0] prec_tctrl_irq_w1c_bad;
  reg [31:0] prec_tcam_clr_hit_cnt;
  reg [31:0] prec_tcam_clr_hit_bad;
  reg [31:0] prec_clc_w1c_fire_cnt;
  reg [31:0] prec_clc_w1c_fire_bad;
  reg [31:0] prec_clc_reconf_fire_cnt;
  reg [31:0] prec_clc_reconf_bad;

  reg  [3:0] prev_start_stop_mask;
  reg  [3:0] prev_start_trap_mask;
  reg  [3:0] prev_stop_trap_mask;
  reg  [3:0] prev_tctrl_trap_w1c_mask;
  reg  [3:0] prev_tctrl_irq_w1c_mask;
  reg        prev_tcam_clr_hit;
  reg  [5:0] prev_tcam_win_oh;
  reg  [3:0] prev_clc_w1c_race;
  reg  [3:0] prev_clc_reconf_mask;

  // Per-thread TX pop word log
  reg  [3:0] mon_tx_mask;
  reg [15:0] tx_log0 [0:511]; reg [15:0] tx_cnt0;
  reg [15:0] tx_log1 [0:511]; reg [15:0] tx_cnt1;
  reg [15:0] tx_log2 [0:511]; reg [15:0] tx_cnt2;
  reg [15:0] tx_log3 [0:511]; reg [15:0] tx_cnt3;

  wire [2:0] txf_cnt_arr [0:3];
  wire [1:0] txf_rp_arr  [0:3];
  wire [1:0] txf_wp_arr  [0:3];
  wire [15:0] txf_rd_arr [0:3];
  wire [2:0] rxf_cnt_arr [0:3];
  wire [1:0] rxf_rp_arr  [0:3];
  wire [1:0] rxf_wp_arr  [0:3];
  wire [15:0] t_tsr_arr  [0:3];
  wire [6:0] t_pc_arr    [0:3];
  wire [6:0] t_spc_arr   [0:3];
  wire [6:0] t_tpc_arr   [0:3];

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

  assign t_tsr_arr[0]   = dut.u_core.t_tsr[0];
  assign t_tsr_arr[1]   = dut.u_core.t_tsr[1];
  assign t_tsr_arr[2]   = dut.u_core.t_tsr[2];
  assign t_tsr_arr[3]   = dut.u_core.t_tsr[3];
  assign t_pc_arr[0]    = dut.u_core.t_pc[0];
  assign t_pc_arr[1]    = dut.u_core.t_pc[1];
  assign t_pc_arr[2]    = dut.u_core.t_pc[2];
  assign t_pc_arr[3]    = dut.u_core.t_pc[3];
  assign t_spc_arr[0]   = dut.u_core.t_start_pc[0];
  assign t_spc_arr[1]   = dut.u_core.t_start_pc[1];
  assign t_spc_arr[2]   = dut.u_core.t_start_pc[2];
  assign t_spc_arr[3]   = dut.u_core.t_start_pc[3];
  assign t_tpc_arr[0]   = dut.u_core.t_trap_pc[0];
  assign t_tpc_arr[1]   = dut.u_core.t_trap_pc[1];
  assign t_tpc_arr[2]   = dut.u_core.t_trap_pc[2];
  assign t_tpc_arr[3]   = dut.u_core.t_trap_pc[3];

  wire [7:0] la_obs_raw_s = dut.u_la_fuzz.la_src_uo ? {dut.uo_proto[3:0], dut.uio_filt[3:0]} : dut.uio_filt;
  wire [7:0] la_obs_s_now = dut.u_la_fuzz.la_mode_4ch ? {4'd0, la_obs_raw_s[3:0]} : la_obs_raw_s;
  wire [7:0] eff_od_check_mask = od_rst_watch ? (dut.pin_od_mask | sticky_od_mask) : dut.pin_od_mask;

  integer mi;
  reg [11:0] cur_w1c_race;
  reg  [3:0] cur_clc_race;

  always @(posedge clk) begin
    total_cyc <= total_cyc + 64'd1;

    // Open-drain clamp monitor runs even across mid-run resets when armed!
    if (mon_armed || od_rst_watch) begin
      if (((uio_oe & uio_out) & eff_od_check_mask) != 8'd0) begin
        od_violations <= od_violations + 32'd1;
        if (od_violations < 32'd10)
          $display("OD_VIOLATION cyc=%0d mask=%02h uio_oe=%02h uio_out=%02h rst=%0d",
            total_cyc, eff_od_check_mask, uio_oe, uio_out, dut.rst);
      end
      if (!dut.rst) begin
        if (((dut.final_uio_oe & dut.final_uio_out) & dut.pin_od_mask) != 8'd0)
          od_clamp_intercepts <= od_clamp_intercepts + 32'd1;
        if (((uio_oe & ~uio_out) & dut.pin_od_mask) != 8'd0)
          od_low_drives <= od_low_drives + 32'd1;
        if (((uio_oe & uio_out) & ~dut.pin_od_mask) != 8'd0)
          od_unmasked_highs <= od_unmasked_highs + 32'd1;
      end
    end

    if (mon_armed && !dut.rst) begin
      // 1. Strict X/Z leak check
      if ((^uo_out === 1'bx) || (^uio_out === 1'bx) || (^uio_oe === 1'bx) ||
          (^dut.u_ext2.u_dma0.dma_cur_addr === 1'bx) ||
          (^dut.u_ext2.u_dma1.dma_cur_addr === 1'bx) ||
          (^dut.u_be.pc === 1'bx) ||
          (^dut.u_la_fuzz.la_wptr === 1'bx) ||
          (^dut.u_pin_fe.timer === 1'bx) ||
          (^dut.fifo_drop_stat === 1'bx) ||
          (^dut.pin_od_mask === 1'bx)) begin
        xz_violations <= xz_violations + 32'd1;
        if (xz_violations < 32'd10)
          $display("XZ_VIOLATION cyc=%0d uo=%b uio_out=%b uio_oe=%b", total_cyc, uo_out, uio_out, uio_oe);
      end

      if (dut.u_ext2.ch0_done_irq) ch0_irq_cnt <= ch0_irq_cnt + 32'd1;
      if (dut.u_ext2.ch1_done_irq) ch1_irq_cnt <= ch1_irq_cnt + 32'd1;
      if (dut.be_halted)           be_halt_cnt <= be_halt_cnt + 32'd1;

      if (dut.be_sram_men && ((dut.u_ext2.ch0_sram_req && !dut.u_ext2.ch0_sram_sel) ||
                              (dut.u_ext2.ch1_sram_req && !dut.u_ext2.ch1_sram_sel)))
        col_be_dma_sram3_cnt <= col_be_dma_sram3_cnt + 32'd1;

      if (dut.h_req && dut.be_req)
        col_host_be_cnt <= col_host_be_cnt + 32'd1;

      // 2. Cat11B: TX_PULL / FLOW_PULL_WAIT vs txf_flush_i & FIFO pointer checks
      for (mi = 0; mi < 4; mi = mi + 1) begin
        if (prev_txf_flush_q[mi]) begin
          if ((txf_cnt_arr[mi] != 3'd0) || (txf_rp_arr[mi] != 2'd0) || (txf_wp_arr[mi] != 2'd0))
            fifo_ptr_corrupt_cnt <= fifo_ptr_corrupt_cnt + 32'd1;
          if (prev_txpull_col_q[mi]) begin
            if (prev_txpop_leaked_q[mi])
              tx_pull_pop_leak_cnt <= tx_pull_pop_leak_cnt + 32'd1;
            if (t_tsr_arr[mi] != prev_txpull_tsr_before[mi])
              tx_pull_tsr_corrupt_cnt <= tx_pull_tsr_corrupt_cnt + 32'd1;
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
        if (dut.u_core.ex_active && (dut.u_core.ex_tid == mi[1:0]) &&
            ((dut.u_core.ex_tx == 4'd12) || (dut.u_core.ex_flow == 4'd11)) &&
            !dut.u_core.txf_empty[mi] && dut.dma_tx_flush[mi]) begin
          col_txpull_flush_cnt       <= col_txpull_flush_cnt + 32'd1;
          prev_txpull_col_q[mi]      <= 1'b1;
          prev_txpop_leaked_q[mi]    <= dut.u_core.txf_pop[mi];
          prev_txpull_tsr_before[mi] <= t_tsr_arr[mi];
        end
      end

      // 3. Cat11C: CSR_FIFO_DROP_STAT W1C set-wins-over-clear check
      if (prev_w1c_race_bits != 12'd0) begin
        if ((dut.fifo_drop_stat & prev_w1c_race_bits) != prev_w1c_race_bits)
          w1c_drop_race_lost_cnt <= w1c_drop_race_lost_cnt + 32'd1;
      end
      prev_w1c_race_bits <= 12'd0;
      if (dut.csr_we && (dut.ca == 9'h0F8)) begin
        cur_w1c_race = dut.b_wdata[11:0] & dut.fifo_drop_events;
        if (cur_w1c_race != 12'd0) begin
          w1c_drop_race_hit_cnt <= w1c_drop_race_hit_cnt + 32'd1;
          prev_w1c_race_bits    <= cur_w1c_race;
        end
      end

      // 4. Cat13: Independent raw cycle-stream observer for LA golden RLE check
      if (la_obs_en) begin
        if (dut.u_la_fuzz.stop_cmd) begin
          if (la_obs_active && la_obs_cnt < 4096) begin
            la_obs_samps[la_obs_cnt] <= la_obs_cur_samp;
            la_obs_lens[la_obs_cnt]  <= la_obs_cur_len;
            la_obs_cnt               <= la_obs_cnt + 1;
          end
          la_obs_active <= 1'b0;
        end else if (dut.u_la_fuzz.arm_cmd) begin
          la_obs_active <= 1'b0;
          la_obs_cnt    <= 0;
        end else if (dut.u_la_fuzz.trig_fire) begin
          la_obs_active   <= 1'b1;
          la_obs_cur_samp <= la_obs_s_now;
          la_obs_cur_len  <= 16'd1;
        end else if (la_obs_active && dut.u_la_fuzz.la_running) begin
          if ((la_obs_s_now == la_obs_cur_samp) && (la_obs_cur_len != 16'hFFFF)) begin
            la_obs_cur_len <= la_obs_cur_len + 16'd1;
          end else begin
            if (la_obs_cnt < 4096) begin
              la_obs_samps[la_obs_cnt] <= la_obs_cur_samp;
              la_obs_lens[la_obs_cnt]  <= la_obs_cur_len;
              la_obs_cnt               <= la_obs_cnt + 1;
            end
            la_obs_cur_samp <= la_obs_s_now;
            la_obs_cur_len  <= 16'd1;
          end
        end else if (la_obs_active && !dut.u_la_fuzz.la_running) begin
          if (la_obs_cnt < 4096) begin
            la_obs_samps[la_obs_cnt] <= la_obs_cur_samp;
            la_obs_lens[la_obs_cnt]  <= la_obs_cur_len;
            la_obs_cnt               <= la_obs_cnt + 1;
          end
          la_obs_active <= 1'b0;
        end
      end

      // 5. Cat14: BE soft-reset drain & race coverage monitors
      if (dut.be_rst_now) begin
        if (dut.rd1 && dut.rd_by_be1) be_rst_while_rd1_cnt <= be_rst_while_rd1_cnt + 32'd1;
        if (dut.rd2 && dut.rd_by_be2) be_rst_while_rd2_cnt <= be_rst_while_rd2_cnt + 32'd1;
        if (dut.u_be.pf_in_flight)    be_rst_while_pf_cnt  <= be_rst_while_pf_cnt + 32'd1;
        if (dut.u_be.state == 3'd4)   be_rst_while_mwait_cnt <= be_rst_while_mwait_cnt + 32'd1;
        if ((dut.u_be.state == 3'd2) &&
            ((dut.u_be.ir[15:12] == 4'd8) || (dut.u_be.ir[15:12] == 4'd9) || (dut.u_be.ir[15:12] == 4'd10)))
          be_rst_while_br_cnt <= be_rst_while_br_cnt + 32'd1;
        if (dut.u_ext2.u_dma0.dma_busy || dut.u_ext2.u_dma1.dma_busy)
          be_rst_while_dma_cnt <= be_rst_while_dma_cnt + 32'd1;
      end
      if (dut.be_rst_req) begin
        be_rst_seen_cnt   <= be_rst_seen_cnt + 32'd1;
        be_rst_post_watch <= 3'd2;
        if (dut.be_gnt)
          be_rst_zombie_gnt_cnt <= be_rst_zombie_gnt_cnt + 32'd1;
        if ((dut.rd1 && dut.rd_by_be1) || (dut.rd2 && dut.rd_by_be2))
          be_rst_stale_rvalid_cnt <= be_rst_stale_rvalid_cnt + 32'd1;
      end else if (be_rst_post_watch != 3'd0) begin
        be_rst_post_watch <= be_rst_post_watch - 3'd1;
        if (be_rst_post_watch == 3'd2) begin
          if ((dut.u_be.pc != 9'd0) || (dut.u_be.pf_in_flight != 1'b0))
            be_rst_pc_nonzero_cnt <= be_rst_pc_nonzero_cnt + 32'd1;
          if (dut.rd2 && dut.rd_by_be2)
            be_rst_stale_rvalid_cnt <= be_rst_stale_rvalid_cnt + 32'd1;
        end
      end

      // 6. Cat15: pin toggle & timer event monitors
      for (mi = 0; mi < 8; mi = mi + 1) begin
        if ((uio_out[mi] != prev_uio_out_mon[mi]) || (uio_oe[mi] != prev_uio_oe_mon[mi]))
          pin_toggle_cnt[mi] <= pin_toggle_cnt[mi] + 32'd1;
      end
      prev_uio_out_mon <= uio_out;
      prev_uio_oe_mon  <= uio_oe;
      if (dut.timer24[15:0] == 16'hFFFF)
        tmr_rollover_evt_cnt <= tmr_rollover_evt_cnt + 32'd1;
      if ((|dut.u_pin_fe.clc_fire_now) || (dut.u_pin_fe.tcam_win && dut.u_pin_fe.tcam_win_act[14]))
        tcap_update_cnt <= tcap_update_cnt + 32'd1;

      // 7. Cat16: Precedence checks (verified at T+1)
      for (mi = 0; mi < 4; mi = mi + 1) begin
        if (prev_start_stop_mask[mi]) begin
          if (!dut.u_core.t_running[mi] || (t_pc_arr[mi] != t_spc_arr[mi]))
            prec_start_stop_bad <= prec_start_stop_bad + 32'd1;
        end
        if (prev_start_trap_mask[mi]) begin
          if (!dut.u_core.t_running[mi] || dut.u_core.t_trap[mi] || (t_pc_arr[mi] != t_spc_arr[mi]))
            prec_start_trap_bad <= prec_start_trap_bad + 32'd1;
        end
        if (prev_stop_trap_mask[mi]) begin
          if (dut.u_core.t_running[mi] || !dut.u_core.t_trap[mi] || (t_pc_arr[mi] != t_tpc_arr[mi]))
            prec_stop_trap_bad <= prec_stop_trap_bad + 32'd1;
        end
        if (prev_tctrl_trap_w1c_mask[mi]) begin
          if (!dut.u_core.t_trap[mi])
            prec_tctrl_trap_w1c_bad <= prec_tctrl_trap_w1c_bad + 32'd1;
        end
        if (prev_tctrl_irq_w1c_mask[mi]) begin
          if (!dut.u_core.t_irq[mi])
            prec_tctrl_irq_w1c_bad <= prec_tctrl_irq_w1c_bad + 32'd1;
        end
      end
      if (prev_tcam_clr_hit) begin
        if ((dut.u_pin_fe.tcam_hit_mask != prev_tcam_win_oh) || (dut.u_pin_fe.tcam_fire_cnt != 8'd1))
          prec_tcam_clr_hit_bad <= prec_tcam_clr_hit_bad + 32'd1;
      end
      if (prev_clc_w1c_race != 4'd0) begin
        if ((dut.u_pin_fe.clc_latched & prev_clc_w1c_race) != prev_clc_w1c_race)
          prec_clc_w1c_fire_bad <= prec_clc_w1c_fire_bad + 32'd1;
      end
      for (mi = 0; mi < 4; mi = mi + 1) begin
        if (prev_clc_reconf_mask[mi]) begin
          if (dut.u_pin_fe.clc_out_r[mi] || (dut.u_pin_fe.clc_scnt[mi] != 7'd0))
            prec_clc_reconf_bad <= prec_clc_reconf_bad + 32'd1;
        end
      end

      prev_start_stop_mask     <= 4'd0;
      prev_start_trap_mask     <= 4'd0;
      prev_stop_trap_mask      <= 4'd0;
      prev_tctrl_trap_w1c_mask <= 4'd0;
      prev_tctrl_irq_w1c_mask  <= 4'd0;
      prev_tcam_clr_hit        <= 1'b0;
      prev_tcam_win_oh         <= 6'd0;
      prev_clc_w1c_race        <= 4'd0;
      prev_clc_reconf_mask     <= 4'd0;

      for (mi = 0; mi < 4; mi = mi + 1) begin
        if (dut.u_core.eff_start[mi] && dut.u_core.g_stop[mi]) begin
          prec_start_stop_hits     <= prec_start_stop_hits + 32'd1;
          prev_start_stop_mask[mi] <= 1'b1;
        end
        if (dut.u_core.eff_start[mi] && dut.u_core.trap_req[mi]) begin
          prec_start_trap_hits     <= prec_start_trap_hits + 32'd1;
          prev_start_trap_mask[mi] <= 1'b1;
        end
        if (dut.u_core.g_stop[mi] && dut.u_core.trap_req[mi] && !dut.u_core.eff_start[mi]) begin
          prec_stop_trap_hits     <= prec_stop_trap_hits + 32'd1;
          prev_stop_trap_mask[mi] <= 1'b1;
        end
      end
      if (dut.csr_we && dut.tcsr_sel && (dut.ca[4:0] == 5'd0)) begin
        if (dut.b_wdata[7] && dut.u_core.trap_req[dut.ca[6:5]] && !dut.u_core.eff_start[dut.ca[6:5]]) begin
          prec_tctrl_trap_w1c_hits           <= prec_tctrl_trap_w1c_hits + 32'd1;
          prev_tctrl_trap_w1c_mask[dut.ca[6:5]] <= 1'b1;
        end
        if (dut.b_wdata[6] && dut.u_core.ex_set_irq && (dut.u_core.ex_tid == dut.ca[6:5]) && !dut.u_core.eff_start[dut.ca[6:5]]) begin
          prec_tctrl_irq_w1c_hits           <= prec_tctrl_irq_w1c_hits + 32'd1;
          prev_tctrl_irq_w1c_mask[dut.ca[6:5]] <= 1'b1;
        end
      end
      if (dut.csr_we && (dut.ca == 9'h0E8) && dut.b_wdata[5] && dut.u_pin_fe.tcam_win) begin
        prec_tcam_clr_hit_cnt <= prec_tcam_clr_hit_cnt + 32'd1;
        prev_tcam_clr_hit     <= 1'b1;
        prev_tcam_win_oh      <= dut.u_pin_fe.tcam_win_onehot;
      end
      if (dut.csr_we && (dut.ca == 9'h0CF)) begin
        cur_clc_race = dut.b_wdata[7:4] & dut.u_pin_fe.clc_fire_now;
        if (cur_clc_race != 4'd0) begin
          prec_clc_w1c_fire_cnt <= prec_clc_w1c_fire_cnt + 32'd1;
          prev_clc_w1c_race     <= cur_clc_race;
        end
      end
      if (dut.csr_we && (dut.ca >= 9'h0C0) && (dut.ca <= 9'h0CE) && (dut.ca[1:0] == 2'd2)) begin
        if (dut.u_pin_fe.clc_fire_now[dut.ca[3:2]] || dut.u_pin_fe.clc_out_r[dut.ca[3:2]]) begin
          prec_clc_reconf_fire_cnt       <= prec_clc_reconf_fire_cnt + 32'd1;
          prev_clc_reconf_mask[dut.ca[3:2]] <= 1'b1;
        end
      end

      // 8. TX pop word logger
      if (mon_tx_mask[0] && dut.u_core.txf_pop[0] && !dut.u_core.txf_empty[0] && tx_cnt0 < 16'd512) begin
        tx_log0[tx_cnt0] <= txf_rd_arr[0]; tx_cnt0 <= tx_cnt0 + 16'd1;
      end
      if (mon_tx_mask[1] && dut.u_core.txf_pop[1] && !dut.u_core.txf_empty[1] && tx_cnt1 < 16'd512) begin
        tx_log1[tx_cnt1] <= txf_rd_arr[1]; tx_cnt1 <= tx_cnt1 + 16'd1;
      end
      if (mon_tx_mask[2] && dut.u_core.txf_pop[2] && !dut.u_core.txf_empty[2] && tx_cnt2 < 16'd512) begin
        tx_log2[tx_cnt2] <= txf_rd_arr[2]; tx_cnt2 <= tx_cnt2 + 16'd1;
      end
      if (mon_tx_mask[3] && dut.u_core.txf_pop[3] && !dut.u_core.txf_empty[3] && tx_cnt3 < 16'd512) begin
        tx_log3[tx_cnt3] <= txf_rd_arr[3]; tx_cnt3 <= tx_cnt3 + 16'd1;
      end
    end else begin
      prev_txf_flush_q         <= 4'd0;
      prev_rxf_flush_q         <= 4'd0;
      prev_txpull_col_q        <= 4'd0;
      prev_w1c_race_bits       <= 12'd0;
      be_rst_post_watch        <= 3'd0;
      prev_start_stop_mask     <= 4'd0;
      prev_start_trap_mask     <= 4'd0;
      prev_stop_trap_mask      <= 4'd0;
      prev_tctrl_trap_w1c_mask <= 4'd0;
      prev_tctrl_irq_w1c_mask  <= 4'd0;
      prev_tcam_clr_hit        <= 1'b0;
      prev_clc_w1c_race        <= 4'd0;
      prev_clc_reconf_mask     <= 4'd0;
      prev_uio_out_mon         <= uio_out;
      prev_uio_oe_mon          <= uio_oe;
    end
  end

  // Periodic pulse generator (runs at 60 MHz in background)
  always @(posedge clk) begin
    pg_oe  <= 8'd0;
    pg_out <= 8'd0;
    if (pg_active) begin
      pg_oe[pg_pin]  <= 1'b1;
      pg_out[pg_pin] <= (pg_cnt < pg_width) ? pg_val : ~pg_val;
      if (pg_cnt + 16'd1 >= pg_period) begin
        pg_cnt <= 16'd0;
        if (pg_rem != 16'hFFFF) begin
          if (pg_rem <= 16'd1)
            pg_active <= 1'b0;
          else
            pg_rem <= pg_rem - 16'd1;
        end
      end else begin
        pg_cnt <= pg_cnt + 16'd1;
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
    integer ci;
    begin
      od_clamp_intercepts      = 32'd0;
      od_low_drives            = 32'd0;
      od_unmasked_highs        = 32'd0;
      ch0_irq_cnt              = 32'd0;
      ch1_irq_cnt              = 32'd0;
      be_halt_cnt              = 32'd0;
      col_be_dma_sram3_cnt     = 32'd0;
      col_host_be_cnt          = 32'd0;
      col_txpull_flush_cnt     = 32'd0;
      tx_pull_pop_leak_cnt     = 32'd0;
      tx_pull_tsr_corrupt_cnt  = 32'd0;
      fifo_ptr_corrupt_cnt     = 32'd0;
      w1c_drop_race_hit_cnt    = 32'd0;
      w1c_drop_race_lost_cnt   = 32'd0;
      be_rst_seen_cnt          = 32'd0;
      be_rst_while_rd1_cnt     = 32'd0;
      be_rst_while_rd2_cnt     = 32'd0;
      be_rst_while_pf_cnt      = 32'd0;
      be_rst_while_mwait_cnt   = 32'd0;
      be_rst_while_br_cnt      = 32'd0;
      be_rst_while_dma_cnt     = 32'd0;
      be_rst_zombie_gnt_cnt    = 32'd0;
      be_rst_stale_rvalid_cnt  = 32'd0;
      be_rst_pc_nonzero_cnt    = 32'd0;
      tcap_update_cnt          = 32'd0;
      tmr_rollover_evt_cnt     = 32'd0;
      prec_start_stop_hits     = 32'd0;
      prec_start_stop_bad      = 32'd0;
      prec_start_trap_hits     = 32'd0;
      prec_start_trap_bad      = 32'd0;
      prec_stop_trap_hits      = 32'd0;
      prec_stop_trap_bad       = 32'd0;
      prec_tctrl_trap_w1c_hits = 32'd0;
      prec_tctrl_trap_w1c_bad  = 32'd0;
      prec_tctrl_irq_w1c_hits  = 32'd0;
      prec_tctrl_irq_w1c_bad   = 32'd0;
      prec_tcam_clr_hit_cnt    = 32'd0;
      prec_tcam_clr_hit_bad    = 32'd0;
      prec_clc_w1c_fire_cnt    = 32'd0;
      prec_clc_w1c_fire_bad    = 32'd0;
      prec_clc_reconf_fire_cnt = 32'd0;
      prec_clc_reconf_bad      = 32'd0;
      for (ci = 0; ci < 8; ci = ci + 1) pin_toggle_cnt[ci] = 32'd0;
      tx_cnt0 = 16'd0; tx_cnt1 = 16'd0; tx_cnt2 = 16'd0; tx_cnt3 = 16'd0;
    end
  endtask

  integer fd, rc, op, is_interactive;
  reg [1023:0] cmd_path;
  integer a0, a1, a2, a3, a4, a5, a6, a7;
  reg [31:0] h0, h1, h2;
  reg [15:0] rval;
  reg [7:0]  dum_b, hi_r, lo_r, rx_b_raw;
  integer ki, waited, done_f;
  reg        cond_ok;
  reg [7:0]  raw_tx_buf [0:2047];
  reg [7:0]  raw_rx_buf [0:2047];

  initial begin
    ena            = 1'b1;
    rst_n          = 1'b0;
    ui_in          = 8'h40;
    static_ext_oe  = 8'd0;
    static_ext_val = 8'd0;
    static_ext_low = 8'd0;
    loop_en        = 8'd0;
    for (ki = 0; ki < 8; ki = ki + 1) loop_src[ki] = ki[2:0];
    pg_active      = 1'b0;
    pg_oe          = 8'd0;
    pg_out         = 8'd0;
    la_drv_oe      = 8'd0;
    la_drv_val     = 8'd0;

    spi_wr_half    = 2;
    spi_rd_half    = 4;
    total_cyc      = 64'd0;
    mon_armed      = 1'b0;
    od_rst_watch   = 1'b0;
    sticky_od_mask = 8'd0;
    xz_violations  = 32'd0;
    od_violations  = 32'd0;
    mon_tx_mask    = 4'd0;
    la_obs_en      = 1'b0;
    la_obs_active  = 1'b0;
    la_obs_cnt     = 0;
    clear_stats();

    for (ki = 0; ki < 512; ki = ki + 1) begin
      dut.u_be_sram.i_SRAM_1P_behavioral_bm_bist.memory[ki]             = 16'hA500 ^ ki[15:0];
      dut.u_core.u_code_sram_lo.i_SRAM_1P_behavioral_bm_bist.memory[ki] = 16'h0000;
      dut.u_core.u_code_sram_hi.i_SRAM_1P_behavioral_bm_bist.memory[ki] = 16'h0000;
      dut.u_la_fuzz.u_la_sram.i_SRAM_1P_behavioral_bm_bist.memory[ki]   = 16'h5A00 ^ ki[15:0];
    end

    is_interactive = 0;
    if ($test$plusargs("INTERACTIVE")) begin
      is_interactive = 1;
      fd = 32'h8000_0000;
    end else if ($value$plusargs("CMD=%s", cmd_path)) begin
      fd = $fopen(cmd_path, "r");
      if (fd == 0) begin
        $display("ERROR: cannot open %s", cmd_path);
        $finish;
      end
    end else begin
      $display("ERROR: missing +CMD=<path> or +INTERACTIVE");
      $finish;
    end

    done_f = 0;
    while (!done_f && !$feof(fd)) begin
      rc = $fscanf(fd, "%d", op);
      if (rc != 1) begin
        done_f = 1;
      end else begin
        case (op)
          0: begin // RESET low post [keep_od_watch]
            rc = $fscanf(fd, "%d %d %d", a0, a1, a2);
            mon_armed = 1'b0;
            if (a2 != 0) begin
              sticky_od_mask = dut.pin_od_mask;
              od_rst_watch   = 1'b1;
            end else begin
              od_rst_watch   = 1'b0;
              sticky_od_mask = 8'd0;
            end
            rst_n <= 1'b0;
            ui_in <= 8'h40;
            step_clks(a0);
            rst_n <= 1'b1;
            step_clks(a1);
            od_rst_watch   = 1'b0;
            sticky_od_mask = 8'd0;
            mon_armed      = 1'b1;
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
          end

          1: begin // SPI_HALF wr rd
            rc = $fscanf(fd, "%d %d", a0, a1);
            spi_wr_half = a0;
            spi_rd_half = a1;
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
          end

          2: begin // SPI_WR addr val
            rc = $fscanf(fd, "%h %h", h0, h1);
            spi_write_one(h0[15:0], h1[15:0]);
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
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
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
          end

          4: begin // SPI_RD addr tag
            rc = $fscanf(fd, "%h %d", h0, a0);
            spi_read_one(h0[15:0], rval);
            $display("RD %0d %04h %04h", a0, h0[15:0], rval);
            if (is_interactive) $fflush(32'h8000_0001);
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
            if (is_interactive) $fflush(32'h8000_0001);
          end

          6: begin // WAIT cycles
            rc = $fscanf(fd, "%d", a0);
            step_clks(a0);
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
          end

          7: begin // SET_EXT oe val low
            rc = $fscanf(fd, "%h %h %h", h0, h1, h2);
            static_ext_oe  <= h0[7:0];
            static_ext_val <= h1[7:0];
            static_ext_low <= h2[7:0];
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
          end

          8: begin // SET_LOOPBACK en s0..s7
            rc = $fscanf(fd, "%h %d %d %d %d %d %d %d %d", h0, a0, a1, a2, a3, a4, a5, a6, a7);
            loop_en <= h0[7:0];
            loop_src[0] <= a0[2:0]; loop_src[1] <= a1[2:0];
            loop_src[2] <= a2[2:0]; loop_src[3] <= a3[2:0];
            loop_src[4] <= a4[2:0]; loop_src[5] <= a5[2:0];
            loop_src[6] <= a6[2:0]; loop_src[7] <= a7[2:0];
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
          end

          10: begin // CLR_STATS
            clear_stats();
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
          end

          11: begin // DUMP_STATS tag
            rc = $fscanf(fd, "%d", a0);
            $display("STATS %0d cyc=%0d xz=%0d od=%0d od_int=%0d od_lo=%0d od_hi=%0d ch0_irq=%0d ch1_irq=%0d be_halt=%0d col_bd=%0d col_hb=%0d col_txf=%0d txpop_lk=%0d txtsr_bad=%0d fptr_bad=%0d w1c_hit=%0d w1c_lost=%0d berst=%0d br_rd1=%0d br_rd2=%0d br_pf=%0d br_mw=%0d br_br=%0d br_dma=%0d br_zgnt=%0d br_stale=%0d br_pcbad=%0d tcap_u=%0d tmr_ov=%0d p_ss=%0d p_ss_b=%0d p_st=%0d p_st_b=%0d p_pt=%0d p_pt_b=%0d p_tw=%0d p_tw_b=%0d p_iw=%0d p_iw_b=%0d p_tc=%0d p_tc_b=%0d p_cw=%0d p_cw_b=%0d p_cr=%0d p_cr_b=%0d",
              a0, total_cyc, xz_violations, od_violations,
              od_clamp_intercepts, od_low_drives, od_unmasked_highs,
              ch0_irq_cnt, ch1_irq_cnt, be_halt_cnt,
              col_be_dma_sram3_cnt, col_host_be_cnt,
              col_txpull_flush_cnt, tx_pull_pop_leak_cnt, tx_pull_tsr_corrupt_cnt,
              fifo_ptr_corrupt_cnt, w1c_drop_race_hit_cnt, w1c_drop_race_lost_cnt,
              be_rst_seen_cnt, be_rst_while_rd1_cnt, be_rst_while_rd2_cnt,
              be_rst_while_pf_cnt, be_rst_while_mwait_cnt, be_rst_while_br_cnt,
              be_rst_while_dma_cnt, be_rst_zombie_gnt_cnt, be_rst_stale_rvalid_cnt,
              be_rst_pc_nonzero_cnt, tcap_update_cnt, tmr_rollover_evt_cnt,
              prec_start_stop_hits, prec_start_stop_bad,
              prec_start_trap_hits, prec_start_trap_bad,
              prec_stop_trap_hits, prec_stop_trap_bad,
              prec_tctrl_trap_w1c_hits, prec_tctrl_trap_w1c_bad,
              prec_tctrl_irq_w1c_hits, prec_tctrl_irq_w1c_bad,
              prec_tcam_clr_hit_cnt, prec_tcam_clr_hit_bad,
              prec_clc_w1c_fire_cnt, prec_clc_w1c_fire_bad,
              prec_clc_reconf_fire_cnt, prec_clc_reconf_bad);
            $display("DMA_INT %0d ch0=%0d,%0d,%03h,%0d,%0d,%0d,%0d ch1=%0d,%0d,%03h,%0d,%0d,%0d,%0d be=%0d,%03h txf=%0d,%0d,%0d,%0d rxf=%0d,%0d,%0d,%0d uio=%02h,%02h",
              a0,
              dut.u_ext2.u_dma0.dma_busy, dut.u_ext2.u_dma0.dma_done, dut.u_ext2.u_dma0.dma_cur_addr,
              dut.u_ext2.u_dma0.dma_issue_rem, dut.u_ext2.u_dma0.dma_words_done,
              dut.u_ext2.u_dma0.txn_held, dut.u_ext2.u_dma0.txn_undone,
              dut.u_ext2.u_dma1.dma_busy, dut.u_ext2.u_dma1.dma_done, dut.u_ext2.u_dma1.dma_cur_addr,
              dut.u_ext2.u_dma1.dma_issue_rem, dut.u_ext2.u_dma1.dma_words_done,
              dut.u_ext2.u_dma1.txn_held, dut.u_ext2.u_dma1.txn_undone,
              dut.be_run, dut.be_pc,
              txf_cnt_arr[0], txf_cnt_arr[1], txf_cnt_arr[2], txf_cnt_arr[3],
              rxf_cnt_arr[0], rxf_cnt_arr[1], rxf_cnt_arr[2], rxf_cnt_arr[3],
              uio_out, uio_oe);
            $display("TOGGLES %0d %0d %0d %0d %0d %0d %0d %0d %0d",
              a0, pin_toggle_cnt[0], pin_toggle_cnt[1], pin_toggle_cnt[2], pin_toggle_cnt[3],
              pin_toggle_cnt[4], pin_toggle_cnt[5], pin_toggle_cnt[6], pin_toggle_cnt[7]);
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
            if (is_interactive) $fflush(32'h8000_0001);
          end

          12: begin // SET_MON tx_mask
            rc = $fscanf(fd, "%h", h0);
            mon_tx_mask = h0[3:0];
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
          end

          14: begin // ARM_PULSE pin width val period count
            rc = $fscanf(fd, "%d %d %d %d %d", a0, a1, a2, a3, a4);
            pg_pin    <= a0[2:0];
            pg_width  <= a1[15:0];
            pg_val    <= a2[0];
            pg_period <= a3[15:0];
            pg_rem    <= a4[15:0];
            pg_cnt    <= 16'd0;
            pg_active <= 1'b1;
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
          end

          15: begin // WAIT_UNTIL mask max_clks tag
            // mask[0]=ch0_done, [1]=ch1_done, [2]=!be_run, [3]=!t_running, [4]=la_running, [5]=la_done
            rc = $fscanf(fd, "%h %d %d", h0, a0, a1);
            waited = 0;
            cond_ok = 1'b0;
            while (!cond_ok && waited < a0) begin
              cond_ok = 1'b1;
              if (h0[0] && !dut.u_ext2.u_dma0.dma_done) cond_ok = 1'b0;
              if (h0[1] && !dut.u_ext2.u_dma1.dma_done) cond_ok = 1'b0;
              if (h0[2] &&  dut.be_run)                 cond_ok = 1'b0;
              if (h0[3] && (dut.t_running != 4'd0))     cond_ok = 1'b0;
              if (h0[4] && !dut.u_la_fuzz.la_running)   cond_ok = 1'b0;
              if (h0[5] && !dut.u_la_fuzz.la_done)      cond_ok = 1'b0;
              if (!cond_ok) begin
                @(posedge clk);
                waited = waited + 1;
              end
            end
            $display("WAIT_RES %0d %0d %0d", a1, waited, cond_ok ? 0 : 1);
            if (is_interactive) $fflush(32'h8000_0001);
          end

          16: begin // DUMP_SRAM3 start len tag
            rc = $fscanf(fd, "%h %d %d", h0, a0, a1);
            $write("SRAM3 %0d %03h %0d", a1, h0[8:0], a0);
            for (ki = 0; ki < a0; ki = ki + 1)
              $write(" %04h", dut.u_be_sram.i_SRAM_1P_behavioral_bm_bist.memory[(h0[8:0] + ki) & 9'h1FF]);
            $write("\n");
            if (is_interactive) $fflush(32'h8000_0001);
          end

          17: begin // DUMP_SRAM4 start len tag
            rc = $fscanf(fd, "%h %d %d", h0, a0, a1);
            $write("SRAM4 %0d %03h %0d", a1, h0[8:0], a0);
            for (ki = 0; ki < a0; ki = ki + 1)
              $write(" %04h", dut.u_la_fuzz.u_la_sram.i_SRAM_1P_behavioral_bm_bist.memory[(h0[8:0] + ki) & 9'h1FF]);
            $write("\n");
            if (is_interactive) $fflush(32'h8000_0001);
          end

          19: begin // STOP_PULSE
            pg_active  <= 1'b0;
            la_drv_oe  <= 8'd0;
            la_drv_val <= 8'd0;
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
          end

          21: begin // FINISH
            done_f = 1;
          end

          24: begin // LA_OBS_CTRL enable
            rc = $fscanf(fd, "%d", a0);
            la_obs_en     <= (a0 != 0);
            la_obs_active <= 1'b0;
            la_obs_cnt    <= 0;
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
          end

          25: begin // LA_DRIVE n_segs (val_hex len_dec)...
            rc = $fscanf(fd, "%d", a0);
            la_drv_oe <= 8'hFF;
            for (ki = 0; ki < a0; ki = ki + 1) begin
              rc = $fscanf(fd, "%h %d", h0, a1);
              la_drv_val <= h0[7:0];
              step_clks(a1);
            end
            if (is_interactive) begin $display("OK"); $fflush(32'h8000_0001); end
          end

          26: begin // RAW_SPI nbytes b0_hex b1_hex ... (for live BraavosV02Loader bridge)
            rc = $fscanf(fd, "%d", a0);
            for (ki = 0; ki < a0; ki = ki + 1) begin
              rc = $fscanf(fd, "%h", h0);
              raw_tx_buf[ki] = h0[7:0];
            end
            ui_in[CSN] <= 1'b0;
            step_clks(spi_rd_half);
            for (ki = 0; ki < a0; ki = ki + 1) begin
              spi_byte(raw_tx_buf[ki], spi_rd_half, rx_b_raw);
              raw_rx_buf[ki] = rx_b_raw;
            end
            step_clks(spi_rd_half);
            ui_in[CSN] <= 1'b1;
            step_clks(spi_rd_half);
            $write("RAW_SPI %0d", a0);
            for (ki = 0; ki < a0; ki = ki + 1) $write(" %02h", raw_rx_buf[ki]);
            $write("\n");
            $fflush(32'h8000_0001);
          end

          27: begin // DUMP_LA_OBS tag
            rc = $fscanf(fd, "%d", a0);
            $write("LA_OBS %0d %0d", a0, la_obs_cnt);
            for (ki = 0; ki < la_obs_cnt; ki = ki + 1)
              $write(" %02h:%0d", la_obs_samps[ki], la_obs_lens[ki]);
            $write("\n");
            if (is_interactive) $fflush(32'h8000_0001);
          end

          default: begin
            $display("ERROR: unknown op %0d", op);
            done_f = 1;
          end
        endcase
      end
    end

    if (!is_interactive) $fclose(fd);
    $display("FINAL_SUMMARY total_cyc=%0d xz=%0d od=%0d", total_cyc, xz_violations, od_violations);
    $fflush(32'h8000_0001);
    $finish;
  end

endmodule
"""


def compile_sim(force: bool = False) -> None:
    """Compile frozen v0.4.1 Verilog RTL + testbench ONCE into temporary work directory."""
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
    ]
    h = hashlib.sha256(TB_VERILOG.encode("utf-8"))
    for sf in src_files:
        h.update(sf.read_bytes())
    digest = h.hexdigest()

    if not force and VVP_BIN.exists() and HASH_FILE.exists():
        if HASH_FILE.read_text(encoding="utf-8").strip() == digest:
            return

    TB_SRC.write_text(TB_VERILOG, encoding="utf-8")
    cmd = [
        "iverilog",
        "-g2005",
        "-DFUNCTIONAL",
        "-DSIM",
        f"-I{REPO / 'src'}",
        "-o",
        str(VVP_BIN),
    ] + [str(f) for f in src_files] + [str(TB_SRC)]
    subprocess.run(cmd, check=True)
    HASH_FILE.write_text(digest + "\n", encoding="utf-8")


# =============================================================================
# Command Builder, Batch Runner, and Interactive Live-RTL SPI Bridge
# =============================================================================
class CmdBuilder:
    def __init__(self) -> None:
        self.lines: List[str] = []

    def reset(self, low: int = 8, post: int = 6, keep_od_watch: int = 0) -> None:
        self.lines.append(f"0 {low} {post} {keep_od_watch}")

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
        chunk = " ".join(f"{w & 0xFFFF:04x}" for w in words)
        self.lines.append(f"3 {addr & 0xFFFF:04x} {len(words)} {chunk}")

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

    def set_mon(self, tx_mask: int = 0) -> None:
        self.lines.append(f"12 {tx_mask & 0xF:x}")

    def arm_pulse(self, pin: int, width: int, val: int, period: int, count: int) -> None:
        self.lines.append(f"14 {pin & 7} {width} {val & 1} {period} {count}")

    def wait_until(self, mask: int, max_clks: int, tag: int) -> None:
        self.lines.append(f"15 {mask & 0xFFFF:04x} {max_clks} {tag}")

    def dump_sram3(self, start: int, length: int, tag: int) -> None:
        self.lines.append(f"16 {start & 0x1FF:03x} {length} {tag}")

    def dump_sram4(self, start: int, length: int, tag: int) -> None:
        self.lines.append(f"17 {start & 0x1FF:03x} {length} {tag}")

    def stop_pulse(self) -> None:
        self.lines.append("19")

    def la_obs_ctrl(self, enable: int) -> None:
        self.lines.append(f"24 {1 if enable else 0}")

    def la_drive(self, segs: List[Tuple[int, int]]) -> None:
        if not segs:
            return
        # Chunk segments to keep line lengths manageable for $fscanf
        for i in range(0, len(segs), 128):
            chunk = segs[i : i + 128]
            body = " ".join(f"{v & 0xFF:02x} {ln}" for v, ln in chunk)
            self.lines.append(f"25 {len(chunk)} {body}")

    def dump_la_obs(self, tag: int) -> None:
        self.lines.append(f"27 {tag}")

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
    sram4: Dict[int, List[int]] = field(default_factory=dict)
    wait_res: Dict[int, Tuple[int, int]] = field(default_factory=dict)
    stats: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    dma_int: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    toggles: Dict[int, List[int]] = field(default_factory=dict)
    txlog: Dict[Tuple[int, int], List[int]] = field(default_factory=dict)
    la_obs: Dict[int, List[Tuple[int, int]]] = field(default_factory=dict)
    total_cyc: int = 0
    xz: int = 0
    od: int = 0
    raw_errors: List[str] = field(default_factory=list)


def _parse_sim_line(line: str, res: SimResult) -> None:
    parts = line.split()
    if not parts:
        return
    k = parts[0]
    if k == "RD":
        raw_hex = parts[3]
        if "x" in raw_hex.lower() or "z" in raw_hex.lower():
            res.rd[int(parts[1])] = -1
            res.raw_errors.append(f"RD_XZ tag={parts[1]} addr={parts[2]} val={raw_hex}")
        else:
            res.rd[int(parts[1])] = int(raw_hex, 16)
    elif k == "RDB":
        tag = int(parts[1])
        cnt = int(parts[3])
        vals = []
        for x in parts[4 : 4 + cnt]:
            if "x" in x.lower() or "z" in x.lower():
                vals.append(-1)
                res.raw_errors.append(f"RDB_XZ tag={tag} addr={parts[2]} val={x}")
            else:
                vals.append(int(x, 16))
        res.rdb[tag] = vals
    elif k == "SRAM3":
        tag = int(parts[1])
        cnt = int(parts[3])
        res.sram3[tag] = [
            -1 if ("x" in x.lower() or "z" in x.lower()) else int(x, 16)
            for x in parts[4 : 4 + cnt]
        ]
    elif k == "SRAM4":
        tag = int(parts[1])
        cnt = int(parts[3])
        res.sram4[tag] = [
            -1 if ("x" in x.lower() or "z" in x.lower()) else int(x, 16)
            for x in parts[4 : 4 + cnt]
        ]
    elif k == "WAIT_RES":
        res.wait_res[int(parts[1])] = (int(parts[2]), int(parts[3]))
    elif k == "STATS":
        tag = int(parts[1])
        d: Dict[str, Any] = {}
        for tok in parts[2:]:
            nk, nv = tok.split("=")
            d[nk] = int(nv)
        res.stats[tag] = d
    elif k == "DMA_INT":
        tag = int(parts[1])
        d = {}
        for tok in parts[2:]:
            nk, nv = tok.split("=")
            vals = nv.split(",")
            if nk in ("ch0", "ch1"):
                d[nk] = {
                    "busy": int(vals[0]),
                    "done": int(vals[1]),
                    "cur_addr": int(vals[2], 16),
                    "rem": int(vals[3]),
                    "wdone": int(vals[4]),
                    "held": int(vals[5]),
                    "undone": int(vals[6]),
                }
            elif nk == "be":
                d[nk] = {"run": int(vals[0]), "pc": int(vals[1], 16)}
            elif nk == "uio":
                d[nk] = {"out": int(vals[0], 16), "oe": int(vals[1], 16)}
            else:
                d[nk] = [int(z) for z in vals]
        res.dma_int[tag] = d
    elif k == "TOGGLES":
        tag = int(parts[1])
        res.toggles[tag] = [int(x) for x in parts[2:10]]
    elif k == "TXLOG":
        tag, tid, cnt = int(parts[1]), int(parts[2]), int(parts[3])
        res.txlog[(tag, tid)] = [int(x, 16) for x in parts[4 : 4 + cnt]]
    elif k == "LA_OBS":
        tag, cnt = int(parts[1]), int(parts[2])
        segs: List[Tuple[int, int]] = []
        for tok in parts[3 : 3 + cnt]:
            sv, sl = tok.split(":")
            segs.append((int(sv, 16), int(sl)))
        res.la_obs[tag] = segs
    elif k == "FINAL_SUMMARY":
        for tok in parts[1:]:
            nk, nv = tok.split("=")
            if nk == "total_cyc":
                res.total_cyc = int(nv)
            elif nk == "xz":
                res.xz = int(nv)
            elif nk == "od":
                res.od = int(nv)
    elif k in ("XZ_VIOLATION", "OD_VIOLATION", "ERROR:"):
        res.raw_errors.append(line)


def run_sim(cmd_text: str, case_id: str) -> SimResult:
    cmd_file = WORK / "cmds" / f"{case_id}.cmd"
    cmd_file.parent.mkdir(parents=True, exist_ok=True)
    cmd_file.write_text(cmd_text, encoding="utf-8")
    try:
        proc = subprocess.run(
            ["vvp", str(VVP_BIN), f"+CMD={cmd_file}"],
            capture_output=True,
            text=True,
            timeout=60,
        )
    finally:
        try:
            cmd_file.unlink()
        except OSError:
            pass
    res = SimResult()
    if proc.returncode != 0:
        res.raw_errors.append(f"vvp rc={proc.returncode}: {proc.stderr[:400]}")
    for line in proc.stdout.splitlines():
        _parse_sim_line(line, res)
    return res


class InteractiveVvpBridge:
    """Live Mode-0 Host SPI bridge connecting `BraavosV02Loader` directly to frozen v0.4.1 RTL."""

    def __init__(self, spi_half: int = 4) -> None:
        self.proc = subprocess.Popen(
            ["vvp", str(VVP_BIN), "+INTERACTIVE"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self.res = SimResult()
        self._cmd_ok(f"1 {spi_half} {spi_half}")
        self._cmd_ok("0 8 6 0")

    def _read_until(self, prefix: str) -> str:
        assert self.proc.stdout is not None
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError("vvp interactive process terminated unexpectedly")
            s = line.strip()
            _parse_sim_line(s, self.res)
            if s.startswith(prefix):
                return s

    def _send(self, line: str) -> None:
        assert self.proc.stdin is not None
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()

    def _cmd_ok(self, line: str) -> None:
        self._send(line)
        self._read_until("OK")

    def wait(self, cycles: int) -> None:
        if cycles > 0:
            self._cmd_ok(f"6 {cycles}")

    def set_ext(self, oe: int = 0, val: int = 0, low: int = 0) -> None:
        self._cmd_ok(f"7 {oe & 0xFF:02x} {val & 0xFF:02x} {low & 0xFF:02x}")

    def clr_stats(self) -> None:
        self._cmd_ok("10")

    def dump_stats(self, tag: int) -> None:
        self._send(f"11 {tag}")
        self._read_until(f"TOGGLES {tag}")

    def spi_handler(self, tx_bytes: bytes) -> bytes:
        n = len(tx_bytes)
        hex_str = " ".join(f"{b:02x}" for b in tx_bytes)
        self._send(f"26 {n} {hex_str}")
        line = self._read_until("RAW_SPI")
        parts = line.split()
        cnt = int(parts[1])
        return bytes(int(x, 16) for x in parts[2 : 2 + cnt])

    def close(self) -> SimResult:
        try:
            self._send("21")
            self._read_until("FINAL_SUMMARY")
            self.proc.wait(timeout=10)
        finally:
            if self.proc.poll() is None:
                self.proc.kill()
        return self.res


# =============================================================================
# Independent Python Golden Models (BE ISA & LA RLE Ring-Buffer)
# =============================================================================
def be_sim_golden(mem_init: Dict[int, int], max_steps: int = 25000) -> Tuple[Dict[int, int], List[int]]:
    """Bit-exact architectural golden model of `braavos_byte_engine.v`."""
    mem = dict(mem_init)
    r = [0] * 8
    pc = 0
    fz = fc = fn = 0
    for _ in range(max_steps):
        ir = mem.get(pc, 0) & 0xFFFF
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

        if op == 0:  # ALU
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
        elif op == 1:  # ADDI
            alu = (vs + (s6 & 0xFFFF)) & 0x1FFFF
            val = alu & 0xFFFF
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
            fc = (alu >> 16) & 1
        elif op == 2:  # LDI
            if rd != 0:
                r[rd] = i8
        elif op == 3:  # LUI
            if rd != 0:
                r[rd] = ((i8 << 8) | (vd & 0xFF)) & 0xFFFF
        elif op == 4:  # LD
            addr = (vs + s6) & 0xFFFF
            val = mem.get(addr, 0) & 0xFFFF
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
        elif op == 5:  # ST
            addr = (vs + s6) & 0xFFFF
            mem[addr] = vd & 0xFFFF
        elif op == 8:  # BR
            cond = (ir >> 8) & 0xF
            taken = {0: 1, 1: fz, 2: 1 - fz, 3: fc, 4: 1 - fc, 5: fn, 6: 1 - fn}.get(cond, 0)
            if taken:
                off = i8 - 256 if (i8 & 0x80) else i8
                pc = (pc + off) & 0x1FF
        elif op == 9:  # JAL
            if rd != 0:
                r[rd] = pc
            pc = ir & 0x1FF
        elif op == 10:  # JR
            pc = vs & 0x1FF
        elif op == 11:  # WAITEV
            pass
        elif op == 12:  # CMPI
            alu = (vd - i8) & 0x1FFFF
            val = alu & 0xFFFF
            fz = int(val == 0)
            fn = (val >> 15) & 1
            fc = (alu >> 16) & 1
        elif op == 13:  # ANDI
            val = vd & i8
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
        elif op == 14:  # SHLI / SHRI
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
            raise ValueError(f"Unsupported BE op {op} at pc={pc - 1}")
    return mem, r


def la_rle_golden(
    raw_segs: List[Tuple[int, int]],
    mode_4ch: bool,
    wrap: bool,
) -> Dict[str, Any]:
    """Independent golden RLE encoder & 512-entry ring-buffer model for `braavos_v02_la_fuzzer.v`."""
    max_run = 4096 if mode_4ch else 256
    rle_words: List[int] = []
    total_cyc = 0
    sram = [0] * 512
    wptr = 0
    wrapped = 0
    full = 0

    # Merge any adjacent identical segments (in case observer split at 65535)
    merged: List[Tuple[int, int]] = []
    for samp, length in raw_segs:
        s = (samp & 0xF) if mode_4ch else (samp & 0xFF)
        if merged and merged[-1][0] == s:
            merged[-1] = (s, merged[-1][1] + length)
        else:
            merged.append((s, length))

    for samp, length in merged:
        rem = length
        while rem > 0:
            if (not wrap) and full:
                break
            chunk = min(rem, max_run)
            word = (((chunk - 1) & 0xFFF) << 4) | (samp & 0xF) if mode_4ch else (((chunk - 1) & 0xFF) << 8) | (samp & 0xFF)
            rle_words.append(word)
            total_cyc += chunk
            sram[wptr & 0x1FF] = word
            if wrap:
                if (wptr & 0x1FF) == 511:
                    wrapped = 1
                wptr = (wptr + 1) & 0x1FF
            else:
                wptr += 1
                if wptr == 512:
                    full = 1
            rem -= chunk
        if (not wrap) and full:
            break

    chron = (sram[wptr:] + sram[:wptr]) if wrapped else sram[:wptr]
    return {
        "wptr": wptr,
        "wrapped": wrapped,
        "full": full,
        "total_cyc": total_cyc,
        "total_entries": len(rle_words),
        "chron_words": chron,
    }


def make_be_jump_at_0(target: int) -> int:
    w, _ = byteasm.assemble(f"jal r0, 0x{target:03x}", origin=0)
    return w[0]


def build_random_be_checksum_prog(
    rng: random.Random,
    origin: int,
    in_addr: int,
    out_addr: int,
    res_addr: int,
    count: int,
    passes: int = 2,
) -> List[int]:
    salt = rng.randint(1, 0xFE)
    sh1 = rng.randint(1, 5)
    sh2 = rng.randint(1, 4)
    mix_kind = rng.choice(["xor_add", "sub_xor", "or_add"])
    if mix_kind == "xor_add":
        mix = f"""
            xor r4, r3
            shli r4, {sh1}
            add r4, r3
            shri r3, {sh2}
            xor r4, r3
        """
    elif mix_kind == "sub_xor":
        mix = f"""
            add r4, r3
            shli r3, {sh1}
            sub r4, r3
            xor r4, r5
        """
    else:
        mix = f"""
            or  r6, r3
            add r4, r6
            shri r6, {sh2}
            xor r4, r6
        """
    src = f"""
        entry:
            ldi  r4, 0x{salt:02x}
            lui  r4, 0x{(salt ^ 0xA5) & 0xFF:02x}
            ldi  r7, {passes}
        outer:
            li   r1, 0x{in_addr:04x}
            li   r2, 0x{out_addr:04x}
            ldi  r5, {count}
            ldi  r6, 0x3C
        loop:
            ld   r3, [r1+0]
            {mix}
            st   r4, [r2+0]
            addi r1, r1, 1
            addi r2, r2, 1
            addi r5, r5, -1
            cmpi r5, 0
            bne  loop
            addi r7, r7, -1
            cmpi r7, 0
            bne  outer
            li   r1, 0x{res_addr:04x}
            st   r4, [r1+0]
            halt
    """
    words, _ = byteasm.assemble(src, origin=origin)
    return words


def build_clocked_tx_vliw(n_words: int, dly: int = 2) -> V02Asm:
    p = V02Asm()
    p.set_y(n_words - 1)
    p.label("wloop")
    p.insn(flow="FLOW_PULL_WAIT")
    p.rpt(body_len=2, count=16)
    p.insn(tx="TSR", ss="L1_0", dly=dly)
    p.insn(ss="L1_1", dly=dly)
    p.jnz_y("wloop", ss="L1_0", dly=1)
    p.halt(ss="L1_0")
    return p


def build_clocked_rx_vliw(n_words: int) -> V02Asm:
    p = V02Asm()
    p.set_y(n_words * 16 - 1)
    p.label("bloop")
    p.wait("WM_PIN_1", 1)
    p.insn(rx="SAMP_L0")
    p.wait("WM_PIN_0", 1)
    p.jnz_y("bloop")
    p.halt()
    return p


# =============================================================================
# CAT 11 (100 scenarios): Multi-Master SRAM #3 Storm + Dual-DMA HOLD/KEEP/UNDO +
#                         TX_PULL vs TX_UNDO + CSR_FIFO_DROP_STAT W1C Races
# =============================================================================
def run_cat11_scenario(idx: int) -> Dict[str, Any]:
    seed = 110000 + SEED_OFFSET + idx
    rng = random.Random(seed)

    # -------------------------------------------------------------------------
    # 11A (0..34): Full multi-master SRAM #3 storm + Dual-DMA HOLD/KEEP/UNDO + BE + Host SPI
    # -------------------------------------------------------------------------
    if idx < 35:
        case_id = f"cat11a_{idx:03d}_s{seed}"
        n_words = rng.choice([8, 12, 16, 20, 24, 32])
        tx_wrap = rng.randint(0, 1)
        rx_wrap = rng.randint(0, 1)
        txn_mode = rng.choice(["hold_keep", "hold_undo_resume"])
        tids = [0, 1, 2, 3]
        rng.shuffle(tids)
        tx_tid, rx_tid = tids[0], tids[1]
        wheel = rng.choice([[0, 1, 2, 3], [tx_tid, rx_tid], [tx_tid, rx_tid, tids[2]]])

        be_origin = 0x050
        be_in_addr = 0x090
        be_out_addr = 0x0A0
        be_res_addr = 0x0B0
        host_buf_addr = 0x0B8
        be_cnt = rng.randint(8, 12)

        jmp0 = make_be_jump_at_0(be_origin)
        be_prog = build_random_be_checksum_prog(rng, be_origin, be_in_addr, be_out_addr, be_res_addr, be_cnt, passes=4)
        be_in = [rng.randint(1, 0xFFFE) for _ in range(be_cnt)]

        tx_base = rng.randint(0x0E0, 0x15F - n_words)
        rx_base = (512 - rng.randint(2, min(n_words - 1, 10))) if (rx_wrap and rng.random() < 0.4) else rng.randint(0x160, 0x200 - n_words)
        tx_payload = [rng.randint(1, 0xFFFF) for _ in range(n_words)]

        be_mem_init = {0: jmp0}
        for i, w in enumerate(be_prog):
            be_mem_init[be_origin + i] = w
        for i, w in enumerate(be_in):
            be_mem_init[be_in_addr + i] = w
        be_gold, _ = be_sim_golden(be_mem_init)
        gold_be_out = [be_gold[be_out_addr + i] for i in range(be_cnt)]
        gold_be_res = be_gold[be_res_addr]

        cb = CmdBuilder()
        cb.reset(8, 6)
        cb.spi_half(2, 4)
        cb.wr(0x0000, jmp0)
        cb.wrb(be_origin, be_prog)
        cb.wrb(be_in_addr, be_in)
        for i, w in enumerate(tx_payload):
            cb.wr((tx_base + i) & 0x1FF, w)
        for i in range(n_words):
            a = (rx_base + i) & 0x1FF
            if a != 0:
                cb.wr(a, 0xBEEF ^ i)

        cb.load_vliw(tx_tid, build_clocked_tx_vliw(n_words, dly=2))
        cb.load_vliw(rx_tid, build_clocked_rx_vliw(n_words))
        cb.wrb(D.thr_csr(tx_tid, D.T_PC_CFG), [0, 0, 0x000F, 0x0300, 0, 0])
        cb.wrb(D.thr_csr(rx_tid, D.T_PC_CFG), [0, 0, (15 << 4) | (1 << 10), 0, (1 << 8) | 0, 0])
        cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, tx_tid, 0))
        cb.wr(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, tx_tid, 1))
        cb.set_wheel(wheel)

        cb.wrb(D.csr_addr(D.EXT2_DMA_BASE), [tx_base, n_words])
        cb.wrb(D.csr_addr(D.EXT2_DMA1_BASE), [rx_base, n_words])
        cb.wr(D.csr_addr(D.FIFO_DROP_STAT), 0x0FFF)
        cb.clr_stats()

        # Start BE + Dual-DMA (with initial TXN_HOLD on CH0/CH1) + VLIW simultaneously!
        if rx_wrap and rx_base + n_words > 512:
            cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
            cb.wait(18)
            cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), pack_dma_ctrl(start=1, direction=1, tid=rx_tid, wrap=rx_wrap, hold=1))
            cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=tx_tid, wrap=tx_wrap, hold=1))
            cb.wr(D.csr_addr(D.G_CTRL), (1 << rx_tid) | (1 << tx_tid))
        else:
            cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), pack_dma_ctrl(start=1, direction=1, tid=rx_tid, wrap=rx_wrap, hold=1))
            cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=tx_tid, wrap=tx_wrap, hold=1))
            cb.wr(D.csr_addr(D.G_CTRL), (1 << 8) | (1 << rx_tid) | (1 << tx_tid))

        # Concurrent Host SPI bursts to SRAM #3 + mid-burst HOLD/KEEP or quiesced UNDO/RESUME
        host_vals = [rng.randint(0, 0xFFFF) for _ in range(10)]
        for k_i, hv in enumerate(host_vals[:5]):
            cb.wr(host_buf_addr + k_i, hv)
            cb.wait(rng.randint(5, 25))

        if txn_mode == "hold_keep":
            cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), DMA_HOLD)
            cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_HOLD)
            cb.wait(rng.randint(20, 60))
            cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), DMA_KEEP)
            cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_KEEP)
        else:
            # Quiesce TX+RX threads cleanly, rollback BOTH CH0 & CH1 to base, then resume full burst!
            cb.wr(D.csr_addr(D.G_CTRL), (1 << (tx_tid + 4)) | (1 << (rx_tid + 4)))
            cb.wait(8)
            cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), DMA_UNDO | DMA_RESUME)
            cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_UNDO | DMA_RESUME)
            cb.wr(D.csr_addr(D.G_CTRL), (1 << tx_tid) | (1 << rx_tid))

        for k_i, hv in enumerate(host_vals[5:], start=5):
            cb.wr(host_buf_addr + k_i, hv)
            cb.wait(rng.randint(2, 12))

        cb.wait_until(0x000F, 35000, 1)
        cb.dump_stats(1)
        cb.rdb(host_buf_addr, len(host_vals), 10)
        cb.rdb(be_out_addr, be_cnt, 11)
        cb.rd(be_res_addr, 12)
        cb.rd(D.csr_addr(D.FIFO_DROP_STAT), 13)
        cb.dump_sram3(0, 512, 20)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if res.od != 0:
            errs.append(f"od={res.od}")
        if res.wait_res.get(1, (0, 1))[1] != 0:
            errs.append(f"timeout: {res.dma_int.get(1)}")
        sram = res.sram3.get(20, [])
        if len(sram) == 512:
            got_rx = [sram[(rx_base + i) & 0x1FF] for i in range(n_words)]
            if got_rx != tx_payload:
                errs.append(f"RX payload mismatch: got={got_rx[:6]} exp={tx_payload[:6]}")
        else:
            errs.append("missing SRAM3 dump")
        if res.rdb.get(10) != host_vals:
            errs.append("Host SPI scratch corrupted")
        if res.rdb.get(11) != gold_be_out or res.rd.get(12) != gold_be_res:
            errs.append("BE checksum mismatch")
        if res.rd.get(13, 0) != 0:
            errs.append(f"Unexpected FIFO_DROP_STAT={res.rd.get(13):#06x}")
        st = res.stats.get(1, {})
        if st.get("fptr_bad", 0) != 0:
            errs.append(f"fifo_ptr_corrupt={st.get('fptr_bad')}")
        return {
            "case_id": case_id, "category": 11, "subcat": f"11A_sram3_storm_{txn_mode}",
            "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
            "col_be_dma": st.get("col_bd", 0), "col_host_be": st.get("col_hb", 0), "errors": errs,
        }

    # -------------------------------------------------------------------------
    # 11B (35..69): Exact same-cycle TX_PULL / FLOW_PULL_WAIT vs TXN_UNDO collision
    #               while BE & Host SPI also hammer SRAM #3
    # -------------------------------------------------------------------------
    if idx < 70:
        sub_i = idx - 35
        case_id = f"cat11b_{sub_i:03d}_s{seed}"
        tid = sub_i % 4
        use_flow_pull = (sub_i % 2 == 1)
        phase = sub_i % 16
        wheel = [tid] if (sub_i % 3 != 2) else [tid, (tid + 1) & 3]
        be_origin = 0x100

        # Stage SRAM #3: 0x000..0x07F DMA TX payload (128 distinct non-zero words), 0x100.. BE busy loop
        tx_words = [0xC000 | ((sub_i << 7) ^ i) for i in range(128)]
        be_src = """
            li r7, 0x180
        lp:
            ld r2, [r7+0]
            addi r2, r2, 1
            st r2, [r7+0]
            b lp
        """
        be_words, _ = byteasm.assemble(be_src, origin=be_origin)
        # Note: BE boots at PC=0 only if started; place BE at 0x000 and TX DMA at 0x080..0x0FF!
        tx_base = 0x080
        be_words0, _ = byteasm.assemble(be_src, origin=0)

        p = V02Asm(origin=0)
        p.label("lp")
        p.rpt(body_len=2, count=120)
        if use_flow_pull:
            p.insn(flow="FLOW_PULL_WAIT", ss="L1_0")
        else:
            p.insn(tx="PULL", ss="L1_0")
        p.insn(tx="TSR", ss="L1_1")
        p.jmp("lp")

        cb = CmdBuilder()
        cb.reset(8, 6)
        cb.spi_half(2, 4)
        cb.wrb(0x0000, be_words0)
        cb.wr(0x0180, 0x1234)
        cb.wrb(tx_base, tx_words[:64])
        cb.wrb(tx_base + 64, tx_words[64:])
        cb.load_vliw(tid, p)
        cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x000F, 0x0300, 0, 0])
        cb.set_wheel(wheel)
        cb.wrb(D.csr_addr(D.EXT2_DMA_BASE), [tx_base, 0])  # len=0 => 512 words (wrap=1)
        cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=tid, wrap=1, hold=1))
        cb.wait(14)
        cb.clr_stats()
        # Launch live VLIW thread AND BE concurrently!
        cb.wr(D.csr_addr(D.G_CTRL), (1 << tid) | (1 << 8))
        cb.wait(phase)

        # Fire multiple HOLD -> UNDO|RESUME pulses across cycle parities while hitting Host SPI on SRAM #3
        for k_p in range(6):
            cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), DMA_HOLD)
            cb.wait(k_p % 2)
            cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), DMA_UNDO | DMA_RESUME)
            cb.wr(0x0190 + k_p, 0x5500 | k_p)
            cb.wait(4 + (k_p % 3))

        # Stop live thread & BE, verify clean next-frame recovery via quiesced UNDO -> 8-word burst!
        cb.wr(D.csr_addr(D.G_CTRL), (1 << (tid + 4)) | (1 << 9))
        cb.wait(6)
        cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), DMA_ABORT)
        cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), DMA_UNDO)  # no-op when not held
        cb.dump_stats(1)

        # Clean post-collision recovery burst of 12 words
        rec_words = [0x9000 | (sub_i << 4) | k for k in range(12)]
        cb.wrb(0x0120, rec_words)
        p_rec = V02Asm(origin=0)
        p_rec.set_y(11)
        p_rec.label("r")
        p_rec.insn(flow="FLOW_PULL_WAIT")
        p_rec.jnz_y("r")
        p_rec.halt()
        cb.load_vliw(tid, p_rec)
        cb.set_mon(1 << tid)
        cb.wrb(D.csr_addr(D.EXT2_DMA_BASE), [0x0120, 12])
        cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=tid, wrap=0))
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wait_until(0x0009, 4000, 2)
        cb.dump_stats(2)
        cb.rdb(0x0190, 6, 30)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        st1 = res.stats.get(1, {})
        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if res.od != 0:
            errs.append(f"od={res.od}")
        if st1.get("col_txf", 0) < 1:
            errs.append(f"Non-vacuity fail: did not hit exact TX_PULL/PULL_WAIT && txf_flush_i collision! stats={st1}")
        if st1.get("txpop_lk", 0) != 0:
            errs.append(f"txf_pop leaked {st1.get('txpop_lk')} times on txf_flush_i!")
        if st1.get("txtsr_bad", 0) != 0:
            errs.append(f"Stale FWFT word latched into TSR {st1.get('txtsr_bad')} times on txf_flush_i!")
        if st1.get("fptr_bad", 0) != 0:
            errs.append(f"FIFO pointer corruption after flush: {st1.get('fptr_bad')}")
        if res.wait_res.get(2, (0, 1))[1] != 0:
            errs.append("Post-collision recovery burst timed out")
        if res.txlog.get((2, tid), []) != rec_words:
            errs.append(f"Post-collision recovery TX words mismatch: got={res.txlog.get((2, tid))[:6]} exp={rec_words[:6]}")
        if res.rdb.get(30) != [0x5500 | k for k in range(6)]:
            errs.append("Concurrent Host SPI writes corrupted")
        return {
            "case_id": case_id, "category": 11,
            "subcat": "11B_flow_pull_wait_vs_undo" if use_flow_pull else "11B_tx_pull_vs_undo",
            "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
            "exact_collisions": st1.get("col_txf", 0), "errors": errs,
        }

    # -------------------------------------------------------------------------
    # 11C (70..99): CSR_FIFO_DROP_STAT W1C set-wins-over-clear + all 12 sources + underflow
    # -------------------------------------------------------------------------
    sub_i = idx - 70
    case_id = f"cat11c_{sub_i:03d}_s{seed}"
    race_tid = sub_i % 4
    race_b2h = (sub_i % 3 == 2)
    tx_over_mask = rng.randint(1, 0xF)
    clear_extra = rng.randint(0, 0x0FFF)

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.wr(D.csr_addr(D.FIFO_DROP_STAT), 0x0FFF)
    cb.clr_stats()

    # 1. Underflow safety: prime all 4 FIFO slots + drain, then pop empty RX FIFO & B2H + run TX_PULL on empty TX FIFO -> 0 drops, 0 X/Z
    p_uf = V02Asm(origin=0)
    p_uf.insn(rx="PUSH")
    p_uf.insn(rx="PUSH")
    p_uf.insn(rx="PUSH")
    p_uf.insn(rx="PUSH")
    p_uf.insn(tx="PULL")  # underflow empty TX FIFO
    p_uf.insn(tx="PULL")  # second underflow on empty TX FIFO
    p_uf.halt()
    cb.load_vliw(race_tid, p_uf)
    cb.set_wheel([race_tid])
    cb.wr(D.csr_addr(D.G_CTRL), 1 << race_tid)
    cb.wait(25)
    for k_d in range(4):
        cb.rd(D.thr_csr(race_tid, D.T_RXDATA), 50 + k_d)  # drain 4 primed words (cnt -> 0)
    cb.rd(D.thr_csr(race_tid, D.T_RXDATA), 11)            # true underflow pop on empty RX FIFO (cnt stays 0)
    be_prime_w, _ = byteasm.assemble(
        "li r2, 0x33\nout r2, 0xB0\nout r2, 0xB0\nout r2, 0xB0\nout r2, 0xB0\nhalt", origin=0
    )
    cb.wrb(0x0000, be_prime_w)
    cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
    cb.wait(80)
    for k_d in range(4):
        cb.rd(D.csr_addr(D.MB_DATA), 60 + k_d)            # drain 4 primed B2H words (cnt -> 0)
    cb.rd(D.csr_addr(D.MB_DATA), 14)                      # true underflow pop on empty B2H (cnt stays 0)
    cb.rd(D.csr_addr(D.FIFO_DROP_STAT), 15)

    # 2. Trigger selected TX overflows + H2B overflow + DMA_CFG_ERR0/1
    for t in range(4):
        if (tx_over_mask >> t) & 1:
            for k in range(5):
                cb.wr(D.thr_csr(t, D.T_TXDATA), 0x3000 | (t << 4) | k)
    for k in range(5):
        cb.wr(D.csr_addr(D.MB_DATA), 0x4000 | k)
    # Trigger DMA_CFG_ERR0 (wrap=0 overshoot) & DMA_CFG_ERR1 (pair_mode RX tid=1)
    cb.wrb(D.csr_addr(D.EXT2_DMA_BASE), [0x1FE, 6])
    cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=(race_tid + 1) & 3, wrap=0))
    cb.wr(D.csr_addr(D.PAIR_CTRL), (8 << 8) | 1)
    cb.wrb(D.csr_addr(D.EXT2_DMA1_BASE), [0x010, 4])
    cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), pack_dma_ctrl(start=1, direction=1, tid=1, wrap=0))
    cb.wr(D.csr_addr(D.PAIR_CTRL), 0)
    cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), DMA_ABORT)
    cb.rd(D.csr_addr(D.FIFO_DROP_STAT), 16)

    # 3. Exact same-cycle W1C set-wins-over-clear race!
    if race_b2h:
        # BE hammers B2H every few cycles; flood B2H full then issue W1C across multiple phases
        be_flood_src = """
            li r2, 0x55
        lp:
            out r2, 0xB0
            out r2, 0xB0
            out r2, 0xB0
            out r2, 0xB0
            b lp
        """
        be_w, _ = byteasm.assemble(be_flood_src, origin=0)
        cb.wrb(0x0000, be_w)
        cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
        cb.wait(90)
        # Also keep RX0 flooding every single cycle on Turbo wheel to guarantee 100% same-cycle race hit!
        p_flood = V02Asm(origin=0)
        p_flood.label("lp")
        p_flood.rpt(body_len=1, count=120)
        p_flood.insn(rx="PUSH")
        p_flood.jmp("lp")
        cb.load_vliw(race_tid, p_flood)
        cb.set_wheel([race_tid])
        cb.wr(D.csr_addr(D.G_CTRL), 1 << race_tid)
        cb.wait(16)
        race_bit = (1 << (4 + race_tid))
        w1c_mask = race_bit | D.DROP_B2H | (clear_extra & 0x0FFF)
        for ph in range(6):
            cb.wait(ph % 3)
            cb.wr(D.csr_addr(D.FIFO_DROP_STAT), w1c_mask)
        cb.wr(D.csr_addr(D.G_CTRL), 0x00F0 | (1 << 9))
    else:
        p_flood = V02Asm(origin=0)
        p_flood.label("lp")
        p_flood.rpt(body_len=1, count=120)
        p_flood.insn(rx="PUSH")
        p_flood.jmp("lp")
        cb.load_vliw(race_tid, p_flood)
        cb.set_wheel([race_tid])
        cb.wr(D.csr_addr(D.G_CTRL), 1 << race_tid)
        cb.wait(16)  # RX FIFO full, dropping EVERY cycle!
        race_bit = 1 << (4 + race_tid)
        w1c_mask = race_bit | (clear_extra & ~0)
        cb.wr(D.csr_addr(D.FIFO_DROP_STAT), w1c_mask)
        cb.wr(D.csr_addr(D.G_CTRL), 0x00F0)

    cb.rd(D.csr_addr(D.FIFO_DROP_STAT), 17)
    # Clear cleanly now that flood stopped -> must become 0!
    cb.wr(D.csr_addr(D.FIFO_DROP_STAT), 0x0FFF)
    cb.rd(D.csr_addr(D.FIFO_DROP_STAT), 18)
    cb.dump_stats(1)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(1, {})
    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.rd.get(15, 0) != 0:
        errs.append(f"Underflow spuriously set FIFO_DROP_STAT={res.rd.get(15):#06x}")
    exp_pre = tx_over_mask | D.DROP_H2B | D.DMA_CFG_ERR0 | D.DMA_CFG_ERR1
    got_pre = res.rd.get(16, 0)
    if (got_pre & exp_pre) != exp_pre:
        errs.append(f"Missing expected drop bits: got={got_pre:#06x} exp_subset={exp_pre:#06x}")
    if st.get("w1c_hit", 0) < 1:
        errs.append("Non-vacuity fail: did not hit exact same-cycle W1C vs FIFO drop event!")
    if st.get("w1c_lost", 0) != 0:
        errs.append(f"W1C clear LOST {st.get('w1c_lost')} same-cycle drop event(s)!")
    if (res.rd.get(17, 0) & race_bit) == 0:
        errs.append(f"Race bit {race_bit:#x} not retained in FIFO_DROP_STAT={res.rd.get(17):#06x}")
    if res.rd.get(18, 0) != 0:
        errs.append(f"Post-stop W1C clear failed: got={res.rd.get(18):#06x}")
    return {
        "case_id": case_id, "category": 11, "subcat": "11C_fifo_drop_w1c_race",
        "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
        "w1c_race_hits": st.get("w1c_hit", 0), "errors": errs,
    }


# =============================================================================
# CAT 12 (80 scenarios): Adversarial CSR_PIN_OD_MASK Post-Mux Clamp
# =============================================================================
def run_cat12_scenario(idx: int) -> Dict[str, Any]:
    seed = 120000 + SEED_OFFSET + idx
    rng = random.Random(seed)
    subcat = "12A_all_layers_static" if idx < 30 else ("12B_live_mask_toggles" if idx < 55 else "12C_mid_override_resets")
    case_id = f"cat12_{subcat[:3]}_{idx:03d}_s{seed}"

    preset_masks = [0xFF, 0x01, 0x80, 0xAA, 0x55, 0x0F, 0xF0, 0x07, 0xE0, 0xDB]
    od_mask = preset_masks[idx % len(preset_masks)] if idx < 20 else rng.randint(1, 0xFF)

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)

    # Check CSR_HW_REV == 0x0401 and upper-byte masking of CSR_PIN_OD_MASK
    cb.rd(D.csr_addr(D.HW_REV), 1)
    cb.wr(D.csr_addr(D.PIN_OD_MASK), 0xFF00 | od_mask)
    cb.rd(D.csr_addr(D.PIN_OD_MASK), 2)

    # Route T0 lanes 0..3 -> uio[0..3], T1 lanes 0..3 -> uio[4..7], deliberately raw push-pull (od_mask=0 in T_LANECFG!)
    for p_i in range(4):
        cb.wr(D.csr_addr(D.PINSEL_BASE + p_i), D.pinsel_val(1, 0, p_i))
        cb.wr(D.csr_addr(D.PINSEL_BASE + 4 + p_i), D.pinsel_val(1, 1, p_i))

    # VLIW program toggling ALL 4 lanes aggressively between push-pull HIGH and LOW
    p_drv = V02Asm(origin=0)
    p_drv.label("lp")
    p_drv.insn(tx="C1", oe="L0_DRV", ss="L1_1")
    p_drv.insn(tx="L2_1", ss="L3_1")
    p_drv.insn(tx="C0", oe="L0_DRV", ss="L1_0")
    p_drv.insn(tx="L2_0", ss="L3_0")
    p_drv.jmp("lp")

    cb.load_vliw(0, p_drv)
    cb.load_vliw(1, p_drv)
    cb.wrb(D.thr_csr(0, D.T_PC_CFG), [0, 0, 0x000F, 0x0F00, 0, 0])
    cb.wrb(D.thr_csr(1, D.T_PC_CFG), [0, 0, 0x000F, 0x0F00, 0, 0])
    cb.set_wheel([0, 1])

    cb.clr_stats()
    cb.wr(D.csr_addr(D.G_CTRL), 0x0003)  # Start T0 & T1
    cb.wait(16)

    # Layer 2: TCAM Reflex hold HIGH and pulse HIGH on masked pins!
    masked_pins = [p for p in range(8) if (od_mask >> p) & 1]
    tcam_pin = rng.choice(masked_pins)
    tcam_hold = D.pack_tcam_act(pin=tcam_pin, drv_en=1, out_val=1, oe_val=1, hold=1, en=1)
    cb.wrb(D.tcam_csr(0, 0), [0x0000, 0x0000, tcam_hold])
    cb.wr(D.csr_addr(D.TCAM_CTRL), 0x0001)
    cb.wait(12)
    tcam_pulse = D.pack_tcam_act(pin=rng.choice(masked_pins), drv_en=1, out_val=1, oe_val=1, hold=0, en=1)
    cb.wr(D.tcam_csr(0, 2), tcam_pulse)
    cb.wait(10)

    # Layer 3: LA Deterministic Glitch Fuzzer (FORCE_1 and INVERT on masked pins)
    fuzz_pin = rng.choice(masked_pins)
    fuzz_op = rng.choice([D.FUZZ_FORCE_1, D.FUZZ_INVERT])
    cb.wrb(D.csr_addr(D.FUZZ_DLY_LO), [0, 0])
    cb.wr(D.csr_addr(D.FUZZ_CTRL), (1 << 0) | (fuzz_pin << 3) | (fuzz_op << 6) | (40 << 8))
    cb.wait(12)

    # Layer 4: Ext3 Autonomous Fuzzer (STUCK1 / BITFLIP / PULSE_SHORTEN(idle_pol=1)) on masked pins
    ext3_mode = rng.choice([D.EXT3_FMODE_STUCK1, D.EXT3_FMODE_BITFLIP, D.EXT3_FMODE_PULSE_SHORTEN])
    cb.wr(D.csr_addr(D.EXT3_PIN_MASK), od_mask | (4 << 8))
    cb.wr(D.csr_addr(D.EXT3_DELAY), 0)
    cb.wr(D.csr_addr(D.EXT3_WIDTH), 40)
    ext3_ctrl = (1 << 0) | (1 << 3) | (ext3_mode << 4) | (1 << 9)
    cb.wr(D.csr_addr(D.EXT3_CTRL), ext3_ctrl)
    cb.wait(16)

    if subcat == "12B_live_mask_toggles":
        # Dynamically toggle CSR_PIN_OD_MASK 6 times while all 4 layers are firing!
        toggle_seq = [0xFF, 0x00, 0xAA, 0x55, rng.randint(1, 0xFE), od_mask]
        for nm in toggle_seq:
            cb.wr(D.csr_addr(D.PIN_OD_MASK), nm)
            # Re-fire LA fuzzer & Ext3 during toggle storm
            cb.wr(D.csr_addr(D.FUZZ_CTRL), (1 << 0) | (rng.randint(0, 7) << 3) | (D.FUZZ_FORCE_1 << 6) | (25 << 8))
            cb.wr(D.csr_addr(D.EXT3_CTRL), (1 << 0) | (D.EXT3_FMODE_STUCK1 << 4) | (1 << 9))
            cb.wait(rng.randint(6, 18))
        cb.rd(D.csr_addr(D.PIN_OD_MASK), 3)
    elif subcat == "12C_mid_override_resets":
        # Assert hard rst_n=0 RIGHT IN THE MIDDLE of all 4 active push-pull HIGH layers with keep_od_watch=1!
        cb.reset(low=rng.randint(4, 12), post=6, keep_od_watch=1)
        cb.rd(D.csr_addr(D.PIN_OD_MASK), 3)
        cb.rd(D.csr_addr(D.HW_REV), 4)
        # Re-arm OD mask and verify clean post-reset operation
        cb.wr(D.csr_addr(D.PIN_OD_MASK), od_mask)
        cb.wr(D.csr_addr(D.EXT3_PIN_MASK), od_mask | (2 << 8))
        cb.wr(D.csr_addr(D.EXT3_WIDTH), 15)
        cb.wr(D.csr_addr(D.EXT3_CTRL), (1 << 0) | (D.EXT3_FMODE_STUCK1 << 4) | (1 << 9))
        cb.wait(20)

    cb.dump_stats(1)
    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(1, {})

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.od != 0:
        errs.append(f"POST-MUX OD CLAMP VIOLATED {res.od} times!")
    if res.rd.get(1) != 0x0401:
        errs.append(f"HW_REV mismatch: {res.rd.get(1):#06x}")
    if res.rd.get(2) != od_mask:
        errs.append(f"PIN_OD_MASK readback mismatch: got={res.rd.get(2):#06x} exp={od_mask:#06x}")
    if st.get("od_int", 0) < 1:
        errs.append("Non-vacuity fail: post-mux OD clamp never intercepted a live push-pull HIGH!")
    if st.get("od_lo", 0) < 1:
        errs.append("Non-vacuity fail: masked pins never drove LOW (oe=1, out=0)!")
    if od_mask != 0xFF and subcat == "12A_all_layers_static" and st.get("od_hi", 0) < 1:
        errs.append("Non-vacuity fail: unmasked pins never drove push-pull HIGH!")
    if subcat == "12B_live_mask_toggles" and res.rd.get(3) != od_mask:
        errs.append(f"Post-toggle PIN_OD_MASK mismatch: {res.rd.get(3):#06x}")
    if subcat == "12C_mid_override_resets":
        if res.rd.get(3) != 0x0000:
            errs.append(f"Post-reset PIN_OD_MASK did not clear to 0: {res.rd.get(3):#06x}")
        if res.rd.get(4) != 0x0401:
            errs.append(f"Post-reset HW_REV mismatch: {res.rd.get(4):#06x}")

    return {
        "case_id": case_id, "category": 12, "subcat": subcat,
        "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
        "od_mask": f"0x{od_mask:02x}", "clamp_intercepts": st.get("od_int", 0), "errors": errs,
    }


# =============================================================================
# CAT 13 (80 scenarios): Logic Analyzer Wrap-Mode Chaos
# =============================================================================
def run_cat13_scenario(idx: int) -> Dict[str, Any]:
    seed = 130000 + SEED_OFFSET + idx
    rng = random.Random(seed)

    # 13A (0..27): Exact boundary pointer stops (509, 510, 511, 512/0, 513/1, 514/2)
    # 13B (28..53): Multi-wrap chaos (2x..4x wraps) + RLE max-run splits + re-arm wrap clear
    # 13C (54..79): Concurrent CLC/TCAM/Ext3/pattern triggers + src_uo mode across wrap
    if idx < 28:
        subcat = "13A_exact_boundary_stops"
        target_entries = [509, 510, 511, 512, 513, 514][idx % 6]
        mode_4ch = (idx % 2 == 0)
        wrap = 1
        trig_mode = "immediate"
        src_uo = 0
        force_maxrun_split = False
    elif idx < 54:
        subcat = "13B_multi_wrap_and_splits"
        sub_i = idx - 28
        presets = [512, 513, 1023, 1024, 1025, 1120, 1535, 1536, 1537]
        target_entries = presets[sub_i] if sub_i < len(presets) else rng.randint(550, 1650)
        mode_4ch = (sub_i % 2 == 1)
        wrap = 0 if (sub_i in (24, 25)) else 1
        trig_mode = "immediate"
        src_uo = 0
        force_maxrun_split = (not mode_4ch) and (sub_i % 3 == 0)
    else:
        subcat = "13C_clc_tcam_trig_and_src_uo"
        sub_i = idx - 54
        target_entries = rng.choice([510, 511, 512, 513, 600, 777, 1024])
        mode_4ch = (sub_i % 2 == 0)
        wrap = 1
        trig_mode = ["clc", "tcam", "pattern", "ext3"][sub_i % 4]
        src_uo = 1 if (sub_i % 5 == 0 and trig_mode == "pattern") else 0
        force_maxrun_split = False

    case_id = f"cat13_{subcat[:3]}_{idx:03d}_s{seed}"
    mask_s = 0x0F if mode_4ch else 0xFF

    # Build deterministic transition pattern with exactly `target_entries` distinct runs
    # (initial value held while arming/triggering + target_entries-1 transitions)
    init_val = 0x00 if trig_mode != "pattern" else 0x05
    if trig_mode == "clc":
        init_val = 0x00  # uio[0]=0 initially, then rises 0->1 to fire CLC0!
    elif trig_mode in ("tcam", "ext3"):
        init_val = 0x01  # uio[0]=1 initially, then falls 1->0 to fire TCAM0 / Ext3!

    segs: List[Tuple[int, int]] = []
    cur_v = init_val
    # First entry after trigger:
    if trig_mode == "clc":
        # Trigger sample is bit0=1 (0x01)
        cur_v = 0x01
        segs.append((cur_v, rng.randint(1, 3)))
    elif trig_mode in ("tcam", "ext3"):
        cur_v = 0x00
        segs.append((cur_v, rng.randint(1, 3)))
    elif trig_mode == "pattern":
        cur_v = 0x0A
        segs.append((cur_v, rng.randint(1, 3)))

    n_transitions = target_entries - 1
    for step in range(n_transitions):
        nxt = rng.randint(0, mask_s)
        if (nxt & mask_s) == (cur_v & mask_s):
            nxt = (cur_v ^ (1 + (step % (3 if mode_4ch else 7)))) & mask_s
        cur_v = nxt
        if force_maxrun_split and step == 10:
            # Force >256 cycle run in 8-ch mode to exercise RLE max-run splitting!
            segs.append((cur_v, 310))
        else:
            segs.append((cur_v, rng.randint(1, 3)))

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)

    # Set initial pin levels BEFORE arming LA
    cb.set_ext(oe=0xFF, val=init_val, low=0)
    cb.wait(6)

    if src_uo:
        # Run T0 driving uo_proto[0] on pin 8 so src_uo observes live VLIW uo_proto!
        p_uo = V02Asm(origin=0)
        p_uo.label("lp")
        p_uo.insn(tx="C1", oe="L0_DRV", dly=2)
        p_uo.insn(tx="C0", oe="L0_DRV", dly=2)
        p_uo.jmp("lp")
        cb.load_vliw(0, p_uo)
        cb.wrb(D.thr_csr(0, D.T_PC_CFG), [0, 0, 0x000F, 0x0100, 0, 0])
        cb.wr(D.csr_addr(D.PINSEL_BASE + 8), D.pinsel_val(1, 0, 0))
        cb.set_wheel([0])
        cb.wr(D.csr_addr(D.G_CTRL), 1 << 0)

    if trig_mode == "clc":
        # CLC0 fires when uio[0]==1 (sustain=1)
        lut_in0 = D.make_lut4(lambda a, b, c, d: a == 1)
        cb.wrb(D.clc_csr(0, 0), [lut_in0, 0x0000, (1 << 0) | (1 << 1)])
    elif trig_mode == "tcam":
        # TCAM rule 0 fires trap when uio[0]==0 -> clc_tcam_event triggers LA!
        act_t = D.pack_tcam_act(trap_en=1, trap_tid=0, en=1)
        cb.wrb(D.tcam_csr(0, 0), [0x0000, 0x0001, act_t])
        cb.wr(D.csr_addr(D.TCAM_CTRL), 0x0001)
    elif trig_mode == "ext3":
        # TCAM rule 0 hit triggers Ext3 -> Ext3 pulses la_trig_o into LA!
        act_e = D.pack_tcam_act(en=1)
        cb.wrb(D.tcam_csr(0, 0), [0x0000, 0x0001, act_e])
        cb.wr(D.csr_addr(D.TCAM_CTRL), 0x0001)
        cb.wr(D.csr_addr(D.EXT3_TRIG_MASK), 0x0001)
        cb.wr(D.csr_addr(D.EXT3_PIN_MASK), 0x0000 | (1 << 8))
        cb.wr(D.csr_addr(D.EXT3_DELAY), 0)
        cb.wr(D.csr_addr(D.EXT3_WIDTH), 2)
        cb.wr(D.csr_addr(D.EXT3_CTRL), (1 << 0) | (D.EXT3_LATRIG_ON_COND << 7))
    elif trig_mode == "pattern":
        cb.wr(D.csr_addr(D.LA_TRIG), (0x0F << 8) | 0x0A)

    la_ctrl_base = ((1 if mode_4ch else 0) << 2) | ((1 if trig_mode != "immediate" else 0) << 3) | \
                   ((1 if trig_mode in ("clc", "tcam", "ext3") else 0) << 4) | (src_uo << 5) | (wrap << 6)

    cb.clr_stats()
    cb.la_obs_ctrl(1)
    cb.wr(D.csr_addr(D.LA_CTRL), la_ctrl_base | 1)  # ARM!
    if trig_mode == "immediate":
        cb.wait_until(0x0010, 50, 1)  # wait for la_running
    else:
        cb.wait(4)

    # Drive all segments at 60 MHz (holding final segment steady for stop_cmd flush)
    cb.la_drive(segs)
    cb.wait(3)
    # Issue stop_cmd to flush open final RLE run!
    cb.wr(D.csr_addr(D.LA_CTRL), la_ctrl_base | (1 << 1))
    cb.wait(3)
    cb.stop_pulse()
    if src_uo:
        cb.wr(D.csr_addr(D.G_CTRL), 0x00F0)

    cb.rd(D.csr_addr(D.LA_STAT), 10)
    cb.rd(D.csr_addr(D.LA_CYC_LO), 11)
    cb.rd(D.csr_addr(D.LA_CYC_HI), 12)
    cb.dump_la_obs(13)
    # Cross-check a live 32-word Host SPI burst read + full 512-word SRAM #4 dump
    spi_chk_off = rng.choice([0, 16, 240, 480])
    cb.rdb(D.LA_SRAM_BASE + spi_chk_off, 32, 101)
    cb.dump_sram4(0, 512, 100)

    # Verify re-arm clears la_wrapped to 0!
    cb.la_obs_ctrl(0)
    cb.wr(D.csr_addr(D.LA_CTRL), (1 << 0) | (1 << 2) | (1 << 6))
    cb.wr(D.csr_addr(D.LA_CTRL), (1 << 1) | (1 << 2) | (1 << 6))
    cb.rd(D.csr_addr(D.LA_STAT), 20)
    cb.dump_stats(1)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)

    stat = res.rd.get(10, 0)
    wptr = stat & 0x3FF
    wrapped = 1 if (stat & D.LA_STAT_WRAPPED) else 0
    done = 1 if (stat & D.LA_STAT_DONE) else 0
    full = 1 if (stat & D.LA_STAT_FULL) else 0
    running = 1 if (stat & D.LA_STAT_RUNNING) else 0
    armed = 1 if (stat & D.LA_STAT_ARMED) else 0
    hw_cyc = ((res.rd.get(12, 0) & 0xFF) << 16) | res.rd.get(11, 0)

    sram4 = res.sram4.get(100, [])
    spi_win = res.rdb.get(101, [])
    if len(sram4) == 512 and spi_win != sram4[spi_chk_off : spi_chk_off + 32]:
        errs.append(f"Host SPI SRAM #4 burst mismatch at offset {spi_chk_off:#05x}")

    obs_segs = res.la_obs.get(13, [])
    gold = la_rle_golden(obs_segs, mode_4ch=mode_4ch, wrap=bool(wrap))

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.od != 0:
        errs.append(f"od={res.od}")
    if done != 1 or running != 0 or armed != 0:
        errs.append(f"Bad post-stop LA_STAT={stat:#06x} (done={done} run={running} arm={armed})")
    if not obs_segs:
        errs.append(f"Non-vacuity fail: LA never triggered/recorded (trig_mode={trig_mode})!")
    if wptr != gold["wptr"]:
        errs.append(f"wptr mismatch: hw={wptr} gold={gold['wptr']} (entries={gold['total_entries']})")
    if wrapped != gold["wrapped"]:
        errs.append(f"wrapped bit mismatch: hw={wrapped} gold={gold['wrapped']} (entries={gold['total_entries']})")
    if full != gold["full"]:
        errs.append(f"full bit mismatch: hw={full} gold={gold['full']}")
    if hw_cyc != (gold["total_cyc"] & 0xFFFFFF):
        errs.append(f"total_cyc mismatch: hw={hw_cyc} gold={gold['total_cyc']}")

    if len(sram4) == 512:
        hw_chron = (sram4[wptr:] + sram4[:wptr]) if wrapped else sram4[:wptr]
        if hw_chron != gold["chron_words"]:
            for mi_idx, (hw_w, g_w) in enumerate(zip(hw_chron, gold["chron_words"])):
                if hw_w != g_w:
                    errs.append(
                        f"Chronological RLE word[{mi_idx}] mismatch (wptr={wptr}, wrapped={wrapped}): "
                        f"hw={hw_w:#06x} gold={g_w:#06x}"
                    )
                    break
            else:
                errs.append(f"Chronological length mismatch: hw={len(hw_chron)} gold={len(gold['chron_words'])}")
    else:
        errs.append(f"Incomplete SRAM #4 readback: {len(sram4)}")

    # For 13A exact boundary tests, verify we hit the EXACT target boundary wptr/wrapped!
    if subcat == "13A_exact_boundary_stops":
        exp_wptr = target_entries % 512
        exp_wrap = 1 if target_entries >= 512 else 0
        if wptr != exp_wptr or wrapped != exp_wrap:
            errs.append(
                f"13A boundary miss: target_entries={target_entries} exp=({exp_wptr},{exp_wrap}) got=({wptr},{wrapped})"
            )

    if (res.rd.get(20, 0) & D.LA_STAT_WRAPPED) != 0:
        errs.append(f"Re-arm did not clear la_wrapped: stat={res.rd.get(20):#06x}")

    return {
        "case_id": case_id, "category": 13, "subcat": subcat,
        "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
        "wptr": wptr, "wrapped": wrapped, "total_entries": gold["total_entries"],
        "trig_mode": trig_mode, "errors": errs,
    }


# =============================================================================
# CAT 14 (80 scenarios): Byte Engine Soft-Reset Drain Races
# =============================================================================
def run_cat14_scenario(idx: int) -> Dict[str, Any]:
    seed = 140000 + SEED_OFFSET + idx
    rng = random.Random(seed)
    phase = idx % 20

    if idx < 20:
        subcat = "14A_inflight_sram_read_prefetch"
    elif idx < 40:
        subcat = "14B_redirect_branch_storm"
    elif idx < 60:
        subcat = "14C_host_spi_burst_collision"
    else:
        subcat = "14D_active_dma_sram3_race"

    case_id = f"cat14_{subcat[:3]}_{idx:03d}_s{seed}"

    # Phase 1 hostile BE program depending on subcat
    if subcat == "14A_inflight_sram_read_prefetch":
        p1_src = """
            li   r1, 0xAA
            lui  r1, 0x55
            li   r2, 0xBB
            li   r3, 0xCC
            li   r4, 0xDD
            li   r5, 0xEE
            li   r6, 0xFF
            li   r7, 0x120
        lp:
            ld   r2, [r7+0]
            add  r1, r2
            ld   r3, [r7+1]
            in   r4, 0x81
            xor  r1, r3
            b    lp
        """
        p1_words, _ = byteasm.assemble(p1_src, origin=0)
    elif subcat == "14B_redirect_branch_storm":
        p1_src = """
            li   r1, 0x77
            lui  r1, 0x66
            li   r2, 0x22
            li   r3, 0x33
            li   r4, 0x44
            li   r5, 0x55
            li   r6, 0x10
        lp:
            jal  r7, sub1
            cmpi r6, 0
            bne  lp
            b    lp
        sub1:
            add  r1, r2
            xor  r3, r4
            jr   r7
        """
        p1_words, _ = byteasm.assemble(p1_src, origin=0)
    else:
        p1_src = """
            li   r1, 0x11
            lui  r1, 0x99
            li   r2, 0x22
            li   r3, 0x33
            li   r4, 0x44
            li   r5, 0x55
            li   r6, 0x66
            li   r7, 0x120
        lp:
            ld   r2, [r7+0]
            add  r1, r2
            st   r1, [r7+2]
            ld   r3, [r7+1]
            xor  r4, r3
            b    lp
        """
        p1_words, _ = byteasm.assemble(p1_src, origin=0)

    # Phase 2 verification program: boots at 0x0000 -> jal r0, 0x040 (preserves r1..r7!),
    # then IMMEDIATELY dumps r1..r7 to 0x0010..0x0016 (signed s6 offsets +16..+22 <= +31!) BEFORE touching them,
    # then runs randomized checksum over 0x00D0..0x00D7 -> 0x00E0..0x00E7 + result at 0x00F0.
    be_in = [rng.randint(1, 0xFFFE) for _ in range(8)]
    salt = rng.randint(1, 0xFE)
    p2_origin = 0x040
    p2_jmp0 = make_be_jump_at_0(p2_origin)
    p2_src = f"""
            st   r1, [r0+0x10]
            st   r2, [r0+0x11]
            st   r3, [r0+0x12]
            st   r4, [r0+0x13]
            st   r5, [r0+0x14]
            st   r6, [r0+0x15]
            st   r7, [r0+0x16]
            ldi  r4, 0x{salt:02x}
            lui  r4, 0x{(salt ^ 0x5A) & 0xFF:02x}
            li   r1, 0x00D0
            li   r2, 0x00E0
            ldi  r5, 8
        lp2:
            ld   r3, [r1+0]
            xor  r4, r3
            shli r4, 2
            add  r4, r3
            st   r4, [r2+0]
            addi r1, r1, 1
            addi r2, r2, 1
            addi r5, r5, -1
            cmpi r5, 0
            bne  lp2
            li   r1, 0x00F0
            st   r4, [r1+0]
            halt
    """
    p2_words, _ = byteasm.assemble(p2_src, origin=p2_origin)
    p2_mem = {0: p2_jmp0}
    for i, w in enumerate(p2_words):
        p2_mem[p2_origin + i] = w
    for i, w in enumerate(be_in):
        p2_mem[0x00D0 + i] = w
    p2_gold, _ = be_sim_golden(p2_mem)
    gold_out = [p2_gold[0x00E0 + i] for i in range(8)]
    gold_res = p2_gold[0x00F0]

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.wrb(0x0000, p1_words)
    cb.wrb(0x0120, [0xCAFE, 0xBABE, 0x0000])
    cb.wrb(0x00D0, be_in)
    cb.wr(0x00F0, 0xBEEF)

    dma_payload: List[int] = []
    if subcat == "14D_active_dma_sram3_race":
        dma_n = 20
        dma_tx_base = 0x140
        dma_rx_base = 0x180
        dma_payload = [rng.randint(1, 0xFFFF) for _ in range(dma_n)]
        cb.wrb(dma_tx_base, dma_payload)
        cb.wrb(dma_rx_base, [0xAAAA] * dma_n)
        cb.load_vliw(0, build_clocked_tx_vliw(dma_n, dly=2))
        cb.load_vliw(1, build_clocked_rx_vliw(dma_n))
        cb.wrb(D.thr_csr(0, D.T_PC_CFG), [0, 0, 0x000F, 0x0300, 0, 0])
        cb.wrb(D.thr_csr(1, D.T_PC_CFG), [0, 0, (15 << 4) | (1 << 10), 0, (1 << 8) | 0, 0])
        cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
        cb.wr(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))
        cb.set_wheel([0, 1])
        cb.wrb(D.csr_addr(D.EXT2_DMA_BASE), [dma_tx_base, dma_n])
        cb.wrb(D.csr_addr(D.EXT2_DMA1_BASE), [dma_rx_base, dma_n])

    cb.clr_stats()
    # Launch Phase 1 BE (+ DMA if 14D)
    if subcat == "14D_active_dma_sram3_race":
        cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), pack_dma_ctrl(start=1, direction=1, tid=1, wrap=0))
        cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=0, wrap=0))
        cb.wr(D.csr_addr(D.G_CTRL), (1 << 8) | 0x0003)
    else:
        cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)

    cb.wait(16 + phase)

    host_sentinels = [rng.randint(1, 0xFFFF) for _ in range(8)]
    if subcat == "14C_host_spi_burst_collision":
        # Hammer Host SPI writes/reads right up to, across, and immediately after live BE soft-reset!
        cb.wrb(0x0160, host_sentinels[:4])
        cb.rdb(0x0160, 4, 40)
        cb.wr(D.csr_addr(D.G_CTRL), (1 << 10) | (1 << 9))  # LIVE 1-cycle soft-reset + stop!
        cb.wrb(0x0164, host_sentinels[4:])
        cb.rdb(0x0160, 8, 41)
        cb.rd(D.csr_addr(D.G_ID), 42)
        cb.rd(D.csr_addr(D.HW_REV), 43)
    else:
        # LIVE 1-cycle G_CTRL[10] soft-reset WHILE be_run=1 (no prior drain!) + stop
        cb.wr(D.csr_addr(D.G_CTRL), (1 << 10) | (1 << 9))
        cb.rd(D.csr_addr(D.G_ID), 42)
        cb.rd(D.csr_addr(D.HW_REV), 43)

    # Also test a SECOND live soft-reset while BE is still running (be_run stays 1!) before loading Phase 2
    if phase % 2 == 1:
        cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
        cb.wait(10 + (phase % 7))
        cb.wr(D.csr_addr(D.G_CTRL), 1 << 10)  # Reset while be_run stays 1!
        cb.wait(4)
        cb.wr(D.csr_addr(D.G_CTRL), (1 << 10) | (1 << 9))  # Reset + stop

    # Plant non-zero sentinels at 0x0010..0x0016, load Phase 2 at 0x0000/0x0040, and run to HALT
    cb.wrb(0x0010, [0xDEAD] * 7)
    cb.wr(0x0000, p2_jmp0)
    cb.wrb(p2_origin, p2_words)
    cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
    cb.wait_until(0x000F if subcat == "14D_active_dma_sram3_race" else 0x0004, 25000, 1)
    cb.dump_stats(1)
    cb.rdb(0x0010, 7, 10)   # Pre-init r1..r7 dump (MUST be all zeros!)
    cb.rdb(0x00E0, 8, 11)   # Phase 2 output array
    cb.rd(0x00F0, 12)       # Phase 2 checksum
    if subcat == "14D_active_dma_sram3_race":
        cb.rdb(0x0180, len(dma_payload), 15)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(1, {})

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.od != 0:
        errs.append(f"od={res.od}")
    if res.wait_res.get(1, (0, 1))[1] != 0:
        errs.append("Phase 2 BE (or DMA) timed out after soft-reset")
    if res.rd.get(42) != 0xC402 or res.rd.get(43) != 0x0401:
        errs.append(f"Host SPI read corrupted across be_rst_req: G_ID={res.rd.get(42):#06x} REV={res.rd.get(43):#06x}")
    if st.get("berst", 0) < 1:
        errs.append("Non-vacuity fail: never observed be_rst_req!")
    if st.get("br_zgnt", 0) != 0:
        errs.append(f"Zombie be_gnt fired during be_rst_req: {st.get('br_zgnt')}")
    if st.get("br_stale", 0) != 0:
        errs.append(f"Stale rd_by_be leaked across be_rst_req: {st.get('br_stale')}")
    if st.get("br_pcbad", 0) != 0:
        errs.append(f"BE PC/pf_in_flight non-zero right after be_rst_req: {st.get('br_pcbad')}")
    if res.rdb.get(10) != [0] * 7:
        errs.append(f"STALE REGISTER WRITEBACK into restarted BE! r1..r7={res.rdb.get(10)}")
    if res.rdb.get(11) != gold_out or res.rd.get(12) != gold_res:
        errs.append(f"Phase 2 BE execution mismatch: res={res.rd.get(12):#06x} exp={gold_res:#06x}")
    if subcat == "14C_host_spi_burst_collision":
        if res.rdb.get(40) != host_sentinels[:4] or res.rdb.get(41) != host_sentinels:
            errs.append("Host SPI SRAM #3 burst corrupted across BE soft-reset!")
    if subcat == "14D_active_dma_sram3_race":
        if res.rdb.get(15) != dma_payload:
            errs.append("Active Dual-DMA payload corrupted across BE soft-reset!")

    return {
        "case_id": case_id, "category": 14, "subcat": subcat,
        "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
        "be_rst_while_rd1": st.get("br_rd1", 0), "be_rst_while_rd2": st.get("br_rd2", 0),
        "be_rst_while_pf": st.get("br_pf", 0), "be_rst_while_dma": st.get("br_dma", 0),
        "errors": errs,
    }


# =============================================================================
# CAT 15 (80 scenarios): Timer 24-bit Rollover & Full Wrap + TCAP + High-Low-High
#                        + Live-RTL `start=False` Inert Staging & Hot Bundle Replace
# =============================================================================
def run_cat15_scenario(idx: int) -> Dict[str, Any]:
    seed = 150000 + SEED_OFFSET + idx
    rng = random.Random(seed)

    # -------------------------------------------------------------------------
    # 15A (0..24): Timer 24-bit low-word rollover & full 0xFFFFFF->0x000000 wrap
    # -------------------------------------------------------------------------
    if idx < 25:
        case_id = f"cat15a_{idx:03d}_s{seed}"
        full_wrap = (idx % 2 == 1)
        init_hi = 0xFF if full_wrap else (0x00 if idx < 10 else rng.randint(0, 0xFE))
        next_hi = (init_hi + 1) & 0xFF
        spi_rd_h = rng.choice([4, 5, 6])
        # Pre-load TMR_LO close enough that LO read catches pre-rollover and wait guarantees rollover!
        pre_lo = 0xFFFF - (spi_rd_h * 60 + rng.randint(40, 120))

        cb = CmdBuilder()
        cb.reset(8, 6)
        cb.spi_half(2, spi_rd_h)
        cb.clr_stats()

        # 1. Direct TMR_HI read (no prior TMR_LO snapshot) returns live HI
        cb.wr(D.csr_addr(D.TMR_HI), init_hi)
        cb.rd(D.csr_addr(D.TMR_HI), 1)

        # 2. Atomic hardware LO->HI snapshot across rollover!
        cb.wr(D.csr_addr(D.TMR_HI), init_hi)
        cb.wr(D.csr_addr(D.TMR_LO), pre_lo)
        cb.rd(D.csr_addr(D.TMR_LO), 2)   # latches tmr_hi_snap = init_hi!
        cb.wait(spi_rd_h * 120 + 250)    # live timer DEFINITELY rolls over to next_hi!
        cb.rd(D.csr_addr(D.TMR_HI), 3)   # MUST return latched init_hi!
        cb.rd(D.csr_addr(D.TMR_HI), 4)   # MUST return live next_hi!

        # 3. High-low-high (HI1 -> LO -> HI2) tear-free sequence across rollover!
        cb.wr(D.csr_addr(D.TMR_HI), init_hi)
        cb.wr(D.csr_addr(D.TMR_LO), pre_lo)
        cb.rd(D.csr_addr(D.TMR_HI), 10)  # HI1 (live init_hi)
        cb.rd(D.csr_addr(D.TMR_LO), 11)  # LO (latches HI at exact LO cycle!)
        cb.rd(D.csr_addr(D.TMR_HI), 12)  # HI2 (latched, tear-free!)
        # Second retry if HI1 != HI2 (e.g. if rollover occurred between HI1 and LO)
        cb.rd(D.csr_addr(D.TMR_HI), 13)
        cb.rd(D.csr_addr(D.TMR_LO), 14)
        cb.rd(D.csr_addr(D.TMR_HI), 15)

        # 4. G_CTRL[11] timer reset mid-snapshot clears tmr_snap_valid & resets timer to 0!
        cb.wr(D.csr_addr(D.TMR_HI), 0x77)
        cb.wr(D.csr_addr(D.TMR_LO), 0x1000)
        cb.rd(D.csr_addr(D.TMR_LO), 20)  # snapshots 0x77
        cb.wr(D.csr_addr(D.G_CTRL), 1 << 11)  # tmr_rst clears timer=0 & tmr_snap_valid=0!
        cb.rd(D.csr_addr(D.TMR_HI), 21)  # MUST be 0x00, NOT stale 0x77!
        cb.dump_stats(1)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if res.rd.get(1) != init_hi:
            errs.append(f"Direct TMR_HI mismatch: {res.rd.get(1):#04x} != {init_hi:#04x}")
        lo_v = res.rd.get(2, 0)
        if lo_v < pre_lo:
            errs.append(f"Expected pre-rollover LO >= {pre_lo:#06x}, got {lo_v:#06x}")
        if res.rd.get(3) != init_hi:
            errs.append(f"Atomic TMR_HI TORE across rollover: got={res.rd.get(3):#04x} exp={init_hi:#04x}")
        if res.rd.get(4) != next_hi:
            errs.append(f"Live post-rollover TMR_HI mismatch: got={res.rd.get(4):#04x} exp={next_hi:#04x}")

        # High-low-high tear-free check: whichever attempt stabilized MUST match exact 24-bit bounds
        h1a, loa, h2a = res.rd.get(10, 0), res.rd.get(11, 0), res.rd.get(12, 0)
        h1b, lob, h2b = res.rd.get(13, 0), res.rd.get(14, 0), res.rd.get(15, 0)
        if h1a == h2a:
            ts_hlh = (h1a << 16) | loa
            if h1a == init_hi and loa < pre_lo:
                errs.append(f"HLH attempt 1 tore: {ts_hlh:#08x}")
        elif h1b == h2b:
            if h1b != next_hi:
                errs.append(f"HLH attempt 2 bad HI: {h1b:#04x} != {next_hi:#04x}")
        else:
            errs.append(f"HLH failed to stabilize across 2 attempts: ({h1a},{h2a}) ({h1b},{h2b})")

        if res.rd.get(21) != 0x00:
            errs.append(f"tmr_rst failed to clear tmr_snap_valid: got={res.rd.get(21):#04x}")
        if res.stats.get(1, {}).get("tmr_ov", 0) < 1:
            errs.append("Non-vacuity fail: timer never hit 0xFFFF rollover!")
        return {
            "case_id": case_id, "category": 15,
            "subcat": "15A_timer_24b_full_wrap" if full_wrap else "15A_timer_16b_rollover",
            "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
            "errors": errs,
        }

    # -------------------------------------------------------------------------
    # 15B (25..49): Simultaneous TCAP event capture (TCAM + Pin-CLC) across rollover
    # -------------------------------------------------------------------------
    if idx < 50:
        sub_i = idx - 25
        case_id = f"cat15b_{sub_i:03d}_s{seed}"
        use_clc_for_b = (sub_i % 2 == 1)
        hi_a = rng.randint(0x01, 0x7F)
        hi_b = (hi_a + rng.randint(1, 0x70)) & 0xFF
        rule_a = sub_i % 3
        rule_b = 3 + (sub_i % 3)

        cb = CmdBuilder()
        cb.reset(8, 6)
        cb.spi_half(2, 4)

        # Configure Event A (TCAM rule_a on uio[0]==0 -> src = 0xA0 | rule_a)
        cb.wrb(D.tcam_csr(rule_a, 0), [0x0000, 0x0001, D.pack_tcam_act(cap_ts=1, en=1)])
        if use_clc_for_b:
            # Event B: CLC1 fires when uio[1]==0 -> src = 0xC2
            lut_inv1 = D.make_lut4(lambda a, b, c, d: a == 0)
            cb.wrb(D.clc_csr(1, 0), [lut_inv1, 0x0001, (1 << 0) | (1 << 1)])
            exp_src_b = 0xC2
        else:
            # Event B: TCAM rule_b on uio[1]==0 -> src = 0xA0 | rule_b
            cb.wrb(D.tcam_csr(rule_b, 0), [0x0000, 0x0002, D.pack_tcam_act(cap_ts=1, en=1)])
            exp_src_b = 0xA0 | rule_b
        exp_src_a = 0xA0 | rule_a

        cb.set_ext(oe=0x03, val=0x03, low=0)
        cb.wait(6)
        cb.wr(D.csr_addr(D.TCAM_CTRL), 0x0001)
        cb.clr_stats()

        # Fire Event A at timer_hi = hi_a
        cb.wr(D.csr_addr(D.TMR_HI), hi_a)
        cb.wr(D.csr_addr(D.TMR_LO), 0x1200)
        cb.set_ext(oe=0x03, val=0x02, low=0)  # pull uio[0]=0
        cb.wait(6)
        cb.set_ext(oe=0x03, val=0x03, low=0)
        cb.wait(6)

        # Direct TCAP_HI read before TCAP_LO
        cb.rd(D.csr_addr(D.TCAP_HI), 1)
        # Atomic TCAP_LO read snapshots {exp_src_a, hi_a}
        cb.rd(D.csr_addr(D.TCAP_LO), 2)

        # NOW fire Event B with DIFFERENT timer_hi = hi_b BEFORE reading TCAP_HI!
        cb.wr(D.csr_addr(D.TMR_HI), hi_b)
        cb.wr(D.csr_addr(D.TMR_LO), 0x3400)
        cb.set_ext(oe=0x03, val=0x01, low=0)  # pull uio[1]=0
        cb.wait(6)
        cb.set_ext(oe=0x03, val=0x03, low=0)
        cb.wait(6)

        # TCAP_HI MUST return Event A's exact {exp_src_a, hi_a} — ZERO tearing!
        cb.rd(D.csr_addr(D.TCAP_HI), 3)

        # Next pair read gets Event B cleanly (high-low-high)
        cb.rd(D.csr_addr(D.TCAP_HI), 4)
        cb.rd(D.csr_addr(D.TCAP_LO), 5)
        cb.rd(D.csr_addr(D.TCAP_HI), 6)

        # Verify BE WAITEV bit7 (timer[15:0]==0xFFFF) wakes BE on rollover!
        be_tmr_src = """
            waitev 0x80
            li r1, 0x7E
            lui r1, 0xA5
            st r1, [r0+0x18]
            halt
        """
        be_tmr_w, _ = byteasm.assemble(be_tmr_src, origin=0)
        cb.wrb(0x0000, be_tmr_w)
        cb.wr(0x0018, 0x0000)
        cb.wr(D.csr_addr(D.TMR_LO), 0x1000)
        cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
        cb.wait(15)  # BE is now parked in S_WAITEV waiting for timer[15:0]==0xFFFF
        cb.wr(D.csr_addr(D.TMR_LO), 0xFF80)
        cb.wait_until(0x0004, 1500, 7)
        cb.rd(0x0018, 8)
        cb.dump_stats(1)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        exp_a = (exp_src_a << 8) | hi_a
        exp_b = (exp_src_b << 8) | hi_b
        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if res.rd.get(1) != exp_a:
            errs.append(f"Direct TCAP_HI mismatch: {res.rd.get(1):#06x} != {exp_a:#06x}")
        if res.rd.get(3) != exp_a:
            errs.append(f"TCAP_HI TORE to Event B! got={res.rd.get(3):#06x} exp={exp_a:#06x}")
        if res.rd.get(4) != exp_b or res.rd.get(6) != exp_b:
            errs.append(f"Event B HLH TCAP_HI mismatch: h1={res.rd.get(4):#06x} h2={res.rd.get(6):#06x} exp={exp_b:#06x}")
        if res.wait_res.get(7, (0, 1))[1] != 0 or res.rd.get(8) != 0xA57E:
            errs.append(f"BE WAITEV timer rollover failed: rd8={res.rd.get(8):#06x}")
        return {
            "case_id": case_id, "category": 15,
            "subcat": "15B_tcap_clc_vs_tcam_race" if use_clc_for_b else "15B_tcap_tcam_vs_tcam_race",
            "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
            "errors": errs,
        }

    # -------------------------------------------------------------------------
    # 15C (50..79): Live-RTL BraavosV02Loader `start=False` inert staging &
    #               hot bundle replacement (4-thread wide -> 1-thread small)
    # -------------------------------------------------------------------------
    sub_i = idx - 50
    case_id = f"cat15c_{sub_i:03d}_s{seed}"
    new_tid = sub_i % 4
    new_pin = rng.randint(0, 7)
    stage_tcam = (sub_i % 2 == 0)
    stage_clc = (sub_i % 3 != 0)
    stage_dma = (sub_i % 2 == 1)
    stage_od_mask = rng.choice([0x00, 1 << new_pin, 0x0F, 0xAA])

    # Build Wide 4-Thread Bundle (all 4 threads, pins 0..7 + 8..11, CLC0..3, TCAM hold, DMA, Ext3, Fuzzer, OD mask, BE!)
    wide_threads: Dict[int, ThreadBundle] = {}
    for t in range(4):
        pa = V02Asm(origin=0)
        pa.label("lp")
        pa.insn(tx="C1", oe="L0_DRV", ss="L1_1", dly=1)
        pa.insn(tx="C0", oe="L0_DRV", ss="L1_0", dly=1)
        pa.jmp("lp")
        wide_threads[t] = ThreadBundle(tid=t, role=f"wide_t{t}", asm=pa, div=0, shift=0x000F, lanecfg=0x0300)

    wide_pinsel = [(p, 1, p // 2, p % 2) for p in range(8)] + [(8 + t, 1, t, 0) for t in range(4)]
    lut_always = 0xFFFF
    wide_clcs = [(c, lut_always, 0x0000, (1 << 0) | (1 << 1)) for c in range(4)]
    wide_tcam_rules = [
        (0, 0x0000, 0x0000, D.pack_tcam_act(pin=0, drv_en=1, out_val=0, oe_val=1, hold=1, cap_ts=1, en=1)),
        (1, 0x0000, 0x0000, D.pack_tcam_act(pin=1, drv_en=1, out_val=0, oe_val=1, hold=1, en=1)),
    ]
    be_wide_src = """
        li r1, 1
    lp:
        addi r1, r1, 1
        st r1, [r0+0x30]
        b lp
    """
    be_wide_w, _ = byteasm.assemble(be_wide_src, origin=0)
    wide_bundle = ProtocolBundle(
        name="WIDE_4T_STRESS",
        description="Wide 4-thread active bundle",
        wheel=[0, 1, 2, 3],
        threads=wide_threads,
        pinsel=wide_pinsel,
        clcs=wide_clcs,
        tcam_rules=wide_tcam_rules,
        tcam_ctrl=0x0001,
        be_words=be_wide_w,
    )
    wide_bundle.ext_csr_writes = [
        (D.PIN_OD_MASK, 0xFF),
        (D.EXT2_DMA_BASE, 0x080),
        (D.EXT2_DMA_LEN, 64),
        (D.EXT2_DMA_CTRL, pack_dma_ctrl(start=1, direction=0, tid=0, wrap=1)),
        (D.EXT3_PIN_MASK, 0x0C | (10 << 8)),
        (D.EXT3_WIDTH, 12),
        (D.EXT3_CTRL, (1 << 0) | (D.EXT3_FMODE_STUCK0 << 4) | (1 << 9)),
    ]

    # Build Smaller 1-Thread Replacement Bundle (ONLY `new_tid`, ONLY `new_pin`!)
    p_small = V02Asm(origin=0)
    p_small.label("lp")
    p_small.insn(tx="C0", oe="L0_DRV", dly=2)
    p_small.insn(tx="C1", oe="L0_HIZ", dly=2)
    p_small.jmp("lp")
    # Use OD-safe idle state in T_LANECFG (init_oe=0, init_out=0) so zero glitch or OD violation
    small_threads = {
        new_tid: ThreadBundle(tid=new_tid, role="small_solo", asm=p_small, div=0, shift=0x000F, lanecfg=0x0001)
    }
    small_clcs = [(2, D.make_lut4(lambda a, b, c, d: a == 0), 0x0000, (1 << 0) | (1 << 1))] if stage_clc else []
    small_tcam = [(4, 0x0000, 0x0000, D.pack_tcam_act(cap_ts=1, en=1))] if stage_tcam else []
    small_bundle = ProtocolBundle(
        name="SMALL_1T_REPLACE",
        description="Compact 1-thread replacement bundle",
        wheel=[new_tid],
        threads=small_threads,
        pinsel=[(new_pin, 1, new_tid, 0)],
        clcs=small_clcs,
        tcam_rules=small_tcam,
        tcam_ctrl=0x0001 if stage_tcam else None,
        be_words=[],
    )
    ext_w: List[Tuple[int, int]] = [(D.PIN_OD_MASK, stage_od_mask)]
    if stage_dma:
        ext_w.extend([
            (D.EXT2_DMA1_BASE, 0x0A0),
            (D.EXT2_DMA1_LEN, 16),
            (D.EXT2_DMA1_CTRL, pack_dma_ctrl(start=1, direction=0, tid=new_tid, wrap=0)),
        ])
    small_bundle.ext_csr_writes = ext_w

    bridge = InteractiveVvpBridge(spi_half=4)
    errs: List[str] = []
    try:
        csn = L.Pin(23, L.Pin.OUT, value=1)
        spi = L.SPI(0, baudrate=5_000_000, handler=bridge.spi_handler)
        loader = L.BraavosV02Loader(spi=spi, csn=csn)

        # 1. Verify v0.4.1 chip ID & HW rev over live SPI
        if loader.read_chip_id() != 0xC402 or loader.read_hw_rev() != 0x0401:
            errs.append("Live SPI ID/HW_REV mismatch")

        # 2. Load & run WIDE 4-thread bundle
        loader.load_protocol(wide_bundle, start=True, clean_state=True)
        bridge.wait(60)
        if loader.read_running_mask() != 0xF:
            errs.append(f"Wide 4T bundle failed to run all 4 threads: mask={loader.read_running_mask():#x}")

        # 3. Hot-replace with SMALL 1-thread bundle using start=False!
        loader.load_protocol(small_bundle, start=False, clean_state=True)
        bridge.clr_stats()

        # Bombard pins while staged (start=False) -> MUST remain 100% INERT!
        bridge.set_ext(oe=0xFF, val=0x00, low=0)
        bridge.wait(30)
        bridge.set_ext(oe=0xFF, val=0xFF, low=0)
        bridge.wait(30)
        bridge.set_ext(oe=0x00, val=0x00, low=0)
        bridge.dump_stats(1)

        # Assert complete inertness while staged
        if loader.read_running_mask() != 0:
            errs.append(f"Staged bundle NOT inert: running_mask={loader.read_running_mask():#x}")
        if loader.read_be_status()["running"]:
            errs.append("Staged bundle NOT inert: Byte Engine still running!")
        dma0_st = loader.read_dma_status(0)
        dma1_st = loader.read_dma_status(1)
        if dma0_st["busy"] or dma0_st["armed_xbar"] or dma1_st["busy"] or dma1_st["armed_xbar"]:
            errs.append(f"Staged bundle NOT inert: DMA active! ch0={dma0_st} ch1={dma1_st}")
        tcam_st = loader.read_tcam_status()
        tcam_ctrl_r = loader.read_reg(L.CSR_BASE + L.TCAM_CTRL)
        if (tcam_ctrl_r & 1) != 0 or tcam_st["fire_cnt"] != 0 or tcam_st["hit_mask"] != 0:
            errs.append(f"Staged bundle NOT inert: TCAM active/fired! ctrl={tcam_ctrl_r:#06x} st={tcam_st}")
        clc_st = loader.read_clc_status()
        if clc_st["out"] != 0 or clc_st["latched"] != 0:
            errs.append(f"Staged bundle NOT inert: CLC fired! st={clc_st}")
        if (loader.read_reg(L.CSR_BASE + L.EXT3_CTRL) & 1) != 0:
            errs.append("Staged bundle NOT inert: Ext3 still active!")

        # Check ALL 14 PINSEL entries: ONLY new_pin enabled, ALL other 13 pins == 0 (zero stale pin leakage!)
        pinsel_now = loader.read_words(L.CSR_BASE + L.PINSEL_BASE, L.NUM_OUT_PINS)
        exp_new_ps = L.pack_pinsel(1, new_tid, 0)
        for pi_i, pv in enumerate(pinsel_now):
            exp_pv = exp_new_ps if pi_i == new_pin else 0
            if pv != exp_pv:
                errs.append(f"Stale PINSEL[{pi_i}] leakage: got={pv:#04x} exp={exp_pv:#04x}")
                break

        # Check OD mask matches replacement bundle (not stale 0xFF from wide bundle!)
        if loader.read_pin_od_mask() != stage_od_mask:
            errs.append(f"Stale PIN_OD_MASK leakage: got={loader.read_pin_od_mask():#04x} exp={stage_od_mask:#04x}")

        # 4. Commit staged bundle -> verify ONLY replacement 1-thread bundle activates!
        bridge.clr_stats()
        loader.commit_staged_protocol()
        bridge.wait(50)
        bridge.dump_stats(2)

        if loader.read_running_mask() != (1 << new_tid):
            errs.append(f"Post-commit running_mask bad: got={loader.read_running_mask():#x} exp={1 << new_tid:#x}")
        if loader.read_be_status()["running"]:
            errs.append("Post-commit stale BE started unexpectedly!")
        togs = bridge.res.toggles.get(2, [0] * 8)
        if togs[new_pin] < 2:
            errs.append(f"Replacement 1T bundle pin {new_pin} did not toggle after commit: togs={togs}")
        for other_p in range(8):
            if other_p != new_pin and togs[other_p] != 0:
                errs.append(f"Stale pin {other_p} toggled after replacement commit! togs={togs}")
        if stage_tcam:
            if loader.read_tcam_status()["fire_cnt"] < 1:
                errs.append("Staged TCAM rule did not activate on commit!")
        else:
            if (loader.read_reg(L.CSR_BASE + L.TCAM_CTRL) & 1) != 0:
                errs.append("Stale TCAM unexpectedly enabled after commit!")
        if stage_dma:
            d1_post = loader.read_dma_status(1)
            if not (d1_post["busy"] or d1_post["done"]):
                errs.append(f"Staged DMA CH1 did not activate on commit: {d1_post}")
            if loader.read_dma_status(0)["busy"]:
                errs.append("Stale DMA CH0 still active after hot replace!")
    finally:
        res = bridge.close()

    errs.extend(res.raw_errors)
    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.od != 0:
        errs.append(f"od={res.od}")
    return {
        "case_id": case_id, "category": 15, "subcat": "15C_live_loader_inert_stage_hot_replace",
        "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
        "new_tid": new_tid, "new_pin": new_pin, "errors": errs,
    }


# =============================================================================
# CAT 16 (80 scenarios): Unmapped Address Boundary Probes & 0x1000 SPI Bursts +
#                        Start/Stop/Trap + TCAM Clear-vs-Hit + CLC Reconfig Precedence
# =============================================================================
def run_cat16_scenario(idx: int) -> Dict[str, Any]:
    seed = 160000 + SEED_OFFSET + idx
    rng = random.Random(seed)

    # -------------------------------------------------------------------------
    # 16A (0..19): Unmapped boundary probes + long SPI auto-increment bursts
    #              crossing/approaching EVERY 0x1000 boundary (0x0000..0xFFFF)
    # -------------------------------------------------------------------------
    if idx < 20:
        case_id = f"cat16a_{idx:03d}_s{seed}"
        # Every 0x1000 boundary + every valid window edge + 0xFFFF->0x0000 wrap
        boundaries = [
            0x01FC,  # exits BE_SRAM (0x01FF -> 0x0200 unmapped)
            0x0FFC,  # 0x1000 boundary (all unmapped)
            0x1FFC,  # 0x2000 boundary
            0x2FFC,  # 0x3000 boundary
            0x3FFC,  # enters CODE_SRAM (0x3FFF unmapped -> 0x4000 mapped!)
            0x43FC,  # exits CODE_SRAM (0x43FF -> 0x4400 unmapped)
            0x4FFC,  # 0x5000 boundary
            0x5FFC,  # enters LA_SRAM (0x5FFF unmapped -> 0x6000 mapped!)
            0x61FC,  # exits LA_SRAM (0x61FF -> 0x6200 unmapped)
            0x6FFC,  # 0x7000 boundary
            0x7FFC,  # enters CSR (0x7FFF unmapped -> 0x8000 mapped!)
            0x81FC,  # exits CSR (0x81FF -> 0x8200 unmapped)
            0x8FFC,  # 0x9000 boundary
            0x9FFC,  # 0xA000 boundary
            0xAFFC,  # 0xB000 boundary
            0xBFFC,  # 0xC000 boundary
            0xCFFC,  # 0xD000 boundary
            0xDFFC,  # 0xE000 boundary
            0xEFFC,  # 0xF000 boundary
            0xFFFC,  # 16-bit wraparound 0xFFFF -> 0x0000 (enters BE_SRAM!)
        ]
        b_start = boundaries[idx]
        burst_len = rng.choice([8, 10, 12, 16])

        # Plant known sentinels in all 4 legal windows
        s_be0 = 0x1100 | idx
        s_be1ff = 0x1200 | idx
        s_code0 = 0x2200 | idx
        s_code3ff = 0x2300 | idx
        s_la0 = 0x3300 | idx
        s_la1ff = 0x3400 | idx
        s_od = 0xA0 | (idx & 0xF)

        cb = CmdBuilder()
        cb.reset(8, 6)
        cb.spi_half(2, 4)
        cb.wr(0x0000, s_be0)
        cb.wr(0x01FF, s_be1ff)
        cb.wr(0x4000, s_code0)
        cb.wr(0x43FF, s_code3ff)
        cb.wr(0x6000, s_la0)
        cb.wr(0x61FF, s_la1ff)
        cb.wr(D.csr_addr(D.PIN_OD_MASK), s_od)
        cb.wr(D.csr_addr(D.FIFO_DROP_STAT), 0x0FFF)
        cb.clr_stats()

        # 1. Auto-increment READ burst crossing `b_start .. b_start + burst_len - 1`
        cb.rdb(b_start, burst_len, 10)

        # 2. Auto-increment WRITE burst crossing `b_start` (only safe on non-CSR or unmapped-only / scratch!)
        # For 0x7FFC..0x8003, writing 0x8000 (T0_CTRL) with 0 is inert; for SRAMs verify mapped updated & unmapped ignored!
        wr_words = [0x0000 if (0x8000 <= ((b_start + k) & 0xFFFF) <= 0x81FF) else (0xD000 | k) for k in range(burst_len)]
        cb.wrb(b_start, wr_words)
        cb.rdb(b_start, burst_len, 11)

        # 3. Probe random unmapped alias addresses (should return 0x0000 and have 0 write side effects!)
        alias_probes = [
            0x0200, 0x03FF, 0x0E00, 0x4400, 0x47FF, 0x6200, 0x8200, 0x8281, 0x82F9, 0x82FA, 0x8E81,
            rng.randint(0x0200, 0x3FFF), rng.randint(0x8200, 0xFFFF),
        ]
        for ai, aa in enumerate(alias_probes):
            cb.rd(aa, 100 + ai)
            cb.wr(aa, 0xBEEF)

        # Re-read sentinels (those NOT intentionally overwritten by the crossing write burst!)
        cb.rd(0x0000, 200)
        cb.rd(0x01FF, 201)
        cb.rd(0x4000, 202)
        cb.rd(0x43FF, 203)
        cb.rd(0x6000, 204)
        cb.rd(0x61FF, 205)
        cb.rd(D.csr_addr(D.PIN_OD_MASK), 206)
        cb.rd(D.csr_addr(D.HW_REV), 207)
        cb.rd(D.csr_addr(D.G_ID), 208)
        cb.rd(D.csr_addr(D.FIFO_DROP_STAT), 209)
        cb.dump_stats(1)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)

        def is_mapped(a: int) -> bool:
            return (0x0000 <= a <= 0x01FF) or (0x4000 <= a <= 0x43FF) or (0x6000 <= a <= 0x61FF) or (0x8000 <= a <= 0x81FF)

        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        # Verify EVERY unmapped address in read burst #1 and #2 returned exact 0x0000!
        rb1 = res.rdb.get(10, [])
        rb2 = res.rdb.get(11, [])
        if len(rb1) != burst_len or len(rb2) != burst_len:
            errs.append("Missing SPI burst readback")
        else:
            for k in range(burst_len):
                a = (b_start + k) & 0xFFFF
                if not is_mapped(a):
                    if rb1[k] != 0x0000:
                        errs.append(f"Unmapped burst1 read {a:#06x} leaked {rb1[k]:#06x}")
                    if rb2[k] != 0x0000:
                        errs.append(f"Unmapped burst2 read {a:#06x} leaked {rb2[k]:#06x}")
                else:
                    # Mapped SRAM address written by wrb MUST read back exact written word!
                    if a < 0x8000 and rb2[k] != wr_words[k]:
                        errs.append(f"Mapped burst write {a:#06x} mismatch: got={rb2[k]:#06x} exp={wr_words[k]:#06x}")

        for ai, aa in enumerate(alias_probes):
            if res.rd.get(100 + ai, 0) != 0x0000:
                errs.append(f"Unmapped alias probe {aa:#06x} leaked {res.rd.get(100 + ai):#06x}")

        touched = {(b_start + k) & 0xFFFF for k in range(burst_len)}
        sentinel_checks = [
            (0x0000, 200, s_be0), (0x01FF, 201, s_be1ff),
            (0x4000, 202, s_code0), (0x43FF, 203, s_code3ff),
            (0x6000, 204, s_la0), (0x61FF, 205, s_la1ff),
            (D.csr_addr(D.PIN_OD_MASK), 206, s_od),
        ]
        for sa, tag, sv in sentinel_checks:
            if sa not in touched and res.rd.get(tag) != sv:
                errs.append(f"Sentinel {sa:#06x} corrupted by unmapped writes: got={res.rd.get(tag):#06x} exp={sv:#06x}")
        if res.rd.get(207) != 0x0401 or res.rd.get(208) != 0xC402:
            errs.append("HW_REV/G_ID corrupted")
        if res.rd.get(209) != 0x0000:
            errs.append(f"Unmapped write caused FIFO_DROP_STAT={res.rd.get(209):#06x}")
        return {
            "case_id": case_id, "category": 16, "subcat": "16A_unmapped_and_0x1000_spi_bursts",
            "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
            "boundary_start": f"0x{b_start:04x}", "errors": errs,
        }

    # -------------------------------------------------------------------------
    # 16B (20..39): Simultaneous Start / Stop / Trap / W1C IRQ & Trap precedence
    # -------------------------------------------------------------------------
    if idx < 40:
        sub_i = idx - 20
        case_id = f"cat16b_{sub_i:03d}_s{seed}"
        tid = sub_i % 4
        start_pc = rng.randint(2, 10)
        trap_pc = rng.randint(15, 25)

        cb = CmdBuilder()
        cb.reset(8, 6)
        cb.spi_half(2, 4)

        # Build thread program:
        #   start_pc: tight FLOW_IRQ loop (so ex_set_irq fires every cycle in Turbo wheel!)
        #   trap_pc:  nop loop
        p_main = V02Asm(origin=start_pc)
        p_main.label("lp")
        p_main.rpt(body_len=1, count=120)
        p_main.insn(flow="FLOW_IRQ")
        p_main.jmp("lp")

        p_trap = V02Asm(origin=trap_pc)
        p_trap.label("tlp")
        p_trap.insn()
        p_trap.jmp("tlp")

        cb.load_vliw(tid, p_main, origin=start_pc)
        cb.load_vliw(tid, p_trap, origin=trap_pc)
        cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [(trap_pc << 8) | start_pc, 0, 0x000F, 0, 0, 0])
        cb.set_wheel([tid])
        cb.clr_stats()

        # 1. Start + Stop simultaneous on G_CTRL -> START WINS!
        cb.wr(D.csr_addr(D.G_CTRL), (1 << tid) | (1 << (tid + 4)))
        cb.wait(10)

        # 2. T_CTRL[6] W1C clear vs continuous FLOW_IRQ -> IRQ SET WINS!
        cb.wr(D.thr_csr(tid, D.T_CTRL), (1 << 0) | (1 << 6))
        cb.wait(4)

        # 3. Arm wildcard TCAM rule firing trap on `tid` EVERY cycle!
        cb.wrb(D.tcam_csr(0, 0), [0x0000, 0x0000, D.pack_tcam_act(trap_en=1, trap_tid=tid, en=1)])
        cb.wr(D.csr_addr(D.TCAM_CTRL), 0x0001)
        cb.wait(6)

        # 4. T_CTRL[7] W1C trap clear vs simultaneous trap_req -> TRAP SET WINS!
        cb.wr(D.thr_csr(tid, D.T_CTRL), (1 << 0) | (1 << 7))
        cb.wait(4)

        # 5. eff_start vs simultaneous trap_req -> START WINS (running=1, trap=0, pc=start_pc)!
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wait(4)

        # 6. g_stop vs simultaneous trap_req -> STOP + TRAP (running=0, trap=1, pc=trap_pc)!
        cb.wr(D.csr_addr(D.G_CTRL), 1 << (tid + 4))
        cb.wait(4)

        # 7. G_CTRL BE start (bit8) + stop (bit9) same cycle -> BE STOP WINS (be_run == 0)!
        cb.wr(D.csr_addr(D.G_CTRL), (1 << 8) | (1 << 9))
        cb.rd(D.csr_addr(D.BE_STAT), 50)

        cb.wr(D.csr_addr(D.TCAM_CTRL), 0x0030)
        cb.dump_stats(1)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        st = res.stats.get(1, {})
        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        for name, hk, bk in [
            ("start_vs_stop", "p_ss", "p_ss_b"),
            ("start_vs_trap", "p_st", "p_st_b"),
            ("stop_vs_trap", "p_pt", "p_pt_b"),
            ("tctrl_trap_w1c", "p_tw", "p_tw_b"),
            ("tctrl_irq_w1c", "p_iw", "p_iw_b"),
        ]:
            if st.get(hk, 0) < 1:
                errs.append(f"Non-vacuity fail: {name} hit count == 0")
            if st.get(bk, 0) != 0:
                errs.append(f"Precedence violation in {name}: bad={st.get(bk)}")
        if (res.rd.get(50, 0) & (1 << 9)) != 0:
            errs.append(f"G_CTRL BE start+stop precedence violated: BE_STAT={res.rd.get(50):#06x}")
        return {
            "case_id": case_id, "category": 16, "subcat": "16B_start_stop_trap_precedence",
            "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
            "errors": errs,
        }

    # -------------------------------------------------------------------------
    # 16C (40..59): TCAM Clear-vs-Hit + Priority Encoder + State/Ovr Precedence
    # -------------------------------------------------------------------------
    if idx < 60:
        sub_i = idx - 40
        case_id = f"cat16c_{sub_i:03d}_s{seed}"
        win_rule = sub_i % 5
        lose_rule = rng.randint(win_rule + 1, 5)
        ovr_pin = rng.randint(0, 7)
        forced_state = rng.randint(1, 3)
        rule_next_state = (forced_state ^ 3) & 3

        cb = CmdBuilder()
        cb.reset(8, 6)
        cb.spi_half(2, 4)

        # Two wildcard rules matching simultaneously: lower index `win_rule` MUST win priority!
        act_win = D.pack_tcam_act(
            pin=ovr_pin, drv_en=1, out_val=1, oe_val=1, hold=1,
            next_state=rule_next_state, upd_state=1, cap_ts=1, en=1,
        )
        act_lose = D.pack_tcam_act(
            pin=(ovr_pin ^ 1), drv_en=1, out_val=0, oe_val=1, hold=1,
            next_state=forced_state, upd_state=1, en=1,
        )
        cb.wrb(D.tcam_csr(win_rule, 0), [0x0000, 0x0000, act_win])
        cb.wrb(D.tcam_csr(lose_rule, 0), [0x0000, 0x0000, act_lose])
        cb.clr_stats()

        # Enable TCAM -> win_rule fires every cycle!
        cb.wr(D.csr_addr(D.TCAM_CTRL), 0x0001)
        cb.wait(10)

        # 1. Exact same-cycle clr_stat (bit5) while tcam_win==1 (keeping en=1)!
        #    Hardware contract: hit_mask == (1 << win_rule), fire_cnt == 1 on T+1!
        cb.wr(D.csr_addr(D.TCAM_CTRL), 0x0001 | (1 << 5))
        cb.wait(2)

        # 2. Exact same-cycle clr_stat (bit5) + clr_ovr (bit4) + set_state (bit3) + en=0!
        #    Hardware contract: simultaneous hit STILL captured in hit_mask/fire_cnt=1,
        #    while en becomes 0, ovr_hold cleared to 0, and state becomes forced_state!
        cb.wr(D.csr_addr(D.TCAM_CTRL), (0 << 0) | (forced_state << 1) | (1 << 3) | (1 << 4) | (1 << 5))
        cb.rd(D.csr_addr(D.TCAM_STAT), 10)
        cb.rd(D.csr_addr(D.TCAM_CTRL), 11)
        cb.dump_stats(1)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        st = res.stats.get(1, {})
        tstat = res.rd.get(10, 0)
        tctrl = res.rd.get(11, 0)
        hit_mask = tstat & 0x3F
        fire_cnt = (tstat >> 6) & 0xFF
        tstate = (tstat >> 14) & 0x3

        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if st.get("p_tc", 0) < 2:
            errs.append(f"Non-vacuity fail: expected >=2 TCAM clr-vs-hit collisions, got {st.get('p_tc')}")
        if st.get("p_tc_b", 0) != 0:
            errs.append(f"TCAM clr-vs-hit precedence violated {st.get('p_tc_b')} times!")
        if hit_mask != (1 << win_rule) or fire_cnt != 1:
            errs.append(f"Post-disable TCAM_STAT bad: hit_mask={hit_mask:#x} fire_cnt={fire_cnt} exp_rule={win_rule}")
        if tstate != forced_state:
            errs.append(f"CSR set_state vs upd_state precedence bad: state={tstate} exp={forced_state}")
        if (tctrl >> 8) != 0:
            errs.append(f"CSR clr_ovr did not clear active overrides: TCAM_CTRL={tctrl:#06x}")
        return {
            "case_id": case_id, "category": 16, "subcat": "16C_tcam_clear_vs_hit_precedence",
            "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
            "tcam_clr_hit_collisions": st.get("p_tc", 0), "errors": errs,
        }

    # -------------------------------------------------------------------------
    # 16D (60..79): CLC Reconfig-While-Firing + CLC_STAT W1C Clear-vs-Fire
    # -------------------------------------------------------------------------
    sub_i = idx - 60
    case_id = f"cat16d_{sub_i:03d}_s{seed}"
    clc_idx = sub_i % 4
    sustain = rng.choice([1, 2, 3])
    period = 2 * sustain + 2

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)

    # Configure CLC[clc_idx] to fire on uio[0]==1 with `sustain`, plus CLC[(clc_idx+1)%4] chained if clc_idx==0!
    lut_in0 = D.make_lut4(lambda a, b, c, d: a == 1)
    cb.wrb(D.clc_csr(clc_idx, 0), [lut_in0, 0x0000, (1 << 0) | (sustain << 1)])
    if clc_idx == 0:
        # Chain CLC0 -> CLC1 via CLC_CHAIN0 (14)
        cb.wrb(D.clc_csr(1, 0), [lut_in0, D.CLC_CHAIN0, (1 << 0) | (1 << 1)])

    cb.clr_stats()
    # Arm continuous periodic square wave on uio[0] so clc_fire_now pulses every `period` cycles!
    cb.arm_pulse(pin=0, width=sustain + 1, val=1, period=period, count=0xFFFF)
    cb.wait(period + 4)

    # 1. Sweep W1C clear of CLC_STAT across all `period` cycle offsets -> GUARANTEED exact clc_fire_now && W1C collision!
    for ph in range(period):
        cb.wait(1)
        cb.wr(D.csr_addr(D.CLC_STAT), 0xF0)

    # 2. Sweep live CLC_CFG reconfiguration while CLC is actively firing / out_r==1!
    for ph in range(period):
        cb.wait(1)
        new_sust = 1 + ((ph + sub_i) % 3)
        cb.wr(D.clc_csr(clc_idx, 2), (1 << 0) | (new_sust << 1))

    # 3. Disable CLC while firing -> verify clean out_r=0!
    cb.wr(D.clc_csr(clc_idx, 2), 0x0000)
    cb.stop_pulse()
    cb.wait(4)
    cb.rd(D.csr_addr(D.CLC_STAT), 20)
    cb.wr(D.csr_addr(D.CLC_STAT), 0xF0)
    cb.rd(D.csr_addr(D.CLC_STAT), 21)
    cb.dump_stats(1)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(1, {})
    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if st.get("p_cw", 0) < 1:
        errs.append("Non-vacuity fail: never hit exact CLC_STAT W1C vs clc_fire_now collision!")
    if st.get("p_cw_b", 0) != 0:
        errs.append(f"CLC_STAT W1C lost {st.get('p_cw_b')} simultaneous clc_fire_now event(s)!")
    if st.get("p_cr", 0) < 1:
        errs.append("Non-vacuity fail: never hit CLC_CFG reconfig while active/firing!")
    if st.get("p_cr_b", 0) != 0:
        errs.append(f"CLC_CFG reconfig failed to clear out_r/scnt cleanly: {st.get('p_cr_b')}")
    if (res.rd.get(20, 0) & (1 << clc_idx)) != 0:
        errs.append(f"Disabled CLC[{clc_idx}] still stuck high: CLC_STAT={res.rd.get(20):#06x}")
    if (res.rd.get(21, 0) & 0xF0) != 0:
        errs.append(f"Post-stop CLC_STAT W1C clear failed: {res.rd.get(21):#06x}")
    return {
        "case_id": case_id, "category": 16, "subcat": "16D_clc_reconfig_and_w1c_precedence",
        "seed": seed, "passed": not errs, "cycles": res.total_cyc, "xz": res.xz, "od": res.od,
        "clc_w1c_collisions": st.get("p_cw", 0), "clc_reconf_collisions": st.get("p_cr", 0),
        "errors": errs,
    }


# =============================================================================
# Parallel Campaign Runner & Pytest Integration
# =============================================================================
CAT_SPECS = [
    ("Cat11_SRAM3_Storm_DualDMA_TXPullUndo_DropW1C", run_cat11_scenario, 100),
    ("Cat12_Adversarial_PostMux_OD_Clamp", run_cat12_scenario, 80),
    ("Cat13_LA_Wrap_Boundary_Chaos", run_cat13_scenario, 80),
    ("Cat14_BE_SoftReset_Drain_Races", run_cat14_scenario, 80),
    ("Cat15_Timer24_TCAP_InertStage_HotReplace", run_cat15_scenario, 80),
    ("Cat16_Unmapped_0x1000_SPI_Bursts_and_Precedence", run_cat16_scenario, 80),
]


def _run_batch(fn, count: int, workers: int) -> List[Dict[str, Any]]:
    compile_sim()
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

    summary_cats: Dict[str, Any] = {}
    failures: List[Dict[str, Any]] = []
    tot_scen = tot_pass = tot_fail = tot_cyc = tot_xz = tot_od = 0

    for cat_name, fn, count in CAT_SPECS:
        ct0 = time.time()
        res_list = _run_batch(fn, count, n_workers)
        passed = sum(1 for r in res_list if r["passed"])
        failed = count - passed
        cycles = sum(r["cycles"] for r in res_list)
        xz = sum(r["xz"] for r in res_list)
        od = sum(r["od"] for r in res_list)

        subcats: Dict[str, Dict[str, int]] = {}
        for r in res_list:
            sc = r.get("subcat", "all")
            subcats.setdefault(sc, {"passed": 0, "failed": 0})
            if r["passed"]:
                subcats[sc]["passed"] += 1
            else:
                subcats[sc]["failed"] += 1
                failures.append(r)

        entry: Dict[str, Any] = {
            "total": count,
            "passed": passed,
            "failed": failed,
            "cycles": cycles,
            "xz_violations": xz,
            "od_violations": od,
            "elapsed_sec": round(time.time() - ct0, 2),
            "subcategories": subcats,
        }
        if cat_name.startswith("Cat11"):
            entry["total_tx_pull_vs_undo_collisions"] = sum(r.get("exact_collisions", 0) for r in res_list)
            entry["total_w1c_drop_race_hits"] = sum(r.get("w1c_race_hits", 0) for r in res_list)
            entry["total_be_dma_sram3_collisions"] = sum(r.get("col_be_dma", 0) for r in res_list)
        elif cat_name.startswith("Cat12"):
            entry["total_od_clamp_intercepts"] = sum(r.get("clamp_intercepts", 0) for r in res_list)
        elif cat_name.startswith("Cat13"):
            entry["wrapped_scenarios"] = sum(1 for r in res_list if r.get("wrapped") == 1)
            entry["boundary_wptrs_hit"] = sorted({r.get("wptr") for r in res_list if r.get("subcat") == "13A_exact_boundary_stops"})
        elif cat_name.startswith("Cat14"):
            entry["be_rst_while_rd1_hits"] = sum(r.get("be_rst_while_rd1", 0) for r in res_list)
            entry["be_rst_while_rd2_hits"] = sum(r.get("be_rst_while_rd2", 0) for r in res_list)
            entry["be_rst_while_pf_hits"] = sum(r.get("be_rst_while_pf", 0) for r in res_list)
            entry["be_rst_while_dma_hits"] = sum(r.get("be_rst_while_dma", 0) for r in res_list)
        elif cat_name.startswith("Cat16"):
            entry["total_tcam_clr_hit_collisions"] = sum(r.get("tcam_clr_hit_collisions", 0) for r in res_list)
            entry["total_clc_w1c_collisions"] = sum(r.get("clc_w1c_collisions", 0) for r in res_list)
            entry["total_clc_reconf_collisions"] = sum(r.get("clc_reconf_collisions", 0) for r in res_list)

        summary_cats[cat_name] = entry
        tot_scen += count
        tot_pass += passed
        tot_fail += failed
        tot_cyc += cycles
        tot_xz += xz
        tot_od += od
        print(
            f"[{cat_name}] {passed}/{count} PASS "
            f"({cycles:,} clks, xz={xz}, od={od}, {entry['elapsed_sec']}s)",
            flush=True,
        )
        for r in res_list:
            if not r["passed"]:
                print(f"  FAIL {r['case_id']} (seed={r['seed']}): {r['errors']}", flush=True)

    report = {
        "campaign": "BRAAVOS v0.4.1 Deep Hostile SoC & Hardware-Contract Boundary Fuzzer (Cat11-Cat16)",
        "top_module_rtl": "src/braavos_v02_top.v",
        "top_module": "tt_um_lucasew0_braavos_v02",
        "hw_rev_expected": "0x0401",
        "sram_model": "IHP RM_IHPSG13_1P_512x16_c2_bm_bist behavioral",
        "seed_offset": SEED_OFFSET,
        "elapsed_sec": round(time.time() - t0, 2),
        "totals": {
            "scenarios": tot_scen,
            "passed": tot_pass,
            "failed": tot_fail,
            "total_sim_cycles": tot_cyc,
            "total_xz_violations": tot_xz,
            "total_od_violations": tot_od,
        },
        "categories": summary_cats,
        "failures": failures,
    }

    if save_json:
        RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
        RESULTS_JSON.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    return report


# Pytest entry points (all 6 categories = 500 live-RTL scenarios)
def test_cat11_sram3_storm_dualdma_txpull_undo_drop_w1c() -> None:
    res = _run_batch(run_cat11_scenario, 100, min(os.cpu_count() or 4, 8))
    fails = [r for r in res if not r["passed"]]
    assert not fails, f"Cat11 failures ({len(fails)}/100): {fails[:3]}"


def test_cat12_adversarial_postmux_od_clamp() -> None:
    res = _run_batch(run_cat12_scenario, 80, min(os.cpu_count() or 4, 8))
    fails = [r for r in res if not r["passed"]]
    assert not fails, f"Cat12 failures ({len(fails)}/80): {fails[:3]}"


def test_cat13_la_wrap_boundary_chaos() -> None:
    res = _run_batch(run_cat13_scenario, 80, min(os.cpu_count() or 4, 8))
    fails = [r for r in res if not r["passed"]]
    assert not fails, f"Cat13 failures ({len(fails)}/80): {fails[:3]}"


def test_cat14_be_softreset_drain_races() -> None:
    res = _run_batch(run_cat14_scenario, 80, min(os.cpu_count() or 4, 8))
    fails = [r for r in res if not r["passed"]]
    assert not fails, f"Cat14 failures ({len(fails)}/80): {fails[:3]}"


def test_cat15_timer24_tcap_inert_stage_hot_replace() -> None:
    res = _run_batch(run_cat15_scenario, 80, min(os.cpu_count() or 4, 8))
    fails = [r for r in res if not r["passed"]]
    assert not fails, f"Cat15 failures ({len(fails)}/80): {fails[:3]}"


def test_cat16_unmapped_0x1000_spi_bursts_and_precedence() -> None:
    res = _run_batch(run_cat16_scenario, 80, min(os.cpu_count() or 4, 8))
    fails = [r for r in res if not r["passed"]]
    assert not fails, f"Cat16 failures ({len(fails)}/80): {fails[:3]}"


def main() -> int:
    report = run_all_categories(save_json=True)
    tot = report["totals"]
    print(
        f"\nTOTAL: {tot['passed']}/{tot['scenarios']} PASS "
        f"(failed={tot['failed']}, total_cycles={tot['total_sim_cycles']:,}, "
        f"xz={tot['total_xz_violations']}, od={tot['total_od_violations']}, "
        f"elapsed={report['elapsed_sec']}s)"
    )
    print(f"Results written to {RESULTS_JSON.relative_to(REPO)}")
    return 0 if tot["failed"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
