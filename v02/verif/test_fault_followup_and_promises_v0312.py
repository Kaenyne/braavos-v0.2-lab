#!/usr/bin/env python3
"""BRAAVOS v0.3.12 Verification Suite:
  Part 1 — Clean -> Faulted -> Clean Follow-Up Recovery Scorecard (5 Protocol Families)
  Part 2 — Spec-Sentence "Promises" & Counter-Wrap Corner Suite

All tests execute live on unmodified frozen v0.3.3 (`5c15dbb`) RTL
(`tt_um_lucasew0_braavos_v02` + real IHP RM_IHPSG13_1P_512x16 behavioral SRAM macros,
plus direct unit verification of `src/braavos_fifo.v`) under `iverilog`/`vvp` at 60 MHz.

Part 1 — Clean -> Faulted -> Clean Follow-Up Scorecard (5 protocol families):
  1. NRZ UART (8N1): every bit 0..9 + start glitches + mid-bit glitch + stuck-low stop
  2. SPI Mode 0: every data bit 0..7 + deselected SCK glitch + premature CSN deasserts
  3. I2C Open-Drain: NACK + every single-bit stuck-low + multi-bit stuck-low + SCL glitch
  4. Manchester (HW DPLL0): every bit 0..7 flip + missing mid-bit edge + premature carrier drop + glitch
  5. CRC-8 Framed Serial (HW CRC0): 1-bit error at every payload & CRC bit (0..15) + abort + 2-bit burst

  Every case asserts BOTH:
    (a) Faulted frame is detected/rejected (or produces exact deterministic corruption; zero silent false-OK),
    (b) Immediately following clean frame passes 100% (zero sticky CRC/FIFO/DPLL/FSM corruption).

Part 2 — Spec-Sentence "Promises" & Counter-Wrap Corner Suite:
  1. Divider boundaries (`div = 0, 1, 511, 512`) in turbo (L=1) and 4-slot (L=4) wheels
  2. 10-bit signed DPLL integral trim boundaries (`+511`, `-512`, saturation without wraparound inversion)
  3. FIFO boundary semantics (simultaneous push+pop when full -> push rejected cleanly without
     corrupting existing entries; empty pop -> safe no-op; fill->drain->refill wraparound)
  4. `FLOW_RPT` max-repeat (127) and 1-instruction tight-loop boundaries (L=1 turbo & L=4)
  5. Simultaneous W1C interrupt clear + new hardware event on the exact same clock cycle
     (`T_IRQ`, `HOST_IRQ`, `CLC_STAT` at relative offsets delta = -1, 0, +1)
  6. Open-drain hardware clamp (`!(uio_oe & uio_out)` enforced across all drive attempts when `OD_MASK` is set)

Usage:
  python3 v02/verif/test_fault_followup_and_promises_v0312.py
  pytest -v v02/verif/test_fault_followup_and_promises_v0312.py
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_RTL_DIR = _V02_DIR / "rtl"
_SRC_DIR = _REPO_ROOT / "src"
_SW_DIR = _V02_DIR / "sw"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

RESULTS_JSON = _THIS_DIR / "results" / "fault_followup_promises_v0312.json"
WORK_DIR = Path(tempfile.gettempdir()) / "braavos_v0312_fault_promises"

_COMPILE_LOCK = threading.Lock()
_TOP_VVP_CACHE: Optional[Path] = None
_FIFO_VVP_CACHE: Optional[Path] = None


# =============================================================================
# Independent Software Helpers (CRC-8, Bit Encoding, Wheel Packing)
# =============================================================================
def sw_crc8(bits: Sequence[int], poly: int = 0x07, init: int = 0x00) -> int:
    """Normal (non-reflected) MSB-first CRC-8 matching `src/braavos_crc.v`."""
    c = init & 0xFF
    for b in bits:
        fb = ((c >> 7) ^ (b & 1)) & 1
        c = ((c << 1) ^ (poly if fb else 0)) & 0xFF
    return c


def byte_to_msb_bits(val: int, width: int = 8) -> List[int]:
    return [(val >> (width - 1 - i)) & 1 for i in range(width)]


def make_crc8_frame16(payload_byte: int) -> Tuple[int, int]:
    """Return (crc8_byte, frame16 = (payload << 8) | crc8)."""
    c = sw_crc8(byte_to_msb_bits(payload_byte, 8))
    return c, ((payload_byte & 0xFF) << 8) | c


def pack_wheel(slots: Sequence[int]) -> Tuple[int, int, int]:
    """Return (TDM_CFG, TDM_WHEEL0, TDM_WHEEL1) for 1..8 slot wheel."""
    assert 1 <= len(slots) <= 8
    cfg = (1 << 3) | ((len(slots) - 1) & 0x7)
    w0 = 0
    w1 = 0
    for i, tid in enumerate(slots):
        enc = 0x4 | (tid & 0x3)
        if i < 4:
            w0 |= enc << (4 * i)
        else:
            w1 |= enc << (4 * (i - 4))
    return cfg, w0, w1


def tcsr(tid: int, reg: int) -> int:
    return D.CSR_BASE | ((tid & 0x3) << 5) | (reg & 0x1F)


def gcsr(off: int) -> int:
    return D.CSR_BASE | (off & 0x1FF)


def pinsel_val(tid: int, lane: int, en: int = 1) -> int:
    return ((en & 1) << 4) | ((tid & 3) << 2) | (lane & 3)


def emit_code_load(cmds: List[str], tid: int, words32: Sequence[int], origin: int = 0) -> None:
    """Emit Host SPI writes to load 32-bit VLIW program into thread Code SRAM."""
    for idx, w in enumerate(words32):
        pc = (origin + idx) & 0x7F
        word_addr = ((tid & 3) << 7) | pc
        base_bus = D.CODE_SRAM_BASE | (word_addr << 1)
        cmds.append(f"W {base_bus:04X} {w & 0xFFFF:04X}")
        cmds.append(f"W {base_bus + 1:04X} {(w >> 16) & 0xFFFF:04X}")


# =============================================================================
# Unified Scriptable Frozen-RTL Testbench (`tb_e7_top.v`) & Unit FIFO TB
# =============================================================================
_TB_TOP_VERILOG = r"""
`timescale 1ns/1ps
module tb_e7_top;
  reg clk = 1'b0;
  always #8.333 clk = ~clk; // 60 MHz

  reg        rst_n = 1'b0;
  reg        ena   = 1'b1;
  reg  [7:0] ui_in = 8'h40; // ui_in[6]=CSN=1
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  reg  [7:0] drv_val      = 8'hFF;
  reg  [7:0] od_bus_mask  = 8'h00;

  // Behavioral I2C peer open-drain drivers (1 = release, 0 = pull low)
  reg        i2c_en       = 1'b0;
  reg        i2c_nack_f1  = 1'b0;
  reg  [7:0] i2c_sda_f1_m = 8'h00;
  reg        i2c_scl_gl   = 1'b0;
  reg        peer_sda_drv = 1'b1;
  reg        peer_scl_drv = 1'b1;

  wire [7:0] eff_drv;
  assign eff_drv[0]   = i2c_en ? (drv_val[0] & peer_sda_drv) : drv_val[0];
  assign eff_drv[1]   = i2c_en ? (drv_val[1] & peer_scl_drv) : drv_val[1];
  assign eff_drv[7:2] = drv_val[7:2];

  wire [7:0] uio_in;
  genvar gb;
  generate
    for (gb = 0; gb < 8; gb = gb + 1) begin : g_bus
      assign uio_in[gb] = od_bus_mask[gb]
                          ? ((uio_oe[gb] ? uio_out[gb] : 1'b1) & eff_drv[gb])
                          : eff_drv[gb];
    end
  endgenerate

  tt_um_lucasew0_braavos_v02 u_dut (
    .ui_in   (ui_in),
    .uo_out  (uo_out),
    .uio_in  (uio_in),
    .uio_out (uio_out),
    .uio_oe  (uio_oe),
    .ena     (ena),
    .clk     (clk),
    .rst_n   (rst_n)
  );

  // Passive observers
  integer    cyc_cnt      = 0;
  reg  [7:0] od_chk_mask  = 8'h00;
  integer    od_viol_cnt  = 0;
  integer    pp_one_cnt   = 0;
  reg        edge_log_en  = 1'b0;
  reg        prev_out0    = 1'b0;
  reg        prev_out0_v  = 1'b0;

  // W1C same-cycle collision passive detectors & exact-cycle probe
  reg        w1c_probe_en  = 1'b0;
  integer    w1c_tirq_hit  = 0;
  integer    w1c_hirq_hit  = 0;
  integer    w1c_clc_hit   = 0;
  integer    fifo_sf_hit   = 0;

  // I2C peer monitor state
  reg        i2c_prev_sda  = 1'b1;
  reg        i2c_prev_scl  = 1'b1;
  reg        i2c_in_frame  = 1'b0;
  integer    i2c_frame_idx = -1;
  integer    i2c_bit_idx   = 0;
  reg  [7:0] i2c_rx_byte   = 8'h00;
  integer    i2c_scl_gl_cnt = 0;

  always @(posedge clk) begin
    if (!rst_n) begin
      cyc_cnt        <= 0;
      od_viol_cnt    <= 0;
      pp_one_cnt     <= 0;
      prev_out0      <= 1'b0;
      prev_out0_v    <= 1'b0;
      w1c_tirq_hit   <= 0;
      w1c_hirq_hit   <= 0;
      w1c_clc_hit    <= 0;
      fifo_sf_hit    <= 0;
      i2c_prev_sda   <= 1'b1;
      i2c_prev_scl   <= 1'b1;
      i2c_in_frame   <= 1'b0;
      i2c_frame_idx  <= -1;
      i2c_bit_idx    <= 0;
      i2c_rx_byte    <= 8'h00;
      peer_sda_drv   <= 1'b1;
      peer_scl_drv   <= 1'b1;
      i2c_scl_gl_cnt <= 0;
    end else begin
      cyc_cnt <= cyc_cnt + 1;

      if ((uio_oe & uio_out & od_chk_mask) != 8'h00)
        od_viol_cnt <= od_viol_cnt + 1;
      if ((uio_oe & uio_out & ~od_chk_mask) != 8'h00)
        pp_one_cnt <= pp_one_cnt + 1;

      if (edge_log_en) begin
        if (prev_out0_v && (uio_out[0] !== prev_out0))
          $display("EDGE %0d %0d %0d", cyc_cnt, uio_out[0], uio_oe[0]);
        prev_out0   <= uio_out[0];
        prev_out0_v <= 1'b1;
      end else begin
        prev_out0_v <= 1'b0;
      end

      // Optional single-cycle timing probe for W1C calibration
      if (w1c_probe_en) begin
        if (u_dut.u_core.ex_commit && (u_dut.u_core.ex_tid == 2'd0) && u_dut.u_core.ex_set_irq)
          $display("PROBE EVT_TIRQ %0d", cyc_cnt);
        if (u_dut.u_core.tcsr_we && (u_dut.u_core.tcsr_tid == 2'd0) && (u_dut.u_core.tcsr_addr == 5'h00) && u_dut.u_core.tcsr_wdata[6])
          $display("PROBE CSR_TIRQ %0d", cyc_cnt);
        if (u_dut.core_host_irq_pulse)
          $display("PROBE EVT_HIRQ %0d", cyc_cnt);
        if (u_dut.csr_we && (u_dut.ca == 9'h0B2) && !u_dut.b_wdata[0])
          $display("PROBE CSR_HIRQ %0d", cyc_cnt);
        if (u_dut.u_pin_fe.clc_raw[0] && !u_dut.u_pin_fe.clc_out_r[0])
          $display("PROBE EVT_CLC %0d", cyc_cnt);
        if (u_dut.u_pin_fe.csr_we && (u_dut.u_pin_fe.ca == 9'h0CF) && u_dut.u_pin_fe.csr_wdata[4])
          $display("PROBE CSR_CLC %0d", cyc_cnt);
      end

      // Passive same-cycle collision counters (non-vacuity proofs)
      if (u_dut.u_core.tcsr_we && (u_dut.u_core.tcsr_tid == 2'd0) &&
          (u_dut.u_core.tcsr_addr == 5'h00) && u_dut.u_core.tcsr_wdata[6] &&
          u_dut.u_core.ex_commit && (u_dut.u_core.ex_tid == 2'd0) && u_dut.u_core.ex_set_irq)
        w1c_tirq_hit <= w1c_tirq_hit + 1;

      if (u_dut.csr_we && (u_dut.ca == 9'h0B2) && !u_dut.b_wdata[0] && u_dut.core_host_irq_pulse)
        w1c_hirq_hit <= w1c_hirq_hit + 1;

      if (u_dut.u_pin_fe.csr_we && (u_dut.u_pin_fe.ca == 9'h0CF) && u_dut.u_pin_fe.csr_wdata[4] &&
          u_dut.u_pin_fe.clc_raw[0] && !u_dut.u_pin_fe.clc_out_r[0])
        w1c_clc_hit <= w1c_clc_hit + 1;

      if (u_dut.u_core.g_fifo[0].u_txf.push && u_dut.u_core.g_fifo[0].u_txf.pop &&
          u_dut.u_core.g_fifo[0].u_txf.full)
        fifo_sf_hit <= fifo_sf_hit + 1;

      // Behavioral I2C slave / fault injector on uio[0]=SDA, uio[1]=SCL
      if (i2c_en) begin
        i2c_prev_sda <= uio_in[0];
        i2c_prev_scl <= uio_in[1];

        if (i2c_scl_gl_cnt > 0) begin
          i2c_scl_gl_cnt <= i2c_scl_gl_cnt - 1;
          if (i2c_scl_gl_cnt == 1)
            peer_scl_drv <= 1'b1;
        end

        // START condition: SDA falls while SCL is high
        if (i2c_prev_scl && uio_in[1] && i2c_prev_sda && !uio_in[0]) begin
          i2c_in_frame  <= 1'b1;
          i2c_frame_idx <= i2c_frame_idx + 1;
          i2c_bit_idx   <= 0;
          i2c_rx_byte   <= 8'h00;
          peer_sda_drv  <= 1'b1;
        end
        // STOP condition: SDA rises while SCL is high
        else if (i2c_prev_scl && uio_in[1] && !i2c_prev_sda && uio_in[0]) begin
          if (i2c_in_frame) begin
            $display("I2C_STOP %0d %02X %0d", i2c_frame_idx, i2c_rx_byte, i2c_bit_idx);
          end
          i2c_in_frame <= 1'b0;
          peer_sda_drv <= 1'b1;
          peer_scl_drv <= 1'b1;
        end
        else if (i2c_in_frame) begin
          // Sample on SCL rising edge
          if (!i2c_prev_scl && uio_in[1]) begin
            if (i2c_bit_idx < 8) begin
              i2c_rx_byte <= {i2c_rx_byte[6:0], uio_in[0]};
            end
            i2c_bit_idx <= i2c_bit_idx + 1;
          end
          // Drive peer SDA/fault on SCL falling edge
          if (i2c_prev_scl && !uio_in[1]) begin
            if (i2c_bit_idx < 8) begin
              if ((i2c_frame_idx == 1) && i2c_sda_f1_m[7 - i2c_bit_idx])
                peer_sda_drv <= 1'b0;
              else
                peer_sda_drv <= 1'b1;
              if ((i2c_frame_idx == 1) && i2c_scl_gl && (i2c_bit_idx == 4)) begin
                peer_scl_drv   <= 1'b0;
                i2c_scl_gl_cnt <= 24;
              end
            end else if (i2c_bit_idx == 8) begin
              // 9th clock = ACK slot
              if ((i2c_frame_idx == 1) && i2c_nack_f1)
                peer_sda_drv <= 1'b1; // NACK!
              else
                peer_sda_drv <= 1'b0; // ACK!
            end else begin
              peer_sda_drv <= 1'b1;
            end
          end
        end
      end
    end
  end

  // Host SPI Mode 0 tasks (4 clocks per half-SCK = 8 clocks/bit, safe for 2-FF sync)
  task spi_xfer_byte;
    input  [7:0] tx_b;
    output [7:0] rx_b;
    integer k;
    begin
      rx_b = 8'h00;
      for (k = 7; k >= 0; k = k - 1) begin
        ui_in[5] = tx_b[k];
        repeat (4) @(posedge clk);
        rx_b[k]  = uo_out[7];
        ui_in[7] = 1'b1;
        repeat (4) @(posedge clk);
        ui_in[7] = 1'b0;
      end
    end
  endtask

  task spi_write16;
    input [15:0] addr;
    input [15:0] data;
    reg   [7:0]  dum;
    begin
      ui_in[6] = 1'b0;
      repeat (3) @(posedge clk);
      spi_xfer_byte(8'h02, dum);
      spi_xfer_byte(addr[15:8], dum);
      spi_xfer_byte(addr[7:0], dum);
      spi_xfer_byte(data[15:8], dum);
      spi_xfer_byte(data[7:0], dum);
      repeat (3) @(posedge clk);
      ui_in[6] = 1'b1;
      repeat (4) @(posedge clk);
    end
  endtask

  task spi_read16;
    input  [15:0] addr;
    output [15:0] data;
    reg    [7:0]  dum, hi, lo;
    begin
      ui_in[6] = 1'b0;
      repeat (3) @(posedge clk);
      spi_xfer_byte(8'h03, dum);
      spi_xfer_byte(addr[15:8], dum);
      spi_xfer_byte(addr[7:0], dum);
      spi_xfer_byte(8'h00, dum);
      spi_xfer_byte(8'h00, hi);
      spi_xfer_byte(8'h00, lo);
      repeat (3) @(posedge clk);
      ui_in[6] = 1'b1;
      repeat (4) @(posedge clk);
      data = {hi, lo};
    end
  endtask

  // Command script runner
  integer fd, r;
  reg [1023:0] cmd_file;
  reg [127:0]  op;
  reg [15:0]   arg_a, arg_b, rd_val, st_val, trim_val, nudge_val;
  integer      arg_i0, arg_i1, arg_i2, arg_i3, k;

  initial begin
    if (!$value$plusargs("CMD=%s", cmd_file)) begin
      $display("ERR missing +CMD=");
      $finish;
    end
    fd = $fopen(cmd_file, "r");
    if (fd == 0) begin
      $display("ERR cannot open %0s", cmd_file);
      $finish;
    end

    repeat (10) @(posedge clk);
    rst_n = 1'b1;
    repeat (6) @(posedge clk);

    while (!$feof(fd)) begin
      op = 0;
      r = $fscanf(fd, "%s", op);
      if (r == 1) begin
        if (op == "W") begin
          r = $fscanf(fd, "%h %h", arg_a, arg_b);
          spi_write16(arg_a, arg_b);
        end else if (op == "R") begin
          r = $fscanf(fd, "%h %d", arg_a, arg_i0);
          spi_read16(arg_a, rd_val);
          $display("RD %0d %04X %04X", arg_i0, arg_a, rd_val);
        end else if (op == "P") begin
          r = $fscanf(fd, "%h", arg_a);
          drv_val = arg_a[7:0];
        end else if (op == "OD") begin
          r = $fscanf(fd, "%h", arg_a);
          od_bus_mask = arg_a[7:0];
        end else if (op == "CHK_OD") begin
          r = $fscanf(fd, "%h", arg_a);
          od_chk_mask = arg_a[7:0];
          od_viol_cnt = 0;
          pp_one_cnt  = 0;
        end else if (op == "LOG_EDGE") begin
          r = $fscanf(fd, "%d", arg_i0);
          edge_log_en = (arg_i0 != 0);
        end else if (op == "W1C_PROBE") begin
          r = $fscanf(fd, "%d", arg_i0);
          w1c_probe_en = (arg_i0 != 0);
        end else if (op == "C") begin
          r = $fscanf(fd, "%d", arg_i0);
          repeat (arg_i0) @(posedge clk);
        end else if (op == "WAIT_HALT") begin
          r = $fscanf(fd, "%d %d", arg_i0, arg_i1);
          k = 0;
          while ((k < arg_i1) && u_dut.u_core.t_running[arg_i0[1:0]]) begin
            @(posedge clk);
            k = k + 1;
          end
          $display("HALT %0d %0d %0d", arg_i0, u_dut.u_core.t_running[arg_i0[1:0]], k);
        end else if (op == "DRAIN_RX") begin
          r = $fscanf(fd, "%d %d", arg_i0, arg_i1);
          spi_read16(16'h8000 | ({11'd0, arg_i0[1:0], 5'd0}), st_val);
          k = 0;
          while (!st_val[4] && k < 16) begin
            spi_read16(16'h8000 | ({11'd0, arg_i0[1:0], 5'h08}), rd_val);
            $display("RX %0d %04X", arg_i1, rd_val);
            spi_read16(16'h8000 | ({11'd0, arg_i0[1:0], 5'd0}), st_val);
            k = k + 1;
          end
        end else if (op == "LOG_CRC0") begin
          r = $fscanf(fd, "%d", arg_i0);
          spi_read16(16'h8095, rd_val);
          $display("CRC0 %0d %04X", arg_i0, rd_val);
        end else if (op == "LOG_DPLL0") begin
          r = $fscanf(fd, "%d", arg_i0);
          spi_read16(16'h8144, st_val);
          spi_read16(16'h8145, trim_val);
          spi_read16(16'h8146, nudge_val);
          $display("DPLL0 %0d %04X %04X %04X", arg_i0, st_val, trim_val, nudge_val);
        end else if (op == "I2C_CFG") begin
          r = $fscanf(fd, "%d %d %h %d", arg_i0, arg_i1, arg_a, arg_i2);
          i2c_en       = (arg_i0 != 0);
          i2c_nack_f1  = (arg_i1 != 0);
          i2c_sda_f1_m = arg_a[7:0];
          i2c_scl_gl   = (arg_i2 != 0);
        end else if (op == "PIN_TOG_LOOP") begin
          // arg_i0 = num edges, arg_i1 = clocks per edge, arg_i2 = start val
          r = $fscanf(fd, "%d %d %d", arg_i0, arg_i1, arg_i2);
          drv_val[0] = arg_i2[0];
          for (k = 0; k < arg_i0; k = k + 1) begin
            repeat (arg_i1) @(posedge clk);
            drv_val[0] = ~drv_val[0];
          end
        end else if (op == "STAT") begin
          $display("STAT od_viol=%0d pp_one=%0d cyc=%0d w1c_tirq=%0d w1c_hirq=%0d w1c_clc=%0d fifo_sf=%0d",
                   od_viol_cnt, pp_one_cnt, cyc_cnt, w1c_tirq_hit, w1c_hirq_hit, w1c_clc_hit, fifo_sf_hit);
        end
      end
    end
    $fclose(fd);
    $display("DONE");
    $finish;
  end
endmodule
"""


_TB_FIFO_VERILOG = r"""
`timescale 1ns/1ps
module tb_e7_fifo;
  reg         clk   = 1'b0;
  always #5 clk = ~clk;

  reg         rst   = 1'b1;
  reg         push  = 1'b0;
  reg  [15:0] wdata = 16'd0;
  reg         pop   = 1'b0;
  wire [15:0] rdata;
  wire        empty, full;
  wire [2:0]  level;

  braavos_fifo u_dut (
    .clk(clk), .rst(rst),
    .push(push), .wdata(wdata),
    .pop(pop),   .rdata(rdata),
    .empty(empty), .full(full), .level(level)
  );

  integer errors = 0;
  integer lap, idx;
  reg [15:0] exp_val;

  task step;
    input        p_push;
    input [15:0] p_wdata;
    input        p_pop;
    begin
      push  = p_push;
      wdata = p_wdata;
      pop   = p_pop;
      @(posedge clk);
      #1;
      push  = 1'b0;
      pop   = 1'b0;
    end
  endtask

  task chk;
    input [127:0] tag;
    input         cond;
    begin
      if (!cond) begin
        $display("FAIL %0s empty=%0d full=%0d level=%0d rdata=%04X", tag, empty, full, level, rdata);
        errors = errors + 1;
      end else begin
        $display("PASS %0s empty=%0d full=%0d level=%0d rdata=%04X", tag, empty, full, level, rdata);
      end
    end
  endtask

  initial begin
    repeat (3) @(posedge clk);
    #1;
    rst = 1'b0;
    #1;

    // 1. Reset state
    chk("RESET_STATE", empty && !full && (level == 3'd0));

    // 2. Empty pop -> safe no-op
    step(1'b0, 16'h0000, 1'b1);
    chk("EMPTY_POP_NOOP", empty && !full && (level == 3'd0));

    // 3. Simultaneous push+pop when EMPTY -> push succeeds, pop ignored
    step(1'b1, 16'hA101, 1'b1);
    chk("SIMUL_EMPTY_PP", !empty && !full && (level == 3'd1) && (rdata == 16'hA101));

    // Drain it back to empty
    step(1'b0, 16'h0000, 1'b1);
    chk("DRAIN_TO_EMPTY", empty && (level == 3'd0));

    // 4. Fill to full (4 entries)
    step(1'b1, 16'h1111, 1'b0);
    step(1'b1, 16'h2222, 1'b0);
    step(1'b1, 16'h3333, 1'b0);
    step(1'b1, 16'h4444, 1'b0);
    chk("FILL_FULL", !empty && full && (level == 3'd4) && (rdata == 16'h1111));

    // 5. Push-only when full -> rejected cleanly
    step(1'b1, 16'hDEAD, 1'b0);
    chk("PUSH_WHEN_FULL_REJ", full && (level == 3'd4) && (rdata == 16'h1111));

    // 6. Simultaneous push+pop when FULL -> push rejected cleanly without corrupting entries, pop succeeds
    step(1'b1, 16'hBEEF, 1'b1);
    chk("SIMUL_FULL_PP_STATE", !full && !empty && (level == 3'd3) && (rdata == 16'h2222));

    // Verify remaining 3 entries are intact [0x2222, 0x3333, 0x4444] and 0xBEEF was NOT inserted
    step(1'b0, 16'h0000, 1'b1);
    chk("AFTER_SF_ENTRY1", (level == 3'd2) && (rdata == 16'h3333));
    step(1'b0, 16'h0000, 1'b1);
    chk("AFTER_SF_ENTRY2", (level == 3'd1) && (rdata == 16'h4444));
    step(1'b0, 16'h0000, 1'b1);
    chk("AFTER_SF_EMPTY", empty && (level == 3'd0));

    // 7. Simultaneous push+pop when mid-level (level=2) -> both succeed, level stays 2
    step(1'b1, 16'h5001, 1'b0);
    step(1'b1, 16'h5002, 1'b0);
    step(1'b1, 16'h5003, 1'b1); // pops 5001, pushes 5003
    chk("SIMUL_MID_PP", (level == 3'd2) && (rdata == 16'h5002));
    step(1'b0, 16'h0000, 1'b1);
    chk("SIMUL_MID_NEXT", (level == 3'd1) && (rdata == 16'h5003));
    step(1'b0, 16'h0000, 1'b1);
    chk("SIMUL_MID_EMPTY", empty && (level == 3'd0));

    // 8. Fill -> drain -> refill wraparound across 4 full laps (16 words)
    for (lap = 0; lap < 4; lap = lap + 1) begin
      for (idx = 0; idx < 4; idx = idx + 1) begin
        exp_val = 16'hC000 + (lap * 16) + idx;
        step(1'b1, exp_val, 1'b0);
      end
      if (!full || level != 3'd4) errors = errors + 1;
      for (idx = 0; idx < 4; idx = idx + 1) begin
        exp_val = 16'hC000 + (lap * 16) + idx;
        if (rdata !== exp_val) begin
          $display("FAIL WRAP_LAP%0d_IDX%0d got=%04X exp=%04X", lap, idx, rdata, exp_val);
          errors = errors + 1;
        end
        step(1'b0, 16'h0000, 1'b1);
      end
      if (!empty || level != 3'd0) errors = errors + 1;
    end
    chk("WRAPAROUND_4LAPS", errors == 0 && empty && level == 3'd0);

    $display("FIFO_UNIT_DONE errors=%0d", errors);
    $finish;
  end
endmodule
"""


def _compile_top_vvp() -> Path:
    global _TOP_VVP_CACHE
    with _COMPILE_LOCK:
        if _TOP_VVP_CACHE is not None and _TOP_VVP_CACHE.is_file():
            return _TOP_VVP_CACHE

        WORK_DIR.mkdir(parents=True, exist_ok=True)
        tb_path = WORK_DIR / "tb_e7_top.v"
        vvp_path = WORK_DIR / "tb_e7_top.vvp"
        tb_path.write_text(_TB_TOP_VERILOG, encoding="utf-8")

        rtl_files = [
            _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            _SRC_DIR / "braavos_host_spi.v",
            _SRC_DIR / "braavos_byte_engine.v",
            _SRC_DIR / "braavos_crc.v",
            _SRC_DIR / "braavos_fifo.v",
            _RTL_DIR / "braavos_pair.v",
            _RTL_DIR / "braavos_v02_barrel_core.v",
            _RTL_DIR / "braavos_v02_pin_fe.v",
            _RTL_DIR / "braavos_v02_la_fuzzer.v",
            _RTL_DIR / "braavos_v02_dpll.v",
            _RTL_DIR / "ext1_pin_glitch_filter.v",
            _RTL_DIR / "ext2_thread_xbar_dma.v",
            _RTL_DIR / "ext3_tcam_auto_fuzzer.v",
            _RTL_DIR / "braavos_v02_top.v",
            tb_path,
        ]
        cmd = [
            "iverilog",
            "-g2012",
            "-DFUNCTIONAL",
            "-DUNIT_DELAY=#0",
            "-I",
            str(_RTL_DIR),
            "-o",
            str(vvp_path),
            *[str(p) for p in rtl_files],
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if res.returncode != 0:
            raise RuntimeError(f"iverilog compile failed:\n{res.stderr}\n{res.stdout}")
        _TOP_VVP_CACHE = vvp_path
        return vvp_path


def _compile_fifo_vvp() -> Path:
    global _FIFO_VVP_CACHE
    with _COMPILE_LOCK:
        if _FIFO_VVP_CACHE is not None and _FIFO_VVP_CACHE.is_file():
            return _FIFO_VVP_CACHE

        WORK_DIR.mkdir(parents=True, exist_ok=True)
        tb_path = WORK_DIR / "tb_e7_fifo.v"
        vvp_path = WORK_DIR / "tb_e7_fifo.vvp"
        tb_path.write_text(_TB_FIFO_VERILOG, encoding="utf-8")

        cmd = [
            "iverilog",
            "-g2012",
            "-o",
            str(vvp_path),
            str(_SRC_DIR / "braavos_fifo.v"),
            str(tb_path),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if res.returncode != 0:
            raise RuntimeError(f"iverilog fifo compile failed:\n{res.stderr}\n{res.stdout}")
        _FIFO_VVP_CACHE = vvp_path
        return vvp_path


def _run_top_sim(name: str, cmds: Sequence[str], timeout_s: float = 30.0) -> Dict[str, Any]:
    vvp = _compile_top_vvp()
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    safe = "".join(c if (c.isalnum() or c in "_-") else "_" for c in name)
    tag_hash = hashlib.md5(name.encode("utf-8")).hexdigest()[:6]
    cmd_path = WORK_DIR / f"cmd_{safe}_{tag_hash}.txt"
    cmd_path.write_text("\n".join(cmds) + "\n", encoding="utf-8")

    res = subprocess.run(
        ["vvp", str(vvp), f"+CMD={cmd_path}"],
        capture_output=True,
        text=True,
        timeout=timeout_s,
        check=False,
    )
    if res.returncode != 0 or "DONE" not in res.stdout:
        raise RuntimeError(
            f"vvp run '{name}' failed (rc={res.returncode}):\n{res.stdout}\n{res.stderr}"
        )

    parsed: Dict[str, Any] = {
        "rd": {},
        "rx": {},
        "crc0": {},
        "dpll0": {},
        "edges": [],
        "i2c_stops": [],
        "halts": [],
        "probe": {},
        "stat": {},
    }
    for line in res.stdout.splitlines():
        parts = line.strip().split()
        if not parts:
            continue
        kind = parts[0]
        if kind == "RD" and len(parts) >= 4:
            raw_hex = parts[3]
            parsed["rd"][int(parts[1])] = int(raw_hex, 16) if all(c in "0123456789abcdefABCDEF" for c in raw_hex) else -1
        elif kind == "PROBE" and len(parts) >= 3:
            parsed["probe"][parts[1]] = int(parts[2])
        elif kind == "RX" and len(parts) >= 3:
            parsed["rx"].setdefault(int(parts[1]), []).append(int(parts[2], 16))
        elif kind == "CRC0" and len(parts) >= 3:
            parsed["crc0"][int(parts[1])] = int(parts[2], 16)
        elif kind == "DPLL0" and len(parts) >= 5:
            parsed["dpll0"][int(parts[1])] = {
                "stat": int(parts[2], 16),
                "trim_u16": int(parts[3], 16),
                "trim_s16": (int(parts[3], 16) - 0x10000) if (int(parts[3], 16) & 0x8000) else int(parts[3], 16),
                "nudge": int(parts[4], 16),
            }
        elif kind == "EDGE" and len(parts) >= 4:
            parsed["edges"].append((int(parts[1]), int(parts[2]), int(parts[3])))
        elif kind == "I2C_STOP" and len(parts) >= 4:
            parsed["i2c_stops"].append((int(parts[1]), int(parts[2], 16), int(parts[3])))
        elif kind == "HALT" and len(parts) >= 4:
            parsed["halts"].append((int(parts[1]), int(parts[2]), int(parts[3])))
        elif kind == "STAT":
            for kv in parts[1:]:
                if "=" in kv:
                    k, v = kv.split("=", 1)
                    parsed["stat"][k] = int(v)
    return parsed


# =============================================================================
# PART 1: CLEAN -> FAULTED -> CLEAN FOLLOW-UP RECOVERY SCORECARD
# =============================================================================

# -----------------------------------------------------------------------------
# Family 1: NRZ UART (8N1) Receiver — Sweep bits 0..9 + start glitches + stuck-low
# -----------------------------------------------------------------------------
def _build_uart8n1_rx_prog() -> List[int]:
    """8N1 UART receiver for 4-slot wheel (div=0, 4 clks/slot), BIT_CLKS = 40 clocks.

    Samples 9 bits (8 data bits LSB-first + stop bit in bit 8) with autopush=1:
      - Valid clean frame: word == 0x0100 | byte
      - Framing error (stop bit == 0): word == 0x0000 | byte, then waits for line HIGH
      - Start-bit short glitch (< 20 clks): rejected cleanly with 0 words pushed!
    """
    a = V02Asm(origin=0)
    a.label("idle")
    a.wait("WM_PIN_0", 0)               # Detect start bit falling to 0
    a.insn(dly=3)                        # +16 clks -> ~20 clks into start bit (center)
    a.jpin(0, 1, "idle")                 # Reject short low start glitch!
    a.insn(dly=7)                        # +32 clks -> ~56 clks
    a.rpt(body_len=2, count=8)           # +4 clks -> ~60 clks (exact center of bit 0)
    a.insn(rx="RX_SAMP_L0", dly=7)       # sample + 32 clks
    a.insn(dly=1)                        # +8 clks = 40 clks/bit exact!
    a.insn(rx="RX_SAMP_L0")              # sample stop bit @ ~380 clks -> autopush 9-bit word!
    a.wait("WM_PIN_1", 0)                # resync if stop bit stuck low (framing error recovery!)
    a.jmp("idle")
    return a.assemble()


def _emit_uart_byte_wave(
    cmds: List[str],
    byte_val: int,
    bit_clks: int = 40,
    flip_bit: Optional[int] = None,
    start_glitch_clks: Optional[int] = None,
    mid_bit_glitch: Optional[Tuple[int, int]] = None,
    stuck_low_from_bit: Optional[int] = None,
    extra_idle_clks: int = 40,
) -> None:
    """Emit cycle-accurate 8N1 UART pin waveform on uio_in[0] (idle=1)."""
    if start_glitch_clks is not None:
        cmds.append("P FE")  # uio[0] = 0
        cmds.append(f"C {start_glitch_clks}")
        cmds.append("P FF")  # return idle high
        cmds.append(f"C {extra_idle_clks}")
        return

    # Build 10-bit frame: [start=0, d0..d7, stop=1]
    bits = [0] + [(byte_val >> i) & 1 for i in range(8)] + [1]
    if flip_bit is not None:
        bits[flip_bit] ^= 1
    if stuck_low_from_bit is not None:
        for b in range(stuck_low_from_bit, 10):
            bits[b] = 0

    for idx, bit in enumerate(bits):
        val = 0xFF if bit else 0xFE
        inv = 0xFE if bit else 0xFF
        if mid_bit_glitch is not None and idx == mid_bit_glitch[0]:
            g_w = mid_bit_glitch[1]
            pre = (bit_clks - g_w) // 2
            post = bit_clks - pre - g_w
            cmds.append(f"P {val:02X}")
            cmds.append(f"C {pre}")
            cmds.append(f"P {inv:02X}")
            cmds.append(f"C {g_w}")
            cmds.append(f"P {val:02X}")
            cmds.append(f"C {post}")
        else:
            cmds.append(f"P {val:02X}")
            cmds.append(f"C {bit_clks}")

    cmds.append("P FF")
    cmds.append(f"C {extra_idle_clks}")


def run_family1_uart_scorecard() -> Dict[str, Any]:
    prog = _build_uart8n1_rx_prog()
    clean0 = 0x3C
    fault_base = 0xA5
    clean2 = 0x5A

    cases: List[Dict[str, Any]] = [
        {"id": "uart_start_glitch_4clk",        "kind": "start_glitch", "glitch_clks": 4},
        {"id": "uart_start_glitch_12clk",       "kind": "start_glitch", "glitch_clks": 12},
        {"id": "uart_bit0_start_suppressed",    "kind": "flip_start",   "flip_bit": 0},
    ]
    for d in range(8):
        cases.append({"id": f"uart_bit{d + 1}_data_d{d}_flip", "kind": "flip_data", "flip_bit": d + 1, "data_bit": d})
    cases.extend([
        {"id": "uart_bit9_stop_flip_0",         "kind": "flip_stop",    "flip_bit": 9},
        {"id": "uart_premature_stuck_low_stop", "kind": "stuck_stop",   "stuck_from": 7},
        {"id": "uart_mid_bit_glitch_d3",        "kind": "mid_glitch",   "bit_idx": 4, "data_bit": 3, "g_w": 12},
    ])

    def _run_one(case: Dict[str, Any]) -> Dict[str, Any]:
        cmds: List[str] = ["P FF", "C 16"]
        emit_code_load(cmds, 0, prog)
        # T0: 9-bit RX (bm1=8), LSB-first (bit 8), autopush (bit 10)
        shift_cfg = (1 << 10) | (1 << 8) | (8 << 4) | 7
        cmds.append(f"W {tcsr(0, D.T_SHIFT):04X} {shift_cfg:04X}")
        cmds.append(f"W {tcsr(0, D.T_DIV):04X} 0000")
        cmds.append(f"W {tcsr(0, D.T_LANEIN0):04X} 0000")
        cmds.append(f"W {tcsr(0, D.T_PC_CFG):04X} 0000")
        cmds.append(f"W {gcsr(D.G_CTRL):04X} 0001")
        cmds.append("C 20")

        # Frame 0: CLEAN baseline
        _emit_uart_byte_wave(cmds, clean0)
        cmds.append("DRAIN_RX 0 0")

        # Frame 1: FAULTED
        k = case["kind"]
        if k == "start_glitch":
            _emit_uart_byte_wave(cmds, fault_base, start_glitch_clks=case["glitch_clks"])
        elif k == "flip_start":
            # Use 0xFF with start flipped to 1 -> completely idle (frame dropped/rejected)
            _emit_uart_byte_wave(cmds, 0xFF, flip_bit=0)
        elif k in ("flip_data", "flip_stop"):
            _emit_uart_byte_wave(cmds, fault_base, flip_bit=case["flip_bit"])
        elif k == "stuck_stop":
            _emit_uart_byte_wave(cmds, fault_base, stuck_low_from_bit=case["stuck_from"], extra_idle_clks=60)
        elif k == "mid_glitch":
            _emit_uart_byte_wave(cmds, fault_base, mid_bit_glitch=(case["bit_idx"], case["g_w"]))
        cmds.append("DRAIN_RX 0 1")

        # Frame 2: CLEAN follow-up IMMEDIATELY after Frame 1
        _emit_uart_byte_wave(cmds, clean2)
        cmds.append("DRAIN_RX 0 2")

        res = _run_top_sim(case["id"], cmds)
        f0 = res["rx"].get(0, [])
        f1 = res["rx"].get(1, [])
        f2 = res["rx"].get(2, [])

        clean0_ok = (f0 == [0x0100 | clean0])
        followup_ok = (f2 == [0x0100 | clean2])

        if k in ("start_glitch", "flip_start"):
            fault_caught = (f1 == [])
            detail = f"rejected (0 spurious pushes), f1={f1}"
        elif k == "flip_data":
            exp_bad = 0x0100 | (fault_base ^ (1 << case["data_bit"]))
            fault_caught = (f1 == [exp_bad]) and (exp_bad != (0x0100 | fault_base))
            detail = f"deterministic 1-bit flip got={f1} exp={[exp_bad]}"
        elif k == "mid_glitch":
            exp_bad = 0x0100 | (fault_base ^ (1 << case["data_bit"]))
            fault_caught = (f1 == [exp_bad]) and (exp_bad != (0x0100 | fault_base))
            detail = f"mid-bit glitch caught got={f1} exp={[exp_bad]}"
        elif k == "flip_stop":
            exp_fe = 0x0000 | fault_base  # stop_bit == 0 -> framing error!
            fault_caught = (f1 == [exp_fe]) and ((f1[0] & 0x100) == 0)
            detail = f"framing error stop=0 got={f1}"
        elif k == "stuck_stop":
            fault_caught = (len(f1) == 1) and ((f1[0] & 0x100) == 0)
            detail = f"stuck-low framing error stop=0 got={f1}"
        else:
            fault_caught = False
            detail = "unknown"

        passed = clean0_ok and fault_caught and followup_ok
        return {
            "id": case["id"],
            "family": "nrz_uart_8n1",
            "clean0_ok": clean0_ok,
            "fault_caught": fault_caught,
            "followup_clean_ok": followup_ok,
            "passed": passed,
            "detail": detail,
        }

    with ThreadPoolExecutor(max_workers=6) as ex:
        results = list(ex.map(_run_one, cases))

    return {
        "family": "nrz_uart_8n1",
        "total": len(results),
        "passed": sum(1 for r in results if r["passed"]),
        "fault_caught_count": sum(1 for r in results if r["fault_caught"]),
        "followup_clean_count": sum(1 for r in results if r["followup_clean_ok"]),
        "cases": results,
    }


# -----------------------------------------------------------------------------
# Family 2: SPI Mode 0 Target Receiver — Bit sweep 0..7 + Premature CS Deassert
# -----------------------------------------------------------------------------
def _build_spi_m0_rx_prog() -> Tuple[List[int], int]:
    """SPI Mode 0 target RX with Pin-CLC0 CSN-rising hardware trap -> RX_CLR recovery."""
    a = V02Asm(origin=0)
    a.label("wait_cs_low")
    a.wait("WM_PIN_0", 2)                # Wait CSN (lane 2 = uio[2]) == 0
    a.label("bit_loop")
    a.wait("WM_PIN_1", 1)                # Wait SCK (lane 1 = uio[1]) == 1
    a.insn(rx="RX_SAMP_L0")              # Sample MOSI (lane 0 = uio[0]); autopush @ 8 bits
    a.wait("WM_PIN_0", 1)                # Wait SCK == 0
    a.jmp("bit_loop")

    a.label("trap_cs_rise")
    a.insn(rx="RX_CLR")                  # Wipe partial RSR/rx_cnt on CSN rising edge!
    a.jmp("wait_cs_low")
    return a.assemble(), a.labels["trap_cs_rise"]


def _emit_spi_frame(
    cmds: List[str],
    byte_val: int,
    num_bits: int = 8,
    flip_bit_msb: Optional[int] = None,
    half_sck: int = 24,
    cs_high_clks: int = 32,
    mosi_setup_glitch_bit: Optional[int] = None,
) -> None:
    """Emit SPI Mode 0 waveform on uio[2]=CSN, uio[1]=SCK, uio[0]=MOSI."""
    # Assert CSN=0, SCK=0
    cmds.append("P F8")  # CSN=0, SCK=0, MOSI=0
    cmds.append(f"C {half_sck}")
    bits = byte_to_msb_bits(byte_val, 8)
    if flip_bit_msb is not None:
        bits[flip_bit_msb] ^= 1

    for i in range(num_bits):
        m = bits[i]
        low_val = 0xF8 | m
        high_val = 0xFA | m
        if mosi_setup_glitch_bit is not None and i == mosi_setup_glitch_bit:
            inv_m = m ^ 1
            cmds.append(f"P {low_val:02X}")
            cmds.append(f"C {half_sck - 4}")
            # Glitch MOSI across SCK rising edge sample window
            cmds.append(f"P {0xF8 | inv_m:02X}")
            cmds.append("C 4")
            cmds.append(f"P {0xFA | inv_m:02X}")
            cmds.append("C 16")
            cmds.append(f"P {high_val:02X}")
            cmds.append(f"C {half_sck - 16}")
        else:
            cmds.append(f"P {low_val:02X}")
            cmds.append(f"C {half_sck}")
            cmds.append(f"P {high_val:02X}")
            cmds.append(f"C {half_sck}")
        cmds.append(f"P {low_val:02X}")
        cmds.append("C 12")

    # Deassert CSN=1, SCK=0 (triggers Pin-CLC0 rising-edge trap -> RX_CLR!)
    cmds.append("P FC")
    cmds.append(f"C {cs_high_clks}")


def _emit_clc0_csn_rise_setup(cmds: List[str]) -> None:
    """Configure Pin-CLC0 to fire 1-cycle trap on uio[2] (CSN) rising edge."""
    # Inputs: s0=CLC_UIO2(2), s1=CLC_PREV_UIO2(8), s2=CLC_CONST1(15), s3=CLC_CONST1(15)
    # Match s3=1, s2=1, s1=0, s0=1 -> lut_idx = 4'b1101 = 13 -> LUT = 16'h2000
    in_cfg = (D.CLC_CONST1 << 12) | (D.CLC_CONST1 << 8) | (D.CLC_PREV_UIO2 << 4) | D.CLC_UIO2
    cmds.append(f"W {gcsr(D.CLC_BASE + 0):04X} 2000")
    cmds.append(f"W {gcsr(D.CLC_BASE + 1):04X} {in_cfg:04X}")
    cmds.append(f"W {gcsr(D.CLC_BASE + 2):04X} 0003")  # en=1, sustain=1


def run_family2_spi_scorecard() -> Dict[str, Any]:
    prog, trap_pc = _build_spi_m0_rx_prog()
    clean0 = 0xD3
    fault_base = 0x6A
    clean2 = 0x9E

    cases: List[Dict[str, Any]] = []
    for b in range(8):
        cases.append({"id": f"spi_m0_bit{b}_msb_flip", "kind": "flip", "bit_idx": b})
    for k in (1, 3, 5, 7):
        cases.append({"id": f"spi_m0_premature_cs_after_{k}bits", "kind": "premature_cs", "nbits": k})
    cases.append({"id": "spi_m0_deselected_sck_glitch", "kind": "desel_sck"})
    cases.append({"id": "spi_m0_mosi_edge_glitch_bit4", "kind": "edge_glitch", "bit_idx": 4})

    def _run_one(case: Dict[str, Any]) -> Dict[str, Any]:
        cmds: List[str] = ["P FC", "C 16"]  # CSN=1, SCK=0, MOSI=0
        emit_code_load(cmds, 0, prog)
        _emit_clc0_csn_rise_setup(cmds)

        # T0: 8-bit RX (bm1=7), MSB-first (lsb=0), autopush=1
        shift_cfg = (1 << 10) | (7 << 4) | 7
        cmds.append(f"W {tcsr(0, D.T_SHIFT):04X} {shift_cfg:04X}")
        cmds.append(f"W {tcsr(0, D.T_DIV):04X} 0000")
        # lane0=uio[0](MOSI), lane1=uio[1](SCK), lane2=uio[2](CSN)
        cmds.append(f"W {tcsr(0, D.T_LANEIN0):04X} {(1 << 8) | 0:04X}")
        cmds.append(f"W {tcsr(0, D.T_LANEIN1):04X} 0002")
        # Enable CLC0 trap on T0 (lanecfg[15:12] = 0001)
        cmds.append(f"W {tcsr(0, D.T_LANECFG):04X} 1000")
        cmds.append(f"W {tcsr(0, D.T_PC_CFG):04X} {((trap_pc & 0x7F) << 8):04X}")
        cmds.append(f"W {gcsr(D.G_CTRL):04X} 0001")
        cmds.append("C 20")

        # Frame 0: CLEAN
        _emit_spi_frame(cmds, clean0)
        cmds.append("DRAIN_RX 0 0")

        # Frame 1: FAULTED
        k = case["kind"]
        if k == "flip":
            _emit_spi_frame(cmds, fault_base, flip_bit_msb=case["bit_idx"])
        elif k == "premature_cs":
            _emit_spi_frame(cmds, fault_base, num_bits=case["nbits"])
        elif k == "desel_sck":
            # Toggle SCK 5 times while CSN stays HIGH (deselected bus noise!)
            for _ in range(5):
                cmds.append("P FE")  # CSN=1, SCK=1
                cmds.append("C 16")
                cmds.append("P FC")  # CSN=1, SCK=0
                cmds.append("C 16")
        elif k == "edge_glitch":
            _emit_spi_frame(cmds, fault_base, mosi_setup_glitch_bit=case["bit_idx"])
        cmds.append("DRAIN_RX 0 1")

        # Frame 2: CLEAN follow-up
        _emit_spi_frame(cmds, clean2)
        cmds.append("DRAIN_RX 0 2")

        res = _run_top_sim(case["id"], cmds)
        f0 = res["rx"].get(0, [])
        f1 = res["rx"].get(1, [])
        f2 = res["rx"].get(2, [])

        clean0_ok = (f0 == [clean0])
        followup_ok = (f2 == [clean2])

        if k in ("flip", "edge_glitch"):
            exp_bad = fault_base ^ (1 << (7 - case["bit_idx"]))
            fault_caught = (f1 == [exp_bad]) and (exp_bad != fault_base)
            detail = f"exact 1-bit corruption got={f1} exp={[exp_bad]}"
        elif k in ("premature_cs", "desel_sck"):
            fault_caught = (f1 == [])
            detail = f"rejected cleanly (0 partial/spurious pushes), f1={f1}"
        else:
            fault_caught = False
            detail = "unknown"

        passed = clean0_ok and fault_caught and followup_ok
        return {
            "id": case["id"],
            "family": "spi_mode0",
            "clean0_ok": clean0_ok,
            "fault_caught": fault_caught,
            "followup_clean_ok": followup_ok,
            "passed": passed,
            "detail": detail,
        }

    with ThreadPoolExecutor(max_workers=6) as ex:
        results = list(ex.map(_run_one, cases))

    return {
        "family": "spi_mode0",
        "total": len(results),
        "passed": sum(1 for r in results if r["passed"]),
        "fault_caught_count": sum(1 for r in results if r["fault_caught"]),
        "followup_clean_count": sum(1 for r in results if r["followup_clean_ok"]),
        "cases": results,
    }


# -----------------------------------------------------------------------------
# Family 3: I2C Open-Drain Master TX — NACK + Stuck-Low Bit Sweep + SCL Glitch
# -----------------------------------------------------------------------------
def _build_i2c_master_prog() -> List[int]:
    """I2C Open-Drain Master sending 3 frames from TX FIFO, sampling bus SDA & ACK!

    Each frame pulls 1 byte from TX FIFO, drives START, shifts 8 data bits MSB-first
    (sampling actual wired-AND SDA back on SCL=1), clocks 9th ACK slot (sampling ACK),
    autopushes 9-bit `{sda_readback[7:0], ack_bit}` to RX FIFO, and drives clean STOP.
    Uses hardware OD_MASK = 0x3 (`!(uio_oe & uio_out)` enforced on SDA & SCL).
    """
    a = V02Asm(origin=0)
    a.label("next_frame")
    a.insn(flow="FLOW_PULL_WAIT")                                # Pull next TX byte
    # Ensure bus idle high: SDA=1 (HiZ), SCL=1 (HiZ)
    a.insn(tx="TX_C1", oe="OE_L0_DRV", ss="SS_L1_1", dly=3)
    # START: SDA=0 while SCL=1, then SCL=0
    a.insn(tx="TX_C0", oe="OE_L0_DRV", ss="SS_L1_1", dly=3)
    a.insn(tx="TX_C0", oe="OE_L0_DRV", ss="SS_L1_0", dly=3)

    # 8 data bits MSB-first (each bit: drive SDA with SCL=0, raise SCL=1, wait SCL=1 for stretch, sample SDA, lower SCL=0)
    a.rpt(body_len=4, count=8)
    a.insn(tx="TX_TSR", oe="OE_L0_DRV", ss="SS_L1_0", dly=3)     # Setup SDA while SCL=0
    a.insn(ss="SS_L1_1", dly=2)                                  # Release SCL=1
    a.wait("WM_PIN_1", 1)                                        # Respect clock stretch / SCL glitch!
    a.insn(rx="RX_SAMP_L0", ss="SS_L1_0", dly=3)                 # Sample wired-AND SDA, pull SCL=0

    # 9th clock: ACK/NACK slot (release SDA=1 under OD, raise SCL=1, sample ACK, pull SCL=0)
    a.insn(tx="TX_C1", oe="OE_L0_DRV", ss="SS_L1_0", dly=3)      # Release SDA
    a.insn(ss="SS_L1_1", dly=2)                                  # Raise SCL=1
    a.wait("WM_PIN_1", 1)                                        # Wait SCL high
    a.insn(rx="RX_SAMP_L0", ss="SS_L1_0", dly=3)                 # Sample ACK -> autopush 9-bit word!

    # STOP: SDA=0 with SCL=0, raise SCL=1, release SDA=1 while SCL=1
    a.insn(tx="TX_C0", oe="OE_L0_DRV", ss="SS_L1_0", dly=3)
    a.insn(tx="TX_C0", oe="OE_L0_DRV", ss="SS_L1_1", dly=3)
    a.insn(tx="TX_C1", oe="OE_L0_DRV", ss="SS_L1_1", dly=5)
    a.jmp("next_frame")
    return a.assemble()


def run_family3_i2c_scorecard() -> Dict[str, Any]:
    prog = _build_i2c_master_prog()
    clean0 = 0xA6
    # Use 0xFF for Frame 1 so every single bit 0..7 drives HIGH (released OD) and can be pulled low!
    fault_tx = 0xFF
    clean2 = 0x5C

    cases: List[Dict[str, Any]] = [
        {"id": "i2c_nack_on_ack_slot", "kind": "nack", "nack": 1, "stuck_mask": 0x00, "scl_gl": 0},
    ]
    for b in range(8):
        cases.append({
            "id": f"i2c_stuck_low_bit{b}",
            "kind": "stuck_bit",
            "bit_idx": b,
            "nack": 0,
            "stuck_mask": 1 << (7 - b),
            "scl_gl": 0,
        })
    cases.append({
        "id": "i2c_stuck_low_burst_bits3_5",
        "kind": "stuck_burst",
        "nack": 0,
        "stuck_mask": 0x1C,  # bits 3, 4, 5 MSB-first (bit weights 4,3,2 -> 0b0001_1100)
        "scl_gl": 0,
    })
    cases.append({
        "id": "i2c_scl_glitch_plus_nack",
        "kind": "scl_nack",
        "nack": 1,
        "stuck_mask": 0x00,
        "scl_gl": 1,
    })

    def _run_one(case: Dict[str, Any]) -> Dict[str, Any]:
        cmds: List[str] = [
            "OD 03",      # Model real open-drain wired-AND pull-up on uio[1:0]
            "P FF",
            "CHK_OD 03",  # Strictly assert !(uio_oe & uio_out) on SDA & SCL every single cycle!
            f"I2C_CFG 1 {case['nack']} {case['stuck_mask']:02X} {case['scl_gl']}",
            "C 12",
        ]
        emit_code_load(cmds, 0, prog)
        # Map T0 lane 0 -> uio[0] (SDA), lane 1 -> uio[1] (SCL)
        cmds.append(f"W {gcsr(D.PINSEL_BASE + 0):04X} {pinsel_val(0, 0):04X}")
        cmds.append(f"W {gcsr(D.PINSEL_BASE + 1):04X} {pinsel_val(0, 1):04X}")
        # T0: 8-bit TX (bm1=7), 9-bit RX (bm1=8), MSB-first (lsb=0), autopush=1
        shift_cfg = (1 << 10) | (8 << 4) | 7
        cmds.append(f"W {tcsr(0, D.T_SHIFT):04X} {shift_cfg:04X}")
        cmds.append(f"W {tcsr(0, D.T_DIV):04X} 0000")
        cmds.append(f"W {tcsr(0, D.T_LANEIN0):04X} {(1 << 8) | 0:04X}")
        # OD_MASK = 0x3, init_out = 0x3 (released), init_oe = 0x3
        cmds.append(f"W {tcsr(0, D.T_LANECFG):04X} 0333")
        cmds.append(f"W {tcsr(0, D.T_PC_CFG):04X} 0000")
        # Push all 3 frames into TX FIFO: [CLEAN0, FAULT1, CLEAN2]
        cmds.append(f"W {tcsr(0, D.T_TXDATA):04X} {clean0:04X}")
        cmds.append(f"W {tcsr(0, D.T_TXDATA):04X} {fault_tx:04X}")
        cmds.append(f"W {tcsr(0, D.T_TXDATA):04X} {clean2:04X}")
        # Launch T0
        cmds.append(f"W {gcsr(D.G_CTRL):04X} 0001")
        cmds.append("C 2200")
        cmds.append("DRAIN_RX 0 0")
        cmds.append("STAT")

        res = _run_top_sim(case["id"], cmds)
        rx_words = res["rx"].get(0, [])
        stops = res["i2c_stops"]
        od_viol = res["stat"].get("od_viol", -1)

        clean0_ok = (len(rx_words) >= 3) and (rx_words[0] == ((clean0 << 1) | 0))
        followup_ok = (
            (len(rx_words) == 3)
            and (rx_words[2] == ((clean2 << 1) | 0))
            and (len(stops) == 3)
            and (stops[2][1] == clean2)
            and (od_viol == 0)
        )

        if len(rx_words) >= 2:
            f1_byte = (rx_words[1] >> 1) & 0xFF
            f1_ack = rx_words[1] & 1
        else:
            f1_byte, f1_ack = -1, -1

        k = case["kind"]
        if k in ("nack", "scl_nack"):
            fault_caught = (f1_byte == fault_tx) and (f1_ack == 1)
            detail = f"NACK detected (ack={f1_ack}, od_viol={od_viol})"
        elif k in ("stuck_bit", "stuck_burst"):
            exp_byte = fault_tx & (~case["stuck_mask"] & 0xFF)
            fault_caught = (f1_byte == exp_byte) and (f1_byte != fault_tx) and (f1_ack == 0)
            detail = f"stuck-low readback caught got=0x{f1_byte:02X} exp=0x{exp_byte:02X} od_viol={od_viol}"
        else:
            fault_caught = False
            detail = "unknown"

        passed = clean0_ok and fault_caught and followup_ok
        return {
            "id": case["id"],
            "family": "i2c_open_drain",
            "clean0_ok": clean0_ok,
            "fault_caught": fault_caught,
            "followup_clean_ok": followup_ok,
            "od_violations": od_viol,
            "passed": passed,
            "detail": detail,
        }

    with ThreadPoolExecutor(max_workers=6) as ex:
        results = list(ex.map(_run_one, cases))

    return {
        "family": "i2c_open_drain",
        "total": len(results),
        "passed": sum(1 for r in results if r["passed"]),
        "fault_caught_count": sum(1 for r in results if r["fault_caught"]),
        "followup_clean_count": sum(1 for r in results if r["followup_clean_ok"]),
        "cases": results,
    }


# -----------------------------------------------------------------------------
# Family 4: Manchester (IEEE 802.3 Hardware DPLL0 Receiver)
# -----------------------------------------------------------------------------
def _build_manchester_dpll_rx_prog() -> List[int]:
    """Differential IEEE 802.3 Manchester receiver using live hardware DPLL0."""
    a = V02Asm(origin=0)
    a.label("wait_carrier")
    a.wait("WM_DIFF_ACT")                          # Wait for differential carrier start
    a.insn(rx="RX_CLR")                            # Clear RSR at frame start
    a.label("bit_loop")
    a.wait_dpll(unit=0, eof=1, rx="RX_SAMP_L0")    # Pop recovered bit from DPLL0 queue or catch EOF
    a.jflag("JF_EOF", "eof_clean")
    a.jmp("bit_loop")
    a.label("eof_clean")
    a.insn(rx="RX_CLR")                            # Discard partial bits on truncated frame EOF
    a.wait("WM_DIFF_IDLE")
    a.jmp("wait_carrier")
    return a.assemble()


def _emit_manchester_frame(
    cmds: List[str],
    byte_val: int,
    num_bits: int = 8,
    half_clks: int = 12,
    flip_bit_msb: Optional[int] = None,
    missing_mid_edge_bit: Optional[int] = None,
    mid_glitch_bit: Optional[int] = None,
    idle_clks: int = 40,
) -> None:
    """Emit differential IEEE 802.3 Manchester on uio[0]=D+, uio[1]=D- (idle=00)."""
    bits = byte_to_msb_bits(byte_val, 8)
    if flip_bit_msb is not None:
        bits[flip_bit_msb] ^= 1

    def _diff(p: int) -> int:
        return (1 if p else 2)  # uio[0]=p, uio[1]=1-p

    for i in range(num_bits):
        b = bits[i]
        h0 = 1 - b
        h1 = b
        if missing_mid_edge_bit is not None and i == missing_mid_edge_bit:
            # Corrupt mid-bit edge by holding first half-bit polarity across entire bit!
            h1 = h0
        cmds.append(f"P {_diff(h0):02X}")
        cmds.append(f"C {half_clks}")
        if mid_glitch_bit is not None and i == mid_glitch_bit:
            # Invert second half-bit center around sample point (phase 0x4000)
            cmds.append(f"P {_diff(h1):02X}")
            cmds.append("C 2")
            cmds.append(f"P {_diff(1 - h1):02X}")
            cmds.append("C 8")
            cmds.append(f"P {_diff(h1):02X}")
            cmds.append(f"C {half_clks - 10}")
        else:
            cmds.append(f"P {_diff(h1):02X}")
            cmds.append(f"C {half_clks}")

    # Differential idle (SE0: D+=0, D-=0 -> triggers DPLL0 EOF after eof_thresh clocks)
    cmds.append("P 00")
    cmds.append(f"C {idle_clks}")


def run_family4_manchester_scorecard() -> Dict[str, Any]:
    prog = _build_manchester_dpll_rx_prog()
    clean0 = 0xB4
    fault_base = 0x59
    clean2 = 0xC7

    cases: List[Dict[str, Any]] = []
    for b in range(8):
        cases.append({"id": f"manch_dpll_bit{b}_flip", "kind": "flip", "bit_idx": b})
    for b in (1, 3, 5, 7):
        cases.append({"id": f"manch_dpll_missing_midedge_bit{b}", "kind": "missing_edge", "bit_idx": b})
    for nb in (3, 5):
        cases.append({"id": f"manch_dpll_premature_eof_{nb}bits", "kind": "premature_eof", "nbits": nb})
    cases.append({"id": "manch_dpll_mid_sample_glitch_bit2", "kind": "mid_glitch", "bit_idx": 2})

    def _run_one(case: Dict[str, Any]) -> Dict[str, Any]:
        cmds: List[str] = ["P 00", "C 16"]
        emit_code_load(cmds, 0, prog)

        # Configure Hardware DPLL0 for 24-clock IEEE 802.3 Differential Manchester
        # step = round(65536 / 24) = 2731 (0x0AAB)
        dpll_pins = (0 << 12) | (8 << 8) | (1 << 4) | 0  # win=0, eof_thresh=8, pin_n=1, pin_p=0
        # en=1, manchester=1, diff_en=1, start=CARRIER(3), kp_shift=1, ki_en=1, ki_shift=0
        dpll_ctrl = (1 << 7) | (1 << 5) | (3 << 3) | (1 << 2) | (1 << 1) | 1
        cmds.append(f"W {gcsr(D.DPLL0_STEP):04X} {2731:04X}")
        cmds.append(f"W {gcsr(D.DPLL0_PINS):04X} {dpll_pins:04X}")
        cmds.append(f"W {gcsr(D.DPLL0_CTRL):04X} {dpll_ctrl:04X}")

        # Configure Thread 0: 8-bit RX MSB-first autopush; lane0=DPLL0_BIT, lane2=uio[0], lane3=uio[1]
        shift_cfg = (1 << 10) | (7 << 4) | 7
        cmds.append(f"W {tcsr(0, D.T_SHIFT):04X} {shift_cfg:04X}")
        cmds.append(f"W {tcsr(0, D.T_DIV):04X} 0000")
        cmds.append(f"W {tcsr(0, D.T_LANEIN0):04X} {(D.LANE_DPLL0_EOF << 8) | D.LANE_DPLL0_BIT:04X}")
        cmds.append(f"W {tcsr(0, D.T_LANEIN1):04X} {(1 << 8) | 0:04X}")
        cmds.append(f"W {tcsr(0, D.T_PC_CFG):04X} 0000")
        cmds.append(f"W {gcsr(D.G_CTRL):04X} 0001")
        cmds.append("C 20")

        # Frame 0: CLEAN
        _emit_manchester_frame(cmds, clean0)
        cmds.append("DRAIN_RX 0 0")

        # Frame 1: FAULTED
        k = case["kind"]
        if k == "flip":
            _emit_manchester_frame(cmds, fault_base, flip_bit_msb=case["bit_idx"])
        elif k == "missing_edge":
            _emit_manchester_frame(cmds, fault_base, missing_mid_edge_bit=case["bit_idx"])
        elif k == "premature_eof":
            _emit_manchester_frame(cmds, fault_base, num_bits=case["nbits"])
        elif k == "mid_glitch":
            _emit_manchester_frame(cmds, fault_base, mid_glitch_bit=case["bit_idx"])
        cmds.append("DRAIN_RX 0 1")

        # Frame 2: CLEAN follow-up (proves DPLL phase/trim/queue/EOF & VLIW FSM have zero sticky state!)
        _emit_manchester_frame(cmds, clean2)
        cmds.append("DRAIN_RX 0 2")
        cmds.append("LOG_DPLL0 2")

        res = _run_top_sim(case["id"], cmds)
        f0 = res["rx"].get(0, [])
        f1 = res["rx"].get(1, [])
        f2 = res["rx"].get(2, [])
        dpll_stat = res["dpll0"].get(2, {}).get("stat", 0)
        dpll_ovf = (dpll_stat >> 3) & 1

        clean0_ok = (f0 == [clean0])
        followup_ok = (f2 == [clean2]) and (dpll_ovf == 0)

        if k in ("flip", "missing_edge", "mid_glitch"):
            exp_bad = fault_base ^ (1 << (7 - case["bit_idx"]))
            fault_caught = (f1 == [exp_bad]) and (exp_bad != fault_base)
            detail = f"corrupted bit caught got={f1} exp={[exp_bad]} dpll_ovf={dpll_ovf}"
        elif k == "premature_eof":
            fault_caught = (f1 == [])
            detail = f"truncated frame rejected via DPLL EOF (0 partial pushes), f1={f1}"
        else:
            fault_caught = False
            detail = "unknown"

        passed = clean0_ok and fault_caught and followup_ok
        return {
            "id": case["id"],
            "family": "manchester_hw_dpll",
            "clean0_ok": clean0_ok,
            "fault_caught": fault_caught,
            "followup_clean_ok": followup_ok,
            "passed": passed,
            "detail": detail,
        }

    with ThreadPoolExecutor(max_workers=6) as ex:
        results = list(ex.map(_run_one, cases))

    return {
        "family": "manchester_hw_dpll",
        "total": len(results),
        "passed": sum(1 for r in results if r["passed"]),
        "fault_caught_count": sum(1 for r in results if r["fault_caught"]),
        "followup_clean_count": sum(1 for r in results if r["followup_clean_ok"]),
        "cases": results,
    }


# -----------------------------------------------------------------------------
# Family 5: CRC-8 Framed Serial (HW CRC0 Tap) — Sweep EVERY Payload & CRC Bit
# -----------------------------------------------------------------------------
def _build_crc8_serial_rx_prog() -> Tuple[List[int], int]:
    """16-bit framed serial RX (8b payload + 8b CRC-8) wired directly to hardware CRC0."""
    a = V02Asm(origin=0)
    a.label("wait_cs_low")
    a.wait("WM_PIN_0", 2)                        # Wait CSN == 0
    a.insn(rx="RX_CLR", crc="CRC_INIT")          # Autonomous HW CRC0 reset at EVERY frame start!
    a.label("bit_loop")
    a.wait("WM_PIN_1", 1)                        # Wait CLK == 1
    a.insn(rx="RX_SAMP_L0", crc="CRC_RX")        # Sample DATA & feed HW CRC0 in 1 VLIW bundle!
    a.wait("WM_PIN_0", 1)                        # Wait CLK == 0
    a.jmp("bit_loop")

    a.label("trap_cs_rise")
    a.insn(rx="RX_CLR")                          # Clear partial RSR on CSN rise (keep CRC0 readable!)
    a.jmp("wait_cs_low")
    return a.assemble(), a.labels["trap_cs_rise"]


def _emit_serial16_frame(
    cmds: List[str],
    word16: int,
    num_bits: int = 16,
    flip_bits_msb: Sequence[int] = (),
    half_clk: int = 20,
    cs_high_clks: int = 32,
) -> int:
    """Emit 16-bit MSB-first framed serial on uio[2]=CSN, uio[1]=CLK, uio[0]=DATA.
    Returns the actually transmitted 16-bit word (with faults applied).
    """
    bits = byte_to_msb_bits(word16, 16)
    for fb in flip_bits_msb:
        bits[fb] ^= 1
    tx_word = 0
    for b in bits:
        tx_word = (tx_word << 1) | b

    cmds.append("P F8")  # CSN=0, CLK=0
    cmds.append(f"C {half_clk + 16}")  # Give VLIW time to execute CRC_INIT before first CLK edge
    for i in range(num_bits):
        m = bits[i]
        cmds.append(f"P {0xF8 | m:02X}")
        cmds.append(f"C {half_clk}")
        cmds.append(f"P {0xFA | m:02X}")
        cmds.append(f"C {half_clk}")
        cmds.append(f"P {0xF8 | m:02X}")
        cmds.append("C 12")

    cmds.append("P FC")  # CSN=1 -> Pin-CLC0 trap resets RSR
    cmds.append(f"C {cs_high_clks}")
    return tx_word


def run_family5_crc8_scorecard() -> Dict[str, Any]:
    prog, trap_pc = _build_crc8_serial_rx_prog()
    p0, p1, p2 = 0xA5, 0x3C, 0x69
    _, f0_word = make_crc8_frame16(p0)
    _, f1_clean_word = make_crc8_frame16(p1)
    _, f2_word = make_crc8_frame16(p2)

    cases: List[Dict[str, Any]] = []
    for bit_pos in range(16):
        region = "payload" if bit_pos < 8 else "crc8"
        cases.append({
            "id": f"crc8_bit{bit_pos:02d}_{region}_flip",
            "kind": "bit_flip",
            "flip_bits": [bit_pos],
        })
    cases.append({
        "id": "crc8_double_bit_burst_b2_b11",
        "kind": "bit_flip",
        "flip_bits": [2, 11],
    })
    cases.append({
        "id": "crc8_premature_abort_11bits",
        "kind": "abort",
        "nbits": 11,
    })

    def _run_one(case: Dict[str, Any]) -> Dict[str, Any]:
        cmds: List[str] = ["P FC", "C 16"]
        emit_code_load(cmds, 0, prog)
        _emit_clc0_csn_rise_setup(cmds)

        # Configure Hardware CRC0: 8-bit normal (wm1=7, reflect=0), tap_en=1, eng=0, dir_rx=1 -> 0x0247
        cmds.append(f"W {gcsr(D.CRC0_BASE + 0):04X} 0247")
        cmds.append(f"W {gcsr(D.CRC0_BASE + 1):04X} 0007")  # POLY = 0x07 (CRC-8/SMBUS)
        cmds.append(f"W {gcsr(D.CRC0_BASE + 2):04X} 0000")
        cmds.append(f"W {gcsr(D.CRC0_BASE + 3):04X} 0000")  # INIT = 0x00
        cmds.append(f"W {gcsr(D.CRC0_BASE + 4):04X} 0000")

        # T0: 16-bit RX (bm1=15), MSB-first, autopush=1
        shift_cfg = (1 << 10) | (15 << 4) | 7
        cmds.append(f"W {tcsr(0, D.T_SHIFT):04X} {shift_cfg:04X}")
        cmds.append(f"W {tcsr(0, D.T_DIV):04X} 0000")
        cmds.append(f"W {tcsr(0, D.T_LANEIN0):04X} {(1 << 8) | 0:04X}")
        cmds.append(f"W {tcsr(0, D.T_LANEIN1):04X} 0002")
        cmds.append(f"W {tcsr(0, D.T_LANECFG):04X} 1000")  # CLC0 trap enabled
        cmds.append(f"W {tcsr(0, D.T_PC_CFG):04X} {((trap_pc & 0x7F) << 8):04X}")
        cmds.append(f"W {gcsr(D.G_CTRL):04X} 0001")
        cmds.append("C 20")

        # Frame 0: CLEAN
        _emit_serial16_frame(cmds, f0_word)
        cmds.append("DRAIN_RX 0 0")
        cmds.append("LOG_CRC0 0")

        # Frame 1: FAULTED
        if case["kind"] == "bit_flip":
            f1_tx = _emit_serial16_frame(cmds, f1_clean_word, flip_bits_msb=case["flip_bits"])
        else:
            f1_tx = _emit_serial16_frame(cmds, f1_clean_word, num_bits=case["nbits"])
        cmds.append("DRAIN_RX 0 1")
        cmds.append("LOG_CRC0 1")

        # Frame 2: CLEAN follow-up (Host NEVER writes CRC0 — VLIW CRC_INIT must clear fault residue!)
        _emit_serial16_frame(cmds, f2_word)
        cmds.append("DRAIN_RX 0 2")
        cmds.append("LOG_CRC0 2")

        res = _run_top_sim(case["id"], cmds)
        f0 = res["rx"].get(0, [])
        f1 = res["rx"].get(1, [])
        f2 = res["rx"].get(2, [])
        c0 = res["crc0"].get(0, -1)
        c1 = res["crc0"].get(1, -1)
        c2 = res["crc0"].get(2, -1)

        clean0_ok = (f0 == [f0_word]) and (c0 == 0x00)
        followup_ok = (f2 == [f2_word]) and (c2 == 0x00)

        if case["kind"] == "bit_flip":
            exp_syn = sw_crc8(byte_to_msb_bits(f1_tx, 16))
            fault_caught = (f1 == [f1_tx]) and (c1 != 0x00) and (c1 == exp_syn)
            detail = f"HW CRC0 caught fault syndrome=0x{c1:02X} (exp 0x{exp_syn:02X}), next CRC0=0x{c2:02X}"
        else:
            exp_syn = sw_crc8(byte_to_msb_bits(f1_tx, 16)[: case["nbits"]])
            fault_caught = (f1 == []) and (c1 == exp_syn)
            detail = f"aborted frame rejected (f1=[]), partial CRC0=0x{c1:02X}, next CRC0=0x{c2:02X}"

        passed = clean0_ok and fault_caught and followup_ok
        return {
            "id": case["id"],
            "family": "crc8_framed_serial",
            "clean0_ok": clean0_ok,
            "fault_caught": fault_caught,
            "followup_clean_ok": followup_ok,
            "passed": passed,
            "detail": detail,
        }

    with ThreadPoolExecutor(max_workers=6) as ex:
        results = list(ex.map(_run_one, cases))

    return {
        "family": "crc8_framed_serial",
        "total": len(results),
        "passed": sum(1 for r in results if r["passed"]),
        "fault_caught_count": sum(1 for r in results if r["fault_caught"]),
        "followup_clean_count": sum(1 for r in results if r["followup_clean_ok"]),
        "cases": results,
    }


# =============================================================================
# PART 2: SPEC-SENTENCE "PROMISES" & COUNTER-WRAP CORNER SUITE
# =============================================================================

def run_promise1_divider_boundaries() -> Dict[str, Any]:
    """Promise 1: Divider boundaries div = 0, 1, 511, 512 on turbo (L=1) & 4-slot (L=4)."""
    a = V02Asm(origin=0)
    a.rpt(body_len=1, count=6)
    a.insn(tx="TX_TOG", oe="OE_L0_DRV")
    a.halt()
    prog = a.assemble()

    configs: List[Tuple[str, List[int], int]] = []
    for div in (0, 1, 511, 512):
        configs.append((f"div_{div}_turbo_L1", [0], div))
        configs.append((f"div_{div}_barrel_L4", [0, 1, 2, 3], div))

    def _run_one(cfg: Tuple[str, List[int], int]) -> Dict[str, Any]:
        cid, wheel, div = cfg
        tdm_cfg, w0, w1 = pack_wheel(wheel)
        slot_clks = len(wheel)
        exp_delta = slot_clks * (div + 1)
        run_clks = max(200, exp_delta * 10 + 120)

        cmds: List[str] = ["P 00", "C 8"]
        emit_code_load(cmds, 0, prog)
        cmds.append(f"W {gcsr(D.PINSEL_BASE + 0):04X} {pinsel_val(0, 0):04X}")
        cmds.append(f"W {gcsr(D.TDM_WHEEL0):04X} {w0:04X}")
        cmds.append(f"W {gcsr(D.TDM_WHEEL1):04X} {w1:04X}")
        cmds.append(f"W {gcsr(D.TDM_CFG):04X} {tdm_cfg:04X}")
        cmds.append(f"W {tcsr(0, D.T_DIV):04X} {div:04X}")
        cmds.append(f"W {tcsr(0, D.T_LANECFG):04X} 0100")  # init_oe=1, init_out=0
        cmds.append(f"W {tcsr(0, D.T_PC_CFG):04X} 0000")
        cmds.append("LOG_EDGE 1")
        cmds.append(f"W {gcsr(D.G_CTRL):04X} 0001")
        cmds.append(f"WAIT_HALT 0 {run_clks}")
        cmds.append("C 8")

        res = _run_top_sim(cid, cmds)
        edges = res["edges"]
        deltas = [edges[i + 1][0] - edges[i][0] for i in range(len(edges) - 1)]
        passed = (len(edges) == 6) and all(d == exp_delta for d in deltas)
        return {
            "id": cid,
            "div": div,
            "wheel_len": slot_clks,
            "expected_delta_clks": exp_delta,
            "observed_deltas": deltas,
            "edge_count": len(edges),
            "passed": passed,
        }

    with ThreadPoolExecutor(max_workers=6) as ex:
        results = list(ex.map(_run_one, configs))

    return {
        "promise": "divider_boundaries",
        "total": len(results),
        "passed": sum(1 for r in results if r["passed"]),
        "cases": results,
    }


def run_promise2_dpll_trim_saturation() -> Dict[str, Any]:
    """Promise 2: 10-bit signed DPLL integral trim boundaries (+511, -512, zero wraparound)."""
    # cfg_step = 8192 (8 clks/bit nominal), win_cfg=1 (+/-0x6000 lock window), kp_shift=0, ki_en=1.
    # eff_step spans [7680, 8703]:
    #   - Fast edges (period=7 clks): 7*eff_step in [53760..60921] -> err_is_late (phase[15]==1) every edge -> +511!
    #   - Slow edges (period=9 clks): 9*eff_step mod 65536 in [3584..12791] -> err_is_early (phase[15]==0) -> -512!
    dpll_pins = (1 << 12) | (4 << 8) | (1 << 4) | 0  # win=1 (+/-0x6000), pin_p=0

    # Case 2a: Coarse ki_shift=3 (ki_mag=8) saturate +511 -> hold -> reverse to -512 -> hold
    ctrl_ki8 = (3 << 8) | (1 << 7) | (0 << 5) | (0 << 3) | 1  # free-running NRZ, kp=0, ki=1, ki_shift=3
    cmds_a: List[str] = [
        "P 00",
        "C 12",
        f"W {gcsr(D.DPLL0_STEP):04X} {8192:04X}",
        f"W {gcsr(D.DPLL0_PINS):04X} {dpll_pins:04X}",
        f"W {gcsr(D.DPLL0_CTRL):04X} {ctrl_ki8:04X}",
        "C 8",
        # 100 fast edges (period 7 clks): hits +511 by edge 64, 36 extra edges prove NO wraparound!
        "PIN_TOG_LOOP 100 7 0",
        "LOG_DPLL0 1",
        # 40 more fast edges: must remain pinned at +511
        "PIN_TOG_LOOP 40 7 0",
        "LOG_DPLL0 2",
        # Reverse direction: 16 nominal edges (period 8) pull off rail, then 160 slow edges (period 9) hit -512!
        "PIN_TOG_LOOP 16 8 0",
        "PIN_TOG_LOOP 160 9 0",
        "LOG_DPLL0 3",
        # 40 more slow edges: must remain pinned at -512 (NEVER wrap to +511!)
        "PIN_TOG_LOOP 40 9 0",
        "LOG_DPLL0 4",
    ]
    res_a = _run_top_sim("dpll_trim_ki8_pos_neg_sat", cmds_a)
    t1 = res_a["dpll0"][1]["trim_s16"]
    t2 = res_a["dpll0"][2]["trim_s16"]
    t3 = res_a["dpll0"][3]["trim_s16"]
    t4 = res_a["dpll0"][4]["trim_s16"]

    # Case 2b: Fine 1-LSB ki_shift=0 (ki_mag=1) exact boundary check at +511 and -512
    ctrl_ki1 = (0 << 8) | (1 << 7) | (0 << 5) | (0 << 3) | 1
    cmds_b_pos: List[str] = [
        "P 00",
        "C 12",
        f"W {gcsr(D.DPLL0_STEP):04X} {8192:04X}",
        f"W {gcsr(D.DPLL0_PINS):04X} {dpll_pins:04X}",
        f"W {gcsr(D.DPLL0_CTRL):04X} {ctrl_ki1:04X}",
        "C 8",
        "PIN_TOG_LOOP 580 7 0",
        "LOG_DPLL0 1",
    ]
    cmds_b_neg: List[str] = [
        "P 00",
        "C 12",
        f"W {gcsr(D.DPLL0_STEP):04X} {8192:04X}",
        f"W {gcsr(D.DPLL0_PINS):04X} {dpll_pins:04X}",
        f"W {gcsr(D.DPLL0_CTRL):04X} {ctrl_ki1:04X}",
        "C 8",
        "PIN_TOG_LOOP 580 9 0",
        "LOG_DPLL0 1",
    ]
    res_bp = _run_top_sim("dpll_trim_ki1_pos_sat", cmds_b_pos)
    res_bn = _run_top_sim("dpll_trim_ki1_neg_sat", cmds_b_neg)
    t_bp = res_bp["dpll0"][1]["trim_s16"]
    t_bn = res_bn["dpll0"][1]["trim_s16"]

    cases = [
        {
            "id": "dpll_trim_pos_sat_plus511_ki8",
            "observed": t1,
            "held": t2,
            "expected": 511,
            "passed": (t1 == 511) and (t2 == 511),
        },
        {
            "id": "dpll_trim_neg_sat_minus512_ki8",
            "observed": t3,
            "held": t4,
            "expected": -512,
            "passed": (t3 == -512) and (t4 == -512),
        },
        {
            "id": "dpll_trim_pos_sat_plus511_ki1_1lsb",
            "observed": t_bp,
            "expected": 511,
            "passed": (t_bp == 511),
        },
        {
            "id": "dpll_trim_neg_sat_minus512_ki1_1lsb",
            "observed": t_bn,
            "expected": -512,
            "passed": (t_bn == -512),
        },
    ]
    return {
        "promise": "dpll_10bit_signed_trim_saturation",
        "total": len(cases),
        "passed": sum(1 for c in cases if c["passed"]),
        "cases": cases,
    }


def run_promise3_fifo_boundaries() -> Dict[str, Any]:
    """Promise 3: FIFO boundary semantics (unit `braavos_fifo.v` + live full-chip TX/RX FIFO)."""
    # Part 3a: Exhaustive cycle-accurate unit verification of src/braavos_fifo.v
    vvp_fifo = _compile_fifo_vvp()
    res_u = subprocess.run(["vvp", str(vvp_fifo)], capture_output=True, text=True, timeout=15, check=False)
    if res_u.returncode != 0 or "FIFO_UNIT_DONE" not in res_u.stdout:
        raise RuntimeError(f"FIFO unit sim failed:\n{res_u.stdout}\n{res_u.stderr}")

    unit_checks: List[Dict[str, Any]] = []
    unit_errors = -1
    for line in res_u.stdout.splitlines():
        parts = line.strip().split()
        if not parts:
            continue
        if parts[0] in ("PASS", "FAIL"):
            unit_checks.append({
                "id": f"fifo_unit_{parts[1].lower()}",
                "passed": (parts[0] == "PASS"),
                "detail": " ".join(parts[2:]),
            })
        elif parts[0] == "FIFO_UNIT_DONE":
            unit_errors = int(parts[1].split("=")[1])

    # Part 3b: End-to-end inside live tt_um_lucasew0_braavos_v02:
    #   - Empty RX FIFO pop via Host SPI -> safe no-op
    #   - Fill TX FIFO (4 words), overflow push rejected cleanly
    #   - Simultaneous Host SPI TX push + Thread 0 TX_PULL pop on the EXACT SAME CYCLE while FULL!
    #   - Fill -> Drain -> Refill wraparound through T0 loopback (TX_PULL -> shift out -> loopback -> RX_PUSH)
    # Build T0 program: wait60(N), pull 4 words and copy each bit-exact to RX FIFO via uio[0] loopback!
    # Even simpler: T0 uses TX_PULL + 16-bit loopback on uio[0] (or 8-bit loopback) to push every pulled word into RX!
    def _build_tx_to_rx_echo_prog(wait_clks: int, count: int) -> List[int]:
        a = V02Asm(origin=0)
        if wait_clks > 0:
            a.wait60(wait_clks)
        a.set_x(count - 1)
        a.label("word_loop")
        a.insn(tx="TX_PULL")                     # Pops 1 word from TX FIFO into TSR!
        a.rpt(body_len=2, count=8)               # Shift 8 bits MSB-first out uio[0], sample back from uio[0]
        a.insn(tx="TX_TSR", oe="OE_L0_DRV")      # Drive bit onto uio[0]
        a.insn(rx="RX_SAMP_L0")                  # Sample uio[0] (2-FF synced) -> wait: 4 clks >= 2-FF sync!
        a.jnz_x("word_loop")
        a.halt()
        return a.assemble()

    # Wait: let's verify loopback delay! `TX_TSR` commits on cycle T (updates uio_out[0] at T+1).
    # `uio_in[0]` reflects `uio_out[0]` at T+1 -> `uio_s1` at T+2 -> `uio_s2` at T+3!
    # In 4-slot wheel, next insn `RX_SAMP_L0` executes at T+4 (AFTER T+3!), so `uio_s2[0]` ALREADY has the exact bit!
    # Now let's calibrate `wait_clks` so Host SPI push of `0xBEEF` lands on the EXACT SAME clock cycle
    # that T0 executes `TX_PULL` while `u_txf.full == 1`!
    # Let's first run a quick sweep of `wait_clks` in range or compute exact Host SPI write duration:
    # A Host SPI `spi_write16` takes: 3 + 5*8*8 + 3 + 4 = 330 clocks; write strobe fires right after byte 4 bit 0 rises
    # + 2-FF sync = 3 + 40*8 - 4 + 2 = 321 clocks after spi_write16 starts!
    # When we write G_CTRL=1 (finishes 7 clocks after strobe), then immediately start `W T0_TXDATA BEEF`,
    # the `T0_TXDATA` write strobe fires ~328 clocks after G_CTRL strobe!
    # Let's find the exact `wait_clks` that produces `fifo_sf_hit >= 1` (guaranteed deterministic!)
    simul_hit_res: Optional[Dict[str, Any]] = None
    chosen_wait = -1
    for w_try in range(304, 336):
        prog_sf = _build_tx_to_rx_echo_prog(w_try, 4)
        cmds_sf: List[str] = ["OD 01", "P FF", "C 8"]  # OD 01 with drv=1 loops uio_out[0] -> uio_in[0] when OE=1!
        # Wait: OD_MASK=0 on T0, and for OD 01 in TB: uio_in[0] = (uio_oe[0] ? uio_out[0] : 1) & 1 = uio_out[0]!
        # That's a clean zero-delay external wire loopback uio_out[0] -> uio_in[0]!
        emit_code_load(cmds_sf, 0, prog_sf)
        cmds_sf.append(f"W {gcsr(D.PINSEL_BASE + 0):04X} {pinsel_val(0, 0):04X}")
        shift_cfg = (1 << 10) | (7 << 4) | 7  # 8-bit TX/RX, MSB-first, autopush=1
        cmds_sf.append(f"W {tcsr(0, D.T_SHIFT):04X} {shift_cfg:04X}")
        cmds_sf.append(f"W {tcsr(0, D.T_DIV):04X} 0000")
        cmds_sf.append(f"W {tcsr(0, D.T_LANEIN0):04X} 0000")
        cmds_sf.append(f"W {tcsr(0, D.T_LANECFG):04X} 0100")
        cmds_sf.append(f"W {tcsr(0, D.T_PC_CFG):04X} 0000")
        # Empty RX pop check before start
        cmds_sf.append(f"R {tcsr(0, D.T_RXDATA):04X} 10")
        cmds_sf.append(f"R {tcsr(0, D.T_CTRL):04X} 11")
        # Fill TX FIFO with 4 distinct bytes [0x11, 0x22, 0x33, 0x44]
        for b in (0x11, 0x22, 0x33, 0x44):
            cmds_sf.append(f"W {tcsr(0, D.T_TXDATA):04X} {b:04X}")
        # Overflow push when full (0xDE) -> must be rejected!
        cmds_sf.append(f"W {tcsr(0, D.T_TXDATA):04X} 00DE")
        # Start T0, and immediately issue Host SPI push of 0xBE timed to collide with T0's first TX_PULL!
        cmds_sf.append(f"W {gcsr(D.G_CTRL):04X} 0001")
        cmds_sf.append(f"W {tcsr(0, D.T_TXDATA):04X} 00BE")
        cmds_sf.append("WAIT_HALT 0 1200")
        cmds_sf.append("DRAIN_RX 0 0")
        cmds_sf.append("STAT")
        res_sf = _run_top_sim(f"fifo_top_simul_w{w_try}", cmds_sf)
        if res_sf["stat"].get("fifo_sf", 0) >= 1:
            simul_hit_res = res_sf
            chosen_wait = w_try
            break

    top_sf_ok = False
    top_empty_pop_ok = False
    top_rx_words: List[int] = []
    if simul_hit_res is not None:
        top_rx_words = simul_hit_res["rx"].get(0, [])
        ctrl_after_empty_pop = simul_hit_res["rd"].get(11, 0)
        top_empty_pop_ok = ((ctrl_after_empty_pop >> 4) & 1) == 1  # rxf_empty stayed 1!
        top_sf_ok = (
            simul_hit_res["stat"].get("fifo_sf", 0) >= 1
            and top_rx_words == [0x11, 0x22, 0x33, 0x44]
        )

    # Part 3c: Top-level TX/RX FIFO fill -> drain -> refill wraparound (3 consecutive 4-word laps = 12 words)
    prog_wrap = _build_tx_to_rx_echo_prog(0, 4)
    cmds_w: List[str] = ["OD 01", "P FF", "C 8"]
    emit_code_load(cmds_w, 0, prog_wrap)
    cmds_w.append(f"W {gcsr(D.PINSEL_BASE + 0):04X} {pinsel_val(0, 0):04X}")
    cmds_w.append(f"W {tcsr(0, D.T_SHIFT):04X} {(1 << 10) | (7 << 4) | 7:04X}")
    cmds_w.append(f"W {tcsr(0, D.T_DIV):04X} 0000")
    cmds_w.append(f"W {tcsr(0, D.T_LANEIN0):04X} 0000")
    cmds_w.append(f"W {tcsr(0, D.T_LANECFG):04X} 0100")
    cmds_w.append(f"W {tcsr(0, D.T_PC_CFG):04X} 0000")
    lap_expected = [
        [0xA1, 0xA2, 0xA3, 0xA4],
        [0xB1, 0xB2, 0xB3, 0xB4],
        [0xC1, 0xC2, 0xC3, 0xC4],
    ]
    for lap_i, words in enumerate(lap_expected):
        for w in words:
            cmds_w.append(f"W {tcsr(0, D.T_TXDATA):04X} {w:04X}")
        cmds_w.append(f"W {gcsr(D.G_CTRL):04X} 0001")
        cmds_w.append("WAIT_HALT 0 800")
        cmds_w.append(f"DRAIN_RX 0 {lap_i}")
    res_w = _run_top_sim("fifo_top_wraparound_3laps", cmds_w)
    wrap_ok = all(res_w["rx"].get(i, []) == lap_expected[i] for i in range(3))

    cases = list(unit_checks) + [
        {
            "id": "fifo_top_empty_rx_pop_noop",
            "passed": top_empty_pop_ok,
            "detail": f"rxf_empty preserved={top_empty_pop_ok}",
        },
        {
            "id": "fifo_top_simul_push_pop_when_full",
            "passed": top_sf_ok,
            "detail": f"exact_same_cycle_hit={simul_hit_res['stat'].get('fifo_sf', 0) if simul_hit_res else 0} "
                      f"(wait60={chosen_wait}), rx_words={top_rx_words}",
        },
        {
            "id": "fifo_top_fill_drain_refill_wraparound",
            "passed": wrap_ok,
            "detail": f"3 laps x 4 words bit-exact={wrap_ok}",
        },
    ]
    return {
        "promise": "fifo_boundary_semantics",
        "unit_errors": unit_errors,
        "total": len(cases),
        "passed": sum(1 for c in cases if c["passed"]),
        "cases": cases,
    }


def run_promise4_flow_rpt_boundaries() -> Dict[str, Any]:
    """Promise 4: FLOW_RPT max-repeat (127) and 1-instruction tight-loop boundaries."""
    specs: List[Dict[str, Any]] = []
    for mode_name, wheel in (("turbo_L1", [0]), ("barrel_L4", [0, 1, 2, 3])):
        specs.extend([
            {"id": f"rpt_1inst_max127_{mode_name}",   "wheel": wheel, "kind": "imm",  "body": 1, "cnt": 127, "exp_edges": 127},
            {"id": f"rpt_1inst_cnt1_{mode_name}",     "wheel": wheel, "kind": "imm",  "body": 1, "cnt": 1,   "exp_edges": 1},
            {"id": f"rpt_1inst_cnt2_{mode_name}",     "wheel": wheel, "kind": "imm",  "body": 1, "cnt": 2,   "exp_edges": 2},
            {"id": f"rpt_1inst_viaX_127_{mode_name}", "wheel": wheel, "kind": "viaX", "body": 1, "x": 127,   "exp_edges": 127},
            {"id": f"rpt_1inst_viaX_0_{mode_name}",   "wheel": wheel, "kind": "viaX", "body": 1, "x": 0,     "exp_edges": 1},
            {"id": f"rpt_8inst_max127_{mode_name}",   "wheel": wheel, "kind": "imm",  "body": 8, "cnt": 127, "exp_edges": 127},
            {"id": f"rpt_back2back_5_7_{mode_name}",  "wheel": wheel, "kind": "b2b",  "body": 1, "exp_edges": 12},
        ])

    def _run_one(sp: Dict[str, Any]) -> Dict[str, Any]:
        a = V02Asm(origin=0)
        k = sp["kind"]
        if k == "imm":
            a.rpt(body_len=sp["body"], count=sp["cnt"])
            a.insn(tx="TX_TOG", oe="OE_L0_DRV")
            for _ in range(sp["body"] - 1):
                a.insn()
            a.halt()
        elif k == "viaX":
            a.set_x(sp["x"])
            a.rpt(body_len=1, count=0)  # count=0 -> uses X[6:0]!
            a.insn(tx="TX_TOG", oe="OE_L0_DRV")
            a.halt()
        elif k == "b2b":
            a.rpt(body_len=1, count=5)
            a.insn(tx="TX_TOG", oe="OE_L0_DRV")
            a.rpt(body_len=1, count=7)
            a.insn(tx="TX_TOG", oe="OE_L0_DRV")
            a.halt()
        prog = a.assemble()

        wheel = sp["wheel"]
        tdm_cfg, w0, w1 = pack_wheel(wheel)
        exp_step = len(wheel) * sp["body"]
        max_run = exp_step * (sp["exp_edges"] + 20) + 100

        cmds: List[str] = ["P 00", "C 8"]
        emit_code_load(cmds, 0, prog)
        cmds.append(f"W {gcsr(D.PINSEL_BASE + 0):04X} {pinsel_val(0, 0):04X}")
        cmds.append(f"W {gcsr(D.TDM_WHEEL0):04X} {w0:04X}")
        cmds.append(f"W {gcsr(D.TDM_WHEEL1):04X} {w1:04X}")
        cmds.append(f"W {gcsr(D.TDM_CFG):04X} {tdm_cfg:04X}")
        cmds.append(f"W {tcsr(0, D.T_DIV):04X} 0000")
        cmds.append(f"W {tcsr(0, D.T_LANECFG):04X} 0100")
        cmds.append(f"W {tcsr(0, D.T_PC_CFG):04X} 0000")
        cmds.append("LOG_EDGE 1")
        cmds.append(f"W {gcsr(D.G_CTRL):04X} 0001")
        cmds.append(f"WAIT_HALT 0 {max_run}")
        cmds.append("C 8")

        res = _run_top_sim(sp["id"], cmds)
        edges = res["edges"]
        deltas = [edges[i + 1][0] - edges[i][0] for i in range(len(edges) - 1)]
        if k == "b2b":
            # Between 5th and 6th toggle sits the second FLOW_RPT instruction (+1 slot, +1 flush in turbo)
            passed = (len(edges) == sp["exp_edges"]) and all(d == len(wheel) for d in deltas[:4]) and all(d == len(wheel) for d in deltas[5:])
        else:
            passed = (len(edges) == sp["exp_edges"]) and all(d == exp_step for d in deltas)
        return {
            "id": sp["id"],
            "wheel_len": len(wheel),
            "expected_edges": sp["exp_edges"],
            "observed_edges": len(edges),
            "expected_step_clks": exp_step,
            "unique_deltas": sorted(set(deltas)),
            "passed": passed,
        }

    with ThreadPoolExecutor(max_workers=6) as ex:
        results = list(ex.map(_run_one, specs))

    return {
        "promise": "flow_rpt_boundaries",
        "total": len(results),
        "passed": sum(1 for r in results if r["passed"]),
        "cases": results,
    }


def run_promise5_simultaneous_w1c_vs_event() -> Dict[str, Any]:
    """Promise 5: Simultaneous W1C interrupt clear + new hardware event on the EXACT SAME cycle.

    Documented RTL precedence in `braavos_v02_barrel_core.v`, `braavos_v02_top.v`, and
    `braavos_v02_pin_fe.v`: CSR write appears last in the sequential `always @(posedge clk)`
    block, so an exact same-cycle W1C clear + hardware set deterministically yields `0`
    (CSR-write priority), an event 1 cycle BEFORE clear yields `0`, and an event 1 cycle
    AFTER clear latches cleanly to `1`.

    Verifies all 3 interrupt/W1C paths (`T_IRQ`, `HOST_IRQ`, `CLC_STAT`) across
    `delta in {-1, 0, +1}` with passive RTL collision counters proving non-vacuity!
    """
    cases: List[Dict[str, Any]] = []

    # --- Path A: Thread `t_irq` (`CSR_T_CTRL[6]` W1C) vs `FLOW_IRQ` (`ex_set_irq`) ---
    def _run_tirq(pad_clks: int, probe: bool = False) -> Dict[str, Any]:
        a = V02Asm(origin=0)
        a.wait60(360)
        a.irq(host_irq=0)
        a.insn(dly=4)  # Keep T0 alive past T+1 so W T0_CTRL=0x0041 never collides with FLOW_HALT
        a.halt()
        tdm_cfg, w0, w1 = pack_wheel([0])
        cmds: List[str] = ["P 00", "C 8"]
        emit_code_load(cmds, 0, a.assemble())
        cmds.append(f"W {gcsr(D.TDM_WHEEL0):04X} {w0:04X}")
        cmds.append(f"W {gcsr(D.TDM_WHEEL1):04X} {w1:04X}")
        cmds.append(f"W {gcsr(D.TDM_CFG):04X} {tdm_cfg:04X}")
        cmds.append(f"W {tcsr(0, D.T_DIV):04X} 0000")
        cmds.append(f"W {tcsr(0, D.T_PC_CFG):04X} 0000")
        if probe:
            cmds.append("W1C_PROBE 1")
        cmds.append(f"W {gcsr(D.G_CTRL):04X} 0001")
        if pad_clks > 0:
            cmds.append(f"C {pad_clks}")
        cmds.append(f"W {tcsr(0, D.T_CTRL):04X} 0041")  # keep running=1, W1C t_irq=1
        cmds.append("WAIT_HALT 0 500")
        cmds.append(f"R {tcsr(0, D.T_CTRL):04X} 1")
        cmds.append("STAT")
        return _run_top_sim(f"w1c_tirq_p{pad_clks}", cmds)

    p_tirq = _run_tirq(0, probe=True)["probe"]
    tirq_pad = p_tirq["EVT_TIRQ"] - p_tirq["CSR_TIRQ"]
    assert tirq_pad >= 2, f"Unexpected T_IRQ probe delta: {p_tirq}"
    r_tb = _run_tirq(tirq_pad + 1)  # clear 1 clk AFTER event (event before clear -> cleared 0)
    r_t0 = _run_tirq(tirq_pad)      # exact SAME cycle collision
    r_ta = _run_tirq(tirq_pad - 1)  # clear 1 clk BEFORE event (event after clear -> latched 1)
    tirq_before = (r_tb["rd"][1] >> 6) & 1
    tirq_same = (r_t0["rd"][1] >> 6) & 1
    tirq_after = (r_ta["rd"][1] >> 6) & 1
    hit_0 = r_t0["stat"].get("w1c_tirq", 0)
    cases.append({
        "id": "w1c_t_irq_same_cycle_and_neighbors",
        "aligned_pad_clks": tirq_pad,
        "event_before_clear_flag": tirq_before,
        "same_cycle_flag": tirq_same,
        "same_cycle_collision_hits": hit_0,
        "event_after_clear_flag": tirq_after,
        "documented_policy": "csr_write_priority_on_same_cycle",
        "passed": (hit_0 >= 1) and (tirq_before == 0) and (tirq_same == 0) and (tirq_after == 1),
    })

    # --- Path B: Global `host_irq` (`CSR_HOST_IRQ` write 0) vs `core_host_irq_pulse` ---
    def _run_hirq(pad_clks: int, probe: bool = False) -> Dict[str, Any]:
        a = V02Asm(origin=0)
        a.wait60(360)
        a.irq(host_irq=1)
        a.halt()
        tdm_cfg, w0, w1 = pack_wheel([0])
        cmds: List[str] = ["P 00", "C 8"]
        emit_code_load(cmds, 0, a.assemble())
        cmds.append(f"W {gcsr(D.TDM_WHEEL0):04X} {w0:04X}")
        cmds.append(f"W {gcsr(D.TDM_WHEEL1):04X} {w1:04X}")
        cmds.append(f"W {gcsr(D.TDM_CFG):04X} {tdm_cfg:04X}")
        cmds.append(f"W {tcsr(0, D.T_DIV):04X} 0000")
        cmds.append(f"W {tcsr(0, D.T_PC_CFG):04X} 0000")
        if probe:
            cmds.append("W1C_PROBE 1")
        cmds.append(f"W {gcsr(D.G_CTRL):04X} 0001")
        if pad_clks > 0:
            cmds.append(f"C {pad_clks}")
        cmds.append(f"W {gcsr(D.HOST_IRQ):04X} 0000")
        cmds.append("WAIT_HALT 0 500")
        cmds.append(f"R {gcsr(D.HOST_IRQ):04X} 1")
        cmds.append("STAT")
        return _run_top_sim(f"w1c_hirq_p{pad_clks}", cmds)

    p_hirq = _run_hirq(0, probe=True)["probe"]
    hirq_pad = p_hirq["EVT_HIRQ"] - p_hirq["CSR_HIRQ"]
    assert hirq_pad >= 2, f"Unexpected HOST_IRQ probe delta: {p_hirq}"
    r_hb = _run_hirq(hirq_pad + 1)
    r_h0 = _run_hirq(hirq_pad)
    r_ha = _run_hirq(hirq_pad - 1)
    hirq_before = r_hb["rd"][1] & 1
    hirq_same = r_h0["rd"][1] & 1
    hirq_after = r_ha["rd"][1] & 1
    hit_h0 = r_h0["stat"].get("w1c_hirq", 0)
    cases.append({
        "id": "w1c_host_irq_same_cycle_and_neighbors",
        "aligned_pad_clks": hirq_pad,
        "event_before_clear_flag": hirq_before,
        "same_cycle_flag": hirq_same,
        "same_cycle_collision_hits": hit_h0,
        "event_after_clear_flag": hirq_after,
        "documented_policy": "csr_write_priority_on_same_cycle",
        "passed": (hit_h0 >= 1) and (hirq_before == 0) and (hirq_same == 0) and (hirq_after == 1),
    })

    # --- Path C: Pin-CLC `clc_latched` (`CSR_CLC_STAT[4]` W1C) vs `clc_fire_r[0]` ---
    def _run_clc(pad_clks: int, probe: bool = False) -> Dict[str, Any]:
        a = V02Asm(origin=0)
        a.wait60(360)
        a.insn(tx="TX_C1", oe="OE_L0_DRV")
        a.halt()
        tdm_cfg, w0, w1 = pack_wheel([0])
        in_cfg = (D.CLC_CONST1 << 12) | (D.CLC_CONST1 << 8) | (D.CLC_CONST1 << 4) | D.CLC_UIO0
        cmds: List[str] = ["OD 01", "P FF", "C 8"]
        emit_code_load(cmds, 0, a.assemble())
        cmds.append(f"W {gcsr(D.PINSEL_BASE + 0):04X} {pinsel_val(0, 0):04X}")
        cmds.append(f"W {gcsr(D.TDM_WHEEL0):04X} {w0:04X}")
        cmds.append(f"W {gcsr(D.TDM_WHEEL1):04X} {w1:04X}")
        cmds.append(f"W {gcsr(D.TDM_CFG):04X} {tdm_cfg:04X}")
        cmds.append(f"W {tcsr(0, D.T_DIV):04X} 0000")
        cmds.append(f"W {tcsr(0, D.T_LANECFG):04X} 0100")  # init_out=0, init_oe=1
        cmds.append(f"W {tcsr(0, D.T_PC_CFG):04X} 0000")
        cmds.append(f"W {gcsr(D.CLC_BASE + 0):04X} 8000")
        cmds.append(f"W {gcsr(D.CLC_BASE + 1):04X} {in_cfg:04X}")
        cmds.append(f"W {gcsr(D.CLC_BASE + 2):04X} 0003")  # en=1, sustain=1
        if probe:
            cmds.append("W1C_PROBE 1")
        cmds.append(f"W {gcsr(D.G_CTRL):04X} 0001")
        if pad_clks > 0:
            cmds.append(f"C {pad_clks}")
        cmds.append(f"W {gcsr(D.CLC_STAT):04X} 0010")      # W1C clc_latched[0]
        cmds.append("WAIT_HALT 0 500")
        cmds.append("C 12")
        cmds.append(f"R {gcsr(D.CLC_STAT):04X} 1")
        cmds.append("STAT")
        return _run_top_sim(f"w1c_clc_p{pad_clks}", cmds)

    p_clc = _run_clc(0, probe=True)["probe"]
    clc_pad = p_clc["EVT_CLC"] - p_clc["CSR_CLC"]
    assert clc_pad >= 2, f"Unexpected CLC_STAT probe delta: {p_clc}"
    r_cb = _run_clc(clc_pad + 1)
    r_c0 = _run_clc(clc_pad)
    r_ca = _run_clc(clc_pad - 1)
    clc_before = (r_cb["rd"][1] >> 4) & 1
    clc_same = (r_c0["rd"][1] >> 4) & 1
    clc_after = (r_ca["rd"][1] >> 4) & 1
    hit_c0 = r_c0["stat"].get("w1c_clc", 0)
    cases.append({
        "id": "w1c_clc_stat_same_cycle_and_neighbors",
        "aligned_pad_clks": clc_pad,
        "event_before_clear_flag": clc_before,
        "same_cycle_flag": clc_same,
        "same_cycle_collision_hits": hit_c0,
        "event_after_clear_flag": clc_after,
        "documented_policy": "csr_write_priority_on_same_cycle",
        "passed": (hit_c0 >= 1) and (clc_before == 0) and (clc_same == 0) and (clc_after == 1),
    })

    return {
        "promise": "simultaneous_w1c_clear_vs_hw_event",
        "total": len(cases),
        "passed": sum(1 for c in cases if c["passed"]),
        "cases": cases,
    }


def run_promise6_open_drain_hardware_clamp() -> Dict[str, Any]:
    """Promise 6: Open-drain hardware clamp `!(uio_oe & uio_out)` enforced across all drive ops."""
    # Gauntlet VLIW program attempting EVERY possible drive-HIGH and drive-LOW opcode across all 4 lanes!
    a = V02Asm(origin=0)
    a.insn(tx="TX_PULL", oe="OE_DIFF_DRV")                 # Pull 0xFF into TSR
    a.insn(tx="TX_C1", oe="OE_L0_DRV", ss="SS_L1_1")
    a.insn(tx="TX_C0", oe="OE_L0_DRV", ss="SS_L1_0")
    a.insn(tx="TX_TOG", oe="OE_L0_DRV", ss="SS_L1_TOG")
    a.insn(tx="TX_DIFF_J", oe="OE_DIFF_DRV")
    a.insn(tx="TX_DIFF_K", oe="OE_DIFF_DRV")
    a.insn(tx="TX_SE0", oe="OE_DIFF_DRV")
    a.insn(tx="TX_L2_1", ss="SS_L3_1")
    a.insn(tx="TX_L2_0", ss="SS_L3_0")
    a.insn(tx="TX_L2_1", ss="SS_L3_1")
    a.rpt(body_len=2, count=8)
    a.insn(tx="TX_DIFF_PEEK", oe="OE_DIFF_DRV")
    a.insn(tx="TX_DIFF_SHIFT", oe="OE_DIFF_DRV")
    a.insn(tx="TX_PULL", oe="OE_L0_DRV")                   # Pull 0xAA into TSR
    a.rpt(body_len=2, count=8)
    a.insn(tx="TX_TSR_PEEK", oe="OE_L0_DRV", ss="SS_L1_1")
    a.insn(tx="TX_TSR_INV", oe="OE_L0_DRV", ss="SS_L1_TOG")
    a.insn(tx="TX_C1", oe="OE_L0_DRV", ss="SS_L1_OD0")
    a.insn(tx="TX_IDLE_DIFF", oe="OE_ALL_HIZ")
    a.halt()
    prog = a.assemble()

    # Sweep full mask (0xF), alternating masks (0x5, 0xA), and push-pull control (0x0)
    # Plus include a second thread (T1) driving push-pull HIGH on uio[4] to prove non-vacuity!
    mask_specs = [
        ("od_mask_all_4_lanes_0xF", 0xF, 0x0F),
        ("od_mask_even_lanes_0x5",  0x5, 0x05),
        ("od_mask_odd_lanes_0xA",   0xA, 0x0A),
        ("od_mask_lane01_i2c_0x3",  0x3, 0x03),
    ]

    cases: List[Dict[str, Any]] = []
    for cid, od_m, chk_m in mask_specs:
        cmds: List[str] = [f"CHK_OD {chk_m:02X}", "P FF", "C 8"]
        emit_code_load(cmds, 0, prog)
        # Map T0 lanes 0..3 -> uio[0..3]
        for lane in range(4):
            cmds.append(f"W {gcsr(D.PINSEL_BASE + lane):04X} {pinsel_val(0, lane):04X}")
        # Also map T1 lane 0 -> uio[4] as unmasked push-pull HIGH control (non-vacuity witness!)
        t1_prog = V02Asm(origin=0).insn(tx="TX_C1", oe="OE_L0_DRV", dly=5).halt().assemble()
        emit_code_load(cmds, 1, t1_prog)
        cmds.append(f"W {gcsr(D.PINSEL_BASE + 4):04X} {pinsel_val(1, 0):04X}")

        # Deliberately set init_out=0xF, init_oe=0xF along with od_mask!
        lanecfg0 = (0xF << 8) | (0xF << 4) | (od_m & 0xF)
        cmds.append(f"W {tcsr(0, D.T_LANECFG):04X} {lanecfg0:04X}")
        cmds.append(f"W {tcsr(0, D.T_SHIFT):04X} 0077")
        cmds.append(f"W {tcsr(0, D.T_DIV):04X} 0000")
        cmds.append(f"W {tcsr(0, D.T_TXDATA):04X} 00FF")
        cmds.append(f"W {tcsr(0, D.T_TXDATA):04X} 00AA")
        cmds.append(f"W {tcsr(1, D.T_LANECFG):04X} 0110")  # push-pull init_out=1, init_oe=1
        cmds.append(f"W {gcsr(D.G_CTRL):04X} 0003")        # Launch T0 + T1
        cmds.append("WAIT_HALT 0 600")
        cmds.append("C 16")
        cmds.append("STAT")

        res = _run_top_sim(cid, cmds)
        od_viol = res["stat"].get("od_viol", -1)
        pp_one = res["stat"].get("pp_one", 0)
        passed = (od_viol == 0) and (pp_one > 0)
        cases.append({
            "id": cid,
            "od_mask_hex": f"0x{od_m:X}",
            "od_violations": od_viol,
            "unmasked_pp_high_cycles": pp_one,
            "passed": passed,
        })

    return {
        "promise": "open_drain_hardware_clamp",
        "total": len(cases),
        "passed": sum(1 for c in cases if c["passed"]),
        "cases": cases,
    }


# =============================================================================
# Full Suite Orchestrator & JSON Report Writer
# =============================================================================
def run_all_and_write_report(out_path: Path = RESULTS_JSON) -> Dict[str, Any]:
    t0 = time.monotonic()

    # Part 1: 5 Protocol Families Clean -> Faulted -> Clean Recovery Scorecard
    p1_families = [
        run_family1_uart_scorecard(),
        run_family2_spi_scorecard(),
        run_family3_i2c_scorecard(),
        run_family4_manchester_scorecard(),
        run_family5_crc8_scorecard(),
    ]
    p1_total = sum(f["total"] for f in p1_families)
    p1_passed = sum(f["passed"] for f in p1_families)
    p1_fault_caught = sum(f["fault_caught_count"] for f in p1_families)
    p1_followup_clean = sum(f["followup_clean_count"] for f in p1_families)

    # Part 2: 6 Spec-Sentence Promises & Counter-Wrap Corners
    p2_suites = [
        run_promise1_divider_boundaries(),
        run_promise2_dpll_trim_saturation(),
        run_promise3_fifo_boundaries(),
        run_promise4_flow_rpt_boundaries(),
        run_promise5_simultaneous_w1c_vs_event(),
        run_promise6_open_drain_hardware_clamp(),
    ]
    p2_total = sum(s["total"] for s in p2_suites)
    p2_passed = sum(s["passed"] for s in p2_suites)

    elapsed = round(time.monotonic() - t0, 2)
    report: Dict[str, Any] = {
        "suite": "fault_followup_and_promises_v0312",
        "rtl_target": "tt_um_lucasew0_braavos_v02 (frozen 5c15dbb, live iverilog + IHP 512x16 SRAM)",
        "elapsed_sec": elapsed,
        "summary": {
            "part1_families": len(p1_families),
            "part1_total_cases": p1_total,
            "part1_passed": p1_passed,
            "part1_fault_caught": p1_fault_caught,
            "part1_followup_clean_passed": p1_followup_clean,
            "part2_promise_groups": len(p2_suites),
            "part2_total_cases": p2_total,
            "part2_passed": p2_passed,
            "grand_total_cases": p1_total + p2_total,
            "grand_total_passed": p1_passed + p2_passed,
            "all_passed": (p1_passed == p1_total) and (p2_passed == p2_total),
        },
        "part1_fault_followup_scorecard": p1_families,
        "part2_promises_and_counter_wrap": p2_suites,
    }

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


# =============================================================================
# Pytest Entrypoints
# =============================================================================
def test_part1_family1_nrz_uart_fault_followup() -> None:
    res = run_family1_uart_scorecard()
    failed = [c for c in res["cases"] if not c["passed"]]
    assert res["passed"] == res["total"], f"UART failures: {failed}"


def test_part1_family2_spi_mode0_fault_followup() -> None:
    res = run_family2_spi_scorecard()
    failed = [c for c in res["cases"] if not c["passed"]]
    assert res["passed"] == res["total"], f"SPI Mode 0 failures: {failed}"


def test_part1_family3_i2c_open_drain_fault_followup() -> None:
    res = run_family3_i2c_scorecard()
    failed = [c for c in res["cases"] if not c["passed"]]
    assert res["passed"] == res["total"], f"I2C failures: {failed}"


def test_part1_family4_manchester_dpll_fault_followup() -> None:
    res = run_family4_manchester_scorecard()
    failed = [c for c in res["cases"] if not c["passed"]]
    assert res["passed"] == res["total"], f"Manchester DPLL failures: {failed}"


def test_part1_family5_crc8_serial_fault_followup() -> None:
    res = run_family5_crc8_scorecard()
    failed = [c for c in res["cases"] if not c["passed"]]
    assert res["passed"] == res["total"], f"CRC-8 Serial failures: {failed}"


def test_part2_promise1_divider_boundaries() -> None:
    res = run_promise1_divider_boundaries()
    failed = [c for c in res["cases"] if not c["passed"]]
    assert res["passed"] == res["total"], f"Divider boundary failures: {failed}"


def test_part2_promise2_dpll_trim_saturation() -> None:
    res = run_promise2_dpll_trim_saturation()
    failed = [c for c in res["cases"] if not c["passed"]]
    assert res["passed"] == res["total"], f"DPLL trim saturation failures: {failed}"


def test_part2_promise3_fifo_boundaries() -> None:
    res = run_promise3_fifo_boundaries()
    failed = [c for c in res["cases"] if not c["passed"]]
    assert res["unit_errors"] == 0 and res["passed"] == res["total"], f"FIFO failures: {failed}"


def test_part2_promise4_flow_rpt_boundaries() -> None:
    res = run_promise4_flow_rpt_boundaries()
    failed = [c for c in res["cases"] if not c["passed"]]
    assert res["passed"] == res["total"], f"FLOW_RPT boundary failures: {failed}"


def test_part2_promise5_simultaneous_w1c_vs_event() -> None:
    res = run_promise5_simultaneous_w1c_vs_event()
    failed = [c for c in res["cases"] if not c["passed"]]
    assert res["passed"] == res["total"], f"W1C race failures: {failed}"


def test_part2_promise6_open_drain_hardware_clamp() -> None:
    res = run_promise6_open_drain_hardware_clamp()
    failed = [c for c in res["cases"] if not c["passed"]]
    assert res["passed"] == res["total"], f"OD clamp failures: {failed}"


def main() -> int:
    report = run_all_and_write_report(RESULTS_JSON)
    s = report["summary"]
    print("=== Part 1: Clean -> Faulted -> Clean Follow-Up Scorecard ===")
    for f in report["part1_fault_followup_scorecard"]:
        print(
            f"  {f['family']:24s}: {f['passed']:2d}/{f['total']:2d} passed "
            f"(fault_caught={f['fault_caught_count']}/{f['total']}, "
            f"followup_clean={f['followup_clean_count']}/{f['total']})"
        )
    print("=== Part 2: Spec-Sentence Promises & Counter-Wrap Corners ===")
    for p in report["part2_promises_and_counter_wrap"]:
        print(f"  {p['promise']:36s}: {p['passed']:2d}/{p['total']:2d} passed")
    print(
        f"TOTAL: {s['grand_total_passed']}/{s['grand_total_cases']} PASSED "
        f"in {report['elapsed_sec']}s -> {RESULTS_JSON.name}"
    )
    return 0 if s["all_passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
