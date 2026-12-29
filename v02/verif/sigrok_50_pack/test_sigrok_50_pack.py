#!/usr/bin/env python3
"""50+ Named Real-World `.bproto` + Unmodified External Decoder (`sigrok-cli` / `tshark`)
`--spoil` Held-Out Protocol Suite on Live Frozen v0.3.3 RTL.

Zero RTL modifications (`src/`, `v02/rtl/` frozen at v0.3.3).
Zero compiler modifications (`v02/compiler/` unmodified).

Every protocol in `catalog_50.py`:
  1. Compiles its real `.bproto` v2 source through `v02.compiler.compile_protocol`
     (always compiling the 1x unscaled real-world specification cleanly).
  2. Loads the compiled VLIW instruction image, CSRs, DMA/SRAM tables, and FIFOs
     into live frozen `tt_um_lucasew0_braavos_v02` RTL + behavioral IHP SRAM macros
     over the chip's real Host SPI pins (`ui_in[7:5]`) in `iverilog` + `vvp`.
  3. Enforces 0 open-drain violations `!(uio_oe & uio_out & od_mask)` and 0 bus
     contention cycles `(uio_oe & uio_ext_oe)` on EVERY 60 MHz clock cycle.
  4. Captures external chip pin transitions (`uio_in`, `uio_out`, `uio_oe`) and
     decodes them strictly with unmodified `/usr/bin/sigrok-cli` (or `/usr/bin/tshark`
     for IEEE 802.3 10BASE-T Ethernet IPv4/UDP + FCS).
  5. Runs an automated `--spoil` negative control that mutates the captured external
     wire waveform (bit/CRC/parity/ACK/framing corruption) and verifies the
     unmodified external decoder rejects or alters the semantic output.

Usage:
  python3 v02/verif/sigrok_50_pack/test_sigrok_50_pack.py --spoil --workers 4 \
      --out v02/verif/sigrok_50_pack/results.json
  pytest -v v02/verif/sigrok_50_pack/test_sigrok_50_pack.py
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

PACK_DIR = Path(__file__).resolve().parent
_VERIF_DIR = PACK_DIR.parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(PACK_DIR), str(_VERIF_DIR), str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02.compiler import CompiledProtocol, compile_protocol  # noqa: E402

import catalog_50 as CAT  # noqa: E402

SYS_CLK_HZ = 60_000_000
SIGROK_CLI = shutil.which("sigrok-cli") or "/usr/bin/sigrok-cli"
TSHARK = shutil.which("tshark") or "/usr/bin/tshark"
SIM_BUILD_DIR = Path(tempfile.gettempdir()) / "braavos_sigrok50_v038"
DEFAULT_RESULTS_PATH = PACK_DIR / "results.json"


# =============================================================================
# Universal Pure-Verilog Live-RTL Testbench (Single Compiled `vvp` for All 50+)
# =============================================================================
TB_SIGROK50_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

/*
 * Fast pure-Verilog pin-level testbench wrapping frozen v0.3.3 RTL
 * (`tt_um_lucasew0_braavos_v02` + real behavioral IHP SRAM macros).
 *
 * Drives real Host SPI (`ui_in[7]=SCK, ui_in[6]=CSN, ui_in[5]=MOSI`) from a
 * command file (`+CMDS=...`), enforces exact cycle-by-cycle open-drain and bus
 * contention checks, models optional external protocol peers (I2C, SPI/MW/JTAG,
 * 1-Wire, DHT22/AM2302, ARM SWD, CAN ACK, USB 1.1 LS ACK), and records every
 * external pin transition (`uio_in`, `uio_out`, `uio_oe`) to `+TRACE=...`.
 */
module tb_sigrok50 ();

  reg        clk = 1'b0;
  always #8.334 clk = ~clk; // 60.0 MHz

  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_low;
  reg  [7:0] uio_ext_oe;
  reg  [7:0] uio_ext_val;
  reg  [7:0] uio_ext_wpd;
  reg  [7:0] od_mask;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_contention;

  wire [7:0] active_drv = (uio_oe & uio_out)
                        | (~uio_oe & uio_ext_oe & uio_ext_val)
                        | (~uio_oe & ~uio_ext_oe & ~uio_ext_wpd);

  assign uio_in         = active_drv & ~uio_ext_low;
  assign uio_contention = uio_oe & uio_ext_oe;

  tt_um_lucasew0_braavos_v02 user_project (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  // Configuration & peer state
  reg [7:0]  peer_mode;
  reg [7:0]  peer_cfg;
  reg [15:0] peer_param;
  reg [7:0]  peer_mem [0:63];
  integer    peer_mem_wr;

  reg        recording;
  reg [31:0] rec_cycle;
  reg [31:0] max_cycles;
  reg [31:0] post_halt_cycles;
  reg [31:0] od_viol;
  reg [31:0] contention_cnt;
  reg [7:0]  prev_in, prev_out, prev_oe;
  reg        prev_valid;

  integer    trace_fd;
  integer    cmd_fd;
  integer    rc;
  reg [15:0] c_addr, c_data;
  reg [1023:0] cmd_path;
  reg [1023:0] trace_path;

  // SPI host helper (Mode 0, half=3 clocks = 6 clocks/SCK, well within <= clk/4)
  task spi_byte;
    input [7:0] b;
    integer k;
    begin
      for (k = 7; k >= 0; k = k - 1) begin
        ui_in[5] = b[k];
        repeat (3) @(posedge clk);
        ui_in[7] = 1'b1;
        repeat (3) @(posedge clk);
        ui_in[7] = 1'b0;
      end
    end
  endtask

  task spi_write_word;
    input [15:0] addr;
    input [15:0] data;
    begin
      ui_in[6] = 1'b0; // CSN low
      repeat (3) @(posedge clk);
      spi_byte(8'h02);
      spi_byte(addr[15:8]);
      spi_byte(addr[7:0]);
      spi_byte(data[15:8]);
      spi_byte(data[7:0]);
      repeat (3) @(posedge clk);
      ui_in[6] = 1'b1; // CSN high
      repeat (3) @(posedge clk);
    end
  endtask

  // =========================================================================
  // External Protocol Peer Models (active only while recording == 1)
  // =========================================================================
  // Mode 1: Open-Drain I2C Target (SDA=uio[0], SCL=uio[1])
  reg        i2c_active;
  reg        i2c_is_addr;
  reg        i2c_rd_mode;
  reg        i2c_master_ack;
  reg [3:0]  i2c_bit_cnt;
  reg [7:0]  i2c_shift;
  reg [7:0]  i2c_rd_byte;
  integer    i2c_rd_idx;
  reg        i2c_psda, i2c_pscl;

  // Mode 2: Full-Duplex SPI / Microwire / JTAG TDO Slave (SCLK=1, MISO=2, CS=3)
  reg        spi_prev_cs;
  reg        spi_prev_sclk;
  reg        spi_active;
  integer    spi_bit_idx;
  integer    spi_byte_idx;
  integer    spi_tck_cnt;

  // Mode 3: Open-Drain 1-Wire Slave (DQ=uio[0])
  integer    ow_low_cnt;
  integer    ow_timer;
  reg [2:0]  ow_state; // 0=idle, 1=wait_pres, 2=drive_pres, 3=slots
  integer    ow_slot_cnt;
  integer    ow_rd_bit;
  reg        ow_prev_dq;

  // Mode 4: Open-Drain DHT22 / AM2302 Sensor (SDA=uio[0])
  integer    dht_low_cnt;
  integer    dht_timer;
  reg [2:0]  dht_state; // 0=idle, 1=wait30, 2=resp_lo, 3=resp_hi, 4=bit_lo, 5=bit_hi, 6=end_lo, 7=done
  integer    dht_bit_idx;
  reg        dht_prev_sda;

  // Mode 5: ARM SWD Target (SWDIO=uio[0], SWCLK=uio[1])
  reg        swd_prev_clk;
  integer    swd_rise_cnt;
  integer    swd_tx_idx;
  reg        swd_driving;

  // Mode 6: CAN Transceiver + Peer ACK (CAN_TX=uio[0] OD, CAN_RX=uio[1])
  reg        can_started;
  integer    can_bit_cyc;
  integer    can_bit_idx;

  // Mode 7: USB 1.1 Low-Speed Device ACK (D-=uio[0], D+=uio[1])
  reg [2:0]  usb_state; // 0=wait_se0, 1=wait_hiz, 2=drive_j, 3=drive_bits, 4=se0, 5=eop_j, 6=done
  integer    usb_timer;
  integer    usb_bit_idx;
  reg        usb_cur_dm;
  reg [15:0] usb_ack_bits;

  // Mode 8: External UART RX / Peer push-pull idle (handled via FFF1 init)

  reg        cur_sda, cur_scl;
  reg        cur_cs_act, cur_sclk, lead_e, trail_e, samp_e, shift_e;
  reg        cur_bit;
  reg        tx_wire, peer_ack;
  integer    bit_pos;

  always @(posedge clk) begin
    if (!rst_n) begin
      i2c_active <= 0; i2c_is_addr <= 0; i2c_rd_mode <= 0; i2c_master_ack <= 0;
      i2c_bit_cnt <= 0; i2c_shift <= 0; i2c_rd_byte <= 0; i2c_rd_idx <= 0;
      i2c_psda <= 1; i2c_pscl <= 1;
      spi_prev_cs <= 0; spi_prev_sclk <= 0; spi_active <= 0;
      spi_bit_idx <= 0; spi_byte_idx <= 0; spi_tck_cnt <= 0;
      ow_low_cnt <= 0; ow_timer <= 0; ow_state <= 0; ow_slot_cnt <= 0; ow_rd_bit <= 0; ow_prev_dq <= 1;
      dht_low_cnt <= 0; dht_timer <= 0; dht_state <= 0; dht_bit_idx <= 0; dht_prev_sda <= 1;
      swd_prev_clk <= 0; swd_rise_cnt <= 0; swd_tx_idx <= 0; swd_driving <= 0;
      can_started <= 0; can_bit_cyc <= 0; can_bit_idx <= 0;
      usb_state <= 0; usb_timer <= 0; usb_bit_idx <= 0; usb_cur_dm <= 1;
      usb_ack_bits <= 16'hD280; // LSB-first: SYNC=0x80 then PID_ACK=0xD2
    end else begin
      if (recording) begin
        // Safety monitors on EVERY 60 MHz clock cycle
        if ((uio_oe & uio_out & od_mask) != 8'h00)
          od_viol <= od_viol + 1;
        if (uio_contention != 8'h00)
          contention_cnt <= contention_cnt + 1;

        // Compact cycle-exact transition trace
        if (!prev_valid || uio_in !== prev_in || uio_out !== prev_out || uio_oe !== prev_oe) begin
          $fwrite(trace_fd, "%0d %02x %02x %02x\n", rec_cycle, uio_in, uio_out, uio_oe);
          prev_in    <= uio_in;
          prev_out   <= uio_out;
          prev_oe    <= uio_oe;
          prev_valid <= 1'b1;
        end
        rec_cycle <= rec_cycle + 1;

        // Peer State Machines
        case (peer_mode)
          8'd1: begin // I2C Open-Drain Target (ACK + Read support)
            cur_sda = uio_in[0];
            cur_scl = uio_in[1];
            if (i2c_pscl && cur_scl && i2c_psda && !cur_sda) begin
              // START / Repeated START
              i2c_active     <= 1'b1;
              i2c_is_addr    <= 1'b1;
              i2c_rd_mode    <= 1'b0;
              i2c_bit_cnt    <= 4'd0;
              i2c_shift      <= 8'd0;
              uio_ext_low[0] <= 1'b0;
            end else if (i2c_pscl && cur_scl && !i2c_psda && cur_sda) begin
              // STOP
              i2c_active     <= 1'b0;
              uio_ext_low[0] <= 1'b0;
            end else if (i2c_active) begin
              if (!i2c_pscl && cur_scl) begin
                // SCL Rising Edge
                if (i2c_bit_cnt < 4'd8) begin
                  i2c_shift   <= {i2c_shift[6:0], cur_sda};
                  i2c_bit_cnt <= i2c_bit_cnt + 4'd1;
                end else if (i2c_bit_cnt == 4'd8) begin
                  if (i2c_rd_mode)
                    i2c_master_ack <= ~cur_sda;
                  i2c_bit_cnt <= 4'd9;
                end
              end else if (i2c_pscl && !cur_scl) begin
                // SCL Falling Edge
                if (i2c_bit_cnt == 4'd8) begin
                  if (i2c_is_addr) begin
                    i2c_rd_mode    <= i2c_shift[0];
                    i2c_is_addr    <= 1'b0;
                    uio_ext_low[0] <= 1'b1; // ACK address
                    i2c_master_ack <= 1'b1; // Prepare first read byte if rd_mode
                  end else if (!i2c_rd_mode) begin
                    uio_ext_low[0] <= 1'b1; // ACK write byte
                  end else begin
                    uio_ext_low[0] <= 1'b0; // Release SDA for master ACK/NACK
                  end
                end else if (i2c_bit_cnt == 4'd9) begin
                  i2c_bit_cnt <= 4'd0;
                  if (i2c_rd_mode && i2c_master_ack) begin
                    i2c_rd_byte    <= peer_mem[i2c_rd_idx];
                    uio_ext_low[0] <= ~peer_mem[i2c_rd_idx][7];
                    i2c_rd_idx     <= i2c_rd_idx + 1;
                  end else begin
                    uio_ext_low[0] <= 1'b0;
                  end
                end else if (i2c_rd_mode && i2c_bit_cnt > 4'd0 && i2c_bit_cnt < 4'd8) begin
                  uio_ext_low[0] <= ~i2c_rd_byte[7 - i2c_bit_cnt];
                end
              end
            end
            i2c_psda <= cur_sda;
            i2c_pscl <= cur_scl;
          end

          8'd2: begin // SPI / Microwire / JTAG TDO Slave (SCLK=1, MISO=2, CS=3)
            cur_sclk   = uio_in[1];
            cur_cs_act = peer_cfg[4] ? 1'b1 : (peer_cfg[2] ? uio_in[3] : ~uio_in[3]);
            if (peer_cfg[4]) begin
              // Ignore CS (JTAG TDO mode: shift on TCK falling edge starting at peer_param rises)
              if (!spi_prev_sclk && cur_sclk)
                spi_tck_cnt <= spi_tck_cnt + 1;
              if (spi_prev_sclk && !cur_sclk) begin
                if (spi_tck_cnt >= peer_param && spi_byte_idx < 64) begin
                  bit_pos = peer_cfg[3] ? spi_bit_idx : (7 - spi_bit_idx);
                  uio_ext_oe[2]  <= 1'b1;
                  uio_ext_val[2] <= peer_mem[spi_byte_idx][bit_pos];
                  if (spi_bit_idx == 7) begin
                    spi_bit_idx  <= 0;
                    spi_byte_idx <= spi_byte_idx + 1;
                  end else begin
                    spi_bit_idx <= spi_bit_idx + 1;
                  end
                end
              end
            end else begin
              if (!spi_prev_cs && cur_cs_act) begin
                spi_active   <= 1'b1;
                spi_bit_idx  <= 0;
                spi_byte_idx <= 0;
                if (!peer_cfg[0]) begin // CPHA=0: drive first bit immediately
                  bit_pos = peer_cfg[3] ? 0 : 7;
                  uio_ext_oe[2]  <= 1'b1;
                  uio_ext_val[2] <= peer_mem[0][bit_pos];
                end
              end else if (spi_prev_cs && !cur_cs_act) begin
                spi_active    <= 1'b0;
                uio_ext_oe[2] <= 1'b0;
              end else if (spi_active) begin
                lead_e  = (cur_sclk != spi_prev_sclk) && (cur_sclk != peer_cfg[1]);
                trail_e = (cur_sclk != spi_prev_sclk) && (cur_sclk == peer_cfg[1]);
                samp_e  = peer_cfg[0] ? trail_e : lead_e;
                shift_e = peer_cfg[0] ? lead_e  : trail_e;
                if (shift_e && spi_byte_idx < 64) begin
                  bit_pos = peer_cfg[3] ? spi_bit_idx : (7 - spi_bit_idx);
                  uio_ext_oe[2]  <= 1'b1;
                  uio_ext_val[2] <= peer_mem[spi_byte_idx][bit_pos];
                end
                if (samp_e) begin
                  if (spi_bit_idx == 7) begin
                    spi_bit_idx  <= 0;
                    spi_byte_idx <= spi_byte_idx + 1;
                  end else begin
                    spi_bit_idx <= spi_bit_idx + 1;
                  end
                end
              end
            end
            spi_prev_cs   <= cur_cs_act;
            spi_prev_sclk <= cur_sclk;
          end

          8'd3: begin // Open-Drain 1-Wire Slave (DQ=uio[0])
            case (ow_state)
              3'd0: begin
                if (!uio_in[0]) begin
                  ow_low_cnt <= ow_low_cnt + 1;
                end else begin
                  if (ow_low_cnt >= 20000) begin // >= 333 us reset pulse
                    ow_state <= 3'd1;
                    ow_timer <= 1200; // 20 us before presence
                  end
                  ow_low_cnt <= 0;
                end
              end
              3'd1: begin
                if (ow_timer == 0) begin
                  uio_ext_low[0] <= 1'b1;
                  ow_state <= 3'd2;
                  ow_timer <= 7200; // 120 us presence pulse
                end else ow_timer <= ow_timer - 1;
              end
              3'd2: begin
                if (ow_timer == 0) begin
                  uio_ext_low[0] <= 1'b0;
                  ow_state <= 3'd3;
                  ow_slot_cnt <= 0;
                  ow_rd_bit   <= 0;
                end else ow_timer <= ow_timer - 1;
              end
              3'd3: begin
                if (peer_cfg[0]) begin
                  // Optional read slots after peer_param write slots
                  if (ow_timer > 0) begin
                    ow_timer <= ow_timer - 1;
                    if (ow_timer == 1) uio_ext_low[0] <= 1'b0;
                  end else if (ow_prev_dq && !uio_in[0]) begin
                    if (ow_slot_cnt >= peer_param) begin
                      cur_bit = peer_mem[ow_rd_bit >> 3][ow_rd_bit & 7];
                      if (!cur_bit) begin
                        uio_ext_low[0] <= 1'b1;
                        ow_timer <= 1800; // 30 us low for '0'
                      end
                      ow_rd_bit <= ow_rd_bit + 1;
                    end
                    ow_slot_cnt <= ow_slot_cnt + 1;
                  end
                end
              end
            endcase
            ow_prev_dq <= uio_in[0];
          end

          8'd4: begin // Open-Drain DHT22 / AM2302 Sensor (SDA=uio[0])
            case (dht_state)
              3'd0: begin
                if (!uio_in[0]) begin
                  dht_low_cnt <= dht_low_cnt + 1;
                end else begin
                  if (dht_low_cnt >= 30000) begin // >= 500 us host start pulse
                    dht_state <= 3'd1;
                    dht_timer <= 1800; // 30 us
                  end
                  dht_low_cnt <= 0;
                end
              end
              3'd1: begin
                if (dht_timer == 0) begin
                  uio_ext_low[0] <= 1'b1;
                  dht_state <= 3'd2;
                  dht_timer <= 4800; // 80 us low
                end else dht_timer <= dht_timer - 1;
              end
              3'd2: begin
                if (dht_timer == 0) begin
                  uio_ext_low[0] <= 1'b0;
                  dht_state <= 3'd3;
                  dht_timer <= 4800; // 80 us high
                end else dht_timer <= dht_timer - 1;
              end
              3'd3: begin
                if (dht_timer == 0) begin
                  uio_ext_low[0] <= 1'b1;
                  dht_bit_idx <= 0;
                  dht_state <= 3'd4;
                  dht_timer <= 3000; // 50 us low before bit 0
                end else dht_timer <= dht_timer - 1;
              end
              3'd4: begin
                if (dht_timer == 0) begin
                  uio_ext_low[0] <= 1'b0;
                  cur_bit = peer_mem[dht_bit_idx >> 3][7 - (dht_bit_idx & 7)];
                  dht_state <= 3'd5;
                  dht_timer <= cur_bit ? 4200 : 1620; // 70 us ('1') vs 27 us ('0')
                end else dht_timer <= dht_timer - 1;
              end
              3'd5: begin
                if (dht_timer == 0) begin
                  uio_ext_low[0] <= 1'b1;
                  if (dht_bit_idx == 39) begin
                    dht_state <= 3'd6;
                    dht_timer <= 3000; // 50 us final low
                  end else begin
                    dht_bit_idx <= dht_bit_idx + 1;
                    dht_state <= 3'd4;
                    dht_timer <= 3000; // 50 us low
                  end
                end else dht_timer <= dht_timer - 1;
              end
              3'd6: begin
                if (dht_timer == 0) begin
                  uio_ext_low[0] <= 1'b0;
                  dht_state <= 3'd7;
                end else dht_timer <= dht_timer - 1;
              end
            endcase
            dht_prev_sda <= uio_in[0];
          end

          8'd5: begin // ARM SWD Target (SWDIO=uio[0], SWCLK=uio[1])
            // Per ARM ADIv5: target updates SWDIO on SWCLK rising edge; host/sigrok samples on falling edge
            if (!swd_prev_clk && uio_in[1]) begin
              if (swd_rise_cnt >= 8 && swd_tx_idx < 36) begin
                uio_ext_oe[0]  <= 1'b1;
                uio_ext_val[0] <= peer_mem[swd_tx_idx >> 3][swd_tx_idx & 7];
                swd_tx_idx     <= swd_tx_idx + 1;
              end else if (swd_tx_idx >= 36) begin
                uio_ext_oe[0]  <= 1'b0;
              end
              swd_rise_cnt <= swd_rise_cnt + 1;
            end
            swd_prev_clk <= uio_in[1];
          end

          8'd6: begin // CAN Transceiver + Peer ACK (CAN_TX=uio[0] OD, CAN_RX=uio[1])
            tx_wire = (uio_oe[0] && !uio_out[0]) ? 1'b0 : 1'b1;
            if (!can_started && !tx_wire) begin
              can_started <= 1'b1;
              can_bit_cyc <= 0;
              can_bit_idx <= 0;
            end
            peer_ack = 1'b1;
            if (can_started) begin
              if (can_bit_idx == peer_param)
                peer_ack = 1'b0;
              if (can_bit_cyc == 59) begin
                can_bit_cyc <= 0;
                can_bit_idx <= can_bit_idx + 1;
              end else begin
                can_bit_cyc <= can_bit_cyc + 1;
              end
            end
            uio_ext_oe[1]  <= 1'b1;
            uio_ext_val[1] <= tx_wire & peer_ack;
          end

          8'd7: begin // USB 1.1 Low-Speed Device ACK (D-=uio[0], D+=uio[1])
            case (usb_state)
              3'd0: begin
                if (uio_oe[1:0] == 2'b11 && uio_out[1:0] == 2'b00)
                  usb_state <= 3'd1;
              end
              3'd1: begin
                if (uio_oe[1:0] == 2'b00) begin
                  usb_state       <= 3'd2;
                  usb_timer       <= 39;
                  uio_ext_oe[1:0] <= 2'b11;
                  uio_ext_val[1:0]<= 2'b01; // J: D-=1, D+=0
                  usb_cur_dm      <= 1'b1;
                  usb_bit_idx     <= 0;
                end
              end
              3'd2: begin
                if (usb_timer == 0) begin
                  usb_state <= 3'd3;
                  usb_timer <= 39;
                  if (!usb_ack_bits[0]) usb_cur_dm <= ~usb_cur_dm;
                  uio_ext_val[0] <= usb_ack_bits[0] ? usb_cur_dm : ~usb_cur_dm;
                  uio_ext_val[1] <= usb_ack_bits[0] ? ~usb_cur_dm : usb_cur_dm;
                  usb_bit_idx <= 1;
                end else usb_timer <= usb_timer - 1;
              end
              3'd3: begin
                if (usb_timer == 0) begin
                  if (usb_bit_idx < 16) begin
                    usb_timer <= 39;
                    if (!usb_ack_bits[usb_bit_idx]) begin
                      usb_cur_dm     <= ~usb_cur_dm;
                      uio_ext_val[0] <= ~usb_cur_dm;
                      uio_ext_val[1] <=  usb_cur_dm;
                    end else begin
                      uio_ext_val[0] <=  usb_cur_dm;
                      uio_ext_val[1] <= ~usb_cur_dm;
                    end
                    usb_bit_idx <= usb_bit_idx + 1;
                  end else begin
                    usb_state       <= 3'd4;
                    usb_timer       <= 79; // 2-bit SE0
                    uio_ext_val[1:0]<= 2'b00;
                  end
                end else usb_timer <= usb_timer - 1;
              end
              3'd4: begin
                if (usb_timer == 0) begin
                  usb_state       <= 3'd5;
                  usb_timer       <= 39; // 1-bit J
                  uio_ext_val[1:0]<= 2'b01;
                end else usb_timer <= usb_timer - 1;
              end
              3'd5: begin
                if (usb_timer == 0) begin
                  uio_ext_oe[1:0] <= 2'b00;
                  usb_state       <= 3'd6;
                end else usb_timer <= usb_timer - 1;
              end
            endcase
          end
        endcase
      end
    end
  end

  // Main execution sequence
  integer i;
  reg     seen_running;
  reg     halted_ok;

  initial begin
    ena            = 1'b1;
    rst_n          = 1'b0;
    ui_in          = 8'h40; // CSN=1
    uio_ext_low    = 8'h00;
    uio_ext_oe     = 8'h00;
    uio_ext_val    = 8'h00;
    uio_ext_wpd    = 8'h00;
    od_mask        = 8'h00;
    peer_mode      = 8'd0;
    peer_cfg       = 8'd0;
    peer_param     = 16'd0;
    peer_mem_wr    = 0;
    recording      = 1'b0;
    rec_cycle      = 32'd0;
    max_cycles     = 32'd100000;
    post_halt_cycles = 32'd200;
    od_viol        = 32'd0;
    contention_cnt = 32'd0;
    prev_valid     = 1'b0;
    seen_running   = 1'b0;
    halted_ok      = 1'b0;

    for (i = 0; i < 64; i = i + 1) peer_mem[i] = 8'hFF;

    if (!$value$plusargs("CMDS=%s", cmd_path)) begin
      $display("ERROR: missing +CMDS=");
      $finish;
    end
    if (!$value$plusargs("TRACE=%s", trace_path)) begin
      $display("ERROR: missing +TRACE=");
      $finish;
    end

    cmd_fd   = $fopen(cmd_path, "r");
    trace_fd = $fopen(trace_path, "w");
    if (cmd_fd == 0 || trace_fd == 0) begin
      $display("ERROR: failed to open files");
      $finish;
    end

    repeat (10) @(posedge clk);
    rst_n = 1'b1;
    repeat (6) @(posedge clk);

    // Execute command stream
    while (!$feof(cmd_fd)) begin
      rc = $fscanf(cmd_fd, "%h %h\n", c_addr, c_data);
      if (rc == 2) begin
        case (c_addr)
          16'hFFF0: uio_ext_wpd <= c_data[7:0];
          16'hFFF1: begin
            uio_ext_oe  <= c_data[7:0];
            uio_ext_val <= c_data[15:8];
          end
          16'hFFF2: od_mask    <= c_data[7:0];
          16'hFFF3: begin
            peer_mode <= c_data[7:0];
            peer_cfg  <= c_data[15:8];
          end
          16'hFFF4: begin
            peer_mem[peer_mem_wr] <= c_data[7:0];
            peer_mem_wr = peer_mem_wr + 1;
          end
          16'hFFF5: max_cycles[15:0]  <= c_data;
          16'hFFF6: max_cycles[31:16] <= c_data;
          16'hFFF7: post_halt_cycles  <= {16'd0, c_data};
          16'hFFF8: peer_param        <= c_data;
          16'hFFFE: begin
            repeat (8) @(posedge clk);
            recording <= 1'b1;
            repeat (8) @(posedge clk);
          end
          16'hFFFF: begin
            // Done loading
          end
          default: begin
            spi_write_word(c_addr, c_data);
          end
        endcase
      end
    end
    $fclose(cmd_fd);

    // Run until all threads halt (after starting) or max_cycles
    for (i = 0; i < max_cycles; i = i + 1) begin
      @(posedge clk);
      if (user_project.t_running != 4'b0000)
        seen_running = 1'b1;
      if (seen_running && user_project.t_running == 4'b0000) begin
        halted_ok = 1'b1;
        i = max_cycles; // break
      end
    end

    repeat (post_halt_cycles) @(posedge clk);
    // Flush final pin state at end of capture
    $fwrite(trace_fd, "%0d %02x %02x %02x\n", rec_cycle, uio_in, uio_out, uio_oe);
    $fwrite(trace_fd, "# SUMMARY halted=%0d cycles=%0d od_viol=%0d contention=%0d\n",
            halted_ok, rec_cycle, od_viol, contention_cnt);
    $fclose(trace_fd);
    $finish;
  end

endmodule
"""


# =============================================================================
# Single-Compile `iverilog` Builder & Live-RTL Runner
# =============================================================================
_VVP_CACHE: Optional[Path] = None


def ensure_vvp_compiled(build_dir: Path = SIM_BUILD_DIR) -> Path:
    """Compile frozen v0.3.3 RTL + behavioral IHP SRAM + tb_sigrok50 ONCE."""
    global _VVP_CACHE
    tb_v = build_dir / "tb_sigrok50.v"
    vvp_path = build_dir / "tb_sigrok50.vvp"
    if (
        _VVP_CACHE is not None
        and _VVP_CACHE.exists()
        and tb_v.exists()
        and tb_v.read_text(encoding="utf-8") == TB_SIGROK50_VERILOG
    ):
        return _VVP_CACHE

    build_dir.mkdir(parents=True, exist_ok=True)
    tb_v.write_text(TB_SIGROK50_VERILOG, encoding="utf-8")

    sources = [
        _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        _V01_SRC / "braavos_host_spi.v",
        _V01_SRC / "braavos_fifo.v",
        _V01_SRC / "braavos_crc.v",
        _V01_SRC / "braavos_byte_engine.v",
        _V01_SRC / "sram_bb.v",
        _RTL_DIR / "braavos_v02_barrel_core.v",
        _RTL_DIR / "braavos_v02_pin_fe.v",
        _RTL_DIR / "braavos_v02_la_fuzzer.v",
        _RTL_DIR / "braavos_v02_dpll.v",
        _RTL_DIR / "ext1_pin_glitch_filter.v",
        _RTL_DIR / "ext2_thread_xbar_dma.v",
        _RTL_DIR / "ext3_tcam_auto_fuzzer.v",
        _RTL_DIR / "braavos_pair.v",
        _RTL_DIR / "braavos_v02_top.v",
        tb_v,
    ]
    cmd = [
        "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
        f"-I{_RTL_DIR}", "-s", "tb_sigrok50", "-o", str(vvp_path),
        *[str(s) for s in sources],
    ]
    cp = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
    if cp.returncode != 0:
        raise RuntimeError(f"iverilog compile failed:\n{cp.stdout}\n{cp.stderr}")
    _VVP_CACHE = vvp_path
    return vvp_path


def build_spi_command_file(
    cmd_path: Path,
    proto: CompiledProtocol,
    entry: CAT.ProtocolSpec,
) -> None:
    """Emit exact Host SPI write sequence to load `proto` + SRAM/FIFO/peer config."""
    lines: List[str] = []

    def emit(addr: int, val: int) -> None:
        lines.append(f"{addr & 0xFFFF:04X} {val & 0xFFFF:04X}")

    # Testbench bus & peer config
    emit(0xFFF0, entry.wpd_mask)
    emit(0xFFF1, ((entry.ext_val_init & 0xFF) << 8) | (entry.ext_oe_init & 0xFF))
    od_mask = 0
    for p in entry.open_drain_pins:
        od_mask |= 1 << p
    emit(0xFFF2, od_mask)
    emit(0xFFF3, ((entry.peer_cfg & 0xFF) << 8) | (entry.peer_mode & 0xFF))
    for b in entry.peer_mem:
        emit(0xFFF4, b & 0xFF)
    emit(0xFFF5, entry.max_cycles & 0xFFFF)
    emit(0xFFF6, (entry.max_cycles >> 16) & 0xFFFF)
    emit(0xFFF7, entry.post_halt_cycles & 0xFFFF)
    emit(0xFFF8, entry.peer_param & 0xFFFF)

    # Preload Byte-Engine SRAM #3 for Ext 2 DMA (if used)
    for base_off, words in entry.sram_init:
        for idx, w in enumerate(words):
            emit(D.BE_SRAM_BASE + base_off + idx, w)

    # Halt/reset all threads + reset BE + clear TCAM
    emit(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9))
    emit(D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5))

    # TDM wheel
    tdm_cfg, w0, w1 = D.pack_wheel(proto.wheel)
    emit(D.csr_addr(D.TDM_WHEEL0), w0)
    emit(D.csr_addr(D.TDM_WHEEL1), w1)
    emit(D.csr_addr(D.TDM_CFG), tdm_cfg)

    # Per-thread code SRAM + CSRs (with optional documented prescaler override)
    for tid, tb in sorted(proto.threads.items()):
        base_code = D.code_addr_lo(tid, 0)
        for i, w16 in enumerate(tb.words_u16):
            emit(base_code + i, w16)
        pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
        div_v = tb.div
        if entry.scale_factor > 1:
            if (tb.div + 1) % entry.scale_factor == 0:
                div_v = (tb.div + 1) // entry.scale_factor - 1
            else:
                div_v = max(0, round((tb.div + 1) / entry.scale_factor) - 1)
        tbase = D.thr_csr(tid, D.T_PC_CFG)
        for off, val in enumerate([pc_cfg, div_v, tb.shift, tb.lanecfg, tb.lanein0, tb.lanein1]):
            emit(tbase + off, val)

    # Pin mux
    for pin_idx, en, tid, lane in proto.pinsel:
        emit(D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane))

    # CRCs
    for crc_idx, cfg, poly, init in proto.crcs:
        cbase = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
        for off, val in enumerate([
            cfg & 0xFFFF,
            poly & 0xFFFF,
            (poly >> 16) & 0xFFFF,
            init & 0xFFFF,
            (init >> 16) & 0xFFFF,
            init & 0xFFFF,
            (init >> 16) & 0xFFFF,
        ]):
            emit(D.csr_addr(cbase + off), val)

    # Pin-CLCs
    for idx, lut, in_cfg, cfg in proto.clcs:
        for off, val in enumerate([lut, in_cfg, cfg]):
            emit(D.clc_csr(idx, off), val)

    # Wildcard TCAM rules
    for rule, val, mask, act in proto.tcam_rules:
        for off, v in enumerate([val, mask, act]):
            emit(D.tcam_csr(rule, off), v)
    if proto.tcam_ctrl is not None:
        emit(D.csr_addr(D.TCAM_CTRL), proto.tcam_ctrl)

    # Extension CSRs (Ext1 glitch filter, Ext2 DMA/XBAR, Ext3, DPLL, Pair)
    for csr_off, csr_val in getattr(proto, "ext_csr_writes", ()):
        emit(D.csr_addr(csr_off), csr_val)

    # Optional direct TX FIFO preloads
    for tid, words in entry.tx_fifo_init.items():
        for w in words:
            emit(D.thr_csr(tid, D.T_TXDATA), w)

    # Begin pin trace recording, then start threads via G_CTRL!
    emit(0xFFFE, 0x0000)
    emit(D.csr_addr(D.G_CTRL), proto.thread_mask)
    emit(0xFFFF, 0x0000)

    cmd_path.parent.mkdir(parents=True, exist_ok=True)
    cmd_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def parse_trace_file(trace_path: Path) -> Tuple[List[Tuple[int, int, int, int]], Dict[str, int]]:
    """Parse compact cycle-exact transition trace written by `tb_sigrok50`."""
    events: List[Tuple[int, int, int, int]] = []
    summary: Dict[str, int] = {"halted": 0, "cycles": 0, "od_viol": 0, "contention": 0}
    with trace_path.open("r", encoding="utf-8") as fh:
        for raw in fh:
            line = raw.strip()
            if not line:
                continue
            if line.startswith("# SUMMARY"):
                for tok in line.split()[2:]:
                    if "=" in tok:
                        k, v = tok.split("=", 1)
                        summary[k] = int(v)
                continue
            if line.startswith("#"):
                continue
            parts = line.split()
            events.append((int(parts[0]), int(parts[1], 16), int(parts[2], 16), int(parts[3], 16)))
    return events, summary


def materialize_rows(
    events: List[Tuple[int, int, int, int]],
    channels: Sequence[Tuple[str, int]],
    sample_div: int,
    pad_samples: int = 32,
    source_idx: int = 1,
) -> List[Tuple[int, ...]]:
    """Expand cycle-accurate transition events into uniform logic samples at `60MHz / sample_div`."""
    if not events:
        return []
    first_cyc = events[0][0]
    last_cyc = events[-1][0]
    if last_cyc <= first_cyc:
        last_cyc = first_cyc + sample_div * 4

    # Trim leading/trailing constant spans while preserving generous pad
    chg_idxs = [
        i for i in range(1, len(events))
        if any(((events[i][source_idx] >> b) & 1) != ((events[i - 1][source_idx] >> b) & 1) for _, b in channels)
    ]
    if chg_idxs:
        lo_cyc = max(first_cyc, events[chg_idxs[0]][0] - pad_samples * sample_div)
        hi_cyc = min(last_cyc, events[chg_idxs[-1]][0] + pad_samples * sample_div)
    else:
        lo_cyc, hi_cyc = first_cyc, last_cyc

    rows: List[Tuple[int, ...]] = []
    ev_i = 0
    n_ev = len(events)
    cur_val = events[0][source_idx]
    cyc = lo_cyc
    while cyc <= hi_cyc:
        while ev_i + 1 < n_ev and events[ev_i + 1][0] <= cyc:
            ev_i += 1
            cur_val = events[ev_i][source_idx]
        if ev_i == 0 and events[0][0] <= cyc:
            cur_val = events[0][source_idx]
        rows.append(tuple((cur_val >> b) & 1 for _, b in channels))
        cyc += sample_div
    return rows


_CSV_ROW_LUTS: Dict[int, Dict[Tuple[int, ...], str]] = {}


def _csv_lut(width: int) -> Dict[Tuple[int, ...], str]:
    lut = _CSV_ROW_LUTS.get(width)
    if lut is None:
        lut = {
            tuple((m >> (width - 1 - b)) & 1 for b in range(width)): ",".join(
                "1" if (m >> (width - 1 - b)) & 1 else "0" for b in range(width)
            )
            for m in range(1 << width)
        }
        _CSV_ROW_LUTS[width] = lut
    return lut


def write_sigrok_csv(csv_path: Path, col_names: Sequence[str], rows: Sequence[Tuple[int, ...]]) -> None:
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    header = ",".join(col_names)
    w = len(col_names)
    if w <= 8:
        lut = _csv_lut(w)
        body = "\n".join(map(lut.__getitem__, rows))
    else:
        body = "\n".join(",".join("1" if v else "0" for v in r) for r in rows)
    csv_path.write_text(header + "\n" + body + "\n", encoding="utf-8")


def run_sigrok(
    csv_path: Path,
    protocol_spec: str,
    annotations: Optional[str],
    samplerate: int,
) -> List[str]:
    cmd = [
        SIGROK_CLI,
        "-i", str(csv_path),
        "-I", f"csv:header=true:samplerate={samplerate}",
        "-P", protocol_spec,
    ]
    if annotations:
        cmd += ["-A", annotations]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    if p.returncode != 0:
        raise RuntimeError(
            f"sigrok-cli rc={p.returncode}: {' '.join(cmd)}\nstdout={p.stdout[-500:]}\nstderr={p.stderr[-500:]}"
        )
    return [ln.strip() for ln in p.stdout.splitlines() if ln.strip()]


def write_pcap_ethernet(pcap_path: Path, frame_bytes: bytes) -> None:
    pcap_path.parent.mkdir(parents=True, exist_ok=True)
    global_hdr = struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1)
    pkt_hdr = struct.pack("<IIII", 1735344000, 123456, len(frame_bytes), len(frame_bytes))
    pcap_path.write_bytes(global_hdr + pkt_hdr + frame_bytes)


def run_tshark_ethernet(pcap_path: Path) -> Dict[str, Any]:
    base_cmd = [
        TSHARK,
        "-r", str(pcap_path),
        "-o", "eth.fcs:Always",
        "-o", "eth.check_fcs:TRUE",
        "-o", "ip.check_checksum:TRUE",
        "-o", "udp.check_checksum:TRUE",
    ]
    fields = [
        "eth.src", "eth.dst", "eth.type", "eth.fcs", "eth.fcs.status",
        "ip.src", "ip.dst", "ip.proto", "ip.len", "ip.id", "ip.ttl", "ip.checksum.status",
        "udp.srcport", "udp.dstport", "udp.length", "udp.checksum.status", "data.data",
    ]
    cmd_f = base_cmd + ["-T", "fields", "-E", "separator=|"]
    for f in fields:
        cmd_f += ["-e", f]
    pf = subprocess.run(cmd_f, capture_output=True, text=True, timeout=30)
    if pf.returncode != 0:
        raise RuntimeError(f"tshark failed: {pf.stderr}")
    line = next((ln for ln in pf.stdout.splitlines() if ln.strip()), "")
    parts = line.split("|")
    parsed = {k: (parts[i] if i < len(parts) else "") for i, k in enumerate(fields)}
    if parsed.get("eth.fcs.status") == "1":
        pv = subprocess.run(base_cmd + ["-V"], capture_output=True, text=True, timeout=30)
        if pv.returncode != 0:
            raise RuntimeError(f"tshark -V failed: {pv.stderr}")
        parsed["verbose_text"] = pv.stdout
    else:
        parsed["verbose_text"] = ""
    return parsed


def decode_manchester_10baset_from_events(events: List[Tuple[int, int, int, int]]) -> bytes:
    """Decode physical-layer IEEE 802.3 10BASE-T differential Manchester (6 clks/bit @ 60 MHz)
    directly from live RTL `uio_out[1:0]` & `uio_oe[1:0]` transition events."""
    # Expand exact 60 MHz cycles across active OE window
    active_spans = [e for e in events if (e[3] & 0x3) != 0]
    if not active_spans:
        raise ValueError("No active 10BASE-T TX cycles in live RTL trace")
    lo = active_spans[0][0]
    # Find cycle where OE returns to 0 after lo
    hi = events[-1][0]
    for e in events:
        if e[0] > lo and (e[3] & 0x3) == 0:
            hi = e[0]
            break

    # Sample every 60 MHz cycle in [lo, hi)
    ev_i = 0
    n_ev = len(events)
    cur_out, cur_oe = events[0][2], events[0][3]
    active: List[Tuple[int, int]] = []
    for cyc in range(lo, hi):
        while ev_i + 1 < n_ev and events[ev_i + 1][0] <= cyc:
            ev_i += 1
            cur_out, cur_oe = events[ev_i][2], events[ev_i][3]
        if (cur_oe & 0x3) != 0x3:
            raise ValueError(f"10BASE-T OE unpaired at cycle {cyc}: oe=0x{cur_oe:02x}")
        tdp, tdn = (cur_out >> 0) & 1, (cur_out >> 1) & 1
        if tdn != (1 - tdp):
            raise ValueError(f"10BASE-T differential complementarity violated at cycle {cyc}")
        active.append((tdp, tdn))

    bits: List[int] = []
    idx = 0
    while idx + 6 <= len(active):
        h1 = [active[idx + k][0] for k in range(3)]
        h2 = [active[idx + 3 + k][0] for k in range(3)]
        if h1 == [1, 1, 1] and h2 == [1, 1, 1]:
            break  # TP_IDL
        if not (h1[0] == h1[1] == h1[2] and h2[0] == h2[1] == h2[2] and h1[0] == 1 - h2[0]):
            raise ValueError(f"Manchester cell violation at bit {len(bits)}: h1={h1} h2={h2}")
        bits.append(h2[0])
        idx += 6

    raw = bytes(sum(bits[8 * k + b] << b for b in range(8)) for k in range(len(bits) // 8))
    if len(raw) < 72 or raw[:7] != b"\x55" * 7 or raw[7] != 0xD5:
        raise ValueError(f"Invalid IEEE 802.3 preamble/SFD: {raw[:8].hex()}")
    return raw[8:]


# =============================================================================
# Single-Protocol End-to-End Execution (Compile + Live RTL + External + Spoil)
# =============================================================================
def run_one_protocol(
    entry: CAT.ProtocolSpec,
    vvp_path: Path,
    work_root: Path,
    run_spoil: bool = True,
    run_spoil_audit: bool = True,
) -> Dict[str, Any]:
    t0 = time.monotonic()
    pdir = work_root / entry.id
    pdir.mkdir(parents=True, exist_ok=True)

    # 1. Compile 1x unscaled real `.bproto` v2 source through unmodified `v02/compiler`
    proto = compile_protocol(entry.bproto_source, filename=f"{entry.id}.bproto")
    vliw_words = sum(tb.insn_count for tb in proto.threads.values())

    # 2. Emit Host SPI command image & run live frozen v0.3.3 RTL in `vvp`
    cmd_path = pdir / "cmds.hex"
    trace_path = pdir / "trace.txt"
    build_spi_command_file(cmd_path, proto, entry)

    rp = subprocess.run(
        ["vvp", str(vvp_path), f"+CMDS={cmd_path}", f"+TRACE={trace_path}"],
        cwd=pdir,
        capture_output=True,
        text=True,
        timeout=60,
    )
    if rp.returncode != 0 or not trace_path.exists():
        raise RuntimeError(f"[{entry.id}] vvp failed (rc={rp.returncode}): {rp.stdout[-400:]} {rp.stderr[-400:]}")

    events, summary = parse_trace_file(trace_path)
    if summary["od_viol"] != 0:
        raise AssertionError(f"[{entry.id}] Open-drain violations detected: {summary['od_viol']}")
    if summary["contention"] != 0:
        raise AssertionError(f"[{entry.id}] Bus contention cycles detected: {summary['contention']}")
    if not summary["halted"] and not entry.allow_timeout:
        raise AssertionError(f"[{entry.id}] RTL threads did not halt within {entry.max_cycles} cycles")

    # 3. External decoding + mandatory `--spoil` negative control + multi-bit payload-flip audit
    audit_mutations: List[Dict[str, Any]] = []
    audit_caught = 0
    audit_total = 0

    if entry.decoder_tool == "tshark":
        eth_frame = decode_manchester_10baset_from_events(events)
        pcap_pos = pdir / "pos.pcap"
        write_pcap_ethernet(pcap_pos, eth_frame)
        ts_pos = run_tshark_ethernet(pcap_pos)
        pos_ok, pos_detail = entry.verify_tshark(ts_pos)
        if not pos_ok:
            raise AssertionError(f"[{entry.id}] tshark positive check failed: {pos_detail}")

        spoil_ok = True
        spoil_detail = "skipped"
        if run_spoil:
            bad_frame = bytearray(eth_frame)
            bad_frame[44] ^= 0x01  # 1-bit flip inside UDP payload
            pcap_neg = pdir / "spoil.pcap"
            write_pcap_ethernet(pcap_neg, bytes(bad_frame))
            ts_neg = run_tshark_ethernet(pcap_neg)
            neg_pos_ok, _ = entry.verify_tshark(ts_neg)
            spoil_ok = (not neg_pos_ok) and (ts_neg["eth.fcs.status"] == "0")
            spoil_detail = f"fcs_status={ts_neg['eth.fcs.status']} udp_csum={ts_neg['udp.checksum.status']}"
            if not spoil_ok:
                raise AssertionError(f"[{entry.id}] tshark --spoil FAILED to catch 1-bit flip: {spoil_detail}")

        if run_spoil_audit:
            flips = entry.audit_eth_flips
            if len(flips) < 4:
                raise AssertionError(f"[{entry.id}] Expected >=4 audit_eth_flips, got {len(flips)}")
            audit_total = len(flips)
            missed: List[str] = []
            for m_idx, (byte_off, bit_mask, desc) in enumerate(flips):
                mut_frame = bytearray(eth_frame)
                mut_frame[byte_off] ^= bit_mask
                pcap_mut = pdir / f"audit_{m_idx}.pcap"
                write_pcap_ethernet(pcap_mut, bytes(mut_frame))
                ts_mut = run_tshark_ethernet(pcap_mut)
                mut_pos_ok, _ = entry.verify_tshark(ts_mut)
                caught = not mut_pos_ok
                if caught:
                    audit_caught += 1
                else:
                    missed.append(f"{desc} (byte={byte_off}, mask=0x{bit_mask:02x})")
                audit_mutations.append({"label": desc, "caught": caught})
            if missed:
                raise AssertionError(f"[{entry.id}] --spoil-audit MISSED single-bit mutations: {missed}")
    else:
        rows = materialize_rows(
            events,
            entry.channels,
            sample_div=entry.sample_div,
            pad_samples=entry.pad_samples,
            source_idx=entry.trace_source_idx,
        )
        col_names = [c[0] for c in entry.channels]
        # Effective physical sample rate presented to sigrok-cli:
        # For 1x unscaled protocols: exact 60_000_000 // sample_div.
        # For integer prescaler-scaled slow protocols: (60_000_000 // sample_div) // scale_factor.
        eff_sr = (SYS_CLK_HZ // entry.sample_div) // entry.scale_factor
        csv_pos = pdir / "pos.csv"
        write_sigrok_csv(csv_pos, col_names, rows)

        pos_lines = run_sigrok(csv_pos, entry.sigrok_spec, entry.sigrok_annotations, eff_sr)
        pos_ok, pos_detail = entry.verify_fn(pos_lines)
        if not pos_ok:
            raise AssertionError(
                f"[{entry.id}] sigrok positive decode failed: {pos_detail}\n"
                f"  spec={entry.sigrok_spec} ann={entry.sigrok_annotations} sr={eff_sr} rows={len(rows)}\n"
                f"  lines={pos_lines[:25]}"
            )

        spoil_ok = True
        spoil_detail = "skipped"
        if run_spoil:
            spoiled_rows, spoil_desc = entry.spoil_fn(rows, eff_sr)
            csv_neg = pdir / "spoil.csv"
            write_sigrok_csv(csv_neg, col_names, spoiled_rows)
            neg_lines = run_sigrok(csv_neg, entry.sigrok_spec, entry.sigrok_annotations, eff_sr)
            neg_pos_ok, neg_detail = entry.verify_fn(neg_lines)
            if entry.verify_spoil_fn is not None:
                spoil_ok, spoil_extra = entry.verify_spoil_fn(pos_lines, neg_lines, neg_pos_ok)
                spoil_detail = f"{spoil_desc} -> {spoil_extra}"
            else:
                spoil_ok = not neg_pos_ok
                spoil_detail = f"{spoil_desc} -> pos_ok_on_spoiled={neg_pos_ok} ({neg_detail})"
            if not spoil_ok:
                raise AssertionError(
                    f"[{entry.id}] --spoil negative control FAILED (decoder still passed!)\n"
                    f"  spoil={spoil_desc}\n  pos_lines={pos_lines[:10]}\n  neg_lines={neg_lines[:10]}"
                )

        if run_spoil_audit:
            if len(entry.audit_spoils) < 4:
                raise AssertionError(f"[{entry.id}] Expected >=4 audit_spoils, got {len(entry.audit_spoils)}")
            audit_total = len(entry.audit_spoils)
            missed = []
            for m_idx, mut_fn in enumerate(entry.audit_spoils):
                mut_rows, mut_desc = mut_fn(rows, eff_sr)
                csv_mut = pdir / f"audit_{m_idx}.csv"
                write_sigrok_csv(csv_mut, col_names, mut_rows)
                mut_lines = run_sigrok(csv_mut, entry.sigrok_spec, entry.sigrok_annotations, eff_sr)
                mut_pos_ok, _ = entry.verify_fn(mut_lines)
                caught = not mut_pos_ok
                if caught:
                    audit_caught += 1
                else:
                    missed.append(mut_desc)
                audit_mutations.append({"label": mut_desc, "caught": caught})
            if missed:
                raise AssertionError(
                    f"[{entry.id}] --spoil-audit MISSED {len(missed)}/{audit_total} single-bit mutations: {missed}"
                )

    elapsed = round(time.monotonic() - t0, 3)
    return {
        "id": entry.id,
        "name": entry.name,
        "category": entry.category,
        "decoder_id": entry.decoder_id,
        "decoder_tool": entry.decoder_tool,
        "sigrok_spec": entry.sigrok_spec,
        "sigrok_annotations": entry.sigrok_annotations,
        "realtime_1x": entry.scale_factor == 1,
        "scale_factor": entry.scale_factor,
        "compile_1x_ok": True,
        "vliw_words": vliw_words,
        "threads": len(proto.threads),
        "wheel": list(proto.wheel),
        "rtl_cycles": summary["cycles"],
        "halted": bool(summary["halted"]),
        "open_drain_violations": summary["od_viol"],
        "contention_events": summary["contention"],
        "positive_pass": bool(pos_ok),
        "positive_detail": pos_detail,
        "spoil_checked": bool(run_spoil),
        "spoil_pass": bool(spoil_ok),
        "spoil_detail": spoil_detail,
        "payload_bitflip_audit": {
            "checked": bool(run_spoil_audit),
            "caught": audit_caught,
            "total": audit_total,
            "rate_pct": round(100.0 * audit_caught / audit_total, 2) if audit_total else 0.0,
            "pass": (audit_caught == audit_total and audit_total >= 4) if run_spoil_audit else True,
            "mutations": audit_mutations,
        },
        "elapsed_s": elapsed,
    }


def _tool_version(cmd: List[str]) -> str:
    try:
        out = subprocess.check_output(cmd, text=True, stderr=subprocess.STDOUT, timeout=10)
        return out.splitlines()[0].strip() if out else "unknown"
    except Exception:
        return "unknown"


def run_suite(
    workers: int = 4,
    run_spoil: bool = True,
    run_spoil_audit: bool = True,
    out_path: Optional[Path] = DEFAULT_RESULTS_PATH,
    only_ids: Optional[Sequence[str]] = None,
) -> Dict[str, Any]:
    t_all = time.monotonic()
    vvp_path = ensure_vvp_compiled(SIM_BUILD_DIR)

    specs = list(CAT.PROTOCOLS)
    if only_ids:
        wanted = set(only_ids)
        specs = [s for s in specs if s.id in wanted]

    # Run longest-cycle protocols first for optimal parallel worker utilization
    ordered = sorted(specs, key=lambda s: -s.max_cycles)
    work_root = SIM_BUILD_DIR / "runs"
    if work_root.exists():
        shutil.rmtree(work_root)
    work_root.mkdir(parents=True, exist_ok=True)

    results_by_id: Dict[str, Dict[str, Any]] = {}
    errors: Dict[str, str] = {}

    with ThreadPoolExecutor(max_workers=max(1, workers)) as pool:
        fut_map = {
            pool.submit(run_one_protocol, entry, vvp_path, work_root, run_spoil, run_spoil_audit): entry
            for entry in ordered
        }
        for fut in as_completed(fut_map):
            entry = fut_map[fut]
            try:
                results_by_id[entry.id] = fut.result()
            except Exception as exc:
                errors[entry.id] = str(exc)

    ordered_results = [results_by_id[s.id] for s in specs if s.id in results_by_id]
    distinct_decoders = sorted({r["decoder_id"] for r in ordered_results})
    rt_1x_count = sum(1 for r in ordered_results if r["realtime_1x"])
    pos_pass = sum(1 for r in ordered_results if r["positive_pass"])
    spoil_pass = sum(1 for r in ordered_results if r["spoil_pass"])
    audit_caught_total = sum(r["payload_bitflip_audit"]["caught"] for r in ordered_results)
    audit_total = sum(r["payload_bitflip_audit"]["total"] for r in ordered_results)
    min_audit_per_proto = min((r["payload_bitflip_audit"]["total"] for r in ordered_results), default=0)
    audit_all_caught = (
        len(ordered_results) == len(specs)
        and audit_total >= 4 * len(specs)
        and audit_caught_total == audit_total
    )
    od_total = sum(r["open_drain_violations"] for r in ordered_results)
    cont_total = sum(r["contention_events"] for r in ordered_results)
    elapsed_total = round(time.monotonic() - t_all, 2)

    audit_summary = {
        "checked": bool(run_spoil_audit),
        "caught": audit_caught_total,
        "total": audit_total,
        "rate_pct": round(100.0 * audit_caught_total / audit_total, 2) if audit_total else 0.0,
        "min_per_protocol": min_audit_per_proto,
        "all_caught": bool(audit_all_caught) if run_spoil_audit else True,
    }

    payload = {
        "schema_version": "1.0",
        "suite": "BRAAVOS v0.3.10 59-Protocol Strict Every-Byte Payload Oracle + Unmodified External Decoder --spoil Suite",
        "rtl_target": "frozen v0.3.3 RTL (tt_um_lucasew0_braavos_v02 + behavioral IHP SRAM macros)",
        "tools": {
            "sigrok_cli": _tool_version([SIGROK_CLI, "--version"]),
            "tshark": _tool_version([TSHARK, "--version"]),
            "iverilog": _tool_version(["iverilog", "-V"]),
        },
        "summary": {
            "protocol_count": len(specs),
            "positive_passed": pos_pass,
            "spoil_checked": run_spoil,
            "spoil_passed": spoil_pass,
            "payload_bitflip_audit": audit_summary,
            "failed_count": len(errors),
            "distinct_external_decoders": len(distinct_decoders),
            "distinct_decoder_list": distinct_decoders,
            "realtime_1x_count": rt_1x_count,
            "scaled_sim_count": len(ordered_results) - rt_1x_count,
            "total_open_drain_violations": od_total,
            "total_contention_events": cont_total,
            "all_passed": (
                len(errors) == 0
                and pos_pass == len(specs)
                and (not run_spoil or spoil_pass == len(specs))
                and (not run_spoil_audit or audit_all_caught)
                and od_total == 0
                and cont_total == 0
            ),
            "elapsed_s": elapsed_total,
            "workers": workers,
        },
        "payload_bitflip_audit": audit_summary,
        "protocols": ordered_results,
        "errors": errors,
    }

    if out_path is not None:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return payload


# =============================================================================
# Pytest Entry Points
# =============================================================================
try:
    import pytest  # noqa: E402

    _PYTEST_CACHE: Optional[Dict[str, Any]] = None

    def _get_pytest_results() -> Dict[str, Any]:
        global _PYTEST_CACHE
        if _PYTEST_CACHE is None:
            _PYTEST_CACHE = run_suite(
                workers=min(4, os.cpu_count() or 4),
                run_spoil=True,
                run_spoil_audit=True,
                out_path=DEFAULT_RESULTS_PATH,
            )
        return _PYTEST_CACHE

    @pytest.mark.parametrize("pid", [p.id for p in CAT.PROTOCOLS])
    def test_protocol_live_rtl_and_spoil(pid: str):
        res = _get_pytest_results()
        assert pid not in res["errors"], f"Protocol {pid} failed: {res['errors'].get(pid)}"
        by_id = {r["id"]: r for r in res["protocols"]}
        r = by_id[pid]
        assert r["compile_1x_ok"] is True
        assert r["open_drain_violations"] == 0
        assert r["contention_events"] == 0
        assert r["positive_pass"] is True
        assert r["spoil_pass"] is True
        audit = r["payload_bitflip_audit"]
        assert audit["checked"] is True
        assert audit["total"] >= 4
        assert audit["caught"] == audit["total"], f"Protocol {pid} missed payload bit-flips: {audit}"
        assert audit["pass"] is True

    def test_payload_bitflip_oracle_strictness_audit():
        res = _get_pytest_results()
        audit = res["summary"]["payload_bitflip_audit"]
        assert audit["checked"] is True
        assert audit["total"] >= 4 * len(CAT.PROTOCOLS)
        assert audit["min_per_protocol"] >= 4
        assert audit["caught"] == audit["total"], f"Bit-flip audit missed mutations: {audit}"
        assert audit["rate_pct"] == 100.0
        assert audit["all_caught"] is True

    def test_suite_global_invariants():
        res = _get_pytest_results()
        s = res["summary"]
        assert s["all_passed"] is True, f"Suite errors: {res['errors']}"
        assert s["protocol_count"] == 59
        assert s["distinct_external_decoders"] == 56
        assert s["realtime_1x_count"] >= 55
        assert s["total_open_drain_violations"] == 0
        assert s["total_contention_events"] == 0
except ImportError:
    pass


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="BRAAVOS 59-Protocol Strict Every-Byte .bproto + External Decoder --spoil Suite")
    ap.add_argument("--spoil", action="store_true", default=True, help="Run mandatory --spoil negative controls (default: on)")
    ap.add_argument("--no-spoil", dest="spoil", action="store_false", help="Skip negative controls")
    ap.add_argument("--spoil-audit", dest="spoil_audit", action="store_true", default=None, help="Run multi-bit payload-flip oracle strictness audit (>=4 bits/protocol; default: on when --spoil)")
    ap.add_argument("--no-spoil-audit", dest="spoil_audit", action="store_false", help="Skip multi-bit payload-flip audit")
    ap.add_argument("--workers", type=int, default=4, help="Parallel simulation/decode workers")
    ap.add_argument("--out", type=Path, default=DEFAULT_RESULTS_PATH, help="Output JSON results path")
    ap.add_argument("--only", nargs="*", default=None, help="Optional subset of protocol IDs to run")
    args = ap.parse_args(argv)

    run_spoil_audit = args.spoil if args.spoil_audit is None else args.spoil_audit
    payload = run_suite(
        workers=args.workers,
        run_spoil=args.spoil,
        run_spoil_audit=run_spoil_audit,
        out_path=args.out,
        only_ids=args.only,
    )
    s = payload["summary"]
    aud = s["payload_bitflip_audit"]
    print("=" * 112)
    print(f"BRAAVOS 59-PROTOCOL STRICT EVERY-BYTE .bproto + UNMODIFIED EXTERNAL DECODER SUITE ({s['protocol_count']} protocols)")
    print("=" * 112)
    for idx, r in enumerate(payload["protocols"], 1):
        scale_tag = "1x " if r["realtime_1x"] else f"{r['scale_factor']}x"
        ra = r["payload_bitflip_audit"]
        st = "PASS" if (r["positive_pass"] and r["spoil_pass"] and ra["pass"]) else "FAIL"
        aud_tag = f"{ra['caught']}/{ra['total']}" if ra["checked"] else "skip"
        print(
            f" {idx:2d}. [{st}] {r['id']:22s} | {r['decoder_id']:16s} | {scale_tag:>3s} | "
            f"{r['vliw_words']:2d}w | aud={aud_tag:4s} | {r['elapsed_s']:5.2f}s | {r['positive_detail'][:30]}"
        )
    if payload["errors"]:
        print("-" * 112)
        print("ERRORS:")
        for pid, err in payload["errors"].items():
            print(f"  [FAIL] {pid}: {err}")
    print("-" * 112)
    print(
        f"TOTAL: {s['positive_passed']}/{s['protocol_count']} POS | "
        f"{s['spoil_passed']}/{s['protocol_count']} SPOIL | "
        f"AUDIT: {aud['caught']}/{aud['total']} ({aud['rate_pct']:.1f}%) | "
        f"Decoders: {s['distinct_external_decoders']} | "
        f"1x RT: {s['realtime_1x_count']}/{s['protocol_count']} | "
        f"OD=0({s['total_open_drain_violations']}) Cont=0({s['total_contention_events']}) | "
        f"Time: {s['elapsed_s']:.2f}s"
    )
    print("=" * 112)
    return 0 if s["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
