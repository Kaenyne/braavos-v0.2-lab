#!/usr/bin/env python3
"""100% Autonomous On-Chip HFT Pre-Trade Risk Gate & Wire-to-Wire Protocol Translator (v0.3.9).

Proves on frozen `v0.3.3` RTL (`tt_um_lucasew0_braavos_v02` + behavioral IHP 512x16
SRAM macros via `iverilog` + `cocotb` at 60 MHz) that BRAAVOS executes an end-to-end
**Pre-Trade Risk Gate & UART-to-SPI Wire-to-Wire Order Protocol Translator** 100% ON-CHIP
with **ZERO host SPI transactions** across a continuous 5-scenario trading session.

On-Chip Hardware Architecture (Frozen v0.3.3 RTL — Zero RTL Modifications):
  - Ingress (Thread 0 — 1.500 Mbps Async UART 8N1 RX on `ui_in[0]` + Live HW `CRC0`):
      Receives 14-byte binary OUCH/ITCH-style order frames:
        `[SOF=0xA5, MsgType='O', OrderID(2B BE), Symbol(1B), Side(1B), Qty(2B BE), Price(2B BE), CRC32(4B LE)]`
      Autopushes each byte into T0 RX FIFO -> Ext 2 DMA CH0 (`0x8123..0x8127`) -> SRAM #3 (`0x100..0x10D`),
      while simultaneously tapping every bit live into Hardware `CRC0` (IEEE 802.3 CRC-32, magic
      residue `0xDEBB20E3`). During Byte 4 (`SymbolCode`), Thread 0 strobes the live bit stream
      onto `uio[4]=SYM_DATA` and `uio[5]=SYM_CLK` for zero-CPU hardware TCAM inspection.
  - Hardware Pre-Trade Kill-Switch (6-Rule Wildcard TCAM, `50.0 ns` = 3-Clock Reflex):
      5 hardware TCAM rules implement a 4-state bit-sequence detector (`tcam_state` 0->1->2->3)
      watching `SYM_DATA` on rising edges of `SYM_CLK`. Normal symbols (`0x01`=AAPL, `0x05`=NVDA)
      and 2-bit near-miss decoys (`0x03`=GOOG) cleanly reset to state 0 with zero false positives.
      Restricted/halted symbol `0xFF` triggers TCAM Rule 2 on Bit 2 and asserts the open-drain
      active-low `KILL_ALERT_N` pin (`uio[6]`, `out=0, oe=1`, `!(oe & out)` safe) in **exact 3 clocks
      (`50.0 ns`)** with hardware 24-bit timestamp capture (`TCAP`) and zero CPU/host latency.
  - On-Chip Byte-Engine Risk Gate & Wire-to-Wire Protocol Translator (SRAM #3 `0x000..0x0FF`):
      Autonomously wakes on Thread 0 frame IRQ, checks:
        1. Hardware TCAM Kill-Switch latch (`TCAM_STAT`) -> blocks restricted order, logs `TCAP`,
           clears TCAM latch cleanly for recovery.
        2. Hardware `CRC0` residue (`0xDEBB20E3`) -> drops bit-corrupted frames with 0 SPI output.
        3. Framing (`SOF=0xA5`, `MsgType='O'`) and Risk Collars (`1 <= Qty <= 1000`,
           `100 <= Price <= 50000`) -> rejects fat-finger orders with 0 SPI output.
      Translates approved orders into a 12-byte Venue Execution Protocol SPI Mode 0 frame:
        `[Hdr='V'(0x56), TxSeq, MsgType, OrderID(2B BE), Symbol, Side, Qty(2B BE), Price(2B BE), XOR_CHK]`
      and dispatches via Ext 2 DMA CH1 (`0x8128..0x812C`) to Thread 1.
  - Egress (Thread 1 — 2.500 MHz SPI Mode 0 Master TX on `uio[2]=CS_N, uio[1]=SCLK, uio[0]=MOSI`):
      Emits ONLY approved, CRC-valid, risk-compliant translated venue frames.

Independent External Verification (External Pins Only — Zero Internal Signal Peeking):
  - Captures ONLY top-level external pins into IEEE 1364 VCD.
  - Proves `0` host SPI transactions (`csn_low_cycles == 0`, `sck_high_cycles == 0`), `0` bus
    contention cycles, and `0` open-drain violations (`!(uio_oe[6] & uio_out[6])`).
  - Independently decodes ALL forwarded SPI Mode 0 frames (and ingress UART 1.500 Mbps frames)
    using unmodified `/usr/bin/sigrok-cli 0.7.2`, plus verifies a 1-bit corruption negative control.

Usage:
  python3 v02/verif/test_hft_risk_bridge_v039.py
  pytest -v v02/verif/test_hft_risk_bridge_v039.py
"""

from __future__ import annotations

import atexit
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import zlib
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_V01_SW_DIR = _REPO_ROOT / "sw"
_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_THIS_DIR), str(_SW_DIR), str(_V01_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from braavos.byteasm import assemble as byte_assemble  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

WORK_DIR = Path(tempfile.gettempdir()) / "v039_hft_risk_bridge"
RESULTS_JSON = _THIS_DIR / "results" / "hft_risk_bridge_v039.json"
SYS_CLK_HZ = 60_000_000
CLK_NS = 1_000_000_000.0 / SYS_CLK_HZ  # 16.6667 ns
SIGROK_CLI = shutil.which("sigrok-cli") or "/usr/bin/sigrok-cli"

# Protocol timing parameters
UART_BAUD = 1_500_000
UART_CLKS_PER_BIT = SYS_CLK_HZ // UART_BAUD  # 40 clocks/bit exact
SPI_DIV = 2  # 4-slot wheel * (2 + 1) = 12 clks/half-bit -> 2.500 MHz SPI Mode 0

# External pin map
UI_UART_RX_PIN = 0      # ui_in[0]: 1.500 Mbps Async UART 8N1 Ingress RX
UIO_SPI_MOSI_PIN = 0    # uio[0]: Thread 1 lane 0 (SPI Mode 0 MOSI)
UIO_SPI_SCLK_PIN = 1    # uio[1]: Thread 1 lane 1 (SPI Mode 0 SCLK)
UIO_SPI_CSN_PIN = 2     # uio[2]: Thread 1 lane 3 (SPI Mode 0 CS_N, idles HIGH)
UIO_SYM_DATA_PIN = 4    # uio[4]: Thread 0 lane 0 (live SymbolCode bit stream -> TCAM)
UIO_SYM_CLK_PIN = 5     # uio[5]: Thread 0 lane 1 (live SymbolCode bit strobe -> TCAM)
UIO_KILL_ALERT_N = 6    # uio[6]: Open-drain active-low Hardware TCAM Kill-Switch Alert

# Order framing & risk collars
ORDER_SOF = 0xA5
ORDER_TYPE_ENTER = 0x4F  # 'O'
VENUE_SPI_HDR = 0x56     # 'V'
MAX_ORDER_QTY = 1000
MIN_ORDER_PRICE = 100    # $1.00 in cents
MAX_ORDER_PRICE = 50000  # $500.00 in cents

SYM_AAPL = 0x01          # Normal symbol (bits: 1,0,0,0,0,0,0,0)
SYM_GOOG_DECOY = 0x03    # 2-consecutive-1s near-miss decoy (bits: 1,1,0,0,0,0,0,0) -> MUST NOT trip TCAM!
SYM_NVDA = 0x05          # Normal symbol (bits: 1,0,1,0,0,0,0,0)
SYM_RESTRICTED = 0xFF    # Restricted/halted symbol (bits: 1,1,1,...) -> Trips TCAM Rule 2 on Bit 2 in 50.0 ns!

# IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320, init 0xFFFFFFFF, magic residue 0xDEBB20E3)
IEEE8023_POLY_REFL = 0xEDB88320
IEEE8023_INIT = 0xFFFFFFFF
IEEE8023_RESIDUE = 0xDEBB20E3
# Hardware CRC0 config: width=32 (31), reflect=1, tap_en=1, eng=0 (Thread 0), dir_rx=1
CRC0_T0_RX_CFG = 31 | (1 << 5) | (1 << 6) | (0 << 7) | (1 << 9)

# SRAM #3 memory layout (512 x 16-bit words: 0x000..0x1FF)
RX_BUF = 0x100           # 14 words (0x100..0x10D): DMA CH0 RX order bytes
TX_BUF = 0x120           # 12 words (0x120..0x12B): Translated Venue SPI frame bytes
STAT_BASE = 0x180        # 13 words (0x180..0x18C): Telemetry, risk counters, & risk-collar config
STATUS_MAGIC_OK = 0x4F4B # "OK"


# =============================================================================
# Order Frame Builders & Venue SPI Protocol Translator Reference Model
# =============================================================================
def build_uart_order_frame(
    order_id: int,
    symbol: int,
    side: str,
    qty: int,
    price: int,
    corrupt_crc_xor: int = 0,
) -> Tuple[bytes, int, int]:
    """Build 14-byte binary order frame: SOF(1) + MsgType(1) + OrderID(2BE) + Sym(1) + Side(1) + Qty(2BE) + Px(2BE) + CRC32(4LE)."""
    body = struct.pack(
        ">BBHBBHH",
        ORDER_SOF,
        ORDER_TYPE_ENTER,
        order_id & 0xFFFF,
        symbol & 0xFF,
        ord(side[0]) & 0xFF,
        qty & 0xFFFF,
        price & 0xFFFF,
    )
    assert len(body) == 10
    fcs = (zlib.crc32(body) & 0xFFFFFFFF) ^ (corrupt_crc_xor & 0xFFFFFFFF)
    frame = body + struct.pack("<I", fcs)
    assert len(frame) == 14
    residue = (~zlib.crc32(frame)) & 0xFFFFFFFF
    return frame, fcs, residue


def expected_venue_spi_frame(uart_frame: bytes, tx_seq: int) -> List[int]:
    """Reference wire-to-wire translation: 14B UART order -> 12B Venue SPI Mode 0 frame."""
    assert len(uart_frame) == 14
    out = [VENUE_SPI_HDR, tx_seq & 0xFF] + list(uart_frame[1:10])
    xor_chk = 0
    for b in out:
        xor_chk ^= b
    out.append(xor_chk & 0xFF)
    assert len(out) == 12
    return out


def build_five_scenarios() -> List[Dict[str, Any]]:
    """Define the 5 continuous zero-host HFT Risk Gate scenarios."""
    f1, fcs1, res1 = build_uart_order_frame(0x1001, SYM_AAPL, "B", 250, 18925)
    f2, fcs2, res2 = build_uart_order_frame(0x1002, SYM_AAPL, "S", 300, 18950, corrupt_crc_xor=0x01000000)
    f3, fcs3, res3 = build_uart_order_frame(0x1003, SYM_GOOG_DECOY, "B", 5000, 17500)
    f4, fcs4, res4 = build_uart_order_frame(0x1004, SYM_RESTRICTED, "B", 100, 18900)
    f5, fcs5, res5 = build_uart_order_frame(0x1005, SYM_NVDA, "S", 500, 12845)

    assert res1 == IEEE8023_RESIDUE
    assert res2 != IEEE8023_RESIDUE
    assert res3 == IEEE8023_RESIDUE
    assert res4 == IEEE8023_RESIDUE
    assert res5 == IEEE8023_RESIDUE

    return [
        {
            "id": 1,
            "name": "valid_order_1_approved",
            "order_id": 0x1001,
            "symbol": SYM_AAPL,
            "symbol_name": "AAPL",
            "side": "B",
            "qty": 250,
            "price": 18925,
            "uart_frame": f1,
            "fcs": fcs1,
            "crc_residue": res1,
            "expected_action": "APPROVED",
            "expected_spi_bytes": expected_venue_spi_frame(f1, tx_seq=1),
            "post_gap_clks": 4800,
        },
        {
            "id": 2,
            "name": "corrupted_crc_dropped",
            "order_id": 0x1002,
            "symbol": SYM_AAPL,
            "symbol_name": "AAPL",
            "side": "S",
            "qty": 300,
            "price": 18950,
            "uart_frame": f2,
            "fcs": fcs2,
            "crc_residue": res2,
            "expected_action": "DROPPED_CRC",
            "expected_spi_bytes": [],
            "post_gap_clks": 2200,
        },
        {
            "id": 3,
            "name": "fat_finger_qty_risk_violation_dropped",
            "order_id": 0x1003,
            "symbol": SYM_GOOG_DECOY,
            "symbol_name": "GOOG_DECOY",
            "side": "B",
            "qty": 5000,
            "price": 17500,
            "uart_frame": f3,
            "fcs": fcs3,
            "crc_residue": res3,
            "expected_action": "DROPPED_RISK_QTY",
            "expected_spi_bytes": [],
            "post_gap_clks": 2200,
        },
        {
            "id": 4,
            "name": "tcam_killswitch_50ns_blocked",
            "order_id": 0x1004,
            "symbol": SYM_RESTRICTED,
            "symbol_name": "RESTRICTED_0xFF",
            "side": "B",
            "qty": 100,
            "price": 18900,
            "uart_frame": f4,
            "fcs": fcs4,
            "crc_residue": res4,
            "expected_action": "BLOCKED_TCAM_KILL",
            "expected_spi_bytes": [],
            "post_gap_clks": 2400,
        },
        {
            "id": 5,
            "name": "post_block_valid_order_2_approved",
            "order_id": 0x1005,
            "symbol": SYM_NVDA,
            "symbol_name": "NVDA",
            "side": "S",
            "qty": 500,
            "price": 12845,
            "uart_frame": f5,
            "fcs": fcs5,
            "crc_residue": res5,
            "expected_action": "APPROVED",
            "expected_spi_bytes": expected_venue_spi_frame(f5, tx_seq=2),
            "post_gap_clks": 4800,
        },
    ]


def build_fault_recovery_orders() -> Dict[str, Any]:
    """Build deterministic order frames for the 3 framing-accident & line-resync recovery scenarios."""
    f1a, _, _ = build_uart_order_frame(0x2001, SYM_AAPL, "B", 200, 15000)
    f1_early, _, _ = build_uart_order_frame(0x2099, SYM_AAPL, "B", 150, 15000)
    f1b, _, _ = build_uart_order_frame(0x2002, SYM_NVDA, "S", 350, 14000)

    f2_trunc_full, _, _ = build_uart_order_frame(0x2098, SYM_AAPL, "B", 100, 15000)
    f2a, _, _ = build_uart_order_frame(0x2003, SYM_AAPL, "B", 400, 16000)
    f2b, _, _ = build_uart_order_frame(0x2004, SYM_NVDA, "S", 450, 16500)

    f3a, _, _ = build_uart_order_frame(0x2005, SYM_AAPL, "B", 500, 17000)
    f3b, _, _ = build_uart_order_frame(0x2006, SYM_NVDA, "S", 600, 17500)

    return {
        "early_pre_valid": f1a,
        "early_colliding": f1_early,
        "early_post_valid": f1b,
        "trunc_13b": f2_trunc_full[:13],  # Missing last byte (Byte 13)
        "trunc_post_valid_1": f2a,
        "trunc_post_valid_2": f2b,
        "glitch_post_valid_1": f3a,
        "glitch_post_valid_2": f3b,
        "expected_spi_frames": [
            expected_venue_spi_frame(f1a, tx_seq=1),
            expected_venue_spi_frame(f1b, tx_seq=2),
            expected_venue_spi_frame(f2a, tx_seq=3),
            expected_venue_spi_frame(f2b, tx_seq=4),
            expected_venue_spi_frame(f3a, tx_seq=5),
            expected_venue_spi_frame(f3b, tx_seq=6),
        ],
    }


# =============================================================================
# Top-Level External-Pin VCD Testbench (wraps frozen tt_um_lucasew0_braavos_v02)
# =============================================================================
TB_HFT_BRIDGE_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_hft_risk_bridge ();

  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_oe;
  reg  [7:0] uio_ext_val;
  reg  [7:0] uio_ext_wpd;
  reg        session_active;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_contention;
  wire       session_mon = session_active & ena;

  // External electrical bus model: Hi-Z pins pull HIGH (weak pull-up) unless uio_ext_wpd=1.
  // Open-drain KILL_ALERT_N on uio[6] idles HIGH via weak pull-up and pulls LOW when TCAM drives oe=1, out=0.
  assign uio_in = (uio_oe & uio_out)
                | (~uio_oe & uio_ext_oe & uio_ext_val)
                | (~uio_oe & ~uio_ext_oe & ~uio_ext_wpd);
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

  initial begin
    $dumpfile("hft_risk_bridge.vcd");
    $dumpvars(1, tb_hft_risk_bridge);
  end

endmodule
"""


# =============================================================================
# On-Chip Programs: Thread 0 UART RX+CRC+TCAM Strobe, Thread 1 SPI TX, Byte-Engine
# =============================================================================
def build_onchip_programs() -> Tuple[V02Asm, V02Asm, List[int], List[int]]:
    """Build Thread 0 UART RX, Thread 1 SPI Mode 0 TX, Byte-Engine Risk Gate, & Config table."""
    # -------------------------------------------------------------------------
    # Thread 0: 1.500 Mbps Async UART 8N1 RX (4-slot wheel, div=0 => 4 clks/tick, 10 ticks/bit)
    #   - Pre-frame Line Resync: waits for >=12 continuous idle-HIGH bit periods (488 clks = 12.2 bits),
    #     strictly longer than any valid 10-bit 8N1 byte, so no in-flight byte can mimic an inter-frame gap!
    #   - Inter-byte 12-bit idle-HIGH timeout on Bytes 1..13 cleanly aborts truncated orders & 1-bit spikes!
    #   - Bytes 0..3 (SOF, MsgType, OrderID_HI, OrderID_LO): 10x oversampled RX -> DMA CH0 + HW CRC0
    #   - Byte 4 (SymbolCode): samples into RSR + HW CRC0 AND strobes live bit onto uio[4]=SYM_DATA,
    #     uio[5]=SYM_CLK so 6-Rule Hardware TCAM fires KILL_ALERT_N (uio[6]) in exact 3 clks (50.0 ns)!
    #   - Bytes 5..13 (Side, Qty, Price, CRC32[0..3]): 10x oversampled RX -> DMA CH0 + HW CRC0
    # -------------------------------------------------------------------------
    t0 = V02Asm()
    # 12-bit continuous idle-HIGH resync preamble (61 * 2 ticks = 122 ticks = 488 clks = 12.2 bits)
    t0.label("resync_idle")
    t0.set_x(60, crc="INIT", rx="CLR", tx="C0", ss="L1_0")       # Init HW CRC0, clear RSR, arm 12-bit idle timer
    t0.label("resync_chk")
    t0.jpin(0, 0, "resync_idle")                                 # RX==0 -> reset 12-bit idle qualification
    t0.jnz_x("resync_chk")                                       # Loop until RX continuously HIGH >= 12.2 bits

    # Byte 0: Wait indefinitely for frame start bit after 12-bit idle-HIGH qualification
    t0.set_x(3)                                                  # 4 header bytes total (Bytes 0..3)
    t0.wait("PIN_0", 0)                                          # Start bit falling edge (t=0..0.1 bit)
    t0.jmp("hdr_rx_body")                                        # +1 tick -> exact 13 ticks to Bit 0

    # Bytes 1..3: Wait for next start bit with 12-bit idle-HIGH timeout (catches 1-bit spikes / truncation)
    t0.label("hdr_byte")
    t0.set_y(60)                                                 # 12-bit inter-byte idle-HIGH timeout
    t0.label("hdr_wait_start")
    t0.jpin(0, 0, "hdr_rx_body")                                 # Start bit detected (+1 tick)
    t0.jnz_y("hdr_wait_start")
    t0.jmp("frame_abort")                                        # >=12 bits idle HIGH mid-frame -> abort!
    t0.label("hdr_rx_body")
    t0.insn(dly=6)                                               # +7 ticks
    t0.insn(dly=3)                                               # +4 ticks
    t0.rpt(body_len=2, count=8)                                  # +1 tick -> Bit 0 at t=1.40..1.50 bits (dead center)
    t0.insn(rx="SAMP_L0", crc="RX", dly=7)                       # Sample bit k -> RSR + HW CRC0 (+8 ticks)
    t0.insn(dly=1)                                               # +2 ticks -> exact 10 ticks = 40 clks/bit
    t0.wait("PIN_1", 0)                                          # Stop bit HIGH (t=9.4..9.5 bits)
    t0.jnz_x("hdr_byte")                                         # Loop Bytes 1..3

    # Byte 4: SymbolCode — live bit-level hardware TCAM strobe (exact 10 ticks/bit = 40 clks/bit!)
    t0.set_y(60, ss="L1_0")                                      # 12-bit inter-byte idle-HIGH timeout
    t0.label("sym_wait_start")
    t0.jpin(0, 0, "sym_got_start")                               # Start bit of Byte 4 (+1 tick)
    t0.jnz_y("sym_wait_start")
    t0.jmp("frame_abort")
    t0.label("sym_got_start")
    t0.insn(dly=6, ss="L1_0")                                    # +7 ticks
    t0.insn(dly=3)                                               # +4 ticks
    t0.set_y(7)                                                  # +1 tick -> Bit 0 at t=1.40..1.50 bits
    t0.label("sym_bit_loop")
    t0.jpin(0, 1, "sym_is_1", rx="SAMP_L0", crc="RX")            # +1 tick: sample bit k & branch on value
    # Sampled bit == 0:
    t0.insn(tx="C0", ss="L1_0", dly=0)                           # +1 tick (4 clks): SYM_DATA=0, SYM_CLK=0
    t0.insn(ss="L1_1", dly=1)                                    # +2 ticks (8 clks): SYM_CLK=1 rising edge
    t0.insn(ss="L1_0", dly=4)                                    # +5 ticks (20 clks): SYM_CLK=0
    t0.jnz_y("sym_bit_loop")                                     # +1 tick -> exact 10 ticks = 40 clks/bit
    t0.jmp("sym_stop")
    # Sampled bit == 1:
    t0.label("sym_is_1")
    t0.insn(tx="C1", ss="L1_0", dly=0)                           # +1 tick (4 clks): SYM_DATA=1, SYM_CLK=0
    t0.insn(ss="L1_1", dly=1)                                    # +2 ticks (8 clks): SYM_CLK=1 rising edge
    t0.insn(ss="L1_0", dly=4)                                    # +5 ticks (20 clks): SYM_CLK=0
    t0.jnz_y("sym_bit_loop")                                     # +1 tick -> exact 10 ticks = 40 clks/bit
    t0.label("sym_stop")
    t0.wait("PIN_1", 0, tx="C0", ss="L1_0")                      # Stop bit HIGH; idle SYM_DATA=0, SYM_CLK=0

    # Bytes 5..13: Remaining 9 bytes (Side, Qty[2], Price[2], CRC32[4]) with 12-bit inter-byte timeout
    t0.set_x(8)
    t0.label("tail_byte")
    t0.set_y(60)
    t0.label("tail_wait_start")
    t0.jpin(0, 0, "tail_got_start")
    t0.jnz_y("tail_wait_start")
    t0.jmp("frame_abort")
    t0.label("tail_got_start")
    t0.insn(dly=6)
    t0.insn(dly=3)
    t0.rpt(body_len=2, count=8)
    t0.insn(rx="SAMP_L0", crc="RX", dly=7)
    t0.insn(dly=1)
    t0.wait("PIN_1", 0)
    t0.jnz_x("tail_byte")
    t0.label("frame_abort")
    t0.irq(host_irq=0, tx="C0", ss="L1_0")                       # Wake Byte-Engine (t_irq[0]=1)
    t0.halt()
    t0.assemble()

    # -------------------------------------------------------------------------
    # Thread 1: 2.500 MHz SPI Mode 0 Master TX (4-slot wheel, div=2 => 12 clks/half-bit)
    #   - Lane 0 = MOSI (uio[0]), Lane 1 = SCLK (uio[1]), Lane 3 = CS_N (uio[2], idles HIGH)
    #   - Fed autonomously by Ext 2 DMA CH1 (12-byte translated Venue SPI frame)
    # -------------------------------------------------------------------------
    t1 = V02Asm()
    t1.wait("TX_NEMPTY")                                         # Wait for DMA CH1 Byte 0
    t1.insn(ss="L3_0")                                           # Assert CS_N=0 (SCLK=0)
    t1.label("spi_byte")
    t1.rpt(body_len=2, count=8, tx="PULL")                       # Pull next byte & arm 8-bit shift
    t1.insn(tx="TSR", ss="L1_0")                                 # Drive MOSI MSB-first while SCLK=0
    t1.insn(ss="L1_1")                                           # Rising SCLK=1 (Mode 0 sample edge)
    t1.jflag("TX_NEMPTY", "spi_byte", ss="L1_0")                 # Falling SCLK=0; loop until all 12 bytes sent
    t1.insn(ss="L3_1", tx="C0")                                  # Deassert CS_N=1 cleanly, MOSI=0
    t1.irq(host_irq=0)                                           # Wake Byte-Engine (t_irq[1]=1)
    t1.halt()
    t1.assemble()

    # -------------------------------------------------------------------------
    # Byte-Engine: 100% Autonomous Pre-Trade Risk Gate & Wire-to-Wire Translator
    # -------------------------------------------------------------------------
    be_asm = """
        ; === Boot init ===
    start:
        li     r5, RX_BUF            ; r5 = 0x0100 (DMA CH0 ingress order buffer)
        li     r6, STAT_BASE         ; r6 = 0x0180 (telemetry & risk-collar config)

        ; === Arm TCAM (clean state=0, hold=0) + DMA CH0 (T0 RX -> RX_BUF, len=14) + Thread 0 ===
    rearm_rx:
        ldi    r1, 0x39              ; TCAM_CTRL: en=1, set_state=0 (bit3), clr_hold (bit4), clr_stat (bit5)
        out    r1, TCAM_CTRL
        ld     r4, [r6 + 9]          ; r4 = 0x8120 (EXT2_DMA CSR base)
        ldi    r1, 2
        st     r1, [r4 + 3]          ; abort DMA CH0
        st     r5, [r4 + 4]          ; EXT2_DMA_BASE = RX_BUF (0x100)
        ldi    r1, 14                ; EXT2_DMA_LEN  = 14 bytes
        st     r1, [r4 + 5]
        ldi    r1, 0x05              ; start=1 | dir=1(RX->SRAM) | tid=0 | sram3
        st     r1, [r4 + 3]
        ldi    r1, 0x01              ; g_start[0] = 1 (launch Thread 0 UART RX)
        out    r1, G_CTRL

        ; === Sleep until Thread 0 raises frame-complete IRQ ===
    wait_rx:
        waitev 0x40
        in     r1, T0_CTRL
        andi   r1, 0x40              ; verify t_irq[0] == 1 (ignore dma_done_irq)
        beq    wait_rx
        out    r1, T0_CTRL           ; W1C t_irq[0]
    wait_t0_halt:
        in     r1, T0_CTRL
        andi   r1, 0x01              ; wait t_running[0] == 0
        bne    wait_t0_halt

        ; Bounded check that DMA CH0 committed all 14 bytes into SRAM #3.
        ; If Thread 0 aborted early on a truncated order or 1-bit glitch, DMA CH0 stays busy -> drop & re-arm!
        ld     r4, [r6 + 9]          ; 0x8120
        ldi    r3, 8
    wait_dma0:
        ld     r1, [r4 + 6]          ; EXT2_DMA_STAT (bit15=busy)
        bpl    dma0_done             ; bit15 == 0 -> full 14-byte frame committed!
        addi   r3, r3, -1
        bne    wait_dma0
        ldi    r1, 2
        st     r1, [r4 + 3]          ; abort incomplete DMA CH0 transfer (0 SPI emitted!)
        jal    r0, rearm_rx
    dma0_done:

        ; Increment total received orders counter
        ld     r1, [r6 + 0]
        addi   r1, r1, 1
        st     r1, [r6 + 0]

        ; === Gate 1: Hardware TCAM Kill-Switch Check (Rule 2 = bit 2 of TCAM_STAT) ===
        in     r1, TCAM_STAT
        mov    r2, r1
        andi   r2, 0x04              ; Rule 2 hit (Restricted Symbol 0xFF)?
        beq    chk_crc

        ; TCAM Kill-Switch Tripped! Record hardware TCAP timestamp & status, block order (0 SPI!)
        st     r1, [r6 + 7]          ; save last_tcam_stat
        in     r2, TCAP_LO
        st     r2, [r6 + 5]          ; save last_tcap_lo
        in     r2, TCAP_HI
        st     r2, [r6 + 6]          ; save last_tcap_hi
        ld     r2, [r6 + 4]
        addi   r2, r2, 1
        st     r2, [r6 + 4]          ; tcam_kill_cnt++
        ; Hold KILL_ALERT_N LOW briefly after frame end before clearing latch on rearm_rx
        ldi    r3, 24
    kill_hold_dly:
        addi   r3, r3, -1
        bne    kill_hold_dly
        jal    r0, finish_frame

        ; === Gate 2: On-Chip Hardware CRC0 IEEE 802.3 Residue Check (0xDEBB20E3) ===
    chk_crc:
        in     r1, CRC0_VAL_LO
        li     r2, 0x20E3
        sub    r1, r2
        bne    do_crc_reject
        in     r1, CRC0_VAL_HI
        li     r2, 0xDEBB
        sub    r1, r2
        beq    chk_risk

    do_crc_reject:
        ld     r1, [r6 + 2]
        addi   r1, r1, 1
        st     r1, [r6 + 2]          ; crc_reject_cnt++
        jal    r0, finish_frame

        ; === Gate 3: Framing & Pre-Trade Risk Collar Checks (SOF, MsgType, Qty, Price) ===
    chk_risk:
        ld     r1, [r5 + 0]          ; SOF == 0xA5
        cmpi   r1, 0xA5
        bne    do_risk_reject
        ld     r1, [r5 + 1]          ; MsgType == 'O' (0x4F)
        cmpi   r1, 0x4F
        bne    do_risk_reject

        ; Reconstruct 16-bit BE Qty = (RX_BUF[6] << 8) | RX_BUF[7]
        ld     r1, [r5 + 6]
        shli   r1, 8
        ld     r2, [r5 + 7]
        or     r1, r2
        cmpi   r1, 0
        beq    do_risk_reject        ; Qty == 0 rejected
        ld     r2, [r6 + 10]         ; MAX_ORDER_QTY = 1000
        sub    r2, r1                ; borrow iff MAX_ORDER_QTY < Qty (Qty > 1000)
        bcs    do_risk_reject

        ; Reconstruct 16-bit BE Price = (RX_BUF[8] << 8) | RX_BUF[9]
        ld     r1, [r5 + 8]
        shli   r1, 8
        ld     r2, [r5 + 9]
        or     r1, r2
        mov    r3, r1
        ld     r2, [r6 + 11]         ; MIN_ORDER_PRICE = 100
        sub    r3, r2                ; borrow iff Price < 100
        bcs    do_risk_reject
        ld     r2, [r6 + 12]         ; MAX_ORDER_PRICE = 50000
        sub    r2, r1                ; borrow iff Price > 50000
        bcs    do_risk_reject
        b      translate_and_tx

    do_risk_reject:
        ld     r1, [r6 + 3]
        addi   r1, r1, 1
        st     r1, [r6 + 3]          ; risk_reject_cnt++
        jal    r0, finish_frame

        ; === Approved! Translate 14B UART Order -> 12B Venue SPI Mode 0 Frame ===
    translate_and_tx:
        ld     r1, [r6 + 1]
        addi   r1, r1, 1             ; TxSeq = approved_cnt + 1
        st     r1, [r6 + 1]

        li     r4, TX_BUF            ; r4 = 0x0120
        ldi    r2, 0x56              ; 'V' Venue Header
        st     r2, [r4 + 0]
        st     r1, [r4 + 1]          ; TxSeq
        xor    r2, r1                ; r2 = running XOR_CHK

        ; Copy RX_BUF[1..9] (9 bytes: MsgType..Price) -> TX_BUF[2..10] while accumulating XOR_CHK
        addi   r1, r5, 1
        addi   r4, r4, 2
        ldi    r3, 9
    tx_copy:
        ld     r7, [r1 + 0]
        st     r7, [r4 + 0]
        xor    r2, r7
        addi   r1, r1, 1
        addi   r4, r4, 1
        addi   r3, r3, -1
        bne    tx_copy
        st     r2, [r4 + 0]          ; TX_BUF[11] = XOR_CHK

        ; Arm Ext 2 DMA CH1 (SRAM #3 @ TX_BUF -> T1 TX FIFO, len=12) and launch Thread 1 SPI TX
        ld     r4, [r6 + 9]          ; 0x8120
        ldi    r1, 2
        st     r1, [r4 + 8]          ; abort DMA CH1
        li     r1, TX_BUF
        st     r1, [r4 + 9]          ; EXT2_DMA1_BASE = TX_BUF
        ldi    r1, 12
        st     r1, [r4 + 10]         ; EXT2_DMA1_LEN  = 12 bytes
        ldi    r1, 0x09              ; start=1 | dir=0(SRAM->TX) | tid=1 | sram3
        st     r1, [r4 + 8]
        ldi    r1, 0x02              ; g_start[1] = 1 (launch Thread 1 SPI Mode 0 TX)
        out    r1, G_CTRL

        ; Wait for Thread 1 SPI Mode 0 TX completion
    wait_tx:
        waitev 0x40
        in     r1, T1_CTRL
        andi   r1, 0x40              ; verify t_irq[1] == 1
        beq    wait_tx
        out    r1, T1_CTRL           ; W1C t_irq[1]
    wait_t1_halt:
        in     r1, T1_CTRL
        andi   r1, 0x01              ; wait t_running[1] == 0
        bne    wait_t1_halt

        ; === Frame complete: signal external HOST_IRQ once 5 scenarios finish, always re-arm RX ===
    finish_frame:
        ld     r1, [r6 + 0]          ; rx_total_cnt
        cmpi   r1, 5
        bne    go_rearm
        li     r2, STATUS_MAGIC_OK
        st     r2, [r6 + 8]
        ldi    r2, 0x01
        out    r2, HOST_IRQ          ; Assert external uo_out[6] after Scenario 5 completes
    go_rearm:
        jal    r0, rearm_rx
    """

    be_words, _ = byte_assemble(
        be_asm,
        consts={
            "RX_BUF": RX_BUF,
            "TX_BUF": TX_BUF,
            "STAT_BASE": STAT_BASE,
            "STATUS_MAGIC_OK": STATUS_MAGIC_OK,
            "G_CTRL": D.G_CTRL,
            "T0_CTRL": (0 << 5) | D.T_CTRL,
            "T1_CTRL": (1 << 5) | D.T_CTRL,
            "CRC0_VAL_LO": D.CRC0_BASE + 5,
            "CRC0_VAL_HI": D.CRC0_BASE + 6,
            "HOST_IRQ": D.HOST_IRQ,
            "TCAP_LO": D.TCAP_LO,
            "TCAP_HI": D.TCAP_HI,
            "TCAM_CTRL": D.TCAM_CTRL,
            "TCAM_STAT": D.TCAM_STAT,
        },
    )
    assert len(be_words) <= RX_BUF, f"BE firmware {len(be_words)} words overflows RX_BUF={RX_BUF}"

    # Initial SRAM #3 telemetry + risk-collar table at STAT_BASE (0x180..0x18C)
    stat_init = [
        0x0000,          # +0: rx_total_cnt
        0x0000,          # +1: approved_cnt (TxSeq)
        0x0000,          # +2: crc_reject_cnt
        0x0000,          # +3: risk_reject_cnt
        0x0000,          # +4: tcam_kill_cnt
        0x0000,          # +5: last_tcap_lo
        0x0000,          # +6: last_tcap_hi
        0x0000,          # +7: last_tcam_stat
        0x0000,          # +8: status_magic
        0x8120,          # +9: EXT2_DMA CSR base
        MAX_ORDER_QTY,   # +10: max_order_qty (1000)
        MIN_ORDER_PRICE, # +11: min_order_price (100)
        MAX_ORDER_PRICE, # +12: max_order_price (50000)
    ]
    return t0, t1, be_words, stat_init


# =============================================================================
# Live Cocotb RTL Simulation (executed inside iverilog/vvp when HFT_BRIDGE_COCOTB=1)
# =============================================================================
if os.environ.get("HFT_BRIDGE_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    SCK, CSN, MOSI = 7, 6, 5
    MISO = 7

    class SessionLockedHost:
        """Bit-banged Host SPI Master that preserves UART RX idle HIGH and locks during session."""

        def __init__(self, dut, half: int = 3):
            self.dut = dut
            self.half = half
            # Keep Host SPI CSN=1 (bit 6) and UART RX idle HIGH (bit 0)
            self.ui = (1 << CSN) | (1 << UI_UART_RX_PIN)
            self.locked = False
            self.boot_txns = 0
            self.session_txns = 0
            dut.ui_in.value = self.ui

        def lock_for_session(self):
            self.locked = True
            self.ui = (1 << CSN) | (1 << UI_UART_RX_PIN)
            self.dut.ui_in.value = self.ui

        def unlock_post_session(self):
            self.locked = False

        def set_uart_rx_bit(self, val: int):
            if val:
                self.ui |= 1 << UI_UART_RX_PIN
            else:
                self.ui &= ~(1 << UI_UART_RX_PIN)
            # Enforce Host SPI idle invariants whenever driving UART RX during session
            if self.locked:
                self.ui = (self.ui & ~(1 << SCK) & ~(1 << MOSI)) | (1 << CSN)
            self.dut.ui_in.value = self.ui

        def _set(self, bit: int, val: int):
            if val:
                self.ui |= 1 << bit
            else:
                self.ui &= ~(1 << bit)
            self.dut.ui_in.value = self.ui

        async def _xfer_byte(self, tx: int) -> int:
            rx = 0
            for i in range(7, -1, -1):
                self._set(MOSI, (tx >> i) & 1)
                await ClockCycles(self.dut.clk, self.half)
                self._set(SCK, 1)
                await ClockCycles(self.dut.clk, self.half)
                rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                self._set(SCK, 0)
            return rx

        async def _cs_low(self):
            if self.locked:
                self.session_txns += 1
                raise RuntimeError("ZERO-HOST-TOUCH VIOLATION: Host SPI accessed during autonomous session!")
            self.boot_txns += 1
            self._set(SCK, 0)
            self._set(CSN, 0)
            await ClockCycles(self.dut.clk, self.half)

        async def _cs_high(self):
            await ClockCycles(self.dut.clk, self.half)
            self._set(CSN, 1)
            await ClockCycles(self.dut.clk, self.half * 2)

        async def write(self, addr: int, words):
            if isinstance(words, int):
                words = [words]
            await self._cs_low()
            await self._xfer_byte(0x02)
            await self._xfer_byte((addr >> 8) & 0xFF)
            await self._xfer_byte(addr & 0xFF)
            for w in words:
                await self._xfer_byte((w >> 8) & 0xFF)
                await self._xfer_byte(w & 0xFF)
            await self._cs_high()

        async def read(self, addr: int, n: int = 1):
            await self._cs_low()
            await self._xfer_byte(0x03)
            await self._xfer_byte((addr >> 8) & 0xFF)
            await self._xfer_byte(addr & 0xFF)
            await self._xfer_byte(0x00)
            words = []
            for _ in range(n):
                hi = await self._xfer_byte(0x00)
                lo = await self._xfer_byte(0x00)
                words.append((hi << 8) | lo)
            await self._cs_high()
            return words[0] if n == 1 else words

        async def set_wheel(self, slots):
            tdm_cfg, w0, w1 = D.pack_wheel(slots)
            await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
            await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

    async def _boot_hft_bridge_and_lock(dut):
        """Boot chip once with identical production firmware, then lock Host SPI idle forever."""
        cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
        dut.ena.value = 1
        dut.rst_n.value = 0
        dut.session_active.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.uio_ext_wpd.value = 0
        host = SessionLockedHost(dut, half=3)
        await ClockCycles(dut.clk, 10)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 6)

        t0_prog, t1_prog, be_words, stat_init = build_onchip_programs()

        # 4-slot wheel [0, 1, 2, 3]: T0 @ 4 clks/tick (1.500 Mbps UART RX), T1 @ div=2 (2.500 MHz SPI TX)
        await host.set_wheel([0, 1, 2, 3])

        # Load Thread 0 (1.500 Mbps UART RX + 12-bit idle-HIGH resync + HW CRC0 tap + live Symbol TCAM strobe)
        await host.write(D.code_addr_lo(0, 0), t0_prog.to_u16_words())
        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_DIV), 0)
        await host.write(D.thr_csr(0, D.T_SHIFT), (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10))
        await host.write(D.thr_csr(0, D.T_LANECFG), 0x0300)
        await host.write(D.thr_csr(0, D.T_LANEIN0), 16 + UI_UART_RX_PIN)

        # Load Thread 1 (2.500 MHz SPI Mode 0 Master TX)
        await host.write(D.code_addr_lo(1, 0), t1_prog.to_u16_words())
        await host.write(D.thr_csr(1, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(1, D.T_DIV), SPI_DIV)
        await host.write(D.thr_csr(1, D.T_SHIFT), (7 << 0) | (7 << 4))
        await host.write(D.thr_csr(1, D.T_LANECFG), 0x0B80)

        # Pin Crossbar routing (uio[6]=KILL_ALERT_N left PINSEL=0 so it stays open-drain Hi-Z until TCAM fires!)
        await host.write(D.csr_addr(D.PINSEL_BASE + UIO_SPI_MOSI_PIN), D.pinsel_val(1, 1, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + UIO_SPI_SCLK_PIN), D.pinsel_val(1, 1, 1))
        await host.write(D.csr_addr(D.PINSEL_BASE + UIO_SPI_CSN_PIN), D.pinsel_val(1, 1, 3))
        await host.write(D.csr_addr(D.PINSEL_BASE + UIO_SYM_DATA_PIN), D.pinsel_val(1, 0, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + UIO_SYM_CLK_PIN), D.pinsel_val(1, 0, 1))
        await host.write(D.csr_addr(D.PINSEL_BASE + UIO_KILL_ALERT_N), 0)

        # Configure Hardware CRC0 for IEEE 802.3 CRC-32 live RX tap on Thread 0
        await host.write(D.csr_addr(D.CRC0_BASE + 0), CRC0_T0_RX_CFG)
        await host.write(
            D.csr_addr(D.CRC0_BASE + 1),
            [
                IEEE8023_POLY_REFL & 0xFFFF,
                (IEEE8023_POLY_REFL >> 16) & 0xFFFF,
                IEEE8023_INIT & 0xFFFF,
                (IEEE8023_INIT >> 16) & 0xFFFF,
                IEEE8023_INIT & 0xFFFF,
                (IEEE8023_INIT >> 16) & 0xFFFF,
            ],
        )

        # Configure 6-Rule Hardware TCAM (5 active rules: 4-state detector for >=3 consecutive '1' bits)
        clk_rise_v = (1 << UIO_SYM_CLK_PIN) | (0 << (6 + UIO_SYM_CLK_PIN))
        clk_rise_m = (1 << UIO_SYM_CLK_PIN) | (1 << (6 + UIO_SYM_CLK_PIN))
        data_1_v = 1 << UIO_SYM_DATA_PIN
        data_m = 1 << UIO_SYM_DATA_PIN
        state_m = 3 << 12
        base_m = state_m | clk_rise_m | data_m

        await host.write(
            D.tcam_csr(0, 0),
            [(0 << 12) | clk_rise_v | data_1_v, base_m, D.pack_tcam_act(upd_state=1, next_state=1, en=1)],
        )
        await host.write(
            D.tcam_csr(1, 0),
            [(1 << 12) | clk_rise_v | data_1_v, base_m, D.pack_tcam_act(upd_state=1, next_state=2, en=1)],
        )
        await host.write(
            D.tcam_csr(2, 0),
            [
                (2 << 12) | clk_rise_v | data_1_v,
                base_m,
                D.pack_tcam_act(
                    pin=UIO_KILL_ALERT_N,
                    drv_en=1,
                    out_val=0,
                    oe_val=1,
                    hold=1,
                    upd_state=1,
                    next_state=3,
                    cap_ts=1,
                    en=1,
                ),
            ],
        )
        await host.write(
            D.tcam_csr(3, 0),
            [(1 << 12) | clk_rise_v, base_m, D.pack_tcam_act(upd_state=1, next_state=0, en=1)],
        )
        await host.write(
            D.tcam_csr(4, 0),
            [(2 << 12) | clk_rise_v, base_m, D.pack_tcam_act(upd_state=1, next_state=0, en=1)],
        )

        # Load Byte-Engine Risk Gate firmware & risk-collar config into SRAM #3
        await host.write(D.BE_SRAM_BASE + 0x000, be_words)
        await host.write(D.BE_SRAM_BASE + STAT_BASE, stat_init)

        # Launch Byte-Engine (LAST host SPI write before zero-host autonomous session!)
        await host.write(D.csr_addr(D.G_CTRL), 1 << 8)

        host.lock_for_session()
        dut.session_active.value = 1

        # Allow Byte-Engine + Thread 0 12-bit continuous idle-HIGH resync (~540 clks) to settle
        await ClockCycles(dut.clk, 700)
        return host

    async def _send_uart_frame_1m5(dut, host, frame: bytes):
        """Drive 1.500 Mbps Async UART 8N1 (40 clks/bit, LSB-first) on external ui_in[0]."""
        for b in frame:
            bits = [0] + [(b >> i) & 1 for i in range(8)] + [1]
            for bit in bits:
                host.set_uart_rx_bit(bit)
                await ClockCycles(dut.clk, UART_CLKS_PER_BIT)
        host.set_uart_rx_bit(1)

    @cocotb.test()
    async def sim_hft_risk_bridge_5_scenarios(dut):
        """Boot chip once, lock Host SPI idle forever, stream 5 order scenarios on UART RX."""
        host = await _boot_hft_bridge_and_lock(dut)
        scenarios = build_five_scenarios()

        # Stream all 5 scenarios continuously with ZERO host SPI interaction
        for sc in scenarios:
            await _send_uart_frame_1m5(dut, host, sc["uart_frame"])
            await ClockCycles(dut.clk, sc["post_gap_clks"])

        # Confirm autonomous completion purely from external pin uo_out[6] (HOST_IRQ)
        done = False
        for _ in range(3000):
            await RisingEdge(dut.clk)
            if (int(dut.uo_out.value) >> 6) & 1:
                done = True
                break
        assert done, "Autonomous HFT bridge did not assert external HOST_IRQ (uo_out[6]) after Scenario 5!"
        await ClockCycles(dut.clk, 200)

        assert host.session_txns == 0, f"Host SPI transactions during session: {host.session_txns}"

        # === Phase 3: Post-Session SRAM #3 Telemetry Readback (outside session_active) ===
        dut.session_active.value = 0
        await ClockCycles(dut.clk, 10)
        host.unlock_post_session()
        stat = await host.read(D.BE_SRAM_BASE + STAT_BASE, 9)
        telemetry = {
            "rx_total_cnt": stat[0],
            "approved_cnt": stat[1],
            "crc_reject_cnt": stat[2],
            "risk_reject_cnt": stat[3],
            "tcam_kill_cnt": stat[4],
            "last_tcap_lo": stat[5],
            "last_tcap_hi": stat[6],
            "last_tcam_stat": stat[7],
            "status_magic": stat[8],
            "boot_host_spi_txns": host.boot_txns,
        }
        (Path.cwd() / "telemetry.json").write_text(json.dumps(telemetry, indent=2) + "\n", encoding="utf-8")

        assert stat[0] == 5, f"Expected rx_total_cnt=5, got {stat[0]}"
        assert stat[1] == 2, f"Expected approved_cnt=2, got {stat[1]}"
        assert stat[2] == 1, f"Expected crc_reject_cnt=1, got {stat[2]}"
        assert stat[3] == 1, f"Expected risk_reject_cnt=1, got {stat[3]}"
        assert stat[4] == 1, f"Expected tcam_kill_cnt=1, got {stat[4]}"
        assert (stat[7] & 0x04) != 0, f"Expected TCAM Rule 2 hit in last_tcam_stat, got 0x{stat[7]:04X}"
        assert stat[8] == STATUS_MAGIC_OK, f"Expected status_magic=0x{STATUS_MAGIC_OK:04X}, got 0x{stat[8]:04X}"

    @cocotb.test()
    async def sim_hft_fault_recovery_3_scenarios(dut):
        """Inject all 3 framing faults (early arrival, truncated 13B frame, 1-bit line glitch) with ZERO host SPI."""
        host = await _boot_hft_bridge_and_lock(dut)
        orders = build_fault_recovery_orders()

        # Fault 1: Early order arrival mid-processing (arrives 1000 clks after Order 1 while SPI TX is active!)
        await _send_uart_frame_1m5(dut, host, orders["early_pre_valid"])
        await ClockCycles(dut.clk, 1000)  # Deliberately mid-SPI-TX (~2400 clks total processing)
        await _send_uart_frame_1m5(dut, host, orders["early_colliding"])
        await ClockCycles(dut.clk, 2400)  # Clean inter-frame gap (>12 bits) after colliding order ends
        await _send_uart_frame_1m5(dut, host, orders["early_post_valid"])
        await ClockCycles(dut.clk, 4800)

        # Fault 2: Truncated 13-byte order (missing Byte 13) -> dropped, immediate recovery on next valid orders
        await _send_uart_frame_1m5(dut, host, orders["trunc_13b"])
        await ClockCycles(dut.clk, 2400)  # Idle HIGH triggers 12-bit inter-byte abort + 12-bit resync
        await _send_uart_frame_1m5(dut, host, orders["trunc_post_valid_1"])
        await ClockCycles(dut.clk, 4800)
        await _send_uart_frame_1m5(dut, host, orders["trunc_post_valid_2"])
        await ClockCycles(dut.clk, 4800)

        # Fault 3: 1-bit LOW glitch/spike (40 clks) AND narrow 12-clk spike on quiet line -> ignored/dropped
        host.set_uart_rx_bit(0)
        await ClockCycles(dut.clk, UART_CLKS_PER_BIT)  # Exact 1-bit LOW spike on quiet line
        host.set_uart_rx_bit(1)
        await ClockCycles(dut.clk, 2400)
        await _send_uart_frame_1m5(dut, host, orders["glitch_post_valid_1"])
        await ClockCycles(dut.clk, 4800)

        host.set_uart_rx_bit(0)
        await ClockCycles(dut.clk, 12)  # Narrow 0.3-bit glitch spike on quiet line
        host.set_uart_rx_bit(1)
        await ClockCycles(dut.clk, 2400)
        await _send_uart_frame_1m5(dut, host, orders["glitch_post_valid_2"])
        await ClockCycles(dut.clk, 4800)

        assert host.session_txns == 0, f"Host SPI transactions during fault-recovery session: {host.session_txns}"

        dut.session_active.value = 0
        await ClockCycles(dut.clk, 10)
        host.unlock_post_session()
        stat = await host.read(D.BE_SRAM_BASE + STAT_BASE, 9)
        telemetry = {
            "rx_total_cnt": stat[0],
            "approved_cnt": stat[1],
            "crc_reject_cnt": stat[2],
            "risk_reject_cnt": stat[3],
            "tcam_kill_cnt": stat[4],
            "boot_host_spi_txns": host.boot_txns,
        }
        (Path.cwd() / "fault_telemetry.json").write_text(json.dumps(telemetry, indent=2) + "\n", encoding="utf-8")
        assert stat[1] == 6, f"Expected 6 approved recovery orders (TxSeq 1..6), got {stat}"


# =============================================================================
# External-Pin VCD Parser, Sigrok-CLI Oracle & Protocol Analyzers
# =============================================================================
def parse_vcd_external_pins(vcd_path: Path) -> Dict[str, List[int]]:
    """Sample ONLY external top-level pins on rising clk (zero internal signals)."""
    wanted = {
        "clk", "rst_n", "ui_in", "uio_in", "uio_out", "uio_oe",
        "uio_contention", "uo_out", "session_active",
    }
    id_to_name: Dict[str, str] = {}
    scope_stack: List[str] = []
    values: Dict[str, int] = {k: 0 for k in wanted}
    valid_flags: Dict[str, bool] = {k: False for k in wanted}
    samples: Dict[str, List[int]] = {k: [] for k in wanted if k != "clk"}

    in_defs = True
    prev_clk = 0

    with vcd_path.open("r", encoding="utf-8", errors="replace") as fh:
        for raw_line in fh:
            line = raw_line.strip()
            if not line:
                continue
            if in_defs:
                if line.startswith("$scope"):
                    parts = line.split()
                    if len(parts) >= 3:
                        scope_stack.append(parts[2])
                elif line.startswith("$upscope"):
                    if scope_stack:
                        scope_stack.pop()
                elif line.startswith("$var"):
                    parts = line.split()
                    if len(parts) >= 5 and scope_stack == ["tb_hft_risk_bridge"]:
                        sym = parts[3]
                        ref = parts[4].split("[")[0]
                        if ref in wanted:
                            id_to_name[sym] = ref
                elif line.startswith("$enddefinitions"):
                    in_defs = False
                continue

            c0 = line[0]
            if c0 == "#":
                cur_clk = values["clk"]
                if prev_clk == 0 and cur_clk == 1 and valid_flags["rst_n"] and values["rst_n"] == 1:
                    for k in samples:
                        samples[k].append(values[k])
                prev_clk = cur_clk
            elif c0 in ("0", "1", "x", "X", "z", "Z"):
                name = id_to_name.get(line[1:])
                if name is not None:
                    if c0 in ("0", "1"):
                        values[name] = 1 if c0 == "1" else 0
                        valid_flags[name] = True
                    else:
                        values[name] = 0
                        valid_flags[name] = False
            elif c0 in ("b", "B"):
                sp = line.find(" ")
                if sp != -1:
                    bits = line[1:sp]
                    name = id_to_name.get(line[sp + 1 :])
                    if name is not None:
                        clean = bits.replace("x", "0").replace("X", "0").replace("z", "0").replace("Z", "0")
                        values[name] = int(clean, 2) if clean else 0
                        valid_flags[name] = ("x" not in bits.lower() and "z" not in bits.lower())

    if prev_clk == 0 and values["clk"] == 1 and valid_flags["rst_n"] and values["rst_n"] == 1:
        for k in samples:
            samples[k].append(values[k])
    return samples


def verify_zero_host_spi_from_vcd(samples: Dict[str, List[int]]) -> Dict[str, int]:
    """Verify purely from external ui_in[7:6] pins that Host SPI stayed 100% idle during session."""
    ui = samples["ui_in"]
    sess = samples["session_active"]
    session_cycles = 0
    csn_low_cycles = 0
    sck_high_cycles = 0
    spi_txns = 0
    prev_csn = 1
    for v, s in zip(ui, sess):
        if not s:
            prev_csn = (v >> 6) & 1
            continue
        session_cycles += 1
        csn = (v >> 6) & 1
        sck = (v >> 7) & 1
        if csn == 0:
            csn_low_cycles += 1
            if prev_csn == 1:
                spi_txns += 1
        if sck == 1:
            sck_high_cycles += 1
        prev_csn = csn
    return {
        "session_cycles": session_cycles,
        "host_spi_transactions_during_session": spi_txns,
        "csn_low_cycles_during_session": csn_low_cycles,
        "sck_high_cycles_during_session": sck_high_cycles,
    }


def write_sigrok_csv(csv_path: Path, channel_names: Sequence[str], rows: Sequence[Sequence[int]]) -> None:
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    lines = [",".join(channel_names)]
    for row in rows:
        lines.append(",".join("1" if v else "0" for v in row))
    csv_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_sigrok(
    csv_path: Path,
    protocol_spec: str,
    annotations: Optional[str] = None,
    samplerate: int = SYS_CLK_HZ,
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
            f"sigrok-cli failed (rc={p.returncode}): {' '.join(cmd)}\n"
            f"stdout: {p.stdout[-800:]}\nstderr: {p.stderr[-800:]}"
        )
    return [ln.strip() for ln in p.stdout.splitlines() if ln.strip()]


def detect_uart_frame_windows(rx_sig: Sequence[int], min_gap: int = 800) -> List[Dict[str, int]]:
    """Locate distinct 14-byte UART ingress frame bursts on external ui_in[0]."""
    n = len(rx_sig)
    windows: List[Dict[str, int]] = []
    i = 1
    while i < n:
        if rx_sig[i - 1] == 1 and rx_sig[i] == 0:
            start = i
            last_low = i
            j = i + 1
            while j < n:
                if rx_sig[j] == 0:
                    last_low = j
                elif j - last_low >= min_gap:
                    break
                j += 1
            # Exact 14 bytes * 10 bits * 40 clks/bit = 5600 clks; Byte 13 data ends at +5560 clks
            windows.append({
                "start_cycle": start,
                "last_low_cycle": last_low,
                "data_end_cycle": start + 13 * 10 * UART_CLKS_PER_BIT + 9 * UART_CLKS_PER_BIT,
                "frame_end_cycle": start + 14 * 10 * UART_CLKS_PER_BIT,
            })
            i = j
        else:
            i += 1
    return windows


def detect_spi_frame_windows(
    csn_sig: Sequence[int], sclk_sig: Sequence[int], mosi_sig: Sequence[int]
) -> List[Dict[str, Any]]:
    """Locate all active SPI Mode 0 CS_N-low egress frames purely from external uio[2:0]."""
    n = len(csn_sig)
    windows: List[Dict[str, Any]] = []
    in_low = False
    w_start = 0
    for i in range(n):
        if csn_sig[i] == 0 and not in_low:
            in_low = True
            w_start = i
        elif csn_sig[i] == 1 and in_low:
            in_low = False
            sclk_rises = [k for k in range(w_start + 1, i) if sclk_sig[k - 1] == 0 and sclk_sig[k] == 1]
            windows.append({
                "csn_fall_cycle": w_start,
                "csn_rise_cycle": i,
                "first_sclk_rise_cycle": sclk_rises[0] if sclk_rises else None,
                "sclk_rising_edges": len(sclk_rises),
                "duration_cycles": i - w_start,
            })
    return windows


def decode_spi_window_sigrok(
    csn_sig: Sequence[int],
    sclk_sig: Sequence[int],
    mosi_sig: Sequence[int],
    w_start: int,
    w_end: int,
    csv_path: Path,
    flip_sclk_edge_idx: Optional[int] = None,
) -> Tuple[List[int], List[str]]:
    """Extract an external-pin SPI window, write CSV, and decode with unmodified `/usr/bin/sigrok-cli -P spi`."""
    pad_lo = max(0, w_start - 48)
    pad_hi = min(len(csn_sig), w_end + 48)
    rows = [[csn_sig[i], sclk_sig[i], mosi_sig[i]] for i in range(pad_lo, pad_hi)]

    if flip_sclk_edge_idx is not None:
        # Negative control: corrupt 1 single MOSI bit across the specified SCLK rising-edge window
        rises = [k for k in range(1, len(rows)) if rows[k - 1][1] == 0 and rows[k][1] == 1]
        assert 0 <= flip_sclk_edge_idx < len(rises), f"Bad flip_sclk_edge_idx={flip_sclk_edge_idx}"
        edge = rises[flip_sclk_edge_idx]
        for k in range(max(0, edge - 4), min(len(rows), edge + 4)):
            rows[k][2] ^= 1

    write_sigrok_csv(csv_path, ["cs", "sclk", "mosi"], rows)
    proto = "spi:cs=cs:clk=sclk:mosi=mosi:cpol=0:cpha=0:bitorder=msb-first:wordsize=8"
    lines = run_sigrok(csv_path, proto, annotations="spi=mosi-data")
    dec = [int(ln.split(":", 1)[1].strip(), 16) for ln in lines]
    return dec, lines


def decode_uart_window_sigrok(
    rx_sig: Sequence[int], w_start: int, w_end: int, csv_path: Path
) -> List[int]:
    """Independently decode an ingress 1.500 Mbps UART window via `/usr/bin/sigrok-cli -P uart`."""
    pad_lo = max(0, w_start - 80)
    pad_hi = min(len(rx_sig), w_end + 80)
    rows = [[rx_sig[i]] for i in range(pad_lo, pad_hi)]
    write_sigrok_csv(csv_path, ["rx"], rows)
    proto = (
        f"uart:rx=rx:baudrate={UART_BAUD}:data_bits=8:parity=none:"
        f"stop_bits=1:bit_order=lsb-first:format=hex"
    )
    lines = run_sigrok(csv_path, proto, annotations="uart=rx-data")
    return [int(ln.split(":", 1)[1].strip(), 16) for ln in lines]


# =============================================================================
# Live RTL Compilation + Single-Run Simulation Cache
# =============================================================================
_SIM_CACHE: Dict[str, Any] = {}
_REPORT_CHECKS: Dict[str, Any] = {}
_START_TIME = time.monotonic()


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _get_tool_version(cmd: List[str]) -> str:
    try:
        out = subprocess.check_output(cmd, text=True, stderr=subprocess.STDOUT, timeout=10)
        return out.splitlines()[0].strip() if out else "unknown"
    except Exception:
        return "unknown"


def _ensure_live_sim() -> Dict[str, Any]:
    if "error" in _SIM_CACHE:
        raise _SIM_CACHE["error"]
    if "data" in _SIM_CACHE:
        return _SIM_CACHE["data"]
    try:
        data = _run_live_rtl_sim()
        _SIM_CACHE["data"] = data
        return data
    except Exception as exc:
        _SIM_CACHE["error"] = exc
        raise


def _run_live_rtl_sim() -> Dict[str, Any]:
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    tb_v = WORK_DIR / "tb_hft_risk_bridge.v"
    tb_v.write_text(TB_HFT_BRIDGE_VERILOG, encoding="utf-8")
    vvp_path = WORK_DIR / "tb_hft_risk_bridge.vvp"

    sources = [
        _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        _V01_SRC / "braavos_host_spi.v",
        _V01_SRC / "braavos_fifo.v",
        _V01_SRC / "braavos_crc.v",
        _V01_SRC / "braavos_byte_engine.v",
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
    subprocess.run(
        [
            "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
            f"-I{_RTL_DIR}", "-s", "tb_hft_risk_bridge",
            "-o", str(vvp_path),
            *[str(s) for s in sources],
        ],
        check=True,
        capture_output=True,
        text=True,
    )

    vpi_entry = _cocotb_cfg("--lib-entry", "vpi", "icarus")
    libpython = _cocotb_cfg("--libpython")
    pygpi_ep = _cocotb_cfg("--pygpi-entry-point")
    pybin = _cocotb_cfg("--python-bin")

    env = os.environ.copy()
    env["PYGPI_PYTHON_BIN"] = pybin
    env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
    env["HFT_BRIDGE_COCOTB"] = "1"
    env["COCOTB_TEST_MODULES"] = "test_hft_risk_bridge_v039"
    env["COCOTB_TOPLEVEL"] = "tb_hft_risk_bridge"
    env["COCOTB_TEST_FILTER"] = "sim_hft_risk_bridge_5_scenarios$"
    env["COCOTB_RESULTS_FILE"] = str(WORK_DIR / "results.xml")
    env["COCOTB_LOG_LEVEL"] = "WARNING"
    env["PYTHONPATH"] = f"{_THIS_DIR}:{_SW_DIR}:{_V01_SW_DIR}:{env.get('PYTHONPATH', '')}"

    p = subprocess.run(
        ["vvp", "-m", vpi_entry, str(vvp_path)],
        cwd=WORK_DIR,
        env=env,
        capture_output=True,
        text=True,
        timeout=90,
    )
    vcd_path = WORK_DIR / "hft_risk_bridge.vcd"
    if p.returncode != 0 or not vcd_path.exists():
        raise RuntimeError(
            f"Simulation failed (rc={p.returncode}):\nstdout:\n{p.stdout[-1200:]}\nstderr:\n{p.stderr[-1200:]}"
        )
    xml_txt = (WORK_DIR / "results.xml").read_text(encoding="utf-8")
    if "<failure" in xml_txt or "<error" in xml_txt:
        raise RuntimeError(f"Cocotb reported failure:\n{xml_txt[-1500:]}")

    telemetry = json.loads((WORK_DIR / "telemetry.json").read_text(encoding="utf-8"))
    samples = parse_vcd_external_pins(vcd_path)
    spi_host_stats = verify_zero_host_spi_from_vcd(samples)
    contention_cycles = sum(1 for c in samples["uio_contention"] if c != 0)
    od_violations = sum(
        1
        for o, e in zip(samples["uio_out"], samples["uio_oe"])
        if (((o >> UIO_KILL_ALERT_N) & (e >> UIO_KILL_ALERT_N) & 1) != 0)
    )

    # Slice strictly to session_active == 1 external pin traces
    sess_idxs = [i for i, s in enumerate(samples["session_active"]) if s]
    s_lo, s_hi = sess_idxs[0], sess_idxs[-1] + 1
    rx_sig = [(samples["ui_in"][i] >> UI_UART_RX_PIN) & 1 for i in range(s_lo, s_hi)]
    mosi_sig = [(samples["uio_in"][i] >> UIO_SPI_MOSI_PIN) & 1 for i in range(s_lo, s_hi)]
    sclk_sig = [(samples["uio_in"][i] >> UIO_SPI_SCLK_PIN) & 1 for i in range(s_lo, s_hi)]
    csn_sig = [(samples["uio_in"][i] >> UIO_SPI_CSN_PIN) & 1 for i in range(s_lo, s_hi)]
    sym_data_sig = [(samples["uio_in"][i] >> UIO_SYM_DATA_PIN) & 1 for i in range(s_lo, s_hi)]
    sym_clk_sig = [(samples["uio_in"][i] >> UIO_SYM_CLK_PIN) & 1 for i in range(s_lo, s_hi)]
    kill_n_sig = [(samples["uio_in"][i] >> UIO_KILL_ALERT_N) & 1 for i in range(s_lo, s_hi)]
    hirq_sig = [(samples["uo_out"][i] >> 6) & 1 for i in range(s_lo, s_hi)]

    uart_windows = detect_uart_frame_windows(rx_sig)
    spi_windows = detect_spi_frame_windows(csn_sig, sclk_sig, mosi_sig)

    # Independently decode ALL 5 ingress UART frames via sigrok-cli -P uart
    uart_decoded: List[List[int]] = []
    for idx, uw in enumerate(uart_windows):
        dec_u = decode_uart_window_sigrok(
            rx_sig, uw["start_cycle"], uw["frame_end_cycle"], WORK_DIR / f"ingress_uart_{idx + 1}.csv"
        )
        uart_decoded.append(dec_u)

    # Independently decode ALL egress SPI Mode 0 frames via sigrok-cli -P spi
    spi_decoded: List[Dict[str, Any]] = []
    for idx, sw in enumerate(spi_windows):
        dec_bytes, raw_lines = decode_spi_window_sigrok(
            csn_sig, sclk_sig, mosi_sig,
            sw["csn_fall_cycle"], sw["csn_rise_cycle"],
            WORK_DIR / f"egress_spi_{idx + 1}.csv",
        )
        spi_decoded.append({
            **sw,
            "bytes": dec_bytes,
            "bytes_hex": [f"0x{b:02X}" for b in dec_bytes],
            "sigrok_raw": raw_lines,
        })

    # Measure Hardware TCAM 50.0 ns (3-cycle) reflex latency purely from external pins
    kill_falls = [i for i in range(1, len(kill_n_sig)) if kill_n_sig[i - 1] == 1 and kill_n_sig[i] == 0]
    kill_rises = [i for i in range(1, len(kill_n_sig)) if kill_n_sig[i - 1] == 0 and kill_n_sig[i] == 1]

    tcam_reflex: Dict[str, Any] = {
        "kill_assert_events": len(kill_falls),
        "kill_release_events": len(kill_rises),
    }
    if len(kill_falls) == 1 and len(uart_windows) >= 4:
        k_fall = kill_falls[0]
        k_rise = kill_rises[0] if kill_rises else None
        s4_lo = uart_windows[3]["start_cycle"]
        s4_hi = uart_windows[3]["frame_end_cycle"]
        s4_sym_rises = [
            k for k in range(s4_lo + 1, min(s4_hi, len(sym_clk_sig)))
            if sym_clk_sig[k - 1] == 0 and sym_clk_sig[k] == 1
        ]
        # Bit 2 (index 2, the 3rd consecutive '1' bit of 0xFF) is the exact triggering SYM_CLK rising edge!
        trig_edge = s4_sym_rises[2] if len(s4_sym_rises) >= 3 else None
        reflex_clks = (k_fall - trig_edge) if trig_edge is not None else None
        tcam_reflex.update({
            "scenario4_sym_clk_rises": len(s4_sym_rises),
            "trigger_sym_clk_bit2_cycle": trig_edge,
            "trigger_sym_data_val": sym_data_sig[trig_edge] if trig_edge is not None else None,
            "kill_alert_n_fall_cycle": k_fall,
            "kill_alert_n_rise_cycle": k_rise,
            "kill_alert_low_duration_cycles": (k_rise - k_fall) if k_rise is not None else None,
            "reflex_latency_clocks": reflex_clks,
            "reflex_latency_ns": round(reflex_clks * CLK_NS, 2) if reflex_clks is not None else None,
        })

    # Compute wire-to-wire translation latencies for Approved Orders #1 (Scenario 1) & #2 (Scenario 5)
    w2w_latency: Dict[str, Any] = {}
    if len(uart_windows) == 5 and len(spi_decoded) == 2:
        for label, u_idx, s_idx in [("order_1_scenario_1", 0, 0), ("order_2_scenario_5", 4, 1)]:
            uw = uart_windows[u_idx]
            sw = spi_decoded[s_idx]
            clks_data_to_csn = sw["csn_fall_cycle"] - uw["data_end_cycle"]
            clks_stop_to_csn = sw["csn_fall_cycle"] - uw["frame_end_cycle"]
            clks_data_to_sclk = sw["first_sclk_rise_cycle"] - uw["data_end_cycle"]
            w2w_latency[label] = {
                "uart_data_end_cycle": uw["data_end_cycle"],
                "uart_stop_end_cycle": uw["frame_end_cycle"],
                "spi_csn_fall_cycle": sw["csn_fall_cycle"],
                "spi_first_sclk_cycle": sw["first_sclk_rise_cycle"],
                "wire_to_wire_data_to_csn_clocks": clks_data_to_csn,
                "wire_to_wire_data_to_csn_us": round(clks_data_to_csn * CLK_NS / 1000.0, 3),
                "wire_to_wire_stop_to_csn_clocks": clks_stop_to_csn,
                "wire_to_wire_stop_to_csn_us": round(clks_stop_to_csn * CLK_NS / 1000.0, 3),
                "wire_to_wire_data_to_first_sclk_clocks": clks_data_to_sclk,
                "wire_to_wire_data_to_first_sclk_us": round(clks_data_to_sclk * CLK_NS / 1000.0, 3),
            }

    t0_prog, t1_prog, be_words, stat_init = build_onchip_programs()
    return {
        "samples_total_cycles": len(samples["ui_in"]),
        "session_cycles": len(rx_sig),
        "spi_host_stats": spi_host_stats,
        "contention_cycles": contention_cycles,
        "od_violations": od_violations,
        "telemetry": telemetry,
        "uart_windows": uart_windows,
        "uart_decoded": uart_decoded,
        "spi_decoded": spi_decoded,
        "tcam_reflex": tcam_reflex,
        "w2w_latency": w2w_latency,
        "hirq_asserted": any(hirq_sig),
        "hirq_rise_cycle": next((i for i, v in enumerate(hirq_sig) if v == 1), None),
        "session_pins": {
            "csn": csn_sig,
            "sclk": sclk_sig,
            "mosi": mosi_sig,
            "kill_n": kill_n_sig,
        },
        "firmware": {
            "t0_uart_rx_vliw_insns": len(t0_prog.to_u16_words()) // 2,
            "t1_spi_tx_vliw_insns": len(t1_prog.to_u16_words()) // 2,
            "byte_engine_code_words": len(be_words),
            "sram3_config_words": len(stat_init),
            "sram3_capacity_words": 512,
        },
    }


def _ensure_fault_recovery_sim() -> Dict[str, Any]:
    if "fault_error" in _SIM_CACHE:
        raise _SIM_CACHE["fault_error"]
    if "fault_data" in _SIM_CACHE:
        return _SIM_CACHE["fault_data"]
    try:
        # Ensure VVP is compiled via primary sim helper first if needed
        _ensure_live_sim()
        data = _run_fault_recovery_rtl_sim()
        _SIM_CACHE["fault_data"] = data
        return data
    except Exception as exc:
        _SIM_CACHE["fault_error"] = exc
        raise


def _run_fault_recovery_rtl_sim() -> Dict[str, Any]:
    """Run the 3 framing-accident & 12-bit idle-HIGH resync recovery scenarios on frozen RTL."""
    fault_dir = WORK_DIR / "fault_recovery"
    fault_dir.mkdir(parents=True, exist_ok=True)
    vvp_path = WORK_DIR / "tb_hft_risk_bridge.vvp"
    assert vvp_path.exists(), "tb_hft_risk_bridge.vvp not compiled"

    vpi_entry = _cocotb_cfg("--lib-entry", "vpi", "icarus")
    libpython = _cocotb_cfg("--libpython")
    pygpi_ep = _cocotb_cfg("--pygpi-entry-point")
    pybin = _cocotb_cfg("--python-bin")

    env = os.environ.copy()
    env["PYGPI_PYTHON_BIN"] = pybin
    env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
    env["HFT_BRIDGE_COCOTB"] = "1"
    env["COCOTB_TEST_MODULES"] = "test_hft_risk_bridge_v039"
    env["COCOTB_TOPLEVEL"] = "tb_hft_risk_bridge"
    env["COCOTB_TEST_FILTER"] = "sim_hft_fault_recovery_3_scenarios$"
    env["COCOTB_RESULTS_FILE"] = str(fault_dir / "results.xml")
    env["COCOTB_LOG_LEVEL"] = "WARNING"
    env["PYTHONPATH"] = f"{_THIS_DIR}:{_SW_DIR}:{_V01_SW_DIR}:{env.get('PYTHONPATH', '')}"

    p = subprocess.run(
        ["vvp", "-m", vpi_entry, str(vvp_path)],
        cwd=fault_dir,
        env=env,
        capture_output=True,
        text=True,
        timeout=120,
    )
    vcd_path = fault_dir / "hft_risk_bridge.vcd"
    if p.returncode != 0 or not vcd_path.exists():
        raise RuntimeError(
            f"Fault-recovery simulation failed (rc={p.returncode}):\nstdout:\n{p.stdout[-1200:]}\nstderr:\n{p.stderr[-1200:]}"
        )
    xml_txt = (fault_dir / "results.xml").read_text(encoding="utf-8")
    if "<failure" in xml_txt or "<error" in xml_txt:
        raise RuntimeError(f"Cocotb fault-recovery failure:\n{xml_txt[-1500:]}")

    telemetry = json.loads((fault_dir / "fault_telemetry.json").read_text(encoding="utf-8"))
    samples = parse_vcd_external_pins(vcd_path)
    spi_host_stats = verify_zero_host_spi_from_vcd(samples)
    contention_cycles = sum(1 for c in samples["uio_contention"] if c != 0)
    od_violations = sum(
        1
        for o, e in zip(samples["uio_out"], samples["uio_oe"])
        if (((o >> UIO_KILL_ALERT_N) & (e >> UIO_KILL_ALERT_N) & 1) != 0)
    )

    sess_idxs = [i for i, s in enumerate(samples["session_active"]) if s]
    s_lo, s_hi = sess_idxs[0], sess_idxs[-1] + 1
    mosi_sig = [(samples["uio_in"][i] >> UIO_SPI_MOSI_PIN) & 1 for i in range(s_lo, s_hi)]
    sclk_sig = [(samples["uio_in"][i] >> UIO_SPI_SCLK_PIN) & 1 for i in range(s_lo, s_hi)]
    csn_sig = [(samples["uio_in"][i] >> UIO_SPI_CSN_PIN) & 1 for i in range(s_lo, s_hi)]

    spi_windows = detect_spi_frame_windows(csn_sig, sclk_sig, mosi_sig)
    spi_decoded: List[Dict[str, Any]] = []
    for idx, sw in enumerate(spi_windows):
        dec_bytes, raw_lines = decode_spi_window_sigrok(
            csn_sig, sclk_sig, mosi_sig,
            sw["csn_fall_cycle"], sw["csn_rise_cycle"],
            fault_dir / f"fault_egress_spi_{idx + 1}.csv",
        )
        spi_decoded.append({
            **sw,
            "bytes": dec_bytes,
            "bytes_hex": [f"0x{b:02X}" for b in dec_bytes],
            "sigrok_raw": raw_lines,
        })

    return {
        "session_cycles": len(csn_sig),
        "spi_host_stats": spi_host_stats,
        "contention_cycles": contention_cycles,
        "od_violations": od_violations,
        "telemetry": telemetry,
        "spi_decoded": spi_decoded,
    }


def _write_summary_json() -> None:
    if not _REPORT_CHECKS or "data" not in _SIM_CACHE:
        return
    d = _SIM_CACHE["data"]
    passed = sum(1 for v in _REPORT_CHECKS.values() if v.get("pass"))
    total = len(_REPORT_CHECKS)
    payload: Dict[str, Any] = {
        "suite": "v0.3.11 Zero-Host Autonomous HFT Pre-Trade Risk Gate, 12-Bit Idle-HIGH Resync & Wire-to-Wire Translator",
        "rtl_target": "frozen v0.3.3 RTL (tt_um_lucasew0_braavos_v02, live iverilog VCD, external pins only)",
        "sys_clk_hz": SYS_CLK_HZ,
        "clk_period_ns": round(CLK_NS, 4),
        "protocols": {
            "ingress": f"Async UART 8N1 @ {UART_BAUD / 1e6:.3f} Mbps on ui_in[{UI_UART_RX_PIN}] + 12-bit idle-HIGH resync + live HW CRC0 (IEEE 802.3 CRC-32)",
            "egress": f"SPI Mode 0 @ {SYS_CLK_HZ / (4 * (SPI_DIV + 1) * 2) / 1e6:.3f} MHz on uio[{UIO_SPI_CSN_PIN}]=CS_N, uio[{UIO_SPI_SCLK_PIN}]=SCLK, uio[{UIO_SPI_MOSI_PIN}]=MOSI",
            "kill_switch": f"6-Rule Hardware TCAM on uio[{UIO_SYM_DATA_PIN}]=SYM_DATA, uio[{UIO_SYM_CLK_PIN}]=SYM_CLK -> open-drain KILL_ALERT_N on uio[{UIO_KILL_ALERT_N}]",
        },
        "tools": {
            "sigrok_cli": _get_tool_version([SIGROK_CLI, "--version"]),
            "iverilog": _get_tool_version(["iverilog", "-V"]),
        },
        "summary": {
            "checks_passed": passed,
            "checks_total": total,
            "all_pass": (total > 0 and passed == total),
            "elapsed_s": round(time.monotonic() - _START_TIME, 3),
        },
        "zero_host_touch": d["spi_host_stats"],
        "electrical_integrity": {
            "vcd_total_cycles": d["samples_total_cycles"],
            "session_cycles": d["session_cycles"],
            "bus_contention_cycles": d["contention_cycles"],
            "open_drain_violations": d["od_violations"],
            "host_irq_asserted_cycle": d["hirq_rise_cycle"],
        },
        "firmware": d["firmware"],
        "onchip_sram3_telemetry": d["telemetry"],
        "tcam_killswitch_reflex": d["tcam_reflex"],
        "wire_to_wire_latency": d["w2w_latency"],
        "egress_spi_frames": [
            {
                "index": i + 1,
                "csn_fall_cycle": f["csn_fall_cycle"],
                "csn_rise_cycle": f["csn_rise_cycle"],
                "sclk_rising_edges": f["sclk_rising_edges"],
                "bytes_hex": f["bytes_hex"],
            }
            for i, f in enumerate(d["spi_decoded"])
        ],
        "checks": _REPORT_CHECKS,
    }
    if "fault_data" in _SIM_CACHE:
        fd = _SIM_CACHE["fault_data"]
        payload["fault_recovery_12bit_resync"] = {
            "zero_host_touch": fd["spi_host_stats"],
            "bus_contention_cycles": fd["contention_cycles"],
            "open_drain_violations": fd["od_violations"],
            "telemetry": fd["telemetry"],
            "forwarded_recovery_spi_frames": len(fd["spi_decoded"]),
        }
    RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
    RESULTS_JSON.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


atexit.register(_write_summary_json)


# =============================================================================
# Independent External-Pin Verification Tests (pytest + standalone)
# =============================================================================
def test_00_zero_host_spi_and_electrical_safety():
    """Verify strictly 0 host SPI transactions, 0 contention cycles, 0 OD violations, and 5 UART ingress frames."""
    data = _ensure_live_sim()
    scenarios = build_five_scenarios()
    spi = data["spi_host_stats"]

    assert spi["session_cycles"] > 30_000, f"Session too short: {spi}"
    assert spi["host_spi_transactions_during_session"] == 0, f"Host SPI active during session: {spi}"
    assert spi["csn_low_cycles_during_session"] == 0, f"Host CSN went LOW during session: {spi}"
    assert spi["sck_high_cycles_during_session"] == 0, f"Host SCK toggled during session: {spi}"
    assert data["contention_cycles"] == 0, f"Bus contention on {data['contention_cycles']} cycles!"
    assert data["od_violations"] == 0, f"Open-drain violation !(oe & out) on {data['od_violations']} cycles!"
    assert data["hirq_asserted"] is True, "External HOST_IRQ (uo_out[6]) never asserted!"

    # Verify all 5 ingress 1.500 Mbps UART frames decoded bit-exact by sigrok-cli -P uart
    assert len(data["uart_windows"]) == 5, f"Expected 5 UART ingress frames, got {len(data['uart_windows'])}"
    for i, sc in enumerate(scenarios):
        exp = list(sc["uart_frame"])
        got = data["uart_decoded"][i]
        assert got == exp, f"Scenario {i + 1} ingress UART sigrok decode mismatch: exp {exp}, got {got}"

    # Verify total egress SPI Mode 0 frames across entire 5-scenario session == EXACTLY 2
    assert len(data["spi_decoded"]) == 2, (
        f"Expected exactly 2 forwarded SPI frames across 5 scenarios, got {len(data['spi_decoded'])}"
    )

    _REPORT_CHECKS["zero_host_spi_and_electrical_safety"] = {
        "pass": True,
        "host_spi_transactions_during_session": spi["host_spi_transactions_during_session"],
        "csn_low_cycles_during_session": spi["csn_low_cycles_during_session"],
        "sck_high_cycles_during_session": spi["sck_high_cycles_during_session"],
        "session_cycles": spi["session_cycles"],
        "bus_contention_cycles": data["contention_cycles"],
        "open_drain_violations": data["od_violations"],
        "ingress_uart_frames_sigrok_verified": len(data["uart_decoded"]),
        "total_egress_spi_frames": len(data["spi_decoded"]),
    }


def test_01_scenario1_valid_order1_approved_sigrok():
    """Scenario 1: Valid AAPL Order #1 -> translated on-chip and decoded bit-exact by `sigrok-cli -P spi`."""
    data = _ensure_live_sim()
    sc1 = build_five_scenarios()[0]
    uw1 = data["uart_windows"][0]
    uw2 = data["uart_windows"][1]

    # Exactly 1 SPI egress frame must occur between Scenario 1 and Scenario 2
    spi_in_win = [f for f in data["spi_decoded"] if uw1["data_end_cycle"] < f["csn_fall_cycle"] < uw2["start_cycle"]]
    assert len(spi_in_win) == 1, f"Expected 1 SPI frame after Scenario 1, got {len(spi_in_win)}"
    f1 = spi_in_win[0]
    assert f1["sclk_rising_edges"] == 12 * 8, f"Expected 96 SCLK edges, got {f1['sclk_rising_edges']}"
    assert f1["bytes"] == sc1["expected_spi_bytes"], (
        f"Scenario 1 SPI sigrok decode mismatch:\nexp={sc1['expected_spi_bytes']}\ngot={f1['bytes']}"
    )

    # Confirm KILL_ALERT_N stayed idle HIGH (1) throughout Scenario 1
    kill_n = data["session_pins"]["kill_n"]
    assert all(kill_n[i] == 1 for i in range(uw1["start_cycle"], uw2["start_cycle"])), (
        "Spurious KILL_ALERT_N assertion during valid Scenario 1!"
    )

    lat = data["w2w_latency"]["order_1_scenario_1"]
    _REPORT_CHECKS["scenario_1_valid_order_1_approved"] = {
        "pass": True,
        "order_id": f"0x{sc1['order_id']:04X}",
        "symbol": sc1["symbol_name"],
        "qty": sc1["qty"],
        "price_cents": sc1["price"],
        "tx_seq": f1["bytes"][1],
        "expected_spi_hex": [f"0x{b:02X}" for b in sc1["expected_spi_bytes"]],
        "sigrok_decoded_spi_hex": f1["bytes_hex"],
        "wire_to_wire_latency": lat,
    }


def test_02_scenario2_corrupted_crc_dropped():
    """Scenario 2: 1-bit CRC-corrupted order -> caught by HW CRC0, 0 SPI bytes emitted, counter incremented."""
    data = _ensure_live_sim()
    sc2 = build_five_scenarios()[1]
    uw2 = data["uart_windows"][1]
    uw3 = data["uart_windows"][2]

    spi_in_win = [f for f in data["spi_decoded"] if uw2["start_cycle"] <= f["csn_fall_cycle"] < uw3["start_cycle"]]
    assert len(spi_in_win) == 0, f"Spurious SPI TX after corrupted-CRC Scenario 2: {spi_in_win}"
    assert data["telemetry"]["crc_reject_cnt"] == 1, f"Expected crc_reject_cnt=1, got {data['telemetry']}"

    kill_n = data["session_pins"]["kill_n"]
    assert all(kill_n[i] == 1 for i in range(uw2["start_cycle"], uw3["start_cycle"])), (
        "Spurious KILL_ALERT_N assertion during Scenario 2!"
    )

    _REPORT_CHECKS["scenario_2_corrupted_crc_dropped"] = {
        "pass": True,
        "order_id": f"0x{sc2['order_id']:04X}",
        "corrupted_crc_residue": f"0x{sc2['crc_residue']:08X}",
        "expected_good_residue": f"0x{IEEE8023_RESIDUE:08X}",
        "spi_frames_emitted": 0,
        "spi_bytes_emitted": 0,
        "sram3_crc_reject_cnt": data["telemetry"]["crc_reject_cnt"],
    }


def test_03_scenario3_fat_finger_qty_risk_dropped():
    """Scenario 3: Valid-CRC fat-finger Qty=5000 (>1000) & 2-bit near-miss Symbol 0x03 -> 0 SPI bytes & 0 TCAM FP."""
    data = _ensure_live_sim()
    sc3 = build_five_scenarios()[2]
    uw3 = data["uart_windows"][2]
    uw4 = data["uart_windows"][3]

    spi_in_win = [f for f in data["spi_decoded"] if uw3["start_cycle"] <= f["csn_fall_cycle"] < uw4["start_cycle"]]
    assert len(spi_in_win) == 0, f"Spurious SPI TX after fat-finger Scenario 3: {spi_in_win}"
    assert data["telemetry"]["risk_reject_cnt"] == 1, f"Expected risk_reject_cnt=1, got {data['telemetry']}"

    # Also proves 2-consecutive-1s near-miss symbol 0x03 did NOT false-trigger 3-bit hardware TCAM!
    kill_n = data["session_pins"]["kill_n"]
    assert all(kill_n[i] == 1 for i in range(uw3["start_cycle"], uw4["start_cycle"])), (
        "TCAM false-triggered on 2-bit near-miss decoy Symbol 0x03!"
    )

    _REPORT_CHECKS["scenario_3_fat_finger_qty_dropped"] = {
        "pass": True,
        "order_id": f"0x{sc3['order_id']:04X}",
        "symbol_decoy_hex": f"0x{sc3['symbol']:02X}",
        "qty_submitted": sc3["qty"],
        "max_qty_collar": MAX_ORDER_QTY,
        "tcam_false_positives_on_decoy": 0,
        "spi_frames_emitted": 0,
        "spi_bytes_emitted": 0,
        "sram3_risk_reject_cnt": data["telemetry"]["risk_reject_cnt"],
    }


def test_04_scenario4_tcam_killswitch_50ns_and_blocked():
    """Scenario 4: Restricted Symbol 0xFF -> exact 50.0 ns (3-cycle) hardware TCAM KILL_ALERT_N + order blocked."""
    data = _ensure_live_sim()
    sc4 = build_five_scenarios()[3]
    uw4 = data["uart_windows"][3]
    uw5 = data["uart_windows"][4]
    tr = data["tcam_reflex"]

    # 1. Exact 50.0 ns (3-clock) hardware TCAM reflex measured strictly from external pins!
    assert tr["kill_assert_events"] == 1, f"Expected exactly 1 KILL_ALERT_N assertion, got {tr}"
    assert tr["kill_release_events"] == 1, f"Expected clean KILL_ALERT_N recovery release, got {tr}"
    assert tr["reflex_latency_clocks"] == 3, (
        f"Expected deterministic 3-clock (50.0 ns) TCAM reflex, got {tr['reflex_latency_clocks']} clks"
    )
    assert tr["reflex_latency_ns"] == 50.0, f"Expected 50.0 ns TCAM reflex, got {tr['reflex_latency_ns']} ns"
    assert uw4["start_cycle"] < tr["kill_alert_n_fall_cycle"] < uw4["frame_end_cycle"], (
        f"KILL_ALERT_N did not fire in-flight during Scenario 4 Byte 4: {tr} vs {uw4}"
    )
    assert tr["kill_alert_n_rise_cycle"] < uw5["start_cycle"], (
        "KILL_ALERT_N was not cleanly cleared before Scenario 5!"
    )

    # 2. Order blocked: ZERO SPI bytes emitted during Scenario 4!
    spi_in_win = [f for f in data["spi_decoded"] if uw4["start_cycle"] <= f["csn_fall_cycle"] < uw5["start_cycle"]]
    assert len(spi_in_win) == 0, f"Spurious SPI TX after TCAM kill-switch Scenario 4: {spi_in_win}"
    assert data["telemetry"]["tcam_kill_cnt"] == 1, f"Expected tcam_kill_cnt=1, got {data['telemetry']}"
    assert (data["telemetry"]["last_tcam_stat"] & 0x04) != 0, "Hardware TCAM Rule 2 hit bit not set!"

    _REPORT_CHECKS["scenario_4_tcam_killswitch_50ns_blocked"] = {
        "pass": True,
        "order_id": f"0x{sc4['order_id']:04X}",
        "restricted_symbol_hex": f"0x{sc4['symbol']:02X}",
        "tcam_reflex_clocks": tr["reflex_latency_clocks"],
        "tcam_reflex_ns": tr["reflex_latency_ns"],
        "kill_alert_low_duration_cycles": tr["kill_alert_low_duration_cycles"],
        "open_drain_violations": data["od_violations"],
        "spi_frames_emitted": 0,
        "spi_bytes_emitted": 0,
        "sram3_tcam_kill_cnt": data["telemetry"]["tcam_kill_cnt"],
        "hw_tcap_lo_hex": f"0x{data['telemetry']['last_tcap_lo']:04X}",
        "hw_tcap_hi_hex": f"0x{data['telemetry']['last_tcap_hi']:04X}",
    }


def test_05_scenario5_post_block_valid_order2_approved_sigrok():
    """Scenario 5: Post-block NVDA Order #2 -> clean recovery, translated with TxSeq=2, decoded by `sigrok-cli -P spi`."""
    data = _ensure_live_sim()
    sc5 = build_five_scenarios()[4]
    uw5 = data["uart_windows"][4]

    spi_in_win = [f for f in data["spi_decoded"] if f["csn_fall_cycle"] > uw5["data_end_cycle"]]
    assert len(spi_in_win) == 1, f"Expected 1 SPI frame after Scenario 5, got {len(spi_in_win)}"
    f2 = spi_in_win[0]
    assert f2["sclk_rising_edges"] == 12 * 8, f"Expected 96 SCLK edges, got {f2['sclk_rising_edges']}"
    assert f2["bytes"] == sc5["expected_spi_bytes"], (
        f"Scenario 5 SPI sigrok decode mismatch:\nexp={sc5['expected_spi_bytes']}\ngot={f2['bytes']}"
    )
    assert f2["bytes"][1] == 2, f"Expected incremented TxSeq=2, got {f2['bytes'][1]}"

    # Confirm KILL_ALERT_N remained idle HIGH (1) throughout Scenario 5
    kill_n = data["session_pins"]["kill_n"]
    assert all(kill_n[i] == 1 for i in range(uw5["start_cycle"], len(kill_n))), (
        "Spurious KILL_ALERT_N assertion during post-recovery Scenario 5!"
    )

    lat = data["w2w_latency"]["order_2_scenario_5"]
    _REPORT_CHECKS["scenario_5_post_block_valid_order_2_approved"] = {
        "pass": True,
        "order_id": f"0x{sc5['order_id']:04X}",
        "symbol": sc5["symbol_name"],
        "qty": sc5["qty"],
        "price_cents": sc5["price"],
        "tx_seq": f2["bytes"][1],
        "expected_spi_hex": [f"0x{b:02X}" for b in sc5["expected_spi_bytes"]],
        "sigrok_decoded_spi_hex": f2["bytes_hex"],
        "wire_to_wire_latency": lat,
    }


def test_06_negative_control_spi_bitflip_fails_sigrok_oracle():
    """Negative control: corrupting 1 MOSI bit in forwarded SPI Order #1 MUST fail the `sigrok-cli -P spi` oracle."""
    data = _ensure_live_sim()
    sc1 = build_five_scenarios()[0]
    f1 = data["spi_decoded"][0]
    pins = data["session_pins"]

    # Flip bit 0 of Byte 4 (OrderID LSB, SCLK edge index 4*8 + 7 = 39) in the external SPI capture
    corrupted_bytes, _ = decode_spi_window_sigrok(
        pins["csn"],
        pins["sclk"],
        pins["mosi"],
        f1["csn_fall_cycle"],
        f1["csn_rise_cycle"],
        WORK_DIR / "neg_control_corrupted_spi.csv",
        flip_sclk_edge_idx=39,
    )
    assert len(corrupted_bytes) == 12
    assert corrupted_bytes != sc1["expected_spi_bytes"], (
        "Negative control FAILED: 1-bit MOSI corruption was NOT caught by sigrok-cli!"
    )
    # Confirm venue XOR checksum also detects the 1-bit corruption
    xor_chk = 0
    for b in corrupted_bytes[:-1]:
        xor_chk ^= b
    assert xor_chk != corrupted_bytes[-1], "Negative control FAILED: Venue XOR checksum did not detect 1-bit flip!"

    _REPORT_CHECKS["negative_control_spi_bitflip_oracle"] = {
        "pass": True,
        "flipped_sclk_edge_index": 39,
        "expected_byte4_hex": f"0x{sc1['expected_spi_bytes'][4]:02X}",
        "corrupted_byte4_hex": f"0x{corrupted_bytes[4]:02X}",
        "sigrok_mismatch_detected": True,
        "venue_xor_checksum_mismatch_detected": True,
    }


def test_07_fault_recovery_early_order_arrival():
    """Fault 1: Early order arriving mid-processing -> cleanly dropped, next valid order immediately recovered (0 desync!)."""
    fd = _ensure_fault_recovery_sim()
    orders = build_fault_recovery_orders()
    exp_spi = orders["expected_spi_frames"]

    spi_host = fd["spi_host_stats"]
    assert spi_host["host_spi_transactions_during_session"] == 0, f"Host SPI active: {spi_host}"
    assert spi_host["csn_low_cycles_during_session"] == 0
    assert spi_host["sck_high_cycles_during_session"] == 0
    assert fd["contention_cycles"] == 0
    assert fd["od_violations"] == 0
    assert len(fd["spi_decoded"]) == 6, (
        f"Expected exactly 6 forwarded recovery SPI frames (colliding/truncated/glitch dropped), got {len(fd['spi_decoded'])}"
    )

    # Frame 0 = pre-fault valid order (0x2001, TxSeq=1); colliding early order (0x2099) MUST be dropped;
    # Frame 1 = immediate post-fault valid order (0x2002, TxSeq=2) decoded bit-exact by sigrok-cli!
    assert fd["spi_decoded"][0]["bytes"] == exp_spi[0], (
        f"Pre-fault valid order mismatch: exp={exp_spi[0]} got={fd['spi_decoded'][0]['bytes']}"
    )
    assert fd["spi_decoded"][1]["bytes"] == exp_spi[1], (
        f"Early-order recovery failed (multi-order desync): exp={exp_spi[1]} got={fd['spi_decoded'][1]['bytes']}"
    )
    # Confirm colliding early order (0x2099) NEVER leaked on SPI
    for f in fd["spi_decoded"]:
        oid = (f["bytes"][3] << 8) | f["bytes"][4]
        assert oid != 0x2099, f"Colliding early order 0x2099 leaked onto SPI: {f['bytes_hex']}"

    _REPORT_CHECKS["fault_recovery_1_early_order_arrival"] = {
        "pass": True,
        "early_order_dropped": True,
        "recovered_order_id": "0x2002",
        "recovered_tx_seq": fd["spi_decoded"][1]["bytes"][1],
        "multi_order_desync_orders": 0,
        "sigrok_decoded_spi_hex": fd["spi_decoded"][1]["bytes_hex"],
    }


def test_08_fault_recovery_truncated_order():
    """Fault 2: Truncated 13-byte order (missing last byte) -> dropped, next valid order immediately recovered (<=1 order)."""
    fd = _ensure_fault_recovery_sim()
    orders = build_fault_recovery_orders()
    exp_spi = orders["expected_spi_frames"]

    assert len(fd["spi_decoded"]) == 6
    # Truncated 13-byte order (0x2098) MUST be dropped; Frames 2 & 3 MUST be 0x2003 (TxSeq=3) & 0x2004 (TxSeq=4)
    assert fd["spi_decoded"][2]["bytes"] == exp_spi[2], (
        f"Truncated-order immediate recovery #1 failed: exp={exp_spi[2]} got={fd['spi_decoded'][2]['bytes']}"
    )
    assert fd["spi_decoded"][3]["bytes"] == exp_spi[3], (
        f"Truncated-order post-recovery #2 failed: exp={exp_spi[3]} got={fd['spi_decoded'][3]['bytes']}"
    )
    for f in fd["spi_decoded"]:
        oid = (f["bytes"][3] << 8) | f["bytes"][4]
        assert oid != 0x2098, f"Truncated order 0x2098 leaked onto SPI: {f['bytes_hex']}"

    _REPORT_CHECKS["fault_recovery_2_truncated_order"] = {
        "pass": True,
        "truncated_order_bytes": 13,
        "truncated_order_dropped": True,
        "recovery_orders_lost": 0,
        "recovered_order_ids": ["0x2003", "0x2004"],
        "sigrok_decoded_spi_hex": [fd["spi_decoded"][2]["bytes_hex"], fd["spi_decoded"][3]["bytes_hex"]],
    }


def test_09_fault_recovery_1bit_line_glitch():
    """Fault 3: 1-bit & sub-bit line glitches on quiet line -> ignored/dropped, next valid orders forwarded cleanly."""
    fd = _ensure_fault_recovery_sim()
    orders = build_fault_recovery_orders()
    exp_spi = orders["expected_spi_frames"]

    assert len(fd["spi_decoded"]) == 6
    # Frames 4 & 5 MUST be 0x2005 (TxSeq=5, after 40-clk 1-bit glitch) & 0x2006 (TxSeq=6, after 12-clk spike)
    assert fd["spi_decoded"][4]["bytes"] == exp_spi[4], (
        f"1-bit line glitch recovery failed: exp={exp_spi[4]} got={fd['spi_decoded'][4]['bytes']}"
    )
    assert fd["spi_decoded"][5]["bytes"] == exp_spi[5], (
        f"Sub-bit line spike recovery failed: exp={exp_spi[5]} got={fd['spi_decoded'][5]['bytes']}"
    )

    _REPORT_CHECKS["fault_recovery_3_1bit_line_glitch"] = {
        "pass": True,
        "glitches_tested_clks": [UART_CLKS_PER_BIT, 12],
        "glitches_ignored_dropped": True,
        "recovered_order_ids": ["0x2005", "0x2006"],
        "sigrok_decoded_spi_hex": [fd["spi_decoded"][4]["bytes_hex"], fd["spi_decoded"][5]["bytes_hex"]],
    }


def main() -> int:
    tests = [
        test_00_zero_host_spi_and_electrical_safety,
        test_01_scenario1_valid_order1_approved_sigrok,
        test_02_scenario2_corrupted_crc_dropped,
        test_03_scenario3_fat_finger_qty_risk_dropped,
        test_04_scenario4_tcam_killswitch_50ns_and_blocked,
        test_05_scenario5_post_block_valid_order2_approved_sigrok,
        test_06_negative_control_spi_bitflip_fails_sigrok_oracle,
        test_07_fault_recovery_early_order_arrival,
        test_08_fault_recovery_truncated_order,
        test_09_fault_recovery_1bit_line_glitch,
    ]
    failed = 0
    for fn in tests:
        t0 = time.monotonic()
        try:
            fn()
            print(f"[PASS] {fn.__name__:<56s} ({time.monotonic() - t0:.2f}s)")
        except Exception as exc:
            failed += 1
            print(f"[FAIL] {fn.__name__:<56s} ({time.monotonic() - t0:.2f}s): {exc}")
    _write_summary_json()
    if "data" in _SIM_CACHE:
        d = _SIM_CACHE["data"]
        tr = d["tcam_reflex"]
        lat1 = d["w2w_latency"].get("order_1_scenario_1", {})
        lat2 = d["w2w_latency"].get("order_2_scenario_5", {})
        print(
            f"\nZero-Host SPI: txns={d['spi_host_stats']['host_spi_transactions_during_session']} "
            f"(csn_low={d['spi_host_stats']['csn_low_cycles_during_session']}, "
            f"sck_high={d['spi_host_stats']['sck_high_cycles_during_session']}) "
            f"| contention={d['contention_cycles']} | od_viols={d['od_violations']}"
        )
        print(
            f"TCAM Kill-Switch Reflex: {tr.get('reflex_latency_clocks')} clks ({tr.get('reflex_latency_ns')} ns)"
        )
        print(
            f"Wire-to-Wire Latency: Order1={lat1.get('wire_to_wire_data_to_csn_clocks')} clks "
            f"({lat1.get('wire_to_wire_data_to_csn_us')} us), "
            f"Order2={lat2.get('wire_to_wire_data_to_csn_clocks')} clks "
            f"({lat2.get('wire_to_wire_data_to_csn_us')} us)"
        )
    print(
        f"\nv0.3.11 Zero-Host HFT Risk Gate & 12-Bit Idle-HIGH Resync: "
        f"{len(tests) - failed}/{len(tests)} PASS (JSON -> {RESULTS_JSON})"
    )
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
