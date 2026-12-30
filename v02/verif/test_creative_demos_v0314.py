#!/usr/bin/env python3
"""Zero-RTL Creative Hardware Showcase Demos on Frozen 5c15dbb Silicon (v0.3.14).

Live `iverilog` + `cocotb` verification on unmodified `tt_um_lucasew0_braavos_v02`
RTL (+ behavioral IHP 512x16 SRAM macros at 60 MHz) proving 4 autonomous software
demos with ZERO host SPI transactions during autonomous execution AND planted
negative controls proving zero false passes:

  1. Demo 1 — CRC-Checked Autonomous Driver Boot (Constant-Time Corruption Rejection):
     - Generic UART-8N1 bootstrap loader on Thread 0 + Byte Engine + HW CRC0 (CRC-32 IEEE).
     - Trusted external peripheral streams its own self-contained 32-bit VLIW protocol driver
       (header + 10 VLIW instructions + CRC-32 integrity tag) over 1 pin (`uio[0]`).
     - Security/Trust Boundary: Hardware CRC-32 IEEE verifies wire/storage data integrity
       against corruption from a trusted peripheral; it is NOT a cryptographic signature or
       MAC and does NOT provide cryptographic authenticity against an active adversary who
       can recompute CRC-32.
     - Valid driver: Byte Engine verifies CRC-32 == 0, dynamically writes the integrity-checked
       VLIW microcode into Thread 1's IHP Code SRAM (`0x4100`), configures & launches
       Thread 1 via CSR, and Thread 1 immediately speaks the peripheral's brand-new
       custom 2-wire synchronous challenge-response protocol (`0xA53C` -> `0x5AC3`)
       with 0 host SPI transactions.
     - Corrupted driver (6 distinct 1-bit flips across header, payload, and CRC):
       Constant-time verification & corruption rejection (`0`-cycle delta across valid & all 6
       corrupted checks, `0`-cycle delta across all 6 refusals), Thread 1 Code SRAM
       untouched (`0x55AA` sentinel intact), 0 corrupted loads, 0 Thread 1 pin edges.

  2. Demo 2 — Two-LED Optical Phone-Screen Programmer ("Optical Boot"):
     - Dual-LED optical channel (`uio[0]` = Clock-LED, `uio[1]` = Data-LED) with
       realistic ±8% per-frame refresh jitter, ±2% clock drift (both +2% and -2%),
       and single-cycle photodiode noise spikes filtered by Ext 1 Majority-3 voter.
     - Thread 0 dual-edge optical receiver taps every bit directly into HW CRC0
       (CRC-16-CCITT via `CRC_RX`) with 0 extra cycles.
     - Valid optical frame: Byte Engine confirms live HW CRC0 == 0, boots the flashed
       VLIW beacon onto Thread 1, and emits verified `0xA55A` optical ACK on `uio[2]`
       with 0 host SPI transactions.
     - Planted negative controls: 1 glitched Data-LED blink (CRC reject) AND 1 missed
       Clock-LED flash (watchdog timeout reject) — both refused with 0 Thread 1 loads
       and 0 ACK pulses.

  3. Demo 3 — Single-Pin Acoustic Telemetry Transmitter (Multi-Tone 8-FSK + 0.6 s Room Echo):
     - Using 1 digital output pin (`uio[0]`, zero DAC), Byte Engine + HW CRC0 (CRC-8)
       + Thread 0 `FLOW_RPT` + `T0_DIV` synthesize a 32-symbol 8-FSK ultrasonic/acoustic
       packet (24..66 kHz, 6 kHz spacing, zero harmonic overlap) carrying ASCII
       `"BRAAVOS-OK"` + CRC-8 with 0 host SPI transactions.
     - Independent Python Goertzel FFT audio decoder decodes exact `"BRAAVOS-OK"` from
       BOTH the clean RTL pin waveform AND after convolving the RTL pin waveform with
       a simulated 0.6 s multi-tap reverberant Room Impulse Response (64 taps, RT60=0.6 s).
     - Planted negative control: live RTL run with corrupted tone frequency is rejected
       by the independent Goertzel + CRC-8 decoder.

  4. Demo 4 — 8b/10b Running-Disparity SerDes TX + RX (K28.5 Comma Sync & RD Error Detection):
     - Pure firmware on frozen silicon: compact 40-word IEEE 802.3z 5b/6b + 3b/4b LUT
       in SRAM #3 shared by both Byte Engine encoder and strict RD-checking decoder,
       Thread 0 zero-gap 10-bit SerDes TX on `uio[0]` with 13-bit unaligned training
       preamble (`bit_slip = 3`), Hardware DPLL0 clock recovery on `uio[1]`, and
       Thread 1 DPLL-driven RX.
     - Encodes K28.5 (`0011111010` / `1100000101`) comma sync + 8-byte payload exercising
       neutral-flip (`D07.0`) and alt-7 (`D17.7`, `D11.7`) IEEE 8b/10b corners.
     - Independent wire decoder checks EVERY 10-bit symbol (`max_run <= 5`, exact
       RD-/RD+ balance on every symbol, exact decoded payload).
     - Planted negative controls: 1-bit wire flips (both invalid-10b-code and
       running-disparity violation) caught by BOTH on-chip Byte Engine RX AND
       independent wire decoder.

Usage:
  pytest -v v02/verif/test_creative_demos_v0314.py
  python3 v02/verif/test_creative_demos_v0314.py
"""

from __future__ import annotations

import atexit
import concurrent.futures
import json
import math
import os
import random
import subprocess
import sys
import tempfile
import time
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
import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

WORK_DIR = Path(tempfile.gettempdir()) / "v0314_creative_demos"
RESULTS_JSON = _THIS_DIR / "results" / "creative_demos_v0314.json"
SYS_CLK_HZ = 60_000_000
CLK_NS = 1_000_000_000.0 / SYS_CLK_HZ


# =============================================================================
# CRC Reference Helpers (exact match to hardware braavos_crc.v)
# =============================================================================
def crc32_ieee_raw(data: Sequence[int], poly: int = 0x04C11DB7, init: int = 0xFFFFFFFF) -> int:
    """Non-reflected MSB-first CRC-32 matching braavos_crc.v (no final XOR -> 0 residue)."""
    c = init & 0xFFFFFFFF
    for b in data:
        for i in range(7, -1, -1):
            fb = ((c >> 31) & 1) ^ ((b >> i) & 1)
            c = ((c << 1) & 0xFFFFFFFF) ^ (poly if fb else 0)
    return c


def crc16_ccitt_raw(data: Sequence[int], poly: int = 0x1021, init: int = 0xFFFF) -> int:
    """Non-reflected MSB-first CRC-16-CCITT matching braavos_crc.v (0 residue on append)."""
    c = init & 0xFFFF
    for b in data:
        for i in range(7, -1, -1):
            fb = ((c >> 15) & 1) ^ ((b >> i) & 1)
            c = ((c << 1) & 0xFFFF) ^ (poly if fb else 0)
    return c


def crc8_smbus_raw(data: Sequence[int], poly: int = 0x07, init: int = 0x00) -> int:
    """Non-reflected MSB-first CRC-8 matching braavos_crc.v."""
    c = init & 0xFF
    for b in data:
        for i in range(7, -1, -1):
            fb = ((c >> 7) & 1) ^ ((b >> i) & 1)
            c = ((c << 1) & 0xFF) ^ (poly if fb else 0)
    return c


# =============================================================================
# Top-Level External-Pin VCD Testbench (wraps frozen tt_um_lucasew0_braavos_v02)
# =============================================================================
TB_CREATIVE_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_creative_demos ();

  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_oe;      // Push-pull external peer drive enable
  reg  [7:0] uio_ext_val;     // Push-pull external peer drive value
  reg  [7:0] uio_ext_wpd;     // Weak pull-down when both sides Hi-Z (0 = weak pull-up)
  reg        loop_0_to_1;     // External serial wire loopback uio_out[0] -> uio_in[1]
  reg        loop_invert;     // Fault injector: invert bit on uio_in[1] loopback wire
  reg        session_active;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire       session_mon = session_active & ena;

  wire [7:0] base_in = (uio_oe & uio_out)
                     | (~uio_oe & uio_ext_oe & uio_ext_val)
                     | (~uio_oe & ~uio_ext_oe & ~uio_ext_wpd);

  wire       loop_bit1 = (uio_oe[0] ? uio_out[0] : 1'b1) ^ loop_invert;
  assign uio_in = {
      base_in[7:2],
      loop_0_to_1 ? loop_bit1 : base_in[1],
      base_in[0]
  };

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
    $dumpfile("demo.vcd");
    $dumpvars(1, tb_creative_demos);
  end

endmodule
"""


# =============================================================================
# Demo 1: CRC-Checked Autonomous Driver Boot (Constant-Time Corruption Rejection)
# =============================================================================
D1_UART_BIT_CLKS = 32  # 8 TDM slots per bit (1.875 Mbps)
D1_DRIVER_WORDS = 10   # 10 x 32-bit VLIW instructions = 40 bytes
D1_PKT_BYTES = 4 + 4 * D1_DRIVER_WORDS + 4  # 48 bytes = 24 x 16-bit words
D1_PKT_WORDS = D1_PKT_BYTES // 2            # 24 words
D1_MAGIC_WORD = 0x02B4                      # magic[0]=0xB4, magic[1]=0x02
D1_T1_DIV = 3                               # 16 clks/step for custom peripheral protocol
D1_CHALLENGE_TX = 0xA53C
D1_EXPECTED_REPLY = 0x5AC3
D1_SENTINEL_WORD = 0x55AA
D1_STATUS_OK = 0xB007
D1_STATUS_REFUSED = 0xE5EC

# 6 distinct corrupted 1-bit flip cases: (name, byte_index, bit_index, region)
D1_TAMPER_CASES: List[Tuple[str, int, int, str]] = [
    ("hdr_magic_b0", 0, 0, "header_magic"),
    ("hdr_len_b2", 2, 1, "header_len"),
    ("payload_first_b4", 4, 3, "payload_vliw_insn0"),
    ("payload_mid_b21", 21, 5, "payload_vliw_insn4"),
    ("payload_last_b43", 43, 7, "payload_vliw_insn9"),
    ("crc32_tag_b47", 47, 0, "crc32_tag"),
]


def build_demo1_peripheral_driver() -> Tuple[V02Asm, List[int]]:
    """Build the self-contained 10-word VLIW driver supplied by the trusted peripheral.

    Implements a custom 16-bit synchronous challenge-response protocol on:
      - uio[1] (T1 lane 0): MOSI (challenge TX, MSB-first)
      - uio[2] (T1 lane 1): SCLK (rising-edge capture)
      - uio[3] (T1 lane 2): MISO (peripheral reply RX, MSB-first)
    """
    drv = V02Asm()
    drv.insn(tx="PULL", oe="DIFF_DRV", ss="L1_0")
    drv.set_y(15)
    drv.label("bit_loop")
    drv.insn(tx="TSR", ss="L1_0")
    drv.insn(rx="SAMP_L2", ss="L1_1")
    drv.jnz_y("bit_loop", ss="L1_0")
    drv.insn(tx="C0", rx="PUSH", ss="L1_0")
    drv.halt()
    while len(drv._items) < D1_DRIVER_WORDS:
        drv.insn()  # NOP pad to fixed 10-word CRC-checked driver block
    words32 = drv.assemble()
    assert len(words32) == D1_DRIVER_WORDS
    return drv, words32


def build_demo1_driver_packet(flip_byte: Optional[int] = None, flip_bit: Optional[int] = None) -> List[int]:
    """Assemble the 48-byte CRC-checked driver packet (4B hdr + 40B VLIW + 4B CRC-32 integrity tag)."""
    _, words32 = build_demo1_peripheral_driver()
    pkt: List[int] = [
        D1_MAGIC_WORD & 0xFF,
        (D1_MAGIC_WORD >> 8) & 0xFF,
        D1_DRIVER_WORDS & 0xFF,
        D1_T1_DIV & 0xFF,
    ]
    for w in words32:
        lo16 = w & 0xFFFF
        hi16 = (w >> 16) & 0xFFFF
        pkt.extend([lo16 & 0xFF, (lo16 >> 8) & 0xFF, hi16 & 0xFF, (hi16 >> 8) & 0xFF])
    crc = crc32_ieee_raw(pkt)
    pkt.extend([(crc >> 24) & 0xFF, (crc >> 16) & 0xFF, (crc >> 8) & 0xFF, crc & 0xFF])
    assert len(pkt) == D1_PKT_BYTES
    assert crc32_ieee_raw(pkt) == 0, "CRC-32 zero-residue invariant failed"
    if flip_byte is not None and flip_bit is not None:
        pkt[flip_byte] ^= (1 << flip_bit)
        assert crc32_ieee_raw(pkt) != 0
    return pkt


def build_demo1_boot_firmware() -> Tuple[V02Asm, List[int]]:
    """Build BRAAVOS generic UART-8N1 bootstrapper (T0) + Constant-Time Verifier/Loader (BE)."""
    # Thread 0: Generic single-pin UART 8N1 RX on uio[0], 32 clks/bit (8 slots @ 4-slot wheel)
    t0 = V02Asm()
    t0.label("rx_loop")
    t0.wait("PIN_0", 0, rx="CLR", dly=2)     # Detect start bit=0; delay 3 slots (12 clks)
    t0.rpt(1, 8, dly=6)                      # Delay 7 slots (28 clks) -> sample bit 0 at +40 clks (mid-bit!)
    t0.insn(rx="SAMP_L0", dly=7)             # Sample 8 bits every 8 slots (32 clks); autopush=1
    t0.jmp("rx_loop", dly=2)                 # Wait into stop bit before next start edge
    t0.assemble()

    # Byte Engine: Receives 48 bytes into SRAM #3 staging buffer, runs STRICT CONSTANT-TIME
    # HW CRC-32 + header check, and either refuses in constant time OR writes Thread 1 IMEM & boots!
    be_words, _ = byte_assemble(
        """
            ; Phase 1: Receive all 48 bytes (24 x 16-bit words) from T0 UART RX into staging buffer
            li     r6, STAGE_BASE            ; staging buffer @ 0x120..0x137
            ldi    r4, PKT_WORDS             ; 24 words (48 bytes)
        rx_word_loop:
        wait_lo:
            in     r1, T0_CTRL
            andi   r1, 0x10                  ; bit 4 = rxf_empty
            bne    wait_lo
            in     r2, T0_RXDATA             ; low byte
        wait_hi:
            in     r1, T0_CTRL
            andi   r1, 0x10
            bne    wait_hi
            in     r3, T0_RXDATA             ; high byte
            shli   r3, 8
            or     r2, r3
            st     r2, [r6 + 0]
            addi   r6, r6, 1
            addi   r4, r4, -1
            bne    rx_word_loop

            ; Stop T0 UART RX before verification & potential T1 Code SRAM load
            ldi    r1, 0x10                  ; g_stop[0] = 1
            out    r1, G_CTRL

            ; =================================================================
            ; Phase 2: STRICT CONSTANT-TIME INTEGRITY CHECK (Zero Secret Branches!)
            ; =================================================================
            li     r7, STAT_BASE             ; telemetry @ 0x180
            in     r1, TMR_LO                ; t_chk_start
            st     r1, [r7 + 0]

            ; Reset HW CRC0 value to 0xFFFFFFFF (config/poly already loaded at boot)
            li     r1, 0xFFFF
            out    r1, CRC0_VAL_LO
            out    r1, CRC0_VAL_HI

            li     r6, STAGE_BASE
            ldi    r4, PKT_WORDS             ; Unconditionally feed ALL 24 words (48 bytes)
        ct_crc_loop:
            ld     r2, [r6 + 0]
            out    r2, CRC0_FEED             ; Feed low byte (takes exact 8 clks)
            shri   r2, 8                     ; 4 clks
            nop                              ; 4 clks (>= 8 clks before next FEED, no polling!)
            out    r2, CRC0_FEED             ; Feed high byte (takes exact 8 clks)
            addi   r6, r6, 1                 ; 4 clks
            addi   r4, r4, -1                ; 4 clks
            bne    ct_crc_loop               ; 4 clks (total >= 12 clks > 8 clks!)

            nop                              ; Wait for final byte 8-clock CRC shift to settle
            nop
            in     r3, CRC0_VAL_LO
            in     r2, CRC0_VAL_HI
            or     r3, r2                    ; r3 |= CRC32_HI | CRC32_LO

            ; Constant-time header magic & driver word-count check (branchless XOR-OR into r3!)
            li     r6, STAGE_BASE
            ld     r1, [r6 + 0]              ; hdr0 = magic
            li     r2, MAGIC_WORD
            xor    r1, r2
            or     r3, r1
            ld     r1, [r6 + 1]              ; hdr1 = (t1_div << 8) | n_words
            andi   r1, 0xFF
            ldi    r2, DRV_WORDS
            xor    r1, r2
            or     r3, r1                    ; r3 == 0 iff CRC-32 == 0 AND magic & len exact!

            in     r1, TMR_LO                ; t_chk_end (IDENTICAL cycle count for valid & ALL tampers!)
            st     r1, [r7 + 1]
            st     r3, [r7 + 3]              ; save syndrome

            cmpi   r3, 0                     ; Note: cmpi compares 16-bit r3 - 0 -> fz=1 iff r3==0!
            bne    refuse_driver

            ; =================================================================
            ; Phase 3A: VALID DRIVER -> Copy VLIW into Thread 1 IMEM & Launch!
            ; =================================================================
            li     r5, STAGE_BASE
            addi   r5, r5, 2                 ; source = STAGE_BASE + 2 (20 x 16-bit VLIW words)
            li     r6, T1_CODE_BASE          ; dest   = 0x4100 (Thread 1 Code SRAM!)
            ldi    r4, DRV_U16_CNT           ; 20 half-words = 10 x 32-bit VLIW insns
        copy_imem:
            ld     r1, [r5 + 0]
            st     r1, [r6 + 0]
            addi   r5, r5, 1
            addi   r6, r6, 1
            addi   r4, r4, -1
            bne    copy_imem

            ; Configure Thread 1 CSRs from CRC-checked driver header & route pins uio[1]=MOSI, uio[2]=SCLK, uio[3]=MISO
            li     r5, STAGE_BASE
            ld     r1, [r5 + 1]
            shri   r1, 8                     ; t1_div from CRC-checked header
            out    r1, T1_DIV
            ldi    r1, 0                     ; start PC = 0
            out    r1, T1_PC_CFG
            li     r1, 0x00FF                ; 16-bit TX (15), 16-bit RX (15), MSB-first
            out    r1, T1_SHIFT
            li     r1, 0x0300                ; init_oe=0x3 (lanes 0,1), init_out=0x0, push-pull
            out    r1, T1_LANECFG
            ldi    r1, 3                     ; lane 2 input = uio[3] (MISO)
            out    r1, T1_LANEIN1
            ldi    r1, 0x14                  ; PINSEL[1] = en=1, tid=1, lane=0 (MOSI)
            out    r1, PINSEL_1
            ldi    r1, 0x15                  ; PINSEL[2] = en=1, tid=1, lane=1 (SCLK)
            out    r1, PINSEL_2

            ; Push challenge word and launch newly booted Thread 1 driver!
            li     r1, CHALLENGE_TX
            out    r1, T1_TXDATA
            ldi    r1, 0x02                  ; g_start[1] = 1
            out    r1, G_CTRL

            ; Wait for Thread 1 to complete custom protocol handshake with peripheral
        wait_t1_done:
            in     r1, T1_CTRL
            andi   r1, 0x01                  ; bit 0 = t_running[1]
            bne    wait_t1_done

            in     r2, T1_RXDATA             ; Pop 16-bit custom peripheral reply
            st     r2, [r7 + 2]              ; [0x182] = peripheral reply
            li     r1, STATUS_OK
            st     r1, [r7 + 4]              ; [0x184] = 0xB007 (driver booted & protocol OK)
            out    r2, MB_DATA
            ldi    r1, 0x01
            out    r1, HOST_IRQ
            halt

            ; =================================================================
            ; Phase 3B: CONSTANT-TIME REFUSAL (Never Touches Thread 1 IMEM/CSRs!)
            ; =================================================================
        refuse_driver:
            in     r1, TMR_LO                ; t_refuse_end (EXACT same cycle for EVERY tampered bit!)
            st     r1, [r7 + 2]
            li     r1, STATUS_REFUSED
            st     r1, [r7 + 4]              ; [0x184] = 0xE5EC (security refusal)
            ldi    r1, 0x01
            out    r1, HOST_IRQ
            halt
        """,
        consts={
            "STAGE_BASE": 0x120,
            "STAT_BASE": 0x180,
            "PKT_WORDS": D1_PKT_WORDS,
            "DRV_WORDS": D1_DRIVER_WORDS,
            "DRV_U16_CNT": D1_DRIVER_WORDS * 2,
            "MAGIC_WORD": D1_MAGIC_WORD,
            "T1_CODE_BASE": D.code_addr_lo(1, 0),
            "CHALLENGE_TX": D1_CHALLENGE_TX,
            "STATUS_OK": D1_STATUS_OK,
            "STATUS_REFUSED": D1_STATUS_REFUSED,
            "T0_CTRL": D.T_CTRL,
            "T0_RXDATA": D.T_RXDATA,
            "T1_CTRL": (1 << 5) + D.T_CTRL,
            "T1_PC_CFG": (1 << 5) + D.T_PC_CFG,
            "T1_DIV": (1 << 5) + D.T_DIV,
            "T1_SHIFT": (1 << 5) + D.T_SHIFT,
            "T1_LANECFG": (1 << 5) + D.T_LANECFG,
            "T1_LANEIN1": (1 << 5) + D.T_LANEIN1,
            "T1_TXDATA": (1 << 5) + D.T_TXDATA,
            "T1_RXDATA": (1 << 5) + D.T_RXDATA,
            "G_CTRL": D.G_CTRL,
            "PINSEL_1": D.PINSEL_BASE + 1,
            "PINSEL_2": D.PINSEL_BASE + 2,
            "CRC0_VAL_LO": D.CRC0_BASE + 5,
            "CRC0_VAL_HI": D.CRC0_BASE + 6,
            "CRC0_FEED": D.CRC0_BASE + 7,
            "MB_DATA": D.MB_DATA,
            "HOST_IRQ": D.HOST_IRQ,
            "TMR_LO": D.TMR_LO,
        },
    )
    return t0, be_words


# =============================================================================
# Demo 2: Two-LED Optical Phone-Screen Programmer ("Optical Boot")
# =============================================================================
D2_OPT_WORDS = 4          # 4 x 32-bit VLIW optical-boot ACK beacon instructions
D2_FRAME_BYTES = 2 + 2 + 4 * D2_OPT_WORDS + 2  # 22 bytes = 176 optical flashes
D2_SYNC_WORD = 0x55A5
D2_ACK_PATTERN = 0xA55A
D2_ACK_DIV = 7            # 32 clks/bit on uio[2] optical ACK pin
D2_SENTINEL = 0xCAFE
D2_STATUS_OK = 0x0B07
D2_STATUS_CRC_ERR = 0xBAD1
D2_STATUS_TIMEOUT = 0xBAD2


def build_demo2_optical_payload() -> Tuple[V02Asm, List[int]]:
    """Build the 4-instruction VLIW optical-boot ACK beacon flashed via phone screen."""
    # Emits start=1, 16 bits of 0xA55A (MSB-first), stop=0 on uio[2] (T1 lane 0)
    bcn = V02Asm()
    bcn.insn(tx="PULL", oe="L0_DRV")
    bcn.rpt(1, 16, tx="C1")      # Start pulse (1 bit), then 16 data bits via TSR
    bcn.insn(tx="TSR")
    bcn.halt(tx="C0")            # Stop/idle = 0 and halt
    words32 = bcn.assemble()
    assert len(words32) == D2_OPT_WORDS
    return bcn, words32


def build_demo2_optical_frame(glitch_byte: Optional[int] = None, glitch_bit: Optional[int] = None) -> List[int]:
    """Build 22-byte optical boot frame: [0x55, 0xA5, n_words, flags, VLIW(16B), CRC16(2B)]."""
    _, words32 = build_demo2_optical_payload()
    frame: List[int] = [
        (D2_SYNC_WORD >> 8) & 0xFF,  # 0x55
        D2_SYNC_WORD & 0xFF,         # 0xA5
        D2_OPT_WORDS & 0xFF,         # 4
        0x01,                        # optical boot flag
    ]
    for w in words32:
        lo16 = w & 0xFFFF
        hi16 = (w >> 16) & 0xFFFF
        frame.extend([lo16 & 0xFF, (lo16 >> 8) & 0xFF, hi16 & 0xFF, (hi16 >> 8) & 0xFF])
    crc16 = crc16_ccitt_raw(frame)
    frame.extend([(crc16 >> 8) & 0xFF, crc16 & 0xFF])
    assert len(frame) == D2_FRAME_BYTES
    assert crc16_ccitt_raw(frame) == 0
    if glitch_byte is not None and glitch_bit is not None:
        frame[glitch_byte] ^= (1 << glitch_bit)
        assert crc16_ccitt_raw(frame) != 0
    return frame


def build_demo2_boot_firmware() -> Tuple[V02Asm, List[int]]:
    """Build T0 dual-edge Optical Receiver (w/ LIVE HW CRC0 tap) + BE Optical Bootloader."""
    # Thread 0: Dual-edge Clock-LED (lane 1 = uio[0]) + Data-LED (lane 0 = uio[1])
    # Every sampled bit is tapped LIVE into HW CRC0 via `crc="RX"` (0 extra cycles!).
    t0 = V02Asm()
    t0.insn(rx="CLR", crc="INIT")
    t0.label("opt_loop")
    t0.wait("PIN_1", 1, rx="SAMP_L0", crc="RX")  # Rising CLK-LED -> sample DATA-LED + tap CRC0
    t0.wait("PIN_0", 1, rx="SAMP_L0", crc="RX")  # Falling CLK-LED -> sample DATA-LED + tap CRC0
    t0.jmp("opt_loop")
    t0.assemble()

    be_words, _ = byte_assemble(
        """
            ; Start Thread 0 dual-edge Optical Receiver
            li     r7, STAT_BASE
            ldi    r1, 0x01
            out    r1, G_CTRL

            ; Receive 22 optical bytes (11 words) with bounded per-byte watchdog!
            li     r6, STAGE_BASE
            ldi    r4, FRAME_BYTES
            ldi    r5, 0                     ; byte index parity (0=even, 1=odd)
            ldi    r3, 0                     ; word accumulator
        opt_rx_byte:
            li     r2, 400                   ; bounded watchdog (~4800 clks >> 640 clks/byte)
        wait_opt_byte:
            in     r1, T0_CTRL
            andi   r1, 0x10                  ; bit 4 = rxf_empty
            beq    got_opt_byte
            addi   r2, r2, -1
            bne    wait_opt_byte
            jal    r0, opt_timeout           ; Missed Clock-LED flash -> timeout reject!

        got_opt_byte:
            in     r1, T0_RXDATA             ; 8-bit optical byte
            cmpi   r5, 0
            bne    store_hi_byte
            mov    r3, r1                    ; low byte (even)
            ldi    r5, 1
            b      next_opt_byte
        store_hi_byte:
            shli   r1, 8
            or     r3, r1
            st     r3, [r6 + 0]
            addi   r6, r6, 1
            ldi    r5, 0
        next_opt_byte:
            addi   r4, r4, -1
            bne    opt_rx_byte

            ; Stop T0 & let registered CRC_RX tap finish settling (2 nops)
            ldi    r1, 0x10
            out    r1, G_CTRL
            nop
            nop

            ; Read LIVE hardware CRC0 syndrome (computed on the fly by VLIW CRC_RX tap!)
            in     r3, CRC0_VAL_LO
            st     r3, [r7 + 1]              ; save live HW CRC0 residue

            ; Check sync header bytes [0x55, 0xA5] -> packed word0 = 0xA555
            li     r6, STAGE_BASE
            ld     r1, [r6 + 0]
            li     r2, PACKED_SYNC
            xor    r1, r2
            or     r3, r1
            cmpi   r3, 0
            bne    opt_crc_reject

            ; Valid optical frame! Copy flashed 4 x 32-bit VLIW beacon into Thread 1 IMEM!
            li     r5, STAGE_BASE
            addi   r5, r5, 2                 ; payload starts at word 2 (byte 4)
            li     r6, T1_CODE_BASE
            ldi    r4, OPT_U16_CNT           ; 8 half-words
        opt_copy:
            ld     r1, [r5 + 0]
            st     r1, [r6 + 0]
            addi   r5, r5, 1
            addi   r6, r6, 1
            addi   r4, r4, -1
            bne    opt_copy

            ; Configure Thread 1 & route uio[2] = T1 lane 0 optical ACK beacon pin
            ldi    r1, ACK_DIV
            out    r1, T1_DIV
            ldi    r1, 0
            out    r1, T1_PC_CFG
            li     r1, 0x000F                ; 16-bit TX, MSB-first
            out    r1, T1_SHIFT
            li     r1, 0x0100                ; init_oe=1 (lane 0), init_out=0
            out    r1, T1_LANECFG
            ldi    r1, 0x14                  ; PINSEL[2] = en=1, tid=1, lane=0
            out    r1, PINSEL_2

            li     r1, ACK_PATTERN
            out    r1, T1_TXDATA
            ldi    r1, 0x02                  ; Launch optically-flashed Thread 1!
            out    r1, G_CTRL

        wait_ack_done:
            in     r1, T1_CTRL
            andi   r1, 0x01
            bne    wait_ack_done

            li     r1, STATUS_OK
            st     r1, [r7 + 0]
            ldi    r1, 0x01
            out    r1, HOST_IRQ
            halt

        opt_crc_reject:
            li     r1, STATUS_CRC_ERR
            st     r1, [r7 + 0]
            ldi    r1, 0x01
            out    r1, HOST_IRQ
            halt

        opt_timeout:
            ldi    r1, 0x10
            out    r1, G_CTRL
            li     r1, STATUS_TIMEOUT
            st     r1, [r7 + 0]
            ldi    r1, 0x01
            out    r1, HOST_IRQ
            halt
        """,
        consts={
            "STAGE_BASE": 0x120,
            "STAT_BASE": 0x180,
            "FRAME_BYTES": D2_FRAME_BYTES,
            "PACKED_SYNC": ((D2_SYNC_WORD & 0xFF) << 8) | ((D2_SYNC_WORD >> 8) & 0xFF),
            "OPT_U16_CNT": D2_OPT_WORDS * 2,
            "T1_CODE_BASE": D.code_addr_lo(1, 0),
            "ACK_DIV": D2_ACK_DIV,
            "ACK_PATTERN": D2_ACK_PATTERN,
            "STATUS_OK": D2_STATUS_OK,
            "STATUS_CRC_ERR": D2_STATUS_CRC_ERR,
            "STATUS_TIMEOUT": D2_STATUS_TIMEOUT,
            "T0_CTRL": D.T_CTRL,
            "T0_RXDATA": D.T_RXDATA,
            "T1_CTRL": (1 << 5) + D.T_CTRL,
            "T1_PC_CFG": (1 << 5) + D.T_PC_CFG,
            "T1_DIV": (1 << 5) + D.T_DIV,
            "T1_SHIFT": (1 << 5) + D.T_SHIFT,
            "T1_LANECFG": (1 << 5) + D.T_LANECFG,
            "T1_TXDATA": (1 << 5) + D.T_TXDATA,
            "G_CTRL": D.G_CTRL,
            "PINSEL_2": D.PINSEL_BASE + 2,
            "CRC0_VAL_LO": D.CRC0_BASE + 5,
            "HOST_IRQ": D.HOST_IRQ,
        },
    )
    return t0, be_words


# =============================================================================
# Demo 3: Single-Pin Acoustic Telemetry Transmitter (8-FSK + 0.6 s Room Echo)
# =============================================================================
D3_MESSAGE = "BRAAVOS-OK"
D3_FS_AUDIO = 240_000           # 240 kHz audio sample rate (250:1 decimation from 60 MHz)
D3_DECIM = SYS_CLK_HZ // D3_FS_AUDIO  # 250 clocks per audio sample
D3_SYM_SAMPLES = 40             # 40 audio samples = 10,000 clocks = 0.1667 ms per symbol
D3_SYM_CLKS = D3_SYM_SAMPLES * D3_DECIM  # 10,000 clocks/symbol
# 8 orthogonal ultrasonic/acoustic frequencies: 24..66 kHz (6 kHz spacing, f_max < 3*f_min -> 0 harmonic overlap!)
D3_TONE_FREQS_HZ = [24_000, 30_000, 36_000, 42_000, 48_000, 54_000, 60_000, 66_000]
# For 4-slot wheel [0,1,2,3]: f = 7,500,000 / (DIV + 1); cycles = f * 10000 / 60e6 = 4..11; toggles_rpt = 2*cycles - 1
D3_TONE_DIVS = [round(7_500_000 / f) - 1 for f in D3_TONE_FREQS_HZ]
D3_TONE_RPTS = [2 * (4 + i) - 1 for i in range(8)]  # 7, 9, 11, 13, 15, 17, 19, 21
D3_SYNC_SYMS = [0, 7]  # Low-High chirp preamble (24 kHz -> 66 kHz)
D3_STATUS_OK = 0xA0D1


def encode_demo3_symbols(msg: str) -> Tuple[List[int], int]:
    """Encode ASCII message + CRC-8 into 2 sync + 30 octal 8-FSK symbols (32 total)."""
    raw = list(msg.encode("ascii"))
    c8 = crc8_smbus_raw(raw)
    pkt = raw + [c8]  # 11 bytes = 88 bits -> pad 2 zero bits -> 90 bits = 30 octal symbols
    bits: List[int] = []
    for b in pkt:
        for i in range(7, -1, -1):
            bits.append((b >> i) & 1)
    bits.extend([0, 0])
    syms = list(D3_SYNC_SYMS)
    for idx in range(0, len(bits), 3):
        syms.append((bits[idx] << 2) | (bits[idx + 1] << 1) | bits[idx + 2])
    assert len(syms) == 32
    return syms, c8


def build_demo3_acoustic_firmware(corrupt_sym_idx: Optional[int] = None) -> Tuple[V02Asm, List[int], Dict[str, int]]:
    """Build 3-instruction VLIW FLOW_RPT Tone Synthesizer + BE Acoustic Telemetry Encoder."""
    # Thread 0: 3-instruction zero-overhead square-wave tone generator on uio[0]
    t0 = V02Asm()
    t0.rpt(1, 0, tx="TOG")     # Toggle 1 (0->1) immediately, repeat next insn X times
    t0.insn(tx="TOG")          # Toggles 2..(X+1) spaced by exact (T0_DIV+1)*4 clks
    t0.halt(tx="C0")           # End final low half-cycle cleanly and halt
    t0.assemble()

    msg_bytes = list(D3_MESSAGE.encode("ascii"))
    assert len(msg_bytes) == 10
    # Pack 10 ASCII bytes into 5 x 16-bit words in SRAM #3
    msg_words = [msg_bytes[i] | (msg_bytes[i + 1] << 8) for i in range(0, 10, 2)]

    # Byte Engine computes CRC-8 in HW CRC0, packs 88+2 bits into 30 octal symbols on-chip,
    # prepends sync [0, 7], and drives Thread 0 for all 32 tones with 0 Host SPI!
    corrupt_flag = 1 if corrupt_sym_idx is not None else 0
    corrupt_pos = corrupt_sym_idx if corrupt_sym_idx is not None else 99
    # Out-of-band / wrong tone divider for negative control (e.g., 33 kHz detuned halfway between 30 & 36 kHz,
    # OR swapped tone symbol — let's inject a wrong tone symbol + detuned frequency so BOTH SNR and CRC fail!)
    corrupt_div = round(7_500_000 / 48_000) - 1  # Wrong symbol tone (48 kHz instead of expected)
    corrupt_rpt = 15

    be_words, _ = byte_assemble(
        """
            ; Phase 1: Compute CRC-8 of 10-byte ASCII message in HW CRC0!
            ldi    r1, 0
            out    r1, CRC0_VAL_LO
            li     r6, MSG_BASE
            ldi    r4, 5                     ; 5 words = 10 ASCII bytes
        crc8_loop:
            ld     r2, [r6 + 0]
            out    r2, CRC0_FEED             ; feed low byte
            shri   r2, 8
            nop
            out    r2, CRC0_FEED             ; feed high byte
            addi   r6, r6, 1
            addi   r4, r4, -1
            bne    crc8_loop
            nop
            nop
            in     r3, CRC0_VAL_LO
            andi   r3, 0xFF
            li     r6, MSG_BASE
            st     r3, [r6 + 5]              ; store CRC-8 as byte 10 (word 5 lo, hi=0x00)
            li     r7, STAT_BASE
            st     r3, [r7 + 1]              ; save on-chip CRC-8 to telemetry

            ; Phase 2: Emit 2-tone sync chirp [0, 7] via subroutine emit_tone(r1=sym)
            ldi    r1, 0
            call   emit_tone
            ldi    r1, 7
            call   emit_tone

            ; Phase 3: Stream all 30 octal (3-bit) symbols MSB-first from 11-byte packet (88+2 bits)!
            ; Maintain bit buffer in r4 (bits remaining in r5), byte pointer in r6 (0..11)
            ldi    r4, 0                     ; bit reservoir (MSB-aligned in low r5 bits)
            ldi    r5, 0                     ; bit count in reservoir
            ldi    r6, 0                     ; byte index 0..11
            li     r2, STAT_BASE
            st     r0, [r2 + 2]              ; [STAT+2] = emitted payload symbol counter (0..29)

        sym_loop:
            ; Ensure reservoir has >= 3 bits by loading next packet byte if r5 < 3
            cmpi   r5, 3
            bcc    have_3bits                ; r5 >= 3 -> extract 3 bits!
            ; Load byte r6 from MSG_BASE + (r6 >> 1)
            mov    r1, r6
            shri   r1, 1
            li     r2, MSG_BASE
            add    r2, r1
            ld     r1, [r2 + 0]
            mov    r2, r6
            andi   r2, 1
            beq    byte_lo
            shri   r1, 8
        byte_lo:
            andi   r1, 0xFF
            shli   r4, 8
            or     r4, r1
            addi   r5, r5, 8
            addi   r6, r6, 1

        have_3bits:
            ; Extract top 3 bits: shift = r5 - 3
            addi   r5, r5, -3
            mov    r1, r4
            shr    r1, r5
            andi   r1, 0x07                  ; 3-bit octal symbol in r1!

            ; Save r4, r5, r6 to scratch SRAM before calling emit_tone
            li     r2, SCRATCH_BASE
            st     r4, [r2 + 0]
            st     r5, [r2 + 1]
            st     r6, [r2 + 2]

            ; Optional planted negative control: corrupt tone at CORRUPT_POS
            li     r2, STAT_BASE
            ld     r3, [r2 + 2]              ; current payload sym idx
            ldi    r4, CORRUPT_FLAG
            cmpi   r4, 0
            beq    do_normal_tone
            cmpi   r3, CORRUPT_POS
            bne    do_normal_tone
            ; Emit wrong tone (sym ^ 5) to plant real RTL frequency fault!
            ldi    r4, 5
            xor    r1, r4
        do_normal_tone:
            call   emit_tone

            ; Restore r4, r5, r6 and increment symbol counter
            li     r2, SCRATCH_BASE
            ld     r4, [r2 + 0]
            ld     r5, [r2 + 1]
            ld     r6, [r2 + 2]

            li     r2, STAT_BASE
            ld     r3, [r2 + 2]
            addi   r3, r3, 1
            st     r3, [r2 + 2]
            cmpi   r3, 30                    ; 30 octal payload symbols
            bcs    sym_loop

            ; Done! Record completion magic & assert HOST_IRQ
            li     r7, STAT_BASE
            li     r1, STATUS_OK
            st     r1, [r7 + 0]
            ldi    r1, 0x01
            out    r1, HOST_IRQ
            halt

            ; Subroutine emit_tone(r1 = symbol 0..7): programs T0_DIV & T0_XREG, kicks T0, waits halt
        emit_tone:
            li     r2, DIV_TBL
            add    r2, r1
            ld     r3, [r2 + 0]
            out    r3, T0_DIV
            li     r2, RPT_TBL
            add    r2, r1
            ld     r3, [r2 + 0]
            out    r3, T0_XREG
            ldi    r3, 0x01
            out    r3, G_CTRL                ; Kick Thread 0 FLOW_RPT tone burst!
        wait_tone:
            in     r3, T0_CTRL
            andi   r3, 0x01
            bne    wait_tone
            ret
        """,
        consts={
            "MSG_BASE": 0x100,
            "DIV_TBL": 0x110,
            "RPT_TBL": 0x118,
            "SCRATCH_BASE": 0x120,
            "STAT_BASE": 0x180,
            "CORRUPT_FLAG": corrupt_flag,
            "CORRUPT_POS": corrupt_pos,
            "STATUS_OK": D3_STATUS_OK,
            "T0_CTRL": D.T_CTRL,
            "T0_DIV": D.T_DIV,
            "T0_XREG": D.T_XREG,
            "G_CTRL": D.G_CTRL,
            "CRC0_VAL_LO": D.CRC0_BASE + 5,
            "CRC0_FEED": D.CRC0_BASE + 7,
            "HOST_IRQ": D.HOST_IRQ,
        },
    )
    meta = {
        "msg_base": 0x100,
        "msg_words": msg_words,
        "div_tbl": 0x110,
        "rpt_tbl": 0x118,
    }
    return t0, be_words, meta


def decimate_pin_to_audio(pin_samples: Sequence[int], decim: int = D3_DECIM) -> List[float]:
    """Convert 60 MHz digital pin trace (0/1) to bipolar AC audio signal at fs=240 kHz."""
    n_out = len(pin_samples) // decim
    audio: List[float] = []
    inv_d = 2.0 / decim
    for i in range(n_out):
        base = i * decim
        s = sum(pin_samples[base : base + decim])
        # Map [0, 1] -> [-1.0, +1.0] (piezo AC-coupled drive)
        audio.append(s * inv_d - 1.0)
    return audio


def build_room_impulse_response_600ms(fs: int = D3_FS_AUDIO) -> List[Tuple[int, float]]:
    """Build deterministic 64-tap reverberant Room Impulse Response spanning 0.000 s to 0.600 s.

    Returns sparse list of (sample_delay, tap_gain) pairs:
      - Direct path at t=0.000 s (gain +1.0)
      - 8 early discrete wall/desk/ceiling reflections (0.18 ms .. 4.8 ms) creating real multi-symbol ISI
      - 55 diffuse late-reverb taps from 6 ms out to exact 0.600 s (RT60 = 0.6 s exponential decay)
    """
    taps: List[Tuple[int, float]] = [(0, 1.0)]
    early_ms = [
        (0.18, 0.34),
        (0.37, -0.27),
        (0.69, 0.22),
        (1.12, -0.18),
        (1.75, 0.14),
        (2.55, -0.11),
        (3.60, 0.09),
        (4.80, -0.07),
    ]
    for ms, g in early_ms:
        taps.append((int(round(ms * 1e-3 * fs)), g))

    rng = random.Random(20260314)
    # 55 diffuse late taps reaching exact 0.600 s
    for k in range(55):
        if k == 54:
            t_sec = 0.600  # Exact 0.6 s tail anchor
        else:
            t_sec = 0.006 + (0.590 * (k / 54.0) ** 1.35) + rng.uniform(-0.0005, 0.0005)
            t_sec = max(0.006, min(0.599, t_sec))
        # RT60 = 0.6 s -> -60 dB at t = 0.6 s (exp(-6.9078 * t / 0.6))
        amp = 0.16 * math.exp(-6.907755 * t_sec / 0.6)
        sign = 1.0 if (k % 2 == 0) else -1.0
        taps.append((int(round(t_sec * fs)), sign * amp))
    taps.sort(key=lambda x: x[0])
    return taps


def convolve_sparse_rir(audio: Sequence[float], taps: Sequence[Tuple[int, float]]) -> List[float]:
    """Convolve audio waveform with sparse multi-tap Room Impulse Response (full tail)."""
    n_in = len(audio)
    max_d = max(d for d, _ in taps)
    out = [0.0] * (n_in + max_d)
    for d, g in taps:
        for i in range(n_in):
            out[i + d] += g * audio[i]
    return out


def goertzel_power(window: Sequence[float], freq_hz: float, fs: float) -> float:
    """Standard Goertzel single-bin DFT power estimator."""
    n = len(window)
    omega = 2.0 * math.pi * freq_hz / fs
    coeff = 2.0 * math.cos(omega)
    s_prev = 0.0
    s_prev2 = 0.0
    for x in window:
        s = x + coeff * s_prev - s_prev2
        s_prev2 = s_prev
        s_prev = s
    power = s_prev2 * s_prev2 + s_prev * s_prev - coeff * s_prev * s_prev2
    return max(0.0, power) / (n * n)


def decode_acoustic_8fsk_goertzel(audio: Sequence[float], fs: int = D3_FS_AUDIO) -> Dict[str, Any]:
    """Completely independent Goertzel FFT 8-FSK acoustic decoder with chirp sync, early-late tracking & CRC-8."""
    wlen = D3_SYM_SAMPLES
    # Step 1: Detect packet onset via sliding Goertzel energy on sync chirp [0 (24 kHz), 7 (66 kHz)]
    search_hi = min(len(audio) - 32 * wlen, 500)
    best_start = 0
    best_score = -1.0
    for s0 in range(0, max(1, search_hi)):
        p0 = goertzel_power(audio[s0 : s0 + wlen], D3_TONE_FREQS_HZ[0], fs)
        p7 = goertzel_power(audio[s0 + wlen : s0 + 2 * wlen], D3_TONE_FREQS_HZ[7], fs)
        score = math.sqrt(p0 * p7)
        if score > best_score:
            best_score = score
            best_start = s0

    # Step 2: Decode all 32 symbols with nominal stride (10280 clks = 41.12 samples) + early-late tracking
    nom_stride = 10280.0 / D3_DECIM
    decoded_syms: List[int] = []
    snr_margins_db: List[float] = []
    cur_pos = float(best_start)
    for k in range(32):
        best_win = None
        offsets = (0,) if k == 0 else (-2, -1, 0, 1, 2)
        for delta in offsets:
            pos = int(round(cur_pos)) + delta
            if pos < 0 or pos + wlen > len(audio):
                continue
            win = audio[pos : pos + wlen]
            powers = [goertzel_power(win, f, fs) for f in D3_TONE_FREQS_HZ]
            ranked = sorted(enumerate(powers), key=lambda kv: kv[1], reverse=True)
            purity = ranked[0][1] / max(ranked[1][1], 1e-12)
            if best_win is None or purity > best_win[0]:
                best_win = (purity, pos, ranked[0][0], ranked[0][1], ranked[1][1])
        assert best_win is not None, f"Audio buffer exhausted at symbol {k}"
        _, chosen_pos, top_sym, top_p, sec_p = best_win
        margin_db = 10.0 * math.log10(max(top_p, 1e-12) / max(sec_p, 1e-12))
        decoded_syms.append(top_sym)
        snr_margins_db.append(margin_db)
        cur_pos = chosen_pos + nom_stride

    sync_ok = (decoded_syms[:2] == D3_SYNC_SYMS)
    # Unpack 30 octal symbols -> 90 bits -> 11 bytes (10 ASCII + 1 CRC-8)
    bits: List[int] = []
    for s in decoded_syms[2:]:
        bits.extend([(s >> 2) & 1, (s >> 1) & 1, s & 1])
    raw_bytes: List[int] = []
    for b_idx in range(11):
        val = 0
        for j in range(8):
            val = (val << 1) | bits[b_idx * 8 + j]
        raw_bytes.append(val)
    payload_bytes = raw_bytes[:10]
    rx_crc8 = raw_bytes[10]
    calc_crc8 = crc8_smbus_raw(payload_bytes)
    crc_ok = (rx_crc8 == calc_crc8)
    try:
        decoded_text = bytes(payload_bytes).decode("ascii")
    except UnicodeDecodeError:
        decoded_text = repr(bytes(payload_bytes))

    return {
        "sync_start_sample": best_start,
        "sync_ok": sync_ok,
        "decoded_symbols": decoded_syms,
        "decoded_text": decoded_text,
        "rx_crc8_hex": f"0x{rx_crc8:02X}",
        "calc_crc8_hex": f"0x{calc_crc8:02X}",
        "crc_ok": crc_ok,
        "min_symbol_margin_db": round(min(snr_margins_db), 2),
        "mean_symbol_margin_db": round(sum(snr_margins_db) / len(snr_margins_db), 2),
        "accepted": bool(sync_ok and crc_ok),
    }


# =============================================================================
# Demo 4: 8b/10b Running-Disparity SerDes TX + RX (K28.5 Comma & RD Checks)
# =============================================================================
# Standard IEEE 802.3z Widmer-Franaszek 5b/6b (32 entries) and 3b/4b (8 entries)
# RD- canonical bit order abcdei (6b) and fghj (4b), transmitted MSB-first.
TBL_5B6B_RDN = [
    0b100111, 0b011101, 0b101101, 0b110001, 0b110101, 0b101001, 0b011001, 0b111000,
    0b111001, 0b100101, 0b010101, 0b110100, 0b001101, 0b101100, 0b011100, 0b010111,
    0b011011, 0b100011, 0b010011, 0b110010, 0b001011, 0b101010, 0b011010, 0b111010,
    0b110011, 0b100110, 0b010110, 0b110110, 0b001110, 0b101110, 0b011110, 0b101011,
]
TBL_3B4B_RDN = [
    0b1011, 0b1001, 0b0101, 0b1100, 0b1101, 0b1010, 0b0110, 0b1110,
]
K28_5_RDN = 0b0011111010  # 0x0FA (RD- -> RD+)
K28_5_RDP = 0b1100000101  # 0x305 (RD+ -> RD-)

# 8-byte showcase payload exercising ASCII + D07.0 neutral-flip + D17.7 & D11.7 alt-7 rules!
D4_PAYLOAD = [0x42, 0x52, 0x56, 0x38, 0x07, 0xF1, 0xEB, 0xA5]  # b"BRV8\x07\xF1\xEB\xA5"
D4_BIT_CLKS = 32          # 32 clocks/bit (1.875 Mbps) -> DPLL0 step = 65536/32 = 2048
D4_TX_DIV = 7             # 8 slots * 4 clks = 32 clks/bit
D4_NUM_SYMS = 11          # [K28.5, K28.5, D0..D7, K28.5] = 11 x 10b symbols
D4_STATUS_OK = 0x8B10
D4_STATUS_ERR = 0xE810


def _disp(val: int, nbits: int) -> int:
    return 2 * bin(val).count("1") - nbits


def pack_8b10b_sram_luts() -> Tuple[List[int], List[int]]:
    """Pack compact 32-word 5b/6b and 8-word 3b/4b LUTs for SRAM #3."""
    lut56: List[int] = []
    for x, c6 in enumerate(TBL_5B6B_RDN):
        flips = 1 if _disp(c6, 6) != 0 else 0
        inv_rdp = 1 if (flips or x == 7) else 0
        lut56.append((flips << 7) | (inv_rdp << 6) | c6)
    lut34: List[int] = []
    for y, c4 in enumerate(TBL_3B4B_RDN):
        flips = 1 if _disp(c4, 4) != 0 else 0
        inv_rdp = 1 if (flips or y == 3) else 0
        lut34.append((flips << 5) | (inv_rdp << 4) | c4)
    return lut56, lut34


def ref_encode_8b10b_byte(byte: int, rd: int) -> Tuple[int, int]:
    """Reference IEEE 802.3z 8b/10b byte encoder (rd in {-1, +1})."""
    x = byte & 0x1F
    y = (byte >> 5) & 0x07
    c6 = TBL_5B6B_RDN[x]
    d6 = _disp(c6, 6)
    if rd > 0 and (d6 != 0 or x == 7):
        c6 = (~c6) & 0x3F
        d6 = -d6
    rd_mid = rd + d6
    assert rd_mid in (-1, 1)
    use_a7 = (y == 7) and ((rd_mid < 0 and x in (17, 18, 20)) or (rd_mid > 0 and x in (11, 13, 14)))
    c4 = 0b0111 if use_a7 else TBL_3B4B_RDN[y]
    d4 = _disp(c4, 4)
    if rd_mid > 0 and (d4 != 0 or y == 3):
        c4 = (~c4) & 0x0F
        d4 = -d4
    rd_out = rd_mid + d4
    assert rd_out in (-1, 1)
    return (c6 << 4) | c4, rd_out


def ref_encode_8b10b_packet(payload: Sequence[int]) -> List[Tuple[str, int, int, int]]:
    """Return expected [(label, sym10, rd_in, rd_out), ...] for [K28.5, K28.5, payload..., K28.5]."""
    out: List[Tuple[str, int, int, int]] = []
    rd = -1
    for tag in ("K28.5_0", "K28.5_1"):
        sym = K28_5_RDN if rd < 0 else K28_5_RDP
        rd_next = -rd
        out.append((tag, sym, rd, rd_next))
        rd = rd_next
    for idx, b in enumerate(payload):
        sym, rd_next = ref_encode_8b10b_byte(b, rd)
        out.append((f"D[{idx}]=0x{b:02X}", sym, rd, rd_next))
        rd = rd_next
    sym = K28_5_RDN if rd < 0 else K28_5_RDP
    out.append(("K28.5_END", sym, rd, -rd))
    return out


def independent_decode_8b10b_wire(bits: Sequence[int], expect_n_data: int = len(D4_PAYLOAD)) -> Dict[str, Any]:
    """Completely independent IEEE 8b/10b wire decoder with K28.5 alignment, max-run, and strict RD checks."""
    bit_str = "".join("1" if b else "0" for b in bits)
    k_rdn_s = f"{K28_5_RDN:010b}"
    k_rdp_s = f"{K28_5_RDP:010b}"
    idx_n = bit_str.find(k_rdn_s)
    idx_p = bit_str.find(k_rdp_s)
    candidates = [i for i in (idx_n, idx_p) if i >= 0]
    if not candidates:
        return {"comma_found": False, "valid": False, "error": "K28.5 comma not found on wire"}
    comma_pos = min(candidates)
    first_sym_str = bit_str[comma_pos : comma_pos + 10]
    rd = -1 if first_sym_str == k_rdn_s else 1

    # Build strict (sym10, rd_in) -> (byte, rd_out) table
    valid_data: Dict[Tuple[int, int], Tuple[int, int]] = {}
    any_valid_code: Dict[int, int] = {}
    for b in range(256):
        for r in (-1, 1):
            s10, r2 = ref_encode_8b10b_byte(b, r)
            valid_data[(s10, r)] = (b, r2)
            any_valid_code[s10] = b

    # Measure max run length strictly over the 8b/10b packet portion (all 11 symbols = 110 bits)
    pkt_bits = bit_str[comma_pos : comma_pos + D4_NUM_SYMS * 10]
    max_run = 1 if pkt_bits else 0
    cur_run = 1
    for i in range(1, len(pkt_bits)):
        if pkt_bits[i] == pkt_bits[i - 1]:
            cur_run += 1
            if cur_run > max_run:
                max_run = cur_run
        else:
            cur_run = 1

    symbols_report: List[Dict[str, Any]] = []
    decoded_bytes: List[int] = []
    rd_errors = 0
    code_errors = 0
    first_error: Optional[str] = None

    for s_idx in range(D4_NUM_SYMS):
        seg = pkt_bits[s_idx * 10 : (s_idx + 1) * 10]
        if len(seg) < 10:
            code_errors += 1
            first_error = first_error or f"truncated symbol {s_idx}"
            break
        sym10 = int(seg, 2)
        d_sym = _disp(sym10, 10)
        if sym10 == K28_5_RDN:
            if rd != -1:
                rd_errors += 1
                first_error = first_error or f"sym{s_idx}: K28.5(RD-) received in RD+"
            rd_next = 1
            symbols_report.append({"idx": s_idx, "sym10": seg, "kind": "K28.5", "rd_in": rd, "rd_out": rd_next})
            rd = rd_next
        elif sym10 == K28_5_RDP:
            if rd != 1:
                rd_errors += 1
                first_error = first_error or f"sym{s_idx}: K28.5(RD+) received in RD-"
            rd_next = -1
            symbols_report.append({"idx": s_idx, "sym10": seg, "kind": "K28.5", "rd_in": rd, "rd_out": rd_next})
            rd = rd_next
        elif (sym10, rd) in valid_data:
            b, rd_next = valid_data[(sym10, rd)]
            decoded_bytes.append(b)
            symbols_report.append({
                "idx": s_idx, "sym10": seg, "kind": f"0x{b:02X}", "rd_in": rd, "rd_out": rd_next,
            })
            rd = rd_next
        else:
            if sym10 in any_valid_code:
                rd_errors += 1
                err_kind = f"sym{s_idx}: RD violation (valid 10b code 0b{seg} illegal for RD={rd:+d})"
            else:
                code_errors += 1
                err_kind = f"sym{s_idx}: invalid 10b code 0b{seg} (disp={d_sym:+d})"
            first_error = first_error or err_kind
            symbols_report.append({"idx": s_idx, "sym10": seg, "kind": "ERROR", "rd_in": rd, "error": err_kind})
            # Update RD tracking conservatively
            rd = 1 if (rd + d_sym) > 0 else -1

    return {
        "comma_found": True,
        "comma_bit_offset": comma_pos,
        "max_run_length": max_run,
        "decoded_bytes": decoded_bytes,
        "decoded_hex": [f"0x{b:02X}" for b in decoded_bytes],
        "rd_errors": rd_errors,
        "code_errors": code_errors,
        "first_error": first_error,
        "valid": (rd_errors == 0 and code_errors == 0 and max_run <= 5 and len(decoded_bytes) == expect_n_data),
        "symbols": symbols_report,
    }


def build_demo4_serdes_firmware() -> Tuple[V02Asm, V02Asm, List[int], Dict[str, Any]]:
    """Build T0 10-bit 8b/10b SerDes TX + T1 DPLL0 RX + BE 8b/10b Codec & K28.5 Sync Engine."""
    # Thread 0: Zero-gap 10-bit SerDes TX on uio[0] with 14-bit unaligned training preamble (bit_slip=4!)
    t0 = V02Asm()
    t0.set_y(D4_NUM_SYMS - 1)             # 11 symbols (Y=10..0)
    t0.rpt(2, 6, oe="L0_DRV")             # 12 alternating training bits (1,0,1,0,...) to lock DPLL0
    t0.insn(tx="C1")
    t0.insn(tx="C0")
    t0.insn(tx="C1")                      # 13th training bit
    t0.insn(tx="PULL")                    # 14th bit (holds '1') + pull first 10-bit symbol -> slip=4!
    t0.label("tx_sym_loop")
    t0.rpt(1, 8, tx="TSR")                # Bit 0 + set up 8 repeats
    t0.insn(tx="TSR")                     # Bits 1..8 (zero bubbles!)
    t0.jnz_y("tx_sym_loop", tx="TSR")     # Bit 9 + autopull next 10-bit word + loop (zero gap!)
    # 10 trailing idle alternating bits so DPLL0 finishes pushing the final RX byte cleanly
    t0.rpt(2, 5)
    t0.insn(tx="C0")
    t0.insn(tx="C1")
    t0.halt(tx="C1")
    t0.assemble()

    # Thread 1: Hardware DPLL0-clocked serial RX on uio[1] (2 instructions, 8-bit autopush!)
    t1 = V02Asm()
    t1.label("rx_loop")
    t1.wait_dpll(0, 0, rx="SAMP_L0")      # Sample DPLL0 recovered bit -> autopush every 8 bits!
    t1.jmp("rx_loop")
    t1.assemble()

    be_words, _ = _assemble_demo4_be()
    layout = get_demo4_sram_layout()
    assert len(be_words) <= layout["lut56_base"], (
        f"Demo 4 BE code overflow: {len(be_words)} > 0x{layout['lut56_base']:03X}"
    )
    return t0, t1, be_words, layout


def _assemble_demo4_be() -> Tuple[List[int], Dict[str, int]]:
    """Assemble Demo 4 Byte Engine with exact 3-byte bit-slice extraction for ALL bit offsets 0..7."""
    return byte_assemble(
        """
            ; =================================================================
            ; Phase 1: Pure-Firmware IEEE 8b/10b Encoder (SRAM #3 40-word LUT!)
            ; =================================================================
            li     r6, TX_BUF
            li     r1, K28_5_RDN             ; sym 0: K28.5 (RD- -> RD+)
            st     r1, [r6 + 0]
            li     r1, K28_5_RDP             ; sym 1: K28.5 (RD+ -> RD-)
            st     r1, [r6 + 1]
            addi   r6, r6, 2

            ldi    r5, 0                     ; r5 = running disparity (0 = RD-, 1 = RD+)
            ldi    r4, 0                     ; r4 = byte index 0..7
        enc_loop:
            mov    r1, r4
            shri   r1, 1
            li     r2, PAY_BASE
            add    r2, r1
            ld     r1, [r2 + 0]
            mov    r2, r4
            andi   r2, 1
            beq    enc_lo
            shri   r1, 8
        enc_lo:
            andi   r1, 0xFF

            li     r2, SCR_BASE
            st     r4, [r2 + 0]
            st     r6, [r2 + 1]
            st     r1, [r2 + 2]

            ; --- 5b/6b lookup (x = byte & 0x1F) ---
            mov    r3, r1
            andi   r3, 0x1F
            li     r2, LUT56_BASE
            add    r2, r3
            ld     r2, [r2 + 0]
            mov    r4, r2
            andi   r4, 0x3F
            cmpi   r5, 0
            beq    enc6_keep
            mov    r6, r2
            andi   r6, 0x40
            beq    enc6_keep
            ldi    r6, 0x3F
            xor    r4, r6
        enc6_keep:
            shri   r2, 7
            andi   r2, 1
            xor    r5, r2                    ; r5 = rd_mid

            ; --- 3b/4b lookup (y = byte >> 5) ---
            li     r2, SCR_BASE
            ld     r1, [r2 + 2]
            shri   r1, 5
            andi   r1, 0x07
            cmpi   r1, 7
            bne    enc4_norm
            cmpi   r5, 0
            bne    chk_a7_rdp
            cmpi   r3, 17
            beq    enc4_a7
            cmpi   r3, 18
            beq    enc4_a7
            cmpi   r3, 20
            beq    enc4_a7
            b      enc4_norm
        chk_a7_rdp:
            cmpi   r3, 11
            beq    enc4_a7
            cmpi   r3, 13
            beq    enc4_a7
            cmpi   r3, 14
            beq    enc4_a7
        enc4_norm:
            li     r2, LUT34_BASE
            add    r2, r1
            ld     r2, [r2 + 0]
            b      enc4_apply
        enc4_a7:
            ldi    r2, 0x37
        enc4_apply:
            mov    r1, r2
            andi   r1, 0x0F
            cmpi   r5, 0
            beq    enc4_keep
            mov    r6, r2
            andi   r6, 0x10
            beq    enc4_keep
            ldi    r6, 0x0F
            xor    r1, r6
        enc4_keep:
            shri   r2, 5
            andi   r2, 1
            xor    r5, r2                    ; r5 = rd_out

            shli   r4, 4
            or     r4, r1
            li     r2, SCR_BASE
            ld     r6, [r2 + 1]
            st     r4, [r6 + 0]
            addi   r6, r6, 1
            ld     r4, [r2 + 0]
            addi   r4, r4, 1
            cmpi   r4, 8
            bcs    enc_loop

            ; Append trailing K28.5 matching current RD (r5)
            li     r1, K28_5_RDN
            cmpi   r5, 0
            beq    store_end_k
            li     r1, K28_5_RDP
        store_end_k:
            st     r1, [r6 + 0]

            ; =================================================================
            ; Phase 2: Simultaneous SerDes TX (T0) + Hardware DPLL0 RX (T1)!
            ; =================================================================
            li     r4, TX_BUF
            ld     r1, [r4 + 0]
            out    r1, T0_TXDATA
            ld     r1, [r4 + 1]
            out    r1, T0_TXDATA
            ld     r1, [r4 + 2]
            out    r1, T0_TXDATA
            ld     r1, [r4 + 3]
            out    r1, T0_TXDATA
            addi   r4, r4, 4
            ldi    r5, 7
            li     r6, RX_BUF
            ldi    r3, 17                    ; capture 17 bytes = 136 bits

            ldi    r1, 0x03                  ; Start Thread 0 (TX) & Thread 1 (DPLL0 RX)!
            out    r1, G_CTRL

        xfer_loop:
            cmpi   r5, 0
            beq    chk_rx
            in     r1, T0_CTRL
            andi   r1, 0x08
            bne    chk_rx
            ld     r1, [r4 + 0]
            out    r1, T0_TXDATA
            addi   r4, r4, 1
            addi   r5, r5, -1
        chk_rx:
            cmpi   r3, 0
            beq    chk_t0_done
            in     r1, T1_CTRL
            andi   r1, 0x10
            bne    xfer_loop
            in     r1, T1_RXDATA
            andi   r1, 0xFF
            st     r1, [r6 + 0]
            addi   r6, r6, 1
            addi   r3, r3, -1
            b      xfer_loop
        chk_t0_done:
            in     r1, T0_CTRL
            andi   r1, 0x01
            bne    chk_t0_done
            ldi    r1, 0x20                  ; Stop T1 RX
            out    r1, G_CTRL

            ; =================================================================
            ; Phase 3: Bit-Level K28.5 Comma Alignment (0..31 bit slip search)
            ; =================================================================
            ldi    r4, 0
        find_comma:
            mov    r1, r4
            call   get_sym10
            li     r2, K28_5_RDN
            xor    r2, r1
            beq    comma_found_rdn
            li     r2, K28_5_RDP
            xor    r2, r1
            beq    comma_found_rdp
            addi   r4, r4, 1
            cmpi   r4, 32
            bcs    find_comma
            ldi    r1, 0xFF
            ldi    r2, 1
            jal    r0, dec_error

        comma_found_rdn:
            ldi    r5, 1
            b      comma_aligned
        comma_found_rdp:
            ldi    r5, 0

        comma_aligned:
            li     r7, STAT_BASE
            st     r4, [r7 + 1]              ; [STAT+1] = discovered K28.5 bit offset
            addi   r4, r4, 10
            mov    r1, r4
            call   get_sym10
            li     r2, K28_5_RDN
            cmpi   r5, 0
            beq    chk_k2
            li     r2, K28_5_RDP
        chk_k2:
            xor    r2, r1
            beq    k2_ok
            ldi    r1, 1
            ldi    r2, 2
            jal    r0, dec_error
        k2_ok:
            ldi    r2, 1
            xor    r5, r2
            addi   r4, r4, 10

            ; =================================================================
            ; Phase 4: Strict IEEE 8b/10b Decoder + RD Verifier
            ; =================================================================
            li     r6, DEC_OUT
            ldi    r3, 0
        dec_sym_loop:
            li     r2, SCR_BASE
            st     r3, [r2 + 0]
            st     r4, [r2 + 1]
            st     r6, [r2 + 2]

            mov    r1, r4
            call   get_sym10
            li     r2, SCR_BASE
            st     r1, [r2 + 3]

            ; --- Decode & RD-verify 6b part ---
            shri   r1, 4
            andi   r1, 0x3F
            ldi    r3, 0
        scan_6b:
            li     r2, LUT56_BASE
            add    r2, r3
            ld     r2, [r2 + 0]
            mov    r4, r2
            andi   r4, 0x3F
            cmpi   r5, 0
            beq    s6_cmp
            mov    r6, r2
            andi   r6, 0x40
            beq    s6_cmp
            ldi    r6, 0x3F
            xor    r4, r6
        s6_cmp:
            xor    r4, r1
            beq    found_6b
            addi   r3, r3, 1
            cmpi   r3, 32
            bcs    scan_6b
            li     r2, SCR_BASE
            ld     r1, [r2 + 0]
            addi   r1, r1, 2
            ldi    r2, 3
            jal    r0, dec_error

        found_6b:
            shri   r2, 7
            andi   r2, 1
            xor    r5, r2                    ; r5 = rd_mid
            li     r2, SCR_BASE
            st     r3, [r2 + 4]

            ; --- Decode & RD-verify 4b part ---
            ld     r1, [r2 + 3]
            andi   r1, 0x0F
            ldi    r6, 0
        scan_4b:
            cmpi   r6, 7
            bne    s4_norm
            cmpi   r5, 0
            bne    s4_a7_rdp
            cmpi   r3, 17
            beq    s4_a7
            cmpi   r3, 18
            beq    s4_a7
            cmpi   r3, 20
            beq    s4_a7
            b      s4_norm
        s4_a7_rdp:
            cmpi   r3, 11
            beq    s4_a7
            cmpi   r3, 13
            beq    s4_a7
            cmpi   r3, 14
            beq    s4_a7
        s4_norm:
            li     r2, LUT34_BASE
            add    r2, r6
            ld     r2, [r2 + 0]
            b      s4_apply
        s4_a7:
            ldi    r2, 0x37
        s4_apply:
            mov    r4, r2
            andi   r4, 0x0F
            cmpi   r5, 0
            beq    s4_cmp
            mov    r7, r2
            andi   r7, 0x10
            beq    s4_cmp
            ldi    r7, 0x0F
            xor    r4, r7
        s4_cmp:
            xor    r4, r1
            beq    found_4b
            addi   r6, r6, 1
            cmpi   r6, 8
            bcs    scan_4b
            li     r2, SCR_BASE
            ld     r1, [r2 + 0]
            addi   r1, r1, 2
            ldi    r2, 4
            jal    r0, dec_error

        found_4b:
            shri   r2, 5
            andi   r2, 1
            xor    r5, r2
            li     r2, SCR_BASE
            ld     r3, [r2 + 4]
            shli   r6, 5
            or     r3, r6
            ld     r6, [r2 + 2]
            st     r3, [r6 + 0]
            addi   r6, r6, 1

            ld     r4, [r2 + 1]
            addi   r4, r4, 10
            ld     r3, [r2 + 0]
            addi   r3, r3, 1
            cmpi   r3, 8
            bcs    dec_sym_loop

            ; Verify trailing K28.5 matches final RD
            mov    r1, r4
            call   get_sym10
            li     r2, SCR_BASE
            st     r1, [r2 + 3]
            li     r2, K28_5_RDN
            cmpi   r5, 0
            beq    chk_kend
            li     r2, K28_5_RDP
        chk_kend:
            xor    r2, r1
            beq    dec_all_ok
            ldi    r1, 10
            ldi    r2, 5
            jal    r0, dec_error

        dec_all_ok:
            li     r7, STAT_BASE
            li     r1, STATUS_OK
            st     r1, [r7 + 0]
            st     r5, [r7 + 2]
            ldi    r1, 0x01
            out    r1, HOST_IRQ
            halt

        dec_error:
            li     r7, STAT_BASE
            st     r1, [r7 + 2]
            st     r2, [r7 + 3]
            li     r3, SCR_BASE
            ld     r3, [r3 + 3]
            st     r3, [r7 + 4]
            li     r1, STATUS_ERR
            st     r1, [r7 + 0]
            ldi    r1, 0x01
            out    r1, HOST_IRQ
            halt

            ; Subroutine get_sym10(r1 = bit_offset) -> exact 10-bit slice in r1 for ANY offset 0..7!
            ; Caller holds bit_offset in r4; preserves r4, r5, r6, r7; clobbers r2, r3.
        get_sym10:
            mov    r2, r1
            shri   r2, 3                     ; byte_idx
            andi   r1, 7                     ; bit_in_byte (0..7)
            li     r3, RX_BUF
            add    r3, r2                    ; r3 = &RX_BUF[byte_idx]
            ld     r2, [r3 + 0]              ; b0
            shli   r2, 8
            ld     r3, [r3 + 1]              ; b1
            or     r2, r3                    ; (b0 << 8) | b1
            cmpi   r1, 7
            beq    g10_off7
            shl    r2, r1
            shri   r2, 6
            mov    r1, r2
            ret
        g10_off7:
            ; bit_in_byte == 7: take low 9 bits of (b0,b1) into [9:1], OR with MSB of b2 into [0]!
            mov    r1, r4
            shri   r1, 3
            li     r3, RX_BUF
            add    r3, r1
            shli   r2, 7                     ; bit 8 -> bit 15
            shri   r2, 6                     ; bits [9:1] in place, bit 0 = 0!
            ld     r1, [r3 + 2]              ; b2
            shri   r1, 7                     ; MSB of b2 -> bit 0
            or     r1, r2
            ret
        """,
        consts={
            "LUT56_BASE": 0x170,
            "LUT34_BASE": 0x190,
            "PAY_BASE": 0x198,
            "SCR_BASE": 0x19C,
            "TX_BUF": 0x1A2,
            "RX_BUF": 0x1B0,
            "STAT_BASE": 0x1C8,
            "DEC_OUT": 0x1D0,
            "K28_5_RDN": K28_5_RDN,
            "K28_5_RDP": K28_5_RDP,
            "STATUS_OK": D4_STATUS_OK,
            "STATUS_ERR": D4_STATUS_ERR,
            "T0_CTRL": D.T_CTRL,
            "T0_TXDATA": D.T_TXDATA,
            "T1_CTRL": (1 << 5) + D.T_CTRL,
            "T1_RXDATA": (1 << 5) + D.T_RXDATA,
            "G_CTRL": D.G_CTRL,
            "HOST_IRQ": D.HOST_IRQ,
        },
    )


def get_demo4_sram_layout() -> Dict[str, Any]:
    lut56, lut34 = pack_8b10b_sram_luts()
    pay_words = [D4_PAYLOAD[i] | (D4_PAYLOAD[i + 1] << 8) for i in range(0, 8, 2)]
    return {
        "lut56_base": 0x170,
        "lut56": lut56,
        "lut34_base": 0x190,
        "lut34": lut34,
        "pay_base": 0x198,
        "pay_words": pay_words,
        "tx_buf": 0x1A2,
        "rx_buf": 0x1B0,
        "stat_base": 0x1C8,
        "dec_out": 0x1D0,
    }


# =============================================================================
# Live Cocotb RTL Scenarios (executed inside iverilog/vvp when CREATIVE_COCOTB=1)
# =============================================================================
if os.environ.get("CREATIVE_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    SCK, CSN, MOSI = 7, 6, 5
    MISO = 7

    class SessionLockedHost:
        """Host SPI driver that raises AssertionError on any transaction once autonomous session starts."""

        def __init__(self, dut, half: int = 4, half_wr: int = 2):
            self.dut = dut
            self.half = half
            self.half_wr = half_wr
            self.ui = 1 << CSN
            self.locked = False
            self.session_txns = 0
            dut.ui_in.value = self.ui

        def lock_for_session(self):
            self.locked = True
            self.ui = 1 << CSN
            self.dut.ui_in.value = self.ui

        def unlock_post_session(self):
            self.locked = False

        def _set(self, bit: int, val: int):
            if val:
                self.ui |= 1 << bit
            else:
                self.ui &= ~(1 << bit)
            self.dut.ui_in.value = self.ui

        async def xfer(self, data, half: Optional[int] = None):
            if self.locked:
                self.session_txns += 1
                raise AssertionError("Host SPI transaction attempted during zero-host autonomous session!")
            clk = self.dut.clk
            h = self.half if half is None else half
            out = []
            self._set(CSN, 0)
            await ClockCycles(clk, h)
            for byte in data:
                rx = 0
                for i in range(7, -1, -1):
                    self._set(MOSI, (byte >> i) & 1)
                    await ClockCycles(clk, h)
                    rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                    self._set(SCK, 1)
                    await ClockCycles(clk, h)
                    self._set(SCK, 0)
                out.append(rx)
            await ClockCycles(clk, h)
            self._set(CSN, 1)
            await ClockCycles(clk, h)
            return out

        async def write(self, addr: int, words):
            await self.xfer(L.encode_write_frame(addr, words), half=self.half_wr)

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n), half=self.half)
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

    async def init_dut(dut) -> SessionLockedHost:
        cocotb.start_soon(Clock(dut.clk, 16.668, unit="ns").start())
        dut.ena.value = 1
        dut.ui_in.value = 1 << CSN
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.uio_ext_wpd.value = 0
        dut.loop_0_to_1.value = 0
        dut.loop_invert.value = 0
        dut.session_active.value = 0
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 8)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 4)
        return SessionLockedHost(dut)

    # -------------------------------------------------------------------------
    # Demo 1 Live RTL Runner (Valid + 6 Constant-Time Tampered Drivers)
    # -------------------------------------------------------------------------
    async def _run_demo1_case(
        dut,
        case_name: str,
        flip_byte: Optional[int] = None,
        flip_bit: Optional[int] = None,
    ) -> None:
        host = await init_dut(dut)
        t0_asm, be_words = build_demo1_boot_firmware()
        pkt = build_demo1_driver_packet(flip_byte=flip_byte, flip_bit=flip_bit)
        _, expected_drv_words32 = build_demo1_peripheral_driver()

        # Pre-session boot: load generic UART-8N1 bootstrapper on T0 + BE Verifier ONCE
        await host.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9) | (1 << 10) | (1 << 11))
        tdm_cfg, w0, w1 = D.pack_wheel([0, 1, 2, 3])
        await host.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await host.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        # Load T0 UART-8N1 RX and pre-fill T1 IMEM with sentinel 0x55AA (proving zero tampered loads!)
        await host.write(D.code_addr_lo(0, 0), t0_asm.to_u16_words())
        await host.write(D.code_addr_lo(1, 0), [D1_SENTINEL_WORD] * (D1_DRIVER_WORDS * 2))

        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_DIV), 0)
        # T0: 8-bit RX, LSB-first, autopush=1
        await host.write(D.thr_csr(0, D.T_SHIFT), (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10))
        await host.write(D.thr_csr(0, D.T_LANECFG), 0)
        await host.write(D.thr_csr(0, D.T_LANEIN0), 0)  # lane 0 = uio[0]

        # Configure HW CRC0: 32-bit IEEE 802.3 (poly 0x04C11DB7, MSB-first, normal, feed mode)
        await host.write(D.csr_addr(D.CRC0_BASE + 0), 31)          # wm1=31, reflect=0, tap_en=0, feed_lsb=0
        await host.write(D.csr_addr(D.CRC0_BASE + 1), 0x1DB7)      # POLY lo
        await host.write(D.csr_addr(D.CRC0_BASE + 2), 0x04C1)      # POLY hi
        await host.write(D.csr_addr(D.CRC0_BASE + 3), 0xFFFF)      # INIT lo
        await host.write(D.csr_addr(D.CRC0_BASE + 4), 0xFFFF)      # INIT hi

        await host.write(D.BE_SRAM_BASE, be_words)
        await host.write(0x180, [0] * 5)

        # Idle UART line HIGH on uio[0], peripheral drives uio[0] & uio[3]
        ext_val = (1 << 0) | (((D1_EXPECTED_REPLY >> 15) & 1) << 3)
        dut.uio_ext_oe.value = (1 << 0) | (1 << 3)
        dut.uio_ext_val.value = ext_val

        # Start T0 UART bootstrapper + Byte Engine, then LOCK OUT Host SPI!
        await host.write(D.csr_addr(D.G_CTRL), (1 << 0) | (1 << 8))
        host.lock_for_session()
        dut.session_active.value = 1

        # External peripheral responder task for custom Thread 1 protocol on uio[1..3]
        rx_challenge = 0
        rx_bits = 0
        reply_shift = D1_EXPECTED_REPLY

        async def peripheral_custom_responder():
            nonlocal rx_challenge, rx_bits, reply_shift, ext_val
            prev_sclk = 0
            while True:
                await RisingEdge(dut.clk)
                uoe = int(dut.uio_oe.value)
                uout = int(dut.uio_out.value)
                sclk = (uout >> 2) & 1 if ((uoe >> 2) & 1) else 0
                mosi = (uout >> 1) & 1 if ((uoe >> 1) & 1) else 0
                if prev_sclk == 0 and sclk == 1 and rx_bits < 16:
                    rx_challenge = ((rx_challenge << 1) | mosi) & 0xFFFF
                    rx_bits += 1
                elif prev_sclk == 1 and sclk == 0 and rx_bits > 0 and rx_bits <= 16:
                    reply_shift = (reply_shift << 1) & 0xFFFF
                miso_bit = (reply_shift >> 15) & 1
                new_val = (ext_val | (1 << 3)) if miso_bit else (ext_val & ~(1 << 3))
                if new_val != ext_val:
                    ext_val = new_val
                    dut.uio_ext_val.value = ext_val
                prev_sclk = sclk

        resp_task = cocotb.start_soon(peripheral_custom_responder())

        # Stream the 48-byte CRC-checked driver packet over uio[0] (UART 8N1, 32 clks/bit)
        await ClockCycles(dut.clk, 64)
        for byte in pkt:
            # Start bit (0)
            ext_val &= ~(1 << 0)
            dut.uio_ext_val.value = ext_val
            await ClockCycles(dut.clk, D1_UART_BIT_CLKS)
            # 8 data bits LSB-first
            for bi in range(8):
                if (byte >> bi) & 1:
                    ext_val |= (1 << 0)
                else:
                    ext_val &= ~(1 << 0)
                dut.uio_ext_val.value = ext_val
                await ClockCycles(dut.clk, D1_UART_BIT_CLKS)
            # Stop bit (1) + 1 idle bit gap
            ext_val |= (1 << 0)
            dut.uio_ext_val.value = ext_val
            await ClockCycles(dut.clk, D1_UART_BIT_CLKS * 2)

        # Wait purely on external HOST_IRQ (uo_out[6])
        done = False
        for _ in range(15000):
            await RisingEdge(dut.clk)
            if (int(dut.uo_out.value) >> 6) & 1:
                done = True
                break
        assert done, f"Demo 1 ({case_name}): HOST_IRQ never asserted!"
        await ClockCycles(dut.clk, 40)
        resp_task.cancel()

        assert host.session_txns == 0
        dut.session_active.value = 0
        await ClockCycles(dut.clk, 8)
        host.unlock_post_session()

        stat = await host.read(0x180, 5)
        t1_imem = await host.read(D.code_addr_lo(1, 0), D1_DRIVER_WORDS * 2)
        t_chk_start, t_chk_end, word2, syndrome, status_word = stat
        verify_cycles = (t_chk_end - t_chk_start) & 0xFFFF

        is_valid = (flip_byte is None)
        if is_valid:
            assert status_word == D1_STATUS_OK, f"Expected OK 0x{D1_STATUS_OK:04X}, got 0x{status_word:04X}"
            assert syndrome == 0
            assert word2 == D1_EXPECTED_REPLY, f"Custom reply mismatch: 0x{word2:04X}"
            assert rx_bits == 16 and rx_challenge == D1_CHALLENGE_TX
            # Verify loaded T1 IMEM matches CRC-checked driver word-for-word!
            exp_u16 = []
            for w in expected_drv_words32:
                exp_u16.extend([w & 0xFFFF, (w >> 16) & 0xFFFF])
            assert t1_imem == exp_u16, "Loaded Thread 1 IMEM does not match CRC-checked driver!"
            refuse_cycles = None
        else:
            assert status_word == D1_STATUS_REFUSED, f"Expected REFUSED 0x{D1_STATUS_REFUSED:04X}, got 0x{status_word:04X}"
            assert syndrome != 0
            assert rx_bits == 0, f"Tampered driver executed Thread 1 ({rx_bits} SCLK edges)!"
            assert all(w == D1_SENTINEL_WORD for w in t1_imem), "Tampered driver mutated Thread 1 IMEM!"
            refuse_cycles = (word2 - t_chk_start) & 0xFFFF

        meta = {
            "case_name": case_name,
            "is_valid": is_valid,
            "flip_byte": flip_byte,
            "flip_bit": flip_bit,
            "status_hex": f"0x{status_word:04X}",
            "syndrome_hex": f"0x{syndrome:04X}",
            "verify_cycles": verify_cycles,
            "refuse_cycles": refuse_cycles,
            "t1_imem_loaded": (t1_imem != [D1_SENTINEL_WORD] * (D1_DRIVER_WORDS * 2)),
            "peripheral_rx_challenge_hex": f"0x{rx_challenge:04X}" if rx_bits == 16 else None,
            "peripheral_rx_bits": rx_bits,
            "chip_rx_reply_hex": f"0x{word2:04X}" if is_valid else None,
        }
        Path("meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

    @cocotb.test()
    async def sim_demo1_driver_valid(dut):
        await _run_demo1_case(dut, "valid")

    @cocotb.test()
    async def sim_demo1_driver_tamper_0(dut):
        n, b, bit, _ = D1_TAMPER_CASES[0]
        await _run_demo1_case(dut, n, b, bit)

    @cocotb.test()
    async def sim_demo1_driver_tamper_1(dut):
        n, b, bit, _ = D1_TAMPER_CASES[1]
        await _run_demo1_case(dut, n, b, bit)

    @cocotb.test()
    async def sim_demo1_driver_tamper_2(dut):
        n, b, bit, _ = D1_TAMPER_CASES[2]
        await _run_demo1_case(dut, n, b, bit)

    @cocotb.test()
    async def sim_demo1_driver_tamper_3(dut):
        n, b, bit, _ = D1_TAMPER_CASES[3]
        await _run_demo1_case(dut, n, b, bit)

    @cocotb.test()
    async def sim_demo1_driver_tamper_4(dut):
        n, b, bit, _ = D1_TAMPER_CASES[4]
        await _run_demo1_case(dut, n, b, bit)

    @cocotb.test()
    async def sim_demo1_driver_tamper_5(dut):
        n, b, bit, _ = D1_TAMPER_CASES[5]
        await _run_demo1_case(dut, n, b, bit)

    # -------------------------------------------------------------------------
    # Demo 2 Live RTL Runner (Two-LED Optical Boot w/ ±8% Jitter & ±2% Drift)
    # -------------------------------------------------------------------------
    async def _run_demo2_optical(
        dut,
        case_name: str,
        drift_pct: float = 2.0,
        jitter_pct: float = 8.0,
        glitch_byte: Optional[int] = None,
        glitch_bit: Optional[int] = None,
        miss_flash_idx: Optional[int] = None,
    ) -> None:
        host = await init_dut(dut)
        t0_asm, be_words = build_demo2_boot_firmware()
        frame = build_demo2_optical_frame(glitch_byte=glitch_byte, glitch_bit=glitch_bit)

        await host.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9) | (1 << 10) | (1 << 11))
        tdm_cfg, w0, w1 = D.pack_wheel([0, 1, 2, 3])
        await host.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await host.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        await host.write(D.code_addr_lo(0, 0), t0_asm.to_u16_words())
        await host.write(D.code_addr_lo(1, 0), [D2_SENTINEL] * (D2_OPT_WORDS * 2))

        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_DIV), 0)
        # T0: 8-bit RX, MSB-first, autopush=1
        await host.write(D.thr_csr(0, D.T_SHIFT), (7 << 0) | (7 << 4) | (0 << 8) | (1 << 10))
        await host.write(D.thr_csr(0, D.T_LANECFG), 0)
        # lane 0 = uio[1] (DATA-LED), lane 1 = uio[0] (CLK-LED)
        await host.write(D.thr_csr(0, D.T_LANEIN0), (0 << 8) | 1)

        # Enable Ext 1 Hardware Majority-3 Glitch Filter on uio[0:1] (photodiode spike rejection!)
        await host.write(D.csr_addr(D.EXT1_BYPASS), 0x1FFC)  # disable bypass on uio[0] & uio[1]
        await host.write(D.csr_addr(D.EXT1_MAJ3_EN), 0x0003)

        # Configure HW CRC0: 16-bit CRC-16-CCITT (poly 0x1021, init 0xFFFF, LIVE T0 RX tap!)
        # CFG: wm1=15, reflect=0, tap_en=1 (bit6), eng=0 (bits8:7), dir_rx=1 (bit9)
        crc_cfg = 15 | (1 << 6) | (0 << 7) | (1 << 9)
        await host.write(D.csr_addr(D.CRC0_BASE + 0), crc_cfg)
        await host.write(D.csr_addr(D.CRC0_BASE + 1), 0x1021)
        await host.write(D.csr_addr(D.CRC0_BASE + 2), 0x0000)
        await host.write(D.csr_addr(D.CRC0_BASE + 3), 0xFFFF)
        await host.write(D.csr_addr(D.CRC0_BASE + 4), 0x0000)

        await host.write(D.BE_SRAM_BASE, be_words)
        await host.write(0x180, [0, 0])

        # Drive optical photodiodes uio[0]=CLK-LED (0), uio[1]=DATA-LED (0)
        dut.uio_ext_oe.value = 0x03
        dut.uio_ext_val.value = 0x00
        dut.uio_ext_wpd.value = (1 << 2)  # weak pull-down on uio[2] ACK pin when Hi-Z

        # Launch Byte Engine & LOCK OUT Host SPI!
        await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
        host.lock_for_session()
        dut.session_active.value = 1

        await ClockCycles(dut.clk, 120)

        # Phone-screen optical transmitter with realistic ±8% refresh jitter & ±2% clock drift
        rng = random.Random(314159 if drift_pct >= 0 else 271828)
        nom_period = 80.0 * (1.0 + drift_pct / 100.0)
        bits_flat: List[int] = []
        for b in frame:
            for bi in range(7, -1, -1):
                bits_flat.append((b >> bi) & 1)

        clk_led = 0
        min_period = 10**9
        max_period = 0
        spikes_injected = 0

        for idx, bit in enumerate(bits_flat):
            if miss_flash_idx is not None and idx == miss_flash_idx:
                # Planted negative control: phone screen dropped 1 refresh frame (missed CLK-LED toggle!)
                await ClockCycles(dut.clk, int(round(nom_period)))
                continue
            period = int(round(nom_period * (1.0 + rng.uniform(-jitter_pct / 100.0, jitter_pct / 100.0))))
            min_period = min(min_period, period)
            max_period = max(max_period, period)
            setup = 18
            hold = max(24, period - setup)

            # Setup DATA-LED before toggling CLK-LED
            dut.uio_ext_val.value = (bit << 1) | clk_led
            await ClockCycles(dut.clk, setup)

            # Toggle CLK-LED!
            clk_led ^= 1
            dut.uio_ext_val.value = (bit << 1) | clk_led

            # Inject single-cycle photodiode glitch spike every 25th bit (filtered by Ext1 Maj-3!)
            if glitch_byte is None and miss_flash_idx is None and (idx % 25 == 12):
                await ClockCycles(dut.clk, 10)
                dut.uio_ext_val.value = ((bit ^ 1) << 1) | clk_led
                await ClockCycles(dut.clk, 1)
                dut.uio_ext_val.value = (bit << 1) | clk_led
                spikes_injected += 1
                await ClockCycles(dut.clk, hold - 11)
            else:
                await ClockCycles(dut.clk, hold)

        # Wait purely on external HOST_IRQ (uo_out[6])
        done = False
        for _ in range(25000):
            await RisingEdge(dut.clk)
            if (int(dut.uo_out.value) >> 6) & 1:
                done = True
                break
        assert done, f"Demo 2 ({case_name}): HOST_IRQ never asserted!"
        await ClockCycles(dut.clk, 50)

        assert host.session_txns == 0
        dut.session_active.value = 0
        await ClockCycles(dut.clk, 8)
        host.unlock_post_session()

        stat = await host.read(0x180, 2)
        t1_imem = await host.read(D.code_addr_lo(1, 0), D2_OPT_WORDS * 2)
        status_word, crc_res = stat
        is_valid = (glitch_byte is None and miss_flash_idx is None)
        if is_valid:
            assert status_word == D2_STATUS_OK, f"Expected 0x{D2_STATUS_OK:04X}, got 0x{status_word:04X}"
            assert crc_res == 0, f"Expected HW CRC0 residue 0, got 0x{crc_res:04X}"
        elif glitch_byte is not None:
            assert status_word == D2_STATUS_CRC_ERR, f"Expected CRC reject 0x{D2_STATUS_CRC_ERR:04X}, got 0x{status_word:04X}"
            assert crc_res != 0
            assert all(w == D2_SENTINEL for w in t1_imem)
        else:
            assert status_word == D2_STATUS_TIMEOUT, f"Expected timeout 0x{D2_STATUS_TIMEOUT:04X}, got 0x{status_word:04X}"
            assert all(w == D2_SENTINEL for w in t1_imem)

        meta = {
            "case_name": case_name,
            "is_valid": is_valid,
            "drift_pct": drift_pct,
            "jitter_pct": jitter_pct,
            "min_flash_clks": min_period,
            "max_flash_clks": max_period,
            "photodiode_spikes_filtered": spikes_injected,
            "status_hex": f"0x{status_word:04X}",
            "hw_crc0_residue_hex": f"0x{crc_res:04X}",
            "t1_imem_loaded": (t1_imem != [D2_SENTINEL] * (D2_OPT_WORDS * 2)),
        }
        Path("meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

    @cocotb.test()
    async def sim_demo2_optical_valid_pos2pct(dut):
        await _run_demo2_optical(dut, "valid_pos2pct", drift_pct=2.0, jitter_pct=8.0)

    @cocotb.test()
    async def sim_demo2_optical_valid_neg2pct(dut):
        await _run_demo2_optical(dut, "valid_neg2pct", drift_pct=-2.0, jitter_pct=8.0)

    @cocotb.test()
    async def sim_demo2_optical_neg_glitch_bit(dut):
        await _run_demo2_optical(dut, "neg_glitch_bit", drift_pct=2.0, jitter_pct=8.0, glitch_byte=10, glitch_bit=3)

    @cocotb.test()
    async def sim_demo2_optical_neg_missed_flash(dut):
        await _run_demo2_optical(dut, "neg_missed_flash", drift_pct=2.0, jitter_pct=8.0, miss_flash_idx=77)

    # -------------------------------------------------------------------------
    # Demo 3 Live RTL Runner (Single-Pin 8-FSK Acoustic Telemetry Transmitter)
    # -------------------------------------------------------------------------
    async def _run_demo3_acoustic(dut, case_name: str, corrupt_sym_idx: Optional[int] = None) -> None:
        host = await init_dut(dut)
        t0_asm, be_words, meta_cfg = build_demo3_acoustic_firmware(corrupt_sym_idx=corrupt_sym_idx)

        await host.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9) | (1 << 10) | (1 << 11))
        tdm_cfg, w0, w1 = D.pack_wheel([0, 1, 2, 3])
        await host.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await host.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        await host.write(D.code_addr_lo(0, 0), t0_asm.to_u16_words())
        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_LANECFG), 0x0100)  # lane 0 OE=1, init_out=0
        await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))  # uio[0] = T0 lane 0

        # Configure HW CRC0 for CRC-8 (poly=0x07, init=0x00, MSB-first)
        await host.write(D.csr_addr(D.CRC0_BASE + 0), 7)       # wm1=7
        await host.write(D.csr_addr(D.CRC0_BASE + 1), 0x0007)  # poly
        await host.write(D.csr_addr(D.CRC0_BASE + 2), 0x0000)
        await host.write(D.csr_addr(D.CRC0_BASE + 3), 0x0000)

        # Load BE program + ASCII message + 8-FSK divider/repeat tables into SRAM #3
        await host.write(D.BE_SRAM_BASE, be_words)
        await host.write(meta_cfg["msg_base"], meta_cfg["msg_words"])
        await host.write(meta_cfg["div_tbl"], D3_TONE_DIVS)
        await host.write(meta_cfg["rpt_tbl"], D3_TONE_RPTS)

        dut.uio_ext_wpd.value = 0x01  # piezo pull-down when idle

        # Launch Byte Engine & LOCK OUT Host SPI for entire 32-tone acoustic broadcast!
        await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
        host.lock_for_session()
        dut.session_active.value = 1

        done = False
        for _ in range(380000):
            await RisingEdge(dut.clk)
            if (int(dut.uo_out.value) >> 6) & 1:
                done = True
                break
        assert done, f"Demo 3 ({case_name}): HOST_IRQ never asserted!"
        await ClockCycles(dut.clk, 100)

        assert host.session_txns == 0
        dut.session_active.value = 0
        await ClockCycles(dut.clk, 8)
        host.unlock_post_session()

        stat = await host.read(0x180, 3)
        status_word, onchip_crc8, syms_emitted = stat
        assert status_word == D3_STATUS_OK, f"Unexpected status: 0x{status_word:04X}"
        assert syms_emitted == 30
        _, exp_crc8 = encode_demo3_symbols(D3_MESSAGE)
        assert onchip_crc8 == exp_crc8, f"On-chip CRC-8 mismatch: 0x{onchip_crc8:02X} vs 0x{exp_crc8:02X}"

        meta = {
            "case_name": case_name,
            "corrupt_sym_idx": corrupt_sym_idx,
            "status_hex": f"0x{status_word:04X}",
            "onchip_crc8_hex": f"0x{onchip_crc8:02X}",
            "payload_symbols_emitted": syms_emitted,
        }
        Path("meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

    @cocotb.test()
    async def sim_demo3_acoustic_valid(dut):
        await _run_demo3_acoustic(dut, "valid", corrupt_sym_idx=None)

    @cocotb.test()
    async def sim_demo3_acoustic_neg_corrupt_tone(dut):
        await _run_demo3_acoustic(dut, "neg_corrupt_tone", corrupt_sym_idx=12)

    # -------------------------------------------------------------------------
    # Demo 4 Live RTL Runner (8b/10b Running-Disparity SerDes TX + DPLL0 RX)
    # -------------------------------------------------------------------------
    async def _run_demo4_8b10b(
        dut,
        case_name: str,
        flip_bit_from_k285: Optional[int] = None,
    ) -> None:
        host = await init_dut(dut)
        t0_asm, t1_asm, be_words, _ = build_demo4_serdes_firmware()
        layout = get_demo4_sram_layout()

        await host.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9) | (1 << 10) | (1 << 11))
        tdm_cfg, w0, w1 = D.pack_wheel([0, 1, 2, 3])
        await host.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await host.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        # Load T0 (SerDes TX) and T1 (DPLL0 RX)
        await host.write(D.code_addr_lo(0, 0), t0_asm.to_u16_words())
        await host.write(D.code_addr_lo(1, 0), t1_asm.to_u16_words())

        # Thread 0: 10-bit TX, MSB-first, autopull=1, 32 clks/bit (T0_DIV=7)
        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_DIV), D4_TX_DIV)
        await host.write(D.thr_csr(0, D.T_SHIFT), (9 << 0) | (7 << 4) | (0 << 8) | (1 << 9))
        await host.write(D.thr_csr(0, D.T_LANECFG), 0x0110)  # lane 0 OE=1, init_out=1 (idle HIGH)
        await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))  # uio[0] = T0 lane 0

        # Thread 1: DPLL0-driven 8-bit RX, MSB-first, autopush=1
        await host.write(D.thr_csr(1, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(1, D.T_DIV), 0)
        await host.write(D.thr_csr(1, D.T_SHIFT), (7 << 0) | (7 << 4) | (0 << 8) | (1 << 10))
        await host.write(D.thr_csr(1, D.T_LANECFG), 0)
        await host.write(D.thr_csr(1, D.T_LANEIN0), D.LANE_DPLL0_BIT)

        # Configure Hardware DPLL0: NRZ, start on ANY edge, pin_p=uio[1], step=2048 (65536/32)
        # CTRL: en=1(0), manch=0(1), diff=0(2), start_mode=ANY(1->bits4:3), kp=1(bits6:5), ki_en=1(7), ki=0(9:8)
        dpll_ctrl = 1 | (D.DPLL_START_ANY << 3) | (1 << 5) | (1 << 7)
        await host.write(D.dpll_csr(0, 1), 2048)              # STEP
        await host.write(D.dpll_csr(0, 2), (0 << 12) | (4 << 8) | (0 << 4) | 1)  # pin_p = uio[1]
        await host.write(D.dpll_csr(0, 0), dpll_ctrl)

        # Load Byte Engine + 40-word 8b/10b LUT + 8-byte payload into SRAM #3
        await host.write(D.BE_SRAM_BASE, be_words)
        await host.write(layout["lut56_base"], layout["lut56"])
        await host.write(layout["lut34_base"], layout["lut34"])
        await host.write(layout["pay_base"], layout["pay_words"])
        await host.write(layout["stat_base"], [0] * 5)
        await host.write(layout["dec_out"], [0] * 8)

        # Connect external serial wire loopback uio[0] -> uio[1]
        dut.loop_0_to_1.value = 1
        dut.loop_invert.value = 0

        # Launch Byte Engine & LOCK OUT Host SPI!
        await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
        host.lock_for_session()
        dut.session_active.value = 1

        # Optional 1-bit wire fault injector on external uio[0] -> uio[1] link!
        async def wire_bit_flipper():
            if flip_bit_from_k285 is None:
                return
            # Wait for first falling edge on uio[0] (start of 14-bit training preamble after idle HIGH)
            prev = 1
            while True:
                await RisingEdge(dut.clk)
                cur = int(dut.uio_out.value) & 1
                if prev == 1 and cur == 0:
                    break
                prev = cur
            # First falling edge is bit 1 of 14-bit preamble (bit 0 was '1', bit 1 is '0' -> 13 bits remain before K28.5!)
            # Target bit relative to K28.5 start: wait (13 + flip_bit_from_k285) * 32 clocks, then invert for full 32-clk bit!
            wait_clks = (13 + flip_bit_from_k285) * D4_BIT_CLKS
            await ClockCycles(dut.clk, wait_clks)
            dut.loop_invert.value = 1
            await ClockCycles(dut.clk, D4_BIT_CLKS)
            dut.loop_invert.value = 0

        flip_task = cocotb.start_soon(wire_bit_flipper())

        done = False
        for _ in range(45000):
            await RisingEdge(dut.clk)
            if (int(dut.uo_out.value) >> 6) & 1:
                done = True
                break
        assert done, f"Demo 4 ({case_name}): HOST_IRQ never asserted!"
        await ClockCycles(dut.clk, 60)
        flip_task.cancel()

        assert host.session_txns == 0
        dut.session_active.value = 0
        await ClockCycles(dut.clk, 8)
        host.unlock_post_session()

        stat = await host.read(layout["stat_base"], 5)
        dec_out = await host.read(layout["dec_out"], 8)
        tx_syms = await host.read(layout["tx_buf"], D4_NUM_SYMS)
        dpll_stat = await host.read(D.dpll_csr(0, 4))
        status_word = stat[0]
        comma_offset = stat[1]

        # Verify on-chip encoder produced EXACT IEEE 802.3z 8b/10b symbols!
        ref_pkt = ref_encode_8b10b_packet(D4_PAYLOAD)
        exp_syms = [s for _, s, _, _ in ref_pkt]
        assert tx_syms == exp_syms, f"On-chip 8b/10b encoder mismatch!\nexp={[hex(x) for x in exp_syms]}\ngot={[hex(x) for x in tx_syms]}"

        if flip_bit_from_k285 is None:
            assert status_word == D4_STATUS_OK, f"Expected 8b/10b OK 0x{D4_STATUS_OK:04X}, got 0x{status_word:04X}, stat={stat}"
            assert dec_out == D4_PAYLOAD, f"On-chip decoded payload mismatch: {dec_out} vs {D4_PAYLOAD}"
            assert comma_offset > 0, f"Expected non-zero bit slip alignment, got {comma_offset}"
        else:
            assert status_word == D4_STATUS_ERR, f"Expected 8b/10b ERR 0x{D4_STATUS_ERR:04X}, got 0x{status_word:04X}"

        meta = {
            "case_name": case_name,
            "flip_bit_from_k285": flip_bit_from_k285,
            "status_hex": f"0x{status_word:04X}",
            "onchip_comma_bit_offset": comma_offset,
            "onchip_decoded_hex": [f"0x{b:02X}" for b in dec_out],
            "onchip_err_sym_idx": stat[2] if flip_bit_from_k285 is not None else None,
            "onchip_err_type": stat[3] if flip_bit_from_k285 is not None else None,
            "onchip_err_sym10_bin": f"{stat[4]:010b}" if flip_bit_from_k285 is not None else None,
            "dpll0_locked": bool((dpll_stat >> 1) & 1),
            "dpll0_edges_tracked": (dpll_stat >> 8) & 0xFF,
            "tx_symbols_bin": [f"{s:010b}" for s in tx_syms],
        }
        Path("meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

    @cocotb.test()
    async def sim_demo4_8b10b_valid(dut):
        await _run_demo4_8b10b(dut, "valid", flip_bit_from_k285=None)

    @cocotb.test()
    async def sim_demo4_8b10b_neg_invalid_code(dut):
        # Flip bit 7 of sym 6 (0x07) -> creates invalid 10b code 0b1110001111 (disp=+4) caught on sym 6!
        await _run_demo4_8b10b(dut, "neg_invalid_code", flip_bit_from_k285=6 * 10 + 7)

    @cocotb.test()
    async def sim_demo4_8b10b_neg_rd_violation(dut):
        # Flip bit 2 of sym 4 (0x56) -> valid alternate code with flipped disparity -> pure RD violation caught on sym 5!
        await _run_demo4_8b10b(dut, "neg_rd_violation", flip_bit_from_k285=4 * 10 + 2)


# =============================================================================
# External-Pin VCD Parser & Zero-Host-SPI Auditor
# =============================================================================
def parse_vcd_external_pins(vcd_path: Path) -> Dict[str, List[int]]:
    """Sample ONLY external top-level pins on rising clk (zero internal signals)."""
    wanted = {
        "clk", "rst_n", "ui_in", "uio_in", "uio_out", "uio_oe",
        "uo_out", "session_active",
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
                    if len(parts) >= 5 and scope_stack == ["tb_creative_demos"]:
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


def extract_session_slice(samples: Dict[str, List[int]]) -> Dict[str, List[int]]:
    idxs = [i for i, s in enumerate(samples["session_active"]) if s]
    assert idxs, "No session_active cycles found in VCD!"
    lo, hi = idxs[0], idxs[-1] + 1
    return {k: v[lo:hi] for k, v in samples.items()}


# =============================================================================
# Live RTL Compilation + Parallel Execution Cache
# =============================================================================
_SIM_CACHE: Dict[str, Any] = {}
_REPORT_RESULTS: Dict[str, Any] = {}
_START_TIME = time.monotonic()

ALL_SCENARIOS: List[str] = [
    # Demo 1 (1 valid + 6 tampered constant-time refusal)
    "sim_demo1_driver_valid",
    "sim_demo1_driver_tamper_0",
    "sim_demo1_driver_tamper_1",
    "sim_demo1_driver_tamper_2",
    "sim_demo1_driver_tamper_3",
    "sim_demo1_driver_tamper_4",
    "sim_demo1_driver_tamper_5",
    # Demo 2 (2 valid drift+jitter + 2 negative controls)
    "sim_demo2_optical_valid_pos2pct",
    "sim_demo2_optical_valid_neg2pct",
    "sim_demo2_optical_neg_glitch_bit",
    "sim_demo2_optical_neg_missed_flash",
    # Demo 3 (1 valid 8-FSK + 1 corrupted tone negative control)
    "sim_demo3_acoustic_valid",
    "sim_demo3_acoustic_neg_corrupt_tone",
    # Demo 4 (1 valid 8b/10b + 2 1-bit wire flip negative controls)
    "sim_demo4_8b10b_valid",
    "sim_demo4_8b10b_neg_invalid_code",
    "sim_demo4_8b10b_neg_rd_violation",
]


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _ensure_compiled() -> Tuple[Path, str, str, str, str]:
    if "compiled" in _SIM_CACHE:
        return _SIM_CACHE["compiled"]
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    tb_v = WORK_DIR / "tb_creative_demos.v"
    tb_v.write_text(TB_CREATIVE_VERILOG, encoding="utf-8")
    vvp_path = WORK_DIR / "tb_creative_demos.vvp"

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
            f"-I{_RTL_DIR}", "-s", "tb_creative_demos",
            "-o", str(vvp_path),
            *[str(s) for s in sources],
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    compiled = (
        vvp_path,
        _cocotb_cfg("--lib-entry", "vpi", "icarus"),
        _cocotb_cfg("--libpython"),
        _cocotb_cfg("--pygpi-entry-point"),
        _cocotb_cfg("--python-bin"),
    )
    _SIM_CACHE["compiled"] = compiled
    return compiled


def _run_scenarios(names: Sequence[str]) -> None:
    missing = [n for n in names if f"vcd:{n}" not in _SIM_CACHE]
    if not missing:
        return
    vvp_path, vpi_entry, libpython, pygpi_ep, pybin = _ensure_compiled()

    def _run_one(name: str) -> Tuple[str, Path, Dict[str, Any]]:
        scen_dir = WORK_DIR / name
        scen_dir.mkdir(parents=True, exist_ok=True)
        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = pybin
        env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
        env["CREATIVE_COCOTB"] = "1"
        env["COCOTB_TEST_MODULES"] = "test_creative_demos_v0314"
        env["COCOTB_TOPLEVEL"] = "tb_creative_demos"
        env["COCOTB_TEST_FILTER"] = f"{name}$"
        env["COCOTB_RESULTS_FILE"] = str(scen_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "WARNING"
        env["PYTHONPATH"] = f"{_THIS_DIR}:{_SW_DIR}:{_V01_SW_DIR}:{env.get('PYTHONPATH', '')}"
        p = subprocess.run(
            ["vvp", "-m", vpi_entry, str(vvp_path)],
            cwd=scen_dir,
            env=env,
            capture_output=True,
            text=True,
            timeout=120,
        )
        vcd = scen_dir / "demo.vcd"
        meta_path = scen_dir / "meta.json"
        if p.returncode != 0 or not vcd.exists() or not meta_path.exists():
            raise RuntimeError(
                f"Scenario {name} failed (rc={p.returncode}):\n"
                f"stdout: {p.stdout[-1000:]}\nstderr: {p.stderr[-1000:]}"
            )
        xml_txt = (scen_dir / "results.xml").read_text(encoding="utf-8")
        if "<failure" in xml_txt or "<error" in xml_txt:
            raise RuntimeError(f"Cocotb scenario {name} failed:\n{xml_txt[-1000:]}")
        return name, vcd, json.loads(meta_path.read_text(encoding="utf-8"))

    max_workers = min(len(missing), max(2, os.cpu_count() or 4))
    with concurrent.futures.ThreadPoolExecutor(max_workers=max_workers) as pool:
        futs = [pool.submit(_run_one, s) for s in missing]
        for fut in concurrent.futures.as_completed(futs):
            name, vcd, meta = fut.result()
            _SIM_CACHE[f"vcd:{name}"] = vcd
            _SIM_CACHE[f"meta:{name}"] = meta


def _get_scenario(name: str) -> Tuple[Dict[str, List[int]], Dict[str, Any]]:
    if f"vcd:{name}" not in _SIM_CACHE:
        _run_scenarios([name])
    skey = f"samples:{name}"
    if skey not in _SIM_CACHE:
        _SIM_CACHE[skey] = parse_vcd_external_pins(_SIM_CACHE[f"vcd:{name}"])
    return _SIM_CACHE[skey], _SIM_CACHE[f"meta:{name}"]


def _get_tool_version(cmd: List[str]) -> str:
    try:
        out = subprocess.check_output(cmd, text=True, stderr=subprocess.STDOUT, timeout=10)
        return out.splitlines()[0].strip() if out else "unknown"
    except Exception:
        return "unknown"


def _write_summary_json() -> None:
    if not _REPORT_RESULTS:
        return
    RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
    total = len(_REPORT_RESULTS)
    passed = sum(1 for v in _REPORT_RESULTS.values() if v.get("pass"))
    payload = {
        "suite": "v0.3.14 Creative Zero-RTL Showcase Software Demos (Frozen 5c15dbb Silicon)",
        "frozen_rtl_commit": "5c15dbb",
        "rtl_changes": 0,
        "sys_clk_hz": SYS_CLK_HZ,
        "tools": {
            "iverilog": _get_tool_version(["iverilog", "-V"]),
        },
        "summary": {
            "total": total,
            "passed": passed,
            "failed": total - passed,
            "all_pass": (total > 0 and passed == total),
            "host_spi_transactions_across_all_demos": sum(
                v.get("host_spi_transactions_during_session", 0) for v in _REPORT_RESULTS.values()
            ),
            "elapsed_seconds": round(time.monotonic() - _START_TIME, 3),
        },
        "demos": _REPORT_RESULTS,
    }
    RESULTS_JSON.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


atexit.register(_write_summary_json)


# =============================================================================
# Test 1: Demo 1 — CRC-Checked Autonomous Driver Boot (Constant-Time Corruption Rejection)
# =============================================================================
def test_demo1_crc_checked_driver_constant_time_refusal():
    """Verify CRC-Checked Autonomous Driver Boot (0 host SPI) + constant-time corruption rejection on 6 bit-flips.

    Trust / Security Boundary:
      Hardware CRC-32 IEEE checks framing & payload integrity against wire/storage corruption
      from a trusted peripheral. CRC-32 is an error-detecting integrity check, NOT a
      cryptographic signature or MAC, and does not defend against an active adversary who
      can forge a matching CRC-32.
    """
    scens = ["sim_demo1_driver_valid"] + [f"sim_demo1_driver_tamper_{i}" for i in range(len(D1_TAMPER_CASES))]
    _run_scenarios(scens)

    # 1. Valid CRC-checked driver
    v_samples, v_meta = _get_scenario("sim_demo1_driver_valid")
    v_spi = verify_zero_host_spi_from_vcd(v_samples)
    assert v_spi["host_spi_transactions_during_session"] == 0
    assert v_spi["csn_low_cycles_during_session"] == 0
    assert v_spi["sck_high_cycles_during_session"] == 0

    # Independently decode Thread 1's newly-booted custom protocol from external pins (uio[1]=MOSI, uio[2]=SCLK, uio[3]=MISO)
    sess = extract_session_slice(v_samples)
    uoe = sess["uio_oe"]
    uout = sess["uio_out"]
    uin = sess["uio_in"]
    hirq = [(v >> 6) & 1 for v in sess["uo_out"]]
    hirq_cyc = next(i for i, v in enumerate(hirq) if v == 1)

    prev_sclk = 0
    wire_mosi_word = 0
    wire_miso_word = 0
    wire_edges = 0
    for i in range(hirq_cyc):
        sclk = (uout[i] >> 2) & 1 if ((uoe[i] >> 2) & 1) else 0
        if prev_sclk == 0 and sclk == 1:
            mosi = (uout[i] >> 1) & 1 if ((uoe[i] >> 1) & 1) else 0
            miso = (uin[i] >> 3) & 1
            wire_mosi_word = ((wire_mosi_word << 1) | mosi) & 0xFFFF
            wire_miso_word = ((wire_miso_word << 1) | miso) & 0xFFFF
            wire_edges += 1
        prev_sclk = sclk

    assert wire_edges == 16, f"Expected 16 custom protocol SCLK rising edges, got {wire_edges}"
    assert wire_mosi_word == D1_CHALLENGE_TX, f"External wire challenge mismatch: 0x{wire_mosi_word:04X}"
    assert wire_miso_word == D1_EXPECTED_REPLY, f"External wire reply mismatch: 0x{wire_miso_word:04X}"
    assert v_meta["status_hex"] == f"0x{D1_STATUS_OK:04X}"
    assert v_meta["t1_imem_loaded"] is True

    # 2. All 6 corrupted 1-bit flip cases — Constant-Time Corruption Rejection Proof!
    tamper_reports: List[Dict[str, Any]] = []
    verify_cycles_all: List[int] = [v_meta["verify_cycles"]]
    refuse_cycles_all: List[int] = []
    refuse_hirq_cycles_all: List[int] = []
    total_spi = v_spi["host_spi_transactions_during_session"]

    for i, (tname, fbyte, fbit, region) in enumerate(D1_TAMPER_CASES):
        t_samples, t_meta = _get_scenario(f"sim_demo1_driver_tamper_{i}")
        t_spi = verify_zero_host_spi_from_vcd(t_samples)
        total_spi += t_spi["host_spi_transactions_during_session"]
        assert t_spi["host_spi_transactions_during_session"] == 0

        tsess = extract_session_slice(t_samples)
        thirq = next(idx for idx, v in enumerate(tsess["uo_out"]) if (v >> 6) & 1)
        # Prove Thread 1 NEVER drove uio[1] or uio[2] on any corrupted packet!
        t1_pin_oe = sum(1 for e in tsess["uio_oe"] if (e & 0x06) != 0)
        assert t1_pin_oe == 0, f"Corrupted driver {tname} enabled Thread 1 outputs on {t1_pin_oe} cycles!"
        assert t_meta["status_hex"] == f"0x{D1_STATUS_REFUSED:04X}"
        assert t_meta["t1_imem_loaded"] is False
        assert t_meta["syndrome_hex"] != "0x0000"

        verify_cycles_all.append(t_meta["verify_cycles"])
        refuse_cycles_all.append(t_meta["refuse_cycles"])
        refuse_hirq_cycles_all.append(thirq)
        tamper_reports.append({
            "name": tname,
            "region": region,
            "flipped_byte": fbyte,
            "flipped_bit": fbit,
            "status_hex": t_meta["status_hex"],
            "syndrome_hex": t_meta["syndrome_hex"],
            "verify_cycles": t_meta["verify_cycles"],
            "refuse_cycles": t_meta["refuse_cycles"],
            "host_irq_cycle": thirq,
            "t1_imem_loaded": t_meta["t1_imem_loaded"],
            "t1_pin_oe_cycles": t1_pin_oe,
            "host_spi_transactions": t_spi["host_spi_transactions_during_session"],
        })

    # Constant-Time Invariants (ZERO cycle delta!)
    verify_delta = max(verify_cycles_all) - min(verify_cycles_all)
    refuse_delta = max(refuse_cycles_all) - min(refuse_cycles_all)
    hirq_refuse_delta = max(refuse_hirq_cycles_all) - min(refuse_hirq_cycles_all)
    assert verify_delta == 0, f"Timing leak in CRC verification! verify_cycles={verify_cycles_all}"
    assert refuse_delta == 0, f"Timing leak in refusal handler! refuse_cycles={refuse_cycles_all}"
    assert hirq_refuse_delta == 0, f"Timing leak in external HOST_IRQ refusal! hirq={refuse_hirq_cycles_all}"

    _REPORT_RESULTS["demo1_crc_checked_driver_boot"] = {
        "title": "CRC-Checked Autonomous Driver Boot (Constant-Time Corruption Rejection)",
        "trust_boundary": (
            "Trusted-peripheral integrity check (HW CRC-32 IEEE detects wire/storage corruption "
            "in constant time; NOT a cryptographic signature/MAC and NOT cryptographic authenticity)."
        ),
        "pass": True,
        "host_spi_transactions_during_session": total_spi,
        "valid_driver": {
            "packet_bytes": D1_PKT_BYTES,
            "driver_vliw_words": D1_DRIVER_WORDS,
            "status_hex": v_meta["status_hex"],
            "syndrome_hex": v_meta["syndrome_hex"],
            "verify_cycles": v_meta["verify_cycles"],
            "t1_imem_loaded": v_meta["t1_imem_loaded"],
            "wire_custom_challenge_hex": f"0x{wire_mosi_word:04X}",
            "wire_custom_reply_hex": f"0x{wire_miso_word:04X}",
            "wire_sclk_edges": wire_edges,
            "host_irq_cycle": hirq_cyc,
            "total_session_us": round(hirq_cyc * CLK_NS / 1000.0, 2),
        },
        "constant_time_proof": {
            "corrupted_cases_tested": len(D1_TAMPER_CASES),
            "corrupted_cases_caught": len(tamper_reports),
            "corrupted_imem_loads": sum(1 for r in tamper_reports if r["t1_imem_loaded"]),
            "verify_cycles_exact": verify_cycles_all[0],
            "verify_cycles_delta_valid_vs_all_corrupted": verify_delta,
            "refuse_cycles_exact": refuse_cycles_all[0],
            "refuse_cycles_delta_across_corrupted": refuse_delta,
            "external_hirq_refuse_cycle_exact": refuse_hirq_cycles_all[0],
            "external_hirq_refuse_delta": hirq_refuse_delta,
        },
        "corrupted_cases": tamper_reports,
    }


# =============================================================================
# Test 2: Demo 2 — Two-LED Optical Phone-Screen Programmer ("Optical Boot")
# =============================================================================
def _decode_optical_ack_pin(uio_out: Sequence[int], uio_oe: Sequence[int], bit_clks: int = 32) -> Optional[int]:
    """Independently decode framed 16-bit ACK beacon (start=1 + 16b MSB-first + stop=0) on uio[2]."""
    sig = [(o >> 2) & 1 if ((e >> 2) & 1) else 0 for o, e in zip(uio_out, uio_oe)]
    try:
        start_idx = next(i for i, v in enumerate(sig) if v == 1)
    except StopIteration:
        return None
    val = 0
    for b in range(16):
        samp_idx = start_idx + int(round((b + 1.5) * bit_clks))
        if samp_idx >= len(sig):
            return None
        val = (val << 1) | sig[samp_idx]
    return val


def test_demo2_two_led_optical_boot():
    """Verify 2-LED optical boot under ±8% jitter & ±2% drift (+2%/-2%) + glitched/missed flash rejection."""
    scens = [
        "sim_demo2_optical_valid_pos2pct",
        "sim_demo2_optical_valid_neg2pct",
        "sim_demo2_optical_neg_glitch_bit",
        "sim_demo2_optical_neg_missed_flash",
    ]
    _run_scenarios(scens)

    cases_report: Dict[str, Any] = {}
    total_spi = 0

    for name in scens:
        samples, meta = _get_scenario(name)
        spi = verify_zero_host_spi_from_vcd(samples)
        total_spi += spi["host_spi_transactions_during_session"]
        assert spi["host_spi_transactions_during_session"] == 0
        assert spi["csn_low_cycles_during_session"] == 0
        assert spi["sck_high_cycles_during_session"] == 0

        sess = extract_session_slice(samples)
        hirq_cyc = next(i for i, v in enumerate(sess["uo_out"]) if (v >> 6) & 1)
        ack_val = _decode_optical_ack_pin(sess["uio_out"][:hirq_cyc], sess["uio_oe"][:hirq_cyc], bit_clks=(D2_ACK_DIV + 1) * 4)
        ack_oe_cycles = sum(1 for e in sess["uio_oe"][:hirq_cyc] if (e >> 2) & 1)

        if meta["is_valid"]:
            assert meta["status_hex"] == f"0x{D2_STATUS_OK:04X}"
            assert meta["hw_crc0_residue_hex"] == "0x0000"
            assert meta["t1_imem_loaded"] is True
            assert ack_val == D2_ACK_PATTERN, f"{name}: Optical ACK decode mismatch: {ack_val}"
        else:
            assert meta["t1_imem_loaded"] is False
            assert ack_val is None and ack_oe_cycles == 0, f"{name}: Corrupted optical frame emitted ACK!"

        cases_report[meta["case_name"]] = {
            **meta,
            "host_spi_transactions": spi["host_spi_transactions_during_session"],
            "host_irq_cycle": hirq_cyc,
            "total_session_us": round(hirq_cyc * CLK_NS / 1000.0, 2),
            "decoded_ack_hex": f"0x{ack_val:04X}" if ack_val is not None else None,
            "ack_pin_oe_cycles": ack_oe_cycles,
        }

    _REPORT_RESULTS["demo2_two_led_optical_boot"] = {
        "pass": True,
        "host_spi_transactions_during_session": total_spi,
        "pins": {"CLK_LED": "uio[0]", "DATA_LED": "uio[1]", "OPTICAL_ACK": "uio[2]"},
        "frame_bytes": D2_FRAME_BYTES,
        "optical_flashes_per_frame": D2_FRAME_BYTES * 8,
        "expected_ack_hex": f"0x{D2_ACK_PATTERN:04X}",
        "ext1_maj3_glitch_filter_enabled": True,
        "live_hw_crc0_bit_tap": True,
        "cases": cases_report,
    }


# =============================================================================
# Test 3: Demo 3 — Single-Pin Acoustic 8-FSK Transmitter + 0.6 s Room Echo
# =============================================================================
def test_demo3_acoustic_fsk_and_room_echo():
    """Verify 1-pin 8-FSK acoustic telemetry decoding (clean + 0.6 s reverberant echo + corrupted tone reject)."""
    scens = ["sim_demo3_acoustic_valid", "sim_demo3_acoustic_neg_corrupt_tone"]
    _run_scenarios(scens)

    # 1. Valid 8-FSK broadcast on uio[0]
    v_samples, v_meta = _get_scenario("sim_demo3_acoustic_valid")
    v_spi = verify_zero_host_spi_from_vcd(v_samples)
    assert v_spi["host_spi_transactions_during_session"] == 0
    assert v_spi["csn_low_cycles_during_session"] == 0
    assert v_spi["sck_high_cycles_during_session"] == 0

    sess = extract_session_slice(v_samples)
    hirq_cyc = next(i for i, v in enumerate(sess["uo_out"]) if (v >> 6) & 1)
    # Confirm ONLY 1 single pin uio[0] was ever driven!
    other_oe = sum(1 for e in sess["uio_oe"][:hirq_cyc] if (e & 0xFE) != 0)
    assert other_oe == 0, f"Acoustic demo drove pins other than uio[0] on {other_oe} cycles!"

    pin0 = [(o & 1) if (e & 1) else 0 for o, e in zip(sess["uio_out"][:hirq_cyc], sess["uio_oe"][:hirq_cyc])]
    audio_clean = decimate_pin_to_audio(pin0, D3_DECIM)

    # Independent Goertzel FFT decode on clean RTL pin waveform
    dec_clean = decode_acoustic_8fsk_goertzel(audio_clean, D3_FS_AUDIO)
    exp_syms, exp_crc8 = encode_demo3_symbols(D3_MESSAGE)
    assert dec_clean["accepted"] is True, f"Clean Goertzel decode failed: {dec_clean}"
    assert dec_clean["decoded_text"] == D3_MESSAGE, f"Clean text mismatch: {dec_clean['decoded_text']!r}"
    assert dec_clean["decoded_symbols"] == exp_syms

    # Independent Goertzel FFT decode AFTER convolving real RTL waveform with 0.6 s multi-tap RIR!
    rir_taps = build_room_impulse_response_600ms(D3_FS_AUDIO)
    rir_duration_s = max(d for d, _ in rir_taps) / D3_FS_AUDIO
    assert abs(rir_duration_s - 0.600) < 1e-3
    audio_reverb = convolve_sparse_rir(audio_clean, rir_taps)
    dec_reverb = decode_acoustic_8fsk_goertzel(audio_reverb, D3_FS_AUDIO)
    assert dec_reverb["accepted"] is True, f"0.6s room-echo Goertzel decode failed: {dec_reverb}"
    assert dec_reverb["decoded_text"] == D3_MESSAGE, f"Room-echo text mismatch: {dec_reverb['decoded_text']!r}"
    assert dec_reverb["decoded_symbols"] == exp_syms

    # 2. Planted Negative Control: Live RTL broadcast with 1 corrupted tone frequency -> REJECTED!
    n_samples, n_meta = _get_scenario("sim_demo3_acoustic_neg_corrupt_tone")
    n_spi = verify_zero_host_spi_from_vcd(n_samples)
    assert n_spi["host_spi_transactions_during_session"] == 0
    nsess = extract_session_slice(n_samples)
    nhirq_cyc = next(i for i, v in enumerate(nsess["uo_out"]) if (v >> 6) & 1)
    npin0 = [(o & 1) if (e & 1) else 0 for o, e in zip(nsess["uio_out"][:nhirq_cyc], nsess["uio_oe"][:nhirq_cyc])]
    audio_corrupt = decimate_pin_to_audio(npin0, D3_DECIM)
    dec_corrupt = decode_acoustic_8fsk_goertzel(audio_corrupt, D3_FS_AUDIO)
    assert dec_corrupt["accepted"] is False, "Corrupted tone frequency was falsely accepted!"
    assert dec_corrupt["crc_ok"] is False, "Corrupted tone frequency passed CRC-8!"
    assert dec_corrupt["decoded_text"] != D3_MESSAGE

    _REPORT_RESULTS["demo3_single_pin_acoustic_fsk"] = {
        "pass": True,
        "host_spi_transactions_during_session": v_spi["host_spi_transactions_during_session"] + n_spi["host_spi_transactions_during_session"],
        "output_pin": "uio[0]",
        "other_pins_driven_cycles": other_oe,
        "modulation": "8-FSK (3 bits/symbol, zero harmonic overlap)",
        "tone_frequencies_hz": D3_TONE_FREQS_HZ,
        "audio_sample_rate_hz": D3_FS_AUDIO,
        "symbol_duration_ms": round(D3_SYM_CLKS * 1000.0 / SYS_CLK_HZ, 4),
        "expected_message": D3_MESSAGE,
        "onchip_crc8_hex": v_meta["onchip_crc8_hex"],
        "total_broadcast_cycles": hirq_cyc,
        "total_broadcast_ms": round(hirq_cyc * 1000.0 / SYS_CLK_HZ, 3),
        "clean_goertzel_decode": {
            "decoded_text": dec_clean["decoded_text"],
            "crc_ok": dec_clean["crc_ok"],
            "accepted": dec_clean["accepted"],
            "min_symbol_margin_db": dec_clean["min_symbol_margin_db"],
            "mean_symbol_margin_db": dec_clean["mean_symbol_margin_db"],
        },
        "room_echo_600ms_goertzel_decode": {
            "rir_taps": len(rir_taps),
            "rir_duration_s": round(rir_duration_s, 3),
            "rt60_s": 0.6,
            "decoded_text": dec_reverb["decoded_text"],
            "crc_ok": dec_reverb["crc_ok"],
            "accepted": dec_reverb["accepted"],
            "min_symbol_margin_db": dec_reverb["min_symbol_margin_db"],
            "mean_symbol_margin_db": dec_reverb["mean_symbol_margin_db"],
        },
        "negative_control_corrupt_tone": {
            "corrupted_payload_symbol_idx": n_meta["corrupt_sym_idx"],
            "decoded_text": dec_corrupt["decoded_text"],
            "rx_crc8_hex": dec_corrupt["rx_crc8_hex"],
            "calc_crc8_hex": dec_corrupt["calc_crc8_hex"],
            "crc_ok": dec_corrupt["crc_ok"],
            "accepted": dec_corrupt["accepted"],
            "host_irq_cycle": nhirq_cyc,
        },
    }


# =============================================================================
# Test 4: Demo 4 — 8b/10b Running-Disparity SerDes TX + RX (K28.5 & RD Checks)
# =============================================================================
def _sample_serial_bits_from_pin(sig: Sequence[int], bit_clks: int = D4_BIT_CLKS) -> List[int]:
    """Independently sample NRZ serial stream from first falling edge (idle HIGH -> preamble bit 1)."""
    first_fall = next(i for i in range(1, len(sig)) if sig[i - 1] == 1 and sig[i] == 0)
    bits: List[int] = []
    # Sample centers starting at first_fall + bit_clks/2
    pos = first_fall + (bit_clks // 2)
    while pos < len(sig) and len(bits) < 135:
        bits.append(sig[pos])
        pos += bit_clks
    return bits


def test_demo4_8b10b_serdes_tx_rx():
    """Verify pure-firmware 8b/10b SerDes TX+RX (K28.5 comma sync, max_run<=5, RD balance, 1-bit flip catch)."""
    scens = [
        "sim_demo4_8b10b_valid",
        "sim_demo4_8b10b_neg_invalid_code",
        "sim_demo4_8b10b_neg_rd_violation",
    ]
    _run_scenarios(scens)

    # 1. Valid 8b/10b SerDes TX -> external wire -> DPLL0 RX -> on-chip K28.5 & RD decoder
    v_samples, v_meta = _get_scenario("sim_demo4_8b10b_valid")
    v_spi = verify_zero_host_spi_from_vcd(v_samples)
    assert v_spi["host_spi_transactions_during_session"] == 0
    assert v_spi["csn_low_cycles_during_session"] == 0
    assert v_spi["sck_high_cycles_during_session"] == 0

    sess = extract_session_slice(v_samples)
    hirq_cyc = next(i for i, v in enumerate(sess["uo_out"]) if (v >> 6) & 1)
    tx_pin = [(o & 1) if (e & 1) else 1 for o, e in zip(sess["uio_out"][:hirq_cyc], sess["uio_oe"][:hirq_cyc])]
    rx_pin = [(v >> 1) & 1 for v in sess["uio_in"][:hirq_cyc]]

    tx_bits = _sample_serial_bits_from_pin(tx_pin, D4_BIT_CLKS)
    rx_bits = _sample_serial_bits_from_pin(rx_pin, D4_BIT_CLKS)
    wire_tx = independent_decode_8b10b_wire(tx_bits)
    wire_rx = independent_decode_8b10b_wire(rx_bits)

    assert wire_tx["valid"] is True, f"Independent wire decode failed on TX: {wire_tx}"
    assert wire_rx["valid"] is True, f"Independent wire decode failed on RX: {wire_rx}"
    assert wire_tx["max_run_length"] <= 5, f"8b/10b max run length > 5: {wire_tx['max_run_length']}"
    assert wire_tx["rd_errors"] == 0 and wire_tx["code_errors"] == 0
    assert wire_tx["decoded_bytes"] == D4_PAYLOAD
    assert v_meta["status_hex"] == f"0x{D4_STATUS_OK:04X}"
    assert v_meta["dpll0_locked"] is True
    assert v_meta["onchip_decoded_hex"] == [f"0x{b:02X}" for b in D4_PAYLOAD]

    # 2. Planted Negative Controls: 1-bit wire flips caught by BOTH on-chip RX AND independent wire decoder!
    neg_reports: Dict[str, Any] = {}
    total_spi = v_spi["host_spi_transactions_during_session"]
    for nname in ("sim_demo4_8b10b_neg_invalid_code", "sim_demo4_8b10b_neg_rd_violation"):
        n_samples, n_meta = _get_scenario(nname)
        n_spi = verify_zero_host_spi_from_vcd(n_samples)
        total_spi += n_spi["host_spi_transactions_during_session"]
        assert n_spi["host_spi_transactions_during_session"] == 0
        nsess = extract_session_slice(n_samples)
        nhirq = next(i for i, v in enumerate(nsess["uo_out"]) if (v >> 6) & 1)
        nrx_pin = [(v >> 1) & 1 for v in nsess["uio_in"][:nhirq]]
        nrx_bits = _sample_serial_bits_from_pin(nrx_pin, D4_BIT_CLKS)
        nwire = independent_decode_8b10b_wire(nrx_bits)

        assert nwire["valid"] is False, f"{nname}: Independent wire decoder failed to catch 1-bit flip!"
        assert (nwire["rd_errors"] + nwire["code_errors"]) >= 1
        if nname == "sim_demo4_8b10b_neg_invalid_code":
            assert nwire["code_errors"] >= 1, f"Expected invalid 10b code error, got {nwire}"
        elif nname == "sim_demo4_8b10b_neg_rd_violation":
            assert nwire["rd_errors"] >= 1, f"Expected running-disparity error, got {nwire}"
        assert n_meta["status_hex"] == f"0x{D4_STATUS_ERR:04X}", f"{nname}: On-chip RX failed to catch 1-bit flip!"

        neg_reports[n_meta["case_name"]] = {
            "flip_bit_from_k285": n_meta["flip_bit_from_k285"],
            "onchip_status_hex": n_meta["status_hex"],
            "onchip_err_sym_idx": n_meta["onchip_err_sym_idx"],
            "onchip_err_type": n_meta["onchip_err_type"],
            "onchip_err_sym10_bin": n_meta["onchip_err_sym10_bin"],
            "wire_decoder_valid": nwire["valid"],
            "wire_rd_errors": nwire["rd_errors"],
            "wire_code_errors": nwire["code_errors"],
            "wire_first_error": nwire["first_error"],
            "host_irq_cycle": nhirq,
            "host_spi_transactions": n_spi["host_spi_transactions_during_session"],
        }

    _REPORT_RESULTS["demo4_8b10b_serdes_tx_rx"] = {
        "pass": True,
        "host_spi_transactions_during_session": total_spi,
        "pins": {"SERDES_TX": "uio[0]", "SERDES_RX": "uio[1]"},
        "sram3_lut_words": 40,
        "k28_5_commas": {"RD_neg": f"{K28_5_RDN:010b}", "RD_pos": f"{K28_5_RDP:010b}"},
        "expected_payload_hex": [f"0x{b:02X}" for b in D4_PAYLOAD],
        "valid_link": {
            "onchip_status_hex": v_meta["status_hex"],
            "onchip_comma_bit_offset": v_meta["onchip_comma_bit_offset"],
            "onchip_decoded_hex": v_meta["onchip_decoded_hex"],
            "dpll0_locked": v_meta["dpll0_locked"],
            "dpll0_edges_tracked": v_meta["dpll0_edges_tracked"],
            "wire_comma_bit_offset": wire_tx["comma_bit_offset"],
            "wire_max_run_length": wire_tx["max_run_length"],
            "wire_rd_errors": wire_tx["rd_errors"],
            "wire_code_errors": wire_tx["code_errors"],
            "wire_decoded_hex": wire_tx["decoded_hex"],
            "wire_symbols": wire_tx["symbols"],
            "host_irq_cycle": hirq_cyc,
            "total_session_us": round(hirq_cyc * CLK_NS / 1000.0, 2),
        },
        "negative_controls": neg_reports,
    }


# =============================================================================
# Standalone Runner (`python3 v02/verif/test_creative_demos_v0314.py`)
# =============================================================================
def main() -> int:
    tests = [
        ("test_demo1_crc_checked_driver_constant_time_refusal", test_demo1_crc_checked_driver_constant_time_refusal),
        ("test_demo2_two_led_optical_boot", test_demo2_two_led_optical_boot),
        ("test_demo3_acoustic_fsk_and_room_echo", test_demo3_acoustic_fsk_and_room_echo),
        ("test_demo4_8b10b_serdes_tx_rx", test_demo4_8b10b_serdes_tx_rx),
    ]
    print("=" * 78)
    print("  BRAAVOS v0.3.14 — 4 Creative Zero-RTL Showcase Demos (Frozen 5c15dbb Silicon)")
    print("=" * 78)
    failures = 0
    for name, fn in tests:
        t0 = time.monotonic()
        try:
            fn()
            dt = time.monotonic() - t0
            print(f"  [PASS] {name} ({dt:.2f}s)")
        except Exception as exc:
            dt = time.monotonic() - t0
            failures += 1
            print(f"  [FAIL] {name} ({dt:.2f}s): {exc}")
    _write_summary_json()
    elapsed = time.monotonic() - _START_TIME
    print("-" * 78)
    print(f"  Result: {len(tests) - failures}/{len(tests)} PASSED in {elapsed:.2f}s")
    print(f"  Report: {RESULTS_JSON}")
    print("=" * 78)
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
