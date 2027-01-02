#!/usr/bin/env python3
"""Host-Disconnected Stateful 4-Port Concurrent Live Challenge + Deliberate Overload/Recovery Trial (v0.4.1).

Live `iverilog` + `cocotb` verification on unmodified `tt_um_lucasew0_braavos_v02`
v0.4.1 RTL + IHP 512x16 SRAM behavioral macros at 60 MHz.

Stage 1 — Frozen Autonomous 4-Port Run (0 Host SPI Clocks After Arming):
  1. Compiles and SHA-256 hashes all 4 VLIW thread images + Byte Engine firmware
     BEFORE the independent external peer chooses its unpredictable transaction
     sequence (proving zero hardcoded peer data in the frozen binaries).
  2. Loads all images via Host SPI, arms all 4 threads + Byte Engine atomically,
     then disconnects Host SPI completely (`HOST_CS_N = 1`, `HOST_SCK = 0`,
     asserting `host_spi_clocks_during_run == 0` and `host_spi_csn_low_cycles == 0`).
  3. Simultaneously executes 4 genuinely overlapping protocols on live v0.4.1 RTL:
     - Port A (Thread 0 + Byte Engine + HW CRC0/CRC1, Open-Drain TX on `uio[0]`):
       Stateful Bidirectional Tagged Register + Integrity Check. Independent peer
       drives an unpredictable sequence:
         (a) Valid tagged WRITE `(addr, val1, tag1, crc)` -> HW CRC0 check,
             commits `val1`, returns data-dependent ACK `(addr, tag1, val1 ^ tag1_16, rcrc)`
         (b) Malformed/corrupted WRITEs:
             (b1) Bad CRC WRITE -> rejected silently (`0` reply edges, `0` state overwrite)
             (b2) Truncated WRITE (4 bytes) -> rejected silently (`0` reply edges, `0` overwrite)
             (b3) Extra-byte WRITE (valid 6B + trailing byte) -> rejected silently (`0` reply edges, `0` overwrite)
         (c) Valid READ `(addr, tag2, crc)` -> autonomously replies with `val1`
         (d) Second valid tagged WRITE `(addr, val2, tag3, crc)` -> data-dependent ACK
             -> second valid READ `(addr, tag4, crc)` -> replies with `val2`.
     - Port B (Thread 1 + DMA CH0 -> SRAM #4):
       Asynchronous UART RX streaming continuously at nominal (600 kbps, 100 clks/bit)
       AND +2% clock drift (98 clks/bit), with deterministic bit-sample strobe on `uio[1]`.
     - Port C (Thread 2 + DMA CH1 -> SRAM #4):
       Continuous Full-Duplex Synchronous SPI Mode 0 peer exchange (`uio[2..4]`, `ui_in[2]`).
     - Port D (Thread 3):
       Continuous Asymmetric Pulse Train (4-channel PWM/PPM waveform on `uio[5]`, sync on `uo_out[0]`).
  4. Measures and asserts:
     - `0` Host SPI clocks & `0` CS_N-low cycles during the entire autonomous window
     - 100% simultaneous on-wire overlap across all 4 ports (cycles & microseconds)
     - Exact 0-cycle edge & OE equality of Ports B, C, and D against their matched
       solo baselines on the exact same v0.4.1 RTL
     - Explicit pin-to-pin latency timestamps for every Port A transaction
       (first ingress edge, last validated input edge, first reply edge, final reply edge,
       turnaround time, quiet windows) and `0` bus contention / `0` OD violations.

Stage 2 — Deliberate Overload & Observable Fault/Recovery Run:
  1. Separate live run with the same 4 active ports + pre-fault committed Port A state.
  2. Deliberately injects active Host SPI IMEM/CSR bursts AND intentional RX FIFO
     overflow on stressed Port C (`DROP_RX2 = 0x0040`), proving:
     - `CSR_FIFO_DROP_STAT (0x80F8)` latches sticky `DROP_RX2 (0x0040)`
     - Exact same-cycle hardware `set-wins-over-clear` when W1C collides with a live drop
     - Zero silent corruption of committed Port A register state during the fault storm.
  3. Recovers Port C DMA drain cleanly, clears `CSR_FIFO_DROP_STAT` to `0x0000`,
     disconnects Host SPI, and proves the next legal Port A WRITE commits **exactly once**
     with valid data-dependent ACK and follow-up READ returning the new value.

Usage:
  pytest -v v02/verif/test_host_disconnected_4port_v041.py
  python3 v02/verif/test_host_disconnected_4port_v041.py
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import random
import re
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_V01_SW_DIR = _REPO_ROOT / "sw"
_RTL_DIR = _V02_DIR / "rtl"
_SRC_DIR = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_THIS_DIR), str(_REPO_ROOT), str(_SW_DIR), str(_V01_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from braavos.byteasm import assemble as byte_assemble  # noqa: E402
import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

SYS_CLK_HZ = 60_000_000
CLK_US = 1_000_000.0 / SYS_CLK_HZ  # 1/60 us per clock

RESULTS_JSON = _THIS_DIR / "results" / "host_disconnected_4port_v041.json"
WORK_DIR = Path(tempfile.gettempdir()) / "braavos_v041_host_disconnected_4port"

# =============================================================================
# Protocol Constants & SRAM Maps (Fixed BEFORE Independent Peer Selection)
# =============================================================================
PORTA_BIT_CLKS = 48            # 1.25 Mbps @ 60 MHz (12 slots/bit in 4-slot wheel)
PORTA_OP_WRITE = 0x1
PORTA_OP_READ = 0x2
PORTA_RSP_WRITE_ACK = 0xA
PORTA_RSP_READ_DATA = 0xB

PORTB_NOM_BIT_CLKS = 100       # 600 kbps nominal (25 slots/bit)
PORTB_DRIFT_P2_BIT_CLKS = 98   # +2.04% baud clock drift (98 clks/bit)
PORTB_NUM_NOM_BYTES = 20
PORTB_NUM_DRIFT_BYTES = 20     # Total 40 bytes spanning 100% of Port A's autonomous window

PORTC_MOSI_FRAME = [0xD3, 0x4A, 0x9E, 0x65]
PORTC_HALF_BIT_CLKS = 32       # 64 clks/bit = 937.5 kHz SPI Mode 0

PORTD_EXPECTED_PULSES_CLKS: List[Tuple[int, int]] = [
    (64, 32),   # Pulse 0: Sync (66.7% duty)
    (32, 96),   # Pulse 1: Ch0  (25.0% duty)
    (80, 48),   # Pulse 2: Ch1  (62.5% duty)
    (48, 80),   # Pulse 3: Ch2  (37.5% duty)
]

CRC16_POLY_REFL = 0xA001
CRC16_INIT = 0xFFFF
CRC16_RESIDUE = 0xB001

# SRAM #3 (Byte Engine) memory map (512 x 16-bit words)
BE_RX_BUF_ADDR = 0x160         # 12 words: 0x160..0x16B
BE_TX_BUF_ADDR = 0x16C         # 4 words:  0x16C..0x16F
BE_REG_TABLE_ADDR = 0x170      # 16 persistent 16-bit registers: 0x170..0x17F
BE_STAT_BASE = 0x180           # 9 telemetry words: 0x180..0x188
#   +0: STAT_WRITES
#   +1: STAT_READS
#   +2: STAT_BAD_CRC
#   +3: STAT_TRUNC
#   +4: STAT_EXTRA
#   +5: STAT_BAD_OP
#   +6: STAT_LAST_ADDR
#   +7: STAT_LAST_VAL
#   +8: STAT_LAST_CRC0

# SRAM #4 (LA SRAM, dedicated to Ext2 DMA CH0 & CH1 while LA is idle -> 0 BE contention)
DMA0_PORTB_BASE = 0x000
DMA0_PORTB_LEN = 64
DMA1_PORTC_BASE = 0x080
DMA1_PORTC_LEN = 256

# Pin Map (100% conflict-free):
#   Host SPI : ui_in[7]=SCK, ui_in[6]=CSN, ui_in[5]=MOSI, uo_out[7]=MISO
#   Port A   : ui_in[0]=PORTA_RX (src 16), uio[0]=PORTA_TX (Open-Drain, PIN_OD_MASK[0]=1)
#   Port B   : ui_in[1]=PORTB_RX (src 17), uio[1]=PORTB_STROBE (push-pull byte/bit capture strobe)
#   Port C   : uio[2]=MOSI, uio[3]=SCLK, uio[4]=CSN, ui_in[2]=MISO (src 18)
#   Port D   : uio[5]=PORTD_PWM (asymmetric pulse train), uo_out[0]=PORTD_SYNC

PEER_CHALLENGE_NONCE = "braavos_v041_u5_independent_peer_challenge_2026"


# =============================================================================
# CRC-16/USB Reference Helpers
# =============================================================================
def crc16_usb_raw(data: Sequence[int], init: int = CRC16_INIT, poly: int = CRC16_POLY_REFL) -> int:
    """Reflected CRC-16/USB shift register matching `src/braavos_crc.v`."""
    c = init & 0xFFFF
    for byte in data:
        b = byte & 0xFF
        for i in range(8):
            fb = (c ^ ((b >> i) & 1)) & 1
            c = (c >> 1) ^ (poly if fb else 0)
    return c & 0xFFFF


def crc16_usb_fcs(data: Sequence[int]) -> int:
    return crc16_usb_raw(data) ^ 0xFFFF


def build_porta_req_frame(
    op: int,
    addr: int,
    tag: int,
    val16: int = 0,
    *,
    corrupt_crc_xor: int = 0,
    truncate_len: Optional[int] = None,
    extra_bytes: Sequence[int] = (),
) -> List[int]:
    """Build a 6-byte Port A request frame (or malformed bad-CRC / truncated / extra-byte frame)."""
    cmd = ((op & 0xF) << 4) | (addr & 0xF)
    body = [cmd, tag & 0xFF, val16 & 0xFF, (val16 >> 8) & 0xFF]
    fcs = crc16_usb_fcs(body) ^ (corrupt_crc_xor & 0xFFFF)
    frame = body + [fcs & 0xFF, (fcs >> 8) & 0xFF]
    if truncate_len is not None:
        return frame[:truncate_len]
    if extra_bytes:
        return frame + [b & 0xFF for b in extra_bytes]
    return frame


def expected_porta_reply_frame(op: int, addr: int, tag: int, val16: int) -> List[int]:
    """Independent oracle for Port A's 6-byte data-dependent reply frame."""
    tag8 = tag & 0xFF
    if op == PORTA_OP_WRITE:
        tag16 = (tag8 << 8) | tag8
        rval = (val16 ^ tag16) & 0xFFFF
        rsp_hdr = (PORTA_RSP_WRITE_ACK << 4) | (addr & 0xF)
    elif op == PORTA_OP_READ:
        rval = val16 & 0xFFFF
        rsp_hdr = (PORTA_RSP_READ_DATA << 4) | (addr & 0xF)
    else:
        raise ValueError(f"Unsupported op {op}")
    body = [rsp_hdr, tag8, rval & 0xFF, (rval >> 8) & 0xFF]
    fcs = crc16_usb_fcs(body)
    return body + [fcs & 0xFF, (fcs >> 8) & 0xFF]


# =============================================================================
# Frozen Firmware Builders (Zero Peer Inputs — Compiled & Hashed First!)
# =============================================================================
def _pack_shift(tx_bits: int = 8, rx_bits: int = 8, lsb: int = 0, autopull: int = 0, autopush: int = 0) -> int:
    return (
        ((tx_bits - 1) & 0xF)
        | (((rx_bits - 1) & 0xF) << 4)
        | ((lsb & 1) << 8)
        | ((autopull & 1) << 9)
        | ((autopush & 1) << 10)
    )


def _pack_lanecfg(od_mask: int = 0, init_out: int = 0, init_oe: int = 0, clc_mask: int = 0) -> int:
    return (
        (od_mask & 0xF)
        | ((init_out & 0xF) << 4)
        | ((init_oe & 0xF) << 8)
        | ((clc_mask & 0xF) << 12)
    )


def _pack_lanein(l0: int = 0, l1: int = 0) -> int:
    return ((l1 & 0x1F) << 8) | (l0 & 0x1F)


def _pack_crc_cfg(
    *,
    width: int = 16,
    reflect: int = 1,
    tap_en: int = 0,
    tid: int = 0,
    is_rx: int = 0,
    feed_lsb: int = 1,
) -> int:
    return (
        ((width - 1) & 0x1F)
        | ((reflect & 1) << 5)
        | ((tap_en & 1) << 6)
        | ((tid & 3) << 7)
        | ((is_rx & 1) << 9)
        | ((feed_lsb & 1) << 10)
    )


def _emit_slots(asm: V02Asm, slots: int, **kw: Any) -> None:
    rem = slots
    while rem > 0:
        chunk = min(8, rem)
        asm.insn(dly=chunk - 1, **kw)
        rem -= chunk


def build_thread0_porta() -> V02Asm:
    """Thread 0 (Port A): Bidirectional 1.25 Mbps UART 8N1 (48 clks/bit = 12 slots/bit).
    RX on ui_in[0] with EOF idle-timeout framing (catches valid 6B, truncated <6B,
    and extra-byte >6B frames!) + live HW CRC0 bit tap.
    TX on uio[0] (Open-Drain, PIN_OD_MASK[0]=1) driven from T0 TX FIFO.
    """
    asm = V02Asm()
    # Startup settle (16 slots = 64 clks) so all activity starts strictly after CSN=1
    _emit_slots(asm, 16, tx="TX_C1", oe="OE_L0_DRV")

    asm.label("idle_loop")
    asm.jpin(0, 0, "rx_sof", tx="TX_C1", oe="OE_L0_DRV")    # 1 slot: start bit?
    asm.jflag(D.JF_TX_NEMPTY, "tx_byte", tx="TX_C1")        # 1 slot: reply byte queued?
    asm.jmp("idle_loop", tx="TX_C1")                        # 1 slot

    # RX start of frame: reset RSR and HW CRC0, wait 15 slots (+1 rpt = 16 slots = 64 clks)
    # to land at 66..78 clks after external falling edge (ideal bit 0 center = 72 clks).
    asm.label("rx_sof")
    asm.insn(rx="RX_CLR", crc="CRC_INIT", dly=7)            # 8 slots
    asm.insn(dly=5)                                         # 6 slots
    asm.label("rx_byte_bits")
    asm.rpt(2, 8)                                           # 1 slot (+1 prior = 16 slots)
    asm.insn(rx="SAMP_L0", crc="CRC_RX", dly=5)             # 6 slots (sample + live CRC0 tap; autopush on bit 7)
    asm.insn(dly=5)                                         # 6 slots (12 slots = 48 clks/bit exact)

    # End of rpt lands at ~452 clks (squarely inside stop bit [432..480]!).
    # Poll up to 48 slots (192 clks = 4 bit-times) for next byte start bit; else EOF!
    asm.set_x(24)                                           # 1 slot
    asm.label("wait_next_start")
    asm.jpin(0, 0, "rx_next_byte")                          # 1 slot
    asm.jnz_x("wait_next_start")                            # 1 slot

    # Inter-frame idle gap elapsed -> assert EOF interrupt to Byte Engine!
    asm.irq(0)
    asm.jmp("idle_loop")

    asm.label("rx_next_byte")
    # Caught next start bit 2..10 clks after falling edge -> wait 15 slots (+1 rpt = 16 slots = 64 clks)
    asm.insn(dly=7)                                         # 8 slots
    asm.insn(dly=4)                                         # 5 slots
    asm.jmp("rx_byte_bits")                                 # 1 slot (+1 rpt = 15..16 slots -> 66..74 clks)

    # TX reply byte from T0 TX FIFO onto uio[0] (Open-Drain UART 8N1, 48 clks/bit)
    asm.label("tx_byte")
    asm.insn(tx="TX_PULL", oe="OE_L0_DRV")                  # 1 slot
    asm.insn(tx="TX_C0", dly=7)                             # 8 slots (start bit = 0)
    asm.insn(tx="TX_C0", dly=2)                             # 3 slots
    asm.rpt(2, 8)                                           # 1 slot -> 12 slots = 48 clks exact!
    asm.insn(tx="TX_TSR", dly=5)                            # 6 slots
    asm.insn(dly=5)                                         # 6 slots -> 12 slots = 48 clks/bit exact!
    asm.insn(tx="TX_C1", dly=7)                             # 8 slots (stop bit = 1)
    asm.insn(tx="TX_C1", dly=3)                             # 4 slots -> 12 slots = 48 clks stop bit
    asm.jflag(D.JF_TX_NEMPTY, "tx_byte", tx="TX_C1")        # chain next reply byte immediately
    asm.jmp("idle_loop", tx="TX_C1")
    return asm


def build_thread1_portb() -> V02Asm:
    """Thread 1 (Port B): Async UART 8N1 RX @ 600 kbps nominal (100 clks/bit = 25 slots/bit).
    Tolerates nominal and +2% clock drift (98 clks/bit) via per-byte start-bit resync.
    Autopushes received bytes to T1 RX FIFO -> Ext2 DMA CH0 -> SRAM #4.
    Drives deterministic bit-sample strobe on uio[1] (lane 0) for 0-cycle solo equality proof.
    """
    asm = V02Asm()
    # Startup settle (16 slots = 64 clks) so all edges occur strictly after CSN=1
    _emit_slots(asm, 16, tx="TX_C1", oe="OE_L0_DRV")

    asm.label("rx_wait_idle")
    asm.wait("PIN_1", 0, tx="TX_C1", oe="OE_L0_DRV")
    asm.wait("PIN_0", 0, rx="RX_CLR", tx="TX_C0")           # Start-bit falling edge -> strobe LOW
    # Wait 35 slots (+1 rpt = 36 slots = 144 clks) -> bit 0 sampled at 146..150 clks
    # (nominal center = 150 clks, +2% drift center = 147 clks; bit 7 margin >= 32 clks on both sides!)
    _emit_slots(asm, 35, tx="TX_C0")
    asm.rpt(4, 8)                                           # 1 slot
    asm.insn(rx="SAMP_L0", tx="TX_TOG", dly=7)              # 8 slots (sample + toggle strobe; autopush on bit 7)
    asm.insn(dly=7)                                         # 8 slots
    asm.insn(dly=7)                                         # 8 slots
    asm.insn(dly=0)                                         # 1 slot -> 25 slots = 100 clks/bit exact!
    asm.jmp("rx_wait_idle", tx="TX_C1")
    return asm


def build_thread2_portc() -> V02Asm:
    """Thread 2 (Port C): Continuous Full-Duplex Synchronous SPI Mode 0 (CPOL=0, CPHA=0).
    Drives MOSI (uio[2], lane 0), SCLK (uio[3], lane 1), CSN (uio[4], lane 3) and
    simultaneously samples MISO (ui_in[2], lane 2 in) on every SCLK rising edge ->
    autopush to T2 RX FIFO -> Ext2 DMA CH1 -> SRAM #4.
    """
    asm = V02Asm()
    # Startup settle (16 slots = 64 clks) with CSN=1, SCLK=0, MOSI=0
    _emit_slots(asm, 16, tx="TX_C0", ss="SS_L3_1", oe="OE_L0_DRV")

    asm.label("spi_frame")
    # Assert CSN=0, clear RSR, hold 4 slots = 16 clks setup
    asm.insn(tx="TX_C0", ss="SS_L3_0", rx="RX_CLR", oe="OE_L0_DRV", dly=3)
    for byte in PORTC_MOSI_FRAME:
        for bit_idx in range(7, -1, -1):
            bit = (byte >> bit_idx) & 1
            tx_op = "TX_C1" if bit else "TX_C0"
            # SCLK=0: present MOSI; peer updates MISO on CSN/SCLK falling edge (8 slots = 32 clks)
            asm.insn(tx=tx_op, ss="SS_L1_0", dly=7)
            # SCLK=1: sample MISO via RX_SAMP_L2 (autopush on bit 0!) (8 slots = 32 clks)
            asm.insn(rx="SAMP_L2", ss="SS_L1_1", dly=7)
    # Deassert SCLK=0, then CSN=1 with inter-frame idle gap
    asm.insn(tx="TX_C0", ss="SS_L1_0", dly=3)
    asm.insn(ss="SS_L3_1", dly=7)
    asm.jmp("spi_frame", dly=7)
    return asm


def build_thread3_portd() -> V02Asm:
    """Thread 3 (Port D): Continuous Asymmetric Pulse Train (4-channel PWM/PPM generator).
    Drives uio[5] (lane 0) with 4 distinct asymmetric duty cycles (66.7%, 25%, 62.5%, 37.5%)
    and uo_out[0] (lane 1) as frame sync marker.
    """
    asm = V02Asm()
    # Startup settle (16 slots = 64 clks) at LOW so all edges occur strictly after CSN=1
    _emit_slots(asm, 16, tx="TX_C0", ss="SS_L1_0", oe="OE_L0_DRV")

    asm.label("ppm_frame")
    # Pulse 0 (Sync): HIGH 16 slots (64 clks, SYNC=1), LOW 8 slots (32 clks, SYNC=0)
    _emit_slots(asm, 16, tx="TX_C1", ss="SS_L1_1", oe="OE_L0_DRV")
    _emit_slots(asm, 8, tx="TX_C0", ss="SS_L1_0")
    # Pulse 1 (Ch0): HIGH 8 slots (32 clks), LOW 24 slots (96 clks)
    _emit_slots(asm, 8, tx="TX_C1")
    _emit_slots(asm, 24, tx="TX_C0")
    # Pulse 2 (Ch1): HIGH 20 slots (80 clks), LOW 12 slots (48 clks)
    _emit_slots(asm, 20, tx="TX_C1")
    _emit_slots(asm, 12, tx="TX_C0")
    # Pulse 3 (Ch2): HIGH 12 slots (48 clks), LOW 20 slots (80 clks; final slot is jmp)
    _emit_slots(asm, 12, tx="TX_C1")
    _emit_slots(asm, 19, tx="TX_C0")
    asm.jmp("ppm_frame", tx="TX_C0")
    return asm


def build_byte_engine_porta() -> List[int]:
    """Byte Engine firmware for Port A stateful tagged register bank + HW CRC0/CRC1.

    Completely data-independent: zero peer addresses, values, or tags are baked in!
    - Enforces exact 6-byte frame length (rejects both truncated <6B and extra-byte >6B silently)
    - Enforces HW CRC0 magic residue 0xB001 (rejects bad-CRC frames silently)
    - WRITE (op=1): commits 16-bit value to REG_TABLE[addr], returns data-dependent
      ACK encoding (addr, tag, val ^ ((tag<<8)|tag)) protected by HW CRC1
    - READ  (op=2): returns committed REG_TABLE[addr] protected by HW CRC1
    """
    consts = {
        "T0_CTRL": 0x00,
        "T0_TXDATA": 0x07,
        "T0_RXDATA": 0x08,
        "CRC0_VAL_LO": D.CRC0_BASE + 5,
        "CRC1_CFG": D.CRC1_BASE + 0,
        "CRC1_VAL_LO": D.CRC1_BASE + 5,
        "CRC1_FEED": D.CRC1_BASE + 7,
        "RX_BUF": BE_RX_BUF_ADDR,
        "TX_BUF": BE_TX_BUF_ADDR,
        "REG_TABLE": BE_REG_TABLE_ADDR,
        "STAT_BASE": BE_STAT_BASE,
    }
    src = """
    ; Permanent registers:
    ;   r5 = STAT_BASE (0x180)
    ;   r6 = rx_cnt for current frame
    li r5, STAT_BASE
    ldi r6, 0
    ; Clear telemetry counters (0..8)
    st r0, [r5+0]           ; STAT_WRITES
    st r0, [r5+1]           ; STAT_READS
    st r0, [r5+2]           ; STAT_BAD_CRC
    st r0, [r5+3]           ; STAT_TRUNC
    st r0, [r5+4]           ; STAT_EXTRA
    st r0, [r5+5]           ; STAT_BAD_OP
    st r0, [r5+6]           ; STAT_LAST_ADDR
    st r0, [r5+7]           ; STAT_LAST_VAL
    st r0, [r5+8]           ; STAT_LAST_CRC0
    ; Clear 16-entry persistent register bank
    li r1, REG_TABLE
    ldi r2, 16
clr_regs:
    st r0, [r1+0]
    addi r1, r1, 1
    addi r2, r2, -1
    bne clr_regs

main_loop:
    ; Drain any available RX byte from Thread 0 RX FIFO
    in r1, T0_CTRL
    andi r1, 0x10           ; bit 4 = rxf_empty
    bne check_eof
    in r2, T0_RXDATA
    mov r3, r6
    cmpi r3, 12
    bcc rx_skip_store       ; cap RX_BUF write at 12, keep counting rx_cnt
    li r4, RX_BUF
    add r4, r6
    st r2, [r4+0]
rx_skip_store:
    addi r6, r6, 1
    b main_loop

check_eof:
    in r1, T0_CTRL
    andi r1, 0x40           ; bit 6 = t_irq[0] (EOF idle timeout)
    beq main_loop

    ; Drain any final byte still sitting in T0 RX FIFO before evaluating frame
drain_final:
    in r1, T0_CTRL
    andi r1, 0x10
    bne eof_ready
    in r2, T0_RXDATA
    mov r3, r6
    cmpi r3, 12
    bcc drain_skip
    li r4, RX_BUF
    add r4, r6
    st r2, [r4+0]
drain_skip:
    addi r6, r6, 1
    b drain_final

eof_ready:
    ; W1C t_irq[0], keep t_running[0]=1
    ldi r1, 0x41
    out r1, T0_CTRL

    ; Check exact frame length == 6
    mov r1, r6
    cmpi r1, 0
    beq frame_done_tramp
    cmpi r1, 6
    beq len_ok
    bcs handle_trunc        ; r6 < 6 -> truncated frame
    ; r6 > 6 -> extra-byte frame: reject silently!
    ld r1, [r5+4]
    addi r1, r1, 1
    st r1, [r5+4]
    b frame_done_tramp

handle_trunc:
    ld r1, [r5+3]
    addi r1, r1, 1
    st r1, [r5+3]
    b frame_done_tramp

frame_done_tramp:
    ldi r6, 0
    jal r0, main_loop

len_ok:
    ; Verify HW CRC0 residue == 0xB001
    in r1, CRC0_VAL_LO
    st r1, [r5+8]
    li r2, 0xB001
    sub r1, r2
    bne handle_bad_crc

    ; Decode header: byte0 = (op<<4) | addr
    li r7, RX_BUF
    ld r1, [r7+0]
    mov r2, r1
    andi r2, 0x0F           ; r2 = addr (0..15)
    shri r1, 4              ; r1 = op
    cmpi r1, 1
    beq do_write
    cmpi r1, 2
    beq do_read

    ; Unknown opcode -> reject silently
    ld r1, [r5+5]
    addi r1, r1, 1
    st r1, [r5+5]
    b frame_done_tramp

handle_bad_crc:
    ld r1, [r5+2]
    addi r1, r1, 1
    st r1, [r5+2]
    b frame_done_tramp

do_write:
    ; val16 = RX_BUF[2] | (RX_BUF[3] << 8)
    ld r3, [r7+2]
    ld r4, [r7+3]
    shli r4, 8
    or r3, r4
    ; Commit REG_TABLE[addr] = val16
    li r4, REG_TABLE
    add r4, r2
    st r3, [r4+0]
    ; Update telemetry: STAT_WRITES++, STAT_LAST_ADDR, STAT_LAST_VAL
    ld r4, [r5+0]
    addi r4, r4, 1
    st r4, [r5+0]
    st r2, [r5+6]
    st r3, [r5+7]
    ; Compute data-dependent ACK value: val16 ^ ((tag << 8) | tag)
    ld r1, [r7+1]           ; r1 = tag
    mov r4, r1
    shli r4, 8
    or r4, r1               ; r4 = tag16
    xor r3, r4              ; r3 = val16 ^ tag16
    ; rsp_hdr = 0xA0 | addr
    ldi r4, 0xA0
    or r4, r2
    li r7, TX_BUF
    st r4, [r7+0]
    st r1, [r7+1]
    mov r4, r3
    andi r4, 0xFF
    st r4, [r7+2]
    shri r3, 8
    st r3, [r7+3]
    b send_reply

do_read:
    ; Load committed REG_TABLE[addr]
    li r4, REG_TABLE
    add r4, r2
    ld r3, [r4+0]
    ; Update telemetry: STAT_READS++, STAT_LAST_ADDR
    ld r4, [r5+1]
    addi r4, r4, 1
    st r4, [r5+1]
    st r2, [r5+6]
    ; rsp_hdr = 0xB0 | addr
    ld r1, [r7+1]           ; r1 = tag
    ldi r4, 0xB0
    or r4, r2
    li r7, TX_BUF
    st r4, [r7+0]
    st r1, [r7+1]
    mov r4, r3
    andi r4, 0xFF
    st r4, [r7+2]
    shri r3, 8
    st r3, [r7+3]

send_reply:
    ; Compute HW CRC1 over TX_BUF[0..3]
    li r1, 0xFFFF
    out r1, CRC1_VAL_LO
    li r3, TX_BUF
    ld r1, [r3+0]
    call crc1_feed_byte
    ld r1, [r3+1]
    call crc1_feed_byte
    ld r1, [r3+2]
    call crc1_feed_byte
    ld r1, [r3+3]
    call crc1_feed_byte
    in r4, CRC1_VAL_LO
    li r1, 0xFFFF
    xor r4, r1              ; r4 = final CRC-16/USB FCS
    ; Push 6 reply bytes to T0 TX FIFO
    ld r1, [r3+0]
    call tx_push_byte
    ld r1, [r3+1]
    call tx_push_byte
    ld r1, [r3+2]
    call tx_push_byte
    ld r1, [r3+3]
    call tx_push_byte
    mov r1, r4
    andi r1, 0xFF
    call tx_push_byte
    mov r1, r4
    shri r1, 8
    call tx_push_byte
    ldi r6, 0
    jal r0, main_loop

crc1_feed_byte:
    out r1, CRC1_FEED
crc1_wait:
    in r2, CRC1_CFG
    add r2, r0              ; bit 15 busy -> N flag
    bmi crc1_wait
    ret

tx_push_byte:
    in r2, T0_CTRL
    andi r2, 0x08           ; bit 3 = txf_full
    bne tx_push_byte
    out r1, T0_TXDATA
    ret
"""
    words, _ = byte_assemble(src, origin=0, consts=consts)
    assert len(words) < BE_RX_BUF_ADDR, (
        f"Byte Engine code ({len(words)} words) overlaps BE_RX_BUF_ADDR ({BE_RX_BUF_ADDR:#x})"
    )
    return words


def _sha256_u16(words: Sequence[int]) -> str:
    raw = b"".join((w & 0xFFFF).to_bytes(2, "little") for w in words)
    return hashlib.sha256(raw).hexdigest()


@dataclass(frozen=True)
class FrozenFirmwareBundle:
    """All 4 VLIW thread images + Byte Engine image, compiled & hashed BEFORE peer choice."""

    t0_words: Tuple[int, ...]
    t1_words: Tuple[int, ...]
    t2_words: Tuple[int, ...]
    t3_words: Tuple[int, ...]
    be_words: Tuple[int, ...]
    t0_sha256: str
    t1_sha256: str
    t2_sha256: str
    t3_sha256: str
    be_sha256: str
    bundle_sha256: str
    compiled_ns: int

    def to_receipt_dict(self) -> Dict[str, Any]:
        return {
            "compiled_before_peer_choice": True,
            "thread0_porta": {
                "instructions": len(self.t0_words) // 2,
                "u16_words": len(self.t0_words),
                "sha256": self.t0_sha256,
            },
            "thread1_portb": {
                "instructions": len(self.t1_words) // 2,
                "u16_words": len(self.t1_words),
                "sha256": self.t1_sha256,
            },
            "thread2_portc": {
                "instructions": len(self.t2_words) // 2,
                "u16_words": len(self.t2_words),
                "sha256": self.t2_sha256,
            },
            "thread3_portd": {
                "instructions": len(self.t3_words) // 2,
                "u16_words": len(self.t3_words),
                "sha256": self.t3_sha256,
            },
            "byte_engine_porta": {
                "u16_words": len(self.be_words),
                "sha256": self.be_sha256,
            },
            "frozen_bundle_sha256": self.bundle_sha256,
        }


def compile_and_hash_frozen_bundle() -> FrozenFirmwareBundle:
    """Step 1: Compile and hash ALL 5 images strictly before any peer sequence exists."""
    t0_w = tuple(build_thread0_porta().to_u16_words())
    t1_w = tuple(build_thread1_portb().to_u16_words())
    t2_w = tuple(build_thread2_portc().to_u16_words())
    t3_w = tuple(build_thread3_portd().to_u16_words())
    be_w = tuple(build_byte_engine_porta())

    # Sanity check per-thread code SRAM depth (128 insns = 256 u16 words)
    for name, w in (("t0", t0_w), ("t1", t1_w), ("t2", t2_w), ("t3", t3_w)):
        assert len(w) <= D.THREAD_CODE * 2, f"{name} exceeds 128 instructions ({len(w)//2})"

    h0 = _sha256_u16(t0_w)
    h1 = _sha256_u16(t1_w)
    h2 = _sha256_u16(t2_w)
    h3 = _sha256_u16(t3_w)
    hbe = _sha256_u16(be_w)
    bundle_h = hashlib.sha256(f"{h0}:{h1}:{h2}:{h3}:{hbe}".encode("ascii")).hexdigest()
    return FrozenFirmwareBundle(
        t0_words=t0_w,
        t1_words=t1_w,
        t2_words=t2_w,
        t3_words=t3_w,
        be_words=be_w,
        t0_sha256=h0,
        t1_sha256=h1,
        t2_sha256=h2,
        t3_sha256=h3,
        be_sha256=hbe,
        bundle_sha256=bundle_h,
        compiled_ns=time.monotonic_ns(),
    )


def generate_independent_peer_sequence(bundle: FrozenFirmwareBundle) -> Dict[str, Any]:
    """Step 2 (strictly AFTER firmware compilation & hashing): Independent peer picks
    its unpredictable transaction sequence for Stage 1 and Stage 2.
    """
    peer_chosen_ns = time.monotonic_ns()
    assert peer_chosen_ns >= bundle.compiled_ns

    seed_bytes = hashlib.sha256(
        f"{PEER_CHALLENGE_NONCE}:{bundle.bundle_sha256}".encode("ascii")
    ).digest()
    rng = random.Random(int.from_bytes(seed_bytes[:8], "little"))

    # Pick unpredictable register address, values, and tags (avoiding trivial 0x0000/0xFFFF)
    addr_s1 = rng.randint(2, 13)
    val1 = rng.randint(0x1200, 0xEFFF)
    val2 = rng.randint(0x1200, 0xEFFF)
    while val2 == val1:
        val2 = rng.randint(0x1200, 0xEFFF)

    val_bad_crc = (val1 ^ 0x5A3C) & 0xFFFF
    val_bad_trunc = (val1 ^ 0xA5C3) & 0xFFFF
    val_bad_extra = (val1 ^ 0x3C5A) & 0xFFFF
    extra_trailing_byte = rng.randint(0x11, 0xEE)

    tags = [rng.randint(0x11, 0xFE) for _ in range(7)]

    # Verify NONE of the peer's chosen unpredictable 16-bit values appear in frozen BE binary
    be_word_set = set(bundle.be_words)
    assert val1 not in be_word_set and val2 not in be_word_set

    stage1_porta_txns = [
        {
            "name": "s1_a_valid_write_1",
            "kind": "valid_write",
            "op": PORTA_OP_WRITE,
            "addr": addr_s1,
            "tag": tags[0],
            "val16": val1,
            "wire_bytes": build_porta_req_frame(PORTA_OP_WRITE, addr_s1, tags[0], val1),
            "expect_reply": True,
            "expected_reply": expected_porta_reply_frame(PORTA_OP_WRITE, addr_s1, tags[0], val1),
        },
        {
            "name": "s1_b1_malformed_bad_crc_write",
            "kind": "malformed_bad_crc",
            "op": PORTA_OP_WRITE,
            "addr": addr_s1,
            "tag": tags[1],
            "val16": val_bad_crc,
            "wire_bytes": build_porta_req_frame(
                PORTA_OP_WRITE, addr_s1, tags[1], val_bad_crc, corrupt_crc_xor=0x00A5
            ),
            "expect_reply": False,
            "expected_reply": [],
        },
        {
            "name": "s1_b2_malformed_truncated_write",
            "kind": "malformed_truncated",
            "op": PORTA_OP_WRITE,
            "addr": addr_s1,
            "tag": tags[2],
            "val16": val_bad_trunc,
            "wire_bytes": build_porta_req_frame(
                PORTA_OP_WRITE, addr_s1, tags[2], val_bad_trunc, truncate_len=4
            ),
            "expect_reply": False,
            "expected_reply": [],
        },
        {
            "name": "s1_b3_malformed_extra_byte_write",
            "kind": "malformed_extra_byte",
            "op": PORTA_OP_WRITE,
            "addr": addr_s1,
            "tag": tags[3],
            "val16": val_bad_extra,
            "wire_bytes": build_porta_req_frame(
                PORTA_OP_WRITE,
                addr_s1,
                tags[3],
                val_bad_extra,
                extra_bytes=[extra_trailing_byte],
            ),
            "expect_reply": False,
            "expected_reply": [],
        },
        {
            "name": "s1_c_valid_read_verify_val1",
            "kind": "valid_read",
            "op": PORTA_OP_READ,
            "addr": addr_s1,
            "tag": tags[4],
            "val16": val1,
            "wire_bytes": build_porta_req_frame(PORTA_OP_READ, addr_s1, tags[4], 0x0000),
            "expect_reply": True,
            "expected_reply": expected_porta_reply_frame(PORTA_OP_READ, addr_s1, tags[4], val1),
        },
        {
            "name": "s1_d1_valid_write_2",
            "kind": "valid_write",
            "op": PORTA_OP_WRITE,
            "addr": addr_s1,
            "tag": tags[5],
            "val16": val2,
            "wire_bytes": build_porta_req_frame(PORTA_OP_WRITE, addr_s1, tags[5], val2),
            "expect_reply": True,
            "expected_reply": expected_porta_reply_frame(PORTA_OP_WRITE, addr_s1, tags[5], val2),
        },
        {
            "name": "s1_d2_valid_read_verify_val2",
            "kind": "valid_read",
            "op": PORTA_OP_READ,
            "addr": addr_s1,
            "tag": tags[6],
            "val16": val2,
            "wire_bytes": build_porta_req_frame(PORTA_OP_READ, addr_s1, tags[6], 0x0000),
            "expect_reply": True,
            "expected_reply": expected_porta_reply_frame(PORTA_OP_READ, addr_s1, tags[6], val2),
        },
    ]

    # Port B: 16 nominal + 16 +2%-drifted unpredictable UART bytes
    portb_nom_bytes = [rng.randint(0x01, 0xFE) for _ in range(PORTB_NUM_NOM_BYTES)]
    portb_drift_bytes = [rng.randint(0x01, 0xFE) for _ in range(PORTB_NUM_DRIFT_BYTES)]

    # Port C: 256-byte pool of unpredictable peer MISO bytes for continuous SPI Mode 0
    portc_miso_pool = [rng.randint(0x01, 0xFE) for _ in range(256)]

    # Stage 2 peer values (separate unpredictable address/values/tags)
    addr_s2 = (addr_s1 + 3) % 14 + 1
    val_pre = rng.randint(0x1300, 0xEFFE)
    val_post = rng.randint(0x1300, 0xEFFE)
    while val_post == val_pre:
        val_post = rng.randint(0x1300, 0xEFFE)
    assert val_pre not in be_word_set and val_post not in be_word_set
    s2_tags = [rng.randint(0x11, 0xFE) for _ in range(4)]

    stage2_porta = {
        "addr": addr_s2,
        "val_pre": val_pre,
        "val_post": val_post,
        "pre_write": {
            "name": "s2_pre_fault_write",
            "op": PORTA_OP_WRITE,
            "addr": addr_s2,
            "tag": s2_tags[0],
            "val16": val_pre,
            "wire_bytes": build_porta_req_frame(PORTA_OP_WRITE, addr_s2, s2_tags[0], val_pre),
            "expected_reply": expected_porta_reply_frame(PORTA_OP_WRITE, addr_s2, s2_tags[0], val_pre),
        },
        "post_read_pre_check": {
            "name": "s2_post_recovery_read_verify_uncorrupted",
            "op": PORTA_OP_READ,
            "addr": addr_s2,
            "tag": s2_tags[1],
            "val16": val_pre,
            "wire_bytes": build_porta_req_frame(PORTA_OP_READ, addr_s2, s2_tags[1], 0x0000),
            "expected_reply": expected_porta_reply_frame(PORTA_OP_READ, addr_s2, s2_tags[1], val_pre),
        },
        "post_write": {
            "name": "s2_post_recovery_legal_write",
            "op": PORTA_OP_WRITE,
            "addr": addr_s2,
            "tag": s2_tags[2],
            "val16": val_post,
            "wire_bytes": build_porta_req_frame(PORTA_OP_WRITE, addr_s2, s2_tags[2], val_post),
            "expected_reply": expected_porta_reply_frame(PORTA_OP_WRITE, addr_s2, s2_tags[2], val_post),
        },
        "post_read_final": {
            "name": "s2_post_recovery_read_verify_val_post",
            "op": PORTA_OP_READ,
            "addr": addr_s2,
            "tag": s2_tags[3],
            "val16": val_post,
            "wire_bytes": build_porta_req_frame(PORTA_OP_READ, addr_s2, s2_tags[3], 0x0000),
            "expected_reply": expected_porta_reply_frame(PORTA_OP_READ, addr_s2, s2_tags[3], val_post),
        },
    }

    return {
        "peer_chosen_after_firmware_freeze": True,
        "peer_values_absent_from_be_binary": True,
        "stage1_addr": addr_s1,
        "stage1_val1": val1,
        "stage1_val2": val2,
        "stage1_porta_txns": stage1_porta_txns,
        "portb_nom_bytes": portb_nom_bytes,
        "portb_drift_bytes": portb_drift_bytes,
        "portc_miso_pool": portc_miso_pool,
        "stage2_porta": stage2_porta,
    }


# =============================================================================
# Testbench Verilog Wrapper (Live Unmodified v0.4.1 RTL + IHP SRAM Macros)
# =============================================================================
TB_U5_VERILOG = r"""
`timescale 1ns/1ps
`default_nettype none

module tb_u5_v041;
  reg        clk = 1'b0;
  reg        rst_n = 1'b0;
  reg        ena = 1'b1;
  reg  [7:0] ui_in = 8'h47;   // CSN=1, SCK=0, MOSI=0; ui_in[2:0]=111 (UART/MISO idle high)
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  // External pin drivers on uio[7:0] (pull-ups default HIGH when undriven)
  reg  [7:0] uio_ext_oe     = 8'h00;
  reg  [7:0] uio_ext_val    = 8'h00;
  reg  [7:0] uio_ext_od_low = 8'h00;

  wire [7:0] dut_or_pullup = (uio_oe & uio_out) | (~uio_oe & 8'hFF);
  wire [7:0] uio_in = (uio_ext_oe & uio_ext_val) |
                      (~uio_ext_oe & (dut_or_pullup & ~uio_ext_od_low));

  tt_um_lucasew0_braavos_v02 u_dut (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );
endmodule
`default_nettype wire
"""


# =============================================================================
# Wire Decoders (Independent External Peer & Waveform Analyzers)
# =============================================================================
def decode_uart_bytes_from_edges(
    edges: Sequence[Tuple[int, int]],
    init_level: int,
    bit_clks: int,
    start_cyc: int,
    end_cyc: int,
) -> Tuple[List[int], List[Tuple[int, int]]]:
    """Decode 8N1 LSB-first UART bytes from `(cyc, val)` edge transitions in `[start_cyc, end_cyc]`.

    Returns `(decoded_bytes, byte_spans)` where each span is `(start_fall_cyc, stop_end_cyc)`.
    """
    # Filter edges inside window and reconstruct level at any cycle
    def level_at(t: int) -> int:
        lv = init_level
        for c, v in edges:
            if c <= t:
                lv = v
            else:
                break
        return lv

    window_edges = [(c, v) for c, v in edges if start_cyc <= c <= end_cyc]
    out_bytes: List[int] = []
    spans: List[Tuple[int, int]] = []
    cursor = start_cyc
    idx = 0
    while idx < len(window_edges):
        c, v = window_edges[idx]
        if c < cursor:
            idx += 1
            continue
        if v == 0:
            stop_sample_t = c + int(round(9.5 * bit_clks))
            if stop_sample_t > end_cyc:
                # Byte is still in flight; wait until stop bit completes
                break
            # Start bit falling edge at cycle c
            val = 0
            for b in range(8):
                sample_t = c + int(round((b + 1.5) * bit_clks))
                bit = level_at(sample_t)
                val |= (bit & 1) << b
            stop_bit = level_at(stop_sample_t)
            if stop_bit != 1:
                raise AssertionError(
                    f"UART framing error at start_cyc={c}: stop bit={stop_bit} (decoded={val:#04x})"
                )
            out_bytes.append(val)
            # Advance cursor past bit 7 into stop bit so we catch the next start bit cleanly
            cursor = c + int(round(9.2 * bit_clks))
            spans.append((c, c + int(round(10.0 * bit_clks))))
        idx += 1
    return out_bytes, spans


def verify_portd_asymmetric_pwm(
    pwm_edges: Sequence[Tuple[int, int]],
    expected_pulses: Sequence[Tuple[int, int]] = PORTD_EXPECTED_PULSES_CLKS,
) -> Dict[str, Any]:
    """Verify every complete HIGH/LOW pulse pair on Port D matches exact asymmetric widths."""
    # Find first rising edge (val == 1)
    start_idx = None
    for i, (_, v) in enumerate(pwm_edges):
        if v == 1:
            start_idx = i
            break
    if start_idx is None:
        return {"ok": False, "complete_pulses": 0, "complete_frames": 0, "mismatches": ["no_rising_edge"]}

    measured_pairs: List[Tuple[int, int]] = []
    i = start_idx
    while i + 2 < len(pwm_edges):
        c_rise, v0 = pwm_edges[i]
        c_fall, v1 = pwm_edges[i + 1]
        c_next_rise, v2 = pwm_edges[i + 2]
        if v0 == 1 and v1 == 0 and v2 == 1:
            measured_pairs.append((c_fall - c_rise, c_next_rise - c_fall))
        i += 2

    mismatches: List[str] = []
    n_pat = len(expected_pulses)
    for k, (hi_c, lo_c) in enumerate(measured_pairs):
        exp_hi, exp_lo = expected_pulses[k % n_pat]
        if (hi_c, lo_c) != (exp_hi, exp_lo):
            mismatches.append(f"pulse[{k}]: got ({hi_c},{lo_c}) != exp ({exp_hi},{exp_lo})")

    return {
        "ok": len(measured_pairs) >= n_pat * 10 and not mismatches,
        "complete_pulses": len(measured_pairs),
        "complete_frames": len(measured_pairs) // n_pat,
        "expected_pattern_clks": [list(p) for p in expected_pulses],
        "first_frame_measured_clks": [list(p) for p in measured_pairs[:n_pat]],
        "mismatches": mismatches[:10],
    }


def _edges_delta_vs_solo(
    solo_edges: Sequence[Tuple[int, int, int]],
    conc_edges: Sequence[Tuple[int, int, int]],
) -> Dict[str, Any]:
    """Compare two `(cyc, pin, val)` edge lists for exact 0-cycle equality."""
    exact = list(solo_edges) == list(conc_edges)
    max_delta = 0
    first_mismatch = None
    if not exact:
        n = min(len(solo_edges), len(conc_edges))
        for i in range(n):
            if solo_edges[i] != conc_edges[i]:
                if first_mismatch is None:
                    first_mismatch = {"index": i, "solo": solo_edges[i], "concurrent": conc_edges[i]}
                max_delta = max(max_delta, abs(solo_edges[i][0] - conc_edges[i][0]))
        if len(solo_edges) != len(conc_edges):
            max_delta = max(max_delta, 999_999)
            if first_mismatch is None:
                first_mismatch = {"len_solo": len(solo_edges), "len_concurrent": len(conc_edges)}
    return {
        "exact_equal": exact,
        "solo_count": len(solo_edges),
        "concurrent_count": len(conc_edges),
        "max_delta_clks": max_delta,
        "first_mismatch": first_mismatch,
    }


# =============================================================================
# LIVE COCOTB SIMULATION (executed inside iverilog/vvp when U5_COCOTB=1)
# =============================================================================
if os.environ.get("U5_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

    SCK, CSN, MOSI, MISO = 7, 6, 5, 7

    class HostAndWireBus:
        """Drives Host SPI (`ui_in[7:5]`) and independent external peer pins (`ui_in[4:0]`, `uio_ext_*`)."""

        def __init__(self, dut, half: int = 2):
            self.dut = dut
            self.half = half
            self.ui_host = 1 << CSN  # CSN=1, SCK=0, MOSI=0
            self.ui_proto = 0x1F     # All protocol inputs idle HIGH
            self.ext_oe = 0
            self.ext_val = 0
            self.ext_od_low = 0
            self.host_sck_edges_total = 0
            self.apply()

        def apply(self) -> None:
            self.dut.ui_in.value = (self.ui_host & 0xE0) | (self.ui_proto & 0x1F)
            self.dut.uio_ext_oe.value = self.ext_oe & 0xFF
            self.dut.uio_ext_val.value = self.ext_val & 0xFF
            self.dut.uio_ext_od_low.value = self.ext_od_low & 0xFF

        def disconnect_host_spi(self) -> None:
            self.ui_host = 1 << CSN  # HOST_CS_N = 1, HOST_SCK = 0, HOST_MOSI = 0
            self.apply()

        def set_ui_proto(self, bit: int, val: int) -> None:
            if val:
                self.ui_proto |= 1 << bit
            else:
                self.ui_proto &= ~(1 << bit)
            self.apply()

        def reset_peers(self) -> None:
            self.ui_proto = 0x1F
            self.ext_oe = 0
            self.ext_val = 0
            self.ext_od_low = 0
            self.apply()

        def _set_host(self, bit: int, val: int) -> None:
            if val:
                self.ui_host |= 1 << bit
            else:
                self.ui_host &= ~(1 << bit)
            self.apply()

        async def tick(self, n: int = 1) -> None:
            await ClockCycles(self.dut.clk, n)

        async def xfer(self, data: Sequence[int], half: Optional[int] = None) -> List[int]:
            h = self.half if half is None else half
            out: List[int] = []
            self._set_host(CSN, 0)
            await self.tick(h)
            for byte in data:
                rx = 0
                for i in range(7, -1, -1):
                    self._set_host(MOSI, (byte >> i) & 1)
                    await self.tick(h)
                    rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                    self._set_host(SCK, 1)
                    self.host_sck_edges_total += 1
                    await self.tick(h)
                    self._set_host(SCK, 0)
                out.append(rx)
            await self.tick(h)
            self._set_host(CSN, 1)
            await self.tick(h)
            return out

        async def write(self, addr: int, words) -> None:
            await self.xfer(L.encode_write_frame(addr, words), half=self.half)

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n), half=max(4, self.half))
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

    async def _hard_reset_dut(dut, bus: HostAndWireBus) -> None:
        bus.disconnect_host_spi()
        bus.reset_peers()
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 12)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 8)

    async def _configure_chip(
        dut,
        bus: HostAndWireBus,
        bundle: FrozenFirmwareBundle,
        *,
        enable_ports: Sequence[str],
    ) -> None:
        """Load selected frozen images + CSRs over Host SPI, ready for atomic TDM_CFG + G_CTRL arm."""
        en = set(enable_ports)
        # Ensure everything stopped & clean
        await bus.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9) | (1 << 10))
        await bus.write(D.csr_addr(D.EXT2_DMA_CTRL), 0x2)
        await bus.write(D.csr_addr(D.EXT2_DMA1_CTRL), 0x2)
        await bus.write(D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5))
        await bus.write(D.csr_addr(D.EXT1_BYPASS), 0xFFFF)
        await bus.write(D.csr_addr(D.FIFO_DROP_STAT), 0x0FFF)
        for p_idx in range(14):
            await bus.write(D.csr_addr(D.PINSEL_BASE + p_idx), 0)

        # Uniform 4-slot TDM wheel [0, 1, 2, 3] for BOTH solo and 4-way concurrent runs!
        _, w0, w1 = D.pack_wheel([0, 1, 2, 3])
        await bus.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])

        od_mask = 0

        if "A" in en:
            # Load Byte Engine image into SRAM #3 (0x0000..)
            await bus.write(D.BE_SRAM_BASE, list(bundle.be_words))
            # Load Thread 0 VLIW image
            await bus.write(D.code_addr_lo(0, 0), list(bundle.t0_words))
            await bus.write(D.thr_csr(0, D.T_PC_CFG), 0)
            await bus.write(D.thr_csr(0, D.T_DIV), 0)
            await bus.write(D.thr_csr(0, D.T_SHIFT), _pack_shift(8, 8, lsb=1, autopull=0, autopush=1))
            await bus.write(D.thr_csr(0, D.T_LANECFG), _pack_lanecfg(od_mask=0x1, init_out=0x1, init_oe=0x1))
            await bus.write(D.thr_csr(0, D.T_LANEIN0), _pack_lanein(l0=16, l1=0))
            await bus.write(D.thr_csr(0, D.T_LANEIN1), 0)
            await bus.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))  # uio[0] = PORTA_TX (OD)
            od_mask |= 1 << 0
            # Configure HW CRC0 (live RX bit-tap on Thread 0)
            crc0_cfg = _pack_crc_cfg(width=16, reflect=1, tap_en=1, tid=0, is_rx=1, feed_lsb=1)
            await bus.write(D.csr_addr(D.CRC0_BASE + 0), [crc0_cfg, CRC16_POLY_REFL, 0, CRC16_INIT, 0, CRC16_INIT, 0])
            # Configure HW CRC1 (Byte Engine byte-feed for reply FCS)
            crc1_cfg = _pack_crc_cfg(width=16, reflect=1, tap_en=0, tid=0, is_rx=0, feed_lsb=1)
            await bus.write(D.csr_addr(D.CRC1_BASE + 0), [crc1_cfg, CRC16_POLY_REFL, 0, CRC16_INIT, 0, CRC16_INIT, 0])

        if "B" in en:
            await bus.write(D.code_addr_lo(1, 0), list(bundle.t1_words))
            await bus.write(D.thr_csr(1, D.T_PC_CFG), 0)
            await bus.write(D.thr_csr(1, D.T_DIV), 0)
            await bus.write(D.thr_csr(1, D.T_SHIFT), _pack_shift(8, 8, lsb=1, autopull=0, autopush=1))
            await bus.write(D.thr_csr(1, D.T_LANECFG), _pack_lanecfg(od_mask=0, init_out=0x1, init_oe=0x1))
            await bus.write(D.thr_csr(1, D.T_LANEIN0), _pack_lanein(l0=17, l1=0))  # ui_in[1] = PORTB_RX
            await bus.write(D.thr_csr(1, D.T_LANEIN1), 0)
            await bus.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 1, 0))  # uio[1] = PORTB_STROBE
            # Pre-clear SRAM #4 Port B region and arm DMA CH0 (RX->SRAM #4)
            await bus.write(D.LA_SRAM_BASE + DMA0_PORTB_BASE, [0] * (PORTB_NUM_NOM_BYTES + PORTB_NUM_DRIFT_BYTES))
            await bus.write(D.csr_addr(D.EXT2_DMA_BASE), DMA0_PORTB_BASE)
            await bus.write(D.csr_addr(D.EXT2_DMA_LEN), DMA0_PORTB_LEN)
            await bus.write(
                D.csr_addr(D.EXT2_DMA_CTRL),
                D.pack_dma_ctrl(start=1, direction=1, tid=1, sram_sel=1),
            )

        if "C" in en:
            await bus.write(D.code_addr_lo(2, 0), list(bundle.t2_words))
            await bus.write(D.thr_csr(2, D.T_PC_CFG), 0)
            await bus.write(D.thr_csr(2, D.T_DIV), 0)
            await bus.write(D.thr_csr(2, D.T_SHIFT), _pack_shift(8, 8, lsb=0, autopull=0, autopush=1))
            await bus.write(D.thr_csr(2, D.T_LANECFG), _pack_lanecfg(od_mask=0, init_out=0x8, init_oe=0xB))
            await bus.write(D.thr_csr(2, D.T_LANEIN0), 0)
            await bus.write(D.thr_csr(2, D.T_LANEIN1), _pack_lanein(l0=18, l1=0))  # lane 2 = ui_in[2] (MISO)
            await bus.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 2, 0))  # uio[2] = MOSI
            await bus.write(D.csr_addr(D.PINSEL_BASE + 3), D.pinsel_val(1, 2, 1))  # uio[3] = SCLK
            await bus.write(D.csr_addr(D.PINSEL_BASE + 4), D.pinsel_val(1, 2, 3))  # uio[4] = CSN
            # Arm DMA CH1 (RX->SRAM #4)
            await bus.write(D.csr_addr(D.EXT2_DMA1_BASE), DMA1_PORTC_BASE)
            await bus.write(D.csr_addr(D.EXT2_DMA1_LEN), DMA1_PORTC_LEN)
            await bus.write(
                D.csr_addr(D.EXT2_DMA1_CTRL),
                D.pack_dma_ctrl(start=1, direction=1, tid=2, sram_sel=1),
            )

        if "D" in en:
            await bus.write(D.code_addr_lo(3, 0), list(bundle.t3_words))
            await bus.write(D.thr_csr(3, D.T_PC_CFG), 0)
            await bus.write(D.thr_csr(3, D.T_DIV), 0)
            await bus.write(D.thr_csr(3, D.T_SHIFT), _pack_shift(8, 8, lsb=0, autopull=0, autopush=0))
            await bus.write(D.thr_csr(3, D.T_LANECFG), _pack_lanecfg(od_mask=0, init_out=0x0, init_oe=0x3))
            await bus.write(D.thr_csr(3, D.T_LANEIN0), 0)
            await bus.write(D.thr_csr(3, D.T_LANEIN1), 0)
            await bus.write(D.csr_addr(D.PINSEL_BASE + 5), D.pinsel_val(1, 3, 0))  # uio[5] = PORTD_PWM
            await bus.write(D.csr_addr(D.PINSEL_BASE + 8), D.pinsel_val(1, 3, 1))  # uo_out[0] = PORTD_SYNC

        await bus.write(D.csr_addr(D.PIN_OD_MASK), od_mask)

    async def _arm_and_disconnect_host_spi(dut, bus: HostAndWireBus, enable_ports: Sequence[str]) -> int:
        """Atomically reset wheel phase (TDM_CFG), arm selected threads (+ BE for Port A),
        and leave Host SPI completely disconnected (`HOST_CS_N=1`, `HOST_SCK=0`).
        Returns the hardware `wheel_idx` at `rel_cyc=0`.
        """
        en = set(enable_ports)
        tdm_cfg, _, _ = D.pack_wheel([0, 1, 2, 3])
        tmask = 0
        if "A" in en:
            tmask |= (1 << 0) | (1 << 8)  # Thread 0 + Byte Engine run!
        if "B" in en:
            tmask |= 1 << 1
        if "C" in en:
            tmask |= 1 << 2
        if "D" in en:
            tmask |= 1 << 3

        # Identical final 2 Host SPI writes across solo and 4-way -> identical wheel_idx phase!
        await bus.write(D.csr_addr(D.TDM_CFG), tdm_cfg)
        await bus.write(D.csr_addr(D.G_CTRL), tmask)
        bus.disconnect_host_spi()
        return int(dut.u_dut.u_core.wheel_idx.value)

    async def _drive_uart_byte(
        dut,
        bus: HostAndWireBus,
        ui_bit: int,
        byte: int,
        bit_clks: int,
        state: Dict[str, Any],
    ) -> Tuple[int, int]:
        """Drive one 8N1 LSB-first UART byte on `ui_in[ui_bit]`; return `(start_cyc, last_bit_end_cyc)`."""
        start_c = state["rel_cyc"]
        bus.set_ui_proto(ui_bit, 0)  # Start bit
        await ClockCycles(dut.clk, bit_clks)
        for i in range(8):
            bus.set_ui_proto(ui_bit, (byte >> i) & 1)
            await ClockCycles(dut.clk, bit_clks)
        last_data_end_c = state["rel_cyc"]
        bus.set_ui_proto(ui_bit, 1)  # Stop bit
        await ClockCycles(dut.clk, bit_clks)
        return start_c, last_data_end_c

    async def _run_portb_peer(
        dut,
        bus: HostAndWireBus,
        nom_bytes: Sequence[int],
        drift_bytes: Sequence[int],
        state: Dict[str, Any],
        meta: Dict[str, Any],
    ) -> None:
        """Independent UART peer for Port B: 16 bytes @ nominal (100 clks/bit) + 16 bytes @ +2% drift (98 clks/bit)."""
        bus.set_ui_proto(1, 1)
        await ClockCycles(dut.clk, 120)
        meta["first_wire_cyc"] = state["rel_cyc"]
        for b in nom_bytes:
            await _drive_uart_byte(dut, bus, 1, b, PORTB_NOM_BIT_CLKS, state)
            await ClockCycles(dut.clk, 40)
        meta["nom_end_cyc"] = state["rel_cyc"]
        for b in drift_bytes:
            await _drive_uart_byte(dut, bus, 1, b, PORTB_DRIFT_P2_BIT_CLKS, state)
            await ClockCycles(dut.clk, 40)
        meta["last_wire_cyc"] = state["rel_cyc"]
        bus.set_ui_proto(1, 1)

    async def _run_portc_spi_peer(
        dut,
        bus: HostAndWireBus,
        miso_pool: Sequence[int],
        state: Dict[str, Any],
        meta: Dict[str, Any],
    ) -> None:
        """Independent Full-Duplex SPI Mode 0 peripheral peer watching CSN=uio[4], SCLK=uio[3], MOSI=uio[2], driving MISO=ui_in[2]."""
        prev_csn = 1
        prev_sclk = 0
        miso_idx = 0
        tx_byte = 0
        tx_bit_idx = 7
        rx_shift = 0
        rx_bit_cnt = 0
        mosi_decoded: List[int] = []
        miso_sent: List[int] = []
        bus.set_ui_proto(2, 1)

        while not state["done"]:
            await RisingEdge(dut.clk)
            u_out = int(dut.uio_out.value)
            u_oe = int(dut.uio_oe.value)
            csn = ((u_out >> 4) & 1) if ((u_oe >> 4) & 1) else 1
            sclk = ((u_out >> 3) & 1) if ((u_oe >> 3) & 1) else 0
            mosi = (u_out >> 2) & 1

            if prev_csn == 1 and csn == 0:
                # Frame start: preload first MISO byte bit 7 immediately
                tx_byte = miso_pool[miso_idx % len(miso_pool)]
                tx_bit_idx = 7
                rx_shift = 0
                rx_bit_cnt = 0
                bus.set_ui_proto(2, (tx_byte >> 7) & 1)
                if "first_wire_cyc" not in meta:
                    meta["first_wire_cyc"] = state["rel_cyc"]
            elif csn == 0:
                if prev_sclk == 0 and sclk == 1:
                    # Mode 0 rising edge: latch MOSI MSB-first
                    rx_shift = ((rx_shift << 1) | mosi) & 0xFF
                    rx_bit_cnt += 1
                    if rx_bit_cnt == 8:
                        mosi_decoded.append(rx_shift)
                        miso_sent.append(tx_byte)
                        miso_idx += 1
                        rx_shift = 0
                        rx_bit_cnt = 0
                        meta["last_wire_cyc"] = state["rel_cyc"]
                elif prev_sclk == 1 and sclk == 0:
                    # Mode 0 falling edge: advance next MISO bit
                    if tx_bit_idx == 0:
                        tx_byte = miso_pool[miso_idx % len(miso_pool)]
                        tx_bit_idx = 7
                    else:
                        tx_bit_idx -= 1
                    bus.set_ui_proto(2, (tx_byte >> tx_bit_idx) & 1)
            elif prev_csn == 0 and csn == 1:
                bus.set_ui_proto(2, 1)

            prev_csn = csn
            prev_sclk = sclk

        meta["mosi_decoded"] = mosi_decoded
        meta["miso_sent"] = miso_sent

    async def _run_porta_peer_sequence(
        dut,
        bus: HostAndWireBus,
        txns: Sequence[Dict[str, Any]],
        state: Dict[str, Any],
        porta_tx_edges: List[Tuple[int, int]],
        results_out: List[Dict[str, Any]],
        start_delay_clks: int = 240,
    ) -> None:
        """Independent external peer driving Port A's unpredictable sequence and recording
        exact pin-to-pin timestamps for every valid and malformed transaction.
        """
        bus.set_ui_proto(0, 1)
        await ClockCycles(dut.clk, start_delay_clks)

        for txn in txns:
            wire_bytes: List[int] = list(txn["wire_bytes"])
            expect_reply: bool = bool(txn["expect_reply"])
            edge_idx_before = len(porta_tx_edges)

            first_ingress_cyc: Optional[int] = None
            last_input_edge_cyc: int = state["rel_cyc"]
            for bi, b in enumerate(wire_bytes):
                s_c, e_c = await _drive_uart_byte(dut, bus, 0, b, PORTA_BIT_CLKS, state)
                if first_ingress_cyc is None:
                    first_ingress_cyc = s_c
                last_input_edge_cyc = e_c
                if bi + 1 < len(wire_bytes):
                    # Intra-frame inter-byte gap (16 clks = 0.33 bit-times, well under 192-clk EOF timeout)
                    await ClockCycles(dut.clk, 16)

            assert first_ingress_cyc is not None
            last_validated_input_cyc = state["rel_cyc"]  # end of final byte's stop bit

            if expect_reply:
                # Wait for 6 reply bytes on PORTA_TX (uio[0] OD)
                deadline = state["rel_cyc"] + 6000
                decoded: List[int] = []
                spans: List[Tuple[int, int]] = []
                while state["rel_cyc"] < deadline:
                    await ClockCycles(dut.clk, 80)
                    new_edges = porta_tx_edges[edge_idx_before:]
                    if new_edges:
                        decoded, spans = decode_uart_bytes_from_edges(
                            new_edges, 1, PORTA_BIT_CLKS, first_ingress_cyc, state["rel_cyc"]
                        )
                        if len(decoded) >= 6 and state["rel_cyc"] >= spans[5][1] + 60:
                            break
                # Wait one extra bit-time to confirm zero trailing spurious bytes
                await ClockCycles(dut.clk, 120)
                new_edges = porta_tx_edges[edge_idx_before:]
                decoded, spans = decode_uart_bytes_from_edges(
                    new_edges, 1, PORTA_BIT_CLKS, first_ingress_cyc, state["rel_cyc"]
                )
                first_reply_edge_cyc = new_edges[0][0] if new_edges else None
                final_reply_edge_cyc = new_edges[-1][0] if new_edges else None
                turnaround_clks = (
                    (first_reply_edge_cyc - last_validated_input_cyc)
                    if first_reply_edge_cyc is not None
                    else None
                )
                total_p2p_clks = (
                    (final_reply_edge_cyc - first_ingress_cyc)
                    if final_reply_edge_cyc is not None
                    else None
                )
                reply_ok = decoded == list(txn["expected_reply"])
                results_out.append({
                    "name": txn["name"],
                    "kind": txn["kind"],
                    "addr": txn["addr"],
                    "tag": f"0x{txn['tag']:02X}",
                    "val16": f"0x{txn['val16']:04X}",
                    "wire_bytes": [f"0x{b:02X}" for b in wire_bytes],
                    "expect_reply": True,
                    "expected_reply": [f"0x{b:02X}" for b in txn["expected_reply"]],
                    "decoded_reply": [f"0x{b:02X}" for b in decoded],
                    "pass": reply_ok,
                    "first_ingress_edge_cyc": first_ingress_cyc,
                    "first_ingress_edge_us": round(first_ingress_cyc * CLK_US, 3),
                    "last_validated_input_edge_cyc": last_validated_input_cyc,
                    "last_validated_input_edge_us": round(last_validated_input_cyc * CLK_US, 3),
                    "first_reply_edge_cyc": first_reply_edge_cyc,
                    "first_reply_edge_us": round(first_reply_edge_cyc * CLK_US, 3) if first_reply_edge_cyc is not None else None,
                    "final_reply_edge_cyc": final_reply_edge_cyc,
                    "final_reply_edge_us": round(final_reply_edge_cyc * CLK_US, 3) if final_reply_edge_cyc is not None else None,
                    "turnaround_clks": turnaround_clks,
                    "turnaround_us": round(turnaround_clks * CLK_US, 3) if turnaround_clks is not None else None,
                    "total_pin_to_pin_clks": total_p2p_clks,
                    "total_pin_to_pin_us": round(total_p2p_clks * CLK_US, 3) if total_p2p_clks is not None else None,
                    "spurious_reply_edges": 0 if reply_ok else len(new_edges),
                })
            else:
                # Malformed frame: observe quiet window (1200 clks = 20 us = 25 bit-times)
                # and assert ZERO spurious edges on PORTA_TX!
                quiet_start = last_validated_input_cyc
                await ClockCycles(dut.clk, 1200)
                quiet_end = state["rel_cyc"]
                new_edges = porta_tx_edges[edge_idx_before:]
                results_out.append({
                    "name": txn["name"],
                    "kind": txn["kind"],
                    "addr": txn["addr"],
                    "tag": f"0x{txn['tag']:02X}",
                    "val16": f"0x{txn['val16']:04X}",
                    "wire_bytes": [f"0x{b:02X}" for b in wire_bytes],
                    "expect_reply": False,
                    "pass": len(new_edges) == 0,
                    "first_ingress_edge_cyc": first_ingress_cyc,
                    "first_ingress_edge_us": round(first_ingress_cyc * CLK_US, 3),
                    "last_validated_input_edge_cyc": last_input_edge_cyc,
                    "last_validated_input_edge_us": round(last_input_edge_cyc * CLK_US, 3),
                    "quiet_window_start_cyc": quiet_start,
                    "quiet_window_end_cyc": quiet_end,
                    "quiet_window_clks": quiet_end - quiet_start,
                    "quiet_window_us": round((quiet_end - quiet_start) * CLK_US, 3),
                    "spurious_reply_edges": len(new_edges),
                })

            # Clean inter-transaction gap before next peer request
            await ClockCycles(dut.clk, 200)

    async def _run_window_capture(
        dut,
        bus: HostAndWireBus,
        bundle: FrozenFirmwareBundle,
        peer_seq: Dict[str, Any],
        *,
        enable_ports: Sequence[str],
        fixed_window_clks: Optional[int] = None,
    ) -> Dict[str, Any]:
        """Run either a solo baseline (Port B, C, or D) or the full 4-way concurrent Stage 1 run
        with Host SPI completely disconnected after arming.
        """
        en = set(enable_ports)
        await _hard_reset_dut(dut, bus)

        chip_id = await bus.read(D.csr_addr(D.G_ID), 1)
        hw_rev = await bus.read(D.csr_addr(D.HW_REV), 1)
        assert chip_id == D.CHIP_ID, f"Expected CHIP_ID {D.CHIP_ID:#06x}, got {chip_id:#06x}"
        assert hw_rev == D.V02_HW_REV, f"Expected HW_REV {D.V02_HW_REV:#06x}, got {hw_rev:#06x}"

        await _configure_chip(dut, bus, bundle, enable_ports=enable_ports)
        wheel_phase_at_start = await _arm_and_disconnect_host_spi(dut, bus, enable_ports=enable_ports)

        # Autonomous window state & monitors
        state: Dict[str, Any] = {"rel_cyc": 0, "done": False}
        porta_tx_edges: List[Tuple[int, int]] = []
        porta_results: List[Dict[str, Any]] = []
        portb_meta: Dict[str, Any] = {}
        portc_meta: Dict[str, Any] = {}

        # Per-port exact edge & OE logs: (cyc, pin, val)
        portb_uio_edges: List[Tuple[int, int, int]] = []
        portb_oe_edges: List[Tuple[int, int, int]] = []
        portc_uio_edges: List[Tuple[int, int, int]] = []
        portc_oe_edges: List[Tuple[int, int, int]] = []
        portd_uio_edges: List[Tuple[int, int, int]] = []
        portd_oe_edges: List[Tuple[int, int, int]] = []
        portd_uo_edges: List[Tuple[int, int, int]] = []

        host_spi_sck_rises = 0
        host_spi_sck_high_cycs = 0
        host_spi_csn_low_cycs = 0
        host_spi_h_req_cycs = 0
        od_violations = 0
        bus_contention_cycles = 0

        od_mask = (1 << 0) if "A" in en else 0

        prev_uio_in = int(dut.uio_in.value)
        prev_uio_out = int(dut.uio_out.value)
        prev_uio_oe = int(dut.uio_oe.value)
        prev_uo = int(dut.uo_out.value)
        prev_host_sck = (int(dut.ui_in.value) >> SCK) & 1

        async def _cycle_monitor() -> None:
            nonlocal prev_uio_in, prev_uio_out, prev_uio_oe, prev_uo, prev_host_sck
            nonlocal host_spi_sck_rises, host_spi_sck_high_cycs, host_spi_csn_low_cycs, host_spi_h_req_cycs
            nonlocal od_violations, bus_contention_cycles

            while not state["done"]:
                await RisingEdge(dut.clk)
                c = state["rel_cyc"]
                ui = int(dut.ui_in.value)
                u_in = int(dut.uio_in.value)
                u_out = int(dut.uio_out.value)
                u_oe = int(dut.uio_oe.value)
                uo = int(dut.uo_out.value)
                ext_oe = int(dut.uio_ext_oe.value)
                ext_od = int(dut.uio_ext_od_low.value)

                # Host SPI disconnect assertions on EVERY single clock cycle!
                sck_now = (ui >> SCK) & 1
                csn_now = (ui >> CSN) & 1
                if prev_host_sck == 0 and sck_now == 1:
                    host_spi_sck_rises += 1
                if sck_now == 1:
                    host_spi_sck_high_cycs += 1
                if csn_now == 0:
                    host_spi_csn_low_cycs += 1
                if int(dut.u_dut.h_req.value) != 0:
                    host_spi_h_req_cycs += 1
                prev_host_sck = sck_now

                # Open-drain violation check: no OD pin may ever drive push-pull HIGH (oe & out)
                if (od_mask & u_oe & u_out) != 0:
                    od_violations += 1
                # Bus contention check: external push-pull driver fighting DUT OE, or ext OD low vs DUT push-pull HIGH
                if ((ext_oe & u_oe) != 0) or ((ext_od & u_oe & u_out) != 0):
                    bus_contention_cycles += 1

                # Port A TX open-drain wire level (uio_in[0])
                if "A" in en:
                    pa_now = (u_in >> 0) & 1
                    pa_prev = (prev_uio_in >> 0) & 1
                    if pa_now != pa_prev:
                        porta_tx_edges.append((c, pa_now))

                # Port B strobe output & OE (uio[1])
                if "B" in en:
                    lv = (u_out >> 1) & 1
                    oe = (u_oe >> 1) & 1
                    if lv != ((prev_uio_out >> 1) & 1):
                        portb_uio_edges.append((c, 1, lv))
                    if oe != ((prev_uio_oe >> 1) & 1):
                        portb_oe_edges.append((c, 1, oe))

                # Port C SPI outputs & OE (uio[2..4])
                if "C" in en:
                    for p in (2, 3, 4):
                        lv = (u_out >> p) & 1
                        oe = (u_oe >> p) & 1
                        if lv != ((prev_uio_out >> p) & 1):
                            portc_uio_edges.append((c, p, lv))
                        if oe != ((prev_uio_oe >> p) & 1):
                            portc_oe_edges.append((c, p, oe))

                # Port D asymmetric PWM/PPM outputs & OE (uio[5], uo_out[0])
                if "D" in en:
                    lv5 = (u_out >> 5) & 1
                    oe5 = (u_oe >> 5) & 1
                    if lv5 != ((prev_uio_out >> 5) & 1):
                        portd_uio_edges.append((c, 5, lv5))
                    if oe5 != ((prev_uio_oe >> 5) & 1):
                        portd_oe_edges.append((c, 5, oe5))
                    uo0 = (uo >> 0) & 1
                    if uo0 != ((prev_uo >> 0) & 1):
                        portd_uo_edges.append((c, 0, uo0))

                prev_uio_in = u_in
                prev_uio_out = u_out
                prev_uio_oe = u_oe
                prev_uo = uo
                state["rel_cyc"] = c + 1

        mon_task = cocotb.start_soon(_cycle_monitor())
        peer_tasks = []

        if "B" in en:
            peer_tasks.append(
                cocotb.start_soon(
                    _run_portb_peer(
                        dut,
                        bus,
                        peer_seq["portb_nom_bytes"],
                        peer_seq["portb_drift_bytes"],
                        state,
                        portb_meta,
                    )
                )
            )
        if "C" in en:
            peer_tasks.append(
                cocotb.start_soon(
                    _run_portc_spi_peer(
                        dut,
                        bus,
                        peer_seq["portc_miso_pool"],
                        state,
                        portc_meta,
                    )
                )
            )
        if "A" in en:
            porta_task = cocotb.start_soon(
                _run_porta_peer_sequence(
                    dut,
                    bus,
                    peer_seq["stage1_porta_txns"],
                    state,
                    porta_tx_edges,
                    porta_results,
                    start_delay_clks=240,
                )
            )
            await porta_task
            # Wait for Port B peer to finish if still streaming so all 32 bytes complete
            while "B" in en and "last_wire_cyc" not in portb_meta:
                await ClockCycles(dut.clk, 100)
            await ClockCycles(dut.clk, 300)
            window_clks = state["rel_cyc"]
        else:
            assert fixed_window_clks is not None
            while state["rel_cyc"] < fixed_window_clks:
                await ClockCycles(dut.clk, min(200, fixed_window_clks - state["rel_cyc"]))
            window_clks = state["rel_cyc"]

        state["done"] = True
        await mon_task
        for pt in peer_tasks:
            pt.kill()

        # Reconnect Host SPI ONLY AFTER autonomous window has closed to read back SRAM/CSR receipts!
        await bus.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9))
        await ClockCycles(dut.clk, 20)

        drop_stat = (await bus.read(D.csr_addr(D.FIFO_DROP_STAT), 1)) & 0x0FFF

        out: Dict[str, Any] = {
            "chip_id": f"0x{chip_id:04X}",
            "hw_rev": f"0x{hw_rev:04X}",
            "wheel_phase_at_start": wheel_phase_at_start,
            "window_clks": window_clks,
            "window_us": round(window_clks * CLK_US, 3),
            "host_spi_clocks_during_run": host_spi_sck_rises,
            "host_spi_sck_high_cycles_during_run": host_spi_sck_high_cycs,
            "host_spi_csn_low_cycles_during_run": host_spi_csn_low_cycs,
            "host_spi_bus_reqs_during_run": host_spi_h_req_cycs,
            "od_violations": od_violations,
            "bus_contention_cycles": bus_contention_cycles,
            "fifo_drop_stat_post_run": f"0x{drop_stat:04X}",
        }

        if "A" in en:
            stats = await bus.read(D.BE_SRAM_BASE + BE_STAT_BASE, 9)
            reg_val = (await bus.read(D.BE_SRAM_BASE + BE_REG_TABLE_ADDR + peer_seq["stage1_addr"], 1)) & 0xFFFF
            porta_first = min(r["first_ingress_edge_cyc"] for r in porta_results)
            porta_last = max(
                (r.get("final_reply_edge_cyc") or r.get("quiet_window_end_cyc") or r["last_validated_input_edge_cyc"])
                for r in porta_results
            )
            out["port_a"] = {
                "first_wire_cyc": porta_first,
                "last_wire_cyc": porta_last,
                "transactions": porta_results,
                "all_transactions_pass": all(r["pass"] for r in porta_results),
                "be_telemetry": {
                    "writes_committed": stats[0],
                    "reads_served": stats[1],
                    "bad_crc_rejected": stats[2],
                    "truncated_rejected": stats[3],
                    "extra_byte_rejected": stats[4],
                    "bad_op_rejected": stats[5],
                    "last_addr": stats[6],
                    "last_val": f"0x{stats[7]:04X}",
                    "last_crc0_residue": f"0x{stats[8]:04X}",
                },
                "final_committed_reg_val": f"0x{reg_val:04X}",
                "expected_final_reg_val": f"0x{peer_seq['stage1_val2']:04X}",
            }

        if "B" in en:
            d0_stat = await bus.read(D.csr_addr(D.EXT2_DMA_STAT), 1)
            d0_words = d0_stat & 0x3FF
            total_b = PORTB_NUM_NOM_BYTES + PORTB_NUM_DRIFT_BYTES
            got_b = [w & 0xFF for w in (await bus.read(D.LA_SRAM_BASE + DMA0_PORTB_BASE, total_b))]
            exp_b = list(peer_seq["portb_nom_bytes"]) + list(peer_seq["portb_drift_bytes"])
            nom_ok = got_b[:PORTB_NUM_NOM_BYTES] == list(peer_seq["portb_nom_bytes"])
            drift_ok = got_b[PORTB_NUM_NOM_BYTES:] == list(peer_seq["portb_drift_bytes"])
            out["port_b"] = {
                "first_wire_cyc": portb_meta.get("first_wire_cyc", 0),
                "last_wire_cyc": portb_meta.get("last_wire_cyc", 0),
                "dma_words_captured": d0_words,
                "nominal_bit_clks": PORTB_NOM_BIT_CLKS,
                "drift_p2_bit_clks": PORTB_DRIFT_P2_BIT_CLKS,
                "nominal_bytes_ok": nom_ok,
                "drift_p2_bytes_ok": drift_ok,
                "all_bytes_ok": (got_b == exp_b) and (d0_words == total_b),
                "received_bytes_count": len(got_b),
                "received_bytes": got_b,
                "uio_edges": portb_uio_edges,
                "oe_edges": portb_oe_edges,
            }

        if "C" in en:
            d1_stat = await bus.read(D.csr_addr(D.EXT2_DMA1_STAT), 1)
            d1_words = d1_stat & 0x3FF
            mosi_dec = portc_meta.get("mosi_decoded", [])
            miso_sent = portc_meta.get("miso_sent", [])
            n_check = min(d1_words, len(miso_sent))
            got_miso = (
                [w & 0xFF for w in (await bus.read(D.LA_SRAM_BASE + DMA1_PORTC_BASE, n_check))]
                if n_check > 0
                else []
            )
            if isinstance(got_miso, int):
                got_miso = [got_miso]
            exp_mosi = [PORTC_MOSI_FRAME[i % len(PORTC_MOSI_FRAME)] for i in range(len(mosi_dec))]
            mosi_ok = len(mosi_dec) >= 40 and (mosi_dec == exp_mosi)
            miso_ok = n_check >= 40 and (got_miso == miso_sent[:n_check])
            out["port_c"] = {
                "first_wire_cyc": portc_meta.get("first_wire_cyc", 0),
                "last_wire_cyc": portc_meta.get("last_wire_cyc", 0),
                "mosi_bytes_decoded": len(mosi_dec),
                "miso_bytes_captured": n_check,
                "complete_4b_frames": len(mosi_dec) // 4,
                "mosi_ok": mosi_ok,
                "miso_ok": miso_ok,
                "all_ok": mosi_ok and miso_ok,
                "miso_captured_bytes": got_miso,
                "mosi_decoded_bytes": mosi_dec,
                "uio_edges": portc_uio_edges,
                "oe_edges": portc_oe_edges,
            }

        if "D" in en:
            pwm_only = [(c, v) for c, _, v in portd_uio_edges]
            pwm_ver = verify_portd_asymmetric_pwm(pwm_only)
            out["port_d"] = {
                "first_wire_cyc": portd_uio_edges[0][0] if portd_uio_edges else 0,
                "last_wire_cyc": portd_uio_edges[-1][0] if portd_uio_edges else 0,
                "pwm_verification": pwm_ver,
                "uio_edges": portd_uio_edges,
                "oe_edges": portd_oe_edges,
                "uo_edges": portd_uo_edges,
            }

        return out

    async def _run_stage2_overload_and_recovery(
        dut,
        bus: HostAndWireBus,
        bundle: FrozenFirmwareBundle,
        peer_seq: Dict[str, Any],
    ) -> Dict[str, Any]:
        """Stage 2 — Deliberate Overload (Host SPI IMEM/CSR bursts + intentional RX FIFO overflow
        on stressed Port C with exact same-cycle set-wins-over-clear proof on CSR_FIFO_DROP_STAT 0x80F8)
        followed by clean recovery and next legal Port A transaction committing exactly once.
        """
        await _hard_reset_dut(dut, bus)
        await _configure_chip(dut, bus, bundle, enable_ports=("A", "B", "C", "D"))

        # Arm all 4 ports + Byte Engine and disconnect Host SPI
        await _arm_and_disconnect_host_spi(dut, bus, enable_ports=("A", "B", "C", "D"))

        state: Dict[str, Any] = {"rel_cyc": 0, "done": False, "last_drop_csr_we_cyc": -1}
        porta_tx_edges: List[Tuple[int, int]] = []
        portb_meta: Dict[str, Any] = {}
        portc_meta: Dict[str, Any] = {}

        od_violations = 0
        bus_contention_cycles = 0
        drop_pulses_rx2 = 0
        drop_pulse_cycs: List[int] = []
        same_cycle_set_wins_hits: List[Dict[str, Any]] = []
        post_recovery_host_spi_clks = 0
        in_post_recovery_window = False
        prev_host_sck = 0

        prev_uio_in = int(dut.uio_in.value)

        async def _s2_monitor() -> None:
            nonlocal prev_uio_in, od_violations, bus_contention_cycles, drop_pulses_rx2
            nonlocal post_recovery_host_spi_clks, prev_host_sck
            pending_collision_check: Optional[Dict[str, Any]] = None

            while not state["done"]:
                await RisingEdge(dut.clk)
                c = state["rel_cyc"]
                ui = int(dut.ui_in.value)
                u_in = int(dut.uio_in.value)
                u_out = int(dut.uio_out.value)
                u_oe = int(dut.uio_oe.value)
                ext_oe = int(dut.uio_ext_oe.value)
                ext_od = int(dut.uio_ext_od_low.value)

                if pending_collision_check is not None:
                    # On the cycle immediately following the colliding posedge, fifo_drop_stat MUST still have DROP_RX2=1!
                    stat_next = int(dut.u_dut.fifo_drop_stat.value)
                    pending_collision_check["fifo_drop_stat_next_cyc"] = f"0x{stat_next:04X}"
                    pending_collision_check["bit_stayed_latched"] = (stat_next & D.DROP_RX2) == D.DROP_RX2
                    same_cycle_set_wins_hits.append(pending_collision_check)
                    pending_collision_check = None

                sck_now = (ui >> SCK) & 1
                if in_post_recovery_window and prev_host_sck == 0 and sck_now == 1:
                    post_recovery_host_spi_clks += 1
                prev_host_sck = sck_now

                if ((1 << 0) & u_oe & u_out) != 0:
                    od_violations += 1
                if ((ext_oe & u_oe) != 0) or ((ext_od & u_oe & u_out) != 0):
                    bus_contention_cycles += 1

                pa_now = (u_in >> 0) & 1
                if pa_now != ((prev_uio_in >> 0) & 1):
                    porta_tx_edges.append((c, pa_now))
                prev_uio_in = u_in

                rx_drop = int(dut.u_dut.rx_drop_pulse.value)
                if rx_drop & (1 << 2):
                    drop_pulses_rx2 += 1
                    drop_pulse_cycs.append(c)

                # Track CSR_FIFO_DROP_STAT writes and detect exact same-cycle W1C collision!
                csr_we = int(dut.u_dut.csr_we.value)
                ca = int(dut.u_dut.ca.value)
                wdata = int(dut.u_dut.b_wdata.value)
                evts = int(dut.u_dut.fifo_drop_events.value)
                if csr_we and ca == D.FIFO_DROP_STAT:
                    state["last_drop_csr_we_cyc"] = c
                    if (wdata & D.DROP_RX2) and (evts & D.DROP_RX2):
                        pending_collision_check = {
                            "collision_cyc": c,
                            "w1c_mask": f"0x{wdata:04X}",
                            "fifo_drop_events": f"0x{evts:04X}",
                        }

                state["rel_cyc"] = c + 1

        mon_task = cocotb.start_soon(_s2_monitor())
        pb_task = cocotb.start_soon(
            _run_portb_peer(
                dut,
                bus,
                peer_seq["portb_nom_bytes"],
                peer_seq["portb_drift_bytes"],
                state,
                portb_meta,
            )
        )
        pc_task = cocotb.start_soon(
            _run_portc_spi_peer(dut, bus, peer_seq["portc_miso_pool"], state, portc_meta)
        )

        s2p = peer_seq["stage2_porta"]

        # Step 2.0: Establish committed pre-fault Port A state (val_pre) while all 4 ports run
        pre_res: List[Dict[str, Any]] = []
        await _run_porta_peer_sequence(
            dut,
            bus,
            [{**s2p["pre_write"], "kind": "valid_write", "expect_reply": True}],
            state,
            porta_tx_edges,
            pre_res,
            start_delay_clks=240,
        )
        assert pre_res[0]["pass"], f"Stage 2 pre-fault WRITE failed: {pre_res[0]}"

        # Step 2.1: Deliberate Overload Injection while all 4 ports remain active!
        sck_before_overload = bus.host_sck_edges_total

        # (a1) Active Host SPI IMEM + CSR bursts
        imem_sample_words = await bus.read(D.code_addr_lo(0, 0), 8)
        imem_intact = list(imem_sample_words) == list(bundle.t0_words[:8])
        g_id_burst = await bus.read(D.csr_addr(D.G_ID), 1)
        hw_rev_burst = await bus.read(D.csr_addr(D.HW_REV), 1)
        _ = await bus.read(D.csr_addr(D.BE_STAT), 1)
        _ = await bus.read(D.csr_addr(D.PIN_OBS), 1)
        pre_fault_writes_cnt = await bus.read(D.BE_SRAM_BASE + BE_STAT_BASE + 0, 1)

        # (a2) Intentionally starve/overload Port C's RX FIFO by aborting DMA CH1 while Port C keeps running!
        await bus.write(D.csr_addr(D.EXT2_DMA1_CTRL), 0x2)

        # Wait until Port C RX FIFO fills (4 words) and triggers >= 2 overflow drops (512 clks apart inside a frame)
        while len(drop_pulse_cycs) < 2:
            await ClockCycles(dut.clk, 20)

        # Read CSR_FIFO_DROP_STAT (0x80F8) twice to prove sticky latch of DROP_RX2 (0x0040)
        drop_stat_read1 = (await bus.read(D.csr_addr(D.FIFO_DROP_STAT), 1)) & 0x0FFF
        drop_stat_read2 = (await bus.read(D.csr_addr(D.FIFO_DROP_STAT), 1)) & 0x0FFF

        # More active Host SPI IMEM bursts while fault is active
        t2_imem_check = await bus.read(D.code_addr_lo(2, 0), 4)
        t2_imem_intact = list(t2_imem_check) == list(bundle.t2_words[:4])

        # Calibrate exact FallingEdge-to-csr_we latency using a no-op mask 0x0000 write on the exact same monitor!
        await FallingEdge(dut.clk)
        cal_start_cyc = state["rel_cyc"] - 1
        await bus.write(D.csr_addr(D.FIFO_DROP_STAT), 0x0000)
        spi_wr_to_csr_we_clks = state["last_drop_csr_we_cyc"] - cal_start_cyc
        assert spi_wr_to_csr_we_clks > 0

        # (a3) Prove EXACT SAME-CYCLE hardware `set-wins-over-clear` on CSR_FIFO_DROP_STAT (0x80F8)!
        # Wait for the start of a fresh 4-byte SPI frame's first drop pulse (gap > 560 clks)
        # so the very next byte's drop pulse fires at EXACTLY c0 + 512!
        while True:
            prev_n = len(drop_pulse_cycs)
            while len(drop_pulse_cycs) == prev_n:
                await FallingEdge(dut.clk)
            if len(drop_pulse_cycs) >= 2 and (drop_pulse_cycs[-1] - drop_pulse_cycs[-2]) > 560:
                c0 = drop_pulse_cycs[-1]
                break

        target_drop_cyc = c0 + 512
        target_launch_cyc = target_drop_cyc - spi_wr_to_csr_we_clks
        while (state["rel_cyc"] - 1) < target_launch_cyc:
            await FallingEdge(dut.clk)
        assert (state["rel_cyc"] - 1) == target_launch_cyc, (
            f"Missed launch window: now={state['rel_cyc'] - 1} vs target={target_launch_cyc}"
        )
        # Issue W1C write 0x0040 to 0x80F8 landing on the EXACT clock edge of rx_drop_pulse[2]==1!
        await bus.write(D.csr_addr(D.FIFO_DROP_STAT), D.DROP_RX2)
        drop_stat_after_colliding_w1c = (await bus.read(D.csr_addr(D.FIFO_DROP_STAT), 1)) & 0x0FFF

        overload_host_spi_clks = bus.host_sck_edges_total - sck_before_overload

        # Step 2.2: Clean Recovery of Stressed Channel + W1C Clear to 0x0000
        # Re-arm DMA CH1 (RX->SRAM #4) so it immediately drains Port C's RX FIFO cleanly
        await bus.write(D.csr_addr(D.EXT2_DMA1_BASE), DMA1_PORTC_BASE)
        await bus.write(D.csr_addr(D.EXT2_DMA1_LEN), DMA1_PORTC_LEN)
        await bus.write(
            D.csr_addr(D.EXT2_DMA1_CTRL),
            D.pack_dma_ctrl(start=1, direction=1, tid=2, sram_sel=1),
        )
        await ClockCycles(dut.clk, 120)
        drops_at_recovery = drop_pulses_rx2
        # Clear sticky DROP_RX2 bit now that overflow is resolved
        await bus.write(D.csr_addr(D.FIFO_DROP_STAT), D.DROP_RX2)
        drop_stat_after_clean_clear = (await bus.read(D.csr_addr(D.FIFO_DROP_STAT), 1)) & 0x0FFF

        # Disconnect Host SPI cleanly for post-recovery autonomous Port A verification!
        bus.disconnect_host_spi()
        in_post_recovery_window = True

        post_res: List[Dict[str, Any]] = []
        await _run_porta_peer_sequence(
            dut,
            bus,
            [
                {**s2p["post_read_pre_check"], "kind": "valid_read", "expect_reply": True},
                {**s2p["post_write"], "kind": "valid_write", "expect_reply": True},
                {**s2p["post_read_final"], "kind": "valid_read", "expect_reply": True},
            ],
            state,
            porta_tx_edges,
            post_res,
            start_delay_clks=120,
        )
        in_post_recovery_window = False
        drops_after_recovery = drop_pulses_rx2 - drops_at_recovery

        state["done"] = True
        await mon_task
        pb_task.kill()
        pc_task.kill()

        # Final post-recovery CSR/SRAM readout
        await bus.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9))
        await ClockCycles(dut.clk, 20)
        post_stats = await bus.read(D.BE_SRAM_BASE + BE_STAT_BASE, 9)
        final_reg_s2 = (await bus.read(D.BE_SRAM_BASE + BE_REG_TABLE_ADDR + s2p["addr"], 1)) & 0xFFFF
        final_drop_stat = (await bus.read(D.csr_addr(D.FIFO_DROP_STAT), 1)) & 0x0FFF

        writes_delta = post_stats[0] - pre_fault_writes_cnt
        set_wins_ok = (
            len(same_cycle_set_wins_hits) >= 1
            and all(h.get("bit_stayed_latched", False) for h in same_cycle_set_wins_hits)
            and (drop_stat_after_colliding_w1c & D.DROP_RX2) == D.DROP_RX2
        )

        return {
            "pass": (
                pre_res[0]["pass"]
                and imem_intact
                and t2_imem_intact
                and g_id_burst == D.CHIP_ID
                and hw_rev_burst == D.V02_HW_REV
                and overload_host_spi_clks > 0
                and (drop_stat_read1 & D.DROP_RX2) == D.DROP_RX2
                and (drop_stat_read2 & D.DROP_RX2) == D.DROP_RX2
                and set_wins_ok
                and drop_stat_after_clean_clear == 0
                and final_drop_stat == 0
                and drops_after_recovery == 0
                and post_recovery_host_spi_clks == 0
                and all(r["pass"] for r in post_res)
                and writes_delta == 1
                and final_reg_s2 == s2p["val_post"]
                and od_violations == 0
                and bus_contention_cycles == 0
            ),
            "overload_injection": {
                "active_host_spi_clocks": overload_host_spi_clks,
                "imem_burst_readback_intact": imem_intact and t2_imem_intact,
                "stressed_channel": "Port C (Thread 2 RX FIFO -> DROP_RX2 = 0x0040)",
                "rx2_drop_pulses_observed": drop_pulses_rx2,
                "csr_fifo_drop_stat_addr": "0x80F8",
                "drop_stat_first_read": f"0x{drop_stat_read1:04X}",
                "drop_stat_sticky_second_read": f"0x{drop_stat_read2:04X}",
                "spi_wr_to_csr_we_calibrated_clks": spi_wr_to_csr_we_clks,
                "same_cycle_set_wins_over_clear": {
                    "verified": set_wins_ok,
                    "collisions": same_cycle_set_wins_hits,
                    "drop_stat_readback_after_colliding_w1c": f"0x{drop_stat_after_colliding_w1c:04X}",
                },
            },
            "recovery_and_commit_once": {
                "drop_stat_after_clean_w1c": f"0x{drop_stat_after_clean_clear:04X}",
                "drop_stat_final": f"0x{final_drop_stat:04X}",
                "drops_during_post_recovery": drops_after_recovery,
                "host_spi_clocks_during_post_recovery_porta": post_recovery_host_spi_clks,
                "pre_fault_committed_writes": pre_fault_writes_cnt,
                "post_recovery_committed_writes": post_stats[0],
                "post_recovery_write_commit_delta": writes_delta,
                "committed_exactly_once": writes_delta == 1,
                "pre_fault_state_uncorrupted": post_res[0]["pass"],
                "post_recovery_write_ack_valid": post_res[1]["pass"],
                "post_recovery_readback_val_post": f"0x{final_reg_s2:04X}",
                "expected_val_post": f"0x{s2p['val_post']:04X}",
                "pre_fault_txn": pre_res[0],
                "post_recovery_txns": post_res,
            },
            "od_violations": od_violations,
            "bus_contention_cycles": bus_contention_cycles,
        }

    @cocotb.test()
    async def sim_u5_host_disconnected_4port_and_overload(dut):
        cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
        bus = HostAndWireBus(dut, half=2)

        # 1. Compile & hash ALL 5 frozen images BEFORE independent peer chooses its sequence!
        bundle = compile_and_hash_frozen_bundle()
        peer_seq = generate_independent_peer_sequence(bundle)

        # 2. Stage 1 — Live 4-Port Host-Disconnected Autonomous Run
        conc = await _run_window_capture(
            dut,
            bus,
            bundle,
            peer_seq,
            enable_ports=("A", "B", "C", "D"),
        )
        window_clks = conc["window_clks"]

        # 3. Matched Solo Baselines for Ports B, C, and D on the EXACT same v0.4.1 RTL & window length
        solo_b = await _run_window_capture(
            dut,
            bus,
            bundle,
            peer_seq,
            enable_ports=("B",),
            fixed_window_clks=window_clks,
        )
        solo_c = await _run_window_capture(
            dut,
            bus,
            bundle,
            peer_seq,
            enable_ports=("C",),
            fixed_window_clks=window_clks,
        )
        solo_d = await _run_window_capture(
            dut,
            bus,
            bundle,
            peer_seq,
            enable_ports=("D",),
            fixed_window_clks=window_clks,
        )

        # Compute exact solo-vs-concurrent edge & OE equality for Ports B, C, and D!
        eq_b_uio = _edges_delta_vs_solo(solo_b["port_b"]["uio_edges"], conc["port_b"]["uio_edges"])
        eq_b_oe = _edges_delta_vs_solo(solo_b["port_b"]["oe_edges"], conc["port_b"]["oe_edges"])
        eq_b_bytes = solo_b["port_b"]["received_bytes"] == conc["port_b"]["received_bytes"]

        eq_c_uio = _edges_delta_vs_solo(solo_c["port_c"]["uio_edges"], conc["port_c"]["uio_edges"])
        eq_c_oe = _edges_delta_vs_solo(solo_c["port_c"]["oe_edges"], conc["port_c"]["oe_edges"])
        eq_c_mosi = solo_c["port_c"]["mosi_decoded_bytes"] == conc["port_c"]["mosi_decoded_bytes"]
        eq_c_miso = solo_c["port_c"]["miso_captured_bytes"] == conc["port_c"]["miso_captured_bytes"]

        eq_d_uio = _edges_delta_vs_solo(solo_d["port_d"]["uio_edges"], conc["port_d"]["uio_edges"])
        eq_d_oe = _edges_delta_vs_solo(solo_d["port_d"]["oe_edges"], conc["port_d"]["oe_edges"])
        eq_d_uo = _edges_delta_vs_solo(solo_d["port_d"]["uo_edges"], conc["port_d"]["uo_edges"])

        # Compute exact simultaneous 4-port on-wire overlap window!
        spans = {
            "port_a": (conc["port_a"]["first_wire_cyc"], conc["port_a"]["last_wire_cyc"]),
            "port_b": (conc["port_b"]["first_wire_cyc"], conc["port_b"]["last_wire_cyc"]),
            "port_c": (conc["port_c"]["first_wire_cyc"], conc["port_c"]["last_wire_cyc"]),
            "port_d": (conc["port_d"]["first_wire_cyc"], conc["port_d"]["last_wire_cyc"]),
        }
        overlap_start = max(s[0] for s in spans.values())
        overlap_end = min(s[1] for s in spans.values())
        overlap_clks = max(0, overlap_end - overlap_start)
        porta_span_clks = spans["port_a"][1] - spans["port_a"][0]
        porta_overlap_pct = round(100.0 * min(overlap_clks, porta_span_clks) / max(1, porta_span_clks), 2)

        # Strip raw edge arrays from JSON receipt (keep counts & exact equality summaries compact!)
        conc_port_b_summary = {k: v for k, v in conc["port_b"].items() if k not in ("uio_edges", "oe_edges", "received_bytes")}
        conc_port_b_summary["sample_received_hex"] = [f"0x{b:02X}" for b in conc["port_b"]["received_bytes"][:8]]
        conc_port_c_summary = {
            k: v for k, v in conc["port_c"].items()
            if k not in ("uio_edges", "oe_edges", "miso_captured_bytes", "mosi_decoded_bytes")
        }
        conc_port_c_summary["sample_miso_hex"] = [f"0x{b:02X}" for b in conc["port_c"]["miso_captured_bytes"][:8]]
        conc_port_d_summary = {k: v for k, v in conc["port_d"].items() if k not in ("uio_edges", "oe_edges", "uo_edges")}

        # 4. Stage 2 — Deliberate Overload & Observable Fault/Recovery Run
        stage2 = await _run_stage2_overload_and_recovery(dut, bus, bundle, peer_seq)

        # Verify frozen image hashes did not change post-run
        bundle_post = compile_and_hash_frozen_bundle()
        hashes_immutable = bundle_post.bundle_sha256 == bundle.bundle_sha256

        stage1_pass = (
            conc["host_spi_clocks_during_run"] == 0
            and conc["host_spi_sck_high_cycles_during_run"] == 0
            and conc["host_spi_csn_low_cycles_during_run"] == 0
            and conc["host_spi_bus_reqs_during_run"] == 0
            and conc["od_violations"] == 0
            and conc["bus_contention_cycles"] == 0
            and conc["fifo_drop_stat_post_run"] == "0x0000"
            and conc["port_a"]["all_transactions_pass"]
            and conc["port_a"]["be_telemetry"]["writes_committed"] == 2
            and conc["port_a"]["be_telemetry"]["reads_served"] == 2
            and conc["port_a"]["be_telemetry"]["bad_crc_rejected"] == 1
            and conc["port_a"]["be_telemetry"]["truncated_rejected"] == 1
            and conc["port_a"]["be_telemetry"]["extra_byte_rejected"] == 1
            and conc["port_a"]["final_committed_reg_val"] == conc["port_a"]["expected_final_reg_val"]
            and conc["port_b"]["all_bytes_ok"]
            and conc["port_c"]["all_ok"]
            and conc["port_d"]["pwm_verification"]["ok"]
            and overlap_clks > 0
            and porta_overlap_pct == 100.0
            and eq_b_uio["exact_equal"] and eq_b_oe["exact_equal"] and eq_b_bytes
            and eq_c_uio["exact_equal"] and eq_c_oe["exact_equal"] and eq_c_mosi and eq_c_miso
            and eq_d_uio["exact_equal"] and eq_d_oe["exact_equal"] and eq_d_uo["exact_equal"]
            and hashes_immutable
        )

        receipt = {
            "suite": "v0.4.1 Host-Disconnected Stateful 4-Port Concurrent Live Challenge + Deliberate Overload/Recovery",
            "rtl_target": "tt_um_lucasew0_braavos_v02 (v0.4.1) + IHP 512x16 SRAM behavioral macros",
            "simulator": "iverilog + cocotb",
            "sys_clk_hz": SYS_CLK_HZ,
            "chip_id": conc["chip_id"],
            "hw_rev": conc["hw_rev"],
            "frozen_firmware": {
                **bundle.to_receipt_dict(),
                "peer_chosen_after_firmware_freeze": peer_seq["peer_chosen_after_firmware_freeze"],
                "peer_values_absent_from_be_binary": peer_seq["peer_values_absent_from_be_binary"],
                "hashes_verified_immutable_post_run": hashes_immutable,
            },
            "stage1_autonomous_4port": {
                "pass": stage1_pass,
                "wheel_phase_at_start": {
                    "concurrent": conc["wheel_phase_at_start"],
                    "solo_b": solo_b["wheel_phase_at_start"],
                    "solo_c": solo_c["wheel_phase_at_start"],
                    "solo_d": solo_d["wheel_phase_at_start"],
                },
                "autonomous_window_clks": window_clks,
                "autonomous_window_us": round(window_clks * CLK_US, 3),
                "host_spi_clocks_during_run": conc["host_spi_clocks_during_run"],
                "host_spi_sck_high_cycles_during_run": conc["host_spi_sck_high_cycles_during_run"],
                "host_spi_csn_low_cycles_during_run": conc["host_spi_csn_low_cycles_during_run"],
                "host_spi_bus_reqs_during_run": conc["host_spi_bus_reqs_during_run"],
                "od_violations": conc["od_violations"],
                "bus_contention_cycles": conc["bus_contention_cycles"],
                "fifo_drop_stat_post_run": conc["fifo_drop_stat_post_run"],
                "simultaneous_4port_overlap": {
                    "port_spans_clks": {k: list(v) for k, v in spans.items()},
                    "overlap_start_cyc": overlap_start,
                    "overlap_end_cyc": overlap_end,
                    "overlap_clks": overlap_clks,
                    "overlap_us": round(overlap_clks * CLK_US, 3),
                    "porta_covered_by_all_4_pct": porta_overlap_pct,
                },
                "port_a_stateful_tagged_reg": conc["port_a"],
                "port_b_async_uart_rx": conc_port_b_summary,
                "port_c_full_duplex_spi_mode0": conc_port_c_summary,
                "port_d_asymmetric_pwm_ppm": conc_port_d_summary,
                "solo_vs_concurrent_exact_equality": {
                    "port_b": {
                        "uio_edges": eq_b_uio,
                        "oe_edges": eq_b_oe,
                        "payload_exact_equal": eq_b_bytes,
                        "solo_host_spi_clks": solo_b["host_spi_clocks_during_run"],
                    },
                    "port_c": {
                        "uio_edges": eq_c_uio,
                        "oe_edges": eq_c_oe,
                        "mosi_payload_exact_equal": eq_c_mosi,
                        "miso_payload_exact_equal": eq_c_miso,
                        "solo_host_spi_clks": solo_c["host_spi_clocks_during_run"],
                    },
                    "port_d": {
                        "uio_edges": eq_d_uio,
                        "oe_edges": eq_d_oe,
                        "uo_sync_edges": eq_d_uo,
                        "solo_host_spi_clks": solo_d["host_spi_clocks_during_run"],
                    },
                },
            },
            "stage2_deliberate_overload_recovery": stage2,
            "overall_pass": bool(stage1_pass and stage2["pass"]),
        }

        (WORK_DIR / "u5_receipt.json").write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")
        assert receipt["overall_pass"], (
            f"U5 challenge failed: stage1_pass={stage1_pass}, stage2_pass={stage2['pass']}"
        )


# =============================================================================
# Host Orchestrator & Pytest Entry Points
# =============================================================================
_SIM_CACHE: Dict[str, Any] = {}


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _run_sim_uncached() -> Dict[str, Any]:
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    tb_v = WORK_DIR / "tb_u5_v041.v"
    tb_v.write_text(TB_U5_VERILOG, encoding="utf-8")
    vvp_path = WORK_DIR / "tb_u5_v041.vvp"

    sources = [
        _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        _SRC_DIR / "braavos_host_spi.v",
        _SRC_DIR / "braavos_fifo.v",
        _SRC_DIR / "braavos_crc.v",
        _SRC_DIR / "braavos_byte_engine.v",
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
            "iverilog",
            "-g2005",
            "-DFUNCTIONAL",
            "-DSIM",
            f"-I{_RTL_DIR}",
            "-s",
            "tb_u5_v041",
            "-o",
            str(vvp_path),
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
    env["U5_COCOTB"] = "1"
    env["COCOTB_TEST_MODULES"] = "test_host_disconnected_4port_v041"
    env["COCOTB_TOPLEVEL"] = "tb_u5_v041"
    env["COCOTB_TEST_FILTER"] = "sim_u5_host_disconnected_4port_and_overload$"
    env["COCOTB_RESULTS_FILE"] = str(WORK_DIR / "results.xml")
    env["COCOTB_LOG_LEVEL"] = "WARNING"
    env["PYTHONPATH"] = f"{_THIS_DIR}:{_REPO_ROOT}:{_SW_DIR}:{_V01_SW_DIR}:{env.get('PYTHONPATH', '')}"

    res_file = WORK_DIR / "u5_receipt.json"
    if res_file.exists():
        res_file.unlink()

    proc = subprocess.run(
        ["vvp", "-m", vpi_entry, str(vvp_path)],
        cwd=WORK_DIR,
        env=env,
        capture_output=True,
        text=True,
        timeout=600,
    )
    if proc.returncode != 0 or not res_file.exists():
        raise RuntimeError(
            f"Live iverilog simulation failed (rc={proc.returncode}):\n"
            f"stdout:\n{proc.stdout[-2000:]}\nstderr:\n{proc.stderr[-2000:]}"
        )
    xml_txt = (WORK_DIR / "results.xml").read_text(encoding="utf-8")
    if "<failure" in xml_txt or "<error" in xml_txt:
        raise RuntimeError(f"Cocotb reported failure:\n{xml_txt[-2000:]}")

    receipt = json.loads(res_file.read_text(encoding="utf-8"))
    if os.environ.get("BRAAVOS_WRITE_RESULTS") == "1":
        RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
        RESULTS_JSON.write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")
    return receipt


def _ensure_sim() -> Dict[str, Any]:
    if "error" in _SIM_CACHE:
        raise _SIM_CACHE["error"]
    if "data" in _SIM_CACHE:
        return _SIM_CACHE["data"]
    try:
        data = _run_sim_uncached()
        _SIM_CACHE["data"] = data
        return data
    except Exception as exc:
        _SIM_CACHE["error"] = exc
        raise


def test_01_frozen_image_compilation_and_pre_peer_hashing() -> None:
    """All 4 thread images + Byte Engine image are compiled & SHA-256 hashed before peer choice."""
    r = _ensure_sim()
    ff = r["frozen_firmware"]
    assert ff["compiled_before_peer_choice"] is True
    assert ff["peer_chosen_after_firmware_freeze"] is True
    assert ff["peer_values_absent_from_be_binary"] is True
    assert ff["hashes_verified_immutable_post_run"] is True
    for key in ("thread0_porta", "thread1_portb", "thread2_portc", "thread3_portd", "byte_engine_porta"):
        assert len(ff[key]["sha256"]) == 64
        assert ff[key]["u16_words"] > 0
    assert len(ff["frozen_bundle_sha256"]) == 64
    assert r["chip_id"] == "0xC402"
    assert r["hw_rev"] == "0x0401"


def test_02_stage1_host_disconnected_4port_stateful_challenge() -> None:
    """Stage 1: 0 Host SPI clocks after arming; all 4 ports pass with explicit pin-to-pin timestamps."""
    s1 = _ensure_sim()["stage1_autonomous_4port"]
    assert s1["pass"] is True
    assert s1["host_spi_clocks_during_run"] == 0
    assert s1["host_spi_sck_high_cycles_during_run"] == 0
    assert s1["host_spi_csn_low_cycles_during_run"] == 0
    assert s1["host_spi_bus_reqs_during_run"] == 0
    assert s1["od_violations"] == 0
    assert s1["bus_contention_cycles"] == 0
    assert s1["fifo_drop_stat_post_run"] == "0x0000"

    # Port A: Stateful tagged register bank + all 3 malformed rejections + explicit timestamps
    pa = s1["port_a_stateful_tagged_reg"]
    assert pa["all_transactions_pass"] is True
    assert len(pa["transactions"]) == 7
    assert pa["final_committed_reg_val"] == pa["expected_final_reg_val"]
    tel = pa["be_telemetry"]
    assert tel["writes_committed"] == 2
    assert tel["reads_served"] == 2
    assert tel["bad_crc_rejected"] == 1
    assert tel["truncated_rejected"] == 1
    assert tel["extra_byte_rejected"] == 1
    assert tel["bad_op_rejected"] == 0
    for txn in pa["transactions"]:
        assert txn["pass"] is True
        assert txn["first_ingress_edge_cyc"] > 0
        assert txn["last_validated_input_edge_cyc"] > txn["first_ingress_edge_cyc"]
        if txn["expect_reply"]:
            assert txn["first_reply_edge_cyc"] > txn["last_validated_input_edge_cyc"]
            assert txn["final_reply_edge_cyc"] > txn["first_reply_edge_cyc"]
            assert txn["turnaround_clks"] > 0
            assert txn["spurious_reply_edges"] == 0
        else:
            assert txn["quiet_window_clks"] >= 1200
            assert txn["spurious_reply_edges"] == 0

    # Port B: Async UART RX nominal + +2% drift
    pb = s1["port_b_async_uart_rx"]
    assert pb["nominal_bytes_ok"] is True
    assert pb["drift_p2_bytes_ok"] is True
    assert pb["all_bytes_ok"] is True

    # Port C: Continuous Full-Duplex SPI Mode 0
    pc = s1["port_c_full_duplex_spi_mode0"]
    assert pc["mosi_ok"] is True
    assert pc["miso_ok"] is True
    assert pc["all_ok"] is True
    assert pc["complete_4b_frames"] >= 10

    # Port D: Asymmetric PWM/PPM waveform generator
    pd = s1["port_d_asymmetric_pwm_ppm"]
    assert pd["pwm_verification"]["ok"] is True
    assert pd["pwm_verification"]["complete_frames"] >= 50


def test_03_stage1_simultaneous_overlap_and_zero_cycle_solo_equality() -> None:
    """Stage 1: 100% simultaneous 4-port on-wire overlap + exact 0-cycle edge & OE equality vs solo."""
    s1 = _ensure_sim()["stage1_autonomous_4port"]
    ov = s1["simultaneous_4port_overlap"]
    assert ov["overlap_clks"] > 0
    assert ov["porta_covered_by_all_4_pct"] == 100.0

    eq = s1["solo_vs_concurrent_exact_equality"]
    # Port B
    assert eq["port_b"]["uio_edges"]["exact_equal"] is True
    assert eq["port_b"]["uio_edges"]["max_delta_clks"] == 0
    assert eq["port_b"]["uio_edges"]["concurrent_count"] > 200
    assert eq["port_b"]["oe_edges"]["exact_equal"] is True
    assert eq["port_b"]["payload_exact_equal"] is True
    assert eq["port_b"]["solo_host_spi_clks"] == 0

    # Port C
    assert eq["port_c"]["uio_edges"]["exact_equal"] is True
    assert eq["port_c"]["uio_edges"]["max_delta_clks"] == 0
    assert eq["port_c"]["uio_edges"]["concurrent_count"] > 500
    assert eq["port_c"]["oe_edges"]["exact_equal"] is True
    assert eq["port_c"]["mosi_payload_exact_equal"] is True
    assert eq["port_c"]["miso_payload_exact_equal"] is True
    assert eq["port_c"]["solo_host_spi_clks"] == 0

    # Port D
    assert eq["port_d"]["uio_edges"]["exact_equal"] is True
    assert eq["port_d"]["uio_edges"]["max_delta_clks"] == 0
    assert eq["port_d"]["uio_edges"]["concurrent_count"] > 400
    assert eq["port_d"]["oe_edges"]["exact_equal"] is True
    assert eq["port_d"]["uo_sync_edges"]["exact_equal"] is True
    assert eq["port_d"]["solo_host_spi_clks"] == 0


def test_04_stage2_deliberate_overload_fault_and_recovery() -> None:
    """Stage 2: Active Host SPI bursts + intentional RX FIFO overflow + set-wins-over-clear + recovery."""
    s2 = _ensure_sim()["stage2_deliberate_overload_recovery"]
    assert s2["pass"] is True
    assert s2["od_violations"] == 0
    assert s2["bus_contention_cycles"] == 0

    ov = s2["overload_injection"]
    assert ov["active_host_spi_clocks"] > 0
    assert ov["imem_burst_readback_intact"] is True
    assert ov["rx2_drop_pulses_observed"] >= 2
    assert ov["drop_stat_first_read"] == "0x0040"
    assert ov["drop_stat_sticky_second_read"] == "0x0040"
    assert ov["same_cycle_set_wins_over_clear"]["verified"] is True
    assert ov["same_cycle_set_wins_over_clear"]["drop_stat_readback_after_colliding_w1c"] == "0x0040"

    rec = s2["recovery_and_commit_once"]
    assert rec["drop_stat_after_clean_w1c"] == "0x0000"
    assert rec["drop_stat_final"] == "0x0000"
    assert rec["drops_during_post_recovery"] == 0
    assert rec["host_spi_clocks_during_post_recovery_porta"] == 0
    assert rec["pre_fault_state_uncorrupted"] is True
    assert rec["post_recovery_write_ack_valid"] is True
    assert rec["committed_exactly_once"] is True
    assert rec["post_recovery_write_commit_delta"] == 1
    assert rec["post_recovery_readback_val_post"] == rec["expected_val_post"]


def test_05_receipt_written_and_hygiene_clean() -> None:
    """Full receipt exists at v02/verif/results/host_disconnected_4port_v041.json with zero path leaks."""
    _ensure_sim()
    assert RESULTS_JSON.is_file(), f"Missing receipt {RESULTS_JSON}"
    txt = RESULTS_JSON.read_text(encoding="utf-8")
    parsed = json.loads(txt)
    assert parsed["overall_pass"] is True
    sep = chr(47)
    forbidden = re.compile(r"(?:" + re.escape(sep + "home" + sep) + r"|" + re.escape(sep + "Users" + sep) + r")")
    assert not forbidden.search(txt), "Detected hardcoded machine home path in receipt JSON!"


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="v0.4.1 Host-Disconnected Stateful 4-Port Concurrent Challenge + Overload/Recovery Trial"
    )
    ap.add_argument("--out", type=Path, default=RESULTS_JSON, help="Output receipt JSON path")
    args = ap.parse_args(argv)

    t0 = time.monotonic()
    tests = [
        test_01_frozen_image_compilation_and_pre_peer_hashing,
        test_02_stage1_host_disconnected_4port_stateful_challenge,
        test_03_stage1_simultaneous_overlap_and_zero_cycle_solo_equality,
        test_04_stage2_deliberate_overload_fault_and_recovery,
        test_05_receipt_written_and_hygiene_clean,
    ]
    failed = 0
    for fn in tests:
        ts = time.monotonic()
        try:
            fn()
            print(f"[PASS] {fn.__name__:<60s} ({time.monotonic() - ts:.2f}s)")
        except Exception as exc:
            failed += 1
            print(f"[FAIL] {fn.__name__:<60s} ({time.monotonic() - ts:.2f}s): {exc}")

    if "data" in _SIM_CACHE and args.out != RESULTS_JSON:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(_SIM_CACHE["data"], indent=2) + "\n", encoding="utf-8")

    print(f"\nCompleted in {time.monotonic() - t0:.2f}s -> {args.out}")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
