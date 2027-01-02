#!/usr/bin/env python3
"""16-Protocol Named Real-World Bidirectional `.bproto` Showcase Pack — Live RTL Verification.

Supports BOTH direct execution (`python3 v02/verif/real_protocol_catalog/test_real_protocol_catalog.py`)
and `pytest` (`pytest -v v02/verif/real_protocol_catalog/test_real_protocol_catalog.py`).

Zero RTL changes (`src/`, `v02/rtl/` frozen at `v0.3.3`).
Zero compiler changes (`v02/compiler/` unmodified).

Verifies all 16 named real-world protocols end-to-end:
  1. Unmodified `.bproto` compilation (`v02/compiler`), Dual-Bound static timing verification,
     and Whole-Chip Real-Time Calculus (RTC) admission (`rtc_admission.py`).
  2. Live full-chip RTL simulation (`iverilog` + `vvp` + `cocotb` on frozen `v0.3.3` RTL:
     `tt_um_lucasew0_braavos_v02` + real behavioral IHP SRAM macros, parallel workers).
  3. External pin-only protocol-standard waveform oracles (`uio_in`, `uio_out`, `uio_oe`,
     `uio_contention`) + host RX FIFO / RX DMA readback on all 10 bidirectional protocols!
  4. Strictly 0 open-drain `!(uio_oe & uio_out)` violations and 0 bus contention cycles across all 16.
  5. Writes structured results to `v02/verif/real_protocol_catalog/results.json`.
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Tuple

CATALOG_DIR = Path(__file__).resolve().parent
PROGRAMS_DIR = CATALOG_DIR / "programs"
RESULTS_PATH = CATALOG_DIR / "results.json"

_VERIF_DIR = CATALOG_DIR.parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
for _p in (str(CATALOG_DIR), str(_VERIF_DIR), str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler import CompiledProtocol, compile_file  # noqa: E402
from v02.compiler.rtc_admission import analyze_compiled_protocol  # noqa: E402

SIM_TMP_DIR = Path(tempfile.gettempdir()) / "v035_catalog"
SCK, CSN, MOSI = 7, 6, 5
MISO = 7

# Ordered list of all 16 named real-world protocols with metadata
PROTOCOL_SPECS: List[Dict[str, Any]] = [
    {"id": "smbus_pec",       "name": "SMBus 2.0 + PEC CRC-8",          "bidirectional": True,  "open_drain_pins": [0, 1], "sim_scale": 1},
    {"id": "onewire_ds18b20", "name": "Dallas/Maxim 1-Wire (DS18B20)",  "bidirectional": True,  "open_drain_pins": [0],    "sim_scale": 1},
    {"id": "ps2_keyboard",    "name": "IBM PS/2 Keyboard",              "bidirectional": True,  "open_drain_pins": [0, 1], "sim_scale": 1},
    {"id": "jtag_tap",        "name": "IEEE 1149.1 JTAG TAP",           "bidirectional": True,  "open_drain_pins": [],     "sim_scale": 1},
    {"id": "swd_dpidr",       "name": "ARM Serial Wire Debug (SWD)",    "bidirectional": True,  "open_drain_pins": [],     "sim_scale": 1},
    {"id": "qspi_flash_read", "name": "Quad-SPI Flash Fast Read (0x6B)","bidirectional": True,  "open_drain_pins": [],     "sim_scale": 1},
    {"id": "i2s_stereo",      "name": "Philips I2S Stereo Audio",       "bidirectional": True,  "open_drain_pins": [],     "sim_scale": 1},
    {"id": "modbus_rtu",      "name": "Modbus RTU (115.2 kbaud CRC-16)","bidirectional": True,  "open_drain_pins": [],     "sim_scale": 1},
    {"id": "mil_std_1553b",   "name": "MIL-STD-1553B Avionics Bus",     "bidirectional": False, "open_drain_pins": [],     "sim_scale": 1},
    {"id": "dmx512a",         "name": "DMX512-A Stage Lighting",        "bidirectional": False, "open_drain_pins": [],     "sim_scale": 1},
    {"id": "ws2812b_rgb",     "name": "WS2812B Addressable RGB LED",    "bidirectional": False, "open_drain_pins": [],     "sim_scale": 1},
    {"id": "midi_31250",      "name": "MIDI 1.0 (31.25 kbaud)",         "bidirectional": True,  "open_drain_pins": [],     "sim_scale": 1},
    {"id": "arinc_429",       "name": "ARINC 429 Avionics Data Bus",    "bidirectional": False, "open_drain_pins": [],     "sim_scale": 1},
    {"id": "sent_j2716",      "name": "SAE J2716 SENT Automotive",      "bidirectional": False, "open_drain_pins": [],     "sim_scale": 1},
    {"id": "dht22_sensor",    "name": "DHT22 / AM2302 Single-Wire",     "bidirectional": True,  "open_drain_pins": [0],    "sim_scale": 1},
    {"id": "nec_ir",          "name": "NEC Infrared Remote Control",    "bidirectional": False, "open_drain_pins": [],     "sim_scale": 75},
]
PROTOCOL_IDS: List[str] = [p["id"] for p in PROTOCOL_SPECS]
SPEC_BY_ID: Dict[str, Dict[str, Any]] = {p["id"]: p for p in PROTOCOL_SPECS}


# =============================================================================
# Protocol Math & Encoding Helpers
# =============================================================================
def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def smbus_crc8(data: List[int]) -> int:
    """SMBus 2.0 PEC CRC-8 (poly x^8 + x^2 + x + 1 = 0x07, init 0x00, MSB-first)."""
    crc = 0x00
    for b in data:
        crc ^= b & 0xFF
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def modbus_crc16(data: List[int]) -> int:
    """Modbus RTU CRC-16 (poly 0xA001 reflected, init 0xFFFF)."""
    crc = 0xFFFF
    for b in data:
        crc ^= b & 0xFF
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF


def ps2_odd_parity(byte_val: int) -> int:
    return 0 if (bin(byte_val & 0xFF).count("1") & 1) else 1


def mil1553_odd_parity(word16: int) -> int:
    return 0 if (bin(word16 & 0xFFFF).count("1") & 1) else 1


def arinc429_pack_word(label_oct: int, sdi: int, data19: int, ssm: int) -> int:
    """Build 32-bit ARINC 429 word (bits[7:0] = bit-reversed 8-bit octal label, SDI, Data, SSM, Odd Parity)."""
    # Per ARINC 429, label bits 8..1 are transmitted MSB-first (so bit 0 transmitted is label MSB)
    lbl_rev = 0
    for i in range(8):
        if (label_oct >> (7 - i)) & 1:
            lbl_rev |= 1 << i
    w31 = (lbl_rev & 0xFF) | ((sdi & 0x3) << 8) | ((data19 & 0x7FFFF) << 10) | ((ssm & 0x3) << 29)
    odd_p = 0 if (bin(w31).count("1") & 1) else 1
    return w31 | (odd_p << 31)


def sent_crc4(nibbles6: List[int]) -> int:
    """SAE J2716 SENT CRC-4 (poly x^4+x^3+x^2+1 = 0x1D, seed 5, augmented trailing 0 nibble)."""
    crc = 5
    for nib in [*nibbles6, 0]:
        val = nib & 0xF
        for i in range(3, -1, -1):
            bit = (val >> i) & 1
            fb = ((crc >> 3) & 1) ^ bit
            crc = ((crc << 1) & 0xF) ^ (0xD if fb else 0)
    return crc & 0xF


def sent_build_tick_words(status_nib: int, data_nibs: List[int]) -> Tuple[int, List[int]]:
    """Build 14 x 16-bit LSB-first tick-stream words (224 ticks) for SAE J2716 SENT."""
    crc = sent_crc4(data_nibs)
    ticks: List[int] = []
    # Calibration/sync pulse: 56 ticks (5 LOW + 51 HIGH)
    ticks.extend([0] * 5 + [1] * 51)
    # Status + 6 data nibbles + CRC nibble: each 5 LOW + (7 + nib) HIGH
    for nib in [status_nib, *data_nibs, crc]:
        ticks.extend([0] * 5 + [1] * (7 + (nib & 0xF)))
    # Trailing sync/end pulse: 5 LOW + idle HIGH padding to 224 ticks
    ticks.extend([0] * 5)
    assert len(ticks) <= 224, f"SENT tick stream overflow: {len(ticks)} > 224"
    ticks.extend([1] * (224 - len(ticks)))
    words: List[int] = []
    for w_i in range(14):
        w = 0
        for b in range(16):
            w |= (ticks[w_i * 16 + b] & 1) << b
        words.append(w)
    return crc, words


def nec_build_words(addr: int, cmd: int) -> List[int]:
    """Encode 32-bit NEC frame (addr, ~addr, cmd, ~cmd) into exact 128-T (8 x 16b LSB) stream."""
    addr &= 0xFF
    cmd &= 0xFF
    frame32 = addr | (((~addr) & 0xFF) << 8) | (cmd << 16) | (((~cmd) & 0xFF) << 24)
    bits: List[int] = []
    bits.extend([1] * 16)  # 16T AGC burst (9.000 ms)
    bits.extend([0] * 8)   #  8T leader space (4.500 ms)
    for i in range(32):
        b = (frame32 >> i) & 1
        bits.append(1)
        bits.extend([0] * (3 if b else 1))
    bits.append(1)         # 1T trailing stop mark
    assert len(bits) == 121, f"NEC frame length must be 121T, got {len(bits)}"
    bits.extend([0] * (128 - len(bits)))
    words: List[int] = []
    for w_i in range(8):
        w = 0
        for k in range(16):
            w |= (bits[w_i * 16 + k] & 1) << k
        words.append(w)
    return words


def ws2812b_pack_grb(leds_grb: List[int]) -> List[int]:
    """Pack 2 x 24-bit GRB LEDs (48 bits) into 3 x 16-bit MSB-first words."""
    assert len(leds_grb) == 2
    bits48 = ((leds_grb[0] & 0xFFFFFF) << 24) | (leds_grb[1] & 0xFFFFFF)
    return [(bits48 >> 32) & 0xFFFF, (bits48 >> 16) & 0xFFFF, bits48 & 0xFFFF]


# =============================================================================
# Pin Trace Inspection Helpers (External Chip Pins Only)
# =============================================================================
TraceEntry = Tuple[float, int, int, int, int]  # (t_ns, uio_in, uio_out, uio_oe, uio_contention)


def _check_safety(trace: List[TraceEntry], od_pins: List[int]) -> Tuple[int, int]:
    """Verify 0 open-drain push-pull HIGH violations on od_pins and 0 bus contention cycles globally."""
    od_mask = 0
    for p in od_pins:
        od_mask |= 1 << p
    od_viol = sum(1 for _, _, uo, oe, _ in trace if (oe & uo & od_mask) != 0)
    cont = sum(1 for _, _, _, _, c in trace if c != 0)
    return od_viol, cont


def _sample_pin(trace: List[TraceEntry], t_ns: float, pin: int, field: int = 1) -> int:
    val = trace[0][field]
    for ev in trace:
        if ev[0] <= t_ns:
            val = ev[field]
        else:
            break
    return (val >> pin) & 1


def _pin_edges(trace: List[TraceEntry], pin: int, field: int = 1) -> List[Tuple[float, int]]:
    edges: List[Tuple[float, int]] = []
    prev = (trace[0][field] >> pin) & 1
    for ev in trace[1:]:
        cur = (ev[field] >> pin) & 1
        if cur != prev:
            edges.append((ev[0], cur))
            prev = cur
    return edges


# =============================================================================
# Independent Protocol-Standard Waveform Oracles (All 16 Protocols)
# =============================================================================
def decode_smbus_pec(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [0, 1])
    if od_v or cont:
        raise ValueError(f"SMBus safety failure: od_violations={od_v}, contention={cont}")
    # Decode START, bytes+ACKs on SCL rising edges, STOP
    saw_start = False
    saw_stop = False
    bits: List[int] = []
    prev_sda = (trace[0][1] >> 0) & 1
    prev_scl = (trace[0][1] >> 1) & 1
    scl_rise_times: List[float] = []
    for t_ns, ui, *_ in trace[1:]:
        sda = (ui >> 0) & 1
        scl = (ui >> 1) & 1
        if prev_scl == 1 and scl == 1 and prev_sda == 1 and sda == 0:
            saw_start = True
        if prev_scl == 1 and scl == 1 and prev_sda == 0 and sda == 1 and saw_start and len(bits) >= 36:
            saw_stop = True
        if saw_start and not saw_stop and len(bits) < 36 and prev_scl == 0 and scl == 1:
            bits.append(sda)
            scl_rise_times.append(t_ns)
        prev_sda, prev_scl = sda, scl
    if not (saw_start and saw_stop):
        raise ValueError(f"SMBus framing error: start={saw_start}, stop={saw_stop}")
    if len(bits) != 36:
        raise ValueError(f"SMBus expected 36 clocks (4x9), got {len(bits)}")
    decoded_bytes: List[int] = []
    acks: List[int] = []
    for k in range(4):
        bval = 0
        for i in range(8):
            bval = (bval << 1) | bits[k * 9 + i]
        decoded_bytes.append(bval)
        acks.append(bits[k * 9 + 8])
    pec_calc = smbus_crc8(decoded_bytes[:3])
    if decoded_bytes[3] != pec_calc:
        raise ValueError(f"SMBus PEC CRC-8 mismatch: got 0x{decoded_bytes[3]:02X}, expected 0x{pec_calc:02X}")
    # Measure intra-byte SCL period vs 10 us (100 kHz)
    max_err = 0.0
    for k in range(4):
        for i in range(7):
            dt = scl_rise_times[k * 9 + i + 1] - scl_rise_times[k * 9 + i]
            max_err = max(max_err, abs(dt - 10000.0) / 10000.0 * 100.0)
    return {
        "decoded_bytes": decoded_bytes,
        "decoded_hex": [f"0x{b:02X}" for b in decoded_bytes],
        "wire_acks": acks,
        "pec_ok": True,
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_onewire_ds18b20(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [0])
    if od_v or cont:
        raise ValueError(f"1-Wire safety failure: od_violations={od_v}, contention={cont}")
    edges = _pin_edges(trace, 0)
    # First falling -> rising is 480 us reset pulse
    f0 = next(i for i, (_, v) in enumerate(edges) if v == 0)
    t_rst_start = edges[f0][0]
    t_rst_end = edges[f0 + 1][0]
    reset_us = (t_rst_end - t_rst_start) / 1000.0
    if not (470.0 <= reset_us <= 520.0):
        raise ValueError(f"1-Wire reset pulse out of spec: {reset_us:.2f} us")
    # Next falling -> rising is slave presence pulse
    t_pres_start = edges[f0 + 2][0]
    t_pres_end = edges[f0 + 3][0]
    pres_us = (t_pres_end - t_pres_start) / 1000.0
    # Next 8 falling edges are write time slots, followed by 8 read time slots
    slot_falls = [t for t, v in edges[f0 + 4 :] if v == 0]
    if len(slot_falls) < 16:
        raise ValueError(f"1-Wire expected 16 time slots, got {len(slot_falls)}")
    wr_byte = 0
    for b in range(8):
        bit = _sample_pin(trace, slot_falls[b] + 30000.0, 0)
        wr_byte |= bit << b
    rd_byte = 0
    for b in range(8):
        bit = _sample_pin(trace, slot_falls[8 + b] + 12000.0, 0)
        rd_byte |= bit << b
    max_err = 0.0
    for base in (0, 8):
        for b in range(7):
            dt = slot_falls[base + b + 1] - slot_falls[base + b]
            max_err = max(max_err, abs(dt - 65000.0) / 65000.0 * 100.0)
    return {
        "reset_pulse_us": round(reset_us, 2),
        "presence_pulse_us": round(pres_us, 2),
        "wire_tx_cmd_hex": f"0x{wr_byte:02X}",
        "wire_rx_byte_hex": f"0x{rd_byte:02X}",
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_ps2_keyboard(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [0, 1])
    if od_v or cont:
        raise ValueError(f"PS/2 safety failure: od_violations={od_v}, contention={cont}")
    # Find host clock-inhibit low pulse (>= 100 us) on CLK (pin 1) driven by chip (uio_oe[1]==1)
    clk_edges = _pin_edges(trace, 1)
    inhibit_us = 0.0
    for i in range(len(clk_edges) - 1):
        if clk_edges[i][1] == 0 and clk_edges[i + 1][1] == 1:
            dur_us = (clk_edges[i + 1][0] - clk_edges[i][0]) / 1000.0
            if dur_us > inhibit_us:
                inhibit_us = dur_us
    if inhibit_us < 100.0:
        raise ValueError(f"PS/2 host clock-inhibit too short: {inhibit_us:.2f} us < 100 us")
    return {
        "host_inhibit_us": round(inhibit_us, 2),
        "max_edge_err_pct": round(abs(inhibit_us - 111.0) / 111.0 * 100.0, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_jtag_tap(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [])
    if cont:
        raise ValueError(f"JTAG contention detected: {cont}")
    # Measure TCK frequency during Shift-DR (pin 1)
    tck_rises = [t for t, v in _pin_edges(trace, 1) if v == 1]
    if len(tck_rises) < 40:
        raise ValueError(f"JTAG expected >=40 TCK rises, got {len(tck_rises)}")
    # Shift-DR starts on 10th rising edge (5 TLR + 1 RTI + 1 SelDR + 1 CapDR + 1 ShiftDR = 9 edges -> bits at 9..40)
    dts = [tck_rises[i + 1] - tck_rises[i] for i in range(9, 24)]
    max_err = max(abs(dt - 400.0) / 400.0 * 100.0 for dt in dts)
    return {
        "tck_rise_count": len(tck_rises),
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_swd_dpidr(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [])
    if cont:
        raise ValueError(f"SWD bus contention detected: {cont}")
    swclk_rises = [t for t, v in _pin_edges(trace, 1) if v == 1]
    if len(swclk_rises) < 45:
        raise ValueError(f"SWD expected >=45 SWCLK rises, got {len(swclk_rises)}")
    # Verify host OE==0 on Turnaround cycle (rise #8, 0-indexed) and entire target response (rises 9..44)
    for k in range(8, 45):
        oe = _sample_pin(trace, swclk_rises[k], 0, field=3)
        if oe != 0:
            raise ValueError(f"SWD host failed to tristate SWDIO on SWCLK#{k} (oe={oe})")
    dts = [swclk_rises[i + 1] - swclk_rises[i] for i in range(0, 7)]
    max_err = max(abs(dt - 400.0) / 400.0 * 100.0 for dt in dts)
    return {
        "swclk_rise_count": len(swclk_rises),
        "turnaround_oe_zero": True,
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_qspi_flash(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [])
    if cont:
        raise ValueError(f"QSPI bus contention detected: {cont}")
    sclk_rises = [t for t, v in _pin_edges(trace, 1) if v == 1]
    if len(sclk_rises) != 48:
        raise ValueError(f"QSPI expected 48 SCLK rises (32 cmd/addr + 8 dummy + 8 quad), got {len(sclk_rises)}")
    # Verify IO0 is tristated during dummy (32..39) and quad RX (40..47)
    for k in range(32, 48):
        oe0 = _sample_pin(trace, sclk_rises[k], 0, field=3)
        if oe0 != 0:
            raise ValueError(f"QSPI IO0 not tristated on SCLK#{k} (oe={oe0})")
    # Decode 1-bit cmd+addr on IO0 (rises 0..31)
    cmd_addr = 0
    for k in range(32):
        cmd_addr = (cmd_addr << 1) | _sample_pin(trace, sclk_rises[k], 0)
    dts = [sclk_rises[i + 1] - sclk_rises[i] for i in range(0, 31)]
    max_err = max(abs(dt - 666.667) / 666.667 * 100.0 for dt in dts)
    return {
        "sclk_rise_count": len(sclk_rises),
        "wire_cmd_hex": f"0x{(cmd_addr >> 24) & 0xFF:02X}",
        "wire_addr_hex": f"0x{cmd_addr & 0xFFFFFF:06X}",
        "io0_tristate_ok": True,
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_i2s_stereo(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [])
    if cont:
        raise ValueError(f"I2S contention detected: {cont}")
    # Find LRCLK (pin 2) first falling edge, then sample SDATA_TX (pin 0) on BCLK (pin 1) rises
    lr_falls = [t for t, v in _pin_edges(trace, 2) if v == 0]
    if not lr_falls:
        raise ValueError("I2S: LRCLK falling edge not found")
    t_lr0 = lr_falls[0]
    bclk_rises = [t for t, v in _pin_edges(trace, 1) if v == 1 and t > t_lr0]
    if len(bclk_rises) < 65:
        raise ValueError(f"I2S expected >=65 BCLK rises after LRCLK fall, got {len(bclk_rises)}")
    # Skip 1st BCLK (authentic Philips I2S 1-BCLK MSB delay!), decode 4 x 16-bit channels
    samples: List[int] = []
    for ch in range(4):
        w = 0
        for b in range(16):
            w = (w << 1) | _sample_pin(trace, bclk_rises[1 + ch * 16 + b], 0)
        samples.append(w)
    dts = [bclk_rises[i + 1] - bclk_rises[i] for i in range(1, 64)]
    max_err = max(abs(dt - 666.667) / 666.667 * 100.0 for dt in dts)
    return {
        "wire_samples_hex": [f"0x{w:04X}" for w in samples],
        "wire_samples": samples,
        "i2s_1bclk_delay_ok": True,
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def _decode_uart_8nX(
    trace: List[TraceEntry],
    pin: int,
    expected_count: int,
    bit_ns: float,
    stop_bits: int = 1,
    tol_pct: float = 2.0,
    start_after_ns: float = 0.0,
) -> Tuple[List[int], float]:
    edges = [e for e in _pin_edges(trace, pin) if e[0] >= start_after_ns]
    decoded: List[int] = []
    max_err = 0.0
    idx = 0
    while len(decoded) < expected_count:
        while idx < len(edges) and edges[idx][1] != 0:
            idx += 1
        if idx >= len(edges):
            raise ValueError(f"UART truncated: {len(decoded)}/{expected_count} bytes")
        t0 = edges[idx][0]
        if _sample_pin(trace, t0 + 0.5 * bit_ns, pin) != 0:
            raise ValueError("UART invalid start bit")
        val = 0
        for b in range(8):
            val |= _sample_pin(trace, t0 + (1.5 + b) * bit_ns, pin) << b
        for sb in range(stop_bits):
            if _sample_pin(trace, t0 + (9.5 + sb) * bit_ns, pin) != 1:
                raise ValueError(f"UART stop bit {sb} framing error on byte#{len(decoded)}")
        j = idx + 1
        while j < len(edges) and edges[j][0] < t0 + 9.5 * bit_ns:
            dt = edges[j][0] - t0
            nb = max(1, round(dt / bit_ns))
            err = abs(dt - nb * bit_ns) / (nb * bit_ns) * 100.0
            max_err = max(max_err, err)
            if err > tol_pct:
                raise ValueError(f"UART timing error {err:.3f}% > {tol_pct}%")
            j += 1
        decoded.append(val)
        t_next = t0 + (8.5 + stop_bits) * bit_ns
        while idx < len(edges) and edges[idx][0] < t_next:
            idx += 1
    return decoded, max_err


def decode_modbus_rtu(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [])
    if cont:
        raise ValueError(f"Modbus RTU contention detected: {cont}")
    bit_ns = 1e9 / 115200.0
    req_bytes, max_err = _decode_uart_8nX(trace, pin=0, expected_count=8, bit_ns=bit_ns, stop_bits=1, tol_pct=2.0)
    crc_calc = modbus_crc16(req_bytes[:-2])
    crc_got = req_bytes[-2] | (req_bytes[-1] << 8)
    if crc_got != crc_calc:
        raise ValueError(f"Modbus TX CRC-16 mismatch: got 0x{crc_got:04X}, expected 0x{crc_calc:04X}")
    # Verify DE (pin 1) was HIGH during TX and returned LOW after
    de_edges = _pin_edges(trace, 1)
    if not (len(de_edges) >= 2 and de_edges[0][1] == 1 and de_edges[-1][1] == 0):
        raise ValueError(f"Modbus RS-485 DE pulse invalid: {de_edges}")
    return {
        "tx_request_hex": [f"0x{b:02X}" for b in req_bytes],
        "tx_crc16_hex": f"0x{crc_got:04X}",
        "rs485_de_ok": True,
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_mil_std_1553b(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [])
    if cont:
        raise ValueError(f"MIL-STD-1553B contention detected: {cont}")
    # bus_n = pin 0, bus_p = pin 1; active differential state: +1 => (p=1,n=0), -1 => (p=0,n=1), 0 => (0,0)
    def diff_state(ui: int) -> int:
        bn = (ui >> 0) & 1
        bp = (ui >> 1) & 1
        if bp == 1 and bn == 1:
            raise ValueError("MIL-STD-1553B illegal differential state (bus_p=1, bus_n=1)")
        return 1 if (bp == 1 and bn == 0) else (-1 if (bp == 0 and bn == 1) else 0)

    # Filter to trace entries after chip enables both differential drivers (oe[1:0] == 2'b11)
    active_trace = [ev for ev in trace if (ev[3] & 0x3) == 0x3]
    if not active_trace:
        raise ValueError("MIL-STD-1553B differential drivers were never enabled")
    # Find first transition to +1 (Command Sync start)
    d_edges: List[Tuple[float, int]] = []
    prev = diff_state(active_trace[0][1])
    for t_ns, ui, *_ in active_trace[1:]:
        cur = diff_state(ui)
        if cur != prev:
            d_edges.append((t_ns, cur))
            prev = cur
    if not d_edges or d_edges[0][1] != 1:
        raise ValueError("MIL-STD-1553B Command Sync (+V) not found")
    t0 = d_edges[0][0]
    half_ns = 500.0  # 1 Mbps -> 500 ns half-bit

    def samp_diff(t_ns: float) -> int:
        val = active_trace[0][1]
        for ev in active_trace:
            if ev[0] <= t_ns:
                val = ev[1]
            else:
                break
        return diff_state(val)

    words_out: List[Dict[str, Any]] = []
    max_err = 0.0
    for w_idx, exp_sync in enumerate([(1, -1), (-1, 1)]):
        tw = t0 + w_idx * 40.0 * half_ns
        # Verify 3-bit Sync (1.5 us + 1.5 us)
        s0 = [samp_diff(tw + (k + 0.5) * half_ns) for k in range(3)]
        s1 = [samp_diff(tw + (3 + k + 0.5) * half_ns) for k in range(3)]
        if s0 != [exp_sync[0]] * 3 or s1 != [exp_sync[1]] * 3:
            raise ValueError(f"MIL-STD-1553B word#{w_idx} sync mismatch: {s0}/{s1} != {exp_sync}")
        bits17: List[int] = []
        for b in range(17):
            tb = tw + (6 + 2 * b) * half_ns
            h0 = samp_diff(tb + 0.5 * half_ns)
            h1 = samp_diff(tb + 1.5 * half_ns)
            if h0 == 0 or h1 == 0 or h0 == h1:
                raise ValueError(f"MIL-STD-1553B Manchester II error word#{w_idx} bit#{b}: ({h0},{h1})")
            # MIL-STD-1553B: '1' = +V -> -V, '0' = -V -> +V
            bits17.append(1 if (h0 == 1 and h1 == -1) else 0)
        w16 = 0
        for bit in bits17[:16]:
            w16 = (w16 << 1) | bit
        par = bits17[16]
        if par != mil1553_odd_parity(w16):
            raise ValueError(f"MIL-STD-1553B odd parity error word#{w_idx}: 0x{w16:04X}, par={par}")
        # Edge error check inside word
        for t_e, _ in d_edges:
            if tw <= t_e <= tw + 40.0 * half_ns:
                dt = t_e - tw
                nh = round(dt / half_ns)
                max_err = max(max_err, abs(dt - nh * half_ns) / half_ns * 100.0)
        words_out.append({"type": "CMD" if w_idx == 0 else "DATA", "word16": w16, "hex": f"0x{w16:04X}", "odd_parity": par})

    # Verify return to 0V idle
    if samp_diff(t0 + 82.0 * half_ns) != 0:
        raise ValueError("MIL-STD-1553B did not return to 0V idle")
    return {
        "words": words_out,
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_dmx512a(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [])
    if cont:
        raise ValueError(f"DMX512-A contention detected: {cont}")
    edges = _pin_edges(trace, 0)
    f0 = next(i for i, (_, v) in enumerate(edges) if v == 0)
    t_brk_start, t_brk_end, t_slot0 = edges[f0][0], edges[f0 + 1][0], edges[f0 + 2][0]
    brk_us = (t_brk_end - t_brk_start) / 1000.0
    mab_us = (t_slot0 - t_brk_end) / 1000.0
    if brk_us < 88.0:
        raise ValueError(f"DMX512-A BREAK too short: {brk_us:.2f} us < 88 us")
    if mab_us < 8.0:
        raise ValueError(f"DMX512-A MAB too short: {mab_us:.2f} us < 8 us")
    slots, max_err = _decode_uart_8nX(
        trace, pin=0, expected_count=5, bit_ns=4000.0, stop_bits=2, tol_pct=2.0, start_after_ns=t_brk_end + 1000.0
    )
    if slots[0] != 0x00:
        raise ValueError(f"DMX512-A Start Code mismatch: 0x{slots[0]:02X} != 0x00")
    return {
        "break_us": round(brk_us, 2),
        "mab_us": round(mab_us, 2),
        "start_code_hex": f"0x{slots[0]:02X}",
        "channels": slots[1:],
        "channels_hex": [f"0x{b:02X}" for b in slots[1:]],
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_ws2812b_rgb(trace: List[TraceEntry], end_ns: float) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [])
    if cont:
        raise ValueError(f"WS2812B contention detected: {cont}")
    edges = _pin_edges(trace, 0)
    pulses: List[Tuple[float, float]] = []  # (t_rise, high_ns)
    t_rise: Optional[float] = None
    for t_ns, v in edges:
        if v == 1:
            t_rise = t_ns
        elif v == 0 and t_rise is not None:
            pulses.append((t_rise, t_ns - t_rise))
            t_rise = None
    if len(pulses) != 48:
        raise ValueError(f"WS2812B expected 48 pulses (2x24b GRB), got {len(pulses)}")
    bits: List[int] = []
    max_err = 0.0
    for i, (tr, h_ns) in enumerate(pulses):
        if 250.0 <= h_ns <= 550.0:
            bits.append(0)
            max_err = max(max_err, abs(h_ns - 400.0) / 400.0 * 100.0)
        elif 650.0 <= h_ns <= 950.0:
            bits.append(1)
            max_err = max(max_err, abs(h_ns - 800.0) / 800.0 * 100.0)
        else:
            raise ValueError(f"WS2812B invalid T_H={h_ns:.1f} ns on bit#{i}")
        if i > 0:
            period = tr - pulses[i - 1][0]
            max_err = max(max_err, abs(period - 1250.0) / 1250.0 * 100.0)
    leds: List[int] = []
    for k in range(2):
        val = 0
        for b in bits[k * 24 : (k + 1) * 24]:
            val = (val << 1) | b
        leds.append(val)
    last_fall = pulses[-1][0] + pulses[-1][1]
    reset_us = (end_ns - last_fall) / 1000.0
    if reset_us < 50.0:
        raise ValueError(f"WS2812B reset pulse too short: {reset_us:.2f} us < 50 us")
    return {
        "leds_grb_hex": [f"0x{v:06X}" for v in leds],
        "leds_grb": leds,
        "reset_us": round(reset_us, 2),
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_midi_31250(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [])
    if cont:
        raise ValueError(f"MIDI contention detected: {cont}")
    msgs, max_err = _decode_uart_8nX(trace, pin=0, expected_count=6, bit_ns=1e9 / 31250.0, stop_bits=1, tol_pct=1.0)
    return {
        "wire_bytes": msgs,
        "wire_hex": [f"0x{b:02X}" for b in msgs],
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_arinc_429(trace: List[TraceEntry], end_ns: float) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [])
    both_hi = sum(1 for _, ui, *_ in trace if (ui & 0x3) == 0x3)
    if cont or both_hi:
        raise ValueError(f"ARINC 429 safety error: contention={cont}, both_hi={both_hi}")
    pulses: List[Tuple[float, float, int]] = []
    for pin, bval in ((0, 1), (1, 0)):  # pin 0 = HI ('1'), pin 1 = LO ('0')
        tr: Optional[float] = None
        for t_ns, v in _pin_edges(trace, pin):
            if v == 1:
                tr = t_ns
            elif v == 0 and tr is not None:
                pulses.append((tr, t_ns - tr, bval))
                tr = None
    pulses.sort(key=lambda x: x[0])
    if len(pulses) != 32:
        raise ValueError(f"ARINC 429 expected 32 RZ pulses, got {len(pulses)}")
    max_err = 0.0
    word32 = 0
    for i, (tr, w_ns, bval) in enumerate(pulses):
        max_err = max(max_err, abs(w_ns - 5000.0) / 5000.0 * 100.0)
        if i > 0:
            max_err = max(max_err, abs((tr - pulses[i - 1][0]) - 10000.0) / 10000.0 * 100.0)
        word32 |= bval << i
    if (bin(word32).count("1") & 1) != 1:
        raise ValueError(f"ARINC 429 odd parity error on 0x{word32:08X}")
    lbl_rev = word32 & 0xFF
    label_oct = sum(((lbl_rev >> i) & 1) << (7 - i) for i in range(8))
    null_gap_us = (end_ns - (pulses[-1][0] + pulses[-1][1])) / 1000.0
    if null_gap_us < 40.0:
        raise ValueError(f"ARINC 429 inter-word NULL gap too short: {null_gap_us:.1f} us < 40 us")
    return {
        "word32": word32,
        "word32_hex": f"0x{word32:08X}",
        "label_octal": f"0o{label_oct:03o}",
        "sdi": (word32 >> 8) & 0x3,
        "data19_hex": f"0x{(word32 >> 10) & 0x7FFFF:05X}",
        "ssm": (word32 >> 29) & 0x3,
        "odd_parity_ok": True,
        "both_hi_violations": both_hi,
        "null_gap_us": round(null_gap_us, 2),
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_sent_j2716(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [])
    if cont:
        raise ValueError(f"SENT contention detected: {cont}")
    falls = [t for t, v in _pin_edges(trace, 0) if v == 0]
    if len(falls) < 10:
        raise ValueError(f"SENT expected >=10 falling edges (cal + 8 nibbles + end), got {len(falls)}")
    cal_ns = falls[1] - falls[0]
    tick_ns = cal_ns / 56.0
    max_err = abs(tick_ns - 3000.0) / 3000.0 * 100.0
    nibbles: List[int] = []
    for k in range(1, 9):
        dt = falls[k + 1] - falls[k]
        ticks_f = dt / tick_ns
        ticks_i = round(ticks_f)
        max_err = max(max_err, abs(ticks_f - ticks_i) / ticks_i * 100.0)
        nib = ticks_i - 12
        if not (0 <= nib <= 15):
            raise ValueError(f"SENT nibble#{k-1} out of range: {ticks_f:.2f} ticks (nib={nib})")
        nibbles.append(nib)
    status_nib = nibbles[0]
    data_nibs = nibbles[1:7]
    crc_got = nibbles[7]
    crc_exp = sent_crc4(data_nibs)
    if crc_got != crc_exp:
        raise ValueError(f"SENT CRC-4 mismatch: got 0x{crc_got:X}, expected 0x{crc_exp:X}")
    return {
        "measured_tick_us": round(tick_ns / 1000.0, 4),
        "cal_pulse_us": round(cal_ns / 1000.0, 2),
        "status_nibble": status_nib,
        "data_nibbles": data_nibs,
        "crc4": crc_got,
        "crc4_ok": True,
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_dht22_sensor(trace: List[TraceEntry]) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [0])
    if od_v or cont:
        raise ValueError(f"DHT22 safety failure: od_violations={od_v}, contention={cont}")
    edges = _pin_edges(trace, 0)
    f0 = next(i for i, (_, v) in enumerate(edges) if v == 0)
    start_us = (edges[f0 + 1][0] - edges[f0][0]) / 1000.0
    if not (800.0 <= start_us <= 20000.0):
        raise ValueError(f"DHT22 host start pulse out of spec: {start_us:.2f} us")
    return {
        "host_start_low_us": round(start_us, 2),
        "max_edge_err_pct": round(abs(start_us - 850.0) / 850.0 * 100.0, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


def decode_nec_ir(trace: List[TraceEntry], t_unit_ns: float) -> Dict[str, Any]:
    od_v, cont = _check_safety(trace, [])
    if cont:
        raise ValueError(f"NEC IR contention detected: {cont}")
    edges = _pin_edges(trace, 0)
    # Marks (HIGH) and Spaces (LOW) starting from first rising edge
    r0 = next(i for i, (_, v) in enumerate(edges) if v == 1)
    segs: List[Tuple[int, float]] = []
    for i in range(r0, len(edges) - 1):
        segs.append((edges[i][1], edges[i + 1][0] - edges[i][0]))
    if len(segs) < 67:  # Leader(2) + 32*(Mark+Space)(64) + StopMark(1) = 67
        raise ValueError(f"NEC IR truncated: got {len(segs)} segments, expected 67")
    agc_t = segs[0][1] / t_unit_ns
    spc_t = segs[1][1] / t_unit_ns
    max_err = max(abs(agc_t - 16.0) / 16.0 * 100.0, abs(spc_t - 8.0) / 8.0 * 100.0)
    if segs[0][0] != 1 or not (15.0 <= agc_t <= 17.0):
        raise ValueError(f"NEC AGC leader mark error: {agc_t:.2f} T")
    if segs[1][0] != 0 or not (7.2 <= spc_t <= 8.8):
        raise ValueError(f"NEC leader space error: {spc_t:.2f} T")
    frame32 = 0
    for k in range(32):
        mk_v, mk_ns = segs[2 + 2 * k]
        sp_v, sp_ns = segs[3 + 2 * k]
        mk_t = mk_ns / t_unit_ns
        sp_t = sp_ns / t_unit_ns
        if mk_v != 1 or not (0.8 <= mk_t <= 1.2):
            raise ValueError(f"NEC bit#{k} mark error: {mk_t:.2f} T")
        max_err = max(max_err, abs(mk_t - 1.0) * 100.0)
        if sp_v != 0:
            raise ValueError(f"NEC bit#{k} space polarity error")
        if 0.8 <= sp_t <= 1.2:
            bit = 0
            max_err = max(max_err, abs(sp_t - 1.0) * 100.0)
        elif 2.7 <= sp_t <= 3.3:
            bit = 1
            max_err = max(max_err, abs(sp_t - 3.0) / 3.0 * 100.0)
        else:
            raise ValueError(f"NEC bit#{k} invalid space: {sp_t:.2f} T")
        frame32 |= bit << k
    stop_t = segs[66][1] / t_unit_ns
    max_err = max(max_err, abs(stop_t - 1.0) * 100.0)
    addr = frame32 & 0xFF
    addr_inv = (frame32 >> 8) & 0xFF
    cmd = (frame32 >> 16) & 0xFF
    cmd_inv = (frame32 >> 24) & 0xFF
    if (addr ^ addr_inv) != 0xFF or (cmd ^ cmd_inv) != 0xFF:
        raise ValueError(f"NEC complement check failed: 0x{frame32:08X}")
    return {
        "agc_burst_T": round(agc_t, 3),
        "leader_space_T": round(spc_t, 3),
        "addr_hex": f"0x{addr:02X}",
        "addr_inv_hex": f"0x{addr_inv:02X}",
        "cmd_hex": f"0x{cmd:02X}",
        "cmd_inv_hex": f"0x{cmd_inv:02X}",
        "complement_ok": True,
        "max_edge_err_pct": round(max_err, 4),
        "open_drain_violations": od_v,
        "contention_events": cont,
    }


# =============================================================================
# Cocotb Live RTL Harness (Executed inside `vvp -m vpi` subprocess)
# =============================================================================
if os.environ.get("CATALOG_IN_COCOTB") == "1":
    import cocotb
    from cocotb.triggers import ClockCycles, Edge, First, Timer
    from cocotb.utils import get_sim_time

    class FastHost:
        """Bit-banged Host SPI Master matching `src/braavos_host_spi.v`."""

        def __init__(self, dut, half: int = 2):
            self.dut = dut
            self.half = half
            self.ui = 1 << CSN
            dut.ui_in.value = self.ui

        def _set(self, bit: int, val: int) -> None:
            if val:
                self.ui |= 1 << bit
            else:
                self.ui &= ~(1 << bit)
            self.dut.ui_in.value = self.ui

        async def xfer(self, data: List[int], half: Optional[int] = None) -> List[int]:
            clk = self.dut.clk
            h = self.half if half is None else half
            out: List[int] = []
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

        async def write(self, addr: int, words) -> None:
            await self.xfer(L.encode_write_frame(addr, words), half=self.half)

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n), half=max(4, self.half))
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

        async def load_compiled(
            self,
            proto: CompiledProtocol,
            start: bool = True,
            div_overrides: Optional[Dict[int, int]] = None,
        ) -> None:
            await self.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9))
            await self.write(D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5))

            tdm_cfg, w0, w1 = D.pack_wheel(proto.wheel)
            await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
            await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

            for tid, tb in sorted(proto.threads.items()):
                await self.write(D.code_addr_lo(tid, 0), tb.words_u16)
                pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
                div_v = div_overrides[tid] if (div_overrides and tid in div_overrides) else tb.div
                await self.write(
                    D.thr_csr(tid, D.T_PC_CFG),
                    [pc_cfg, div_v, tb.shift, tb.lanecfg, tb.lanein0, tb.lanein1],
                )

            for pin_idx, en, tid, lane in proto.pinsel:
                await self.write(D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane))

            for crc_idx, cfg, poly, init in proto.crcs:
                base = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
                await self.write(
                    D.csr_addr(base),
                    [
                        cfg & 0xFFFF,
                        poly & 0xFFFF,
                        (poly >> 16) & 0xFFFF,
                        init & 0xFFFF,
                        (init >> 16) & 0xFFFF,
                        init & 0xFFFF,
                        (init >> 16) & 0xFFFF,
                    ],
                )

            for idx, lut, in_cfg, cfg in proto.clcs:
                await self.write(D.clc_csr(idx, 0), [lut, in_cfg, cfg])

            for rule, val, mask, act in proto.tcam_rules:
                await self.write(D.tcam_csr(rule, 0), [val, mask, act])

            if proto.tcam_ctrl is not None:
                await self.write(D.csr_addr(D.TCAM_CTRL), proto.tcam_ctrl)

            for csr_off, csr_val in getattr(proto, "ext_csr_writes", ()):
                await self.write(D.csr_addr(csr_off), csr_val & 0xFFFF)

            if start:
                await self.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

        async def start_threads(self, proto: CompiledProtocol) -> None:
            await self.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

    async def reset_dut(dut, loop_0_to_1: int = 0, loop_0_to_3: int = 0) -> FastHost:
        dut.ena.value = 1
        dut.ui_in.value = 1 << CSN
        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.loop_0_to_1.value = loop_0_to_1
        dut.loop_0_to_3.value = loop_0_to_3
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 12)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 6)
        return FastHost(dut)

    async def record_pin_trace(dut, stop_flag: List[bool], trace: List[TraceEntry]) -> None:
        def _snap() -> TraceEntry:
            return (
                float(get_sim_time("ns")),
                int(dut.uio_in.value),
                int(dut.uio_out.value),
                int(dut.uio_oe.value),
                int(dut.uio_contention.value),
            )

        trace.append(_snap())
        while not stop_flag[0]:
            await First(
                dut.uio_in.value_change,
                dut.uio_out.value_change,
                dut.uio_oe.value_change,
                dut.uio_contention.value_change,
                Timer(100, unit="us"),
            )
            cur = _snap()
            if cur[0] == trace[-1][0]:
                trace[-1] = cur
            elif cur[1:] != trace[-1][1:]:
                trace.append(cur)

    async def wait_threads_halted(host: FastHost, dut, max_chunks: int, chunk_clks: int) -> bool:
        for _ in range(max_chunks):
            await ClockCycles(dut.clk, chunk_clks)
            gctrl = await host.read(D.csr_addr(D.G_CTRL))
            if (gctrl & 0xF) == 0:
                return True
        return False

    def _save_out(payload: Dict[str, Any]) -> None:
        Path(os.environ["CATALOG_OUT_JSON"]).write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

    # -------------------------------------------------------------------------
    # 1. SMBus 2.0 + PEC CRC-8 (BIDIRECTIONAL Controller + Target + HW CRC-8)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_smbus_pec(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "smbus_pec.bproto"))
        msg3 = [0x90, 0x01, 0xA5]  # Addr 0x48 Write + Cmd 0x01 + Data 0xA5
        pec = smbus_crc8(msg3)
        frame = [*msg3, pec]
        await host.write(D.BE_SRAM_BASE + 0x000, frame)
        await host.write(D.BE_SRAM_BASE + 0x010, [0xDEAD] * 4)
        await host.load_compiled(proto, start=False)

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=40, chunk_clks=1500)
        await ClockCycles(dut.clk, 300)
        stop[0] = True
        mon.cancel()
        assert halted, "SMBus threads did not halt"

        ctrl_acks = [int(await host.read(D.thr_csr(0, D.T_RXDATA))) & 1 for _ in range(4)]
        tgt_rx = [int(w) & 0xFF for w in await host.read(D.BE_SRAM_BASE + 0x010, 4)]
        crc0_val = int(await host.read(D.csr_addr(D.CRC0_BASE + 5))) & 0xFF
        crc1_val = int(await host.read(D.csr_addr(D.CRC1_BASE + 5))) & 0xFF

        dec = decode_smbus_pec(trace)
        assert dec["decoded_bytes"] == frame, f"SMBus wire mismatch: {dec['decoded_bytes']} != {frame}"
        assert ctrl_acks == [0, 0, 0, 0], f"SMBus controller ACK RX mismatch: {ctrl_acks}"
        assert tgt_rx == frame, f"SMBus target RX DMA mismatch: {tgt_rx} != {frame}"
        assert crc0_val == 0 and crc1_val == 0, f"SMBus HW CRC-8 residue nonzero: tx=0x{crc0_val:02X}, rx=0x{crc1_val:02X}"

        _save_out({
            "protocol": "smbus_pec", "rtl_pass": True, "bidirectional": True,
            "rx_readback": {"controller_acks": ctrl_acks, "target_bytes_hex": [f"0x{b:02X}" for b in tgt_rx],
                            "hw_crc0_residue": f"0x{crc0_val:02X}", "hw_crc1_residue": f"0x{crc1_val:02X}"},
            "oracle": dec,
        })

    # -------------------------------------------------------------------------
    # 2. Dallas/Maxim 1-Wire DS18B20 (BIDIRECTIONAL Open-Drain Slave)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_onewire_ds18b20(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "onewire_ds18b20.bproto"))
        tx_cmd = 0xBE     # DS18B20 Read Scratchpad
        slave_byte = 0xA6  # Scratchpad byte returned LSB-first
        await host.write(D.BE_SRAM_BASE + 0x010, [0xDEAD, 0xDEAD])
        await host.load_compiled(proto, start=False)
        await host.write(D.thr_csr(0, D.T_TXDATA), tx_cmd)

        slave_rx_cmd: List[int] = []

        async def ds18b20_slave():
            # 1. Detect 480 us Reset pulse
            while (int(dut.uio_in.value) & 1) == 1:
                await dut.uio_in.value_change
            while (int(dut.uio_in.value) & 1) == 0:
                await dut.uio_in.value_change
            # Wait 25 us, pull DQ low for 120 us (presence pulse!)
            await Timer(25, unit="us")
            dut.uio_ext_low.value = 1
            await Timer(120, unit="us")
            dut.uio_ext_low.value = 0
            await Timer(2, unit="us")  # Let open-drain pull-up settle HIGH

            # 2. Receive 8 write slots (sample @ +30 us after each falling edge)
            rx_val = 0
            for b in range(8):
                while (int(dut.uio_in.value) & 1) == 1:
                    await dut.uio_in.value_change
                await Timer(30, unit="us")
                rx_val |= (int(dut.uio_in.value) & 1) << b
                while (int(dut.uio_in.value) & 1) == 0:
                    await dut.uio_in.value_change
            slave_rx_cmd.append(rx_val)

            # 3. Drive 8 read slots (pull DQ low for 35 us on '0', Hi-Z on '1')
            for b in range(8):
                while (int(dut.uio_in.value) & 1) == 1:
                    await dut.uio_in.value_change
                if ((slave_byte >> b) & 1) == 0:
                    dut.uio_ext_low.value = 1
                    await Timer(35, unit="us")
                    dut.uio_ext_low.value = 0
                    await Timer(2, unit="us")
                else:
                    await Timer(35, unit="us")
                while (int(dut.uio_in.value) & 1) == 0:
                    await dut.uio_in.value_change

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        slave = cocotb.start_soon(ds18b20_slave())
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=40, chunk_clks=4000)
        await ClockCycles(dut.clk, 500)
        stop[0] = True
        mon.cancel()
        slave.cancel()
        dut.uio_ext_low.value = 0
        assert halted, "1-Wire thread did not halt"

        rx_words = await host.read(D.BE_SRAM_BASE + 0x010, 2)
        presence_bit = (int(rx_words[0]) >> 7) & 1
        rx_byte = int(rx_words[1]) & 0xFF
        dec = decode_onewire_ds18b20(trace)

        assert slave_rx_cmd == [tx_cmd], f"DS18B20 slave decoded 0x{slave_rx_cmd[0]:02X} != 0x{tx_cmd:02X}"
        assert presence_bit == 0, f"1-Wire presence pulse not detected: {presence_bit}"
        assert rx_byte == slave_byte, f"1-Wire host RX mismatch: 0x{rx_byte:02X} != 0x{slave_byte:02X}"

        _save_out({
            "protocol": "onewire_ds18b20", "rtl_pass": True, "bidirectional": True,
            "rx_readback": {"presence_bit": presence_bit, "host_rx_byte_hex": f"0x{rx_byte:02X}",
                            "slave_rx_cmd_hex": f"0x{slave_rx_cmd[0]:02X}"},
            "oracle": dec,
        })

    # -------------------------------------------------------------------------
    # 3. IBM PS/2 Keyboard (BIDIRECTIONAL Open-Drain Device->Host & Host->Device)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_ps2_keyboard(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "ps2_keyboard.bproto"))
        scan_code = 0x1C  # Make 'A'
        host_cmd = 0xF2   # Read Keyboard ID
        host_tx_word = (ps2_odd_parity(host_cmd) << 8) | host_cmd
        kb_received: List[int] = []
        await host.load_compiled(proto, start=False)
        await host.write(D.thr_csr(0, D.T_TXDATA), host_tx_word)

        async def ps2_device():
            await Timer(20, unit="us")
            # Phase 1: Device-to-Host 11-bit scan code (Start=0, 8b LSB, OddP, Stop=1)
            frame11 = (1 << 10) | (ps2_odd_parity(scan_code) << 9) | (scan_code << 1) | 0
            for i in range(11):
                bit = (frame11 >> i) & 1
                data_low = 0 if bit else 1
                dut.uio_ext_low.value = data_low  # DATA setup while CLK=1
                await Timer(15, unit="us")
                dut.uio_ext_low.value = data_low | 2  # CLK falling edge -> host samples
                await Timer(30, unit="us")
                dut.uio_ext_low.value = data_low  # CLK rising edge
                await Timer(15, unit="us")
            dut.uio_ext_low.value = 0
            await Timer(2, unit="us")

            # Phase 2: Wait for Host CLK inhibit (CLK=0) then release (CLK=1 while DATA=0 = RTS!)
            while (int(dut.uio_in.value) & 2) == 2:
                await dut.uio_in.value_change
            while (int(dut.uio_in.value) & 2) == 0:
                await dut.uio_in.value_change
            await Timer(20, unit="us")

            # Clock 9 bits from Host (Host drives on CLK=0, Device samples at CLK rising edge!)
            rx9 = 0
            for i in range(9):
                dut.uio_ext_low.value = 2  # CLK low
                await Timer(30, unit="us")
                rx9 |= (int(dut.uio_in.value) & 1) << i  # Sample DATA at CLK rising edge
                dut.uio_ext_low.value = 0  # CLK high
                await Timer(30, unit="us")
            kb_received.append(rx9)

            # 10th clock: Device pulls DATA low (ACK=0) before CLK falling edge!
            dut.uio_ext_low.value = 1  # DATA=0 (ACK)
            await Timer(10, unit="us")
            dut.uio_ext_low.value = 3  # CLK=0, DATA=0 -> host samples ACK!
            await Timer(30, unit="us")
            dut.uio_ext_low.value = 1  # CLK=1, DATA=0
            await Timer(15, unit="us")
            dut.uio_ext_low.value = 0  # Release both

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.start_threads(proto)
        dev = cocotb.start_soon(ps2_device())

        halted = await wait_threads_halted(host, dut, max_chunks=40, chunk_clks=4000)
        await ClockCycles(dut.clk, 500)
        stop[0] = True
        mon.cancel()
        dev.cancel()
        dut.uio_ext_low.value = 0
        assert halted, "PS/2 host thread did not halt"

        rx_frame11 = int(await host.read(D.thr_csr(0, D.T_RXDATA))) & 0x7FF
        rx_ack_w = int(await host.read(D.thr_csr(0, D.T_RXDATA)))
        rx_start = rx_frame11 & 1
        rx_scan = (rx_frame11 >> 1) & 0xFF
        rx_par = (rx_frame11 >> 9) & 1
        rx_stop = (rx_frame11 >> 10) & 1
        rx_ack = (rx_ack_w >> 10) & 1

        dec = decode_ps2_keyboard(trace)
        assert rx_start == 0 and rx_stop == 1 and rx_scan == scan_code and rx_par == ps2_odd_parity(scan_code), (
            f"PS/2 scan code RX error: frame=0x{rx_frame11:03X}"
        )
        assert kb_received and (kb_received[0] & 0xFF) == host_cmd and ((kb_received[0] >> 8) & 1) == ps2_odd_parity(host_cmd), (
            f"PS/2 keyboard cmd RX error: {kb_received}"
        )
        assert rx_ack == 0, f"PS/2 device ACK mismatch: {rx_ack}"

        _save_out({
            "protocol": "ps2_keyboard", "rtl_pass": True, "bidirectional": True,
            "rx_readback": {"scan_code_hex": f"0x{rx_scan:02X}", "odd_parity_ok": True,
                            "host_tx_cmd_hex": f"0x{kb_received[0] & 0xFF:02X}", "device_ack": rx_ack},
            "oracle": dec,
        })

    # -------------------------------------------------------------------------
    # 4. IEEE 1149.1 JTAG TAP (BIDIRECTIONAL 4-Wire IDCODE Readback)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_jtag_tap(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "jtag_tap.bproto"))
        idcode = 0x1BA00477
        tx_dr = 0xCAFEBABE
        tap_states_seen: List[str] = []
        tdi_captured: List[int] = []
        await host.load_compiled(proto, start=False)
        await host.write(D.thr_csr(0, D.T_TXDATA), tx_dr & 0xFFFF)
        await host.write(D.thr_csr(0, D.T_TXDATA), (tx_dr >> 16) & 0xFFFF)

        async def jtag_tap_slave():
            state = "TLR"
            sr = idcode
            shift_in = 0
            shift_cnt = 0
            prev_tck = 0
            dut.uio_ext_oe.value = 1 << 2
            dut.uio_ext_val.value = (sr & 1) << 2
            while True:
                await dut.uio_in.value_change
                ui = int(dut.uio_in.value)
                tck = (ui >> 1) & 1
                if prev_tck == 0 and tck == 1:
                    tms = (ui >> 3) & 1
                    tdi = (ui >> 0) & 1
                    if state == "TLR":
                        state = "TLR" if tms else "RTI"
                    elif state == "RTI":
                        state = "SelDR" if tms else "RTI"
                    elif state == "SelDR":
                        state = "SelIR" if tms else "CapDR"
                    elif state == "CapDR":
                        sr = idcode
                        shift_in = 0
                        shift_cnt = 0
                        state = "Exit1DR" if tms else "ShiftDR"
                    elif state == "ShiftDR":
                        shift_in |= tdi << shift_cnt
                        shift_cnt += 1
                        sr = (sr >> 1) | (tdi << 31)
                        if tms:
                            tdi_captured.append(shift_in)
                            state = "Exit1DR"
                    elif state == "Exit1DR":
                        state = "UpdDR" if tms else "PauseDR"
                    elif state == "UpdDR":
                        state = "SelDR" if tms else "RTI"
                    tap_states_seen.append(state)
                elif prev_tck == 1 and tck == 0:
                    dut.uio_ext_val.value = (sr & 1) << 2
                prev_tck = tck

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        tap = cocotb.start_soon(jtag_tap_slave())
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=20, chunk_clks=500)
        await ClockCycles(dut.clk, 200)
        stop[0] = True
        mon.cancel()
        tap.cancel()
        dut.uio_ext_oe.value = 0
        assert halted, "JTAG thread did not halt"

        rx_lo = int(await host.read(D.thr_csr(0, D.T_RXDATA))) & 0xFFFF
        rx_hi = int(await host.read(D.thr_csr(0, D.T_RXDATA))) & 0xFFFF
        got_idcode = rx_lo | (rx_hi << 16)
        dec = decode_jtag_tap(trace)

        assert got_idcode == idcode, f"JTAG IDCODE mismatch: 0x{got_idcode:08X} != 0x{idcode:08X}"
        assert tdi_captured == [tx_dr], f"JTAG TDI shift-in mismatch: {tdi_captured}"
        assert tap_states_seen[-2:] == ["UpdDR", "RTI"], f"JTAG TAP did not finish in UpdDR->RTI: {tap_states_seen[-4:]}"

        _save_out({
            "protocol": "jtag_tap", "rtl_pass": True, "bidirectional": True,
            "rx_readback": {"idcode_hex": f"0x{got_idcode:08X}", "tdi_shifted_hex": f"0x{tdi_captured[0]:08X}",
                            "final_tap_state": tap_states_seen[-1]},
            "oracle": dec,
        })

    # -------------------------------------------------------------------------
    # 5. ARM Serial Wire Debug (SWD) (BIDIRECTIONAL Half-Duplex Turnaround)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_swd_dpidr(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "swd_dpidr.bproto"))
        req_byte = 0xA5    # Start=1, APnDP=0, RnW=1, A=00, Parity=0, Stop=0, Park=1 (Read DPIDR)
        dpidr = 0x2BA01477
        dpidr_par = bin(dpidr).count("1") & 1
        req_captured: List[int] = []
        await host.load_compiled(proto, start=False)
        await host.write(D.thr_csr(0, D.T_TXDATA), req_byte)

        async def swd_target():
            prev_clk = 0
            clk_cnt = 0
            req = 0
            resp_bits = [1, 0, 0] + [(dpidr >> i) & 1 for i in range(32)] + [dpidr_par]
            while True:
                await dut.uio_in.value_change
                ui = int(dut.uio_in.value)
                swclk = (ui >> 1) & 1
                if prev_clk == 0 and swclk == 1:
                    if clk_cnt < 8:
                        req |= (ui & 1) << clk_cnt
                        if clk_cnt == 7:
                            req_captured.append(req)
                    clk_cnt += 1
                elif prev_clk == 1 and swclk == 0:
                    if 9 <= clk_cnt <= 44:
                        dut.uio_ext_oe.value = 1
                        dut.uio_ext_val.value = resp_bits[clk_cnt - 9]
                    else:
                        dut.uio_ext_oe.value = 0
                        dut.uio_ext_val.value = 0
                prev_clk = swclk

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        tgt = cocotb.start_soon(swd_target())
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=20, chunk_clks=500)
        await ClockCycles(dut.clk, 200)
        stop[0] = True
        mon.cancel()
        tgt.cancel()
        dut.uio_ext_oe.value = 0
        assert halted, "SWD thread did not halt"

        rx4 = [int(await host.read(D.thr_csr(0, D.T_RXDATA))) & 0xFFFF for _ in range(4)]
        ack3 = (rx4[0] >> 13) & 0x7
        got_dpidr = rx4[1] | (rx4[2] << 16)
        got_par = (rx4[3] >> 15) & 1
        dec = decode_swd_dpidr(trace)

        assert req_captured == [req_byte], f"SWD request mismatch: {req_captured}"
        assert ack3 == 0b001, f"SWD ACK mismatch: {bin(ack3)} != 0b001"
        assert got_dpidr == dpidr, f"SWD DPIDR mismatch: 0x{got_dpidr:08X} != 0x{dpidr:08X}"
        assert got_par == dpidr_par, f"SWD parity mismatch: {got_par} != {dpidr_par}"

        _save_out({
            "protocol": "swd_dpidr", "rtl_pass": True, "bidirectional": True,
            "rx_readback": {"request_hex": f"0x{req_captured[0]:02X}", "ack": "OK (0b001)",
                            "dpidr_hex": f"0x{got_dpidr:08X}", "parity": got_par},
            "oracle": dec,
        })

    # -------------------------------------------------------------------------
    # 6. Quad-SPI (QSPI) Flash Fast Read 0x6B (BIDIRECTIONAL 4-Lane Nibble RX)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_qspi_flash_read(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "qspi_flash_read.bproto"))
        cmd = 0x6B
        addr = 0x123456
        flash_bytes = [0xA5, 0x3C, 0xF0, 0x5A]
        nibbles = []
        for b in flash_bytes:
            nibbles.append((b >> 4) & 0xF)
            nibbles.append(b & 0xF)
        flash_rx_hdr: List[int] = []
        await host.load_compiled(proto, start=False)
        await host.write(D.thr_csr(0, D.T_TXDATA), (cmd << 8) | ((addr >> 16) & 0xFF))
        await host.write(D.thr_csr(0, D.T_TXDATA), addr & 0xFFFF)

        async def qspi_flash_slave():
            prev_sclk = 0
            cnt = 0
            hdr = 0
            while True:
                await dut.uio_in.value_change
                ui = int(dut.uio_in.value)
                csn = (ui >> 2) & 1
                sclk = (ui >> 1) & 1
                if csn == 1:
                    dut.uio_ext_oe.value = 0
                    dut.uio_ext_val.value = 0
                    prev_sclk = sclk
                    continue
                if prev_sclk == 0 and sclk == 1:
                    if cnt < 32:
                        hdr = (hdr << 1) | (ui & 1)
                        if cnt == 31:
                            flash_rx_hdr.append(hdr)
                    cnt += 1
                elif prev_sclk == 1 and sclk == 0:
                    if 40 <= cnt <= 47:
                        nib = nibbles[cnt - 40]
                        val = ((nib & 1) << 0) | (((nib >> 1) & 1) << 3) | (((nib >> 2) & 1) << 4) | (((nib >> 3) & 1) << 5)
                        dut.uio_ext_oe.value = (1 << 0) | (1 << 3) | (1 << 4) | (1 << 5)
                        dut.uio_ext_val.value = val
                    else:
                        dut.uio_ext_oe.value = 0
                        dut.uio_ext_val.value = 0
                prev_sclk = sclk

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        flash = cocotb.start_soon(qspi_flash_slave())
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=25, chunk_clks=500)
        await ClockCycles(dut.clk, 200)
        stop[0] = True
        mon.cancel()
        flash.cancel()
        dut.uio_ext_oe.value = 0
        assert halted, "QSPI threads did not halt"

        lanes = [int(await host.read(D.thr_csr(tid, D.T_RXDATA))) & 0xFF for tid in range(4)]
        reconstructed: List[int] = []
        for byte_i in range(4):
            hi_bit = 7 - 2 * byte_i
            lo_bit = 6 - 2 * byte_i
            hi_nib = sum((((lanes[k] >> hi_bit) & 1) << k) for k in range(4))
            lo_nib = sum((((lanes[k] >> lo_bit) & 1) << k) for k in range(4))
            reconstructed.append((hi_nib << 4) | lo_nib)

        dec = decode_qspi_flash(trace)
        assert flash_rx_hdr == [(cmd << 24) | addr], f"QSPI flash header mismatch: {flash_rx_hdr}"
        assert reconstructed == flash_bytes, f"QSPI 4-lane RX mismatch: {reconstructed} != {flash_bytes}"

        _save_out({
            "protocol": "qspi_flash_read", "rtl_pass": True, "bidirectional": True,
            "rx_readback": {"lane_bytes_hex": [f"0x{b:02X}" for b in lanes],
                            "flash_bytes_hex": [f"0x{b:02X}" for b in reconstructed]},
            "oracle": dec,
        })

    # -------------------------------------------------------------------------
    # 7. Philips I2S Stereo Audio (BIDIRECTIONAL TX + RX Loopback)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_i2s_stereo(dut):
        host = await reset_dut(dut, loop_0_to_3=1)  # PCB jumper: sdata_tx (uio[0]) -> sdata_rx (uio[3])
        proto = compile_file(str(PROGRAMS_DIR / "i2s_stereo.bproto"))
        samples = [0x5A3C, 0xC3A5, 0x1234, 0xBEEF]  # Left0, Right0, Left1, Right1
        await host.write(D.BE_SRAM_BASE + 0x000, samples)
        await host.write(D.BE_SRAM_BASE + 0x010, [0xDEAD] * 4)
        await host.load_compiled(proto, start=False)

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=25, chunk_clks=500)
        await ClockCycles(dut.clk, 200)
        stop[0] = True
        mon.cancel()
        assert halted, "I2S threads did not halt"

        rx_samples = [int(w) & 0xFFFF for w in await host.read(D.BE_SRAM_BASE + 0x010, 4)]
        dec = decode_i2s_stereo(trace)
        assert dec["wire_samples"] == samples, f"I2S wire mismatch: {dec['wire_samples']} != {samples}"
        assert rx_samples == samples, f"I2S RX loopback mismatch: {rx_samples} != {samples}"

        _save_out({
            "protocol": "i2s_stereo", "rtl_pass": True, "bidirectional": True,
            "rx_readback": {"left0_hex": f"0x{rx_samples[0]:04X}", "right0_hex": f"0x{rx_samples[1]:04X}",
                            "left1_hex": f"0x{rx_samples[2]:04X}", "right1_hex": f"0x{rx_samples[3]:04X}"},
            "oracle": dec,
        })

    # -------------------------------------------------------------------------
    # 8. Modbus RTU 115.2 kbaud (BIDIRECTIONAL Request/Response + Dual HW CRC-16)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_modbus_rtu(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "modbus_rtu.bproto"))
        req_pdu = [0x01, 0x03, 0x00, 0x00, 0x00, 0x01]
        req_crc = modbus_crc16(req_pdu)
        req_frame = [*req_pdu, req_crc & 0xFF, (req_crc >> 8) & 0xFF]

        resp_pdu = [0x01, 0x03, 0x02, 0x12, 0x34]
        resp_crc = modbus_crc16(resp_pdu)
        resp_frame = [*resp_pdu, resp_crc & 0xFF, (resp_crc >> 8) & 0xFF]

        await host.write(D.BE_SRAM_BASE + 0x000, req_frame)
        await host.write(D.BE_SRAM_BASE + 0x010, [0xDEAD] * 7)
        await host.load_compiled(proto, start=False)

        async def modbus_slave():
            dut.uio_ext_oe.value = 1 << 2
            dut.uio_ext_val.value = 1 << 2
            # Wait for RS-485 DE (uio[1]) to rise HIGH then fall LOW (end of TX request!)
            while (int(dut.uio_in.value) & 2) == 0:
                await dut.uio_in.value_change
            while (int(dut.uio_in.value) & 2) == 2:
                await dut.uio_in.value_change
            await Timer(40, unit="us")  # Bus turnaround delay
            bit_ns = int(round(1e9 / 115200.0))
            for b in resp_frame:
                dut.uio_ext_val.value = 0
                await Timer(bit_ns, unit="ns")
                for i in range(8):
                    dut.uio_ext_val.value = ((b >> i) & 1) << 2
                    await Timer(bit_ns, unit="ns")
                dut.uio_ext_val.value = 1 << 2
                await Timer(int(bit_ns * 1.5), unit="ns")

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        slave = cocotb.start_soon(modbus_slave())
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=50, chunk_clks=3000)
        await ClockCycles(dut.clk, 500)
        stop[0] = True
        mon.cancel()
        slave.cancel()
        dut.uio_ext_oe.value = 0
        assert halted, "Modbus RTU threads did not halt"

        rx_bytes = [int(w) & 0xFF for w in await host.read(D.BE_SRAM_BASE + 0x010, 7)]
        crc0_val = int(await host.read(D.csr_addr(D.CRC0_BASE + 5))) & 0xFFFF
        crc1_val = int(await host.read(D.csr_addr(D.CRC1_BASE + 5))) & 0xFFFF
        dec = decode_modbus_rtu(trace)

        assert rx_bytes == resp_frame, f"Modbus RX response mismatch: {rx_bytes} != {resp_frame}"
        assert crc0_val == 0 and crc1_val == 0, f"Modbus HW CRC-16 residue nonzero: tx=0x{crc0_val:04X}, rx=0x{crc1_val:04X}"

        _save_out({
            "protocol": "modbus_rtu", "rtl_pass": True, "bidirectional": True,
            "rx_readback": {"rx_response_hex": [f"0x{b:02X}" for b in rx_bytes],
                            "hw_crc0_residue": f"0x{crc0_val:04X}", "hw_crc1_residue": f"0x{crc1_val:04X}"},
            "oracle": dec,
        })

    # -------------------------------------------------------------------------
    # 9. MIL-STD-1553B Avionics Bus (1 Mbps Differential Manchester II)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_mil_std_1553b(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "mil_std_1553b.bproto"))
        cmd_word = 0x1821   # RT=3, T/R=0 (Receive), Subaddr=1, WordCount=1
        data_word = 0xA5C3
        tx_words = [
            cmd_word,
            mil1553_odd_parity(cmd_word) << 15,
            data_word,
            mil1553_odd_parity(data_word) << 15,
        ]
        await host.write(D.BE_SRAM_BASE + 0x000, tx_words)
        await host.load_compiled(proto, start=False)

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=25, chunk_clks=500)
        await ClockCycles(dut.clk, 200)
        stop[0] = True
        mon.cancel()
        assert halted, "MIL-STD-1553B thread did not halt"

        dec = decode_mil_std_1553b(trace)
        assert dec["words"][0]["word16"] == cmd_word and dec["words"][1]["word16"] == data_word

        _save_out({"protocol": "mil_std_1553b", "rtl_pass": True, "bidirectional": False, "oracle": dec})

    # -------------------------------------------------------------------------
    # 10. DMX512-A Stage Lighting (250 kbaud + BREAK + MAB + 8N2)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_dmx512a(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "dmx512a.bproto"))
        slots = [0x00, 0xFF, 0x80, 0x40, 0x01]
        await host.write(D.BE_SRAM_BASE + 0x000, slots)
        await host.load_compiled(proto, start=False)

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=30, chunk_clks=1500)
        await ClockCycles(dut.clk, 300)
        stop[0] = True
        mon.cancel()
        assert halted, "DMX512-A thread did not halt"

        dec = decode_dmx512a(trace)
        assert dec["channels"] == slots[1:], f"DMX512-A channel mismatch: {dec['channels']} != {slots[1:]}"

        _save_out({"protocol": "dmx512a", "rtl_pass": True, "bidirectional": False, "oracle": dec})

    # -------------------------------------------------------------------------
    # 11. WS2812B Addressable RGB LED (800 kHz Asymmetric 24-bit GRB)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_ws2812b_rgb(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "ws2812b_rgb.bproto"))
        leds = [0x55AA33, 0xFF0081]
        await host.write(D.BE_SRAM_BASE + 0x000, ws2812b_pack_grb(leds))
        await host.load_compiled(proto, start=False)

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=30, chunk_clks=1000)
        await ClockCycles(dut.clk, 200)
        end_ns = float(get_sim_time("ns"))
        stop[0] = True
        mon.cancel()
        assert halted, "WS2812B thread did not halt"

        dec = decode_ws2812b_rgb(trace, end_ns)
        assert dec["leds_grb"] == leds, f"WS2812B GRB mismatch: {dec['leds_grb']} != {leds}"

        _save_out({"protocol": "ws2812b_rgb", "rtl_pass": True, "bidirectional": False, "oracle": dec})

    # -------------------------------------------------------------------------
    # 12. MIDI 1.0 (31.25 kbaud Full-Duplex Note-On / Note-Off TX + RX)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_midi_31250(dut):
        host = await reset_dut(dut, loop_0_to_1=1)  # PCB jumper: midi_out (uio[0]) -> midi_in (uio[1])
        proto = compile_file(str(PROGRAMS_DIR / "midi_31250.bproto"))
        midi_msgs = [0x90, 0x3C, 0x64, 0x80, 0x3C, 0x40]  # Note-On Ch0 C4 Vel100 + Note-Off Ch0 C4 Vel64
        await host.write(D.BE_SRAM_BASE + 0x000, midi_msgs)
        await host.write(D.BE_SRAM_BASE + 0x010, [0xDEAD] * 6)
        await host.load_compiled(proto, start=False)

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=50, chunk_clks=4000)
        await ClockCycles(dut.clk, 500)
        stop[0] = True
        mon.cancel()
        assert halted, "MIDI threads did not halt"

        rx_msgs = [int(w) & 0xFF for w in await host.read(D.BE_SRAM_BASE + 0x010, 6)]
        dec = decode_midi_31250(trace)
        assert dec["wire_bytes"] == midi_msgs, f"MIDI wire mismatch: {dec['wire_bytes']} != {midi_msgs}"
        assert rx_msgs == midi_msgs, f"MIDI RX loopback mismatch: {rx_msgs} != {midi_msgs}"

        _save_out({
            "protocol": "midi_31250", "rtl_pass": True, "bidirectional": True,
            "rx_readback": {"rx_bytes_hex": [f"0x{b:02X}" for b in rx_msgs]},
            "oracle": dec,
        })

    # -------------------------------------------------------------------------
    # 13. ARINC 429 Avionics Data Bus (100 kbps Bipolar Return-to-Zero)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_arinc_429(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "arinc_429.bproto"))
        word32 = arinc429_pack_word(label_oct=0o204, sdi=1, data19=0x1A5B3, ssm=3)
        await host.write(D.BE_SRAM_BASE + 0x000, [word32 & 0xFFFF, (word32 >> 16) & 0xFFFF])
        await host.load_compiled(proto, start=False)

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=30, chunk_clks=1500)
        await ClockCycles(dut.clk, 300)
        end_ns = float(get_sim_time("ns"))
        stop[0] = True
        mon.cancel()
        assert halted, "ARINC 429 threads did not halt"

        dec = decode_arinc_429(trace, end_ns)
        assert dec["word32"] == word32, f"ARINC 429 mismatch: 0x{dec['word32']:08X} != 0x{word32:08X}"

        _save_out({"protocol": "arinc_429", "rtl_pass": True, "bidirectional": False, "oracle": dec})

    # -------------------------------------------------------------------------
    # 14. SAE J2716 SENT Automotive Sensor (3 us Tick + 56T Cal + CRC-4)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_sent_j2716(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "sent_j2716.bproto"))
        status_nib = 0x3
        data_nibs = [0xA, 0x5, 0xC, 0x3, 0x9, 0x6]
        crc_exp, words = sent_build_tick_words(status_nib, data_nibs)
        await host.write(D.BE_SRAM_BASE + 0x000, words)
        await host.load_compiled(proto, start=False)

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=40, chunk_clks=2000)
        await ClockCycles(dut.clk, 300)
        stop[0] = True
        mon.cancel()
        assert halted, "SENT J2716 thread did not halt"

        dec = decode_sent_j2716(trace)
        assert dec["status_nibble"] == status_nib and dec["data_nibbles"] == data_nibs and dec["crc4"] == crc_exp

        _save_out({"protocol": "sent_j2716", "rtl_pass": True, "bidirectional": False, "oracle": dec})

    # -------------------------------------------------------------------------
    # 15. DHT22 / AM2302 Single-Wire Sensor (BIDIRECTIONAL Open-Drain 40-bit RX)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_dht22_sensor(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "dht22_sensor.bproto"))
        # RH = 55.2% (552 = 0x0228), Temp = 24.5 C (245 = 0x00F5), Checksum = 0x1F
        payload5 = [0x02, 0x28, 0x00, 0xF5, (0x02 + 0x28 + 0x00 + 0xF5) & 0xFF]
        await host.write(D.BE_SRAM_BASE + 0x010, [0xDEAD] * 5)
        await host.load_compiled(proto, start=False)

        async def dht22_slave():
            while (int(dut.uio_in.value) & 1) == 1:
                await dut.uio_in.value_change
            while (int(dut.uio_in.value) & 1) == 0:
                await dut.uio_in.value_change
            await Timer(30, unit="us")
            dut.uio_ext_low.value = 1
            await Timer(80, unit="us")
            dut.uio_ext_low.value = 0
            await Timer(80, unit="us")
            for byte in payload5:
                for b in range(7, -1, -1):
                    bit = (byte >> b) & 1
                    dut.uio_ext_low.value = 1
                    await Timer(50, unit="us")
                    dut.uio_ext_low.value = 0
                    await Timer(70 if bit else 27, unit="us")
            dut.uio_ext_low.value = 1
            await Timer(50, unit="us")
            dut.uio_ext_low.value = 0

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        slave = cocotb.start_soon(dht22_slave())
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=80, chunk_clks=6000)
        await ClockCycles(dut.clk, 500)
        stop[0] = True
        mon.cancel()
        slave.cancel()
        dut.uio_ext_low.value = 0
        assert halted, "DHT22 host thread did not halt"

        rx5 = [int(w) & 0xFF for w in await host.read(D.BE_SRAM_BASE + 0x010, 5)]
        dec = decode_dht22_sensor(trace)
        assert rx5 == payload5, f"DHT22 40-bit RX mismatch: {rx5} != {payload5}"
        rh_pct = ((rx5[0] << 8) | rx5[1]) / 10.0
        temp_c = ((rx5[2] << 8) | rx5[3]) / 10.0
        assert ((sum(rx5[:4])) & 0xFF) == rx5[4], "DHT22 checksum mismatch"

        _save_out({
            "protocol": "dht22_sensor", "rtl_pass": True, "bidirectional": True,
            "rx_readback": {"bytes_hex": [f"0x{b:02X}" for b in rx5], "rh_pct": rh_pct, "temp_c": temp_c, "checksum_ok": True},
            "oracle": dec,
        })

    # -------------------------------------------------------------------------
    # 16. NEC Infrared Remote (1x Real Compile + 75x Prescaler Live RTL Sim)
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def test_rtl_nec_ir(dut):
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "nec_ir.bproto"))
        scale = 75
        orig_div = proto.threads[0].div
        assert (orig_div + 1) % scale == 0, f"Unexpected NEC div={orig_div}"
        sim_div = (orig_div + 1) // scale - 1

        addr, cmd = 0x00, 0x45
        words = nec_build_words(addr, cmd)
        await host.write(D.BE_SRAM_BASE + 0x000, words)
        await host.load_compiled(proto, start=False, div_overrides={0: sim_div})

        trace: List[TraceEntry] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.start_threads(proto)

        halted = await wait_threads_halted(host, dut, max_chunks=40, chunk_clks=3000)
        await ClockCycles(dut.clk, 300)
        stop[0] = True
        mon.cancel()
        assert halted, "NEC IR thread did not halt"

        t_unit_ns = 562500.0 / scale  # 7500.0 ns
        dec = decode_nec_ir(trace, t_unit_ns=t_unit_ns)
        assert dec["addr_hex"] == f"0x{addr:02X}" and dec["cmd_hex"] == f"0x{cmd:02X}"

        _save_out({
            "protocol": "nec_ir", "rtl_pass": True, "bidirectional": False,
            "sim_prescaler_scale": scale, "compile_div": orig_div, "sim_div": sim_div,
            "oracle": dec,
        })


# =============================================================================
# Standalone & Pytest Driver (Compiles Frozen v0.3.3 RTL via `iverilog`)
# =============================================================================
def _compile_full_chip_vvp(build_dir: Path) -> Path:
    build_dir.mkdir(parents=True, exist_ok=True)
    vvp_path = build_dir / "sim_tb_catalog_v02.vvp"
    sram_dir = _REPO_ROOT / "test" / "sram_model"
    v01_src = _REPO_ROOT / "src"
    v02_rtl = _V02_DIR / "rtl"
    tb_v = CATALOG_DIR / "tb_catalog_v02.v"

    sources = [
        sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        v01_src / "braavos_host_spi.v",
        v01_src / "braavos_fifo.v",
        v01_src / "braavos_crc.v",
        v01_src / "braavos_byte_engine.v",
        v01_src / "sram_bb.v",
        v02_rtl / "braavos_v02_barrel_core.v",
        v02_rtl / "braavos_v02_pin_fe.v",
        v02_rtl / "braavos_v02_la_fuzzer.v",
        v02_rtl / "braavos_v02_dpll.v",
        v02_rtl / "ext1_pin_glitch_filter.v",
        v02_rtl / "ext2_thread_xbar_dma.v",
        v02_rtl / "ext3_tcam_auto_fuzzer.v",
        v02_rtl / "braavos_pair.v",
        v02_rtl / "braavos_v02_top.v",
        tb_v,
    ]
    cmd = [
        "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
        f"-I{v02_rtl}", "-s", "tb_catalog_v02", "-o", str(vvp_path),
        *[str(s) for s in sources],
    ]
    cp = subprocess.run(cmd, capture_output=True, text=True)
    if cp.returncode != 0:
        raise RuntimeError(f"iverilog compile failed:\n{cp.stdout}\n{cp.stderr}")
    return vvp_path


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _run_cocotb_case(vvp_path: Path, cocotb_test_name: str, work_dir: Path) -> Tuple[float, Dict[str, Any]]:
    t0 = time.monotonic()
    work_dir.mkdir(parents=True, exist_ok=True)
    out_json = work_dir / "out.json"
    if out_json.exists():
        out_json.unlink()

    vpi_entry = _cocotb_cfg("--lib-entry", "vpi", "icarus")
    libpython = _cocotb_cfg("--libpython")
    pygpi_ep = _cocotb_cfg("--pygpi-entry-point")
    pybin = _cocotb_cfg("--python-bin")

    env = os.environ.copy()
    env["CATALOG_IN_COCOTB"] = "1"
    env["CATALOG_OUT_JSON"] = str(out_json)
    env["PYGPI_PYTHON_BIN"] = pybin
    env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
    env["COCOTB_TEST_MODULES"] = "test_real_protocol_catalog"
    env["COCOTB_TEST_FILTER"] = f"{cocotb_test_name}$"
    env["COCOTB_TOPLEVEL"] = "tb_catalog_v02"
    env["COCOTB_RESULTS_FILE"] = str(work_dir / "results.xml")
    env["COCOTB_LOG_LEVEL"] = "WARNING"
    env["PYTHONPATH"] = f"{CATALOG_DIR}:{_VERIF_DIR}:{_REPO_ROOT}:{_SW_DIR}:{env.get('PYTHONPATH', '')}"

    rp = subprocess.run(
        ["vvp", "-m", vpi_entry, str(vvp_path)],
        cwd=work_dir,
        env=env,
        capture_output=True,
        text=True,
        timeout=300,
    )
    elapsed = time.monotonic() - t0
    if rp.returncode != 0 or not out_json.exists():
        raise RuntimeError(
            f"Live RTL test {cocotb_test_name} FAILED (rc={rp.returncode}, {elapsed:.2f}s):\n"
            f"STDOUT:\n{rp.stdout[-2500:]}\nSTDERR:\n{rp.stderr[-2500:]}"
        )
    return elapsed, json.loads(out_json.read_text(encoding="utf-8"))


def compile_and_check_all() -> Dict[str, Dict[str, Any]]:
    results: Dict[str, Dict[str, Any]] = {}
    for spec in PROTOCOL_SPECS:
        pid = spec["id"]
        bproto_path = PROGRAMS_DIR / f"{pid}.bproto"
        assert bproto_path.exists(), f"Missing .bproto program: {bproto_path}"
        comp = compile_file(str(bproto_path))
        rtc = analyze_compiled_protocol(comp)
        max_skew = max((abs(tr.error_pct) for tr in comp.timing_reports), default=0.0)
        db_ok = all(tr.two_sided_ok and tr.status == "PASS" for tr in comp.timing_reports)
        assert db_ok, f"Dual-Bound timing verification failed for {pid}"
        assert rtc.admitted, f"RTC admission failed for {pid}: {rtc.violations}"
        results[pid] = {
            "name": spec["name"],
            "bidirectional": spec["bidirectional"],
            "source_file": f"programs/{pid}.bproto",
            "source_sha256": sha256_file(bproto_path),
            "compile_pass": True,
            "dual_bound_ok": db_ok,
            "wheel": list(comp.wheel),
            "threads": len(comp.threads),
            "vliw_words": sum(tb.insn_count for tb in comp.threads.values()),
            "ext_csr_count": len(comp.ext_csr_writes),
            "dma_channels": len(comp.dmas),
            "crc_units": len(comp.crcs),
            "timing_regions": len(comp.timing_reports),
            "max_timing_skew_pct": round(max_skew, 4),
            "rtc_admitted": bool(rtc.admitted),
            "rtc_max_b_max": int(rtc.max_b_max),
            "rtc_violations": list(rtc.violations),
            "sim_rate_scale": spec["sim_scale"],
        }
    return results


def run_full_suite(*, write_results: bool = True) -> Dict[str, Any]:
    t_all = time.monotonic()
    compile_results = compile_and_check_all()

    if SIM_TMP_DIR.exists():
        shutil.rmtree(SIM_TMP_DIR)
    vvp_path = _compile_full_chip_vvp(SIM_TMP_DIR)

    # Schedule longest-running protocols FIRST for optimal 4-worker load balancing!
    exec_order = [
        "dht22_sensor", "onewire_ds18b20", "midi_31250", "modbus_rtu",
        "ps2_keyboard", "nec_ir", "sent_j2716", "smbus_pec",
        "arinc_429", "dmx512a", "ws2812b_rgb", "i2s_stereo",
        "mil_std_1553b", "qspi_flash_read", "jtag_tap", "swd_dpidr",
    ]
    workers = min(len(exec_order), max(2, os.cpu_count() or 4))
    rtl_results: Dict[str, Dict[str, Any]] = {}
    with ThreadPoolExecutor(max_workers=workers) as pool:
        futs = {
            pid: pool.submit(_run_cocotb_case, vvp_path, f"test_rtl_{pid}", SIM_TMP_DIR / pid)
            for pid in exec_order
        }
        for pid in PROTOCOL_IDS:
            elapsed, data = futs[pid].result()
            data["sim_elapsed_s"] = round(elapsed, 2)
            rtl_results[pid] = data

    total_od_viol = sum(r["oracle"].get("open_drain_violations", 0) for r in rtl_results.values())
    total_cont = sum(r["oracle"].get("contention_events", 0) for r in rtl_results.values())
    bidir_count = sum(1 for p in PROTOCOL_SPECS if p["bidirectional"])
    all_passed = (
        len(compile_results) == 16
        and all(v["compile_pass"] and v["dual_bound_ok"] and v["rtc_admitted"] for v in compile_results.values())
        and all(v["rtl_pass"] for v in rtl_results.values())
        and total_od_viol == 0
        and total_cont == 0
    )

    summary = {
        "schema_version": "1.0",
        "all_passed": all_passed,
        "protocol_count": len(PROTOCOL_IDS),
        "bidirectional_count": bidir_count,
        "unscaled_rtl_count": sum(1 for p in PROTOCOL_SPECS if p["sim_scale"] == 1),
        "compiled_pass_count": sum(1 for v in compile_results.values() if v["compile_pass"]),
        "dual_bound_pass_count": sum(1 for v in compile_results.values() if v["dual_bound_ok"]),
        "rtc_admitted_count": sum(1 for v in compile_results.values() if v["rtc_admitted"]),
        "rtl_pass_count": sum(1 for v in rtl_results.values() if v["rtl_pass"]),
        "total_open_drain_violations": total_od_viol,
        "total_contention_events": total_cont,
        "total_elapsed_s": round(time.monotonic() - t_all, 2),
        "protocols": {
            pid: {"compile": compile_results[pid], "rtl": rtl_results[pid]}
            for pid in PROTOCOL_IDS
        },
    }
    if write_results:
        RESULTS_PATH.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


# =============================================================================
# Pytest Entry Points (Cleanly Skipped Inside Cocotb Subprocess)
# =============================================================================
if os.environ.get("CATALOG_IN_COCOTB") != "1":
    import pytest

    _CACHED_RESULTS: Optional[Dict[str, Any]] = None

    def _get_suite_results() -> Dict[str, Any]:
        """Run all 16 live RTL tests in parallel once per pytest session for fast <90s execution."""
        global _CACHED_RESULTS
        if _CACHED_RESULTS is None:
            _CACHED_RESULTS = run_full_suite(write_results=False)
        return _CACHED_RESULTS

    def test_00_compile_dual_bound_and_rtc_all_16():
        res = compile_and_check_all()
        assert len(res) == 16
        assert all(v["compile_pass"] and v["dual_bound_ok"] and v["rtc_admitted"] for v in res.values())

    @pytest.mark.parametrize("pid", PROTOCOL_IDS)
    def test_01_live_rtl_protocol(pid: str):
        summary = _get_suite_results()
        entry = summary["protocols"][pid]
        assert entry["compile"]["compile_pass"] is True
        assert entry["compile"]["dual_bound_ok"] is True
        assert entry["compile"]["rtc_admitted"] is True
        assert entry["rtl"]["rtl_pass"] is True
        assert entry["rtl"]["oracle"]["open_drain_violations"] == 0
        assert entry["rtl"]["oracle"]["contention_events"] == 0

    def test_02_global_safety_and_bidirectional_breadth():
        summary = _get_suite_results()
        assert summary["all_passed"] is True
        assert summary["protocol_count"] == 16
        assert summary["bidirectional_count"] >= 8
        assert summary["total_open_drain_violations"] == 0
        assert summary["total_contention_events"] == 0


def main() -> int:
    summary = run_full_suite()
    print("=" * 94)
    print("16-PROTOCOL NAMED REAL-WORLD BIDIRECTIONAL .bproto SHOWCASE PACK (FROZEN v0.3.3 RTL)")
    print("=" * 94)
    for idx, pid in enumerate(PROTOCOL_IDS, 1):
        c = summary["protocols"][pid]["compile"]
        r = summary["protocols"][pid]["rtl"]
        bdir = "BIDIR" if c["bidirectional"] else "TX   "
        err = r["oracle"].get("max_edge_err_pct", 0.0)
        scale_note = "" if c["sim_rate_scale"] == 1 else f" ({c['sim_rate_scale']}x sim)"
        print(
            f"  {idx:2d}. [PASS] {pid:16s} | {bdir} | {c['vliw_words']:2d}w {c['threads']}T | "
            f"skew={c['max_timing_skew_pct']:6.4f}% | wire_err={err:6.4f}% | "
            f"RTC=OK | {r['sim_elapsed_s']:5.2f}s{scale_note}"
        )
    print("-" * 94)
    print(
        f"TOTAL: {summary['rtl_pass_count']}/{summary['protocol_count']} PASS | "
        f"Bidirectional: {summary['bidirectional_count']}/16 | "
        f"OD violations: {summary['total_open_drain_violations']} | "
        f"Contention: {summary['total_contention_events']} | "
        f"Wall time: {summary['total_elapsed_s']:.2f}s"
    )
    print(f"Results written to: {RESULTS_PATH}")
    print("=" * 94)
    return 0 if summary["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
