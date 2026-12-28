#!/usr/bin/env python3
"""Live RTL Verification Suite for the Cryptographic `drand` Blind Real-World Protocol Pack.

Supports BOTH direct execution (`python3 v02/verif/drand_blind_pack/test_drand_blind.py`)
and `pytest` (`pytest -v v02/verif/drand_blind_pack/test_drand_blind.py`).

What this harness verifies end-to-end (with ZERO RTL or compiler modifications):
  1. Cryptographic pre-commitment & drand draw audit (`draw_receipt.json` vs `catalog.json`).
  2. Compilation of all 5 drawn `.bproto` programs using unmodified `v02/compiler`:
     - Dual-Bound static timing verification (`timing_verifier.py`)
     - Whole-chip Real-Time Calculus (RTC) admission (`rtc_admission.py`)
  3. Live full-chip RTL simulation (`iverilog` + `vvp` + `cocotb` on frozen `v0.3.3` RTL:
     `tt_um_lucasew0_braavos_v02` + real behavioral IHP SRAM macros) for all 5 drawn protocols,
     decoded by independent protocol-standard waveform oracles checking exact timing tolerances,
     framing, open-drain electrical safety, zero bus contention, parity/checksums, and payloads.
  4. Negative checks:
     - Live RTL ISO 7816-3 corrupted even-parity frame rejected by independent oracle.
     - Live RTL LIN 2.1 corrupted enhanced-checksum frame rejected by independent oracle.
     - Unmodified compiler static rejection of open-drain safety violation (`PinSafetyError`)
       and bit-rate timing overshoot (`TimingError`).
  5. Writes complete machine-readable report to `v02/verif/drand_blind_pack/results.json`.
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
import time
from typing import Any, Dict, List, Optional, Tuple

PACK_DIR = Path(__file__).resolve().parent
PROGRAMS_DIR = PACK_DIR / "programs"
CATALOG_PATH = PACK_DIR / "catalog.json"
RECEIPT_PATH = PACK_DIR / "draw_receipt.json"
RESULTS_PATH = PACK_DIR / "results.json"

_VERIF_DIR = PACK_DIR.parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
for _p in (str(PACK_DIR), str(_VERIF_DIR), str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    PinSafetyError,
    TimingError,
    compile_file,
    compile_protocol,
)
from v02.compiler.rtc_admission import analyze_compiled_protocol  # noqa: E402
from draw import deterministic_sample_indices, sha256_file  # noqa: E402

SIM_TMP_DIR = Path("/tmp/drand_blind_pack_sim")
CLOCK_PERIOD_NS = 16.668  # 60.0 MHz (even ps-exact for timescale 1ns/1ps, matching test_compiler_rtl.py)
SCK, CSN, MOSI = 7, 6, 5
MISO = 7


# =============================================================================
# Protocol Encoding Helpers (Test Stimulus Construction)
# =============================================================================
def iso7816_pack_char(byte_val: int, invert_parity: bool = False) -> int:
    """Pack 8-bit byte + even parity bit into 9-bit LSB-first word for ISO 7816-3."""
    b = byte_val & 0xFF
    p = bin(b).count("1") & 1  # even parity: total 1s across 8 data + p is even
    if invert_parity:
        p ^= 1
    return b | (p << 8)


def lin21_pid(frame_id: int) -> int:
    """Compute ISO 17987 / LIN 2.1 Protected Identifier from 6-bit Frame ID."""
    fid = frame_id & 0x3F
    b = [(fid >> i) & 1 for i in range(6)]
    p0 = b[0] ^ b[1] ^ b[2] ^ b[4]
    p1 = (~(b[1] ^ b[3] ^ b[4] ^ b[5])) & 1
    return fid | (p0 << 6) | (p1 << 7)


def lin21_enhanced_checksum(pid: int, data_bytes: List[int]) -> int:
    """Compute LIN 2.1 enhanced checksum (carry-folded inverted sum over PID + data)."""
    s = pid & 0xFF
    for d in data_bytes:
        s += d & 0xFF
        if s >= 256:
            s = (s & 0xFF) + 1
    return (~s) & 0xFF


def wiegand26_pack(facility: int, card_id: int) -> Tuple[int, List[int]]:
    """Build 26-bit SIA H10301 Wiegand frame and split into two 13-bit MSB words."""
    f8 = facility & 0xFF
    c16 = card_id & 0xFFFF
    body24 = (f8 << 16) | c16
    hi12 = (body24 >> 12) & 0xFFF
    lo12 = body24 & 0xFFF
    even_p = bin(hi12).count("1") & 1
    odd_p = 1 ^ (bin(lo12).count("1") & 1)
    frame26 = (even_p << 25) | (body24 << 1) | odd_p
    w_hi = (frame26 >> 13) & 0x1FFF
    w_lo = frame26 & 0x1FFF
    return frame26, [w_hi, w_lo]


def unio_pack_tx_word(byte_val: int, mak: int) -> int:
    """Pack 8-bit MSB byte + 1-bit MAK into bitwise-inverted 9-bit word for peek/inv Manchester."""
    raw9 = ((byte_val & 0xFF) << 1) | (mak & 1)
    return (~raw9) & 0x1FF


# =============================================================================
# Independent Protocol-Standard Waveform Oracles (Pin-Level Only)
# =============================================================================
def _sample_pin(trace: List[Tuple[float, int, int, int, int]], t_ns: float, pin: int, field: int = 1) -> int:
    """Sample trace field (1=uio_in, 2=uio_out, 3=uio_oe, 4=uio_contention) at timestamp t_ns."""
    val = trace[0][field]
    for ev in trace:
        if ev[0] <= t_ns:
            val = ev[field]
        else:
            break
    return (val >> pin) & 1


def _pin_edges(trace: List[Tuple[float, int, int, int, int]], pin: int) -> List[Tuple[float, int]]:
    """Extract (time_ns, new_val) transitions of uio_in[pin]."""
    edges: List[Tuple[float, int]] = []
    prev = (trace[0][1] >> pin) & 1
    for t_ns, uio_in, *_ in trace[1:]:
        cur = (uio_in >> pin) & 1
        if cur != prev:
            edges.append((t_ns, cur))
            prev = cur
    return edges


def decode_iso7816_t0(
    trace: List[Tuple[float, int, int, int, int]],
    end_ns: float,
    expected_count: int,
    etu_ns: float = 1e9 / 9600.0,
    tol_pct: float = 2.0,
) -> Dict[str, Any]:
    """Independent ISO/IEC 7816-3 (9600 bps, 8E2, open-drain) waveform decoder."""
    # Electrical safety: open-drain pin uio[0] must NEVER push-pull drive HIGH, zero contention
    od_violations = sum(1 for _, _, uo, oe, _ in trace if (oe & 1) and (uo & 1))
    contention_events = sum(1 for _, _, _, _, c in trace if c & 1)
    if od_violations > 0:
        raise ValueError(f"ISO 7816-3 open-drain violation: {od_violations} push-pull HIGH events")
    if contention_events > 0:
        raise ValueError(f"ISO 7816-3 bus contention detected: {contention_events} events")

    edges = _pin_edges(trace, 0)
    decoded: List[int] = []
    max_edge_err_pct = 0.0
    char_starts: List[float] = []
    idx = 0

    while len(decoded) < expected_count:
        # Find next falling edge (Start bit)
        while idx < len(edges) and edges[idx][1] != 0:
            idx += 1
        if idx >= len(edges):
            raise ValueError(f"ISO 7816-3 truncated: only decoded {len(decoded)}/{expected_count} bytes")
        t_start = edges[idx][0]
        char_starts.append(t_start)

        # Verify start bit = 0
        s_bit = _sample_pin(trace, t_start + 0.5 * etu_ns, 0)
        if s_bit != 0:
            raise ValueError(f"ISO 7816-3 invalid start bit at {t_start:.1f} ns")

        # Sample 8 data bits LSB-first
        val = 0
        for b in range(8):
            bit = _sample_pin(trace, t_start + (1.5 + b) * etu_ns, 0)
            val |= bit << b

        # Sample even parity bit (bit index 9)
        parity = _sample_pin(trace, t_start + 9.5 * etu_ns, 0)
        ones = bin(val).count("1") + parity
        if (ones % 2) != 0:
            raise ValueError(
                f"ISO 7816-3 even parity error on byte#{len(decoded)} "
                f"(data=0x{val:02X}, parity={parity}, ones={ones})"
            )

        # Sample 2 stop/guard bits (indices 10 and 11)
        stop0 = _sample_pin(trace, t_start + 10.5 * etu_ns, 0)
        stop1 = _sample_pin(trace, t_start + 11.5 * etu_ns, 0)
        if stop0 != 1 or stop1 != 1:
            raise ValueError(
                f"ISO 7816-3 stop/guard bit framing error on byte#{len(decoded)}: "
                f"stop0={stop0}, stop1={stop1}"
            )

        # Check all edges inside this 10-ETU active window align to integer ETU multiples
        t_active_end = t_start + 10.5 * etu_ns
        j = idx + 1
        while j < len(edges) and edges[j][0] < t_active_end:
            dt = edges[j][0] - t_start
            n_etu = max(1, round(dt / etu_ns))
            err_pct = abs(dt - n_etu * etu_ns) / (n_etu * etu_ns) * 100.0
            max_edge_err_pct = max(max_edge_err_pct, err_pct)
            if err_pct > tol_pct:
                raise ValueError(
                    f"ISO 7816-3 ETU timing error {err_pct:.3f}% > {tol_pct}% at byte#{len(decoded)}"
                )
            j += 1

        decoded.append(val)
        # Advance past this character (11.5 ETU into character)
        t_next_min = t_start + 11.5 * etu_ns
        while idx < len(edges) and edges[idx][0] < t_next_min:
            idx += 1

    # Verify inter-character spacing >= 12 ETU (within tolerance)
    inter_char_etus = [
        (char_starts[i + 1] - char_starts[i]) / etu_ns for i in range(len(char_starts) - 1)
    ]
    for g in inter_char_etus:
        if g < 12.0 * (1.0 - tol_pct / 100.0):
            raise ValueError(f"ISO 7816-3 guard time violation: {g:.3f} ETUs < 12.0 ETUs")

    return {
        "decoded_bytes": decoded,
        "decoded_hex": [f"0x{b:02X}" for b in decoded],
        "inter_char_etus": [round(g, 4) for g in inter_char_etus],
        "max_edge_err_pct": round(max_edge_err_pct, 4),
        "open_drain_violations": od_violations,
        "contention_events": contention_events,
    }


def decode_dali_iec62386(
    trace: List[Tuple[float, int, int, int, int]],
    end_ns: float,
    half_bit_ns: float = 1e9 / 2400.0,
    tol_pct: float = 5.0,
) -> Dict[str, Any]:
    """Independent DALI (IEC 62386-101, 1200 bps Manchester + 2 stop bits) waveform decoder."""
    contention_events = sum(1 for _, _, _, _, c in trace if c & 1)
    if contention_events > 0:
        raise ValueError(f"DALI bus contention detected: {contention_events}")

    edges = _pin_edges(trace, 0)
    # First falling edge from idle HIGH starts the Start bit ('1' = low -> high)
    start_idx = next((i for i, (_, v) in enumerate(edges) if v == 0), None)
    if start_idx is None:
        raise ValueError("DALI: no start bit falling edge found")
    t0 = edges[start_idx][0]

    # Check every inter-edge interval inside active frame is 1*TH or 2*TH within +/-tol_pct
    max_edge_err_pct = 0.0
    frame_end_t = t0 + 34.0 * half_bit_ns
    active_edges = [e for e in edges[start_idx:] if e[0] <= frame_end_t + 0.5 * half_bit_ns]
    for a, b in zip(active_edges, active_edges[1:]):
        dt = b[0] - a[0]
        mult = round(dt / half_bit_ns)
        if mult not in (1, 2):
            raise ValueError(
                f"DALI invalid Manchester pulse width {dt/1000:.2f} us (mult={mult}, expected 1 or 2 half-bits)"
            )
        err_pct = abs(dt - mult * half_bit_ns) / (mult * half_bit_ns) * 100.0
        max_edge_err_pct = max(max_edge_err_pct, err_pct)
        if err_pct > tol_pct:
            raise ValueError(f"DALI half-bit timing error {err_pct:.3f}% > {tol_pct}%")

    # Decode 1 start bit + 16 MSB-first data bits
    bits: List[int] = []
    for k in range(17):
        h0 = _sample_pin(trace, t0 + (2 * k + 0.5) * half_bit_ns, 0)
        h1 = _sample_pin(trace, t0 + (2 * k + 1.5) * half_bit_ns, 0)
        if h0 == h1:
            raise ValueError(f"DALI Manchester violation on bit {k}: ({h0}, {h1})")
        bits.append(1 if (h0 == 0 and h1 == 1) else 0)

    if bits[0] != 1:
        raise ValueError(f"DALI start bit must be '1' (low->high), got {bits[0]}")

    word16 = 0
    for b in bits[1:]:
        word16 = (word16 << 1) | b

    # Verify 2 stop bits (idle HIGH >= 4 half-bits = 1666.67 us) with ZERO low glitches
    stop_start = t0 + 34.0 * half_bit_ns
    stop_req_end = stop_start + 4.0 * half_bit_ns * (1.0 - tol_pct / 100.0)
    if end_ns < stop_req_end:
        raise ValueError("DALI simulation ended before 2-stop-bit period completed")
    for k in range(4):
        s_val = _sample_pin(trace, stop_start + (k + 0.5) * half_bit_ns, 0)
        if s_val != 1:
            raise ValueError(f"DALI stop bit violation at stop half-bit {k}: got {s_val}")
    late_lows = [e for e in edges if e[0] > stop_start + 0.1 * half_bit_ns and e[1] == 0]
    if late_lows:
        raise ValueError(f"DALI unexpected low transition during stop period at {late_lows[0][0]:.1f} ns")

    return {
        "start_bit": bits[0],
        "decoded_word16": word16,
        "decoded_hex": f"0x{word16:04X}",
        "address": (word16 >> 8) & 0xFF,
        "command": word16 & 0xFF,
        "max_edge_err_pct": round(max_edge_err_pct, 4),
        "stop_idle_us": round((end_ns - stop_start) / 1000.0, 2),
        "contention_events": contention_events,
    }


def decode_unio_microchip(
    trace: List[Tuple[float, int, int, int, int]],
    end_ns: float,
    expected_frames: int = 3,
    half_bit_ns: float = 10000.0,
    tol_pct: float = 5.0,
) -> Dict[str, Any]:
    """Independent Microchip UNI/O (DS22067, 50 kbps IEEE 802.3 Manchester + MAK/SAK) decoder."""
    od_violations = sum(1 for _, _, uo, oe, _ in trace if (oe & 1) and (uo & 1))
    contention_events = sum(1 for _, _, _, _, c in trace if c & 1)
    if od_violations > 0:
        raise ValueError(f"UNI/O open-drain violation: {od_violations}")
    if contention_events > 0:
        raise ValueError(f"UNI/O bus contention detected: {contention_events} events")

    edges = _pin_edges(trace, 0)
    # Locate Start Header low pulse THDR (>= 5 us)
    fall0 = next((i for i, (_, v) in enumerate(edges) if v == 0), None)
    if fall0 is None or fall0 + 1 >= len(edges):
        raise ValueError("UNI/O: Start Header low pulse not found")
    t_hdr_start = edges[fall0][0]
    t_hdr_end = edges[fall0 + 1][0]
    thdr_us = (t_hdr_end - t_hdr_start) / 1000.0
    if thdr_us < 5.0 * (1.0 - tol_pct / 100.0):
        raise ValueError(f"UNI/O THDR pulse too short: {thdr_us:.2f} us < 5.0 us")

    frames_out: List[Dict[str, Any]] = []
    max_edge_err_pct = 0.0
    t_cursor = t_hdr_end  # Bit 7 of Start Header 0x55 ('0' = HIGH -> LOW) starts right here!

    for f_idx in range(expected_frames):
        # Decode 8 data bits + 1 MAK bit MSB-first
        bits9: List[int] = []
        for b in range(9):
            tb = t_cursor + 2 * b * half_bit_ns
            h0 = _sample_pin(trace, tb + 0.5 * half_bit_ns, 0)
            h1 = _sample_pin(trace, tb + 1.5 * half_bit_ns, 0)
            if h0 == h1:
                raise ValueError(f"UNI/O Manchester violation frame#{f_idx} bit#{b}: ({h0},{h1})")
            bits9.append(1 if (h0 == 0 and h1 == 1) else 0)

        # Verify edge alignment across these 9 bits
        f_edges = [e for e in edges if t_cursor <= e[0] <= t_cursor + 18.0 * half_bit_ns]
        for e in f_edges:
            dt = e[0] - t_cursor
            n_h = round(dt / half_bit_ns)
            err_pct = abs(dt - n_h * half_bit_ns) / half_bit_ns * 100.0
            max_edge_err_pct = max(max_edge_err_pct, err_pct)
            if err_pct > tol_pct:
                raise ValueError(f"UNI/O timing error {err_pct:.3f}% > {tol_pct}% on frame#{f_idx}")

        # Inspect 10th bit: SAK window (master MUST keep uio_oe[0] == 0 throughout!)
        t_sak = t_cursor + 18.0 * half_bit_ns
        oe_sak0 = _sample_pin(trace, t_sak + 0.5 * half_bit_ns, 0, field=3)
        oe_sak1 = _sample_pin(trace, t_sak + 1.5 * half_bit_ns, 0, field=3)
        if oe_sak0 != 0 or oe_sak1 != 0:
            raise ValueError(
                f"UNI/O master failed to release SCIO during SAK on frame#{f_idx}: oe=({oe_sak0},{oe_sak1})"
            )
        sak_h0 = _sample_pin(trace, t_sak + 0.5 * half_bit_ns, 0, field=1)
        sak_h1 = _sample_pin(trace, t_sak + 1.5 * half_bit_ns, 0, field=1)

        byte_val = 0
        for bit in bits9[:8]:
            byte_val = (byte_val << 1) | bit
        mak = bits9[8]
        frames_out.append(
            {
                "byte": byte_val,
                "byte_hex": f"0x{byte_val:02X}",
                "mak": mak,
                "sak_halves": [sak_h0, sak_h1],
                "sak_code": (sak_h0 << 1) | sak_h1,
                "master_oe_during_sak": [oe_sak0, oe_sak1],
            }
        )
        t_cursor += 20.0 * half_bit_ns

    return {
        "thdr_us": round(thdr_us, 3),
        "frames": frames_out,
        "max_edge_err_pct": round(max_edge_err_pct, 4),
        "open_drain_violations": od_violations,
        "contention_events": contention_events,
    }


def decode_lin_2_1(
    trace: List[Tuple[float, int, int, int, int]],
    end_ns: float,
    expected_bytes: int = 7,
    bit_ns: float = 1e9 / 19200.0,
    tol_pct: float = 2.0,
) -> Dict[str, Any]:
    """Independent LIN 2.1 (ISO 17987-3, 19.2 kbps Sync Break + 8N1 + PID + Enhanced Checksum) decoder."""
    contention_events = sum(1 for _, _, _, _, c in trace if c & 1)
    if contention_events > 0:
        raise ValueError(f"LIN 2.1 bus contention detected: {contention_events}")

    edges = _pin_edges(trace, 0)
    # 1. Sync Break (first falling -> rising pulse)
    brk_start_i = next((i for i, (_, v) in enumerate(edges) if v == 0), None)
    if brk_start_i is None or brk_start_i + 2 >= len(edges):
        raise ValueError("LIN 2.1: Sync Break / Delimiter missing")
    t_brk_start = edges[brk_start_i][0]
    t_brk_end = edges[brk_start_i + 1][0]
    t_sync_start = edges[brk_start_i + 2][0]

    break_bits = (t_brk_end - t_brk_start) / bit_ns
    delim_bits = (t_sync_start - t_brk_end) / bit_ns
    if break_bits < 13.0 * (1.0 - tol_pct / 100.0):
        raise ValueError(f"LIN 2.1 Sync Break too short: {break_bits:.2f} bits < 13.0 bits")
    if delim_bits < 1.0 * (1.0 - tol_pct / 100.0):
        raise ValueError(f"LIN 2.1 Break Delimiter too short: {delim_bits:.2f} bits < 1.0 bit")

    # 2. Decode 8N1 LSB-first bytes starting at Sync Field
    decoded: List[int] = []
    max_edge_err_pct = 0.0
    idx = brk_start_i + 2
    while len(decoded) < expected_bytes:
        while idx < len(edges) and edges[idx][1] != 0:
            idx += 1
        if idx >= len(edges):
            raise ValueError(f"LIN 2.1 truncated: decoded {len(decoded)}/{expected_bytes} bytes")
        t_start = edges[idx][0]
        if _sample_pin(trace, t_start + 0.5 * bit_ns, 0) != 0:
            raise ValueError(f"LIN 2.1 invalid start bit on byte#{len(decoded)}")
        val = 0
        for b in range(8):
            val |= _sample_pin(trace, t_start + (1.5 + b) * bit_ns, 0) << b
        if _sample_pin(trace, t_start + 9.5 * bit_ns, 0) != 1:
            raise ValueError(f"LIN 2.1 stop bit framing error on byte#{len(decoded)}")

        # Edge timing accuracy check inside byte
        j = idx + 1
        while j < len(edges) and edges[j][0] < t_start + 9.5 * bit_ns:
            dt = edges[j][0] - t_start
            nb = max(1, round(dt / bit_ns))
            err_pct = abs(dt - nb * bit_ns) / (nb * bit_ns) * 100.0
            max_edge_err_pct = max(max_edge_err_pct, err_pct)
            if err_pct > tol_pct:
                raise ValueError(f"LIN 2.1 bit timing error {err_pct:.3f}% > {tol_pct}%")
            j += 1

        decoded.append(val)
        t_next = t_start + 9.5 * bit_ns
        while idx < len(edges) and edges[idx][0] < t_next:
            idx += 1

    # 3. Protocol semantic checks: Sync == 0x55, PID parity P0/P1, Enhanced Checksum
    if decoded[0] != 0x55:
        raise ValueError(f"LIN 2.1 Sync byte mismatch: 0x{decoded[0]:02X} != 0x55")
    pid = decoded[1]
    frame_id = pid & 0x3F
    exp_pid = lin21_pid(frame_id)
    if pid != exp_pid:
        raise ValueError(f"LIN 2.1 PID parity error: got 0x{pid:02X}, expected 0x{exp_pid:02X} for ID 0x{frame_id:02X}")

    data = decoded[2:-1]
    got_cs = decoded[-1]
    exp_cs = lin21_enhanced_checksum(pid, data)
    if got_cs != exp_cs:
        raise ValueError(
            f"LIN 2.1 enhanced checksum mismatch: got 0x{got_cs:02X}, expected 0x{exp_cs:02X}"
        )

    return {
        "break_bits": round(break_bits, 3),
        "delimiter_bits": round(delim_bits, 3),
        "sync_hex": f"0x{decoded[0]:02X}",
        "frame_id": frame_id,
        "pid_hex": f"0x{pid:02X}",
        "data_bytes": data,
        "data_hex": [f"0x{b:02X}" for b in data],
        "checksum_hex": f"0x{got_cs:02X}",
        "max_edge_err_pct": round(max_edge_err_pct, 4),
        "contention_events": contention_events,
    }


def decode_wiegand_26(
    trace: List[Tuple[float, int, int, int, int]],
    end_ns: float,
    pulse_ns: float = 50000.0,
    interval_ns: float = 2000000.0,
    tol_pct: float = 5.0,
) -> Dict[str, Any]:
    """Independent Wiegand-26 (SIA H10301, dual-wire 50 us pulse / 2000 us interval) decoder."""
    # Mutual exclusion check: D0 and D1 must NEVER be simultaneously LOW
    both_low_events = sum(1 for _, ui, _, _, _ in trace if (ui & 0x3) == 0)
    contention_events = sum(1 for _, _, _, _, c in trace if c & 0x3)
    if both_low_events > 0:
        raise ValueError(f"Wiegand-26 mutual-exclusion violation: D0 & D1 both LOW {both_low_events} times")
    if contention_events > 0:
        raise ValueError(f"Wiegand-26 bus contention detected: {contention_events}")

    pulses: List[Tuple[float, float, int]] = []  # (t_fall, width_ns, bit_val)
    for pin, bit_val in ((0, 0), (1, 1)):
        edges = _pin_edges(trace, pin)
        t_fall: Optional[float] = None
        for t_ns, val in edges:
            if val == 0:
                if t_fall is not None:
                    raise ValueError(f"Wiegand-26 overlapping falling edge on D{pin}")
                t_fall = t_ns
            elif val == 1 and t_fall is not None:
                pulses.append((t_fall, t_ns - t_fall, bit_val))
                t_fall = None

    pulses.sort(key=lambda x: x[0])
    if len(pulses) != 26:
        raise ValueError(f"Wiegand-26 bit count mismatch: got {len(pulses)} pulses, expected 26")

    max_pulse_err_pct = 0.0
    max_interval_err_pct = 0.0
    for i, (t_fall, width, _) in enumerate(pulses):
        p_err = abs(width - pulse_ns) / pulse_ns * 100.0
        max_pulse_err_pct = max(max_pulse_err_pct, p_err)
        if p_err > tol_pct:
            raise ValueError(f"Wiegand-26 pulse#{i} width {width/1000:.2f} us err {p_err:.3f}% > {tol_pct}%")
        if i > 0:
            dt = t_fall - pulses[i - 1][0]
            i_err = abs(dt - interval_ns) / interval_ns * 100.0
            max_interval_err_pct = max(max_interval_err_pct, i_err)
            if i_err > tol_pct:
                raise ValueError(
                    f"Wiegand-26 interval#{i} {dt/1000:.2f} us err {i_err:.3f}% > {tol_pct}%"
                )

    bits = [p[2] for p in pulses]
    even_p_got = bits[0]
    even_p_exp = sum(bits[1:13]) & 1
    if even_p_got != even_p_exp:
        raise ValueError(f"Wiegand-26 leading even parity error: got {even_p_got}, expected {even_p_exp}")

    odd_p_got = bits[25]
    odd_p_exp = 1 ^ (sum(bits[13:25]) & 1)
    if odd_p_got != odd_p_exp:
        raise ValueError(f"Wiegand-26 trailing odd parity error: got {odd_p_got}, expected {odd_p_exp}")

    frame26 = 0
    for b in bits:
        frame26 = (frame26 << 1) | b
    facility = (frame26 >> 17) & 0xFF
    card_id = (frame26 >> 1) & 0xFFFF

    return {
        "pulse_count": len(pulses),
        "frame26_hex": f"0x{frame26:07X}",
        "facility_code": facility,
        "card_id": card_id,
        "even_parity_ok": True,
        "odd_parity_ok": True,
        "mutual_exclusion_violations": both_low_events,
        "max_pulse_err_pct": round(max_pulse_err_pct, 4),
        "max_interval_err_pct": round(max_interval_err_pct, 4),
        "contention_events": contention_events,
    }


# =============================================================================
# Cocotb Live RTL Harness (Executed inside `vvp -m vpi` subprocess)
# =============================================================================
if os.environ.get("DRAND_BLIND_IN_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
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

        async def load_compiled(self, proto: CompiledProtocol, start: bool = True) -> None:
            await self.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9))
            await self.write(D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5))

            tdm_cfg, w0, w1 = D.pack_wheel(proto.wheel)
            await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
            await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

            for tid, tb in sorted(proto.threads.items()):
                await self.write(D.code_addr_lo(tid, 0), tb.words_u16)
                pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
                await self.write(
                    D.thr_csr(tid, D.T_PC_CFG),
                    [pc_cfg, tb.div, tb.shift, tb.lanecfg, tb.lanein0, tb.lanein1],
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

    async def reset_dut(dut) -> FastHost:
        # Native 60 MHz clock is driven directly in tb_drand_v02.v (zero Python VPI clock overhead)
        dut.ena.value = 1
        dut.ui_in.value = 1 << CSN
        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 12)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 6)
        return FastHost(dut)

    async def record_pin_trace(dut, stop_flag: List[bool], trace: List[Tuple[float, int, int, int, int]]) -> None:
        """Event-driven full-precision pin monitor capturing EVERY 1-cycle edge, OE change, and contention."""
        def _snap() -> Tuple[float, int, int, int, int]:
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
                Edge(dut.uio_in),
                Edge(dut.uio_out),
                Edge(dut.uio_oe),
                Edge(dut.uio_contention),
                Timer(100, unit="us"),
            )
            cur = _snap()
            if cur[1:] != trace[-1][1:]:
                trace.append(cur)

    async def wait_threads_halted(host: FastHost, dut, max_chunks: int, chunk_clks: int) -> bool:
        for _ in range(max_chunks):
            await ClockCycles(dut.clk, chunk_clks)
            gctrl = await host.read(D.csr_addr(D.G_CTRL))
            if (gctrl & 0xF) == 0:
                return True
        return False

    def _save_out(payload: Dict[str, Any]) -> None:
        out_path = Path(os.environ["DRAND_BLIND_OUT_JSON"])
        out_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

    @cocotb.test()
    async def test_rtl_iso7816_t0(dut):
        """Live RTL: ISO 7816-3 Smartcard T=0 (9600 bps, open-drain 8E2 ATR + DMA0) + Negative Parity Check."""
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "iso7816_t0.bproto"))
        atr_bytes = [0x3B, 0x90, 0x11, 0x00]
        atr_words = [iso7816_pack_char(b) for b in atr_bytes]

        # Pre-load 4-byte ATR into BE SRAM #3 @ 0x000 for DMA0
        await host.write(D.BE_SRAM_BASE + 0x000, atr_words)

        trace: List[Tuple[float, int, int, int, int]] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.load_compiled(proto, start=True)

        halted = await wait_threads_halted(host, dut, max_chunks=80, chunk_clks=5000)
        await ClockCycles(dut.clk, 1000)
        end_ns = float(get_sim_time("ns"))
        stop[0] = True
        mon.kill()

        assert halted, "ISO 7816-3 thread did not halt in time"
        dma_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        assert (dma_st & 0x4000) and (dma_st & 0x3FF) == 4, f"DMA0 incomplete: 0x{dma_st:04X}"

        dec = decode_iso7816_t0(trace, end_ns, expected_count=len(atr_bytes))
        assert dec["decoded_bytes"] == atr_bytes, f"ATR mismatch: {dec['decoded_bytes']} != {atr_bytes}"

        # NEGATIVE CHECK 1: Inject corrupted parity bit on byte#2 live on RTL -> oracle MUST reject!
        bad_words = list(atr_words)
        bad_words[2] = iso7816_pack_char(atr_bytes[2], invert_parity=True)
        await host.write(D.BE_SRAM_BASE + 0x000, bad_words)

        neg_trace: List[Tuple[float, int, int, int, int]] = []
        neg_stop = [False]
        neg_mon = cocotb.start_soon(record_pin_trace(dut, neg_stop, neg_trace))
        await host.load_compiled(proto, start=True)
        neg_halted = await wait_threads_halted(host, dut, max_chunks=80, chunk_clks=5000)
        await ClockCycles(dut.clk, 1000)
        neg_end_ns = float(get_sim_time("ns"))
        neg_stop[0] = True
        neg_mon.kill()
        assert neg_halted

        neg_rejected = False
        neg_reason = ""
        try:
            decode_iso7816_t0(neg_trace, neg_end_ns, expected_count=len(atr_bytes))
        except ValueError as exc:
            neg_rejected = True
            neg_reason = str(exc)
        assert neg_rejected and "parity error" in neg_reason.lower(), (
            f"Negative parity check failed to reject corrupted frame: {neg_reason}"
        )

        _save_out(
            {
                "protocol": "iso7816_t0",
                "rtl_pass": True,
                "expected_atr": [f"0x{b:02X}" for b in atr_bytes],
                "dma0_stat": f"0x{dma_st:04X}",
                "oracle": dec,
                "negative_check": {
                    "name": "iso7816_corrupted_even_parity_live_rtl",
                    "rejected": neg_rejected,
                    "reason": neg_reason,
                },
            }
        )

    @cocotb.test()
    async def test_rtl_dali_iec62386(dut):
        """Live RTL: DALI Lighting Bus (IEC 62386-101, 1200 bps Manchester + 2 Stop Bits)."""
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "dali_iec62386.bproto"))
        # Forward frame: Broadcast Direct Arc Power (0xFE) to level 200 (0xC8) -> 0xFEC8
        expected_word = 0xFEC8

        trace: List[Tuple[float, int, int, int, int]] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.load_compiled(proto, start=True)
        await host.write(D.thr_csr(0, D.T_TXDATA), expected_word)

        halted = await wait_threads_halted(host, dut, max_chunks=120, chunk_clks=10000)
        await ClockCycles(dut.clk, 2000)
        end_ns = float(get_sim_time("ns"))
        stop[0] = True
        mon.kill()

        assert halted, "DALI thread did not halt in time"
        dec = decode_dali_iec62386(trace, end_ns)
        assert dec["decoded_word16"] == expected_word, (
            f"DALI frame mismatch: 0x{dec['decoded_word16']:04X} != 0x{expected_word:04X}"
        )
        _save_out(
            {
                "protocol": "dali_iec62386",
                "rtl_pass": True,
                "expected_word16": f"0x{expected_word:04X}",
                "oracle": dec,
            }
        )

    @cocotb.test()
    async def test_rtl_unio_microchip(dut):
        """Live RTL: Microchip UNI/O (DS22067, 50 kbps Manchester + Hi-Z SAK slave responder + Dual DMA)."""
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "unio_microchip.bproto"))

        # Frame 0: Start Header 0x55 + MAK=1 (slave does NOT SAK -> bus stays high 0b11)
        # Frame 1: Device Address 0xA0 + MAK=1 (slave drives Manchester '1' SAK -> 0b01)
        # Frame 2: Command 0x05 (RDSR) + NoMAK=0 (slave drives Manchester '1' SAK -> 0b01)
        tx_spec = [(0x55, 1), (0xA0, 1), (0x05, 0)]
        tx_words = [unio_pack_tx_word(b, m) for b, m in tx_spec]

        await host.write(D.BE_SRAM_BASE + 0x000, tx_words)
        await host.write(D.BE_SRAM_BASE + 0x010, [0xDEAD, 0xDEAD, 0xDEAD])

        # Independent external UNI/O slave responder coroutine (open-drain pull-low during SAK!)
        slave_sak_driven: List[int] = []

        async def unio_slave_responder():
            # Wait for THDR falling edge (1 -> 0) then rising edge (0 -> 1)
            while (int(dut.uio_in.value) & 1) == 1:
                await Edge(dut.uio_in)
            while (int(dut.uio_in.value) & 1) == 0:
                await Edge(dut.uio_in)
            t_frame_start = float(get_sim_time("ns"))
            half_ns = 10000
            for f_idx in range(3):
                # SAK window begins at 9 bits = 180 us from frame start
                t_sak = t_frame_start + (f_idx * 20 + 18) * half_ns
                wait_ns = int(round(t_sak - float(get_sim_time("ns"))))
                if wait_ns > 0:
                    await Timer(wait_ns, unit="ns")
                if f_idx >= 1:
                    # Frame 1 (Device Addr) & Frame 2 (Cmd): drive Manchester '1' SAK (10 us LOW, 10 us HIGH)
                    dut.uio_ext_low.value = 1
                    await Timer(half_ns, unit="ns")
                    dut.uio_ext_low.value = 0
                    slave_sak_driven.append(f_idx)
                    await Timer(half_ns, unit="ns")
                else:
                    # Frame 0 (Start Header 0x55): NoSAK per DS22067
                    await Timer(2 * half_ns, unit="ns")

        trace: List[Tuple[float, int, int, int, int]] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        slave = cocotb.start_soon(unio_slave_responder())
        await host.load_compiled(proto, start=True)

        halted = await wait_threads_halted(host, dut, max_chunks=40, chunk_clks=2000)
        await ClockCycles(dut.clk, 1000)
        end_ns = float(get_sim_time("ns"))
        stop[0] = True
        mon.kill()
        slave.kill()
        dut.uio_ext_low.value = 0

        assert halted, "UNI/O master thread did not halt in time"
        d0_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        d1_st = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
        assert (d0_st & 0x4000) and (d0_st & 0x3FF) == 3, f"TX DMA0 incomplete: 0x{d0_st:04X}"
        assert (d1_st & 0x4000) and (d1_st & 0x3FF) == 3, f"RX DMA1 incomplete: 0x{d1_st:04X}"

        rx_saks = await host.read(D.BE_SRAM_BASE + 0x010, 3)
        rx_sak_codes = [w & 0x3 for w in rx_saks]
        assert rx_sak_codes == [0b11, 0b01, 0b01], (
            f"UNI/O chip RX SAK capture mismatch: {rx_sak_codes} != [3 (NoSAK), 1 (SAK), 1 (SAK)]"
        )

        dec = decode_unio_microchip(trace, end_ns, expected_frames=3)
        got_pairs = [(f["byte"], f["mak"]) for f in dec["frames"]]
        assert got_pairs == tx_spec, f"UNI/O wire frame mismatch: {got_pairs} != {tx_spec}"
        assert [f["sak_code"] for f in dec["frames"]] == [0b11, 0b01, 0b01]

        _save_out(
            {
                "protocol": "unio_microchip",
                "rtl_pass": True,
                "expected_frames": [{"byte": f"0x{b:02X}", "mak": m} for b, m in tx_spec],
                "chip_rx_sak_codes": rx_sak_codes,
                "dma0_stat": f"0x{d0_st:04X}",
                "dma1_stat": f"0x{d1_st:04X}",
                "oracle": dec,
            }
        )

    @cocotb.test()
    async def test_rtl_lin_2_1(dut):
        """Live RTL: LIN 2.1 (ISO 17987, 19.2 kbps Sync Break + PID + Data + Enhanced Checksum + DMA0) + Negative Checksum Check."""
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "lin_2_1.bproto"))

        frame_id = 0x1A
        pid = lin21_pid(frame_id)
        data_bytes = [0x12, 0x34, 0x56, 0x78]
        checksum = lin21_enhanced_checksum(pid, data_bytes)
        lin_frame = [0x55, pid, *data_bytes, checksum]

        await host.write(D.BE_SRAM_BASE + 0x000, lin_frame)

        trace: List[Tuple[float, int, int, int, int]] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.load_compiled(proto, start=True)

        halted = await wait_threads_halted(host, dut, max_chunks=80, chunk_clks=5000)
        await ClockCycles(dut.clk, 1000)
        end_ns = float(get_sim_time("ns"))
        stop[0] = True
        mon.kill()

        assert halted, "LIN 2.1 thread did not halt in time"
        dma_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        assert (dma_st & 0x4000) and (dma_st & 0x3FF) == 7, f"LIN DMA0 incomplete: 0x{dma_st:04X}"

        dec = decode_lin_2_1(trace, end_ns, expected_bytes=7)
        assert dec["frame_id"] == frame_id and dec["data_bytes"] == data_bytes

        # NEGATIVE CHECK 2: Corrupt Enhanced Checksum byte live on RTL -> oracle MUST reject!
        bad_frame = list(lin_frame)
        bad_frame[-1] ^= 0x01
        await host.write(D.BE_SRAM_BASE + 0x000, bad_frame)

        neg_trace: List[Tuple[float, int, int, int, int]] = []
        neg_stop = [False]
        neg_mon = cocotb.start_soon(record_pin_trace(dut, neg_stop, neg_trace))
        await host.load_compiled(proto, start=True)
        neg_halted = await wait_threads_halted(host, dut, max_chunks=80, chunk_clks=5000)
        await ClockCycles(dut.clk, 1000)
        neg_end_ns = float(get_sim_time("ns"))
        neg_stop[0] = True
        neg_mon.kill()
        assert neg_halted

        neg_rejected = False
        neg_reason = ""
        try:
            decode_lin_2_1(neg_trace, neg_end_ns, expected_bytes=7)
        except ValueError as exc:
            neg_rejected = True
            neg_reason = str(exc)
        assert neg_rejected and "checksum mismatch" in neg_reason.lower(), (
            f"Negative LIN checksum check failed to reject corrupted frame: {neg_reason}"
        )

        _save_out(
            {
                "protocol": "lin_2_1",
                "rtl_pass": True,
                "expected_frame": [f"0x{b:02X}" for b in lin_frame],
                "dma0_stat": f"0x{dma_st:04X}",
                "oracle": dec,
                "negative_check": {
                    "name": "lin21_corrupted_enhanced_checksum_live_rtl",
                    "rejected": neg_rejected,
                    "reason": neg_reason,
                },
            }
        )

    @cocotb.test()
    async def test_rtl_wiegand_26(dut):
        """Live RTL: Wiegand-26 (SIA H10301, dual-wire 50 us / 2000 us lockstep threads + Dual DMA)."""
        host = await reset_dut(dut)
        proto = compile_file(str(PROGRAMS_DIR / "wiegand_26.bproto"))

        facility = 0x5A  # 90
        card_id = 0x3C95  # 15509
        frame26, words13 = wiegand26_pack(facility, card_id)

        # Both DMA0 (T0) and DMA1 (T1) stream the exact same 2 x 13-bit payload from SRAM #3 @ 0x000
        await host.write(D.BE_SRAM_BASE + 0x000, words13)

        trace: List[Tuple[float, int, int, int, int]] = []
        stop = [False]
        mon = cocotb.start_soon(record_pin_trace(dut, stop, trace))
        await host.load_compiled(proto, start=True)

        # 26 bits * 2000 us = 52 ms = 3,120,000 clocks; poll in 100k-clock chunks
        halted = await wait_threads_halted(host, dut, max_chunks=40, chunk_clks=100000)
        await ClockCycles(dut.clk, 2000)
        end_ns = float(get_sim_time("ns"))
        stop[0] = True
        mon.kill()

        assert halted, "Wiegand-26 threads did not halt in time"
        d0_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        d1_st = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
        assert (d0_st & 0x4000) and (d0_st & 0x3FF) == 2, f"DMA0 incomplete: 0x{d0_st:04X}"
        assert (d1_st & 0x4000) and (d1_st & 0x3FF) == 2, f"DMA1 incomplete: 0x{d1_st:04X}"

        dec = decode_wiegand_26(trace, end_ns)
        assert dec["facility_code"] == facility and dec["card_id"] == card_id, (
            f"Wiegand-26 mismatch: ({dec['facility_code']}, {dec['card_id']}) != ({facility}, {card_id})"
        )
        _save_out(
            {
                "protocol": "wiegand_26",
                "rtl_pass": True,
                "expected_frame26": f"0x{frame26:07X}",
                "expected_facility": facility,
                "expected_card_id": card_id,
                "dma0_stat": f"0x{d0_st:04X}",
                "dma1_stat": f"0x{d1_st:04X}",
                "oracle": dec,
            }
        )


# =============================================================================
# Standalone & Pytest Driver (Compiles Frozen v0.3.3 RTL via `iverilog`)
# =============================================================================
def _compile_full_chip_vvp(build_dir: Path) -> Path:
    build_dir.mkdir(parents=True, exist_ok=True)
    vvp_path = build_dir / "sim_tb_drand_v02.vvp"
    sram_dir = _REPO_ROOT / "test" / "sram_model"
    v01_src = _REPO_ROOT / "src"
    v02_rtl = _V02_DIR / "rtl"
    tb_v = PACK_DIR / "tb_drand_v02.v"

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
        "iverilog",
        "-g2005",
        "-DFUNCTIONAL",
        "-DSIM",
        f"-I{v02_rtl}",
        "-s",
        "tb_drand_v02",
        "-o",
        str(vvp_path),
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
    env["DRAND_BLIND_IN_COCOTB"] = "1"
    env["DRAND_BLIND_OUT_JSON"] = str(out_json)
    env["PYGPI_PYTHON_BIN"] = pybin
    env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
    env["COCOTB_TEST_MODULES"] = "test_drand_blind"
    env["COCOTB_TEST_FILTER"] = f"{cocotb_test_name}$"
    env["COCOTB_TOPLEVEL"] = "tb_drand_v02"
    env["COCOTB_RESULTS_FILE"] = str(work_dir / "results.xml")
    env["COCOTB_LOG_LEVEL"] = "WARNING"
    env["PYTHONPATH"] = f"{PACK_DIR}:{_VERIF_DIR}:{_REPO_ROOT}:{_SW_DIR}:{env.get('PYTHONPATH', '')}"

    rp = subprocess.run(
        ["vvp", "-m", vpi_entry, str(vvp_path)],
        cwd=work_dir,
        env=env,
        capture_output=True,
        text=True,
        timeout=600,
    )
    elapsed = time.monotonic() - t0
    if rp.returncode != 0 or not out_json.exists():
        raise RuntimeError(
            f"Live RTL test {cocotb_test_name} FAILED (rc={rp.returncode}, {elapsed:.2f}s):\n"
            f"STDOUT:\n{rp.stdout[-2000:]}\nSTDERR:\n{rp.stderr[-2000:]}"
        )
    return elapsed, json.loads(out_json.read_text(encoding="utf-8"))


def verify_draw_receipt_integrity() -> Dict[str, Any]:
    receipt = json.loads(RECEIPT_PATH.read_text(encoding="utf-8"))
    catalog = json.loads(CATALOG_PATH.read_text(encoding="utf-8"))
    disk_sha = sha256_file(CATALOG_PATH)
    assert disk_sha == receipt["catalog_sha256"], "catalog.json SHA-256 pre-commitment mismatch!"
    seed_hex, drawn_indices, _ = deterministic_sample_indices(
        disk_sha,
        receipt["drand"]["randomness"],
        len(catalog["protocols"]),
        receipt["sampling"]["draw_count"],
    )
    assert seed_hex == receipt["sampling"]["seed_sha256"]
    assert drawn_indices == receipt["sampling"]["drawn_indices"]
    return receipt


def run_compiler_negative_checks() -> List[Dict[str, Any]]:
    """Verify unmodified compiler statically rejects electrical safety & timing violations."""
    checks: List[Dict[str, Any]] = []

    # 1. Open-drain electrical safety rejection (push-pull drive=1 on open_drain pin)
    bad_od = """
    protocol BAD_OD {
        clock 60 MHz;
        bitrate 9600 bps;
        pins { io: uio[0] open_drain; }
        thread t0 [mode=tx, bits=8, order=lsb] {
            drive io=1;
            halt;
        }
    }
    """
    od_err = None
    try:
        compile_protocol(bad_od, filename="bad_od.bproto")
    except PinSafetyError as e:
        od_err = str(e)
    assert od_err is not None, "Compiler failed to reject push-pull drive=1 on open_drain pin!"
    checks.append(
        {
            "name": "compiler_open_drain_push_pull_rejection",
            "rejected": True,
            "error_type": "PinSafetyError",
            "reason": od_err.splitlines()[0],
        }
    )

    # 2. Dual-Bound static timing overshoot rejection (Wiegand-26 2050 us > 2000 us budget)
    bad_timing = """
    protocol BAD_WIEGAND_TIMING {
        clock 60 MHz;
        bitrate 500 bps;
        pins { d0: uio[0] push_pull init=1; }
        thread t0 [mode=tx, bits=13, order=msb, autopull, step_rate=20 kHz] {
            drive d0=1; wait_tx; pull;
            do {
                at_rate bitrate {
                    shift_out d0;
                    pulse d0=1 for 1950 us;
                }
            } while tsr_has;
            halt;
        }
    }
    """
    tim_err = None
    try:
        compile_protocol(bad_timing, filename="bad_timing.bproto")
    except TimingError as e:
        tim_err = str(e)
    assert tim_err is not None, "Compiler failed to reject +50 us at_rate overshoot!"
    checks.append(
        {
            "name": "compiler_dual_bound_timing_overshoot_rejection",
            "rejected": True,
            "error_type": "TimingError",
            "reason": tim_err.splitlines()[0],
        }
    )
    return checks


def run_full_suite() -> Dict[str, Any]:
    t_all = time.monotonic()
    receipt = verify_draw_receipt_integrity()
    drawn_ids = [p["id"] for p in receipt["drawn_protocols"]]

    # Step 1: Compile + Dual-Bound Timing + RTC Admission for all 5 drawn protocols
    compile_results: Dict[str, Dict[str, Any]] = {}
    for pid in drawn_ids:
        bproto_path = PROGRAMS_DIR / f"{pid}.bproto"
        assert bproto_path.exists(), f"Missing .bproto program: {bproto_path}"
        comp = compile_file(str(bproto_path))
        rtc = analyze_compiled_protocol(comp)
        max_skew_pct = max((abs(tr.error_pct) for tr in comp.timing_reports), default=0.0)
        dual_bound_ok = all(tr.two_sided_ok and tr.status == "PASS" for tr in comp.timing_reports)
        compile_results[pid] = {
            "source_file": f"programs/{pid}.bproto",
            "source_sha256": sha256_file(bproto_path),
            "compile_pass": True,
            "dual_bound_ok": dual_bound_ok,
            "wheel": list(comp.wheel),
            "threads": len(comp.threads),
            "vliw_words": sum(tb.insn_count for tb in comp.threads.values()),
            "ext_csr_count": len(comp.ext_csr_writes),
            "dma_channels": len(comp.dmas),
            "timing_regions": len(comp.timing_reports),
            "max_timing_skew_pct": round(max_skew_pct, 4),
            "rtc_admitted": bool(rtc.admitted),
            "rtc_max_b_max": int(rtc.max_b_max),
            "rtc_max_d_max_clks": rtc.max_d_max_clks,
            "rtc_violations": list(rtc.violations),
        }
        assert dual_bound_ok, f"Dual-Bound timing verification failed for {pid}"
        assert rtc.admitted, f"RTC admission failed for {pid}: {rtc.violations}"

    # Step 2: Compiler static negative checks
    compiler_neg = run_compiler_negative_checks()

    # Step 3: Live RTL simulation of all 5 drawn protocols (plus 2 live RTL negative checks)
    if SIM_TMP_DIR.exists():
        shutil.rmtree(SIM_TMP_DIR)
    vvp_path = _compile_full_chip_vvp(SIM_TMP_DIR)

    rtl_results: Dict[str, Dict[str, Any]] = {}
    live_neg: List[Dict[str, Any]] = []
    with ThreadPoolExecutor(max_workers=len(drawn_ids)) as pool:
        futs = {
            pid: pool.submit(_run_cocotb_case, vvp_path, f"test_rtl_{pid}", SIM_TMP_DIR / pid)
            for pid in drawn_ids
        }
        for pid in drawn_ids:
            elapsed, data = futs[pid].result()
            data["sim_elapsed_s"] = round(elapsed, 2)
            if "negative_check" in data:
                live_neg.append(data["negative_check"])
            rtl_results[pid] = data

    all_passed = (
        all(v["compile_pass"] and v["rtc_admitted"] for v in compile_results.values())
        and all(v["rtl_pass"] for v in rtl_results.values())
        and all(c["rejected"] for c in compiler_neg + live_neg)
    )

    summary = {
        "schema_version": "1.0",
        "all_passed": all_passed,
        "drawn_count": len(drawn_ids),
        "compiled_pass_count": sum(1 for v in compile_results.values() if v["compile_pass"]),
        "rtc_admitted_count": sum(1 for v in compile_results.values() if v["rtc_admitted"]),
        "rtl_pass_count": sum(1 for v in rtl_results.values() if v["rtl_pass"]),
        "negative_checks_passed": sum(1 for c in (compiler_neg + live_neg) if c["rejected"]),
        "negative_checks_total": len(compiler_neg) + len(live_neg),
        "total_elapsed_s": round(time.monotonic() - t_all, 2),
        "drand_commitment": {
            "catalog_sha256": receipt["catalog_sha256"],
            "round": receipt["drand"]["round"],
            "randomness": receipt["drand"]["randomness"],
            "signature": receipt["drand"]["signature"],
            "verify_curl": receipt["drand"]["verify_curl"],
            "seed_sha256": receipt["sampling"]["seed_sha256"],
            "drawn_protocols": drawn_ids,
        },
        "protocols": {
            pid: {
                "compile": compile_results[pid],
                "rtl": rtl_results[pid],
            }
            for pid in drawn_ids
        },
        "negative_checks": compiler_neg + live_neg,
    }
    RESULTS_PATH.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


# =============================================================================
# Pytest Entry Points (Cleanly Skipped Inside Cocotb Subprocess)
# =============================================================================
if os.environ.get("DRAND_BLIND_IN_COCOTB") != "1":
    _CACHED_VVP: Optional[Path] = None

    def _get_vvp() -> Path:
        global _CACHED_VVP
        if _CACHED_VVP is None or not _CACHED_VVP.exists():
            _CACHED_VVP = _compile_full_chip_vvp(SIM_TMP_DIR)
        return _CACHED_VVP

    def test_00_drand_draw_receipt_integrity():
        receipt = verify_draw_receipt_integrity()
        assert len(receipt["drawn_protocols"]) == 5

    def test_01_compile_dual_bound_and_rtc_all_five():
        receipt = verify_draw_receipt_integrity()
        for p in receipt["drawn_protocols"]:
            pid = p["id"]
            comp = compile_file(str(PROGRAMS_DIR / f"{pid}.bproto"))
            rtc = analyze_compiled_protocol(comp)
            assert rtc.admitted, f"{pid} RTC rejected: {rtc.violations}"

    def test_02_compiler_negative_checks():
        checks = run_compiler_negative_checks()
        assert len(checks) == 2 and all(c["rejected"] for c in checks)

    def test_03_live_rtl_iso7816_t0():
        _, data = _run_cocotb_case(_get_vvp(), "test_rtl_iso7816_t0", SIM_TMP_DIR / "pytest_iso7816")
        assert data["rtl_pass"] and data["negative_check"]["rejected"]

    def test_04_live_rtl_dali_iec62386():
        _, data = _run_cocotb_case(_get_vvp(), "test_rtl_dali_iec62386", SIM_TMP_DIR / "pytest_dali")
        assert data["rtl_pass"]

    def test_05_live_rtl_unio_microchip():
        _, data = _run_cocotb_case(_get_vvp(), "test_rtl_unio_microchip", SIM_TMP_DIR / "pytest_unio")
        assert data["rtl_pass"]

    def test_06_live_rtl_lin_2_1():
        _, data = _run_cocotb_case(_get_vvp(), "test_rtl_lin_2_1", SIM_TMP_DIR / "pytest_lin")
        assert data["rtl_pass"] and data["negative_check"]["rejected"]

    def test_07_live_rtl_wiegand_26():
        _, data = _run_cocotb_case(_get_vvp(), "test_rtl_wiegand_26", SIM_TMP_DIR / "pytest_wiegand")
        assert data["rtl_pass"]


def main() -> int:
    summary = run_full_suite()
    print("=" * 76)
    print(f"DRAND BLIND REAL-WORLD PROTOCOL PACK — ROUND {summary['drand_commitment']['round']}")
    print(f"Verify: {summary['drand_commitment']['verify_curl']}")
    print("=" * 76)
    for pid in summary["drand_commitment"]["drawn_protocols"]:
        c = summary["protocols"][pid]["compile"]
        r = summary["protocols"][pid]["rtl"]
        print(
            f"  [PASS] {pid:16s} | {c['vliw_words']:2d} VLIW words | "
            f"skew={c['max_timing_skew_pct']:6.4f}% | RTC={c['rtc_admitted']} | "
            f"RTL={r['rtl_pass']} ({r['sim_elapsed_s']:.2f}s)"
        )
    print("-" * 76)
    print(
        f"Negative Checks: {summary['negative_checks_passed']}/{summary['negative_checks_total']} REJECTED AS EXPECTED"
    )
    for nc in summary["negative_checks"]:
        print(f"  [NEG PASS] {nc['name']}: {nc['reason']}")
    print("=" * 76)
    print(f"ALL PASSED: {summary['all_passed']} (total {summary['total_elapsed_s']:.2f}s)")
    print(f"Results written to: {RESULTS_PATH}")
    return 0 if summary["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
