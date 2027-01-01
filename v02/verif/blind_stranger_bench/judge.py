#!/usr/bin/env python3
"""Independent Reference Peer & Strict Judge Harness for BRAAVOS v0.4.1 Blind Benchmark.

Compiles `.bproto` submissions with the unmodified `v02.compiler`, verifies whole-chip
RTC admission, and simulates all 18 unseen protocols (6 TX-only, 6 RX-only, 6 stateful
bidirectional request-reply) against live `v0.4.1` RTL (`src/braavos_v02_*.v` +
behavioral IHP 512x16 SRAM macros) via `iverilog` + `vvp` + `cocotb`.

Strictly tracks and separates:
  - compiler refusals (ParseError, SemanticError, TimingError, PinSafetyError, ResourceError)
  - live RTL pass/fail
  - silent wrong accepts (target: 0)
  - code size (VLIW words) and achieved vs requested rate
  - open-drain safety violations and bus contention cycles
  - exact frozen `specs.json` and `.bproto` SHA-256 digests
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

BENCH_DIR = Path(__file__).resolve().parent
SPECS_PATH = BENCH_DIR / "specs.json"
SPECS_SHA_PATH = BENCH_DIR / "specs.sha256"
TB_PATH = BENCH_DIR / "tb_blind_stranger.v"

_VERIF_DIR = BENCH_DIR.parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
for _p in (str(BENCH_DIR), str(_VERIF_DIR), str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    CompilerError,
    ParseError,
    PinSafetyError,
    ResourceError,
    SemanticError,
    TimingError,
    compile_file,
)
from v02.compiler.rtc_admission import HostSpiTrafficProfile, analyze_compiled_protocol  # noqa: E402

SYS_CLK_HZ = 60_000_000
CLK_NS = 16.668  # matches tb_blind_stranger.v `always #8.334 clk = ~clk;`
SCK, CSN, MOSI = 7, 6, 5
MISO = 7
SIM_BUILD_DIR = Path("/tmp/braavos_v041_blind_stranger_sim")


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_frozen_specs() -> Tuple[Dict[str, Any], str]:
    specs = json.loads(SPECS_PATH.read_text(encoding="utf-8"))
    actual_sha = sha256_file(SPECS_PATH)
    if SPECS_SHA_PATH.exists():
        expected_sha = SPECS_SHA_PATH.read_text(encoding="utf-8").strip().split()[0]
        if actual_sha != expected_sha:
            raise RuntimeError(
                f"specs.json SHA-256 mismatch! expected={expected_sha} actual={actual_sha}"
            )
    return specs, actual_sha


# =============================================================================
# Independent Protocol Encoding / Decoding Helpers (Zero Compiler Sharing)
# =============================================================================
def pack_7o2_byte(data7: int) -> int:
    d = data7 & 0x7F
    odd_p = 0 if (bin(d).count("1") & 1) == 1 else 1
    return d | (odd_p << 7)


def pack_8e1_word9(data8: int, flip_parity: bool = False) -> int:
    d = data8 & 0xFF
    p = bin(d).count("1") & 1  # even parity
    if flip_parity:
        p ^= 1
    return d | (p << 8)


def nrzi_space_encode_bytes(data_bytes: Sequence[int], start_level: int = 0) -> List[int]:
    """Pre-encode LSB-first bytes into NRZI-Space wire levels (0=toggle, 1=hold)."""
    cur = start_level & 1
    out: List[int] = []
    for b in data_bytes:
        w = 0
        for i in range(8):
            bit = (b >> i) & 1
            if bit == 0:
                cur ^= 1
            w |= cur << i
        out.append(w)
    return out


def _sample_trace(trace: List[Tuple[float, int, int, int, int]], t_ns: float, pin: int, field: int = 1) -> int:
    """Sample trace field (1=uio_in, 2=uo_out, 3=uio_out, 4=uio_oe) at timestamp t_ns."""
    lo, hi = 0, len(trace) - 1
    if t_ns <= trace[0][0]:
        return (trace[0][field] >> pin) & 1
    if t_ns >= trace[hi][0]:
        return (trace[hi][field] >> pin) & 1
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if trace[mid][0] <= t_ns:
            lo = mid
        else:
            hi = mid - 1
    return (trace[lo][field] >> pin) & 1


def _pin_edges(trace: List[Tuple[float, int, int, int, int]], pin: int, field: int = 1) -> List[Tuple[float, int]]:
    edges: List[Tuple[float, int]] = []
    prev = (trace[0][field] >> pin) & 1
    for ev in trace[1:]:
        cur = (ev[field] >> pin) & 1
        if cur != prev:
            edges.append((ev[0], cur))
            prev = cur
    return edges


def _quiet_in_window(
    edges: List[Tuple[float, int]], t_start: float, t_end: float, expected_val: int, trace, pin: int, field: int = 1
) -> bool:
    if _sample_trace(trace, t_start, pin, field) != expected_val:
        return False
    for t_ns, _ in edges:
        if t_start < t_ns < t_end:
            return False
    return True


# =============================================================================
# Independent TX Waveform Decoders (TX01..TX06)
# =============================================================================
def decode_TX01_uart_7o2_500k(
    trace: List[Tuple[float, int, int, int, int]],
    end_ns: float,
    expected_data7: List[int],
    bit_ns: float = 2000.0,
    tol_pct: float = 2.0,
) -> Dict[str, Any]:
    edges = _pin_edges(trace, 0, field=1)
    if _sample_trace(trace, trace[0][0], 0, field=1) != 1:
        raise ValueError("TX01 idle line not HIGH at start")

    decoded: List[int] = []
    measured_bit_ns: List[float] = []
    idx = 0
    t_cursor = trace[0][0]

    while idx < len(edges):
        t_edge, val = edges[idx]
        if t_edge < t_cursor - 1e-6 or val != 0:
            idx += 1
            continue
        t_start = t_edge
        # Verify start bit center is 0
        if _sample_trace(trace, t_start + 0.5 * bit_ns, 0, field=1) != 0:
            raise ValueError(f"TX01 spurious start glitch at {t_start:.1f} ns")
        word8 = 0
        for bi in range(8):
            b = _sample_trace(trace, t_start + (1.5 + bi) * bit_ns, 0, field=1)
            word8 |= b << bi
        # Check odd parity across 8 bits
        if (bin(word8).count("1") & 1) != 1:
            raise ValueError(f"TX01 odd parity error on char#{len(decoded)} raw=0x{word8:02x}")
        # Check 2 full stop bits (HIGH at +9.5T and +10.5T, no falling edge before +10.9T)
        if _sample_trace(trace, t_start + 9.5 * bit_ns, 0, field=1) != 1:
            raise ValueError(f"TX01 stop bit 1 LOW on char#{len(decoded)}")
        if _sample_trace(trace, t_start + 10.5 * bit_ns, 0, field=1) != 1:
            raise ValueError(f"TX01 stop bit 2 LOW on char#{len(decoded)}")
        for te, tv in edges:
            if t_start + 9.15 * bit_ns < te < t_start + 10.85 * bit_ns:
                raise ValueError(f"TX01 premature edge during 2-stop window at {te - t_start:.1f} ns")
        # Measure actual bit time from internal transitions of this character
        char_edges = [te for te, _ in edges if t_start < te < t_start + 9.5 * bit_ns]
        for te in char_edges:
            dt = te - t_start
            n_bits = max(1, round(dt / bit_ns))
            measured_bit_ns.append(dt / n_bits)
        decoded.append(word8 & 0x7F)
        t_cursor = t_start + 10.85 * bit_ns
        idx += 1

    if decoded != expected_data7:
        raise ValueError(f"TX01 payload mismatch: got {[hex(x) for x in decoded]}, expected {[hex(x) for x in expected_data7]}")
    if not measured_bit_ns:
        raise ValueError("TX01 no internal transitions to measure bit rate")
    avg_bit_ns = sum(measured_bit_ns) / len(measured_bit_ns)
    err_pct = abs(avg_bit_ns - bit_ns) / bit_ns * 100.0
    if err_pct > tol_pct:
        raise ValueError(f"TX01 rate error {err_pct:.3f}% > {tol_pct}% (avg_bit={avg_bit_ns:.2f} ns)")
    # Quiet window >= 10 us after last character
    last_quiet_start = t_cursor
    if end_ns - last_quiet_start < 10000.0:
        raise ValueError("TX01 capture too short for 10 us quiet check")
    if not _quiet_in_window(edges, last_quiet_start, last_quiet_start + 10000.0, 1, trace, 0, field=1):
        raise ValueError("TX01 post-burst quiet window violated (spurious edge within 10 us)")

    return {
        "decoded": decoded,
        "achieved_rate_bps": round(1e9 / avg_bit_ns, 2),
        "rate_error_pct": round(err_pct, 4),
    }


def decode_TX02_spi_mode3_burst(
    trace: List[Tuple[float, int, int, int, int]],
    end_ns: float,
    expected_bytes: List[int],
    bit_ns: float = 1e9 / 1_500_000.0,
    tol_pct: float = 3.0,
) -> Dict[str, Any]:
    sclk_edges = _pin_edges(trace, 0, field=1)
    cs_edges = _pin_edges(trace, 2, field=1)

    cs_falls = [t for t, v in cs_edges if v == 0]
    cs_rises = [t for t, v in cs_edges if v == 1]
    if len(cs_falls) != 1 or len(cs_rises) != 1 or cs_rises[0] <= cs_falls[0]:
        raise ValueError(f"TX02 expected single cs_n pulse, got falls={len(cs_falls)} rises={len(cs_rises)}")
    t_cs_fall, t_cs_rise = cs_falls[0], cs_rises[0]

    # Zero sclk edges while cs_n == 1
    for t_ns, _ in sclk_edges:
        if t_ns < t_cs_fall or t_ns > t_cs_rise:
            raise ValueError(f"TX02 sclk edge at {t_ns:.1f} ns while cs_n=1")

    sclk_falls = [t for t, v in sclk_edges if v == 0]
    sclk_rises = [t for t, v in sclk_edges if v == 1]
    if not sclk_falls or not sclk_rises:
        raise ValueError("TX02 no sclk edges detected")
    if sclk_falls[0] > sclk_rises[0]:
        raise ValueError("TX02 SPI Mode 3 must start with falling sclk edge from CPOL=1")

    setup_ns = sclk_falls[0] - t_cs_fall
    if setup_ns < 395.0:
        raise ValueError(f"TX02 CS setup guard too short: {setup_ns:.1f} ns < 400 ns")
    hold_ns = t_cs_rise - sclk_rises[-1]
    if hold_ns < 395.0:
        raise ValueError(f"TX02 CS hold guard too short: {hold_ns:.1f} ns < 400 ns")

    exp_bits = len(expected_bytes) * 8
    if len(sclk_rises) != exp_bits:
        raise ValueError(f"TX02 clock count mismatch: got {len(sclk_rises)} rising edges, expected {exp_bits}")

    bits = [_sample_trace(trace, t_r, 1, field=1) for t_r in sclk_rises]
    decoded: List[int] = []
    for bi in range(len(expected_bytes)):
        val = 0
        for j in range(8):
            val = (val << 1) | bits[bi * 8 + j]
        decoded.append(val)
    if decoded != expected_bytes:
        raise ValueError(f"TX02 payload mismatch: got {[hex(x) for x in decoded]}, expected {[hex(x) for x in expected_bytes]}")

    periods = [sclk_rises[i] - sclk_rises[i - 1] for i in range(1, len(sclk_rises))]
    avg_period = sum(periods) / len(periods)
    err_pct = abs(avg_period - bit_ns) / bit_ns * 100.0
    if err_pct > tol_pct:
        raise ValueError(f"TX02 sclk rate error {err_pct:.3f}% > {tol_pct}% (avg={avg_period:.2f} ns)")
    if not _quiet_in_window(cs_edges, t_cs_rise + 50.0, t_cs_rise + 2000.0, 1, trace, 2, field=1):
        raise ValueError("TX02 post-burst cs_n quiet window violated")

    return {
        "decoded": decoded,
        "setup_ns": round(setup_ns, 1),
        "hold_ns": round(hold_ns, 1),
        "achieved_rate_bps": round(1e9 / avg_period, 2),
        "rate_error_pct": round(err_pct, 4),
    }


def decode_TX03_manch_ieee_1m(
    trace: List[Tuple[float, int, int, int, int]],
    end_ns: float,
    expected_words12: List[int],
    bit_ns: float = 1000.0,
    tol_pct: float = 2.5,
) -> Dict[str, Any]:
    edges = _pin_edges(trace, 0, field=1)
    if _sample_trace(trace, trace[0][0], 0, field=1) != 0:
        raise ValueError("TX03 idle line not LOW at start")
    rises = [t for t, v in edges if v == 1]
    if not rises:
        raise ValueError("TX03 no rising edge found")
    t0 = rises[0]
    total_bits = 1 + 12 * len(expected_words12)

    # Measure bit period from mid-bit transitions
    mid_times: List[float] = []
    bits: List[int] = []
    for k in range(total_bits):
        t_h0 = t0 + (k + 0.25) * bit_ns
        t_h1 = t0 + (k + 0.75) * bit_ns
        h0 = _sample_trace(trace, t_h0, 0, field=1)
        h1 = _sample_trace(trace, t_h1, 0, field=1)
        if h0 == h1:
            raise ValueError(f"TX03 Manchester coding violation at bit#{k}: ({h0},{h1})")
        bits.append(0 if (h0 == 1 and h1 == 0) else 1)
        # Find exact mid-bit edge near t0 + (k + 0.5)*bit_ns
        near = [t for t, _ in edges if abs(t - (t0 + (k + 0.5) * bit_ns)) < 0.25 * bit_ns]
        if near:
            mid_times.append(near[0])

    if bits[0] != 0:
        raise ValueError(f"TX03 sync bit mismatch: got {bits[0]}, expected 0 (HL)")
    payload_bits = bits[1:]
    decoded: List[int] = []
    for wi in range(len(expected_words12)):
        w = 0
        for j in range(12):
            w = (w << 1) | payload_bits[wi * 12 + j]
        decoded.append(w)
    if decoded != expected_words12:
        raise ValueError(f"TX03 payload mismatch: got {[hex(x) for x in decoded]}, expected {[hex(x) for x in expected_words12]}")

    if len(mid_times) < 2:
        raise ValueError("TX03 insufficient mid-bit edges for timing measurement")
    avg_bit_ns = (mid_times[-1] - mid_times[0]) / (len(mid_times) - 1)
    err_pct = abs(avg_bit_ns - bit_ns) / bit_ns * 100.0
    if err_pct > tol_pct:
        raise ValueError(f"TX03 rate error {err_pct:.3f}% > {tol_pct}% (avg_bit={avg_bit_ns:.2f} ns)")

    # Quiet EOF: LOW for >= 3.0 us starting immediately after final bit
    t_eof = t0 + (total_bits + 0.25) * bit_ns
    if not _quiet_in_window(edges, t_eof, t_eof + 3000.0, 0, trace, 0, field=1):
        raise ValueError("TX03 EOF LOW quiet window (>= 3.0 us) violated or extra bits transmitted")

    return {
        "decoded": decoded,
        "achieved_rate_bps": round(1e9 / avg_bit_ns, 2),
        "rate_error_pct": round(err_pct, 4),
    }


def decode_TX04_od_pwm_beacon(
    trace: List[Tuple[float, int, int, int, int]],
    end_ns: float,
    expected_bytes: List[int],
    bit_ns: float = 2000.0,
    tol_pct: float = 3.0,
) -> Dict[str, Any]:
    edges = _pin_edges(trace, 0, field=1)
    if _sample_trace(trace, trace[0][0], 0, field=1) != 1:
        raise ValueError("TX04 idle line not HIGH at start")

    pulses: List[Tuple[float, float]] = []  # (t_fall, t_rise)
    t_fall: Optional[float] = None
    for t_ns, val in edges:
        if val == 0:
            t_fall = t_ns
        elif val == 1 and t_fall is not None:
            pulses.append((t_fall, t_ns))
            t_fall = None

    exp_pulses = 1 + 8 * len(expected_bytes)
    if len(pulses) != exp_pulses:
        raise ValueError(f"TX04 pulse count mismatch: got {len(pulses)}, expected {exp_pulses}")

    sof_low = pulses[0][1] - pulses[0][0]
    sof_high = pulses[1][0] - pulses[0][1]
    if abs(sof_low - 3000.0) / 3000.0 * 100.0 > 5.0:
        raise ValueError(f"TX04 SOF LOW width {sof_low:.1f} ns outside 3000 ns +-5%")
    if abs(sof_high - 1000.0) / 1000.0 * 100.0 > 5.0:
        raise ValueError(f"TX04 SOF HIGH gap {sof_high:.1f} ns outside 1000 ns +-5%")

    bits: List[int] = []
    cell_periods: List[float] = []
    for i in range(1, exp_pulses):
        lw = pulses[i][1] - pulses[i][0]
        if 350.0 <= lw <= 650.0:
            bits.append(0)
        elif 1350.0 <= lw <= 1650.0:
            bits.append(1)
        else:
            raise ValueError(f"TX04 bit#{i-1} illegal LOW width {lw:.1f} ns (expected ~500 or ~1500 ns)")
        if i + 1 < exp_pulses:
            cell_periods.append(pulses[i + 1][0] - pulses[i][0])

    decoded: List[int] = []
    for bi in range(len(expected_bytes)):
        v = 0
        for j in range(8):
            v = (v << 1) | bits[bi * 8 + j]
        decoded.append(v)
    if decoded != expected_bytes:
        raise ValueError(f"TX04 payload mismatch: got {[hex(x) for x in decoded]}, expected {[hex(x) for x in expected_bytes]}")

    avg_cell = sum(cell_periods) / len(cell_periods)
    err_pct = abs(avg_cell - bit_ns) / bit_ns * 100.0
    if err_pct > tol_pct:
        raise ValueError(f"TX04 bit cell rate error {err_pct:.3f}% > {tol_pct}% (avg={avg_cell:.2f} ns)")

    t_last_rise = pulses[-1][1]
    if not _quiet_in_window(edges, t_last_rise + 50.0, t_last_rise + 5000.0, 1, trace, 0, field=1):
        raise ValueError("TX04 post-frame HIGH quiet window (>= 5.0 us) violated")

    return {
        "decoded": decoded,
        "sof_low_ns": round(sof_low, 1),
        "sof_high_ns": round(sof_high, 1),
        "achieved_rate_bps": round(1e9 / avg_cell, 2),
        "rate_error_pct": round(err_pct, 4),
    }


def decode_TX05_sync_preamble_12b(
    trace: List[Tuple[float, int, int, int, int]],
    end_ns: float,
    expected_words12: List[int],
    bit_ns: float = 1000.0,
    tol_pct: float = 2.5,
) -> Dict[str, Any]:
    clk_edges = _pin_edges(trace, 0, field=1)
    rises = [t for t, v in clk_edges if v == 1]
    exp_clks = 4 + 12 * len(expected_words12)
    if len(rises) != exp_clks:
        raise ValueError(f"TX05 clock count mismatch: got {len(rises)} rising edges, expected {exp_clks}")

    samples = [(t, _sample_trace(trace, t, 2, field=1), _sample_trace(trace, t, 1, field=1)) for t in rises]
    pre_fsync = [fs for _, fs, _ in samples[:4]]
    pre_data = [d for _, _, d in samples[:4]]
    if pre_fsync != [0, 0, 0, 0] or pre_data != [1, 0, 1, 0]:
        raise ValueError(f"TX05 preamble mismatch: fsync={pre_fsync} data={pre_data}")

    pay_fsync = [fs for _, fs, _ in samples[4:]]
    if any(fs != 1 for fs in pay_fsync):
        raise ValueError(f"TX05 fsync dropped during payload: {pay_fsync}")
    pay_bits = [d for _, _, d in samples[4:]]
    decoded: List[int] = []
    for wi in range(len(expected_words12)):
        w = 0
        for j in range(12):
            w = (w << 1) | pay_bits[wi * 12 + j]
        decoded.append(w)
    if decoded != expected_words12:
        raise ValueError(f"TX05 payload mismatch: got {[hex(x) for x in decoded]}, expected {[hex(x) for x in expected_words12]}")

    periods = [rises[i] - rises[i - 1] for i in range(1, len(rises))]
    avg_period = sum(periods) / len(periods)
    err_pct = abs(avg_period - bit_ns) / bit_ns * 100.0
    if err_pct > tol_pct:
        raise ValueError(f"TX05 rate error {err_pct:.3f}% > {tol_pct}% (avg={avg_period:.2f} ns)")

    t_quiet = rises[-1] + 1000.0
    for pin_i in (0, 1, 2):
        pe = _pin_edges(trace, pin_i, field=1)
        if not _quiet_in_window(pe, t_quiet, t_quiet + 2000.0, 0, trace, pin_i, field=1):
            raise ValueError(f"TX05 pin uio[{pin_i}] not quiet LOW for >= 2.0 us after frame")

    return {
        "decoded": decoded,
        "achieved_rate_bps": round(1e9 / avg_period, 2),
        "rate_error_pct": round(err_pct, 4),
    }


def decode_TX06_nrzi_frame_750k(
    trace: List[Tuple[float, int, int, int, int]],
    end_ns: float,
    expected_bytes: List[int],
    bit_ns: float = 1e9 / 750_000.0,
    tol_pct: float = 2.0,
) -> Dict[str, Any]:
    edges = _pin_edges(trace, 0, field=1)
    if _sample_trace(trace, trace[0][0], 0, field=1) != 1:
        raise ValueError("TX06 idle line not HIGH at start")
    falls = [t for t, v in edges if v == 0]
    if not falls:
        raise ValueError("TX06 no SOP falling edge found")
    t0 = falls[0]

    # Measure bit period from SOP transitions (first 5 consecutive edges at t0..t0+4T)
    sop_edges = [t for t, _ in edges if t0 - 1.0 <= t <= t0 + 4.5 * bit_ns]
    if len(sop_edges) < 5:
        raise ValueError(f"TX06 SOP missing expected alternating transitions (got {len(sop_edges)} edges)")
    sop_periods = [sop_edges[i] - sop_edges[i - 1] for i in range(1, 5)]
    avg_bit_ns = sum(sop_periods) / len(sop_periods)
    err_pct = abs(avg_bit_ns - bit_ns) / bit_ns * 100.0
    if err_pct > tol_pct:
        raise ValueError(f"TX06 rate error {err_pct:.3f}% > {tol_pct}% (avg_bit={avg_bit_ns:.2f} ns)")

    n_pay_bits = 8 * len(expected_bytes)
    total_cells = 6 + n_pay_bits + 2
    wire_levels = [_sample_trace(trace, t0 + (k + 0.5) * avg_bit_ns, 0, field=1) for k in range(total_cells)]
    if wire_levels[:6] != [0, 1, 0, 1, 0, 0]:
        raise ValueError(f"TX06 SOP wire pattern mismatch: got {wire_levels[:6]}, expected [0,1,0,1,0,0]")
    if wire_levels[6 + n_pay_bits : 6 + n_pay_bits + 2] != [0, 0]:
        raise ValueError(f"TX06 EOP wire pattern mismatch: got {wire_levels[6+n_pay_bits:]}")

    # Decode NRZI-Space (transition = 0, no transition = 1) starting from SOP final level wire_levels[5]=0
    prev = wire_levels[5]
    decoded_bits: List[int] = []
    for lv in wire_levels[6 : 6 + n_pay_bits]:
        decoded_bits.append(0 if lv != prev else 1)
        prev = lv
    decoded: List[int] = []
    for bi in range(len(expected_bytes)):
        b = 0
        for j in range(8):
            b |= decoded_bits[bi * 8 + j] << j
        decoded.append(b)
    if decoded != expected_bytes:
        raise ValueError(f"TX06 NRZI decoded payload mismatch: got {[hex(x) for x in decoded]}, expected {[hex(x) for x in expected_bytes]}")

    t_idle = t0 + (total_cells + 0.35) * avg_bit_ns
    if not _quiet_in_window(edges, t_idle, t_idle + 4000.0, 1, trace, 0, field=1):
        raise ValueError("TX06 post-EOP idle HIGH quiet window (>= 4.0 us) violated")

    return {
        "decoded": decoded,
        "achieved_rate_bps": round(1e9 / avg_bit_ns, 2),
        "rate_error_pct": round(err_pct, 4),
    }


def run_tx_oracle_negative_mutation_check(pid: str, trace: List[Tuple[float, int, int, int, int]], end_ns: float, expected: List[int]) -> bool:
    """Verify our TX decoder rejects mutated waveforms (truncated active frame) -> 0 blind spots."""
    # Cut right in the middle of the active waveform transitions so payload/EOF is genuinely truncated
    mid_idx = max(1, len(trace) // 2)
    t_cut = trace[mid_idx][0]
    mutated = trace[:mid_idx]
    if len(mutated) < 2:
        mutated = trace[:2]
        t_cut = mutated[-1][0]
    decoder = {
        "TX01_uart_7o2_500k": decode_TX01_uart_7o2_500k,
        "TX02_spi_mode3_burst": decode_TX02_spi_mode3_burst,
        "TX03_manch_ieee_1m": decode_TX03_manch_ieee_1m,
        "TX04_od_pwm_beacon": decode_TX04_od_pwm_beacon,
        "TX05_sync_preamble_12b": decode_TX05_sync_preamble_12b,
        "TX06_nrzi_frame_750k": decode_TX06_nrzi_frame_750k,
    }[pid]
    try:
        decoder(mutated, t_cut, expected)
        return False  # Silent wrong accept by oracle!
    except ValueError:
        return True


# =============================================================================
# Cocotb Live RTL Harness (Executed inside `vvp -m vpi` subprocess)
# =============================================================================
if os.environ.get("BLIND_STRANGER_IN_COCOTB") == "1":
    import cocotb
    from cocotb.triggers import ClockCycles, RisingEdge
    from cocotb.utils import get_sim_time

    class SharedPinDriver:
        """Coordinates ui_in[7:5] (Host SPI) and ui_in[4:0] (Peer wire signals) without clobbering."""

        def __init__(self, dut):
            self.dut = dut
            self.spi_hi = 1 << CSN
            self.peer_lo = 0
            self._apply()

        def _apply(self) -> None:
            self.dut.ui_in.value = (self.spi_hi & 0xE0) | (self.peer_lo & 0x1F)

        def set_spi_bit(self, bit: int, val: int) -> None:
            if val:
                self.spi_hi |= 1 << bit
            else:
                self.spi_hi &= ~(1 << bit)
            self._apply()

        def set_peer_ui(self, mask_val: int) -> None:
            self.peer_lo = mask_val & 0x1F
            self._apply()

        def set_peer_bit(self, bit: int, val: int) -> None:
            if val:
                self.peer_lo |= 1 << bit
            else:
                self.peer_lo &= ~(1 << bit)
            self._apply()

    class HostSPI:
        def __init__(self, dut, pins: SharedPinDriver, half: int = 2):
            self.dut = dut
            self.pins = pins
            self.half = half

        async def xfer(self, data: List[int], half: Optional[int] = None) -> List[int]:
            clk = self.dut.clk
            h = self.half if half is None else half
            out: List[int] = []
            self.pins.set_spi_bit(CSN, 0)
            await ClockCycles(clk, h)
            for byte in data:
                rx = 0
                for i in range(7, -1, -1):
                    self.pins.set_spi_bit(MOSI, (byte >> i) & 1)
                    await ClockCycles(clk, h)
                    miso_bit = 1 if str(self.dut.uo_out.value)[0] == "1" else 0
                    rx = (rx << 1) | miso_bit
                    self.pins.set_spi_bit(SCK, 1)
                    await ClockCycles(clk, h)
                    self.pins.set_spi_bit(SCK, 0)
                out.append(rx)
            await ClockCycles(clk, h)
            self.pins.set_spi_bit(CSN, 1)
            await ClockCycles(clk, h)
            return out

        async def write(self, addr: int, words) -> None:
            await self.xfer(L.encode_write_frame(addr, words), half=self.half)

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n), half=max(4, self.half))
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

        async def fifo_levels(self, tid: int) -> Tuple[int, int]:
            v = await self.read(D.thr_csr(tid, D.T_TXDATA))
            return (v >> 3) & 0x7, v & 0x7  # (txf_lvl, rxf_lvl)

        async def drain_rx(self, tid: int) -> List[int]:
            out: List[int] = []
            _, rlvl = await self.fifo_levels(tid)
            for _ in range(rlvl):
                out.append(await self.read(D.thr_csr(tid, D.T_RXDATA)))
            return out

        async def load_compiled(self, proto: CompiledProtocol, start: bool = False) -> None:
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

    async def init_dut(dut, pullup: int = 0, od_mask: int = 0, peer_ui_init: int = 0) -> Tuple[HostSPI, SharedPinDriver]:
        dut.ena.value = 1
        dut.rst_n.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.uio_pullup.value = pullup
        dut.uio_od_check_mask.value = od_mask
        dut.mon_clear.value = 1
        pins = SharedPinDriver(dut)
        pins.set_peer_ui(peer_ui_init)
        await ClockCycles(dut.clk, 20)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 20)
        host = HostSPI(dut, pins, half=2)
        hw_rev = await host.read(D.csr_addr(D.HW_REV))
        assert hw_rev == 0x0401, f"Expected live v0.4.1 RTL CSR_HW_REV=0x0401, got 0x{hw_rev:04x}"
        return host, pins

    def _tid_by_name(proto: CompiledProtocol, name: str) -> int:
        for tid, tb in proto.threads.items():
            if tb.role == name:
                return tid
        raise KeyError(f"Required thread '{name}' not found (declared: {[tb.role for tb in proto.threads.values()]})")

    async def capture_trace_cycles(dut, n_cycles: int) -> Tuple[List[Tuple[float, int, int, int, int]], float]:
        trace: List[Tuple[float, int, int, int, int]] = []
        last = None
        def _snap():
            vals = (dut.uio_in.value, dut.uo_out.value, dut.uio_out.value, dut.uio_oe.value)
            try:
                # Protocol output pins are uo_out[5:0]; uo_out[7] is Host SPI MISO (may be X during dummy SPI phases)
                uo_proto = int(str(vals[1])[2:], 2)
                return (int(vals[0]), uo_proto, int(vals[2]), int(vals[3]))
            except ValueError as e:
                raise ValueError(
                    f"Non-0/1 pin signal at t={get_sim_time('ns')}ns: "
                    f"uio_in={vals[0]} uo_out={vals[1]} uio_out={vals[2]} uio_oe={vals[3]}"
                ) from e
        for _ in range(n_cycles):
            await RisingEdge(dut.clk)
            st = _snap()
            if st != last:
                trace.append((float(get_sim_time("ns")), st[0], st[1], st[2], st[3]))
                last = st
        end_ns = float(get_sim_time("ns"))
        if not trace or trace[-1][0] < end_ns:
            st = _snap()
            trace.append((end_ns, st[0], st[1], st[2], st[3]))
        return trace, end_ns

    # Helper to drive async UART/framed bits onto ui_in[0]
    async def drive_ui_bits(dut, pins: SharedPinDriver, bits: Sequence[int], bit_clks: int, pin_bit: int = 0) -> None:
        for b in bits:
            pins.set_peer_bit(pin_bit, b & 1)
            await ClockCycles(dut.clk, bit_clks)

    # Helper to drive async bits onto uio[0] via external bidir driver
    async def drive_uio0_bits(dut, bits: Sequence[int], bit_clks: int) -> None:
        dut.uio_ext_oe.value = 1
        for b in bits:
            dut.uio_ext_val.value = b & 1
            await ClockCycles(dut.clk, bit_clks)
        dut.uio_ext_oe.value = 0

    # Helper to decode an async reply frame on a single pin (field: 1=uio_in, 2=uo_out)
    def decode_async_reply(
        trace: List[Tuple[float, int, int, int, int]],
        pin: int,
        field: int,
        n_bits: int,
        order: str,
        bit_ns: float,
        tol_pct: float,
        prefix_bits: Sequence[int] = (),
        n_stop: int = 1,
    ) -> Tuple[int, float, float]:
        edges = _pin_edges(trace, pin, field=field)
        falls = [t for t, v in edges if v == 0]
        if not falls:
            raise ValueError("No reply start falling edge observed on wire")
        t0 = falls[0]
        if _sample_trace(trace, t0 + 0.5 * bit_ns, pin, field=field) != 0:
            raise ValueError("Reply start bit center not LOW")
        idx = 1
        for pb in prefix_bits:
            got = _sample_trace(trace, t0 + (idx + 0.5) * bit_ns, pin, field=field)
            if got != pb:
                raise ValueError(f"Reply prefix/tag bit mismatch at pos {idx}: got {got}, expected {pb}")
            idx += 1
        val = 0
        for bi in range(n_bits):
            b = _sample_trace(trace, t0 + (idx + bi + 0.5) * bit_ns, pin, field=field)
            if order == "lsb":
                val |= b << bi
            else:
                val = (val << 1) | b
        idx += n_bits
        for si in range(n_stop):
            sb = _sample_trace(trace, t0 + (idx + si + 0.5) * bit_ns, pin, field=field)
            if sb != 1:
                raise ValueError(f"Reply stop bit #{si+1} LOW")
        # Measure bit period from transitions inside frame
        in_edges = [te for te, _ in edges if t0 < te < t0 + (idx + 0.5) * bit_ns]
        if in_edges:
            ests = [(te - t0) / max(1, round((te - t0) / bit_ns)) for te in in_edges]
            avg_bit = sum(ests) / len(ests)
        else:
            avg_bit = bit_ns
        err_pct = abs(avg_bit - bit_ns) / bit_ns * 100.0
        if err_pct > tol_pct:
            raise ValueError(f"Reply rate error {err_pct:.3f}% > {tol_pct}% (avg={avg_bit:.2f} ns)")
        return val, 1e9 / avg_bit, err_pct

    @cocotb.test()
    async def test_blind_protocol_rtl(dut):
        pid = os.environ["BLIND_PROTOCOL_ID"]
        bproto_path = Path(os.environ["BLIND_BPROTO_PATH"])
        out_json_path = Path(os.environ["BLIND_OUT_JSON"])

        proto = compile_file(str(bproto_path))
        result: Dict[str, Any] = {
            "protocol_id": pid,
            "rtl_pass": False,
            "silent_wrong_accepts": 0,
            "od_violations": 0,
            "contention_cycles": 0,
            "fifo_drop_stat": 0,
            "achieved_rate_bps": None,
            "rate_error_pct": None,
            "failure_reason": None,
            "details": {},
        }

        try:
            # =================================================================
            # TX-ONLY PROTOCOLS (TX01..TX06)
            # =================================================================
            if pid.startswith("TX"):
                pullup = 0x01 if pid == "TX04_od_pwm_beacon" else 0x00
                od_mask = 0x01 if pid == "TX04_od_pwm_beacon" else 0x00
                host, _ = await init_dut(dut, pullup=pullup, od_mask=od_mask)
                await host.load_compiled(proto, start=False)
                tx_tid = _tid_by_name(proto, "tx")

                if pid == "TX01_uart_7o2_500k":
                    expected = [0x2B, 0x54, 0x71]
                    tx_words = [pack_7o2_byte(x) for x in expected]
                    cap_clks = 7500
                    decoder = decode_TX01_uart_7o2_500k
                elif pid == "TX02_spi_mode3_burst":
                    expected = [0xD3, 0x4A, 0x9E]
                    tx_words = list(expected)
                    cap_clks = 3000
                    decoder = decode_TX02_spi_mode3_burst
                elif pid == "TX03_manch_ieee_1m":
                    expected = [0xA5C, 0x397]
                    tx_words = list(expected)
                    cap_clks = 3200
                    decoder = decode_TX03_manch_ieee_1m
                elif pid == "TX04_od_pwm_beacon":
                    expected = [0x6C, 0xB5]
                    tx_words = list(expected)
                    cap_clks = 4000
                    decoder = decode_TX04_od_pwm_beacon
                elif pid == "TX05_sync_preamble_12b":
                    expected = [0xC41, 0x7A9, 0x2F5]
                    tx_words = list(expected)
                    cap_clks = 4000
                    decoder = decode_TX05_sync_preamble_12b
                elif pid == "TX06_nrzi_frame_750k":
                    expected = [0x4D, 0x96]
                    tx_words = nrzi_space_encode_bytes(expected, start_level=0)
                    cap_clks = 3600
                    decoder = decode_TX06_nrzi_frame_750k
                else:
                    raise ValueError(f"Unknown TX pid {pid}")

                for w in tx_words:
                    await host.write(D.thr_csr(tx_tid, D.T_TXDATA), w)
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 2)
                await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)
                trace, end_ns = await capture_trace_cycles(dut, cap_clks)

                od_v = int(dut.od_viol_cnt.value)
                cont_v = int(dut.contention_cnt.value)
                drop_stat = await host.read(D.csr_addr(D.FIFO_DROP_STAT))
                result["od_violations"] = od_v
                result["contention_cycles"] = cont_v
                result["fifo_drop_stat"] = drop_stat

                if od_v > 0:
                    raise ValueError(f"Open-drain violation: {od_v} push-pull HIGH cycles")
                if cont_v > 0:
                    raise ValueError(f"Bus contention detected: {cont_v} cycles")
                if drop_stat != 0:
                    raise ValueError(f"FIFO drop/error stat non-zero: 0x{drop_stat:04x}")

                dec = decoder(trace, end_ns, expected)
                neg_ok = run_tx_oracle_negative_mutation_check(pid, trace, end_ns, expected)
                if not neg_ok:
                    result["silent_wrong_accepts"] += 1
                    raise ValueError("Oracle negative mutation sanity check failed!")

                result["achieved_rate_bps"] = dec["achieved_rate_bps"]
                result["rate_error_pct"] = dec["rate_error_pct"]
                result["details"] = dec
                result["rtl_pass"] = True

            # =================================================================
            # RX-ONLY PROTOCOLS (RX01..RX06)
            # =================================================================
            elif pid == "RX01_uart_8n1_stop_chk":
                host, pins = await init_dut(dut, peer_ui_init=0x01)
                await host.load_compiled(proto, start=True)
                rx_tid = _tid_by_name(proto, "rx")
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 120)

                BIT = 60  # 1.0 Mbps
                events: List[Dict[str, Any]] = []

                async def send_uart8n1(byte_val: int, stop_bit: int = 1, hold_break: bool = False):
                    bits = [0] + [(byte_val >> i) & 1 for i in range(8)] + [stop_bit]
                    await drive_ui_bits(dut, pins, bits, BIT, 0)
                    if hold_break or stop_bit == 0:
                        pins.set_peer_bit(0, 0)
                        await ClockCycles(dut.clk, 2 * BIT)
                    pins.set_peer_bit(0, 1)
                    await ClockCycles(dut.clk, 5 * BIT)

                seq = [
                    ("valid", 0x5A, True),
                    ("bad_stop", 0xEE, False),
                    ("valid", 0xC3, True),
                    ("break", 0x00, False),
                    ("valid", 0x19, True),
                ]
                captured_valid: List[int] = []
                for kind, val, expect_push in seq:
                    if kind == "valid":
                        await send_uart8n1(val, stop_bit=1)
                    elif kind == "bad_stop":
                        await send_uart8n1(val, stop_bit=0)
                    else:
                        await send_uart8n1(val, stop_bit=0, hold_break=True)
                    got = [w & 0xFF for w in await host.drain_rx(rx_tid)]
                    events.append({"kind": kind, "sent": hex(val), "got": [hex(x) for x in got]})
                    if not expect_push:
                        if len(got) > 0:
                            result["silent_wrong_accepts"] += len(got)
                    else:
                        captured_valid.extend(got)

                result["details"] = {"events": events}
                if result["silent_wrong_accepts"] > 0:
                    raise ValueError(f"RX01 accepted {result['silent_wrong_accepts']} malformed frames: {events}")
                if captured_valid != [0x5A, 0xC3, 0x19]:
                    raise ValueError(f"RX01 valid capture mismatch: got {[hex(x) for x in captured_valid]}, expected ['0x5a','0xc3','0x19']")
                result["achieved_rate_bps"] = 1_000_000.0
                result["rate_error_pct"] = 0.0
                result["rtl_pass"] = True

            elif pid == "RX02_spi_cs_exact16_rx":
                # ui[0]=sclk(0), ui[1]=mosi(0), ui[2]=cs_n(1)
                host, pins = await init_dut(dut, peer_ui_init=0x04)
                await host.load_compiled(proto, start=True)
                rx_tid = _tid_by_name(proto, "rx")
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 120)

                HALF = 60  # 500 kHz: 1.0 us LOW, 1.0 us HIGH

                async def spi_send(word_val: int, n_bits: int):
                    pins.set_peer_bit(2, 0)  # cs_n = 0
                    await ClockCycles(dut.clk, 80)
                    for i in range(n_bits - 1, -1, -1):
                        pins.set_peer_bit(1, (word_val >> i) & 1)
                        pins.set_peer_bit(0, 0)
                        await ClockCycles(dut.clk, HALF)
                        pins.set_peer_bit(0, 1)
                        await ClockCycles(dut.clk, HALF)
                    pins.set_peer_bit(0, 0)
                    await ClockCycles(dut.clk, 80)
                    pins.set_peer_bit(2, 1)  # cs_n = 1
                    await ClockCycles(dut.clk, 200)

                seq = [
                    ("valid_16", 0xA4F1, 16, True),
                    ("truncated_10", 0x2AB, 10, False),
                    ("valid_16", 0x38C7, 16, True),
                    ("overlong_24", 0xBEEF42, 24, False),
                ]
                events = []
                captured: List[int] = []
                for kind, val, nbits, expect_push in seq:
                    await spi_send(val, nbits)
                    got = await host.drain_rx(rx_tid)
                    events.append({"kind": kind, "nbits": nbits, "got": [hex(x) for x in got]})
                    if not expect_push:
                        if len(got) > 0:
                            result["silent_wrong_accepts"] += len(got)
                    else:
                        captured.extend(got)

                result["details"] = {"events": events}
                if result["silent_wrong_accepts"] > 0:
                    raise ValueError(f"RX02 accepted {result['silent_wrong_accepts']} truncated/overlong frames: {events}")
                if captured != [0xA4F1, 0x38C7]:
                    raise ValueError(f"RX02 capture mismatch: got {[hex(x) for x in captured]}, expected ['0xa4f1','0x38c7']")
                result["achieved_rate_bps"] = 500_000.0
                result["rate_error_pct"] = 0.0
                result["rtl_pass"] = True

            elif pid == "RX03_diff_nrz_eof_rx":
                # ui[0]=dp, ui[1]=dm, idle SE0 = 0,0
                host, pins = await init_dut(dut, peer_ui_init=0x00)
                await host.load_compiled(proto, start=True)
                rx_tid = _tid_by_name(proto, "rx")
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 120)

                BIT = 60  # 1.0 Mbps

                async def drive_diff_sym(sym: str):
                    if sym == "1":
                        pins.set_peer_ui(0x01)  # dp=1, dm=0
                    elif sym == "0":
                        pins.set_peer_ui(0x02)  # dp=0, dm=1
                    else:
                        pins.set_peer_ui(0x00)  # SE0
                    await ClockCycles(dut.clk, BIT)

                async def send_diff_frame(sync: Sequence[str], byte_val: int, fault_at: Optional[int] = None, extra_bits: int = 0):
                    for s in sync:
                        await drive_diff_sym(s)
                    for i in range(7, -1, -1):
                        bi = 7 - i
                        if fault_at is not None and bi == fault_at:
                            await drive_diff_sym("SE0")
                            break
                        await drive_diff_sym("1" if ((byte_val >> i) & 1) else "0")
                    for j in range(extra_bits):
                        await drive_diff_sym("1" if (j % 2 == 0) else "0")
                    for _ in range(4):
                        await drive_diff_sym("SE0")
                    await ClockCycles(dut.clk, 120)

                seq = [
                    ("valid", ("1", "0"), 0x6D, None, 0, True),
                    ("bad_sync", ("1", "1"), 0xAA, None, 0, False),
                    ("valid", ("1", "0"), 0xB2, None, 0, True),
                    ("mid_fault", ("1", "0"), 0x33, 4, 0, False),
                    ("overlong", ("1", "0"), 0x55, None, 4, False),
                    ("valid", ("1", "0"), 0x4E, None, 0, True),
                ]
                events = []
                captured = []
                for kind, sync, val, flt, ext, exp in seq:
                    await send_diff_frame(sync, val, flt, ext)
                    got = [w & 0xFF for w in await host.drain_rx(rx_tid)]
                    events.append({"kind": kind, "got": [hex(x) for x in got]})
                    if not exp:
                        if len(got) > 0:
                            result["silent_wrong_accepts"] += len(got)
                    else:
                        captured.extend(got)

                result["details"] = {"events": events}
                if result["silent_wrong_accepts"] > 0:
                    raise ValueError(f"RX03 accepted {result['silent_wrong_accepts']} malformed frames: {events}")
                if captured != [0x6D, 0xB2, 0x4E]:
                    raise ValueError(f"RX03 capture mismatch: got {[hex(x) for x in captured]}, expected ['0x6d','0xb2','0x4e']")
                result["achieved_rate_bps"] = 1_000_000.0
                result["rate_error_pct"] = 0.0
                result["rtl_pass"] = True

            elif pid == "RX04_sync_preamble_trailer_rx":
                host, pins = await init_dut(dut, peer_ui_init=0x01)
                await host.load_compiled(proto, start=True)
                rx_tid = _tid_by_name(proto, "rx")
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 160)

                BIT = 80  # 750 kbps

                async def send_frame13(sync0: int, sync1: int, byte_val: int, tr0: int, tr1: int):
                    bits = [0, sync0, sync1] + [(byte_val >> i) & 1 for i in range(8)] + [tr0, tr1]
                    await drive_ui_bits(dut, pins, bits, BIT, 0)
                    pins.set_peer_bit(0, 1)
                    await ClockCycles(dut.clk, 6 * BIT)

                seq = [
                    ("valid", 1, 0, 0x3C, 0, 1, True),
                    ("bad_sync", 1, 1, 0xAA, 0, 1, False),
                    ("valid", 1, 0, 0x95, 0, 1, True),
                    ("bad_trailer", 1, 0, 0x77, 1, 1, False),
                    ("bad_stop", 1, 0, 0x66, 0, 0, False),
                    ("valid", 1, 0, 0xE1, 0, 1, True),
                ]
                events = []
                captured = []
                for kind, s0, s1, val, t0, t1, exp in seq:
                    await send_frame13(s0, s1, val, t0, t1)
                    got = [w & 0xFF for w in await host.drain_rx(rx_tid)]
                    events.append({"kind": kind, "got": [hex(x) for x in got]})
                    if not exp:
                        if len(got) > 0:
                            result["silent_wrong_accepts"] += len(got)
                    else:
                        captured.extend(got)

                result["details"] = {"events": events}
                if result["silent_wrong_accepts"] > 0:
                    raise ValueError(f"RX04 accepted {result['silent_wrong_accepts']} malformed frames: {events}")
                if captured != [0x3C, 0x95, 0xE1]:
                    raise ValueError(f"RX04 capture mismatch: got {[hex(x) for x in captured]}, expected ['0x3c','0x95','0xe1']")
                result["achieved_rate_bps"] = 750_000.0
                result["rate_error_pct"] = 0.0
                result["rtl_pass"] = True

            elif pid == "RX05_uart_8e1_parity_rx":
                host, pins = await init_dut(dut, peer_ui_init=0x01)
                await host.load_compiled(proto, start=True)
                rx_tid = _tid_by_name(proto, "rx")
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 120)

                BIT = 60  # 1.0 Mbps

                async def send_8e1(word9: int, stop_bit: int = 1):
                    bits = [0] + [(word9 >> i) & 1 for i in range(9)] + [stop_bit]
                    await drive_ui_bits(dut, pins, bits, BIT, 0)
                    if stop_bit == 0:
                        pins.set_peer_bit(0, 0)
                        await ClockCycles(dut.clk, 2 * BIT)
                    pins.set_peer_bit(0, 1)
                    await ClockCycles(dut.clk, 5 * BIT)

                w_v1 = pack_8e1_word9(0x47, flip_parity=False)
                w_bad_stop = pack_8e1_word9(0x99, flip_parity=False)
                w_v2 = pack_8e1_word9(0xB8, flip_parity=False)
                w_bad_par = pack_8e1_word9(0x53, flip_parity=True)
                w_v3 = pack_8e1_word9(0x2D, flip_parity=False)

                events = []
                valid_bytes: List[int] = []
                # 1. valid 0x47
                await send_8e1(w_v1, 1)
                g = await host.drain_rx(rx_tid)
                events.append({"kind": "valid", "got": [hex(x) for x in g]})
                if g != [w_v1]:
                    raise ValueError(f"RX05 valid#1 mismatch: got {[hex(x) for x in g]}, expected [{hex(w_v1)}]")
                valid_bytes.append(g[0] & 0xFF)

                # 2. bad stop -> MUST be 0 pushes on-chip
                await send_8e1(w_bad_stop, 0)
                g = await host.drain_rx(rx_tid)
                events.append({"kind": "bad_stop", "got": [hex(x) for x in g]})
                if len(g) > 0:
                    result["silent_wrong_accepts"] += len(g)

                # 3. valid 0xB8
                await send_8e1(w_v2, 1)
                g = await host.drain_rx(rx_tid)
                events.append({"kind": "valid", "got": [hex(x) for x in g]})
                if g != [w_v2]:
                    raise ValueError(f"RX05 valid#2 mismatch: got {[hex(x) for x in g]}, expected [{hex(w_v2)}]")
                valid_bytes.append(g[0] & 0xFF)

                # 4. bad parity -> MUST preserve corrupted bit[8] so even-parity rejects it
                await send_8e1(w_bad_par, 1)
                g = await host.drain_rx(rx_tid)
                events.append({"kind": "bad_parity", "sent": hex(w_bad_par), "got": [hex(x) for x in g]})
                if len(g) != 1:
                    raise ValueError(f"RX05 bad_parity expected 1 captured 9-bit word for parity check, got {g}")
                if g[0] != w_bad_par or (bin(g[0] & 0x1FF).count("1") & 1) == 0:
                    result["silent_wrong_accepts"] += 1
                    raise ValueError(f"RX05 bad_parity bit[8] lost or silently accepted: got 0x{g[0]:03x}, sent 0x{w_bad_par:03x}")

                # 5. valid 0x2D
                await send_8e1(w_v3, 1)
                g = await host.drain_rx(rx_tid)
                events.append({"kind": "valid", "got": [hex(x) for x in g]})
                if g != [w_v3]:
                    raise ValueError(f"RX05 valid#3 mismatch: got {[hex(x) for x in g]}, expected [{hex(w_v3)}]")
                valid_bytes.append(g[0] & 0xFF)

                result["details"] = {"events": events}
                if result["silent_wrong_accepts"] > 0:
                    raise ValueError(f"RX05 silent wrong accepts: {result['silent_wrong_accepts']}")
                if valid_bytes != [0x47, 0xB8, 0x2D]:
                    raise ValueError(f"RX05 valid bytes mismatch: {valid_bytes}")
                result["achieved_rate_bps"] = 1_000_000.0
                result["rate_error_pct"] = 0.0
                result["rtl_pass"] = True

            elif pid == "RX06_pulse_width_rx":
                host, pins = await init_dut(dut, peer_ui_init=0x01)
                await host.load_compiled(proto, start=True)
                rx_tid = _tid_by_name(proto, "rx")
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 120)

                async def send_pwm_frame(byte_val: int, sof_low_clks: int = 180, n_bits: int = 8):
                    # SOF
                    pins.set_peer_bit(0, 0)
                    await ClockCycles(dut.clk, sof_low_clks)
                    pins.set_peer_bit(0, 1)
                    await ClockCycles(dut.clk, 60)  # 1.0 us HIGH
                    # Data bits MSB-first (if n_bits==9, append extra bit)
                    for i in range(n_bits):
                        b = ((byte_val >> (7 - i)) & 1) if i < 8 else 1
                        low_c = 90 if b == 1 else 30  # 1.5 us vs 0.5 us
                        high_c = 120 - low_c
                        pins.set_peer_bit(0, 0)
                        await ClockCycles(dut.clk, low_c)
                        pins.set_peer_bit(0, 1)
                        await ClockCycles(dut.clk, high_c)
                    await ClockCycles(dut.clk, 500)  # >= 8 us idle quiet

                seq = [
                    ("valid", 0xA6, 180, 8, True),
                    ("short_sof_glitch", 0xCC, 60, 8, False),
                    ("overlong_9bit", 0x33, 180, 9, False),
                    ("valid", 0x59, 180, 8, True),
                ]
                events = []
                captured = []
                for kind, val, sof_c, nb, exp in seq:
                    await send_pwm_frame(val, sof_c, nb)
                    got = [w & 0xFF for w in await host.drain_rx(rx_tid)]
                    events.append({"kind": kind, "got": [hex(x) for x in got]})
                    if not exp:
                        if len(got) > 0:
                            result["silent_wrong_accepts"] += len(got)
                    else:
                        captured.extend(got)

                result["details"] = {"events": events}
                if result["silent_wrong_accepts"] > 0:
                    raise ValueError(f"RX06 accepted {result['silent_wrong_accepts']} glitch/overlong frames: {events}")
                if captured != [0xA6, 0x59]:
                    raise ValueError(f"RX06 capture mismatch: got {[hex(x) for x in captured]}, expected ['0xa6','0x59']")
                result["achieved_rate_bps"] = 500_000.0
                result["rate_error_pct"] = 0.0
                result["rtl_pass"] = True

            # =================================================================
            # STATEFUL BIDIRECTIONAL REQUEST-REPLY PROTOCOLS (BI01..BI06)
            # =================================================================
            elif pid == "BI01_hd_uart_req_reply":
                host, _ = await init_dut(dut, pullup=0x01)
                await host.load_compiled(proto, start=True)
                trx_tid = _tid_by_name(proto, "trx")
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 120)

                BIT = 60  # 1.0 Mbps
                state = [0x10]
                push_cnt = [0]
                stop_host = [False]

                async def host_responder():
                    while not stop_host[0]:
                        got = await host.drain_rx(trx_tid)
                        for w in got:
                            q = w & 0xFF
                            push_cnt[0] += 1
                            state[0] = (state[0] + q) & 0xFF
                            rep = ((q ^ 0x5A) + state[0]) & 0xFF
                            await host.write(D.thr_csr(trx_tid, D.T_TXDATA), rep)
                        await ClockCycles(dut.clk, 40)

                htask = cocotb.start_soon(host_responder())
                try:
                    rng = random.Random(0xB101)
                    q1, q_bad, q2 = rng.randrange(1, 255), rng.randrange(1, 255), rng.randrange(1, 255)
                    s1 = (0x10 + q1) & 0xFF
                    exp1 = ((q1 ^ 0x5A) + s1) & 0xFF
                    s2 = (s1 + q2) & 0xFF
                    exp2 = ((q2 ^ 0x5A) + s2) & 0xFF

                    # Req 1 (valid)
                    bits1 = [0] + [(q1 >> i) & 1 for i in range(8)] + [1]
                    await drive_uio0_bits(dut, bits1, BIT)
                    tr1, _ = await capture_trace_cycles(dut, 2400)
                    got1, rate1, err1 = decode_async_reply(tr1, 0, 1, 8, "lsb", 1000.0, 2.5, n_stop=1)
                    if got1 != exp1:
                        raise ValueError(f"BI01 reply#1 mismatch: got 0x{got1:02x}, expected 0x{exp1:02x}")

                    # Corrupted req (stop=0)
                    p_before, s_before = push_cnt[0], state[0]
                    bits_bad = [0] + [(q_bad >> i) & 1 for i in range(8)] + [0, 0, 0]
                    await drive_uio0_bits(dut, bits_bad, BIT)
                    tr_bad, _ = await capture_trace_cycles(dut, 1800)  # 30 us silence window
                    bad_edges = _pin_edges(tr_bad, 0, field=1)
                    if push_cnt[0] != p_before or state[0] != s_before or len(bad_edges) > 0:
                        result["silent_wrong_accepts"] += max(1, push_cnt[0] - p_before)
                        raise ValueError(
                            f"BI01 corrupted req not cleanly rejected: pushes={push_cnt[0]-p_before}, "
                            f"state_changed={state[0]!=s_before}, wire_edges={len(bad_edges)}"
                        )

                    # Req 2 (valid — proves state uncorrupted & FSM still synced)
                    bits2 = [0] + [(q2 >> i) & 1 for i in range(8)] + [1]
                    await drive_uio0_bits(dut, bits2, BIT)
                    tr2, _ = await capture_trace_cycles(dut, 2400)
                    got2, rate2, err2 = decode_async_reply(tr2, 0, 1, 8, "lsb", 1000.0, 2.5, n_stop=1)
                    if got2 != exp2:
                        raise ValueError(f"BI01 reply#2 mismatch: got 0x{got2:02x}, expected 0x{exp2:02x}")

                    result["contention_cycles"] = int(dut.contention_cnt.value)
                    if result["contention_cycles"] > 0:
                        raise ValueError(f"BI01 bus contention: {result['contention_cycles']} cycles")
                    result["achieved_rate_bps"] = round((rate1 + rate2) / 2.0, 2)
                    result["rate_error_pct"] = round(max(err1, err2), 4)
                    result["details"] = {"q1": hex(q1), "r1": hex(got1), "q2": hex(q2), "r2": hex(got2), "final_state": hex(state[0])}
                    result["rtl_pass"] = True
                finally:
                    stop_host[0] = True
                    await htask

            elif pid == "BI02_fd_dual_uart_echo_acc":
                host, pins = await init_dut(dut, peer_ui_init=0x01)
                await host.load_compiled(proto, start=True)
                rx_tid = _tid_by_name(proto, "rx")
                tx_tid = _tid_by_name(proto, "tx")
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 120)

                BIT = 60  # 1.0 Mbps
                state = [0xA3]
                push_cnt = [0]
                stop_host = [False]

                async def host_responder():
                    while not stop_host[0]:
                        got = await host.drain_rx(rx_tid)
                        for w in got:
                            q = w & 0xFF
                            push_cnt[0] += 1
                            state[0] = (state[0] ^ q) & 0xFF
                            rep = (((state[0] << 1) | (state[0] >> 7)) & 0xFF)
                            await host.write(D.thr_csr(tx_tid, D.T_TXDATA), rep)
                        await ClockCycles(dut.clk, 40)

                htask = cocotb.start_soon(host_responder())
                try:
                    rng = random.Random(0xB102)
                    q1, q_bad, q2 = rng.randrange(1, 255), rng.randrange(1, 255), rng.randrange(1, 255)
                    s1 = (0xA3 ^ q1) & 0xFF
                    exp1 = ((s1 << 1) | (s1 >> 7)) & 0xFF
                    s2 = (s1 ^ q2) & 0xFF
                    exp2 = ((s2 << 1) | (s2 >> 7)) & 0xFF

                    async def send_req(byte_val: int, tag: int = 1, stop: int = 1):
                        bits = [0, tag] + [(byte_val >> i) & 1 for i in range(8)] + [stop]
                        await drive_ui_bits(dut, pins, bits, BIT, 0)
                        pins.set_peer_bit(0, 1)

                    await send_req(q1, tag=1, stop=1)
                    tr1, _ = await capture_trace_cycles(dut, 2400)
                    got1, rate1, err1 = decode_async_reply(tr1, 0, 2, 8, "lsb", 1000.0, 2.5, prefix_bits=(0,), n_stop=2)
                    if got1 != exp1:
                        raise ValueError(f"BI02 reply#1 mismatch: got 0x{got1:02x}, expected 0x{exp1:02x}")

                    # Corrupted req (REQUEST TAG = 0)
                    p_before, s_before = push_cnt[0], state[0]
                    await send_req(q_bad, tag=0, stop=1)
                    tr_bad, _ = await capture_trace_cycles(dut, 1800)
                    bad_edges = _pin_edges(tr_bad, 0, field=2)
                    if push_cnt[0] != p_before or state[0] != s_before or len(bad_edges) > 0:
                        result["silent_wrong_accepts"] += max(1, push_cnt[0] - p_before)
                        raise ValueError(
                            f"BI02 corrupted req not rejected: pushes={push_cnt[0]-p_before}, "
                            f"state_changed={state[0]!=s_before}, txd_edges={len(bad_edges)}"
                        )

                    await send_req(q2, tag=1, stop=1)
                    tr2, _ = await capture_trace_cycles(dut, 2400)
                    got2, rate2, err2 = decode_async_reply(tr2, 0, 2, 8, "lsb", 1000.0, 2.5, prefix_bits=(0,), n_stop=2)
                    if got2 != exp2:
                        raise ValueError(f"BI02 reply#2 mismatch: got 0x{got2:02x}, expected 0x{exp2:02x}")

                    result["achieved_rate_bps"] = round((rate1 + rate2) / 2.0, 2)
                    result["rate_error_pct"] = round(max(err1, err2), 4)
                    result["details"] = {"q1": hex(q1), "r1": hex(got1), "q2": hex(q2), "r2": hex(got2), "final_state": hex(state[0])}
                    result["rtl_pass"] = True
                finally:
                    stop_host[0] = True
                    await htask

            elif pid == "BI03_spi_slave_req_reply":
                # ui[0]=sclk(0), ui[1]=mosi(0), ui[2]=cs_n(1), uo[0]=miso
                host, pins = await init_dut(dut, peer_ui_init=0x04)
                await host.load_compiled(proto, start=True)
                trx_tid = _tid_by_name(proto, "trx")
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 120)

                HALF = 60  # 500 kHz
                state = [0x05]
                push_cnt = [0]
                stop_host = [False]

                async def host_responder():
                    while not stop_host[0]:
                        got = await host.drain_rx(trx_tid)
                        for w in got:
                            q = w & 0xFF
                            push_cnt[0] += 1
                            swapped = ((q & 0x0F) << 4) | ((q >> 4) & 0x0F)
                            state[0] = (state[0] + swapped) & 0xFF
                            rep = (state[0] ^ 0x3C) & 0xFF
                            await host.write(D.thr_csr(trx_tid, D.T_TXDATA), rep)
                        await ClockCycles(dut.clk, 40)

                async def spi_xfer(tx_val: int, n_bits: int) -> int:
                    rx_val = 0
                    pins.set_peer_bit(2, 0)  # cs_n = 0
                    await ClockCycles(dut.clk, 80)
                    for i in range(n_bits - 1, -1, -1):
                        pins.set_peer_bit(1, (tx_val >> i) & 1)
                        pins.set_peer_bit(0, 0)
                        await ClockCycles(dut.clk, HALF)
                        pins.set_peer_bit(0, 1)
                        # Sample MISO slightly after rising edge (or right at rising edge!)
                        await ClockCycles(dut.clk, 4)
                        rx_val = (rx_val << 1) | (int(dut.uo_out.value) & 1)
                        await ClockCycles(dut.clk, HALF - 4)
                    pins.set_peer_bit(0, 0)
                    await ClockCycles(dut.clk, 80)
                    pins.set_peer_bit(2, 1)  # cs_n = 1
                    await ClockCycles(dut.clk, 120)
                    return rx_val

                htask = cocotb.start_soon(host_responder())
                try:
                    rng = random.Random(0xB103)
                    q1, q_bad, q2 = rng.randrange(1, 255), rng.randrange(1, 255), rng.randrange(1, 255)
                    sw1 = ((q1 & 0x0F) << 4) | ((q1 >> 4) & 0x0F)
                    s1 = (0x05 + sw1) & 0xFF
                    exp1 = (s1 ^ 0x3C) & 0xFF
                    sw2 = ((q2 & 0x0F) << 4) | ((q2 >> 4) & 0x0F)
                    s2 = (s1 + sw2) & 0xFF
                    exp2 = (s2 ^ 0x3C) & 0xFF

                    # Valid Phase 1 + Phase 2 (#1)
                    await spi_xfer(q1, 8)
                    await ClockCycles(dut.clk, 1400)  # allow Host SPI turnaround
                    got1 = await spi_xfer(0x00, 8)
                    if got1 != exp1:
                        raise ValueError(f"BI03 reply#1 mismatch: got 0x{got1:02x}, expected 0x{exp1:02x}")

                    # Corrupted truncated Phase 1 (5 clocks only, NO Phase 2)
                    p_before, s_before = push_cnt[0], state[0]
                    await spi_xfer(q_bad, 5)
                    await ClockCycles(dut.clk, 1400)
                    if push_cnt[0] != p_before or state[0] != s_before:
                        result["silent_wrong_accepts"] += max(1, push_cnt[0] - p_before)
                        raise ValueError(
                            f"BI03 truncated Phase 1 not rejected: pushes={push_cnt[0]-p_before}, state_changed={state[0]!=s_before}"
                        )

                    # Valid Phase 1 + Phase 2 (#2)
                    await spi_xfer(q2, 8)
                    await ClockCycles(dut.clk, 1400)
                    got2 = await spi_xfer(0x00, 8)
                    if got2 != exp2:
                        raise ValueError(f"BI03 reply#2 mismatch: got 0x{got2:02x}, expected 0x{exp2:02x}")

                    result["achieved_rate_bps"] = 500_000.0
                    result["rate_error_pct"] = 0.0
                    result["details"] = {"q1": hex(q1), "r1": hex(got1), "q2": hex(q2), "r2": hex(got2), "final_state": hex(state[0])}
                    result["rtl_pass"] = True
                finally:
                    stop_host[0] = True
                    await htask

            elif pid == "BI04_od_ack_command":
                host, _ = await init_dut(dut, pullup=0x01, od_mask=0x01)
                await host.load_compiled(proto, start=True)
                trx_tid = _tid_by_name(proto, "trx")
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 120)

                BIT = 120  # 500 kbps (2.0 us/bit)
                state = [0x31]
                push_cnt = [0]
                last_rx_q = [None]
                stop_host = [False]

                async def host_responder():
                    while not stop_host[0]:
                        got = await host.drain_rx(trx_tid)
                        for w in got:
                            q = w & 0xFF
                            last_rx_q[0] = q
                            push_cnt[0] += 1
                            state[0] = ((state[0] * 3) + q) & 0xFF
                            rep = (state[0] ^ q) & 0xFF
                            await host.write(D.thr_csr(trx_tid, D.T_TXDATA), rep)
                        await ClockCycles(dut.clk, 40)

                def check_ack_and_reply(tr: List[Tuple[float, int, int, int, int]], t_stop_end: float) -> Tuple[int, float, float, float]:
                    edges = _pin_edges(tr, 0, field=1)
                    if len(edges) < 2 or edges[0][1] != 0 or edges[1][1] != 1:
                        raise ValueError(f"BI04 missing hardware wire-ACK LOW pulse (edges={len(edges)})")
                    ack_delay = edges[0][0] - t_stop_end
                    ack_width = edges[1][0] - edges[0][0]
                    if not (1000.0 <= ack_delay <= 4500.0):
                        raise ValueError(f"BI04 wire-ACK delay {ack_delay:.1f} ns outside [1000, 4500] ns")
                    if abs(ack_width - 2000.0) / 2000.0 * 100.0 > 15.0:
                        raise ValueError(f"BI04 wire-ACK width {ack_width:.1f} ns outside 2000 ns +-15%")
                    # Slice trace starting AT the ACK rising edge (bus==1) so reply START falling edge is preserved
                    t_after_ack = edges[1][0]
                    sub = [ev for ev in tr if ev[0] >= t_after_ack]
                    if not sub:
                        raise ValueError("BI04 no reply after wire-ACK")
                    val, rate, err = decode_async_reply(sub, 0, 1, 8, "lsb", 2000.0, 3.0, n_stop=1)
                    return val, rate, err, ack_width

                htask = cocotb.start_soon(host_responder())
                try:
                    rng = random.Random(0xB104)
                    q1, q_bad, q2 = rng.randrange(1, 255), rng.randrange(1, 255), rng.randrange(1, 255)
                    s1 = ((0x31 * 3) + q1) & 0xFF
                    exp1 = (s1 ^ q1) & 0xFF
                    s2 = ((s1 * 3) + q2) & 0xFF
                    exp2 = (s2 ^ q2) & 0xFF

                    # Valid cmd #1
                    bits1 = [0] + [(q1 >> i) & 1 for i in range(8)] + [0, 1]
                    await drive_uio0_bits(dut, bits1, BIT)
                    t_end1 = float(get_sim_time("ns"))
                    tr1, _ = await capture_trace_cycles(dut, 3600)
                    got1, rate1, err1, ackw1 = check_ack_and_reply(tr1, t_end1)
                    if got1 != exp1:
                        raise ValueError(
                            f"BI04 reply#1 mismatch: got 0x{got1:02x}, expected 0x{exp1:02x} "
                            f"(sent q1=0x{q1:02x}, chip pushed rx_q={hex(last_rx_q[0]) if last_rx_q[0] is not None else None})"
                        )

                    # Corrupted cmd (CONTROL=1 instead of 0)
                    p_before, s_before = push_cnt[0], state[0]
                    bits_bad = [0] + [(q_bad >> i) & 1 for i in range(8)] + [1, 1]
                    await drive_uio0_bits(dut, bits_bad, BIT)
                    tr_bad, _ = await capture_trace_cycles(dut, 2400)
                    bad_edges = _pin_edges(tr_bad, 0, field=1)
                    if push_cnt[0] != p_before or state[0] != s_before or len(bad_edges) > 0:
                        result["silent_wrong_accepts"] += max(1, push_cnt[0] - p_before)
                        raise ValueError(
                            f"BI04 corrupted cmd not rejected: pushes={push_cnt[0]-p_before}, "
                            f"state_changed={state[0]!=s_before}, wire_edges={len(bad_edges)}"
                        )

                    # Valid cmd #2
                    bits2 = [0] + [(q2 >> i) & 1 for i in range(8)] + [0, 1]
                    await drive_uio0_bits(dut, bits2, BIT)
                    t_end2 = float(get_sim_time("ns"))
                    tr2, _ = await capture_trace_cycles(dut, 3600)
                    got2, rate2, err2, ackw2 = check_ack_and_reply(tr2, t_end2)
                    if got2 != exp2:
                        raise ValueError(f"BI04 reply#2 mismatch: got 0x{got2:02x}, expected 0x{exp2:02x}")

                    result["od_violations"] = int(dut.od_viol_cnt.value)
                    result["contention_cycles"] = int(dut.contention_cnt.value)
                    if result["od_violations"] > 0:
                        raise ValueError(f"BI04 open-drain push-pull HIGH violation: {result['od_violations']} cycles")
                    if result["contention_cycles"] > 0:
                        raise ValueError(f"BI04 bus contention: {result['contention_cycles']} cycles")
                    result["achieved_rate_bps"] = round((rate1 + rate2) / 2.0, 2)
                    result["rate_error_pct"] = round(max(err1, err2), 4)
                    result["details"] = {
                        "q1": hex(q1), "r1": hex(got1), "ack1_ns": round(ackw1, 1),
                        "q2": hex(q2), "r2": hex(got2), "ack2_ns": round(ackw2, 1),
                        "final_state": hex(state[0]),
                    }
                    result["rtl_pass"] = True
                finally:
                    stop_host[0] = True
                    await htask

            elif pid == "BI05_diff_token_req_reply":
                # ui[0]=rx_p, ui[1]=rx_n (idle SE0=0,0); uo[0]=txd (idle 1)
                host, pins = await init_dut(dut, peer_ui_init=0x00)
                await host.load_compiled(proto, start=True)
                rx_tid = _tid_by_name(proto, "rx")
                tx_tid = _tid_by_name(proto, "tx")
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 120)

                BIT = 60  # 1.0 Mbps
                state = [0x77]
                push_cnt = [0]
                stop_host = [False]

                async def host_responder():
                    while not stop_host[0]:
                        got = await host.drain_rx(rx_tid)
                        for w in got:
                            q = w & 0xFF
                            push_cnt[0] += 1
                            state[0] = (state[0] - q) & 0xFF
                            rep = (~state[0]) & 0xFF
                            await host.write(D.thr_csr(tx_tid, D.T_TXDATA), rep)
                        await ClockCycles(dut.clk, 40)

                async def send_diff_req(byte_val: int, fault_at: Optional[int] = None, extra_bits: int = 0):
                    # Start symbol = logic 1 (dp=1, dm=0)
                    pins.set_peer_ui(0x01)
                    await ClockCycles(dut.clk, BIT)
                    for i in range(7, -1, -1):
                        bi = 7 - i
                        if fault_at is not None and bi == fault_at:
                            pins.set_peer_ui(0x00)
                            await ClockCycles(dut.clk, BIT)
                            break
                        pins.set_peer_ui(0x01 if ((byte_val >> i) & 1) else 0x02)
                        await ClockCycles(dut.clk, BIT)
                    for j in range(extra_bits):
                        pins.set_peer_ui(0x01 if (j % 2 == 0) else 0x02)
                        await ClockCycles(dut.clk, BIT)
                    pins.set_peer_ui(0x00)
                    await ClockCycles(dut.clk, 3 * BIT)

                htask = cocotb.start_soon(host_responder())
                try:
                    rng = random.Random(0xB105)
                    q1, qb1, qb2, q2 = (rng.randrange(1, 255) for _ in range(4))
                    s1 = (0x77 - q1) & 0xFF
                    exp1 = (~s1) & 0xFF
                    s2 = (s1 - q2) & 0xFF
                    exp2 = (~s2) & 0xFF

                    await send_diff_req(q1)
                    tr1, _ = await capture_trace_cycles(dut, 2400)
                    got1, rate1, err1 = decode_async_reply(tr1, 0, 2, 8, "msb", 1000.0, 2.5, n_stop=2)
                    if got1 != exp1:
                        raise ValueError(f"BI05 reply#1 mismatch: got 0x{got1:02x}, expected 0x{exp1:02x}")

                    # Corrupted A: mid-frame SE0 fault on bit 5
                    p_before, s_before = push_cnt[0], state[0]
                    await send_diff_req(qb1, fault_at=5)
                    tr_b1, _ = await capture_trace_cycles(dut, 1800)
                    if push_cnt[0] != p_before or state[0] != s_before or len(_pin_edges(tr_b1, 0, field=2)) > 0:
                        result["silent_wrong_accepts"] += max(1, push_cnt[0] - p_before)
                        raise ValueError("BI05 mid-frame SE0 fault not rejected cleanly")

                    # Corrupted B: 2 extra active bits before SE0
                    p_before, s_before = push_cnt[0], state[0]
                    await send_diff_req(qb2, extra_bits=2)
                    tr_b2, _ = await capture_trace_cycles(dut, 1800)
                    if push_cnt[0] != p_before or state[0] != s_before or len(_pin_edges(tr_b2, 0, field=2)) > 0:
                        result["silent_wrong_accepts"] += max(1, push_cnt[0] - p_before)
                        raise ValueError("BI05 overlong extra-bit request not rejected cleanly")

                    await send_diff_req(q2)
                    tr2, _ = await capture_trace_cycles(dut, 2400)
                    got2, rate2, err2 = decode_async_reply(tr2, 0, 2, 8, "msb", 1000.0, 2.5, n_stop=2)
                    if got2 != exp2:
                        raise ValueError(f"BI05 reply#2 mismatch: got 0x{got2:02x}, expected 0x{exp2:02x}")

                    result["achieved_rate_bps"] = round((rate1 + rate2) / 2.0, 2)
                    result["rate_error_pct"] = round(max(err1, err2), 4)
                    result["details"] = {"q1": hex(q1), "r1": hex(got1), "q2": hex(q2), "r2": hex(got2), "final_state": hex(state[0])}
                    result["rtl_pass"] = True
                finally:
                    stop_host[0] = True
                    await htask

            elif pid == "BI06_2byte_framed_req_reply":
                host, pins = await init_dut(dut, peer_ui_init=0x01)
                await host.load_compiled(proto, start=True)
                rx_tid = _tid_by_name(proto, "rx")
                tx_tid = _tid_by_name(proto, "tx")
                dut.mon_clear.value = 0
                await ClockCycles(dut.clk, 120)

                BIT = 60  # 1.0 Mbps
                state = [0x1234]
                push_cnt = [0]
                stop_host = [False]

                async def host_responder():
                    while not stop_host[0]:
                        got = await host.drain_rx(rx_tid)
                        for w in got:
                            w16 = w & 0xFFFF
                            hdr = w16 & 0xFF
                            arg = (w16 >> 8) & 0xFF
                            push_cnt[0] += 1
                            if (hdr & 1) == 0:
                                state[0] = (state[0] + arg) & 0xFFFF
                            else:
                                state[0] = (state[0] ^ w16) & 0xFFFF
                            rep16 = ((state[0] & 0xFF) << 8) | (((state[0] >> 8) ^ hdr) & 0xFF)
                            await host.write(D.thr_csr(tx_tid, D.T_TXDATA), rep16)
                        await ClockCycles(dut.clk, 40)

                async def send_req16(w16: int, guard: int = 0, stop: int = 1):
                    bits = [0] + [(w16 >> i) & 1 for i in range(16)] + [guard, stop]
                    await drive_ui_bits(dut, pins, bits, BIT, 0)
                    pins.set_peer_bit(0, 1)

                htask = cocotb.start_soon(host_responder())
                try:
                    w1 = 0x4210  # hdr=0x10 (even), arg=0x42
                    w_bad = 0x9911
                    w2 = 0x3705  # hdr=0x05 (odd), arg=0x37
                    s1 = (0x1234 + 0x42) & 0xFFFF
                    exp1 = ((s1 & 0xFF) << 8) | (((s1 >> 8) ^ 0x10) & 0xFF)
                    s2 = (s1 ^ w2) & 0xFFFF
                    exp2 = ((s2 & 0xFF) << 8) | (((s2 >> 8) ^ 0x05) & 0xFF)

                    await send_req16(w1, guard=0, stop=1)
                    tr1, _ = await capture_trace_cycles(dut, 3000)
                    got1, rate1, err1 = decode_async_reply(tr1, 0, 2, 16, "lsb", 1000.0, 2.5, n_stop=2)
                    if got1 != exp1:
                        raise ValueError(f"BI06 reply#1 mismatch: got 0x{got1:04x}, expected 0x{exp1:04x}")

                    # Corrupted req (guard = 1 instead of 0)
                    p_before, s_before = push_cnt[0], state[0]
                    await send_req16(w_bad, guard=1, stop=1)
                    tr_bad, _ = await capture_trace_cycles(dut, 2000)
                    if push_cnt[0] != p_before or state[0] != s_before or len(_pin_edges(tr_bad, 0, field=2)) > 0:
                        result["silent_wrong_accepts"] += max(1, push_cnt[0] - p_before)
                        raise ValueError(
                            f"BI06 corrupted 16-bit req not rejected: pushes={push_cnt[0]-p_before}, state_changed={state[0]!=s_before}"
                        )

                    await send_req16(w2, guard=0, stop=1)
                    tr2, _ = await capture_trace_cycles(dut, 3000)
                    got2, rate2, err2 = decode_async_reply(tr2, 0, 2, 16, "lsb", 1000.0, 2.5, n_stop=2)
                    if got2 != exp2:
                        raise ValueError(f"BI06 reply#2 mismatch: got 0x{got2:04x}, expected 0x{exp2:04x}")

                    result["achieved_rate_bps"] = round((rate1 + rate2) / 2.0, 2)
                    result["rate_error_pct"] = round(max(err1, err2), 4)
                    result["details"] = {"w1": hex(w1), "r1": hex(got1), "w2": hex(w2), "r2": hex(got2), "final_state": hex(state[0])}
                    result["rtl_pass"] = True
                finally:
                    stop_host[0] = True
                    await htask
            else:
                raise ValueError(f"Unhandled protocol id: {pid}")

        except Exception as exc:
            result["failure_reason"] = f"{type(exc).__name__}: {exc}"
            result["rtl_pass"] = False

        out_json_path.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")


# =============================================================================
# Host-Side Orchestration & CLI
# =============================================================================
def _compile_v041_rtl_vvp(build_dir: Path) -> Path:
    build_dir.mkdir(parents=True, exist_ok=True)
    vvp_path = build_dir / "sim_tb_blind_stranger.vvp"
    sram_dir = _REPO_ROOT / "test" / "sram_model"
    src_dir = _REPO_ROOT / "src"
    sources = [
        sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        src_dir / "braavos_host_spi.v",
        src_dir / "braavos_fifo.v",
        src_dir / "braavos_crc.v",
        src_dir / "braavos_byte_engine.v",
        src_dir / "sram_bb.v",
        src_dir / "braavos_v02_barrel_core.v",
        src_dir / "braavos_v02_pin_fe.v",
        src_dir / "braavos_v02_la_fuzzer.v",
        src_dir / "braavos_v02_dpll.v",
        src_dir / "ext1_pin_glitch_filter.v",
        src_dir / "ext2_thread_xbar_dma.v",
        src_dir / "ext3_tcam_auto_fuzzer.v",
        src_dir / "braavos_pair.v",
        src_dir / "braavos_v02_top.v",
        TB_PATH,
    ]
    cmd = [
        "iverilog",
        "-g2005",
        "-DFUNCTIONAL",
        "-DSIM",
        f"-I{src_dir}",
        "-s",
        "tb_blind_stranger",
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


def _run_cocotb_rtl(vvp_path: Path, pid: str, bproto_path: Path, work_dir: Path) -> Dict[str, Any]:
    work_dir.mkdir(parents=True, exist_ok=True)
    out_json = work_dir / "rtl_result.json"
    if out_json.exists():
        out_json.unlink()

    vpi_entry = _cocotb_cfg("--lib-entry", "vpi", "icarus")
    libpython = _cocotb_cfg("--libpython")
    pygpi_ep = _cocotb_cfg("--pygpi-entry-point")
    pybin = _cocotb_cfg("--python-bin")

    env = os.environ.copy()
    env["BLIND_STRANGER_IN_COCOTB"] = "1"
    env["BLIND_PROTOCOL_ID"] = pid
    env["BLIND_BPROTO_PATH"] = str(bproto_path.resolve())
    env["BLIND_OUT_JSON"] = str(out_json)
    env["PYGPI_PYTHON_BIN"] = pybin
    env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
    env["COCOTB_TEST_MODULES"] = "judge"
    env["COCOTB_TOPLEVEL"] = "tb_blind_stranger"
    env["COCOTB_RESULTS_FILE"] = str(work_dir / "results.xml")
    env["COCOTB_LOG_LEVEL"] = "WARNING"
    env["PYTHONPATH"] = f"{BENCH_DIR}:{_VERIF_DIR}:{_REPO_ROOT}:{_SW_DIR}:{env.get('PYTHONPATH', '')}"

    t0 = time.monotonic()
    rp = subprocess.run(
        ["vvp", "-m", vpi_entry, str(vvp_path)],
        cwd=work_dir,
        env=env,
        capture_output=True,
        text=True,
        timeout=180,
    )
    elapsed = round(time.monotonic() - t0, 2)
    if not out_json.exists():
        return {
            "protocol_id": pid,
            "rtl_pass": False,
            "silent_wrong_accepts": 0,
            "od_violations": 0,
            "contention_cycles": 0,
            "fifo_drop_stat": 0,
            "achieved_rate_bps": None,
            "rate_error_pct": None,
            "sim_elapsed_s": elapsed,
            "failure_reason": f"Simulation crashed (rc={rp.returncode}): {rp.stderr[-400:] or rp.stdout[-400:]}",
            "details": {},
        }
    data = json.loads(out_json.read_text(encoding="utf-8"))
    data["sim_elapsed_s"] = elapsed
    return data


def evaluate_submission_dir(
    attempt_dir: Path,
    only_protocols: Optional[List[str]] = None,
    max_workers: int = 6,
) -> Dict[str, Any]:
    specs_doc, specs_sha = load_frozen_specs()
    protos = specs_doc["protocols"]
    if only_protocols:
        want = set(only_protocols)
        protos = [p for p in protos if p["id"] in want]

    vvp_path = _compile_v041_rtl_vvp(SIM_BUILD_DIR)
    records: Dict[str, Dict[str, Any]] = {}
    to_sim: List[Tuple[Dict[str, Any], Path]] = []

    for spec in protos:
        pid = spec["id"]
        bpath = attempt_dir / f"{pid}.bproto"
        rec: Dict[str, Any] = {
            "id": pid,
            "category": spec["category"],
            "title": spec["title"],
            "source_file": str(bpath.relative_to(BENCH_DIR)) if bpath.exists() else None,
            "program_sha256": sha256_file(bpath) if bpath.exists() else None,
            "requested_rate_bps": spec["nominal_rate_bps"],
            "rate_tolerance_pct": spec["rate_tolerance_pct"],
            "compile_pass": False,
            "compiler_refusal_type": None,
            "compiler_refusal_msg": None,
            "rtc_admitted": False,
            "vliw_words": None,
            "wheel": None,
            "rtl_pass": False,
            "silent_wrong_accepts": 0,
            "od_violations": 0,
            "contention_cycles": 0,
            "achieved_rate_bps": None,
            "rate_error_pct": None,
            "failure_reason": None,
            "details": {},
        }
        if not bpath.exists():
            rec["compiler_refusal_type"] = "MissingFile"
            rec["compiler_refusal_msg"] = f"Missing submission file: {bpath.name}"
            rec["failure_reason"] = rec["compiler_refusal_msg"]
            records[pid] = rec
            continue

        try:
            comp = compile_file(str(bpath))
            rtc = analyze_compiled_protocol(
                comp,
                hw_rev="v0.4",
                host_profile=HostSpiTrafficProfile(active=True),
            )
            rec["compile_pass"] = True
            rec["rtc_admitted"] = bool(rtc.admitted)
            rec["vliw_words"] = sum(tb.insn_count for tb in comp.threads.values())
            rec["wheel"] = list(comp.wheel)
            to_sim.append((spec, bpath))
        except (ParseError, SemanticError, TimingError, PinSafetyError, ResourceError, CompilerError) as exc:
            rec["compiler_refusal_type"] = type(exc).__name__
            rec["compiler_refusal_msg"] = str(exc)
            rec["failure_reason"] = f"Compiler refusal ({type(exc).__name__}): {exc}"
        except Exception as exc:
            rec["compiler_refusal_type"] = type(exc).__name__
            rec["compiler_refusal_msg"] = str(exc)
            rec["failure_reason"] = f"Unexpected compiler error ({type(exc).__name__}): {exc}"
        records[pid] = rec

    with ThreadPoolExecutor(max_workers=max_workers) as pool:
        futs = {
            spec["id"]: pool.submit(
                _run_cocotb_rtl,
                vvp_path,
                spec["id"],
                bpath,
                SIM_BUILD_DIR / attempt_dir.name / spec["id"],
            )
            for spec, bpath in to_sim
        }
        for pid, fut in futs.items():
            rtl = fut.result()
            rec = records[pid]
            rec["rtl_pass"] = bool(rtl["rtl_pass"])
            rec["silent_wrong_accepts"] = int(rtl.get("silent_wrong_accepts", 0))
            rec["od_violations"] = int(rtl.get("od_violations", 0))
            rec["contention_cycles"] = int(rtl.get("contention_cycles", 0))
            rec["achieved_rate_bps"] = rtl.get("achieved_rate_bps")
            rec["rate_error_pct"] = rtl.get("rate_error_pct")
            rec["sim_elapsed_s"] = rtl.get("sim_elapsed_s")
            rec["failure_reason"] = rtl.get("failure_reason")
            rec["details"] = rtl.get("details", {})

    # Compute category breakdowns
    summary_by_cat: Dict[str, Dict[str, int]] = {}
    for cat in ("tx_only", "rx_only", "bidirectional"):
        items = [r for r in records.values() if r["category"] == cat]
        summary_by_cat[cat] = {
            "total": len(items),
            "compile_pass": sum(1 for r in items if r["compile_pass"]),
            "compiler_refusals": sum(1 for r in items if not r["compile_pass"]),
            "rtl_pass": sum(1 for r in items if r["rtl_pass"]),
            "silent_wrong_accepts": sum(r["silent_wrong_accepts"] for r in items),
        }

    all_items = list(records.values())
    return {
        "attempt_dir": attempt_dir.name,
        "specs_sha256": specs_sha,
        "total": len(all_items),
        "compile_pass": sum(1 for r in all_items if r["compile_pass"]),
        "compiler_refusals": sum(1 for r in all_items if not r["compile_pass"]),
        "rtl_pass": sum(1 for r in all_items if r["rtl_pass"]),
        "silent_wrong_accepts": sum(r["silent_wrong_accepts"] for r in all_items),
        "by_category": summary_by_cat,
        "protocols": [records[p["id"]] for p in protos],
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="BRAAVOS v0.4.1 Blind External Programmer Judge Harness")
    ap.add_argument("--attempt-dir", required=True, help="Directory containing <protocol_id>.bproto files")
    ap.add_argument("--out", default=None, help="Optional JSON output path")
    ap.add_argument("--protocol", action="append", default=None, help="Filter to specific protocol ID(s)")
    ap.add_argument("--workers", type=int, default=6, help="Parallel simulation workers")
    args = ap.parse_args()

    adir = Path(args.attempt_dir)
    if not adir.is_absolute():
        adir = (BENCH_DIR / adir).resolve() if (BENCH_DIR / adir).exists() else adir.resolve()

    res = evaluate_submission_dir(adir, only_protocols=args.protocol, max_workers=args.workers)
    print("=" * 88)
    print(f"BLIND JUDGE RESULTS: {res['attempt_dir']}  (specs SHA-256: {res['specs_sha256'][:16]}...)")
    print("=" * 88)
    for r in res["protocols"]:
        status = "PASS" if r["rtl_pass"] else ("REFUSED" if not r["compile_pass"] else "FAIL")
        words = f"{r['vliw_words']:2d}w" if r["vliw_words"] is not None else "--"
        rate_s = f"{r['achieved_rate_bps']:.0f}/{r['requested_rate_bps']}" if r["achieved_rate_bps"] else "--"
        print(
            f"  [{status:7s}] {r['id']:30s} | {r['category']:13s} | {words:4s} | "
            f"swa={r['silent_wrong_accepts']} | rate={rate_s}"
        )
        if not r["rtl_pass"] and r["failure_reason"]:
            first_line = r["failure_reason"].splitlines()[0][:110]
            print(f"             -> {first_line}")
    print("-" * 88)
    print(
        f"TOTAL: compile={res['compile_pass']}/{res['total']} | refusals={res['compiler_refusals']} | "
        f"RTL PASS={res['rtl_pass']}/{res['total']} | silent_wrong_accepts={res['silent_wrong_accepts']}"
    )
    for cat, st in res["by_category"].items():
        print(f"  {cat:14s}: compile={st['compile_pass']}/{st['total']}  RTL={st['rtl_pass']}/{st['total']}  swa={st['silent_wrong_accepts']}")
    print("=" * 88)

    if args.out:
        Path(args.out).write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    return 0 if res["rtl_pass"] == res["total"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
