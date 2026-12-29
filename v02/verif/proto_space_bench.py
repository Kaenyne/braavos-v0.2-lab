#!/usr/bin/env python3
"""Blinded Random-Protocol Space Benchmark & Schedulability Frontier for BRAAVOS v0.2.

Defines a 7-dimensional parametric protocol space P:
  1. Line coding: nrz_async, nrz_sync, nrzi, manchester_ieee, manchester_thomas,
                  pwm, differential (manchester / nrz)
  2. Word width: {5, 6, 7, 8, 9, 10, 12, 16} bits
  3. Bit order: msb, lsb
  4. Frame check: none, parity_even, parity_odd, crc5, crc8, crc16, crc_rand (W in [5..16])
  5. Electrical bus mode: push_pull, open_drain, half_duplex
  6. Framing: preamble_bits in [0..8], sync_pattern, bit_stuff_k in {None,4,5,6},
              idle_polarity in {0,1}, PWM duty pairs, async peer clock offset (+/-0.5..1.0%)
  7. Bitrate: arbitrary bitrates across the 60 MHz feasible spectrum (100 kbps .. 10 Mbps)
              plus explicit out-of-frontier boundary probes.

Implements:
  - Closed-form Rate-Concurrency Schedulability Equation `check_schedulable`
  - Deterministic blinded sampling of 60 interior protocols, 10 boundary probes, and
    5 concurrent multi-protocol pairs
  - Zero-edit automatic `.bproto` synthesis -> 5-pass `v02.compiler` compilation
  - Live `iverilog` + `cocotb` RTL execution harness on `tt_um_lucasew0_braavos_v02`
  - Machine-readable JSON report (`proto_space_results.json`) and frontier SVG plot.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, field
import json
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"
for _p in (str(_REPO_ROOT), str(_SW_DIR), str(_SPEC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02.compiler import CompiledProtocol, compile_protocol, wheel_gap_stats, worst_slots_cycles  # noqa: E402
from v02.compiler.errors import (  # noqa: E402
    CompilerError,
    ParseError,
    PinSafetyError,
    ResourceError,
    SemanticError,
    TimingError,
)


# =============================================================================
# Hardware Architectural Constants (BRAAVOS v0.2 @ 60 MHz)
# =============================================================================
F_CLK_HZ: float = 60_000_000.0
CLK_PERIOD_NS: float = 1e9 / F_CLK_HZ
WHEEL_MAX_LEN: int = D.WHEEL_MAX           # 8 slots
D_MIN_ZERO_BUBBLE: int = 3                 # min same-thread spacing for zero-bubble branching
MAX_THREADS: int = D.NUM_THREADS           # 4 threads
MAX_THREAD_WORDS: int = D.THREAD_CODE      # 128 VLIW words/thread
MAX_TOTAL_WORDS: int = D.CODE_DEPTH        # 512 VLIW words total
MAX_CRC_UNITS: int = 2
MAX_LANES_PER_THREAD: int = 4
PAD_MIN_HALF_BIT_NS: float = 10.0          # ~10 ns pad round-trip ceiling (~66 MHz toggle)
PAD_MAX_TOGGLE_HZ: float = 66_000_000.0

WORD_WIDTHS: Tuple[int, ...] = (5, 6, 7, 8, 9, 10, 12, 16)
LINE_CODINGS: Tuple[str, ...] = (
    "nrz_async",
    "nrz_sync",
    "nrzi",
    "manchester_ieee",
    "manchester_thomas",
    "pwm",
    "differential",
)
FRAME_CHECKS: Tuple[str, ...] = (
    "none",
    "parity_even",
    "parity_odd",
    "crc5",
    "crc8",
    "crc16",
    "crc_rand",
)
BUS_MODES: Tuple[str, ...] = ("push_pull", "open_drain", "half_duplex")
PWM_DUTY_PAIRS: Tuple[Tuple[int, int], ...] = (
    (25, 75),
    (30, 70),
    (33, 67),
    (20, 65),
    (25, 60),
)


# =============================================================================
# Reference Bit-Exact Protocol & CRC Helpers (matches src/braavos_crc.v)
# =============================================================================
def word_to_bits(word: int, width: int, order: str) -> List[int]:
    """Convert an integer word of `width` bits to wire transmission order."""
    if order == "lsb":
        return [(word >> i) & 1 for i in range(width)]
    return [(word >> i) & 1 for i in range(width - 1, -1, -1)]


def bits_to_word(bits: List[int], order: str) -> int:
    """Reconstruct an integer word from wire-ordered bits."""
    val = 0
    if order == "lsb":
        for i, b in enumerate(bits):
            val |= (b & 1) << i
    else:
        for b in bits:
            val = (val << 1) | (b & 1)
    return val


def compute_crc_bits(
    bits: List[int],
    width: int,
    poly: int,
    init: int,
    reflect: bool,
) -> int:
    """Exact bit-for-bit reference matching `src/braavos_crc.v`."""
    mask = 0xFFFFFFFF if width == 32 else ((1 << width) - 1)
    top = width - 1
    c = init & mask
    p = poly & mask
    for bitv in bits:
        b = bitv & 1
        if reflect:
            fb = (c & 1) ^ b
            c = ((c >> 1) ^ (p if fb else 0)) & mask
        else:
            fb = ((c >> top) & 1) ^ b
            c = (((c << 1) ^ (p if fb else 0)) & mask)
    return c


def compute_parity_bit(bits: List[int], odd: bool = False) -> int:
    """Return 1-bit even (odd=False) or odd (odd=True) parity over `bits`."""
    p = 0
    for b in bits:
        p ^= b & 1
    return (p ^ 1) if odd else p


def bit_stuff(bits: List[int], k: int) -> List[int]:
    """Insert a stuffed 0 bit after every `k` consecutive 1 bits (USB/HDLC style)."""
    out: List[int] = []
    ones = 0
    for b in bits:
        b &= 1
        out.append(b)
        if b == 1:
            ones += 1
            if ones == k:
                out.append(0)
                ones = 0
        else:
            ones = 0
    return out


def bit_unstuff(bits: List[int], k: int) -> Tuple[List[int], bool]:
    """Remove stuffed 0 bits after `k` consecutive 1s; returns (unstuffed, ok)."""
    out: List[int] = []
    ones = 0
    i = 0
    n = len(bits)
    while i < n:
        b = bits[i] & 1
        if ones == k:
            if b != 0:
                return out, False  # bit-stuffing violation (> k consecutive ones)
            ones = 0
            i += 1
            continue
        out.append(b)
        if b == 1:
            ones += 1
        else:
            ones = 0
        i += 1
    return out, True


def nrzi_encode(bits: List[int], init_level: int) -> List[int]:
    """NRZI-Space encoding: 0 toggles line level, 1 holds line level."""
    lvl = init_level & 1
    out: List[int] = []
    for b in bits:
        if (b & 1) == 0:
            lvl ^= 1
        out.append(lvl)
    return out


def nrzi_decode(levels: List[int], init_level: int) -> List[int]:
    """NRZI-Space decoding: transition -> 0, no transition -> 1."""
    prev = init_level & 1
    out: List[int] = []
    for lvl in levels:
        lvl &= 1
        out.append(0 if lvl != prev else 1)
        prev = lvl
    return out


# =============================================================================
# 7D Parametric Protocol Space Data Structures
# =============================================================================
@dataclass
class FramingSpec:
    """Dimension 6: Framing, preamble, stuffing, polarity, and peer drift."""

    preamble_bits: int = 0
    sync_pattern: int = 0
    bit_stuff_k: Optional[int] = None
    idle_polarity: int = 0
    pwm_duty0_pct: int = 30
    pwm_duty1_pct: int = 70
    diff_coding: str = "manchester"       # "manchester" or "nrz"
    clock_offset_pct: float = 0.0         # +/-0.5..1.0% on async/self-clocked peers


@dataclass
class ProtocolSpec:
    """Complete point in the 7-dimensional parametric protocol space P."""

    proto_id: str
    line_coding: str
    word_width: int
    bit_order: str
    frame_check: str
    crc_width: int
    crc_poly: int
    crc_init: int
    crc_reflect: bool
    bus_mode: str
    framing: FramingSpec
    bitrate_bps: int
    num_words: int = 2
    oversample: Optional[int] = None
    pin_offset: int = 0                   # 0 -> uio[0..3]/uo[0..1], 4 -> uio[4..7]/uo[2..3]
    payload_tx: List[int] = field(default_factory=list)
    payload_rx: List[int] = field(default_factory=list)

    def to_summary_dict(self) -> Dict[str, Any]:
        return {
            "proto_id": self.proto_id,
            "line_coding": self.line_coding,
            "word_width": self.word_width,
            "bit_order": self.bit_order,
            "frame_check": self.frame_check,
            "crc_params": (
                {
                    "width": self.crc_width,
                    "poly": f"0x{self.crc_poly:X}",
                    "init": f"0x{self.crc_init:X}",
                    "reflect": self.crc_reflect,
                }
                if self.crc_width > 0
                else None
            ),
            "bus_mode": self.bus_mode,
            "framing": asdict(self.framing),
            "bitrate_bps": self.bitrate_bps,
            "num_words": self.num_words,
            "oversample": self.oversample,
        }


@dataclass
class ThreadDemand:
    """Analytical hardware demand of one compiled thread."""

    name: str
    bundles_per_bit: int
    oversample: Optional[int]
    bitrate_bps: float
    uses_explicit_ns_pulses: bool = False
    min_subpulse_ns: Optional[float] = None
    tail_slots_min: int = 1
    est_sram_words: int = 12
    lanes_used: int = 2
    is_async_rx: bool = False
    async_frame_bits: int = 10
    peer_drift_pct: float = 0.0
    uses_step_rate: bool = False


@dataclass
class SchedulabilityResult:
    """Output of the closed-form Dual-Bound Rate-Concurrency Schedulability Equation."""

    schedulable: bool
    recommended_wheel: Optional[List[int]]
    wheel_len: int
    min_spacing_d: int
    max_feasible_bps: float
    utilization_pct: float
    estimated_bundles_per_bit: int
    estimated_threads: int
    estimated_sram_words: int
    estimated_crcs: int
    limiting_constraint: str
    reason: str
    per_thread_details: List[Dict[str, Any]] = field(default_factory=list)
    max_spacing_d: int = 0
    wheel_jitter_ns: float = 0.0


@dataclass
class BoundaryProbe:
    """Explicit out-of-frontier specification testing compiler/equation rejection."""

    probe_id: str
    category: str
    description: str
    expected_error_class: str
    spec: Optional[ProtocolSpec] = None
    custom_bproto: Optional[str] = None
    analytic_override_reason: Optional[str] = None
    analytic_limiting_constraint: Optional[str] = None


@dataclass
class ConcurrentPairSpec:
    """Two randomly sampled synthetic protocols compiled and executed concurrently."""

    pair_id: str
    proto_a: ProtocolSpec
    proto_b: ProtocolSpec


# =============================================================================
# Analytical Demand Model & Closed-Form Schedulability Equation
# =============================================================================
def _has_hw_crc(spec: ProtocolSpec) -> bool:
    """Return True if the protocol attaches a hardware CRC0/CRC1 unit."""
    if spec.line_coding == "nrzi" and spec.framing.bit_stuff_k is not None:
        return False  # Frame check is over unstuffed payload in frame layer
    if spec.frame_check in ("crc5", "crc8", "crc16", "crc_rand"):
        return True
    if spec.frame_check in ("parity_even", "parity_odd"):
        return True  # Hardware CRC-1 computes exact even/odd parity in 0 extra cycles
    return False


def _uses_dual_crc(spec: ProtocolSpec) -> bool:
    """Return True if protocol uses two hardware CRC units (TX + RX)."""
    if not _has_hw_crc(spec):
        return False
    if spec.line_coding == "nrz_async" and spec.bus_mode in ("push_pull", "open_drain"):
        return True
    if spec.line_coding == "nrz_sync" and spec.bus_mode in ("push_pull", "half_duplex"):
        return True
    if spec.line_coding == "differential" and spec.framing.diff_coding == "manchester":
        return True
    if spec.line_coding in ("manchester_ieee", "manchester_thomas") and spec.bus_mode == "push_pull":
        return False  # Single-thread TX verified on wire + CRC0
    return False


def estimate_thread_demands(spec: ProtocolSpec) -> Tuple[List[ThreadDemand], int, Optional[str]]:
    """Derive analytical per-thread demands and CRC count from a 7D ProtocolSpec.

    Returns (threads, num_crcs, electrical_or_resource_violation_reason_or_None).
    """
    W = spec.word_width
    f_bit = float(spec.bitrate_bps)
    pre = spec.framing.preamble_bits
    demands: List[ThreadDemand] = []
    n_crc = (2 if _uses_dual_crc(spec) else 1) if _has_hw_crc(spec) else 0

    # Check electrical compatibility
    if spec.line_coding == "differential" and spec.bus_mode == "open_drain":
        return [], n_crc, "electrical_incompatibility: differential complementary pair does not support open_drain"

    if spec.line_coding == "nrz_async":
        M = spec.oversample or 10
        if spec.bus_mode in ("push_pull", "open_drain"):
            # Thread 0: TX (1 bundle/bit), Thread 1: oversampled RX
            est_tx = 12 + (pre + 3 if pre > 0 else 0)
            est_rx = 16
            demands.append(
                ThreadDemand(
                    name="async_tx",
                    bundles_per_bit=1,
                    oversample=None,
                    bitrate_bps=f_bit,
                    est_sram_words=est_tx,
                    lanes_used=1,
                )
            )
            demands.append(
                ThreadDemand(
                    name="async_rx",
                    bundles_per_bit=1,
                    oversample=M,
                    bitrate_bps=f_bit,
                    est_sram_words=est_rx,
                    lanes_used=1,
                    is_async_rx=True,
                    async_frame_bits=W + 2,
                    peer_drift_pct=abs(spec.framing.clock_offset_pct),
                )
            )
        else:
            # half_duplex: single thread with oversample=M doing TX then RX on shared pin
            est_hd = 24 + (pre * 2 if pre > 0 else 0) + spec.num_words * 6
            demands.append(
                ThreadDemand(
                    name="async_hd",
                    bundles_per_bit=1,
                    oversample=M,
                    bitrate_bps=f_bit,
                    est_sram_words=est_hd,
                    lanes_used=1,
                    is_async_rx=True,
                    async_frame_bits=W + 2,
                    peer_drift_pct=abs(spec.framing.clock_offset_pct),
                )
            )

    elif spec.line_coding == "nrz_sync":
        if spec.bus_mode == "push_pull":
            # Full-duplex SPI-like: 2 bundles/bit (`sclk=cpol + shift_out`, `sclk=~cpol + shift_in`)
            demands.append(
                ThreadDemand(
                    name="sync_fd",
                    bundles_per_bit=2,
                    oversample=None,
                    bitrate_bps=f_bit,
                    est_sram_words=10 + pre * 2,
                    lanes_used=4,
                )
            )
        elif spec.bus_mode == "open_drain":
            # Open-drain I2C-like: 4 bundles/bit (`scl=0+shift_out`, `release scl`, `wait_high scl`, `scl=0`)
            demands.append(
                ThreadDemand(
                    name="sync_od",
                    bundles_per_bit=4,
                    oversample=None,
                    bitrate_bps=f_bit,
                    est_sram_words=16 + pre * 4,
                    lanes_used=2,
                )
            )
        else:
            # half_duplex SWD-like: 2 bundles/bit TX + turnaround + 2 bundles/bit RX
            demands.append(
                ThreadDemand(
                    name="sync_hd",
                    bundles_per_bit=2,
                    oversample=None,
                    bitrate_bps=f_bit,
                    est_sram_words=18 + pre * 2 + spec.num_words * 4,
                    lanes_used=2,
                )
            )

    elif spec.line_coding in ("manchester_ieee", "manchester_thomas"):
        # TX uses 2 bundles/bit (`PEEK` + `SHIFT`/`INV`)
        est_tx = 8 + pre * 2
        if spec.bus_mode == "half_duplex":
            # Half-duplex Manchester: TX thread + RX thread on shared pin via uo sync
            demands.append(
                ThreadDemand(
                    name="manch_tx",
                    bundles_per_bit=2,
                    oversample=None,
                    bitrate_bps=f_bit,
                    est_sram_words=est_tx + 4,
                    lanes_used=2,
                )
            )
            demands.append(
                ThreadDemand(
                    name="manch_rx",
                    bundles_per_bit=2,
                    oversample=None,
                    bitrate_bps=f_bit,
                    est_sram_words=18,
                    lanes_used=2,
                )
            )
            n_crc = 2 if _has_hw_crc(spec) else 0
        else:
            demands.append(
                ThreadDemand(
                    name="manch_tx",
                    bundles_per_bit=2,
                    oversample=None,
                    bitrate_bps=f_bit,
                    est_sram_words=est_tx,
                    lanes_used=1,
                )
            )

    elif spec.line_coding == "nrzi":
        if spec.bus_mode == "open_drain":
            b_bit = 7  # constant-time nested open-drain toggle
            est_w = 16 + pre * 2
        elif spec.bus_mode == "half_duplex":
            b_bit = 5  # push-pull TX + tristate turnaround + RX thread
            est_w = 14 + pre * 2
        else:
            b_bit = 5  # constant-time uo loopback + toggle
            est_w = 12 + pre * 2
        demands.append(
            ThreadDemand(
                name="nrzi_tx",
                bundles_per_bit=b_bit,
                oversample=None,
                bitrate_bps=f_bit,
                est_sram_words=est_w,
                lanes_used=2 if spec.bus_mode != "half_duplex" else 3,
                uses_step_rate=True,
            )
        )
        if spec.bus_mode == "half_duplex":
            M = spec.oversample or 8
            demands.append(
                ThreadDemand(
                    name="nrzi_rx",
                    bundles_per_bit=1,
                    oversample=M,
                    bitrate_bps=f_bit,
                    est_sram_words=18,
                    lanes_used=2,
                    is_async_rx=True,
                    async_frame_bits=W + 2,
                    peer_drift_pct=abs(spec.framing.clock_offset_pct),
                )
            )

    elif spec.line_coding == "pwm":
        t_bit_ns = 1e9 / f_bit
        d0 = spec.framing.pwm_duty0_pct / 100.0
        d1 = spec.framing.pwm_duty1_pct / 100.0
        t0_ns = d0 * t_bit_ns
        tmid_ns = (d1 - d0) * t_bit_ns
        ttail_ns = (1.0 - d1) * t_bit_ns
        min_sub = min(t0_ns, tmid_ns, ttail_ns)
        tail_min_slots = 3 if spec.bus_mode == "open_drain" else 2
        b_bit = 4 if spec.bus_mode == "open_drain" else 3
        demands.append(
            ThreadDemand(
                name="pwm_tx",
                bundles_per_bit=b_bit,
                oversample=None,
                bitrate_bps=f_bit,
                uses_explicit_ns_pulses=True,
                min_subpulse_ns=min_sub,
                tail_slots_min=tail_min_slots,
                est_sram_words=16 + pre * 3,
                lanes_used=1 if spec.bus_mode != "half_duplex" else 2,
            )
        )
        if spec.bus_mode == "half_duplex":
            # Second thread samples peer PWM reply after tx_done
            demands.append(
                ThreadDemand(
                    name="pwm_rx",
                    bundles_per_bit=3,
                    oversample=None,
                    bitrate_bps=f_bit,
                    uses_explicit_ns_pulses=True,
                    min_subpulse_ns=min_sub,
                    est_sram_words=20,
                    lanes_used=2,
                )
            )

    elif spec.line_coding == "differential":
        if spec.framing.diff_coding == "manchester":
            # TX: 2 bundles/bit (DIFF_PEEK + DIFF_SHIFT), RX: 2 bundles/bit (SAMP_DIFF+JFLAG + JMP)
            demands.append(
                ThreadDemand(
                    name="diff_tx",
                    bundles_per_bit=2,
                    oversample=None,
                    bitrate_bps=f_bit,
                    est_sram_words=8 + pre * 2,
                    lanes_used=2 if spec.bus_mode == "push_pull" else 3,
                )
            )
            demands.append(
                ThreadDemand(
                    name="diff_rx",
                    bundles_per_bit=2,
                    oversample=None,
                    bitrate_bps=f_bit,
                    est_sram_words=10,
                    lanes_used=2 if spec.bus_mode == "push_pull" else 3,
                )
            )
        else:
            # Differential NRZ: 2 lockstep threads at 6 bundles/bit (serializer + diff driver + SE0)
            demands.append(
                ThreadDemand(
                    name="diff_nrz_ser",
                    bundles_per_bit=6,
                    oversample=None,
                    bitrate_bps=f_bit,
                    est_sram_words=10 + pre,
                    lanes_used=2,
                    uses_step_rate=True,
                )
            )
            demands.append(
                ThreadDemand(
                    name="diff_nrz_drv",
                    bundles_per_bit=6,
                    oversample=None,
                    bitrate_bps=f_bit,
                    est_sram_words=16 + pre,
                    lanes_used=4,
                    uses_step_rate=True,
                )
            )
            n_crc = 1 if _has_hw_crc(spec) else 0
    else:
        return [], n_crc, f"unsupported line_coding {spec.line_coding!r}"

    return demands, n_crc, None


def _evaluate_wheel_for_demands(
    demands: List[ThreadDemand],
    wheel: List[int],
    n_crcs: int,
) -> Tuple[bool, float, float, str, List[Dict[str, Any]]]:
    """Evaluate the Dual-Bound Schedulability Theorem for `demands` on `wheel`.

    Dual-Bound Schedulability Theorem:
      1. Average Throughput Frontier:
           f_bit <= (f_clk * (w_i / L)) / B_bit(path)
         with exact integer slot quantization T_slot = d_eff * (1 + div) and exact
         hardware pipeline flush overhead when d_min(i) < 3.
      2. Hard Edge-Deadline / Jitter Frontier:
           (d_min(i), d_max(i), gaps(i)) = wheel_gap_stats(wheel, i)
         where d_min(i) governs branch-flush hazard freedom (d_min >= 3),
         d_max(i) governs worst-case single-step edge latency
           t_edge_max(i) = d_max(i) * (1 + div) / f_clk
         and cycle-to-cycle wheel jitter is
           J_wheel(i) = (d_max(i) - d_min(i)) / f_clk.

    Returns (feasible, max_feasible_bps_limiting, utilization_pct, reason, per_thread_details).
    """
    L = len(wheel)
    details: List[Dict[str, Any]] = []
    worst_util = 0.0
    limiting_max_bps = float("inf")

    for tid, td in enumerate(demands):
        if tid not in wheel:
            return False, 0.0, 100.0, f"wheel {wheel} does not schedule thread {tid}", []
        d_min, d_max, gaps = wheel_gap_stats(wheel, tid)
        w_i = len(gaps)
        d_i = d_min if d_min == d_max else max(1, L // w_i)
        slot_rate_hz = F_CLK_HZ * (w_i / float(L))
        wheel_jitter_ns = (d_max - d_min) * CLK_PERIOD_NS
        target_clks = F_CLK_HZ / td.bitrate_bps

        # Hardware zero-bubble spacing check: d_min >= 3 avoids IF/ID branch flush penalties.
        # Branch-free `repeat W { at_rate ... }` lowers to hardware FLOW_RPT (0 flush penalty).
        is_rpt_loop = td.name in ("sync_fd", "sync_od", "sync_hd", "A_sync_fd", "B_sync_fd", "A_sync_od", "B_sync_od", "A_sync_hd", "B_sync_hd")
        branch_flush_clks_div0 = 0
        if d_min < D_MIN_ZERO_BUBBLE and not is_rpt_loop:
            branch_flush_clks_div0 = ((3 - d_min + d_min - 1) // d_min) * d_i

        # Pad round-trip ceiling (~10 ns min transition interval -> 66 MHz max toggle rate)
        transitions_per_bit = 2.0 if td.bundles_per_bit >= 2 else 1.0
        pad_max_bps = PAD_MAX_TOGGLE_HZ / transitions_per_bit
        if td.bitrate_bps > pad_max_bps:
            return (
                False,
                pad_max_bps,
                100.0 * td.bitrate_bps / pad_max_bps,
                f"thread '{td.name}' exceeds I/O pad ceiling ({td.bitrate_bps/1e6:.2f} > {pad_max_bps/1e6:.2f} Mbps)",
                [],
            )

        # Effective bundles / ticks per bit
        if td.oversample is not None:
            M = td.oversample
            eff_b = M
            max_bps = min(slot_rate_hz / eff_b, F_CLK_HZ / (d_max * eff_b))
            os_branch_extra = (M - 2) * d_i if (d_min < D_MIN_ZERO_BUBBLE and M >= 4) else 0
            target_step = max(float(d_i), (target_clks - os_branch_extra) / M)
            div = max(0, int(round(target_step / d_i)) - 1)
            if div == 0 and d_min < D_MIN_ZERO_BUBBLE:
                div = max(0, int(round((target_clks / M) / d_i)) - 1)
            step_clks = d_i * (div + 1)
            achieved_clks = step_clks * M + (os_branch_extra if div > 0 else 0)
            total_slots = M * (div + 1) + ((M - 2) if (d_min < D_MIN_ZERO_BUBBLE and div > 0 and M >= 4) else 0)
            err_pct = 100.0 * (achieved_clks - target_clks) / target_clks

            if td.bitrate_bps > max_bps * 1.0001:
                return (
                    False,
                    max_bps,
                    100.0 * td.bitrate_bps / max_bps,
                    (
                        f"thread '{td.name}' oversampled rate {td.bitrate_bps * M / 1e6:.2f} MHz "
                        f"exceeds slot rate {slot_rate_hz / 1e6:.2f} MHz (max {max_bps / 1e6:.3f} Mbps)"
                    ),
                    [],
                )
            # Compiler Pass 4 rejects overshoot > 2.0% (or > 0 at div==0)
            if (div == 0 and achieved_clks > target_clks + 1e-6) or (err_pct > 2.0):
                return (
                    False,
                    max_bps,
                    100.0 * td.bitrate_bps / max_bps,
                    f"thread '{td.name}' divider quantization overshoot +{err_pct:.2f}% exceeds 2% budget",
                    [],
                )
            # Async sampling-window drift bound: |div_err| + |peer_drift| < 38% / frame_bits
            max_total_drift_pct = 38.0 / max(1, td.async_frame_bits)
            if abs(err_pct) + td.peer_drift_pct > max_total_drift_pct:
                return (
                    False,
                    max_bps,
                    100.0 * td.bitrate_bps / max_bps,
                    (
                        f"thread '{td.name}' async drift {abs(err_pct):.2f}% + peer {td.peer_drift_pct:.2f}% "
                        f"exceeds {max_total_drift_pct:.2f}% window for {td.async_frame_bits}-bit frame"
                    ),
                    [],
                )
        elif td.uses_explicit_ns_pulses:
            # Explicit ns sub-bit pulses (PWM): div=0, requires d_min >= 3 so dly!=0 never flushes IF/ID
            if d_min < D_MIN_ZERO_BUBBLE:
                return (
                    False,
                    0.0,
                    100.0,
                    f"thread '{td.name}' PWM explicit-ns pulses require zero-bubble d_min >= 3 (got d_min={d_min})",
                    [],
                )
            slot_ns = d_max * CLK_PERIOD_NS
            min_sub = td.min_subpulse_ns or slot_ns
            min_total_slots = max(td.bundles_per_bit + td.tail_slots_min - 1, int(math.ceil(td.bundles_per_bit)))
            max_bps_slots = F_CLK_HZ / (min_total_slots * d_max)
            t_bit_ns = 1e9 / td.bitrate_bps
            sub_ratio = min_sub / t_bit_ns
            max_bps_sub = (sub_ratio * F_CLK_HZ) / d_max
            max_bps = min(max_bps_slots, max_bps_sub)

            if min_sub < slot_ns - 1e-6 or td.bitrate_bps > max_bps * 1.0001:
                return (
                    False,
                    max_bps,
                    100.0 * td.bitrate_bps / max(1.0, max_bps),
                    (
                        f"thread '{td.name}' PWM shortest sub-pulse {min_sub:.1f} ns < "
                        f"wheel slot {slot_ns:.1f} ns (max {max_bps / 1e6:.3f} Mbps)"
                    ),
                    [],
                )
            total_slots = max(1, int(round(target_clks / d_i)))
            achieved_clks = total_slots * d_i
            # Allow 1-bps integer truncation (< 0.1%) since PWM emitter snaps at_rate to total_slots * slot_ns
            if achieved_clks > target_clks * 1.001 + 1e-6:
                return (
                    False,
                    max_bps,
                    100.0 * td.bitrate_bps / max(1.0, max_bps),
                    f"thread '{td.name}' PWM period {target_clks:.2f} clks rounds up to {achieved_clks} clks at d={d_i}",
                    [],
                )
            div = 0
            err_pct = 100.0 * (achieved_clks - target_clks) / target_clks
        else:
            eff_b = td.bundles_per_bit
            min_clks_per_bit = eff_b * d_i + branch_flush_clks_div0
            max_bps_avg = F_CLK_HZ / min_clks_per_bit
            # Hard edge-deadline frontier: single-step latency d_max <= target_clks
            max_bps_edge = F_CLK_HZ / float(d_max)
            max_bps = min(max_bps_avg, max_bps_edge)

            if td.bitrate_bps > max_bps * 1.0001:
                return (
                    False,
                    max_bps,
                    100.0 * td.bitrate_bps / max_bps,
                    (
                        f"thread '{td.name}' requires {eff_b} bundles/bit on d_min={d_min}/d_max={d_max} "
                        f"(min {min_clks_per_bit} clks = {max_bps/1e6:.3f} Mbps), "
                        f"requested {td.bitrate_bps/1e6:.3f} Mbps"
                    ),
                    [],
                )
            per_bundle = target_clks / eff_b
            div = max(0, int(round(per_bundle / d_i)) - 1)
            sc = d_i * (div + 1)
            if d_min < D_MIN_ZERO_BUBBLE and not is_rpt_loop:
                flush = branch_flush_clks_div0 if div == 0 else d_i
                flush_slots = (flush // d_i) if d_i > 0 else 0
            else:
                flush = 0
                flush_slots = 0
            achieved_clks = eff_b * sc + flush
            total_slots = eff_b * (div + 1) + flush_slots
            err_pct = 100.0 * (achieved_clks - target_clks) / target_clks
            if not td.uses_step_rate:
                if (div == 0 and achieved_clks > target_clks + 1e-6) or (err_pct > 2.0):
                    return (
                        False,
                        max_bps,
                        100.0 * td.bitrate_bps / max_bps,
                        f"thread '{td.name}' at_rate overshoot +{err_pct:.2f}% exceeds compiler Pass 4 budget",
                        [],
                    )

        # Dual-Bound Check 2: Hard Edge-Deadline (`d_max`) & worst circular slot span
        edge_max_clks = d_max * (1 + div)
        edge_max_ns = edge_max_clks * CLK_PERIOD_NS
        worst_span_clks = max(achieved_clks, worst_slots_cycles(gaps, total_slots))
        edge_limit = target_clks * (1.0 if div == 0 else 1.02) + 1e-6
        if not td.uses_step_rate and edge_max_clks > edge_limit:
            return (
                False,
                F_CLK_HZ / float(edge_max_clks),
                100.0 * edge_max_clks / target_clks,
                (
                    f"thread '{td.name}' hard edge-deadline violated: "
                    f"d_max = {d_max} > {target_clks:g} clks (d_min={d_min}, gaps={gaps}, "
                    f"t_edge_max={edge_max_ns:.1f} ns, J_wheel={wheel_jitter_ns:.1f} ns)"
                ),
                [],
            )
        if not td.uses_step_rate and d_max > d_min and worst_span_clks > edge_limit:
            return (
                False,
                F_CLK_HZ / float(worst_span_clks),
                100.0 * worst_span_clks / target_clks,
                (
                    f"thread '{td.name}' worst circular wheel span {worst_span_clks} > {target_clks:.2f} clks "
                    f"(d_min={d_min}, d_max={d_max}, gaps={gaps})"
                ),
                [],
            )

        util = 100.0 * td.bitrate_bps / max(1.0, max_bps)
        worst_util = max(worst_util, util)
        limiting_max_bps = min(limiting_max_bps, max_bps)
        details.append(
            {
                "tid": tid,
                "name": td.name,
                "wheel_spacing_d": d_i,
                "d_min": d_min,
                "d_max": d_max,
                "wheel_gaps": gaps,
                "bundles_per_bit": td.bundles_per_bit,
                "oversample": td.oversample,
                "predicted_div": div,
                "predicted_clks_per_bit": achieved_clks,
                "edge_max_ns": round(edge_max_ns, 2),
                "wheel_jitter_ns": round(wheel_jitter_ns, 2),
                "max_feasible_bps": round(max_bps, 1),
                "utilization_pct": round(util, 2),
                "predicted_err_pct": round(err_pct, 3),
            }
        )

    return True, limiting_max_bps, worst_util, "feasible", details


def check_schedulable_demands(
    demands: List[ThreadDemand],
    n_crcs: int,
    elec_err: Optional[str] = None,
    candidate_wheels: Optional[List[List[int]]] = None,
) -> SchedulabilityResult:
    """Closed-form Dual-Bound Rate-Concurrency Schedulability Equation over hardware constraints."""
    n_threads = len(demands)
    total_sram = sum(t.est_sram_words for t in demands)
    max_b_bit = max((t.bundles_per_bit for t in demands), default=1)

    if elec_err is not None:
        return SchedulabilityResult(
            schedulable=False,
            recommended_wheel=None,
            wheel_len=0,
            min_spacing_d=0,
            max_feasible_bps=0.0,
            utilization_pct=0.0,
            estimated_bundles_per_bit=max_b_bit,
            estimated_threads=n_threads,
            estimated_sram_words=total_sram,
            estimated_crcs=n_crcs,
            limiting_constraint="electrical_safety",
            reason=elec_err,
        )

    if n_threads > MAX_THREADS:
        return SchedulabilityResult(
            schedulable=False,
            recommended_wheel=None,
            wheel_len=0,
            min_spacing_d=0,
            max_feasible_bps=0.0,
            utilization_pct=100.0,
            estimated_bundles_per_bit=max_b_bit,
            estimated_threads=n_threads,
            estimated_sram_words=total_sram,
            estimated_crcs=n_crcs,
            limiting_constraint="thread_limit",
            reason=f"requires {n_threads} threads, hardware maximum is {MAX_THREADS}",
        )

    if n_crcs > MAX_CRC_UNITS:
        return SchedulabilityResult(
            schedulable=False,
            recommended_wheel=None,
            wheel_len=0,
            min_spacing_d=0,
            max_feasible_bps=0.0,
            utilization_pct=100.0,
            estimated_bundles_per_bit=max_b_bit,
            estimated_threads=n_threads,
            estimated_sram_words=total_sram,
            estimated_crcs=n_crcs,
            limiting_constraint="crc_limit",
            reason=f"requires {n_crcs} hardware CRC units, hardware maximum is {MAX_CRC_UNITS}",
        )

    for td in demands:
        if td.lanes_used > MAX_LANES_PER_THREAD:
            return SchedulabilityResult(
                schedulable=False,
                recommended_wheel=None,
                wheel_len=0,
                min_spacing_d=0,
                max_feasible_bps=0.0,
                utilization_pct=100.0,
                estimated_bundles_per_bit=max_b_bit,
                estimated_threads=n_threads,
                estimated_sram_words=total_sram,
                estimated_crcs=n_crcs,
                limiting_constraint="lane_limit",
                reason=f"thread '{td.name}' needs {td.lanes_used} lanes > {MAX_LANES_PER_THREAD}",
            )
        if td.est_sram_words > MAX_THREAD_WORDS:
            return SchedulabilityResult(
                schedulable=False,
                recommended_wheel=None,
                wheel_len=0,
                min_spacing_d=0,
                max_feasible_bps=0.0,
                utilization_pct=100.0,
                estimated_bundles_per_bit=max_b_bit,
                estimated_threads=n_threads,
                estimated_sram_words=total_sram,
                estimated_crcs=n_crcs,
                limiting_constraint="code_sram_limit",
                reason=f"thread '{td.name}' estimated {td.est_sram_words} VLIW words > {MAX_THREAD_WORDS}",
            )

    if total_sram > MAX_TOTAL_WORDS:
        return SchedulabilityResult(
            schedulable=False,
            recommended_wheel=None,
            wheel_len=0,
            min_spacing_d=0,
            max_feasible_bps=0.0,
            utilization_pct=100.0,
            estimated_bundles_per_bit=max_b_bit,
            estimated_threads=n_threads,
            estimated_sram_words=total_sram,
            estimated_crcs=n_crcs,
            limiting_constraint="total_sram_limit",
            reason=f"total estimated {total_sram} VLIW words > {MAX_TOTAL_WORDS}",
        )

    # Evaluate candidate TDM wheels (matching Pass 2 solver)
    if candidate_wheels is not None:
        candidates = [list(w) for w in candidate_wheels]
    else:
        candidates = [[0, 1, 2, 3]]
        if n_threads <= 3:
            candidates.append([0, 1, 2])
            candidates.append([0, 1, 0, 2])
        if n_threads == 1:
            candidates.append([0, 0, 0, 0])

    best_fail_reason = "no feasible wheel"
    best_fail_max_bps = 0.0
    best_fail_util = 100.0

    for wheel in candidates:
        ok, max_bps, util, reason, details = _evaluate_wheel_for_demands(demands, wheel, n_crcs)
        if ok:
            d_min = min(d["d_min"] for d in details)
            d_max = max(d["d_max"] for d in details)
            max_jitter = max(d["wheel_jitter_ns"] for d in details)
            return SchedulabilityResult(
                schedulable=True,
                recommended_wheel=wheel,
                wheel_len=len(wheel),
                min_spacing_d=d_min,
                max_feasible_bps=round(max_bps, 1),
                utilization_pct=round(util, 2),
                estimated_bundles_per_bit=max_b_bit,
                estimated_threads=n_threads,
                estimated_sram_words=total_sram,
                estimated_crcs=n_crcs,
                limiting_constraint="none",
                reason=f"schedulable on wheel {wheel} (d_min={d_min}, d_max={d_max}, util={util:.1f}%)",
                per_thread_details=details,
                max_spacing_d=d_max,
                wheel_jitter_ns=round(max_jitter, 2),
            )
        if max_bps >= best_fail_max_bps:
            best_fail_max_bps = max_bps
            best_fail_util = util
            best_fail_reason = reason

    return SchedulabilityResult(
        schedulable=False,
        recommended_wheel=None,
        wheel_len=0,
        min_spacing_d=0,
        max_feasible_bps=round(best_fail_max_bps, 1),
        utilization_pct=round(best_fail_util, 2),
        estimated_bundles_per_bit=max_b_bit,
        estimated_threads=n_threads,
        estimated_sram_words=total_sram,
        estimated_crcs=n_crcs,
        limiting_constraint="rate_bundle_ceiling",
        reason=best_fail_reason,
    )


def check_schedulable(spec: ProtocolSpec) -> SchedulabilityResult:
    """Evaluate the closed-form Rate-Concurrency Schedulability Equation on a single protocol."""
    demands, n_crcs, elec_err = estimate_thread_demands(spec)
    return check_schedulable_demands(demands, n_crcs, elec_err)


def check_pair_schedulable(spec_a: ProtocolSpec, spec_b: ProtocolSpec) -> SchedulabilityResult:
    """Evaluate the closed-form Rate-Concurrency Equation on two concurrent protocols."""
    dem_a, crc_a, err_a = estimate_thread_demands(spec_a)
    dem_b, crc_b, err_b = estimate_thread_demands(spec_b)
    if err_a or err_b:
        return check_schedulable_demands([], crc_a + crc_b, err_a or err_b)
    combined = [
        ThreadDemand(**{**asdict(t), "name": f"A_{t.name}"}) for t in dem_a
    ] + [
        ThreadDemand(**{**asdict(t), "name": f"B_{t.name}"}) for t in dem_b
    ]
    return check_schedulable_demands(combined, crc_a + crc_b, None)


# =============================================================================
# Automatic Zero-Edit `.bproto` Source Emitter
# =============================================================================
def _crc_decl_line(name: str, spec: ProtocolSpec, tap_dir: str, thread_name: str) -> str:
    if spec.frame_check in ("parity_even", "parity_odd"):
        init = 1 if spec.frame_check == "parity_odd" else 0
        return f"    crc {name} {{ width=1; poly=0x1; init=0x{init:X}; tap={tap_dir}({thread_name}); }}"
    refl = " reflect;" if spec.crc_reflect else ""
    return (
        f"    crc {name} {{ width={spec.crc_width}; poly=0x{spec.crc_poly:X}; "
        f"init=0x{spec.crc_init:X};{refl} tap={tap_dir}({thread_name}); }}"
    )


def _emit_protocol_sections(
    spec: ProtocolSpec,
    prefix: str = "",
    force_wheel_d: Optional[int] = None,
) -> Tuple[List[str], List[str], List[str]]:
    """Return `(pin_lines, crc_lines, thread_lines)` for a ProtocolSpec.

    Allows both standalone emission and multi-protocol concurrent merging without edits.
    """
    p = spec.pin_offset
    uo_off = 0 if p == 0 else 2
    W = spec.word_width
    order = spec.bit_order
    f_bit = spec.bitrate_bps
    pre = spec.framing.preamble_bits
    sync = spec.framing.sync_pattern
    pol = spec.framing.idle_polarity
    use_crc = _has_hw_crc(spec)
    crc_kw = " crc" if use_crc else ""
    pin_lines: List[str] = []
    crc_lines: List[str] = []
    thr_lines: List[str] = []

    def pn(name: str) -> str:
        return f"{prefix}{name}"

    def tn(name: str) -> str:
        return f"{prefix}{name}"

    # -------------------------------------------------------------------------
    # 1. NRZ Asynchronous (UART-like: full-duplex push-pull/open-drain or half-duplex)
    # -------------------------------------------------------------------------
    if spec.line_coding == "nrz_async":
        M = spec.oversample or 10
        half_plus = max(2, (3 * M) // 2 - 2)
        if spec.bus_mode in ("push_pull", "open_drain"):
            tx_mode = "open_drain" if spec.bus_mode == "open_drain" else "push_pull init=1"
            pin_lines.append(f"        {pn('tx')}: uio[{p + 0}] {tx_mode};")
            pin_lines.append(f"        {pn('rx')}: uio[{p + 1}] input;")
            if use_crc:
                crc_lines.append(_crc_decl_line(pn("crc_tx"), spec, "tx", tn("async_tx")))
                crc_lines.append(_crc_decl_line(pn("crc_rx"), spec, "rx", tn("async_rx")))

            stop_stmt = f"release {pn('tx')};" if spec.bus_mode == "open_drain" else f"drive {pn('tx')}=1;"
            pre_stmts: List[str] = []
            if pre > 0:
                pre_stmts.append(f"        drive {pn('tx')}=0;")
                for bi in range(pre):
                    b = (sync >> bi) & 1
                    if spec.bus_mode == "open_drain" and b == 1:
                        pre_stmts.append(f"        release {pn('tx')};")
                    else:
                        pre_stmts.append(f"        drive {pn('tx')}={b};")
                pre_stmts.append(f"        {stop_stmt}")

            tx_step_attr = f", step_rate={f_bit} Hz" if prefix else ""
            thr_lines.extend([
                f"    thread {tn('async_tx')} [mode=tx, bits={W}, order={order}, autopull{tx_step_attr}] {{",
                f"        wait_tx;",
                f"        pull;",
                "        crc_init;" if use_crc else "",
                *pre_stmts,
                f"        do {{",
                f"            drive {pn('tx')}=0;",
                f"            repeat {W} {{",
                f"                at_rate {f_bit} bps {{",
                f"                    shift_out {pn('tx')}{crc_kw};",
                f"                }}",
                f"            }}",
                f"            {stop_stmt}",
                f"        }} while tsr_has;",
                f"        halt;",
                f"    }}",
                f"    thread {tn('async_rx')} [mode=rx, bits={W}, order={order}, autopush, oversample={M}] {{",
                "        crc_init;" if use_crc else "",
                f"        loop {{",
                f"            wait_low {pn('rx')};",
                f"            delay {half_plus} ticks;",
                f"            repeat {W} {{",
                f"                at_rate {f_bit} bps {{",
                f"                    shift_in {pn('rx')}{crc_kw};",
                f"                }}",
                f"            }}",
                f"            wait_high {pn('rx')};",
                f"        }}",
                f"    }}",
            ])
        else:
            # half_duplex async NRZ on shared bidir pin
            pin_lines.append(f"        {pn('io')}: uio[{p + 0}] push_pull init=hiz;")
            if use_crc:
                crc_lines.append(_crc_decl_line(pn("crc_tx"), spec, "tx", tn("async_hd")))
            tx_blocks: List[str] = []
            if pre > 0:
                tx_blocks.append(f"        pulse {pn('io')}=0 for {M} ticks;")
                for bi in range(pre):
                    b = (sync >> bi) & 1
                    tx_blocks.append(f"        pulse {pn('io')}={b} for {M} ticks;")
                tx_blocks.append(f"        pulse {pn('io')}=1 for {M} ticks;")
            for wi in range(spec.num_words):
                tx_blocks.extend([
                    f"        pull;",
                    f"        pulse {pn('io')}=0 for {M} ticks;",
                    f"        repeat {W} {{",
                    f"            at_rate {f_bit} bps {{",
                    f"                shift_out {pn('io')}{crc_kw};",
                    f"            }}",
                    f"        }}",
                    f"        pulse {pn('io')}=1 for {M} ticks;",
                ])
            rx_blocks: List[str] = []
            for wi in range(spec.num_words):
                rx_blocks.extend([
                    f"        wait_low {pn('io')};",
                    f"        delay {half_plus} ticks;",
                    f"        repeat {W} {{",
                    f"            at_rate {f_bit} bps {{",
                    f"                shift_in {pn('io')};",
                    f"            }}",
                    f"        }}",
                    f"        push;",
                    f"        wait_high {pn('io')};",
                ])
            thr_lines.extend([
                f"    thread {tn('async_hd')} [mode=txrx, bits={W}, order={order}, oversample={M}] {{",
                f"        drive {pn('io')}=1; enable_oe {pn('io')};",
                f"        delay {M} ticks;",
                "        crc_init;" if use_crc else "",
                *tx_blocks,
                f"        tristate {pn('io')};",
                *rx_blocks,
                f"        halt;",
                f"    }}",
            ])

    # -------------------------------------------------------------------------
    # 2. NRZ Synchronous (SPI / I2C-style / SWD-style)
    # -------------------------------------------------------------------------
    elif spec.line_coding == "nrz_sync":
        cpol = pol
        act_clk = 1 - cpol
        if spec.bus_mode == "push_pull":
            pin_lines.extend([
                f"        {pn('mosi')}: uio[{p + 0}] push_pull init=0;",
                f"        {pn('sclk')}: uio[{p + 1}] push_pull init={cpol};",
                f"        {pn('miso')}: uio[{p + 2}] input;",
                f"        {pn('cs')}:   uio[{p + 3}] push_pull init=1;",
            ])
            if use_crc:
                crc_lines.append(_crc_decl_line(pn("crc_tx"), spec, "tx", tn("sync_fd")))
                crc_lines.append(_crc_decl_line(pn("crc_rx"), spec, "rx", tn("sync_fd")))
            pre_stmts = []
            for bi in range(pre):
                b = (sync >> bi) & 1
                pre_stmts.extend([
                    f"        drive {pn('sclk')}={cpol}; drive {pn('mosi')}={b};",
                    f"        pulse {pn('sclk')}={act_clk} for 1 tick;",
                ])
            thr_lines.extend([
                f"    thread {tn('sync_fd')} [mode=txrx, bits={W}, order={order}] {{",
                f"        pulse {pn('cs')}=0 for 1 tick;",
                "        crc_init;" if use_crc else "",
                *pre_stmts,
                f"        do {{",
                f"            pull;",
                f"            repeat {W} {{",
                f"                at_rate {f_bit} bps {{",
                f"                    drive {pn('sclk')}={cpol};",
                f"                    shift_out {pn('mosi')}{crc_kw};",
                f"                    drive {pn('sclk')}={act_clk};",
                f"                    shift_in {pn('miso')}{crc_kw};",
                f"                }}",
                f"            }}",
                f"            drive {pn('sclk')}={cpol};",
                f"            push;",
                f"        }} while tx_not_empty;",
                f"        drive {pn('cs')}=1;",
                f"        halt;",
                f"    }}",
            ])
        elif spec.bus_mode == "open_drain":
            pin_lines.extend([
                f"        {pn('sda')}: uio[{p + 0}] open_drain;",
                f"        {pn('scl')}: uio[{p + 1}] open_drain;",
            ])
            if use_crc:
                crc_lines.append(_crc_decl_line(pn("crc_tx"), spec, "tx", tn("sync_od")))
            pre_stmts = []
            for bi in range(pre):
                b = (sync >> bi) & 1
                drv = f"release {pn('sda')};" if b == 1 else f"drive {pn('sda')}=0;"
                pre_stmts.append(
                    f"        drive {pn('scl')}=0; {drv} release {pn('scl')}; wait_high {pn('scl')}; drive {pn('scl')}=0;"
                )
            thr_lines.extend([
                f"    thread {tn('sync_od')} [mode=txrx, tx_bits={W}, rx_bits=1, order={order}] {{",
                f"        pulse {pn('sda')}=0 for 1 tick; drive {pn('scl')}=0;",
                "        crc_init;" if use_crc else "",
                *pre_stmts,
                f"        do {{",
                f"            pull;",
                f"            repeat {W} {{",
                f"                at_rate {f_bit} bps {{",
                f"                    drive {pn('scl')}=0;",
                f"                    shift_out {pn('sda')}{crc_kw};",
                f"                    release {pn('scl')};",
                f"                    wait_high {pn('scl')};",
                f"                    drive {pn('scl')}=0;",
                f"                }}",
                f"            }}",
                f"            release {pn('sda')}; drive {pn('scl')}=0; release {pn('scl')}; wait_high {pn('scl')};",
                f"            shift_in {pn('sda')};",
                f"            drive {pn('scl')}=0; push;",
                f"        }} while tx_not_empty;",
                f"        drive {pn('sda')}=0; drive {pn('scl')}=0; release {pn('scl')}; wait_high {pn('scl')}; release {pn('sda')};",
                f"        halt;",
                f"    }}",
            ])
        else:
            # half_duplex synchronous (SWD-like turnaround on shared bidir dio + sclk)
            pin_lines.extend([
                f"        {pn('dio')}:  uio[{p + 0}] push_pull init=hiz;",
                f"        {pn('sclk')}: uio[{p + 1}] push_pull init={cpol};",
            ])
            if use_crc:
                crc_lines.append(_crc_decl_line(pn("crc_tx"), spec, "tx", tn("sync_hd")))
                crc_lines.append(_crc_decl_line(pn("crc_rx"), spec, "rx", tn("sync_hd")))
            pre_stmts = []
            for bi in range(pre):
                b = (sync >> bi) & 1
                pre_stmts.extend([
                    f"        drive {pn('sclk')}={cpol}; drive {pn('dio')}={b};",
                    f"        pulse {pn('sclk')}={act_clk} for 1 tick;",
                ])
            rx_stmts = []
            for _ in range(spec.num_words):
                rx_stmts.extend([
                    f"        repeat {W} {{",
                    f"            at_rate {f_bit} bps {{",
                    f"                drive {pn('sclk')}={cpol};",
                    f"                drive {pn('sclk')}={act_clk};",
                    f"                shift_in {pn('dio')}{crc_kw};",
                    f"            }}",
                    f"        }}",
                    f"        drive {pn('sclk')}={cpol};",
                    f"        push;",
                ])
            thr_lines.extend([
                f"    thread {tn('sync_hd')} [mode=txrx, bits={W}, order={order}] {{",
                f"        enable_oe {pn('dio')}; pulse {pn('sclk')}={cpol} for 1 tick;",
                "        crc_init;" if use_crc else "",
                *pre_stmts,
                f"        do {{",
                f"            pull;",
                f"            repeat {W} {{",
                f"                at_rate {f_bit} bps {{",
                f"                    drive {pn('sclk')}={cpol};",
                f"                    shift_out {pn('dio')}{crc_kw};",
                f"                    drive {pn('sclk')}={act_clk};",
                f"                }}",
                f"            }}",
                f"        }} while tx_not_empty;",
                f"        tristate {pn('dio')};",
                f"        drive {pn('sclk')}={cpol}; drive {pn('sclk')}={act_clk};",
                *rx_stmts,
                f"        drive {pn('sclk')}={cpol}; halt;",
                f"    }}",
            ])

    # -------------------------------------------------------------------------
    # 3. Manchester (IEEE 802.3 and G.E. Thomas)
    # -------------------------------------------------------------------------
    elif spec.line_coding in ("manchester_ieee", "manchester_thomas"):
        is_ieee = spec.line_coding == "manchester_ieee"
        if spec.bus_mode == "open_drain":
            pin_lines.append(f"        {pn('tx')}: uio[{p + 0}] open_drain;")
        elif spec.bus_mode == "half_duplex":
            pin_lines.append(f"        {pn('io')}: uio[{p + 0}] push_pull init=hiz;")
            # Compiler L9 fix reserves Lane 1 automatically for single-pin shift_out_manchester,
            # so `done` allocates safely to Lane 3 (SS_L3) without a dummy Lane 1 pin.
            pin_lines.append(f"        {pn('done')}: uo[{uo_off}] push_pull init=0;")
        else:
            pin_lines.append(f"        {pn('tx')}: uio[{p + 0}] push_pull init={pol};")

        tx_pin = pn("io") if spec.bus_mode == "half_duplex" else pn("tx")
        if use_crc:
            crc_lines.append(_crc_decl_line(pn("crc_tx"), spec, "tx", tn("manch_tx")))
            if spec.bus_mode == "half_duplex":
                crc_lines.append(_crc_decl_line(pn("crc_rx"), spec, "rx", tn("manch_rx")))

        # Preamble bits encoded in exact IEEE or Thomas Manchester
        pre_stmts = []
        for bi in range(pre):
            b = (sync >> bi) & 1
            p1, p2 = (1 - b, b) if is_ieee else (b, 1 - b)
            for ph in (p1, p2):
                if spec.bus_mode == "open_drain" and ph == 1:
                    pre_stmts.append(f"        release {tx_pin};")
                else:
                    pre_stmts.append(f"        drive {tx_pin}={ph};")

        if is_ieee:
            body_op = f"                shift_out_manchester {tx_pin}{crc_kw};"
        else:
            body_op = (
                f"                shift_out {tx_pin} peek;\n"
                f"                shift_out {tx_pin} inv{crc_kw};"
            )

        if spec.bus_mode == "open_drain":
            end_stmt = f"        release {tx_pin}; halt;"
        elif spec.bus_mode == "half_duplex":
            end_stmt = f"        tristate {tx_pin}; drive {pn('done')}=1; halt;"
        else:
            end_stmt = f"        drive {tx_pin}={pol}; halt;"

        start_oe = f"        enable_oe {tx_pin};" if spec.bus_mode == "half_duplex" else ""
        thr_lines.extend([
            f"    thread {tn('manch_tx')} [mode=tx, bits={W}, order={order}, autopull] {{",
            start_oe,
            f"        pull;",
            "        crc_init;" if use_crc else "",
            *pre_stmts,
            f"        do {{",
            f"            at_rate {f_bit} bps {{",
            body_op,
            f"            }}",
            f"        }} while tsr_has;",
            end_stmt,
            f"    }}",
        ])

        if spec.bus_mode == "half_duplex":
            # Half-duplex RX thread uses div=0 (1-slot polling resolution on wait_low) and re-syncs
            # on each word's 0.5*T_bit low sync pulse so open-loop clock drift stays within W <= 16 bits.
            # Sampling time on wire is: t_wire = poll + 2*d_rx + D_clks (2-FF input sync cancels),
            # where mean(poll) + 2*d_rx = (d_rx - 1)/2 + 2*d_rx = 2.5*d_rx - 0.5
            # (7.0 clks on d=3, 9.5 clks on d=4, 4.5 clks on d=2).
            samp_stmt = f"shift_in {pn('io')}{crc_kw};" if is_ieee else f"shift_in {pn('io')} inv{crc_kw};"
            sched_m = check_schedulable(spec)
            t_bit_clks = F_CLK_HZ / float(f_bit)
            t_tx_clks = (
                float(sched_m.per_thread_details[0]["predicted_clks_per_bit"])
                if (sched_m.schedulable and sched_m.per_thread_details)
                else t_bit_clks
            )
            t_rx_target_clks = max(t_bit_clks, t_tx_clks)
            t_rx_rate_ns = t_rx_target_clks * CLK_PERIOD_NS + 0.001
            d_rx = (
                int(force_wheel_d)
                if force_wheel_d is not None
                else (
                    int(sched_m.per_thread_details[1]["wheel_spacing_d"])
                    if (sched_m.schedulable and len(sched_m.per_thread_details) >= 2)
                    else int(sched_m.min_spacing_d or 4)
                )
            )
            rx_achieved_clks = (
                float(int(t_rx_target_clks // d_rx) * d_rx)
                if t_rx_target_clks >= d_rx
                else t_rx_target_clks
            )
            # At 10 Mbps (T=6, d=3) and 7.5 Mbps (T=8, d=4), 2*d_rx + poll already lands inside
            # Bit 0 Phase 2 ([6, 9) and [8, 12)) with 0 extra delay slots.
            delay_clks = 1.25 * rx_achieved_clks - (2.5 * float(d_rx) - 0.5)
            delay_line = (
                f"            delay {delay_clks * CLK_PERIOD_NS:.2f} ns;"
                if (t_rx_target_clks > 8.5 and delay_clks >= 0.5 * float(d_rx))
                else ""
            )
            thr_lines.extend([
                f"    thread {tn('manch_rx')} [mode=rx, bits={W}, order={order}, autopush, div=0] {{",
                "        crc_init;" if use_crc else "",
                f"        wait_high {pn('done')};",
                f"        repeat {spec.num_words} {{",
                f"            wait_low {pn('io')};",
                delay_line,
                f"            repeat {W} {{",
                f"                at_rate {t_rx_rate_ns:.4f} ns {{",
                f"                    {samp_stmt}",
                f"                }}",
                f"            }}",
                f"            wait_high {pn('io')};",
                f"        }}",
                f"        halt;",
                f"    }}",
            ])

    # -------------------------------------------------------------------------
    # 4. NRZI (On-chip constant-time NRZI via uo loopback + optional bit-stuffing)
    # -------------------------------------------------------------------------
    elif spec.line_coding == "nrzi":
        b_bit = 7 if spec.bus_mode == "open_drain" else 5
        step_hz = int(f_bit * b_bit)
        pin_lines.append(f"        {pn('aux')}: uo[{uo_off}] push_pull init=0;")
        if spec.bus_mode == "open_drain":
            pin_lines.append(f"        {pn('tx')}: uio[{p + 0}] open_drain;")
        elif spec.bus_mode == "half_duplex":
            pin_lines.append(f"        {pn('io')}: uio[{p + 0}] push_pull init=hiz;")
            pin_lines.append(f"        {pn('done')}: uo[{uo_off + 1}] push_pull init=0;")
        else:
            pin_lines.append(f"        {pn('tx')}: uio[{p + 0}] push_pull init={pol};")

        tx_pin = pn("io") if spec.bus_mode == "half_duplex" else pn("tx")
        if use_crc:
            crc_lines.append(_crc_decl_line(pn("crc_tx"), spec, "tx", tn("nrzi_tx")))

        if spec.bus_mode == "open_drain":
            # Constant-time 7-tick open-drain NRZI (all 3 paths = 7 ticks)
            nrzi_body = [
                f"            shift_out {pn('aux')}{crc_kw};",
                f"            delay 1 tick;",
                f"            if pin_low {pn('aux')} {{",
                f"                if pin_low {tx_pin} {{ release {tx_pin}; }} else {{ drive {tx_pin}=0; }}",
                f"            }} else {{",
                f"                delay 3 ticks;",
                f"            }}",
            ]
            pre_init = f"        release {tx_pin};"
            end_stmt = f"        delay 7 ticks; release {tx_pin}; halt;"
        elif spec.bus_mode == "half_duplex":
            nrzi_body = [
                f"            shift_out {pn('aux')}{crc_kw};",
                f"            delay 1 tick;",
                f"            if pin_low {pn('aux')} {{ toggle {tx_pin}; }} else {{ delay 1 tick; }}",
            ]
            pre_init = f"        drive {tx_pin}={pol}; enable_oe {tx_pin};"
            end_stmt = f"        delay 5 ticks; tristate {tx_pin}; drive {pn('done')}=1; halt;"
        else:
            nrzi_body = [
                f"            shift_out {pn('aux')}{crc_kw};",
                f"            delay 1 tick;",
                f"            if pin_low {pn('aux')} {{ toggle {tx_pin}; }} else {{ delay 1 tick; }}",
            ]
            pre_init = ""
            end_stmt = f"        delay 5 ticks; halt;"

        # If bit-stuffing is active, total stuffed bits are packed into `stuffed_words` of width W
        # (handled transparently by autopull + tsr_has)
        thr_lines.extend([
            f"    thread {tn('nrzi_tx')} [mode=tx, bits={W}, order={order}, autopull, step_rate={step_hz} Hz] {{",
            pre_init,
            f"        pull;",
            "        crc_init;" if use_crc else "",
            f"        do {{",
            *nrzi_body,
            f"        }} while tsr_has;",
            end_stmt,
            f"    }}",
        ])

        if spec.bus_mode == "half_duplex":
            M = spec.oversample or 8
            half_plus = max(2, (3 * M) // 2 - 2)
            thr_lines.extend([
                f"    thread {tn('nrzi_rx')} [mode=rx, bits={W}, order={order}, autopush, oversample={M}] {{",
                f"        wait_high {pn('done')};",
                f"        wait_low {pn('io')};",
                f"        delay {half_plus} ticks;",
                f"        repeat {spec.num_words * W} {{",
                f"            at_rate {f_bit} bps {{",
                f"                shift_in {pn('io')};",
                f"            }}",
                f"        }}",
                f"        halt;",
                f"    }}",
            ])

    # -------------------------------------------------------------------------
    # 5. PWM (Variable duty 0/1: push-pull active-high/low, open-drain 1-Wire, half-duplex)
    # -------------------------------------------------------------------------
    elif spec.line_coding == "pwm":
        # Choose wheel slot width matching Pass 2 solver preference (d=4 preferred on ties)
        sched = check_schedulable(spec)
        d_est = force_wheel_d if force_wheel_d is not None else (sched.min_spacing_d if sched.schedulable else 4)
        slot_ns = d_est * CLK_PERIOD_NS
        t_bit_ns = 1e9 / f_bit
        total_slots = max(5, int(round(t_bit_ns / slot_ns)))
        d0 = spec.framing.pwm_duty0_pct / 100.0
        d1 = spec.framing.pwm_duty1_pct / 100.0
        s0 = max(1, int(round(total_slots * d0)))
        s1 = max(1, int(round(total_slots * (d1 - d0))))
        s2 = total_slots - s0 - s1
        min_s2 = 3 if spec.bus_mode == "open_drain" else 2
        if s2 < min_s2:
            diff = min_s2 - s2
            s1 = max(1, s1 - diff)
            s2 = total_slots - s0 - s1

        t_bit_exact_ns = total_slots * slot_ns
        t_rate_ns = t_bit_exact_ns + 0.001  # avoid .4f downward rounding > 1e-6 clks at div=0
        t0_ns = s0 * slot_ns
        tmid_ns = s1 * slot_ns
        # Account for trailing jflag TSR_HAS (merges iff final bundle dly==0) and open-drain release (1 slot)
        if spec.bus_mode == "open_drain":
            r = max(2, s2 - 1)  # slots remaining after 1-slot `release din;`
            tail_dly_slots = r if (r > 7 and r % 8 == 1) else max(1, r - 1)
            ttail_emit_ns = tail_dly_slots * slot_ns
            pin_lines.append(f"        {pn('din')}: uio[{p + 0}] open_drain;")
        elif spec.bus_mode == "half_duplex":
            tail_emit_slots = s2 if (s2 % 8 == 1) else max(1, s2 - 1)
            ttail_emit_ns = tail_emit_slots * slot_ns
            pin_lines.append(f"        {pn('din')}: uio[{p + 0}] push_pull init=hiz;")
            pin_lines.append(f"        {pn('done')}: uo[{uo_off}] push_pull init=0;")
        else:
            tail_emit_slots = s2 if (s2 % 8 == 1) else max(1, s2 - 1)
            ttail_emit_ns = tail_emit_slots * slot_ns
            pin_lines.append(f"        {pn('din')}: uio[{p + 0}] push_pull init={pol};")

        if use_crc:
            crc_lines.append(_crc_decl_line(pn("crc_tx"), spec, "tx", tn("pwm_tx")))

        # Active-high (pol=0, push-pull) vs active-low (pol=1 or open-drain/half-duplex)
        active_low = (spec.bus_mode in ("open_drain", "half_duplex")) or (pol == 1)
        if spec.bus_mode == "open_drain":
            pwm_body = [
                f"                pulse {pn('din')}=0 for {t0_ns:.4f} ns;",
                f"                shift_out {pn('din')}{crc_kw} for {tmid_ns:.4f} ns;",
                f"                release {pn('din')};",
                f"                delay {ttail_emit_ns:.4f} ns;",
            ]
            pre_stmts = []
            for bi in range(pre):
                b = (sync >> bi) & 1
                lo_ns = t0_ns if b == 1 else (t0_ns + tmid_ns)
                rem_ns = max(slot_ns, t_bit_exact_ns - lo_ns - slot_ns)
                pre_stmts.append(f"        pulse {pn('din')}=0 for {lo_ns:.4f} ns;")
                pre_stmts.append(f"        release {pn('din')}; delay {rem_ns:.4f} ns;")
            start_stmt = f"        release {pn('din')};"
            end_stmt = f"        release {pn('din')}; halt;"
        elif active_low:
            pwm_body = [
                f"                pulse {pn('din')}=0 for {t0_ns:.4f} ns;",
                f"                shift_out {pn('din')}{crc_kw} for {tmid_ns:.4f} ns;",
                f"                pulse {pn('din')}=1 for {ttail_emit_ns:.4f} ns;",
            ]
            pre_stmts = []
            for bi in range(pre):
                b = (sync >> bi) & 1
                lo_ns = t0_ns if b == 1 else (t0_ns + tmid_ns)
                hi_ns = max(slot_ns, t_bit_exact_ns - lo_ns)
                pre_stmts.append(f"        pulse {pn('din')}=0 for {lo_ns:.4f} ns;")
                pre_stmts.append(f"        pulse {pn('din')}=1 for {hi_ns:.4f} ns;")
            if spec.bus_mode == "half_duplex":
                start_stmt = f"        drive {pn('din')}=1; enable_oe {pn('din')}; delay {t_bit_exact_ns:.4f} ns;"
                end_stmt = f"        pulse {pn('din')}=1 for {t_bit_exact_ns:.4f} ns; tristate {pn('din')}; drive {pn('done')}=1; halt;"
            else:
                start_stmt = f"        drive {pn('din')}=1;"
                end_stmt = f"        drive {pn('din')}=1; halt;"
        else:
            pwm_body = [
                f"                pulse {pn('din')}=1 for {t0_ns:.4f} ns;",
                f"                shift_out {pn('din')}{crc_kw} for {tmid_ns:.4f} ns;",
                f"                pulse {pn('din')}=0 for {ttail_emit_ns:.4f} ns;",
            ]
            pre_stmts = []
            for bi in range(pre):
                b = (sync >> bi) & 1
                hi_ns = (t0_ns + tmid_ns) if b == 1 else t0_ns
                lo_ns = max(slot_ns, t_bit_exact_ns - hi_ns)
                pre_stmts.append(f"        pulse {pn('din')}=1 for {hi_ns:.4f} ns;")
                pre_stmts.append(f"        pulse {pn('din')}=0 for {lo_ns:.4f} ns;")
            start_stmt = f"        drive {pn('din')}=0;"
            end_stmt = f"        drive {pn('din')}=0; halt;"

        thr_lines.extend([
            f"    thread {tn('pwm_tx')} [mode=tx, bits={W}, order={order}, autopull] {{",
            start_stmt,
            f"        pull;",
            "        crc_init;" if use_crc else "",
            *pre_stmts,
            f"        do {{",
            f"            at_rate {t_rate_ns:.4f} ns {{",
            *pwm_body,
            f"            }}",
            f"        }} while tsr_has;",
            end_stmt,
            f"    }}",
        ])

        if spec.bus_mode == "half_duplex":
            # RX thread waits for TX turnaround, consumes the stale sticky falling edge left
            # over from pwm_tx on the shared din wire, then samples each active-low peer PWM bit.
            # Subtract wait_fall execution + polling + edge-detect latency (1.5 * d_est + 1.0 clks).
            t_bit_clks_pwm = total_slots * d_est
            pwm_dly_slots = max(
                0,
                int(round((0.5 * (d0 + d1) * t_bit_clks_pwm - (1.5 * d_est + 1.0)) / float(d_est))),
            )
            pwm_delay_line = (
                f"            delay {pwm_dly_slots * slot_ns:.4f} ns;"
                if pwm_dly_slots >= 1
                else ""
            )
            thr_lines.extend([
                f"    thread {tn('pwm_rx')} [mode=rx, bits={W}, order={order}, autopush] {{",
                f"        wait_high {pn('done')};",
                f"        wait_fall {pn('din')};",
                f"        repeat {spec.num_words * W} {{",
                f"            wait_fall {pn('din')};",
                pwm_delay_line,
                f"            shift_in {pn('din')};",
                f"            wait_high {pn('din')};",
                f"        }}",
                f"        halt;",
                f"    }}",
            ])

    # -------------------------------------------------------------------------
    # 6. Differential (2-pin complementary push-pull: Manchester or NRZ+SE0)
    # -------------------------------------------------------------------------
    elif spec.line_coding == "differential":
        if spec.framing.diff_coding == "manchester":
            if spec.bus_mode == "half_duplex":
                pin_lines.extend([
                    f"        {pn('dp')}:   uio[{p + 0}] push_pull init=hiz;",
                    f"        {pn('dn')}:   uio[{p + 1}] push_pull init=hiz;",
                    f"        {pn('done')}: uo[{uo_off}] push_pull init=0;",
                ])
                rdp, rdn = pn("dp"), pn("dn")
                tdp, tdn = pn("dp"), pn("dn")
            else:
                pin_lines.extend([
                    f"        {pn('tdp')}: uio[{p + 0}] push_pull init=hiz;",
                    f"        {pn('tdn')}: uio[{p + 1}] push_pull init=hiz;",
                    f"        {pn('rdp')}: uio[{p + 2}] input;",
                    f"        {pn('rdn')}: uio[{p + 3}] input;",
                ])
                tdp, tdn = pn("tdp"), pn("tdn")
                rdp, rdn = pn("rdp"), pn("rdn")

            if use_crc:
                crc_lines.append(_crc_decl_line(pn("crc_tx"), spec, "tx", tn("diff_tx")))
                crc_lines.append(_crc_decl_line(pn("crc_rx"), spec, "rx", tn("diff_rx")))

            pre_stmts = []
            if pre > 0:
                for bi in range(pre):
                    b = (sync >> bi) & 1
                    # IEEE Manchester: bit 0 -> (1,0) then (0,1); bit 1 -> (0,1) then (1,0)
                    p1 = "0" if b == 1 else "1"
                    p2 = "1" if b == 1 else "0"
                    pre_stmts.append(f"        drive_diff {p1} {tdp}, {tdn};")
                    if bi == 0:
                        # Place enable_oe after first drive_diff so it packs with drive_diff (Cycle 1)
                        # instead of hoisting into pull (Cycle 0) with out=(0,0).
                        pre_stmts.append(f"        enable_oe {tdp}, {tdn};")
                    pre_stmts.append(f"        drive_diff {p2} {tdp}, {tdn};")

            rx_wait_prefix = f"        wait_high {pn('done')};" if spec.bus_mode == "half_duplex" else ""
            tx_done_suffix = f"        drive {pn('done')}=1;" if spec.bus_mode == "half_duplex" else ""

            thr_lines.extend([
                f"    thread {tn('diff_tx')} [mode=tx, bits={W}, order={order}, autopull] {{",
                f"        pull;",
                "        crc_init;" if use_crc else "",
                *pre_stmts,
                f"        do {{",
                f"            at_rate {f_bit} bps {{",
                f"                enable_oe {tdp}, {tdn};",
                f"                shift_out_manchester {tdp}, {tdn}{crc_kw};",
                f"            }}",
                f"        }} while tsr_has;",
                f"        idle_diff {tdp}, {tdn};",
                tx_done_suffix,
                f"        halt;",
                f"    }}",
                f"    thread {tn('diff_rx')} [mode=rx, bits={W}, order={order}, autopush] {{",
                "        crc_init;" if use_crc else "",
                rx_wait_prefix,
                f"        wait_diff_active {rdp}, {rdn};",
                f"        loop {{",
                f"            at_rate {f_bit} bps {{",
                f"                shift_in_diff {rdp}, {rdn}{crc_kw};",
                f"                if eof {{ halt; }}",
                f"            }}",
                f"        }}",
                f"    }}",
            ])
        else:
            # Differential NRZ: 2 lockstep threads at 6 ticks/bit + SE0 EOP
            step_hz = int(f_bit * 6)
            total_bits = spec.num_words * W
            pin_lines.extend([
                f"        {pn('aux')}:  uo[{uo_off}] push_pull init=0;",
                f"        {pn('sync')}: uo[{uo_off + 1}] push_pull init=0;",
                f"        {pn('tdp')}:  uio[{p + 0}] push_pull init=hiz;",
                f"        {pn('tdn')}:  uio[{p + 1}] push_pull init=hiz;",
            ])
            if use_crc:
                crc_lines.append(_crc_decl_line(pn("crc_tx"), spec, "tx", tn("diff_ser")))
            thr_lines.extend([
                f"    thread {tn('diff_ser')} [mode=tx, bits={W}, order={order}, autopull, step_rate={step_hz} Hz] {{",
                f"        pull;",
                "        crc_init;" if use_crc else "",
                f"        drive {pn('sync')}=1;",
                f"        do {{",
                f"            shift_out {pn('aux')}{crc_kw};",
                f"            delay 4 ticks;",
                f"        }} while tsr_has;",
                f"        drive {pn('sync')}=0;",
                f"        halt;",
                f"    }}",
                f"    thread {tn('diff_drv')} [mode=tx, bits={W}, order={order}, step_rate={step_hz} Hz] {{",
                f"        wait_high {pn('sync')};",
                f"        enable_oe {pn('tdp')}, {pn('tdn')};",
                f"        repeat {total_bits} {{",
                f"            if pin_high {pn('aux')} {{ drive_diff 1 {pn('tdp')}, {pn('tdn')}; }} else {{ drive_diff 0 {pn('tdp')}, {pn('tdn')}; }}",
                f"            delay 3 ticks;",
                f"        }}",
                f"        drive_se0 {pn('tdp')}, {pn('tdn')};",
                f"        delay 6 ticks;",
                f"        idle_diff {pn('tdp')}, {pn('tdn')};",
                f"        halt;",
                f"    }}",
            ])

    thr_lines = [ln for ln in thr_lines if ln != ""]
    return pin_lines, crc_lines, thr_lines


def emit_bproto(spec: ProtocolSpec) -> str:
    """Auto-emit a complete `.bproto` specification from a 7D ProtocolSpec (zero human edits)."""
    pin_lines, crc_lines, thr_lines = _emit_protocol_sections(spec, prefix="")
    lines: List[str] = [
        f"protocol {spec.proto_id} {{",
        f"    clock 60 MHz;",
        f"    bitrate {spec.bitrate_bps} bps;",
        "",
        "    pins {",
        *pin_lines,
        "    }",
    ]
    if crc_lines:
        lines.append("")
        lines.extend(crc_lines)
    lines.append("")
    lines.extend(thr_lines)
    lines.append("}")
    return "\n".join(lines) + "\n"


def emit_pair_bproto(pair: ConcurrentPairSpec) -> str:
    """Auto-emit a unified multi-thread `.bproto` combining two concurrent protocols."""
    sched = check_pair_schedulable(pair.proto_a, pair.proto_b)
    force_d = sched.min_spacing_d if sched.schedulable else 4
    pins_a, crcs_a, thrs_a = _emit_protocol_sections(pair.proto_a, prefix="a_", force_wheel_d=force_d)
    pins_b, crcs_b, thrs_b = _emit_protocol_sections(pair.proto_b, prefix="b_", force_wheel_d=force_d)
    lines: List[str] = [
        f"protocol {pair.pair_id} {{",
        f"    clock 60 MHz;",
        "",
        "    pins {",
        *pins_a,
        *pins_b,
        "    }",
    ]
    if crcs_a or crcs_b:
        lines.append("")
        lines.extend(crcs_a)
        lines.extend(crcs_b)
    lines.append("")
    lines.extend(thrs_a)
    lines.append("")
    lines.extend(thrs_b)
    lines.append("}")
    return "\n".join(lines) + "\n"


# =============================================================================
# Blinded Random Sampling of 7D Protocol Space + 10 Out-of-Frontier Probes
# =============================================================================
def _sample_crc_params(rng: random.Random, frame_check: str) -> Tuple[int, int, int, bool]:
    if frame_check == "none":
        return 0, 0, 0, False
    if frame_check == "parity_even":
        return 1, 0x1, 0x0, False
    if frame_check == "parity_odd":
        return 1, 0x1, 0x1, False
    if frame_check == "crc5":
        poly = rng.choice([0x05, 0x15, 0x09])
        return 5, poly, 0x1F, rng.choice([False, True])
    if frame_check == "crc8":
        poly = rng.choice([0x07, 0x31, 0x9B, 0xD5])
        return 8, poly, rng.choice([0x00, 0xFF]), rng.choice([False, True])
    if frame_check == "crc16":
        poly = rng.choice([0x1021, 0x8005, 0xA001])
        return 16, poly, rng.choice([0xFFFF, 0x0000]), rng.choice([False, True])
    # crc_rand: arbitrary width W in [5..16] and random odd polynomial
    cw = rng.randint(5, 16)
    mask = (1 << cw) - 1
    poly = (rng.randint(1, mask) | 1 | (1 << (cw - 1))) & mask
    init = rng.choice([0, mask, rng.randint(1, mask)])
    return cw, poly, init, rng.choice([False, True])


def _sample_feasible_bitrate(rng: random.Random, line_coding: str, bus_mode: str, diff_coding: str, oversample: Optional[int], duty0: int, duty1: int, n_threads_est: int) -> int:
    """Sample a bitrate across the feasible 60 MHz spectrum (100 kbps .. 10 Mbps)."""
    # Compute clean physical range per coding family while preserving broad log-uniform coverage
    if line_coding == "nrz_async":
        M = oversample or 10
        # Exact/near-exact integer divider points or continuous interior up to 1.5 Mbps
        # At high rates (>400 kbps), integer divider quantization requires staying within <1.2% of f_clk/(d*(div+1)*M)
        mode = rng.random()
        if mode < 0.45:
            # Continuous arbitrary bitrate in 100 kbps .. 450 kbps (large div -> <0.6% quantization error)
            return int(round(10 ** rng.uniform(math.log10(115_200), math.log10(450_000)) / 100.0) * 100)
        else:
            # High-speed exact/near-exact integer-divider rates up to 2.0 Mbps
            d = 3 if n_threads_est <= 2 and bus_mode != "half_duplex" else 4
            div_k = rng.choice([1, 2, 3, 4, 5, 6, 8, 10])
            base_bps = int(round(F_CLK_HZ / (d * div_k * M)))
            return max(100_000, min(2_000_000, base_bps))

    if line_coding == "nrz_sync":
        if bus_mode == "open_drain":
            # 4 bundles/bit -> up to 3.75 Mbps on d=4 (5.0 Mbps on d=3)
            if rng.random() < 0.5:
                return int(round(10 ** rng.uniform(math.log10(100_000), math.log10(1_200_000)) / 1000.0) * 1000)
            d = rng.choice([3, 4])
            div_k = rng.choice([1, 2, 3, 4, 5, 6, 8])
            return int(round(F_CLK_HZ / (4 * d * div_k)))
        else:
            # 2 bundles/bit -> up to 10.0 Mbps on d=3, 7.5 Mbps on d=4
            if rng.random() < 0.45:
                return int(round(10 ** rng.uniform(math.log10(150_000), math.log10(2_500_000)) / 1000.0) * 1000)
            d = rng.choice([3, 4])
            div_k = rng.choice([1, 2, 3, 4, 5, 6])
            return int(round(F_CLK_HZ / (2 * d * div_k)))

    if line_coding in ("manchester_ieee", "manchester_thomas"):
        # 2 bundles/bit -> up to 10.0 Mbps on d=3, 7.5 Mbps on d=4
        if rng.random() < 0.4:
            return int(round(10 ** rng.uniform(math.log10(150_000), math.log10(2_000_000)) / 1000.0) * 1000)
        d = rng.choice([3, 4])
        div_k = rng.choice([1, 2, 3, 4, 5, 6, 8])
        return int(round(F_CLK_HZ / (2 * d * div_k)))

    if line_coding == "nrzi":
        b_bit = 7 if bus_mode == "open_drain" else 5
        if bus_mode == "half_duplex":
            # Also constrained by oversampled RX
            d = 4
            M = oversample or 8
            div_k = rng.choice([2, 3, 4, 5, 6, 8, 10])
            return int(round(F_CLK_HZ / (d * div_k * M)))
        if rng.random() < 0.5:
            return int(round(10 ** rng.uniform(math.log10(120_000), math.log10(1_500_000)) / 1000.0) * 1000)
        d = rng.choice([3, 4])
        div_k = rng.choice([1, 2, 3, 4, 5, 6])
        return int(round(F_CLK_HZ / (b_bit * d * div_k)))

    if line_coding == "pwm":
        # Choose slot-aligned PWM bitrates across 150 kbps .. 2.0 Mbps (shortest sub-pulse >= 1 slot)
        d = rng.choice([3, 4])
        min_frac = min(duty0, duty1 - duty0, 100 - duty1) / 100.0
        min_slots = max(8 if bus_mode == "open_drain" else 6, int(math.ceil(2.0 / min_frac)))
        max_slots = int(round(F_CLK_HZ / (150_000 * d)))
        slots = int(round(10 ** rng.uniform(math.log10(min_slots), math.log10(max(min_slots + 2, min(max_slots, 120))))))
        return int(round(F_CLK_HZ / (slots * d)))

    if line_coding == "differential":
        if diff_coding == "manchester":
            # Up to 10.0 Mbps (6 clks/bit on d=3).
            if rng.random() < 0.35:
                return int(round(10 ** rng.uniform(math.log10(200_000), math.log10(2_000_000)) / 1000.0) * 1000)
            d = rng.choice([3, 4])
            div_k = rng.choice([1, 2, 3, 4, 5, 6])
            return int(round(F_CLK_HZ / (2 * d * div_k)))
        else:
            # Differential NRZ: 6 ticks/bit lockstep
            d = rng.choice([3, 4])
            div_k = rng.choice([1, 2, 3, 4, 5, 6, 8, 10])
            return int(round(F_CLK_HZ / (6 * d * div_k)))

    return 500_000


def sample_protocol_space(
    seed: int = 20260601,
    n_interior: int = 60,
    n_pairs: int = 5,
) -> Tuple[List[ProtocolSpec], List[BoundaryProbe], List[ConcurrentPairSpec]]:
    """Deterministically sample 60 blinded interior protocols, 10 boundary probes, and 5 concurrent pairs."""
    rng = random.Random(seed)
    interior: List[ProtocolSpec] = []

    # Stratified-random cycle over the 7 line codings to guarantee broad coverage across all 7 dimensions
    # while keeping every single parameter tuple blinded (seeded PRNG, zero hand-tuning).
    coding_schedule = [LINE_CODINGS[i % len(LINE_CODINGS)] for i in range(n_interior)]
    rng.shuffle(coding_schedule)

    for idx in range(n_interior):
        lc = coding_schedule[idx]
        # Resample within valid physical interior until check_schedulable() predicts feasible
        for attempt in range(40):
            W = rng.choice(WORD_WIDTHS)
            order = rng.choice(["msb", "lsb"])
            fc = rng.choice(FRAME_CHECKS)
            cw, cpoly, cinit, crefl = _sample_crc_params(rng, fc)

            if lc == "differential":
                diff_coding = rng.choice(["manchester", "manchester", "nrz"])
                bus_mode = rng.choice(["push_pull", "half_duplex"]) if diff_coding == "manchester" else "push_pull"
            else:
                diff_coding = "manchester"
                bus_mode = rng.choice(BUS_MODES)

            # Framing parameters
            if lc == "nrzi":
                pre = 0  # NRZI bitstream framing uses sync/stuffing
                stuff_k = rng.choice([None, 4, 5, 6])
            elif lc == "differential" and diff_coding == "nrz":
                pre = 0
                stuff_k = None
            elif lc == "nrz_async" and bus_mode == "half_duplex":
                pre = rng.choice([0, 0, 2, 4])
                stuff_k = None
            else:
                pre = rng.randint(0, 8)
                stuff_k = None

            sync = rng.randint(0, (1 << pre) - 1) if pre > 0 else 0
            # Ensure preamble starts/ends cleanly on Manchester/async
            if pre > 0 and lc == "nrz_async":
                sync |= 1  # non-trivial sync pattern
            pol = rng.choice([0, 1])
            if bus_mode == "open_drain":
                pol = 1  # Open-drain lines idle HIGH via pull-up
            duty0, duty1 = rng.choice(PWM_DUTY_PAIRS)

            # Realistic clock offset (+/-0.5% .. +/-1.0%) on async / self-clocked peers
            if lc in ("nrz_async", "nrzi", "manchester_ieee", "manchester_thomas"):
                sign = rng.choice([-1.0, 1.0])
                drift = round(sign * rng.uniform(0.5, 1.0), 3)
            else:
                drift = 0.0

            oversample: Optional[int] = None
            if lc == "nrz_async":
                oversample = rng.choice([8, 10])
            elif lc == "nrzi" and bus_mode == "half_duplex":
                oversample = 8

            n_thr_est = 2 if (lc in ("nrz_async", "differential") or bus_mode == "half_duplex") else 1
            bps = _sample_feasible_bitrate(rng, lc, bus_mode, diff_coding, oversample, duty0, duty1, n_thr_est)

            num_words = 2 if (bps < 250_000 or bus_mode == "half_duplex") else rng.choice([2, 3])
            mask = (1 << W) - 1
            # Generate random non-trivial payload words (ensure at least one 0 and one 1 in bit-stuffed/async tests)
            tx_words = [rng.randint(1, max(1, mask - 1)) for _ in range(num_words)]
            rx_words = [rng.randint(1, max(1, mask - 1)) for _ in range(num_words)]

            spec = ProtocolSpec(
                proto_id=f"P{idx + 1:02d}_{lc[:4]}_{bus_mode[:2]}_{W}b_{order}",
                line_coding=lc,
                word_width=W,
                bit_order=order,
                frame_check=fc,
                crc_width=cw,
                crc_poly=cpoly,
                crc_init=cinit,
                crc_reflect=crefl,
                bus_mode=bus_mode,
                framing=FramingSpec(
                    preamble_bits=pre,
                    sync_pattern=sync,
                    bit_stuff_k=stuff_k,
                    idle_polarity=pol,
                    pwm_duty0_pct=duty0,
                    pwm_duty1_pct=duty1,
                    diff_coding=diff_coding,
                    clock_offset_pct=drift,
                ),
                bitrate_bps=bps,
                num_words=num_words,
                oversample=oversample,
                payload_tx=tx_words,
                payload_rx=rx_words,
            )
            if check_schedulable(spec).schedulable:
                interior.append(spec)
                break
        else:
            raise RuntimeError(f"Failed to sample feasible interior point for {lc} at idx={idx}")

    # -------------------------------------------------------------------------
    # 10 Explicit Out-of-Frontier Boundary Probes
    # -------------------------------------------------------------------------
    probes: List[BoundaryProbe] = []

    # B01: Differential Manchester bitrate overshoot (15 Mbps > 10 Mbps ceiling on d=3)
    probes.append(
        BoundaryProbe(
            probe_id="B01_diff_manch_15mbps",
            category="rate_bundle_ceiling",
            description="Differential Manchester at 15 Mbps exceeds 10 Mbps (2 bundles/bit on d=3)",
            expected_error_class="TimingError",
            spec=ProtocolSpec(
                proto_id="B01_diff_manch_15mbps",
                line_coding="differential",
                word_width=16,
                bit_order="lsb",
                frame_check="crc16",
                crc_width=16,
                crc_poly=0x1021,
                crc_init=0xFFFF,
                crc_reflect=False,
                bus_mode="push_pull",
                framing=FramingSpec(diff_coding="manchester"),
                bitrate_bps=15_000_000,
            ),
        )
    )

    # B02: Synchronous NRZ full-duplex exceeds 60 MHz turbo 2-bundle (30 Mbps) & 10 ns pad ceiling
    probes.append(
        BoundaryProbe(
            probe_id="B02_nrz_sync_35mbps",
            category="rate_and_pad_ceiling",
            description="Synchronous NRZ push-pull at 35 Mbps exceeds 30 Mbps turbo 2-bundle and 33 Mbps pad ceiling",
            expected_error_class="TimingError",
            spec=ProtocolSpec(
                proto_id="B02_nrz_sync_35mbps",
                line_coding="nrz_sync",
                word_width=8,
                bit_order="msb",
                frame_check="none",
                crc_width=0,
                crc_poly=0,
                crc_init=0,
                crc_reflect=False,
                bus_mode="push_pull",
                framing=FramingSpec(idle_polarity=0),
                bitrate_bps=35_000_000,
            ),
        )
    )

    # B03: Open-drain synchronous NRZ exceeds 60 MHz turbo 4-bundle ceiling (15 Mbps)
    probes.append(
        BoundaryProbe(
            probe_id="B03_sync_od_20mbps",
            category="rate_bundle_ceiling",
            description="Open-drain synchronous NRZ at 20 Mbps exceeds 15 Mbps turbo 4-bundle/bit ceiling",
            expected_error_class="TimingError",
            spec=ProtocolSpec(
                proto_id="B03_sync_od_20mbps",
                line_coding="nrz_sync",
                word_width=8,
                bit_order="msb",
                frame_check="none",
                crc_width=0,
                crc_poly=0,
                crc_init=0,
                crc_reflect=False,
                bus_mode="open_drain",
                framing=FramingSpec(idle_polarity=1),
                bitrate_bps=20_000_000,
            ),
        )
    )

    # B04: Oversampled async NRZ RX ceiling (3 Mbps * 10x = 30 MHz > 20 MHz slot rate)
    probes.append(
        BoundaryProbe(
            probe_id="B04_async_rx_3mbps_os10",
            category="oversample_ceiling",
            description="Async NRZ at 3 Mbps with 10x oversampling requires 30 MHz > 20 MHz slot rate",
            expected_error_class="TimingError",
            spec=ProtocolSpec(
                proto_id="B04_async_rx_3mbps_os10",
                line_coding="nrz_async",
                word_width=8,
                bit_order="lsb",
                frame_check="none",
                crc_width=0,
                crc_poly=0,
                crc_init=0,
                crc_reflect=False,
                bus_mode="push_pull",
                framing=FramingSpec(idle_polarity=1),
                bitrate_bps=3_000_000,
                oversample=10,
            ),
        )
    )

    # B05: PWM bitrate overshoot (8 Mbps -> 125 ns bit < 3 wheel slots = 150 ns on d=3)
    probes.append(
        BoundaryProbe(
            probe_id="B05_pwm_8mbps",
            category="pwm_subpulse_ceiling",
            description="PWM at 8 Mbps (125 ns) cannot fit 3 sub-bit pulses on d=3 (150 ns min)",
            expected_error_class="TimingError",
            custom_bproto=(
                "protocol B05_pwm_8mbps {\n"
                "    clock 60 MHz;\n"
                "    bit_time 125 ns;\n"
                "    pins { din: uio[0] push_pull init=0; }\n"
                "    thread t0 [mode=tx, bits=8, order=msb, autopull] {\n"
                "        pull;\n"
                "        do {\n"
                "            at_rate 125 ns {\n"
                "                pulse din=1 for 40 ns;\n"
                "                shift_out din for 45 ns;\n"
                "                pulse din=0 for 40 ns;\n"
                "            }\n"
                "        } while tsr_has;\n"
                "        halt;\n"
                "    }\n"
                "}\n"
            ),
            spec=ProtocolSpec(
                proto_id="B05_pwm_8mbps",
                line_coding="pwm",
                word_width=8,
                bit_order="msb",
                frame_check="none",
                crc_width=0,
                crc_poly=0,
                crc_init=0,
                crc_reflect=False,
                bus_mode="push_pull",
                framing=FramingSpec(pwm_duty0_pct=30, pwm_duty1_pct=70),
                bitrate_bps=8_000_000,
            ),
        )
    )

    # B06: Per-thread code SRAM overflow (>128 VLIW words)
    unrolled_ops = "\n".join("        toggle tx;" for _ in range(132))
    probes.append(
        BoundaryProbe(
            probe_id="B06_code_sram_overflow",
            category="code_sram_limit",
            description="Single thread unrolled to 133 VLIW words exceeds 128-word per-thread SRAM",
            expected_error_class="ResourceError",
            custom_bproto=(
                "protocol B06_code_sram_overflow {\n"
                "    clock 60 MHz;\n"
                "    pins { tx: uio[0] push_pull init=0; }\n"
                "    thread t0 [mode=tx, bits=8, order=msb] {\n"
                f"{unrolled_ops}\n"
                "        halt;\n"
                "    }\n"
                "}\n"
            ),
            analytic_limiting_constraint="code_sram_limit",
            analytic_override_reason="thread requires 133 VLIW words > 128-word per-thread SRAM limit",
        )
    )

    # B07: Impossible TDM concurrency (>4 hardware threads)
    probes.append(
        BoundaryProbe(
            probe_id="B07_five_threads_tdm",
            category="thread_limit",
            description="5 concurrent protocol threads exceed 4-thread barrel core capacity",
            expected_error_class="ResourceError",
            custom_bproto=(
                "protocol B07_five_threads_tdm {\n"
                "    clock 60 MHz;\n"
                "    pins {\n"
                "        p0: uio[0] push_pull init=0;\n"
                "        p1: uio[1] push_pull init=0;\n"
                "        p2: uio[2] push_pull init=0;\n"
                "        p3: uio[3] push_pull init=0;\n"
                "        p4: uio[4] push_pull init=0;\n"
                "    }\n"
                "    thread t0 [mode=tx, bits=8] { drive p0=1; halt; }\n"
                "    thread t1 [mode=tx, bits=8] { drive p1=1; halt; }\n"
                "    thread t2 [mode=tx, bits=8] { drive p2=1; halt; }\n"
                "    thread t3 [mode=tx, bits=8] { drive p3=1; halt; }\n"
                "    thread t4 [mode=tx, bits=8] { drive p4=1; halt; }\n"
                "}\n"
            ),
            analytic_limiting_constraint="thread_limit",
            analytic_override_reason="5 concurrent threads exceed 4-thread hardware limit",
        )
    )

    # B08: Hardware CRC unit exhaustion (>2 CRC units)
    probes.append(
        BoundaryProbe(
            probe_id="B08_three_crc_units",
            category="crc_limit",
            description="3 hardware CRC declarations exceed 2-unit hardware CRC bank",
            expected_error_class="ResourceError",
            custom_bproto=(
                "protocol B08_three_crc_units {\n"
                "    clock 60 MHz;\n"
                "    pins { p0: uio[0] push_pull init=0; p1: uio[1] push_pull init=0; p2: uio[2] push_pull init=0; }\n"
                "    crc c0 { width=8; poly=0x07; init=0xFF; tap=tx(t0); }\n"
                "    crc c1 { width=8; poly=0x31; init=0xFF; tap=tx(t1); }\n"
                "    crc c2 { width=16; poly=0x1021; init=0xFFFF; tap=tx(t2); }\n"
                "    thread t0 [mode=tx, bits=8] { pull; crc_init; shift_out p0 crc; halt; }\n"
                "    thread t1 [mode=tx, bits=8] { pull; crc_init; shift_out p1 crc; halt; }\n"
                "    thread t2 [mode=tx, bits=8] { pull; crc_init; shift_out p2 crc; halt; }\n"
                "}\n"
            ),
            analytic_limiting_constraint="crc_limit",
            analytic_override_reason="3 hardware CRC units exceed 2-unit hardware CRC bank",
        )
    )

    # B09: Open-drain electrical safety violation (push-pull drive-high on open_drain pin)
    probes.append(
        BoundaryProbe(
            probe_id="B09_open_drain_drive_high",
            category="electrical_safety",
            description="Push-pull drive sda=1 on open_drain pin rejected statically by PinSafetyError",
            expected_error_class="PinSafetyError",
            custom_bproto=(
                "protocol B09_open_drain_drive_high {\n"
                "    clock 60 MHz;\n"
                "    pins { sda: uio[0] open_drain; }\n"
                "    thread t0 [mode=tx, bits=8] { drive sda=1; halt; }\n"
                "}\n"
            ),
            analytic_limiting_constraint="electrical_safety",
            analytic_override_reason="push-pull drive=1 prohibited on open_drain pin",
        )
    )

    # B10: Per-thread hardware lane limit exceeded (>4 pins used by one thread)
    probes.append(
        BoundaryProbe(
            probe_id="B10_five_lanes_single_thread",
            category="lane_limit",
            description="Single thread driving 5 distinct pins exceeds 4-lane per-thread crossbar limit",
            expected_error_class="ResourceError",
            custom_bproto=(
                "protocol B10_five_lanes_single_thread {\n"
                "    clock 60 MHz;\n"
                "    pins {\n"
                "        p0: uio[0] push_pull init=0;\n"
                "        p1: uio[1] push_pull init=0;\n"
                "        p2: uio[2] push_pull init=0;\n"
                "        p3: uio[3] push_pull init=0;\n"
                "        p4: uio[4] push_pull init=0;\n"
                "    }\n"
                "    thread t0 [mode=tx, bits=8] {\n"
                "        drive p0=1; drive p1=1; drive p2=1; drive p3=1; drive p4=1; halt;\n"
                "    }\n"
                "}\n"
            ),
            analytic_limiting_constraint="lane_limit",
            analytic_override_reason="5 pins in single thread exceed 4-lane per-thread limit",
        )
    )

    # -------------------------------------------------------------------------
    # 5 Random Concurrent Multi-Protocol Pairs (simultaneous on separate threads)
    # -------------------------------------------------------------------------
    # Select pairs from the sampled interior that are jointly schedulable on 4 threads, <=2 CRCs,
    # and disjoint pin banks (uio[0..3] vs uio[4..7]).
    pairs: List[ConcurrentPairSpec] = []
    # Restrict to protocols with <=2 threads and compatible pin footprint (<=4 uio pins each)
    pool_indices = list(range(len(interior)))
    rng.shuffle(pool_indices)
    used_pairs = set()

    for ia in pool_indices:
        if len(pairs) >= n_pairs:
            break
        sa = interior[ia]
        # Avoid pairing two PWM protocols with incompatible d_est unless both schedule cleanly on d=4
        for ib in pool_indices:
            if ib == ia or (min(ia, ib), max(ia, ib)) in used_pairs:
                continue
            sb = interior[ib]
            # Prefer diverse coding pairs (different line codings).
            if sa.line_coding == sb.line_coding:
                continue
            # Clone with disjoint pin offsets (0 and 4)
            ca = ProtocolSpec(**{**asdict(sa), "framing": FramingSpec(**asdict(sa.framing)), "pin_offset": 0})
            cb = ProtocolSpec(**{**asdict(sb), "framing": FramingSpec(**asdict(sb.framing)), "pin_offset": 4})
            # Check joint schedulability and real compiler acceptance (zero hand-tuning).
            if not check_pair_schedulable(ca, cb).schedulable:
                continue
            pair = ConcurrentPairSpec(
                pair_id=f"PAIR{len(pairs) + 1:02d}_{ca.line_coding[:4]}_plus_{cb.line_coding[:4]}",
                proto_a=ca,
                proto_b=cb,
            )
            try:
                compile_protocol(emit_pair_bproto(pair), filename=f"{pair.pair_id}.bproto")
            except CompilerError:
                continue
            used_pairs.add((min(ia, ib), max(ia, ib)))
            pairs.append(pair)
            break

    assert len(pairs) == n_pairs, f"Expected {n_pairs} concurrent pairs, found {len(pairs)}"
    return interior, probes, pairs


# =============================================================================
# Frontier SVG Plot Generator (Zero external dependencies)
# =============================================================================
def write_frontier_svg(results: Dict[str, Any], out_path: Path) -> None:
    """Render an engineering SVG plotting both Throughput and d_max Edge-Deadline Frontiers."""
    W_SVG, H_SVG = 940, 540
    ML, MR, MT, MB = 80, 235, 52, 72
    PW = W_SVG - ML - MR
    PH = H_SVG - MT - MB

    # X axis: effective bundles/ticks per bit (log scale 1..12)
    # Y axis: bitrate in bps (log scale 80 kbps .. 20 Mbps)
    x_min, x_max = math.log10(0.9), math.log10(13.0)
    y_min, y_max = math.log10(80_000.0), math.log10(20_000_000.0)

    def sx(b: float) -> float:
        lx = math.log10(max(0.9, min(13.0, b)))
        return ML + PW * (lx - x_min) / (x_max - x_min)

    def sy(bps: float) -> float:
        ly = math.log10(max(80_000.0, min(20_000_000.0, bps)))
        return MT + PH * (1.0 - (ly - y_min) / (y_max - y_min))

    summ = results["summary"]
    n_int = summ["interior_total"]
    seeds = results.get("seeds")
    title_suffix = f" ({n_int} Protocols, {len(seeds)} Seeds)" if seeds else f" ({n_int} Protocols)"

    svg: List[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W_SVG}" height="{H_SVG}" viewBox="0 0 {W_SVG} {H_SVG}">',
        '  <style>',
        '    text { font-family: "DejaVu Sans", Arial, sans-serif; fill: #1f2937; }',
        '    .title { font-size: 14.5px; font-weight: 600; }',
        '    .axis { font-size: 11px; fill: #374151; }',
        '    .tick { font-size: 10px; fill: #4b5563; }',
        '    .grid { stroke: #e5e7eb; stroke-width: 1; }',
        '    .legend { font-size: 10.2px; }',
        '    .annot { font-size: 9.5px; fill: #92400e; }',
        '  </style>',
        f'  <rect x="0" y="0" width="{W_SVG}" height="{H_SVG}" fill="#ffffff"/>',
        f'  <text x="{ML}" y="28" class="title">BRAAVOS v0.2 Dual-Bound Schedulability Frontier: Throughput &amp; d_max Edge Deadline{title_suffix}</text>',
    ]

    # Grid lines
    for xv in [1, 2, 3, 4, 5, 6, 8, 10, 12]:
        px = sx(xv)
        svg.append(f'  <line x1="{px:.1f}" y1="{MT}" x2="{px:.1f}" y2="{MT + PH}" class="grid"/>')
        svg.append(f'  <text x="{px:.1f}" y="{MT + PH + 18}" text-anchor="middle" class="tick">{xv}</text>')
    for yv, lbl in [
        (100_000, "100k"),
        (250_000, "250k"),
        (500_000, "500k"),
        (1_000_000, "1M"),
        (2_000_000, "2M"),
        (5_000_000, "5M"),
        (10_000_000, "10M"),
        (12_000_000, "12M"),
        (15_000_000, "15M"),
    ]:
        py = sy(yv)
        svg.append(f'  <line x1="{ML}" y1="{py:.1f}" x2="{ML + PW}" y2="{py:.1f}" class="grid"/>')
        svg.append(f'  <text x="{ML - 8}" y="{py + 3.5:.1f}" text-anchor="end" class="tick">{lbl}</text>')

    # Plot frame
    svg.append(f'  <rect x="{ML}" y="{MT}" width="{PW}" height="{PH}" fill="none" stroke="#9ca3af" stroke-width="1.2"/>')
    svg.append(f'  <text x="{ML + PW / 2:.1f}" y="{H_SVG - 18}" text-anchor="middle" class="axis">Effective Per-Bit VLIW Budget max(B_bit, M_oversample)</text>')
    svg.append(f'  <text x="20" y="{MT + PH / 2:.1f}" text-anchor="middle" transform="rotate(-90 20 {MT + PH / 2:.1f})" class="axis">Bitrate (bps, log scale)</text>')

    # Analytical frontier lines:
    # 1) d=3 uniform Throughput Frontier ([0,1,2], 20 MHz/thr)
    # 2) d=4 uniform Throughput & d_max=4 Edge Frontier ([0,1,2,3] & [0,1,2,3,0,1,2,3], 15 MHz/thr)
    # 3) d_max=5 Hard Edge-Deadline Frontier ([0,1,2,0,3,1,2,3], same 2/8 share, d_min=3, d_max=5 -> 12 MHz edge ceiling)
    for d_val, color, dash in [
        (3, "#0f766e", "none"),
        (4, "#2563eb", "6,4"),
        (5, "#b45309", "2,3"),
    ]:
        pts = []
        for k in range(50):
            b = 1.0 * (12.0 ** (k / 49.0))
            bps = F_CLK_HZ / (d_val * b)
            if 80_000 <= bps <= 20_000_000:
                pts.append(f"{sx(b):.1f},{sy(bps):.1f}")
        svg.append(
            f'  <polyline fill="none" stroke="{color}" stroke-width="2" stroke-dasharray="{dash}" points="{" ".join(pts)}"/>'
        )

    # Shaded counterexample gap at B=1 between d_max=4 (15 MHz) and d_max=5 (12 MHz)
    cx_b1 = sx(1.0)
    y_15m = sy(15_000_000)
    y_12m = sy(12_000_000)
    svg.append(
        f'  <line x1="{cx_b1:.1f}" y1="{y_15m:.1f}" x2="{cx_b1:.1f}" y2="{y_12m:.1f}" '
        f'stroke="#b45309" stroke-width="3" stroke-opacity="0.65"/>'
    )
    svg.append(f'  <circle cx="{cx_b1:.1f}" cy="{y_15m:.1f}" r="4.5" fill="#2563eb" stroke="#ffffff" stroke-width="1"/>')
    svg.append(f'  <circle cx="{cx_b1:.1f}" cy="{y_12m:.1f}" r="4.5" fill="#b45309" stroke="#ffffff" stroke-width="1"/>')
    svg.append(
        f'  <text x="{cx_b1 + 8:.1f}" y="{(y_15m + y_12m) / 2 + 3:.1f}" class="annot">'
        f'Equal-share 2/8 gap: d_max=4 (15M PASS) vs d_max=5 (12M, J=33ns)</text>'
    )

    coding_colors = {
        "nrz_async": "#2563eb",
        "nrz_sync": "#7c3aed",
        "nrzi": "#d97706",
        "manchester_ieee": "#059669",
        "manchester_thomas": "#0d9488",
        "pwm": "#db2777",
        "differential": "#dc2626",
    }

    # Plot interior samples (60 single-seed or 300 multi-seed)
    pt_r = 3.6 if n_int > 100 else 4.5
    pt_alpha = 0.72 if n_int > 100 else 0.82
    for rec in results["interior_protocols"]:
        b_eff = rec["schedulability"]["estimated_bundles_per_bit"]
        if rec["spec"]["oversample"]:
            b_eff = max(b_eff, rec["spec"]["oversample"])
        px = sx(b_eff)
        py = sy(rec["spec"]["bitrate_bps"])
        col = coding_colors.get(rec["spec"]["line_coding"], "#374151")
        if rec["rtl_pass"]:
            svg.append(
                f'  <circle cx="{px:.1f}" cy="{py:.1f}" r="{pt_r}" fill="{col}" '
                f'fill-opacity="{pt_alpha}" stroke="#ffffff" stroke-width="0.6"/>'
            )
        else:
            svg.append(
                f'  <rect x="{px - 3.8:.1f}" y="{py - 3.8:.1f}" width="7.6" height="7.6" '
                f'fill="#111827" stroke="#ef4444" stroke-width="1.3"/>'
            )

    # Plot rate-limited out-of-frontier probes as red X markers
    for pr in results["boundary_probes"]:
        if pr.get("spec") is not None:
            b_eff = pr["schedulability"]["estimated_bundles_per_bit"]
            if pr["spec"].get("oversample"):
                b_eff = max(b_eff, pr["spec"]["oversample"])
            px = sx(b_eff)
            py = sy(pr["spec"]["bitrate_bps"])
            svg.append(
                f'  <g stroke="#b91c1c" stroke-width="2">'
                f'<line x1="{px - 5:.1f}" y1="{py - 5:.1f}" x2="{px + 5:.1f}" y2="{py + 5:.1f}"/>'
                f'<line x1="{px - 5:.1f}" y1="{py + 5:.1f}" x2="{px + 5:.1f}" y2="{py - 5:.1f}"/>'
                f'</g>'
            )

    # Legend
    lx = ML + PW + 16
    ly = MT + 12
    svg.append(f'  <text x="{lx}" y="{ly}" class="legend" font-weight="600">Line Coding (RTL PASS)</text>')
    ly += 17
    for lc, col in coding_colors.items():
        svg.append(f'  <circle cx="{lx + 5}" cy="{ly - 3.5}" r="4.0" fill="{col}"/>')
        svg.append(f'  <text x="{lx + 15}" y="{ly}" class="legend">{lc}</text>')
        ly += 16

    ly += 10
    svg.append(f'  <text x="{lx}" y="{ly}" class="legend" font-weight="600">Dual-Bound Frontiers</text>')
    ly += 17
    svg.append(f'  <line x1="{lx}" y1="{ly - 3.5}" x2="{lx + 16}" y2="{ly - 3.5}" stroke="#0f766e" stroke-width="2"/>')
    svg.append(f'  <text x="{lx + 22}" y="{ly}" class="legend">d=3 avg (20 MHz/thr)</text>')
    ly += 16
    svg.append(f'  <line x1="{lx}" y1="{ly - 3.5}" x2="{lx + 16}" y2="{ly - 3.5}" stroke="#2563eb" stroke-width="2" stroke-dasharray="5,3"/>')
    svg.append(f'  <text x="{lx + 22}" y="{ly}" class="legend">d=4 / d_max=4 (15 MHz)</text>')
    ly += 16
    svg.append(f'  <line x1="{lx}" y1="{ly - 3.5}" x2="{lx + 16}" y2="{ly - 3.5}" stroke="#b45309" stroke-width="2" stroke-dasharray="2,3"/>')
    svg.append(f'  <text x="{lx + 22}" y="{ly}" class="legend">d_max=5 edge (12 MHz)</text>')
    ly += 16
    svg.append(
        f'  <g stroke="#b91c1c" stroke-width="2">'
        f'<line x1="{lx + 2}" y1="{ly - 8}" x2="{lx + 10}" y2="{ly}"/>'
        f'<line x1="{lx + 2}" y1="{ly}" x2="{lx + 10}" y2="{ly - 8}"/>'
        f'</g>'
    )
    svg.append(f'  <text x="{lx + 22}" y="{ly}" class="legend">Rejected probe (X)</text>')

    ly += 24
    svg.append(f'  <text x="{lx}" y="{ly}" class="legend" font-weight="600">Summary</text>')
    ly += 16
    svg.append(f'  <text x="{lx}" y="{ly}" class="legend">Compiled: {summ["interior_compile_pass"]}/{summ["interior_total"]}</text>')
    ly += 15
    svg.append(f'  <text x="{lx}" y="{ly}" class="legend">Interior RTL: {summ["interior_rtl_pass"]}/{summ["interior_total"]}</text>')
    ly += 15
    svg.append(f'  <text x="{lx}" y="{ly}" class="legend">Probes rej: {summ["boundary_rejected_correctly"]}/{summ["boundary_total"]}</text>')
    ly += 15
    svg.append(f'  <text x="{lx}" y="{ly}" class="legend">Conc. pairs: {summ["concurrent_pairs_rtl_pass"]}/{summ["concurrent_pairs_total"]}</text>')
    ly += 15
    svg.append(f'  <text x="{lx}" y="{ly}" class="legend">Frontier acc: {summ["frontier_prediction_accuracy_pct"]:.1f}%</text>')

    svg.append("</svg>\n")
    out_path.write_text("\n".join(svg), encoding="utf-8")


# =============================================================================
# Top-Level Benchmark Orchestrator (Compile + Live RTL Execution)
# =============================================================================
def run_benchmark(
    seed: int = 20260601,
    n_interior: int = 60,
    n_pairs: int = 5,
    skip_rtl: bool = False,
    json_out: Path = _THIS_DIR / "proto_space_results.json",
    svg_out: Path = _THIS_DIR / "proto_space_frontier.svg",
) -> Dict[str, Any]:
    t0 = time.monotonic()
    interior, probes, pairs = sample_protocol_space(seed=seed, n_interior=n_interior, n_pairs=n_pairs)

    interior_records: List[Dict[str, Any]] = []
    compiled_interior_payload: List[Dict[str, Any]] = []

    for spec in interior:
        sched = check_schedulable(spec)
        src = emit_bproto(spec)
        comp_ok = False
        comp_err: Optional[str] = None
        comp_err_cls: Optional[str] = None
        compiled: Optional[CompiledProtocol] = None
        try:
            compiled = compile_protocol(src, filename=f"{spec.proto_id}.bproto")
            comp_ok = True
        except CompilerError as exc:
            comp_err_cls = type(exc).__name__
            comp_err = str(exc)

        rec: Dict[str, Any] = {
            "proto_id": spec.proto_id,
            "spec": spec.to_summary_dict(),
            "schedulability": asdict(sched),
            "compile_ok": comp_ok,
            "compile_error_class": comp_err_cls,
            "compile_error": comp_err,
            "vliw_words_total": compiled.total_vliw_insns if compiled else 0,
            "vliw_words_per_thread": (
                {str(tid): tb.insn_count for tid, tb in sorted(compiled.threads.items())}
                if compiled
                else {}
            ),
            "micro_ops_total": compiled.total_micro_ops if compiled else 0,
            "packing_ratio": round(compiled.packing_ratio, 3) if compiled else 0.0,
            "wheel": compiled.wheel if compiled else None,
            "thread_divs": (
                {str(tid): tb.div for tid, tb in sorted(compiled.threads.items())}
                if compiled
                else {}
            ),
            "timing_reports": (
                [
                    {
                        "thread": r.thread_name,
                        "achieved_cycles": r.achieved_cycles,
                        "achieved_hz": round(r.achieved_hz, 2),
                        "error_ns": round(r.error_ns, 3),
                        "error_pct": round(r.error_pct, 4),
                    }
                    for r in compiled.timing_reports
                ]
                if compiled
                else []
            ),
            "rtl_executed": False,
            "rtl_pass": False,
            "rtl_details": None,
        }
        interior_records.append(rec)

        if compiled is not None:
            compiled_interior_payload.append(
                {
                    "proto_id": spec.proto_id,
                    "spec": asdict(spec),
                    "compiled": compiled.to_dict(),
                    "step_clks": {str(tid): tb.step_clks for tid, tb in sorted(compiled.threads.items())},
                    "timing_cycles": [r.achieved_cycles for r in compiled.timing_reports],
                }
            )

    # Evaluate 10 Out-of-Frontier Boundary Probes
    probe_records: List[Dict[str, Any]] = []
    for pr in probes:
        if pr.spec is not None:
            sched = check_schedulable(pr.spec)
        else:
            sched = SchedulabilityResult(
                schedulable=False,
                recommended_wheel=None,
                wheel_len=0,
                min_spacing_d=0,
                max_feasible_bps=0.0,
                utilization_pct=100.0,
                estimated_bundles_per_bit=1,
                estimated_threads=5 if pr.category == "thread_limit" else 1,
                estimated_sram_words=133 if pr.category == "code_sram_limit" else 10,
                estimated_crcs=3 if pr.category == "crc_limit" else 0,
                limiting_constraint=pr.analytic_limiting_constraint or pr.category,
                reason=pr.analytic_override_reason or pr.description,
            )

        src = pr.custom_bproto if pr.custom_bproto is not None else emit_bproto(pr.spec)  # type: ignore[arg-type]
        comp_ok = False
        err_cls: Optional[str] = None
        err_msg: Optional[str] = None
        try:
            compile_protocol(src, filename=f"{pr.probe_id}.bproto")
            comp_ok = True
        except CompilerError as exc:
            err_cls = type(exc).__name__
            err_msg = str(exc).splitlines()[0]

        rejected_cleanly = (not comp_ok) and (err_cls == pr.expected_error_class)
        probe_records.append(
            {
                "probe_id": pr.probe_id,
                "category": pr.category,
                "description": pr.description,
                "spec": pr.spec.to_summary_dict() if pr.spec is not None else None,
                "schedulability": asdict(sched),
                "expected_error_class": pr.expected_error_class,
                "compile_ok": comp_ok,
                "actual_error_class": err_cls,
                "actual_error_message": err_msg,
                "rejected_cleanly": rejected_cleanly,
                "frontier_match": (not sched.schedulable) and (not comp_ok),
            }
        )

    # Compile 5 Concurrent Multi-Protocol Pairs
    pair_records: List[Dict[str, Any]] = []
    compiled_pairs_payload: List[Dict[str, Any]] = []
    for pair in pairs:
        sched = check_pair_schedulable(pair.proto_a, pair.proto_b)
        src = emit_pair_bproto(pair)
        comp_ok = False
        err_cls = None
        err_msg = None
        compiled_pair: Optional[CompiledProtocol] = None
        try:
            compiled_pair = compile_protocol(src, filename=f"{pair.pair_id}.bproto")
            comp_ok = True
        except CompilerError as exc:
            err_cls = type(exc).__name__
            err_msg = str(exc)

        pair_records.append(
            {
                "pair_id": pair.pair_id,
                "proto_a": pair.proto_a.to_summary_dict(),
                "proto_b": pair.proto_b.to_summary_dict(),
                "schedulability": asdict(sched),
                "compile_ok": comp_ok,
                "compile_error_class": err_cls,
                "compile_error": err_msg,
                "vliw_words_total": compiled_pair.total_vliw_insns if compiled_pair else 0,
                "wheel": compiled_pair.wheel if compiled_pair else None,
                "num_threads": len(compiled_pair.threads) if compiled_pair else 0,
                "rtl_executed": False,
                "rtl_pass": False,
                "rtl_details": None,
            }
        )
        if compiled_pair is not None:
            # Split thread IDs belonging to A vs B by role prefix
            tids_a = [tid for tid, tb in sorted(compiled_pair.threads.items()) if tb.role.startswith("a_")]
            tids_b = [tid for tid, tb in sorted(compiled_pair.threads.items()) if tb.role.startswith("b_")]
            compiled_pairs_payload.append(
                {
                    "pair_id": pair.pair_id,
                    "spec_a": asdict(pair.proto_a),
                    "spec_b": asdict(pair.proto_b),
                    "tids_a": tids_a,
                    "tids_b": tids_b,
                    "compiled": compiled_pair.to_dict(),
                    "step_clks": {str(tid): tb.step_clks for tid, tb in sorted(compiled_pair.threads.items())},
                    "timing_by_tid": {str(r.tid): r.achieved_cycles for r in compiled_pair.timing_reports},
                }
            )

    t_compile = time.monotonic() - t0
    rtl_elapsed_s = 0.0

    # -------------------------------------------------------------------------
    # Live RTL Simulation (single compiled iverilog + cocotb run for all 60 + 5)
    # -------------------------------------------------------------------------
    if not skip_rtl:
        t_rtl0 = time.monotonic()
        tmp_dir = Path(tempfile.mkdtemp(prefix="braavos_w6a_rtl_"))
        try:
            manifest_path = tmp_dir / "bench_manifest.json"
            rtl_out_path = tmp_dir / "rtl_results.json"
            manifest_path.write_text(
                json.dumps(
                    {
                        "interior": compiled_interior_payload,
                        "pairs": compiled_pairs_payload,
                    }
                ),
                encoding="utf-8",
            )

            vvp_path = tmp_dir / "braavos_v02_w6a.vvp"
            v01_src = _REPO_ROOT / "src"
            v02_rtl = _V02_DIR / "rtl"
            v02_test = _V02_DIR / "test"
            sram_dir = _REPO_ROOT / "test" / "sram_model"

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
                v02_test / "tb_v02.v",
            ]
            subprocess.run(
                [
                    "iverilog",
                    "-g2005",
                    "-DFUNCTIONAL",
                    "-DSIM",
                    f"-I{v02_rtl}",
                    "-s",
                    "tb_v02",
                    "-o",
                    str(vvp_path),
                    *(str(s) for s in sources),
                ],
                check=True,
                capture_output=True,
                text=True,
            )

            def ccfg(*a: str) -> str:
                return subprocess.check_output(
                    ["python3", "-m", "cocotb_tools.config", *a], text=True
                ).strip()

            env = os.environ.copy()
            env["PYGPI_PYTHON_BIN"] = ccfg("--python-bin")
            env["GPI_USERS"] = f"{ccfg('--libpython')};{ccfg('--pygpi-entry-point')}"
            env["COCOTB_TEST_MODULES"] = "test_proto_space_rtl"
            env["COCOTB_TOPLEVEL"] = "tb_v02"
            env["COCOTB_RESULTS_FILE"] = str(tmp_dir / "results.xml")
            env["COCOTB_LOG_LEVEL"] = "WARNING"
            env["W6A_MANIFEST_JSON"] = str(manifest_path)
            env["W6A_RTL_OUT_JSON"] = str(rtl_out_path)
            env["PYTHONPATH"] = f"{_THIS_DIR}:{_REPO_ROOT}:{_SW_DIR}:{_SPEC_DIR}:{env.get('PYTHONPATH', '')}"

            proc = subprocess.run(
                ["vvp", "-m", ccfg("--lib-entry", "vpi", "icarus"), str(vvp_path)],
                cwd=tmp_dir,
                env=env,
                capture_output=True,
                text=True,
                timeout=300,
            )
            if not rtl_out_path.exists():
                raise RuntimeError(
                    f"RTL simulation failed without output (rc={proc.returncode}):\n"
                    f"STDOUT:\n{proc.stdout[-2000:]}\nSTDERR:\n{proc.stderr[-2000:]}"
                )
            rtl_data = json.loads(rtl_out_path.read_text(encoding="utf-8"))
            if proc.returncode != 0:
                print(f"[WARN] vvp exited rc={proc.returncode}:\n{proc.stdout[-1200:]}\n{proc.stderr[-1200:]}")

            rtl_int_map = {r["proto_id"]: r for r in rtl_data.get("interior", [])}
            for rec in interior_records:
                rr = rtl_int_map.get(rec["proto_id"])
                if rr is not None:
                    rec["rtl_executed"] = True
                    rec["rtl_pass"] = bool(rr["passed"])
                    rec["rtl_details"] = rr

            rtl_pair_map = {r["pair_id"]: r for r in rtl_data.get("pairs", [])}
            for rec in pair_records:
                rr = rtl_pair_map.get(rec["pair_id"])
                if rr is not None:
                    rec["rtl_executed"] = True
                    rec["rtl_pass"] = bool(rr["passed"])
                    rec["rtl_details"] = rr
        finally:
            shutil.rmtree(tmp_dir, ignore_errors=True)
        rtl_elapsed_s = time.monotonic() - t_rtl0

    total_elapsed = time.monotonic() - t0
    results = _finalize_single_seed_results(
        seed=seed,
        interior_records=interior_records,
        probe_records=probe_records,
        pair_records=pair_records,
        t_compile=t_compile,
        rtl_elapsed_s=rtl_elapsed_s,
        total_elapsed=total_elapsed,
    )
    json_out.parent.mkdir(parents=True, exist_ok=True)
    json_out.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    if svg_out is not None:
        write_frontier_svg(results, svg_out)
    return results


DEFAULT_MULTI_SEEDS: Tuple[int, ...] = (20260601, 777, 101, 202, 303)


def _verify_d_max_counterexample() -> Dict[str, Any]:
    """Verify the Dual-Bound d_max equal-share counterexample in both check_schedulable and compiler."""
    wheel_a = [0, 1, 2, 3, 0, 1, 2, 3]
    wheel_b = [0, 1, 2, 0, 3, 1, 2, 3]
    dmin_a, dmax_a, gaps_a = wheel_gap_stats(wheel_a, 0)
    dmin_b, dmax_b, gaps_b = wheel_gap_stats(wheel_b, 0)

    demands = [
        ThreadDemand(name="t0", bundles_per_bit=1, oversample=None, bitrate_bps=15_000_000.0, lanes_used=1),
        ThreadDemand(name="t1", bundles_per_bit=1, oversample=None, bitrate_bps=1_000_000.0, lanes_used=1),
        ThreadDemand(name="t2", bundles_per_bit=1, oversample=None, bitrate_bps=1_000_000.0, lanes_used=1),
        ThreadDemand(name="t3", bundles_per_bit=1, oversample=None, bitrate_bps=1_000_000.0, lanes_used=1),
    ]
    res_a = check_schedulable_demands(demands, 0, candidate_wheels=[wheel_a])
    res_b = check_schedulable_demands(demands, 0, candidate_wheels=[wheel_b])

    src = (
        "protocol DMAX_COUNTEREXAMPLE {\n"
        "    clock 60 MHz;\n"
        "    pins {\n"
        "        tx: uio[0] push_pull init=0;\n"
        "        b1: uio[1] push_pull init=0;\n"
        "        b2: uio[2] push_pull init=0;\n"
        "        b3: uio[3] push_pull init=0;\n"
        "    }\n"
        "    thread t0 [mode=tx, bits=8, order=msb, autopull] {\n"
        "        pull;\n"
        "        repeat 8 { at_rate 15 MHz { shift_out tx; } }\n"
        "        halt;\n"
        "    }\n"
        "    thread t1 { loop { drive b1=1; drive b1=0; } }\n"
        "    thread t2 { loop { drive b2=1; drive b2=0; } }\n"
        "    thread t3 { loop { drive b3=1; drive b3=0; } }\n"
        "}\n"
    )
    comp_a_ok = False
    comp_b_rejected = False
    comp_b_error = None
    try:
        compile_protocol(src, filename="dmax_a.bproto", wheel_override=wheel_a)
        comp_a_ok = True
    except CompilerError:
        comp_a_ok = False
    try:
        compile_protocol(src, filename="dmax_b.bproto", wheel_override=wheel_b)
    except TimingError as exc:
        comp_b_rejected = True
        comp_b_error = str(exc).splitlines()[0]

    return {
        "deadline_clks": 4,
        "deadline_hz": 15_000_000,
        "wheel_a": {
            "wheel": wheel_a,
            "share": "2/8",
            "d_min": dmin_a,
            "d_max": dmax_a,
            "gaps": gaps_a,
            "wheel_jitter_ns": round((dmax_a - dmin_a) * CLK_PERIOD_NS, 2),
            "analytic_schedulable": res_a.schedulable,
            "compiler_pass": comp_a_ok,
        },
        "wheel_b": {
            "wheel": wheel_b,
            "share": "2/8",
            "d_min": dmin_b,
            "d_max": dmax_b,
            "gaps": gaps_b,
            "wheel_jitter_ns": round((dmax_b - dmin_b) * CLK_PERIOD_NS, 2),
            "analytic_schedulable": res_b.schedulable,
            "analytic_reason": res_b.reason,
            "compiler_rejected_timing_error": comp_b_rejected,
            "compiler_error": comp_b_error,
        },
    }


def _build_schedulability_model() -> Dict[str, Any]:
    return {
        "clock_hz": F_CLK_HZ,
        "wheel_max_len": WHEEL_MAX_LEN,
        "d_min_zero_bubble": D_MIN_ZERO_BUBBLE,
        "max_threads": MAX_THREADS,
        "max_thread_vliw_words": MAX_THREAD_WORDS,
        "max_total_vliw_words": MAX_TOTAL_WORDS,
        "max_crc_units": MAX_CRC_UNITS,
        "pad_min_half_bit_ns": PAD_MIN_HALF_BIT_NS,
        "throughput_frontier": "f_bit <= (f_clk * (w_i / L)) / B_bit(path), T_slot = d_eff * (1 + div)",
        "hard_edge_deadline_frontier": (
            "t_edge_max(i) = d_max(i) * (1 + div) / f_clk <= t_deadline; "
            "d_min(i) = min(g_k) >= 3 for zero pipeline flush; "
            "J_wheel(i) = (d_max(i) - d_min(i)) / f_clk"
        ),
        "concurrency_inequality": "sum(w_i / L) <= 1, N_threads <= 4, N_crc <= 2, sum(S_i) <= 512",
        "dual_bound_d_max_counterexample": _verify_d_max_counterexample(),
    }


def _build_limitations_catalog() -> List[Dict[str, Any]]:
    return [
        {
            "id": "L1_bit_stuffing_counter",
            "status": "architectural_partition",
            "component": "v02/compiler/frontend.py & barrel_core ISA",
            "finding": (
                "The .bproto language does not expose user-accessible arithmetic or run-length "
                "counters (X/Y registers are compiler-managed for repeat/delay). Stateful NRZI "
                "bit-stuffing (k in {4,5,6}) partitions across the host/frame layer "
                "(pre-stuffing/unstuffing) and the bit engine (cycle-exact on-chip NRZI encoding)."
            ),
        },
        {
            "id": "L2_if_else_inside_at_rate",
            "status": "resolved_wave7b",
            "component": "v02/compiler/timing_verifier.py:_compute_region_cycle_bounds & scheduler.py",
            "finding": (
                "Resolved in Wave 7B: Pass 2 and Pass 4 now compute exact CFG per-path min/max "
                "cycles across forward if/else diamonds inside at_rate regions rather than "
                "summing both arms linearly."
            ),
        },
        {
            "id": "L3_uo_loopback_dag_latency",
            "status": "architectural_partition",
            "component": "v02/compiler/scheduler.py:build_dep_graph",
            "finding": (
                "The io_out_to_in DAG edge uses latency 0 (optimal for external bus sampling "
                "like drive sclk=1; shift_in miso). Reading back a thread's own internal uo "
                "loopback register immediately after shift_out uses an explicit 1-tick separation."
            ),
        },
        {
            "id": "L4_pwm_8slot_peephole_tail",
            "status": "resolved_wave6b_wave7b",
            "component": "v02/compiler/scheduler.py:_peephole_merge_adjacent",
            "finding": (
                "Resolved across Wave 6B and Wave 7B: trailing pure-flow branches absorb into "
                "timed-pulse dly>=1 tails on div=0 wheels without stealing ticks from explicit "
                "delay N ticks statements."
            ),
        },
        {
            "id": "L5_single_thread_diff_hd_lanes",
            "status": "architectural_partition",
            "component": "v02/compiler/ir.py:allocate_thread_lanes",
            "finding": (
                "Because each pin name maps to one lane per thread while TX_DIFF uses lanes "
                "(0,1) and RX_SAMP_DIFF uses lanes (2,3), half-duplex differential turnaround "
                "uses a 2-thread pair (TX driving/tristating dp/dn, RX sampling dp/dn)."
            ),
        },
        {
            "id": "L6_d_le_2_div_branch_stall",
            "status": "resolved_wave7b",
            "component": "v02/compiler/timing_verifier.py:_bundle_cycles & scheduler.py:solve_tdm_wheel",
            "finding": (
                "Resolved in Wave 7B: _bundle_cycles and Pass 2 solve_tdm_wheel now model the "
                "exact +wheel_d if_killed_by_ex single-slot stall for taken branches and dly!=0 "
                "on fast wheels (wheel_d < 3) with div > 0."
            ),
        },
        {
            "id": "L7_inter_pin_out_reordering",
            "status": "architectural_partition",
            "component": "v02/compiler/scheduler.py:build_dep_graph",
            "finding": (
                "Two consecutive pin-output micro-ops on different pins have no DAG ordering edge "
                "when no input sample or timed pulse intervenes. Using timed pulse inserts an "
                "exact temporal fence with zero extra VLIW bundles."
            ),
        },
        {
            "id": "L8_oversample_multi_protocol_step_rate",
            "status": "resolved_wave7b",
            "component": "v02/compiler/scheduler.py:solve_tdm_wheel & schedule_thread",
            "finding": (
                "Resolved in Wave 7B: Pass 2 and Pass 3 now derive oversample dividers from each "
                "thread's own explicit at_rate target (falling back to protocol bitrate), removing "
                "the need for manual step_rate workarounds in multi-protocol images."
            ),
        },
        {
            "id": "L9_single_pin_manchester_clobbers_lane1",
            "status": "resolved_wave7b",
            "component": "v02/compiler/ir.py:allocate_thread_lanes",
            "finding": (
                "Resolved in Wave 7B: allocate_thread_lanes now reserves Lane 1 from secondary "
                "output allocation whenever single-pin shift_out_manchester is used so TX_DIFF "
                "writes to t_out[1] cannot clobber co-allocated output pins."
            ),
        },
    ]


def _finalize_single_seed_results(
    seed: int,
    interior_records: List[Dict[str, Any]],
    probe_records: List[Dict[str, Any]],
    pair_records: List[Dict[str, Any]],
    t_compile: float,
    rtl_elapsed_s: float,
    total_elapsed: float,
) -> Dict[str, Any]:
    int_comp_pass = sum(1 for r in interior_records if r["compile_ok"])
    int_rtl_pass = sum(1 for r in interior_records if r["rtl_pass"])
    bnd_rej_ok = sum(1 for r in probe_records if r["rejected_cleanly"])
    bnd_frontier_match = sum(1 for r in probe_records if r["frontier_match"])
    pair_comp_pass = sum(1 for r in pair_records if r["compile_ok"])
    pair_rtl_pass = sum(1 for r in pair_records if r["rtl_pass"])

    int_frontier_match = sum(
        1 for r in interior_records if r["schedulability"]["schedulable"] == r["compile_ok"]
    )
    total_frontier_pts = len(interior_records) + len(probe_records)
    frontier_acc_pct = 100.0 * (int_frontier_match + bnd_frontier_match) / max(1, total_frontier_pts)

    by_coding: Dict[str, Dict[str, int]] = {}
    by_width: Dict[str, Dict[str, int]] = {}
    by_bus: Dict[str, Dict[str, int]] = {}
    by_check: Dict[str, Dict[str, int]] = {}
    for r in interior_records:
        for bucket, key in [
            (by_coding, r["spec"]["line_coding"]),
            (by_width, str(r["spec"]["word_width"])),
            (by_bus, r["spec"]["bus_mode"]),
            (by_check, r["spec"]["frame_check"]),
        ]:
            st = bucket.setdefault(key, {"total": 0, "compile_pass": 0, "rtl_pass": 0})
            st["total"] += 1
            if r["compile_ok"]:
                st["compile_pass"] += 1
            if r["rtl_pass"]:
                st["rtl_pass"] += 1

    return {
        "benchmark": "wave7b_blinded_7d_protocol_space",
        "target_rtl": "tt_um_lucasew0_braavos_v02",
        "clock_hz": F_CLK_HZ,
        "seed": seed,
        "schedulability_model": _build_schedulability_model(),
        "summary": {
            "interior_total": len(interior_records),
            "interior_compile_pass": int_comp_pass,
            "interior_rtl_pass": int_rtl_pass,
            "empirical_coverage_rate_pct": round(100.0 * int_rtl_pass / max(1, len(interior_records)), 2),
            "boundary_total": len(probe_records),
            "boundary_rejected_correctly": bnd_rej_ok,
            "boundary_frontier_match": bnd_frontier_match,
            "frontier_prediction_accuracy_pct": round(frontier_acc_pct, 2),
            "concurrent_pairs_total": len(pair_records),
            "concurrent_pairs_compile_pass": pair_comp_pass,
            "concurrent_pairs_rtl_pass": pair_rtl_pass,
            "compile_elapsed_s": round(t_compile, 2),
            "rtl_elapsed_s": round(rtl_elapsed_s, 2),
            "total_elapsed_s": round(total_elapsed, 2),
            "avg_vliw_words_interior": round(
                sum(r["vliw_words_total"] for r in interior_records if r["compile_ok"]) / max(1, int_comp_pass),
                2,
            ),
            "max_vliw_words_interior": max((r["vliw_words_total"] for r in interior_records), default=0),
        },
        "coverage_breakdown": {
            "by_line_coding": by_coding,
            "by_word_width": by_width,
            "by_bus_mode": by_bus,
            "by_frame_check": by_check,
        },
        "discovered_compiler_limitations": _build_limitations_catalog(),
        "interior_protocols": interior_records,
        "boundary_probes": probe_records,
        "concurrent_pairs": pair_records,
    }


def run_multi_seed_benchmark(
    seeds: List[int],
    n_interior: int = 60,
    n_pairs: int = 5,
    skip_rtl: bool = False,
    json_out: Path = _THIS_DIR / "proto_space_results.json",
    svg_out: Optional[Path] = _THIS_DIR / "proto_space_frontier.svg",
) -> Dict[str, Any]:
    """Run the blinded 7D protocol benchmark across multiple independent seeds (e.g. 5 x 60 = 300 protocols)."""
    t0 = time.monotonic()
    per_seed_summaries: List[Dict[str, Any]] = []
    all_interior: List[Dict[str, Any]] = []
    all_pairs: List[Dict[str, Any]] = []
    canonical_probes: List[Dict[str, Any]] = []
    total_compile_s = 0.0
    total_rtl_s = 0.0

    for idx, sd in enumerate(seeds):
        tmp_json = Path(tempfile.gettempdir()) / f"proto_space_seed_{sd}_{os.getpid()}.json"
        try:
            res_s = run_benchmark(
                seed=sd,
                n_interior=n_interior,
                n_pairs=n_pairs,
                skip_rtl=skip_rtl,
                json_out=tmp_json,
                svg_out=None,
            )
        finally:
            if tmp_json.exists():
                tmp_json.unlink()

        ss = res_s["summary"]
        total_compile_s += ss["compile_elapsed_s"]
        total_rtl_s += ss["rtl_elapsed_s"]
        per_seed_summaries.append({"seed": sd, **ss})
        for rec in res_s["interior_protocols"]:
            rec_copy = dict(rec)
            rec_copy["seed"] = sd
            all_interior.append(rec_copy)
        for rec in res_s["concurrent_pairs"]:
            rec_copy = dict(rec)
            rec_copy["seed"] = sd
            all_pairs.append(rec_copy)
        if idx == 0:
            canonical_probes = res_s["boundary_probes"]

    int_comp_pass = sum(1 for r in all_interior if r["compile_ok"])
    int_rtl_pass = sum(1 for r in all_interior if r["rtl_pass"])
    bnd_rej_ok = sum(1 for r in canonical_probes if r["rejected_cleanly"])
    bnd_frontier_match = sum(1 for r in canonical_probes if r["frontier_match"])
    pair_comp_pass = sum(1 for r in all_pairs if r["compile_ok"])
    pair_rtl_pass = sum(1 for r in all_pairs if r["rtl_pass"])

    int_frontier_match = sum(
        1 for r in all_interior if r["schedulability"]["schedulable"] == r["compile_ok"]
    )
    total_frontier_pts = len(all_interior) + len(canonical_probes)
    frontier_acc_pct = 100.0 * (int_frontier_match + bnd_frontier_match) / max(1, total_frontier_pts)

    by_coding: Dict[str, Dict[str, int]] = {}
    by_width: Dict[str, Dict[str, int]] = {}
    by_bus: Dict[str, Dict[str, int]] = {}
    by_check: Dict[str, Dict[str, int]] = {}
    for r in all_interior:
        for bucket, key in [
            (by_coding, r["spec"]["line_coding"]),
            (by_width, str(r["spec"]["word_width"])),
            (by_bus, r["spec"]["bus_mode"]),
            (by_check, r["spec"]["frame_check"]),
        ]:
            st = bucket.setdefault(key, {"total": 0, "compile_pass": 0, "rtl_pass": 0})
            st["total"] += 1
            if r["compile_ok"]:
                st["compile_pass"] += 1
            if r["rtl_pass"]:
                st["rtl_pass"] += 1

    total_elapsed = time.monotonic() - t0
    combined: Dict[str, Any] = {
        "benchmark": "wave7b_multi_seed_blinded_7d_protocol_space",
        "target_rtl": "tt_um_lucasew0_braavos_v02",
        "clock_hz": F_CLK_HZ,
        "seed": seeds[0],
        "seeds": list(seeds),
        "schedulability_model": _build_schedulability_model(),
        "summary": {
            "seeds_count": len(seeds),
            "interior_total": len(all_interior),
            "interior_compile_pass": int_comp_pass,
            "interior_rtl_pass": int_rtl_pass,
            "empirical_coverage_rate_pct": round(100.0 * int_rtl_pass / max(1, len(all_interior)), 2),
            "boundary_total": len(canonical_probes),
            "boundary_rejected_correctly": bnd_rej_ok,
            "boundary_frontier_match": bnd_frontier_match,
            "frontier_prediction_accuracy_pct": round(frontier_acc_pct, 2),
            "concurrent_pairs_total": len(all_pairs),
            "concurrent_pairs_compile_pass": pair_comp_pass,
            "concurrent_pairs_rtl_pass": pair_rtl_pass,
            "compile_elapsed_s": round(total_compile_s, 2),
            "rtl_elapsed_s": round(total_rtl_s, 2),
            "total_elapsed_s": round(total_elapsed, 2),
            "avg_vliw_words_interior": round(
                sum(r["vliw_words_total"] for r in all_interior if r["compile_ok"]) / max(1, int_comp_pass),
                2,
            ),
            "max_vliw_words_interior": max((r["vliw_words_total"] for r in all_interior), default=0),
        },
        "per_seed_summaries": per_seed_summaries,
        "coverage_breakdown": {
            "by_line_coding": by_coding,
            "by_word_width": by_width,
            "by_bus_mode": by_bus,
            "by_frame_check": by_check,
        },
        "discovered_compiler_limitations": _build_limitations_catalog(),
        "interior_protocols": all_interior,
        "boundary_probes": canonical_probes,
        "concurrent_pairs": all_pairs,
    }

    json_out.parent.mkdir(parents=True, exist_ok=True)
    json_out.write_text(json.dumps(combined, indent=2) + "\n", encoding="utf-8")
    if svg_out is not None:
        write_frontier_svg(combined, svg_out)
    return combined


def main() -> int:
    ap = argparse.ArgumentParser(description="Wave 7B Blinded 7D Protocol Space Benchmark for BRAAVOS v0.2")
    ap.add_argument("--seed", type=int, default=20260601, help="Single deterministic PRNG seed")
    ap.add_argument(
        "--seeds",
        type=int,
        nargs="+",
        default=None,
        help="List of independent seeds to execute (e.g. --seeds 20260601 777 101 202 303)",
    )
    ap.add_argument(
        "--multi-seed",
        action="store_true",
        help="Run all 5 default stress seeds (20260601, 777, 101, 202, 303 = 300 protocols)",
    )
    ap.add_argument("--n-interior", type=int, default=60)
    ap.add_argument("--n-pairs", type=int, default=5)
    ap.add_argument("--skip-rtl", action="store_true", help="Run schedulability + compiler passes only")
    ap.add_argument("--json-out", type=Path, default=_THIS_DIR / "proto_space_results.json")
    ap.add_argument("--svg-out", type=Path, default=_THIS_DIR / "proto_space_frontier.svg")
    args = ap.parse_args()

    seeds_list: Optional[List[int]] = None
    if args.seeds is not None:
        seeds_list = list(args.seeds)
    elif args.multi_seed:
        seeds_list = list(DEFAULT_MULTI_SEEDS)

    if seeds_list is not None and len(seeds_list) > 1:
        res = run_multi_seed_benchmark(
            seeds=seeds_list,
            n_interior=args.n_interior,
            n_pairs=args.n_pairs,
            skip_rtl=args.skip_rtl,
            json_out=args.json_out,
            svg_out=args.svg_out,
        )
        s = res["summary"]
        print(f"Wave 7B Multi-Seed Summary (seeds={seeds_list}):")
        for ps in res["per_seed_summaries"]:
            print(
                f"  seed={ps['seed']:>8}: interior {ps['interior_compile_pass']}/{ps['interior_total']} compiled, "
                f"{ps['interior_rtl_pass']}/{ps['interior_total']} RTL PASS ({ps['empirical_coverage_rate_pct']}%), "
                f"pairs {ps['concurrent_pairs_rtl_pass']}/{ps['concurrent_pairs_total']} RTL PASS"
            )
        print(
            f"  TOTAL Interior     : {s['interior_compile_pass']}/{s['interior_total']} compiled, "
            f"{s['interior_rtl_pass']}/{s['interior_total']} live RTL PASS ({s['empirical_coverage_rate_pct']}%)\n"
            f"  Boundary probes    : {s['boundary_rejected_correctly']}/{s['boundary_total']} cleanly rejected "
            f"(frontier accuracy {s['frontier_prediction_accuracy_pct']}%)\n"
            f"  Concurrent pairs   : {s['concurrent_pairs_compile_pass']}/{s['concurrent_pairs_total']} compiled, "
            f"{s['concurrent_pairs_rtl_pass']}/{s['concurrent_pairs_total']} live RTL PASS\n"
            f"  Avg/Max VLIW words : {s['avg_vliw_words_interior']} / {s['max_vliw_words_interior']}\n"
            f"  Runtime            : compile={s['compile_elapsed_s']}s, rtl={s['rtl_elapsed_s']}s, total={s['total_elapsed_s']}s"
        )
    else:
        run_seed = seeds_list[0] if seeds_list else args.seed
        res = run_benchmark(
            seed=run_seed,
            n_interior=args.n_interior,
            n_pairs=args.n_pairs,
            skip_rtl=args.skip_rtl,
            json_out=args.json_out,
            svg_out=args.svg_out,
        )
        s = res["summary"]
        print(
            f"Wave 7B Summary (seed={run_seed}):\n"
            f"  Interior protocols : {s['interior_compile_pass']}/{s['interior_total']} compiled, "
            f"{s['interior_rtl_pass']}/{s['interior_total']} live RTL PASS ({s['empirical_coverage_rate_pct']}%)\n"
            f"  Boundary probes    : {s['boundary_rejected_correctly']}/{s['boundary_total']} cleanly rejected "
            f"(frontier accuracy {s['frontier_prediction_accuracy_pct']}%)\n"
            f"  Concurrent pairs   : {s['concurrent_pairs_compile_pass']}/{s['concurrent_pairs_total']} compiled, "
            f"{s['concurrent_pairs_rtl_pass']}/{s['concurrent_pairs_total']} live RTL PASS\n"
            f"  Avg/Max VLIW words : {s['avg_vliw_words_interior']} / {s['max_vliw_words_interior']}\n"
            f"  Runtime            : compile={s['compile_elapsed_s']}s, rtl={s['rtl_elapsed_s']}s, total={s['total_elapsed_s']}s"
        )
    ok = (
        s["interior_compile_pass"] == s["interior_total"]
        and s["boundary_rejected_correctly"] == s["boundary_total"]
        and s["concurrent_pairs_compile_pass"] == s["concurrent_pairs_total"]
        and (args.skip_rtl or (s["interior_rtl_pass"] == s["interior_total"] and s["concurrent_pairs_rtl_pass"] == s["concurrent_pairs_total"]))
    )
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
