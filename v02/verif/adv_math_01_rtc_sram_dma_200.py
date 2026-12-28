#!/usr/bin/env python3
"""
Track 14A — Adversarial Math-Driven RTC vs Live RTL Verification Campaign (236 Live Chip Cliffs).

Targets BRAAVOS v0.3.3 (`tt_um_lucasew0_braavos_v02` + behavioral IHP SRAM macros):
  - Shared SRAM #3 4-master hierarchy (Host SPI > Byte-Engine > DMA0 <-> DMA1)
  - Split-bank SRAM #3 / SRAM #4 + shared Ext2 DMA single command port (TX+BANK+TURN arbiter)
  - Exact `src/braavos_fifo.v` 4x16 FWFT FIFO (`do_push = push && (cnt != 3'd4)` full&&pop drop)
  - Byte-Engine RX-drain rate cliffs under concurrent Host SPI contention
  - Short DMA descriptors (`demand > len`, both `wrap=0` and `wrap=1`, RX & TX)

6 Stratified Adversarial Families (236 distinct live-chip cases):
  - Family A (56 cases): Same-bank 3-master & 4-master SRAM #3 frontier (util 80%..135%,
                         BE st/ld/alu, Host SPI on/off, DMA0/DMA1 P in {1,2,3,4,6,8}, phases 0..7)
  - Family B (48 cases): Split-bank (DMA0->SRAM#3, DMA1->SRAM#4 & swapped) with BE ST/LD +
                         Host SPI on SRAM #3, probing P7+Host & non-overlapping cliffs (phases 0..7)
  - Family C (32 cases): `braavos_fifo.v` `full && pop` exact B_max=3 vs B_max=4 cliff via
                         XBAR pre-kick (all 4 thread RX FIFOs) + BE RX-drain finite bursts (N=3..12)
  - Family D (36 cases): Mixed TX+RX & dual-TX simultaneous DMA workloads (same-bank & split-bank,
                         2.0/clk, 1.5/clk, 1.0/clk, 0.75/clk, TX ready-channel bypass & starvation check)
  - Family E (32 cases): Randomized Byte-Engine RX-drain rate cliffs (word_period hugging
                         loop_clks in {24,30,35,40,45} with concurrent Host SPI contention)
  - Family F (32 cases): Short DMA descriptors (demand > len, wrap=0 & wrap=1, RX & TX, plus
                         matched controls) verified via `analyze_compiled_protocol` AND live RTL

Usage:
  python3 v02/verif/adv_math_01_rtc_sram_dma_200.py
"""

from __future__ import annotations

import json
import os
import random
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_REPO_ROOT = Path(os.environ.get("BRAAVOS_REPO_ROOT", str(_THIS_DIR.parents[1])))
for _p in (
    str(_THIS_DIR),
    str(_REPO_ROOT),
    str(_REPO_ROOT / "v02" / "compiler"),
    str(_REPO_ROOT / "v02" / "sw"),
    str(_REPO_ROOT / "sw"),
):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import rtc_admission as RTC  # noqa: E402
import v02_defs as D  # noqa: E402
from braavos import byteasm  # noqa: E402
from v02.compiler.backend import CompiledProtocol, CompiledThread  # noqa: E402
from v02.compiler.timing_verifier import TimingReportEntry  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

SIM_WORK_DIR = Path("/tmp/adv_math_01_sim")
RESULTS_JSON_PATH = _THIS_DIR / "adv_math_01_rtc_sram_dma_200_results.json"

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


# =============================================================================
# VLIW & Byte-Engine Program Builders (Exact Cycle-Accurate Timing)
# =============================================================================
def build_be_contender(kind: str, scratch_addr: int = 0x01FE, unroll: int = 24) -> List[int]:
    """Assemble Byte-Engine SRAM #3 contender (`st`=33.3%, `ld`=25.0%, `alu`=20.0%)."""
    if kind == "st":
        lines = [f"li r3, {scratch_addr}", "ldi r1, 0x5A", "loop:"]
        for _ in range(unroll):
            lines.append("st r1, [r3+0]")
        lines.append("b loop")
    elif kind == "ld":
        lines = [f"li r3, {scratch_addr}", "loop:"]
        for _ in range(unroll):
            lines.append("ld r1, [r3+0]")
        lines.append("b loop")
    elif kind == "alu":
        lines = ["ldi r1, 1", "loop:"]
        for _ in range(unroll):
            lines.append("nop")
        lines.append("b loop")
    else:
        raise ValueError(f"Unknown BE contender kind: {kind}")
    words, _ = byteasm.assemble("\n".join(lines))
    assert len(words) <= 0x20, f"BE contender '{kind}' too large: {len(words)} words"
    return words


def build_be_rx_drain(tid: int, n_words: int, loop_clks: int = 35, dst_addr: int = 0x0080) -> List[int]:
    """Assemble exact cycle-counted Byte-Engine RX FIFO drainer for loop_clks in {24,30,35,40,45}."""
    rx_port = (tid << 5) + D.T_RXDATA
    ev_mask = 1 << tid
    if loop_clks == 24:
        # waitev(6) + in(8) + addi(5) + bne(5) = 24 clks
        body = [
            f"waitev {ev_mask}",
            "in   r1, RX_PORT",
            "addi r4, r4, -1",
            "bne  rx_loop",
        ]
    elif loop_clks == 30:
        # waitev(6) + in(8) + st(6) + addi(5) + bne(5) = 30 clks
        body = [
            f"waitev {ev_mask}",
            "in   r1, RX_PORT",
            "st   r1, [r3+0]",
            "addi r4, r4, -1",
            "bne  rx_loop",
        ]
    elif loop_clks == 35:
        # waitev(6) + in(8) + st(6) + addi(5) + addi(5) + bne(5) = 35 clks
        body = [
            f"waitev {ev_mask}",
            "in   r1, RX_PORT",
            "st   r1, [r3+0]",
            "addi r3, r3, 1",
            "addi r4, r4, -1",
            "bne  rx_loop",
        ]
    elif loop_clks == 40:
        # 35 + 1 nop(5) = 40 clks
        body = [
            f"waitev {ev_mask}",
            "in   r1, RX_PORT",
            "st   r1, [r3+0]",
            "nop",
            "addi r3, r3, 1",
            "addi r4, r4, -1",
            "bne  rx_loop",
        ]
    elif loop_clks == 45:
        # 35 + 2 nop(10) = 45 clks
        body = [
            f"waitev {ev_mask}",
            "in   r1, RX_PORT",
            "st   r1, [r3+0]",
            "nop",
            "nop",
            "addi r3, r3, 1",
            "addi r4, r4, -1",
            "bne  rx_loop",
        ]
    else:
        raise ValueError(f"Unsupported BE RX drain loop_clks={loop_clks}")

    lines = [
        f"RX_PORT = {rx_port}",
        "start:",
        f"    li   r3, {dst_addr}",
        f"    ldi  r4, {n_words}",
        "rx_loop:",
    ] + [f"    {ins}" for ins in body] + ["    halt"]
    words, _ = byteasm.assemble("\n".join(lines))
    assert len(words) <= 0x20, f"BE rx drain too large: {len(words)}"
    return words


def be_rx_drain_offsets(loop_clks: int) -> Tuple[int, ...]:
    """Exact SRAM #3 fetch+store cycle offsets mod loop_clks for build_be_rx_drain."""
    if loop_clks == 24:
        return (0, 6, 14, 19)
    if loop_clks == 30:
        return (0, 6, 14, 16, 20, 25)
    if loop_clks == 35:
        return (0, 6, 14, 16, 20, 25, 30)
    if loop_clks == 40:
        return (0, 6, 14, 16, 20, 25, 30, 35)
    if loop_clks == 45:
        return (0, 6, 14, 16, 20, 25, 30, 35, 40)
    raise ValueError(f"Unsupported loop_clks={loop_clks}")


def build_rx_stream_asm(total_samples: int, wheel_d: int = 2) -> V02Asm:
    """Zero-gap `rx=SAMP_L0` VLIW program (1 sample/thread-slot, zero pipeline flush even at d=1)."""
    asm = V02Asm()
    rem = total_samples
    if wheel_d == 1:
        # Use body_len=2 on d=1 to completely avoid ex_rpt_1inst_flush
        while rem > 0:
            if rem <= 4:
                for _ in range(rem):
                    asm.insn(rx="SAMP_L0")
                rem = 0
            else:
                pairs = min(127, (rem - 1) // 2)
                asm.rpt(body_len=2, count=pairs, rx="SAMP_L0")
                asm.insn(rx="SAMP_L0")
                asm.insn(rx="SAMP_L0")
                rem -= 1 + 2 * pairs
    else:
        while rem > 0:
            if rem == 1:
                asm.insn(rx="SAMP_L0")
                rem -= 1
            else:
                chunk = min(128, rem)
                asm.rpt(body_len=1, count=chunk - 1, rx="SAMP_L0")
                asm.insn(rx="SAMP_L0")
                rem -= chunk
    asm.halt()
    return asm


def build_tx_pull_stream_asm(n_words: int, slots_per_word: int = 1, wheel_d: int = 2) -> V02Asm:
    """Exact-cadence explicit `TX_PULL` stream (1 pull every `slots_per_word` slots, zero flush).

    Using explicit `TX_PULL` ensures every single empty-FIFO attempt permanently skips a pop,
    so `n_words - (dma_words_done - tx_lvl)` gives the exact live RTL TX underflow count.
    """
    assert 1 <= slots_per_word <= 8
    asm = V02Asm()
    rem = n_words
    first_chunk = True

    if slots_per_word == 1:
        if wheel_d == 1:
            while rem > 0:
                if rem <= 4:
                    for _ in range(rem):
                        asm.insn(tx="PULL")
                    rem = 0
                else:
                    pairs = min(127, (rem - 1) // 2)
                    asm.rpt(body_len=2, count=pairs, tx="PULL")
                    asm.insn(tx="PULL")
                    asm.insn(tx="PULL")
                    rem -= 1 + 2 * pairs
        else:
            while rem > 0:
                if rem == 1:
                    asm.insn(tx="PULL")
                    rem -= 1
                else:
                    chunk = min(128, rem)
                    asm.rpt(body_len=1, count=chunk - 1, tx="PULL")
                    asm.insn(tx="PULL")
                    rem -= chunk
    else:
        while rem > 0:
            if not first_chunk:
                for _ in range(slots_per_word - 1):
                    asm.insn()
            first_chunk = False
            if rem == 1:
                asm.insn(tx="PULL")
                rem -= 1
            else:
                chunk = min(128, rem)
                asm.rpt(body_len=slots_per_word, count=chunk - 1, tx="PULL")
                for _ in range(slots_per_word - 1):
                    asm.insn()
                asm.insn(tx="PULL")
                rem -= chunk
    asm.halt()
    return asm


def build_fd_single_thread_asm(total_slots: int, tx_every: int) -> V02Asm:
    """Single-thread full-duplex program on wheel `[0]` (`d=1`) with RX `SAMP_L0` every slot
    and explicit `TX_PULL` every `tx_every` slots (`tx_every` in {1, 2})."""
    assert tx_every in (1, 2)
    asm = V02Asm()
    rem = total_slots
    if tx_every == 1:
        # 1 TX_PULL + 1 SAMP_L0 every single clock (2.0 transfers/clk when rx_bits=1, or 1.5 when rx_bits=2!)
        while rem > 0:
            if rem <= 4:
                for _ in range(rem):
                    asm.insn(tx="PULL", rx="SAMP_L0")
                rem = 0
            else:
                pairs = min(127, (rem - 1) // 2)
                asm.rpt(body_len=2, count=pairs, tx="PULL", rx="SAMP_L0")
                asm.insn(tx="PULL", rx="SAMP_L0")
                asm.insn(tx="PULL", rx="SAMP_L0")
                rem -= 1 + 2 * pairs
    else:
        # TX_PULL on even slots (0, 2, 4, ...), SAMP_L0 on every slot -> 0.5 TX/clk + (1/rx_bits) RX/clk
        assert total_slots % 2 == 0
        pairs_total = total_slots // 2
        first = True
        while pairs_total > 0:
            if not first:
                asm.insn(rx="SAMP_L0")
            first = False
            if pairs_total == 1:
                asm.insn(tx="PULL", rx="SAMP_L0")
                asm.insn(rx="SAMP_L0")
                pairs_total = 0
            else:
                chunk = min(128, pairs_total)
                asm.rpt(body_len=2, count=chunk - 1, tx="PULL", rx="SAMP_L0")
                asm.insn(rx="SAMP_L0")
                asm.insn(tx="PULL", rx="SAMP_L0")
                pairs_total -= chunk
        # Final trailing SAMP_L0 to complete last pair
        asm.insn(rx="SAMP_L0")
    asm.halt()
    return asm


def make_be_profile(be_kind: Optional[str]) -> RTC.ByteEngineProfile:
    if be_kind is None:
        return RTC.ByteEngineProfile(active=False)
    if be_kind == "st":
        return RTC.ByteEngineProfile.st_contender()
    if be_kind == "ld":
        return RTC.ByteEngineProfile.ld_contender()
    if be_kind == "alu":
        return RTC.ByteEngineProfile.alu_contender()
    raise ValueError(f"Unknown be_kind: {be_kind}")


def wheel_for_period_single(word_period: int) -> Tuple[List[Optional[int]], int]:
    """Return `(wheel, rx_bits)` giving exact zero-jitter `word_period` for single thread T0."""
    # Prefer d in {4, 3, 2, 5, 7, 6, 8, 1} so rx_bits is cleanly in 1..16
    for d in (4, 3, 2, 5, 7, 6, 8, 1):
        if word_period % d == 0:
            bits = word_period // d
            if 1 <= bits <= 16:
                wheel: List[Optional[int]] = [0] + [None] * (d - 1)
                return wheel, bits
    raise ValueError(f"Cannot realize exact word_period={word_period} with d in 1..8 and bits in 1..16")


def wheel_for_dual_periods(p0: int, p1: int) -> Tuple[List[Optional[int]], int, int, int, int]:
    """Return `(wheel, b0, b1, d0, d1)` giving exact zero-jitter `(p0, p1)` for T0 and T1."""
    # Exact symmetric/asymmetric zero-jitter wheels with length <= 8
    candidates: List[Tuple[List[Optional[int]], int, int]] = [
        ([0, 1], 2, 2),
        ([0, 1, 2], 3, 3),
        ([0, 1, 0, 2], 2, 4),
        ([1, 0, 1, 2], 4, 2),
        ([0, 1, 2, 3], 4, 4),
        ([0, 1, 0, 2, 0, 1], 2, 3),  # Note: T1 at 1,5 has gaps 2,4 (handled below only if exact not found)
    ]
    # First search strictly zero-jitter wheels:
    for w, d0, d1 in candidates[:5]:
        if p0 % d0 == 0 and p1 % d1 == 0:
            b0, b1 = p0 // d0, p1 // d1
            if 1 <= b0 <= 16 and 1 <= b1 <= 16:
                return w, b0, b1, d0, d1
    # Check length-6 wheel [0, 1, 0, 2, 0, None]? T0 at 0,2,4 (d=2), T1 at 1 (d=6)
    for w, d0, d1 in (
        ([0, 1, 0, None, 0, None], 2, 6),
        ([1, 0, 1, None, 1, None], 6, 2),
        ([0, 1, None, 0, None, None], 3, 6),
        ([0, 1, 2, 3, 2, 3], 6, 6),
        ([0, 1, 2, 3, 2, 3, 2, 3], 8, 8),
    ):
        if p0 % d0 == 0 and p1 % d1 == 0:
            b0, b1 = p0 // d0, p1 // d1
            if 1 <= b0 <= 16 and 1 <= b1 <= 16:
                return w, b0, b1, d0, d1
    # Fallback: asymmetric wheel [0, 1, 0, None, 0, 1] -> T0 d=2, T1 gaps (2, 4) avg 3!
    if p0 % 2 == 0 and p1 % 3 == 0:
        b0, b1 = p0 // 2, p1 // 3
        if 1 <= b0 <= 16 and 1 <= b1 <= 16:
            return [0, 1, 0, None, 0, 1], b0, b1, 2, 3
    if p0 % 3 == 0 and p1 % 2 == 0:
        b0, b1 = p0 // 3, p1 // 2
        if 1 <= b0 <= 16 and 1 <= b1 <= 16:
            return [1, 0, 1, None, 1, 0], b0, b1, 3, 2
    raise ValueError(f"Cannot build wheel for (p0={p0}, p1={p1})")


def _wheel_gaps(wheel: Sequence[Optional[int]], tid: int) -> Tuple[int, int]:
    pos = [i for i, x in enumerate(wheel) if x == tid]
    if not pos:
        return len(wheel), len(wheel)
    wlen = len(wheel)
    gaps = [
        (pos[(i + 1) % len(pos)] - pos[i]) if pos[(i + 1) % len(pos)] > pos[i]
        else (wlen - pos[i] + pos[(i + 1) % len(pos)])
        for i in range(len(pos))
    ]
    return min(gaps), max(gaps)


# =============================================================================
# Build All 224 Stratified Adversarial Cases (Families A - F)
# =============================================================================
def build_all_cases() -> List[Dict[str, Any]]:
    cases: List[Dict[str, Any]] = []
    rng = random.Random(20261401)

    def _add(case: Dict[str, Any]) -> None:
        cases.append(case)

    # -------------------------------------------------------------------------
    # FAMILY A (52 cases): Same-bank 3-master & 4-master SRAM #3 frontier
    #   util 80%..135%, BE in {st, ld, alu}, Host in {False, True},
    #   DMA0/DMA1 P in {1, 2, 3, 4, 6, 8}, swept across phase delays 0..7
    # -------------------------------------------------------------------------
    # A1: Single-DMA 3-master (BE + Host + DMA0) on wheel [0] (8 cases, P0 in {1, 2})
    a1_specs = [
        ("st", False, 1, 64, 0),
        ("st", True,  1, 64, 2),
        ("ld", False, 1, 64, 5),
        ("alu", True, 1, 64, 7),
        ("st", False, 2, 96, 1),
        ("st", True,  2, 96, 3),
        ("ld", True,  2, 96, 4),
        ("st", True,  2, 128, 6),
    ]
    for i, (be_k, h_on, p0, n0, ph) in enumerate(a1_specs):
        _add({
            "id": f"A_{len([c for c in cases if c['family']=='A'])+1:02d}",
            "family": "A",
            "kind": "dma_sram",
            "desc": f"SameBank 3M: BE={be_k} H={int(h_on)} DMA0(P={p0}) ph={ph}",
            "wheel": [0],
            "be_kind": be_k,
            "host_on": h_on,
            "phase_delay": ph,
            "t0": {"dir": "rx", "p": p0, "bits": p0, "words": n0, "sram": 0},
            "t1": None,
        })

    # A2: Razor 100.0% vs 101.6% Dual-DMA SRAM #3 cliffs across ALL 8 phases 0..7 (24 cases)
    #   - BE ST (33.3%) + DMA0 P=2 (50%) + DMA1 P=6 (16.7%) + Host OFF = 100.0% (all 8 phases!)
    for ph in range(8):
        _add({
            "id": f"A_{len([c for c in cases if c['family']=='A'])+1:02d}",
            "family": "A",
            "kind": "dma_sram",
            "desc": f"SameBank 100.0% cliff: BE=st H=0 DMA0(P=2)+DMA1(P=6) ph={ph}",
            "wheel": [0, 1],
            "be_kind": "st",
            "host_on": False,
            "phase_delay": ph,
            "t0": {"dir": "rx", "p": 2, "bits": 1, "words": 288, "sram": 0},
            "t1": {"dir": "rx", "p": 6, "bits": 3, "words": 96,  "sram": 0},
        })
    #   - BE ST (33.3%) + DMA0 P=2 (50%) + DMA1 P=6 (16.7%) + Host ON = 101.6% (4 phases)
    for ph in (0, 2, 5, 7):
        _add({
            "id": f"A_{len([c for c in cases if c['family']=='A'])+1:02d}",
            "family": "A",
            "kind": "dma_sram",
            "desc": f"SameBank 101.6% Host-tips cliff: BE=st H=1 DMA0(P=2)+DMA1(P=6) ph={ph}",
            "wheel": [0, 1],
            "be_kind": "st",
            "host_on": True,
            "phase_delay": ph,
            "t0": {"dir": "rx", "p": 2, "bits": 1, "words": 324, "sram": 0},
            "t1": {"dir": "rx", "p": 6, "bits": 3, "words": 108, "sram": 0},
        })
    #   - BE LD (25.0%) + DMA0 P=2 (50%) + DMA1 P=4 (25%) + Host OFF=100.0% / ON=101.6% (8 cases)
    for h_on, phs in ((False, (0, 1, 3, 6)), (True, (1, 4, 6, 7))):
        n0 = 280 if h_on else 240
        n1 = 140 if h_on else 120
        _u = "101.6%" if h_on else "100.0%"
        for ph in phs:
            _add({
                "id": f"A_{len([c for c in cases if c['family']=='A'])+1:02d}",
                "family": "A",
                "kind": "dma_sram",
                "desc": f"SameBank {_u} LD cliff: BE=ld H={int(h_on)} DMA0(P=2)+DMA1(P=4) ph={ph}",
                "wheel": [0, 1],
                "be_kind": "ld",
                "host_on": h_on,
                "phase_delay": ph,
                "t0": {"dir": "rx", "p": 2, "bits": 1, "words": n0, "sram": 0},
                "t1": {"dir": "rx", "p": 4, "bits": 2, "words": n1, "sram": 0},
            })
    #   - BE ST (33.3%) + DMA0 P=3 (33.3%) + DMA1 P=3 (33.3%) + Host OFF/ON (4 cases)
    for h_on, phs in ((False, (0, 3)), (True, (2, 5))):
        n = 216 if h_on else 180
        _u = "101.6%" if h_on else "100.0%"
        for ph in phs:
            _add({
                "id": f"A_{len([c for c in cases if c['family']=='A'])+1:02d}",
                "family": "A",
                "kind": "dma_sram",
                "desc": f"SameBank {_u} P3+P3: BE=st H={int(h_on)} DMA0(P=3)+DMA1(P=3) ph={ph}",
                "wheel": [0, 1, 2],
                "be_kind": "st",
                "host_on": h_on,
                "phase_delay": ph,
                "t0": {"dir": "rx", "p": 3, "bits": 1, "words": n, "sram": 0},
                "t1": {"dir": "rx", "p": 3, "bits": 1, "words": n, "sram": 0},
            })

    # A3: Randomized stratified 3/4-master SRAM #3 frontier (20 cases, util 80%..120%)
    be_rates = {"st": 100.0 / 3.0, "ld": 25.0, "alu": 20.0}
    period_pairs_a = [
        (2, 2), (2, 3), (3, 2), (2, 4), (4, 2), (2, 6), (6, 2),
        (2, 8), (8, 2), (3, 3), (3, 6), (6, 3), (4, 4), (4, 6), (6, 4),
    ]
    a3_pool: List[Tuple[str, bool, int, int]] = []
    for bk in ("st", "ld", "alu"):
        for ho in (False, True):
            for p0, p1 in period_pairs_a:
                u = be_rates[bk] + (100.0 / 64.0 if ho else 0.0) + (100.0 / p0) + (100.0 / p1)
                if 80.0 <= u <= 122.0:
                    a3_pool.append((bk, ho, p0, p1))
    rng.shuffle(a3_pool)
    seen_a3 = set()
    # Pick 20 distinct combinations spread across [80..95], [95..105], [105..122]
    buckets: Dict[str, List[Tuple[str, bool, int, int]]] = {"lo": [], "mid": [], "hi": []}
    for item in a3_pool:
        bk, ho, p0, p1 = item
        u = be_rates[bk] + (100.0 / 64.0 if ho else 0.0) + (100.0 / p0) + (100.0 / p1)
        if u < 95.0:
            buckets["lo"].append(item)
        elif u <= 105.0:
            buckets["mid"].append(item)
        else:
            buckets["hi"].append(item)
    chosen_a3: List[Tuple[str, bool, int, int]] = []
    for bname, quota in (("lo", 6), ("mid", 7), ("hi", 7)):
        for item in buckets[bname]:
            if len(chosen_a3) >= 20:
                break
            if item not in seen_a3:
                seen_a3.add(item)
                chosen_a3.append(item)
                quota -= 1
                if quota == 0:
                    break
    for idx_r, (bk, ho, p0, p1) in enumerate(chosen_a3):
        w, b0, b1, _, _ = wheel_for_dual_periods(p0, p1)
        ph = (idx_r * 3 + rng.randint(0, 7)) % 8
        u = be_rates[bk] + (100.0 / 64.0 if ho else 0.0) + (100.0 / p0) + (100.0 / p1)
        # Scale duration so slight overloads (101..106%) accumulate >=4 words while fitting in 440 SRAM#3 words
        target_clks = 576 if (100.1 <= u <= 107.0) else 320
        n0 = max(16, int(target_clks // p0))
        n1 = max(16, int(target_clks // p1))
        if n0 + n1 > 432:
            scale = 432.0 / (n0 + n1)
            n0 = max(16, int(n0 * scale))
            n1 = max(16, int(n1 * scale))
        _add({
            "id": f"A_{len([c for c in cases if c['family']=='A'])+1:02d}",
            "family": "A",
            "kind": "dma_sram",
            "desc": f"SameBank Rand u={u:.1f}%: BE={bk} H={int(ho)} DMA0(P={p0})+DMA1(P={p1}) ph={ph}",
            "wheel": w,
            "be_kind": bk,
            "host_on": ho,
            "phase_delay": ph,
            "t0": {"dir": "rx", "p": p0, "bits": b0, "words": n0, "sram": 0},
            "t1": {"dir": "rx", "p": p1, "bits": b1, "words": n1, "sram": 0},
        })
    # A4: Swapped-channel razor B_max=2..3 frontier (DMA1 faster than DMA0 on SRAM#3, 4 cases)
    a4_specs = [
        ("st", False, 6, 2, 576, 1),
        ("st", False, 6, 2, 576, 6),
        ("st", True,  8, 2, 480, 2),
        ("st", True,  8, 2, 480, 7),
    ]
    for bk, ho, p0, p1, tclks, ph in a4_specs:
        w, b0, b1, _, _ = wheel_for_dual_periods(p0, p1)
        _add({
            "id": f"A_{len([c for c in cases if c['family']=='A'])+1:02d}",
            "family": "A",
            "kind": "dma_sram",
            "desc": f"SameBank Swap-FastCH1: BE={bk} H={int(ho)} DMA0(P={p0})+DMA1(P={p1}) ph={ph}",
            "wheel": w,
            "be_kind": bk,
            "host_on": ho,
            "phase_delay": ph,
            "t0": {"dir": "rx", "p": p0, "bits": b0, "words": int(tclks // p0), "sram": 0},
            "t1": {"dir": "rx", "p": p1, "bits": b1, "words": int(tclks // p1), "sram": 0},
        })
    assert len([c for c in cases if c["family"] == "A"]) == 56

    # -------------------------------------------------------------------------
    # FAMILY B (48 cases): Split-bank (DMA0->SRAM#3, DMA1->SRAM#4 AND swapped)
    #   with BE ST/LD + Host SPI on SRAM #3 across phase offsets 0..7
    # -------------------------------------------------------------------------
    # B1: P7 + Host exact neighborhood across all 8 phases + swapped banks (16 cases)
    #   - Safe offload: DMA0(SRAM#3, P=4) + DMA1(SRAM#4, P=2) + BE ST + Host ON (phases 0..7)
    for ph in range(8):
        _add({
            "id": f"B_{len([c for c in cases if c['family']=='B'])+1:02d}",
            "family": "B",
            "kind": "dma_sram",
            "desc": f"Split P7+Host ADMIT: BE=st H=1 D0(S3,P=4)+D1(S4,P=2) ph={ph}",
            "wheel": [0, 1],
            "be_kind": "st",
            "host_on": True,
            "phase_delay": ph,
            "t0": {"dir": "rx", "p": 4, "bits": 2, "words": 96,  "sram": 0},
            "t1": {"dir": "rx", "p": 2, "bits": 1, "words": 192, "sram": 1},
        })
    #   - Swapped safe offload: DMA0(SRAM#4, P=2) + DMA1(SRAM#3, P=4) + BE ST + Host ON (4 phases)
    for ph in (0, 2, 4, 6):
        _add({
            "id": f"B_{len([c for c in cases if c['family']=='B'])+1:02d}",
            "family": "B",
            "kind": "dma_sram",
            "desc": f"Split P7+Host SWAP ADMIT: BE=st H=1 D0(S4,P=2)+D1(S3,P=4) ph={ph}",
            "wheel": [0, 1],
            "be_kind": "st",
            "host_on": True,
            "phase_delay": ph,
            "t0": {"dir": "rx", "p": 2, "bits": 1, "words": 192, "sram": 1},
            "t1": {"dir": "rx", "p": 4, "bits": 2, "words": 96,  "sram": 0},
        })
    #   - Reverse-load P7+Host cliff (fast channel on SRAM#3, slow on SRAM#4 -> RTC REJECT): 4 cases
    for swap, phs in ((False, (1, 5)), (True, (3, 7))):
        s0, s1 = (1, 0) if swap else (0, 1)
        p0, p1 = (4, 2) if swap else (2, 4)
        b0, b1 = p0 // 2, p1 // 2
        n0, n1 = 384 // p0, 384 // p1
        for ph in phs:
            _add({
                "id": f"B_{len([c for c in cases if c['family']=='B'])+1:02d}",
                "family": "B",
                "kind": "dma_sram",
                "desc": f"Split P7+Host Rev REJECT: BE=st H=1 D0(S{s0+3},P={p0})+D1(S{s1+3},P={p1}) ph={ph}",
                "wheel": [0, 1],
                "be_kind": "st",
                "host_on": True,
                "phase_delay": ph,
                "t0": {"dir": "rx", "p": p0, "bits": b0, "words": n0, "sram": s0},
                "t1": {"dir": "rx", "p": p1, "bits": b1, "words": n1, "sram": s1},
            })

    # B2: Razor non-overlapping contention cliffs (BE ST & BE LD, both bank orders, Host OFF/ON) (16 cases)
    b2_specs = [
        # (be_k, host_on, p0, s0, p1, s1, target_clks, ph)
        ("st", False, 2, 0, 6, 1, 576, 0),
        ("st", True,  2, 0, 6, 1, 576, 3),
        ("st", False, 6, 1, 2, 0, 576, 5),
        ("st", True,  6, 1, 2, 0, 576, 7),
        # Razor B_max=3 ADMIT with BE ST + Host ON (97.4%)
        ("st", True,  2, 0, 8, 1, 480, 0),
        ("st", True,  2, 0, 8, 1, 480, 4),
        ("st", True,  8, 1, 2, 0, 480, 2),
        ("st", True,  8, 1, 2, 0, 480, 6),
        # BE LD 100.0% vs 101.6% split-bank cliff
        ("ld", False, 2, 0, 4, 1, 512, 1),
        ("ld", True,  2, 0, 4, 1, 560, 3),
        ("ld", False, 4, 1, 2, 0, 512, 5),
        ("ld", True,  4, 1, 2, 0, 560, 7),
        # BE LD + Host ON + P=3(SRAM#3) + P=2(SRAM#4) -> tot_add=109.9% ADMIT (relies on TURN+RR!)
        ("ld", True,  3, 0, 2, 1, 480, 0),
        ("ld", True,  3, 0, 2, 1, 480, 5),
        ("ld", True,  2, 1, 3, 0, 480, 2),
        ("ld", True,  2, 1, 3, 0, 480, 7),
    ]
    for be_k, h_on, p0, s0, p1, s1, tclks, ph in b2_specs:
        w, b0, b1, _, _ = wheel_for_dual_periods(p0, p1)
        n0 = min(384, int(tclks // p0))
        n1 = min(384, int(tclks // p1))
        _add({
            "id": f"B_{len([c for c in cases if c['family']=='B'])+1:02d}",
            "family": "B",
            "kind": "dma_sram",
            "desc": f"Split Cliff: BE={be_k} H={int(h_on)} D0(S{s0+3},P={p0})+D1(S{s1+3},P={p1}) ph={ph}",
            "wheel": w,
            "be_kind": be_k,
            "host_on": h_on,
            "phase_delay": ph,
            "t0": {"dir": "rx", "p": p0, "bits": b0, "words": n0, "sram": s0},
            "t1": {"dir": "rx", "p": p1, "bits": b1, "words": n1, "sram": s1},
        })

    # B3: Heavy split-bank 100% Ext2 port (BE ST + Host across all 8 phases & swapped) + >100% cliffs (16 cases)
    b3_specs = [
        ("st", True,  2, 0, 2, 1, 512, 0),
        ("st", True,  2, 0, 2, 1, 512, 2),
        ("st", True,  2, 0, 2, 1, 512, 5),
        ("st", True,  2, 0, 2, 1, 512, 7),
        ("st", True,  2, 1, 2, 0, 512, 0),
        ("st", True,  2, 1, 2, 0, 512, 1),
        ("st", True,  2, 1, 2, 0, 512, 3),
        ("st", True,  2, 1, 2, 0, 512, 4),
        ("st", True,  2, 1, 2, 0, 512, 6),
        ("st", True,  2, 1, 2, 0, 512, 7),
        ("ld", True,  2, 0, 2, 1, 512, 3),
        ("ld", True,  2, 1, 2, 0, 512, 6),
        ("st", True,  3, 0, 3, 1, 480, 0),
        ("st", True,  3, 1, 3, 0, 480, 6),
        # True SRAM#3 single-bank overload while peer runs on SRAM#4 (wheel [0] single-thread FD!)
        ("st", False, 2, 0, 2, 1, 512, 1),
        ("st", False, 2, 1, 2, 0, 512, 5),
    ]
    for be_k, h_on, p0, s0, p1, s1, tclks, ph in b3_specs:
        w, b0, b1, _, _ = wheel_for_dual_periods(p0, p1)
        n0 = int(tclks // p0)
        n1 = int(tclks // p1)
        _add({
            "id": f"B_{len([c for c in cases if c['family']=='B'])+1:02d}",
            "family": "B",
            "kind": "dma_sram",
            "desc": f"Split Heavy: BE={be_k} H={int(h_on)} D0(S{s0+3},P={p0})+D1(S{s1+3},P={p1}) ph={ph}",
            "wheel": w,
            "be_kind": be_k,
            "host_on": h_on,
            "phase_delay": ph,
            "t0": {"dir": "rx", "p": p0, "bits": b0, "words": n0, "sram": s0},
            "t1": {"dir": "rx", "p": p1, "bits": b1, "words": n1, "sram": s1},
        })
    assert len([c for c in cases if c["family"] == "B"]) == 48

    # -------------------------------------------------------------------------
    # FAMILY C (32 cases): `braavos_fifo.v` `full && pop` exact B_max=3 vs B_max=4
    #   C1: XBAR pre-kick (12 cases across all 4 thread RX FIFOs & both SRAM banks)
    #   C2: BE RX-drain finite bursts (20 cases, N=3..12, varying P_word & loop_clks)
    # -------------------------------------------------------------------------
    c1_specs = [
        # (tid, sram_sel, pre_kick, total_words)
        (0, 0, 2, 8),
        (0, 0, 3, 8),
        (0, 0, 4, 8),
        (0, 0, 5, 8),
        (1, 0, 3, 10),
        (1, 0, 4, 10),
        (2, 1, 3, 10),
        (2, 1, 4, 10),
        (3, 1, 3, 12),
        (3, 1, 4, 12),
        (0, 1, 3, 6),
        (0, 1, 4, 6),
    ]
    for tid, ssel, pk, nw in c1_specs:
        _add({
            "id": f"C_{len([c for c in cases if c['family']=='C'])+1:02d}",
            "family": "C",
            "kind": "xbar_prekick",
            "desc": f"FIFO full&&pop XBAR: T{tid} SRAM#{ssel+3} pre_kick={pk} N={nw}",
            "tid": tid,
            "sram_sel": ssel,
            "pre_kick": pk,
            "total_words": nw,
        })

    c2_specs = [
        # (loop_clks, word_period, n_words) - straddling exact B_max=3 vs B_max=4!
        (24, 6,  4), (24, 6,  6),
        (24, 8,  5), (24, 8,  6), (24, 8,  7),
        (24, 12, 6), (24, 12, 7), (24, 12, 9),
        (30, 8,  4), (30, 8,  6),
        (30, 12, 5), (30, 12, 7),
        (35, 8,  3), (35, 8,  4), (35, 8,  6),
        (35, 12, 5), (35, 12, 7),
        (45, 12, 4), (45, 12, 6), (45, 16, 12),
    ]
    for lc, pw, nw in c2_specs:
        _add({
            "id": f"C_{len([c for c in cases if c['family']=='C'])+1:02d}",
            "family": "C",
            "kind": "be_rx_drain",
            "desc": f"FIFO Bmax3v4 BE-burst: L={lc} P={pw} N={nw}",
            "loop_clks": lc,
            "word_period": pw,
            "n_words": nw,
            "host_on": False,
            "phase_delay": 0,
        })
    assert len([c for c in cases if c["family"] == "C"]) == 32

    # -------------------------------------------------------------------------
    # FAMILY D (32 cases): Mixed TX+RX & dual-TX simultaneous DMA workloads
    #   Same-bank & split-bank: 2.0/clk, 1.5/clk, 1.0/clk, 0.75/clk,
    #   plus TX ready-channel bypass & starvation freedom
    # -------------------------------------------------------------------------
    # D1: Single-thread full-duplex ultra-high-rate cliffs (2.0/clk & 1.5/clk) on wheel [0] (8 cases)
    d1_specs = [
        # (tx_ch, tx_sram, rx_sram, tx_p, rx_p, total_slots, label)
        (0, 0, 0, 1, 1, 32, "2.0/clk TX0(S3)+RX1(S3)"),
        (0, 0, 1, 1, 1, 32, "2.0/clk TX0(S3)+RX1(S4)"),
        (1, 1, 0, 1, 1, 32, "2.0/clk RX0(S3)+TX1(S4)"),
        (0, 0, 0, 1, 2, 40, "1.5/clk TX0(S3,P1)+RX1(S3,P2)"),
        (0, 0, 1, 1, 2, 40, "1.5/clk TX0(S3,P1)+RX1(S4,P2)"),
        (1, 0, 1, 2, 1, 40, "1.5/clk RX0(S4,P1)+TX1(S3,P2)"),
        (0, 1, 0, 2, 1, 40, "1.5/clk TX0(S4,P2)+RX1(S3,P1)"),
        (1, 1, 0, 1, 2, 40, "1.5/clk RX0(S3,P2)+TX1(S4,P1)"),
    ]
    for tx_ch, tx_s, rx_s, tx_p, rx_p, tslots, lbl in d1_specs:
        _add({
            "id": f"D_{len([c for c in cases if c['family']=='D'])+1:02d}",
            "family": "D",
            "kind": "fd_single_thr",
            "desc": f"MixedFD {lbl}",
            "tx_ch": tx_ch,
            "tx_sram": tx_s,
            "rx_sram": rx_s,
            "tx_p": tx_p,
            "rx_p": rx_p,
            "total_slots": tslots,
        })

    # D2: Dual-thread TX+RX & TX+TX at 1.0/clk and 0.75/clk (same-bank & split-bank, BE & Host) (18 cases)
    d2_specs = [
        # (d0_dir, p0, s0, d1_dir, p1, s1, be_k, host_on, tclks, ph)
        ("tx", 2, 0, "rx", 2, 0, None,  False, 160, 0),  # 1.0/clk TX+RX same-bank
        ("tx", 2, 0, "rx", 2, 1, None,  False, 160, 2),  # 1.0/clk TX+RX split-bank
        ("rx", 2, 0, "tx", 2, 1, None,  False, 160, 5),  # 1.0/clk RX+TX split-bank
        ("tx", 2, 0, "rx", 2, 0, None,  True,  160, 1),  # 1.016/clk finite burst (B_max=3 ADMIT!)
        ("tx", 2, 0, "rx", 2, 0, None,  True,  320, 3),  # 1.016/clk longer burst (B_max>=4 REJECT!)
        ("tx", 2, 0, "tx", 2, 0, None,  False, 160, 0),  # 1.0/clk dual-TX same-bank
        ("tx", 2, 0, "tx", 2, 0, None,  False, 160, 4),  # 1.0/clk dual-TX same-bank ph=4
        ("tx", 2, 0, "tx", 2, 1, None,  False, 160, 2),  # 1.0/clk dual-TX split-bank
        ("tx", 2, 1, "tx", 2, 0, None,  False, 160, 6),  # 1.0/clk dual-TX split-bank swapped
        ("tx", 2, 0, "rx", 4, 0, None,  False, 160, 0),  # 0.75/clk TX+RX same-bank
        ("tx", 2, 0, "rx", 4, 0, "ld",  False, 240, 1),  # 0.75/clk + BE LD = 100.0% ADMIT
        ("tx", 2, 0, "rx", 4, 0, "st",  False, 240, 2),  # 0.75/clk + BE ST = 108.3% REJECT
        ("tx", 2, 0, "rx", 4, 0, "alu", True,  240, 3),  # 0.75/clk + BE ALU + Host = 96.6% ADMIT
        ("tx", 4, 0, "rx", 2, 1, "st",  True,  240, 4),  # 0.75/clk split offload + BE ST + Host ADMIT
        ("tx", 2, 0, "rx", 4, 1, "st",  True,  240, 5),  # 0.75/clk split rev + BE ST + Host REJECT
        ("tx", 2, 0, "tx", 4, 0, "alu", False, 240, 6),  # 0.75/clk dual-TX + BE ALU = 95.0% ADMIT
        ("tx", 4, 0, "tx", 2, 0, "st",  False, 240, 7),  # 0.75/clk dual-TX + BE ST = 108.3% REJECT
        ("rx", 4, 0, "tx", 2, 1, "st",  True,  240, 0),  # 0.75/clk RX(S3,P4)+TX(S4,P2)+BE ST+Host ADMIT
        # H2 brutal dual-TX same-bank SRAM #3 frontier (testing CH0>CH1 TX push bus priority!)
        ("tx", 2, 0, "tx", 2, 0, None,  True,  240, 0),  # 1.016/clk dual-TX finite burst (B_max=3 ADMIT!)
        ("tx", 2, 0, "tx", 2, 0, None,  True,  240, 3),  # 1.016/clk dual-TX finite burst ph=3 (B_max=3 ADMIT!)
        ("tx", 8, 0, "tx", 2, 0, "st",  True,  320, 1),  # 97.4% dual-TX (CH1 faster than CH0!) + BE ST + Host ADMIT
        ("tx", 6, 0, "tx", 2, 0, "st",  False, 384, 4),  # 100.0% dual-TX (CH1 faster than CH0!) + BE ST ADMIT
    ]
    for d0, p0, s0, d1, p1, s1, bk, ho, tclks, ph in d2_specs:
        w, b0, b1, _, _ = wheel_for_dual_periods(p0, p1)
        _add({
            "id": f"D_{len([c for c in cases if c['family']=='D'])+1:02d}",
            "family": "D",
            "kind": "dma_sram",
            "desc": f"MixedDual {d0.upper()}0(S{s0+3},P={p0})+{d1.upper()}1(S{s1+3},P={p1}) BE={bk or 'none'} H={int(ho)} ph={ph}",
            "wheel": w,
            "be_kind": bk,
            "host_on": ho,
            "phase_delay": ph,
            "t0": {"dir": d0, "p": p0, "bits": b0, "words": int(tclks // p0), "sram": s0},
            "t1": {"dir": d1, "p": p1, "bits": b1, "words": int(tclks // p1), "sram": s1},
        })

    # D3: TX ready-channel bypass & starvation freedom (6 cases: CH0 stalled -> CH1 streams; CH1 stalled -> CH0 streams)
    d3_specs = [
        # (stalled_ch, active_dir, stalled_sram, active_sram, be_k, host_on)
        (0, "tx", 0, 0, None,  False),
        (0, "tx", 0, 1, "st",  True),
        (0, "rx", 0, 0, "ld",  True),
        (1, "tx", 0, 0, None,  False),
        (1, "tx", 1, 0, "st",  True),
        (1, "rx", 0, 1, "alu", True),
    ]
    for sch, adir, ss, asr, bk, ho in d3_specs:
        _add({
            "id": f"D_{len([c for c in cases if c['family']=='D'])+1:02d}",
            "family": "D",
            "kind": "tx_bypass",
            "desc": f"TX-Bypass: CH{sch} stalled(S{ss+3}), CH{1-sch} {adir.upper()}(S{asr+3}) BE={bk or 'none'} H={int(ho)}",
            "stalled_ch": sch,
            "active_dir": adir,
            "stalled_sram": ss,
            "active_sram": asr,
            "be_kind": bk,
            "host_on": ho,
        })
    assert len([c for c in cases if c["family"] == "D"]) == 36

    # -------------------------------------------------------------------------
    # FAMILY E (32 cases): Randomized Byte-Engine RX-drain rate cliffs
    #   word_period hugging loop_clks in {24, 30, 35, 40, 45}, Host SPI ON/OFF, phases 0..7
    # -------------------------------------------------------------------------
    e_exact_cliffs = [
        # (loop_clks, word_period, n_words, host_on, phase_delay)
        # L=24 (Host-derated 24.38)
        (24, 20, 40, False, 0), (24, 21, 48, False, 1), (24, 22, 64, True,  2),
        (24, 24, 48, False, 3), (24, 24, 240, True, 4), (24, 25, 48, True,  5), (24, 26, 48, True,  6),
        # L=30 (Host-derated 30.48)
        (30, 24, 36, False, 0), (30, 26, 48, True,  1), (30, 28, 72, True,  2),
        (30, 30, 48, False, 3), (30, 30, 240, True, 4), (30, 32, 48, True,  5),
        # L=35 (Host-derated 35.56)
        (35, 28, 32, False, 0), (35, 30, 48, True,  1), (35, 32, 64, False, 2), (35, 33, 80, True,  3),
        (35, 35, 48, False, 4), (35, 35, 240, True, 5), (35, 36, 48, False, 6), (35, 36, 64, True,  7),
        # L=40 (Host-derated 40.63)
        (40, 32, 36, False, 1), (40, 35, 52, True,  2), (40, 36, 64, True,  3),
        (40, 40, 48, False, 4), (40, 40, 240, True, 5), (40, 42, 48, True,  6),
        # L=45 (Host-derated 45.71)
        (45, 36, 36, False, 0), (45, 40, 56, True,  2), (45, 42, 80, True,  3),
        (45, 45, 48, False, 5), (45, 48, 48, True,  7),
    ]
    for lc, pw, nw, ho, ph in e_exact_cliffs:
        _add({
            "id": f"E_{len([c for c in cases if c['family']=='E'])+1:02d}",
            "family": "E",
            "kind": "be_rx_drain",
            "desc": f"BE-RateCliff L={lc} P={pw} N={nw} H={int(ho)} ph={ph}",
            "loop_clks": lc,
            "word_period": pw,
            "n_words": nw,
            "host_on": ho,
            "phase_delay": ph,
        })
    assert len([c for c in cases if c["family"] == "E"]) == 32

    # -------------------------------------------------------------------------
    # FAMILY F (32 cases): Short DMA descriptors (`demand > len`, wrap=0 & wrap=1,
    #   RX & TX, CH0 & CH1, SRAM#3 & SRAM#4, plus 4 matched positive controls)
    #   Verified via `RTC.analyze_compiled_protocol` AND live RTL word loss!
    # -------------------------------------------------------------------------
    f_specs = [
        # 14 Short RX descriptors (demand >= len + 5 -> guaranteed DMA truncation AND FIFO overflow!)
        # (ch, direction, tid, sram_sel, base, dma_len, demand, wrap, word_bits)
        (0, "rx", 0, 0, 0x040, 4,  10, 0, 2),
        (0, "rx", 0, 0, 0x040, 4,  10, 1, 2),
        (0, "rx", 1, 0, 0x060, 8,  14, 0, 2),
        (0, "rx", 1, 0, 0x060, 8,  14, 1, 2),
        (1, "rx", 2, 1, 0x020, 6,  12, 0, 2),
        (1, "rx", 2, 1, 0x020, 6,  12, 1, 2),
        (1, "rx", 3, 1, 0x1FA, 10, 18, 0, 2),  # Saturates at 0x1FF AND halts at len=10
        (1, "rx", 3, 1, 0x1FA, 10, 18, 1, 2),  # Wraps 0x1FF->0x000 AND STILL halts at len=10!
        (0, "rx", 0, 1, 0x080, 12, 20, 0, 4),
        (0, "rx", 0, 1, 0x080, 12, 20, 1, 4),
        (1, "rx", 1, 0, 0x100, 16, 24, 0, 4),
        (1, "rx", 1, 0, 0x100, 16, 24, 1, 4),
        (0, "rx", 2, 0, 0x050, 20, 30, 0, 2),
        (0, "rx", 2, 0, 0x050, 20, 30, 1, 2),
        # 14 Short TX descriptors (demand > len -> guaranteed live RTL TX FIFO underflow!)
        (0, "tx", 0, 0, 0x040, 4,  6,  0, 2),
        (0, "tx", 0, 0, 0x040, 4,  6,  1, 2),
        (0, "tx", 1, 0, 0x060, 6,  10, 0, 2),
        (0, "tx", 1, 0, 0x060, 6,  10, 1, 2),
        (1, "tx", 2, 1, 0x020, 8,  12, 0, 2),
        (1, "tx", 2, 1, 0x020, 8,  12, 1, 2),
        (1, "tx", 3, 1, 0x1FA, 10, 16, 0, 2),
        (1, "tx", 3, 1, 0x1FA, 10, 16, 1, 2),  # Wraps 0x1FF->0x000 AND STILL halts at len=10!
        (0, "tx", 0, 1, 0x080, 12, 13, 0, 2),  # Razor demand = len + 1!
        (0, "tx", 0, 1, 0x080, 12, 13, 1, 2),  # Razor demand = len + 1 with wrap=1!
        (1, "tx", 1, 0, 0x100, 16, 22, 0, 4),
        (1, "tx", 1, 0, 0x100, 16, 22, 1, 4),
        (0, "tx", 2, 0, 0x050, 24, 32, 0, 2),
        (0, "tx", 2, 0, 0x050, 24, 32, 1, 2),
        # 4 Matched positive controls (demand == len, wrap=0 & wrap=1, RX & TX -> ADMIT & 0 drops!)
        (0, "rx", 0, 0, 0x040, 12, 12, 0, 2),
        (0, "rx", 0, 1, 0x1FA, 12, 12, 1, 2),
        (1, "tx", 1, 0, 0x060, 12, 12, 0, 2),
        (1, "tx", 1, 1, 0x1FA, 12, 12, 1, 2),
    ]
    for ch, ddir, tid, ssel, base, dlen, dem, wrp, wbits in f_specs:
        _add({
            "id": f"F_{len([c for c in cases if c['family']=='F'])+1:02d}",
            "family": "F",
            "kind": "short_desc",
            "desc": f"ShortDesc CH{ch} {ddir.upper()} T{tid} S{ssel+3} base=0x{base:03X} len={dlen} dem={dem} wrap={wrp}",
            "ch": ch,
            "direction": ddir,
            "tid": tid,
            "sram_sel": ssel,
            "base": base,
            "dma_len": dlen,
            "demand": dem,
            "wrap": wrp,
            "word_bits": wbits,
        })
    assert len([c for c in cases if c["family"] == "F"]) == 32
    assert len(cases) == 236
    return cases


# =============================================================================
# RTC Evaluator (Default "rtl_rr" Mode + `analyze_compiled_protocol` for Fam F)
# =============================================================================
def evaluate_case_rtc(case: Dict[str, Any]) -> Dict[str, Any]:
    kind = case["kind"]

    if kind == "dma_sram":
        wheel = case["wheel"]
        flows: List[RTC.ThreadFlowSpec] = []
        max_dur = 0
        for tid, key, agent in ((0, "t0", "dma0"), (1, "t1", "dma1")):
            fl = case.get(key)
            if fl is None:
                continue
            dmin, dmax = _wheel_gaps(wheel, tid)
            dur = int(fl["words"] * fl["p"])
            max_dur = max(max_dur, dur)
            flows.append(
                RTC.ThreadFlowSpec(
                    tid=tid,
                    name=f"t{tid}_{agent}_{fl['dir']}",
                    direction=fl["dir"],
                    word_bits=fl["bits"],
                    word_period_clks=float(fl["p"]),
                    total_words=int(fl["words"]),
                    wheel_d_min=dmin,
                    wheel_d_max=dmax,
                    service_agent=agent,
                    sram_sel=int(fl["sram"]),
                    prefill_words=4 if fl["dir"] == "tx" else 0,
                )
            )
        horizon = max(128, max_dur + 64)
        prof = RTC.Sram3WorkloadProfile(
            name=case["id"],
            horizon_clks=horizon,
            host=RTC.HostSpiTrafficProfile(active=bool(case["host_on"]), spi_half_clks=2),
            byte_engine=make_be_profile(case["be_kind"]),
            flows=tuple(flows),
            dma_arb_mode="rtl_rr",
        )
        rep = RTC.evaluate_rtc_admission(prof)

    elif kind == "xbar_prekick":
        pk = int(case["pre_kick"])
        nw = int(case["total_words"])
        prof = RTC.Sram3WorkloadProfile(
            name=case["id"],
            horizon_clks=max(64, nw * 4 + 32),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=int(case["tid"]),
                    name=f"t{case['tid']}_xbar_rx",
                    direction="rx",
                    word_bits=1,
                    word_period_clks=1.0,
                    total_words=nw,
                    wheel_d_min=1,
                    wheel_d_max=1,
                    service_agent="dma0",
                    sram_sel=int(case["sram_sel"]),
                    startup_delay_clks=max(0, pk - 1),
                ),
            ),
            dma_arb_mode="rtl_rr",
        )
        rep = RTC.evaluate_rtc_admission(prof)

    elif kind == "be_rx_drain":
        lc = int(case["loop_clks"])
        pw = int(case["word_period"])
        nw = int(case["n_words"])
        w, bits = wheel_for_period_single(pw)
        dmin, dmax = _wheel_gaps(w, 0)
        horizon = max(256, nw * max(pw, lc) + 128)
        prof = RTC.Sram3WorkloadProfile(
            name=case["id"],
            horizon_clks=horizon,
            host=RTC.HostSpiTrafficProfile(active=bool(case["host_on"]), spi_half_clks=2),
            byte_engine=RTC.ByteEngineProfile.rx_drain_loop(
                tid=0,
                loop_clks=lc,
                sram3_offsets=be_rx_drain_offsets(lc),
                first_service_clks=6,
            ),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0,
                    name="t0_be_rx",
                    direction="rx",
                    word_bits=bits,
                    word_period_clks=float(pw),
                    total_words=nw,
                    wheel_d_min=dmin,
                    wheel_d_max=dmax,
                    service_agent="be",
                    sram_sel=0,
                ),
            ),
            dma_arb_mode="rtl_rr",
        )
        rep = RTC.evaluate_rtc_admission(prof)

    elif kind == "fd_single_thr":
        tslots = int(case["total_slots"])
        tx_ch = int(case["tx_ch"])
        rx_ch = 1 - tx_ch
        tx_words = tslots // int(case["tx_p"])
        rx_words = tslots // int(case["rx_p"])
        prof = RTC.Sram3WorkloadProfile(
            name=case["id"],
            horizon_clks=max(96, tslots + 32),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0,
                    name=f"t0_tx_dma{tx_ch}",
                    direction="tx",
                    word_bits=1,
                    word_period_clks=float(case["tx_p"]),
                    total_words=tx_words,
                    wheel_d_min=1,
                    wheel_d_max=1,
                    service_agent=f"dma{tx_ch}",
                    sram_sel=int(case["tx_sram"]),
                    prefill_words=4,
                ),
                RTC.ThreadFlowSpec(
                    tid=0,
                    name=f"t0_rx_dma{rx_ch}",
                    direction="rx",
                    word_bits=int(case["rx_p"]),
                    word_period_clks=float(case["rx_p"]),
                    total_words=rx_words,
                    wheel_d_min=1,
                    wheel_d_max=1,
                    service_agent=f"dma{rx_ch}",
                    sram_sel=int(case["rx_sram"]),
                ),
            ),
            dma_arb_mode="rtl_rr",
        )
        rep = RTC.evaluate_rtc_admission(prof)

    elif kind == "tx_bypass":
        # Stalled channel has 0 arrival rate (blocked on full TX FIFO); active channel streams at P=4 (25%)
        act_ch = 1 - int(case["stalled_ch"])
        adir = str(case["active_dir"])
        prof = RTC.Sram3WorkloadProfile(
            name=case["id"],
            horizon_clks=256,
            host=RTC.HostSpiTrafficProfile(active=bool(case["host_on"]), spi_half_clks=2),
            byte_engine=make_be_profile(case["be_kind"]),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=act_ch,
                    name=f"t{act_ch}_dma{act_ch}_{adir}",
                    direction=adir,
                    word_bits=2,
                    word_period_clks=4.0,
                    total_words=24,
                    wheel_d_min=2,
                    wheel_d_max=2,
                    service_agent=f"dma{act_ch}",
                    sram_sel=int(case["active_sram"]),
                    prefill_words=4 if adir == "tx" else 0,
                ),
            ),
            dma_arb_mode="rtl_rr",
        )
        rep = RTC.evaluate_rtc_admission(prof)

    elif kind == "short_desc":
        # Build real CompiledProtocol + CompiledThread and run `RTC.analyze_compiled_protocol`!
        ch = int(case["ch"])
        ddir = str(case["direction"])
        tid = int(case["tid"])
        ssel = int(case["sram_sel"])
        base = int(case["base"])
        dlen = int(case["dma_len"])
        dem = int(case["demand"])
        wrp = int(case["wrap"])
        wbits = int(case["word_bits"])
        wheel = [0, 1, 2, 3]
        if ddir == "rx":
            asm = build_rx_stream_asm(dem * wbits, wheel_d=4)
            shift = (((wbits - 1) & 0xF) << 4) | (1 << 10)  # autopush=1
        else:
            asm = build_tx_pull_stream_asm(dem, slots_per_word=wbits, wheel_d=4)
            shift = ((wbits - 1) & 0xF)
        words32 = asm.assemble()
        u16: List[int] = []
        for w32 in words32:
            u16.append(w32 & 0xFFFF)
            u16.append((w32 >> 16) & 0xFFFF)
        ct = CompiledThread(
            tid=tid,
            role=f"short_{ddir}",
            words32=words32,
            words_u16=u16,
            labels={},
            div=0,
            shift=shift,
            lanecfg=0,
            lanein0=tid,
            lanein1=0,
            start_pc=0,
            trap_pc=0,
            micro_ops_in=len(words32),
            rpt_loops_used=1,
            reg_loops_used=0,
            lane_map={},
        )
        ctrl = (
            1
            | ((1 if ddir == "rx" else 0) << 2)
            | ((tid & 3) << 3)
            | ((ssel & 1) << 5)
            | ((wrp & 1) << 6)
        )
        comp = CompiledProtocol(
            name=case["id"],
            description=case["desc"],
            clock_hz=RTC.DEFAULT_CLOCK_HZ,
            wheel=wheel,
            threads={tid: ct},
            pinsel=[],
            timing_reports=[
                TimingReportEntry(
                    tid=tid,
                    thread_name=f"short_{ddir}",
                    region_id=0,
                    target_desc="15.0 MHz",
                    target_hz=RTC.DEFAULT_CLOCK_HZ / 4.0,
                    target_ns=1e9 / (RTC.DEFAULT_CLOCK_HZ / 4.0),
                    target_cycles=4.0,
                    achieved_cycles=4,
                    achieved_ns=1e9 / (RTC.DEFAULT_CLOCK_HZ / 4.0),
                    achieved_hz=RTC.DEFAULT_CLOCK_HZ / 4.0,
                    error_ns=0.0,
                    error_pct=0.0,
                    status="PASS",
                    d_min=4,
                    d_max=4,
                )
            ],
            dmas=[
                {
                    "channel": ch,
                    "name": f"dma{ch}_{ddir}",
                    "ctrl": ctrl,
                    "base": base,
                    "length": dlen,
                }
            ],
        )
        rep = RTC.analyze_compiled_protocol(
            comp,
            horizon_clks=max(512, dem * wbits * 4 + 128),
            dma_arb_mode="rtl_rr",
        )
    else:
        raise ValueError(f"Unknown case kind: {kind}")

    return {
        "rtc_admitted": rep.admitted,
        "naive_admitted": rep.naive_admitted,
        "rtc_max_b_max": rep.max_b_max,
        "rtc_max_d_max_clks": rep.max_d_max_clks,
        "sram3_total_util_pct": round(rep.sram3_bus.total_util_pct, 2),
        "violations": list(rep.violations),
        "flow_b_max": {f.name: f.b_max for f in rep.flows},
    }


# =============================================================================
# Live RTL Cocotb Execution Engine (Reuses Exact BRAAVOS v0.3.3 Host SPI + DUT)
# =============================================================================
if os.environ.get("ADV_MATH_01_COCOTB_MODE") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles

    class V02Host:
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

        async def write(self, addr: int, words, half: Optional[int] = None) -> None:
            await self.xfer(L.encode_write_frame(addr, words), half=half)

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n), half=max(4, self.half))
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

        async def set_wheel(self, wheel: List[Optional[int]]) -> None:
            tdm_cfg, w0, w1 = D.pack_wheel(wheel)
            await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
            await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        async def cfg_thread(
            self,
            tid: int,
            asm: V02Asm,
            *,
            div: int = 0,
            shift: int = 0,
            lanecfg: int = 0,
            lanein0: int = 0,
            lanein1: int = 0,
            start_pc: int = 0,
            trap_pc: int = 0,
        ) -> None:
            words32 = asm.assemble()
            u16: List[int] = []
            for w in words32:
                u16.append(w & 0xFFFF)
                u16.append((w >> 16) & 0xFFFF)
            await self.write(D.code_addr_lo(tid, 0), u16)
            pc_cfg = ((trap_pc & 0x7F) << 8) | (start_pc & 0x7F)
            await self.write(
                D.thr_csr(tid, D.T_PC_CFG),
                [pc_cfg, div & 0xFFFF, shift & 0xFFFF, lanecfg & 0xFFFF, lanein0 & 0xFFFF, lanein1 & 0xFFFF],
            )

        async def cfg_dma(
            self,
            ch: int,
            *,
            direction: int,
            tid: int,
            sram_sel: int,
            base: int,
            length: int,
            wrap: int = 0,
            xbar_trig: int = 0,
            start: int = 1,
        ) -> None:
            ctrl_off = D.EXT2_DMA_CTRL if ch == 0 else D.EXT2_DMA1_CTRL
            base_off = D.EXT2_DMA_BASE if ch == 0 else D.EXT2_DMA1_BASE
            ctrl = (
                (start & 1)
                | ((direction & 1) << 2)
                | ((tid & 3) << 3)
                | ((sram_sel & 1) << 5)
                | ((wrap & 1) << 6)
                | ((xbar_trig & 1) << 7)
            )
            await self.write(D.csr_addr(base_off), [base & 0x1FF, length & 0x3FF])
            await self.write(D.csr_addr(ctrl_off), ctrl)

        async def dma_stat(self, ch: int) -> Tuple[int, int, int]:
            stat_off = D.EXT2_DMA_STAT if ch == 0 else D.EXT2_DMA1_STAT
            val = await self.read(D.csr_addr(stat_off))
            return (val >> 15) & 1, (val >> 14) & 1, val & 0x3FF

        async def fifo_lvls(self, tid: int) -> Tuple[int, int]:
            """Return `(tx_lvl, rx_lvl)` from `CSR_T_TXDATA`."""
            val = await self.read(D.thr_csr(tid, D.T_TXDATA))
            return (val >> 3) & 0x7, val & 0x7

    _CLOCK_TASK = None

    async def reset_dut(dut, period_ns: float = 16.668, half: int = 2) -> V02Host:
        global _CLOCK_TASK
        if _CLOCK_TASK is None or _CLOCK_TASK.done():
            _CLOCK_TASK = cocotb.start_soon(Clock(dut.clk, period_ns, unit="ns").start())
        dut.ena.value = 1
        dut.ui_in.value = 1 << CSN
        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 6)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 3)
        return V02Host(dut, half=half)

    async def _hammer_host_sram3(host: V02Host, total_clks: int) -> None:
        """Continuously write Host SPI words to SRAM #3 scratch `0x1E0..0x1F7` for `total_clks`."""
        words_needed = max(4, (total_clks // 64) + 2)
        rem = words_needed
        while rem > 0:
            chunk = min(20, rem)
            await host.write(D.BE_SRAM_BASE + 0x01E0, [0xA55A] * chunk, half=2)
            rem -= chunk

    async def run_case_dma_sram(dut, case: Dict[str, Any]) -> Dict[str, Any]:
        host = await reset_dut(dut, half=2)
        wheel = case["wheel"]
        await host.set_wheel(wheel)

        be_kind = case["be_kind"]
        be_end = 0x020
        if be_kind is not None:
            be_words = build_be_contender(be_kind, scratch_addr=0x01FE, unroll=24)
            await host.write(D.BE_SRAM_BASE, be_words)

        sram3_ptr = be_end
        sram4_ptr = 0x000
        thr_mask = 0
        active_flows: List[Tuple[int, Dict[str, Any]]] = []
        max_dur = 0

        for tid, key in ((0, "t0"), (1, "t1")):
            fl = case.get(key)
            if fl is None:
                continue
            active_flows.append((tid, fl))
            thr_mask |= (1 << tid)
            dmin, dmax = _wheel_gaps(wheel, tid)
            n_words = int(fl["words"])
            bits = int(fl["bits"])
            sram_sel = int(fl["sram"])
            ddir = fl["dir"]
            max_dur = max(max_dur, int(n_words * fl["p"]))

            if sram_sel == 0:
                base = sram3_ptr
                sram3_ptr += n_words
                assert sram3_ptr <= 0x1E0, f"{case['id']}: SRAM#3 overflow ptr=0x{sram3_ptr:X}"
            else:
                base = sram4_ptr
                sram4_ptr += n_words
                assert sram4_ptr <= 0x200, f"{case['id']}: SRAM#4 overflow ptr=0x{sram4_ptr:X}"

            if ddir == "rx":
                asm = build_rx_stream_asm(n_words * bits, wheel_d=dmin)
                shift = (((bits - 1) & 0xF) << 4) | (1 << 10)
                await host.cfg_thread(tid, asm, div=0, shift=shift, lanein0=tid)
                await host.cfg_dma(tid, direction=1, tid=tid, sram_sel=sram_sel, base=base, length=n_words, start=1)
            else:
                # TX: explicit TX_PULL every `bits` thread slots (with DMA pre-filling TX FIFO to 4w before start)
                asm = build_tx_pull_stream_asm(n_words, slots_per_word=bits, wheel_d=dmin)
                shift = (bits - 1) & 0xF
                await host.cfg_thread(tid, asm, div=0, shift=shift, lanein0=tid)
                await host.cfg_dma(tid, direction=0, tid=tid, sram_sel=sram_sel, base=base, length=n_words, start=1)

        # Let any TX DMAs prefill their 4-word TX FIFOs cleanly before starting contenders/threads
        if any(fl["dir"] == "tx" for _, fl in active_flows):
            await ClockCycles(dut.clk, 16)

        if be_kind is not None:
            await host.write(D.csr_addr(D.G_CTRL), (1 << 8))
            await ClockCycles(dut.clk, 20 + int(case["phase_delay"]))
        elif int(case["phase_delay"]) > 0:
            await ClockCycles(dut.clk, int(case["phase_delay"]))

        dut.uio_ext_oe.value = 0x03
        dut.uio_ext_val.value = 0x03

        # Start thread(s)
        await host.write(D.csr_addr(D.G_CTRL), thr_mask)

        # Optional concurrent Host SPI SRAM #3 contention
        if case["host_on"]:
            await _hammer_host_sram3(host, max_dur)
            await ClockCycles(dut.clk, 120)
        else:
            await ClockCycles(dut.clk, max_dur + 120)

        if be_kind is not None:
            await host.write(D.csr_addr(D.G_CTRL), (1 << 9))

        total_drops = 0
        per_ch: Dict[str, Any] = {}
        all_done = True
        for tid, fl in active_flows:
            busy, done, w_done = await host.dma_stat(tid)
            tx_lvl, rx_lvl = await host.fifo_lvls(tid)
            n_words = int(fl["words"])
            if fl["dir"] == "rx":
                drops = n_words - w_done
                ch_ok = (drops == 0 and done == 1)
            else:
                consumed = w_done - tx_lvl
                drops = n_words - consumed
                ch_ok = (drops == 0 and done == 1 and tx_lvl == 0)
            total_drops += max(0, drops)
            if not ch_ok:
                all_done = False
            per_ch[f"ch{tid}"] = {
                "dir": fl["dir"],
                "expected": n_words,
                "dma_words_done": w_done,
                "dma_done": done,
                "dma_busy": busy,
                "tx_lvl": tx_lvl,
                "rx_lvl": rx_lvl,
                "drops": drops,
            }

        return {
            "drops_observed": total_drops,
            "rtl_passed": (total_drops == 0 and all_done),
            "channels": per_ch,
        }

    async def run_case_xbar_prekick(dut, case: Dict[str, Any]) -> Dict[str, Any]:
        host = await reset_dut(dut, half=2)
        tid = int(case["tid"])
        ssel = int(case["sram_sel"])
        pre_kick = int(case["pre_kick"])
        total_words = int(case["total_words"])

        await host.set_wheel([tid])
        # Route tid event -> dst0 with EXT2_ACT_WAKE_DMA (3)
        await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), 1 << tid)
        await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), (D.EXT2_ACT_WAKE_DMA << 4))

        asm = V02Asm()
        for i in range(total_words):
            if i == pre_kick - 1:
                asm.evt(rx="SAMP_L0")
            else:
                asm.insn(rx="SAMP_L0")
        asm.halt()

        shift_1b = (0 << 4) | (1 << 10)
        await host.cfg_thread(tid, asm, div=0, shift=shift_1b, lanein0=tid)
        await host.cfg_dma(0, direction=1, tid=tid, sram_sel=ssel, base=0x040, length=total_words, xbar_trig=1, start=1)

        dut.uio_ext_oe.value = 1 << tid
        dut.uio_ext_val.value = 1 << tid
        await host.write(D.csr_addr(D.G_CTRL), 1 << tid)
        await ClockCycles(dut.clk, 64)

        busy, done, w_done = await host.dma_stat(0)
        drops = total_words - w_done
        return {
            "drops_observed": drops,
            "rtl_passed": (drops == 0 and done == 1),
            "dma_words_done": w_done,
            "dma_done": done,
            "dma_busy": busy,
        }

    async def run_case_be_rx_drain(dut, case: Dict[str, Any]) -> Dict[str, Any]:
        host = await reset_dut(dut, half=2)
        lc = int(case["loop_clks"])
        pw = int(case["word_period"])
        nw = int(case["n_words"])
        host_on = bool(case["host_on"])
        ph = int(case["phase_delay"])

        wheel, bits = wheel_for_period_single(pw)
        dmin, _ = _wheel_gaps(wheel, 0)
        await host.set_wheel(wheel)

        be_words = build_be_rx_drain(tid=0, n_words=nw, loop_clks=lc, dst_addr=0x0080)
        await host.write(D.BE_SRAM_BASE, be_words)

        asm = build_rx_stream_asm(nw * bits, wheel_d=dmin)
        shift_cfg = (((bits - 1) & 0xF) << 4) | (1 << 10)
        await host.cfg_thread(0, asm, div=0, shift=shift_cfg, lanein0=0)

        # Start BE so it sits ready at `waitev 0x01`
        await host.write(D.csr_addr(D.G_CTRL), (1 << 8))
        await ClockCycles(dut.clk, 32 + ph)

        dut.uio_ext_oe.value = 0x01
        dut.uio_ext_val.value = 0x01
        await host.write(D.csr_addr(D.G_CTRL), 0x01)

        dur = max(nw * pw, nw * lc)
        if host_on:
            await _hammer_host_sram3(host, dur + 64)
            await ClockCycles(dut.clk, 180)
        else:
            await ClockCycles(dut.clk, dur + 180)

        g_ctrl = await host.read(D.csr_addr(D.G_CTRL))
        be_running = (g_ctrl >> 8) & 1
        t0_running = g_ctrl & 1
        if be_running:
            await host.write(D.csr_addr(D.G_CTRL), (1 << 9))

        return {
            "drops_observed": 0 if (be_running == 0 and t0_running == 0) else 1,
            "rtl_passed": (be_running == 0 and t0_running == 0),
            "be_completed": (be_running == 0),
            "t0_completed": (t0_running == 0),
        }

    async def run_case_fd_single_thr(dut, case: Dict[str, Any]) -> Dict[str, Any]:
        host = await reset_dut(dut, half=2)
        await host.set_wheel([0])

        tx_ch = int(case["tx_ch"])
        rx_ch = 1 - tx_ch
        tx_s = int(case["tx_sram"])
        rx_s = int(case["rx_sram"])
        tx_p = int(case["tx_p"])
        rx_p = int(case["rx_p"])
        tslots = int(case["total_slots"])
        tx_words = tslots // tx_p
        rx_words = tslots // rx_p

        asm = build_fd_single_thread_asm(tslots, tx_every=tx_p)
        shift = (((rx_p - 1) & 0xF) << 4) | (1 << 10)  # autopush=1 for RX, explicit TX_PULL for TX
        await host.cfg_thread(0, asm, div=0, shift=shift, lanein0=0)

        tx_base = 0x040
        rx_base = 0x0C0 if rx_s == tx_s else 0x040
        await host.cfg_dma(tx_ch, direction=0, tid=0, sram_sel=tx_s, base=tx_base, length=tx_words, start=1)
        await ClockCycles(dut.clk, 12)  # Pre-fill TX0 FIFO to 4 words
        await host.cfg_dma(rx_ch, direction=1, tid=0, sram_sel=rx_s, base=rx_base, length=rx_words, start=1)

        dut.uio_ext_oe.value = 0x01
        dut.uio_ext_val.value = 0x01
        await host.write(D.csr_addr(D.G_CTRL), 0x01)
        await ClockCycles(dut.clk, tslots + 80)

        _, tx_done, tx_wdone = await host.dma_stat(tx_ch)
        _, rx_done, rx_wdone = await host.dma_stat(rx_ch)
        tx_lvl, rx_lvl = await host.fifo_lvls(0)
        tx_drops = tx_words - (tx_wdone - tx_lvl)
        rx_drops = rx_words - rx_wdone
        tot_drops = max(0, tx_drops) + max(0, rx_drops)
        return {
            "drops_observed": tot_drops,
            "rtl_passed": (tot_drops == 0 and tx_done == 1 and rx_done == 1 and tx_lvl == 0),
            "tx_drops": tx_drops,
            "rx_drops": rx_drops,
            "tx_wdone": tx_wdone,
            "rx_wdone": rx_wdone,
            "tx_lvl": tx_lvl,
            "rx_lvl": rx_lvl,
        }

    async def run_case_tx_bypass(dut, case: Dict[str, Any]) -> Dict[str, Any]:
        host = await reset_dut(dut, half=2)
        await host.set_wheel([0, 1])

        sch = int(case["stalled_ch"])
        ach = 1 - sch
        adir = str(case["active_dir"])
        ss = int(case["stalled_sram"])
        asr = int(case["active_sram"])
        be_kind = case["be_kind"]

        if be_kind is not None:
            be_words = build_be_contender(be_kind, scratch_addr=0x01FE, unroll=24)
            await host.write(D.BE_SRAM_BASE, be_words)

        # Pre-fill stalled channel's TX FIFO to 4/4 (FULL!) and never start that thread!
        for w in (0x1111, 0x2222, 0x3333, 0x4444):
            await host.write(D.thr_csr(sch, D.T_TXDATA), w)

        n_words = 24
        if adir == "tx":
            asm = build_tx_pull_stream_asm(n_words, slots_per_word=2, wheel_d=2)
            shift = 1
            await host.cfg_thread(ach, asm, div=0, shift=shift, lanein0=ach)
            await host.cfg_dma(ach, direction=0, tid=ach, sram_sel=asr, base=0x080, length=n_words, start=1)
        else:
            asm = build_rx_stream_asm(n_words * 2, wheel_d=2)
            shift = (1 << 4) | (1 << 10)
            await host.cfg_thread(ach, asm, div=0, shift=shift, lanein0=ach)
            await host.cfg_dma(ach, direction=1, tid=ach, sram_sel=asr, base=0x080, length=n_words, start=1)

        # Start stalled TX DMA channel (fetches word 0 into skid & stalls permanently on full TX FIFO!)
        await host.cfg_dma(sch, direction=0, tid=sch, sram_sel=ss, base=0x040, length=8, start=1)
        await ClockCycles(dut.clk, 16)

        if be_kind is not None:
            await host.write(D.csr_addr(D.G_CTRL), (1 << 8))
            await ClockCycles(dut.clk, 16)

        dut.uio_ext_oe.value = 1 << ach
        dut.uio_ext_val.value = 1 << ach
        await host.write(D.csr_addr(D.G_CTRL), 1 << ach)

        if case["host_on"]:
            await _hammer_host_sram3(host, n_words * 4 + 32)
            await ClockCycles(dut.clk, 96)
        else:
            await ClockCycles(dut.clk, n_words * 4 + 96)

        if be_kind is not None:
            await host.write(D.csr_addr(D.G_CTRL), (1 << 9))

        s_busy, s_done, s_w = await host.dma_stat(sch)
        a_busy, a_done, a_w = await host.dma_stat(ach)
        tx_lvl, rx_lvl = await host.fifo_lvls(ach)
        if adir == "tx":
            drops = n_words - (a_w - tx_lvl)
            act_ok = (drops == 0 and a_done == 1 and tx_lvl == 0)
        else:
            drops = n_words - a_w
            act_ok = (drops == 0 and a_done == 1)

        bypass_ok = (s_busy == 1 and s_done == 0 and s_w == 0 and act_ok)
        return {
            "drops_observed": max(0, drops),
            "rtl_passed": bypass_ok,
            "stalled_stat": [s_busy, s_done, s_w],
            "active_stat": [a_busy, a_done, a_w, tx_lvl, rx_lvl],
        }

    async def run_case_short_desc(dut, case: Dict[str, Any]) -> Dict[str, Any]:
        host = await reset_dut(dut, half=2)
        await host.set_wheel([0, 1, 2, 3])

        ch = int(case["ch"])
        ddir = str(case["direction"])
        tid = int(case["tid"])
        ssel = int(case["sram_sel"])
        base = int(case["base"])
        dlen = int(case["dma_len"])
        dem = int(case["demand"])
        wrp = int(case["wrap"])
        wbits = int(case["word_bits"])

        if ddir == "rx":
            asm = build_rx_stream_asm(dem * wbits, wheel_d=4)
            shift = (((wbits - 1) & 0xF) << 4) | (1 << 10)
            await host.cfg_thread(tid, asm, div=0, shift=shift, lanein0=tid)
            await host.cfg_dma(ch, direction=1, tid=tid, sram_sel=ssel, base=base, length=dlen, wrap=wrp, start=1)
        else:
            asm = build_tx_pull_stream_asm(dem, slots_per_word=wbits, wheel_d=4)
            shift = (wbits - 1) & 0xF
            await host.cfg_thread(tid, asm, div=0, shift=shift, lanein0=tid)
            await host.cfg_dma(ch, direction=0, tid=tid, sram_sel=ssel, base=base, length=dlen, wrap=wrp, start=1)
            await ClockCycles(dut.clk, 16)

        dut.uio_ext_oe.value = 1 << tid
        dut.uio_ext_val.value = 1 << tid
        await host.write(D.csr_addr(D.G_CTRL), 1 << tid)
        await ClockCycles(dut.clk, dem * wbits * 4 + 96)

        busy, done, w_done = await host.dma_stat(ch)
        tx_lvl, rx_lvl = await host.fifo_lvls(tid)
        if ddir == "rx":
            dma_missed = dem - w_done
            fifo_drops = max(0, dem - w_done - rx_lvl)
            drops = dma_missed
            rtl_ok = (dma_missed == 0 and fifo_drops == 0 and done == 1)
        else:
            consumed = w_done - tx_lvl
            drops = dem - consumed
            fifo_drops = drops
            rtl_ok = (drops == 0 and done == 1 and tx_lvl == 0)

        return {
            "drops_observed": max(0, drops),
            "fifo_overflow_or_underflow_drops": max(0, fifo_drops),
            "rtl_passed": rtl_ok,
            "dma_words_done": w_done,
            "dma_done": done,
            "dma_busy": busy,
            "tx_lvl": tx_lvl,
            "rx_lvl": rx_lvl,
        }

    @cocotb.test()
    async def run_adversarial_shard(dut):
        shard_idx = int(os.environ.get("ADV_MATH_01_SHARD_IDX", "0"))
        num_shards = int(os.environ.get("ADV_MATH_01_NUM_SHARDS", "1"))
        out_path = Path(os.environ["ADV_MATH_01_SHARD_OUT"])

        all_cases = build_all_cases()
        my_cases = [c for i, c in enumerate(all_cases) if (i % num_shards) == shard_idx]

        dispatch = {
            "dma_sram": run_case_dma_sram,
            "xbar_prekick": run_case_xbar_prekick,
            "be_rx_drain": run_case_be_rx_drain,
            "fd_single_thr": run_case_fd_single_thr,
            "tx_bypass": run_case_tx_bypass,
            "short_desc": run_case_short_desc,
        }

        records: List[Dict[str, Any]] = []
        for idx_local, case in enumerate(my_cases):
            rtc_res = evaluate_case_rtc(case)
            rtl_res = await dispatch[case["kind"]](dut, case)
            rtc_adm = bool(rtc_res["rtc_admitted"])
            rtl_ok = bool(rtl_res["rtl_passed"])
            false_admit = rtc_adm and (not rtl_ok)

            rec = {
                "id": case["id"],
                "family": case["family"],
                "kind": case["kind"],
                "desc": case["desc"],
                "rtc_admitted": rtc_adm,
                "naive_admitted": bool(rtc_res["naive_admitted"]),
                "rtc_max_b_max": rtc_res["rtc_max_b_max"],
                "rtc_max_d_max_clks": rtc_res["rtc_max_d_max_clks"],
                "sram3_total_util_pct": rtc_res["sram3_total_util_pct"],
                "rtl_passed": rtl_ok,
                "rtl_drops_observed": rtl_res["drops_observed"],
                "false_admit": false_admit,
                "exact_match": (rtc_adm == rtl_ok),
                "rtc_detail": rtc_res,
                "rtl_detail": rtl_res,
                "params": {k: v for k, v in case.items() if k not in ("id", "family", "kind", "desc")},
            }
            records.append(rec)
            if false_admit:
                dut._log.error(
                    f"[FALSE ADMIT!] {case['id']} ({case['desc']}): "
                    f"RTC=ADMIT(B_max={rtc_res['rtc_max_b_max']}) vs RTL=DROP({rtl_res['drops_observed']})"
                )
            elif (idx_local + 1) % 14 == 0 or (idx_local + 1) == len(my_cases):
                dut._log.info(
                    f"Shard {shard_idx}/{num_shards}: {idx_local + 1}/{len(my_cases)} complete "
                    f"(last={case['id']} RTC={'A' if rtc_adm else 'R'} RTL={'P' if rtl_ok else 'D'})"
                )

        out_path.write_text(json.dumps(records, indent=2) + "\n", encoding="utf-8")


# =============================================================================
# Standalone Parallel Runner (1x `iverilog` compile + 4 parallel `vvp` shards)
# =============================================================================
def compile_rtl_once(sim_dir: Path) -> Path:
    sim_dir.mkdir(parents=True, exist_ok=True)
    vvp_path = sim_dir / "braavos_v02.vvp"

    v01_src = _REPO_ROOT / "src"
    v02_rtl = _REPO_ROOT / "v02" / "rtl"
    sram_dir = _REPO_ROOT / "test" / "sram_model"
    tb_v = _REPO_ROOT / "v02" / "test" / "tb_v02.v"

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
        "tb_v02",
        "-o",
        str(vvp_path),
    ] + [str(s) for s in sources]

    cp = subprocess.run(cmd, capture_output=True, text=True)
    if cp.returncode != 0:
        raise RuntimeError(f"iverilog compile failed:\n{cp.stdout}\n{cp.stderr}")
    return vvp_path


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def run_shard(
    shard_idx: int,
    num_shards: int,
    vvp_path: Path,
    sim_dir: Path,
    vpi_entry: str,
    libpython: str,
    pygpi_ep: str,
    pybin: str,
) -> List[Dict[str, Any]]:
    shard_dir = sim_dir / f"shard_{shard_idx}"
    shard_dir.mkdir(parents=True, exist_ok=True)
    out_json = shard_dir / "records.json"
    if out_json.exists():
        out_json.unlink()

    env = os.environ.copy()
    env["PYGPI_PYTHON_BIN"] = pybin
    env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
    env["COCOTB_TEST_MODULES"] = "adv_math_01_rtc_sram_dma_200"
    env["COCOTB_TOPLEVEL"] = "tb_v02"
    env["COCOTB_RESULTS_FILE"] = str(shard_dir / "results.xml")
    env["COCOTB_LOG_LEVEL"] = "INFO"
    env["BRAAVOS_REPO_ROOT"] = str(_REPO_ROOT)
    env["ADV_MATH_01_COCOTB_MODE"] = "1"
    env["ADV_MATH_01_SHARD_IDX"] = str(shard_idx)
    env["ADV_MATH_01_NUM_SHARDS"] = str(num_shards)
    env["ADV_MATH_01_SHARD_OUT"] = str(out_json)
    py_paths = [
        str(_THIS_DIR),
        str(_REPO_ROOT),
        str(_REPO_ROOT / "v02" / "compiler"),
        str(_REPO_ROOT / "v02" / "sw"),
        str(_REPO_ROOT / "sw"),
    ]
    if env.get("PYTHONPATH"):
        py_paths.append(env["PYTHONPATH"])
    env["PYTHONPATH"] = ":".join(py_paths)

    rp = subprocess.run(
        ["vvp", "-m", vpi_entry, str(vvp_path)],
        cwd=shard_dir,
        env=env,
        capture_output=True,
        text=True,
        timeout=600,
    )
    if rp.returncode != 0 or not out_json.exists():
        raise RuntimeError(
            f"Shard {shard_idx} failed (rc={rp.returncode}):\n"
            f"STDOUT:\n{rp.stdout[-2000:]}\nSTDERR:\n{rp.stderr[-2000:]}"
        )
    return json.loads(out_json.read_text(encoding="utf-8"))


def summarize_records(records: List[Dict[str, Any]], elapsed_s: float) -> Dict[str, Any]:
    # Sort back into canonical Family A..F ID order
    order_map = {c["id"]: i for i, c in enumerate(build_all_cases())}
    records = sorted(records, key=lambda r: order_map.get(r["id"], 999999))

    def _stats(recs: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
        tot = len(recs)
        adm = [r for r in recs if r["rtc_admitted"]]
        rej = [r for r in recs if not r["rtc_admitted"]]
        adm_pass = sum(1 for r in adm if r["rtl_passed"])
        false_adm = [r for r in adm if not r["rtl_passed"]]
        rej_drop = sum(1 for r in rej if not r["rtl_passed"])
        rej_lucky = sum(1 for r in rej if r["rtl_passed"])
        naive_false_caught = sum(
            1 for r in rej if r["naive_admitted"] and (not r["rtl_passed"])
        )
        return {
            "total_cases": tot,
            "rtc_admitted_count": len(adm),
            "rtc_admitted_rtl_pass": adm_pass,
            "false_admits": len(false_adm),
            "rtc_rejected_count": len(rej),
            "rtc_rejected_rtl_drop": rej_drop,
            "rtc_rejected_rtl_lucky_pass": rej_lucky,
            "soundness_pct": round(100.0 * adm_pass / len(adm), 2) if adm else 100.0,
            "frontier_tightness_pct": round(100.0 * rej_drop / len(rej), 2) if rej else 100.0,
            "exact_agreement_pct": round(100.0 * (adm_pass + rej_drop) / tot, 2) if tot else 100.0,
            "naive_le4_false_admits_caught": naive_false_caught,
        }

    overall = _stats(records)
    per_family: Dict[str, Any] = {}
    for fam in ("A", "B", "C", "D", "E", "F"):
        per_family[fam] = _stats([r for r in records if r["family"] == fam])

    false_admit_counterexamples = [r for r in records if r["false_admit"]]
    lucky_pass_examples = [
        {
            "id": r["id"],
            "family": r["family"],
            "desc": r["desc"],
            "rtc_max_b_max": r["rtc_max_b_max"],
            "sram3_total_util_pct": r["sram3_total_util_pct"],
        }
        for r in records
        if (not r["rtc_admitted"]) and r["rtl_passed"]
    ]

    return {
        "campaign": f"Track 14A: Shared Memory & DMA Bottleneck Attack ({len(records)} Live Chip Cliffs)",
        "rtl_target": "tt_um_lucasew0_braavos_v02 (v0.3.3) + IHP RM_IHPSG13_1P_512x16 behavioral SRAMs",
        "dma_arb_mode": "rtl_rr",
        "runtime_seconds": round(elapsed_s, 2),
        **overall,
        "per_family": per_family,
        "false_admit_counterexamples": false_admit_counterexamples,
        "conservative_reject_lucky_passes": lucky_pass_examples,
        "cases": records,
    }


def main() -> int:
    t0 = time.monotonic()
    cases = build_all_cases()
    print(f"[Track 14A] Prepared {len(cases)} distinct adversarial cases across Families A-F.")

    # Quick pre-flight RTC check before simulation
    rtc_adm_pre = sum(1 for c in cases if evaluate_case_rtc(c)["rtc_admitted"])
    print(
        f"[Track 14A] Pre-flight RTC summary: {rtc_adm_pre} ADMIT / "
        f"{len(cases) - rtc_adm_pre} REJECT (mode=rtl_rr)."
    )

    if SIM_WORK_DIR.exists():
        shutil.rmtree(SIM_WORK_DIR)
    SIM_WORK_DIR.mkdir(parents=True, exist_ok=True)

    t_cmp = time.monotonic()
    vvp_path = compile_rtl_once(SIM_WORK_DIR)
    print(f"[Track 14A] Compiled BRAAVOS v0.3.3 RTL -> {vvp_path} in {time.monotonic() - t_cmp:.2f}s.")

    vpi_entry = _cocotb_cfg("--lib-entry", "vpi", "icarus")
    libpython = _cocotb_cfg("--libpython")
    pygpi_ep = _cocotb_cfg("--pygpi-entry-point")
    pybin = _cocotb_cfg("--python-bin")

    num_shards = min(4, os.cpu_count() or 4)
    print(f"[Track 14A] Launching {num_shards} parallel vvp cocotb shards...")
    all_records: List[Dict[str, Any]] = []
    with ThreadPoolExecutor(max_workers=num_shards) as pool:
        futs = {
            pool.submit(
                run_shard, s, num_shards, vvp_path, SIM_WORK_DIR, vpi_entry, libpython, pygpi_ep, pybin
            ): s
            for s in range(num_shards)
        }
        for fut in as_completed(futs):
            s = futs[fut]
            recs = fut.result()
            all_records.extend(recs)
            fa = sum(1 for r in recs if r["false_admit"])
            print(f"  -> Shard {s} finished ({len(recs)} cases, false_admits={fa})")

    elapsed = time.monotonic() - t0
    summary = summarize_records(all_records, elapsed)
    RESULTS_JSON_PATH.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    print("\n" + "=" * 80)
    print(f"TRACK 14A COMPLETE in {elapsed:.1f}s | Total Cases: {summary['total_cases']}")
    print(
        f"  RTC Admitted: {summary['rtc_admitted_count']} "
        f"(RTL PASS={summary['rtc_admitted_rtl_pass']}, FALSE ADMITS={summary['false_admits']})"
    )
    print(
        f"  RTC Rejected: {summary['rtc_rejected_count']} "
        f"(RTL DROP={summary['rtc_rejected_rtl_drop']}, LUCKY PASS={summary['rtc_rejected_rtl_lucky_pass']})"
    )
    print(
        f"  Soundness: {summary['soundness_pct']:.2f}% | "
        f"Frontier Tightness: {summary['frontier_tightness_pct']:.2f}% | "
        f"Exact Agreement: {summary['exact_agreement_pct']:.2f}%"
    )
    print("-" * 80)
    for fam, st in summary["per_family"].items():
        print(
            f"  Family {fam}: N={st['total_cases']:2d} | "
            f"Admit={st['rtc_admitted_count']:2d} (pass={st['rtc_admitted_rtl_pass']:2d}, FA={st['false_admits']:2d}) | "
            f"Reject={st['rtc_rejected_count']:2d} (drop={st['rtc_rejected_rtl_drop']:2d}, lucky={st['rtc_rejected_rtl_lucky_pass']:2d}) | "
            f"Tight={st['frontier_tightness_pct']:5.1f}%"
        )
    print("=" * 80)
    if summary["false_admits"] > 0:
        print(f"CRITICAL: {summary['false_admits']} FALSE ADMITS DETECTED!")
        for fa in summary["false_admit_counterexamples"]:
            print(f"  - {fa['id']}: {fa['desc']} | RTC B_max={fa['rtc_max_b_max']} | RTL drops={fa['rtl_drops_observed']}")
    print(f"Saved results to {RESULTS_JSON_PATH}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
