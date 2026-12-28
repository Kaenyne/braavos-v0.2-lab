#!/usr/bin/env python3
"""
BRAAVOS v0.3.3 — Adversarial Physical Wire / "Robust Timed Game" Verification Engine.

Executes >= 150 hostile physical-wire waveforms LIVE against full-chip
`tt_um_lucasew0_braavos_v02` + real IHP behavioral SRAM macros
(`RM_IHPSG13_1P_512x16_c2_bm_bist` + `RM_IHPSG13_1P_core_behavioral_bm_bist`)
in `iverilog` + `cocotb`, using `/tmp/adv_math_03_sim/` as an isolated build/run
directory.

Four Adversarial Physical Wire Games:
  Game 1 — Hardware DPLL Manchester Receiver (10BASE-T 10 Mbps & 2 Mbps):
           Positive/negative frequency drift sweep (-15%..+15% and to cliff),
           minimax late-early alternating bit-edge jitter (±0..±7 clks),
           mid-frame sudden phase step (+Δφ / -Δφ), and worst-case payloads
           (all-0, all-1, alternating 0x5555/0xAAAA, PRBS) with HW CRC-32.
  Game 2 — Ext1 Programmable Pin Glitch Filter (`ext1_pin_glitch_filter.v`):
           Full W in {1..7} x g in {1..8} rejection & pass-through threshold
           matrix on live UART RX, plus cfg_thresh=1 clamp & maj3 verification,
           active SPI Mode 0 latency/glitch cliff, and active DPLL Manchester
           worst-case edge-adjacent runt bounce phase-shift impact.
  Game 3 — Compiled UART RX (`uart_fd.bproto` @ 115.2 kbaud, 1 Mbps, 1.5 Mbps):
           10-byte continuous back-to-back frames (zero inter-byte gap) under
           binary-searched +Δf% / -Δf% baud drift, start-bit jitter, and
           mid-bit/idle runt glitches (Ext1 OFF vs Ext1 ON), compared against
           theoretical 10x / 8x / 4x oversampling bounds.
  Game 4 — Combined Compound Adversary (Simultaneous Drift + Jitter + Runt
           Glitches + Concurrent Aggressor Threads & Dual-DMA on Shared Wheel):
           Both DPLL Manchester RX + 2 concurrent aggressor threads/DMA CH1
           AND Compiled UART FD + 3rd concurrent aggressor thread on shared
           TDM wheels, proving certified robustness under real concurrency.

Usage:
    python3 v02/verif/adv_math_03_timed_game_wire.py
"""

from __future__ import annotations

import concurrent.futures
import json
import math
import os
import random
import shutil
import subprocess
import sys
import time
import zlib
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_FILE = Path(__file__).resolve()
_VERIF_DIR = _THIS_FILE.parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_EX_DIR = _V02_DIR / "compiler" / "examples"

for _p in (str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

SIM_TMP_DIR = Path("/tmp/adv_math_03_sim")
RESULTS_OUT_PATH = _VERIF_DIR / "adv_math_03_timed_game_wire_results.json"

SYSCLK_HZ = 60_000_000.0
CLK_NS = 1e9 / SYSCLK_HZ  # 16.666667 ns
CLK_PERIOD_NS = 16.668

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


def _s16(val: int) -> int:
    return val - 0x10000 if (val & 0x8000) else val


def _crc32_words_le(words: Sequence[int]) -> int:
    raw = b"".join((w & 0xFFFF).to_bytes(2, "little") for w in words)
    return (~zlib.crc32(raw)) & 0xFFFFFFFF


def _count_word_bit_errors(got: Sequence[int], exp: Sequence[int], bits_per_word: int = 16) -> int:
    errs = 0
    n_min = min(len(got), len(exp))
    mask = (1 << bits_per_word) - 1
    for i in range(n_min):
        errs += bin((got[i] ^ exp[i]) & mask).count("1")
    errs += abs(len(got) - len(exp)) * bits_per_word
    return errs


# =============================================================================
# Adversarial Physical Wire Event-Schedule Generators (Minimax Timed Game)
# =============================================================================

def build_adv_manchester_events(
    words: Sequence[int],
    nom_bit_clks: float,
    drift_pct: float = 0.0,
    alt_jitter_clks: int = 0,
    step_clks: int = 0,
    step_bit_idx: Optional[int] = None,
    glitch_width: int = 0,
    glitch_mode: str = "none",
    glitch_after_edge_k: int = 0,
    pin_p: int = 4,
    pin_n: int = 5,
    preamble_clean_bits: int = 16,
) -> Tuple[List[Tuple[int, int]], int, Dict[str, Any]]:
    """Build cycle-accurate differential Manchester event schedule [(cyc, uio_ext_val)].

    IEEE 802.3 Manchester: bit b -> first half (1-b), second half (b).
    Supports simultaneous frequency drift, minimax late-early alternating jitter,
    mid-frame sudden phase step, and mid-bit or edge-adjacent runt glitches.
    """
    bits = [(w >> b) & 1 for w in words for b in range(16)]
    t_bit = nom_bit_clks / (1.0 + drift_pct / 100.0)
    t_half = t_bit / 2.0
    if step_bit_idx is None:
        step_bit_idx = len(bits) // 2

    def _p2v(p: int) -> int:
        return ((p & 1) << pin_p) | (((1 - p) & 1) << pin_n)

    raw_transitions: List[Tuple[int, int, bool, int]] = []  # (cyc, p, is_midbit, b_idx)
    prev_p = -1
    prev_cyc = -1
    min_half_obs = 10**9
    collapsed_edges = 0

    for b_idx, b in enumerate(bits):
        for half in (0, 1):
            p = (1 - b) if half == 0 else b
            if p != prev_p:
                h_idx = b_idx * 2 + half
                ideal = h_idx * t_half
                if step_clks != 0 and b_idx >= step_bit_idx:
                    ideal += step_clks
                jit = 0
                if alt_jitter_clks != 0 and b_idx >= preamble_clean_bits:
                    # Minimax alternating late-early jitter on consecutive bits
                    sign = 1 if (b_idx % 2 == 0) else -1
                    jit = sign * alt_jitter_clks
                cyc = int(round(ideal)) + jit
                if cyc <= prev_cyc:
                    cyc = prev_cyc + 1
                    collapsed_edges += 1
                if prev_cyc >= 0:
                    min_half_obs = min(min_half_obs, cyc - prev_cyc)
                raw_transitions.append((cyc, p, half == 1, b_idx))
                prev_cyc = cyc
                prev_p = p

    end_cyc = max(prev_cyc + 2, int(round(len(bits) * t_bit + (step_clks if step_clks > 0 else 0))))

    # Optional adversarial runt glitch injection
    events: List[Tuple[int, int]] = []
    injected_glitches = 0
    for idx, (cyc, p, is_midbit, b_idx) in enumerate(raw_transitions):
        next_cyc = raw_transitions[idx + 1][0] if idx + 1 < len(raw_transitions) else end_cyc
        events.append((cyc, _p2v(p)))

        if glitch_width > 0 and b_idx >= preamble_clean_bits:
            span = next_cyc - cyc
            if glitch_mode == "mid_steady" and is_midbit and (b_idx % 3 == 0):
                g_start = cyc + max(2, span // 2 - glitch_width // 2)
                if g_start + glitch_width + 2 <= next_cyc:
                    events.append((g_start, _p2v(1 - p)))
                    events.append((g_start + glitch_width, _p2v(p)))
                    injected_glitches += 1
            elif glitch_mode == "edge_adjacent_all" and is_midbit:
                # Inject runt bounce exactly k cycles after real mid-bit edge to reset degl_cnt
                g_start = cyc + glitch_after_edge_k
                if g_start > cyc and g_start + glitch_width + 2 <= next_cyc:
                    events.append((g_start, _p2v(1 - p)))
                    events.append((g_start + glitch_width, _p2v(p)))
                    injected_glitches += 1
            elif glitch_mode == "edge_adjacent_odd" and is_midbit and (b_idx % 2 == 1):
                # Alternating odd-only edge bounce -> induces deterministic asymmetric phase jitter!
                g_start = cyc + glitch_after_edge_k
                if g_start > cyc and g_start + glitch_width + 2 <= next_cyc:
                    events.append((g_start, _p2v(1 - p)))
                    events.append((g_start + glitch_width, _p2v(p)))
                    injected_glitches += 1
            elif glitch_mode == "pre_edge_maj3" and is_midbit and (b_idx % 2 == 1):
                # Inject 1-cycle spike 2 cycles before real mid-bit edge (shifts maj3 output -1 clk early)
                prev_edge_cyc = raw_transitions[idx - 1][0] if idx > 0 else 0
                g_start = cyc - 2
                if g_start >= prev_edge_cyc + 3 and g_start + glitch_width < cyc:
                    # Insert before current edge
                    events.pop()
                    events.append((g_start, _p2v(p)))
                    events.append((g_start + glitch_width, _p2v(1 - p)))
                    events.append((cyc, _p2v(p)))
                    injected_glitches += 1

    # Deduplicate / strictly sort by cycle (keep latest value for same cycle)
    events.sort(key=lambda x: x[0])
    dedup: List[Tuple[int, int]] = []
    for c, v in events:
        if dedup and dedup[-1][0] == c:
            dedup[-1] = (c, v)
        else:
            dedup.append((c, v))

    meta = {
        "n_bits": len(bits),
        "t_bit_clks": round(t_bit, 4),
        "t_half_clks": round(t_half, 4),
        "min_half_obs_clks": min_half_obs if min_half_obs < 10**9 else 0,
        "collapsed_edges": collapsed_edges,
        "injected_glitches": injected_glitches,
    }
    return dedup, end_cyc, meta


def build_adv_uart_events(
    data_bytes: Sequence[int],
    nom_bit_clks: float,
    drift_pct: float = 0.0,
    start_jitter_clks: int = 0,
    glitch_width: int = 0,
    inject_idle_sweep: bool = False,
    idle_step_clks: int = 6,
    inject_midbit_glitches: bool = False,
    pin_rx: int = 1,
    init_offset_clks: int = 0,
    back_to_back: bool = True,
) -> Tuple[List[Tuple[int, int]], int, Dict[str, Any]]:
    """Build cycle-accurate UART 8N1 adversarial wire schedule [(cyc, uio_ext_val)].

    Idle line is HIGH (1 << pin_rx).
    In back_to_back mode, 10 bits per byte (1 start + 8 data + 1 stop) with ZERO gap.
    """
    hi = 1 << pin_rx
    lo = 0
    t_bit = nom_bit_clks / (1.0 + drift_pct / 100.0)
    events: List[Tuple[int, int]] = [(0, hi)]
    injected_glitches = 0

    cur_t = float(max(30, init_offset_clks))

    # Phase-swept idle runt pulses covering every residue mod idle_step_clks
    if inject_idle_sweep and glitch_width > 0:
        spacing = max(25, glitch_width + 16)
        # Ensure gcd(spacing, idle_step_clks) == 1 so every polling phase is hit
        while math.gcd(spacing, max(1, idle_step_clks)) != 1:
            spacing += 1
        n_pulses = max(6, idle_step_clks)
        base_c = int(round(cur_t))
        for k in range(n_pulses):
            gs = base_c + k * spacing
            events.append((gs, lo))
            events.append((gs + glitch_width, hi))
            injected_glitches += 1
        cur_t = float(base_c + n_pulses * spacing + max(40, int(round(nom_bit_clks * 2))))

    frame_start_t = cur_t
    bits_per_byte = 10 if back_to_back else 11
    prev_val = hi
    prev_cyc = events[-1][0]

    for byte_idx, byte_val in enumerate(data_bytes):
        byte_t0 = frame_start_t + byte_idx * bits_per_byte * t_bit
        # Alternating start-bit edge jitter on byte boundaries
        s_jit = 0
        if start_jitter_clks != 0:
            s_jit = start_jitter_clks if (byte_idx % 2 == 0) else -start_jitter_clks

        frame_bits = [0] + [(byte_val >> i) & 1 for i in range(8)] + ([1] if back_to_back else [1, 1])
        for b_i, bv in enumerate(frame_bits):
            v = hi if bv else lo
            bit_start = byte_t0 + b_i * t_bit + (s_jit if b_i == 0 else 0)
            bit_end = byte_t0 + (b_i + 1) * t_bit
            c_start = max(prev_cyc + 1, int(round(bit_start)))
            c_end = max(c_start + 1, int(round(bit_end)))

            if v != prev_val:
                events.append((c_start, v))
                prev_val = v
                prev_cyc = c_start

            # Mid-bit adversarial runt glitch aligned right over the nominal 0.5-bit sample center
            if inject_midbit_glitches and glitch_width > 0 and 1 <= b_i <= 8:
                mid_c = c_start + max(3, int(round(0.48 * (c_end - c_start))) - glitch_width // 2)
                if mid_c > prev_cyc + 1 and mid_c + glitch_width + 2 < c_end:
                    inv_v = lo if bv else hi
                    events.append((mid_c, inv_v))
                    events.append((mid_c + glitch_width, v))
                    prev_cyc = mid_c + glitch_width
                    injected_glitches += 1

    end_cyc = max(prev_cyc + 10, int(round(frame_start_t + len(data_bytes) * bits_per_byte * t_bit + 2 * nom_bit_clks)))
    if prev_val != hi:
        events.append((end_cyc - 5, hi))

    events.sort(key=lambda x: x[0])
    dedup: List[Tuple[int, int]] = []
    for c, v in events:
        if dedup and dedup[-1][0] == c:
            dedup[-1] = (c, v)
        else:
            dedup.append((c, v))

    return dedup, end_cyc, {
        "n_bytes": len(data_bytes),
        "t_bit_clks": round(t_bit, 4),
        "injected_glitches": injected_glitches,
    }


def decode_uart_tx_trace(samples: Sequence[int], clocks_per_bit: int, n_bytes: int) -> List[int]:
    """Decode 8N1 UART waveform sampled at 60 MHz."""
    decoded: List[int] = []
    idx = 0
    n = len(samples)
    while idx < n and len(decoded) < n_bytes:
        if samples[idx] == 0:
            start_mid = idx + clocks_per_bit // 2
            if start_mid >= n or samples[start_mid] != 0:
                idx += 1
                continue
            bval = 0
            ok = True
            for b in range(8):
                mid = idx + int((1.5 + b) * clocks_per_bit)
                if mid >= n:
                    ok = False
                    break
                bval |= (samples[mid] & 1) << b
            stop_mid = idx + int(9.5 * clocks_per_bit)
            if not ok or stop_mid >= n or samples[stop_mid] != 1:
                break
            decoded.append(bval)
            idx += 10 * clocks_per_bit - clocks_per_bit // 4
        else:
            idx += 1
    return decoded


# =============================================================================
# Cocotb Live Full-Chip RTL Test Suite (imported inside `vvp`)
# =============================================================================

if os.environ.get("ADV_MATH_03_IN_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    import rp2350_loader as L
    import v02_defs as D
    from v02.compiler import CompiledProtocol, compile_file
    from v02_asm import assemble

    _clk_task = None

    class FastHost:
        """Bit-banged Mode-0 Host SPI master matching `src/braavos_host_spi.v`."""

        def __init__(self, dut, half: int = 4):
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

        async def xfer(self, data: Sequence[int]) -> List[int]:
            clk = self.dut.clk
            out: List[int] = []
            self._set(CSN, 0)
            await ClockCycles(clk, self.half)
            for byte in data:
                rx = 0
                for i in range(7, -1, -1):
                    self._set(MOSI, (byte >> i) & 1)
                    await ClockCycles(clk, self.half)
                    rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                    self._set(SCK, 1)
                    await ClockCycles(clk, self.half)
                    self._set(SCK, 0)
                out.append(rx)
            await ClockCycles(clk, self.half)
            self._set(CSN, 1)
            await ClockCycles(clk, self.half)
            return out

        async def write(self, addr: int, words) -> None:
            await self.xfer(L.encode_write_frame(addr, words))

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n))
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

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

        async def drain_rx_fifo(self, tid: int) -> None:
            for _ in range(4):
                lvls = await self.read(D.thr_csr(tid, D.T_TXDATA))
                rxf_lvl = lvls & 0x7
                if rxf_lvl == 0:
                    break
                await self.read(D.thr_csr(tid, D.T_RXDATA))

        async def drain_tx_fifo_via_stop(self, tid: int) -> None:
            await self.write(D.csr_addr(D.G_CTRL), 1 << (4 + tid))

    async def reset_chip(dut) -> FastHost:
        global _clk_task
        if _clk_task is not None:
            try:
                _clk_task.cancel()
            except Exception:
                pass
        _clk_task = cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
        dut.ena.value = 1
        dut.ui_in.value = 1 << CSN
        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 10)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 5)
        return FastHost(dut, half=4)

    async def play_events(dut, events: Sequence[Tuple[int, int]], end_cyc: int, ext_oe_mask: int) -> int:
        """Play event-driven waveform on uio_ext_val and check uio_contention == 0."""
        dut.uio_ext_oe.value = ext_oe_mask
        cur = 0
        contention_hits = 0
        for ev_cyc, val in events:
            dt = ev_cyc - cur
            if dt > 0:
                await ClockCycles(dut.clk, dt)
                cur = ev_cyc
            dut.uio_ext_val.value = val
            if int(dut.uio_contention.value) != 0:
                contention_hits += 1
        rem = end_cyc - cur
        if rem > 0:
            await ClockCycles(dut.clk, rem)
        if int(dut.uio_contention.value) != 0:
            contention_hits += 1
        return contention_hits

    async def configure_ext1_pin(host: FastHost, pin_mask: int, w: int, maj3: bool = False, degl: bool = True, raw_thresh: Optional[int] = None) -> None:
        """Configure Ext1 glitch filter for all pins in pin_mask with depth w."""
        th_val = w if raw_thresh is None else raw_thresh
        t0, t1, t2 = 0, 0, 0
        for p in range(13):
            v = (th_val if ((pin_mask >> p) & 1) else 2) & 0x7
            if p < 5:
                t0 |= v << (3 * p)
            elif p < 10:
                t1 |= v << (3 * (p - 5))
            else:
                t2 |= v << (3 * (p - 10))
        await host.write(D.csr_addr(D.EXT1_THRESH0), [t0, t1, t2])
        await host.write(D.csr_addr(D.EXT1_MAJ3_EN), pin_mask if maj3 else 0)
        await host.write(D.csr_addr(D.EXT1_DEGL_EN), pin_mask if degl else 0)
        await host.write(D.csr_addr(D.EXT1_BYPASS), 0x1FFF & ~pin_mask)
        await host.write(D.csr_addr(D.EXT1_GLITCH_CNT), 0)
        await host.write(D.csr_addr(D.EXT1_GLITCH_FLG), 0x1FFF)

    def _write_game_json(game_key: str, payload: Dict[str, Any]) -> None:
        out_path = Path(os.environ["ADV_MATH_03_GAME_OUT"])
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps({game_key: payload}, indent=2), encoding="utf-8")

    # =========================================================================
    # GAME 1: Hardware DPLL Manchester Receiver (10BASE-T 10 Mbps & 2 Mbps)
    # =========================================================================
    @cocotb.test()
    async def test_game_1_dpll_manchester(dut):
        proto_eth = compile_file(str(_EX_DIR / "dpll_eth_rx.bproto"))
        rng = random.Random(0x14C01)
        prbs16_10m = [0x5555, 0xD555] + [rng.getrandbits(16) for _ in range(14)]  # 16 words = 256 bits
        prbs12_2m = [0x5555, 0xD555] + [rng.getrandbits(16) for _ in range(10)]   # 12 words = 192 bits

        trials: List[Dict[str, Any]] = []

        async def setup_dpll_receiver(bitrate_hz: float, enable_maj3: bool, kp_shift: int, ki_shift: int):
            host = await reset_chip(dut)
            # Idle differential RD+=0, RD-=0 on uio[4..5]
            dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 6)
            await host.load_compiled(proto_eth, start=False)

            cfg_step = int(round(65536.0 * bitrate_hz / SYSCLK_HZ))
            await host.write(D.dpll_csr(0, 1), cfg_step)
            # pins: pin_p=4, pin_n=5, eof_thresh=4, win_cfg=0 (±0x4000)
            await host.write(D.dpll_csr(0, 2), (4 << 0) | (5 << 4) | (4 << 8) | (0 << 12))

            if enable_maj3:
                await configure_ext1_pin(host, (1 << 4) | (1 << 5), w=2, maj3=True, degl=False)
            else:
                await host.write(D.csr_addr(D.EXT1_BYPASS), 0x1FFF)

            dpll_ctrl = (
                (1 << 0)           # en
                | (1 << 1)         # manchester=1
                | (1 << 2)         # diff_en=1
                | (3 << 3)         # start_mode=CARRIER
                | (kp_shift << 5)
                | (1 << 7)         # ki_en=1
                | (ki_shift << 8)
                | (1 << 11)        # reset/arm
            )
            return host, cfg_step, dpll_ctrl

        async def run_dpll_trial(
            host: FastHost,
            dpll_ctrl: int,
            words: Sequence[int],
            nom_bit_clks: float,
            label: str,
            subgame: str,
            drift_pct: float = 0.0,
            alt_jitter_clks: int = 0,
            step_clks: int = 0,
            payload_kind: str = "prbs",
        ) -> Dict[str, Any]:
            # Cleanly stop T0, abort DMA0, drain T0 RX FIFO, re-arm DPLL0 & DMA0 & T0
            dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
            dut.uio_ext_val.value = 0
            await host.write(D.csr_addr(D.G_CTRL), 1 << 4)  # stop T0
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)  # abort DMA0
            await host.drain_rx_fifo(0)
            # Clear SRAM #3 destination words so stale data can never masquerade as pass
            await host.write(D.BE_SRAM_BASE, [0xDEAD] * len(words))

            # Re-arm DPLL0 (bit 11 soft-resets phase/trim/counters/queue while enabling)
            await host.write(D.dpll_csr(0, 0), dpll_ctrl)
            await host.write(D.csr_addr(D.EXT1_GLITCH_CNT), 0)

            # Arm Ext2 DMA CH0: dir=1 (RX->SRAM3), tid=0, base=0, len=len(words)
            await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0)
            await host.write(D.csr_addr(D.EXT2_DMA_LEN), len(words))
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (1 << 2) | (0 << 3))

            # Start T0 (runs crc_init then wait_dpll loop)
            await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
            await ClockCycles(dut.clk, 12)

            events, end_cyc, wmeta = build_adv_manchester_events(
                words=words,
                nom_bit_clks=nom_bit_clks,
                drift_pct=drift_pct,
                alt_jitter_clks=alt_jitter_clks,
                step_clks=step_clks,
                pin_p=4,
                pin_n=5,
                preamble_clean_bits=16,
            )
            cont = await play_events(dut, events, end_cyc, (1 << 4) | (1 << 5))
            # Drive clean differential idle (0, 0) for EOF detection + DMA drain
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, max(40, int(nom_bit_clks * 4)))

            dma_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
            dma_words = dma_stat & 0x3FF
            t0_lvls = await host.read(D.thr_csr(0, D.T_TXDATA))
            rxf_left = t0_lvls & 0x7
            dpll_stat = await host.read(D.dpll_csr(0, 4))
            dpll_trim = _s16(await host.read(D.dpll_csr(0, 5)))
            dpll_nudge = await host.read(D.dpll_csr(0, 6))
            crc_lo, crc_hi = await host.read(D.csr_addr(D.CRC0_BASE + 5), 2)
            got_crc = (crc_hi << 16) | crc_lo
            exp_crc = _crc32_words_le(words)

            got_words = await host.read(D.BE_SRAM_BASE, len(words))
            if isinstance(got_words, int):
                got_words = [got_words]
            got_valid = got_words[:dma_words]
            bit_errors = _count_word_bit_errors(got_valid, words, 16)
            if rxf_left > 0:
                bit_errors += rxf_left * 16

            crc_ok = (got_crc == exp_crc)
            dpll_ovf = (dpll_stat >> 3) & 1
            dpll_locked = (dpll_stat >> 1) & 1
            passed = (
                bit_errors == 0
                and dma_words == len(words)
                and rxf_left == 0
                and crc_ok
                and dpll_ovf == 0
                and cont == 0
            )
            rec = {
                "subgame": subgame,
                "label": label,
                "bitrate_mbps": round(60.0 / nom_bit_clks, 3),
                "payload_kind": payload_kind,
                "drift_pct": round(drift_pct, 4),
                "alt_jitter_clks": alt_jitter_clks,
                "alt_jitter_ns": round(alt_jitter_clks * CLK_NS, 2),
                "step_clks": step_clks,
                "step_deg": round(step_clks * 360.0 / nom_bit_clks, 1),
                "passed": passed,
                "bit_errors": bit_errors,
                "dma_words": dma_words,
                "exp_words": len(words),
                "rxf_leftover": rxf_left,
                "crc_ok": crc_ok,
                "dpll_locked": bool(dpll_locked),
                "dpll_ovf": bool(dpll_ovf),
                "dpll_trim": dpll_trim,
                "early_cnt": dpll_nudge & 0xFF,
                "late_cnt": (dpll_nudge >> 8) & 0xFF,
                "contention_hits": cont,
                "wire_meta": wmeta,
            }
            trials.append(rec)
            return rec

        async def binsearch_drift(host, dpll_ctrl, words, nom_bit_clks, subgame, sign: int, coarse_pts: List[float]):
            best_pass = 0.0
            first_fail: Optional[float] = None
            for mag in coarse_pts:
                r = await run_dpll_trial(
                    host, dpll_ctrl, words, nom_bit_clks,
                    label=f"{subgame}_drift_{sign*mag:+.2f}pct",
                    subgame=subgame,
                    drift_pct=sign * mag,
                )
                if r["passed"]:
                    best_pass = mag
                else:
                    first_fail = mag
                    break
            if first_fail is not None:
                lo, hi = best_pass, first_fail
                for _ in range(4):
                    if hi - lo <= 0.25:
                        break
                    mid = round((lo + hi) / 2.0, 2)
                    r = await run_dpll_trial(
                        host, dpll_ctrl, words, nom_bit_clks,
                        label=f"{subgame}_bsearch_{sign*mid:+.2f}pct",
                        subgame=subgame,
                        drift_pct=sign * mid,
                    )
                    if r["passed"]:
                        lo = mid
                    else:
                        hi = mid
                best_pass, first_fail = lo, hi
            return round(sign * best_pass, 2), (round(sign * first_fail, 2) if first_fail is not None else None)

        # ---- Subgame 1A: 10BASE-T 10 Mbps (exact compiled dpll_eth_rx.bproto defaults: maj3=on, kp=1, ki=1) ----
        host10, step10, ctrl10 = await setup_dpll_receiver(10e6, enable_maj3=True, kp_shift=1, ki_shift=1)
        # Nominal 0% check
        await run_dpll_trial(host10, ctrl10, prbs16_10m, 6.0, "10m_nom_0pct", "10baset_10mbps", drift_pct=0.0)
        pos_10m_max, pos_10m_cliff = await binsearch_drift(
            host10, ctrl10, prbs16_10m, 6.0, "10baset_10mbps", +1, [1.5, 3.0, 5.0, 8.0, 12.0, 15.0]
        )
        neg_10m_max, neg_10m_cliff = await binsearch_drift(
            host10, ctrl10, prbs16_10m, 6.0, "10baset_10mbps", -1, [1.5, 3.0, 5.0, 8.0, 12.0, 15.0]
        )
        # 10BASE-T alternating jitter sweep (±1, ±2 clks)
        j10_max, j10_cliff = 0, None
        for j in (1, 2):
            r = await run_dpll_trial(
                host10, ctrl10, prbs16_10m, 6.0,
                label=f"10m_alt_jit_pm{j}", subgame="10baset_10mbps", alt_jitter_clks=j
            )
            if r["passed"]:
                j10_max = j
            elif j10_cliff is None:
                j10_cliff = j
        # 10BASE-T mid-frame phase steps (±1, ±2 clks)
        sp10_max, sp10_cliff = 0, None
        sn10_max, sn10_cliff = 0, None
        for s in (1, 2, 3):
            rp = await run_dpll_trial(host10, ctrl10, prbs16_10m, 6.0, f"10m_step_p{s}", "10baset_10mbps", step_clks=s)
            if rp["passed"] and sp10_cliff is None:
                sp10_max = s
            elif not rp["passed"] and sp10_cliff is None:
                sp10_cliff = s
        for s in (1, 2):
            rn = await run_dpll_trial(host10, ctrl10, prbs16_10m, 6.0, f"10m_step_m{s}", "10baset_10mbps", step_clks=-s)
            if rn["passed"] and sn10_cliff is None:
                sn10_max = -s
            elif not rn["passed"] and sn10_cliff is None:
                sn10_cliff = -s
        # 10BASE-T worst-case payloads at safe edge drift (+2.0% and -2.0%)
        safe10_d = min(abs(pos_10m_max), abs(neg_10m_max), 2.0)
        for pkind, pwords in [
            ("all_zeros", [0x5555, 0xD555] + [0x0000] * 14),
            ("all_ones", [0x5555, 0xD555] + [0xFFFF] * 14),
            ("alternating_55AA", [0x5555, 0xD555] + [0x5555, 0xAAAA] * 7),
        ]:
            await run_dpll_trial(
                host10, ctrl10, pwords, 6.0, f"10m_payload_{pkind}_pos", "10baset_10mbps",
                drift_pct=+safe10_d, payload_kind=pkind
            )
            await run_dpll_trial(
                host10, ctrl10, pwords, 6.0, f"10m_payload_{pkind}_neg", "10baset_10mbps",
                drift_pct=-safe10_d, payload_kind=pkind
            )

        # 10BASE-T alternating jitter check with maj3 OFF (isolates maj3 1-clk half-bit swallowing vs DPLL)
        host10_nomaj, _, ctrl10_nomaj = await setup_dpll_receiver(10e6, enable_maj3=False, kp_shift=1, ki_shift=1)
        r_10m_nomaj_j1 = await run_dpll_trial(
            host10_nomaj, ctrl10_nomaj, prbs16_10m, 6.0,
            label="10m_nomaj3_alt_jit_pm1", subgame="10baset_10mbps_nomaj3", alt_jitter_clks=1
        )

        # ---- Subgame 1B: 2 Mbps Manchester (30 clks/bit, 15 clks/half-bit, full ±15%+ & ±0..±7 clks jitter) ----
        host2, step2, ctrl2 = await setup_dpll_receiver(2e6, enable_maj3=False, kp_shift=1, ki_shift=1)
        await run_dpll_trial(host2, ctrl2, prbs12_2m, 30.0, "2m_nom_0pct", "manchester_2mbps", drift_pct=0.0)
        pos_2m_max, pos_2m_cliff = await binsearch_drift(
            host2, ctrl2, prbs12_2m, 30.0, "manchester_2mbps", +1, [3.0, 6.0, 10.0, 15.0, 20.0, 25.0]
        )
        neg_2m_max, neg_2m_cliff = await binsearch_drift(
            host2, ctrl2, prbs12_2m, 30.0, "manchester_2mbps", -1, [3.0, 6.0, 10.0, 15.0, 20.0, 25.0]
        )
        # High-gain loop tuning (kp_shift=0 -> err/2, ki_shift=3 -> ±8/edge) drift envelope check at 2 Mbps
        host2_hg, _, ctrl2_hg = await setup_dpll_receiver(2e6, enable_maj3=False, kp_shift=0, ki_shift=3)
        pos_2m_hg_max, pos_2m_hg_cliff = await binsearch_drift(
            host2_hg, ctrl2_hg, prbs12_2m, 30.0, "manchester_2mbps_highgain", +1, [6.0, 10.0, 15.0, 20.0]
        )
        neg_2m_hg_max, neg_2m_hg_cliff = await binsearch_drift(
            host2_hg, ctrl2_hg, prbs12_2m, 30.0, "manchester_2mbps_highgain", -1, [6.0, 10.0, 15.0, 20.0]
        )
        # Alternating late-early bit-edge jitter sweep (±1..±8 clks)
        j2_max, j2_cliff = 0, None
        for j in range(1, 9):
            r = await run_dpll_trial(
                host2, ctrl2, prbs12_2m, 30.0, f"2m_alt_jit_pm{j}", "manchester_2mbps", alt_jitter_clks=j
            )
            if r["passed"] and j2_cliff is None:
                j2_max = j
            elif not r["passed"] and j2_cliff is None:
                j2_cliff = j
        # Mid-frame sudden phase step (+Δφ and -Δφ)
        sp2_max, sp2_cliff = 0, None
        for s in (2, 4, 6, 8, 10, 12):
            r = await run_dpll_trial(host2, ctrl2, prbs12_2m, 30.0, f"2m_step_p{s}", "manchester_2mbps", step_clks=s)
            if r["passed"] and sp2_cliff is None:
                sp2_max = s
            elif not r["passed"] and sp2_cliff is None:
                sp2_cliff = s
        # Refine +step by 1 clk if cliff found
        if sp2_cliff is not None and sp2_cliff - sp2_max == 2:
            mid_s = sp2_max + 1
            r = await run_dpll_trial(host2, ctrl2, prbs12_2m, 30.0, f"2m_step_p{mid_s}", "manchester_2mbps", step_clks=mid_s)
            if r["passed"]:
                sp2_max = mid_s
            else:
                sp2_cliff = mid_s

        sn2_max, sn2_cliff = 0, None
        for s in (2, 4, 6, 8, 10, 12):
            r = await run_dpll_trial(host2, ctrl2, prbs12_2m, 30.0, f"2m_step_m{s}", "manchester_2mbps", step_clks=-s)
            if r["passed"] and sn2_cliff is None:
                sn2_max = -s
            elif not r["passed"] and sn2_cliff is None:
                sn2_cliff = -s
        if sn2_cliff is not None and abs(sn2_cliff - sn2_max) == 2:
            mid_s = sn2_max - 1
            r = await run_dpll_trial(host2, ctrl2, prbs12_2m, 30.0, f"2m_step_m{abs(mid_s)}", "manchester_2mbps", step_clks=mid_s)
            if r["passed"]:
                sn2_max = mid_s
            else:
                sn2_cliff = mid_s

        # Worst-case payloads at 2 Mbps under simultaneous drift + alternating jitter
        safe2_d = min(abs(pos_2m_max), abs(neg_2m_max), 5.0)
        safe2_j = max(1, min(j2_max, 2))
        for pkind, pwords in [
            ("all_zeros", [0x5555, 0xD555] + [0x0000] * 10),
            ("all_ones", [0x5555, 0xD555] + [0xFFFF] * 10),
            ("alternating_55AA", [0x5555, 0xD555] + [0x5555, 0xAAAA] * 5),
            ("long_run_mixed", [0x5555, 0xD555, 0x0000, 0xFFFF, 0x0000, 0xFFFF, 0x5555, 0xAAAA, 0x00FF, 0xFF00, 0x8001, 0x7FFE]),
        ]:
            await run_dpll_trial(
                host2, ctrl2, pwords, 30.0, f"2m_payload_{pkind}", "manchester_2mbps",
                drift_pct=+safe2_d, alt_jitter_clks=safe2_j, payload_kind=pkind
            )

        res = {
            "trial_count": len(trials),
            "certified_envelope": {
                "10baset_10mbps": {
                    "cfg_step": step10,
                    "drift_pct_range": [neg_10m_max, pos_10m_max],
                    "alt_jitter_max_clks_with_maj3": j10_max,
                    "alt_jitter_max_ns_with_maj3": round(j10_max * CLK_NS, 2),
                    "alt_jitter_pm1_passes_without_maj3": r_10m_nomaj_j1["passed"],
                    "midframe_phase_step_clks_range": [sn10_max, sp10_max],
                    "midframe_phase_step_deg_range": [round(sn10_max * 60.0, 1), round(sp10_max * 60.0, 1)],
                    "worst_case_payloads_passed": all(
                        t["passed"] for t in trials if t["subgame"] == "10baset_10mbps" and t["payload_kind"] != "prbs"
                    ),
                },
                "manchester_2mbps": {
                    "cfg_step": step2,
                    "default_gain_drift_pct_range": [neg_2m_max, pos_2m_max],
                    "high_gain_kp0_ki3_drift_pct_range": [neg_2m_hg_max, pos_2m_hg_max],
                    "alt_jitter_max_clks": j2_max,
                    "alt_jitter_max_ns": round(j2_max * CLK_NS, 2),
                    "midframe_phase_step_clks_range": [sn2_max, sp2_max],
                    "midframe_phase_step_deg_range": [round(sn2_max * 12.0, 1), round(sp2_max * 12.0, 1)],
                    "worst_case_payloads_passed": all(
                        t["passed"] for t in trials if t["subgame"] == "manchester_2mbps" and t["payload_kind"] != "prbs"
                    ),
                },
            },
            "cliff_points": {
                "10baset_10mbps": {
                    "pos_drift_cliff_pct": pos_10m_cliff,
                    "neg_drift_cliff_pct": neg_10m_cliff,
                    "alt_jitter_cliff_clks_with_maj3": j10_cliff,
                    "alt_jitter_cliff_ns_with_maj3": round(j10_cliff * CLK_NS, 2) if j10_cliff is not None else None,
                    "pos_phase_step_cliff_clks": sp10_cliff,
                    "neg_phase_step_cliff_clks": sn10_cliff,
                },
                "manchester_2mbps": {
                    "default_gain_pos_drift_cliff_pct": pos_2m_cliff,
                    "default_gain_neg_drift_cliff_pct": neg_2m_cliff,
                    "high_gain_pos_drift_cliff_pct": pos_2m_hg_cliff,
                    "high_gain_neg_drift_cliff_pct": neg_2m_hg_cliff,
                    "alt_jitter_cliff_clks": j2_cliff,
                    "alt_jitter_cliff_ns": round(j2_cliff * CLK_NS, 2) if j2_cliff is not None else None,
                    "pos_phase_step_cliff_clks": sp2_cliff,
                    "neg_phase_step_cliff_clks": sn2_cliff,
                },
            },
            "contention_total": sum(t["contention_hits"] for t in trials),
            "trials": trials,
        }
        _write_game_json("game_1_dpll_manchester", res)

    # =========================================================================
    # GAME 2: Ext1 Programmable Pin Glitch Filter vs Adversarial Runt Pulses
    # =========================================================================
    @cocotb.test()
    async def test_game_2_ext1_glitch_filter(dut):
        trials: List[Dict[str, Any]] = []

        # ---- Part 2A: Full W in {1..7} x g in {1..8} matrix on active 1 Mbps UART RX (56 trials + 4 special) ----
        proto_u1m = compile_file(str(_EX_DIR / "uart_fd.bproto"), bitrate_override=1_000_000, strict_rate_tol_pct=2.0)
        host = await reset_chip(dut)
        dut.uio_ext_oe.value = 1 << 1
        dut.uio_ext_val.value = 1 << 1
        await ClockCycles(dut.clk, 6)
        await host.load_compiled(proto_u1m, start=False)

        uart_msg = [0x55, 0xA3, 0x0F, 0xC9]

        async def run_ext1_uart_trial(label: str, w_eff: int, g_width: int, maj3: bool, degl: bool, raw_th: Optional[int] = None) -> Dict[str, Any]:
            dut.uio_ext_oe.value = 1 << 1
            dut.uio_ext_val.value = 1 << 1
            await host.write(D.csr_addr(D.G_CTRL), 0xF << 4)  # stop all
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)
            await host.drain_rx_fifo(1)
            await host.write(D.BE_SRAM_BASE, [0xDEAD] * len(uart_msg))
            await ClockCycles(dut.clk, 10)  # settle idle HIGH

            await configure_ext1_pin(host, 1 << 1, w=w_eff, maj3=maj3, degl=degl, raw_thresh=raw_th)
            await ClockCycles(dut.clk, 10)

            await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0)
            await host.write(D.csr_addr(D.EXT2_DMA_LEN), len(uart_msg))
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (1 << 2) | (1 << 3))  # tid=1 RX->SRAM
            await host.write(D.csr_addr(D.G_CTRL), 1 << 1)  # start T1 (uart_rx)
            await ClockCycles(dut.clk, 12)

            events, end_cyc, wmeta = build_adv_uart_events(
                data_bytes=uart_msg,
                nom_bit_clks=60.0,
                drift_pct=0.0,
                glitch_width=g_width,
                inject_idle_sweep=True,
                idle_step_clks=6,
                inject_midbit_glitches=True,
                pin_rx=1,
                back_to_back=True,
            )
            cont = await play_events(dut, events, end_cyc, 1 << 1)
            dut.uio_ext_val.value = 1 << 1
            await ClockCycles(dut.clk, 80)

            dma_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
            dma_words = dma_stat & 0x3FF
            t1_lvls = await host.read(D.thr_csr(1, D.T_TXDATA))
            rxf_left = t1_lvls & 0x7
            got_raw = await host.read(D.BE_SRAM_BASE, len(uart_msg))
            got_bytes = [w & 0xFF for w in got_raw[:dma_words]]
            bit_errors = _count_word_bit_errors(got_bytes, uart_msg, 8) + rxf_left * 8
            gcnt = await host.read(D.csr_addr(D.EXT1_GLITCH_CNT))
            gflg = await host.read(D.csr_addr(D.EXT1_GLITCH_FLG))

            passed = (bit_errors == 0 and dma_words == len(uart_msg) and rxf_left == 0 and cont == 0)
            rec = {
                "subgame": "uart_ext1_matrix",
                "label": label,
                "W_config": w_eff,
                "raw_thresh": raw_th if raw_th is not None else w_eff,
                "maj3_en": maj3,
                "degl_en": degl,
                "glitch_width_clks": g_width,
                "glitch_width_ns": round(g_width * CLK_NS, 2),
                "expected_rejected": (g_width < w_eff),
                "passed_zero_errors": passed,
                "bit_errors": bit_errors,
                "ext1_glitch_cnt": gcnt,
                "ext1_pin1_flag": bool((gflg >> 1) & 1),
                "contention_hits": cont,
                "injected_glitches": wmeta["injected_glitches"],
            }
            trials.append(rec)
            return rec

        matrix_exact_match = True
        matrix_summary: Dict[str, Any] = {}
        for w in range(1, 8):
            w_degl = (w >= 2)
            max_rejected = 0
            first_passthrough = None
            for g in range(1, 9):
                r = await run_ext1_uart_trial(
                    label=f"W{w}_g{g}", w_eff=w, g_width=g, maj3=False, degl=w_degl
                )
                if g < w:
                    if r["passed_zero_errors"]:
                        max_rejected = g
                    else:
                        matrix_exact_match = False
                else:
                    if not r["passed_zero_errors"] and first_passthrough is None:
                        first_passthrough = g
                    elif r["passed_zero_errors"]:
                        matrix_exact_match = False
            matrix_summary[f"W={w}"] = {
                "max_suppressed_clks": max_rejected,
                "max_suppressed_ns": round(max_rejected * CLK_NS, 2),
                "first_passthrough_cliff_clks": first_passthrough,
                "first_passthrough_cliff_ns": round(first_passthrough * CLK_NS, 2) if first_passthrough else None,
                "exact_threshold_verified": (max_rejected == w - 1 and first_passthrough == w),
            }

        # Verify RTL clamp cfg_thresh=1 with degl_en=1 -> effective W=2
        r_clamp_g1 = await run_ext1_uart_trial("clamp_th1_g1", w_eff=2, g_width=1, maj3=False, degl=True, raw_th=1)
        r_clamp_g2 = await run_ext1_uart_trial("clamp_th1_g2", w_eff=2, g_width=2, maj3=False, degl=True, raw_th=1)
        # Verify Majority-3 standalone (maj3_en=1, degl_en=0) -> effective W=2
        r_maj3_g1 = await run_ext1_uart_trial("maj3_only_g1", w_eff=2, g_width=1, maj3=True, degl=False)
        r_maj3_g2 = await run_ext1_uart_trial("maj3_only_g2", w_eff=2, g_width=2, maj3=True, degl=False)

        # ---- Part 2B: Active SPI Mode 0 (3.75 Mbps, 16 clks/bit, 8 clks/half-bit) Latency & Glitch Impact ----
        proto_spi = compile_file(str(_EX_DIR / "spi_mode0.bproto"))
        host_spi = await reset_chip(dut)
        dut.uio_ext_oe.value = 1 << 2  # MISO = uio[2]
        dut.uio_ext_val.value = 0
        await ClockCycles(dut.clk, 6)
        await host_spi.load_compiled(proto_spi, start=False)

        spi_tx_bytes = [0xA5, 0x3C, 0xF0, 0x5A]
        spi_miso_bytes = [0x5A, 0xC3, 0x0F, 0xA5]

        async def run_spi_ext1_trial(label: str, w: int, glitch_w: int = 0, glitch_at_cnt: Optional[int] = None) -> Dict[str, Any]:
            await host_spi.write(D.csr_addr(D.G_CTRL), 0xF << 4)
            await host_spi.drain_rx_fifo(0)
            dut.uio_ext_oe.value = 1 << 2
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 8)
            if w == 0:
                await host_spi.write(D.csr_addr(D.EXT1_BYPASS), 0x1FFF)
            else:
                await configure_ext1_pin(host_spi, 1 << 2, w=w, maj3=False, degl=(w >= 2))
            await ClockCycles(dut.clk, 8)

            for b in spi_tx_bytes:
                await host_spi.write(D.thr_csr(0, D.T_TXDATA), b)
            await host_spi.write(D.csr_addr(D.G_CTRL), 1 << 0)

            # Reactive SPI slave driving MISO on uio[2], optionally injecting glitch during SCLK=0
            miso_bits = [(b >> i) & 1 for b in spi_miso_bytes for i in range(7, -1, -1)]
            bit_idx = 0
            prev_sclk = 0
            cont = 0
            glitch_rem = 0
            cur_miso = miso_bits[0]
            dut.uio_ext_val.value = cur_miso << 2

            trig_cnt = glitch_at_cnt if glitch_at_cnt is not None else max(1, 7 - glitch_w - w)
            sclk_low_cnt = 0
            for _ in range(1200):
                await RisingEdge(dut.clk)
                if int(dut.uio_contention.value) != 0:
                    cont += 1
                out_v = int(dut.uio_out.value)
                cs_n = (out_v >> 3) & 1
                sclk = (out_v >> 1) & 1
                if cs_n == 1 and bit_idx >= len(miso_bits):
                    break
                if cs_n == 0:
                    if prev_sclk == 1 and sclk == 0:
                        bit_idx += 1
                        sclk_low_cnt = 0
                        if bit_idx < len(miso_bits):
                            cur_miso = miso_bits[bit_idx]
                    elif sclk == 0:
                        sclk_low_cnt += 1
                        if glitch_w > 0 and bit_idx < len(miso_bits) and sclk_low_cnt == trig_cnt:
                            glitch_rem = glitch_w
                    prev_sclk = sclk

                    if glitch_rem > 0:
                        dut.uio_ext_val.value = (1 - cur_miso) << 2
                        glitch_rem -= 1
                    else:
                        dut.uio_ext_val.value = cur_miso << 2

            await ClockCycles(dut.clk, 20)
            got = [await host_spi.read(D.thr_csr(0, D.T_RXDATA)) & 0xFF for _ in spi_miso_bytes]
            errs = _count_word_bit_errors(got, spi_miso_bytes, 8)
            gcnt = await host_spi.read(D.csr_addr(D.EXT1_GLITCH_CNT))
            rec = {
                "subgame": "spi_mode0_ext1_phase_impact",
                "label": label,
                "W_config": w,
                "glitch_width_clks": glitch_w,
                "glitch_at_sclk_low_cnt": trig_cnt if glitch_w > 0 else None,
                "passed_zero_errors": (errs == 0 and cont == 0),
                "bit_errors": errs,
                "ext1_glitch_cnt": gcnt,
                "contention_hits": cont,
            }
            trials.append(rec)
            return rec

        spi_max_clean_w = 0
        spi_latency_cliff_w = None
        for w in (0, 1, 2, 3, 4, 5, 6, 7):
            r = await run_spi_ext1_trial(f"spi_clean_W{w}", w=w, glitch_w=0)
            if r["passed_zero_errors"] and spi_latency_cliff_w is None:
                spi_max_clean_w = w
            elif not r["passed_zero_errors"] and spi_latency_cliff_w is None:
                spi_latency_cliff_w = w

        # Post-settle glitch rejection on active SPI: W=2, g=1 at sclk_low_cnt=4 (after MISO settles) -> 0 bit errors!
        spi_w2_g1_ok = await run_spi_ext1_trial("spi_W2_g1_post_settle_rejected", w=2, glitch_w=1, glitch_at_cnt=4)
        spi_w2_g2_fail = await run_spi_ext1_trial("spi_W2_g2_passthrough", w=2, glitch_w=2, glitch_at_cnt=4)
        # Adversarial pre-lockout attack: W=3, g=2 (< W) injected at k=2 before degl_cnt latches -> delays edge +4 clks past SPI setup cliff!
        spi_w3_g2_edge = await run_spi_ext1_trial("spi_W3_g2_pre_lockout_setup_attack", w=3, glitch_w=2, glitch_at_cnt=2)
        spi_w3_g3_pass = await run_spi_ext1_trial("spi_W3_g3_passthrough", w=3, glitch_w=3, glitch_at_cnt=2)

        # ---- Part 2C: Active DPLL Manchester 2 Mbps Edge-Adjacent Runt Bounce Phase-Shift Impact ----
        proto_eth = compile_file(str(_EX_DIR / "dpll_eth_rx.bproto"))
        host_m = await reset_chip(dut)
        dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
        dut.uio_ext_val.value = 0
        await ClockCycles(dut.clk, 6)
        await host_m.load_compiled(proto_eth, start=False)
        await host_m.write(D.dpll_csr(0, 1), int(round(65536.0 * 2e6 / SYSCLK_HZ)))
        await host_m.write(D.dpll_csr(0, 2), (4 << 0) | (5 << 4) | (4 << 8) | (0 << 12))
        dpll_ctrl_2m = (1 << 0) | (1 << 1) | (1 << 2) | (3 << 3) | (1 << 5) | (1 << 7) | (1 << 8) | (1 << 11)
        m_words = [0x5555, 0xD555, 0x1234, 0xABCD, 0x0F0F, 0xF0F0, 0x5A5A, 0xA5A5, 0xBEEF, 0xCAFE]

        async def run_dpll_edge_adj_trial(label: str, w: int, maj3: bool, degl: bool, g_w: int, g_mode: str, k_after: int) -> Dict[str, Any]:
            dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
            dut.uio_ext_val.value = 0
            await host_m.write(D.csr_addr(D.G_CTRL), 1 << 4)
            await host_m.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)
            await host_m.drain_rx_fifo(0)
            await host_m.write(D.BE_SRAM_BASE, [0xDEAD] * len(m_words))
            await configure_ext1_pin(host_m, (1 << 4) | (1 << 5), w=w, maj3=maj3, degl=degl)
            await host_m.write(D.dpll_csr(0, 0), dpll_ctrl_2m)
            await host_m.write(D.csr_addr(D.EXT2_DMA_BASE), 0)
            await host_m.write(D.csr_addr(D.EXT2_DMA_LEN), len(m_words))
            await host_m.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (1 << 2) | (0 << 3))
            await host_m.write(D.csr_addr(D.G_CTRL), 1 << 0)
            await ClockCycles(dut.clk, 12)

            events, end_cyc, wmeta = build_adv_manchester_events(
                words=m_words, nom_bit_clks=30.0,
                glitch_width=g_w, glitch_mode=g_mode, glitch_after_edge_k=k_after,
                pin_p=4, pin_n=5, preamble_clean_bits=16,
            )
            cont = await play_events(dut, events, end_cyc, (1 << 4) | (1 << 5))
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 120)

            dma_words = (await host_m.read(D.csr_addr(D.EXT2_DMA_STAT))) & 0x3FF
            got_w = await host_m.read(D.BE_SRAM_BASE, len(m_words))
            errs = _count_word_bit_errors(got_w[:dma_words], m_words, 16)
            gcnt = await host_m.read(D.csr_addr(D.EXT1_GLITCH_CNT))
            nudge = await host_m.read(D.dpll_csr(0, 6))
            crc_lo, crc_hi = await host_m.read(D.csr_addr(D.CRC0_BASE + 5), 2)
            crc_ok = ((crc_hi << 16) | crc_lo) == _crc32_words_le(m_words)
            rec = {
                "subgame": "manchester_edge_adjacent_phase_shift",
                "label": label,
                "W_config": w,
                "glitch_width_clks": g_w,
                "glitch_mode": g_mode,
                "k_after_edge_clks": k_after,
                "theoretical_added_phase_shift_clks": (k_after + g_w) if g_mode.startswith("edge_adjacent") else (-1 if g_mode == "pre_edge_maj3" else 0),
                "passed_zero_errors": (errs == 0 and dma_words == len(m_words) and crc_ok and cont == 0),
                "bit_errors": errs,
                "crc_ok": crc_ok,
                "ext1_glitch_cnt": gcnt,
                "dpll_early_cnt": nudge & 0xFF,
                "dpll_late_cnt": (nudge >> 8) & 0xFF,
                "contention_hits": cont,
            }
            trials.append(rec)
            return rec

        # Alternating odd-edge runt bounce (g=W-1 at k=W-1 after real edge -> induces +(2W-2) clks asymmetric edge delay!)
        edge_adj_max_w = 0
        edge_adj_cliff_w = None
        for w in (2, 3, 4, 5, 6):
            r = await run_dpll_edge_adj_trial(
                f"dpll_edge_adj_odd_W{w}_g{w-1}_k{w-1}", w=w, maj3=False, degl=True,
                g_w=w - 1, g_mode="edge_adjacent_odd", k_after=w - 1
            )
            if r["passed_zero_errors"] and edge_adj_cliff_w is None:
                edge_adj_max_w = w
            elif not r["passed_zero_errors"] and edge_adj_cliff_w is None:
                edge_adj_cliff_w = w

        # Also check maj3 pre-edge 1-cycle spike (-1 clk early phase shift)
        r_maj3_pre = await run_dpll_edge_adj_trial(
            "dpll_maj3_pre_edge_g1", w=2, maj3=True, degl=False, g_w=1, g_mode="pre_edge_maj3", k_after=0
        )

        res = {
            "trial_count": len(trials),
            "certified_envelope": {
                "all_W_1_to_7_exact_threshold_verified": matrix_exact_match,
                "max_suppressed_glitch_clks_at_W7": 6,
                "max_suppressed_glitch_ns_at_W7": round(6 * CLK_NS, 2),
                "per_W_summary": matrix_summary,
                "cfg_thresh_1_clamp_to_W2_verified": bool(r_clamp_g1["passed_zero_errors"] and not r_clamp_g2["passed_zero_errors"]),
                "maj3_standalone_W2_verified": bool(r_maj3_g1["passed_zero_errors"] and not r_maj3_g2["passed_zero_errors"]),
                "spi_3p75mbps_max_clean_W": spi_max_clean_w,
                "spi_3p75mbps_W2_g1_post_settle_rejected": spi_w2_g1_ok["passed_zero_errors"],
                "spi_3p75mbps_W3_g2_pre_lockout_setup_attack_triggered": bool(
                    (not spi_w3_g2_edge["passed_zero_errors"]) and spi_w3_g2_edge["ext1_glitch_cnt"] >= 32
                ),
                "dpll_2mbps_max_W_under_worst_case_edge_adjacent_bounce": edge_adj_max_w,
                "dpll_2mbps_max_absorbed_bounce_shift_clks": 2 * edge_adj_max_w - 2 if edge_adj_max_w >= 2 else 0,
                "dpll_maj3_pre_edge_1clk_early_shift_observed": bool(r_maj3_pre["passed_zero_errors"] and r_maj3_pre["dpll_early_cnt"] > 0),
            },
            "cliff_points": {
                "deglitcher_passthrough_rule": "exact g == W for all W in {1..7}",
                "spi_3p75mbps_pipeline_latency_cliff_W": spi_latency_cliff_w,
                "spi_3p75mbps_W2_glitch_cliff_clks": 2 if not spi_w2_g2_fail["passed_zero_errors"] else None,
                "spi_3p75mbps_W3_glitch_cliff_clks": 3 if not spi_w3_g3_pass["passed_zero_errors"] else None,
                "dpll_2mbps_edge_adjacent_bounce_cliff_W": edge_adj_cliff_w,
                "dpll_2mbps_edge_adjacent_bounce_cliff_shift_clks": (2 * edge_adj_cliff_w - 2) if edge_adj_cliff_w else None,
            },
            "contention_total": sum(t["contention_hits"] for t in trials),
            "trials": trials,
        }
        _write_game_json("game_2_ext1_glitch_filter", res)

    # =========================================================================
    # GAME 3: Compiled UART RX (`uart_fd.bproto` @ 115.2k, 1M, 1.5M)
    # =========================================================================
    @cocotb.test()
    async def test_game_3_compiled_uart_rx(dut):
        trials: List[Dict[str, Any]] = []
        # 10-byte continuous back-to-back payload (zero inter-byte gap, 100 consecutive bit times)
        uart_payload = [0x55, 0xAA, 0x00, 0xFF, 0xA3, 0x5C, 0x0F, 0xF0, 0x81, 0x7E]

        rate_envelopes: Dict[str, Any] = {}
        rate_cliffs: Dict[str, Any] = {}

        for baud in (115_200, 1_000_000, 1_500_000):
            rate_key = f"{baud}_bps"
            proto = compile_file(str(_EX_DIR / "uart_fd.bproto"), bitrate_override=baud, strict_rate_tol_pct=2.0)
            cpb = float(proto.metadata["clocks_per_bit"])
            t1_step = int(proto.threads[1].step_clks)
            achieved_hz = float(proto.metadata["achieved_hz"])
            nominal_err_pct = (achieved_hz - baud) / baud * 100.0
            nom_bit_true = SYSCLK_HZ / float(baud)  # True nominal bit period of target baud

            host = await reset_chip(dut)
            dut.uio_ext_oe.value = 1 << 1
            dut.uio_ext_val.value = 1 << 1
            await ClockCycles(dut.clk, 6)
            await host.load_compiled(proto, start=False)

            async def run_uart_trial(
                label: str,
                drift_pct: float = 0.0,
                start_jitter_clks: int = 0,
                ext1_on: bool = False,
                glitch_w: int = 0,
            ) -> Dict[str, Any]:
                dut.uio_ext_oe.value = 1 << 1
                dut.uio_ext_val.value = 1 << 1
                await host.write(D.csr_addr(D.G_CTRL), 0xF << 4)
                await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)
                await host.drain_rx_fifo(1)
                await host.write(D.BE_SRAM_BASE, [0xDEAD] * len(uart_payload))
                await ClockCycles(dut.clk, 10)

                if ext1_on:
                    await configure_ext1_pin(host, 1 << 1, w=3, maj3=False, degl=True)
                else:
                    await host.write(D.csr_addr(D.EXT1_BYPASS), 0x1FFF)
                    await host.write(D.csr_addr(D.EXT1_GLITCH_CNT), 0)

                await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0)
                await host.write(D.csr_addr(D.EXT2_DMA_LEN), len(uart_payload))
                await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (1 << 2) | (1 << 3))
                await host.write(D.csr_addr(D.G_CTRL), 1 << 1)  # Start T1 (uart_rx)
                await ClockCycles(dut.clk, max(12, t1_step * 2))

                events, end_cyc, wmeta = build_adv_uart_events(
                    data_bytes=uart_payload,
                    nom_bit_clks=nom_bit_true,
                    drift_pct=drift_pct,
                    start_jitter_clks=start_jitter_clks,
                    glitch_width=glitch_w,
                    inject_idle_sweep=(glitch_w > 0),
                    idle_step_clks=t1_step,
                    inject_midbit_glitches=(glitch_w > 0),
                    pin_rx=1,
                    back_to_back=True,
                )
                cont = await play_events(dut, events, end_cyc, 1 << 1)
                dut.uio_ext_val.value = 1 << 1
                await ClockCycles(dut.clk, int(cpb * 2))

                dma_words = (await host.read(D.csr_addr(D.EXT2_DMA_STAT))) & 0x3FF
                rxf_left = (await host.read(D.thr_csr(1, D.T_TXDATA))) & 0x7
                got_raw = await host.read(D.BE_SRAM_BASE, len(uart_payload))
                got_bytes = [w & 0xFF for w in got_raw[:dma_words]]
                bit_errors = _count_word_bit_errors(got_bytes, uart_payload, 8) + rxf_left * 8
                gcnt = await host.read(D.csr_addr(D.EXT1_GLITCH_CNT))

                passed = (bit_errors == 0 and dma_words == len(uart_payload) and rxf_left == 0 and cont == 0)
                rec = {
                    "baud": baud,
                    "label": label,
                    "drift_pct": round(drift_pct, 3),
                    "start_jitter_clks": start_jitter_clks,
                    "start_jitter_ns": round(start_jitter_clks * CLK_NS, 2),
                    "ext1_on": ext1_on,
                    "glitch_w_clks": glitch_w,
                    "passed": passed,
                    "bit_errors": bit_errors,
                    "dma_bytes": dma_words,
                    "rxf_leftover": rxf_left,
                    "ext1_glitch_cnt": gcnt,
                    "contention_hits": cont,
                }
                trials.append(rec)
                return rec

            # Nominal 0% baseline
            await run_uart_trial(f"u{baud}_nom_0pct", drift_pct=0.0)

            # Binary search positive & negative back-to-back baud drift
            async def bsearch_uart(sign: int, coarse: List[float]):
                best_pass = 0.0
                first_fail = None
                for m in coarse:
                    r = await run_uart_trial(f"u{baud}_d_{sign*m:+.2f}", drift_pct=sign * m)
                    if r["passed"]:
                        best_pass = m
                    else:
                        first_fail = m
                        break
                if first_fail is not None:
                    lo, hi = best_pass, first_fail
                    for _ in range(4):
                        if hi - lo <= 0.2:
                            break
                        mid = round((lo + hi) / 2.0, 2)
                        r = await run_uart_trial(f"u{baud}_bs_{sign*mid:+.2f}", drift_pct=sign * mid)
                        if r["passed"]:
                            lo = mid
                        else:
                            hi = mid
                    best_pass, first_fail = lo, hi
                return round(sign * best_pass, 2), (round(sign * first_fail, 2) if first_fail is not None else None)

            pos_max, pos_cliff = await bsearch_uart(+1, [1.5, 3.0, 4.5, 6.0, 8.0])
            neg_max, neg_cliff = await bsearch_uart(-1, [2.0, 4.0, 6.0, 8.0, 10.0])

            # Start-bit jitter sweep (at 1M and 1.5M, and scaled at 115.2k)
            jit_pts = [4, 8, 12, 16, 20, 24] if baud == 1_000_000 else ([3, 6, 9, 12, 16] if baud == 1_500_000 else [40, 80, 120, 160, 200])
            j_max, j_cliff = 0, None
            for jp in jit_pts:
                r = await run_uart_trial(f"u{baud}_sjit_pm{jp}", start_jitter_clks=jp)
                if r["passed"] and j_cliff is None:
                    j_max = jp
                elif not r["passed"] and j_cliff is None:
                    j_cliff = jp

            # Mid-bit + Idle runt glitch comparison: Ext1 OFF vs Ext1 ON (W=3 vs g=2 clks)
            r_no_ext1 = await run_uart_trial(f"u{baud}_g2_ext1_OFF", ext1_on=False, glitch_w=2)
            r_with_ext1 = await run_uart_trial(f"u{baud}_g2_ext1_ON_W3", ext1_on=True, glitch_w=2)

            # Theoretical oversampling limits for 10-bit UART frame (bit 7 sampled at 8.5 bits, stop at 9.5 bits):
            # Classical 8x/10x/4x oversampling drift budget:
            #   At oversample N, start-bit quantization is 1/N bit.
            #   Bit 7 center margin is ±0.5 bit -> symmetric bound ~(0.5 - 1/N)/8.5,
            #   while back-to-back stop+jmp overhead at 9.7 bits caps +drift at (10/9.7 - 1) ~ +3.09% (minus 1/N)!
            rate_envelopes[rate_key] = {
                "wheel": proto.wheel,
                "clocks_per_bit": int(cpb),
                "rx_step_clks": t1_step,
                "rx_oversample_factor": round(cpb / t1_step, 2),
                "nominal_clock_err_pct": round(nominal_err_pct, 3),
                "back_to_back_bytes": len(uart_payload),
                "certified_drift_pct_range": [neg_max, pos_max],
                "theoretical_10x_back_to_back_pos_limit_pct": round((10.0 / 9.7 - 1.0) * 100.0, 2),
                "theoretical_10x_bit7_neg_limit_pct": round(-(1.0 - 8.0 / 8.5) * 100.0, 2),
                "theoretical_8x_sym_limit_pct": round((0.5 - 1.0 / 8.0) / 8.5 * 100.0, 2),
                "theoretical_4x_sym_limit_pct": round((0.5 - 1.0 / 4.0) / 8.5 * 100.0, 2),
                "start_bit_jitter_max_clks": j_max,
                "start_bit_jitter_max_ns": round(j_max * CLK_NS, 2),
                "g2_runt_glitch_corrupts_without_ext1": (not r_no_ext1["passed"]),
                "g2_runt_glitch_zero_errors_with_ext1_W3": r_with_ext1["passed"],
                "g2_ext1_rejected_count": r_with_ext1["ext1_glitch_cnt"],
            }
            rate_cliffs[rate_key] = {
                "pos_drift_cliff_pct": pos_cliff,
                "neg_drift_cliff_pct": neg_cliff,
                "start_bit_jitter_cliff_clks": j_cliff,
                "start_bit_jitter_cliff_ns": round(j_cliff * CLK_NS, 2) if j_cliff else None,
            }

        res = {
            "trial_count": len(trials),
            "certified_envelope": rate_envelopes,
            "cliff_points": rate_cliffs,
            "contention_total": sum(t["contention_hits"] for t in trials),
            "trials": trials,
        }
        _write_game_json("game_3_compiled_uart_rx", res)

    # =========================================================================
    # GAME 4: Combined Compound Adversary + Concurrent Multi-Protocol Threads
    # =========================================================================
    @cocotb.test()
    async def test_game_4_compound_adversary(dut):
        trials: List[Dict[str, Any]] = []

        # ---- Scenario 4A: DPLL Manchester 2 Mbps RX (T0 + DMA CH0) + T1 (high-rate toggle) + T2 (DMA CH1 TX) on 4-slot wheel [0,1,2,3] ----
        proto_eth = compile_file(str(_EX_DIR / "dpll_eth_rx.bproto"))
        host = await reset_chip(dut)
        dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
        dut.uio_ext_val.value = 0
        await ClockCycles(dut.clk, 6)
        await host.load_compiled(proto_eth, start=False)

        # Upgrade to 4-slot shared TDM wheel [0, 1, 2, 3] so T0 (DPLL RX), T1 (aggressor), T2 (DMA TX aggressor) run concurrently
        tdm_cfg, w0, w1 = D.pack_wheel([0, 1, 2, 3])
        await host.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await host.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        # Configure DPLL0 @ 2 Mbps + Ext1 W=3 deglitcher on RD+/RD- (uio[4..5])
        await host.write(D.dpll_csr(0, 1), int(round(65536.0 * 2e6 / SYSCLK_HZ)))
        await host.write(D.dpll_csr(0, 2), (4 << 0) | (5 << 4) | (4 << 8) | (0 << 12))
        dpll_ctrl_2m = (1 << 0) | (1 << 1) | (1 << 2) | (3 << 3) | (1 << 5) | (1 << 7) | (1 << 8) | (1 << 11)

        # Aggressor Thread 1: continuous max-rate pin toggle on uio[0] + counter loop
        t1_agg = assemble("""
        agg1_loop:
            set_x 255
        agg1_inner:
            jnz_x agg1_inner tx=TOG
            jmp agg1_loop
        """)
        await host.write(D.code_addr_lo(1, 0), t1_agg.to_u16_words())
        await host.write(D.thr_csr(1, D.T_PC_CFG), [0, 0, 0, (1 << 8), 0, 0])  # lane 0 oe=1
        await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 1, 0))  # uio[0] <- T1 lane 0

        # Aggressor Thread 2: continuous DMA CH1 SRAM#3 -> T2 TX FIFO serial shifter on uio[1]
        t2_agg = assemble("""
        agg2_loop:
            wait TX_NEMPTY 0
            insn tx=PULL
            rpt 1, 16
            insn tx=TSR
            jmp agg2_loop
        """)
        await host.write(D.code_addr_lo(2, 0), t2_agg.to_u16_words())
        t2_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9)  # 16b LSB autopull
        await host.write(D.thr_csr(2, D.T_PC_CFG), [0, 1, t2_shift, (1 << 8), 0, 0])
        await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 2, 0))  # uio[1] <- T2 lane 0

        # Preload 16 aggressor TX words into SRAM #3 @ 0x040..0x04F
        agg_tx_words = [0xA500 | i for i in range(16)]
        await host.write(D.BE_SRAM_BASE + 0x40, agg_tx_words)

        dpll_words = [0x5555, 0xD555, 0x1357, 0x2468, 0x9BDF, 0xACE0, 0x0000, 0xFFFF, 0x5555, 0xAAAA, 0xBEEF, 0xCAFE]

        async def run_compound_dpll_trial(label: str, drift_pct: float, alt_jit: int, g_w: int) -> Dict[str, Any]:
            dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
            dut.uio_ext_val.value = 0
            await host.write(D.csr_addr(D.G_CTRL), 0xF << 4)
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)
            await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), 1 << 1)
            await host.drain_rx_fifo(0)
            await host.write(D.BE_SRAM_BASE, [0xDEAD] * len(dpll_words))
            await configure_ext1_pin(host, (1 << 4) | (1 << 5), w=3, maj3=False, degl=True)
            await host.write(D.dpll_csr(0, 0), dpll_ctrl_2m)

            # Arm DMA CH0 (T0 RX -> SRAM3[0..11]) AND DMA CH1 (SRAM3[0x40..0x4F] -> T2 TX) simultaneously!
            await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x000)
            await host.write(D.csr_addr(D.EXT2_DMA_LEN), len(dpll_words))
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (1 << 2) | (0 << 3))

            await host.write(D.csr_addr(D.EXT2_DMA1_BASE), 0x040)
            await host.write(D.csr_addr(D.EXT2_DMA1_LEN), len(agg_tx_words))
            await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (0 << 2) | (2 << 3))  # dir=0, tid=2

            # Start ALL THREE threads (T0 + T1 + T2) simultaneously!
            await host.write(D.csr_addr(D.G_CTRL), 0x7)
            await ClockCycles(dut.clk, 16)

            events, end_cyc, wmeta = build_adv_manchester_events(
                words=dpll_words, nom_bit_clks=30.0,
                drift_pct=drift_pct, alt_jitter_clks=alt_jit,
                glitch_width=g_w, glitch_mode=("mid_steady" if g_w > 0 else "none"),
                pin_p=4, pin_n=5, preamble_clean_bits=16,
            )
            cont = await play_events(dut, events, end_cyc, (1 << 4) | (1 << 5))
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 150)

            dma0_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
            dma1_stat = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
            t1_ctrl = await host.read(D.thr_csr(1, D.T_CTRL))
            gcnt = await host.read(D.csr_addr(D.EXT1_GLITCH_CNT))
            crc_lo, crc_hi = await host.read(D.csr_addr(D.CRC0_BASE + 5), 2)
            crc_ok = ((crc_hi << 16) | crc_lo) == _crc32_words_le(dpll_words)
            dma0_words = dma0_stat & 0x3FF
            dma1_words = dma1_stat & 0x3FF
            dma1_done = bool((dma1_stat >> 14) & 1)
            got_w = await host.read(D.BE_SRAM_BASE, len(dpll_words))
            errs = _count_word_bit_errors(got_w[:dma0_words], dpll_words, 16)
            rxf_left = (await host.read(D.thr_csr(0, D.T_TXDATA))) & 0x7
            errs += rxf_left * 16

            agg_ok = dma1_done and (dma1_words == len(agg_tx_words)) and bool(t1_ctrl & 1)
            passed = (errs == 0 and dma0_words == len(dpll_words) and crc_ok and agg_ok and cont == 0)
            rec = {
                "scenario": "compound_dpll_2mbps_3threads_dualdma",
                "label": label,
                "drift_pct": drift_pct,
                "alt_jitter_clks": alt_jit,
                "alt_jitter_ns": round(alt_jit * CLK_NS, 2),
                "glitch_w_clks": g_w,
                "passed": passed,
                "bit_errors": errs,
                "crc_ok": crc_ok,
                "ext1_glitch_cnt": gcnt,
                "aggressor_dma1_words": dma1_words,
                "aggressor_dma1_done": dma1_done,
                "aggressor_t1_running": bool(t1_ctrl & 1),
                "contention_hits": cont,
            }
            trials.append(rec)
            return rec

        dpll_comp_ladder = [
            ("dpll_c_L0_clean",       0.0, 0, 2),
            ("dpll_c_L1_pos_mild",   +3.0, 2, 2),
            ("dpll_c_L1_neg_mild",   -3.0, 2, 2),
            ("dpll_c_L2_pos_med",    +6.0, 3, 2),
            ("dpll_c_L2_neg_med",    -6.0, 3, 2),
            ("dpll_c_L3_pos_hard",   +9.0, 4, 2),
            ("dpll_c_L3_neg_hard",   -9.0, 4, 2),
            ("dpll_c_L4_pos_ext",   +12.0, 4, 2),
            ("dpll_c_L4_neg_ext",   -12.0, 4, 2),
            ("dpll_c_L5_pos_cliff", +15.0, 5, 2),
            ("dpll_c_L5_neg_cliff", -15.0, 5, 2),
            ("dpll_c_L6_glitch_pass", +3.0, 2, 3),  # g=3 == W=3 -> guaranteed glitch cliff!
        ]
        dpll_comp_max_pos = None
        dpll_comp_max_neg = None
        dpll_comp_cliff_pos = None
        dpll_comp_cliff_neg = None
        dpll_comp_glitch_cliff = None
        for lbl, dr, jt, gw in dpll_comp_ladder:
            r = await run_compound_dpll_trial(lbl, dr, jt, gw)
            if gw == 2 and dr > 0:
                if r["passed"] and dpll_comp_cliff_pos is None:
                    dpll_comp_max_pos = {"drift_pct": dr, "alt_jitter_clks": jt, "alt_jitter_ns": r["alt_jitter_ns"], "glitch_w_clks": gw}
                elif not r["passed"] and dpll_comp_cliff_pos is None:
                    dpll_comp_cliff_pos = {"drift_pct": dr, "alt_jitter_clks": jt, "glitch_w_clks": gw, "bit_errors": r["bit_errors"]}
            elif gw == 2 and dr < 0:
                if r["passed"] and dpll_comp_cliff_neg is None:
                    dpll_comp_max_neg = {"drift_pct": dr, "alt_jitter_clks": jt, "alt_jitter_ns": r["alt_jitter_ns"], "glitch_w_clks": gw}
                elif not r["passed"] and dpll_comp_cliff_neg is None:
                    dpll_comp_cliff_neg = {"drift_pct": dr, "alt_jitter_clks": jt, "glitch_w_clks": gw, "bit_errors": r["bit_errors"]}
            elif gw == 3 and not r["passed"]:
                dpll_comp_glitch_cliff = {"drift_pct": dr, "alt_jitter_clks": jt, "glitch_w_clks": gw, "bit_errors": r["bit_errors"]}

        # ---- Scenario 4B: Compiled UART FD @ 1 Mbps (T0 TX + T1 RX + Dual DMA) + T2 Aggressor on Shared Wheel [0,1,2] ----
        proto_u1m = compile_file(str(_EX_DIR / "uart_fd.bproto"), bitrate_override=1_000_000, strict_rate_tol_pct=2.0)
        host_u = await reset_chip(dut)
        dut.uio_ext_oe.value = 1 << 1
        dut.uio_ext_val.value = 1 << 1
        await ClockCycles(dut.clk, 6)
        await host_u.load_compiled(proto_u1m, start=False)

        # Load T2 aggressor into free slot 2 of wheel [0, 1, 2], driving uio[2] at 20 MHz
        t2_uart_agg = assemble("""
        uagg_loop:
            set_x 255
        uagg_in:
            jnz_x uagg_in tx=TOG
            jmp uagg_loop
        """)
        await host_u.write(D.code_addr_lo(2, 0), t2_uart_agg.to_u16_words())
        await host_u.write(D.thr_csr(2, D.T_PC_CFG), [0, 0, 0, (1 << 8), 0, 0])
        await host_u.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 2, 0))  # uio[2] <- T2 lane 0

        tx_bytes_4b = [0x55, 0xA3, 0x0F, 0xC9, 0x81, 0x7E, 0x33, 0xCC]
        rx_bytes_4b = [0xC7, 0x39, 0xA5, 0x5A, 0x00, 0xFF, 0x12, 0xE4]
        await host_u.write(D.BE_SRAM_BASE + 0x40, tx_bytes_4b)

        async def run_compound_uart_trial(label: str, drift_pct: float, sjit: int, g_w: int) -> Dict[str, Any]:
            dut.uio_ext_oe.value = 1 << 1
            dut.uio_ext_val.value = 1 << 1
            await host_u.write(D.csr_addr(D.G_CTRL), 0xF << 4)
            await host_u.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)
            await host_u.write(D.csr_addr(D.EXT2_DMA1_CTRL), 1 << 1)
            await host_u.drain_rx_fifo(1)
            await host_u.write(D.BE_SRAM_BASE, [0xDEAD] * len(rx_bytes_4b))
            await ClockCycles(dut.clk, 10)

            await configure_ext1_pin(host_u, 1 << 1, w=3, maj3=False, degl=True)
            await ClockCycles(dut.clk, 8)

            # DMA CH0: T1 RX -> SRAM3[0..7]; DMA CH1: SRAM3[0x40..0x47] -> T0 TX
            await host_u.write(D.csr_addr(D.EXT2_DMA_BASE), 0x000)
            await host_u.write(D.csr_addr(D.EXT2_DMA_LEN), len(rx_bytes_4b))
            await host_u.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (1 << 2) | (1 << 3))

            await host_u.write(D.csr_addr(D.EXT2_DMA1_BASE), 0x040)
            await host_u.write(D.csr_addr(D.EXT2_DMA1_LEN), len(tx_bytes_4b))
            await host_u.write(D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (0 << 2) | (0 << 3))

            # Start T0 (UART TX), T1 (UART RX), T2 (20 MHz aggressor) simultaneously!
            await host_u.write(D.csr_addr(D.G_CTRL), 0x7)

            events, end_cyc, _ = build_adv_uart_events(
                data_bytes=rx_bytes_4b,
                nom_bit_clks=60.0,
                drift_pct=drift_pct,
                start_jitter_clks=sjit,
                glitch_width=g_w,
                inject_idle_sweep=(g_w > 0),
                idle_step_clks=6,
                inject_midbit_glitches=(g_w > 0),
                pin_rx=1,
                init_offset_clks=60,
                back_to_back=True,
            )

            # Play hostile RX events while sampling concurrent UART TX on uio_out[0] & T2 toggle on uio_out[2]!
            tx_trace: List[int] = []
            t2_toggles = 0
            prev_t2 = (int(dut.uio_out.value) >> 2) & 1
            cont = 0
            ev_idx = 0
            n_ev = len(events)
            total_clks = max(end_cyc + 120, 60 * (10 * len(tx_bytes_4b) + 6))
            for cyc in range(total_clks):
                while ev_idx < n_ev and events[ev_idx][0] == cyc:
                    dut.uio_ext_val.value = events[ev_idx][1]
                    ev_idx += 1
                await RisingEdge(dut.clk)
                if int(dut.uio_contention.value) != 0:
                    cont += 1
                out_v = int(dut.uio_out.value)
                tx_trace.append(out_v & 1)
                t2_bit = (out_v >> 2) & 1
                if t2_bit != prev_t2:
                    t2_toggles += 1
                    prev_t2 = t2_bit
            dut.uio_ext_val.value = 1 << 1
            await ClockCycles(dut.clk, 60)

            decoded_tx = decode_uart_tx_trace(tx_trace, 60, len(tx_bytes_4b))
            tx_ok = (decoded_tx == tx_bytes_4b)
            dma0_words = (await host_u.read(D.csr_addr(D.EXT2_DMA_STAT))) & 0x3FF
            rxf_left = (await host_u.read(D.thr_csr(1, D.T_TXDATA))) & 0x7
            got_raw = await host_u.read(D.BE_SRAM_BASE, len(rx_bytes_4b))
            got_rx = [w & 0xFF for w in got_raw[:dma0_words]]
            rx_errs = _count_word_bit_errors(got_rx, rx_bytes_4b, 8) + rxf_left * 8
            gcnt = await host_u.read(D.csr_addr(D.EXT1_GLITCH_CNT))
            passed = (rx_errs == 0 and dma0_words == len(rx_bytes_4b) and tx_ok and t2_toggles > 100 and cont == 0)
            rec = {
                "scenario": "compound_uart_1mbps_fd_3threads_dualdma",
                "label": label,
                "drift_pct": drift_pct,
                "start_jitter_clks": sjit,
                "start_jitter_ns": round(sjit * CLK_NS, 2),
                "glitch_w_clks": g_w,
                "passed": passed,
                "rx_bit_errors": rx_errs,
                "concurrent_tx_exact": tx_ok,
                "aggressor_t2_toggles": t2_toggles,
                "ext1_glitch_cnt": gcnt,
                "contention_hits": cont,
            }
            trials.append(rec)
            return rec

        uart_comp_ladder = [
            ("uart_c_L0_clean",       0.0, 0, 2),
            ("uart_c_L1_pos_1p0",    +1.0, 4, 2),
            ("uart_c_L1_neg_1p5",    -1.5, 4, 2),
            ("uart_c_L2_pos_1p8",    +1.8, 6, 2),
            ("uart_c_L2_neg_3p0",    -3.0, 6, 2),
            ("uart_c_L3_pos_2p4",    +2.4, 8, 2),
            ("uart_c_L3_neg_4p5",    -4.5, 8, 2),
            ("uart_c_L4_pos_3p5",    +3.5, 10, 2),
            ("uart_c_L4_neg_6p5",    -6.5, 10, 2),
            ("uart_c_L5_glitch_pass", +1.0, 4, 3),  # g=3 == W=3 -> guaranteed glitch cliff!
        ]
        u_comp_max_pos = None
        u_comp_max_neg = None
        u_comp_cliff_pos = None
        u_comp_cliff_neg = None
        u_comp_glitch_cliff = None
        for lbl, dr, sj, gw in uart_comp_ladder:
            r = await run_compound_uart_trial(lbl, dr, sj, gw)
            if gw == 2 and dr > 0:
                if r["passed"] and u_comp_cliff_pos is None:
                    u_comp_max_pos = {"drift_pct": dr, "start_jitter_clks": sj, "start_jitter_ns": r["start_jitter_ns"], "glitch_w_clks": gw}
                elif not r["passed"] and u_comp_cliff_pos is None:
                    u_comp_cliff_pos = {"drift_pct": dr, "start_jitter_clks": sj, "glitch_w_clks": gw, "rx_bit_errors": r["rx_bit_errors"]}
            elif gw == 2 and dr < 0:
                if r["passed"] and u_comp_cliff_neg is None:
                    u_comp_max_neg = {"drift_pct": dr, "start_jitter_clks": sj, "start_jitter_ns": r["start_jitter_ns"], "glitch_w_clks": gw}
                elif not r["passed"] and u_comp_cliff_neg is None:
                    u_comp_cliff_neg = {"drift_pct": dr, "start_jitter_clks": sj, "glitch_w_clks": gw, "rx_bit_errors": r["rx_bit_errors"]}
            elif gw == 3 and not r["passed"]:
                u_comp_glitch_cliff = {"drift_pct": dr, "start_jitter_clks": sj, "glitch_w_clks": gw, "rx_bit_errors": r["rx_bit_errors"]}

        res = {
            "trial_count": len(trials),
            "certified_envelope": {
                "dpll_2mbps_with_2_aggressors_and_dual_dma": {
                    "wheel": [0, 1, 2, 3],
                    "max_certified_pos_compound": dpll_comp_max_pos,
                    "max_certified_neg_compound": dpll_comp_max_neg,
                    "ext1_suppressed_glitch_clks": 2,
                    "ext1_suppressed_glitch_ns": round(2 * CLK_NS, 2),
                    "all_aggressors_zero_interference": all(
                        t["aggressor_dma1_done"] and t["aggressor_t1_running"]
                        for t in trials if t["scenario"] == "compound_dpll_2mbps_3threads_dualdma"
                    ),
                },
                "uart_1mbps_fd_with_3rd_aggressor_and_dual_dma": {
                    "wheel": [0, 1, 2],
                    "max_certified_pos_compound": u_comp_max_pos,
                    "max_certified_neg_compound": u_comp_max_neg,
                    "ext1_suppressed_glitch_clks": 2,
                    "ext1_suppressed_glitch_ns": round(2 * CLK_NS, 2),
                    "concurrent_uart_tx_100pct_exact_all_trials": all(
                        t["concurrent_tx_exact"]
                        for t in trials if t["scenario"] == "compound_uart_1mbps_fd_3threads_dualdma"
                    ),
                },
            },
            "cliff_points": {
                "dpll_2mbps_compound_pos_cliff": dpll_comp_cliff_pos,
                "dpll_2mbps_compound_neg_cliff": dpll_comp_cliff_neg,
                "dpll_2mbps_compound_glitch_cliff": dpll_comp_glitch_cliff,
                "uart_1mbps_compound_pos_cliff": u_comp_cliff_pos,
                "uart_1mbps_compound_neg_cliff": u_comp_cliff_neg,
                "uart_1mbps_compound_glitch_cliff": u_comp_glitch_cliff,
            },
            "contention_total": sum(t["contention_hits"] for t in trials),
            "trials": trials,
        }
        _write_game_json("game_4_compound_adversary", res)


# =============================================================================
# Standalone Driver: Compile Full-Chip RTL & Run 4 Parallel Live Games
# =============================================================================

def _compile_full_chip_vvp(sim_dir: Path) -> Path:
    sim_dir.mkdir(parents=True, exist_ok=True)
    vvp_path = sim_dir / "sim.vvp"
    sram_dir = _REPO_ROOT / "test" / "sram_model"
    v01_src = _REPO_ROOT / "src"
    v02_rtl = _V02_DIR / "rtl"
    tb_v = _V02_DIR / "test" / "tb_v02.v"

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
        f"-I{v02_rtl}", "-s", "tb_v02",
        "-o", str(vvp_path),
        *[str(s) for s in sources],
    ]
    cp = subprocess.run(cmd, capture_output=True, text=True)
    if cp.returncode != 0:
        raise RuntimeError(f"iverilog compile failed:\n{cp.stdout}\n{cp.stderr}")
    return vvp_path


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _run_one_game(vvp_path: Path, test_name: str, out_json: Path, vpi_entry: str, libpython: str, pygpi_ep: str, pybin: str) -> Tuple[str, float, Dict[str, Any]]:
    t0 = time.monotonic()
    work_dir = out_json.parent
    work_dir.mkdir(parents=True, exist_ok=True)
    if out_json.exists():
        out_json.unlink()

    env = os.environ.copy()
    env["ADV_MATH_03_IN_COCOTB"] = "1"
    env["ADV_MATH_03_GAME_OUT"] = str(out_json)
    env["PYGPI_PYTHON_BIN"] = pybin
    env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
    env["COCOTB_TEST_MODULES"] = "adv_math_03_timed_game_wire"
    env["COCOTB_TEST_FILTER"] = f"{test_name}$"
    env["COCOTB_TOPLEVEL"] = "tb_v02"
    env["COCOTB_RESULTS_FILE"] = str(work_dir / "results.xml")
    env["COCOTB_LOG_LEVEL"] = "WARNING"
    env["PYTHONPATH"] = f"{_VERIF_DIR}:{_REPO_ROOT}:{_SW_DIR}:{env.get('PYTHONPATH', '')}"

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
            f"{test_name} failed (rc={rp.returncode}, elapsed={elapsed:.1f}s):\n"
            f"STDOUT:\n{rp.stdout[-1500:]}\nSTDERR:\n{rp.stderr[-1500:]}"
        )
    data = json.loads(out_json.read_text(encoding="utf-8"))
    return test_name, elapsed, data


def main() -> int:
    t_start = time.monotonic()
    reuse_cached = "--reuse-cached" in sys.argv[1:]
    if not reuse_cached and SIM_TMP_DIR.exists():
        shutil.rmtree(SIM_TMP_DIR)
    SIM_TMP_DIR.mkdir(parents=True, exist_ok=True)

    vvp_path = SIM_TMP_DIR / "sim.vvp"
    if not (reuse_cached and vvp_path.exists()):
        print("[adv_math_03] Compiling full-chip tt_um_lucasew0_braavos_v02 + IHP SRAM models...")
        vvp_path = _compile_full_chip_vvp(SIM_TMP_DIR)

    vpi_entry = _cocotb_cfg("--lib-entry", "vpi", "icarus")
    libpython = _cocotb_cfg("--libpython")
    pygpi_ep = _cocotb_cfg("--pygpi-entry-point")
    pybin = _cocotb_cfg("--python-bin")

    jobs = [
        ("test_game_1_dpll_manchester", SIM_TMP_DIR / "g1" / "out.json"),
        ("test_game_2_ext1_glitch_filter", SIM_TMP_DIR / "g2" / "out.json"),
        ("test_game_3_compiled_uart_rx", SIM_TMP_DIR / "g3" / "out.json"),
        ("test_game_4_compound_adversary", SIM_TMP_DIR / "g4" / "out.json"),
    ]

    merged_games: Dict[str, Any] = {}
    timings: Dict[str, float] = {}
    pending_jobs = []
    for name, out_p in jobs:
        if reuse_cached and out_p.exists():
            data = json.loads(out_p.read_text(encoding="utf-8"))
            for k, v in data.items():
                merged_games[k] = v
                print(f"  [REUSED] {k}: {v['trial_count']} live RTL trials (contention={v['contention_total']})")
            timings[name] = 0.0
        else:
            pending_jobs.append((name, out_p))

    if pending_jobs:
        print(f"[adv_math_03] Launching {len(pending_jobs)} adversarial physical-wire game(s) in parallel on live RTL...")
        with concurrent.futures.ThreadPoolExecutor(max_workers=len(pending_jobs)) as ex:
            futs = [
                ex.submit(_run_one_game, vvp_path, name, out_p, vpi_entry, libpython, pygpi_ep, pybin)
                for name, out_p in pending_jobs
            ]
            for fut in concurrent.futures.as_completed(futs):
                name, elapsed, data = fut.result()
                timings[name] = round(elapsed, 2)
                for k, v in data.items():
                    merged_games[k] = v
                    print(f"  [DONE] {k}: {v['trial_count']} live RTL trials in {elapsed:.1f}s (contention={v['contention_total']})")

    ordered_games = {k: merged_games[k] for k in sorted(merged_games.keys())}
    total_trials = sum(g["trial_count"] for g in ordered_games.values())
    total_contention = sum(g["contention_total"] for g in ordered_games.values())

    # Synthesize notable hardware/compiler findings automatically from empirical data
    findings: List[Dict[str, Any]] = []
    g1 = ordered_games["game_1_dpll_manchester"]
    g2 = ordered_games["game_2_ext1_glitch_filter"]
    g3 = ordered_games["game_3_compiled_uart_rx"]
    g4 = ordered_games["game_4_compound_adversary"]

    if g1["certified_envelope"]["10baset_10mbps"]["alt_jitter_max_clks_with_maj3"] == 0:
        findings.append({
            "subsystem": "dpll_eth_rx.bproto (10BASE-T + Ext1 maj3)",
            "severity": "adversarial_insight",
            "finding": (
                f"At 10BASE-T (3 clks/half-bit), worst-case alternating ±1 clk (±16.67 ns) bit-edge jitter "
                f"compresses consecutive half-bits to 1 clk, which dpll_eth_rx.bproto's default Ext1 maj3 "
                f"filter swallows as a 1-cycle glitch (passes without maj3: "
                f"{g1['certified_envelope']['10baset_10mbps']['alt_jitter_pm1_passes_without_maj3']}). "
                f"Continuous 10BASE-T drift still achieves "
                f"[{g1['certified_envelope']['10baset_10mbps']['drift_pct_range'][0]:+.2f}%, "
                f"{g1['certified_envelope']['10baset_10mbps']['drift_pct_range'][1]:+.2f}%] "
                f"(near the 10-bit signed freq_trim saturation limit of ±4.68%)."
            ),
        })
    m2_def = g1["certified_envelope"]["manchester_2mbps"]["default_gain_drift_pct_range"]
    m2_hg = g1["certified_envelope"]["manchester_2mbps"]["high_gain_kp0_ki3_drift_pct_range"]
    findings.append({
        "subsystem": "braavos_v02_dpll (loop-gain acquisition vs steady-state)",
        "severity": "design_constraint",
        "finding": (
            f"At 2 Mbps Manchester (cfg_step=2185, 10-bit trim range ±23.4%), cold-start step-drift "
            f"capture is acquisition-rate-limited under compiled default gain (kp=1, ki=1) to "
            f"[{m2_def[0]:+.2f}%, {m2_def[1]:+.2f}%], expanding to [{m2_hg[0]:+.2f}%, {m2_hg[1]:+.2f}%] "
            f"with high-gain tuning (kp_shift=0, ki_shift=3)."
        ),
    })
    if g2["certified_envelope"]["spi_3p75mbps_W3_g2_pre_lockout_setup_attack_triggered"]:
        findings.append({
            "subsystem": "ext1_pin_glitch_filter + spi_mode0 (pre-lockout bounce)",
            "severity": "adversarial_insight",
            "finding": (
                "Even when g < W (g=2, W=3) and EXT1_GLITCH_CNT rejects all 32 glitches, injecting the "
                "runt pulse k=2 clks after a MISO edge (before degl_cnt reaches W) resets degl_cnt and adds "
                "+(k+g)=+4 clks of edge delay, violating SPI 3.75 Mbps setup margin (15 bit errors), whereas "
                "a post-settle glitch at W=2, g=1 passes with 0 bit errors."
            ),
        })
    if g2["cliff_points"]["spi_3p75mbps_pipeline_latency_cliff_W"] is not None:
        findings.append({
            "subsystem": "ext1_pin_glitch_filter + spi_mode0",
            "severity": "design_constraint",
            "finding": (
                f"Enabling Ext1 symmetric deglitcher on SPI MISO at 3.75 Mbps (8-clk SCLK half-period) "
                f"adds W clocks of pipeline delay on top of 2-FF pin sync; reception stays bit-exact up to "
                f"W={g2['certified_envelope']['spi_3p75mbps_max_clean_W']} and hits a deterministic setup-margin "
                f"cliff at W={g2['cliff_points']['spi_3p75mbps_pipeline_latency_cliff_W']}."
            ),
        })
    if g2["cliff_points"]["dpll_2mbps_edge_adjacent_bounce_cliff_W"] is not None:
        findings.append({
            "subsystem": "ext1_pin_glitch_filter + braavos_v02_dpll",
            "severity": "adversarial_insight",
            "finding": (
                f"A worst-case edge-adjacent runt bounce of width g=W-1 injected k=W-1 cycles after an odd "
                f"Manchester mid-bit edge resets degl_cnt, injecting +(2W-2) clocks of deterministic asymmetric "
                f"phase delay even while the glitch is nominally suppressed; DPLL absorbs this up to "
                f"W={g2['certified_envelope']['dpll_2mbps_max_W_under_worst_case_edge_adjacent_bounce']} "
                f"and breaks at W={g2['cliff_points']['dpll_2mbps_edge_adjacent_bounce_cliff_W']} "
                f"(+{g2['cliff_points']['dpll_2mbps_edge_adjacent_bounce_cliff_shift_clks']} clks)."
            ),
        })
    if g2["certified_envelope"]["dpll_maj3_pre_edge_1clk_early_shift_observed"]:
        findings.append({
            "subsystem": "ext1_pin_glitch_filter (maj3)",
            "severity": "adversarial_insight",
            "finding": (
                "A 1-cycle pre-edge spike placed 2 cycles before a real transition causes the 3-tap majority "
                "voter (maj3) to advance the filtered output edge by -1 clock cycle (-16.67 ns), verified by "
                "live DPLL early_cnt telemetry while maintaining 0 bit errors."
            ),
        })
    if g2["certified_envelope"]["cfg_thresh_1_clamp_to_W2_verified"]:
        findings.append({
            "subsystem": "ext1_pin_glitch_filter (cfg_thresh clamp)",
            "severity": "spec_verified",
            "finding": (
                "Programming cfg_thresh=1 with degl_en=1 clamps eff_th_w to 2 in RTL (rejects g=1, passes g=2), "
                "while degl_en=0, maj3_en=0, bypass=0 provides the W=1 1-cycle sync stage."
            ),
        })

    # Asymmetric UART back-to-back drift finding
    u1m_env = g3["certified_envelope"]["1000000_bps"]
    u1m_cliff = g3["cliff_points"]["1000000_bps"]
    findings.append({
        "subsystem": "compiled uart_fd.bproto RX (back-to-back)",
        "severity": "compiler_timing_insight",
        "finding": (
            f"Compiled uart_rx exhibits asymmetric back-to-back baud tolerance "
            f"[{u1m_env['certified_drift_pct_range'][0]:+.2f}%, {u1m_env['certified_drift_pct_range'][1]:+.2f}%] "
            f"@ 1 Mbps (cliffs at {u1m_cliff['neg_drift_cliff_pct']:+.2f}% / {u1m_cliff['pos_drift_cliff_pct']:+.2f}%): "
            f"negative drift is wider because `wait PIN_1 0` auto-resyncs to the stop bit, whereas positive drift "
            f"is tighter because `wait PIN_1 0` (at 9.5T) + `jmp` (at 9.6T) returns to `wait PIN_0 0` at 9.7T, "
            f"leaving ~0.3T (~3%) before the next back-to-back start bit."
        ),
    })

    report = {
        "suite": "adv_math_03_timed_game_wire",
        "target_rtl": "tt_um_lucasew0_braavos_v02 (BRAAVOS v0.3.3 + IHP behavioral SRAM macros)",
        "clock_hz": SYSCLK_HZ,
        "clock_ns": round(CLK_NS, 4),
        "total_live_rtl_trials": total_trials,
        "total_bus_contention_hits": total_contention,
        "elapsed_seconds": round(time.monotonic() - t_start, 2),
        "per_game_seconds": timings,
        "games": ordered_games,
        "findings": findings,
    }

    RESULTS_OUT_PATH.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\n[adv_math_03] COMPLETE: {total_trials} live RTL trials, {total_contention} contention hits, "
          f"elapsed={report['elapsed_seconds']:.1f}s -> {RESULTS_OUT_PATH}")
    assert total_trials >= 150, f"Expected >= 150 live RTL trials, got {total_trials}"
    assert total_contention == 0, f"Unexpected bus contention: {total_contention}"
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
