"""Live RTL Cocotb Verification Suite for Wave 6A Blinded 7D Protocol Space Benchmark.

Executes all compiled synthetic protocols (60 blinded interior protocols + 5 concurrent
multi-protocol pairs) inside a single compiled `iverilog` + `cocotb` simulation of
`tt_um_lucasew0_braavos_v02` + real IHP behavioral SRAM macros, using independent
wire-level peer simulators and passive pin-level waveform decoders.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import sys
import traceback
from typing import Any, Dict, List, Optional, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
for _p in (str(_THIS_DIR), str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler.backend import CompiledProtocol  # noqa: E402
from proto_space_bench import (  # noqa: E402
    bit_stuff,
    bit_unstuff,
    bits_to_word,
    compute_crc_bits,
    nrzi_decode,
    nrzi_encode,
    word_to_bits,
)

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


# =============================================================================
# Fast Host SPI Master & Shared External Pin Bus Controller
# =============================================================================
class FastHost:
    """Bit-banged Host SPI Master matching `src/braavos_host_spi.v` (half=2 clks)."""

    def __init__(self, dut, half: int = 2):
        self.dut = dut
        self.half = half
        self.ui = 1 << CSN
        self.cycle_counter = 0
        self.last_commit_cycle = 0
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
        self.cycle_counter += h
        for byte in data:
            rx = 0
            for i in range(7, -1, -1):
                self._set(MOSI, (byte >> i) & 1)
                await ClockCycles(clk, h)
                self.cycle_counter += h
                rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                self._set(SCK, 1)
                await ClockCycles(clk, h)
                self.cycle_counter += h
                self.last_commit_cycle = self.cycle_counter
                self._set(SCK, 0)
            out.append(rx)
        await ClockCycles(clk, h)
        self.cycle_counter += h
        self._set(CSN, 1)
        await ClockCycles(clk, h)
        self.cycle_counter += h
        return out

    async def write(self, addr: int, words) -> None:
        await self.xfer(L.encode_write_frame(addr, words), half=self.half)

    async def read(self, addr: int, n: int = 1):
        rx = await self.xfer(L.encode_read_frame(addr, n), half=max(4, self.half))
        words = L.decode_read_frame(rx, n)
        return words[0] if n == 1 else words

    async def load_compiled(self, proto: CompiledProtocol, start: bool = False) -> None:
        """Load a CompiledProtocol into BRAAVOS v0.2 in glitch-free order."""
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

        if start:
            await self.write(D.csr_addr(D.G_CTRL), proto.thread_mask)


class ExtBusController:
    """Thread-safe controller for `tb_v02` external pin signals (supports concurrent pairs)."""

    def __init__(self, dut):
        self.dut = dut
        self.ext_low = 0
        self.ext_oe = 0
        self.ext_val = 0
        self._apply()

    def _apply(self) -> None:
        self.dut.uio_ext_low.value = self.ext_low
        self.dut.uio_ext_oe.value = self.ext_oe
        self.dut.uio_ext_val.value = self.ext_val

    def set_pull_low(self, pin: int, pull_low: bool) -> None:
        if pull_low:
            self.ext_low |= 1 << pin
        else:
            self.ext_low &= ~(1 << pin)
        self._apply()

    def set_drive(self, pin: int, oe: int, val: int) -> None:
        if oe:
            self.ext_oe |= 1 << pin
            if val:
                self.ext_val |= 1 << pin
            else:
                self.ext_val &= ~(1 << pin)
        else:
            self.ext_oe &= ~(1 << pin)
            self.ext_val &= ~(1 << pin)
        self._apply()

    def release_bank(self, pin_offset: int, width: int = 4) -> None:
        mask = ((1 << width) - 1) << pin_offset
        self.ext_low &= ~mask
        self.ext_oe &= ~mask
        self.ext_val &= ~mask
        self._apply()


async def reset_dut(dut) -> Tuple[FastHost, ExtBusController]:
    dut.ena.value = 1
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.uio_ext_oe.value = 0
    dut.uio_ext_val.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 6)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 3)
    return FastHost(dut, half=2), ExtBusController(dut)


def _wire_level(oe: int, out: int, pin: int) -> int:
    """Effective single-pin chip wire level with external pull-up when Hi-Z."""
    return ((out >> pin) & 1) if ((oe >> pin) & 1) else 1


def _has_hw_crc_dict(spec: Dict[str, Any]) -> bool:
    if spec["line_coding"] == "nrzi" and spec["framing"]["bit_stuff_k"] is not None:
        return False
    fc = spec["frame_check"]
    if fc in ("crc5", "crc8", "crc16", "crc_rand"):
        return True
    if fc in ("parity_even", "parity_odd"):
        return True
    return False


def _expected_crc(spec: Dict[str, Any], words: List[int]) -> int:
    W = spec["word_width"]
    order = spec["bit_order"]
    bits: List[int] = []
    for w in words:
        bits.extend(word_to_bits(w, W, order))
    return compute_crc_bits(
        bits,
        spec["crc_width"],
        spec["crc_poly"],
        spec["crc_init"],
        spec["crc_reflect"],
    )


def _prepare_nrzi_tx_words(spec: Dict[str, Any]) -> Tuple[List[int], List[int]]:
    """Return `(fifo_words, wire_bits)` for NRZI (pre-stuffed if bit_stuff_k is set)."""
    W = spec["word_width"]
    order = spec["bit_order"]
    raw_bits: List[int] = []
    for w in spec["payload_tx"]:
        raw_bits.extend(word_to_bits(w, W, order))
    k = spec["framing"]["bit_stuff_k"]
    if k is None:
        return list(spec["payload_tx"]), raw_bits
    stuffed = bit_stuff(raw_bits, k)
    rem = (-len(stuffed)) % W
    # Pad trailing unused bits with alternating 0,1,0,1... (cannot violate run limit k>=4)
    padded = list(stuffed) + [i & 1 for i in range(rem)]
    fifo_words = [bits_to_word(padded[i : i + W], order) for i in range(0, len(padded), W)]
    return fifo_words, stuffed


async def _read_crc_reg(host: FastHost, crc_idx: int, width: int) -> int:
    base = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
    lo, hi = await host.read(D.csr_addr(base + 5), 2)
    mask = 0xFFFFFFFF if width == 32 else ((1 << width) - 1)
    return ((hi << 16) | lo) & mask


# =============================================================================
# Independent Wire-Level Protocol Peer & Verifier Coroutines
# =============================================================================
async def preload_tx_fifos(
    host: FastHost,
    spec: Dict[str, Any],
    tids: List[int],
) -> None:
    """Push protocol TX words into the TX thread's hardware FIFO before G_CTRL start."""
    tx_tid = tids[0]
    if spec["line_coding"] == "nrzi":
        fifo_words, _ = _prepare_nrzi_tx_words(spec)
    else:
        fifo_words = list(spec["payload_tx"])
    for w in fifo_words:
        await host.write(D.thr_csr(tx_tid, D.T_TXDATA), w & 0xFFFF)


async def run_protocol_peer(
    dut,
    bus: ExtBusController,
    spec: Dict[str, Any],
    proto: CompiledProtocol,
    tids: List[int],
    step_clks_map: Dict[str, int],
    timing_cycles: List[int],
) -> Dict[str, Any]:
    """Run the wire-level peer simulator & pin capture for one protocol on live RTL.

    Returns a dictionary of captured wire waveforms, decoded TX payloads, and
    electrical safety metrics (`od_violations`, `contention_cycles`, etc.).
    """
    lc = spec["line_coding"]
    bus_mode = spec["bus_mode"]
    W = spec["word_width"]
    order = spec["bit_order"]
    p = spec["pin_offset"]
    fr = spec["framing"]
    pre = fr["preamble_bits"]
    sync = fr["sync_pattern"]
    pol = fr["idle_polarity"]
    drift_pct = fr["clock_offset_pct"]
    tx_words = list(spec["payload_tx"])
    rx_words = list(spec["payload_rx"])
    n_words = len(tx_words)
    tx_tid = tids[0]

    od_violations = 0
    contention_cycles = 0

    # -------------------------------------------------------------------------
    # 1. NRZ Asynchronous
    # -------------------------------------------------------------------------
    if lc == "nrz_async":
        clks_per_bit = timing_cycles[0] if timing_cycles else max(8, int(round(60e6 / spec["bitrate_bps"])))
        drift_scale = 1.0 + drift_pct / 100.0

        def decode_async_frames(samples: List[int], widths: List[int]) -> List[List[int]]:
            frames: List[List[int]] = []
            idx = 0
            n = len(samples)
            for fw in widths:
                while idx < n and samples[idx] == 1:
                    idx += 1
                if idx >= n:
                    raise AssertionError(f"Async TX trace ended before frame {len(frames)}")
                s_mid = idx + clks_per_bit // 2
                assert s_mid < n and samples[s_mid] == 0, f"Async start glitch at clk {idx}"
                bits: List[int] = []
                for b in range(fw):
                    mid = idx + int((1.5 + b) * clks_per_bit)
                    assert mid < n, f"Async TX truncated at frame {len(frames)} bit {b}"
                    bits.append(samples[mid] & 1)
                stop_mid = idx + int((1.5 + fw) * clks_per_bit)
                assert stop_mid < n and samples[stop_mid] == 1, f"Async stop error at frame {len(frames)}"
                frames.append(bits)
                idx += int((fw + 2) * clks_per_bit) - clks_per_bit // 4
            return frames

        if bus_mode in ("push_pull", "open_drain"):
            tx_pin = p + 0
            rx_pin = p + 1
            tx_trace: List[int] = []
            rx_done = [False]

            async def drive_async_rx():
                await ClockCycles(dut.clk, clks_per_bit)
                for w in rx_words:
                    bits = [0] + word_to_bits(w, W, order) + [1]
                    prev_edge = 0
                    for k, bit in enumerate(bits):
                        bus.set_pull_low(rx_pin, bit == 0)
                        next_edge = int(round((k + 1) * clks_per_bit * drift_scale))
                        await ClockCycles(dut.clk, max(1, next_edge - prev_edge))
                        prev_edge = next_edge
                bus.set_pull_low(rx_pin, False)
                await ClockCycles(dut.clk, clks_per_bit * 2)
                rx_done[0] = True

            rx_drv_task = cocotb.start_soon(drive_async_rx())
            total_tx_bits = (pre + 2 if pre > 0 else 0) + n_words * (W + 2)
            total_rx_bits = n_words * (W + 2)
            max_clks = int(clks_per_bit * (max(total_tx_bits, total_rx_bits) + 8) * 1.05) + 40
            try:
                for _ in range(max_clks):
                    await RisingEdge(dut.clk)
                    oe = int(dut.uio_oe.value)
                    out = int(dut.uio_out.value)
                    if bus_mode == "open_drain" and (((oe >> tx_pin) & 1) and ((out >> tx_pin) & 1)):
                        od_violations += 1
                    tx_trace.append(_wire_level(oe, out, tx_pin))
                    if rx_done[0] and len(tx_trace) > clks_per_bit * (total_tx_bits + 4):
                        break
            finally:
                if not rx_drv_task.done():
                    rx_drv_task.cancel()

            frame_widths = ([pre] if pre > 0 else []) + [W] * n_words
            frames = decode_async_frames(tx_trace, frame_widths)
            if pre > 0:
                got_pre = frames[0]
                exp_pre = [(sync >> bi) & 1 for bi in range(pre)]
                assert got_pre == exp_pre, f"Async preamble mismatch: {got_pre} != {exp_pre}"
                data_frames = frames[1:]
            else:
                data_frames = frames
            decoded_tx = [bits_to_word(fb, order) for fb in data_frames]
            assert decoded_tx == tx_words, f"Async TX mismatch: {decoded_tx} != {tx_words}"
            assert od_violations == 0, f"Open-drain violation count: {od_violations}"
            return {
                "decoded_tx": decoded_tx,
                "od_violations": od_violations,
                "contention_cycles": 0,
                "peer_clock_offset_pct": drift_pct,
                "clks_per_bit": clks_per_bit,
            }
        else:
            # half_duplex async NRZ on shared pin p+0
            io_pin = p + 0
            tx_trace = []
            total_tx_bits = (pre + 2 if pre > 0 else 0) + n_words * (W + 2)
            # Phase 1: capture chip TX while oe==1 until chip releases bus (oe==0)
            seen_oe = False
            max_tx_clks = clks_per_bit * (total_tx_bits + 12) + 200
            for _ in range(max_tx_clks):
                await RisingEdge(dut.clk)
                oe = int(dut.uio_oe.value)
                out = int(dut.uio_out.value)
                if (int(dut.uio_contention.value) >> io_pin) & 1:
                    contention_cycles += 1
                oe_bit = (oe >> io_pin) & 1
                if oe_bit:
                    seen_oe = True
                    tx_trace.append((out >> io_pin) & 1)
                elif seen_oe:
                    break
            assert seen_oe, "Half-duplex async TX never enabled OE"
            # Add trailing idle 1s for final stop bit decoding
            tx_trace.extend([1] * (clks_per_bit * 2))

            # Phase 2: peer turnaround wait, then drive RX response frames with realistic clock drift
            for _ in range(clks_per_bit * 2):
                await RisingEdge(dut.clk)
                if (int(dut.uio_contention.value) >> io_pin) & 1:
                    contention_cycles += 1
            for w in rx_words:
                bits = [0] + word_to_bits(w, W, order) + [1]
                prev_edge = 0
                for k, bit in enumerate(bits):
                    bus.set_drive(io_pin, 1, bit)
                    next_edge = int(round((k + 1) * clks_per_bit * drift_scale))
                    for _ in range(max(1, next_edge - prev_edge)):
                        await RisingEdge(dut.clk)
                        if (int(dut.uio_contention.value) >> io_pin) & 1:
                            contention_cycles += 1
                    prev_edge = next_edge
            bus.set_drive(io_pin, 0, 0)
            await ClockCycles(dut.clk, clks_per_bit * 3)

            frame_widths = ([pre] if pre > 0 else []) + [W] * n_words
            frames = decode_async_frames(tx_trace, frame_widths)
            if pre > 0:
                got_pre = frames[0]
                exp_pre = [(sync >> bi) & 1 for bi in range(pre)]
                assert got_pre == exp_pre, f"HD async preamble mismatch: {got_pre} != {exp_pre}"
                data_frames = frames[1:]
            else:
                data_frames = frames
            decoded_tx = [bits_to_word(fb, order) for fb in data_frames]
            assert decoded_tx == tx_words, f"HD async TX mismatch: {decoded_tx} != {tx_words}"
            assert contention_cycles == 0, f"HD async bus contention cycles: {contention_cycles}"
            return {
                "decoded_tx": decoded_tx,
                "od_violations": 0,
                "contention_cycles": contention_cycles,
                "peer_clock_offset_pct": drift_pct,
                "clks_per_bit": clks_per_bit,
            }

    # -------------------------------------------------------------------------
    # 2. NRZ Synchronous (push_pull SPI, open_drain I2C-style, half_duplex SWD-style)
    # -------------------------------------------------------------------------
    if lc == "nrz_sync":
        clks_per_bit = timing_cycles[0] if timing_cycles else max(8, int(round(60e6 / spec["bitrate_bps"])))
        cpol = pol
        act = 1 - cpol

        if bus_mode == "push_pull":
            mosi_p, sclk_p, miso_p, cs_p = p + 0, p + 1, p + 2, p + 3
            rx_bits_all: List[int] = []
            for w in rx_words:
                rx_bits_all.extend(word_to_bits(w, W, order))
            captured_mosi_bits: List[int] = []
            total_bits = pre + n_words * W
            prev_sclk = cpol
            rx_idx = 0
            # Preload first MISO bit when pre == 0
            if pre == 0 and rx_bits_all:
                bus.set_pull_low(miso_p, rx_bits_all[0] == 0)

            max_clks = clks_per_bit * (total_bits + 20) + 400
            seen_cs_low = False
            for _ in range(max_clks):
                # Observe DUT outputs on FallingEdge (8.33 ns after posedge NBA update) so a
                # realistic fast SPI slave (t_V < 8.3 ns) presents MISO before the next posedge,
                # meeting the 2-FF input synchronizer pipeline even at 10 Mbps (3-clk half-period).
                await FallingEdge(dut.clk)
                out = int(dut.uio_out.value)
                oe = int(dut.uio_oe.value)
                cs = _wire_level(oe, out, cs_p)
                sclk = _wire_level(oe, out, sclk_p)
                mosi = _wire_level(oe, out, mosi_p)
                if cs == 0:
                    seen_cs_low = True
                    if prev_sclk == cpol and sclk == act:
                        captured_mosi_bits.append(mosi)
                    elif prev_sclk == act and sclk == cpol:
                        if len(captured_mosi_bits) >= pre:
                            if len(captured_mosi_bits) > pre:
                                rx_idx += 1
                            if rx_idx < len(rx_bits_all):
                                bus.set_pull_low(miso_p, rx_bits_all[rx_idx] == 0)
                elif seen_cs_low and len(captured_mosi_bits) >= total_bits:
                    break
                prev_sclk = sclk
            bus.set_pull_low(miso_p, False)

            assert len(captured_mosi_bits) == total_bits, f"Sync PP bit count {len(captured_mosi_bits)} != {total_bits}"
            if pre > 0:
                exp_pre = [(sync >> bi) & 1 for bi in range(pre)]
                assert captured_mosi_bits[:pre] == exp_pre, f"Sync PP preamble mismatch"
            data_bits = captured_mosi_bits[pre:]
            decoded_tx = [bits_to_word(data_bits[i * W : (i + 1) * W], order) for i in range(n_words)]
            assert decoded_tx == tx_words, f"Sync PP MOSI mismatch: {decoded_tx} != {tx_words}"
            return {"decoded_tx": decoded_tx, "od_violations": 0, "contention_cycles": 0, "clks_per_bit": clks_per_bit}

        if bus_mode == "open_drain":
            sda_p, scl_p = p + 0, p + 1
            captured_bits: List[int] = []
            prev_scl = 1
            prev_sda = 1
            started = False
            stopped = False
            # Bit positions: preamble bits (0..pre-1), then for each word: W data bits + 1 ACK bit
            word_stride = W + 1
            total_clks_expected = pre + n_words * word_stride
            bit_cnt = 0
            max_clks = clks_per_bit * (total_clks_expected + 24) + 600
            for _ in range(max_clks):
                await RisingEdge(dut.clk)
                oe = int(dut.uio_oe.value)
                out = int(dut.uio_out.value)
                if (((oe >> sda_p) & 1) and ((out >> sda_p) & 1)) or (((oe >> scl_p) & 1) and ((out >> scl_p) & 1)):
                    od_violations += 1
                sda = (int(dut.uio_in.value) >> sda_p) & 1
                scl = (int(dut.uio_in.value) >> scl_p) & 1
                if not started and prev_scl == 1 and scl == 1 and prev_sda == 1 and sda == 0:
                    started = True
                elif started:
                    if prev_scl == 1 and scl == 1 and prev_sda == 0 and sda == 1 and bit_cnt >= total_clks_expected:
                        stopped = True
                        break
                    if prev_scl == 0 and scl == 1:
                        # Rising edge of SCL: sample SDA (ignore STOP-setup rising edge after last ACK)
                        if bit_cnt < total_clks_expected:
                            if bit_cnt < pre:
                                captured_bits.append(sda)
                            else:
                                rel = (bit_cnt - pre) % word_stride
                                if rel < W:
                                    captured_bits.append(sda)
                        bit_cnt += 1
                    elif prev_scl == 1 and scl == 0:
                        # Falling edge of SCL: drive ACK=0 if next bit is an ACK slot
                        if bit_cnt >= pre and ((bit_cnt - pre) % word_stride) == W and bit_cnt < total_clks_expected:
                            bus.set_pull_low(sda_p, True)
                        else:
                            bus.set_pull_low(sda_p, False)
                prev_scl = scl
                prev_sda = sda
            bus.set_pull_low(sda_p, False)

            assert od_violations == 0, f"Sync OD violation count: {od_violations}"
            assert started and stopped, f"Sync OD framing incomplete (started={started}, stopped={stopped}, bits={bit_cnt})"
            assert len(captured_bits) == pre + n_words * W, f"Sync OD bits {len(captured_bits)} != {pre + n_words * W}"
            if pre > 0:
                exp_pre = [(sync >> bi) & 1 for bi in range(pre)]
                assert captured_bits[:pre] == exp_pre, "Sync OD preamble mismatch"
            data_bits = captured_bits[pre:]
            decoded_tx = [bits_to_word(data_bits[i * W : (i + 1) * W], order) for i in range(n_words)]
            assert decoded_tx == tx_words, f"Sync OD SDA mismatch: {decoded_tx} != {tx_words}"
            return {"decoded_tx": decoded_tx, "od_violations": od_violations, "contention_cycles": 0, "clks_per_bit": clks_per_bit}

        # half_duplex synchronous (SWD-like shared dio + sclk)
        dio_p, sclk_p = p + 0, p + 1
        rx_bits_all = []
        for w in rx_words:
            rx_bits_all.extend(word_to_bits(w, W, order))
        tx_total_bits = pre + n_words * W
        total_clks_expected = tx_total_bits + 1 + len(rx_bits_all)  # +1 turnaround clock
        captured_tx_bits: List[int] = []
        prev_sclk = cpol
        clk_cnt = 0
        max_clks = clks_per_bit * (total_clks_expected + 24) + 500
        for _ in range(max_clks):
            await FallingEdge(dut.clk)
            if (int(dut.uio_contention.value) >> dio_p) & 1:
                contention_cycles += 1
            oe = int(dut.uio_oe.value)
            out = int(dut.uio_out.value)
            sclk = _wire_level(oe, out, sclk_p)
            dio = (int(dut.uio_in.value) >> dio_p) & 1
            if prev_sclk == cpol and sclk == act:
                if clk_cnt < tx_total_bits:
                    captured_tx_bits.append(dio)
                clk_cnt += 1
            elif prev_sclk == act and sclk == cpol:
                # Trailing edge: drive RX response after 1-clock turnaround
                if tx_total_bits + 1 <= clk_cnt < tx_total_bits + 1 + len(rx_bits_all):
                    b = rx_bits_all[clk_cnt - (tx_total_bits + 1)]
                    bus.set_drive(dio_p, 1, b)
                else:
                    bus.set_drive(dio_p, 0, 0)
                    if clk_cnt >= total_clks_expected:
                        break
            prev_sclk = sclk
        bus.set_drive(dio_p, 0, 0)
        await ClockCycles(dut.clk, clks_per_bit * 2)

        assert contention_cycles == 0, f"Sync HD contention cycles: {contention_cycles}"
        assert len(captured_tx_bits) == tx_total_bits, f"Sync HD TX count {len(captured_tx_bits)} != {tx_total_bits}"
        if pre > 0:
            exp_pre = [(sync >> bi) & 1 for bi in range(pre)]
            assert captured_tx_bits[:pre] == exp_pre, "Sync HD preamble mismatch"
        data_bits = captured_tx_bits[pre:]
        decoded_tx = [bits_to_word(data_bits[i * W : (i + 1) * W], order) for i in range(n_words)]
        assert decoded_tx == tx_words, f"Sync HD TX mismatch: {decoded_tx} != {tx_words}"
        return {"decoded_tx": decoded_tx, "od_violations": 0, "contention_cycles": contention_cycles, "clks_per_bit": clks_per_bit}

    # -------------------------------------------------------------------------
    # 3. Manchester (IEEE 802.3 and G.E. Thomas)
    # -------------------------------------------------------------------------
    if lc in ("manchester_ieee", "manchester_thomas"):
        is_ieee = lc == "manchester_ieee"
        step_c = step_clks_map[str(tx_tid)]
        half_bit = step_c
        base_bit_clks = 2 * step_c
        tx_pin = p + 0
        total_bits = pre + n_words * W
        drift_scale = 1.0 + drift_pct / 100.0
        idle_lvl = 1 if bus_mode == "open_drain" else pol

        # Exact RTL per-bit duration accounting for L6 (now modeled in timing_verifier too):
        # Preamble bits and final bit take `2 * step_c`; taken loop bits on d<=2 add `branch_extra`.
        wheel_pos = [i for i, s in enumerate(proto.wheel) if s == tx_tid]
        wheel_d = len(proto.wheel) // max(1, len(wheel_pos))
        tx_div = proto.threads[tx_tid].div
        if wheel_d <= 2:
            branch_extra = wheel_d if tx_div > 0 else (((3 - wheel_d) + wheel_d - 1) // wheel_d) * wheel_d
        else:
            branch_extra = 0
        clks_per_bit = base_bit_clks + branch_extra

        # Precompute exact cumulative start offset for every bit 0..total_bits-1
        bit_starts: List[int] = []
        cur_off = 0
        for bk in range(total_bits):
            bit_starts.append(cur_off)
            is_taken_loop_bit = (bk >= pre) and (bk < total_bits - 1)
            cur_off += base_bit_clks + (branch_extra if is_taken_loop_bit else 0)
        total_frame_clks = cur_off

        def decode_manchester_single(trace: List[int], start_idx: int) -> List[int]:
            bits: List[int] = []
            for k in range(total_bits):
                bs = start_idx + bit_starts[k]
                i1 = bs + max(1, half_bit // 2)
                i2 = bs + half_bit + max(1, half_bit // 2)
                assert i2 < len(trace), f"Manchester trace truncated at bit {k}"
                p1, p2 = trace[i1], trace[i2]
                assert p1 == (1 ^ p2), f"Missing mid-bit Manchester transition at bit {k}: ({p1},{p2})"
                bits.append(p2 if is_ieee else p1)
            return bits

        if bus_mode == "half_duplex":
            # Exact active TX window is bounded directly by uio_oe[tx_pin] == 1
            active_trace: List[int] = []
            seen_oe = False
            max_tx_clks = total_frame_clks + clks_per_bit * 12 + 200
            for _ in range(max_tx_clks):
                await RisingEdge(dut.clk)
                if (int(dut.uio_contention.value) >> tx_pin) & 1:
                    contention_cycles += 1
                oe = (int(dut.uio_oe.value) >> tx_pin) & 1
                out = (int(dut.uio_out.value) >> tx_pin) & 1
                if oe:
                    seen_oe = True
                    active_trace.append(out)
                elif seen_oe:
                    break
            assert seen_oe, "HD Manchester TX never drove OE"
            start_idx = len(active_trace) - total_frame_clks
            assert 0 <= start_idx <= 3 * step_c, (
                f"Unexpected HD Manchester active len {len(active_trace)} vs {total_frame_clks}"
            )
            decoded_bits = decode_manchester_single(active_trace, start_idx)

            # Peer turnaround, then send per-word sync falling pulse + W Manchester bits + idle high
            rx_clks_bit = timing_cycles[1] if len(timing_cycles) >= 2 else clks_per_bit
            rx_half_bit = max(2, rx_clks_bit // 2)
            for _ in range(rx_clks_bit * 2):
                await RisingEdge(dut.clk)
                if (int(dut.uio_contention.value) >> tx_pin) & 1:
                    contention_cycles += 1
            for w in rx_words:
                w_bits = word_to_bits(w, W, order)
                # Sync low pulse (0.5 * T_bit) triggers manch_rx wait_low
                bus.set_drive(tx_pin, 1, 0)
                for _ in range(rx_half_bit):
                    await RisingEdge(dut.clk)
                    if (int(dut.uio_contention.value) >> tx_pin) & 1:
                        contention_cycles += 1
                prev_edge = 0
                for k, b in enumerate(w_bits):
                    p1, p2 = (1 - b, b) if is_ieee else (b, 1 - b)
                    bus.set_drive(tx_pin, 1, p1)
                    e1 = int(round((k + 0.5) * rx_clks_bit * drift_scale))
                    for _ in range(max(1, e1 - prev_edge)):
                        await RisingEdge(dut.clk)
                        if (int(dut.uio_contention.value) >> tx_pin) & 1:
                            contention_cycles += 1
                    prev_edge = e1
                    bus.set_drive(tx_pin, 1, p2)
                    e2 = int(round((k + 1.0) * rx_clks_bit * drift_scale))
                    for _ in range(max(1, e2 - prev_edge)):
                        await RisingEdge(dut.clk)
                        if (int(dut.uio_contention.value) >> tx_pin) & 1:
                            contention_cycles += 1
                    prev_edge = e2
                # Inter-word idle high (1.5 * T_bit) lets manch_rx exit wait_high cleanly before next word
                bus.set_drive(tx_pin, 1, 1)
                for _ in range(max(6, int(round(1.5 * rx_clks_bit)))):
                    await RisingEdge(dut.clk)
                    if (int(dut.uio_contention.value) >> tx_pin) & 1:
                        contention_cycles += 1
            bus.set_drive(tx_pin, 0, 0)
            await ClockCycles(dut.clk, rx_clks_bit * 3)
            assert contention_cycles == 0, f"HD Manchester contention cycles: {contention_cycles}"
        else:
            # Push-pull or open-drain Manchester TX
            trace: List[int] = []
            max_clks = total_frame_clks + clks_per_bit * 8 + 160
            for _ in range(max_clks):
                await RisingEdge(dut.clk)
                oe = int(dut.uio_oe.value)
                out = int(dut.uio_out.value)
                if bus_mode == "open_drain" and (((oe >> tx_pin) & 1) and ((out >> tx_pin) & 1)):
                    od_violations += 1
                trace.append(_wire_level(oe, out, tx_pin))
            assert od_violations == 0, f"Manchester OD violations: {od_violations}"

            # Locate first and last edges passively
            first_edge = next((i for i in range(1, len(trace)) if trace[i] != trace[0]), None)
            last_edge = next((i for i in range(len(trace) - 1, 0, -1) if trace[i] != trace[i - 1]), None)
            assert first_edge is not None and last_edge is not None, "No Manchester transitions observed"

            # Passive alignment: test cand in (first_edge, first_edge - half_bit)
            valid_cands: List[Tuple[int, List[int]]] = []
            for cand in (first_edge, first_edge - half_bit):
                if cand < 0 or cand + total_frame_clks > len(trace):
                    continue
                try:
                    bits = decode_manchester_single(trace, cand)
                except AssertionError:
                    continue
                end_exact = cand + total_frame_clks
                end_half = end_exact - half_bit
                last_p2 = bits[-1] if is_ieee else (1 - bits[-1])
                exp_last = end_exact if last_p2 != idle_lvl else end_half
                if abs(last_edge - exp_last) <= 3:
                    first_p1 = (1 - bits[0]) if is_ieee else bits[0]
                    exp_first = cand if first_p1 != idle_lvl else (cand + half_bit)
                    if abs(first_edge - exp_first) <= 3:
                        valid_cands.append((cand, bits))
            assert valid_cands, (
                f"Could not align Manchester frame (first={first_edge}, last={last_edge}, "
                f"T={clks_per_bit}, total_frame={total_frame_clks}, d={wheel_d}, extra={branch_extra})"
            )
            decoded_bits = valid_cands[0][1]

        if pre > 0:
            exp_pre = [(sync >> bi) & 1 for bi in range(pre)]
            assert decoded_bits[:pre] == exp_pre, f"Manchester preamble mismatch: {decoded_bits[:pre]} != {exp_pre}"
        data_bits = decoded_bits[pre:]
        decoded_tx = [bits_to_word(data_bits[i * W : (i + 1) * W], order) for i in range(n_words)]
        assert decoded_tx == tx_words, f"Manchester TX mismatch: {decoded_tx} != {tx_words}"
        return {
            "decoded_tx": decoded_tx,
            "od_violations": od_violations,
            "contention_cycles": contention_cycles,
            "clks_per_bit": clks_per_bit,
            "d_le_2_branch_extra_clks": branch_extra,
        }

    # -------------------------------------------------------------------------
    # 4. NRZI (On-chip constant-time NRZI + optional bit-stuffing k in {4,5,6})
    # -------------------------------------------------------------------------
    if lc == "nrzi":
        tx_pin = p + 0
        b_bit = 7 if bus_mode == "open_drain" else 5
        step_c = step_clks_map[str(tx_tid)]
        wheel_pos = [i for i, s in enumerate(proto.wheel) if s == tx_tid]
        wheel_d = len(proto.wheel) // max(1, len(wheel_pos))
        tx_div = proto.threads[tx_tid].div
        # Constant-time NRZI executes 2 taken branches/bit (PP/HD) or 3 taken branches/bit (OD).
        # On d <= 2 wheels, each taken branch incurs the exact L6 flush/div-stall penalty.
        n_taken_br = 3 if bus_mode == "open_drain" else 2
        if wheel_d <= 2:
            br_pen = wheel_d if tx_div > 0 else (((3 - wheel_d) + wheel_d - 1) // wheel_d) * wheel_d
        else:
            br_pen = 0
        clks_per_bit = b_bit * step_c + n_taken_br * br_pen
        fifo_words, exp_wire_bits = _prepare_nrzi_tx_words(spec)
        total_tx_bits = len(fifo_words) * W
        init_lvl = 1 if bus_mode == "open_drain" else pol
        drift_scale = 1.0 + drift_pct / 100.0

        if bus_mode == "half_duplex":
            active_trace = []
            seen_oe = False
            max_tx_clks = clks_per_bit * (total_tx_bits + 6) + 200
            for _ in range(max_tx_clks):
                await RisingEdge(dut.clk)
                if (int(dut.uio_contention.value) >> tx_pin) & 1:
                    contention_cycles += 1
                oe = (int(dut.uio_oe.value) >> tx_pin) & 1
                out = (int(dut.uio_out.value) >> tx_pin) & 1
                if oe:
                    seen_oe = True
                    active_trace.append(out)
                elif seen_oe:
                    break
            assert seen_oe, "HD NRZI TX never enabled OE"
            # Wait 1 bit, then send peer NRZI-encoded reply (start low + NRZI levels with drift)
            rx_clks_bit = timing_cycles[0] if timing_cycles else clks_per_bit
            for _ in range(rx_clks_bit * 2):
                await RisingEdge(dut.clk)
                if (int(dut.uio_contention.value) >> tx_pin) & 1:
                    contention_cycles += 1
            rx_bits_all = []
            for w in rx_words:
                rx_bits_all.extend(word_to_bits(w, W, order))
            rx_wire_lvls = nrzi_encode(rx_bits_all, init_level=0)
            # Start bit = 0 (triggers wait_low), followed by NRZI levels.
            drive_seq = [0] + rx_wire_lvls
            prev_edge = 0
            for k, lvl in enumerate(drive_seq):
                bus.set_drive(tx_pin, 1, lvl)
                next_edge = int(round((k + 1) * rx_clks_bit * drift_scale))
                for _ in range(max(1, next_edge - prev_edge)):
                    await RisingEdge(dut.clk)
                    if (int(dut.uio_contention.value) >> tx_pin) & 1:
                        contention_cycles += 1
                prev_edge = next_edge
            bus.set_drive(tx_pin, 0, 0)
            await ClockCycles(dut.clk, rx_clks_bit * 3)
            assert contention_cycles == 0, f"HD NRZI contention cycles: {contention_cycles}"

            # Inside active_trace: bundle 0 = drive+enable_oe+pull (1 step), bit 0 toggles at bundle 4.
            # Trailing delay 5 ticks holds the final bit for 1 bit period before tristate.
            # Locate bit-grid phase from first transition in active_trace:
            first_edge = next((i for i in range(1, len(active_trace)) if active_trace[i] != active_trace[0]), None)
            assert first_edge is not None, "No NRZI TX transition observed"
            # Transitions occur at t0 + k * clks_per_bit; align t_bit0 near 4 * step_c.
            t0_est = 4 * step_c
            t_bit0 = first_edge
            while t_bit0 - clks_per_bit >= t0_est - step_c:
                t_bit0 -= clks_per_bit
            sample_trace = active_trace
        else:
            trace = []
            max_clks = clks_per_bit * (total_tx_bits + 4) + 120
            for _ in range(max_clks):
                await RisingEdge(dut.clk)
                oe = int(dut.uio_oe.value)
                out = int(dut.uio_out.value)
                if bus_mode == "open_drain" and (((oe >> tx_pin) & 1) and ((out >> tx_pin) & 1)):
                    od_violations += 1
                trace.append(_wire_level(oe, out, tx_pin))
            assert od_violations == 0, f"NRZI OD violations: {od_violations}"

            first_edge = next((i for i in range(1, len(trace)) if trace[i] != init_lvl), None)
            assert first_edge is not None, "No NRZI transition observed on TX pin"
            # Expected bit-0 toggle occurs near (4 * step_c - 2) for PP or (5 * step_c - 2) for OD.
            # Stepping back by clks_per_bit into the [t0_est - T/2, t0_est + T/2] window avoids
            # modulo wrap-to-zero when first_edge lands near an exact multiple of clks_per_bit (4 Mbps).
            t0_est = max(0, (4 if bus_mode != "open_drain" else 5) * step_c - 2)
            t_bit0 = first_edge
            while t_bit0 - clks_per_bit >= max(1, t0_est - clks_per_bit // 2):
                t_bit0 -= clks_per_bit
            sample_trace = trace

        # Sample all `len(exp_wire_bits)` NRZI wire levels at exact mid-bit `(t_bit0 + k*T + T//2)`
        wire_levels: List[int] = []
        for k in range(len(exp_wire_bits)):
            idx = t_bit0 + k * clks_per_bit + clks_per_bit // 2
            assert idx < len(sample_trace), f"NRZI trace truncated at bit {k} (idx={idx}, len={len(sample_trace)})"
            wire_levels.append(sample_trace[idx])

        decoded_wire_bits = nrzi_decode(wire_levels, init_level=init_lvl)
        stuff_k = fr["bit_stuff_k"]
        if stuff_k is not None:
            # Verify bit-stuffing invariant on the actual wire AND unstuff
            unstuffed, stuff_ok = bit_unstuff(decoded_wire_bits, stuff_k)
            assert stuff_ok, f"NRZI wire violated bit-stuffing limit k={stuff_k}: {decoded_wire_bits}"
            raw_bits = unstuffed
        else:
            raw_bits = decoded_wire_bits

        assert len(raw_bits) >= n_words * W, f"NRZI decoded only {len(raw_bits)} bits < {n_words * W}"
        decoded_tx = [bits_to_word(raw_bits[i * W : (i + 1) * W], order) for i in range(n_words)]
        assert decoded_tx == tx_words, f"NRZI TX mismatch: {decoded_tx} != {tx_words} (wire={decoded_wire_bits})"
        return {
            "decoded_tx": decoded_tx,
            "od_violations": od_violations,
            "contention_cycles": contention_cycles,
            "bit_stuff_k": stuff_k,
            "bit_stuff_verified": stuff_k is not None,
            "clks_per_bit": clks_per_bit,
        }

    # -------------------------------------------------------------------------
    # 5. PWM (push_pull active-high/low, open_drain 1-Wire, half_duplex)
    # -------------------------------------------------------------------------
    if lc == "pwm":
        din_p = p + 0
        clks_per_bit = timing_cycles[0] if timing_cycles else max(12, int(round(60e6 / spec["bitrate_bps"])))
        active_low = (bus_mode in ("open_drain", "half_duplex")) or (pol == 1)
        active_lvl = 0 if active_low else 1
        idle_lvl = 1 - active_lvl
        d0 = fr["pwm_duty0_pct"] / 100.0
        d1 = fr["pwm_duty1_pct"] / 100.0
        # For active_low: bit 0 = LONG low (d1 * T), bit 1 = SHORT low (d0 * T)
        # For active_high: bit 0 = SHORT high (d0 * T), bit 1 = LONG high (d1 * T)
        # Match the generator's slot quantization (including open_drain min_s2=3 clamping of s1)
        wheel_list = list(proto.wheel) if getattr(proto, "wheel", None) else [0, 1, 2, 3]
        tx_tid_w = tids[0] if tids else 0
        d_est = max(1, len(wheel_list) // max(1, wheel_list.count(tx_tid_w)))
        if bus_mode == "open_drain" and clks_per_bit >= 5 * d_est and (clks_per_bit % d_est == 0):
            tot_s = clks_per_bit // d_est
            s0_q = max(1, int(round(tot_s * d0)))
            s1_q = max(1, int(round(tot_s * (d1 - d0))))
            s2_q = tot_s - s0_q - s1_q
            if s2_q < 3:
                s1_q = max(1, s1_q - (3 - s2_q))
            thresh_clks = (s0_q + 0.5 * s1_q) * d_est
        else:
            thresh_clks = 0.5 * (d0 + d1) * clks_per_bit
        total_bits = pre + n_words * W

        trace = []
        if bus_mode == "half_duplex":
            seen_oe = False
            max_tx_clks = clks_per_bit * (total_bits + 10) + 200
            for _ in range(max_tx_clks):
                await RisingEdge(dut.clk)
                if (int(dut.uio_contention.value) >> din_p) & 1:
                    contention_cycles += 1
                oe = (int(dut.uio_oe.value) >> din_p) & 1
                out = (int(dut.uio_out.value) >> din_p) & 1
                if oe:
                    seen_oe = True
                    trace.append(out)
                elif seen_oe:
                    break
            assert seen_oe, "HD PWM TX never enabled OE"
            # Peer turnaround, then send active-low PWM reply onto din_p
            for _ in range(clks_per_bit * 2):
                await RisingEdge(dut.clk)
                if (int(dut.uio_contention.value) >> din_p) & 1:
                    contention_cycles += 1
            rx_bits_all = []
            for w in rx_words:
                rx_bits_all.extend(word_to_bits(w, W, order))
            t0_c = max(2, int(round(d0 * clks_per_bit)))
            t1_c = max(t0_c + 2, int(round(d1 * clks_per_bit)))
            for b in rx_bits_all:
                lo_c = t0_c if b == 1 else t1_c
                hi_c = max(4, clks_per_bit - lo_c)
                bus.set_drive(din_p, 1, 0)
                for _ in range(lo_c):
                    await RisingEdge(dut.clk)
                    if (int(dut.uio_contention.value) >> din_p) & 1:
                        contention_cycles += 1
                bus.set_drive(din_p, 1, 1)
                for _ in range(hi_c):
                    await RisingEdge(dut.clk)
                    if (int(dut.uio_contention.value) >> din_p) & 1:
                        contention_cycles += 1
            bus.set_drive(din_p, 0, 0)
            await ClockCycles(dut.clk, clks_per_bit * 2)
            assert contention_cycles == 0, f"HD PWM contention cycles: {contention_cycles}"
        else:
            max_clks = clks_per_bit * (total_bits + 6) + 150
            for _ in range(max_clks):
                await RisingEdge(dut.clk)
                oe = int(dut.uio_oe.value)
                out = int(dut.uio_out.value)
                if bus_mode == "open_drain" and (((oe >> din_p) & 1) and ((out >> din_p) & 1)):
                    od_violations += 1
                trace.append(_wire_level(oe, out, din_p))
            assert od_violations == 0, f"PWM OD violations: {od_violations}"

        # Extract active pulses
        pulses: List[int] = []
        i = 0
        n = len(trace)
        while i < n and trace[i] == idle_lvl:
            i += 1
        while i < n and len(pulses) < total_bits:
            act_len = 0
            while i < n and trace[i] == active_lvl:
                act_len += 1
                i += 1
            if act_len > 0:
                pulses.append(act_len)
            while i < n and trace[i] == idle_lvl:
                i += 1

        assert len(pulses) == total_bits, f"PWM pulse count {len(pulses)} != {total_bits}"
        decoded_bits = [(0 if pl > thresh_clks else 1) if active_low else (1 if pl > thresh_clks else 0) for pl in pulses]
        if pre > 0:
            exp_pre = [(sync >> bi) & 1 for bi in range(pre)]
            assert decoded_bits[:pre] == exp_pre, f"PWM preamble mismatch: {decoded_bits[:pre]} != {exp_pre}"
        data_bits = decoded_bits[pre:]
        decoded_tx = [bits_to_word(data_bits[i * W : (i + 1) * W], order) for i in range(n_words)]
        assert decoded_tx == tx_words, f"PWM TX mismatch: {decoded_tx} != {tx_words} (pulses={pulses}, thr={thresh_clks})"
        return {
            "decoded_tx": decoded_tx,
            "od_violations": od_violations,
            "contention_cycles": contention_cycles,
            "clks_per_bit": clks_per_bit,
            "pulse_widths_clks": pulses[:8],
        }

    # -------------------------------------------------------------------------
    # 6. Differential (2-pin complementary push-pull: Manchester or NRZ + SE0)
    # -------------------------------------------------------------------------
    if lc == "differential":
        if fr["diff_coding"] == "manchester":
            step_c = step_clks_map[str(tx_tid)]
            half_bit = step_c
            base_bit_clks = 2 * step_c
            wheel_pos = [i for i, s in enumerate(proto.wheel) if s == tx_tid]
            wheel_d = len(proto.wheel) // max(1, len(wheel_pos))
            tx_div = proto.threads[tx_tid].div
            if wheel_d <= 2:
                branch_extra = wheel_d if tx_div > 0 else (((3 - wheel_d) + wheel_d - 1) // wheel_d) * wheel_d
            else:
                branch_extra = 0
            clks_per_bit = base_bit_clks + branch_extra
            rx_clks_bit = timing_cycles[1] if len(timing_cycles) >= 2 else clks_per_bit
            rx_half_bit = max(2, rx_clks_bit // 2)
            tdp_p, tdn_p = p + 0, p + 1
            rdp_p, rdn_p = (p + 0, p + 1) if bus_mode == "half_duplex" else (p + 2, p + 3)
            total_tx_bits = pre + n_words * W

            bit_starts_d: List[int] = []
            cur_off_d = 0
            for bk in range(total_tx_bits):
                bit_starts_d.append(cur_off_d)
                is_taken_loop_bit = (bk >= pre) and (bk < total_tx_bits - 1)
                cur_off_d += base_bit_clks + (branch_extra if is_taken_loop_bit else 0)
            total_frame_clks_d = cur_off_d

            rx_bits_all = []
            for w in rx_words:
                rx_bits_all.extend(word_to_bits(w, W, order))

            if bus_mode == "push_pull":
                td_trace: List[Tuple[int, int, int]] = []
                rx_done = [False]

                async def drive_diff_rx():
                    await ClockCycles(dut.clk, max(6, rx_clks_bit * 2))
                    for b in rx_bits_all:
                        # IEEE 802.3 differential Manchester: Phase 1 (~b, b), Phase 2 (b, ~b)
                        bus.set_pull_low(rdp_p, (1 - b) == 0)
                        bus.set_pull_low(rdn_p, b == 0)
                        await ClockCycles(dut.clk, rx_half_bit)
                        bus.set_pull_low(rdp_p, b == 0)
                        bus.set_pull_low(rdn_p, (1 - b) == 0)
                        await ClockCycles(dut.clk, rx_clks_bit - rx_half_bit)
                    # Clean SE0 EOF: RD+ == RD- == 0
                    bus.set_pull_low(rdp_p, True)
                    bus.set_pull_low(rdn_p, True)
                    await ClockCycles(dut.clk, rx_clks_bit * 3)
                    bus.set_pull_low(rdp_p, False)
                    bus.set_pull_low(rdn_p, False)
                    rx_done[0] = True

                diff_rx_task = cocotb.start_soon(drive_diff_rx())
                max_clks = max(total_frame_clks_d, rx_clks_bit * len(rx_bits_all)) + max(clks_per_bit, rx_clks_bit) * 14 + 120
                try:
                    for _ in range(max_clks):
                        await RisingEdge(dut.clk)
                        oe = int(dut.uio_oe.value)
                        out = int(dut.uio_out.value)
                        oe_pair = ((oe >> tdp_p) & 1) | (((oe >> tdn_p) & 1) << 1)
                        td_trace.append((oe_pair, (out >> tdp_p) & 1, (out >> tdn_p) & 1))
                        if rx_done[0] and len(td_trace) > total_frame_clks_d + clks_per_bit * 4:
                            break
                finally:
                    if not diff_rx_task.done():
                        diff_rx_task.cancel()
            else:
                # Half-duplex differential Manchester on shared (dp, dn)
                td_trace = []
                seen_oe = False
                max_tx_clks = total_frame_clks_d + clks_per_bit * 12 + 200
                for _ in range(max_tx_clks):
                    await RisingEdge(dut.clk)
                    if (int(dut.uio_contention.value) >> tdp_p) & 0x3:
                        contention_cycles += 1
                    oe = int(dut.uio_oe.value)
                    out = int(dut.uio_out.value)
                    oe_pair = ((oe >> tdp_p) & 1) | (((oe >> tdn_p) & 1) << 1)
                    if oe_pair == 0x3:
                        seen_oe = True
                        td_trace.append((oe_pair, (out >> tdp_p) & 1, (out >> tdn_p) & 1))
                    elif seen_oe:
                        break
                assert seen_oe, "HD Diff Manchester TX never enabled OE"
                # Turnaround wait, then drive peer differential Manchester reply + SE0 EOF.
                for _ in range(rx_clks_bit * 2):
                    await RisingEdge(dut.clk)
                    if (int(dut.uio_contention.value) >> tdp_p) & 0x3:
                        contention_cycles += 1
                for b in rx_bits_all:
                    bus.set_drive(rdp_p, 1, 1 - b)
                    bus.set_drive(rdn_p, 1, b)
                    for _ in range(rx_half_bit):
                        await RisingEdge(dut.clk)
                        if (int(dut.uio_contention.value) >> tdp_p) & 0x3:
                            contention_cycles += 1
                    bus.set_drive(rdp_p, 1, b)
                    bus.set_drive(rdn_p, 1, 1 - b)
                    for _ in range(rx_clks_bit - rx_half_bit):
                        await RisingEdge(dut.clk)
                        if (int(dut.uio_contention.value) >> tdp_p) & 0x3:
                            contention_cycles += 1
                # SE0 EOF
                bus.set_drive(rdp_p, 1, 0)
                bus.set_drive(rdn_p, 1, 0)
                for _ in range(rx_clks_bit * 3):
                    await RisingEdge(dut.clk)
                    if (int(dut.uio_contention.value) >> tdp_p) & 0x3:
                        contention_cycles += 1
                bus.set_drive(rdp_p, 0, 0)
                bus.set_drive(rdn_p, 0, 0)
                assert contention_cycles == 0, f"HD Diff Manchester contention: {contention_cycles}"

            active_tx = [(dp, dn) for (oe_p, dp, dn) in td_trace if oe_p == 0x3]
            assert len(active_tx) >= total_frame_clks_d, (
                f"Diff Manchester active clks {len(active_tx)} < {total_frame_clks_d}"
            )
            start_off = len(active_tx) - total_frame_clks_d
            active_frame = active_tx[start_off:]
            for k, (dp, dn) in enumerate(active_frame):
                assert dp == (1 ^ dn), f"Invalid diff state ({dp},{dn}) at active clk {k}"
            decoded_bits = []
            for bk in range(total_tx_bits):
                bs = bit_starts_d[bk]
                p1 = active_frame[bs + max(0, half_bit // 2)]
                p2 = active_frame[bs + half_bit + max(0, half_bit // 2)]
                assert p1[0] == (1 ^ p2[0]), f"Missing mid-bit diff-Manchester transition at bit {bk}"
                decoded_bits.append(p2[0])
            if pre > 0:
                exp_pre = [(sync >> bi) & 1 for bi in range(pre)]
                assert decoded_bits[:pre] == exp_pre, f"Diff Manchester preamble mismatch"
            data_bits = decoded_bits[pre:]
            decoded_tx = [bits_to_word(data_bits[i * W : (i + 1) * W], order) for i in range(n_words)]
            assert decoded_tx == tx_words, f"Diff Manchester TX mismatch: {decoded_tx} != {tx_words}"
            return {
                "decoded_tx": decoded_tx,
                "od_violations": 0,
                "contention_cycles": contention_cycles,
                "clks_per_bit": clks_per_bit,
                "complementary_verified": True,
            }
        else:
            # Differential NRZ + SE0 EOP (2 lockstep threads at 6 ticks/bit)
            step_c = step_clks_map[str(tx_tid)]
            clks_per_bit = 6 * step_c
            tdp_p, tdn_p = p + 0, p + 1
            total_bits = n_words * W
            active_tx: List[Tuple[int, int]] = []
            seen_oe = False
            max_clks = clks_per_bit * (total_bits + 8) + 200
            for _ in range(max_clks):
                await RisingEdge(dut.clk)
                oe = int(dut.uio_oe.value)
                out = int(dut.uio_out.value)
                oe_pair = ((oe >> tdp_p) & 1) | (((oe >> tdn_p) & 1) << 1)
                if oe_pair == 0x3:
                    seen_oe = True
                    active_tx.append(((out >> tdp_p) & 1, (out >> tdn_p) & 1))
                elif seen_oe:
                    break
            assert seen_oe, "Diff NRZ never enabled OE"
            # Wait for first valid differential state (after 1-tick jpin setup)
            first_diff = next((i for i, (dp, dn) in enumerate(active_tx) if dp != dn), None)
            assert first_diff is not None, "No differential NRZ signal observed"
            # Separate data region from trailing SE0 EOP region
            se0_start = next((i for i in range(first_diff, len(active_tx)) if active_tx[i] == (0, 0)), None)
            assert se0_start is not None, "Diff NRZ missing SE0 EOP"
            se0_len = len(active_tx) - se0_start
            assert se0_len >= clks_per_bit // 2, f"Diff NRZ SE0 EOP too short ({se0_len} clks)"
            # Verify strictly complementary (dp == ~dn) throughout the data region
            data_region = active_tx[first_diff:se0_start]
            for k, (dp, dn) in enumerate(data_region):
                assert dp == (1 ^ dn), f"Diff NRZ non-complementary state ({dp},{dn}) at clk {k}"
            decoded_bits = []
            for bk in range(total_bits):
                idx = bk * clks_per_bit + clks_per_bit // 2
                assert idx < len(data_region), f"Diff NRZ data region truncated at bit {bk}"
                decoded_bits.append(data_region[idx][0])
            decoded_tx = [bits_to_word(decoded_bits[i * W : (i + 1) * W], order) for i in range(n_words)]
            assert decoded_tx == tx_words, f"Diff NRZ TX mismatch: {decoded_tx} != {tx_words}"
            return {
                "decoded_tx": decoded_tx,
                "od_violations": 0,
                "contention_cycles": 0,
                "clks_per_bit": clks_per_bit,
                "se0_eop_clks": se0_len,
                "complementary_verified": True,
            }

    raise AssertionError(f"Unsupported line coding {lc!r}")


async def verify_protocol_post_run(
    host: FastHost,
    spec: Dict[str, Any],
    tids: List[int],
    crc_indices: List[Tuple[int, str]],
) -> Dict[str, Any]:
    """Read RX FIFOs and hardware CRC registers after peer execution and assert bit-exact match."""
    lc = spec["line_coding"]
    bus_mode = spec["bus_mode"]
    W = spec["word_width"]
    mask = (1 << W) - 1
    rx_words = list(spec["payload_rx"])
    tx_words = list(spec["payload_tx"])
    order = spec["bit_order"]
    n_words = len(tx_words)
    checked: Dict[str, Any] = {}

    # 1. Check RX FIFO where protocol has an RX path
    rx_tid: Optional[int] = None
    if lc == "nrz_async":
        rx_tid = tids[1] if bus_mode in ("push_pull", "open_drain") else tids[0]
    elif lc == "nrz_sync":
        rx_tid = tids[0]
    elif lc in ("manchester_ieee", "manchester_thomas") and bus_mode == "half_duplex":
        rx_tid = tids[1]
    elif lc == "nrzi" and bus_mode == "half_duplex":
        rx_tid = tids[1]
    elif lc == "pwm" and bus_mode == "half_duplex":
        rx_tid = tids[1]
    elif lc == "differential" and spec["framing"]["diff_coding"] == "manchester":
        rx_tid = tids[1]

    if rx_tid is not None:
        if lc == "nrz_sync" and bus_mode == "open_drain":
            acks = [(await host.read(D.thr_csr(rx_tid, D.T_RXDATA))) & 1 for _ in range(n_words)]
            assert acks == [0] * n_words, f"Sync OD ACK mismatch: {acks} != {[0]*n_words}"
            checked["rx_acks"] = acks
        elif lc == "nrzi" and bus_mode == "half_duplex":
            raw_rx_words = [(await host.read(D.thr_csr(rx_tid, D.T_RXDATA))) & mask for _ in range(n_words)]
            raw_lvls: List[int] = []
            for rw in raw_rx_words:
                raw_lvls.extend(word_to_bits(rw, W, order))
            dec_bits = nrzi_decode(raw_lvls, init_level=0)
            got_rx = [bits_to_word(dec_bits[i * W : (i + 1) * W], order) for i in range(n_words)]
            assert got_rx == rx_words, f"HD NRZI RX mismatch: {got_rx} != {rx_words}"
            checked["rx_words"] = got_rx
        else:
            got_rx = [(await host.read(D.thr_csr(rx_tid, D.T_RXDATA))) & mask for _ in range(n_words)]
            assert got_rx == rx_words, f"{lc}/{bus_mode} RX FIFO mismatch: {got_rx} != {rx_words}"
            checked["rx_words"] = got_rx

    # 2. Check hardware CRC0 / CRC1 registers if attached
    if _has_hw_crc_dict(spec) and crc_indices:
        crc_width = spec["crc_width"]
        for cidx, direction in crc_indices:
            got_crc = await _read_crc_reg(host, cidx, crc_width)
            ref_words = tx_words if direction == "tx" else rx_words
            exp_crc = _expected_crc(spec, ref_words)
            assert got_crc == exp_crc, (
                f"Hardware CRC{cidx} ({direction}) mismatch: 0x{got_crc:X} != 0x{exp_crc:X}"
            )
            checked[f"crc{cidx}_{direction}"] = f"0x{got_crc:X}"

    return checked


def _crc_map_for_tids(proto: CompiledProtocol, tids: List[int]) -> List[Tuple[int, str]]:
    """Extract `(crc_idx, 'tx'|'rx')` entries bound to any thread in `tids`."""
    tid_set = set(tids)
    out: List[Tuple[int, str]] = []
    for cidx, cfg, _poly, _init in proto.crcs:
        eng = (cfg >> 7) & 0x3
        dir_rx = (cfg >> 9) & 1
        if eng in tid_set:
            out.append((cidx, "rx" if dir_rx else "tx"))
    return out


# =============================================================================
# Main Batched Cocotb Test (Runs All 60 Interior + 5 Concurrent Pairs Live)
# =============================================================================
@cocotb.test()
async def test_wave6a_proto_space_rtl(dut):
    """Execute all compiled 7D synthetic protocols and concurrent pairs on live RTL."""
    manifest_path = Path(os.environ["W6A_MANIFEST_JSON"])
    out_path = Path(os.environ["W6A_RTL_OUT_JSON"])
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

    cocotb.start_soon(Clock(dut.clk, 16.668, unit="ns").start())

    interior_out: List[Dict[str, Any]] = []
    pairs_out: List[Dict[str, Any]] = []
    failures: List[str] = []

    # -------------------------------------------------------------------------
    # Part 1: 60 Blinded Synthetic Interior Protocols
    # -------------------------------------------------------------------------
    for entry in manifest["interior"]:
        pid = entry["proto_id"]
        spec = entry["spec"]
        proto = CompiledProtocol.from_dict(entry["compiled"])
        tids = sorted(proto.threads.keys())
        step_map = entry["step_clks"]
        timing_cycles = entry["timing_cycles"]

        try:
            host, bus = await reset_dut(dut)
            await host.load_compiled(proto, start=False)
            await preload_tx_fifos(host, spec, tids)
            await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

            wire_res = await run_protocol_peer(dut, bus, spec, proto, tids, step_map, timing_cycles)
            await ClockCycles(dut.clk, 10)
            post_res = await verify_protocol_post_run(host, spec, tids, _crc_map_for_tids(proto, tids))
            bus.release_bank(0, 8)
            interior_out.append(
                {
                    "proto_id": pid,
                    "passed": True,
                    "wire": wire_res,
                    "post": post_res,
                }
            )
        except Exception as exc:
            err_msg = f"{type(exc).__name__}: {exc}"
            failures.append(f"{pid}: {err_msg}")
            interior_out.append(
                {
                    "proto_id": pid,
                    "passed": False,
                    "error": err_msg,
                    "traceback": traceback.format_exc()[-600:],
                }
            )

    # -------------------------------------------------------------------------
    # Part 2: 5 Random Concurrent Multi-Protocol Pairs (Simultaneous on RTL)
    # -------------------------------------------------------------------------
    for pentry in manifest["pairs"]:
        pair_id = pentry["pair_id"]
        spec_a = pentry["spec_a"]
        spec_b = pentry["spec_b"]
        tids_a = pentry["tids_a"]
        tids_b = pentry["tids_b"]
        proto = CompiledProtocol.from_dict(pentry["compiled"])
        step_map = pentry["step_clks"]
        t_by_tid = pentry["timing_by_tid"]
        tc_a = [t_by_tid[str(t)] for t in tids_a if str(t) in t_by_tid]
        tc_b = [t_by_tid[str(t)] for t in tids_b if str(t) in t_by_tid]

        bus = None
        task_a = None
        task_b = None
        try:
            host, bus = await reset_dut(dut)
            await host.load_compiled(proto, start=False)
            await preload_tx_fifos(host, spec_a, tids_a)
            await preload_tx_fifos(host, spec_b, tids_b)
            # Start ALL threads of BOTH protocols simultaneously on the same 60 MHz edge
            await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

            task_a = cocotb.start_soon(
                run_protocol_peer(dut, bus, spec_a, proto, tids_a, step_map, tc_a)
            )
            task_b = cocotb.start_soon(
                run_protocol_peer(dut, bus, spec_b, proto, tids_b, step_map, tc_b)
            )
            first_exc = None
            wire_a = None
            wire_b = None
            try:
                wire_a = await task_a
            except Exception as exc_a:
                first_exc = exc_a
            try:
                wire_b = await task_b
            except Exception as exc_b:
                if first_exc is None:
                    first_exc = exc_b
            if first_exc is not None:
                raise first_exc
            await ClockCycles(dut.clk, 10)

            post_a = await verify_protocol_post_run(host, spec_a, tids_a, _crc_map_for_tids(proto, tids_a))
            post_b = await verify_protocol_post_run(host, spec_b, tids_b, _crc_map_for_tids(proto, tids_b))
            pairs_out.append(
                {
                    "pair_id": pair_id,
                    "passed": True,
                    "proto_a": {"wire": wire_a, "post": post_a},
                    "proto_b": {"wire": wire_b, "post": post_b},
                }
            )
        except Exception as exc:
            err_msg = f"{type(exc).__name__}: {exc}"
            failures.append(f"{pair_id}: {err_msg}")
            pairs_out.append(
                {
                    "pair_id": pair_id,
                    "passed": False,
                    "error": err_msg,
                    "traceback": traceback.format_exc()[-600:],
                }
            )
        finally:
            for tk in (task_a, task_b):
                if tk is not None and not tk.done():
                    tk.cancel()
            if bus is not None:
                bus.release_bank(0, 8)

    out_path.write_text(
        json.dumps({"interior": interior_out, "pairs": pairs_out}, indent=2) + "\n",
        encoding="utf-8",
    )

    if failures:
        summary = "\n".join(failures[:15])
        raise AssertionError(f"{len(failures)} live RTL failure(s):\n{summary}")
