"""
BRAAVOS v0.2 VLIW Protocol Compiler — Live RTL Closed-Loop Verification Suite.

Compiles all 6 declarative `.bproto` protocol specifications through the 5-pass
compiler and executes EVERY compiled binary live on `tt_um_lucasew0_braavos_v02`
+ real IHP behavioral SRAM macros (`RM_IHPSG13_1P_512x16_c2_bm_bist`) in
`iverilog` + `cocotb`:

  1. uart_fd.bproto         — Full-duplex UART TX+RX @ 115200 baud AND 1.500 Mbps
  2. spi_mode0.bproto       — Full-duplex SPI Mode 0 (strictly 0 power-on CS/SCLK glitches)
  3. eth_10baset_fd.bproto  — Simultaneous full-duplex 10.000 Mbps 10BASE-T Ethernet +
                              auto [0,1,2] wheel + dual live IEEE 802.3 CRC-32
  4. ws2812b.bproto         — 800.000 kHz WS2812B NeoPixel RGB LEDs (0.00 ns timing error
                              on T0H/T0L/T1H/T1L + >50 us reset latch)
  5. arm_swd.bproto         — Half-duplex ARM SWD DPIDR read (0 bus contention cycles,
                              3b ACK, 32b IDCODE, parity, dynamic OE turnaround)
  6. i2c_tcam_clc.bproto    — I2C Controller + Target with compiler-synthesized Pin-CLC
                              STOP/START LUT4s, compiler-synthesized 1-cycle TCAM ACK rules,
                              and strictly 0 open-drain `!(oe & out)` violations
"""

from __future__ import annotations

import os
import sys
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

_COMP_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_COMP_DIR)
_REPO_ROOT = os.path.dirname(_V02_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
_EX_DIR = os.path.join(_COMP_DIR, "examples")
for _p in (_REPO_ROOT, _SW_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler import CompiledProtocol, compile_file  # noqa: E402

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


class V02Host:
    """Bit-banged Host SPI Master matching `src/braavos_host_spi.v`."""

    def __init__(self, dut, half: int = 4):
        self.dut = dut
        self.half = half
        self.ui = 1 << CSN
        dut.ui_in.value = self.ui

    def _set(self, bit: int, val: int):
        if val:
            self.ui |= 1 << bit
        else:
            self.ui &= ~(1 << bit)
        self.dut.ui_in.value = self.ui

    async def xfer(self, data):
        clk = self.dut.clk
        out = []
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

    async def write(self, addr: int, words):
        await self.xfer(L.encode_write_frame(addr, words))

    async def read(self, addr: int, n: int = 1):
        rx = await self.xfer(L.encode_read_frame(addr, n))
        words = L.decode_read_frame(rx, n)
        return words[0] if n == 1 else words

    async def load_compiled(self, proto: CompiledProtocol, start: bool = False):
        """Load a `CompiledProtocol` in glitch-free order (T_LANECFG before PINSEL)."""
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


async def reset_dut(dut, period_ns: float = 16.668) -> V02Host:
    cocotb.start_soon(Clock(dut.clk, period_ns, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.uio_ext_oe.value = 0
    dut.uio_ext_val.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return V02Host(dut)


def decode_uart_waveform(samples, clocks_per_bit: int, n_bytes: int):
    decoded = []
    idx = 0
    n = len(samples)
    while idx < n and len(decoded) < n_bytes:
        if samples[idx] == 0:
            start_mid = idx + clocks_per_bit // 2
            assert start_mid < n and samples[start_mid] == 0, f"UART start glitch at {idx}"
            byte = 0
            for b in range(8):
                mid = idx + int((1.5 + b) * clocks_per_bit)
                assert mid < n, f"UART trace truncated at byte {len(decoded)} bit {b}"
                byte |= (samples[mid] & 1) << b
            stop_mid = idx + int(9.5 * clocks_per_bit)
            assert stop_mid < n and samples[stop_mid] == 1, f"UART stop framing error at {idx}"
            decoded.append(byte)
            idx += 10 * clocks_per_bit - clocks_per_bit // 4
        else:
            idx += 1
    return decoded


async def _run_uart_check(dut, baud: int, tx_bytes, rx_bytes, expected_wheel=None):
    host = await reset_dut(dut)
    proto = compile_file(
        os.path.join(_EX_DIR, "uart_fd.bproto"),
        bitrate_override=baud,
        strict_rate_tol_pct=2.0,
    )
    if expected_wheel is None:
        expected_wheel = [0, 1, 2, 3]
    assert proto.wheel == expected_wheel, f"expected wheel {expected_wheel}, got {proto.wheel}"
    clks_per_bit = proto.metadata["clocks_per_bit"]

    await host.load_compiled(proto, start=False)
    # Verify idle TX HIGH before starting (0 power-on glitch)
    assert (int(dut.uio_oe.value) & 1) == 1 and (int(dut.uio_out.value) & 1) == 1

    # Queue TX bytes and start both threads simultaneously
    for b in tx_bytes:
        await host.write(D.thr_csr(0, D.T_TXDATA), b)
    await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

    # Drive external RX bytes on uio[1] simultaneously while capturing TX on uio[0]!
    tx_trace = []
    done_flag = [False]

    async def drive_rx_peer():
        await ClockCycles(dut.clk, clks_per_bit)
        for byte in rx_bytes:
            bits = [0] + [(byte >> i) & 1 for i in range(8)] + [1]
            for bit in bits:
                dut.uio_ext_low.value = 0 if bit else (1 << 1)
                await ClockCycles(dut.clk, clks_per_bit)
        dut.uio_ext_low.value = 0
        await ClockCycles(dut.clk, clks_per_bit * 2)
        done_flag[0] = True

    cocotb.start_soon(drive_rx_peer())
    max_clks = clks_per_bit * (10 * max(len(tx_bytes), len(rx_bytes)) + 6)
    for _ in range(max_clks):
        await RisingEdge(dut.clk)
        tx_trace.append(int(dut.uio_out.value) & 1)
        if done_flag[0] and len(tx_trace) > clks_per_bit * (10 * len(tx_bytes) + 2):
            break

    decoded_tx = decode_uart_waveform(tx_trace, clks_per_bit, len(tx_bytes))
    assert decoded_tx == list(tx_bytes), f"UART@{baud} TX mismatch: {decoded_tx} != {tx_bytes}"

    rx_got = []
    for _ in rx_bytes:
        w = await host.read(D.thr_csr(1, D.T_RXDATA))
        rx_got.append(w & 0xFF)
    assert rx_got == list(rx_bytes), f"UART@{baud} RX mismatch: {rx_got} != {rx_bytes}"


# =============================================================================
# 1. UART Full-Duplex (115200 baud, 1.200 Mbps exact-rate L=5, AND 1.500 Mbps)
# =============================================================================
@cocotb.test()
async def test_01_compiled_uart_115200(dut):
    """Compiled `uart_fd.bproto` full-duplex 115200 baud TX + RX live on RTL."""
    await _run_uart_check(dut, baud=115200, tx_bytes=[0x55, 0xA3], rx_bytes=[0xC7, 0x39])


@cocotb.test()
async def test_02_compiled_uart_1500k(dut):
    """Compiled `uart_fd.bproto` (bitrate=1.5 Mbps) full-duplex TX + RX live on RTL."""
    await _run_uart_check(dut, baud=1_500_000, tx_bytes=[0x5A, 0x0F, 0xE1], rx_bytes=[0x96, 0x3C, 0x42])


@cocotb.test()
async def test_02b_compiled_uart_1200k(dut):
    """Compiled `uart_fd.bproto` (bitrate=1.2 Mbps = 50 clks/bit, auto L=5 wheel [0,1,2,3,2]) live on RTL."""
    await _run_uart_check(
        dut,
        baud=1_200_000,
        tx_bytes=[0x55, 0xA3],
        rx_bytes=[0x80, 0x3C],
        expected_wheel=[0, 1, 2, 3, 2],
    )


# =============================================================================
# 2. SPI Mode 0 (Full-Duplex, Strictly Zero Power-On Glitch)
# =============================================================================
@cocotb.test()
async def test_03_compiled_spi_mode0(dut):
    """Compiled `spi_mode0.bproto` full-duplex SPI Mode 0 with zero power-on glitch."""
    host = await reset_dut(dut)
    proto = compile_file(os.path.join(_EX_DIR, "spi_mode0.bproto"))
    assert proto.wheel == [0, 1, 2, 3]
    assert proto.threads[0].insn_count == 6

    # Monitor CS (uio[3]) and SCLK (uio[1]) across loading for zero power-on glitches
    glitches = []
    loading = [True]

    async def monitor_poweron():
        while loading[0]:
            await RisingEdge(dut.clk)
            oe = int(dut.uio_oe.value)
            out = int(dut.uio_out.value)
            if (oe >> 3) & 1:
                if ((out >> 3) & 1) == 0:
                    glitches.append("CS_N glitched low during config")
            if (oe >> 1) & 1:
                if ((out >> 1) & 1) == 1:
                    glitches.append("SCLK glitched high during config")

    cocotb.start_soon(monitor_poweron())
    await host.load_compiled(proto, start=False)
    await ClockCycles(dut.clk, 10)
    loading[0] = False
    assert not glitches, f"SPI power-on glitches detected: {glitches}"

    # Verify idle state before start: CS=1, SCLK=0
    assert ((int(dut.uio_out.value) >> 3) & 1) == 1
    assert ((int(dut.uio_out.value) >> 1) & 1) == 0

    tx_data = [0x9F, 0xA5, 0x3C]
    miso_data = [0xEF, 0x40, 0x18]
    for b in tx_data:
        await host.write(D.thr_csr(0, D.T_TXDATA), b)

    # Full-duplex SPI Mode 0 slave peer on uio[0]=MOSI, uio[1]=SCLK, uio[2]=MISO, uio[3]=CS
    captured_mosi = []
    active = [True]

    async def spi_slave():
        byte_idx = 0
        bit_idx = 7
        cur_mosi = 0
        prev_sclk = 0
        # Pre-load first MISO MSB (CPHA=0)
        cur_miso_bit = (miso_data[0] >> 7) & 1
        dut.uio_ext_low.value = 0 if cur_miso_bit else (1 << 2)
        while active[0]:
            await RisingEdge(dut.clk)
            out = int(dut.uio_out.value)
            cs = (out >> 3) & 1
            sclk = (out >> 1) & 1
            mosi = out & 1
            if cs == 0:
                if prev_sclk == 0 and sclk == 1:
                    cur_mosi = (cur_mosi << 1) | mosi
                elif prev_sclk == 1 and sclk == 0:
                    bit_idx -= 1
                    if bit_idx < 0:
                        captured_mosi.append(cur_mosi)
                        cur_mosi = 0
                        byte_idx += 1
                        bit_idx = 7
                    if byte_idx < len(miso_data):
                        b = (miso_data[byte_idx] >> bit_idx) & 1
                        dut.uio_ext_low.value = 0 if b else (1 << 2)
            prev_sclk = sclk
        dut.uio_ext_low.value = 0

    cocotb.start_soon(spi_slave())
    await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

    for _ in range(400):
        await ClockCycles(dut.clk, 10)
        ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
        if (ctrl & 0x2) != 0:  # halted
            break
    active[0] = False

    assert captured_mosi == tx_data, f"SPI MOSI mismatch: {captured_mosi} != {tx_data}"
    rx_got = [(await host.read(D.thr_csr(0, D.T_RXDATA))) & 0xFF for _ in miso_data]
    assert rx_got == miso_data, f"SPI MISO mismatch: {rx_got} != {miso_data}"


# =============================================================================
# 3. 10BASE-T Ethernet Full-Duplex (10.000 Mbps + Auto [0,1,2] Wheel + Dual CRC-32)
# =============================================================================
@cocotb.test()
async def test_04_compiled_10baset_fd(dut):
    """Compiled `eth_10baset_fd.bproto` simultaneous 10.000 Mbps TX+RX + dual live CRC-32."""
    host = await reset_dut(dut)
    proto = compile_file(os.path.join(_EX_DIR, "eth_10baset_fd.bproto"))
    assert proto.wheel == [0, 1, 2], f"Expected auto [0,1,2] wheel, got {proto.wheel}"
    assert proto.threads[0].insn_count == 4
    assert proto.threads[1].insn_count == 4

    await host.load_compiled(proto, start=False)

    tx_words = [0xD555, 0x1234, 0xBEEF]
    rx_words = [0xAA55, 0xCAFE, 0x0123]
    for w in tx_words:
        await host.write(D.thr_csr(0, D.T_TXDATA), w)

    # Build reference IEEE 802.3 CRC-32 (LSB-first bytes -> raw internal CRC register = ~zlib.crc32)
    tx_bytes = b"".join(w.to_bytes(2, "little") for w in tx_words)
    rx_bytes = b"".join(w.to_bytes(2, "little") for w in rx_words)
    exp_tx_crc = (~zlib.crc32(tx_bytes)) & 0xFFFFFFFF
    exp_rx_crc = (~zlib.crc32(rx_bytes)) & 0xFFFFFFFF

    # Drive 10.000 Mbps differential Manchester on RD+(uio[4])/RD-(uio[5]) while sampling TD+/TD-!
    td_trace = []
    rx_done = [False]

    async def drive_eth_rx():
        await ClockCycles(dut.clk, 12)
        for w in rx_words:
            for bit_i in range(16):
                b = (w >> bit_i) & 1
                # Phase 1 (3 clks = 50 ns): (~b, b)
                p1_rdp, p1_rdn = 1 ^ b, b
                dut.uio_ext_low.value = ((0 if p1_rdp else 1) << 4) | ((0 if p1_rdn else 1) << 5)
                await ClockCycles(dut.clk, 3)
                # Phase 2 (3 clks = 50 ns): (b, ~b)
                p2_rdp, p2_rdn = b, 1 ^ b
                dut.uio_ext_low.value = ((0 if p2_rdp else 1) << 4) | ((0 if p2_rdn else 1) << 5)
                await ClockCycles(dut.clk, 3)
        # Clean EOF: RD+ == RD- == 0 (pull both low)
        dut.uio_ext_low.value = (1 << 4) | (1 << 5)
        await ClockCycles(dut.clk, 18)
        dut.uio_ext_low.value = 0
        rx_done[0] = True

    # Start both threads simultaneously (true full-duplex!), then drive RX frame!
    await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)
    cocotb.start_soon(drive_eth_rx())

    for _ in range(450):
        await RisingEdge(dut.clk)
        oe = int(dut.uio_oe.value)
        out = int(dut.uio_out.value)
        td_trace.append(((oe & 0x3), (out & 1), ((out >> 1) & 1)))
        if rx_done[0] and len(td_trace) > 360:
            break

    # Verify TX differential Manchester waveform: every active cycle has TD- == ~TD+, exact 6 clks/bit!
    active_tx = [(p, n) for (oe, p, n) in td_trace if oe == 0x3]
    assert len(active_tx) == 48 * 6, f"Expected 288 active TX clks (48b @ 6 clks/b), got {len(active_tx)}"
    for k, (p, n) in enumerate(active_tx):
        assert p == (1 ^ n), f"Invalid diff-Manchester state ({p},{n}) at active clk {k}"

    decoded_tx_bits = []
    for bit_k in range(48):
        p1 = active_tx[bit_k * 6 + 1]
        p2 = active_tx[bit_k * 6 + 4]
        assert p1[0] == (1 ^ p2[0]), f"Missing mid-bit Manchester transition at bit {bit_k}"
        decoded_tx_bits.append(p2[0])

    decoded_tx_words = []
    for wi in range(3):
        val = 0
        for bi in range(16):
            val |= decoded_tx_bits[wi * 16 + bi] << bi
        decoded_tx_words.append(val)
    assert decoded_tx_words == tx_words, f"10BASE-T TX mismatch: {decoded_tx_words} != {tx_words}"

    # Verify RX FIFO words + BOTH hardware CRC-32 registers!
    got_rx = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in rx_words]
    assert got_rx == rx_words, f"10BASE-T RX mismatch: {got_rx} != {rx_words}"

    crc0_lo, crc0_hi = await host.read(D.csr_addr(D.CRC0_BASE + 5), 2)
    crc1_lo, crc1_hi = await host.read(D.csr_addr(D.CRC1_BASE + 5), 2)
    got_crc0 = (crc0_hi << 16) | crc0_lo
    got_crc1 = (crc1_hi << 16) | crc1_lo
    assert got_crc0 == exp_tx_crc, f"CRC0 TX mismatch: 0x{got_crc0:08X} != 0x{exp_tx_crc:08X}"
    assert got_crc1 == exp_rx_crc, f"CRC1 RX mismatch: 0x{got_crc1:08X} != 0x{exp_rx_crc:08X}"


# =============================================================================
# 4. WS2812B 800 kHz NeoPixel RGB LEDs (0.00 ns Pulse-Width Error!)
# =============================================================================
@cocotb.test()
async def test_05_compiled_ws2812b(dut):
    """Compiled `ws2812b.bproto` 800.000 kHz PWM with 0.00 ns timing error on RTL."""
    host = await reset_dut(dut)
    proto = compile_file(os.path.join(_EX_DIR, "ws2812b.bproto"))
    assert proto.wheel == [0, 1, 2], f"Expected auto [0,1,2] wheel, got {proto.wheel}"
    assert proto.timing_reports[0].error_ns == 0.0

    await host.load_compiled(proto, start=False)

    # 2 LEDs = 48 bits = 3x 16-bit MSB-first GRB words
    leds_words = [0xAA55, 0x0FF0, 0x81C3]
    for w in leds_words:
        await host.write(D.thr_csr(0, D.T_TXDATA), w)

    await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

    # Capture DIN (uio[0]) at 60 MHz until thread halts after >50 us reset latch
    trace = []
    # 48 bits * 75 clks = 3600 clks + 3312 reset clks = ~6912 clks (+ margin)
    for _ in range(7400):
        await RisingEdge(dut.clk)
        trace.append(int(dut.uio_out.value) & 1)

    ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (ctrl & 0x2) != 0, "WS2812B thread did not halt cleanly after reset latch"

    # Parse every HIGH pulse + following LOW gap at exact 60 MHz clock resolution
    runs = []
    i = 0
    n = len(trace)
    while i < n and trace[i] == 0:
        i += 1
    while i < n:
        hi = 0
        while i < n and trace[i] == 1:
            hi += 1
            i += 1
        lo = 0
        while i < n and trace[i] == 0:
            lo += 1
            i += 1
        if hi > 0:
            runs.append((hi, lo))

    assert len(runs) == 48, f"Expected 48 WS2812B bit pulses, got {len(runs)}"
    exp_bits = []
    for w in leds_words:
        for bi in range(15, -1, -1):
            exp_bits.append((w >> bi) & 1)

    for k, ((hi, lo), bit) in enumerate(zip(runs, exp_bits)):
        if bit == 0:
            assert hi == 24, f"Bit {k} ('0') T0H={hi} clks != 24 (0.400 us)"
            if k < 47:
                assert lo == 51, f"Bit {k} ('0') T0L={lo} clks != 51 (0.850 us)"
        else:
            assert hi == 48, f"Bit {k} ('1') T1H={hi} clks != 48 (0.800 us)"
            if k < 47:
                assert lo == 27, f"Bit {k} ('1') T1L={lo} clks != 27 (0.450 us)"
    # Final trailing LOW must be > 50 us (3000 clks @ 60 MHz)
    assert runs[-1][1] >= 3000, f"Reset latch LOW={runs[-1][1]} clks < 3000 (50 us)"


# =============================================================================
# 5. ARM SWD Half-Duplex Turnaround (0 Bus Contention Cycles!)
# =============================================================================
@cocotb.test()
async def test_06_compiled_arm_swd(dut):
    """Compiled `arm_swd.bproto` DPIDR read with strictly 0 bus contention cycles."""
    host = await reset_dut(dut)
    proto = compile_file(os.path.join(_EX_DIR, "arm_swd.bproto"))
    await host.load_compiled(proto, start=False)

    req_byte = 0xA5  # Read DPIDR
    ack_bits = [1, 0, 0]  # 0b001 LSB-first = OK
    idcode = 0x2BA01477
    parity = bin(idcode).count("1") & 1
    target_bits = ack_bits + [(idcode >> i) & 1 for i in range(32)] + [parity]

    await host.write(D.thr_csr(0, D.T_TXDATA), req_byte)

    contention_cycles = []
    rx_req_bits = []
    done = [False]

    async def swd_target():
        prev_clk = 0
        clk_cnt = 0
        while not done[0]:
            await RisingEdge(dut.clk)
            if int(dut.uio_contention.value) != 0:
                contention_cycles.append(clk_cnt)
            out = int(dut.uio_out.value)
            swclk = (out >> 1) & 1
            swdio = out & 1

            # Rising edge: sample Host request bits 0..7
            if prev_clk == 0 and swclk == 1:
                if clk_cnt < 8:
                    rx_req_bits.append(swdio)
                clk_cnt += 1
            # Falling edge: drive Target bits during clocks 9..44 (after 1-clock Host->Target turnaround at clk 8!)
            elif prev_clk == 1 and swclk == 0:
                if 9 <= clk_cnt < 9 + len(target_bits):
                    b = target_bits[clk_cnt - 9]
                    dut.uio_ext_oe.value = 1 << 0
                    dut.uio_ext_val.value = b << 0
                else:
                    dut.uio_ext_oe.value = 0
                    dut.uio_ext_val.value = 0
            prev_clk = swclk
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0

    cocotb.start_soon(swd_target())
    await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

    for _ in range(300):
        await ClockCycles(dut.clk, 10)
        ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
        if (ctrl & 0x2) != 0:
            break
    done[0] = True

    assert not contention_cycles, f"ARM SWD bus contention on clocks: {contention_cycles}"
    got_req = sum((b << i) for i, b in enumerate(rx_req_bits))
    assert got_req == req_byte, f"SWD request mismatch: 0x{got_req:02X} != 0x{req_byte:02X}"

    w_ack = await host.read(D.thr_csr(0, D.T_RXDATA))
    w_lo = await host.read(D.thr_csr(0, D.T_RXDATA))
    w_hi = await host.read(D.thr_csr(0, D.T_RXDATA))
    w_par = await host.read(D.thr_csr(0, D.T_RXDATA))

    got_ack = (w_ack >> 13) & 0x7
    got_id = ((w_hi & 0xFFFF) << 16) | (w_lo & 0xFFFF)
    got_par = (w_par >> 15) & 1
    assert got_ack == 0b001, f"SWD ACK mismatch: 0b{got_ack:03b}"
    assert got_id == idcode, f"SWD IDCODE mismatch: 0x{got_id:08X} != 0x{idcode:08X}"
    assert got_par == parity, f"SWD parity mismatch: {got_par} != {parity}"


# =============================================================================
# 6. I2C Controller + Target with Synthesized Pin-CLC STOP LUT4 & 1-Cycle TCAM ACK
# =============================================================================
@cocotb.test()
async def test_07_compiled_i2c_tcam_clc(dut):
    """Compiled `i2c_tcam_clc.bproto`: Pin-CLC STOP trap + 1-cyc TCAM ACK + 0 OD violations."""
    host = await reset_dut(dut)
    proto = compile_file(os.path.join(_EX_DIR, "i2c_tcam_clc.bproto"))
    assert len(proto.clcs) == 2
    assert len(proto.tcam_rules) == 3

    await host.load_compiled(proto, start=False)

    # Queue 3 I2C bytes on Controller (T0): address 0xA0 (0x50 write) + data 0x5A, 0xC3
    tx_bytes = [0xA0, 0x5A, 0xC3]
    for b in tx_bytes:
        await host.write(D.thr_csr(0, D.T_TXDATA), b)

    # Monitor EVERY 60 MHz clock for strict open-drain safety on SDA(0) & SCL(1): !(oe & out)
    od_violations = []
    monitoring = [True]

    async def monitor_od():
        cyc = 0
        while monitoring[0]:
            await RisingEdge(dut.clk)
            oe = int(dut.uio_oe.value) & 0x3
            out = int(dut.uio_out.value) & 0x3
            if (oe & out) != 0:
                od_violations.append((cyc, oe, out))
            cyc += 1

    cocotb.start_soon(monitor_od())
    await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

    for _ in range(300):
        await ClockCycles(dut.clk, 30)
        ctrl0 = await host.read(D.thr_csr(0, D.T_CTRL))
        if (ctrl0 & 0x2) != 0:  # Controller halted after STOP
            break
    await ClockCycles(dut.clk, 40)
    monitoring[0] = False

    assert not od_violations, f"Open-drain push-pull-high violations: {od_violations[:5]}"

    # 1. Verify Controller received hardware 1-cycle TCAM ACK (0) on ALL 3 bytes!
    acks = [(await host.read(D.thr_csr(0, D.T_RXDATA))) & 1 for _ in tx_bytes]
    assert acks == [0, 0, 0], f"Expected [0, 0, 0] TCAM ACKs, got {acks}"

    # 2. Verify Target (T1) received all 3 bytes via autopush!
    tgt_rx = [(await host.read(D.thr_csr(1, D.T_RXDATA))) & 0xFF for _ in tx_bytes]
    assert tgt_rx == tx_bytes, f"I2C Target RX mismatch: {tgt_rx} != {tx_bytes}"

    # 3. Verify synthesized Pin-CLC0 (STOP) & Pin-CLC1 (START) both latched, AND T1 trap IRQ fired!
    clc_stat = await host.read(D.csr_addr(D.CLC_STAT))
    clc_latched = (clc_stat >> 4) & 0xF
    assert (clc_latched & 0x1) != 0, f"Pin-CLC0 (I2C STOP) did not fire (clc_stat=0x{clc_stat:04X})"
    assert (clc_latched & 0x2) != 0, f"Pin-CLC1 (I2C START) did not fire (clc_stat=0x{clc_stat:04X})"

    t1_ctrl = await host.read(D.thr_csr(1, D.T_CTRL))
    assert (t1_ctrl & (1 << 7)) != 0, f"Target STOP trap bit not set (T1_CTRL=0x{t1_ctrl:04X})"
    assert (t1_ctrl & (1 << 6)) != 0, f"Target STOP handler IRQ not set (T1_CTRL=0x{t1_ctrl:04X})"

    # 4. Verify Wildcard TCAM fired Rules 0, 1, and 2 (ACK pull, ACK release, STOP auto-clear)!
    tcam_stat = await host.read(D.csr_addr(D.TCAM_STAT))
    hit_mask = tcam_stat & 0x3F
    assert (hit_mask & 0x7) == 0x7, f"Expected TCAM rules 0,1,2 hit (0x7), got hit_mask=0x{hit_mask:02X}"


# =============================================================================
# 7. Compiler v2: DPLL0 Manchester 10BASE-T RX + Ext1 Glitch Filter + CRC-32
# =============================================================================
def _build_manchester_wire_clks(words, nominal_clks_per_bit: float = 6.0, drift: float = 0.0):
    """Return per-clock (p, n) differential Manchester waveform for 16-bit LSB-first words."""
    bit_clks = nominal_clks_per_bit / (1.0 + drift)
    bits = []
    for w in words:
        for bi in range(16):
            bits.append((w >> bi) & 1)
    # Schedule half-bit transitions using exact fractional accumulator
    samples = []
    t = 0.0
    for b in bits:
        half = bit_clks * 0.5
        t_mid = t + half
        t_end = t + bit_clks
        # Phase 1: (~b, b), Phase 2: (b, ~b)
        while len(samples) < int(round(t_mid)):
            samples.append((1 ^ b, b))
        while len(samples) < int(round(t_end)):
            samples.append((b, 1 ^ b))
        t = t_end
    return samples


@cocotb.test()
async def test_08_compiled_dpll_eth_rx(dut):
    """Compiled `dpll_eth_rx.bproto`: DPLL0 Manchester RX + +1.5% drift + Ext1 maj3 + CRC-32."""
    host = await reset_dut(dut)
    proto = compile_file(os.path.join(_EX_DIR, "dpll_eth_rx.bproto"))
    assert proto.wheel == [0, 1, 2]
    assert len(proto.dplls) == 1
    assert proto.glitch_filter is not None
    assert len(proto.ext_csr_writes) >= 11

    # Hold RD+/RD- (uio[4]/uio[5]) idle low (0, 0) before enabling Ext1 & DPLL0
    dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 10)

    await host.load_compiled(proto, start=True)
    await ClockCycles(dut.clk, 12)

    # 4 words (64 bits) fit directly in T0's 4-deep RX FIFO without SPI polling stall
    payload_words = [0xD555, 0x1234, 0xBEEF, 0xCAFE]
    wire = _build_manchester_wire_clks(payload_words, nominal_clks_per_bit=6.0, drift=+0.015)

    # Inject single-cycle EMI spikes on both RD+ and RD- in the middle of steady half-bits
    spike_cycles = {25, 91, 187, 313}

    for cyc, (p, n) in enumerate(wire):
        if cyc in spike_cycles:
            p ^= 1
            n ^= 1
        dut.uio_ext_val.value = ((p & 1) << 4) | ((n & 1) << 5)
        await ClockCycles(dut.clk, 1)
    # Clean EOF: RD+ == RD- == 0 for > eof_thresh bit periods
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 80)

    ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (ctrl & 0x2) != 0, f"DPLL ETH RX thread did not halt on EOF (T_CTRL=0x{ctrl:04X})"

    got_words = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in payload_words]
    assert got_words == payload_words, f"DPLL ETH RX mismatch: {got_words} != {payload_words}"

    # Verify Ext1 glitch counter recorded the EMI spikes
    glitch_cnt = await host.read(D.csr_addr(D.EXT1_GLITCH_CNT))
    assert glitch_cnt >= len(spike_cycles), f"Expected Ext1 glitch_cnt >= {len(spike_cycles)}, got {glitch_cnt}"

    # Verify hardware IEEE 802.3 CRC-32
    payload_bytes = b"".join(w.to_bytes(2, "little") for w in payload_words)
    exp_crc = (~zlib.crc32(payload_bytes)) & 0xFFFFFFFF
    crc_lo, crc_hi = await host.read(D.csr_addr(D.CRC0_BASE + 5), 2)
    got_crc = (crc_hi << 16) | crc_lo
    assert got_crc == exp_crc, f"DPLL CRC0 mismatch: 0x{got_crc:08X} != 0x{exp_crc:08X}"


# =============================================================================
# 8. Compiler v2: Ext2 Event Crossbar + Dual-Channel Autonomous DMA + Counter
# =============================================================================
@cocotb.test()
async def test_09_compiled_xbar_dma_bridge(dut):
    """Compiled `xbar_dma_bridge.bproto`: Ext2 event wake + CH0/CH1 SRAM<->FIFO DMA + counter."""
    host = await reset_dut(dut)
    proto = compile_file(os.path.join(_EX_DIR, "xbar_dma_bridge.bproto"))
    assert proto.xbar_events == (0x0010, 0x0000)
    assert len(proto.dmas) == 2

    src_words = [0xBEEF, 0xCAFE, 0x1234, 0xA55A]
    # Pre-load source words into Byte-Engine SRAM #3 @ 0x040..0x043, clear dest @ 0x080..0x083
    await host.write(D.BE_SRAM_BASE + 0x040, src_words)
    await host.write(D.BE_SRAM_BASE + 0x080, [0, 0, 0, 0])

    await host.load_compiled(proto, start=True)

    # EXT2_DMA_STAT = {dma_busy[15], dma_done[14], dma_armed_xbar[13], 3'd0, dma_words_done[9:0]}
    for _ in range(400):
        await ClockCycles(dut.clk, 20)
        d0_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        d1_st = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
        if (d0_st & 0x4000) and (d1_st & 0x4000):
            break

    d0_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    d1_st = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    assert (d0_st & 0x4000) != 0 and (d0_st & 0x3FF) == 4, f"DMA0 did not finish (stat=0x{d0_st:04X})"
    assert (d1_st & 0x4000) != 0 and (d1_st & 0x3FF) == 4, f"DMA1 did not finish (stat=0x{d1_st:04X})"

    dst_words = await host.read(D.BE_SRAM_BASE + 0x080, 4)
    assert dst_words == src_words, f"Ext2 DMA bridge mismatch: {dst_words} != {src_words}"

    xbar_stat = await host.read(D.csr_addr(D.EXT2_XBAR_STAT))
    assert (xbar_stat & 0xFFFF) != 0, f"Expected Ext2 crossbar activity, got 0x{xbar_stat:04X}"


# =============================================================================
# 9. Compiler v2: Dual Hardware DPLL + braavos_pair Lockstep Comparator
# =============================================================================
@cocotb.test()
async def test_10_compiled_pair_lockstep_rx(dut):
    """Compiled `pair_lockstep_rx.bproto`: Dual-DPLL + braavos_pair equal pass & Fault 1 mismatch."""
    proto = compile_file(os.path.join(_EX_DIR, "pair_lockstep_rx.bproto"))
    assert proto.wheel == [0, 1, 2]
    assert len(proto.dplls) == 2
    assert proto.pair_compare == ((96 << 8) | 1)

    base_words = [0x1122, 0x3344, 0x5566, 0x7788, 0x99AA, 0xBBCC]
    bad_words = list(base_words)
    bad_words[3] ^= 0x0001

    for mode_name, words_b, exp_fault, exp_cnt in (
        ("equal", base_words, 0, len(base_words)),
        ("mismatch", bad_words, 1, 3),
    ):
        host = await reset_dut(dut)
        dut.uio_ext_oe.value = 0x0F
        dut.uio_ext_val.value = 0x00
        await ClockCycles(dut.clk, 10)

        await host.load_compiled(proto, start=True)
        await ClockCycles(dut.clk, 12)

        wire_a = _build_manchester_wire_clks(base_words, nominal_clks_per_bit=6.0, drift=+0.010)
        wire_b = _build_manchester_wire_clks(words_b, nominal_clks_per_bit=6.0, drift=-0.010)
        total_clks = max(len(wire_a), len(wire_b))

        for cyc in range(total_clks):
            pa, na = wire_a[cyc] if cyc < len(wire_a) else (0, 0)
            pb, nb = wire_b[cyc] if cyc < len(wire_b) else (0, 0)
            dut.uio_ext_val.value = (
                ((pa & 1) << 0)
                | ((na & 1) << 1)
                | ((pb & 1) << 2)
                | ((nb & 1) << 3)
            )
            await ClockCycles(dut.clk, 1)
        dut.uio_ext_val.value = 0
        await ClockCycles(dut.clk, 100)

        # PAIR_STATUS = {age[15:8], 3'b0, first_tid[4], pending[3], enabled[2], fault[1:0]}
        st, cnt, w1, w2 = await host.read(D.csr_addr(D.PAIR_STATUS), 4)
        fault = st & 0x3
        enabled = (st >> 2) & 0x1
        assert enabled == 1, f"{mode_name}: pair comparator not enabled (st=0x{st:04X})"
        assert fault == exp_fault, f"{mode_name}: expected fault={exp_fault}, got {fault} (st=0x{st:04X}, cnt={cnt})"
        assert cnt == exp_cnt, f"{mode_name}: expected count={exp_cnt}, got {cnt}"
        if exp_fault == 1:
            assert {w1, w2} == {base_words[3], bad_words[3]}, (
                f"mismatch evidence wrong: w1=0x{w1:04X}, w2=0x{w2:04X}"
            )


# =============================================================================
# 10. Compiler v2: Ext3 Autonomous Fault Fuzzer triggered by Pin-CLC
# =============================================================================
@cocotb.test()
async def test_11_compiled_auto_fuzzer_ext3(dut):
    """Compiled `.bproto` with Pin-CLC trigger + Ext3 `auto_fuzzer` injects exact 6-clk bitflip."""
    from v02.compiler import compile_protocol

    src = """
    protocol EXT3_FUZZ_DEMO {
        clock 60 MHz;
        pins {
            victim: uio[0] push_pull init=0;
            trig:   uio[1] input;
        }
        trigger rise_go = trig & !prev(trig) sustain 1;
        auto_fuzzer {
            triggers = rise_go;
            pins = victim;
            mode = bitflip;
            delay = 4 cycles;
            width = 6 cycles;
            max_shots = 1;
            arm = true;
        }
        thread holder {
            loop {
                drive victim=0;
            }
        }
    }
    """
    host = await reset_dut(dut)
    proto = compile_protocol(src)
    assert proto.auto_fuzzer is not None

    dut.uio_ext_oe.value = 1 << 1
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 8)

    await host.load_compiled(proto, start=True)
    await ClockCycles(dut.clk, 12)

    # Pulse trig rising edge on uio[1] and capture uio_out[0] every 60 MHz clock
    trace = []
    dut.uio_ext_val.value = 1 << 1
    for cyc in range(40):
        await RisingEdge(dut.clk)
        trace.append(int(dut.uio_out.value) & 1)
        if cyc == 4:
            dut.uio_ext_val.value = 0

    high_cycles = sum(trace)
    assert high_cycles == 6, f"Expected exact 6-cycle Ext3 bitflip pulse, got {high_cycles} (trace={trace})"
    # EXT3_STAT = {armed[15], delay[14], active[13], fuzz_done[12], wait_sync[11], 3'b0, shots_fired[7:0]}
    ext3_stat = await host.read(D.csr_addr(D.EXT3_STAT))
    fuzz_done = (ext3_stat >> 12) & 1
    shots_fired = ext3_stat & 0xFF
    assert fuzz_done == 1 and shots_fired == 1, (
        f"Expected Ext3 fuzz_done=1, shots_fired=1, got stat=0x{ext3_stat:04X}"
    )


# =============================================================================
# 11. Compiler v2: Synthesized 8-Slot Asymmetric Wheel [0,1,0,2,0,1,0,3] + Counter
# =============================================================================
@cocotb.test()
async def test_12_compiled_asym_4thr_wheel_and_counter(dut):
    """Compiled `asym_4thr_wheel.bproto`: auto [0,1,0,2,0,1,0,3] wheel (30/15/7.5/7.5 MHz) + counter."""
    host = await reset_dut(dut)
    proto = compile_file(os.path.join(_EX_DIR, "asym_4thr_wheel.bproto"))
    assert proto.wheel == [0, 1, 0, 2, 0, 1, 0, 3], f"Unexpected synthesized wheel: {proto.wheel}"
    assert all(r.error_ns == 0.0 for r in proto.timing_reports)

    await host.load_compiled(proto, start=False)

    # Distinct 8-bit patterns starting with 1 and ending with 1 (easy edge alignment)
    patterns = [0xAD, 0xD5, 0xB3, 0x99]
    for tid, val in enumerate(patterns):
        await host.write(D.thr_csr(tid, D.T_TXDATA), val)

    # Start capturing BEFORE writing G_CTRL so we never miss T0's first 2-clock (30 MHz) bit!
    traces = [[], [], [], []]
    capturing = [True]

    async def capture_all():
        while capturing[0]:
            await RisingEdge(dut.clk)
            out = int(dut.uio_out.value)
            for tid in range(4):
                traces[tid].append((out >> tid) & 1)

    cap_task = cocotb.start_soon(capture_all())
    await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)
    await ClockCycles(dut.clk, 200)
    capturing[0] = False
    await cap_task

    # Verify all 4 threads halted cleanly
    for tid in range(4):
        ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
        assert (ctrl & 0x2) != 0, f"T{tid} did not halt (T_CTRL=0x{ctrl:04X})"

    # Decode each thread's exact bit period (2, 4, 8, 8 clocks) from first rising edge
    expected_clks = [2, 4, 8, 8]
    for tid in range(4):
        tr = traces[tid]
        first_hi = next(i for i, v in enumerate(tr) if v == 1)
        step = expected_clks[tid]
        got_byte = 0
        for bi in range(8):
            sample_idx = first_hi + bi * step + (step // 2)
            got_byte = (got_byte << 1) | tr[sample_idx]
        assert got_byte == patterns[tid], (
            f"T{tid} (@{step} clks/bit) mismatch: 0x{got_byte:02X} != 0x{patterns[tid]:02X}"
        )

    # Also verify T3's user `counter n = 3; do { drive slow_b=1; drive slow_b=0; } while dec_nz(n);`
    # emitted 4 trailing 8-clock HIGH pulses right after the 8-bit shift!
    tr3 = traces[3]
    first_hi3 = next(i for i, v in enumerate(tr3) if v == 1)
    tail = tr3[first_hi3 + 8 * 8 :]
    pulses = []
    i = 0
    while i < len(tail):
        if tail[i] == 1:
            w = 0
            while i < len(tail) and tail[i] == 1:
                w += 1
                i += 1
            pulses.append(w)
        else:
            i += 1
    assert pulses == [8, 8, 8, 8], f"T3 counter loop pulses mismatch: {pulses} != [8, 8, 8, 8]"


# =============================================================================
# 12. Wave 8E Adversarial Bug Live RTL Regressions (BUG-8E-01, BUG-8E-02, BUG-8E-06)
# =============================================================================
def _extract_pin_transitions(trace_vals, trace_oes):
    """Collapse per-clock (val, oe) samples into deduplicated wire state transitions ('0', '1', 'Z')."""
    states = []
    for v, oe in zip(trace_vals, trace_oes):
        st = "Z" if oe == 0 else ("1" if v else "0")
        if not states or states[-1] != st:
            states.append(st)
    return states


@cocotb.test()
async def test_13_regression_bug_8e_01_repeat_break_nested_while(dut):
    """BUG-8E-01 live RTL: `break` inside `repeat` nested in `while` exits only `repeat`, matching ref_interp."""
    from v02.compiler import compile_protocol, parse_bproto
    from v02.compiler.ref_interp import interpret_protocol

    src = """
    protocol BUG_8E_01 {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; in0: uio[1] input; }
        thread t0 [mode=tx, bits=8, order=msb] {
            while tx_not_empty {
                pull;
                repeat 4 { shift_out tx; if pin_high in0 { break; } }
            }
            halt;
        }
    }
    """
    ast = parse_bproto(src)
    proto = compile_protocol(src)
    ref = interpret_protocol(ast, tx_fifos={0: [8, 249]}, pin_stimulus={"in0": 1})
    exp_tx_trans = ref.threads[0].per_pin_transitions["tx"]
    assert exp_tx_trans == ["0", "1"]

    host = await reset_dut(dut)
    dut.uio_ext_oe.value = 1 << 1
    dut.uio_ext_val.value = 1 << 1
    await ClockCycles(dut.clk, 6)

    await host.load_compiled(proto, start=False)
    await host.write(D.thr_csr(0, D.T_TXDATA), 8)
    await host.write(D.thr_csr(0, D.T_TXDATA), 249)

    vals, oes = [], []
    capturing = [True]

    async def cap():
        while capturing[0]:
            await RisingEdge(dut.clk)
            vals.append(int(dut.uio_out.value) & 1)
            oes.append(int(dut.uio_oe.value) & 1)

    t_cap = cocotb.start_soon(cap())
    await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)
    await ClockCycles(dut.clk, 120)
    capturing[0] = False
    await t_cap

    ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (ctrl & 0x2) != 0, f"BUG-8E-01 thread did not halt (T_CTRL=0x{ctrl:04X})"
    got_trans = _extract_pin_transitions(vals, oes)
    assert got_trans == exp_tx_trans, f"BUG-8E-01 RTL {got_trans} != ref {exp_tx_trans}"


@cocotb.test()
async def test_14_regression_bug_8e_02_dual_crc_pinned_pack(dut):
    """BUG-8E-02 live RTL: dual-CRC SPI TX+RX loop compiles & matches hardware CRC0 + CRC1 + RX FIFO."""
    from v02.compiler import compile_protocol, parse_bproto
    from v02.compiler.ref_interp import interpret_protocol

    src = """
    protocol BUG_8E_02 {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; ck: uio[1] push_pull init=0; din: uio[2] input; }
        crc c0 = ieee802_3 on tx(t0);
        crc c1 = crc16_usb on rx(t0);
        thread t0 [mode=txrx, bits=8, order=lsb] {
            crc_init; pull;
            drive ck=0; shift_out tx crc; drive ck=1; shift_in din crc;
            push; halt;
        }
    }
    """
    ast = parse_bproto(src)
    proto = compile_protocol(src)
    ref = interpret_protocol(ast, tx_fifos={0: [0xA5]}, pin_stimulus={"din": 1})

    host = await reset_dut(dut)
    dut.uio_ext_oe.value = 1 << 2
    dut.uio_ext_val.value = 1 << 2
    await ClockCycles(dut.clk, 6)

    await host.load_compiled(proto, start=False)
    await host.write(D.thr_csr(0, D.T_TXDATA), 0xA5)
    await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)
    await ClockCycles(dut.clk, 80)

    ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (ctrl & 0x2) != 0, f"BUG-8E-02 thread did not halt (T_CTRL=0x{ctrl:04X})"
    rx_word = await host.read(D.thr_csr(0, D.T_RXDATA))
    assert [rx_word] == ref.threads[0].rx_fifo, f"BUG-8E-02 RX mismatch: {[rx_word]} != {ref.threads[0].rx_fifo}"

    c0_lo, c0_hi = await host.read(D.csr_addr(D.CRC0_BASE + 5), 2)
    c1_lo = await host.read(D.csr_addr(D.CRC1_BASE + 5))
    assert ((c0_hi << 16) | c0_lo) == ref.threads[0].crc_values["c0"]
    assert c1_lo == ref.threads[0].crc_values["c1"]


@cocotb.test()
async def test_15_regression_bug_8e_06_oe_drv_exposes_staged_out(dut):
    """BUG-8E-06 live RTL: `tristate l0; drive l0=1; shift_in in1; enable_oe l0; shift_out l0;` emits ['0','Z','1','0']."""
    from v02.compiler import compile_protocol, parse_bproto
    from v02.compiler.ref_interp import interpret_protocol

    src = """
    protocol BUG_8E_06 {
        clock 60 MHz;
        pins { l0: uio[0] push_pull init=0; in1: uio[1] input; }
        thread t0 [mode=txrx, bits=8, order=msb] {
            pull;
            tristate l0;
            drive l0=1;
            shift_in in1;
            enable_oe l0;
            shift_out l0;
            push; halt;
        }
    }
    """
    ast = parse_bproto(src)
    proto = compile_protocol(src)
    ref = interpret_protocol(ast, tx_fifos={0: [0]}, pin_stimulus={"in1": 1})
    exp_l0_trans = ref.threads[0].per_pin_transitions["l0"]
    assert exp_l0_trans == ["0", "Z", "1", "0"]

    host = await reset_dut(dut)
    dut.uio_ext_oe.value = 1 << 1
    dut.uio_ext_val.value = 1 << 1
    await ClockCycles(dut.clk, 6)

    await host.load_compiled(proto, start=False)
    await host.write(D.thr_csr(0, D.T_TXDATA), 0)

    vals, oes = [], []
    capturing = [True]

    async def cap():
        while capturing[0]:
            await RisingEdge(dut.clk)
            vals.append(int(dut.uio_out.value) & 1)
            oes.append(int(dut.uio_oe.value) & 1)

    t_cap = cocotb.start_soon(cap())
    await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)
    await ClockCycles(dut.clk, 80)
    capturing[0] = False
    await t_cap

    ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (ctrl & 0x2) != 0, f"BUG-8E-06 thread did not halt (T_CTRL=0x{ctrl:04X})"
    got_trans = _extract_pin_transitions(vals, oes)
    assert got_trans == exp_l0_trans, f"BUG-8E-06 RTL {got_trans} != ref {exp_l0_trans}"


@cocotb.test()
async def test_16_regression_lane1_staged_hiz_two_pins_no_early_oe(dut):
    """Live RTL: two init=hiz push_pull pins (`a` Lane 0, `b` Lane 1) MUST transition ZZ -> 1Z -> 11 (0 early drive on b)."""
    from v02.compiler import compile_protocol, parse_bproto
    from v02.compiler.ref_interp import interpret_protocol

    src = """
    protocol P {
        clock 60 MHz;
        pins {
            a: uio[0] push_pull init=hiz;
            b: uio[1] push_pull init=hiz;
        }
        thread t [mode=tx, bits=1, div=0] {
            drive a=1; drive b=1; delay 4 ticks;
            enable_oe a; delay 4 ticks;
            enable_oe b; delay 4 ticks; halt;
        }
    }
    """
    ast = parse_bproto(src)
    proto = compile_protocol(src)
    ref = interpret_protocol(ast)
    assert proto.threads[0].lane_map == {0: "a", 1: "b"}
    assert ref.threads[0].per_pin_transitions["a"] == ["Z", "1"]
    assert ref.threads[0].per_pin_transitions["b"] == ["Z", "1"]

    host = await reset_dut(dut)
    await host.load_compiled(proto, start=False)

    ab_states = []
    a_vals, a_oes = [], []
    b_vals, b_oes = [], []
    capturing = [True]

    async def cap():
        while capturing[0]:
            await RisingEdge(dut.clk)
            out_v = int(dut.uio_out.value)
            oe_v = int(dut.uio_oe.value)
            a_o, a_e = (out_v >> 0) & 1, (oe_v >> 0) & 1
            b_o, b_e = (out_v >> 1) & 1, (oe_v >> 1) & 1
            a_vals.append(a_o)
            a_oes.append(a_e)
            b_vals.append(b_o)
            b_oes.append(b_e)
            st_a = str(a_o) if a_e else "Z"
            st_b = str(b_o) if b_e else "Z"
            ab_states.append(st_a + st_b)

    t_cap = cocotb.start_soon(cap())
    await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)
    await ClockCycles(dut.clk, 120)
    capturing[0] = False
    await t_cap

    ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (ctrl & 0x2) != 0, f"Lane-1 staged Hi-Z witness did not halt (T_CTRL=0x{ctrl:04X})"

    # Run-length compress observed 2-pin states across the full run
    rle = []
    for st in ab_states:
        if not rle or rle[-1][0] != st:
            rle.append([st, 1])
        else:
            rle[-1][1] += 1

    seq = [s for s, _ in rle]
    dut._log.info(f"Two-staged-pins live RTL RLE: {rle}")

    assert seq == ["ZZ", "1Z", "11"], f"Expected exact ZZ -> 1Z -> 11 pin sequence, got {rle}"
    assert "Z1" not in seq, f"Early drive on Lane-1 pin b detected: {rle}"
    # 1Z must hold for 4 ticks (16..20 60 MHz clocks on the 4-slot default wheel)
    dur_1z = rle[1][1]
    assert 16 <= dur_1z <= 20, f"Expected 1Z hold of 16..20 clocks, got {dur_1z} in {rle}"

    assert _extract_pin_transitions(a_vals, a_oes) == ["Z", "1"]
    assert _extract_pin_transitions(b_vals, b_oes) == ["Z", "1"]


@cocotb.test()
async def test_17_regression_repeat_multi_at_rate_no_lost_pulses(dut):
    """Live RTL: verify BOTH `FLOW_RPT` loop-padding fixes on frozen RTL.

    Witness A: `repeat 5 { at_rate 1 MHz { drive sck=1; } at_rate 1 MHz { drive sck=0; } }`
               with `step_rate=60 MHz` -> 10 exact edges, 60 clocks apart (0 lost pulses).
    Witness B: `repeat 6 { at_rate 1176470.588 Hz { toggle sig; } }` (51-clk target) on
               `wheel_override=[0,1,2,3]` with `strict_rate_tol_pct=2.0` -> exact 52-clk bit spacing.
    """
    from v02.compiler import compile_protocol

    # ------------------------------------------------------------------
    # Witness A: Two-step `repeat { at_rate 1 MHz; at_rate 1 MHz }` -> 10 edges, 60 clks apart
    # ------------------------------------------------------------------
    src_a = """
    protocol RPT_MULTI_AT_RATE_LIVE {
        clock 60 MHz;
        pins { sck: uio[0] push_pull init=0; }
        thread main [step_rate=60 MHz] {
            repeat 5 {
                at_rate 1 MHz { drive sck = 1; }
                at_rate 1 MHz { drive sck = 0; }
            }
            halt;
        }
    }
    """
    proto_a = compile_protocol(src_a)

    host = await reset_dut(dut)
    await host.load_compiled(proto_a, start=False)

    sck_samples = []
    capturing_a = [True]

    async def cap_a():
        while capturing_a[0]:
            await RisingEdge(dut.clk)
            sck_samples.append(int(dut.uio_out.value) & 1)

    t_cap_a = cocotb.start_soon(cap_a())
    await host.write(D.csr_addr(D.G_CTRL), proto_a.thread_mask)
    await ClockCycles(dut.clk, 750)
    capturing_a[0] = False
    await t_cap_a

    ctrl_a = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (ctrl_a & 0x2) != 0, f"Witness A thread did not halt (T_CTRL=0x{ctrl_a:04X})"

    edges_a = [
        cyc
        for cyc in range(1, len(sck_samples))
        if sck_samples[cyc] != sck_samples[cyc - 1]
    ]
    deltas_a = [edges_a[i + 1] - edges_a[i] for i in range(len(edges_a) - 1)]
    dut._log.info(f"Witness A live RTL: {len(edges_a)} edges, deltas={deltas_a}")
    assert len(edges_a) == 10, f"Witness A lost pulses: expected 10 edges, got {len(edges_a)} ({edges_a})"
    assert all(d == 60 for d in deltas_a), f"Witness A expected 60-clk spacing, got {deltas_a}"

    # ------------------------------------------------------------------
    # Witness B: 51-clk strict-tolerance `repeat 6 { at_rate ... { toggle sig; } }` on [0,1,2,3] -> 52 clks
    # ------------------------------------------------------------------
    src_b = """
    protocol RPT_STRICT_51CLK_LIVE {
        clock 60 MHz;
        pins { sig: uio[0] push_pull init=0; }
        thread main [step_rate=60 MHz] {
            repeat 6 {
                at_rate 1176470.588 Hz {
                    toggle sig;
                }
            }
            halt;
        }
    }
    """
    proto_b = compile_protocol(src_b, wheel_override=[0, 1, 2, 3], strict_rate_tol_pct=2.0)
    assert proto_b.timing_reports[0].achieved_cycles == 52

    host = await reset_dut(dut)
    await host.load_compiled(proto_b, start=False)

    sig_samples = []
    capturing_b = [True]

    async def cap_b():
        while capturing_b[0]:
            await RisingEdge(dut.clk)
            sig_samples.append(int(dut.uio_out.value) & 1)

    t_cap_b = cocotb.start_soon(cap_b())
    await host.write(D.csr_addr(D.G_CTRL), proto_b.thread_mask)
    await ClockCycles(dut.clk, 450)
    capturing_b[0] = False
    await t_cap_b

    ctrl_b = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (ctrl_b & 0x2) != 0, f"Witness B thread did not halt (T_CTRL=0x{ctrl_b:04X})"

    edges_b = [
        cyc
        for cyc in range(1, len(sig_samples))
        if sig_samples[cyc] != sig_samples[cyc - 1]
    ]
    deltas_b = [edges_b[i + 1] - edges_b[i] for i in range(len(edges_b) - 1)]
    dut._log.info(f"Witness B live RTL: {len(edges_b)} edges, deltas={deltas_b}")
    assert len(edges_b) == 6, f"Witness B expected 6 edges, got {len(edges_b)}"
    assert all(d == 52 for d in deltas_b), f"Witness B expected 52-clk spacing on [0,1,2,3], got {deltas_b}"


