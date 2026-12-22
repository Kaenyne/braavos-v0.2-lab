"""cocotb helpers: drive the CHRONOS host SPI port like the RP2350 loader does."""

import os
import sys

from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sw"))

from chronos import regs as R  # noqa: E402

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


class Host:
    def __init__(self, dut, half=6):
        self.dut = dut
        self.half = half
        self.ui = 1 << CSN          # CS idle high, SCK low
        dut.ui_in.value = self.ui

    def _set(self, bit, v):
        if v:
            self.ui |= 1 << bit
        else:
            self.ui &= ~(1 << bit)
        self.dut.ui_in.value = self.ui

    def set_inputs(self, value5):
        """Drive the protocol inputs ui[4:0]."""
        self.ui = (self.ui & ~0x1F) | (value5 & 0x1F)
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

    async def write(self, addr, words):
        if isinstance(words, int):
            words = [words]
        data = [0x02, addr >> 8, addr & 0xFF]
        for w in words:
            data += [(w >> 8) & 0xFF, w & 0xFF]
        await self.xfer(data)

    async def read(self, addr, n=1):
        rx = await self.xfer([0x03, addr >> 8, addr & 0xFF, 0] + [0] * (2 * n))
        d = rx[4:]
        words = [(d[2 * i] << 8) | d[2 * i + 1] for i in range(n)]
        return words[0] if n == 1 else words

    async def load_bits(self, e, prog):
        await self.write(R.BANK_BASE + R.STORE_WORDS * e + prog.origin, prog.words)

    async def setup_engine(self, e, prog, div, shift=0, code=0, lanecfg=0, lanein0=0, lanein1=0,
                           sscfg=0, frac=0):
        await self.load_bits(e, prog)
        await self.write(R.eng(e, R.E_START), [prog.start, (prog.wrap_target << 8) | prog.wrap,
                                               div, frac, shift, code, lanecfg, lanein0, lanein1, sscfg])


async def reset(dut, period_ns=16.668):
    cocotb_clock = Clock(dut.clk, period_ns, unit="ns")
    import cocotb
    cocotb.start_soon(cocotb_clock.start())
    dut.ena.value = 1
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return Host(dut)
