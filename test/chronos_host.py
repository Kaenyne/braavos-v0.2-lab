"""cocotb helpers: drive the CHRONOS host SPI port like the RP2350 loader does."""

import os
import random
import sys

from cocotb.clock import Clock
from cocotb.handle import Force, HierarchyObject, Release
from cocotb.triggers import ClockCycles, FallingEdge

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


_powered_up = False


async def _power_up(dut):
    """Gate level only: start every flop and latch at a random 0/1, as silicon does, instead of X.

    Gates can hide a synchronous reset behind logic that a simulator cannot resolve from X
    (a & ~a reads X, not 0), so a flop that resets in silicon could stay X forever.
    Flops are held for one clock edge. Latches are held until reset has settled, because the
    unwritten program words feed the logic around those flops."""
    rng = random.Random(int(os.environ.get("POWERUP_SEED", "1")))
    cells = [c for c in dut.user_project if isinstance(c, HierarchyObject)]
    flops = [c.Q for c in cells if "_dfrb" in c._def_name]
    latches = [c.Q for c in cells if "_dlh" in c._def_name]
    assert flops and latches, "no flops or latches found in the gate-level netlist"
    for q in flops + latches:
        q.value = Force(rng.getrandbits(1))
    await ClockCycles(dut.clk, 2, FallingEdge)
    for q in flops:
        q.value = Release()
    await ClockCycles(dut.clk, 6, FallingEdge)
    for q in latches:
        q.value = Release()
    dut._log.info(f"power-up: {len(flops)} flops and {len(latches)} latches started at random values")


async def reset(dut, period_ns=16.668):
    global _powered_up
    cocotb_clock = Clock(dut.clk, period_ns, unit="ns")
    import cocotb
    cocotb.start_soon(cocotb_clock.start())
    dut.ena.value = 1
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.rst_n.value = 0
    if os.environ.get("GATES") == "yes" and not _powered_up:
        _powered_up = True
        await _power_up(dut)
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return Host(dut)
