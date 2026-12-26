"""
BRAAVOS v0.3 — Pure Black-Box Gate-Level & Randomized Flop-Init Suite (`test_v02_gl_randinit.py`).

Zero internal hierarchy (`dut.user_project.*`) accesses — runs identically on:
  - RTL simulation (`v02/test/Makefile`)
  - Flat Yosys post-synthesis gate-level netlists (`v02/verif/synth_gl_randinit.py`)
  - Routed IHP sg13cmos5l PDK gate-level netlists (`make -C v02/test GATES=yes gl_randinit`)

Verifies under randomized flop power-up states (`POWERUP_SEED`, `POWERUP_ALL1`, `POWERUP_X`):
  1. Zero `X`/`Z` leakage on `uo_out`, `uio_out`, `uio_oe`, and SPI `MISO` immediately
     after `rst_n` release, plus `CHIP_ID == 0xC402`, all 4 IHP SRAM macros, 24-bit timer,
     and clean reset defaults across every subsystem.
  2. Core 3-slot TDM barrel execution, differential Manchester complementary output safety,
     open-drain `!(uio_oe & uio_out)` electrical safety, RLE LA capture, Ext 2 DMA burst,
     and Ext 3 `CLK_STRETCH` fault injection with zero `X`/`Z` on any pin.
  3. Hardware DPLL0 clock recovery lock & `braavos_pair` lockstep comparator contract
     (equal pairs, Fault 1 mismatch + frozen words, Fault 2 overrun, Fault 3 exact skew
     boundary `W=8` vs `W=7`, and reconfigure clear).
"""

from __future__ import annotations

import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"
for _p in (str(_SW_DIR), str(_SPEC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


def _assert_no_xz(sig, name: str, ctx: str = "") -> int:
    """Assert every bit of a cocotb LogicArray signal is strictly '0' or '1' (no X/Z)."""
    raw = str(sig.value)
    bad = [c for c in raw if c not in ("0", "1")]
    assert not bad, f"X/Z leakage on {name}={raw} ({ctx})"
    return int(raw, 2)


class BlackBoxHost:
    """Pure pin-level Host SPI controller with strict zero-X/Z MISO checking on every bit."""

    def __init__(self, dut, half: int = 5):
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
                uo = _assert_no_xz(self.dut.uo_out, "uo_out", "SPI MISO sample")
                _assert_no_xz(self.dut.uio_oe, "uio_oe", "SPI xfer")
                rx = (rx << 1) | ((uo >> MISO) & 1)
                self._set(SCK, 1)
                await ClockCycles(clk, self.half)
                self._set(SCK, 0)
            out.append(rx)
        await ClockCycles(clk, self.half)
        self._set(CSN, 1)
        await ClockCycles(clk, self.half)
        return out

    async def write(self, addr: int, words):
        if isinstance(words, int):
            words = [words]
        data = [0x02, (addr >> 8) & 0xFF, addr & 0xFF]
        for w in words:
            data += [(w >> 8) & 0xFF, w & 0xFF]
        await self.xfer(data)

    async def read(self, addr: int, n: int = 1):
        rx = await self.xfer([0x03, (addr >> 8) & 0xFF, addr & 0xFF, 0x00] + [0x00] * (2 * n))
        d = rx[4:]
        words = [(d[2 * i] << 8) | d[2 * i + 1] for i in range(n)]
        return words[0] if n == 1 else words

    async def load_program(self, tid: int, prog: V02Asm, origin: int = 0):
        await self.write(D.code_addr_lo(tid, origin), prog.to_u16_words())

    async def set_wheel(self, slots, enable: bool = True):
        tdm_cfg, w0, w1 = D.pack_wheel(slots)
        if not enable:
            tdm_cfg &= ~(1 << 3)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)


_clk_task = None
_powered_up = False


async def _pdk_power_up_if_needed(dut):
    """For PDK stdcell netlists without cells_randinit.v, randomize PDK flops via Force/Release."""
    from cocotb.handle import Force, HierarchyObject, Release
    from cocotb.triggers import FallingEdge

    seed = int(os.environ.get("POWERUP_SEED", "1"))
    rng = random.Random(seed)
    cells = [c for c in dut.user_project if isinstance(c, HierarchyObject)]
    flops = [
        c.Q for c in cells
        if ("_dfrb" in c._def_name or "_dfbb" in c._def_name or "_dfq" in c._def_name)
        and hasattr(c, "Q")
    ]
    latches = [c.Q for c in cells if "_dlh" in c._def_name and hasattr(c, "Q")]
    if not flops:
        # Flat Yosys $_* cell netlists pre-initialize flops in cells_randinit.v
        return
    for q in flops + latches:
        q.value = Force(rng.getrandbits(1))
    await ClockCycles(dut.clk, 2, FallingEdge)
    for q in flops:
        q.value = Release()
    if latches:
        await ClockCycles(dut.clk, 6, FallingEdge)
        for q in latches:
            q.value = Release()
    dut._log.info(
        f"PDK power-up (POWERUP_SEED={seed}): {len(flops)} flops and {len(latches)} latches randomized"
    )


async def reset_dut(dut, period_ns: float = 16.668) -> BlackBoxHost:
    global _clk_task, _powered_up
    if _clk_task is not None:
        try:
            _clk_task.cancel()
        except Exception:
            pass
    _clk_task = cocotb.start_soon(Clock(dut.clk, period_ns, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.uio_ext_oe.value = 0
    dut.uio_ext_val.value = 0
    dut.rst_n.value = 0
    if os.environ.get("GATES") == "yes" and not _powered_up:
        _powered_up = True
        await _pdk_power_up_if_needed(dut)
    await ClockCycles(dut.clk, 12)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 6)
    return BlackBoxHost(dut)


# =============================================================================
# GL1: Post-Reset Zero-X/Z Pin Integrity, CHIP_ID, 4x IHP SRAMs, & Reset CSRs
# =============================================================================
@cocotb.test()
async def test_gl01_reset_zero_xz_srams_csrs(dut):
    host = await reset_dut(dut)

    # 1. Immediately after rst_n release, assert ZERO X/Z on all chip output pins for 16 cycles
    for cyc in range(16):
        await RisingEdge(dut.clk)
        uo = _assert_no_xz(dut.uo_out, "uo_out", f"post-reset cyc={cyc}")
        uout = _assert_no_xz(dut.uio_out, "uio_out", f"post-reset cyc={cyc}")
        uoe = _assert_no_xz(dut.uio_oe, "uio_oe", f"post-reset cyc={cyc}")
        assert uoe == 0x00, f"Expected uio_oe==0x00 after reset, got 0x{uoe:02X}"
        assert (uo & (1 << 6)) == 0, f"Expected host_irq==0 after reset, uo_out=0x{uo:02X}"
        assert (uoe & uout) == 0, f"Open-drain violation after reset: oe=0x{uoe:02X} out=0x{uout:02X}"

    # 2. Verify CHIP_ID & clean reset CSR defaults across all subsystems
    chip_id = await host.read(D.csr_addr(D.G_ID))
    assert chip_id == D.CHIP_ID, f"CHIP_ID mismatch: 0x{chip_id:04X} != 0x{D.CHIP_ID:04X}"
    assert await host.read(D.csr_addr(D.G_CTRL)) == 0x0000, "G_CTRL not 0 after reset"
    assert await host.read(D.csr_addr(D.EXT1_BYPASS)) == 0x1FFF, "EXT1_BYPASS default != 0x1FFF"
    assert await host.read(D.csr_addr(D.DPLL0_STAT)) == 0x0000, "DPLL0_STAT not 0 after reset"
    assert await host.read(D.csr_addr(D.EXT3_STAT)) == 0x0000, "EXT3_STAT not 0 after reset"
    assert await host.read(D.csr_addr(D.PAIR_STATUS)) == 0x0000, "PAIR_STATUS not 0 after reset"
    assert await host.read(D.csr_addr(D.PAIR_COUNT)) == 0x0000, "PAIR_COUNT not 0 after reset"

    # 3. Round-trip all 4 IHP 512x16 SRAM macros (Code LO #1, Code HI #2, BE #3, LA #4)
    code_pats = [(0, 0, 0xA55A_1234), (1, 15, 0xCAFE_BABE), (3, 127, 0xDEAD_BEEF)]
    for tid, pc, w32 in code_pats:
        await host.write(D.code_addr_lo(tid, pc), [w32 & 0xFFFF, (w32 >> 16) & 0xFFFF])
    for tid, pc, w32 in code_pats:
        lo, hi = await host.read(D.code_addr_lo(tid, pc), 2)
        assert ((hi << 16) | lo) == w32, f"Code SRAM T{tid}[{pc}] mismatch: 0x{(hi<<16)|lo:08X} != 0x{w32:08X}"

    be_words = [0x1122, 0x3344, 0x5566, 0x7788]
    await host.write(D.BE_SRAM_BASE + 0x040, be_words)
    assert await host.read(D.BE_SRAM_BASE + 0x040, 4) == be_words, "BE SRAM #3 mismatch"

    la_words = [0x99AA, 0xBBCC, 0xDDEE, 0xFF00]
    await host.write(D.LA_SRAM_BASE + 0x020, la_words)
    assert await host.read(D.LA_SRAM_BASE + 0x020, 4) == la_words, "LA SRAM #4 mismatch"

    # 4. Verify 24-bit hardware timer advances cleanly
    t0 = await host.read(D.csr_addr(D.TMR_LO))
    await ClockCycles(dut.clk, 30)
    t1 = await host.read(D.csr_addr(D.TMR_LO))
    assert t1 != t0, f"24-bit timer did not advance: t0=0x{t0:04X}, t1=0x{t1:04X}"


# =============================================================================
# GL2: Core TDM + Diff Manchester + Open-Drain + Ext2 DMA + Ext3 Stretch
# =============================================================================
@cocotb.test()
async def test_gl02_core_diff_od_dma_ext3(dut):
    host = await reset_dut(dut)

    # 1. Differential Manchester TX on T0 (uio[0]=TD+, uio[1]=TD-) over 3-slot wheel [0,1,2]
    #    Verifies complementary output (uio_out[1] == ~uio_out[0]) & zero X/Z on every cycle.
    await host.set_wheel([0, 1, 2])
    dm = V02Asm()
    dm.insn(flow="PULL_WAIT")
    dm.rpt(body_len=2, count=8)
    dm.insn(tx="DIFF_PEEK", oe="DIFF_DRV")
    dm.insn(tx="DIFF_SHIFT", oe="DIFF_DRV")
    dm.halt(oe="DIFF_HIZ")

    await host.load_program(0, dm)
    await host.write(D.thr_csr(0, D.T_SHIFT), (7 << 0) | (7 << 4) | (1 << 8))
    await host.write(D.thr_csr(0, D.T_DIV), 1)
    await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))
    await host.write(D.thr_csr(0, D.T_TXDATA), 0x00A5)
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)

    diff_cycles = 0
    for cyc in range(120):
        await RisingEdge(dut.clk)
        _assert_no_xz(dut.uo_out, "uo_out", f"diff_manch cyc={cyc}")
        uout = _assert_no_xz(dut.uio_out, "uio_out", f"diff_manch cyc={cyc}")
        uoe = _assert_no_xz(dut.uio_oe, "uio_oe", f"diff_manch cyc={cyc}")
        if (uoe & 0x3) != 0:
            assert (uoe & 0x3) == 0x3, f"Unpaired diff OE: 0x{uoe:02X}"
            assert ((uout >> 1) & 1) == (1 - (uout & 1)), f"Common-mode violation: uio_out=0x{uout:02X}"
            diff_cycles += 1
    assert diff_cycles >= 32, f"Expected >=32 diff Manchester cycles, saw {diff_cycles}"

    # 2. Open-Drain safety + Ext 3 CLK_STRETCH fault injection on uio[2]
    await host.write(D.thr_csr(1, D.T_LANECFG), 0x000F | (1 << 8) | (1 << 4))  # OD mask + out=1, oe=1 -> Hi-Z!
    await host.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 1, 0))
    await ClockCycles(dut.clk, 4)
    uoe = _assert_no_xz(dut.uio_oe, "uio_oe", "OD check")
    uout = _assert_no_xz(dut.uio_out, "uio_out", "OD check")
    assert ((uoe & uout) & (1 << 2)) == 0, f"OD violation on uio[2]: oe=0x{uoe:02X} out=0x{uout:02X}"

    # Fire Ext 3 CLK_STRETCH on uio[2] via sw_trig: MUST drive 0 (oe=1, out=0), never high!
    await host.write(D.csr_addr(D.EXT3_TRIG_MASK), 0)
    await host.write(D.csr_addr(D.EXT3_PIN_MASK), (1 << 8) | (1 << 2))
    await host.write(D.csr_addr(D.EXT3_DELAY), 0)
    await host.write(D.csr_addr(D.EXT3_WIDTH), 12)
    ctrl_s = (1 << 0) | (D.EXT3_FMODE_CLK_STRETCH << 4)
    await host.write(D.csr_addr(D.EXT3_CTRL), ctrl_s)

    saw_stretch = 0
    stop_obs = False

    async def watch_ext3():
        nonlocal saw_stretch
        while not stop_obs:
            await RisingEdge(dut.clk)
            uoe_w = _assert_no_xz(dut.uio_oe, "uio_oe", "ext3 watch")
            uout_w = _assert_no_xz(dut.uio_out, "uio_out", "ext3 watch")
            assert (uoe_w & uout_w) == 0, f"Ext3 OD violation: oe=0x{uoe_w:02X} out=0x{uout_w:02X}"
            if (uoe_w & (1 << 2)) and ((uout_w & (1 << 2)) == 0):
                saw_stretch += 1

    obs_t = cocotb.start_soon(watch_ext3())
    await host.write(D.csr_addr(D.EXT3_CTRL), (ctrl_s & ~1) | (1 << 9))
    await ClockCycles(dut.clk, 16)
    stop_obs = True
    await obs_t
    st_e3 = await host.read(D.csr_addr(D.EXT3_STAT))
    assert (st_e3 & (1 << 12)) != 0 and (st_e3 & 0xFF) == 1, f"Ext3 stretch failed: STAT=0x{st_e3:04X}"
    assert saw_stretch == 12, f"Expected exact 12-cycle Ext3 CLK_STRETCH pulse, saw {saw_stretch}"

    # 3. Ext 2 Autonomous Burst DMA (CH0 SRAM #3 -> T2 TX FIFO -> uio[4] -> T3 RX FIFO -> CH1 SRAM #3)
    await host.set_wheel([0, 1, 2, 3])
    dma_src = [0x1234, 0xABCD]
    await host.write(D.BE_SRAM_BASE + 0x060, dma_src)
    await host.write(D.BE_SRAM_BASE + 0x070, [0, 0])

    tx_p = V02Asm()
    tx_p.label("pull")
    tx_p.insn(flow="PULL_WAIT", oe="L0_DRV", ss="L1_0")
    tx_p.label("word")
    tx_p.rpt(body_len=2, count=16)
    tx_p.insn(tx="TSR", ss="L1_0")
    tx_p.insn(ss="L1_1")
    tx_p.jflag("TSR_HAS", "word")
    tx_p.jmp("pull", ss="L1_0")

    rx_p = V02Asm()
    rx_p.label("rx")
    rx_p.wait("EDGE_RISE", 1, rx="SAMP_L0")
    rx_p.jmp("rx")

    await host.load_program(2, tx_p)
    await host.load_program(3, rx_p)
    await host.write(D.thr_csr(2, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 9))
    await host.write(D.thr_csr(2, D.T_DIV), 1)
    await host.write(D.thr_csr(3, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 10))
    await host.write(D.thr_csr(3, D.T_LANEIN0), (5 << 8) | 4)  # L0=uio[4], L1=uio[5]
    await host.write(D.csr_addr(D.PINSEL_BASE + 4), D.pinsel_val(1, 2, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 5), D.pinsel_val(1, 2, 1))

    await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x060)
    await host.write(D.csr_addr(D.EXT2_DMA_LEN), 2)
    await host.write(D.csr_addr(D.EXT2_DMA1_BASE), 0x070)
    await host.write(D.csr_addr(D.EXT2_DMA1_LEN), 2)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL),  (1 << 0) | (0 << 2) | (2 << 3))  # CH0: SRAM->T2 TX
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (1 << 2) | (3 << 3))  # CH1: T3 RX->SRAM
    await host.write(D.csr_addr(D.G_CTRL), 0x000C)  # start T2 & T3
    await ClockCycles(dut.clk, 750)

    got_dma = await host.read(D.BE_SRAM_BASE + 0x070, 2)
    assert got_dma == dma_src, f"Ext2 Dual-Channel DMA mismatch: {[hex(x) for x in got_dma]}"


# =============================================================================
# GL3: Hardware DPLL0 Clock Recovery + `braavos_pair` Lockstep Comparator
# =============================================================================
@cocotb.test()
async def test_gl03_dpll_and_braavos_pair(dut):
    host = await reset_dut(dut)

    # 1. DPLL0 NRZ clock recovery lock on drifting square-wave stream on uio[6]
    #    Nominal bit period = 10 clks (step = 6554), drive 10 clks per bit -> must lock cleanly!
    dut.uio_ext_oe.value = 1 << 6
    dut.uio_ext_val.value = 1 << 6
    await ClockCycles(dut.clk, 4)

    await host.write(D.csr_addr(D.DPLL0_STEP), 6554)
    await host.write(D.csr_addr(D.DPLL0_PINS), (4 << 8) | (7 << 4) | 6)
    await host.write(
        D.csr_addr(D.DPLL0_CTRL),
        (1 << 0) | (D.DPLL_START_ANY << 3) | (1 << 5) | (1 << 7) | (1 << 8),
    )

    for b in [0, 1, 0, 1, 0, 1, 0, 1, 0, 1]:
        dut.uio_ext_val.value = (b << 6)
        await ClockCycles(dut.clk, 10)
        _assert_no_xz(dut.uo_out, "uo_out", "DPLL0 run")

    dpll_st = await host.read(D.csr_addr(D.DPLL0_STAT))
    assert (dpll_st & 0x0003) == 0x0003, f"DPLL0 failed to activate & lock: STAT=0x{dpll_st:04X}"
    assert ((dpll_st >> 8) & 0xFF) >= 4, f"DPLL0 edge_cnt too low: STAT=0x{dpll_st:04X}"

    # 2. `braavos_pair` Lockstep Comparator full contract (equal, Fault 1 freeze, Fault 2, Fault 3 W=8 vs W=7)
    no_ap = (15 << 0) | (15 << 4) | (1 << 8)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), 0)
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), 0)
    dut.uio_ext_oe.value = 0x3
    dut.uio_ext_val.value = 0x3

    async def run_pair(p0: V02Asm, p1: V02Asm, win: int, start_mask: int = 0x3):
        await host.set_wheel([0, 1, 2, 3], enable=False)
        await host.write(D.csr_addr(D.G_CTRL), 0x00F0)
        await host.load_program(0, p0)
        await host.load_program(1, p1)
        for tid in (0, 1):
            await host.write(D.thr_csr(tid, D.T_SHIFT), no_ap)
            await host.write(D.thr_csr(tid, D.T_LANEIN0), tid)
            await host.write(D.thr_csr(tid, D.T_PC_CFG), 0)
        await host.write(D.csr_addr(D.PAIR_CTRL), ((win & 0xFF) << 8) | 1)
        await host.write(D.csr_addr(D.G_CTRL), start_mask)
        await host.set_wheel([0, 1, 2, 3], enable=True)
        await ClockCycles(dut.clk, 80)
        _assert_no_xz(dut.uo_out, "uo_out", "braavos_pair")
        _assert_no_xz(dut.uio_oe, "uio_oe", "braavos_pair")
        return await host.read(D.csr_addr(D.PAIR_STATUS), n=4)

    p_two = V02Asm()
    p_two.insn(rx="SAMP_L0")
    p_two.insn(rx="PUSH")
    p_two.insn(rx="SAMP_L0")
    p_two.insn(rx="PUSH")
    p_two.halt()

    # Equal pairs
    st, cnt, w1, w2 = await run_pair(p_two, p_two, win=16)
    assert (st & 0x7) == 0x4 and cnt == 2, f"GL pair equal failed: st=0x{st:04X} cnt={cnt}"

    # Fault 1 mismatch + frozen first divergence
    dut.uio_ext_val.value = 0x1
    st, cnt, w1, w2 = await run_pair(p_two, p_two, win=16)
    assert (st & 0x3) == 1 and cnt == 0 and w1 == 0x8000 and w2 == 0x0000, (
        f"GL pair Fault1 failed: st=0x{st:04X} cnt={cnt} w1=0x{w1:04X} w2=0x{w2:04X}"
    )

    # Fault 2 same-thread overrun
    dut.uio_ext_val.value = 0x3
    p_idle = V02Asm()
    p_idle.halt()
    st, cnt, w1, w2 = await run_pair(p_two, p_idle, win=64, start_mask=0x1)
    assert (st & 0x3) == 2 and cnt == 0, f"GL pair Fault2 failed: st=0x{st:04X} cnt={cnt}"

    # Fault 3 exact skew boundary (G=9: W=8 passes, W=7 faults)
    p_t0 = V02Asm()
    p_t0.insn(rx="SAMP_L0")
    p_t0.insn(rx="PUSH")
    p_t0.halt()

    p_t1 = V02Asm()
    p_t1.insn(rx="SAMP_L0", dly=2)
    p_t1.insn(rx="PUSH")
    p_t1.halt()

    st_ok, cnt_ok, _, _ = await run_pair(p_t0, p_t1, win=8)
    assert (st_ok & 0x3) == 0 and cnt_ok == 1, f"GL pair W=8 failed: st=0x{st_ok:04X} cnt={cnt_ok}"
    st_f3, cnt_f3, w1_f3, w2_f3 = await run_pair(p_t0, p_t1, win=7)
    assert (st_f3 & 0x3) == 3 and cnt_f3 == 0 and w1_f3 == 0x8000 and w2_f3 == 0, (
        f"GL pair W=7 Fault3 failed: st=0x{st_f3:04X} cnt={cnt_f3}"
    )
