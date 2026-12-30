"""
BRAAVOS v0.4-exp Surgical Hardware Upgrades Verification Suite.

Tests all 4 v0.4-exp RTL upgrades on live full-chip RTL (`tt_um_lucasew0_braavos_v02`):
  1. FINDING-1: Fair round-robin TX push arbitration between Ext 2 DMA CH0 & CH1
                (zero CH1 starvation under concurrent dual-channel SRAM->TX bursts).
  2. FINDING-2: Exact dma_done / dma_done_irq_o consistency on same-cycle abort/start.
  3. C12      : Zero dropped HW events on same-cycle W1C/clear across all 4 domains:
                  - ext1_pin_glitch_filter (GLITCH_FLG W1C & GLITCH_CNT clear)
                  - braavos_v02_pin_fe     (TCAM_CTRL[5] clear & CLC_STAT W1C)
                  - braavos_v02_barrel_core(T_CTRL[6] W1C vs FLOW_IRQ)
                  - ext2_thread_xbar_dma   (XBAR_STAT W1C vs xbar_hit)
  4. Upgrade 3: Transactional HOLD / KEEP / UNDO checkpoint & 1-cycle rollback on
                Ext 2 DMA (CRC pass -> KEEP commit, CRC fail -> 1-cycle UNDO rollback,
                plus mid-burst standalone HOLD/UNDO).
  5. Upgrade 4: Single-cycle pipelined fetch-ahead Byte Engine (~2.0 cyc/ALU insn vs
                5.0 cyc in v0.3.7, exact ISA parity, and 0 DMA starvation on SRAM #3).
"""

from __future__ import annotations

import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

_TEST_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_TEST_DIR)
_REPO_ROOT = os.path.dirname(_V02_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
_V01_SW_DIR = os.path.join(_REPO_ROOT, "sw")
for _p in (_SW_DIR, _V01_SW_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402
from braavos.byteasm import assemble as byte_assemble  # noqa: E402

SCK, CSN, MOSI = 7, 6, 5
MISO = 7

# v0.4-exp Transactional HOLD / KEEP / UNDO control & status bits in EXT2_DMA*_CTRL/STAT
DMA_CTRL_TXN_HOLD = 1 << 8
DMA_CTRL_TXN_KEEP = 1 << 9
DMA_CTRL_TXN_UNDO = 1 << 10
DMA_STAT_TXN_HELD = 1 << 12
DMA_STAT_TXN_UNDONE = 1 << 11


class V02Host:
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

    async def load_program(self, tid: int, prog, origin: int = 0):
        await self.write(D.code_addr_lo(tid, origin), prog.to_u16_words())

    async def set_wheel(self, slots):
        tdm_cfg, w0, w1 = D.pack_wheel(slots)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)


_clk_task = None


async def reset_dut(dut, half: int = 4) -> V02Host:
    global _clk_task
    if _clk_task is None or _clk_task.done():
        _clk_task = cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())
    dut.ena.value = 1
    dut.rst_n.value = 0
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.uio_ext_val.value = 0
    dut.uio_ext_oe.value = 0
    await ClockCycles(dut.clk, 8)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 6)
    return V02Host(dut, half=half)


async def measure_spi_write_latency(dut, host: V02Host) -> int:
    """Measure exact clock cycles from host.write() start to csr_we==1."""
    hit = {"cyc": -1}

    async def _watch():
        for c in range(1, 500):
            await RisingEdge(dut.clk)
            if int(dut.user_project.csr_we.value) == 1:
                hit["cyc"] = c
                return

    w = cocotb.start_soon(_watch())
    await host.write(D.csr_addr(D.TMR_LO), 0)
    await w
    assert hit["cyc"] > 0, "Failed to measure SPI write latency"
    return hit["cyc"]


# =============================================================================
# Test 1: FINDING-1 — Fair Round-Robin Dual-Channel DMA TX Push Arbitration
# =============================================================================
@cocotb.test()
async def test_v04_dma_fair_tx_rr(dut):
    """Prove CH0 & CH1 share tx_fifo_wdata fairly (max ready-wait <= 1 cycle, both_want >= 10)."""
    host = await reset_dut(dut, half=4)

    n_slow = 20
    n_fast = 60
    ch0_a = [0xA000 | i for i in range(n_slow)]
    ch1_a = [0xB100 | i for i in range(n_fast)]
    ch0_b = [0xC000 | i for i in range(n_fast)]
    ch1_b = [0xD100 | i for i in range(n_slow)]

    # CH0 feeds TX0 (tid=0) and CH1 feeds TX1 (tid=1), respecting v0.4.1's same-(tid,dir) guard.
    # Unrolled 16x TX_PULL avoids taken-branch bubbles so T0+T1 drain at exactly 1.0 word/cyc:
    # - Phase A (wheel [0,1,1,1]): CH0 parks at TX0 4/4 + skid0 while CH1 streams to empty TX1 ->
    #   CH1 pushes solo between ties (setting tx_rr_last=0), so CH0 wins every direct tie!
    # - Phase B (wheel [1,0,0,0]): CH1 parks at TX1 4/4 + skid1 while CH0 streams to empty TX0 ->
    #   CH0 pushes solo between ties (setting tx_rr_last=1), so CH1 wins every direct tie!
    # Under v0.3.3 static CH0 priority (FINDING-1), Phase B gives ch1_tie_wins == 0 & starves CH1;
    # under v0.4+ fair RR (tx_rr_last), BOTH CH0 & CH1 win >= 10 direct ties with max_wait <= 1!
    p_drain = V02Asm()
    p_drain.label("loop")
    for _ in range(16):
        p_drain.insn(tx="TX_PULL")
    p_drain.insn(tx="TX_PULL", flow="FLOW_JMP", imm="loop")
    await host.load_program(0, p_drain)
    await host.load_program(1, p_drain)
    await host.write(D.thr_csr(0, D.T_PC_CFG), [0, 0, 0x0FF, 0, 0, 0])
    await host.write(D.thr_csr(1, D.T_PC_CFG), [0, 0, 0x0FF, 0, 0, 0])

    stats = {
        "both_want_cycles": 0,
        "ch0_tie_wins": 0,
        "ch1_tie_wins": 0,
        "max_ch0_wait": 0,
        "max_ch1_wait": 0,
        "mutex_violations": 0,
    }

    async def _run_phase(wheel, d0, d1, park_ch):
        await host.write(D.csr_addr(D.G_CTRL), 0x00F0)
        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(1, D.T_PC_CFG), 0)
        await host.set_wheel(wheel)
        await host.write(D.BE_SRAM_BASE + 0x000, d0)
        await host.write(D.BE_SRAM_BASE + 0x080, d1)
        await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x000, len(d0)])
        await host.write(D.csr_addr(D.EXT2_DMA1_BASE), [0x080, len(d1)])

        if park_ch == 0:
            ch0_ctrl = (1 << 0) | (0 << 2) | (0 << 3) | (0 << 5)
            ch1_ctrl = (1 << 0) | (0 << 2) | (1 << 3) | (0 << 5) | (1 << 7)
            xbar_act = (D.EXT2_ACT_START << 0) | (D.EXT2_ACT_WAKE_DMA << 2)
            pre_run  = 0x0002
        else:
            ch0_ctrl = (1 << 0) | (0 << 2) | (0 << 3) | (0 << 5) | (1 << 7)
            ch1_ctrl = (1 << 0) | (0 << 2) | (1 << 3) | (0 << 5)
            xbar_act = (D.EXT2_ACT_WAKE_DMA << 0) | (D.EXT2_ACT_START << 2)
            pre_run  = 0x0001

        await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), 0x0011)
        await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), xbar_act << 4)

        p0_list, p1_list = [], []
        cur0, cur1 = 0, 0

        async def _mon():
            nonlocal cur0, cur1
            for _ in range(4000):
                await RisingEdge(dut.clk)
                ext2 = dut.user_project.u_ext2
                p0_v = int(ext2.ch0_tx_push.value)
                p1_v = int(ext2.ch1_tx_push.value)
                w0 = int(ext2.ch0_tx_want.value)
                w1 = int(ext2.ch1_tx_want.value)
                wdata = int(ext2.tx_fifo_wdata.value)

                if p0_v and p1_v:
                    stats["mutex_violations"] += 1
                if p0_v:
                    p0_list.append(wdata)
                if p1_v:
                    p1_list.append(wdata)
                if w0 and w1:
                    stats["both_want_cycles"] += 1
                    if p0_v:
                        stats["ch0_tie_wins"] += 1
                    if p1_v:
                        stats["ch1_tie_wins"] += 1
                if w0 and not p0_v:
                    cur0 += 1
                    stats["max_ch0_wait"] = max(stats["max_ch0_wait"], cur0)
                else:
                    cur0 = 0
                if w1 and not p1_v:
                    cur1 += 1
                    stats["max_ch1_wait"] = max(stats["max_ch1_wait"], cur1)
                else:
                    cur1 = 0
                if len(p0_list) == len(d0) and len(p1_list) == len(d1):
                    return

        mon = cocotb.start_soon(_mon())
        await host.write(D.csr_addr(D.G_CTRL), pre_run)
        if park_ch == 0:
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), ch0_ctrl)
            await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), ch1_ctrl)
        else:
            await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), ch1_ctrl)
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), ch0_ctrl)
        await ClockCycles(dut.clk, 20)
        await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), (xbar_act << 4) | 0x1)
        await mon
        assert p0_list == d0, f"Phase park_ch={park_ch} CH0 data mismatch"
        assert p1_list == d1, f"Phase park_ch={park_ch} CH1 data mismatch"
        st0 = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        st1 = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
        assert (st0 & 0x43FF) == (0x4000 | len(d0)), f"Unexpected CH0 STAT=0x{st0:04X}"
        assert (st1 & 0x43FF) == (0x4000 | len(d1)), f"Unexpected CH1 STAT=0x{st1:04X}"
        # Drain residual TX FIFO words before next phase
        await ClockCycles(dut.clk, 30)

    await _run_phase([0, 1, 1, 1], ch0_a, ch1_a, park_ch=0)
    await _run_phase([1, 0, 0, 0], ch0_b, ch1_b, park_ch=1)

    assert stats["mutex_violations"] == 0, f"TX bus mutex violation: {stats}"
    assert stats["both_want_cycles"] >= 10, f"Expected >=10 direct TX tie contentions: {stats}"
    assert stats["ch0_tie_wins"] >= 5 and stats["ch1_tie_wins"] >= 5, (
        f"Expected balanced tie wins for both CH0 & CH1: {stats}"
    )
    assert stats["max_ch0_wait"] <= 1, f"CH0 waited > 1 ready cycle: {stats}"
    assert stats["max_ch1_wait"] <= 1, f"CH1 starved/waited > 1 ready cycle: {stats}"
    dut._log.info(
        f"FINDING-1 PASS: dual-ch RR TX arbitration: max_wait=(CH0:{stats['max_ch0_wait']}, "
        f"CH1:{stats['max_ch1_wait']}), both_want={stats['both_want_cycles']} "
        f"(tie wins CH0:{stats['ch0_tie_wins']}, CH1:{stats['ch1_tie_wins']})"
    )


# =============================================================================
# Test 2: FINDING-2 — Same-Cycle DMA Abort / Restart vs Completion Consistency
# =============================================================================
@cocotb.test()
async def test_v04_dma_abort_start_irq_consistency(dut):
    """Prove dma_done_irq_o NEVER pulses when same-cycle abort clears dma_done."""
    host = await reset_dut(dut, half=4)
    spi_lat = await measure_spi_write_latency(dut, host)

    # T0 waits for uio[0]==1 then emits FLOW_EVT -> kicks armed DMA CH0 (len=3)
    p = V02Asm()
    p.wait("WM_PIN_1", 0)
    p.insn(flow="FLOW_EVT", imm=0)
    p.insn(flow="FLOW_HALT")

    coinc_found = False
    for phase in range(3):
        if coinc_found:
            break
        for delta in range(-20, 4):
            host = await reset_dut(dut, half=4)
            dut.uio_ext_oe.value = 1
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 4)
            await host.write(D.BE_SRAM_BASE, [0xAA01, 0xAA02, 0xAA03])
            await host.load_program(0, p)
            await host.write(D.thr_csr(0, D.T_PC_CFG), [0, 0, 0x0FF, 0, 0, 0])
            await host.set_wheel([0])
            await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), 0x0001)
            await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), D.EXT2_ACT_WAKE_DMA << 4)
            await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0, 3])
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (1 << 7))  # armed xbar
            await host.write(D.csr_addr(D.G_CTRL), 0x0001)
            await ClockCycles(dut.clk, 12 + phase)

            info = {"coinc": False, "irq_after": None, "done_after": None}

            async def _watch():
                inj = spi_lat + delta
                for c in range(1, spi_lat + 10):
                    if c == inj:
                        dut.uio_ext_val.value = 1
                    await RisingEdge(dut.clk)
                    cwe = int(dut.user_project.csr_we.value)
                    ca = int(dut.user_project.ca.value)
                    ch0 = dut.user_project.u_ext2.u_dma0
                    would_done = (
                        int(ch0.dma_busy.value) == 1
                        and int(ch0.next_issue_rem.value) == 0
                        and int(ch0.next_rd_in_flight.value) == 0
                        and int(ch0.next_skid_valid.value) == 0
                    )
                    if cwe == 1 and ca == D.EXT2_DMA_CTRL and would_done:
                        info["coinc"] = True
                        await RisingEdge(dut.clk)
                        info["irq_after"] = int(ch0.dma_done_irq_o.value)
                        info["done_after"] = int(ch0.dma_done.value)
                        return

            w = cocotb.start_soon(_watch())
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)  # abort
            await w
            if info["coinc"]:
                coinc_found = True
                assert info["done_after"] == 0, f"dma_done not cleared on abort: {info}"
                assert info["irq_after"] == 0, f"FINDING-2 regression: phantom dma_done_irq_o=1 on abort! {info}"
                break

    assert coinc_found, "Failed to hit exact same-cycle DMA completion vs abort!"
    dut._log.info("FINDING-2 PASS: same-cycle DMA completion vs abort -> dma_done=0 AND dma_done_irq_o=0")


# =============================================================================
# Test 3: C12 — Same-Cycle W1C / Clear vs Incoming HW Event (ALL 4 Domains!)
# =============================================================================
@cocotb.test()
async def test_v04_c12_w1c_race_zero_drops(dut):
    """Prove 0 dropped HW events on exact same-cycle W1C/clear across all 4 RTL modules."""
    host = await reset_dut(dut, half=4)
    spi_lat = await measure_spi_write_latency(dut, host)

    # --- 3A. ext1_pin_glitch_filter: W1C pin 0 while pin 1 glitches simultaneously ---
    host = await reset_dut(dut, half=4)
    await host.write(D.csr_addr(D.EXT1_BYPASS), 0x1FFC)
    await host.write(D.csr_addr(D.EXT1_MAJ3_EN), 0x0003)
    dut.uio_ext_oe.value = 0x03
    dut.uio_ext_val.value = 0x00
    await ClockCycles(dut.clk, 6)
    dut.uio_ext_val.value = 0x01
    await ClockCycles(dut.clk, 1)
    dut.uio_ext_val.value = 0x00
    await ClockCycles(dut.clk, 6)
    assert (await host.read(D.csr_addr(D.EXT1_GLITCH_FLG))) == 0x0001

    ext1_coinc = False
    for delta in range(-8, 9):
        # Clear any leftover pin 1 flag from earlier non-coincident deltas so pin 1 starts at 0!
        await host.write(D.csr_addr(D.EXT1_GLITCH_FLG), 0x0002)
        hit = {"coinc": False}

        async def _w_ext1():
            inj = spi_lat - 4 + delta
            for c in range(1, spi_lat + 10):
                if c == inj:
                    dut.uio_ext_val.value = 0x02  # 1-cycle spike on pin 1
                elif c == inj + 1:
                    dut.uio_ext_val.value = 0x00
                await RisingEdge(dut.clk)
                cwe = int(dut.user_project.csr_we.value)
                ca = int(dut.user_project.ca.value)
                det = int(dut.user_project.u_ext1.pin_glitch_det.value)
                if cwe == 1 and ca == D.EXT1_GLITCH_FLG and (det & 0x2):
                    hit["coinc"] = True

        w = cocotb.start_soon(_w_ext1())
        await host.write(D.csr_addr(D.EXT1_GLITCH_FLG), 0x0001)  # W1C pin 0 ONLY!
        await w
        if hit["coinc"]:
            ext1_coinc = True
            flg = await host.read(D.csr_addr(D.EXT1_GLITCH_FLG))
            assert flg == 0x0002, f"C12 FAIL in ext1: expected 0x0002 (pin0 cleared, pin1 kept), got 0x{flg:04X}"
            break
    assert ext1_coinc, "Failed to align ext1 W1C vs pin 1 glitch"

    # --- 3B. braavos_v02_pin_fe: TCAM_CTRL[5] clear vs simultaneous TCAM Rule 0 hit ---
    host = await reset_dut(dut, half=4)
    t_act = D.pack_tcam_act(pin=0, drv_en=1, out_val=1, oe_val=1, hold=0, en=1)
    await host.write(D.tcam_csr(0, 0), [1 << 4, 1 << 4, t_act])
    await host.write(D.csr_addr(D.TCAM_CTRL), 1)
    dut.uio_ext_oe.value = 1 << 4
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 6)

    tcam_coinc = False
    for delta in range(-8, 9):
        hit = {"coinc": False}

        async def _w_tcam():
            inj = spi_lat - 3 + delta
            for c in range(1, spi_lat + 10):
                if c == inj:
                    dut.uio_ext_val.value = 1 << 4
                elif c == inj + 1:
                    dut.uio_ext_val.value = 0
                await RisingEdge(dut.clk)
                cwe = int(dut.user_project.csr_we.value)
                ca = int(dut.user_project.ca.value)
                twin = int(dut.user_project.u_pin_fe.tcam_win.value)
                if cwe == 1 and ca == D.TCAM_CTRL and twin == 1:
                    hit["coinc"] = True

        w = cocotb.start_soon(_w_tcam())
        await host.write(D.csr_addr(D.TCAM_CTRL), (1 << 5) | 1)
        await w
        if hit["coinc"]:
            tcam_coinc = True
            stat = await host.read(D.csr_addr(D.TCAM_STAT))
            hit_mask = stat & 0x3F
            fire_cnt = (stat >> 6) & 0xFF
            assert hit_mask == 0x01 and fire_cnt == 1, (
                f"C12 FAIL in TCAM: expected hit_mask=0x01, fire_cnt=1, got STAT=0x{stat:04X}"
            )
            break
    assert tcam_coinc, "Failed to align TCAM_CTRL[5] clear vs TCAM hit"

    # --- 3C. braavos_v02_barrel_core: T_CTRL[6] W1C vs simultaneous FLOW_IRQ ---
    host = await reset_dut(dut, half=4)
    a_irq = V02Asm()
    a_irq.wait("WM_PIN_1", 0)
    a_irq.insn(flow="FLOW_IRQ", imm=1)
    a_irq.insn(flow="FLOW_HALT")
    await host.load_program(0, a_irq)
    await host.write(D.thr_csr(0, D.T_PC_CFG), [0, 0, 0x077, 0, 0, 0])
    await host.set_wheel([0])
    dut.uio_ext_oe.value = 1
    dut.uio_ext_val.value = 0

    irq_coinc = False
    for phase in range(3):
        if irq_coinc:
            break
        for delta in range(-12, 4):
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 4)
            await host.write(D.csr_addr(D.G_CTRL), 0x0001)
            await ClockCycles(dut.clk, 10 + phase)
            hit = {"coinc": False}

            async def _w_irq():
                inj = spi_lat + delta
                for c in range(1, spi_lat + 10):
                    if c == inj:
                        dut.uio_ext_val.value = 1
                    await RisingEdge(dut.clk)
                    cwe = int(dut.user_project.csr_we.value)
                    ca = int(dut.user_project.ca.value)
                    ex_irq = int(dut.user_project.u_core.ex_set_irq.value)
                    if cwe == 1 and ca == D.T_CTRL and ex_irq == 1:
                        hit["coinc"] = True

            w = cocotb.start_soon(_w_irq())
            await host.write(D.thr_csr(0, D.T_CTRL), (1 << 6) | 1)
            await w
            if hit["coinc"]:
                irq_coinc = True
                t_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
                h_irq = await host.read(D.csr_addr(D.HOST_IRQ))
                assert ((t_ctrl >> 6) & 1) == 1, f"C12 FAIL in barrel_core: t_irq dropped! T_CTRL=0x{t_ctrl:04X}"
                assert h_irq == 1, f"C12 FAIL: host_irq={h_irq}"
                break
    assert irq_coinc, "Failed to align T_CTRL[6] W1C vs FLOW_IRQ"

    # --- 3D. ext2_thread_xbar_dma: XBAR_STAT W1C dest 0 while dest 1 hits simultaneously ---
    host = await reset_dut(dut, half=4)
    a_evt = V02Asm()
    a_evt.wait("WM_PIN_1", 0)
    a_evt.insn(flow="FLOW_EVT", imm=0)
    a_evt.insn(flow="FLOW_HALT")
    await host.load_program(0, a_evt)
    await host.write(D.thr_csr(0, D.T_PC_CFG), [0, 0, 0x077, 0, 0, 0])
    await host.set_wheel([0])
    await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), 0x0012)
    await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), 0x0002)
    assert (await host.read(D.csr_addr(D.EXT2_XBAR_STAT)) & 0xF) == 0x1

    dut.uio_ext_oe.value = 1
    dut.uio_ext_val.value = 0
    xbar_coinc = False
    for phase in range(3):
        if xbar_coinc:
            break
        for delta in range(-12, 4):
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 4)
            await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), 0x0002)
            await host.write(D.csr_addr(D.G_CTRL), 0x0001)
            await ClockCycles(dut.clk, 10 + phase)
            hit = {"coinc": False}

            async def _w_xbar():
                inj = spi_lat + delta
                for c in range(1, spi_lat + 10):
                    if c == inj:
                        dut.uio_ext_val.value = 1
                    await RisingEdge(dut.clk)
                    cwe = int(dut.user_project.csr_we.value)
                    ca = int(dut.user_project.ca.value)
                    xhit = int(dut.user_project.u_ext2.xbar_hit.value)
                    if cwe == 1 and ca == D.EXT2_XBAR_STAT and (xhit & 0x2):
                        hit["coinc"] = True

            w = cocotb.start_soon(_w_xbar())
            await host.write(D.csr_addr(D.EXT2_XBAR_STAT), 0x0001)
            await w
            if hit["coinc"]:
                xbar_coinc = True
                xst = await host.read(D.csr_addr(D.EXT2_XBAR_STAT)) & 0xF
                assert xst == 0x2, f"C12 FAIL in ext2 doorbell_pend: expected 0x2, got 0x{xst:X}"
                break
    assert xbar_coinc, "Failed to align EXT2_XBAR_STAT W1C vs xbar_hit"

    dut._log.info("C12 PASS: 0 dropped events across all 4 domains (ext1, pin_fe TCAM, barrel_core t_irq, ext2 xbar)")


# =============================================================================
# Test 4: Upgrade 3 — Transactional HOLD / KEEP / UNDO Checkpoint & 1-Cycle Rollback
# =============================================================================
@cocotb.test()
async def test_v04_dma_transactional_hold_keep_undo(dut):
    """Prove 1-cycle transactional HOLD/KEEP/UNDO on DMA RX->SRAM with CRC pass/fail."""
    host = await reset_dut(dut, half=4)

    # Drive strobe uio[1]=0 BEFORE starting T1 so T1 doesn't sample idle pull-up high!
    dut.uio_ext_oe.value = 0x03
    dut.uio_ext_val.value = 0x00
    await ClockCycles(dut.clk, 4)

    # T1 samples uio[0] on each rising pulse of uio[1] (16-bit MSB-first autopush -> T1 RX FIFO)
    t1_simple = V02Asm()
    t1_simple.wait("WM_PIN_1", 1)
    t1_simple.insn(rx="RX_SAMP_L0")
    t1_simple.wait("WM_PIN_0", 1)
    t1_simple.insn(flow="FLOW_JMP", imm=0)

    await host.load_program(1, t1_simple)
    await host.write(D.thr_csr(1, D.T_PC_CFG), [0, 0, (15 << 4) | (1 << 10) | 15, 0, (1 << 8) | 0, 0])
    await host.set_wheel([1])  # T1 Turbo 60 MHz
    await host.write(D.csr_addr(D.G_CTRL), 1 << 1)

    async def feed_rx_words(words):
        for w in words:
            for bit_i in range(15, -1, -1):
                b = (w >> bit_i) & 1
                dut.uio_ext_oe.value = 0x03
                dut.uio_ext_val.value = 0x02 | b  # uio[1]=1 (strobe), uio[0]=b
                await ClockCycles(dut.clk, 6)
                dut.uio_ext_val.value = b  # uio[1]=0
                await ClockCycles(dut.clk, 6)

    # --- Scenario A: Valid Frame 1 -> Start with TXN_HOLD -> CRC PASS -> 1-cycle TXN_KEEP ---
    frame1 = [0x1111, 0x2222, 0x3333, 0x4444]
    await host.write(D.csr_addr(D.EXT2_DMA1_BASE), [0x100, len(frame1)])
    dma1_start_hold = (1 << 0) | (1 << 2) | (1 << 3) | DMA_CTRL_TXN_HOLD
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), dma1_start_hold)

    st = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    assert (st & DMA_STAT_TXN_HELD) != 0, f"TXN_HOLD not latched in STAT: 0x{st:04X}"
    assert (st & DMA_STAT_TXN_UNDONE) == 0

    await feed_rx_words(frame1)
    await ClockCycles(dut.clk, 20)

    st = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    cur = await host.read(D.csr_addr(D.EXT2_DMA1_CUR_ADDR))
    assert (st & 0x4000) != 0 and (st & 0x3FF) == 4, f"Frame 1 DMA did not complete: STAT=0x{st:04X}"
    assert (st & DMA_STAT_TXN_HELD) != 0, f"TXN_HOLD should remain set until KEEP/UNDO: STAT=0x{st:04X}"
    assert cur == 0x104, f"Expected CUR_ADDR=0x104, got 0x{cur:03X}"

    got1 = await host.read(D.BE_SRAM_BASE + 0x100, len(frame1))
    assert got1 == frame1, f"Frame 1 mismatch: {[hex(x) for x in got1]}"

    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_CTRL_TXN_KEEP)
    st_keep = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    cur_keep = await host.read(D.csr_addr(D.EXT2_DMA1_CUR_ADDR))
    ctrl_keep = await host.read(D.csr_addr(D.EXT2_DMA1_CTRL))
    assert (st_keep & DMA_STAT_TXN_HELD) == 0, f"TXN_KEEP did not clear txn_held: 0x{st_keep:04X}"
    assert (st_keep & DMA_STAT_TXN_UNDONE) == 0
    assert cur_keep == 0x104, f"TXN_KEEP mutated CUR_ADDR: 0x{cur_keep:03X}"
    assert (st_keep & 0x3FF) == 4, f"TXN_KEEP mutated words_done: 0x{st_keep:04X}"
    assert ((ctrl_keep >> 2) & 0x7) == ((1 << 1) | 1), f"TXN_KEEP clobbered DMA config: CTRL=0x{ctrl_keep:04X}"

    # --- Scenario B: Bad Frame 2 -> Start with TXN_HOLD -> CRC FAIL -> 1-cycle TXN_UNDO ---
    bad_frame2 = [0xBAD0, 0xBAD1, 0xBAD2, 0xBAD3]
    await host.write(D.csr_addr(D.EXT2_DMA1_BASE), [0x104, len(bad_frame2)])
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), dma1_start_hold)
    await feed_rx_words(bad_frame2)
    await ClockCycles(dut.clk, 20)
    assert (await host.read(D.csr_addr(D.EXT2_DMA1_CUR_ADDR))) == 0x108

    undo_1cyc = {"ok": False}

    async def _check_1cyc_undo():
        ch1 = dut.user_project.u_ext2.u_dma1
        for _ in range(400):
            await RisingEdge(dut.clk)
            if int(ch1.csr_txn_undo.value) == 1:
                assert int(ch1.dma_cur_addr.value) == 0x108
                await RisingEdge(dut.clk)
                # Rolled back atomically in 1 single clock cycle!
                assert int(ch1.dma_cur_addr.value) == 0x104
                assert int(ch1.dma_words_done.value) == 0
                assert int(ch1.dma_issue_rem.value) == 4
                assert int(ch1.dma_done.value) == 0
                assert int(ch1.txn_held.value) == 0
                assert int(ch1.txn_undone.value) == 1
                undo_1cyc["ok"] = True
                return

    w_u = cocotb.start_soon(_check_1cyc_undo())
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_CTRL_TXN_UNDO)
    await w_u
    assert undo_1cyc["ok"], "Failed to observe 1-cycle TXN_UNDO rollback!"

    st_undo = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    cur_undo = await host.read(D.csr_addr(D.EXT2_DMA1_CUR_ADDR))
    assert cur_undo == 0x104, f"CUR_ADDR not rolled back to 0x104: 0x{cur_undo:03X}"
    assert (st_undo & 0x3FF) == 0, f"words_done not rolled back to 0: 0x{st_undo:04X}"
    assert (st_undo & 0xC000) == 0, f"busy/done not cleared on UNDO: 0x{st_undo:04X}"
    assert (st_undo & DMA_STAT_TXN_UNDONE) != 0, f"txn_undone not set: 0x{st_undo:04X}"

    # Re-receive good Frame 2 at the rolled-back slot (0x104) without touching DMA1_BASE!
    good_frame2 = [0xC0DE, 0xCAFE, 0xBEEF, 0x5678]
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), dma1_start_hold)
    await feed_rx_words(good_frame2)
    await ClockCycles(dut.clk, 20)
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_CTRL_TXN_KEEP)

    got_both = await host.read(D.BE_SRAM_BASE + 0x100, 8)
    assert got_both == frame1 + good_frame2, f"Committed buffer mismatch: {[hex(x) for x in got_both]}"

    # --- Scenario C: Mid-burst standalone TXN_HOLD & TXN_UNDO rollback ---
    await host.write(D.csr_addr(D.EXT2_DMA1_BASE), [0x110, 8])
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (1 << 2) | (1 << 3))
    await feed_rx_words([0x0001, 0x0002])
    await ClockCycles(dut.clk, 10)
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_CTRL_TXN_HOLD)
    await feed_rx_words([0x9991, 0x9992, 0x9993])
    await ClockCycles(dut.clk, 10)
    assert (await host.read(D.csr_addr(D.EXT2_DMA1_CUR_ADDR))) == 0x115
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_CTRL_TXN_UNDO)
    assert (await host.read(D.csr_addr(D.EXT2_DMA1_CUR_ADDR))) == 0x112
    st_mid = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    assert (st_mid & 0x3FF) == 2 and (st_mid & 0x8000) == 0 and (st_mid & DMA_STAT_TXN_UNDONE) != 0

    dut._log.info("UPGRADE-3 PASS: Transactional HOLD/KEEP/UNDO 1-cycle commit & rollback verified!")


# =============================================================================
# Test 5: Upgrade 4 — Pipelined Fetch-Ahead Byte Engine Speedup + Zero DMA Starvation
# =============================================================================
@cocotb.test()
async def test_v04_byte_engine_pipelined_speedup(dut):
    """Verify ~2.0 cyc/ALU insn speedup, exact ISA results, and zero SRAM #3 DMA starvation."""
    host = await reset_dut(dut, half=4)

    lines = [
        "ldi r1, 1",
        "ldi r2, 3",
    ]
    exp_r1, exp_r2 = 1, 3
    for k in range(30):
        if k % 3 == 0:
            lines.append("add r1, r2")
            exp_r1 = (exp_r1 + exp_r2) & 0xFFFF
        elif k % 3 == 1:
            lines.append("xor r2, r1")
            exp_r2 = (exp_r2 ^ exp_r1) & 0xFFFF
        else:
            lines.append("addi r1, r1, 5")
            exp_r1 = (exp_r1 + 5) & 0xFFFF
    lines += [
        "ldi r3, 0x80",
        "st r1, [r3 + 0]",
        "st r2, [r3 + 1]",
        "halt",
    ]
    code_a, _ = byte_assemble("\n".join(lines))
    await host.write(D.BE_SRAM_BASE, code_a)

    cyc_info = {"cycles": 0}

    async def _time_be():
        while int(dut.user_project.be_run.value) == 0:
            await RisingEdge(dut.clk)
        c = 0
        while int(dut.user_project.be_halted.value) == 0:
            await RisingEdge(dut.clk)
            c += 1
            assert c < 500, "Byte Engine timed out!"
        cyc_info["cycles"] = c

    t = cocotb.start_soon(_time_be())
    await host.write(D.csr_addr(D.G_CTRL), (1 << 10) | (1 << 8))
    await t

    got_r1 = await host.read(D.BE_SRAM_BASE + 0x80)
    got_r2 = await host.read(D.BE_SRAM_BASE + 0x81)
    assert got_r1 == exp_r1 and got_r2 == exp_r2, (
        f"ALU result mismatch: got=({got_r1:#x},{got_r2:#x}), exp=({exp_r1:#x},{exp_r2:#x})"
    )
    v037_est = 33 * 5 + 2 * 6 + 5  # 182 cycles in v0.3.7
    cyc_a = cyc_info["cycles"]
    speedup_a = v037_est / cyc_a
    assert cyc_a <= 95, f"Expected <=95 cycles for 36-insn ALU block (v0.3.7=182), got {cyc_a}"

    # Program B: Real 64-word checksum loop + CONCURRENT Ext 2 DMA burst on SRAM #3
    host = await reset_dut(dut, half=4)
    data_words = [(0x1357 * (i + 1)) & 0xFFFF for i in range(64)]
    await host.write(D.BE_SRAM_BASE + 0x100, data_words)
    dma_src = [0xD000 | i for i in range(16)]
    await host.write(D.BE_SRAM_BASE + 0x180, dma_src)

    prog_b, _ = byte_assemble("""
        ldi r1, 0x00
        lui r1, 0x01
        ldi r2, 64
        ldi r3, 0
        ldi r4, 0
    loop:
        ld r5, [r1 + 0]
        add r3, r5
        xor r4, r5
        addi r1, r1, 1
        addi r2, r2, -1
        bne loop
        ldi r6, 0x70
        lui r6, 0x01
        st r3, [r6 + 0]
        st r4, [r6 + 1]
        halt
    """)
    await host.write(D.BE_SRAM_BASE, prog_b)

    p_drain = V02Asm()
    p_drain.label("d")
    p_drain.insn(flow="FLOW_PULL_WAIT")
    p_drain.insn(flow="FLOW_JMP", imm="d")
    await host.load_program(0, p_drain)
    await host.write(D.thr_csr(0, D.T_PC_CFG), [0, 0, 0x0FF, 0, 0, 0])
    await host.set_wheel([0])
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x180, 16])

    await host.write(D.csr_addr(D.G_CTRL), (1 << 0) | (1 << 10) | (1 << 8))
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 0)

    for _ in range(100):
        await ClockCycles(dut.clk, 40)
        be_st = await host.read(D.csr_addr(D.BE_STAT))
        dma_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        if ((be_st >> 9) & 1) == 0 and ((dma_st >> 14) & 1) == 1:
            break

    be_st = await host.read(D.csr_addr(D.BE_STAT))
    dma_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    assert ((be_st >> 9) & 1) == 0, f"Byte Engine did not halt: BE_STAT=0x{be_st:04X}"
    assert (dma_st & 0x43FF) == (0x4000 | 16), f"DMA CH0 starved during BE loop! DMA_STAT=0x{dma_st:04X}"

    exp_sum = sum(data_words) & 0xFFFF
    exp_xor = 0
    for w in data_words:
        exp_xor ^= w
    got_sum = await host.read(D.BE_SRAM_BASE + 0x170)
    got_xor = await host.read(D.BE_SRAM_BASE + 0x171)
    assert got_sum == exp_sum and got_xor == exp_xor, (
        f"Loop result mismatch: got=({got_sum:#x},{got_xor:#x}), exp=({exp_sum:#x},{exp_xor:#x})"
    )

    dut._log.info(
        f"UPGRADE-4 PASS: 36-insn ALU block {cyc_a} cyc vs {v037_est} cyc v0.3.7 "
        f"({speedup_a:.2f}x speedup!), concurrent 64-word BE loop + 16-word DMA CH0 100% clean"
    )


# =============================================================================
# Test 6: v0.4-exp Mid-Stream Resumable TXN_HOLD/UNDO/RESUME + Stale FIFO Flush
# =============================================================================
@cocotb.test()
async def test_v04_dma_midstream_resume_and_fifo_flush(dut):
    """Prove mid-stream HOLD -> BAD+STALE_FIFO -> 1-cyc UNDO+FIFO flush -> RESUME (RX & TX)."""
    host = await reset_dut(dut, half=4)

    # Drive strobe uio[1]=0 BEFORE starting T0
    dut.uio_ext_oe.value = 0x03
    dut.uio_ext_val.value = 0x00
    await ClockCycles(dut.clk, 4)

    # T0 samples uio[0] on each rising pulse of uio[1] (16-bit MSB-first autopush -> T0 RX FIFO)
    t0_rx = V02Asm()
    t0_rx.wait("WM_PIN_1", 1)
    t0_rx.insn(rx="RX_SAMP_L0")
    t0_rx.wait("WM_PIN_0", 1)
    t0_rx.insn(flow="FLOW_JMP", imm=0)

    await host.load_program(0, t0_rx)
    await host.write(D.thr_csr(0, D.T_PC_CFG), [0, 0, (15 << 4) | (1 << 10) | 15, 0, (1 << 8) | 0, 0])
    await host.set_wheel([0])  # T0 Turbo 60 MHz
    await host.write(D.csr_addr(D.G_CTRL), 1 << 0)

    async def feed_rx_words(words):
        for w in words:
            for bit_i in range(15, -1, -1):
                b = (w >> bit_i) & 1
                dut.uio_ext_oe.value = 0x03
                dut.uio_ext_val.value = 0x02 | b
                await ClockCycles(dut.clk, 6)
                dut.uio_ext_val.value = b
                await ClockCycles(dut.clk, 6)

    # --- Part A: Continuous DMA0 RX (base=0x100, len=4) -> 2 good -> HOLD -> 2 bad + 2 stale FIFO -> UNDO -> start|RESUME ---
    await host.write(D.BE_SRAM_BASE + 0x100, [0x5555] * 8)
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x100, 4])
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.pack_dma_ctrl(start=1, direction=1, tid=0, sram_sel=0))

    # Stream 2 good words into 0x100..0x101
    await feed_rx_words([0xAAAA, 0xBBBB])
    await ClockCycles(dut.clk, 16)
    assert (await host.read(D.csr_addr(D.EXT2_DMA_CUR_ADDR))) == 0x102

    # Issue mid-stream TXN_HOLD (checkpoints cur_addr=0x102, issue_rem=2, words_done=2)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_HOLD)

    # Stream 2 bad words into 0x102..0x103 PLUS 2 extra stale bad words sitting in T0 RX FIFO!
    await feed_rx_words([0xBAD1, 0xBAD2, 0xDEAD, 0xBEEF])
    await ClockCycles(dut.clk, 16)

    ch0 = dut.user_project.u_ext2.u_dma0
    t0_rxf = dut.user_project.u_core.g_fifo[0].u_rxf
    assert int(ch0.dma_cur_addr.value) == 0x104
    assert int(t0_rxf.cnt.value) == 2, f"Expected 2 stale words in T0 RX FIFO, got {int(t0_rxf.cnt.value)}"

    # Issue TXN_UNDO and verify 1-clock rollback + 1-clock synchronous RX FIFO flush!
    undo_obs = {"ok": False}

    async def _watch_rx_undo():
        for _ in range(400):
            await RisingEdge(dut.clk)
            if int(ch0.csr_txn_undo.value) == 1:
                assert int(t0_rxf.cnt.value) == 2
                await RisingEdge(dut.clk)
                assert int(ch0.dma_cur_addr.value) == 0x102, f"cur_addr={int(ch0.dma_cur_addr.value):#x}"
                assert int(ch0.dma_issue_rem.value) == 2, f"issue_rem={int(ch0.dma_issue_rem.value)}"
                assert int(ch0.dma_words_done.value) == 2, f"words_done={int(ch0.dma_words_done.value)}"
                assert int(ch0.txn_undone.value) == 1
                assert int(t0_rxf.cnt.value) == 0, f"Stale RX FIFO not flushed in 1 clock! cnt={int(t0_rxf.cnt.value)}"
                undo_obs["ok"] = True
                return

    w_rx = cocotb.start_soon(_watch_rx_undo())
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_UNDO)
    await w_rx
    assert undo_obs["ok"], "Failed to observe 1-clock TXN_UNDO + RX FIFO flush"

    # Issue minimal start | TXN_RESUME (proving config dir=1/tid=0 preserved & no overwrite of 0x100..0x101!)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 | D.EXT2_DMA_TXN_RESUME)
    await feed_rx_words([0xCCCC, 0xDDDD])
    await ClockCycles(dut.clk, 20)

    st_a = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    cur_a = await host.read(D.csr_addr(D.EXT2_DMA_CUR_ADDR))
    assert (st_a & 0x43FF) == (0x4000 | 4), f"Resumed RX transfer did not complete cleanly: STAT=0x{st_a:04X}"
    assert cur_a == 0x104, f"Expected final cur_addr=0x104, got 0x{cur_a:03X}"
    assert int(t0_rxf.cnt.value) == 0, f"Unexpected leftover RX FIFO words: {int(t0_rxf.cnt.value)}"

    got_a = await host.read(D.BE_SRAM_BASE + 0x100, 4)
    assert got_a == [0xAAAA, 0xBBBB, 0xCCCC, 0xDDDD], f"Mid-stream resume SRAM mismatch: {[hex(x) for x in got_a]}"

    # --- Part B: Single-write atomic TXN_UNDO | TXN_RESUME while active ---
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x120, 4])
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.pack_dma_ctrl(start=1, direction=1, tid=0, sram_sel=0))
    await feed_rx_words([0x1111, 0x2222])
    await ClockCycles(dut.clk, 16)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_HOLD)
    await feed_rx_words([0xBAD9])
    await ClockCycles(dut.clk, 16)
    assert (await host.read(D.csr_addr(D.EXT2_DMA_CUR_ADDR))) == 0x123

    # Atomic rollback + immediate resume in 1 single CSR write!
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_UNDO | D.EXT2_DMA_TXN_RESUME)
    assert int(ch0.dma_busy.value) == 1 and int(ch0.dma_cur_addr.value) == 0x122 and int(ch0.dma_issue_rem.value) == 2
    await feed_rx_words([0x3333, 0x4444])
    await ClockCycles(dut.clk, 20)
    got_b = await host.read(D.BE_SRAM_BASE + 0x120, 4)
    assert got_b == [0x1111, 0x2222, 0x3333, 0x4444], f"Atomic UNDO|RESUME mismatch: {[hex(x) for x in got_b]}"

    # --- Part C: TX-direction (SRAM->TX) TXN_UNDO flushes stale TX FIFO words in 1 clock ---
    # Stop T0 so T0's TX FIFO holds all 4 pushed words un-drained
    await host.write(D.csr_addr(D.G_CTRL), 1 << 4)  # g_stop[0]
    await ClockCycles(dut.clk, 6)

    stale_tx = [0x5A01, 0x5A02, 0x5A03, 0x5A04]
    fresh_tx = [0x7701, 0x7702, 0x7703, 0x7704]
    await host.write(D.BE_SRAM_BASE + 0x140, stale_tx)
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x140, 4])
    await host.write(
        D.csr_addr(D.EXT2_DMA_CTRL),
        D.pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0, txn_hold=1),
    )
    await ClockCycles(dut.clk, 24)

    t0_txf = dut.user_project.u_core.g_fifo[0].u_txf
    assert int(t0_txf.cnt.value) == 4, f"Expected 4 stale words in T0 TX FIFO, got {int(t0_txf.cnt.value)}"

    tx_undo_obs = {"ok": False}

    async def _watch_tx_undo():
        for _ in range(400):
            await RisingEdge(dut.clk)
            if int(ch0.csr_txn_undo.value) == 1:
                assert int(t0_txf.cnt.value) == 4
                await RisingEdge(dut.clk)
                assert int(ch0.dma_cur_addr.value) == 0x140
                assert int(ch0.dma_issue_rem.value) == 4
                assert int(ch0.dma_words_done.value) == 0
                assert int(t0_txf.cnt.value) == 0, f"Stale TX FIFO not flushed in 1 clock! cnt={int(t0_txf.cnt.value)}"
                tx_undo_obs["ok"] = True
                return

    w_tx = cocotb.start_soon(_watch_tx_undo())
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_UNDO)
    await w_tx
    assert tx_undo_obs["ok"], "Failed to observe 1-clock TX-direction TXN_UNDO + TX FIFO flush"

    # Replace SRAM payload and resume with start | TXN_RESUME -> verify only fresh words enter T0 TX FIFO!
    await host.write(D.BE_SRAM_BASE + 0x140, fresh_tx)
    pushed_tx = []

    async def _cap_tx_pushes():
        for _ in range(400):
            await RisingEdge(dut.clk)
            if int(dut.user_project.u_ext2.tx_fifo_push.value) & 0x1:
                pushed_tx.append(int(dut.user_project.u_ext2.tx_fifo_wdata.value))
                if len(pushed_tx) == 4:
                    return

    cap = cocotb.start_soon(_cap_tx_pushes())
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 | D.EXT2_DMA_TXN_RESUME)
    await cap
    assert pushed_tx == fresh_tx, f"TX resumed words mismatch: {[hex(x) for x in pushed_tx]}"
    assert int(t0_txf.cnt.value) == 4 and int(t0_txf.rdata.value) == fresh_tx[0], (
        f"TX FIFO head stale after flush+resume: cnt={int(t0_txf.cnt.value)}, rdata=0x{int(t0_txf.rdata.value):04X}"
    )

    dut._log.info(
        "C4-MIDSTREAM-RESUME+FLUSH PASS: RX HOLD->BAD+2_STALE_FIFO->1cyc_UNDO_FLUSH->RESUME="
        "[0xAAAA,0xBBBB,0xCCCC,0xDDDD], atomic UNDO|RESUME PASS, TX 4-word stale FIFO flush PASS!"
    )

