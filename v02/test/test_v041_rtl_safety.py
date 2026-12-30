"""
BRAAVOS v0.4.1 Live Full-Chip RTL Hardware Safety & Diagnostics Suite.

Proves all 10 v0.4.1 RTL hardware guarantees on live `tt_um_lucasew0_braavos_v02`:
  1. CSR_HW_REV (0x80FA) == 0x0401, G_ID (0x8081) == 0xC402, PIN_OD_MASK/FIFO_DROP_STAT defaults.
  2. Hard post-mux hardware open-drain clamp (CSR_PIN_OD_MASK) AFTER u_pin_fe, u_la_fuzz, and u_ext3:
     0 OD violations under simultaneous VLIW push-pull HIGH, TCAM hold/pulse HIGH, LA FORCE_1,
     Ext3 STUCK1, release, and simultaneous rst_n!
  3. Consumer-side txf_flush_i priority over TX_PULL / FLOW_PULL_WAIT: 0 stale head words latched
     or launched onto wire when unquiesced live VLIW collides on exact TXN_UNDO cycle.
  4. Hardware-safe 1-cycle be_rst_req soft-reset read-pipe drain while be_run=1 & prefetch/LD in flight:
     0 stale rd2 corruption delivered to freshly reset Byte Engine; Host SPI reads untouched.
  5. Hardware wrap=0 in-bounds clamp (base=0x1FD, len=5 -> len=3, exact 0x1FD..0x1FF transfer,
     exact 0-error TXN_HOLD/UNDO/RESUME rewind, dma_cfg_err set; wrap=1 unchanged).
  6. Hardware pair_mode RX-DMA rejection (tid in {0,1}) + dual-channel same-(tid, dir) conflict
     rejection (dma_busy=0, dma_armed_xbar=0, dma_cfg_err=1).
  7. Race-free W1C CSR_FIFO_DROP_STAT catching TX/RX/H2B/B2H/dma_cfg_err drops and preserving
     same-cycle drop events under concurrent W1C clear.
  8. Atomic TMR_LO/TMR_HI & TCAP_LO/TCAP_HI read-latching across 0x00FFFF->0x010000 rollover,
     24-bit 0xFFFFFF->0x000000 wrap, simultaneous new event capture, and direct HI reads.
  9. LA_STAT[15] la_wrapped sticky flag & exact chronological rotation across stops at entries
     510, 511, 512 (0), and multiple wraps (>1100 entries).
 10. Strict bus window address decode (0x0000..0x01FF, 0x4000..0x43FF, 0x6000..0x61FF, 0x8000..0x81FF):
     unmapped reads return 0x0000, unmapped writes have 0 side effects.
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

_clk_task = None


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


async def reset_dut(dut, half: int = 4) -> V02Host:
    global _clk_task
    if _clk_task is None or _clk_task.done():
        _clk_task = cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())
    dut.ena.value = 1
    dut.rst_n.value = 0
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.uio_ext_oe.value = 0
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 8)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 6)
    return V02Host(dut, half=half)


@cocotb.test()
async def test_01_hw_rev_and_chip_id(dut):
    """CSR_HW_REV (0x80FA) == 0x0401, G_ID (0x8081) == 0xC402, new CSR defaults & RW."""
    host = await reset_dut(dut)
    gid = await host.read(D.csr_addr(D.G_ID))
    hw_rev = await host.read(D.csr_addr(D.HW_REV))
    od_mask = await host.read(D.csr_addr(D.PIN_OD_MASK))
    drop_stat = await host.read(D.csr_addr(D.FIFO_DROP_STAT))

    assert gid == 0xC402, f"G_ID mismatch: 0x{gid:04X} != 0xC402"
    assert hw_rev == 0x0401, f"HW_REV mismatch: 0x{hw_rev:04X} != 0x0401"
    assert od_mask == 0x0000, f"PIN_OD_MASK reset default mismatch: 0x{od_mask:04X}"
    assert drop_stat == 0x0000, f"FIFO_DROP_STAT reset default mismatch: 0x{drop_stat:04X}"

    # PIN_OD_MASK RW 8-bit check (upper byte masked to 0)
    await host.write(D.csr_addr(D.PIN_OD_MASK), 0xFF5A)
    assert (await host.read(D.csr_addr(D.PIN_OD_MASK))) == 0x005A
    # HW_REV is RO
    await host.write(D.csr_addr(D.HW_REV), 0xBEEF)
    assert (await host.read(D.csr_addr(D.HW_REV))) == 0x0401


@cocotb.test()
async def test_02_hard_postmux_od_clamp(dut):
    """Hard post-mux OD clamp prevents push-pull HIGH from VLIW, TCAM, LA fuzzer, Ext3 fuzzer, & rst."""
    host = await reset_dut(dut)
    od_bits = 0x07  # uio[2:0] hard open-drain clamped on pulled-up bus; uio[3] unclamped push-pull
    await host.write(D.csr_addr(D.PIN_OD_MASK), od_bits)

    od_violations = 0
    saw_low_drive = False
    saw_pp_high_unmasked = False
    stop_mon = False

    async def od_monitor():
        nonlocal od_violations, saw_low_drive, saw_pp_high_unmasked
        while not stop_mon:
            await RisingEdge(dut.clk)
            out_v = int(dut.uio_out.value)
            oe_v = int(dut.uio_oe.value)
            if (out_v & oe_v & od_bits) != 0:
                od_violations += 1
            if (oe_v & 0x01) and ((out_v & 0x01) == 0):
                saw_low_drive = True
            if (oe_v & 0x08) and (out_v & 0x08):
                saw_pp_high_unmasked = True

    mon_task = cocotb.start_soon(od_monitor())

    # Route T0 lanes 0,1,2,3 -> uio[0,1,2,3] with T_LANECFG od_mask=0 (deliberately raw push-pull!)
    for p in range(4):
        await host.write(D.csr_addr(D.PINSEL_BASE + p), D.pinsel_val(1, 0, p))
    await host.write(D.thr_csr(0, D.T_LANECFG), 0x0F00)  # od_mask=0, init_oe=4'hF, init_out=0
    p0 = V02Asm(origin=0)
    p0.label("lp")
    p0.insn(tx="C1", oe="L0_DRV", ss="L1_1")  # tries push-pull HIGH on uio[0], uio[1]
    p0.insn(tx="L2_1", ss="L3_1")             # tries push-pull HIGH on uio[2], uio[3]
    p0.insn(tx="C0", oe="L0_DRV", ss="L1_0")  # drives LOW on uio[0], uio[1]
    p0.jmp("lp")
    await host.load_program(0, p0)
    await host.set_wheel([0])
    await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
    await ClockCycles(dut.clk, 20)

    # Raw TCAM Reflex rule attempting push-pull HIGH HOLD on pin 0 (wildcard match always!)
    tcam_act_hold = D.pack_tcam_act(pin=0, drv_en=1, out_val=1, oe_val=1, hold=1, en=1)
    await host.write(D.tcam_csr(0, 0), [0x0000, 0x0000, tcam_act_hold])
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0001)
    await ClockCycles(dut.clk, 12)
    # Also test TCAM PULSE push-pull HIGH on pin 0
    tcam_act_pulse = D.pack_tcam_act(pin=0, drv_en=1, out_val=1, oe_val=1, hold=0, en=1)
    await host.write(D.tcam_csr(0, 2), tcam_act_pulse)
    await ClockCycles(dut.clk, 12)

    # Raw LA Glitch Fuzzer attempting FUZZ_FORCE_1 on pin 1
    await host.write(D.csr_addr(D.FUZZ_DLY_LO), [0, 0])
    fuzz_ctrl = (1 << 0) | (1 << 3) | (D.FUZZ_FORCE_1 << 6) | (20 << 8)
    await host.write(D.csr_addr(D.FUZZ_CTRL), fuzz_ctrl)
    await ClockCycles(dut.clk, 10)

    # Raw Ext3 Autonomous Fuzzer attempting EXT3_FMODE_STUCK1 on pin 2
    await host.write(D.csr_addr(D.EXT3_PIN_MASK), (1 << 2) | (4 << 8))
    await host.write(D.csr_addr(D.EXT3_DELAY), 0)
    await host.write(D.csr_addr(D.EXT3_WIDTH), 20)
    ext3_ctrl = (1 << 0) | (D.EXT3_FMODE_STUCK1 << 4) | (1 << 9)  # arm + sw_trig + STUCK1
    await host.write(D.csr_addr(D.EXT3_CTRL), ext3_ctrl)
    await ClockCycles(dut.clk, 10)

    # Assert simultaneous rst_n=0 while ALL overrides & fuzzers are actively firing!
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 8)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 6)

    stop_mon = True
    await mon_task

    assert od_violations == 0, f"Post-mux OD clamp VIOLATED {od_violations} times!"
    assert saw_low_drive, "Expected OD-masked pin 0 to still drive LOW (out=0, oe=1)"
    assert saw_pp_high_unmasked, "Expected unmasked pin 3 to still drive push-pull HIGH"


@cocotb.test()
async def test_03_tx_flush_priority_over_tx_pull(dut):
    """Consumer-side txf_flush_i suppresses TX_PULL & FLOW_PULL_WAIT so 0 stale words latch into TSR."""
    host = await reset_dut(dut)
    core = dut.user_project.u_core

    # Stage 512 distinct non-zero payload words in SRAM #3 so no uninitialized X enters TSR
    for blk in range(0, 512, 64):
        await host.write(blk, [0xB000 | (blk + i) for i in range(64)])

    # Tight RPT TX_PULL loop on Thread 0 in 60 MHz Turbo wheel [0]: executes TX_PULL every 2 cycles
    prog = V02Asm(origin=0)
    prog.label("lp")
    prog.rpt(body_len=2, count=120)
    prog.insn(tx="PULL", ss="L1_0")
    prog.insn(tx="TSR", ss="L1_1")
    prog.jmp("lp")
    await host.load_program(0, prog)
    await host.write(D.thr_csr(0, D.T_PC_CFG), [0, 0, 0x000F, 0x0300, 0, 0])
    await host.set_wheel([0])

    # Start TX DMA CH0 -> T0 TX FIFO (len=0 => 512 words, wrap=1) with HOLD checkpoint
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0, 0])
    await host.write(
        D.csr_addr(D.EXT2_DMA_CTRL),
        D.pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0, wrap=1, txn_hold=1),
    )
    await ClockCycles(dut.clk, 12)
    await host.write(D.csr_addr(D.G_CTRL), 1 << 0)

    col_hits = 0
    pop_leaks = 0
    tsr_corrupt = 0
    stop_mon = False

    async def flush_monitor():
        nonlocal col_hits, pop_leaks, tsr_corrupt
        while not stop_mon:
            await RisingEdge(dut.clk)
            if (int(core.ex_commit.value) == 1
                    and int(core.ex_tid.value) == 0
                    and int(core.ex_tx.value) == D.TX_PULL
                    and (int(core.txf_empty.value) & 1) == 0
                    and (int(core.txf_flush_i.value) & 1) == 1):
                col_hits += 1
                tsr_before = int(core.t_tsr[0].value)
                if (int(core.txf_pop.value) & 1) != 0:
                    pop_leaks += 1
                await RisingEdge(dut.clk)
                tsr_after = int(core.t_tsr[0].value)
                if tsr_after != tsr_before:
                    tsr_corrupt += 1

    mon = cocotb.start_soon(flush_monitor())

    # Fire HOLD + UNDO|RESUME across both even/odd cycle parities
    for wait_c in (0, 1, 0, 1):
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_HOLD)
        if wait_c:
            await ClockCycles(dut.clk, wait_c)
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_UNDO | D.EXT2_DMA_TXN_RESUME)
        await ClockCycles(dut.clk, 8)

    stop_mon = True
    await mon
    await host.write(D.csr_addr(D.G_CTRL), 0x00F0)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)

    assert col_hits >= 1, "Did not hit exact TX_PULL && txf_flush_i collision cycle!"
    assert pop_leaks == 0, f"txf_pop leaked {pop_leaks} times on txf_flush_i cycle!"
    assert tsr_corrupt == 0, f"Stale head word latched into TSR {tsr_corrupt} times on txf_flush_i cycle!"


@cocotb.test()
async def test_04_be_soft_reset_read_pipe_drain(dut):
    """1-cycle G_CTRL[10] soft-reset while be_run=1 & prefetch/LD in flight delivers 0 stale rd2."""
    host = await reset_dut(dut)
    top = dut.user_project

    # Phase 1: tight busy loop polluting r1..r7 & issuing continuous SRAM LD + prefetch reads
    p1_src = """
        li   r1, 0xAA
        lui  r1, 0x55
        li   r2, 0xBB
        li   r3, 0xCC
        li   r4, 0xDD
        li   r5, 0xEE
        li   r6, 0xFF
        li   r7, 0x100
    loop:
        ld   r2, [r7 + 0]
        add  r1, r2
        ld   r3, [r7 + 1]
        xor  r1, r3
        b    loop
    """
    p1_words, _ = byte_assemble(p1_src)

    # Phase 2: immediately dumps r1..r6 to SRAM[0x080..0x085] BEFORE touching them (catches any stale rd2!)
    # then computes deterministic checksum into SRAM[0x090] and halts.
    p2_src = """
        st   r1, [r0 + 0]
        li   r7, 0x80
        st   r1, [r7 + 0]
        st   r2, [r7 + 1]
        st   r3, [r7 + 2]
        st   r4, [r7 + 3]
        st   r5, [r7 + 4]
        st   r6, [r7 + 5]
        li   r1, 0x42
        lui  r1, 0x12
        li   r2, 0x34
        add  r1, r2
        st   r1, [r7 + 16]
        halt
    """
    p2_words, _ = byte_assemble(p2_src)

    for phase in range(6):
        await host.write(0x0000, p1_words)
        await host.write(0x0100, [0xCAFE, 0xBABE])
        await host.write(0x0080, [0xDEAD] * 8)
        await host.write(0x0090, 0xBEEF)

        # Start BE (be_run=1) and let it reach active LD/prefetch
        await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
        await ClockCycles(dut.clk, 18 + phase)

        stale_be_rvalid = 0
        zombie_be_gnt = 0
        saw_be_rst = False
        post_rst_watch = 0
        stop_mon = False

        async def be_mon():
            nonlocal stale_be_rvalid, zombie_be_gnt, saw_be_rst, post_rst_watch
            while not stop_mon:
                await RisingEdge(dut.clk)
                br = int(top.be_rst_req.value)
                if br:
                    saw_be_rst = True
                    post_rst_watch = 3
                    if int(top.be_gnt.value) != 0:
                        zombie_be_gnt += 1
                    if (int(top.rd1.value) and int(top.rd_by_be1.value)) or (
                        int(top.rd2.value) and int(top.rd_by_be2.value)
                    ):
                        stale_be_rvalid += 1
                elif post_rst_watch > 0:
                    post_rst_watch -= 1
                    # On the cycle right after be_rst_req, BE has just reset and has NOT completed a 2-cycle fetch yet!
                    if post_rst_watch == 2 and int(top.rd2.value) and int(top.rd_by_be2.value):
                        stale_be_rvalid += 1

        mon = cocotb.start_soon(be_mon())
        # Live 1-cycle soft-reset WHILE be_run=1 (no prior be_run=0 drain!) + immediate stop
        await host.write(D.csr_addr(D.G_CTRL), (1 << 10) | (1 << 9))
        # Verify Host SPI read right after soft-reset is 100% untouched!
        gid = await host.read(D.csr_addr(D.G_ID))
        stop_mon = True
        await mon

        assert gid == 0xC402, f"Host SPI read corrupted across be_rst_req: 0x{gid:04X}"
        assert saw_be_rst, "Never observed be_rst_req pulse!"
        assert zombie_be_gnt == 0, f"Zombie be_gnt fired during be_rst_req (phase={phase})!"
        assert stale_be_rvalid == 0, f"Stale rd_by_be leaked across be_rst_req (phase={phase})!"

        # Load Phase 2 and run to halt — verify zero register pollution!
        await host.write(0x0000, p2_words)
        await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
        for _ in range(80):
            st = await host.read(D.csr_addr(D.BE_STAT))
            if (st & (1 << 9)) == 0:
                break
        reg_dump = await host.read(0x0080, n=6)
        chk = await host.read(0x0090)
        assert reg_dump == [0] * 6, f"Phase 2 pre-init regs polluted (phase={phase}): {reg_dump}"
        assert chk == 0x1276, f"Phase 2 checksum mismatch: 0x{chk:04X} != 0x1276"


@cocotb.test()
async def test_05_dma_wrap0_inbounds_clamp_and_txn_rewind(dut):
    """wrap=0 overshoot (base=0x1FD, len=5) clamps to len=3 (0x1FD..0x1FF), exact TXN rewind, dma_cfg_err=1."""
    host = await reset_dut(dut)
    await host.write(0x01FC, [0x9999, 0xA101, 0xA102, 0xA103])
    await host.write(0x0000, [0x5555, 0x5556])

    # Clear drop status
    await host.write(D.csr_addr(D.FIFO_DROP_STAT), 0x0FFF)

    # Start CH0 TX DMA wrap=0 with base=0x1FD, len=5 (overshoots by 2) + TXN_HOLD
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x1FD, 5])
    await host.write(
        D.csr_addr(D.EXT2_DMA_CTRL),
        D.pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0, wrap=0, txn_hold=1),
    )
    await ClockCycles(dut.clk, 20)

    # Verify dma_cfg_err[0] set AND exactly 3 words queued (clamped from 5 -> 3)!
    drop_stat = await host.read(D.csr_addr(D.FIFO_DROP_STAT))
    assert (drop_stat & D.DMA_CFG_ERR0) != 0, f"Expected DMA_CFG_ERR0 set, got 0x{drop_stat:04X}"
    ch0_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    assert (ch0_stat & 0x3FF) == 3, f"Expected clamped wdone=3, got STAT=0x{ch0_stat:04X}"
    assert (ch0_stat & (1 << 14)) != 0, f"Expected dma_done=1 after 3 clamped words, STAT=0x{ch0_stat:04X}"

    # TXN_UNDO -> exact rewind to base=0x1FD, rem=3, wdone=0!
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_UNDO)
    cur_addr = await host.read(D.csr_addr(D.EXT2_DMA_CUR_ADDR))
    ch0_stat_u = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    assert cur_addr == 0x1FD, f"TXN_UNDO rewind addr mismatch: 0x{cur_addr:03X} != 0x1FD"
    assert (ch0_stat_u & 0x3FF) == 0, f"TXN_UNDO wdone not 0: STAT=0x{ch0_stat_u:04X}"

    # Now TXN_RESUME and drain via Thread 0 -> verify exact 3 words [0xA101, 0xA102, 0xA103]
    p_tx = V02Asm(origin=0)
    p_tx.set_y(2)
    p_tx.label("lp")
    p_tx.insn(flow="FLOW_PULL_WAIT")
    p_tx.jnz_y("lp")
    p_tx.halt()
    await host.load_program(0, p_tx)
    await host.write(D.thr_csr(0, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    await host.set_wheel([0])

    popped = []
    stop_mon = False

    async def tx_mon():
        core = dut.user_project.u_core
        while not stop_mon:
            await RisingEdge(dut.clk)
            if (int(core.txf_pop.value) & 1) and not (int(core.txf_empty.value) & 1):
                popped.append(int(core.txf_rdata[0].value))

    mon = cocotb.start_soon(tx_mon())
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_RESUME | 1)
    await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
    await ClockCycles(dut.clk, 60)
    stop_mon = True
    await mon

    assert popped == [0xA101, 0xA102, 0xA103], f"Clamped TX payload mismatch: {[hex(x) for x in popped]}"

    # Verify wrap=1 with base=0x1FD, len=5 is 100% UNCHANGED (no clamp, no dma_cfg_err!)
    await host.write(D.csr_addr(D.FIFO_DROP_STAT), 0x0FFF)
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x1FD, 5])
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.pack_dma_ctrl(start=1, direction=0, tid=1, sram_sel=0, wrap=1))
    await ClockCycles(dut.clk, 20)
    drop_w1 = await host.read(D.csr_addr(D.FIFO_DROP_STAT))
    assert (drop_w1 & D.DMA_CFG_ERR0) == 0, f"wrap=1 unexpectedly set DMA_CFG_ERR0: 0x{drop_w1:04X}"
    ch0_w1 = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    assert (ch0_w1 & (1 << 15)) != 0 and (ch0_w1 & 0x3FF) == 4, f"wrap=1 should hold 4 in FIFO + 1 in skid: 0x{ch0_w1:04X}"
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)  # abort


@cocotb.test()
async def test_06_dma_pair_mode_and_dual_ch_conflict_rejection(dut):
    """pair_mode RX DMA on tid<2 AND dual-channel same-(tid,dir) rejected in HW with dma_cfg_err=1."""
    host = await reset_dut(dut)
    await host.write(D.csr_addr(D.FIFO_DROP_STAT), 0x0FFF)

    # 1. Enable pair_mode=1
    await host.write(D.csr_addr(D.PAIR_CTRL), (8 << 8) | 1)

    # Attempt RX DMA on tid=0 (CH0) -> MUST be rejected!
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x020, 4])
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.pack_dma_ctrl(start=1, direction=1, tid=0, sram_sel=0))
    st0 = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    drop0 = await host.read(D.csr_addr(D.FIFO_DROP_STAT))
    assert (st0 & (1 << 15)) == 0, f"pair_mode RX DMA tid=0 not rejected! STAT=0x{st0:04X}"
    assert (drop0 & D.DMA_CFG_ERR0) != 0, f"Expected DMA_CFG_ERR0 set on pair_mode RX tid=0: 0x{drop0:04X}"

    # Attempt RX DMA on tid=1 (CH1) -> MUST be rejected!
    await host.write(D.csr_addr(D.EXT2_DMA1_BASE), [0x040, 4])
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), D.pack_dma_ctrl(start=1, direction=1, tid=1, sram_sel=0))
    st1 = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    drop1 = await host.read(D.csr_addr(D.FIFO_DROP_STAT))
    assert (st1 & (1 << 15)) == 0, f"pair_mode RX DMA tid=1 not rejected! STAT=0x{st1:04X}"
    assert (drop1 & D.DMA_CFG_ERR1) != 0, f"Expected DMA_CFG_ERR1 set on pair_mode RX tid=1: 0x{drop1:04X}"

    # RX DMA on tid=2 while pair_mode=1 MUST succeed!
    await host.write(D.csr_addr(D.FIFO_DROP_STAT), 0x0FFF)
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x060, 4])
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.pack_dma_ctrl(start=1, direction=1, tid=2, sram_sel=0))
    st0_ok = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    drop_ok = await host.read(D.csr_addr(D.FIFO_DROP_STAT))
    assert (st0_ok & (1 << 15)) != 0, f"RX DMA tid=2 wrongly rejected under pair_mode! STAT=0x{st0_ok:04X}"
    assert (drop_ok & (D.DMA_CFG_ERR0 | D.DMA_CFG_ERR1)) == 0

    # 2. Dual-channel same-(tid, dir) conflict: CH0 is active on (tid=2, dir=1) -> CH1 same (tid=2, dir=1) MUST be rejected!
    await host.write(D.csr_addr(D.EXT2_DMA1_BASE), [0x080, 4])
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), D.pack_dma_ctrl(start=1, direction=1, tid=2, sram_sel=0))
    st1_rej = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    drop_rej = await host.read(D.csr_addr(D.FIFO_DROP_STAT))
    assert (st1_rej & (1 << 15)) == 0 and (st1_rej & (1 << 13)) == 0, f"Same-(tid,dir) peer conflict not rejected: 0x{st1_rej:04X}"
    assert (drop_rej & D.DMA_CFG_ERR1) != 0, f"Expected DMA_CFG_ERR1 on peer conflict: 0x{drop_rej:04X}"

    # Different direction on SAME tid=2 (TX instead of RX) MUST succeed!
    await host.write(D.csr_addr(D.FIFO_DROP_STAT), 0x0FFF)
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), D.pack_dma_ctrl(start=1, direction=0, tid=2, sram_sel=0, xbar_trig_en=1))
    st1_armed = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    drop_armed = await host.read(D.csr_addr(D.FIFO_DROP_STAT))
    assert (st1_armed & (1 << 13)) != 0, f"Different dir on same tid wrongly rejected: 0x{st1_armed:04X}"
    assert (drop_armed & D.DMA_CFG_ERR1) == 0

    # Cleanup
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), 1 << 1)
    await host.write(D.csr_addr(D.PAIR_CTRL), 0)


@cocotb.test()
async def test_07_fifo_drop_stat_all_sources_and_race_free_w1c(dut):
    """CSR_FIFO_DROP_STAT catches TX/RX/H2B/B2H drops and preserves same-cycle drops under W1C clear."""
    host = await reset_dut(dut)
    await host.write(D.csr_addr(D.FIFO_DROP_STAT), 0x0FFF)

    # 1. TX0..TX3 drops (push 5 words into each 4-deep TX FIFO)
    for tid in range(4):
        for k in range(5):
            await host.write(D.thr_csr(tid, D.T_TXDATA), 0x1000 + tid * 16 + k)
    st = await host.read(D.csr_addr(D.FIFO_DROP_STAT))
    assert (st & 0x000F) == 0x000F, f"Expected all 4 TX drop bits set, got 0x{st:04X}"

    # 2. H2B mailbox drop (Host writes MB_DATA 5 times)
    for k in range(5):
        await host.write(D.csr_addr(D.MB_DATA), 0x2000 + k)
    st = await host.read(D.csr_addr(D.FIFO_DROP_STAT))
    assert (st & D.DROP_H2B) != 0, f"Expected DROP_H2B set, got 0x{st:04X}"

    # 3. RX0 drop (Thread 0 executes RX_PUSH 6 times)
    p_rx = V02Asm(origin=0)
    p_rx.set_y(5)
    p_rx.label("lp")
    p_rx.insn(rx="PUSH")
    p_rx.jnz_y("lp")
    p_rx.halt()
    await host.load_program(0, p_rx)
    await host.set_wheel([0])
    await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
    await ClockCycles(dut.clk, 30)
    st = await host.read(D.csr_addr(D.FIFO_DROP_STAT))
    assert (st & D.DROP_RX0) != 0, f"Expected DROP_RX0 set, got 0x{st:04X}"

    # 4. B2H mailbox drop (Byte Engine writes MB_DATA 6 times)
    be_src = """
        li r1, 6
        li r2, 0x77
    lp:
        out r2, 0xB0
        addi r1, r1, -1
        bne lp
        halt
    """
    be_words, _ = byte_assemble(be_src)
    await host.write(0x0000, be_words)
    await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
    await ClockCycles(dut.clk, 120)
    st = await host.read(D.csr_addr(D.FIFO_DROP_STAT))
    assert (st & D.DROP_B2H) != 0, f"Expected DROP_B2H set, got 0x{st:04X}"

    # 5. W1C clear selective bits
    await host.write(D.csr_addr(D.FIFO_DROP_STAT), 0x0FFF)
    assert (await host.read(D.csr_addr(D.FIFO_DROP_STAT))) == 0x0000

    # 6. Race-free W1C: continuous RX0 drop EVERY single cycle in Turbo wheel [0]
    # while Host issues W1C clear of DROP_RX0 -> DROP_RX0 MUST stay 1!
    p_flood = V02Asm(origin=0)
    p_flood.label("lp")
    p_flood.rpt(body_len=1, count=120)
    p_flood.insn(rx="PUSH")
    p_flood.jmp("lp")
    await host.load_program(0, p_flood)
    await host.set_wheel([0])
    await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
    await ClockCycles(dut.clk, 15)  # RX0 FIFO is now full and dropping EVERY cycle!

    # Issue W1C clear on DROP_RX0 while RX0 drops on the EXACT same cycle!
    saw_exact_race = False
    top = dut.user_project

    async def race_watch():
        nonlocal saw_exact_race
        for _ in range(500):
            await RisingEdge(dut.clk)
            if (int(top.csr_we.value)
                    and int(top.ca.value) == D.FIFO_DROP_STAT
                    and (int(top.b_wdata.value) & D.DROP_RX0)
                    and (int(top.fifo_drop_events.value) & D.DROP_RX0)):
                saw_exact_race = True
                # Next cycle sticky bit MUST STILL be 1!
                await RisingEdge(dut.clk)
                assert (int(top.fifo_drop_stat.value) & D.DROP_RX0) != 0, "Race-free W1C lost same-cycle RX0 drop!"
                return

    rw = cocotb.start_soon(race_watch())
    await host.write(D.csr_addr(D.FIFO_DROP_STAT), D.DROP_RX0)
    await host.write(D.csr_addr(D.G_CTRL), 0x00F0)
    await rw
    assert saw_exact_race, "Did not hit exact same-cycle W1C vs RX0 drop race!"
    assert ((await host.read(D.csr_addr(D.FIFO_DROP_STAT))) & D.DROP_RX0) != 0
    await host.write(D.csr_addr(D.FIFO_DROP_STAT), D.DROP_RX0)
    assert ((await host.read(D.csr_addr(D.FIFO_DROP_STAT))) & D.DROP_RX0) == 0


@cocotb.test()
async def test_08_atomic_timestamp_and_tcap_read_latching(dut):
    """Atomic TMR_LO/HI across 0x00FFFF->0x010000 & 24b wrap, TCAP_LO/HI across simultaneous event, & direct HI."""
    host = await reset_dut(dut)

    # 1. Direct TMR_HI read before any TMR_LO read returns live timer[23:16]
    await host.write(D.csr_addr(D.TMR_HI), 0x002A)
    hi_direct = await host.read(D.csr_addr(D.TMR_HI))
    assert hi_direct == 0x002A, f"Direct TMR_HI mismatch: 0x{hi_direct:04X} != 0x002A"

    # 2. Low-word rollover 0x00FFFF -> 0x010000 between TMR_LO read and TMR_HI read!
    # SPI read (half=4) takes ~200 cycles before bus_req, so TMR_LO=0xFEA0 guarantees TMR_LO read
    # catches 0xFFxx while live timer rolls over to 0x0100xx BEFORE TMR_HI read arrives!
    await host.write(D.csr_addr(D.TMR_HI), 0x0000)
    await host.write(D.csr_addr(D.TMR_LO), 0xFEA0)
    tmr_lo = await host.read(D.csr_addr(D.TMR_LO))
    await ClockCycles(dut.clk, 400)  # guarantee live timer[23:16] is now 0x01!
    tmr_hi = await host.read(D.csr_addr(D.TMR_HI))
    tmr_hi_live = await host.read(D.csr_addr(D.TMR_HI))
    assert tmr_lo >= 0xFEA0, f"Expected pre-rollover TMR_LO >= 0xFEA0, got 0x{tmr_lo:04X}"
    assert tmr_hi == 0x0000, f"TMR_HI TORE across rollover! got 0x{tmr_hi:04X}, expected atomic 0x0000"
    assert tmr_hi_live == 0x0001, f"Live TMR_HI after rollover expected 0x0001, got 0x{tmr_hi_live:04X}"

    # 3. 24-bit full wrap 0xFFFFFF -> 0x000000!
    await host.write(D.csr_addr(D.TMR_HI), 0x00FF)
    await host.write(D.csr_addr(D.TMR_LO), 0xFEA0)
    lo2 = await host.read(D.csr_addr(D.TMR_LO))
    await ClockCycles(dut.clk, 400)  # live timer wraps 0xFFFFFF -> 0x0000xx!
    hi2 = await host.read(D.csr_addr(D.TMR_HI))
    hi2_live = await host.read(D.csr_addr(D.TMR_HI))
    assert lo2 >= 0xFEA0, f"Expected pre-wrap TMR_LO >= 0xFEA0, got 0x{lo2:04X}"
    assert hi2 == 0x00FF, f"TMR_HI TORE across 24-bit wrap! got 0x{hi2:04X}, expected 0x00FF"
    assert hi2_live == 0x0000, f"Live TMR_HI after 24-bit wrap expected 0x0000, got 0x{hi2_live:04X}"

    # 4. Atomic TCAP_LO/TCAP_HI across simultaneous new event capture!
    # Rule 0 triggers when uio_s2[0]==0 -> captures Event A (src=0xA0)
    # Rule 1 triggers when uio_s2[1]==0 -> captures Event B (src=0xA1)
    act0 = D.pack_tcam_act(cap_ts=1, en=1)
    act1 = D.pack_tcam_act(cap_ts=1, en=1)
    await host.write(D.tcam_csr(0, 0), [0x0000, 0x0001, act0])
    await host.write(D.tcam_csr(1, 0), [0x0000, 0x0002, act1])
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0001)

    # Set timer high byte = 0x12 and fire Event A (pull uio[0] low briefly)
    await host.write(D.csr_addr(D.TMR_HI), 0x0012)
    await host.write(D.csr_addr(D.TMR_LO), 0x1100)
    dut.uio_ext_low.value = 0x01
    await ClockCycles(dut.clk, 6)
    dut.uio_ext_low.value = 0x00
    await ClockCycles(dut.clk, 6)

    # Direct TCAP_HI read before TCAP_LO read works
    tcap_hi_direct = await host.read(D.csr_addr(D.TCAP_HI))
    assert (tcap_hi_direct >> 8) == 0xA0 and (tcap_hi_direct & 0xFF) == 0x12, f"Direct TCAP_HI bad: 0x{tcap_hi_direct:04X}"

    # Read TCAP_LO (latches Event A's {0xA0, 0x12}) -> THEN fire Event B with timer_hi=0x34 BEFORE reading TCAP_HI!
    tcap_lo_a = await host.read(D.csr_addr(D.TCAP_LO))
    await host.write(D.csr_addr(D.TMR_HI), 0x0034)
    await host.write(D.csr_addr(D.TMR_LO), 0x2200)
    dut.uio_ext_low.value = 0x02
    await ClockCycles(dut.clk, 6)
    dut.uio_ext_low.value = 0x00
    await ClockCycles(dut.clk, 6)

    tcap_hi_a = await host.read(D.csr_addr(D.TCAP_HI))
    assert (tcap_hi_a >> 8) == 0xA0 and (tcap_hi_a & 0xFF) == 0x12, (
        f"TCAP_HI TORE to Event B! got 0x{tcap_hi_a:04X}, expected Event A 0xA012 (tcap_lo_a=0x{tcap_lo_a:04X})"
    )

    # Next pair read gets Event B cleanly!
    tcap_lo_b = await host.read(D.csr_addr(D.TCAP_LO))
    tcap_hi_b = await host.read(D.csr_addr(D.TCAP_HI))
    assert (tcap_hi_b >> 8) == 0xA1 and (tcap_hi_b & 0xFF) == 0x34, (
        f"Event B TCAP_HI mismatch: 0x{tcap_hi_b:04X} (lo=0x{tcap_lo_b:04X})"
    )


@cocotb.test()
async def test_09_la_wrapped_flag_and_chronological_rotation(dut):
    """LA_STAT[15] la_wrapped & exact chronological rotation at entries 510, 511, 512(0), and multi-wrap."""
    host = await reset_dut(dut)
    la = dut.user_project.u_la_fuzz

    async def drive_la_entries(n_entries: int):
        """Arm LA in 4-ch immediate wrap=1 mode (4096-cyc max run so SPI stop_cmd never splits last run)."""
        dut.uio_ext_low.value = 0xFF
        await ClockCycles(dut.clk, 4)

        # Arm LA: bit0=arm, bit2=mode_4ch=1, bit6=wrap=1, immediate trigger (trig_en=0)
        await host.write(D.csr_addr(D.LA_CTRL), (1 << 0) | (1 << 2) | (1 << 6))
        while int(la.la_running.value) == 0:
            await RisingEdge(dut.clk)

        # Feed (n_entries - 1) distinct 4-bit sample transitions; stop_cmd flushes final open run!
        expected_samples = [0x0]
        cur_sample = 0x0
        for step in range(1, n_entries):
            nxt = (step * 5 + 1) & 0xF
            if nxt == cur_sample:
                nxt ^= 0x5
            cur_sample = nxt
            expected_samples.append(cur_sample)
            dut.uio_ext_low.value = (~cur_sample) & 0xFF
            await RisingEdge(dut.clk)

        await ClockCycles(dut.clk, 2)
        await host.write(D.csr_addr(D.LA_CTRL), (1 << 1) | (1 << 2) | (1 << 6))  # stop_cmd
        await ClockCycles(dut.clk, 2)

        stat = await host.read(D.csr_addr(D.LA_STAT))
        wptr = stat & 0x3FF
        wrapped = 1 if (stat & D.LA_STAT_WRAPPED) else 0
        done = 1 if (stat & D.LA_STAT_DONE) else 0
        assert done == 1, f"LA did not assert done (n={n_entries}): STAT=0x{stat:04X}"

        read_n = 512 if wrapped else wptr
        sram_words = []
        for base in range(0, read_n, 64):
            chunk = min(64, read_n - base)
            w = await host.read(D.LA_SRAM_BASE + base, n=chunk)
            sram_words.extend(w if isinstance(w, list) else [w])
        return wptr, wrapped, sram_words, expected_samples

    # Case 1: Stop after entry 510 (511 entries: slots 0..510) -> wptr=511, wrapped=0!
    wptr, wrapped, mem, exp = await drive_la_entries(511)
    assert wptr == 511 and wrapped == 0, f"511 entries: got wptr={wptr} wrapped={wrapped}, exp 511/0"
    assert [w & 0xF for w in mem[:wptr]] == exp, "511-entry chronological sample mismatch!"

    # Case 2: Stop right on entry 511 (512 entries: slots 0..511) -> wptr=0, wrapped=1!
    wptr, wrapped, mem, exp = await drive_la_entries(512)
    assert wptr == 0 and wrapped == 1, f"512 entries: got wptr={wptr} wrapped={wrapped}, exp 0/1"
    rotated = mem[wptr:] + mem[:wptr]
    assert [w & 0xF for w in rotated] == exp[-512:], "512-entry rotated chronological sample mismatch!"

    # Case 3: Stop at entry 512 (513 entries: wraps slot 0) -> wptr=1, wrapped=1!
    wptr, wrapped, mem, exp = await drive_la_entries(513)
    assert wptr == 1 and wrapped == 1, f"513 entries: got wptr={wptr} wrapped={wrapped}, exp 1/1"
    rotated = mem[wptr:] + mem[:wptr]
    assert [w & 0xF for w in rotated] == exp[-512:], "513-entry rotated chronological sample mismatch!"

    # Case 4: Multiple wraps (1120 entries -> 1120 % 512 = 96) -> wptr=96, wrapped=1!
    wptr, wrapped, mem, exp = await drive_la_entries(1120)
    assert wptr == (1120 % 512) and wrapped == 1, f"1120 entries: got wptr={wptr} wrapped={wrapped}, exp 96/1"
    rotated = mem[wptr:] + mem[:wptr]
    assert [w & 0xF for w in rotated] == exp[-512:], "Multi-wrap rotated chronological sample mismatch!"

    # Verify re-arm clears wrapped to 0
    await host.write(D.csr_addr(D.LA_CTRL), (1 << 0) | (1 << 2) | (1 << 6))
    await host.write(D.csr_addr(D.LA_CTRL), (1 << 1) | (1 << 2) | (1 << 6))
    stat_rearm = await host.read(D.csr_addr(D.LA_STAT))
    assert (stat_rearm & D.LA_STAT_WRAPPED) == 0, f"Re-arm did not clear la_wrapped: 0x{stat_rearm:04X}"


@cocotb.test()
async def test_10_strict_bus_window_address_decode(dut):
    """Strict bus decode: unmapped reads return 0x0000 and unmapped writes have 0 side effects."""
    host = await reset_dut(dut)

    # Plant known sentinels in valid windows
    await host.write(0x0000, 0x1111)                 # BE SRAM[0]
    await host.write(0x4000, 0x2222)                 # Code SRAM[0] LO
    await host.write(0x6000, 0x3333)                 # LA SRAM[0]
    await host.write(D.csr_addr(D.PIN_OD_MASK), 0x00A5)

    # Unmapped addresses that previously aliased valid windows!
    unmapped_addrs = [
        0x0200,  # would alias BE SRAM 0x0000
        0x0E00,  # would alias BE SRAM 0x0000
        0x2000,  # unmapped region
        0x4400,  # would alias Code SRAM 0x4000
        0x4C00,  # would alias Code SRAM 0x4000
        0x6200,  # would alias LA SRAM 0x6000
        0x8200,  # would alias CSR 0x8000
        0x8281,  # would alias CSR_G_ID (0xC402)
        0x82F9,  # would alias CSR_PIN_OD_MASK (0x00A5)
        0x82FA,  # would alias CSR_HW_REV (0x0401)
        0x8E81,  # would alias CSR_G_ID
        0xFFFF,  # top of 16-bit space
    ]

    # All unmapped reads MUST return exact 0x0000
    for addr in unmapped_addrs:
        val = await host.read(addr)
        assert val == 0x0000, f"Unmapped read 0x{addr:04X} leaked 0x{val:04X} != 0x0000!"

    # All unmapped writes MUST have ZERO side effects!
    for addr in unmapped_addrs:
        await host.write(addr, 0xBEEF)

    assert (await host.read(0x0000)) == 0x1111, "Unmapped write corrupted BE SRAM[0]!"
    assert (await host.read(0x4000)) == 0x2222, "Unmapped write corrupted Code SRAM[0]!"
    assert (await host.read(0x6000)) == 0x3333, "Unmapped write corrupted LA SRAM[0]!"
    assert (await host.read(D.csr_addr(D.PIN_OD_MASK))) == 0x00A5, "Unmapped write corrupted PIN_OD_MASK!"
    assert (await host.read(D.csr_addr(D.FIFO_DROP_STAT))) == 0x0000, "Unmapped write caused FIFO_DROP_STAT side effect!"
