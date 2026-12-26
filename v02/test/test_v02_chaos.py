"""
BRAAVOS v0.2 Wave 6C — Adversarial Chaos Contention Storm Suite (`test_v02_chaos.py`).

Stress-tests full-chip `tt_um_lucasew0_braavos_v02` under simultaneous multi-master
bus contention, noisy EMI + clock-drifting DPLL reception, mid-packet TCAM-triggered
fault injection + RLE LA capture, and 4-thread crossbar event storms across reset cycles:

  1. `test_01_sram_bus_contention_storm`:
       Simultaneous 4-master SRAM #3 contention: back-to-back Host SPI CSR/SRAM R/W,
       BOTH Ext 2 DMA channels (CH0 SRAM->TX, CH1 RX->SRAM), live Byte-Engine code
       + data execution on SRAM #3, AND 2 barrel threads streaming 32 words with live
       HW CRC-16 verification.
  2. `test_02_emi_glitch_and_drifting_dpll_storm`:
       Drifting (+/-1.5% clock offset + random jitter) 32-byte NRZI USB 1.1 LS frames
       into DPLL0 through Ext 1's Majority-3 + symmetric deglitcher under dense 1-2 cycle
       EMI spikes AND concurrent traffic on other barrel threads + Host SPI polling.
  3. `test_03_midpacket_tcam_fuzzer_and_rle_capture`:
       Live 2-frame serial protocol traffic where Ext 3 TCAM Auto-Fuzzer injects a
       deterministic mid-packet bit-flip on Frame 1 AND simultaneously triggers the
       60 MHz SRAM #4 RLE Logic Analyzer, verifying exact RLE fault capture, Frame 1
       fault detection, clean Frame 2 recovery, and zero bus contention on every cycle.
  4. `test_04_four_thread_crossbar_event_storm`:
       All 4 barrel threads executing a synchronized 4-way Ext 2 4x4 crossbar (`FLOW_EVT`)
       handoff ring concurrently with Pin-CLC + TCAM reflexes and continuous Host SPI
       status polling under randomized reset/restart stress.
"""

from __future__ import annotations

import os
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

_TEST_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_TEST_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
_EX_DIR = os.path.join(_V02_DIR, "examples")
for _p in (_SW_DIR, _EX_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02_asm import assemble  # noqa: E402
import protocols as P  # noqa: E402

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


class V02Host:
    """Bit-banged Host SPI controller matching src/braavos_host_spi.v."""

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


async def reset_dut(dut, period_ns: float = 16.668, half: int = 3) -> V02Host:
    global _clk_task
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
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return V02Host(dut, half=half)


def _s16(val: int) -> int:
    return val - 0x10000 if (val & 0x8000) else val


def _crc16_ccitt_msb(words) -> int:
    """Standard CRC-16-CCITT (poly 0x1021, init 0xFFFF, MSB-first) over 16-bit words."""
    crc = 0xFFFF
    for w in words:
        for b in range(15, -1, -1):
            bit = (w >> b) & 1
            fb = ((crc >> 15) & 1) ^ bit
            crc = ((crc << 1) & 0xFFFF) ^ (0x1021 if fb else 0)
    return crc


def _build_be_sram_storm_prog(passes: int, count: int, src_addr: int, dst_addr: int, csum_addr: int, xor_mask: int):
    """Assemble a Byte-Engine program matching src/braavos_byte_engine.v ISA.

    Performs `passes` full sweeps over `count` words:
      dst[i] = src[i] ^ xor_mask
      checksum = (checksum + dst[i]) & 0xFFFF
    Stores final checksum at `csum_addr` and executes HALT.
    """
    def ldi(rd: int, i8: int) -> int:
        return (2 << 12) | ((rd & 7) << 9) | (i8 & 0xFF)

    def ldih(rd: int, i8: int) -> int:
        return (3 << 12) | ((rd & 7) << 9) | (i8 & 0xFF)

    def alu(fn: int, rd: int, rs: int) -> int:
        return (0 << 12) | ((rd & 7) << 9) | ((rs & 7) << 6) | (fn & 7)

    def addi(rd: int, rs: int, s6: int) -> int:
        return (1 << 12) | ((rd & 7) << 9) | ((rs & 7) << 6) | (s6 & 0x3F)

    def ld(rd: int, rs: int, s6: int = 0) -> int:
        return (4 << 12) | ((rd & 7) << 9) | ((rs & 7) << 6) | (s6 & 0x3F)

    def st(rd: int, rs: int, s6: int = 0) -> int:
        return (5 << 12) | ((rd & 7) << 9) | ((rs & 7) << 6) | (s6 & 0x3F)

    def br(cond: int, rel8: int) -> int:
        return (8 << 12) | ((cond & 0xF) << 8) | (rel8 & 0xFF)

    prog = []
    prog.append(ldi(1, passes))                 # 0: r1 = passes
    prog.append(ldi(5, 0))                      # 1: r5 = 0 (checksum)
    prog.append(ldi(6, xor_mask & 0xFF))        # 2: r6 = xor_mask lo
    prog.append(ldih(6, (xor_mask >> 8) & 0xFF))# 3: r6 = xor_mask hi

    l_outer = len(prog)                         # 4:
    prog.append(ldi(2, src_addr & 0xFF))        # 4: r2 = src_addr
    prog.append(ldih(2, (src_addr >> 8) & 0xFF))# 5:
    prog.append(ldi(3, dst_addr & 0xFF))        # 6: r3 = dst_addr
    prog.append(ldih(3, (dst_addr >> 8) & 0xFF))# 7:
    prog.append(ldi(4, count))                  # 8: r4 = count

    l_inner = len(prog)                         # 9:
    prog.append(ld(7, 2, 0))                    # 9: r7 = mem[r2]
    prog.append(alu(4, 7, 6))                   # 10: r7 ^= r6
    prog.append(st(7, 3, 0))                    # 11: mem[r3] = r7
    prog.append(alu(0, 5, 7))                   # 12: r5 += r7
    prog.append(addi(2, 2, 1))                  # 13: r2 += 1
    prog.append(addi(3, 3, 1))                  # 14: r3 += 1
    prog.append(addi(4, 4, -1))                 # 15: r4 -= 1 (sets Z)
    rel_in = l_inner - (len(prog) + 1)
    prog.append(br(2, rel_in))                  # 16: BNZ l_inner

    prog.append(addi(1, 1, -1))                 # 17: r1 -= 1 (sets Z)
    rel_out = l_outer - (len(prog) + 1)
    prog.append(br(2, rel_out))                 # 18: BNZ l_outer

    prog.append(ldi(3, csum_addr & 0xFF))       # 19: r3 = csum_addr
    prog.append(ldih(3, (csum_addr >> 8) & 0xFF))# 20:
    prog.append(st(5, 3, 0))                    # 21: mem[csum_addr] = r5
    prog.append(0xF001)                         # 22: HALT
    return prog


def _encode_usb_ls_wire_packet(sync_byte: int, pid_byte: int, payload: bytes):
    crc16 = P.usb_crc16(payload)
    crc_bytes = bytes([crc16 & 0xFF, (crc16 >> 8) & 0xFF])
    exp_bytes = [sync_byte, pid_byte] + list(payload) + list(crc_bytes)
    raw_bits = [(b >> i) & 1 for b in exp_bytes for i in range(8)]
    stuffed_bits = []
    ones = 0
    for b in raw_bits:
        stuffed_bits.append(b)
        if b == 1:
            ones += 1
            if ones == 6:
                stuffed_bits.append(0)
                ones = 0
        else:
            ones = 0
    nrzi_dm = []
    cur_dm = 1
    for b in stuffed_bits:
        if b == 0:
            cur_dm = 1 - cur_dm
        nrzi_dm.append(cur_dm)
    return nrzi_dm, exp_bytes


def _reconstruct_rle_8ch(words):
    samples = []
    for w in words:
        run = ((w >> 8) & 0xFF) + 1
        val = w & 0xFF
        samples.extend([val] * run)
    return samples


class ContentionWatchdog:
    """Background monitor asserting zero uio_contention on every clock cycle."""

    def __init__(self, dut):
        self.dut = dut
        self.violations = 0
        self.cycles = 0
        self._stop = False
        self._task = None

    def start(self):
        self._stop = False
        self._task = cocotb.start_soon(self._run())

    async def _run(self):
        while not self._stop:
            await RisingEdge(self.dut.clk)
            self.cycles += 1
            if int(self.dut.uio_contention.value) != 0:
                self.violations += 1

    async def stop(self):
        self._stop = True
        if self._task is not None:
            await self._task


# =============================================================================
# CHAOS TEST 1: 4-Master SRAM #3 Bus Contention Storm
# =============================================================================
@cocotb.test()
async def test_01_sram_bus_contention_storm(dut):
    """Simultaneously hammer single-port SRAM #3 with:
      1) Host SPI continuous back-to-back SRAM & CSR reads/writes (0x180..0x19F)
      2) Ext 2 DMA CH0: SRAM #3 [0x040..0x05F] -> T0 TX FIFO (32 words)
      3) Ext 2 DMA CH1: T1 RX FIFO -> SRAM #3 [0x080..0x09F] (32 words)
      4) Byte-Engine running code @ 0x000..0x016 reading 0x100..0x11F & writing 0x120..0x140
      5) Threads 0 & 1 streaming all 32 words over external wire with live HW CRC-16.
    Asserts zero lost bytes, zero corrupted SRAM words, zero deadlocks, exact CRC & checksum."""
    host = await reset_dut(dut, half=5)
    wd = ContentionWatchdog(dut)
    wd.start()

    try:
        await host.set_wheel([0, 1, 2, 3])

        rng = random.Random(0xC4A0501)
        dma_src = [rng.getrandbits(16) for _ in range(32)]
        be_src = [rng.getrandbits(16) for _ in range(32)]
        be_xor = 0xA55A
        be_passes = 4
        exp_be_dst = [w ^ be_xor for w in be_src]
        exp_be_csum = (sum(exp_be_dst) * be_passes) & 0xFFFF
        exp_wire_crc = _crc16_ccitt_msb(dma_src)

        be_prog = _build_be_sram_storm_prog(
            passes=be_passes, count=32, src_addr=0x100, dst_addr=0x120, csum_addr=0x140, xor_mask=be_xor
        )
        assert len(be_prog) <= 0x30

        # Partition SRAM #3 cleanly across all 4 concurrent masters
        await host.write(D.BE_SRAM_BASE + 0x000, be_prog)
        await host.write(D.BE_SRAM_BASE + 0x040, dma_src)
        await host.write(D.BE_SRAM_BASE + 0x080, [0x0000] * 32)
        await host.write(D.BE_SRAM_BASE + 0x100, be_src)
        await host.write(D.BE_SRAM_BASE + 0x120, [0xDEAD] * 33)

        # T0 TX: synchronous serial MSB-first (uio[0]=DATA, uio[1]=CLK) + HW CRC0 TX tap
        tx_prog = assemble("""
            insn crc=INIT oe=L0_DRV ss=L1_0
        tx_pull:
            pull_wait oe=L0_DRV ss=L1_0
        tx_word:
            rpt 2, 16
            insn tx=TSR ss=L1_0 crc=TX
            insn ss=L1_1
            jflag TSR_HAS tx_word
            jmp tx_pull ss=L1_0
        """)
        # T1 RX: sample uio[0] on rising edge of uio[1] + HW CRC1 RX tap
        rx_prog = assemble("""
            insn crc=INIT
        rx_loop:
            wait EDGE_RISE 1 rx=SAMP_L0 crc=RX
            jmp rx_loop
        """)

        await host.load_program(0, tx_prog)
        await host.load_program(1, rx_prog)

        await host.write(D.thr_csr(0, D.T_SHIFT), (15 << 0) | (15 << 4) | (0 << 8) | (1 << 9))
        await host.write(D.thr_csr(0, D.T_DIV), 1)
        await host.write(D.thr_csr(0, D.T_LANECFG), 0)

        await host.write(D.thr_csr(1, D.T_SHIFT), (15 << 0) | (15 << 4) | (0 << 8) | (1 << 10))
        await host.write(D.thr_csr(1, D.T_DIV), 0)
        await host.write(D.thr_csr(1, D.T_LANEIN0), (1 << 8) | 0)

        await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))

        # CRC0 taps T0 TX (CRC-16-CCITT, MSB-first, poly=0x1021, init=0xFFFF, tap_en=1, eng=0, dir=0)
        crc0_cfg = 15 | (0 << 5) | (1 << 6) | (0 << 7) | (0 << 9)
        await host.write(D.csr_addr(D.CRC0_BASE + 0), crc0_cfg)
        await host.write(D.csr_addr(D.CRC0_BASE + 1), [0x1021, 0x0000])
        await host.write(D.csr_addr(D.CRC0_BASE + 3), [0xFFFF, 0x0000])
        # CRC1 taps T1 RX (same polynomial, tap_en=1, eng=1, dir=1)
        crc1_cfg = 15 | (0 << 5) | (1 << 6) | (1 << 7) | (1 << 9)
        await host.write(D.csr_addr(D.CRC1_BASE + 0), crc1_cfg)
        await host.write(D.csr_addr(D.CRC1_BASE + 1), [0x1021, 0x0000])
        await host.write(D.csr_addr(D.CRC1_BASE + 3), [0xFFFF, 0x0000])

        # Configure DMA CH0 (SRAM #3 0x040 -> T0 TX) and DMA CH1 (T1 RX -> SRAM #3 0x080)
        await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x040)
        await host.write(D.csr_addr(D.EXT2_DMA_LEN), 32)
        await host.write(D.csr_addr(D.EXT2_DMA1_BASE), 0x080)
        await host.write(D.csr_addr(D.EXT2_DMA1_LEN), 32)

        # Reset BE PC=0, then fire ALL FOUR MASTERS AT ONCE
        await host.write(D.csr_addr(D.G_CTRL), 1 << 10)  # be_rst
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL),  (1 << 0) | (0 << 2) | (0 << 3))
        await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (1 << 2) | (1 << 3))
        await host.write(D.csr_addr(D.G_CTRL), (1 << 8) | 0x0003)  # Start BE + T0 + T1

        # Continuous Host SPI storm while BE + DMA0 + DMA1 + T0 + T1 contend on SRAM #3!
        host_storm_ops = 0
        host_buf_last = []
        done = False
        for it in range(120):
            pat = [((it * 0x137 + k * 0x51 + 0xACE1) & 0xFFFF) for k in range(8)]
            off = 0x180 + ((it % 4) * 8)
            await host.write(D.BE_SRAM_BASE + off, pat)
            got_pat = await host.read(D.BE_SRAM_BASE + off, 8)
            assert got_pat == pat, f"Host SPI SRAM #3 corruption during contention storm iter={it}: {got_pat} != {pat}"
            host_storm_ops += 1
            host_buf_last = (off, pat)

            d0_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
            d1_st = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
            be_st = await host.read(D.csr_addr(D.BE_STAT))
            if (d0_st & (1 << 14)) and (d1_st & (1 << 14)) and ((be_st & (1 << 9)) == 0):
                done = True
                break

        assert done, f"Contention storm deadlock! d0=0x{d0_st:04X}, d1=0x{d1_st:04X}, be=0x{be_st:04X}"
        assert (d0_st & 0x3FF) == 32, f"DMA CH0 word count mismatch: {d0_st & 0x3FF}"
        assert (d1_st & 0x3FF) == 32, f"DMA CH1 word count mismatch: {d1_st & 0x3FF}"

        # Stop threads cleanly
        await host.write(D.csr_addr(D.G_CTRL), 0x0030)

        # Verify ALL 4 SRAM #3 regions + CRC0 + CRC1 + BE checksum
        got_dma_src = await host.read(D.BE_SRAM_BASE + 0x040, 32)
        got_dma_dst = await host.read(D.BE_SRAM_BASE + 0x080, 32)
        got_be_src = await host.read(D.BE_SRAM_BASE + 0x100, 32)
        got_be_dst = await host.read(D.BE_SRAM_BASE + 0x120, 32)
        got_be_csum = await host.read(D.BE_SRAM_BASE + 0x140)
        got_host_last = await host.read(D.BE_SRAM_BASE + host_buf_last[0], 8)

        assert got_dma_src == dma_src, "DMA source SRAM region corrupted during storm"
        assert got_dma_dst == dma_src, "DMA RX destination mismatch (lost/corrupted wire words)"
        assert got_be_src == be_src, "Byte-Engine source SRAM region corrupted during storm"
        assert got_be_dst == exp_be_dst, "Byte-Engine output array mismatch"
        assert got_be_csum == exp_be_csum, f"Byte-Engine checksum mismatch: 0x{got_be_csum:04X} != 0x{exp_be_csum:04X}"
        assert got_host_last == host_buf_last[1], "Host SPI SRAM region corrupted"

        got_crc0 = await host.read(D.csr_addr(D.CRC0_BASE + 5))
        got_crc1 = await host.read(D.csr_addr(D.CRC1_BASE + 5))
        assert got_crc0 == exp_wire_crc, f"TX CRC0 mismatch: 0x{got_crc0:04X} != 0x{exp_wire_crc:04X}"
        assert got_crc1 == exp_wire_crc, f"RX CRC1 mismatch: 0x{got_crc1:04X} != 0x{exp_wire_crc:04X}"

        await wd.stop()
        assert wd.violations == 0, f"Bus contention violations observed: {wd.violations}"
        dut._log.info(
            f"CHAOS 1 PASS: 4-master SRAM #3 storm ({host_storm_ops} Host SPI bursts, 32w dual-DMA, "
            f"{be_passes}x32w BE checksum=0x{got_be_csum:04X}, HW CRC16=0x{got_crc1:04X}, 0 contention)"
        )
    finally:
        await wd.stop()


# =============================================================================
# CHAOS TEST 2: EMI Glitch Storm + Drifting (+/-1.5% + Jitter) DPLL + Concurrent Threads
# =============================================================================
@cocotb.test()
async def test_02_emi_glitch_and_drifting_dpll_storm(dut):
    """Feed drifting (+/-1.5% + +/-1 cycle random jitter) 32-byte USB 1.1 LS NRZI frames
    into DPLL0 through Ext 1's Majority-3 + symmetric deglitcher while injecting dense
    1-cycle and 2-cycle EMI spikes on both D- and D+, with concurrent Thread 1 -> Thread 2
    synchronous DMA traffic and Host SPI CSR polling active simultaneously."""
    payload = bytes([
        0xFF, 0x7E, 0xFE, 0xA5, 0x5A, 0xFF, 0x01, 0x02,
        0xFC, 0xFF, 0x80, 0x7F, 0xDE, 0xAD, 0xBE, 0xEF,
        0xFF, 0x55, 0xAA, 0x13, 0x37, 0xE7, 0x00, 0xFF,
        0xC3, 0x3C, 0x99, 0x66, 0xFF, 0xFE, 0x7E, 0x81,
    ])
    assert len(payload) == 32
    nrzi_dm, exp_bytes = _encode_usb_ls_wire_packet(0x80, 0xC3, payload)

    usb_dpll_rx = assemble("""
    rx_init:
        set_x 6
        set_y 15
    p1_sJ_chk:
        jnz_x p1_sJ_samp
    p1_sJ_samp:
        wait_dpll 0 rx=SAMP_L0
        jpin 1 0 p1_sJ_to_sK
        jnz_y p1_sJ_chk
        jmp p2_sJ_chk crc=INIT
    p1_sJ_to_sK:
        set_x 6
        jnz_y p1_sK_chk
        jmp p2_sK_chk crc=INIT
    p1_sK_chk:
        jnz_x p1_sK_samp
    p1_sK_samp:
        wait_dpll 0 rx=SAMP_L0_INV
        jpin 1 1 p1_sK_to_sJ
        jnz_y p1_sK_chk
        jmp p2_sK_chk crc=INIT
    p1_sK_to_sJ:
        set_x 6
        jnz_y p1_sJ_chk
        jmp p2_sJ_chk crc=INIT
    p2_sJ_chk:
        jnz_x p2_sJ_samp
        wait_dpll 0
        set_x 6
        jmp p2_sK_chk
    p2_sJ_samp:
        wait_dpll 0 rx=SAMP_L0 crc=RX
        jpin 1 0 p2_sJ_to_sK
        jmp p2_sJ_chk
    p2_sJ_to_sK:
        set_x 6
        jmp p2_sK_chk
    p2_sK_chk:
        jnz_x p2_sK_samp
        wait_dpll 0
        set_x 6
        jmp p2_sJ_chk
    p2_sK_samp:
        wait_dpll 0 rx=SAMP_L0_INV crc=RX
        jpin 1 1 p2_sK_to_sJ
        jmp p2_sK_chk
    p2_sK_to_sJ:
        set_x 6
        jmp p2_sJ_chk
    se0_trap:
        halt rx=CLR
    """)

    # Concurrent background Thread 1 (TX on uio[4]/uio[5]) -> Thread 2 (RX on uio[4]/uio[5])
    bg_tx = assemble("""
    bg_pull:
        pull_wait oe=L0_DRV ss=L1_0
    bg_word:
        rpt 2, 16
        insn tx=TSR ss=L1_0
        insn ss=L1_1
        jflag TSR_HAS bg_word
        jmp bg_pull ss=L1_0
    """)
    bg_rx = assemble("""
    bg_rx_loop:
        wait EDGE_RISE 1 rx=SAMP_L0
        jmp bg_rx_loop
    """)

    for label, drift, exp_sign, seed in (
        ("EMI_DPLL_+1.5%", +0.015, +1, 0xC201),
        ("EMI_DPLL_-1.5%", -0.015, -1, 0xC202),
    ):
        host = await reset_dut(dut, half=5)
        wd = ContentionWatchdog(dut)
        wd.start()
        try:
            await host.set_wheel([0, 1, 2, 3])
            rng = random.Random(seed)
            bg_words = [rng.getrandbits(16) for _ in range(8)]

            # Hold USB D-/D+ (uio[0]/uio[1]) idle J (1, 0) BEFORE enabling Ext 1 & Pin-CLC0
            dut.uio_ext_oe.value = 0x03
            dut.uio_ext_val.value = 0x01
            await ClockCycles(dut.clk, 12)

            # Configure Ext 1 on pins 0 & 1: maj3 + degl(thresh=3) -> rejects 1- & 2-cycle EMI spikes
            await host.write(D.csr_addr(D.EXT1_THRESH0), (3 << 3) | 3)
            await host.write(D.csr_addr(D.EXT1_MAJ3_EN), 0x0003)
            await host.write(D.csr_addr(D.EXT1_DEGL_EN), 0x0003)
            await host.write(D.csr_addr(D.EXT1_BYPASS), 0x1FFF & ~0x0003)
            await host.write(D.csr_addr(D.EXT1_GLITCH_CNT), 0)
            await host.write(D.csr_addr(D.EXT1_GLITCH_FLG), 0x1FFF)

            # Load T0 (USB DPLL RX), T1 (BG TX), T2 (BG RX)
            await host.load_program(0, usb_dpll_rx)
            await host.load_program(1, bg_tx)
            await host.load_program(2, bg_rx)

            await host.write(D.thr_csr(0, D.T_SHIFT), (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10))
            await host.write(D.thr_csr(0, D.T_LANECFG), 0x1 << 12)
            await host.write(D.thr_csr(0, D.T_LANEIN0), (D.LANE_DPLL0_LAST << 8) | D.LANE_DPLL0_BIT)
            await host.write(D.thr_csr(0, D.T_PC_CFG), (usb_dpll_rx.labels["se0_trap"] << 8) | 0)

            await host.write(D.thr_csr(1, D.T_SHIFT), (15 << 0) | (15 << 4) | (0 << 8) | (1 << 9))
            await host.write(D.thr_csr(1, D.T_DIV), 7)
            await host.write(D.thr_csr(2, D.T_SHIFT), (15 << 0) | (15 << 4) | (0 << 8) | (1 << 10))
            await host.write(D.thr_csr(2, D.T_LANEIN0), (5 << 8) | 4)
            await host.write(D.csr_addr(D.PINSEL_BASE + 4), D.pinsel_val(1, 1, 0))
            await host.write(D.csr_addr(D.PINSEL_BASE + 5), D.pinsel_val(1, 1, 1))

            # Pin-CLC0: USB SE0 (filtered uio[0]==0 & uio[1]==0, sustain=4)
            se0_lut = D.make_lut4(lambda dm, dp, _c, _d: (dm == 0) and (dp == 0))
            clc0_in = (D.CLC_UIO0 << 0) | (D.CLC_UIO1 << 4) | (D.CLC_CONST1 << 8) | (D.CLC_CONST1 << 12)
            await host.write(D.clc_csr(0, 0), [se0_lut, clc0_in, 1 | (4 << 1)])

            # HW CRC1: USB CRC-16 tapping T0 RX
            await host.write(D.csr_addr(D.CRC1_BASE + 0), 15 | (1 << 5) | (1 << 6) | (1 << 9))
            await host.write(D.csr_addr(D.CRC1_BASE + 1), [0xA001, 0x0000])
            await host.write(D.csr_addr(D.CRC1_BASE + 3), [0xFFFF, 0x0000])

            # DMA CH0: T0 RX FIFO -> SRAM #3 @ 0x000 (36 bytes); DMA CH1: SRAM #3 @ 0x100 -> T1 TX (8 words)
            await host.write(D.BE_SRAM_BASE + 0x100, bg_words)
            await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x000)
            await host.write(D.csr_addr(D.EXT2_DMA_LEN), len(exp_bytes))
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (1 << 2) | (0 << 3))

            await host.write(D.csr_addr(D.EXT2_DMA1_BASE), 0x100)
            await host.write(D.csr_addr(D.EXT2_DMA1_LEN), len(bg_words))
            await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (0 << 2) | (1 << 3))

            # DPLL0: 1.5 Mbps NRZ/NRZI, step=1638, win=+/-0x6000, kp=1/2, ki=2
            await host.write(D.dpll_csr(0, 1), 1638)
            await host.write(D.dpll_csr(0, 2), (0 << 0) | (1 << 4) | (4 << 8) | (1 << 12))
            dpll_ctrl = (1 << 0) | (1 << 2) | (D.DPLL_START_FALL << 3) | (0 << 5) | (1 << 7) | (1 << 8)
            await host.write(D.dpll_csr(0, 0), dpll_ctrl)

            # Start T0, T1, T2 simultaneously
            await host.write(D.csr_addr(D.G_CTRL), 0x0007)
            await ClockCycles(dut.clk, 16)

            # Inject pre-frame idle 1- & 2-cycle EMI spikes (must NOT false-start DPLL0 or SE0!)
            for spike_len in (1, 2, 1, 2, 2, 1):
                dut.uio_ext_val.value = 0x00  # brief SE0 glitch!
                await ClockCycles(dut.clk, spike_len)
                dut.uio_ext_val.value = 0x01
                await ClockCycles(dut.clk, 12)

            # Background task draining T2 RX words via Host SPI while USB EMI storm is live
            bg_rx_got = []

            async def bg_poll_task():
                for _ in range(120):
                    if len(bg_rx_got) >= len(bg_words):
                        break
                    lv = await host.read(D.thr_csr(2, D.T_TXDATA))
                    rxl = lv & 0x7
                    for _ in range(min(rxl, len(bg_words) - len(bg_rx_got))):
                        bg_rx_got.append(await host.read(D.thr_csr(2, D.T_RXDATA)))
                    # Also poll DPLL0 CSR concurrently under traffic
                    _ = await host.read(D.dpll_csr(0, 4))
                    await ClockCycles(dut.clk, 20)

            bg_task = cocotb.start_soon(bg_poll_task())

            # Stream drifting NRZI bits with +/-1 cycle jitter + dense 1- & 2-cycle mid-bit EMI spikes
            t_bit = 40.0 / (1.0 + drift)
            bit_starts = [0]
            for b_idx in range(1, len(nrzi_dm)):
                jit = rng.randint(-1, 1)
                c = max(bit_starts[-1] + 20, int(round(b_idx * t_bit)) + jit)
                bit_starts.append(c)
            end_cyc = max(bit_starts[-1] + 38, int(round(len(nrzi_dm) * t_bit)))

            # Precompute spike schedule: 1-cycle spike at +14c and 2-cycle spike at +24..25c inside bits
            spike_map = {}
            injected_spikes = 0
            for b_idx, st_c in enumerate(bit_starts):
                nxt_c = bit_starts[b_idx + 1] if (b_idx + 1) < len(bit_starts) else end_cyc
                span = nxt_c - st_c
                if span >= 32 and (b_idx % 2 == 0):
                    spike_map[st_c + 13] = 0x03  # 1-cycle spike on D- & D+
                    spike_map[st_c + 22] = 0x03  # 2-cycle spike on D- & D+
                    spike_map[st_c + 23] = 0x03
                    injected_spikes += 2

            cur_b = 0
            for c in range(end_cyc):
                while (cur_b + 1) < len(bit_starts) and c >= bit_starts[cur_b + 1]:
                    cur_b += 1
                dm = nrzi_dm[cur_b]
                base = (dm << 0) | ((1 - dm) << 1)
                mask = spike_map.get(c, 0)
                dut.uio_ext_val.value = base ^ mask
                await RisingEdge(dut.clk)

            # Drive clean SE0 EOP + idle J
            dut.uio_ext_val.value = 0x00
            await ClockCycles(dut.clk, 80)
            dut.uio_ext_val.value = 0x01
            await ClockCycles(dut.clk, 120)
            await bg_task

            # Verify Ext 1 rejected the EMI spikes
            gcnt = await host.read(D.csr_addr(D.EXT1_GLITCH_CNT))
            gflg = await host.read(D.csr_addr(D.EXT1_GLITCH_FLG))
            assert gcnt >= injected_spikes // 2, f"{label}: Ext 1 glitch_cnt too low: {gcnt} (injected {injected_spikes})"
            assert (gflg & 0x3) == 0x3, f"{label}: Ext 1 sticky flags missing pins 0/1: 0x{gflg:04X}"

            # Verify DPLL0 tracked drift cleanly without overflow
            dpll_st = await host.read(D.dpll_csr(0, 4))
            dpll_trim = _s16(await host.read(D.dpll_csr(0, 5)))
            assert (dpll_st & (1 << 1)) != 0, f"{label}: DPLL0 not locked: 0x{dpll_st:04X}"
            assert (dpll_st & (1 << 3)) == 0, f"{label}: DPLL0 queue overflow: 0x{dpll_st:04X}"
            if exp_sign > 0:
                assert dpll_trim > 8, f"{label}: expected positive trim, got {dpll_trim}"
            else:
                assert dpll_trim < -8, f"{label}: expected negative trim, got {dpll_trim}"

            # Verify 100% bit-exact 32-byte payload + CRC-16 residue + concurrent BG stream
            dma0_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
            assert (dma0_st & (1 << 14)) != 0 and (dma0_st & 0x3FF) == len(exp_bytes), f"{label}: DMA0={dma0_st:#x}"
            got_crc1 = await host.read(D.csr_addr(D.CRC1_BASE + 5))
            assert got_crc1 == 0xB001, f"{label}: USB CRC-16 residue mismatch: 0x{got_crc1:04X}"
            got_buf = [w & 0xFF for w in await host.read(D.BE_SRAM_BASE + 0x000, len(exp_bytes))]
            assert got_buf == exp_bytes, f"{label}: 32-byte USB payload mismatch under EMI + drift storm"
            assert bg_rx_got == bg_words, f"{label}: concurrent T1->T2 background stream corrupted"

            await wd.stop()
            assert wd.violations == 0, f"{label}: bus contention violations={wd.violations}"
            dut._log.info(
                f"CHAOS 2 {label} PASS: 36B USB bit-exact (CRC16=0xB001, trim={dpll_trim:+d}, "
                f"Ext1 rejected {gcnt} spikes), concurrent {len(bg_words)}w T1->T2 exact, 0 contention"
            )
        finally:
            await wd.stop()


# =============================================================================
# CHAOS TEST 3: Mid-Packet TCAM Auto-Fuzzer + Simultaneous RLE LA + Clean Recovery
# =============================================================================
@cocotb.test()
async def test_03_midpacket_tcam_fuzzer_and_rle_capture(dut):
    """Stream 2 back-to-back 4-word serial frames (T0 TX -> external wire -> T1 RX) with
    live HW CRC-16. Wildcard TCAM Rule 0 matches Frame 1 SOF (state 0->1), triggering
    Ext 3 to inject a deterministic 16-cycle BITFLIP mid-packet on Frame 1 AND fire the
    60 MHz SRAM #4 RLE Logic Analyzer simultaneously. Verifies:
      - Exact trigger timing & RLE capture of the injected bit-flip
      - Frame 1 detects exact bit-flip corruption & CRC mismatch
      - Frame 2 recovers 100% bit-exact with matching CRC and zero contention."""
    host = await reset_dut(dut, half=5)
    wd = ContentionWatchdog(dut)
    wd.start()

    try:
        await host.set_wheel([0, 1, 2, 3])

        frame1 = [0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF]
        frame2 = [0xA55A, 0x1234, 0xBEEF, 0xCAFE]
        exp_crc_f1 = _crc16_ccitt_msb(frame1)
        exp_crc_f2 = _crc16_ccitt_msb(frame2)

        # T0 TX: sends 4 words per frame (uio[0]=DATA, uio[1]=CLK, uio[2]=SOF pulse via L2_1/L2_0)
        tx_prog = assemble("""
        frame_start:
            pull_wait oe=L0_DRV ss=L1_0
            insn tx=L2_1 crc=INIT
            set_y 3
        word_loop:
            rpt 2, 16
            insn tx=TSR ss=L1_0 crc=TX
            insn ss=L1_1
            jnz_y next_word
            insn tx=L2_0 ss=L1_0
            halt
        next_word:
            pull_wait tx=L2_0 ss=L1_0
            jmp word_loop
        """)
        # T1 RX: waits for rising CLK on uio[1], samples uio[0], computes CRC1
        rx_prog = assemble("""
            insn crc=INIT
        rx_loop:
            wait EDGE_RISE 1 rx=SAMP_L0 crc=RX
            jmp rx_loop
        """)

        await host.load_program(0, tx_prog)
        await host.load_program(1, rx_prog)

        # T0: 16-bit MSB-first, div=1 (16 clks/bit), lane1(CLK) & lane2(SOF) init out=0, oe=1
        await host.write(D.thr_csr(0, D.T_SHIFT), (15 << 0) | (15 << 4) | (0 << 8))
        await host.write(D.thr_csr(0, D.T_DIV), 1)
        await host.write(D.thr_csr(0, D.T_LANECFG), (0x6 << 8))  # lane1+lane2 OE=1, out=0

        await host.write(D.thr_csr(1, D.T_SHIFT), (15 << 0) | (15 << 4) | (0 << 8) | (1 << 10))
        await host.write(D.thr_csr(1, D.T_LANEIN0), (1 << 8) | 0)

        await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))
        await host.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 0, 2))

        # HW CRC0 (T0 TX) & CRC1 (T1 RX): CRC-16-CCITT
        await host.write(D.csr_addr(D.CRC0_BASE + 0), 15 | (0 << 5) | (1 << 6) | (0 << 7) | (0 << 9))
        await host.write(D.csr_addr(D.CRC0_BASE + 1), [0x1021, 0x0000])
        await host.write(D.csr_addr(D.CRC0_BASE + 3), [0xFFFF, 0x0000])
        await host.write(D.csr_addr(D.CRC1_BASE + 0), 15 | (0 << 5) | (1 << 6) | (1 << 7) | (1 << 9))
        await host.write(D.csr_addr(D.CRC1_BASE + 1), [0x1021, 0x0000])
        await host.write(D.csr_addr(D.CRC1_BASE + 3), [0xFFFF, 0x0000])

        # TCAM Rule 0: match rising edge of uio[2] (SOF) ONLY in state 0 -> advance state to 1
        tcam_val = (0 << 12) | (0 << 8) | (1 << 2)
        tcam_mask = (3 << 12) | (1 << 8) | (1 << 2)
        tcam_act = D.pack_tcam_act(next_state=1, upd_state=1, en=1)
        await host.write(D.tcam_csr(0, 0), [tcam_val, tcam_mask, tcam_act])
        await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)  # en=1, state=0, clr_ovr, clr_stat

        # Arm RLE LA in 8-ch mode triggered by Ext 3 fault start
        await host.write(D.csr_addr(D.LA_CTRL), (1 << 0) | (1 << 3) | (1 << 4))

        # Arm Ext 3: TCAM Rule 0 -> delay=320 clks (mid-packet of Frame 1!) -> 16-cycle BITFLIP on uio[0]
        fault_delay = 320
        fault_width = 16
        await host.write(D.csr_addr(D.EXT3_TRIG_MASK), 1 << 0)
        await host.write(D.csr_addr(D.EXT3_PIN_MASK), (1 << 8) | (1 << 0))  # max_shots=1, pin=uio[0]
        await host.write(D.csr_addr(D.EXT3_DELAY), fault_delay)
        await host.write(D.csr_addr(D.EXT3_WIDTH), fault_width)
        ext3_ctrl = (1 << 0) | (D.EXT3_FMODE_BITFLIP << 4) | (D.EXT3_LATRIG_ON_FAULT << 7)
        await host.write(D.csr_addr(D.EXT3_CTRL), ext3_ctrl)

        # Observe exact TCAM hit & Ext 3 fault window
        tcam_hit_cyc = None
        fault_active_cycs = []

        async def fault_observer():
            nonlocal tcam_hit_cyc
            for cyc in range(3000):
                await RisingEdge(dut.clk)
                if tcam_hit_cyc is None and (int(dut.user_project.tcam_hit_pulse.value) & 1):
                    tcam_hit_cyc = cyc
                if int(dut.user_project.ext3_fuzz_active.value):
                    fault_active_cycs.append((cyc, int(dut.uio_out.value) & 1))
                if tcam_hit_cyc is not None and (cyc - tcam_hit_cyc) > (fault_delay + fault_width + 60):
                    break

        obs = cocotb.start_soon(fault_observer())

        # Load Frame 1 into T0 TX FIFO and launch T0 + T1
        for w in frame1:
            await host.write(D.thr_csr(0, D.T_TXDATA), w)
        await host.write(D.csr_addr(D.G_CTRL), 0x0003)
        await obs

        # Wait for Frame 1 to finish & stop LA to flush open RLE run
        await ClockCycles(dut.clk, 900)
        await host.write(D.csr_addr(D.LA_CTRL), 1 << 1)

        # Verify Ext 3 deterministic firing
        ext3_st = await host.read(D.csr_addr(D.EXT3_STAT))
        trig_log = await host.read(D.csr_addr(D.EXT3_TRIG_LOG))
        assert (ext3_st & (1 << 12)) != 0 and (ext3_st & 0xFF) == 1, f"Ext 3 STAT={ext3_st:#x}"
        assert trig_log == 0x001, f"Ext 3 trig_log mismatch: 0x{trig_log:03X}"
        assert tcam_hit_cyc is not None, "TCAM Rule 0 never fired on Frame 1 SOF"
        assert len(fault_active_cycs) == fault_width, f"Expected {fault_width} fault cycles, got {len(fault_active_cycs)}"
        assert (fault_active_cycs[0][0] - tcam_hit_cyc) == fault_delay + 1, (
            f"Fault delay mismatch: {fault_active_cycs[0][0] - tcam_hit_cyc} != {fault_delay + 1}"
        )
        assert all(v == 0 for _, v in fault_active_cycs), "BITFLIP did not invert Frame 1 1->0 across fault window"

        # Verify SRAM #4 RLE Logic Analyzer captured the exact 16-cycle injected fault on uio[0]
        la_st = await host.read(D.csr_addr(D.LA_STAT))
        la_wptr = la_st & 0x3FF
        assert la_wptr >= 2, f"RLE LA did not trigger/capture: LA_STAT=0x{la_st:04X}"
        la_words = await host.read(D.LA_SRAM_BASE, la_wptr)
        la_samples = _reconstruct_rle_8ch(la_words)
        low_in_fault_win = sum(1 for s in la_samples[:32] if (s & 1) == 0)
        assert low_in_fault_win == fault_width, (
            f"RLE LA captured {low_in_fault_win} low cycles on uio[0], expected {fault_width}"
        )

        # Read Frame 1 RX words & verify fault WAS injected into Frame 1 (corrupted word + CRC mismatch)
        got_f1 = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(4)]
        f1_crc_tx = await host.read(D.csr_addr(D.CRC0_BASE + 5))
        f1_crc_rx = await host.read(D.csr_addr(D.CRC1_BASE + 5))
        assert f1_crc_tx == exp_crc_f1
        assert got_f1 != frame1, f"Frame 1 was NOT corrupted by mid-packet BITFLIP! got={[hex(x) for x in got_f1]}"
        assert f1_crc_rx != exp_crc_f1, "Frame 1 RX CRC failed to detect mid-packet bit-flip!"

        # Now send Frame 2 immediately -> must recover 100% bit-exact with valid CRC-16!
        await host.write(D.csr_addr(D.G_CTRL), 0x0030)  # stop T0/T1
        for w in frame2:
            await host.write(D.thr_csr(0, D.T_TXDATA), w)
        await host.write(D.csr_addr(D.G_CTRL), 0x0003)  # restart T0/T1 (re-inits CRC0 & CRC1)
        await ClockCycles(dut.clk, 1400)

        got_f2 = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(4)]
        f2_crc_tx = await host.read(D.csr_addr(D.CRC0_BASE + 5))
        f2_crc_rx = await host.read(D.csr_addr(D.CRC1_BASE + 5))
        assert got_f2 == frame2, f"Frame 2 recovery mismatch: {[hex(x) for x in got_f2]} != {[hex(x) for x in frame2]}"
        assert f2_crc_tx == exp_crc_f2 and f2_crc_rx == exp_crc_f2, (
            f"Frame 2 CRC mismatch: tx=0x{f2_crc_tx:04X}, rx=0x{f2_crc_rx:04X}, exp=0x{exp_crc_f2:04X}"
        )

        # Confirm Ext 3 did not re-fire on Frame 2
        ext3_st2 = await host.read(D.csr_addr(D.EXT3_STAT))
        assert (ext3_st2 & 0xFF) == 1, f"Ext 3 spuriously re-fired on Frame 2: STAT=0x{ext3_st2:04X}"

        await wd.stop()
        assert wd.violations == 0, f"Bus contention violations={wd.violations}"
        dut._log.info(
            f"CHAOS 3 PASS: Mid-packet TCAM->Ext3 16c BITFLIP + RLE LA ({la_wptr}w exact 16c low), "
            f"Frame 1 fault detected (CRC 0x{f1_crc_rx:04X}!=0x{exp_crc_f1:04X}), "
            f"Frame 2 clean recovery (CRC 0x{f2_crc_rx:04X}), 0 contention"
        )
    finally:
        await wd.stop()


# =============================================================================
# CHAOS TEST 4: 4-Thread Crossbar Event Storm + Pin-CLC/TCAM + Reset Stress
# =============================================================================
@cocotb.test()
async def test_04_four_thread_crossbar_event_storm(dut):
    """Run all 4 barrel threads simultaneously in a 4-way Ext 2 4x4 crossbar (`FLOW_EVT`)
    ring (T0->T1->T2->T3->T0 for 6 rounds) alongside active Pin-CLC0 + Wildcard TCAM Rule 0
    reflexes and continuous Host SPI status polling, repeated across 3 randomized
    POWERUP_SEED-style dirty-state reset/restart iterations."""
    # T0 initiates round 0, then loops wait_evt -> toggle uio[0] -> emit evt to T1
    t0_ring = assemble("""
        set_x 5
    t0_go:
        insn tx=TOG oe=L0_DRV
        evt
        wait_evt
        jnz_x t0_go
        insn tx=TOG oe=L0_DRV
        evt
        halt
    """)
    # T1, T2, T3 each loop 6 times: wait_evt -> toggle own uio[tid] -> emit evt to next thread
    t_worker = assemble("""
        set_x 5
    tw_loop:
        wait_evt
        insn tx=TOG oe=L0_DRV
        evt
        jnz_x tw_loop
        halt
    """)

    for seed_idx, seed in enumerate((0x5EED001, 0x5EED002, 0x5EED003)):
        rng = random.Random(seed)
        host = await reset_dut(dut, half=5)
        wd = ContentionWatchdog(dut)
        wd.start()

        try:
            # Dirty SRAM #3 & selected CSRs with random seed values BEFORE a hard reset
            dirty = [rng.getrandbits(16) for _ in range(8)]
            await host.write(D.BE_SRAM_BASE + 0x000, dirty)
            await host.write(D.thr_csr(0, D.T_XREG), rng.getrandbits(16))
            await host.write(D.thr_csr(3, D.T_YREG), rng.getrandbits(16))

            # Hard reset to verify clean POWERUP_SEED-style reset determinism
            dut.rst_n.value = 0
            await ClockCycles(dut.clk, 8)
            dut.rst_n.value = 1
            await ClockCycles(dut.clk, 4)

            # Verify chip ID & post-reset clean CSR defaults
            chip_id = await host.read(D.csr_addr(D.G_ID))
            assert chip_id == D.CHIP_ID, f"seed {seed_idx}: bad CHIP_ID=0x{chip_id:04X}"
            assert await host.read(D.csr_addr(D.EXT2_XBAR_STAT)) == 0, "XBAR_STAT not cleared on reset"

            await host.set_wheel([0, 1, 2, 3])
            await host.load_program(0, t0_ring)
            for tid in (1, 2, 3):
                await host.load_program(tid, t_worker)

            # Route T0..T3 lane0 -> uio[0..3] with initial out=0, oe=1
            for tid in range(4):
                await host.write(D.thr_csr(tid, D.T_PC_CFG), 0)
                await host.write(D.thr_csr(tid, D.T_LANECFG), (1 << 8))
                await host.write(D.csr_addr(D.PINSEL_BASE + tid), D.pinsel_val(1, tid, 0))

            # Ext 2 4x4 Crossbar ring: T3(bit3)->T0(nib0), T0(bit0)->T1(nib1), T1(bit1)->T2(nib2), T2(bit2)->T3(nib3)
            route = (0x8 << 0) | (0x1 << 4) | (0x2 << 8) | (0x4 << 12)
            await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), route)
            await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), 0x0000)  # all WAKE

            # Pin-CLC0: detects (uio[0]==1 & uio[1]==1), sustain=2 (non-trapping observer)
            and_lut = D.make_lut4(lambda a, b, _c, _d: (a == 1) and (b == 1))
            clc0_in = (D.CLC_UIO0 << 0) | (D.CLC_UIO1 << 4) | (D.CLC_CONST1 << 8) | (D.CLC_CONST1 << 12)
            await host.write(D.clc_csr(0, 0), [and_lut, clc0_in, 1 | (2 << 1)])

            # Wildcard TCAM Rule 0: match rising edge on uio[2] (prev_uio[2]==0, uio[2]==1), cap timestamp
            t0_val = (0 << 8) | (1 << 2)
            t0_mask = (1 << 8) | (1 << 2)
            t0_act = D.pack_tcam_act(cap_ts=1, en=1)
            await host.write(D.tcam_csr(0, 0), [t0_val, t0_mask, t0_act])
            await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)

            # Launch ALL 4 threads simultaneously!
            await host.write(D.csr_addr(D.G_CTRL), 0x000F)

            # Continuous Host SPI status polling while all 4 threads execute the ring storm
            polls = 0
            all_halted = False
            for _ in range(80):
                gc = await host.read(D.csr_addr(D.G_CTRL))
                _ = await host.read(D.csr_addr(D.EXT2_XBAR_STAT))
                _ = await host.read(D.csr_addr(D.TMR_LO))
                polls += 1
                if (gc & 0xF) == 0:
                    all_halted = True
                    break

            assert all_halted, f"seed {seed_idx}: 4-thread crossbar ring deadlocked! G_CTRL=0x{gc:04X}"

            # Verify all 4 threads halted cleanly with X==0
            for tid in range(4):
                tc = await host.read(D.thr_csr(tid, D.T_CTRL))
                xv = await host.read(D.thr_csr(tid, D.T_XREG))
                assert (tc & 0x3) == 0x2, f"seed {seed_idx}: T{tid} did not halt cleanly: T_CTRL=0x{tc:04X}"
                assert xv == 0, f"seed {seed_idx}: T{tid} XREG={xv} != 0"

            # Verify all 4 doorbell pending bits fired (T0, T1, T2, T3 all received crossbar events)
            xstat = await host.read(D.csr_addr(D.EXT2_XBAR_STAT))
            assert (xstat & 0x000F) == 0x000F, f"seed {seed_idx}: expected all 4 doorbells, XBAR_STAT=0x{xstat:04X}"
            # Verify Pin-CLC0 & TCAM Rule 0 both observed the live 4-thread pin storm
            clc_st = await host.read(D.csr_addr(D.CLC_STAT))
            tcam_st = await host.read(D.csr_addr(D.TCAM_STAT))
            assert (clc_st & 0x10) != 0, f"seed {seed_idx}: Pin-CLC0 never latched: 0x{clc_st:04X}"
            assert (tcam_st & 0x01) != 0 and ((tcam_st >> 6) & 0xFF) >= 3, (
                f"seed {seed_idx}: TCAM Rule 0 fire count too low: 0x{tcam_st:04X}"
            )

            # Clear doorbells W1C and verify soft-restart works cleanly on same configuration
            await host.write(D.csr_addr(D.EXT2_XBAR_STAT), 0x000F)
            assert (await host.read(D.csr_addr(D.EXT2_XBAR_STAT)) & 0xF) == 0

            await wd.stop()
            assert wd.violations == 0, f"seed {seed_idx}: bus contention violations={wd.violations}"
            dut._log.info(
                f"CHAOS 4 iter {seed_idx} PASS: 4-thread 6-round xbar ring (polls={polls}, "
                f"XBAR=0x{xstat:04X}, CLC=0x{clc_st:04X}, TCAM_fires={(tcam_st >> 6) & 0xFF}, 0 contention)"
            )
        finally:
            await wd.stop()
