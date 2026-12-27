"""
BRAAVOS v0.2 Wave 5A — Live Full-Chip RTL Verification Suite:
  1. Continuous Hardware Clock Recovery DPLL on 64-Byte (512-bit) Drifting 10BASE-T Ethernet
     (+1.5% fast, -1.5% slow, and +500 ppm w/ preloaded non-zero initial phase + HW CRC-32)
  2. Continuous Hardware Clock Recovery DPLL on 32-Byte Drifting USB 1.1 LS NRZI + 6-Ones
     Bit-Destuffing RX (+1.5% fast & -1.5% slow, >4.4 bit-period total drift + HW CRC-16)
  3. Integrated Ext 1 (Majority-3 + Symmetric Deglitcher) EMI Spike Rejection on Live UART & I2C
  4. Integrated Ext 2 (1-Cycle 4x4 Thread Crossbar Wake/Start + Autonomous Dual-Channel
     64-Word SRAM#3 -> T0 TX FIFO -> External Wire -> T1 RX FIFO -> SRAM#3 Burst DMA)
  5. Integrated Ext 3 (TCAM-Triggered Autonomous Compliance Fuzzer: CAN CRC Bit-Flip &
     I2C SCL-Low Synced Clock Stretch + Simultaneous SRAM #4 RLE Logic Analyzer Capture)
"""

from __future__ import annotations

import os
import random
import sys
import zlib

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
from v02_asm import V02Asm, assemble  # noqa: E402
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


async def reset_dut(dut, period_ns: float = 16.668) -> V02Host:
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
    return V02Host(dut)


def _s16(val: int) -> int:
    return val - 0x10000 if (val & 0x8000) else val


def _encode_usb_ls_wire_packet(sync_byte: int, pid_byte: int, payload: bytes):
    """Build USB 1.1 LS stuffed NRZI D- bitstream (idle J=1) + expected unstuffed bytes."""
    crc16 = P.usb_crc16(payload)
    crc_bytes = bytes([crc16 & 0xFF, (crc16 >> 8) & 0xFF])
    exp_bytes = [sync_byte, pid_byte] + list(payload) + list(crc_bytes)

    raw_bits = [(b >> i) & 1 for b in exp_bytes for i in range(8)]
    stuffed_bits = []
    ones = 0
    stuff_cnt = 0
    for b in raw_bits:
        stuffed_bits.append(b)
        if b == 1:
            ones += 1
            if ones == 6:
                stuffed_bits.append(0)
                stuff_cnt += 1
                ones = 0
        else:
            ones = 0

    nrzi_dm = []
    cur_dm = 1  # idle J: D-=1, D+=0
    for b in stuffed_bits:
        if b == 0:
            cur_dm = 1 - cur_dm
        nrzi_dm.append(cur_dm)
    return nrzi_dm, exp_bytes, stuff_cnt


def _reconstruct_rle_8ch(words):
    """Reconstruct cycle-accurate 8-bit pin samples from RLE SRAM #4 words."""
    samples = []
    for w in words:
        run = ((w >> 8) & 0xFF) + 1
        val = w & 0xFF
        samples.extend([val] * run)
    return samples


# =============================================================================
# TEST 1: Long Continuously Drifting 10BASE-T Ethernet RX (64 Bytes / 512 Bits)
# =============================================================================
@cocotb.test()
async def test_01_dpll_10baset_64byte_continuous_drift(dut):
    """Stream 64-byte (512-bit) continuous Manchester 10BASE-T frames with real
    continuous frequency drift (+1.5% fast, -1.5% slow, and +500 ppm with preloaded
    non-zero initial phase) and verify 100% bit-exact decode + HW CRC-32 match."""
    rng = random.Random(0x10BA5E7)
    # 32 x 16-bit words = 64 bytes = 512 bits (starts with preamble + SFD 0xD555)
    rx_words = [0x5555, 0xD555] + [rng.getrandbits(16) for _ in range(30)]
    rx_bytes = bytearray()
    for w in rx_words:
        rx_bytes += bytes([w & 0xFF, (w >> 8) & 0xFF])
    rx_bits = [(w >> b) & 1 for w in rx_words for b in range(16)]
    exp_crc32 = (zlib.crc32(bytes(rx_bytes)) ^ 0xFFFFFFFF) & 0xFFFFFFFF

    # (label, drift_frac, init_phase_clks, start_mode, preload_phase, exp_trim_sign)
    cases = [
        ("FAST_+1.5%",   +0.015,  1.7, D.DPLL_START_CARRIER, 0x0000, +1),
        ("SLOW_-1.5%",   -0.015,  2.4, D.DPLL_START_CARRIER, 0x0000, -1),
        ("FAST_+500ppm", +0.0005, 0.3, D.DPLL_START_FREE,    0x9800,  0),
    ]

    rx_prog = assemble("""
    rx_init:
        insn crc=INIT
    word_loop:
        rpt 1, 16
        wait_dpll 0, 1 rx=SAMP_L0 crc=RX
        jflag NOT_EOF word_loop
        halt
    """)

    for label, drift, init_phase, start_mode, preload_phase, exp_sign in cases:
        host = await reset_dut(dut)
        await host.set_wheel([0, 1, 2])  # 3-slot wheel (20 MHz/thread)

        # Hold differential RX pins (uio[4]=RD+, uio[5]=RD-) idle (0, 0)
        dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
        dut.uio_ext_val.value = 0

        # Load Thread 1 RX program + configure 16-bit LSB-first autopush + DPLL0_BIT on lane 0
        await host.load_program(1, rx_prog)
        t1_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10)
        await host.write(D.thr_csr(1, D.T_SHIFT), t1_shift)
        await host.write(D.thr_csr(1, D.T_LANEIN0), D.LANE_DPLL0_BIT)
        await host.write(D.thr_csr(1, D.T_PC_CFG), 0)

        # Configure CRC1 for IEEE 802.3 CRC-32 tapping Thread 1 RX
        crc1_cfg = 31 | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 9)
        await host.write(D.csr_addr(D.CRC1_BASE + 0), crc1_cfg)
        await host.write(D.csr_addr(D.CRC1_BASE + 1), [0x8320, 0xEDB8])
        await host.write(D.csr_addr(D.CRC1_BASE + 3), [0xFFFF, 0xFFFF])

        # Configure Ext 2 DMA CH0: DIR=1 (T1 RX FIFO -> SRAM #3 @ 0x000), len=32 words
        await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x000)
        await host.write(D.csr_addr(D.EXT2_DMA_LEN), len(rx_words))
        dma_ctrl = (1 << 0) | (1 << 2) | (1 << 3)  # start=1, dir=1 (RX->SRAM), tid=1, sram3
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), dma_ctrl)

        # Configure DPLL0: Manchester + diff_en, step=10923 (60MHz/10Mbps), kp=1/2, ki=4
        await host.write(D.dpll_csr(0, 1), 10923)
        pins_val = (4 << 0) | (5 << 4) | (4 << 8)
        await host.write(D.dpll_csr(0, 2), pins_val)
        if start_mode == D.DPLL_START_FREE:
            await host.write(D.dpll_csr(0, 3), preload_phase)
        dpll_ctrl = (
            (1 << 0)               # en
            | (1 << 1)             # manchester=1
            | (1 << 2)             # diff_en=1
            | (start_mode << 3)    # start_mode
            | (0 << 5)             # kp_shift=0 (err/2)
            | (1 << 7)             # ki_en=1
            | (2 << 8)             # ki_shift=2 (+/-4 per edge)
        )
        await host.write(D.dpll_csr(0, 0), dpll_ctrl)

        # Start Thread 1
        await host.write(D.csr_addr(D.G_CTRL), 1 << 1)
        await ClockCycles(dut.clk, 12)

        # Stream continuous-time drifting 512-bit Manchester frame at 60 MHz
        half_bit_clks = (6.0 / (1.0 + drift)) / 2.0
        total_half_bits = len(rx_bits) * 2
        total_clks = int(init_phase + total_half_bits * half_bit_clks) + 2

        for c in range(total_clks):
            t_rel = c - init_phase
            if t_rel < 0.0:
                dut.uio_ext_val.value = 0
            else:
                h_idx = int(t_rel / half_bit_clks)
                if h_idx >= total_half_bits:
                    dut.uio_ext_val.value = 0
                else:
                    bit_val = rx_bits[h_idx >> 1]
                    if (h_idx & 1) == 0:
                        p, n = 1 - bit_val, bit_val
                    else:
                        p, n = bit_val, 1 - bit_val
                    dut.uio_ext_val.value = (p << 4) | (n << 5)
            await RisingEdge(dut.clk)

        dut.uio_ext_val.value = 0
        await ClockCycles(dut.clk, 120)

        # Verify Thread 1 halted cleanly on EOF and DMA CH0 committed all 32 words
        t1_ctrl = await host.read(D.thr_csr(1, D.T_CTRL))
        assert (t1_ctrl & 0x3) == 0x2, f"{label}: T1 did not halt cleanly: T_CTRL=0x{t1_ctrl:04X}"

        dma_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        assert (dma_stat & (1 << 14)) != 0, f"{label}: DMA did not complete: STAT=0x{dma_stat:04X}"
        assert (dma_stat & 0x3FF) == len(rx_words), f"{label}: DMA words={dma_stat & 0x3FF}"

        dpll_stat = await host.read(D.dpll_csr(0, 4))
        dpll_trim = _s16(await host.read(D.dpll_csr(0, 5)))
        assert (dpll_stat & (1 << 1)) != 0, f"{label}: DPLL0 not locked: STAT=0x{dpll_stat:04X}"
        assert (dpll_stat & (1 << 3)) == 0, f"{label}: DPLL0 queue overflow: STAT=0x{dpll_stat:04X}"
        if exp_sign > 0:
            assert dpll_trim > 0, f"{label}: expected positive freq_trim, got {dpll_trim}"
        elif exp_sign < 0:
            assert dpll_trim < 0, f"{label}: expected negative freq_trim, got {dpll_trim}"

        # Burst-read all 32 words (64 bytes) from SRAM #3 and check 100% bit-exact match
        got_words = await host.read(D.BE_SRAM_BASE + 0x000, len(rx_words))
        assert got_words == rx_words, (
            f"{label}: 64-byte 10BASE-T payload mismatch!\n"
            f"  first diff: {next((i for i in range(len(rx_words)) if got_words[i] != rx_words[i]), -1)}"
        )

        # Check live HW CRC-32
        c1_lo, c1_hi = await host.read(D.csr_addr(D.CRC1_BASE + 5), n=2)
        got_crc32 = (c1_hi << 16) | c1_lo
        assert got_crc32 == exp_crc32, f"{label}: CRC-32 mismatch: got 0x{got_crc32:08X} != exp 0x{exp_crc32:08X}"

        dut._log.info(
            f"TEST 1 {label} PASS: 64B (512b) drifting 10BASE-T bit-exact, "
            f"CRC32=0x{got_crc32:08X}, DPLL0 trim={dpll_trim:+d}, stat=0x{dpll_stat:04X}"
        )


# =============================================================================
# TEST 2: Long Continuously Drifting USB 1.1 LS NRZI + 6-Ones Destuffing RX
# =============================================================================
@cocotb.test()
async def test_02_dpll_usb11_ls_32byte_nrzi_destuff_drift(dut):
    """Stream a 32-byte stuffed NRZI USB 1.1 LS packet (+SYNC+PID+CRC16 = 36 bytes,
    ~300+ wire bits -> >4.4 full bit-periods of accumulated drift!) at both +1.5% fast
    and -1.5% slow and verify 100% bit-exact destuffed payload + HW CRC-16 residue."""
    # Payload engineered with multiple 0xFF / 0x7E / 0xFE runs to trigger heavy 6-ones stuffing
    payload = bytes([
        0xFF, 0x7E, 0xFE, 0xFF, 0xA5, 0x5A, 0xFF, 0xFF,
        0x01, 0x02, 0x03, 0xFC, 0xFF, 0x80, 0x7F, 0xFF,
        0xDE, 0xAD, 0xBE, 0xEF, 0xFF, 0xFF, 0x55, 0xAA,
        0x13, 0x37, 0xFF, 0xE7, 0x00, 0xFF, 0xFF, 0xC3,
    ])
    assert len(payload) == 32
    nrzi_dm, exp_bytes, stuff_cnt = _encode_usb_ls_wire_packet(0x80, 0xC3, payload)
    assert stuff_cnt >= 10, f"Expected heavy 6-ones stuffing, got {stuff_cnt}"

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

    for label, drift, exp_sign in (("USB_FAST_+1.5%", +0.015, +1), ("USB_SLOW_-1.5%", -0.015, -1)):
        host = await reset_dut(dut)
        await host.set_wheel([0, 1, 2, 3])

        # Hold bus in idle J (D-=1, D+=0) BEFORE enabling Pin-CLC0 SE0 detector and DPLL0
        dut.uio_ext_oe.value = 0x3
        dut.uio_ext_val.value = 0x1
        await ClockCycles(dut.clk, 10)

        # Load Thread 0 USB DPLL RX program
        await host.load_program(0, usb_dpll_rx)
        t0_shift = (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10)  # 8-bit LSB-first, autopush=1
        await host.write(D.thr_csr(0, D.T_SHIFT), t0_shift)
        await host.write(D.thr_csr(0, D.T_LANECFG), 0x1 << 12)  # trap on Pin-CLC0
        await host.write(D.thr_csr(0, D.T_LANEIN0), (D.LANE_DPLL0_LAST << 8) | D.LANE_DPLL0_BIT)
        await host.write(D.thr_csr(0, D.T_PC_CFG), (usb_dpll_rx.labels["se0_trap"] << 8) | 0)

        # Configure Pin-CLC0 for USB SE0 (D-==0 & D+==0, sustain=4 clks)
        se0_lut = D.make_lut4(lambda dm, dp, _c, _d: (dm == 0) and (dp == 0))
        clc0_in = (D.CLC_UIO0 << 0) | (D.CLC_UIO1 << 4) | (D.CLC_CONST1 << 8) | (D.CLC_CONST1 << 12)
        await host.write(D.clc_csr(0, 0), se0_lut)
        await host.write(D.clc_csr(0, 1), clc0_in)
        await host.write(D.clc_csr(0, 2), 1 | (4 << 1))

        # Configure HW CRC1 for USB CRC-16 tapping T0 RX
        crc1_cfg = 15 | (1 << 5) | (1 << 6) | (0 << 7) | (1 << 9)
        await host.write(D.csr_addr(D.CRC1_BASE + 0), crc1_cfg)
        await host.write(D.csr_addr(D.CRC1_BASE + 1), [0xA001, 0x0000])
        await host.write(D.csr_addr(D.CRC1_BASE + 3), [0xFFFF, 0x0000])

        # Configure Ext 2 DMA CH0: DIR=1 (T0 RX FIFO -> SRAM #3 @ 0x100), len=36 bytes
        await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x100)
        await host.write(D.csr_addr(D.EXT2_DMA_LEN), len(exp_bytes))
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (1 << 2) | (0 << 3))

        # Configure DPLL0: NRZ/NRZI + diff_en + START_FALL (J->K), step=1638 (60MHz/1.5Mbps)
        await host.write(D.dpll_csr(0, 1), 1638)
        await host.write(D.dpll_csr(0, 2), (0 << 0) | (1 << 4) | (4 << 8) | (1 << 12))  # win=+/-0x6000
        dpll_ctrl = (
            (1 << 0)                     # en
            | (0 << 1)                   # manchester=0 (NRZ/NRZI)
            | (1 << 2)                   # diff_en=1 (SE0 EOF)
            | (D.DPLL_START_FALL << 3)   # start on J->K falling edge of D-
            | (0 << 5)                   # kp_shift=0 (err/2)
            | (1 << 7)                   # ki_en=1
            | (1 << 8)                   # ki_shift=1 (+/-2 per edge)
        )
        await host.write(D.dpll_csr(0, 0), dpll_ctrl)

        # Start Thread 0
        await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
        await ClockCycles(dut.clk, 20)

        # Stream continuous-time drifting NRZI bits onto D-/D+
        bit_clks = 40.0 / (1.0 + drift)
        total_clks = int(len(nrzi_dm) * bit_clks) + 1
        for c in range(total_clks):
            b_idx = int(c / bit_clks)
            if b_idx >= len(nrzi_dm):
                break
            dm = nrzi_dm[b_idx]
            dut.uio_ext_val.value = (dm << 0) | ((1 - dm) << 1)
            await RisingEdge(dut.clk)

        # Drive EOP: 2 bits SE0 + 2 bits idle J
        dut.uio_ext_val.value = 0x0
        await ClockCycles(dut.clk, 80)
        dut.uio_ext_val.value = 0x1
        await ClockCycles(dut.clk, 120)

        # Check Thread 0 trapped & halted on SE0, DMA finished 36 bytes, CRC-16 == 0xB001
        t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
        assert (t0_ctrl & (1 << 7)) != 0 and (t0_ctrl & 0x3) == 0x2, f"{label}: T0_CTRL=0x{t0_ctrl:04X}"

        dma_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        assert (dma_stat & (1 << 14)) != 0 and (dma_stat & 0x3FF) == len(exp_bytes), (
            f"{label}: DMA_STAT=0x{dma_stat:04X}"
        )

        got_crc1 = await host.read(D.csr_addr(D.CRC1_BASE + 5))
        assert got_crc1 == 0xB001, f"{label}: USB CRC-16 residue mismatch: 0x{got_crc1:04X}"

        dpll_stat = await host.read(D.dpll_csr(0, 4))
        dpll_trim = _s16(await host.read(D.dpll_csr(0, 5)))
        assert (dpll_stat & (1 << 1)) != 0, f"{label}: DPLL0 not locked: 0x{dpll_stat:04X}"
        assert (dpll_stat & (1 << 3)) == 0, f"{label}: DPLL0 overflow: 0x{dpll_stat:04X}"
        if exp_sign > 0:
            assert dpll_trim > 8, f"{label}: expected positive trim, got {dpll_trim}"
        else:
            assert dpll_trim < -8, f"{label}: expected negative trim, got {dpll_trim}"

        got_buf = await host.read(D.BE_SRAM_BASE + 0x100, len(exp_bytes))
        got_bytes = [w & 0xFF for w in got_buf]
        assert got_bytes == exp_bytes, f"{label}: unstuffed payload mismatch!"

        dut._log.info(
            f"TEST 2 {label} PASS: {len(nrzi_dm)} wire bits ({stuff_cnt} stuff bits stripped, "
            f"{abs(drift) * len(nrzi_dm):.2f} bit drift) -> 36B exact, CRC16=0x{got_crc1:04X}, trim={dpll_trim:+d}"
        )


# =============================================================================
# TEST 3: Integrated Ext 1 (Majority-3 + Symmetric Deglitcher) on Live UART & I2C
# =============================================================================
@cocotb.test()
async def test_03_ext1_emi_spike_rejection_uart_i2c(dut):
    """Inject 1-cycle and 2-cycle EMI spikes directly onto uio_in during live
    full-chip UART RX and I2C Target transfers and verify 100% glitch rejection."""
    # --- Part A: Live UART 8N1 RX @ 1 Mbps (60 clks/bit) on uio[1] ---
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # 4 clks/slot -> 15 slots/bit @ 1 Mbps

    # 15 slots = 60 clks/bit: rx=SAMP_L0 [7] (8 slots) + jnz_x bit_loop [6] (7 slots)
    uart_rx = assemble("""
    wait_start:
        wait PIN_0 0 [7]
        nop [7]
        nop [5]
        set_x 7
    bit_loop:
        insn rx=SAMP_L0 [7]
        jnz_x bit_loop [6]
        wait PIN_1 0
        jmp wait_start
    """)

    await host.load_program(0, uart_rx)
    t0_shift = (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10)  # 8b LSB-first, autopush
    await host.write(D.thr_csr(0, D.T_SHIFT), t0_shift)
    await host.write(D.thr_csr(0, D.T_LANEIN0), 1)  # lane 0 = uio[1]

    # Hold UART RX (uio[1]) idle HIGH before enabling Ext 1
    dut.uio_ext_oe.value = 1 << 1
    dut.uio_ext_val.value = 1 << 1
    await ClockCycles(dut.clk, 10)

    # Enable Ext 1 on uio[1]: bypass[1]=0, maj3_en[1]=1, degl_en[1]=1, thresh[1]=3 (rejects 1- and 2-cyc spikes)
    await host.write(D.csr_addr(D.EXT1_THRESH0), (3 << 3) | 2)
    await host.write(D.csr_addr(D.EXT1_MAJ3_EN), 1 << 1)
    await host.write(D.csr_addr(D.EXT1_DEGL_EN), 1 << 1)
    await host.write(D.csr_addr(D.EXT1_BYPASS), 0x1FFF & ~(1 << 1))
    await host.write(D.csr_addr(D.EXT1_GLITCH_CNT), 0)
    await host.write(D.csr_addr(D.EXT1_GLITCH_FLG), 0x1FFF)

    await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
    await ClockCycles(dut.clk, 15)

    # Inject idle EMI spikes (1-cycle and 2-cycle LOW spikes on idle HIGH line) — must NOT false-start UART
    for spike_len in (1, 2, 1, 2):
        dut.uio_ext_val.value = 0
        await ClockCycles(dut.clk, spike_len)
        dut.uio_ext_val.value = 1 << 1
        await ClockCycles(dut.clk, 20)

    # Transmit 4 UART bytes while injecting 1-cycle and 2-cycle EMI spikes in the middle of data bits
    uart_msg = [0x55, 0xA3, 0x0F, 0xC9]
    for byte in uart_msg:
        frame_bits = [0] + [(byte >> i) & 1 for i in range(8)] + [1, 1]
        for b_idx, bv in enumerate(frame_bits):
            for cyc in range(60):
                # Inject a 1-cycle spike at cyc==25 and a 2-cycle spike at cyc in (34, 35) on data bits
                if 1 <= b_idx <= 8 and (cyc == 25 or cyc in (34, 35)):
                    val = 1 - bv
                else:
                    val = bv
                dut.uio_ext_val.value = val << 1
                await RisingEdge(dut.clk)

    await ClockCycles(dut.clk, 60)
    got_uart = [await host.read(D.thr_csr(0, D.T_RXDATA)) & 0xFF for _ in range(4)]
    assert got_uart == uart_msg, f"UART EMI test mismatch: exp {[hex(x) for x in uart_msg]}, got {[hex(x) for x in got_uart]}"

    gcnt_uart = await host.read(D.csr_addr(D.EXT1_GLITCH_CNT))
    gflg_uart = await host.read(D.csr_addr(D.EXT1_GLITCH_FLG))
    assert gcnt_uart >= 20, f"Expected >=20 rejected UART EMI spikes, got {gcnt_uart}"
    assert (gflg_uart & (1 << 1)) != 0, f"Expected sticky glitch flag on pin 1: 0x{gflg_uart:04X}"

    # --- Part B: Live I2C Target (uio[0]=SDA, uio[1]=SCL) w/ TCAM ACK + Pin-CLC START/STOP ---
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])

    # I2C Target thread: idles until 1-cycle Pin-CLC0 START trap jumps directly to byte_loop
    i2c_rx = assemble("""
    idle_wait:
        jmp idle_wait rx=CLR
    byte_loop:
        set_x 7
    bit_loop:
        wait PIN_0 1
        wait PIN_1 1 rx=SAMP_L0
        jnz_x bit_loop
        wait PIN_0 1
        wait PIN_1 1
        jmp byte_loop
    """)
    await host.load_program(0, i2c_rx)
    t0_shift = (7 << 0) | (7 << 4) | (0 << 8) | (1 << 10)  # 8b MSB-first, autopush
    await host.write(D.thr_csr(0, D.T_SHIFT), t0_shift)
    await host.write(D.thr_csr(0, D.T_LANECFG), 0x1 << 12)  # trap on Pin-CLC0 (60 MHz)
    await host.write(D.thr_csr(0, D.T_PC_CFG), (i2c_rx.labels["byte_loop"] << 8) | 0)
    await host.write(D.thr_csr(0, D.T_LANEIN0), (1 << 8) | 0)  # lane0=SDA(0), lane1=SCL(1)

    # Pin-CLC0: I2C START = (prev_SDA==1 & SDA==0 & SCL==1)
    start_lut = D.make_lut4(lambda sda, prev_sda, scl, _d: (prev_sda == 1) and (sda == 0) and (scl == 1))
    clc0_in = (D.CLC_UIO0 << 0) | (D.CLC_PREV_UIO0 << 4) | (D.CLC_UIO1 << 8) | (D.CLC_CONST1 << 12)
    await host.write(D.clc_csr(0, 0), start_lut)
    await host.write(D.clc_csr(0, 1), clc0_in)
    await host.write(D.clc_csr(0, 2), 1 | (1 << 1))

    # Open-drain bus idle HIGH (uio_ext_low=0 => pull-up to 1)
    dut.uio_ext_oe.value = 0
    dut.uio_ext_low.value = 0
    await ClockCycles(dut.clk, 10)

    # Enable Ext 1 on BOTH SDA (pin 0) and SCL (pin 1): maj3 + degl(thresh=3) -> rejects 1- & 2-cyc spikes
    await host.write(D.csr_addr(D.EXT1_THRESH0), (3 << 3) | 3)
    await host.write(D.csr_addr(D.EXT1_MAJ3_EN), 0x0003)
    await host.write(D.csr_addr(D.EXT1_DEGL_EN), 0x0003)
    await host.write(D.csr_addr(D.EXT1_BYPASS), 0x1FFF & ~0x0003)
    await host.write(D.csr_addr(D.EXT1_GLITCH_CNT), 0)
    await host.write(D.csr_addr(D.EXT1_GLITCH_FLG), 0x1FFF)

    await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
    await ClockCycles(dut.clk, 15)

    async def drive_i2c_phase(sda: int, scl: int, clks: int, spike_mask: int = 0):
        base_low = ((1 - sda) << 0) | ((1 - scl) << 1)
        for c in range(clks):
            if spike_mask and (c == 15 or c in (28, 29)):
                dut.uio_ext_low.value = base_low ^ spike_mask
            else:
                dut.uio_ext_low.value = base_low
            await RisingEdge(dut.clk)

    # Inject 1- & 2-cycle EMI spikes on SDA while SCL=1 BEFORE START (must NOT trigger false START)
    await drive_i2c_phase(1, 1, 50, spike_mask=0x1)
    clc_st = await host.read(D.csr_addr(D.CLC_STAT))
    assert (clc_st & 0x10) == 0, f"Ext 1 failed to block false I2C START spike! CLC_STAT=0x{clc_st:04X}"

    # Drive real I2C START -> 0xA0 (addr 0x50 W) + ACK slot -> 0xA7 + ACK slot -> STOP with EMI spikes on SDA & SCL
    await drive_i2c_phase(0, 1, 40)  # START
    await drive_i2c_phase(0, 0, 40)
    for byte in (0xA0, 0xA7):
        for i in range(7, -1, -1):
            b = (byte >> i) & 1
            await drive_i2c_phase(b, 0, 40, spike_mask=0x3)  # spikes on both SDA & SCL during low phase
            await drive_i2c_phase(b, 1, 40, spike_mask=0x3)  # spikes on both SDA & SCL during high phase
        # ACK clock (9th bit)
        await drive_i2c_phase(1, 0, 40)
        await drive_i2c_phase(1, 1, 40)
    await drive_i2c_phase(0, 0, 40)
    await drive_i2c_phase(0, 1, 40)
    await drive_i2c_phase(1, 1, 40)  # STOP

    await ClockCycles(dut.clk, 30)
    t0_ctrl_b = await host.read(D.thr_csr(0, D.T_CTRL))
    t0_lvls_b = await host.read(D.thr_csr(0, D.T_TXDATA))
    clc_st_b = await host.read(D.csr_addr(D.CLC_STAT))
    got_i2c = [await host.read(D.thr_csr(0, D.T_RXDATA)) & 0xFF for _ in range(2)]
    assert got_i2c == [0xA0, 0xA7], (
        f"I2C EMI decode mismatch: got {[hex(x) for x in got_i2c]} "
        f"(T_CTRL=0x{t0_ctrl_b:04X}, lvls=0x{t0_lvls_b:04X}, CLC=0x{clc_st_b:04X})"
    )

    gcnt_i2c = await host.read(D.csr_addr(D.EXT1_GLITCH_CNT))
    gflg_i2c = await host.read(D.csr_addr(D.EXT1_GLITCH_FLG))
    assert gcnt_i2c >= 30, f"Expected >=30 rejected I2C EMI spikes, got {gcnt_i2c}"
    assert (gflg_i2c & 0x3) == 0x3, f"Expected sticky glitch flags on SDA & SCL: 0x{gflg_i2c:04X}"

    dut._log.info(
        f"TEST 3 Ext 1 PASS: UART 4B exact ({gcnt_uart} EMI spikes rejected), "
        f"I2C 2B exact ({gcnt_i2c} SDA/SCL EMI spikes rejected, 0 false STARTs)"
    )


# =============================================================================
# TEST 4: Integrated Ext 2 (1-Cycle Crossbar + 64-Word Autonomous Dual-Ch DMA)
# =============================================================================
@cocotb.test()
async def test_04_ext2_xbar_1cycle_and_64word_autonomous_dma(dut):
    """Prove:
      Part A: 1-cycle (16.7 ns) Thread 0 -> Thread 1 hardware wake & Thread 0 -> Thread 2
              hardware start via Ext 2 4x4 Event Crossbar.
      Part B: Autonomous 64-word (1024-bit) packet streaming SRAM #3 -> T0 TX FIFO ->
              external wire -> T1 RX FIFO -> SRAM #3 using Dual-Channel DMA with
              Byte-Engine completely disabled (be_run == 0)."""
    # --- Part A: 1-Cycle Thread 0 -> Thread 1 Wake & Thread 0 -> Thread 2 Direct Start ---
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])

    t0_xbar = assemble("""
        nop [2]
        evt tx=C1 oe=L0_DRV
        halt
    """)
    t1_xbar = assemble("""
        wait_evt
        insn tx=C1 oe=L0_DRV
        halt
    """)
    t2_xbar = assemble("""
        insn tx=C1 oe=L0_DRV
        halt
    """)

    await host.load_program(0, t0_xbar)
    await host.load_program(1, t1_xbar)
    await host.load_program(2, t2_xbar)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 1, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 2, 0))

    # Route T0 (src bit 0) -> T1 (nibble 1) as WAKE (0), and T0 -> T2 (nibble 2) as START (1)
    route = (0x1 << 4) | (0x1 << 8)
    act = (D.EXT2_ACT_WAKE << 6) | (D.EXT2_ACT_START << 8)
    await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), route)
    await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), act)

    evt_cyc = None
    wake_cyc = None
    start_cyc = None

    async def xbar_latency_monitor():
        nonlocal evt_cyc, wake_cyc, start_cyc
        for cyc in range(1200):
            await RisingEdge(dut.clk)
            if evt_cyc is None and (int(dut.user_project.core_evt_pulse.value) & 1):
                evt_cyc = cyc
            if wake_cyc is None and (int(dut.user_project.xbar_wake.value) & 2):
                wake_cyc = cyc
            if start_cyc is None and (int(dut.user_project.xbar_start.value) & 4):
                start_cyc = cyc
            if wake_cyc is not None and start_cyc is not None:
                break

    mon = cocotb.start_soon(xbar_latency_monitor())
    # Launch T0 and T1 only (T2 stays stopped until hardware-started by T0)
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)
    await mon
    await ClockCycles(dut.clk, 30)

    assert evt_cyc is not None and wake_cyc is not None and start_cyc is not None
    assert (wake_cyc - evt_cyc) == 1, f"Expected 1-cycle T0->T1 wake, got {wake_cyc - evt_cyc}"
    assert (start_cyc - evt_cyc) == 1, f"Expected 1-cycle T0->T2 start, got {start_cyc - evt_cyc}"
    assert (int(dut.uio_out.value) & 0x7) == 0x7, f"Expected T0/T1/T2 pins high: 0x{int(dut.uio_out.value):02X}"

    xbar_stat = await host.read(D.csr_addr(D.EXT2_XBAR_STAT))
    assert (xbar_stat & 0x0006) == 0x0006, f"Expected doorbell pending bits 1 & 2: 0x{xbar_stat:04X}"

    # --- Part B: Autonomous 64-Word SRAM #3 -> T0 TX -> Wire -> T1 RX -> SRAM #3 ---
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])

    rng = random.Random(0xE2D3A64)
    pkt_64 = [rng.getrandbits(16) for _ in range(64)]

    # Load 64 words into SRAM #3 @ 0x000..0x03F and clear destination 0x080..0x0BF
    await host.write(D.BE_SRAM_BASE + 0x000, pkt_64)
    await host.write(D.BE_SRAM_BASE + 0x080, [0x0000] * 64)

    # T0 TX: synchronous serial MSB-first (uio[0]=MOSI, uio[1]=SCLK), autopull=1, div=1 (16 clks/bit)
    tx_prog = assemble("""
    tx_pull:
        pull_wait oe=L0_DRV ss=L1_0
    tx_word:
        rpt 2, 16
        insn tx=TSR ss=L1_0
        insn ss=L1_1
        jflag TSR_HAS tx_word
        jmp tx_pull ss=L1_0
    """)
    # T1 RX: sample external uio[0] on every rising edge of external uio[1], MSB-first, autopush=1
    rx_prog = assemble("""
    rx_loop:
        wait EDGE_RISE 1 rx=SAMP_L0
        jmp rx_loop
    """)

    await host.load_program(0, tx_prog)
    await host.load_program(1, rx_prog)

    # T0: 16-bit MSB-first, autopull=1, div=1
    await host.write(D.thr_csr(0, D.T_SHIFT), (15 << 0) | (15 << 4) | (0 << 8) | (1 << 9))
    await host.write(D.thr_csr(0, D.T_DIV), 1)
    await host.write(D.thr_csr(0, D.T_LANECFG), 0)

    # T1: 16-bit MSB-first, autopush=1, div=0, lane0=uio[0] (MOSI), lane1=uio[1] (SCLK)
    await host.write(D.thr_csr(1, D.T_SHIFT), (15 << 0) | (15 << 4) | (0 << 8) | (1 << 10))
    await host.write(D.thr_csr(1, D.T_DIV), 0)
    await host.write(D.thr_csr(1, D.T_LANEIN0), (1 << 8) | 0)

    # Route T0 lane0 -> uio[0], T0 lane1 -> uio[1] (external wire loopback via tb_v02)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))

    # Configure DMA CH0: SRAM #3 [0x000..0x03F] -> T0 TX FIFO (DIR=0, tid=0, len=64)
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x000)
    await host.write(D.csr_addr(D.EXT2_DMA_LEN), 64)
    # Configure DMA CH1: T1 RX FIFO -> SRAM #3 [0x080..0x0BF] (DIR=1, tid=1, len=64)
    await host.write(D.csr_addr(D.EXT2_DMA1_BASE), 0x080)
    await host.write(D.csr_addr(D.EXT2_DMA1_LEN), 64)

    # Start DMA CH0, DMA CH1, and Threads 0 & 1 (Byte-Engine stays OFF)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL),  (1 << 0) | (0 << 2) | (0 << 3))
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (1 << 2) | (1 << 3))
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)

    # Wait for autonomous 64-word transfer (zero Host FIFO polling, zero Byte-Engine)
    await ClockCycles(dut.clk, 18000)

    g_ctrl = await host.read(D.csr_addr(D.G_CTRL))
    assert ((g_ctrl >> 8) & 1) == 0, "Byte-Engine was unexpectedly enabled!"

    d0_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    d1_stat = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    assert (d0_stat & (1 << 14)) != 0 and (d0_stat & 0x3FF) == 64, f"DMA CH0 incomplete: 0x{d0_stat:04X}"
    assert (d1_stat & (1 << 14)) != 0 and (d1_stat & 0x3FF) == 64, f"DMA CH1 incomplete: 0x{d1_stat:04X}"

    got_64 = await host.read(D.BE_SRAM_BASE + 0x080, 64)
    assert got_64 == pkt_64, (
        f"64-word autonomous DMA packet mismatch! first diff="
        f"{next((i for i in range(64) if got_64[i] != pkt_64[i]), -1)}"
    )

    dut._log.info(
        f"TEST 4 Ext 2 PASS: 1-cyc T0->T1 wake & T0->T2 start (16.7 ns), "
        f"64-word (1024-bit) autonomous dual-channel DMA SRAM#3->T0->wire->T1->SRAM#3 (be_run=0)"
    )


# =============================================================================
# TEST 5: Integrated Ext 3 (TCAM-Triggered Autonomous Fuzzer + Simultaneous LA)
# =============================================================================
@cocotb.test()
async def test_05_ext3_tcam_auto_fuzzer_and_rle_la(dut):
    """Verify integrated Ext 3 autonomous compliance fuzzer armed by live Wildcard TCAM
    rules injects exact delayed faults AND simultaneously triggers SRAM #4 RLE LA:
      Part A: CAN-style SOF TCAM match -> delayed 12-cycle CRC BITFLIP + RLE LA capture.
      Part B: I2C START TCAM match -> SCL-low synced 50-cycle CLK_STRETCH + RLE LA capture."""
    # --- Part A: CAN-style SOF TCAM Rule 0 -> Delayed CRC BITFLIP + Simultaneous RLE LA ---
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])

    # Thread 0 drives idle 1, then SOF=0 (20 clks), then constant 1s for 120 clks on uio[0]
    can_tx = assemble("""
        insn tx=C1 oe=L0_DRV [4]
        insn tx=C0 [4]
        rpt 1, 30
        insn tx=C1
        halt
    """)
    await host.load_program(0, can_tx)
    await host.write(D.thr_csr(0, D.T_LANECFG), (1 << 8) | (1 << 4))  # init out=1, oe=1
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await ClockCycles(dut.clk, 6)

    # TCAM Rule 0: match SOF falling edge on uio[0] (prev_uio[0]=1, uio[0]=0), NO thread trap
    tcam_val = (1 << 6) | (0 << 0)
    tcam_mask = (1 << 6) | (1 << 0)
    tcam_act = D.pack_tcam_act(en=1)
    await host.write(D.tcam_csr(0, 0), tcam_val)
    await host.write(D.tcam_csr(0, 1), tcam_mask)
    await host.write(D.tcam_csr(0, 2), tcam_act)
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)  # en=1, clr_stat, clr_ovr, state=0

    # Arm RLE Logic Analyzer (SRAM #4) in 8-ch mode triggered by CLC/TCAM/Ext3 event
    await host.write(D.csr_addr(D.LA_CTRL), (1 << 0) | (1 << 3) | (1 << 4))  # arm, trig_en, trig_clc

    # Arm Ext 3: trig_mask=TCAM rule 0 (bit 0), pin_mask=uio[0], BITFLIP, delay=40, width=12, LA on FAULT
    await host.write(D.csr_addr(D.EXT3_TRIG_MASK), 1 << 0)
    await host.write(D.csr_addr(D.EXT3_PIN_MASK), (1 << 8) | (1 << 0))
    await host.write(D.csr_addr(D.EXT3_DELAY), 40)
    await host.write(D.csr_addr(D.EXT3_WIDTH), 12)
    ext3_ctrl = (
        (1 << 0)                           # arm
        | (D.EXT3_FMODE_BITFLIP << 4)      # BITFLIP
        | (D.EXT3_LATRIG_ON_FAULT << 7)    # simultaneous LA trigger at exact fault start
    )
    await host.write(D.csr_addr(D.EXT3_CTRL), ext3_ctrl)

    # Capture external uio[0] while Thread 0 runs
    tcam_hit_cyc = None
    fault_cycles = []

    async def can_obs():
        nonlocal tcam_hit_cyc
        for cyc in range(1200):
            await RisingEdge(dut.clk)
            if tcam_hit_cyc is None and (int(dut.user_project.tcam_hit_pulse.value) & 1):
                tcam_hit_cyc = cyc
            if int(dut.user_project.ext3_fuzz_active.value):
                fault_cycles.append((cyc, int(dut.uio_out.value) & 1))
            if tcam_hit_cyc is not None and (cyc - tcam_hit_cyc) > 100:
                break

    obs_task = cocotb.start_soon(can_obs())
    await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
    await obs_task

    # Stop LA to flush open RLE run
    await host.write(D.csr_addr(D.LA_CTRL), 1 << 1)

    ext3_stat = await host.read(D.csr_addr(D.EXT3_STAT))
    trig_log = await host.read(D.csr_addr(D.EXT3_TRIG_LOG))
    assert (ext3_stat & (1 << 12)) != 0 and (ext3_stat & 0xFF) == 1, f"Part A EXT3_STAT=0x{ext3_stat:04X}"
    assert trig_log == 0x001, f"Part A expected TCAM Rule 0 log=0x001, got 0x{trig_log:03X}"
    assert tcam_hit_cyc is not None and len(fault_cycles) == 12, f"Expected 12 fault cycles, got {len(fault_cycles)}"
    assert (fault_cycles[0][0] - tcam_hit_cyc) == 41, f"Unexpected fault delay: {fault_cycles[0][0] - tcam_hit_cyc}"
    assert all(v == 0 for _, v in fault_cycles), f"Expected BITFLIP to invert 1->0 for all 12 cycles: {fault_cycles}"

    # Read back RLE Logic Analyzer capture from SRAM #4 and verify the exact 12-cycle bit-flip is captured
    la_stat = await host.read(D.csr_addr(D.LA_STAT))
    la_wptr = la_stat & 0x3FF
    assert la_wptr >= 2, f"Expected RLE LA to trigger and capture words, wptr={la_wptr}"
    la_words = await host.read(D.LA_SRAM_BASE, la_wptr)
    la_samples = _reconstruct_rle_8ch(la_words)
    # Because uio_in has 2-FF sync latency, the 12-cycle flipped low pulse appears cleanly in la_samples[0]
    low_run = sum(1 for s in la_samples[:30] if (s & 1) == 0)
    assert low_run == 12, f"Expected exact 12-cycle bit-flip in SRAM #4 RLE capture, got {low_run} low cycles"

    # --- Part B: I2C START TCAM Rule 1 -> SCL-Low Synced CLK_STRETCH + Simultaneous RLE LA ---
    host = await reset_dut(dut)
    dut.uio_ext_oe.value = 0
    dut.uio_ext_low.value = 0  # SDA=1, SCL=1 (open-drain pull-up)
    await ClockCycles(dut.clk, 10)

    # TCAM Rule 1: match I2C START (prev_SDA=1, SDA=0, SCL=1)
    tcam1_val = (1 << 6) | (0 << 0) | (1 << 1)
    tcam1_mask = (1 << 6) | (1 << 0) | (1 << 1)
    await host.write(D.tcam_csr(1, 0), tcam1_val)
    await host.write(D.tcam_csr(1, 1), tcam1_mask)
    await host.write(D.tcam_csr(1, 2), D.pack_tcam_act(en=1))
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)

    # Arm RLE LA in 8-ch mode triggered by Ext 3 fault start
    await host.write(D.csr_addr(D.LA_CTRL), (1 << 0) | (1 << 3) | (1 << 4))

    # Arm Ext 3: trig_mask=TCAM Rule 1 (bit 1), pin_mask=SCL (bit 1), CLK_STRETCH, stretch_sync=1,
    # delay=10 (expires while SCL is still HIGH), width=50, LA trigger on FAULT
    await host.write(D.csr_addr(D.EXT3_TRIG_MASK), 1 << 1)
    await host.write(D.csr_addr(D.EXT3_PIN_MASK), (1 << 8) | (1 << 1))
    await host.write(D.csr_addr(D.EXT3_DELAY), 10)
    await host.write(D.csr_addr(D.EXT3_WIDTH), 50)
    ext3_ctrl_b = (
        (1 << 0)                              # arm
        | (D.EXT3_FMODE_CLK_STRETCH << 4)     # CLK_STRETCH
        | (D.EXT3_LATRIG_ON_FAULT << 7)       # LA trigger on fault start
        | (1 << 11)                           # stretch_sync=1 (wait for SCL low)
    )
    await host.write(D.csr_addr(D.EXT3_CTRL), ext3_ctrl_b)

    # Drive I2C START (SDA=0 while SCL=1 for 30 cycles -> delay=10 expires while SCL==1),
    # then controller pulls SCL LOW for 20 cycles, then releases SCL (chip must keep holding SCL LOW)
    saw_wait_sync = False
    glitched_high_scl = False
    stretch_active_clks = 0

    # 30 cycles of START (SDA=0, SCL=1)
    dut.uio_ext_low.value = 0x1  # SDA=0, SCL=1
    for _ in range(30):
        await RisingEdge(dut.clk)
        if int(dut.user_project.u_ext3.state.value) == 3:  # ST_WAIT_SYNC
            saw_wait_sync = True
        if (int(dut.uio_oe.value) & 2) != 0:
            glitched_high_scl = True

    # Controller drives SCL LOW for 20 cycles, then releases SCL to pull-up for 60 cycles
    dut.uio_ext_low.value = 0x3  # SDA=0, SCL=0
    for _ in range(20):
        await RisingEdge(dut.clk)
        if int(dut.user_project.ext3_fuzz_active.value):
            stretch_active_clks += 1
            assert (int(dut.uio_oe.value) & 2) == 2 and (int(dut.uio_out.value) & 2) == 0

    dut.uio_ext_low.value = 0x1  # Controller releases SCL; Ext 3 holds SCL LOW for remaining stretch
    scl_held_after_release = 0
    for _ in range(60):
        await RisingEdge(dut.clk)
        if int(dut.user_project.ext3_fuzz_active.value):
            stretch_active_clks += 1
        if (int(dut.uio_in.value) & 2) == 0:
            scl_held_after_release += 1

    await host.write(D.csr_addr(D.LA_CTRL), 1 << 1)

    assert saw_wait_sync, "Ext 3 did not enter ST_WAIT_SYNC while SCL was HIGH!"
    assert not glitched_high_scl, "Ext 3 glitched SCL while HIGH!"
    assert stretch_active_clks == 50, f"Expected exact 50-cycle clock stretch, got {stretch_active_clks}"
    assert scl_held_after_release >= 28, f"Expected chip to stretch SCL low after controller release, got {scl_held_after_release}"

    ext3_stat_b = await host.read(D.csr_addr(D.EXT3_STAT))
    trig_log_b = await host.read(D.csr_addr(D.EXT3_TRIG_LOG))
    assert (ext3_stat_b & (1 << 12)) != 0 and (ext3_stat_b & 0xFF) == 1
    assert trig_log_b == 0x002, f"Part B expected TCAM Rule 1 log=0x002, got 0x{trig_log_b:03X}"

    la_stat_b = await host.read(D.csr_addr(D.LA_STAT))
    la_wptr_b = la_stat_b & 0x3FF
    assert la_wptr_b >= 2, f"Part B RLE LA did not trigger: wptr={la_wptr_b}"
    la_words_b = await host.read(D.LA_SRAM_BASE, la_wptr_b)
    la_samples_b = _reconstruct_rle_8ch(la_words_b)
    scl_low_in_la = sum(1 for s in la_samples_b if (s & 2) == 0)
    assert scl_low_in_la >= 48, f"Expected >=48 stretched SCL-low cycles in RLE LA, got {scl_low_in_la}"

    dut._log.info(
        f"TEST 5 Ext 3 PASS: CAN TCAM->12-cyc BITFLIP + RLE LA ({la_wptr} words), "
        f"I2C TCAM->ST_WAIT_SYNC->50-cyc SCL_STRETCH (0 high glitches) + RLE LA ({la_wptr_b} words)"
    )


@cocotb.test()
async def test_06_dpll_highspeed_manchester_20m_30m(dut):
    """Verify 90-deg rotated-MSB Manchester DPLL sample crossing at 20 Mbps and 30 Mbps."""
    # Stream 64-bit (4-word) differential Manchester frames at:
    #   - 20.00 Mbps (3 clks/bit, step=21845)
    #   - 30.00 Mbps (2 clks/bit, step=32768)
    # Using native Manchester DPLL0 (cfg_manchester=1, diff_en=1, start=CARRIER) +
    # Turbo wheel [0,0,0,0] + 1-instruction FLOW_RPT 1-clk/bit drain.
    exp_words = [0xA53C, 0x1234, 0xCAFE, 0x55AA]
    tx_bits = [(w >> (15 - i)) & 1 for w in exp_words for i in range(16)]

    for rate_mbps, step, half_clks_pair in (
        (20.0, 21845, (1, 2)),  # 3 clks/bit -> 20.00 Mbps
        (30.0, 32768, (1, 1)),  # 2 clks/bit -> 30.00 Mbps
    ):
        host = await reset_dut(dut)
        await host.set_wheel([0, 0, 0, 0])

        # Hold differential RX pins (uio[4]=RD+, uio[5]=RD-) idle (0, 0)
        dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
        dut.uio_ext_val.value = 0

        # Thread 0 drains 4x16-bit words from DPLL0 at 1 clk/bit via FLOW_RPT
        rx_prog = assemble("""
        word_loop:
            rpt 1, 16
            wait_dpll 0, 1 rx=SAMP_L0
            jflag NOT_EOF word_loop
            halt
        """)
        await host.load_program(0, rx_prog)
        # 16-bit MSB-first autopush (rx_bits=15 -> 16 bits, lsb=0, autopush=1)
        await host.write(D.thr_csr(0, D.T_SHIFT), (15 << 4) | (1 << 10))
        await host.write(D.thr_csr(0, D.T_LANEIN0), D.LANE_DPLL0_BIT)
        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_DIV), 0)

        # Configure DPLL0: en=1, manchester=1, diff_en=1, start=CARRIER(3), kp_shift=3 (gentle), ki_en=0
        await host.write(D.dpll_csr(0, 1), step)
        await host.write(D.dpll_csr(0, 2), (4 << 0) | (5 << 4) | (4 << 8))
        dpll_ctrl = (1 << 0) | (1 << 1) | (1 << 2) | (D.DPLL_START_CARRIER << 3) | (3 << 5)
        await host.write(D.dpll_csr(0, 0), dpll_ctrl)

        # Launch Thread 0
        await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
        await ClockCycles(dut.clk, 8)

        # Drive 64-bit IEEE differential Manchester stream (bit b -> first_half=~b, second_half=b)
        h0, h1 = half_clks_pair
        for b in tx_bits:
            first_half = 1 - b
            second_half = b
            dut.uio_ext_val.value = (first_half << 4) | ((1 - first_half) << 5)
            await ClockCycles(dut.clk, h0)
            dut.uio_ext_val.value = (second_half << 4) | ((1 - second_half) << 5)
            await ClockCycles(dut.clk, h1)

        # Carrier drop -> idle (0, 0) triggers hardware DPLL EOF cleanly
        dut.uio_ext_val.value = 0
        await ClockCycles(dut.clk, 20)

        st = await host.read(D.dpll_csr(0, 4))
        ovf = (st >> 3) & 1
        eof = (st >> 2) & 1
        assert ovf == 0, f"{rate_mbps} Mbps Manchester DPLL overflowed (STAT=0x{st:04X})"
        assert eof == 1, f"{rate_mbps} Mbps Manchester DPLL did not detect carrier-drop EOF (STAT=0x{st:04X})"

        got_words = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(len(exp_words))]
        assert got_words == exp_words, (
            f"{rate_mbps} Mbps Manchester mismatch: got {[hex(w) for w in got_words]}, "
            f"exp {[hex(w) for w in exp_words]}, STAT=0x{st:04X}"
        )
        dut._log.info(
            f"TEST 6 High-Speed Manchester DPLL PASS @ {rate_mbps:.1f} Mbps "
            f"(step={step}, 64b bit-exact {[hex(w) for w in got_words]}, STAT=0x{st:04X})"
        )


