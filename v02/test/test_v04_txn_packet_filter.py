"""
BRAAVOS v0.4-exp Live RTL Showcase: Zero-Copy CRC-32-Gated Transactional Packet Filter.

Demonstrates the v0.4 Ext 2 DMA transactional checkpoint / commit / rollback ISA
(`EXT2_DMA_TXN_HOLD`, `EXT2_DMA_TXN_KEEP`, `EXT2_DMA_TXN_UNDO`) running live on
`tt_um_lucasew0_braavos_v02` with hardware IEEE 802.3 CRC-32 (`CRC0`, residue `0xDEBB20E3`):

  Streamed sequence (4 packets x 8 bytes = 4 words each, 0 Host SPI during session):
    1. Good #1    -> DMA0 writes to SRAM #3 @ 0x100..0x103 -> HW CRC0 == 0xDEBB20E3
                  -> On-chip Byte Engine commits via 1-cycle TXN_KEEP (cur_addr stays 0x104)
    2. Bad-CRC #2 -> DMA0 writes to SRAM #3 @ 0x104..0x107 -> HW CRC0 != 0xDEBB20E3
                  -> On-chip Byte Engine rolls back via 1-cycle TXN_UNDO (cur_addr -> 0x104, words_done -> 0)
    3. Bad-CRC #3 -> DMA0 overwrites 0x104..0x107 -> HW CRC0 != 0xDEBB20E3
                  -> On-chip Byte Engine rolls back via 1-cycle TXN_UNDO (cur_addr -> 0x104, words_done -> 0)
    4. Good #4    -> DMA0 overwrites 0x104..0x107 -> HW CRC0 == 0xDEBB20E3
                  -> On-chip Byte Engine commits via 1-cycle TXN_KEEP (cur_addr -> 0x108)

Verified live on RTL:
  - Exact 1-cycle atomic rollback on BOTH Bad-CRC #2 and Bad-CRC #3 (`dma_cur_addr`
    and `dma_words_done` restored on the single posedge following `csr_txn_undo == 1`).
  - Zero software pointer arithmetic (Byte Engine never adds/subtracts buffer addresses;
    it only copies `EXT2_DMA_CUR_ADDR -> EXT2_DMA_BASE` on KEEP and leaves `EXT2_DMA_BASE`
    untouched on UNDO).
  - Zero wasted SRAM #3 space: final buffer `0x100..0x107` holds `Good #1 || Good #4`
    contiguously, with `0` bytes left over from Bad #2 or Bad #3.
  - Zero Host SPI transactions during the entire 4-packet filtering session.
"""

from __future__ import annotations

import os
import struct
import sys
import zlib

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

# IEEE 802.3 CRC-32 constants
CRC32_POLY_REF = 0xEDB88320
CRC32_RESIDUE = 0xDEBB20E3  # Good hardware CRC0 value after payload + little-endian FCS


def make_crc32_packet(payload4: bytes, corrupt_mask: int = 0) -> bytes:
    """Build an 8-byte (4 x 16-bit LE word) packet: 4-byte payload + 4-byte IEEE 802.3 FCS."""
    assert len(payload4) == 4
    fcs = zlib.crc32(payload4) & 0xFFFFFFFF
    raw = bytearray(payload4 + struct.pack("<I", fcs))
    if corrupt_mask:
        raw[-1] ^= corrupt_mask & 0xFF
    return bytes(raw)


def bytes_to_le16_words(raw: bytes) -> list[int]:
    assert len(raw) % 2 == 0
    return [raw[i] | (raw[i + 1] << 8) for i in range(0, len(raw), 2)]


class V02Host:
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

    async def xfer(self, data: list[int]) -> list[int]:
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

    async def write(self, addr: int, words) -> None:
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

    async def load_program(self, tid: int, prog: V02Asm, origin: int = 0) -> None:
        await self.write(D.code_addr_lo(tid, origin), prog.to_u16_words())

    async def set_wheel(self, slots: list[int]) -> None:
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


@cocotb.test()
async def test_v04_zero_copy_crc32_txn_packet_filter(dut):
    """Stream Good#1 -> Bad#2 -> Bad#3 -> Good#4 through T0 + HW CRC0 + DMA0 TXN_HOLD/KEEP/UNDO."""
    host = await reset_dut(dut, half=4)

    # Pin mapping: uio[0] = serial RX data (LSB-first), uio[1] = bit strobe (rising edge),
    #              uio[2] = frame valid (high while packet bits arrive, falls at EOF)
    dut.uio_ext_oe.value = 0x07
    dut.uio_ext_val.value = 0x00
    await ClockCycles(dut.clk, 4)

    # 1. Configure Hardware CRC0: IEEE 802.3 CRC-32 reflected, RX tap on Thread 0
    #    CFG: width-1=31 (0x1F) | reflect=1 (0x20) | tap_en=1 (0x40) | eng=0 | dir_rx=1 (0x200)
    crc0_cfg = 0x1F | (1 << 5) | (1 << 6) | (0 << 7) | (1 << 9)
    await host.write(
        D.csr_addr(D.CRC0_BASE),
        [
            crc0_cfg,
            CRC32_POLY_REF & 0xFFFF,
            (CRC32_POLY_REF >> 16) & 0xFFFF,
            0xFFFF,
            0xFFFF,
            0xFFFF,
            0xFFFF,
        ],
    )

    # 2. Thread 0 VLIW RX Engine:
    #    Wait for frame start (uio[2]==1), reset CRC0 via CRC_INIT, sample 64 bits (4 x 16-bit
    #    LSB-first autopush words -> T0 RX FIFO -> DMA0) on uio[1] strobes while feeding CRC_RX,
    #    then wait for uio[2]==0 (EOF) and fire FLOW_IRQ to wake the Byte Engine!
    t0 = V02Asm()
    t0.label("wait_sof")
    t0.wait("WM_PIN_1", 2)  # lane2 = uio[2] (frame_valid == 1)
    t0.insn(rx="RX_CLR", crc="CRC_INIT")
    t0.set_x(63)  # 64 bits = 4 x 16-bit words
    t0.label("bit_loop")
    t0.wait("WM_PIN_1", 1)  # lane1 = uio[1] (strobe rising)
    t0.insn(rx="RX_SAMP_L0", crc="CRC_RX")
    t0.wait("WM_PIN_0", 1)  # lane1 = uio[1] (strobe falling)
    t0.jnz_x("bit_loop")
    t0.wait("WM_PIN_0", 2)  # wait for frame_valid EOF
    t0.insn(flow="FLOW_IRQ", imm=0)
    t0.jmp("wait_sof")

    await host.load_program(0, t0)
    # T_SHIFT: rx_bits_m1=15, lsb_first=1, autopush=1
    t0_shift = (15 << 4) | (1 << 8) | (1 << 10)
    # T_LANEIN0: lane0=uio[0], lane1=uio[1]; T_LANEIN1: lane2=uio[2]
    await host.write(D.thr_csr(0, D.T_PC_CFG), [0, 0, t0_shift, 0, (1 << 8) | 0, 2])
    await host.set_wheel([0])  # 60 MHz single-thread

    # 3. On-Chip Byte-Engine Zero-Copy CRC-32 Transactional Packet Filter Firmware!
    #    Uses ZERO software pointer arithmetic:
    #      - Arms DMA0 (RX->SRAM #3, tid=0, start=1 | txn_hold=1) at current DMA0_BASE (initially 0x100)
    #      - Waits for DMA0 completion (be_events[6] via dma_done_irq / t_irq[0])
    #      - Reads HW CRC0_VAL_LO (0x95) & CRC0_VAL_HI (0x96) and compares to 0xDEBB20E3
    #      - GOOD CRC -> writes 1-cycle EXT2_DMA_TXN_KEEP, copies EXT2_DMA_CUR_ADDR -> EXT2_DMA_BASE
    #      - BAD  CRC -> writes 1-cycle EXT2_DMA_TXN_UNDO (atomically rolls back cur_addr & words_done;
    #                    DMA0_BASE is untouched so next packet overwrites the bad slot at zero cost!)
    #      - After processing 4 packets, stores summary stats to SRAM #3 @ 0x0F0..0x0F3 and HALTs!
    dma0_start_hold = D.pack_dma_ctrl(start=1, direction=1, tid=0, sram_sel=0, txn_hold=1)
    assert dma0_start_hold == (1 | (1 << 2) | D.EXT2_DMA_TXN_HOLD)

    const_base = 0x0E0
    consts = [
        D.csr_addr(D.EXT2_DMA_CTRL),      # [0] 0x8123
        D.csr_addr(D.EXT2_DMA_BASE),      # [1] 0x8124
        D.csr_addr(D.EXT2_DMA_LEN),       # [2] 0x8125
        D.csr_addr(D.EXT2_DMA_STAT),      # [3] 0x8126
        D.csr_addr(D.EXT2_DMA_CUR_ADDR),  # [4] 0x8127
        dma0_start_hold,                  # [5] start | dir=RX->SRAM | tid=0 | TXN_HOLD
        D.EXT2_DMA_TXN_KEEP,              # [6] 0x0200 (1-cycle commit)
        D.EXT2_DMA_TXN_UNDO,              # [7] 0x0400 (1-cycle atomic rollback)
        CRC32_RESIDUE & 0xFFFF,           # [8] 0x20E3
        (CRC32_RESIDUE >> 16) & 0xFFFF,   # [9] 0xDEBB
        0x0100,                           # [10] Initial packet buffer base in SRAM #3
        0x4000,                           # [11] DMA_STAT done bit mask
    ]

    be_src = f"""
        T0_CTRL   = {D.T_CTRL}
        CRC0_LO   = {D.CRC0_BASE + 5}
        CRC0_HI   = {D.CRC0_BASE + 6}

        ldi r7, {const_base}          ; r7 = constant pool pointer
        ldi r6, 0                     ; r6 = good_count
        ldi r5, 0                     ; r5 = bad_count (undo_count)
        ldi r4, 4                     ; r4 = packets remaining

        ; Initialize DMA0_BASE = 0x100, DMA0_LEN = 4 (only once; 0 pointer math in loop!)
        ld  r1, [r7 + 1]              ; &EXT2_DMA_BASE
        ld  r2, [r7 + 10]             ; 0x0100
        st  r2, [r1 + 0]
        ld  r1, [r7 + 2]              ; &EXT2_DMA_LEN
        ldi r2, 4
        st  r2, [r1 + 0]

    pkt_loop:
        ; Start DMA0 with TXN_HOLD (takes atomic checkpoint at current DMA0_BASE)
        ld  r1, [r7 + 0]              ; &EXT2_DMA_CTRL
        ld  r2, [r7 + 5]              ; start | RX->SRAM | tid=0 | TXN_HOLD
        st  r2, [r1 + 0]

        ; Wait for Thread 0 EOF IRQ (be_events[6] = 0x40)
        waitev 0x40
        ldi r1, 0x41                  ; W1C T0_CTRL[6] irq while keeping T0 run=1
        out r1, T0_CTRL

        ; Poll DMA0_STAT until dma_done (bit 14) is set
    wait_dma:
        ld  r1, [r7 + 3]              ; &EXT2_DMA_STAT
        ld  r2, [r1 + 0]
        ld  r3, [r7 + 11]             ; 0x4000
        and r2, r3
        beq wait_dma

        ; Check HW CRC0 == 0xDEBB20E3
        in  r1, CRC0_LO
        ld  r2, [r7 + 8]              ; 0x20E3
        sub r1, r2
        bne bad_crc

        in  r1, CRC0_HI
        ld  r2, [r7 + 9]              ; 0xDEBB
        sub r1, r2
        bne bad_crc

    good_crc:
        ; 1-cycle TXN_KEEP commit + advance DMA0_BASE = DMA0_CUR_ADDR (0 pointer math!)
        ld  r1, [r7 + 0]              ; &EXT2_DMA_CTRL
        ld  r2, [r7 + 6]              ; EXT2_DMA_TXN_KEEP
        st  r2, [r1 + 0]
        ld  r1, [r7 + 4]              ; &EXT2_DMA_CUR_ADDR
        ld  r2, [r1 + 0]              ; read hardware-advanced cur_addr
        ld  r1, [r7 + 1]              ; &EXT2_DMA_BASE
        st  r2, [r1 + 0]              ; commit slot boundary (no add/sub!)
        addi r6, r6, 1                ; good_count++
        b   next_pkt

    bad_crc:
        ; 1-cycle atomic TXN_UNDO rollback (DMA0_BASE unchanged -> next packet overwrites bad slot!)
        ld  r1, [r7 + 0]              ; &EXT2_DMA_CTRL
        ld  r2, [r7 + 7]              ; EXT2_DMA_TXN_UNDO
        st  r2, [r1 + 0]
        addi r5, r5, 1                ; bad_count++

    next_pkt:
        addi r4, r4, -1
        bne pkt_loop

        ; Write summary stats to SRAM #3 @ 0x0F0..0x0F2 and HALT
        ldi r1, 0xF0
        st  r6, [r1 + 0]              ; [0x0F0] = good_count (expect 2)
        st  r5, [r1 + 1]              ; [0x0F1] = undo_count (expect 2)
        ld  r2, [r7 + 4]              ; &EXT2_DMA_CUR_ADDR
        ld  r3, [r2 + 0]
        st  r3, [r1 + 2]              ; [0x0F2] = final cur_addr (expect 0x108)
        halt
    """
    be_code, _ = byte_assemble(be_src)
    assert len(be_code) <= const_base, f"BE firmware too large: {len(be_code)} > {const_base}"

    # Pre-fill SRAM #3 packet region with sentinel 0x5555 so we prove 0 untouched/wasted slots
    await host.write(D.BE_SRAM_BASE, be_code)
    await host.write(D.BE_SRAM_BASE + const_base, consts)
    await host.write(D.BE_SRAM_BASE + 0x100, [0x5555] * 16)

    # Start Thread 0 + reset & start Byte Engine
    await host.write(D.csr_addr(D.G_CTRL), (1 << 0) | (1 << 10) | (1 << 8))
    await ClockCycles(dut.clk, 60)  # Let BE arm DMA0 with TXN_HOLD and enter waitev

    # 4. Watch RTL internals live during the autonomous 4-packet session:
    #    - Verify 0 Host SPI activity (h_req == 0)
    #    - Verify exact 1-cycle TXN_KEEP commits (2x) and 1-cycle TXN_UNDO rollbacks (2x)!
    obs = {
        "host_spi_reqs": 0,
        "keep_events": [],
        "undo_events": [],
        "done": False,
    }

    async def _rtl_watcher():
        ch0 = dut.user_project.u_ext2.u_dma0
        while not obs["done"]:
            await RisingEdge(dut.clk)
            if int(dut.user_project.h_req.value) == 1:
                obs["host_spi_reqs"] += 1
            if int(ch0.csr_txn_keep.value) == 1:
                pre_addr = int(ch0.dma_cur_addr.value)
                pre_wdone = int(ch0.dma_words_done.value)
                await RisingEdge(dut.clk)
                obs["keep_events"].append(
                    {
                        "pre_addr": pre_addr,
                        "post_addr": int(ch0.dma_cur_addr.value),
                        "pre_wdone": pre_wdone,
                        "post_wdone": int(ch0.dma_words_done.value),
                        "post_held": int(ch0.txn_held.value),
                        "post_undone": int(ch0.txn_undone.value),
                    }
                )
            elif int(ch0.csr_txn_undo.value) == 1:
                pre_addr = int(ch0.dma_cur_addr.value)
                pre_wdone = int(ch0.dma_words_done.value)
                chk_addr = int(ch0.txn_chk_addr.value)
                await RisingEdge(dut.clk)
                obs["undo_events"].append(
                    {
                        "pre_addr": pre_addr,
                        "chk_addr": chk_addr,
                        "post_addr": int(ch0.dma_cur_addr.value),
                        "pre_wdone": pre_wdone,
                        "post_wdone": int(ch0.dma_words_done.value),
                        "post_held": int(ch0.txn_held.value),
                        "post_undone": int(ch0.txn_undone.value),
                    }
                )

    watcher = cocotb.start_soon(_rtl_watcher())

    # 5. Stream the 4 packets on external pins ONLY (zero Host SPI!)
    pkt1_good = make_crc32_packet(b"GD1!", corrupt_mask=0x00)
    pkt2_bad = make_crc32_packet(b"BAD2", corrupt_mask=0x80)
    pkt3_bad = make_crc32_packet(b"BAD3", corrupt_mask=0x01)
    pkt4_good = make_crc32_packet(b"GD4!", corrupt_mask=0x00)

    async def stream_packet(raw: bytes) -> None:
        dut.uio_ext_val.value = 0x04  # frame_valid = 1
        await ClockCycles(dut.clk, 12)
        for byte in raw:
            for bit_i in range(8):  # LSB-first (IEEE 802.3 bit order)
                b = (byte >> bit_i) & 1
                dut.uio_ext_val.value = 0x04 | 0x02 | b  # valid=1, strobe=1, data=b
                await ClockCycles(dut.clk, 6)
                dut.uio_ext_val.value = 0x04 | b         # valid=1, strobe=0, data=b
                await ClockCycles(dut.clk, 6)
        dut.uio_ext_val.value = 0x00  # frame_valid = 0 (EOF -> T0 fires IRQ)
        await ClockCycles(dut.clk, 180)  # Let BE check CRC0, KEEP/UNDO, and re-arm DMA0

    for pkt in (pkt1_good, pkt2_bad, pkt3_bad, pkt4_good):
        await stream_packet(pkt)

    # Wait for Byte Engine to halt autonomously
    for _ in range(300):
        await RisingEdge(dut.clk)
        if int(dut.user_project.be_run.value) == 0:
            break
    obs["done"] = True
    await watcher

    # 6. Verify 0 Host SPI, exact 1-cycle KEEP/UNDO hardware traces, and compact SRAM #3 buffer!
    assert obs["host_spi_reqs"] == 0, f"Expected 0 Host SPI requests during session, got {obs['host_spi_reqs']}"
    assert len(obs["keep_events"]) == 2, f"Expected 2 TXN_KEEP commits, got {obs['keep_events']}"
    assert len(obs["undo_events"]) == 2, f"Expected 2 TXN_UNDO rollbacks, got {obs['undo_events']}"

    # Verify Good #1 KEEP (0x104 -> 0x104) and Good #4 KEEP (0x108 -> 0x108)
    k0, k1 = obs["keep_events"]
    assert k0 == {"pre_addr": 0x104, "post_addr": 0x104, "pre_wdone": 4, "post_wdone": 4, "post_held": 0, "post_undone": 0}, k0
    assert k1 == {"pre_addr": 0x108, "post_addr": 0x108, "pre_wdone": 4, "post_wdone": 4, "post_held": 0, "post_undone": 0}, k1

    # Verify BOTH Bad #2 and Bad #3 rolled back in 1 SINGLE CLOCK CYCLE (0x108 -> 0x104, wdone 4 -> 0!)
    for idx, u in enumerate(obs["undo_events"]):
        assert u == {
            "pre_addr": 0x108,
            "chk_addr": 0x104,
            "post_addr": 0x104,
            "pre_wdone": 4,
            "post_wdone": 0,
            "post_held": 0,
            "post_undone": 1,
        }, f"Bad packet undo #{idx} failed 1-cycle atomic rollback check: {u}"

    # Read back Byte-Engine summary stats & SRAM #3 committed buffer via Host SPI
    be_st = await host.read(D.csr_addr(D.BE_STAT))
    assert ((be_st >> 9) & 1) == 0, f"Byte Engine did not halt: BE_STAT=0x{be_st:04X}"
    stats_words = await host.read(D.BE_SRAM_BASE + 0x0F0, 3)
    assert stats_words == [2, 2, 0x108], f"Unexpected filter stats [good, undo, cur_addr]: {stats_words}"

    sram_buf = await host.read(D.BE_SRAM_BASE + 0x100, 12)
    exp_good = bytes_to_le16_words(pkt1_good) + bytes_to_le16_words(pkt4_good)
    assert sram_buf[:8] == exp_good, (
        f"Committed SRAM #3 buffer mismatch!\n"
        f"  got: {[hex(w) for w in sram_buf[:8]]}\n"
        f"  exp: {[hex(w) for w in exp_good]}"
    )
    # Prove ZERO wasted SRAM #3 space beyond slot 0x107 (0x108..0x10B untouched sentinel 0x5555!)
    assert sram_buf[8:12] == [0x5555] * 4, (
        f"Bad packets leaked past committed boundary 0x107: {[hex(w) for w in sram_buf[8:12]]}"
    )

    dut._log.info(
        "TXN-PACKET-FILTER PASS: Good#1(KEEP@0x104) -> Bad#2(1-cyc UNDO 0x108->0x104) -> "
        "Bad#3(1-cyc UNDO 0x108->0x104) -> Good#4(KEEP@0x108): 8/8 contiguous good words, "
        "0 wasted SRAM #3 slots, 0 pointer math, 0 Host SPI!"
    )


@cocotb.test()
async def test_v04_midstream_hold_stale_fifo_undo_resume(dut):
    """True mid-stream HOLD -> BAD+STALE_FIFO -> UNDO -> RESUME live RTL test (RX & TX)."""
    host = await reset_dut(dut, half=4)

    dut.uio_ext_oe.value = 0x03
    dut.uio_ext_val.value = 0x00
    await ClockCycles(dut.clk, 4)

    # Thread 0: sample 16-bit MSB-first words on uio[1] strobes -> T0 RX FIFO (autopush)
    t0 = V02Asm()
    t0.wait("WM_PIN_1", 1)
    t0.insn(rx="RX_SAMP_L0")
    t0.wait("WM_PIN_0", 1)
    t0.jmp(0)

    await host.load_program(0, t0)
    await host.write(D.thr_csr(0, D.T_PC_CFG), [0, 0, (15 << 4) | (1 << 10) | 15, 0, (1 << 8) | 0, 0])
    await host.set_wheel([0])
    await host.write(D.csr_addr(D.G_CTRL), 1 << 0)

    async def stream_words(words: list[int]) -> None:
        for w in words:
            for bit_i in range(15, -1, -1):
                b = (w >> bit_i) & 1
                dut.uio_ext_val.value = 0x02 | b
                await ClockCycles(dut.clk, 6)
                dut.uio_ext_val.value = b
                await ClockCycles(dut.clk, 6)

    # 1. Start 1 continuous DMA0 RX transfer (base=0x100, len=4)
    await host.write(D.BE_SRAM_BASE + 0x100, [0x5555] * 8)
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x100, 4])
    await host.write(
        D.csr_addr(D.EXT2_DMA_CTRL),
        D.pack_dma_ctrl(start=1, direction=1, tid=0, sram_sel=0),
    )

    # 2. Stream 2 good words (0xAAAA, 0xBBBB) into 0x100..0x101
    await stream_words([0xAAAA, 0xBBBB])
    await ClockCycles(dut.clk, 16)
    assert (await host.read(D.csr_addr(D.EXT2_DMA_CUR_ADDR))) == 0x102

    # 3. Issue mid-stream TXN_HOLD (checkpoints cur_addr=0x102, issue_rem=2, words_done=2)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_HOLD)

    # 4. Stream 2 bad words (0xBAD1, 0xBAD2) into 0x102..0x103 PLUS 2 extra stale bad words
    #    (0xDEAD, 0xBEEF) sitting un-drained inside T0's RX FIFO!
    await stream_words([0xBAD1, 0xBAD2, 0xDEAD, 0xBEEF])
    await ClockCycles(dut.clk, 16)

    ch0 = dut.user_project.u_ext2.u_dma0
    t0_rxf = dut.user_project.u_core.g_fifo[0].u_rxf
    assert int(ch0.dma_cur_addr.value) == 0x104
    assert int(t0_rxf.cnt.value) == 2, f"Expected 2 stale words in T0 RX FIFO, got {int(t0_rxf.cnt.value)}"

    # 5. Issue TXN_UNDO -> assert cur_addr==0x102, issue_rem==2, words_done==2, AND T0 RX FIFO cnt==0 in 1 clock!
    done_undo = {"ok": False}

    async def _watch_undo():
        for _ in range(400):
            await RisingEdge(dut.clk)
            if int(ch0.csr_txn_undo.value) == 1:
                await RisingEdge(dut.clk)
                assert int(ch0.dma_cur_addr.value) == 0x102
                assert int(ch0.dma_issue_rem.value) == 2
                assert int(ch0.dma_words_done.value) == 2
                assert int(t0_rxf.cnt.value) == 0, f"Stale RX FIFO not flushed! cnt={int(t0_rxf.cnt.value)}"
                done_undo["ok"] = True
                return

    w = cocotb.start_soon(_watch_undo())
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_UNDO)
    await w
    assert done_undo["ok"]

    # 6. Issue start | TXN_RESUME and stream 2 replacement good words (0xCCCC, 0xDDDD)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 | D.EXT2_DMA_TXN_RESUME)
    await stream_words([0xCCCC, 0xDDDD])
    await ClockCycles(dut.clk, 20)

    # 7. Assert final SRAM #3 0x100..0x103 == [0xAAAA, 0xBBBB, 0xCCCC, 0xDDDD]
    got = await host.read(D.BE_SRAM_BASE + 0x100, 4)
    assert got == [0xAAAA, 0xBBBB, 0xCCCC, 0xDDDD], (
        f"Expected [0xAAAA, 0xBBBB, 0xCCCC, 0xDDDD], got {[hex(x) for x in got]}"
    )

    # 8. TX-direction (SRAM->TX) TXN_UNDO flushes stale TX FIFO words cleanly!
    await host.write(D.csr_addr(D.G_CTRL), 1 << 4)  # stop T0 so TX FIFO stays full
    await host.write(D.BE_SRAM_BASE + 0x130, [0xBADD, 0xCAFE, 0xDEAD, 0xBEEF])
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x130, 4])
    await host.write(
        D.csr_addr(D.EXT2_DMA_CTRL),
        D.pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0, txn_hold=1),
    )
    await ClockCycles(dut.clk, 24)
    t0_txf = dut.user_project.u_core.g_fifo[0].u_txf
    assert int(t0_txf.cnt.value) == 4
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_UNDO)
    assert int(t0_txf.cnt.value) == 0, f"TX FIFO stale words not flushed on TXN_UNDO! cnt={int(t0_txf.cnt.value)}"
    assert int(ch0.dma_cur_addr.value) == 0x130 and int(ch0.dma_issue_rem.value) == 4

    dut._log.info(
        "MIDSTREAM-RESUME-FILTER PASS: [0xAAAA,0xBBBB] preserved + 2 stale RX FIFO words flushed in 1 clk + "
        "resumed [0xCCCC,0xDDDD] -> exact [0xAAAA,0xBBBB,0xCCCC,0xDDDD]; TX 4-word stale FIFO flush PASS!"
    )


@cocotb.test()
async def test_v04_tx_hold_txf_cnt_and_active_resume_guard(dut):
    """Fast live RTL test proving:
      1. TX-direction standalone TXN_HOLD accounts for queued TX FIFO words (`txf_cnt_i`) +
         skid/in-flight words so TXN_UNDO never loses pre-HOLD words.
      2. Active-channel `START | TXN_RESUME` is safely ignored without dropping in-flight words.
    """
    host = await reset_dut(dut, half=4)
    ch0 = dut.user_project.u_ext2.u_dma0
    t0_txf = dut.user_project.u_core.g_fifo[0].u_txf

    # 1. TX mid-burst HOLD while 4 pre-HOLD words are queued in TX FIFO + 1 word in skid!
    payload = [0x1101, 0x1102, 0x1103, 0x1104, 0x1105, 0x1106]
    await host.write(D.BE_SRAM_BASE + 0x140, payload)
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x140, 6])
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0))
    await ClockCycles(dut.clk, 20)

    # T0 stopped -> 4 words in TX FIFO + 1 word in skid -> dma_words_done==4, cur_addr==0x145, rem==1
    assert int(t0_txf.cnt.value) == 4 and int(ch0.skid_valid.value) == 1
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_HOLD)
    # Checkpoint MUST rewind by 4 (TX FIFO) + 1 (skid) = 5 -> cur_addr=0x140, rem=6, wdone=0!
    assert int(ch0.txn_chk_addr.value) == 0x140, f"TX HOLD addr mismatch: {int(ch0.txn_chk_addr.value):#x}"
    assert int(ch0.txn_chk_rem.value) == 6, f"TX HOLD rem mismatch: {int(ch0.txn_chk_rem.value)}"
    assert int(ch0.txn_chk_wdone.value) == 0, f"TX HOLD wdone mismatch: {int(ch0.txn_chk_wdone.value)}"

    # 2. Active-channel START | TXN_RESUME must NOT clobber skid_valid/skid_data or drop word 0x1105!
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 | D.EXT2_DMA_TXN_RESUME)
    assert (
        int(ch0.dma_busy.value) == 1
        and int(ch0.skid_valid.value) == 1
        and int(ch0.skid_data.value) == 0x1105
        and int(ch0.dma_cur_addr.value) == 0x145
        and int(ch0.dma_issue_rem.value) == 1
    ), (
        f"Active START|TXN_RESUME clobbered in-flight skid! busy={int(ch0.dma_busy.value)}, "
        f"skid={int(ch0.skid_valid.value)}, skid_data={int(ch0.skid_data.value):#x}, "
        f"cur_addr={int(ch0.dma_cur_addr.value):#x}, rem={int(ch0.dma_issue_rem.value)}"
    )

    # 3. Release checkpoint (TXN_KEEP), then verify BUG #2: busy START | TXN_UNDO (without TXN_RESUME
    #    and with txn_held==0) is safely ignored and preserves skid_valid/skid_data!
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_KEEP)
    assert int(ch0.txn_held.value) == 0
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 | D.EXT2_DMA_TXN_UNDO)
    assert (
        int(ch0.dma_busy.value) == 1
        and int(ch0.skid_valid.value) == 1
        and int(ch0.skid_data.value) == 0x1105
        and int(ch0.dma_cur_addr.value) == 0x145
        and int(ch0.dma_issue_rem.value) == 1
        and int(ch0.txn_held.value) == 0
    ), (
        f"Busy START|TXN_UNDO (no hold) clobbered active TX pipeline! busy={int(ch0.dma_busy.value)}, "
        f"skid={int(ch0.skid_valid.value)}, cur_addr={int(ch0.dma_cur_addr.value):#x}"
    )

    # 4. Verify BUG #3: busy START | TXN_RESUME | TXN_HOLD ignores restart (preserves skid)
    #    AND honors orthogonal TXN_HOLD snapshot (txn_held=1, chk_addr=0x140, chk_rem=6, chk_wdone=0)!
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 | D.EXT2_DMA_TXN_RESUME | D.EXT2_DMA_TXN_HOLD)
    assert (
        int(ch0.dma_busy.value) == 1
        and int(ch0.skid_valid.value) == 1
        and int(ch0.skid_data.value) == 0x1105
        and int(ch0.txn_held.value) == 1
        and int(ch0.txn_chk_addr.value) == 0x140
        and int(ch0.txn_chk_rem.value) == 6
        and int(ch0.txn_chk_wdone.value) == 0
    ), (
        f"Busy START|TXN_RESUME|TXN_HOLD failed! busy={int(ch0.dma_busy.value)}, "
        f"skid={int(ch0.skid_valid.value)}, held={int(ch0.txn_held.value)}, "
        f"chk=({int(ch0.txn_chk_addr.value):#x},{int(ch0.txn_chk_rem.value)},{int(ch0.txn_chk_wdone.value)})"
    )

    # 5. TXN_UNDO + RESUME recovers ALL 6 words cleanly!
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_UNDO | D.EXT2_DMA_TXN_RESUME)
    await ClockCycles(dut.clk, 20)
    assert int(t0_txf.cnt.value) == 4 and int(ch0.skid_valid.value) == 1 and int(ch0.dma_cur_addr.value) == 0x145

    # 6. Verify BUG #1 + Mid-Burst dma_base Overwrite:
    #    (a) wrap==0 TX burst ending at top-of-SRAM 0x1FF (base=0x1FE, len=2) with mid-burst
    #        dma_base pre-programmed for next transfer (0x060) MUST rewind hold_chk_addr to
    #        exact 0x1FE (via 1-FF addr_sat, NOT off-by-1 0x1FD and NOT corrupted 0x060)!
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)  # ABORT
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_HOLD)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_UNDO)  # flush TX FIFO
    await host.write(D.BE_SRAM_BASE + 0x1FD, [0xDEAD, 0x40C0, 0x40C1])
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x1FE, 2])
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0, wrap=0))
    await ClockCycles(dut.clk, 16)
    assert int(ch0.dma_busy.value) == 0 and int(ch0.dma_cur_addr.value) == 0x1FF and int(t0_txf.cnt.value) == 2
    assert int(ch0.addr_sat.value) == 1, "Expected addr_sat==1 after non-wrap burst saturated at 0x1FF!"
    # Pre-program dma_base for next transfer (legal back-to-back queuing) BEFORE TXN_HOLD!
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x060)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_HOLD)
    assert (
        int(ch0.txn_chk_addr.value) == 0x1FE
        and int(ch0.txn_chk_rem.value) == 2
        and int(ch0.txn_chk_wdone.value) == 0
    ), (
        f"wrap==0 top-of-SRAM + dma_base overwrite TX HOLD mismatch! chk_addr={int(ch0.txn_chk_addr.value):#x} (exp 0x1fe), "
        f"chk_rem={int(ch0.txn_chk_rem.value)}, chk_wdone={int(ch0.txn_chk_wdone.value)}"
    )

    #    (b) Mid-burst normal wrap==0 (base=0x140, len=6) with dma_base overwritten to 0x080
    #        BEFORE busy START|TXN_RESUME|TXN_HOLD must still snapshot exact 0x140!
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.EXT2_DMA_TXN_UNDO)  # flush TX FIFO
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x140, 6])
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), D.pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0, wrap=0))
    await ClockCycles(dut.clk, 20)
    assert int(ch0.dma_busy.value) == 1 and int(ch0.skid_valid.value) == 1 and int(ch0.addr_sat.value) == 0
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x080)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 | D.EXT2_DMA_TXN_RESUME | D.EXT2_DMA_TXN_HOLD)
    assert (
        int(ch0.txn_held.value) == 1
        and int(ch0.txn_chk_addr.value) == 0x140
        and int(ch0.txn_chk_rem.value) == 6
        and int(ch0.txn_chk_wdone.value) == 0
    ), (
        f"wrap==0 mid-burst dma_base overwrite START|RESUME|HOLD mismatch! chk_addr={int(ch0.txn_chk_addr.value):#x} (exp 0x140)"
    )
    dut._log.info("TX-HOLD-TXF_CNT + ACTIVE-RESUME-GUARD + BUG1/2/3 + ADDR_SAT DMABASE-OVERWRITE PASS!")




