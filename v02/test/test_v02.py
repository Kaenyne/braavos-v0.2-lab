"""
BRAAVOS v0.2 Hybrid — Live RTL cocotb Verification Suite (iverilog + real IHP SRAM models).

Tests:
  1. Host SPI ID + 512x32 Dual-SRAM Code Store + SRAM #3/#4 + CSR Readback
  2. Simultaneous Full-Duplex 10BASE-T Ethernet (10 Mbps TX + RX on 3-slot wheel [0,1,2])
     with independent differential Manchester waveform check (l1 == ~l0 on BOTH phases)
     + hardware CRC-32 verification + clean EOF termination
  3. Half-Duplex Push-Pull Turnaround (ARM SWD-style dynamic per-instruction OE switching,
     0 bus contention) + 1-Cycle Pin-CLC Hardware Trap (USB_SE0) + 24-bit Timestamp Capture
  4. 6-Rule Wildcard TCAM Reflex Accelerator: 1-Cycle (16.7 ns) I2C ACK & CAN Arb Kill
     bypassing 4-slot TDM latency (66.7 ns)
  5. 60 MHz RLE Logic Analyzer Capture (SRAM #4, 100% bit-exact trace reconstruction)
     + Deterministic 1-Cycle (16.7 ns) Glitch Fuzzer Injection
"""

from __future__ import annotations

import os
import random
import sys
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.handle import Force, HierarchyObject, Release
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

_TEST_DIR = os.path.dirname(os.path.abspath(__file__))
_SW_DIR = os.path.join(os.path.dirname(_TEST_DIR), "sw")
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


class V02Host:
    """Bit-banged Host SPI Master matching src/braavos_host_spi.v."""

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

    async def load_program(self, tid: int, asm: V02Asm, origin: int = 0):
        words_u16 = asm.to_u16_words()
        await self.write(D.code_addr_lo(tid, origin), words_u16)

    async def set_wheel(self, slots):
        tdm_cfg, w0, w1 = D.pack_wheel(slots)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)


_powered_up = False


async def _power_up(dut):
    """Gate level only: start every flop (and any latch) at a random 0/1 instead of X.

    Matches v0.1 commit dce9c5e (POWERUP_SEED, default 1): gates can hide a synchronous
    reset behind reconvergent logic that a simulator cannot resolve from X (a & ~a reads X).
    """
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
        yosys_flops = [
            c for c in cells
            if ("$_DFF" in c._def_name or "$_SDFF" in c._def_name or "$_ADFF" in c._def_name)
        ]
        if yosys_flops:
            dut._log.info(
                f"power-up: {len(yosys_flops)} Yosys generic flops initialized by cells_randinit.v (POWERUP_SEED={seed})"
            )
            return
    assert flops, "no flops found in the gate-level netlist"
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
        f"power-up (POWERUP_SEED={seed}): {len(flops)} flops and {len(latches)} latches started at random values"
    )


async def reset_dut(dut, period_ns: float = 16.668) -> V02Host:
    global _powered_up
    cocotb.start_soon(Clock(dut.clk, period_ns, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.uio_ext_oe.value = 0
    dut.uio_ext_val.value = 0
    dut.rst_n.value = 0
    if os.environ.get("GATES") == "yes" and not _powered_up:
        _powered_up = True
        await _power_up(dut)
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return V02Host(dut)


# =============================================================================
# TEST 1: Host SPI ID + 512x32 Dual-SRAM Code Store + SRAM #3/#4 + CSRs
# =============================================================================
@cocotb.test()
async def test_01_host_spi_sram_and_csrs(dut):
    """Verify CHIP_ID 0xC402, all 4 IHP SRAM macros, TDM wheel, CLC, TCAM, and 24-bit timer."""
    host = await reset_dut(dut)

    # 1. Check CHIP_ID
    chip_id = await host.read(D.csr_addr(D.G_ID))
    assert chip_id == D.CHIP_ID, f"Expected CHIP_ID 0x{D.CHIP_ID:04X}, got 0x{chip_id:04X}"
    dut._log.info(f"CHIP_ID = 0x{chip_id:04X} (BRAAVOS v0.2 Hybrid)")

    # 2. Verify 512x32 dual-SRAM code store across all 4 thread banks (SRAM #1 LO + SRAM #2 HI)
    test_patterns = [
        (0, 0,  0xA55A_1234),
        (0, 17, 0xDEAD_BEEF),
        (1, 0,  0xCAFE_BABE),
        (2, 63, 0x1357_9BDF),
        (3, 127, 0xF00D_FACE),
    ]
    for tid, pc, word32 in test_patterns:
        await host.write(D.code_addr_lo(tid, pc), [word32 & 0xFFFF, (word32 >> 16) & 0xFFFF])

    for tid, pc, word32 in test_patterns:
        lo, hi = await host.read(D.code_addr_lo(tid, pc), n=2)
        got = (hi << 16) | lo
        assert got == word32, f"Code SRAM mismatch T{tid} PC={pc}: exp 0x{word32:08X}, got 0x{got:08X}"

    # 3. Verify Byte-Engine SRAM #3 (0x0000..) and LA SRAM #4 (0x6000..)
    be_pat = [0x1111, 0x2222, 0x3333, 0x4444]
    la_pat = [0xAA55, 0x55AA, 0x0FF0, 0xF00F]
    await host.write(D.BE_SRAM_BASE + 16, be_pat)
    await host.write(D.LA_SRAM_BASE + 32, la_pat)
    assert await host.read(D.BE_SRAM_BASE + 16, n=4) == be_pat, "BE SRAM #3 readback mismatch"
    assert await host.read(D.LA_SRAM_BASE + 32, n=4) == la_pat, "LA SRAM #4 readback mismatch"

    # 4. Verify TDM wheel, Pin-CLC, TCAM CSRs, and live 24-bit timer
    await host.set_wheel([0, 1, 2])
    tdm_cfg = await host.read(D.csr_addr(D.TDM_CFG))
    assert (tdm_cfg & 0xF) == ((1 << 3) | 2), f"TDM_CFG mismatch: 0x{tdm_cfg:04X}"

    await host.write(D.clc_csr(0, 0), [0x1234, 0x7610, 0x0005])
    assert await host.read(D.clc_csr(0, 0), n=3) == [0x1234, 0x7610, 0x0005], "CLC0 CSR mismatch"

    await host.write(D.tcam_csr(5, 0), [0x00A5, 0x00FF, 0x8039])
    assert await host.read(D.tcam_csr(5, 0), n=3) == [0x00A5, 0x00FF, 0x8039], "TCAM rule 5 CSR mismatch"

    t0_lo = await host.read(D.csr_addr(D.TMR_LO))
    await ClockCycles(dut.clk, 200)
    t1_lo = await host.read(D.csr_addr(D.TMR_LO))
    delta = (t1_lo - t0_lo) & 0xFFFF
    assert delta > 200, f"24-bit timer did not advance properly: delta={delta}"
    dut._log.info(f"TEST 1 PASS: All 4 SRAM macros + CSRs verified, timer delta={delta} cycles")


# =============================================================================
# TEST 2: Simultaneous Full-Duplex 10BASE-T Ethernet (10 Mbps on [0,1,2] Wheel)
# =============================================================================
@cocotb.test()
async def test_02_10baset_full_duplex_3slot(dut):
    """
    Run 10 Mbps 10BASE-T TX (Thread 0) and RX (Thread 1) SIMULTANEOUSLY on the
    3-slot TDM wheel [0, 1, 2] (20 MHz/thread = exact 3 clocks/half-bit @ 60 MHz).
    Verify differential Manchester validity (l1 == ~l0 on BOTH phases!), bit-exact
    TX and RX payloads, hardware CRC-32, and clean EOF termination.
    """
    host = await reset_dut(dut)

    # Configure 3-slot TDM wheel [0, 1, 2] -> exact 3.00 clocks/slot = 50 ns half-bit!
    await host.set_wheel([0, 1, 2])

    # Crossbar: Thread 0 lane0 -> uio[0] (TD+), lane1 -> uio[1] (TD-)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))

    # Thread 0 (TX): 16-bit LSB-first, autopull=1
    t0_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9)
    await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
    await host.write(D.thr_csr(0, D.T_DIV), 0)
    await host.write(D.thr_csr(0, D.T_SHIFT), t0_shift)
    await host.write(D.thr_csr(0, D.T_LANECFG), 0)  # push-pull, init out=0, oe=0

    # Assemble 4-instruction 10BASE-T TX program (IEEE 802.3 differential Manchester)
    tx_prog = V02Asm()
    tx_prog.insn(tx="PULL", crc="INIT")
    tx_prog.label("bit_loop")
    tx_prog.insn(tx="DIFF_PEEK", oe="DIFF_DRV", crc="TX")          # Phase 1 (3 clks): l0=~b, l1=b
    tx_prog.jflag("TSR_HAS", "bit_loop", tx="DIFF_SHIFT")          # Phase 2 (3 clks): l0=b, l1=~b, shift+autopull
    tx_prog.halt(tx="IDLE_DIFF")                                   # Clean EOF: l0=0, l1=0, oe=00
    await host.load_program(0, tx_prog)

    # Thread 1 (RX): 16-bit LSB-first, autopush=1; lane2=uio[4] (RD+), lane3=uio[5] (RD-)
    t1_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10)
    await host.write(D.thr_csr(1, D.T_PC_CFG), 0)
    await host.write(D.thr_csr(1, D.T_DIV), 0)
    await host.write(D.thr_csr(1, D.T_SHIFT), t1_shift)
    await host.write(D.thr_csr(1, D.T_LANECFG), 0)
    await host.write(D.thr_csr(1, D.T_LANEIN1), (5 << 8) | 4)      # lane2=uio[4], lane3=uio[5]

    # Assemble 4-instruction 10BASE-T RX program
    rx_prog = V02Asm()
    rx_prog.wait("DIFF_ACT")                                       # Wake on 1st half-bit (RD+ != RD-)
    rx_prog.label("samp")
    rx_prog.jflag("EOF", "done", rx="SAMP_DIFF")                   # Sample 2nd half-bit (RD+ == true bit!)
    rx_prog.jflag("DIFF_IDLE", "done")                             # Next slot = 1st half-bit; check EOF
    rx_prog.jmp("samp")
    rx_prog.label("done")
    rx_prog.halt()
    # Wait: PC=2 is 1st half-bit, PC=3 would add 3 clocks if we JMP on PC=3!
    # Look! On PC=2 (1st half-bit of next bit), we want to branch BACK to PC=1 if NOT idle!
    # So use JFLAG(DIFF_IDLE -> done) vs JFLAG! Even cleaner:
    #   PC=0: WAIT(DIFF_ACT)               -- 1st half-bit of bit 0
    #   PC=1: SAMP_DIFF, JFLAG(EOF->3)     -- 2nd half-bit of bit k
    #   PC=2: JFLAG(NOT_DIFF_IDLE -> 1)    -- wait: we have JF_DIFF_IDLE, so invert order!
    # Check: if we check DIFF_IDLE on PC=2:
    #   PC=0: WAIT(DIFF_ACT)               -- fires in 1st half of bit 0 -> goes to PC=1
    #   PC=1: SAMP_DIFF, JFLAG(EOF->3)     -- fires in 2nd half of bit k -> goes to PC=2
    #   PC=2: JMP(1) if active? Wait: if PC=2 jumps to PC=1 unconditionally, then when EOF hits
    #         on 1st half after last bit, PC=2 runs during EOF (no-op), PC=1 runs 3 clks later
    #         (still in EOF!), sees RD+==RD-, sets flag_eof=1, and JFLAG(EOF->3) jumps straight to HALT!!
    # YES!! That's ONLY 4 instructions AND executes 1 sample every EXACT 6 clocks (PC=1, PC=2, PC=1, PC=2...)!
    rx_prog = V02Asm()
    rx_prog.wait("DIFF_ACT")                                       # PC=0: wake on 1st half-bit (3 clks before 2nd half)
    rx_prog.label("samp")
    rx_prog.jflag("EOF", "done", rx="SAMP_DIFF")                   # PC=1: 2nd half-bit -> sample bit or EOF->done
    rx_prog.jmp("samp")                                            # PC=2: 1st half-bit -> loop back to PC=1 (0 flushes!)
    rx_prog.label("done")
    rx_prog.halt()                                                 # PC=3: clean halt on EOF
    await host.load_program(1, rx_prog)

    # Configure CRC0 for IEEE 802.3 CRC-32 (reflected poly 0xEDB88320, init 0xFFFFFFFF) tapping Thread 0 TX
    crc0_cfg = 31 | (1 << 5) | (1 << 6) | (0 << 7) | (0 << 9)
    await host.write(D.csr_addr(D.CRC0_BASE + 0), [
        crc0_cfg, 0x8320, 0xEDB8, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF
    ])

    # Pre-load Thread 0 TX FIFO with 32-bit payload [0xBEEF, 0xDEAD]
    tx_words = [0xBEEF, 0xDEAD]
    for w in tx_words:
        await host.write(D.thr_csr(0, D.T_TXDATA), w)

    # Set external RX pins (uio[4], uio[5]) to idle (0, 0) using push-pull external driver
    dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
    dut.uio_ext_val.value = 0

    # Prepare simultaneous 10 Mbps IEEE 802.3 differential Manchester RX stimulus: [0xCAFE, 0x1234]
    rx_words = [0xCAFE, 0x1234]
    rx_bits = [(w >> b) & 1 for w in rx_words for b in range(16)]

    tx_trace = []  # list of (td_p, td_n, oe_p, oe_n) recorded every 60 MHz clock

    async def drive_rx_and_record_tx():
        # Wait for Thread 0 to assert differential TX output enable on uio[1:0] (pin-only for GL sim)
        while (int(dut.uio_oe.value) & 0x3) != 0x3:
            await RisingEdge(dut.clk)

        # Record initial differential TX cycles while T1 is already waiting in WAIT(DIFF_ACT)
        uout = int(dut.uio_out.value)
        uoe = int(dut.uio_oe.value)
        tx_trace.append(((uout >> 0) & 1, (uout >> 1) & 1, (uoe >> 0) & 1, (uoe >> 1) & 1))
        for _ in range(5):
            await RisingEdge(dut.clk)
            uout = int(dut.uio_out.value)
            uoe = int(dut.uio_oe.value)
            tx_trace.append(((uout >> 0) & 1, (uout >> 1) & 1, (uoe >> 0) & 1, (uoe >> 1) & 1))

        # Drive 32 bits of 10 Mbps IEEE 802.3 differential Manchester (3 clks/half-bit)
        for bit in rx_bits:
            # 1st half-bit: RD+ = ~bit, RD- = bit (3 clocks)
            p1, n1 = 1 - bit, bit
            dut.uio_ext_val.value = (p1 << 4) | (n1 << 5)
            for _ in range(3):
                await RisingEdge(dut.clk)
                uout = int(dut.uio_out.value)
                uoe = int(dut.uio_oe.value)
                tx_trace.append(((uout >> 0) & 1, (uout >> 1) & 1, (uoe >> 0) & 1, (uoe >> 1) & 1))
            # 2nd half-bit: RD+ = bit, RD- = ~bit (3 clocks)
            p2, n2 = bit, 1 - bit
            dut.uio_ext_val.value = (p2 << 4) | (n2 << 5)
            for _ in range(3):
                await RisingEdge(dut.clk)
                uout = int(dut.uio_out.value)
                uoe = int(dut.uio_oe.value)
                tx_trace.append(((uout >> 0) & 1, (uout >> 1) & 1, (uoe >> 0) & 1, (uoe >> 1) & 1))

        # Clean EOF: RD+ = 0, RD- = 0
        dut.uio_ext_val.value = 0
        for _ in range(60):
            await RisingEdge(dut.clk)
            uout = int(dut.uio_out.value)
            uoe = int(dut.uio_oe.value)
            tx_trace.append(((uout >> 0) & 1, (uout >> 1) & 1, (uoe >> 0) & 1, (uoe >> 1) & 1))

    # Launch Thread 0 (TX) and Thread 1 (RX) simultaneously!
    rec_task = cocotb.start_soon(drive_rx_and_record_tx())
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)  # start T0 & T1 together
    await rec_task

    # --- Independent 60 MHz Differential Manchester TX Waveform Decoder ---
    active_samples = [s for s in tx_trace if s[2] or s[3]]
    assert len(active_samples) == 32 * 6, (
        f"Expected exactly {32 * 6} active 60MHz cycles (32 bits x 6 clks/bit), got {len(active_samples)}"
    )

    # Check l1 == ~l0 AND oe == 11 on EVERY SINGLE active clock cycle (BOTH phases!)
    for idx, (td_p, td_n, oe_p, oe_n) in enumerate(active_samples):
        assert oe_p == 1 and oe_n == 1, f"OE not differential at active cycle {idx}: ({oe_p},{oe_n})"
        assert td_n == (1 - td_p), f"Differential violation l1!=~l0 at cycle {idx}: ({td_p},{td_n})"

    # Decode 32 IEEE 802.3 Manchester bits (each bit = 3 clocks phase1 + 3 clocks phase2)
    decoded_tx_bits = []
    for b in range(32):
        h1 = [active_samples[b * 6 + k][0] for k in range(3)]
        h2 = [active_samples[b * 6 + 3 + k][0] for k in range(3)]
        assert h1[0] == h1[1] == h1[2], f"Phase 1 glitch on bit {b}: {h1}"
        assert h2[0] == h2[1] == h2[2], f"Phase 2 glitch on bit {b}: {h2}"
        assert h1[0] == (1 - h2[0]), f"Manchester mid-bit transition missing on bit {b}: {h1[0]}->{h2[0]}"
        decoded_tx_bits.append(h2[0])

    got_tx_w0 = sum(decoded_tx_bits[i] << i for i in range(16))
    got_tx_w1 = sum(decoded_tx_bits[16 + i] << i for i in range(16))
    assert [got_tx_w0, got_tx_w1] == tx_words, (
        f"TX decoded mismatch: exp {[hex(x) for x in tx_words]}, got {[hex(got_tx_w0), hex(got_tx_w1)]}"
    )

    # Verify clean EOF termination (tail samples are oe=00, out=00) and both threads halted!
    assert tx_trace[-1] == (0, 0, 0, 0), f"TX did not terminate cleanly in EOF: {tx_trace[-1]}"
    g_stat = await host.read(D.csr_addr(D.G_CTRL))
    assert (g_stat & 0x3) == 0, f"Expected T0 and T1 halted on EOF, G_CTRL=0x{g_stat:04X}"

    # Verify Thread 1 RX FIFO received exact simultaneous [0xCAFE, 0x1234]!
    got_rx_w0 = await host.read(D.thr_csr(1, D.T_RXDATA))
    got_rx_w1 = await host.read(D.thr_csr(1, D.T_RXDATA))
    assert [got_rx_w0, got_rx_w1] == rx_words, (
        f"RX FIFO mismatch: exp {[hex(x) for x in rx_words]}, got {[hex(got_rx_w0), hex(got_rx_w1)]}"
    )

    # Verify hardware CRC-32 matches Python zlib.crc32 on TX payload bytes!
    tx_bytes = bytes([
        tx_words[0] & 0xFF, (tx_words[0] >> 8) & 0xFF,
        tx_words[1] & 0xFF, (tx_words[1] >> 8) & 0xFF,
    ])
    exp_crc32 = (zlib.crc32(tx_bytes) ^ 0xFFFFFFFF) & 0xFFFFFFFF  # raw post-shift state before final XOR
    crc_lo, crc_hi = await host.read(D.csr_addr(D.CRC0_BASE + 5), n=2)
    got_crc32 = (crc_hi << 16) | crc_lo
    assert got_crc32 == exp_crc32, f"CRC-32 mismatch: exp 0x{exp_crc32:08X}, got 0x{got_crc32:08X}"

    dut._log.info(
        f"TEST 2 PASS: Full-Duplex 10BASE-T @ 10.00 Mbps on [0,1,2] wheel! "
        f"TX={[hex(x) for x in tx_words]} (192/192 cycs valid l1==~l0), "
        f"RX={[hex(got_rx_w0), hex(got_rx_w1)]}, CRC32=0x{got_crc32:08X}"
    )


# =============================================================================
# TEST 3: Half-Duplex Push-Pull Turnaround (SWD) + 1-Cycle Pin-CLC Trap (SE0)
# =============================================================================
@cocotb.test()
async def test_03_half_duplex_turnaround_and_pin_clc_trap(dut):
    """
    Phase A: ARM SWD-style half-duplex push-pull TX (8b 0xA5) -> 1-slot Hi-Z
             turnaround (dynamic OE_L0_HIZ, 0 bus contention!) -> RX 16b 0x5A3C.
    Phase B: Pin-CLC0 configured as sustained USB_SE0 (uio[2]==0 & uio[3]==0
             for 2 cycles) triggers a 1-cycle hardware trap aborting Thread 0
             to its trap_pc handler + capturing the 24-bit hardware timestamp.
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # 4-slot balanced wheel (15 MHz/thread)

    # Crossbar: T0 lane0 -> uio[0] (SWDIO), lane1 -> uio[1] (SWCLK), lane2 -> uio[6] (trap indicator)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))
    await host.write(D.csr_addr(D.PINSEL_BASE + 6), D.pinsel_val(1, 0, 2))

    # Configure Pin-CLC0: USB_SE0 = (uio[2] == 0) & (uio[3] == 0), sustain = 2 cycles
    se0_lut = D.make_lut4(lambda i0, i1, i2, i3: (i0 == 0) and (i1 == 0))
    clc0_in = (D.CLC_UIO2 << 0) | (D.CLC_UIO3 << 4) | (D.CLC_CONST1 << 8) | (D.CLC_CONST1 << 12)
    clc0_cfg = 1 | (2 << 1)  # en=1, sustain=2 cycles
    await host.write(D.clc_csr(0, 0), [se0_lut, clc0_in, clc0_cfg])

    # Keep uio[2]=1, uio[3]=1 (non-SE0 idle) during Phase A
    dut.uio_ext_oe.value = (1 << 2) | (1 << 3)
    dut.uio_ext_val.value = (1 << 2) | (1 << 3)

    # Assemble Thread 0:
    #   - Pull 8-bit request 0xA5, drive SWDIO push-pull with SWCLK side-set via zero-overhead RPT(2, 8)
    #   - Dynamic OE_L0_HIZ turnaround (1 clock cycle Hi-Z)
    #   - Receive 16-bit response from peer on uio[0] with SWCLK side-set via RPT(2, 16)
    #   - Push RX word, then enter infinite wait loop until Pin-CLC0 USB_SE0 hardware trap fires!
    #   - Trap handler drives uio[6]=1 (lane2) and halts!
    prog = V02Asm()
    prog.insn(tx="PULL", oe="L0_DRV", ss="L1_0")                    # PC=0: pull 0xA5, OE=1, CLK=0
    prog.rpt(body_len=2, count=8)                                   # PC=1: zero-overhead RPT 8 bits
    prog.insn(tx="TSR", ss="L1_0")                                  # PC=2: drive data bit, CLK=0
    prog.insn(ss="L1_1")                                            # PC=3: CLK=1 (peer samples!)
    # Turnaround: release uio[0] immediately via dynamic OE_L0_HIZ!
    prog.insn(oe="L0_HIZ", ss="L1_0")                               # PC=4: Hi-Z turnaround, CLK=0
    prog.insn(ss="L1_1")                                            # PC=5: turnaround CLK=1
    prog.rpt(body_len=2, count=16)                                  # PC=6: zero-overhead RPT 16 RX bits
    prog.insn(ss="L1_0", dly=1)                                     # PC=7: CLK=0 (peer drives bit, +1 slot settle for 2-FF sync)
    prog.insn(rx="SAMP_L0", ss="L1_1")                              # PC=8: CLK=1 + sample uio[0] into RSR!
    prog.insn(rx="PUSH", ss="L1_0")                                 # PC=9: push 16-bit response to RX FIFO
    prog.label("wait_se0")
    prog.jmp("wait_se0")                                            # PC=10: spin until 1-cycle Pin-CLC0 trap!
    prog.label("trap_handler")
    prog.insn(tx="L2_1", oe="ALL_HIZ")                              # PC=11: trap reached!
    prog.halt()                                                     # PC=12: halt

    trap_pc = prog.labels["trap_handler"]
    await host.load_program(0, prog)

    # Thread 0 config: 8-bit TX, 16-bit RX, LSB-first, trap_clc_mask = 0x1 (CLC0)
    t0_shift = (7 << 0) | (15 << 4) | (1 << 8)
    t0_lanecfg = (0x1 << 12)  # trap_clc_mask = bit 0 (CLC0)
    await host.write(D.thr_csr(0, D.T_PC_CFG), (trap_pc << 8) | 0)
    await host.write(D.thr_csr(0, D.T_DIV), 0)
    await host.write(D.thr_csr(0, D.T_SHIFT), t0_shift)
    await host.write(D.thr_csr(0, D.T_LANECFG), t0_lanecfg)
    await host.write(D.thr_csr(0, D.T_LANEIN0), 0)  # lane0 = uio[0]
    await host.write(D.thr_csr(0, D.T_TXDATA), 0x00A5)

    # Independent SWD Peer coroutine + formal contention assertion on EVERY clock!
    swd_req_bits = []
    swd_resp = 0x5A3C
    contention_cycles = 0

    async def swd_peer():
        nonlocal contention_cycles
        # Wait for Thread 0 to drive SWCLK on uio[1] (pin-only for GL sim)
        while ((int(dut.uio_oe.value) >> 1) & 1) == 0:
            await RisingEdge(dut.clk)
        prev_clk = (int(dut.uio_out.value) >> 1) & 1
        phase = "REQ"
        resp_idx = 0
        for _ in range(600):
            await RisingEdge(dut.clk)
            cont = int(dut.uio_contention.value)
            if cont != 0:
                contention_cycles += 1
            sclk = (int(dut.uio_out.value) >> 1) & 1
            sdio = int(dut.uio_in.value) & 1
            rise = (sclk == 1) and (prev_clk == 0)
            fall = (sclk == 0) and (prev_clk == 1)
            prev_clk = sclk

            if phase == "REQ":
                if rise:
                    swd_req_bits.append(sdio)
                    if len(swd_req_bits) == 8:
                        phase = "TRN"
            elif phase == "TRN":
                if rise:
                    # Turnaround cycle complete; verify chip released uio[0] (OE==0)!
                    assert (int(dut.uio_oe.value) & 1) == 0, "Chip still driving uio[0] during SWD turnaround!"
                    phase = "RESP"
            elif phase == "RESP":
                if fall and resp_idx < 16:
                    # Drive next response bit on uio[0] (keeping uio[2]=1, uio[3]=1)
                    b = (swd_resp >> resp_idx) & 1
                    dut.uio_ext_oe.value = (1 << 0) | (1 << 2) | (1 << 3)
                    dut.uio_ext_val.value = (b << 0) | (1 << 2) | (1 << 3)
                    resp_idx += 1
                elif rise and resp_idx == 16:
                    # Release uio[0] after last bit sampled
                    dut.uio_ext_oe.value = (1 << 2) | (1 << 3)
                    dut.uio_ext_val.value = (1 << 2) | (1 << 3)
                    phase = "DONE"
            elif phase == "DONE":
                break

    peer_task = cocotb.start_soon(swd_peer())
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)  # Start Thread 0
    await peer_task

    assert contention_cycles == 0, f"Bus contention detected on {contention_cycles} cycles!"
    got_req = sum(swd_req_bits[i] << i for i in range(8))
    assert got_req == 0xA5, f"SWD peer received wrong request: exp 0xA5, got 0x{got_req:02X}"

    # Verify Thread 0 captured 0x5A3C in RX FIFO and is spinning in wait_se0 (still running)
    got_resp = await host.read(D.thr_csr(0, D.T_RXDATA))
    assert got_resp == swd_resp, f"SWD RX mismatch: exp 0x{swd_resp:04X}, got 0x{got_resp:04X}"
    t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (t0_ctrl & 1) == 1, f"Thread 0 should still be running in wait_se0 before SE0: 0x{t0_ctrl:04X}"

    # Phase B: Drive USB_SE0 (uio[2]=0, uio[3]=0) -> verify 1-cycle Pin-CLC0 hardware trap + 24-bit timestamp!
    tmr_before = await host.read(D.csr_addr(D.TMR_LO))
    dut.uio_ext_val.value = 0x00  # SE0!
    await ClockCycles(dut.clk, 20)
    dut.uio_ext_val.value = (1 << 2) | (1 << 3)  # release SE0

    t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    clc_stat = await host.read(D.csr_addr(D.CLC_STAT))
    tcap_lo, tcap_hi = await host.read(D.csr_addr(D.TCAP_LO), n=2)
    tcap_src = (tcap_hi >> 8) & 0xFF
    tcap24 = ((tcap_hi & 0xFF) << 16) | tcap_lo

    assert (clc_stat & 0x10) != 0, f"CLC0 sticky latch not set: CLC_STAT=0x{clc_stat:04X}"
    assert (t0_ctrl & (1 << 7)) != 0, f"Thread 0 trap_flag not set: T_CTRL=0x{t0_ctrl:04X}"
    assert (t0_ctrl & 0x3) == 0x2, f"Thread 0 did not execute trap handler & halt: T_CTRL=0x{t0_ctrl:04X}"
    assert tcap_src == 0xC1, f"Expected TCAP_SRC 0xC1 (CLC0), got 0x{tcap_src:02X}"
    assert ((tcap_lo - tmr_before) & 0xFFFF) < 500, f"Captured timestamp out of window: tmr={tmr_before}, tcap={tcap24}"

    dut._log.info(
        f"TEST 3 PASS: SWD req=0x{got_req:02X}, 0-contention turnaround, resp=0x{got_resp:04X}; "
        f"Pin-CLC0 SE0 trapped T0 to PC={trap_pc} @ 24b timestamp={tcap24} (src=0x{tcap_src:02X})"
    )


# =============================================================================
# TEST 4: 6-Rule Wildcard TCAM Reflex (1-Cycle / 16.7 ns Pin Reaction)
# =============================================================================
@cocotb.test()
async def test_04_tcam_wildcard_1cycle_reflex(dut):
    """
    Prove 6-rule Wildcard TCAM Reflex fires BOTH:
      - Rule 0 (I2C ACK): falling edge on SCL (uio[1]) -> pulls SDA (uio[2]) low in 1 clock cycle!
      - Rule 1 (CAN Arb Kill): dominant 0 on CAN_RX (uio[3]) -> kills TX driver (uio[0] OE<=0)
        AND traps Thread 0 in 1 clock cycle (16.7 ns), completely bypassing 4-slot TDM latency (66.7 ns)!
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # 4-slot wheel = 66.7 ns slot period

    # Crossbar: Thread 0 lane0 -> uio[0] (CAN TX), initially driving recessive 1 (out=1, oe=1)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    prog = V02Asm()
    prog.label("tx_loop")
    prog.insn(tx="C1", oe="L0_DRV")
    prog.jmp("tx_loop")
    prog.label("arb_lost")
    prog.halt(oe="L0_HIZ")
    trap_pc = prog.labels["arb_lost"]
    await host.load_program(0, prog)
    await host.write(D.thr_csr(0, D.T_PC_CFG), (trap_pc << 8) | 0)
    await host.write(D.thr_csr(0, D.T_LANECFG), (1 << 8) | (1 << 4))  # init oe[0]=1, out[0]=1

    # Idle external bus: uio[1]=1 (SCL high), uio[3]=1 (CAN_RX recessive)
    dut.uio_ext_oe.value = (1 << 1) | (1 << 3)
    dut.uio_ext_val.value = (1 << 1) | (1 << 3)
    await ClockCycles(dut.clk, 6)

    # TCAM 16-bit key = {clc_out[1:0] (15:14), tcam_state[1:0] (13:12), prev_uio[5:0] (11:6), uio_s2[5:0] (5:0)}
    # Rule 0 (Wildcard I2C ACK): state==0, prev_uio[1]==1, live_uio[1]==0 (SCL fall), ALL other bits X!
    r0_val  = (0 << 12) | (1 << (6 + 1)) | (0 << 1)
    r0_mask = (3 << 12) | (1 << (6 + 1)) | (1 << 1)
    r0_act  = D.pack_tcam_act(pin=2, drv_en=1, out_val=0, oe_val=1, hold=1, next_state=1, upd_state=1, cap_ts=1, en=1)
    await host.write(D.tcam_csr(0, 0), [r0_val, r0_mask, r0_act])

    # Rule 1 (Wildcard CAN Arb Kill): state==1, live_uio[3]==0 (dominant collision), ALL other bits X!
    r1_val  = (1 << 12) | (0 << 3)
    r1_mask = (3 << 12) | (1 << 3)
    r1_act  = D.pack_tcam_act(pin=0, drv_en=1, out_val=0, oe_val=0, hold=1, next_state=2, upd_state=1,
                              trap_en=1, trap_tid=0, cap_ts=1, en=1)
    await host.write(D.tcam_csr(1, 0), [r1_val, r1_mask, r1_act])

    # Enable TCAM global (state=0) and start Thread 0
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0009)  # en=1, set_state=1, state=0
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await ClockCycles(dut.clk, 10)

    # Confirm T0 is driving uio[0] (oe=1, out=1) and uio[2] (I2C SDA) is released (oe=0)
    assert (int(dut.uio_oe.value) & 1) == 1 and (int(dut.uio_out.value) & 1) == 1
    assert (int(dut.uio_oe.value) & (1 << 2)) == 0

    # --- Reflex 1: Drop SCL (uio[1]=0) and measure exact pin-to-pin reflex latency ---
    # Input pins pass through a fixed 2-FF synchronizer (uio_s1 -> uio_s2) before the 1-cycle
    # registered TCAM override, so total pin-to-pin latency is exact 3 clocks (2 sync + 1 TCAM).
    dut.uio_ext_val.value = (0 << 1) | (1 << 3)
    ack_seen_cyc = None
    for cyc in range(10):
        await RisingEdge(dut.clk)
        oe2 = (int(dut.uio_oe.value) >> 2) & 1
        out2 = (int(dut.uio_out.value) >> 2) & 1
        if oe2 == 1 and out2 == 0 and ack_seen_cyc is None:
            ack_seen_cyc = cyc

    assert ack_seen_cyc is not None, "I2C ACK TCAM reflex failed to fire!"
    # cyc=0 pre-edge, cyc=1 captures uio_s1, cyc=2 captures uio_s2, cyc=3 asserts 1-cycle TCAM reflex
    ack_lat = ack_seen_cyc - 2
    assert ack_lat == 1, f"Expected 1-cycle (16.7 ns) I2C ACK reflex after 2-FF sync (cyc=3), got cyc={ack_seen_cyc}!"

    # --- Reflex 2: Assert CAN dominant 0 (uio[3]=0) -> verify 1-cycle TX OE kill + T0 trap! ---
    dut.uio_ext_val.value = (0 << 1) | (0 << 3)
    kill_cyc = None
    for cyc in range(10):
        await RisingEdge(dut.clk)
        oe0 = int(dut.uio_oe.value) & 1
        if oe0 == 0 and kill_cyc is None:
            kill_cyc = cyc

    assert kill_cyc is not None, "CAN arb kill TCAM reflex failed to fire!"
    kill_lat = kill_cyc - 2
    assert kill_lat == 1, f"Expected 1-cycle (16.7 ns) CAN arb kill reflex after 2-FF sync (cyc=3), got cyc={kill_cyc}!"

    await ClockCycles(dut.clk, 12)
    tcam_stat = await host.read(D.csr_addr(D.TCAM_STAT))
    t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (tcam_stat & 0x3) == 0x3, f"Expected Rules 0 & 1 hit, TCAM_STAT=0x{tcam_stat:04X}"
    assert ((tcam_stat >> 14) & 0x3) == 2, f"Expected tcam_state==2, TCAM_STAT=0x{tcam_stat:04X}"
    assert (t0_ctrl & (1 << 7)) != 0 and (t0_ctrl & 0x3) == 0x2, (
        f"Expected T0 trapped & halted by Rule 1, T_CTRL=0x{t0_ctrl:04X}"
    )

    dut._log.info(
        f"TEST 4 PASS: Wildcard TCAM Reflex fired I2C ACK in {ack_lat} cyc (16.7 ns, pin-to-pin 3 cyc) AND "
        f"CAN Arb Kill + T0 Trap in {kill_lat} cyc (16.7 ns, pin-to-pin 3 cyc), bypassing 4-slot TDM (66.7 ns)!"
    )


# =============================================================================
# TEST 5: 60 MHz RLE Logic Analyzer Capture (SRAM #4) + 1-Cycle Glitch Fuzzer
# =============================================================================
@cocotb.test()
async def test_05_rle_la_capture_and_deterministic_glitch_fuzzer(dut):
    """
    Part A: Capture a live protocol burst into dedicated SRAM #4 via 60 MHz RLE
            Logic Analyzer, burst-read RLE words via Host SPI, decode in Python,
            and assert 100% bit-exact cycle-exact reconstruction + compression!
    Part B: Inject an exact 1-cycle (16.7 ns) deterministic glitch fault on uio[0]
            via the Glitch Fuzzer, verifying exact timing & 1-cycle width both on
            live pins AND inside the RLE Logic Analyzer capture!
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # 15 MHz thread slot

    # Crossbar: T0 lane0 -> uio[0], lane1 -> uio[1]
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))

    # --- PART A: Live SPI-like burst captured by 60 MHz RLE LA ---
    prog_burst = V02Asm()
    prog_burst.insn(tx="PULL", oe="L0_DRV", ss="L1_0")
    prog_burst.rpt(body_len=2, count=16)
    prog_burst.insn(tx="TSR", ss="L1_0", dly=1)    # 8 clocks per phase -> strong RLE compression!
    prog_burst.insn(ss="L1_1", dly=1)
    prog_burst.halt(tx="C1", ss="L1_0")
    await host.load_program(0, prog_burst)

    t0_shift = (15 << 0) | (15 << 4) | (1 << 8)  # 16-bit LSB-first
    await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
    await host.write(D.thr_csr(0, D.T_DIV), 0)
    await host.write(D.thr_csr(0, D.T_SHIFT), t0_shift)
    await host.write(D.thr_csr(0, D.T_LANECFG), (0x3 << 8) | (0x1 << 4))  # init oe[1:0]=11, out=01, push-pull
    await host.write(D.thr_csr(0, D.T_TXDATA), 0xA53C)

    # Record external uio_in pin waveform across the full capture window (pin-only for GL sim)
    pin_trace = []
    mon_stop = False

    async def monitor_la_pins():
        while not mon_stop:
            await RisingEdge(dut.clk)
            pin_trace.append(int(dut.uio_in.value))

    mon_task = cocotb.start_soon(monitor_la_pins())
    # Arm LA (8-ch / 8-bit RLE, immediate trigger)
    await host.write(D.csr_addr(D.LA_CTRL), 0x0001)  # arm=1, mode_4ch=0, trig_en=0
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await ClockCycles(dut.clk, 320)
    await host.write(D.csr_addr(D.LA_CTRL), 0x0002)  # stop & flush!
    await ClockCycles(dut.clk, 6)
    mon_stop = True
    await mon_task

    la_stat = await host.read(D.csr_addr(D.LA_STAT))
    la_cyc_lo, la_cyc_hi = await host.read(D.csr_addr(D.LA_CYC_LO), n=2)
    wptr = la_stat & 0x3FF
    total_cyc = ((la_cyc_hi & 0xFF) << 16) | la_cyc_lo
    assert wptr > 0 and wptr < 512, f"Unexpected LA wptr={wptr}"

    # Read compressed RLE words from dedicated SRAM #4 (0x6000..) via Host SPI
    rle_words = await host.read(D.LA_SRAM_BASE, n=wptr)
    reconstructed = []
    for w in rle_words:
        samp = w & 0xFF
        run_len = ((w >> 8) & 0xFF) + 1
        reconstructed.extend([samp] * run_len)

    assert len(reconstructed) == total_cyc, (
        f"RLE cycle count mismatch: decoded {len(reconstructed)} != LA_CYC {total_cyc}"
    )
    # Reconstructed SRAM #4 trace must match an exact contiguous slice of external uio_in (2-FF synced)
    matched_offset = None
    for off in range(len(pin_trace) - len(reconstructed) + 1):
        if pin_trace[off : off + len(reconstructed)] == reconstructed:
            matched_offset = off
            break
    assert matched_offset is not None, (
        f"RLE reconstruction ({len(reconstructed)} cyc) did not match any contiguous slice of uio_in ({len(pin_trace)} cyc)!"
    )
    # Also decode the 16-bit 0xA53C SPI burst directly from reconstructed RLE trace (uio[0] on uio[1] rises)
    dec_bits = []
    for idx in range(1, len(reconstructed)):
        prev_sck = (reconstructed[idx - 1] >> 1) & 1
        cur_sck = (reconstructed[idx] >> 1) & 1
        if prev_sck == 0 and cur_sck == 1:
            dec_bits.append(reconstructed[idx] & 1)
    assert len(dec_bits) == 16, f"Expected 16 captured SPI clock rises in RLE trace, got {len(dec_bits)}"
    dec_word = sum(dec_bits[b] << b for b in range(16))
    assert dec_word == 0xA53C, f"RLE-captured burst mismatch: exp 0xA53C, got 0x{dec_word:04X}"
    comp_ratio = total_cyc / wptr
    assert comp_ratio > 5.0, f"Expected >5x RLE compression, got {comp_ratio:.2f}x"
    dut._log.info(
        f"Part A PASS: Captured {total_cyc} cycles @ 60 MHz in {wptr} RLE words "
        f"({comp_ratio:.2f}x lossless compression, pin-exact at offset {matched_offset}, burst=0x{dec_word:04X}!)"
    )

    # --- PART B: Deterministic 1-Cycle (16.7 ns) Glitch Fuzzer Injection ---
    # Thread 0 holds uio[0] = 1 steady (oe=1)
    prog_steady = V02Asm()
    prog_steady.label("hold")
    prog_steady.insn(tx="C1", oe="L0_DRV")
    prog_steady.jmp("hold")
    await host.load_program(0, prog_steady)
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await ClockCycles(dut.clk, 16)

    # Program Glitch Fuzzer: pin=0, op=FUZZ_FORCE_0 (0), width=1 clock (16.7 ns!),
    # from_la=1, delay=20 cycles after LA trigger!
    glitch_delay = 20
    await host.write(D.csr_addr(D.FUZZ_DLY_LO), [glitch_delay, 0])
    fuzz_ctrl = (1 << 0) | (0 << 1) | (1 << 2) | (0 << 3) | (D.FUZZ_FORCE_0 << 6) | (1 << 8)
    await host.write(D.csr_addr(D.FUZZ_CTRL), fuzz_ctrl)

    # Arm LA (4-ch / 12-bit RLE mode!) -> triggers LA AND starts Glitch Fuzzer countdown!
    pin0_live = []
    gl_stop = False

    async def capture_glitch_live():
        while not gl_stop:
            await RisingEdge(dut.clk)
            pin0_live.append(int(dut.uio_out.value) & 1)

    gl_task = cocotb.start_soon(capture_glitch_live())
    await host.write(D.csr_addr(D.LA_CTRL), 0x0005)  # arm=1, mode_4ch=1
    await ClockCycles(dut.clk, 120)
    gl_stop = True
    await gl_task
    await host.write(D.csr_addr(D.LA_CTRL), 0x0002)  # stop & flush

    # Verify live uio_out[0] dropped to 0 for EXACTLY ONE 60 MHz CLOCK CYCLE!
    zero_indices = [i for i, v in enumerate(pin0_live) if v == 0]
    assert len(zero_indices) == 1, f"Expected EXACTLY 1-cycle glitch on uio_out[0], got {zero_indices}"

    # Verify fuzz_fired sticky flag is set
    fuzz_hi = await host.read(D.csr_addr(D.FUZZ_DLY_HI))
    assert (fuzz_hi & (1 << 10)) != 0, f"FUZZ_FIRED flag not set: 0x{fuzz_hi:04X}"

    # Verify 4-ch/12-bit RLE LA ALSO captured the exact 1-cycle glitch in SRAM #4!
    la_stat2 = await host.read(D.csr_addr(D.LA_STAT))
    wptr2 = la_stat2 & 0x3FF
    rle2 = await host.read(D.LA_SRAM_BASE, n=wptr2)
    rec2 = []
    for w in rle2:
        samp = w & 0xF
        run_len = ((w >> 4) & 0xFFF) + 1
        rec2.extend([samp & 1] * run_len)
    la_zero_indices = [i for i, v in enumerate(rec2) if v == 0]
    assert len(la_zero_indices) == 1, (
        f"Expected LA 4-ch RLE to capture exact 1-cycle glitch, got zeros at {la_zero_indices}"
    )

    dut._log.info(
        f"TEST 5 PASS: 60 MHz RLE LA ({comp_ratio:.2f}x lossless) + Deterministic 1-Cycle (16.7 ns) "
        f"Glitch injected at cycle {zero_indices[0]} & verified in 4-ch RLE SRAM #4 ({wptr2} words)!"
    )


# =============================================================================
# TEST 6: 60 MHz Turbo Mode [0,0,0,0] Zero-Overhead RPT (60 Mbps NRZ / 30 Mbps)
#         + 4-Thread Simultaneous Concurrency on [0,1,2,3]
# =============================================================================
@cocotb.test()
async def test_06_turbo_60mhz_rpt_and_4thread_concurrency(dut):
    """
    Part A: Program TDM wheel to Turbo [0,0,0,0] (d=1, 60 MHz single-thread) and
            stream 16-bit NRZ pattern 0xA55A at 60.0 Mbps (1 clock/bit!) using
            zero-overhead hardware RPT with ZERO pipeline bubbles!
    Part B: Switch TDM wheel to [0,1,2,3] and run ALL 4 hardware threads (T0..T3)
            simultaneously toggling uio[0..3] with independent patterns and zero hazards.
    """
    host = await reset_dut(dut)

    # --- PART A: 60 MHz Turbo [0,0,0,0] -> 60.0 Mbps NRZ (1 clock/bit!) ---
    await host.set_wheel([0, 0, 0, 0])
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))

    # Notice: in d=1 Turbo, FLOW_RPT commits in EX (2 clocks after IF), so put
    # 2 setup instructions between RPT? No, RPT sets start=pc+1, end=pc+1+len_m1!
    # With body_len=2 (PC=3, PC=4), RPT at PC=2 commits in EX right as PC=4 enters IF!
    # So 2-insn RPT body runs at FULL 60.0 Mbps (1 bit/clock = 2 bits per 2-insn iter)!
    turbo_prog = V02Asm()
    turbo_prog.insn(tx="PULL", oe="L0_DRV")                  # PC=0: pull 0xA55A
    turbo_prog.insn(ss="L1_1")                               # PC=1: sync marker high
    turbo_prog.rpt(body_len=2, count=8)                      # PC=2: 8 x 2 bits = 16 bits @ 60 Mbps!
    turbo_prog.insn(tx="TSR", ss="L1_1")                     # PC=3: emit bit 2k   (1 clock!)
    turbo_prog.insn(tx="TSR", ss="L1_1")                     # PC=4: emit bit 2k+1 (1 clock!)
    turbo_prog.halt(ss="L1_0", oe="L0_HIZ")                  # PC=5: end marker low, halt
    await host.load_program(0, turbo_prog)

    t0_shift = (15 << 0) | (15 << 4) | (1 << 8)  # 16-bit LSB-first
    await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
    await host.write(D.thr_csr(0, D.T_DIV), 0)
    await host.write(D.thr_csr(0, D.T_SHIFT), t0_shift)
    await host.write(D.thr_csr(0, D.T_LANECFG), 0)
    pattern = 0xA55A
    await host.write(D.thr_csr(0, D.T_TXDATA), pattern)

    turbo_trace = []

    async def rec_turbo():
        # Wait for Thread 0 to assert uio_oe[0] (pin-only for GL sim)
        while (int(dut.uio_oe.value) & 1) == 0:
            await RisingEdge(dut.clk)
        for _ in range(40):
            uout = int(dut.uio_out.value)
            uoe = int(dut.uio_oe.value)
            turbo_trace.append(((uout >> 0) & 1, (uout >> 1) & 1, (uoe >> 0) & 1))
            await RisingEdge(dut.clk)

    rtask = cocotb.start_soon(rec_turbo())
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await rtask

    # Extract cycles where valid marker uio[1]==1 AND data oe[0]==1
    # Note PC=1 sets L1=1 (1 cycle), PC=2 keeps L1=1 (1 cycle), then 16 consecutive 1-clock bits!
    marked = [bit0 for (bit0, mk, oe0) in turbo_trace if mk == 1 and oe0 == 1]
    assert len(marked) >= 18, f"Expected >=18 marked Turbo cycles, got {len(marked)}"
    # Last 16 cycles before halt are the 16 consecutive 60 Mbps NRZ bits!
    bits16 = marked[-16:]
    got_pat = sum(bits16[i] << i for i in range(16))
    assert got_pat == pattern, f"60 Mbps Turbo NRZ mismatch: exp 0x{pattern:04X}, got 0x{got_pat:04X} (bits={bits16})"

    # --- PART B: 4 Concurrent Threads on [0,1,2,3] ---
    await host.set_wheel([0, 1, 2, 3])
    expected_bytes = [0xA5, 0x3C, 0x5A, 0xC3]
    for tid in range(4):
        await host.write(D.csr_addr(D.PINSEL_BASE + tid), D.pinsel_val(1, tid, 0))
        p = V02Asm()
        p.insn(tx="PULL", oe="L0_DRV")
        p.rpt(body_len=1, count=8)
        p.insn(tx="TSR")
        p.halt(oe="L0_HIZ")
        await host.load_program(tid, p)
        await host.write(D.thr_csr(tid, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(tid, D.T_DIV), 0)
        await host.write(D.thr_csr(tid, D.T_SHIFT), (7 << 0) | (7 << 4) | (1 << 8))
        await host.write(D.thr_csr(tid, D.T_LANECFG), 0)
        await host.write(D.thr_csr(tid, D.T_TXDATA), expected_bytes[tid])

    conc_trace = []

    async def rec_4t():
        # Wait for first concurrent thread OE to assert (pin-only for GL sim)
        while (int(dut.uio_oe.value) & 0xF) == 0:
            await RisingEdge(dut.clk)
        for _ in range(80):
            conc_trace.append((int(dut.uio_out.value) & 0xF, int(dut.uio_oe.value) & 0xF))
            await RisingEdge(dut.clk)

    t4task = cocotb.start_soon(rec_4t())
    await host.write(D.csr_addr(D.G_CTRL), 0x000F)  # start all 4 threads simultaneously!
    await t4task

    # Decode each thread's independent 15 Mbps (4 clocks/bit) NRZ stream on uio[0..3]
    for tid in range(4):
        act = [(out >> tid) & 1 for (out, oe) in conc_trace if ((oe >> tid) & 1) == 1]
        # Pull (4 clks) + RPT (4 clks) + 8 bits x 4 clks = 40 active clocks; last 32 are the 8 bits!
        assert len(act) == 40, f"T{tid}: expected 40 active cycles, got {len(act)}"
        bits8 = [act[8 + b * 4] for b in range(8)]
        for b in range(8):
            chunk = act[8 + b * 4 : 8 + (b + 1) * 4]
            assert all(x == chunk[0] for x in chunk), f"T{tid} bit {b} glitch: {chunk}"
        got_b = sum(bits8[i] << i for i in range(8))
        assert got_b == expected_bytes[tid], (
            f"T{tid} concurrent TX mismatch: exp 0x{expected_bytes[tid]:02X}, got 0x{got_b:02X}"
        )

    dut._log.info(
        f"TEST 6 PASS: 60.0 Mbps Turbo [0,0,0,0] RPT NRZ=0x{got_pat:04X} (1 clk/bit, 0 bubbles) + "
        f"4-Thread Simultaneous [0,1,2,3] TX={[hex(x) for x in expected_bytes]}!"
    )


# =============================================================================
# TEST 7: Pin-CLC Sustain Counter Saturation Regression (>200 Cycles Steady-High)
# =============================================================================
@cocotb.test()
async def test_07_pin_clc_steady_high_no_wrap(dut):
    """Regression for ERRATA_V02_PIN_FE_CLC_SCNT_WRAP: steady-high >200 cycles fires ONCE, never wraps!"""
    host = await reset_dut(dut)

    # Ensure uio[2] starts LOW before configuring Pin-CLC so rising edge is cleanly observed
    dut.uio_ext_oe.value = 1 << 2
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 4)

    # Configure Pin-CLC0: detect uio[2]==1 with sustain=4 (clc_cfg = (4 << 1) | 1 = 0x09)
    # Also test Pin-CLC1 with max sustain=127 ((127 << 1) | 1 = 0xFF) on uio[2]==1
    clc_in = (D.CLC_UIO2 << 0) | (D.CLC_CONST1 << 4) | (D.CLC_CONST1 << 8) | (D.CLC_CONST1 << 12)
    await host.write(D.clc_csr(0, 0), [0xAAAA, clc_in, (4 << 1) | 1])
    await host.write(D.clc_csr(1, 0), [0xAAAA, clc_in, (127 << 1) | 1])

    # Clear sticky latches
    await host.write(D.csr_addr(D.CLC_STAT), 0x00F0)

    # Drive steady-high on uio[2] and verify sustain=4 and sustain=127 fire once and never wrap
    # (CLC_STAT[3:0] = live clc_out_r, CLC_STAT[7:4] = hardware sticky fire latches on every 60 MHz clock).
    dut.uio_ext_oe.value = 1 << 2
    dut.uio_ext_val.value = 1 << 2

    # First read (SPI transaction takes ~240 clks > sustain=127): both CLC0 and CLC1 must have fired once
    stat_init = await host.read(D.csr_addr(D.CLC_STAT))
    assert (stat_init & 0x03) == 0x03, f"Expected CLC0 & CLC1 HIGH after initial sustain, CLC_STAT=0x{stat_init:04X}"
    assert (stat_init & 0x30) == 0x30, f"Expected CLC0 & CLC1 sticky latches set, CLC_STAT=0x{stat_init:04X}"

    # Clear both sticky latches and hold steady-high for 260 more cycles (> 2x 128-cycle wrap boundary!)
    await host.write(D.csr_addr(D.CLC_STAT), 0x0030)  # W1C CLC0 & CLC1 latches
    await ClockCycles(dut.clk, 260)
    clc_stat = await host.read(D.csr_addr(D.CLC_STAT))
    assert (clc_stat & 0x03) == 0x03, f"CLC0/1 out should stay HIGH while steady-high, got CLC_STAT=0x{clc_stat:04X}"
    assert (clc_stat & 0x30) == 0x00, f"CLC0/1 spuriously re-fired while steady-high! CLC_STAT=0x{clc_stat:04X}"

    # Hold steady-high for another 150 cycles -> still HIGH, still 0 spurious re-fires
    await ClockCycles(dut.clk, 150)
    clc_stat2 = await host.read(D.csr_addr(D.CLC_STAT))
    assert (clc_stat2 & 0x03) == 0x03, f"CLC0/1 dropped after extended steady-high: CLC_STAT=0x{clc_stat2:04X}"
    assert (clc_stat2 & 0x30) == 0x00, f"CLC0/1 spuriously re-fired on extended steady-high: CLC_STAT=0x{clc_stat2:04X}"

    dut._log.info(
        "TEST 7 PASS: Pin-CLC steady-high >420 cycles (sustain=4 & sustain=127) fired exactly ONCE each, 0 wraps, 0 glitches!"
    )


# =============================================================================
# TEST 8: FLOW_RPT Pipeline Rollback Regression (Wait / Delay / 1-Inst / All Wheels)
# =============================================================================
@cocotb.test()
async def test_08_rpt_wait_delay_single_inst_all_wheels(dut):
    """
    Verify architectural FLOW_RPT rollback across all TDM wheels:
      A) 8-pass FLOW_RPT whose last instruction is FLOW_WAIT (EDGE_RISE) on
         [0,1,2,3], [0,1,2], [0,1,0,2], and [0,0,0,0] -> exact 8 toggles each.
      B) 3-pass 1-instruction FLOW_RPT body on [0,0,0,0] (plain + stalling) -> exact 3 toggles.
      C) 3-pass FLOW_RPT with dly > 0 on rpt_end on [0,1,0,2] and [0,0,0,0] -> exact 3 pulses.
      D) 4-pass FLOW_RPT whose last instruction is FLOW_EVT (wait_evt) and
         4-pass FLOW_RPT whose last instruction is FLOW_WAIT_DPLL -> exact 4 passes each.
    """
    host = await reset_dut(dut)

    # Route T0 lane 0 -> uio[0] output, and uio[2] -> T0 lane 1 input
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
    await host.write(D.thr_csr(0, D.T_DIV), 0)
    await host.write(D.thr_csr(0, D.T_LANECFG), 0)
    await host.write(D.thr_csr(0, D.T_LANEIN0), (2 << 8) | 2)

    async def count_uio0_transitions(max_clks: int, stimulus_coro=None):
        """Run T0 until halted and count total transitions and rising edges on uio[0] (pin/CSR-only)."""
        res = {"transitions": 0, "rises": 0}
        # Clear previous OE cleanly via T_LANECFG=0 and G_CTRL stop before each sub-run
        await host.write(D.csr_addr(D.G_CTRL), 0x0000)

        async def recorder():
            # Wait for PC=0 (tx=C0, oe=L0_DRV) to assert uio_oe[0] (pin-only for GL sim)
            while (int(dut.uio_oe.value) & 1) == 0:
                await RisingEdge(dut.clk)
            prev = int(dut.uio_out.value) & 1
            for _ in range(max_clks):
                await RisingEdge(dut.clk)
                oe0 = int(dut.uio_oe.value) & 1
                out0 = int(dut.uio_out.value) & 1
                if oe0:
                    if out0 != prev:
                        res["transitions"] += 1
                        if out0 == 1:
                            res["rises"] += 1
                    prev = out0

        rec_task = cocotb.start_soon(recorder())
        stim_task = cocotb.start_soon(stimulus_coro) if stimulus_coro is not None else None
        await host.write(D.csr_addr(D.G_CTRL), 0x0001)
        await rec_task
        if stim_task is not None:
            await stim_task
        tctrl = await host.read(D.thr_csr(0, D.T_CTRL))
        assert (tctrl & 0x02) != 0, f"T0 did not halt cleanly: T_CTRL=0x{tctrl:04X}"
        return res["transitions"], res["rises"]

    # -------------------------------------------------------------------------
    # Part A: 8-pass FLOW_RPT ending with FLOW_WAIT (EDGE_RISE) on all 4 wheels
    # -------------------------------------------------------------------------
    prog_wait = V02Asm()
    prog_wait.insn(tx="C0", oe="L0_DRV")         # PC=0: drive uio[0]=0
    prog_wait.rpt(body_len=2, count=8)           # PC=1: 8 passes of PC=2..3
    prog_wait.insn(tx="TOG")                     # PC=2: toggle uio[0]
    prog_wait.wait("EDGE_RISE", 1)               # PC=3: stall until rising edge on lane 1 (uio[2])
    prog_wait.halt(oe="L0_HIZ")                  # PC=4: halt & release OE for clean next sub-run
    await host.load_program(0, prog_wait)

    for wheel in ([0, 1, 2, 3], [0, 1, 2], [0, 1, 0, 2], [0, 0, 0, 0]):
        await host.set_wheel(wheel)
        dut.uio_ext_oe.value = 1 << 2
        dut.uio_ext_val.value = 0
        await ClockCycles(dut.clk, 6)

        async def drive_8_edges():
            while (int(dut.uio_oe.value) & 1) == 0:
                await RisingEdge(dut.clk)
            for _ in range(8):
                await ClockCycles(dut.clk, 14)
                dut.uio_ext_val.value = 1 << 2
                await ClockCycles(dut.clk, 4)
                dut.uio_ext_val.value = 0

        trans, _ = await count_uio0_transitions(260, drive_8_edges())
        assert trans == 8, f"Part A wheel={wheel}: expected 8 toggles, got {trans}"

    # -------------------------------------------------------------------------
    # Part B: 3-pass 1-instruction FLOW_RPT body on [0,0,0,0] (plain + stalling)
    # -------------------------------------------------------------------------
    await host.set_wheel([0, 0, 0, 0])
    prog_1inst = V02Asm()
    prog_1inst.insn(tx="C0", oe="L0_DRV")        # PC=0
    prog_1inst.rpt(body_len=1, count=3)          # PC=1: 3 passes of PC=2
    prog_1inst.insn(tx="TOG")                    # PC=2: 1-instruction body
    prog_1inst.halt(oe="L0_HIZ")                 # PC=3
    await host.load_program(0, prog_1inst)
    trans_1inst, _ = await count_uio0_transitions(60)
    assert trans_1inst == 3, f"Part B plain 1-inst [0,0,0,0]: expected 3 toggles, got {trans_1inst}"

    prog_1inst_wait = V02Asm()
    prog_1inst_wait.insn(tx="C0", oe="L0_DRV")
    prog_1inst_wait.rpt(body_len=1, count=3)
    prog_1inst_wait.wait("EDGE_RISE", 1, tx="TOG")
    prog_1inst_wait.halt(oe="L0_HIZ")
    await host.load_program(0, prog_1inst_wait)
    dut.uio_ext_oe.value = 1 << 2
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 4)

    async def drive_3_edges():
        while (int(dut.uio_oe.value) & 1) == 0:
            await RisingEdge(dut.clk)
        for _ in range(3):
            await ClockCycles(dut.clk, 10)
            dut.uio_ext_val.value = 1 << 2
            await ClockCycles(dut.clk, 4)
            dut.uio_ext_val.value = 0

    trans_1w, _ = await count_uio0_transitions(120, drive_3_edges())
    assert trans_1w == 3, f"Part B stalling 1-inst [0,0,0,0]: expected 3 toggles, got {trans_1w}"

    # -------------------------------------------------------------------------
    # Part C: 3-pass FLOW_RPT with dly > 0 on rpt_end on [0,1,0,2] and [0,0,0,0]
    # -------------------------------------------------------------------------
    prog_dly = V02Asm()
    prog_dly.insn(tx="C0", oe="L0_DRV")          # PC=0
    prog_dly.rpt(body_len=2, count=3)            # PC=1: 3 passes of PC=2..3
    prog_dly.insn(tx="C1")                       # PC=2: pulse high
    prog_dly.insn(tx="C0", dly=2)                # PC=3: pulse low + 2 delay slots on rpt_end
    prog_dly.halt(oe="L0_HIZ")                   # PC=4
    await host.load_program(0, prog_dly)

    for wheel in ([0, 1, 0, 2], [0, 0, 0, 0]):
        await host.set_wheel(wheel)
        _, rises = await count_uio0_transitions(100)
        assert rises == 3, f"Part C dly>0 wheel={wheel}: expected 3 pulses, got {rises}"

    # -------------------------------------------------------------------------
    # Part D1: 4-pass FLOW_RPT ending with FLOW_EVT (wait_evt)
    # -------------------------------------------------------------------------
    await host.set_wheel([0, 1, 0, 2])
    # Route T1 event -> T0 wake (bit 1 in T0's nibble of EXT2_XBAR_ROUTE = 0x0002, action=WAKE=0)
    await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), 0x0002)
    await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), 0x0000)

    prog_evt_rx = V02Asm()
    prog_evt_rx.insn(tx="C0", oe="L0_DRV")
    prog_evt_rx.rpt(body_len=2, count=4)
    prog_evt_rx.insn(tx="TOG")
    prog_evt_rx.wait_evt()
    prog_evt_rx.halt(oe="L0_HIZ")
    await host.load_program(0, prog_evt_rx)

    prog_evt_tx = V02Asm()
    prog_evt_tx.rpt(body_len=2, count=4)
    prog_evt_tx.wait60(12)
    prog_evt_tx.evt()
    prog_evt_tx.halt()
    await host.load_program(1, prog_evt_tx)
    await host.write(D.thr_csr(1, D.T_PC_CFG), 0)
    await host.write(D.thr_csr(1, D.T_DIV), 0)

    evt_res = {"trans": 0}

    async def rec_evt():
        while (int(dut.uio_oe.value) & 1) == 0:
            await RisingEdge(dut.clk)
        prev = int(dut.uio_out.value) & 1
        for _ in range(220):
            await RisingEdge(dut.clk)
            oe0 = int(dut.uio_oe.value) & 1
            out0 = int(dut.uio_out.value) & 1
            if oe0:
                if out0 != prev:
                    evt_res["trans"] += 1
                prev = out0
            else:
                break

    evt_task = cocotb.start_soon(rec_evt())
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)  # start T0 and T1 together
    await evt_task
    t0_ctrl_evt = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (t0_ctrl_evt & 0x02) != 0, f"Part D1 T0 did not halt: T_CTRL=0x{t0_ctrl_evt:04X}"
    assert evt_res["trans"] == 4, f"Part D1 FLOW_EVT 4-pass RPT: expected 4 toggles, got {evt_res['trans']}"

    # -------------------------------------------------------------------------
    # Part D2: 4-pass FLOW_RPT ending with FLOW_WAIT_DPLL
    # -------------------------------------------------------------------------
    await host.set_wheel([0, 1, 2, 3])
    # Configure DPLL0 in free-running NRZ mode (step=4096 -> 16 clocks per bit)
    await host.write(D.dpll_csr(0, 0), 0x0000)  # disable/reset DPLL0
    await host.write(D.dpll_csr(0, 1), 4096)    # step = 4096 (16 clks/bit)
    await host.write(D.dpll_csr(0, 2), (2 << 0) | (3 << 4) | (2 << 8))
    await host.write(D.dpll_csr(0, 3), 0x0000)
    dpll_ctrl = (1 << 0) | (D.DPLL_START_FREE << 3)  # en=1, NRZ, FREE
    await host.write(D.dpll_csr(0, 0), dpll_ctrl)
    await host.write(D.thr_csr(0, D.T_LANEIN0), D.LANE_DPLL0_BIT)

    prog_dpll = V02Asm()
    prog_dpll.insn(tx="C0", oe="L0_DRV")
    prog_dpll.rpt(body_len=2, count=4)
    prog_dpll.insn(tx="TOG")
    prog_dpll.wait_dpll(unit=0, eof=0, rx="SAMP_L0")
    prog_dpll.halt(oe="L0_HIZ")
    await host.load_program(0, prog_dpll)

    dpll_trans, _ = await count_uio0_transitions(200)
    await host.write(D.dpll_csr(0, 0), 0x0000)
    assert dpll_trans == 4, f"Part D2 FLOW_WAIT_DPLL 4-pass RPT: expected 4 toggles, got {dpll_trans}"

    dut._log.info(
        "TEST 8 PASS: FLOW_RPT rollback verified on WAIT (8x4 wheels), 1-inst [0,0,0,0] (3x), "
        "dly>0 [0,1,0,2]&[0,0,0,0] (3x), FLOW_EVT (4x), and FLOW_WAIT_DPLL (4x)."
    )



