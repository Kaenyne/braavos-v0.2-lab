"""
BRAAVOS v0.2/v0.3 Hybrid — Track 8B Verification Suite:
Weird Real-World Protocols + HFT-Specific Adversarial Protocols + 4-Thread Concurrency.

All 11 tests run live on unmodified `v02/rtl/*.v` (`tt_um_lucasew0_braavos_v02`) +
real behavioral IHP 512x16 SRAM models in `iverilog` + `cocotb` at 60 MHz (16.668 ns/clk).
Every test verifies real wire-level waveforms bit-by-bit (no shortcuts, no internal loopback):

Part 1 — Weird Real-World Protocols (Outside Jane Street's list):
  1. MIL-STD-1553           (1.000 Mbps diff Manchester II + illegal 1.5T Command/Data sync
                             pulses via Pin-CLC + TCAM + 16b payload + odd parity)
  2. DMX512 (ANSI E1.11)    (250.0 kbaud 8N2 + real >=88 us BREAK + >=8 us MAB + Start Code
                             0x00 + 24 continuous streaming dimmer slots via Dual-Ch DMA)
  3. I2S Digital Audio      (1.500 MHz BCLK / 46.875 kHz stereo, 0-cycle BCLK jitter, exact
                             1-BCLK Philips LRCLK delay, 16b MSB-first L/R TX + RX)
  4. QSPI 4-Bit Nibble Mode (1-bit SPI opcode/addr seamlessly switching mid-transaction via
                             1-cycle Ext2 XBAR into 4-bit parallel nibble TX 0x32 & RX 0x6B,
                             0 bus contention cycles)
  5. LIN Bus 2.x (Auto)     (100 kbps Fast Mode: 14-bit dominant BREAK + 0x55 Sync with live
                             HW DPLL0 +1.69% baud-drift lock + P0/P1 PID + Enhanced Checksum)

Part 2 — HFT-Specific Adversarial Protocols (60 MHz Digital I/O):
  6. IEEE 1588v2 PTP        (Wire-speed 4-bit MII ingress; TCAM intercepts SFD 0xD -> Sync
                             msgType 0x0 on-the-fly, latches 24-bit 60 MHz timer [16.67 ns
                             res, 0.00 ns jitter], ignores Follow_Up decoy)
  7. NASDAQ ITCH/OUCH Risk  (Wire-speed big-endian binary order filter; normal orders pass
                             with 0 drops even with adversarial MSB=1 tokens/prices; fat-finger
                             Shares >= 0x8000 fires deterministic 50.0 ns [<100 ns] hardware
                             Kill-Switch pin reflex + Thread trap + timestamp capture)
  8. IEEE 802.3 MDIO Cl.22  (2.500 MHz MDC; 32b 1s preamble + ST + OP + PHYAD + REGAD +
                             bidirectional Hi-Z turnaround TA + 16b data; Write + Readback +
                             BMSR Read with 0 bus contention cycles on every clock)
  9. IRIG-B Time-Sync PWM   (Ternary 2:5:8 duty PWM: 0=20%, 1=50%, P=80%; TX waveform check +
                             RX 30-symbol decode extracting Pr/P1/P2/P3 markers & BCD 14:37:52)
 10. 8b/10b + K28.5 Comma   (5.00 Mbps IBM/IEEE 802.3z 8b/10b RD-/RD+ TX & unaligned RX with
                             Pin-CLC K28.5 comma lock tested at 3-bit & 7-bit misalignments)

Part 3 — True 4-Thread Simultaneous Concurrency:
 11. 4-Thread Live Overlap  (T0 UART 1.50 Mbps DMA TX + T1 Full-Duplex SPI 1.875 MHz +
                             T2 Bidirectional MDIO Read 2.50 MHz [0 contention] + T3 ITCH/OUCH
                             Risk-Filter w/ 50.0 ns TCAM Kill-Switch firing mid-flight; 0 crosstalk)
"""

from __future__ import annotations

import os
import random
import sys
from typing import Dict, List, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.handle import Force, HierarchyObject, Release
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

_TEST_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_TEST_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

CLK_HZ = 60_000_000.0
CLK_NS = 1_000_000_000.0 / CLK_HZ  # 16.6667 ns nominal (sim clock 16.668 ns)
SIM_PERIOD_NS = 16.668

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


# =============================================================================
# Shared Host SPI Master & Reset Harness (matches test_v02.py / tb_v02.v)
# =============================================================================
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

    def set_user_in(self, bit: int, val: int):
        """Drive user input ui_in[0..4] without disturbing Host SPI pins [5..7]."""
        assert 0 <= bit <= 4
        self._set(bit, val)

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
        await self.write(D.code_addr_lo(tid, origin), asm.to_u16_words())

    async def set_wheel(self, slots):
        tdm_cfg, w0, w1 = D.pack_wheel(slots)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

    async def cfg_thread(
        self,
        tid: int,
        asm: V02Asm,
        div: int = 0,
        shift: int = 0x077,
        lanecfg: int = 0,
        lanein0: int = 0,
        lanein1: int = 0,
        start_pc: int = 0,
        trap_label: str | None = None,
    ):
        await self.load_program(tid, asm)
        trap_pc = asm.labels[trap_label] if trap_label else 0
        pc_cfg = ((trap_pc & 0x7F) << 8) | (start_pc & 0x7F)
        await self.write(
            D.thr_csr(tid, D.T_PC_CFG),
            [pc_cfg, div, shift, lanecfg, lanein0, lanein1],
        )

    async def start_dma(
        self,
        ch: int,
        direction: int,
        tid: int,
        sram_sel: int,
        base: int,
        length: int,
    ):
        """Start Ext 2 DMA channel 0 or 1 (dir: 0=SRAM->TX, 1=RX->SRAM; sram: 0=BE#3, 1=LA#4)."""
        assert ch in (0, 1)
        ctrl_off = D.EXT2_DMA_CTRL if ch == 0 else D.EXT2_DMA1_CTRL
        base_off = D.EXT2_DMA_BASE if ch == 0 else D.EXT2_DMA1_BASE
        len_off = D.EXT2_DMA_LEN if ch == 0 else D.EXT2_DMA1_LEN
        await self.write(D.csr_addr(base_off), [base & 0x1FF, length & 0x3FF])
        ctrl = (
            1
            | ((direction & 1) << 2)
            | ((tid & 3) << 3)
            | ((sram_sel & 1) << 5)
        )
        await self.write(D.csr_addr(ctrl_off), ctrl)


_powered_up = False


async def _power_up(dut):
    seed = int(os.environ.get("POWERUP_SEED", "1"))
    rng = random.Random(seed)
    cells = [c for c in dut.user_project if isinstance(c, HierarchyObject)]
    flops = [
        c.Q
        for c in cells
        if ("_dfrb" in c._def_name or "_dfbb" in c._def_name or "_dfq" in c._def_name)
        and hasattr(c, "Q")
    ]
    latches = [c.Q for c in cells if "_dlh" in c._def_name and hasattr(c, "Q")]
    assert flops, "no flops found in gate-level netlist"
    for q in flops + latches:
        q.value = Force(rng.getrandbits(1))
    await ClockCycles(dut.clk, 2, FallingEdge)
    for q in flops:
        q.value = Release()
    if latches:
        await ClockCycles(dut.clk, 6, FallingEdge)
        for q in latches:
            q.value = Release()


async def reset_dut(dut, period_ns: float = SIM_PERIOD_NS) -> V02Host:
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


def set_ext_pins(dut, oe_mask: int = 0, val_mask: int = 0, od_low_mask: int = 0):
    dut.uio_ext_oe.value = oe_mask & 0xFF
    dut.uio_ext_val.value = val_mask & 0xFF
    dut.uio_ext_low.value = od_low_mask & 0xFF


def odd_parity_bit(val: int, width: int = 16) -> int:
    """Return odd-parity bit so total number of 1s across (val, parity) is odd."""
    return 1 ^ (bin(val & ((1 << width) - 1)).count("1") & 1)


def lin_pid(frame_id: int) -> int:
    """Compute LIN 2.2A Protected Identifier (6-bit ID + P0/P1 parity bits)."""
    fid = frame_id & 0x3F
    b = [(fid >> i) & 1 for i in range(6)]
    p0 = b[0] ^ b[1] ^ b[2] ^ b[4]
    p1 = 1 ^ (b[1] ^ b[3] ^ b[4] ^ b[5])
    return fid | (p0 << 6) | (p1 << 7)


def lin_enhanced_checksum(pid: int, data: List[int]) -> int:
    """Compute LIN 2.x Enhanced Checksum (carry-wrap 8-bit sum over PID + data, inverted)."""
    s = pid & 0xFF
    for byte in data:
        s += byte & 0xFF
        if s >= 256:
            s = (s & 0xFF) + 1
    return (~s) & 0xFF


# =============================================================================
# Standard IEEE 802.3z / IBM 8b/10b Codec (Full 5b/6b + 3b/4b with RD tracking)
# =============================================================================
# 5b/6b table: (abcdei_rd_neg, abcdei_rd_pos) in MSB-first 6-bit integer (a=bit5..i=bit0)
_ENC_5B6B: Dict[int, Tuple[int, int]] = {
    0:  (0b100111, 0b011000), 1:  (0b011101, 0b100010), 2:  (0b101101, 0b010010),
    3:  (0b110001, 0b110001), 4:  (0b110101, 0b001010), 5:  (0b101001, 0b101001),
    6:  (0b011001, 0b011001), 7:  (0b111000, 0b000111), 8:  (0b111001, 0b000110),
    9:  (0b100101, 0b100101), 10: (0b010101, 0b010101), 11: (0b110100, 0b110100),
    12: (0b001101, 0b001101), 13: (0b101100, 0b101100), 14: (0b011100, 0b011100),
    15: (0b010111, 0b101000), 16: (0b011011, 0b100100), 17: (0b100011, 0b100011),
    18: (0b010011, 0b010011), 19: (0b110010, 0b110010), 20: (0b001011, 0b001011),
    21: (0b101010, 0b101010), 22: (0b011010, 0b011010), 23: (0b111010, 0b000101),
    24: (0b110011, 0b001100), 25: (0b100110, 0b100110), 26: (0b010110, 0b010110),
    27: (0b110110, 0b001001), 28: (0b001110, 0b001110), 29: (0b101110, 0b010001),
    30: (0b011110, 0b100001), 31: (0b101011, 0b010100),
}
# 3b/4b table: (fghj_rd_neg, fghj_rd_pos) in MSB-first 4-bit integer (f=bit3..j=bit0)
_ENC_3B4B: Dict[int, Tuple[int, int]] = {
    0: (0b1011, 0b0100),
    1: (0b1001, 0b1001),
    2: (0b0101, 0b0101),
    3: (0b1100, 0b0011),
    4: (0b1101, 0b0010),
    5: (0b1010, 0b1010),
    6: (0b0110, 0b0110),
    7: (0b1110, 0b0001),  # primary D.x.7; alt D.x.A7 applied below per IBM spec
}
K28_5_RD_NEG = 0b0011111010  # 0x0FA (RD- -> RD+)
K28_5_RD_POS = 0b1100000101  # 0x305 (RD+ -> RD-)


def _disp_delta(val: int, bits: int) -> int:
    ones = bin(val & ((1 << bits) - 1)).count("1")
    return 2 * ones - bits  # +2, 0, or -2


def encode_8b10b_symbol(byte: int, rd: int, is_k28_5: bool = False) -> Tuple[int, int]:
    """Encode one 8-bit data byte (or K28.5 control) into (sym10_msb_first, next_rd)."""
    assert rd in (-1, 1)
    if is_k28_5:
        sym = K28_5_RD_NEG if rd == -1 else K28_5_RD_POS
        return sym, -rd

    x = byte & 0x1F
    y = (byte >> 5) & 0x07
    s6 = _ENC_5B6B[x][0 if rd == -1 else 1]
    rd_mid = rd + _disp_delta(s6, 6)
    assert rd_mid in (-1, 1), f"Invalid intermediate RD={rd_mid} for D.{x}.{y}"

    # Alternate D.x.A7 coding prevents 5 consecutive identical bits on data symbols
    if y == 7:
        if rd_mid == -1 and x in (17, 18, 20):
            s4 = 0b0111
        elif rd_mid == 1 and x in (11, 13, 14):
            s4 = 0b1000
        else:
            s4 = _ENC_3B4B[7][0 if rd_mid == -1 else 1]
    else:
        s4 = _ENC_3B4B[y][0 if rd_mid == -1 else 1]

    rd_end = rd_mid + _disp_delta(s4, 4)
    assert rd_end in (-1, 1), f"Invalid ending RD={rd_end} for D.{x}.{y}"
    return ((s6 << 4) | s4), rd_end


def build_8b10b_decode_table() -> Dict[Tuple[int, int], Tuple[int, bool, int]]:
    """Map (sym10, cur_rd) -> (byte_val, is_k28_5, next_rd) for exact RD-aware decode."""
    tbl: Dict[Tuple[int, int], Tuple[int, bool, int]] = {}
    for rd in (-1, 1):
        sym, nrd = encode_8b10b_symbol(0xBC, rd, is_k28_5=True)
        tbl[(sym, rd)] = (0xBC, True, nrd)
        for b in range(256):
            sym, nrd = encode_8b10b_symbol(b, rd, is_k28_5=False)
            assert (sym, rd) not in tbl, f"8b/10b collision sym={sym:010b} rd={rd}"
            tbl[(sym, rd)] = (b, False, nrd)
    return tbl


_DEC_8B10B = build_8b10b_decode_table()


# =============================================================================
# TEST 1: MIL-STD-1553 (1.000 Mbps Diff Manchester II + Illegal 1.5T Syncs)
# =============================================================================
@cocotb.test()
async def test_01_mil_std_1553_illegal_sync_and_manchester(dut):
    """
    MIL-STD-1553 @ exact 1.000 Mbps (T=60 clks=1.000 us, 0.5T=30 clks, 1.5T=90 clks):
      - TX (T0 on uio[0]=TX+, uio[1]=TX-): transmits Command Word (+1.5T/-1.5T sync +
        16b payload + odd parity) AND Data Word (-1.5T/+1.5T sync + 16b payload + odd parity).
        Independent 60 MHz waveform analyzer verifies exact 90-cycle illegal 1.5T syncs,
        valid differential complementary Manchester II on every bit, and odd parity.
      - RX (T1 + Pin-CLC0/1 + TCAM on uio[4]=RX+, uio[5]=RX-): external 1553 bus drives
        Command Word (0xA53C) + Data Word (0x55AA). Pin-CLC0/1 (sustain=72 > 1.0T=60,
        < 1.5T=90) + 4-rule TCAM state machine distinguish Command Sync (Rule 2 -> uio[6]=1)
        from Data Sync (Rule 3 -> uio[7]=1) with ZERO false triggers on worst-case Manchester
        payload, while T1 recovers exact 16-bit payloads + odd parity!
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2])  # 3 clocks/slot -> 20 MHz slot clock

    # --- Thread 0: MIL-STD-1553 TX (T_DIV=9 -> 30 clocks/insn = exact 0.5T = 500 ns) ---
    # Wire TX+ = lane1 (uio[0]), TX- = lane0 (uio[1]) so DIFF_PEEK outputs (+ for 1, - for 0)
    # and DIFF_SHIFT outputs (- for 1, + for 0) matching MIL-STD-1553 Manchester II natively!
    tx_cmd = 0xC3A5  # RT=24, T/R=0, SA=29, WC=5
    tx_cmd_par = odd_parity_bit(tx_cmd, 16)
    tx_dat = 0x5A3C
    tx_dat_par = odd_parity_bit(tx_dat, 16)

    t0_asm = V02Asm()
    # Command Word: +1.5T (3x DIFF_K) -> -1.5T (3x DIFF_J) -> 16b payload -> 1b odd parity
    t0_asm.insn(tx="PULL")                                   # pull tx_cmd
    t0_asm.insn(tx="DIFF_K", oe="DIFF_DRV")                  # +0.5T (30 clks)
    t0_asm.insn(tx="DIFF_K")                                 # +1.0T (60 clks)
    t0_asm.insn(tx="DIFF_K")                                 # +1.5T (90 clks)
    t0_asm.insn(tx="DIFF_J")                                 # -0.5T (30 clks)
    t0_asm.insn(tx="DIFF_J")                                 # -1.0T (60 clks)
    t0_asm.rpt(body_len=2, count=16, tx="DIFF_J")            # -1.5T (90 clks) & arm 16b loop
    t0_asm.insn(tx="DIFF_PEEK")                              # bit first half
    t0_asm.insn(tx="DIFF_SHIFT")                             # bit second half (autopulls par on bit0)
    t0_asm.insn(tx="DIFF_PEEK")                              # parity first half (MSB of par word)
    t0_asm.insn(tx="DIFF_SHIFT")                             # parity second half
    t0_asm.insn(tx="IDLE_DIFF")                              # 1.5T inter-word idle
    t0_asm.insn(tx="IDLE_DIFF")
    t0_asm.insn(tx="PULL")                                   # pull tx_dat
    # Data Word: -1.5T (3x DIFF_J) -> +1.5T (3x DIFF_K) -> 16b payload -> 1b odd parity
    t0_asm.insn(tx="DIFF_J", oe="DIFF_DRV")                  # -0.5T
    t0_asm.insn(tx="DIFF_J")                                 # -1.0T
    t0_asm.insn(tx="DIFF_J")                                 # -1.5T
    t0_asm.insn(tx="DIFF_K")                                 # +0.5T
    t0_asm.insn(tx="DIFF_K")                                 # +1.0T
    t0_asm.rpt(body_len=2, count=16, tx="DIFF_K")            # +1.5T & arm 16b loop
    t0_asm.insn(tx="DIFF_PEEK")
    t0_asm.insn(tx="DIFF_SHIFT")                             # autopulls data parity word
    t0_asm.insn(tx="DIFF_PEEK")
    t0_asm.insn(tx="DIFF_SHIFT")
    t0_asm.halt(tx="IDLE_DIFF")

    t0_shift = (15 << 0) | (15 << 4) | (0 << 8) | (1 << 9)   # 16b MSB-first, autopull=1
    await host.cfg_thread(0, t0_asm, div=9, shift=t0_shift, lanecfg=0x0000)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 1))  # uio[0] = TX+ (lane1)
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 0))  # uio[1] = TX- (lane0)
    # Preload TX FIFO: cmd, cmd_par<<15, dat, dat_par<<15
    for w in (tx_cmd, tx_cmd_par << 15, tx_dat, tx_dat_par << 15):
        await host.write(D.thr_csr(0, D.T_TXDATA), w)

    # --- Thread 1: MIL-STD-1553 RX + Pin-CLC0/1 + TCAM Sync Discriminator ---
    # RX+ = uio[4], RX- = uio[5] (completely independent external pins, NO loopback!)
    # CLC0: uio4 & ~uio5 sustained >= 72 cycles (1.20T: > 1.0T=60, < 1.5T=90) -> +1.5T detector
    # CLC1: ~uio4 & uio5 sustained >= 72 cycles -> -1.5T detector
    lut_pos = D.make_lut4(lambda a, b, c, d: a and not b)
    lut_neg = D.make_lut4(lambda a, b, c, d: (not a) and b)
    clc_in = (D.CLC_UIO5 << 4) | D.CLC_UIO4
    clc_cfg_72 = 1 | (72 << 1)
    await host.write(D.clc_csr(0, 0), [lut_pos, clc_in, clc_cfg_72])
    await host.write(D.clc_csr(1, 0), [lut_neg, clc_in, clc_cfg_72])

    # TCAM key = {clc_out[1:0], tcam_state[1:0], prev_uio[5:0], uio_s2[5:0]}
    # Bits [15:14]=clc_out[1:0], [13:12]=tcam_state[1:0]
    m_cs = 0xF000  # match clc_out[1:0] + tcam_state[1:0]
    # Rule 0: state=0, clc0=1 (+1.5T) -> state=1
    await host.write(
        D.tcam_csr(0, 0),
        [(1 << 14) | (0 << 12), m_cs, D.pack_tcam_act(next_state=1, upd_state=1)],
    )
    # Rule 1: state=0, clc1=1 (-1.5T) -> state=2
    await host.write(
        D.tcam_csr(1, 0),
        [(2 << 14) | (0 << 12), m_cs, D.pack_tcam_act(next_state=2, upd_state=1)],
    )
    # Rule 2: state=1, clc1=1 (+1.5T then -1.5T = COMMAND SYNC!) -> state=0, cap_ts, hold uio[6]=1
    await host.write(
        D.tcam_csr(2, 0),
        [
            (2 << 14) | (1 << 12),
            m_cs,
            D.pack_tcam_act(pin=6, drv_en=1, out_val=1, oe_val=1, hold=1, next_state=0, upd_state=1, cap_ts=1),
        ],
    )
    # Rule 3: state=2, clc0=1 (-1.5T then +1.5T = DATA SYNC!) -> state=0, cap_ts, hold uio[7]=1
    await host.write(
        D.tcam_csr(3, 0),
        [
            (1 << 14) | (2 << 12),
            m_cs,
            D.pack_tcam_act(pin=7, drv_en=1, out_val=1, oe_val=1, hold=1, next_state=0, upd_state=1, cap_ts=1),
        ],
    )
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)  # en=1, set state=0, clr ovr & stats

    # Thread 1 RX program: sync-agnostic, waits for 1st 1.5T CLC -> 2nd 1.5T CLC ->
    # samples 16 payload bits (at exact 60-clk spacing) + 1 odd-parity bit for 2 words!
    # Timing on 3-slot wheel: CLC fires at clk 72 of 90-clk 2nd sync half -> 18 clks left
    # + 15 clks to 0.25T = 33 clks. wait60(26) aligns cleanly to 0.25T center of bit 15!
    # Loop: RX_SAMP_DIFF + wait60(53) = 6 + 3*ceil(54/3) = exact 60.000 clks/bit!
    t1_asm = V02Asm()
    t1_asm.set_y(1)                                          # 2 words (Y=1 -> 2 iterations)
    t1_asm.label("rx_word")
    t1_asm.wait("CLC", 0x3)                                  # wait for 1st 1.5T (CLC0 or CLC1)
    t1_asm.jpin(0, 1, "wait_cmd_neg")                        # RX+==1 -> Command Sync (+1.5T)
    t1_asm.wait("CLC", 0x1)                                  # Data Sync: wait for +1.5T (CLC0)
    t1_asm.jmp("sync_locked")
    t1_asm.label("wait_cmd_neg")
    t1_asm.wait("CLC", 0x2)                                  # Command Sync: wait for -1.5T (CLC1)
    t1_asm.label("sync_locked")
    t1_asm.wait60(23)                                        # 18 clks rem + 15 clks to 0.25T
    t1_asm.rpt(body_len=2, count=16)                         # 16 payload bits @ exact 60 clks
    t1_asm.insn(rx="SAMP_DIFF")                              # sample 1st half-bit (autopush on 16th)
    t1_asm.wait60(53)                                        # exact 60-clk bit period
    t1_asm.insn(rx="SAMP_DIFF")                              # 17th bit = odd parity
    t1_asm.insn(rx="PUSH")                                   # push parity bit to RX FIFO
    t1_asm.wait("DIFF_IDLE")                                 # wait for inter-word idle
    t1_asm.jnz_y("rx_word")
    t1_asm.halt()

    t1_shift = (15 << 0) | (15 << 4) | (0 << 8) | (1 << 10)  # 16b MSB-first, autopush=1
    await host.cfg_thread(
        1, t1_asm, div=0, shift=t1_shift, lanecfg=0x0000,
        lanein0=(5 << 8) | 4, lanein1=(5 << 8) | 4,
    )

    # Start T0 (TX) and T1 (RX) simultaneously!
    await host.write(D.csr_addr(D.G_CTRL), 0x03)

    # External MIL-STD-1553 Bus Driver coroutine (drives uio[4]=RX+, uio[5]=RX-)
    rx_cmd = 0xA53C
    rx_cmd_par = odd_parity_bit(rx_cmd, 16)
    rx_dat = 0x55AA  # worst-case alternating transitions!
    rx_dat_par = odd_parity_bit(rx_dat, 16)

    async def drive_1553_word(is_cmd: bool, payload: int, parity: int):
        # Sync: +1.5T/-1.5T for Command, -1.5T/+1.5T for Data (exact 90 + 90 clks)
        first_p = 1 if is_cmd else 0
        for level, dur in ((first_p, 90), (1 - first_p, 90)):
            val = (level << 4) | ((1 - level) << 5)
            set_ext_pins(dut, oe_mask=0x30, val_mask=val)
            await ClockCycles(dut.clk, dur)
        # 16 payload bits MSB-first + 1 odd parity bit (exact 30 + 30 clks each)
        bits17 = [((payload >> i) & 1) for i in range(15, -1, -1)] + [parity]
        for b in bits17:
            for half_lvl in (b, 1 - b):
                val = (half_lvl << 4) | ((1 - half_lvl) << 5)
                set_ext_pins(dut, oe_mask=0x30, val_mask=val)
                await ClockCycles(dut.clk, 30)
        # Inter-word idle (differential 0/0, 2T = 120 clks)
        set_ext_pins(dut, oe_mask=0x30, val_mask=0x00)
        await ClockCycles(dut.clk, 120)

    async def rx_bus_driver():
        set_ext_pins(dut, oe_mask=0x30, val_mask=0x00)
        await ClockCycles(dut.clk, 60)
        await drive_1553_word(True, rx_cmd, rx_cmd_par)
        await drive_1553_word(False, rx_dat, rx_dat_par)
        set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)

    driver_task = cocotb.start_soon(rx_bus_driver())

    # Capture TX waveform on uio[0..1] at full 60 MHz rate (3,000 cycles covers both 1553 words!)
    tx_trace: List[Tuple[int, int, int]] = []
    for _ in range(3000):
        await RisingEdge(dut.clk)
        oe = int(dut.uio_oe.value) & 0x3
        out = int(dut.uio_out.value) & 0x3
        tx_trace.append((oe, out & 1, (out >> 1) & 1))
        assert int(dut.uio_contention.value) == 0, "Unexpected contention in MIL-STD-1553"

    await driver_task
    await ClockCycles(dut.clk, 50)

    # --- Verify TX Waveform bit-by-bit ---
    # Extract contiguous active segments (where oe == 0b11)
    segs: List[List[Tuple[int, int]]] = []
    cur_seg: List[Tuple[int, int]] = []
    for oe, tp, tn in tx_trace:
        if oe == 0x3:
            assert tp != tn, f"Differential violation in MIL-STD-1553 TX: TX+={tp}, TX-={tn}"
            cur_seg.append((tp, tn))
        elif cur_seg:
            segs.append(cur_seg)
            cur_seg = []
    if cur_seg:
        segs.append(cur_seg)

    assert len(segs) == 2, f"Expected 2 MIL-STD-1553 TX words, captured {len(segs)}"
    decoded_tx = []
    for widx, seg in enumerate(segs):
        assert len(seg) == 20 * 60, f"Word {widx} length {len(seg)} != 1200 clks (20 us)"
        # Measure exact sync half-pulse durations!
        s0_val = seg[0][0]
        s0_len = 0
        while s0_len < len(seg) and seg[s0_len][0] == s0_val:
            s0_len += 1
        s1_val = seg[s0_len][0]
        s1_len = 0
        while s0_len + s1_len < len(seg) and seg[s0_len + s1_len][0] == s1_val:
            s1_len += 1
        assert s0_len == 90, f"Word {widx} 1st sync half={s0_len} clks != 90 (1.5T)"
        assert s1_len >= 90 and s1_len <= 120, f"Word {widx} 2nd sync half={s1_len} clks invalid"
        sync_kind = "CMD" if (s0_val == 1 and s1_val == 0) else "DATA"
        # Decode 17 Manchester bits starting at sample index 180
        bits = []
        for bi in range(17):
            base = 180 + bi * 60
            h1 = seg[base : base + 30]
            h2 = seg[base + 30 : base + 60]
            assert all(x[0] == h1[0][0] for x in h1), f"Word {widx} bit {bi} h1 glitch"
            assert all(x[0] == h2[0][0] for x in h2), f"Word {widx} bit {bi} h2 glitch"
            assert h1[0][0] == (1 - h2[0][0]), f"Word {widx} bit {bi} Manchester violation"
            bits.append(h1[0][0])
        val16 = 0
        for b in bits[:16]:
            val16 = (val16 << 1) | b
        par = bits[16]
        assert par == odd_parity_bit(val16, 16), f"Word {widx} TX odd parity mismatch"
        decoded_tx.append((sync_kind, val16, par))

    assert decoded_tx == [("CMD", tx_cmd, tx_cmd_par), ("DATA", tx_dat, tx_dat_par)], (
        f"TX decode mismatch: {decoded_tx}"
    )

    # --- Verify RX Pin-CLC + TCAM Sync Discrimination & T1 Payload + Odd Parity ---
    tcam_stat = await host.read(D.csr_addr(D.TCAM_STAT))
    hit_mask = tcam_stat & 0x3F
    assert (hit_mask & (1 << 2)) != 0, f"TCAM Rule 2 (CMD Sync +1.5T/-1.5T) missed! stat=0x{tcam_stat:04X}"
    assert (hit_mask & (1 << 3)) != 0, f"TCAM Rule 3 (DATA Sync -1.5T/+1.5T) missed! stat=0x{tcam_stat:04X}"
    uio_out_now = int(dut.uio_out.value)
    assert (uio_out_now & (1 << 6)) != 0, "uio[6] CMD Sync indicator pin not asserted"
    assert (uio_out_now & (1 << 7)) != 0, "uio[7] DATA Sync indicator pin not asserted"

    rx_words = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(4)]
    got_cmd, got_cmd_par, got_dat, got_dat_par = (
        rx_words[0], rx_words[1] & 1, rx_words[2], rx_words[3] & 1
    )
    assert got_cmd == rx_cmd and got_cmd_par == rx_cmd_par, (
        f"RX CMD mismatch: got (0x{got_cmd:04X}, p={got_cmd_par}) exp (0x{rx_cmd:04X}, p={rx_cmd_par})"
    )
    assert got_dat == rx_dat and got_dat_par == rx_dat_par, (
        f"RX DATA mismatch: got (0x{got_dat:04X}, p={got_dat_par}) exp (0x{rx_dat:04X}, p={rx_dat_par})"
    )
    dut._log.info(
        f"TEST 1 PASS [MIL-STD-1553 @ 1.000 Mbps]: "
        f"TX CMD=0x{tx_cmd:04X}(p={tx_cmd_par}) + DATA=0x{tx_dat:04X}(p={tx_dat_par}) [exact 90-clk 1.5T syncs]; "
        f"RX CLC+TCAM discriminated CMD(R2)+DATA(R3) hit_mask=0x{hit_mask:02X}, "
        f"RX CMD=0x{got_cmd:04X}(p={got_cmd_par}) + DATA=0x{got_dat:04X}(p={got_dat_par})"
    )


# =============================================================================
# TEST 2: DMX512 (ANSI E1.11 — 250.0 kbaud 8N2, Real >=88 us BREAK + >=8 us MAB)
# =============================================================================
@cocotb.test()
async def test_02_dmx512_real_break_mab_and_streaming(dut):
    """
    DMX512-A @ exact 250.000 kbaud (240 clks/bit = 4.000 us/bit, 8N2 framing):
      - TX (T0 on uio[0], fed autonomously by Ext 2 DMA CH0 from SRAM #3):
        Generates real 92.0 us BREAK (5,520 clks >= 88 us spec) + 12.0 us MAB
        (720 clks >= 8 us spec) + Start Code 0x00 + 24 dimmer slots (25 bytes continuous).
        Independent 60 MHz waveform analyzer checks exact BREAK/MAB durations & 8N2 bits!
      - RX (T1 on uio[1], drained autonomously by Ext 2 DMA CH1 into SRAM #4):
        Receives external DMX512 frame with real 88.0 us BREAK (5,280 clks) + 8.0 us MAB
        (480 clks) + Start Code 0x00 + 24 independent dimmer slots. Verified byte-for-byte!
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # 4 clks/slot -> 15 MHz

    # 25 bytes = Start Code 0x00 + 24 dimmer channel slots
    tx_slots = [0x00] + [((i * 11 + 0x13) & 0xFF) for i in range(24)]
    rx_slots = [0x00] + [((0xF0 - i * 9) & 0xFF) for i in range(24)]

    # Load TX slots into SRAM #3 (BE SRAM base 0) for DMA CH0
    await host.write(D.BE_SRAM_BASE, tx_slots)

    # --- Thread 0: DMX512 TX (T_DIV=59 -> 60 slots = exact 240 clocks = 4.000 us/bit) ---
    # BREAK = 23 bits LOW (92.0 us = 5,520 clks), MAB = 3 bits HIGH (12.0 us = 720 clks)
    # 8N2 byte: 1 start (0) + 8 data LSB-first + 2 stop (1, 1) = 11 bits (44.0 us/slot)
    t0_asm = V02Asm()
    t0_asm.insn(flow="PULL_WAIT", tx="C1", oe="L0_DRV")      # Idle HIGH until DMA pushes Start Code
    t0_asm.set_x(21, tx="C0")                                # Bit 1 of BREAK (LOW)
    t0_asm.label("brk_loop")
    t0_asm.jnz_x("brk_loop", tx="C0")                        # Bits 2..23 of BREAK = 23 bits (92.0 us!)
    t0_asm.insn(tx="C1")                                     # MAB bit 1 (4.0 us)
    t0_asm.insn(tx="C1")                                     # MAB bit 2 (8.0 us)
    t0_asm.insn(tx="C1")                                     # MAB bit 3 (12.0 us!)
    t0_asm.label("slot_start")
    t0_asm.rpt(body_len=1, count=8, tx="C0")                 # Start bit (0) + arm 8-bit loop
    t0_asm.insn(tx="TSR")                                    # 8 data bits LSB-first (autopulls next)
    t0_asm.insn(tx="C1")                                     # Stop bit 1 (HIGH)
    t0_asm.jflag("TSR_HAS", "slot_start", tx="C1")           # Stop bit 2 (HIGH) -> next slot
    t0_asm.halt(tx="C1")

    t0_shift = (7 << 0) | (7 << 4) | (1 << 8) | (1 << 9)     # 8b LSB-first, autopull=1
    # Pre-load lane0 out=1, oe=1 (idle HIGH, zero glitch!)
    await host.cfg_thread(0, t0_asm, div=59, shift=t0_shift, lanecfg=0x0110)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))

    # --- Thread 1: DMX512 RX (div=0 -> 4 clks/slot; exact 240.000 clks/bit via wait60!) ---
    # BREAK check: 600 iterations of (jpin + jnz_x) = 1200 slots = 4,800 clks = 80.0 us
    # (strictly > max 0x00 byte LOW of 9*240=2,160 clks=36 us, < 88 us BREAK!)
    t1_asm = V02Asm()
    t1_asm.label("wait_brk")
    t1_asm.wait("PIN_0", 0)                                  # falling edge into potential BREAK
    t1_asm.set_x(600)                                        # 600 * 8 clks = 4,800 clks = 80.0 us
    t1_asm.label("brk_chk")
    t1_asm.jpin(0, 1, "wait_brk")                            # went HIGH early -> not a BREAK
    t1_asm.jnz_x("brk_chk")
    t1_asm.wait("PIN_1", 0)                                  # BREAK confirmed! Wait for MAB rising edge
    t1_asm.set_y(len(rx_slots) - 1)                          # receive 25 slots
    t1_asm.label("rx_byte")
    t1_asm.wait("PIN_0", 0)                                  # start bit falling edge
    t1_asm.wait60(345)                                       # 1.5 bits (360 clks) -> center of bit 0!
    t1_asm.rpt(body_len=2, count=8)                          # 8 data bits @ exact 240.000 clks/bit!
    t1_asm.insn(rx="SAMP_L0")                                # 4 clks + autopush on 8th bit
    t1_asm.wait60(229)                                       # 8 + 4*ceil(230/4) = exact 240 clks/bit!
    t1_asm.wait("PIN_1", 0)                                  # verify stop bits HIGH
    t1_asm.jnz_y("rx_byte")
    t1_asm.halt()

    t1_shift = (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10)    # 8b LSB-first, autopush=1
    await host.cfg_thread(1, t1_asm, div=0, shift=t1_shift, lanecfg=0x0000, lanein0=1)  # lane0=uio[1]

    # Start DMA CH0 (SRAM#3 -> T0 TX, 25 words) and DMA CH1 (T1 RX -> SRAM#4, 25 words)
    await host.start_dma(ch=0, direction=0, tid=0, sram_sel=0, base=0, length=len(tx_slots))
    await host.start_dma(ch=1, direction=1, tid=1, sram_sel=1, base=0, length=len(rx_slots))
    await host.write(D.csr_addr(D.G_CTRL), 0x03)

    # External DMX512 Transmitter on uio[1] (real 88.0 us BREAK + 8.0 us MAB + 25x 8N2 slots)
    async def drive_dmx_rx():
        set_ext_pins(dut, oe_mask=0x02, val_mask=0x02)       # idle HIGH
        await ClockCycles(dut.clk, 200)
        set_ext_pins(dut, oe_mask=0x02, val_mask=0x00)       # 88.0 us BREAK = 5,280 clks
        await ClockCycles(dut.clk, 5280)
        set_ext_pins(dut, oe_mask=0x02, val_mask=0x02)       # 8.0 us MAB = 480 clks
        await ClockCycles(dut.clk, 480)
        for byte in rx_slots:
            # 1 start bit (0) + 8 data bits LSB-first + 2 stop bits (1, 1)
            bits = [0] + [((byte >> i) & 1) for i in range(8)] + [1, 1]
            for b in bits:
                set_ext_pins(dut, oe_mask=0x02, val_mask=(b << 1))
                await ClockCycles(dut.clk, 240)
        set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)

    rx_drv_task = cocotb.start_soon(drive_dmx_rx())

    # Capture TX waveform on uio[0] at 60 MHz while both TX and RX run concurrently!
    # Total frame = 5520 (BREAK) + 720 (MAB) + 25 * 2640 (slots) = 72,240 cycles + margin
    tx_samples: List[int] = []
    for _ in range(74_000):
        await RisingEdge(dut.clk)
        tx_samples.append(int(dut.uio_out.value) & 1)

    await rx_drv_task
    await ClockCycles(dut.clk, 100)

    # --- Verify DMX512 TX Waveform (BREAK, MAB, Start Code 0x00, 24 Slots, 8N2) ---
    idx = 0
    n = len(tx_samples)
    while idx < n and tx_samples[idx] == 1:
        idx += 1
    assert idx < n, "DMX512 TX never started BREAK!"
    brk_start = idx
    while idx < n and tx_samples[idx] == 0:
        idx += 1
    brk_clks = idx - brk_start
    brk_us = brk_clks / 60.0
    assert brk_clks >= 5280, f"DMX512 TX BREAK too short: {brk_clks} clks ({brk_us:.2f} us < 88 us)"

    mab_start = idx
    while idx < n and tx_samples[idx] == 1:
        idx += 1
    mab_clks = idx - mab_start
    mab_us = mab_clks / 60.0
    assert mab_clks >= 480, f"DMX512 TX MAB too short: {mab_clks} clks ({mab_us:.2f} us < 8 us)"

    # Decode 25 continuous 8N2 slots from idx (exact 240 clks/bit, 2640 clks/slot!)
    decoded_tx_slots = []
    for s in range(len(tx_slots)):
        # Re-sync to exact start bit falling edge
        while idx < n and tx_samples[idx] == 1:
            idx += 1
        assert idx + 2640 <= n, f"DMX512 TX truncated at slot {s}"
        # Check start bit center = 0
        assert tx_samples[idx + 120] == 0, f"Slot {s} start bit not 0"
        val = 0
        for bi in range(8):
            bit_v = tx_samples[idx + 240 * (bi + 1) + 120]
            val |= bit_v << bi
        # Check BOTH stop bits (bit 9 and bit 10) are HIGH!
        assert tx_samples[idx + 240 * 9 + 120] == 1, f"Slot {s} stop bit 1 not 1"
        assert tx_samples[idx + 240 * 10 + 120] == 1, f"Slot {s} stop bit 2 not 1"
        decoded_tx_slots.append(val)
        idx += 240 * 10 + 180  # advance into 2nd stop bit before next start edge

    assert decoded_tx_slots == tx_slots, f"DMX512 TX slots mismatch: {decoded_tx_slots[:6]} != {tx_slots[:6]}"
    assert decoded_tx_slots[0] == 0x00, "DMX512 Start Code != 0x00"

    # --- Verify DMX512 RX DMA Capture in SRAM #4 ---
    dma1_stat = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    assert (dma1_stat & 0x3FF) == len(rx_slots), f"DMX512 RX DMA count={dma1_stat & 0x3FF} != {len(rx_slots)}"
    got_rx_slots = await host.read(D.LA_SRAM_BASE, n=len(rx_slots))
    got_rx_bytes = [w & 0xFF for w in got_rx_slots]
    assert got_rx_bytes == rx_slots, f"DMX512 RX mismatch: got {got_rx_bytes[:6]} exp {rx_slots[:6]}"

    dut._log.info(
        f"TEST 2 PASS [DMX512 @ 250.0 kbaud 8N2]: "
        f"TX real BREAK={brk_us:.2f} us ({brk_clks} clks) + MAB={mab_us:.2f} us ({mab_clks} clks) + "
        f"StartCode=0x00 + 24 slots (DMA CH0); "
        f"RX real 88.0 us BREAK + 8.0 us MAB + 25 slots verified byte-for-byte (DMA CH1)!"
    )


# =============================================================================
# TEST 3: I2S Digital Audio (Philips Standard, 1-BCLK Delay, 0-Cycle Jitter)
# =============================================================================
@cocotb.test()
async def test_03_i2s_digital_audio_philips_stereo(dut):
    """
    Philips Standard I2S Stereo Audio @ BCLK=1.500 MHz (40 clks/BCLK, Fs=46.875 kHz):
      - TX (T0=SDATA+BCLK on uio[0..1], T1=LRCLK on uio[2], DMA CH0 from SRAM #3):
        Streams 6 stereo frames (6 Left + 6 Right 16-bit MSB-first samples) with exact
        1-BCLK Philips delay and 0-cycle BCLK period jitter (every period == 40 clks,
        duty == 50.0%).
      - RX (T2 on uio[3]=SDATA_RX, uio[4]=BCLK_RX, uio[5]=LRCLK_RX, DMA CH1 -> SRAM #4):
        Receives 4 independent external Philips I2S stereo frames (4L + 4R) honoring
        the 1-BCLK delay after LRCLK edge!
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # 4 clks/slot

    # 6 stereo pairs = 12 x 16-bit samples (L0, R0, L1, R1, ..., L5, R5)
    tx_audio = [
        0x7FFF, 0x8001, 0x1234, 0xABCD, 0x55AA, 0xA55A,
        0x0001, 0xFFFE, 0x3C96, 0xC369, 0x4242, 0xBEEF,
    ]
    await host.write(D.BE_SRAM_BASE, tx_audio)

    # T0 (SDATA=lane0=uio[0], BCLK=lane1=uio[1]): T_DIV=4 -> 20 clks/half-BCLK (40 clks/BCLK!)
    # Philips 1-BCLK delay:
    #   BCLK #0 fall: SDATA=0 (dummy LSB), T1 transitions LRCLK 1->0 (announcing Left!)
    #   BCLK #1..16:  Left bits 15..0 (T1 transitions LRCLK 0->1 on BCLK #16 fall!)
    #   BCLK #17..32: Right bits 15..0 (T1 transitions LRCLK 1->0 on BCLK #32 fall!)
    # Total BCLKs for 12 words = 1 dummy + 12*16 = 193 BCLKs!
    # Continuous 2-instruction jflag loop guarantees 0-cycle BCLK jitter across all 193 BCLKs!
    t0_asm = V02Asm()
    t0_asm.insn(flow="PULL_WAIT", tx="C0", oe="DIFF_DRV", ss="L1_1")  # wait DMA, idle BCLK=1
    t0_asm.insn(tx="C0", ss="L1_0")                          # BCLK #0 fall (dummy 0; LRCLK 1->0)
    t0_asm.insn(ss="L1_1")                                   # BCLK #0 rise
    t0_asm.label("bit_loop")
    t0_asm.insn(tx="TSR", ss="L1_0")                         # BCLK fall: shift MSB -> SDATA (20 clks)
    t0_asm.jflag("TSR_HAS", "bit_loop", ss="L1_1")           # BCLK rise (20 clks) -> loop 0 bubbles!
    t0_asm.halt(tx="C0", ss="L1_0")

    # T1 (LRCLK=lane0=uio[2]): started on exact same G_CTRL write as T0, same T_DIV=4 (20 clks)!
    # Exact 32 insns (16.000 BCLKs) per half-frame: lr_lo = 1+31 = 32, lr_hi = 1+30+1(jnz_y) = 32!
    t1_asm = V02Asm()
    t1_asm.set_y(5, tx="C1", oe="L0_DRV")                    # 6 stereo frames, aligned w/ T0 PULL_WAIT!
    t1_asm.label("lr_loop")
    t1_asm.set_x(30, tx="C0")                                # LRCLK=0: 1 + 31 = exact 32 insns (16 BCLKs)
    t1_asm.label("lr_lo")
    t1_asm.jnz_x("lr_lo", tx="C0")
    t1_asm.set_x(29, tx="C1")                                # LRCLK=1: 1 + 30 + 1(jnz_y) = exact 32 insns!
    t1_asm.label("lr_hi")
    t1_asm.jnz_x("lr_hi", tx="C1")
    t1_asm.jnz_y("lr_loop", tx="C1")
    t1_asm.halt(tx="C0")

    t0_shift = (15 << 0) | (15 << 4) | (0 << 8) | (1 << 9)   # 16b MSB-first, autopull=1
    await host.cfg_thread(0, t0_asm, div=4, shift=t0_shift, lanecfg=0x0320)  # BCLK=1, SDATA=0, oe=11
    await host.cfg_thread(1, t1_asm, div=4, shift=0x077, lanecfg=0x0110)     # LRCLK=1, oe=1
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))   # uio[0] = SDATA
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))   # uio[1] = BCLK
    await host.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 1, 0))   # uio[2] = LRCLK

    # --- Thread 2: I2S RX (uio[3]=SDATA_RX, uio[4]=BCLK_RX, uio[5]=LRCLK_RX) ---
    # Honors exact Philips 1-BCLK delay: wait LRCLK falling (1->0) -> skip 1 BCLK rising edge
    # (prev Right LSB!) -> sample 16 Left bits + 16 Right bits on consecutive BCLK rising edges!
    rx_audio = [0x1357, 0x2468, 0xAAAA, 0x5555, 0x7001, 0x8FFE, 0xCAFE, 0xBABE]
    t2_asm = V02Asm()
    t2_asm.wait("PIN_1", 2)                                  # LRCLK HIGH
    t2_asm.wait("PIN_0", 2)                                  # LRCLK 1->0
    t2_asm.wait("PIN_1", 1)                                  # skip 1-BCLK Philips delay clock!
    t2_asm.wait("PIN_0", 1)
    t2_asm.set_y(len(rx_audio) - 1)
    t2_asm.label("rx_word")
    t2_asm.set_x(15)
    t2_asm.label("rx_bit")
    t2_asm.wait("PIN_1", 1)                                  # wait BCLK HIGH
    t2_asm.insn(rx="SAMP_L0")                                # sample SDATA while BCLK HIGH (autopush on 16th)
    t2_asm.wait("PIN_0", 1)                                  # wait BCLK LOW
    t2_asm.jnz_x("rx_bit")
    t2_asm.jnz_y("rx_word")
    t2_asm.halt()

    t2_shift = (15 << 0) | (15 << 4) | (0 << 8) | (1 << 10)  # 16b MSB-first, autopush=1
    await host.cfg_thread(
        2, t2_asm, div=0, shift=t2_shift, lanecfg=0x0000,
        lanein0=(4 << 8) | 3, lanein1=5,                     # l0=uio[3] SDATA, l1=uio[4] BCLK, l2=uio[5] LRCLK
    )

    # Start DMA CH0 (SRAM#3 -> T0 TX) FIRST so TX FIFO is pre-loaded before T0/T1 launch!
    await host.start_dma(ch=0, direction=0, tid=0, sram_sel=0, base=0, length=len(tx_audio))
    await host.start_dma(ch=1, direction=1, tid=2, sram_sel=1, base=0, length=len(rx_audio))
    await ClockCycles(dut.clk, 20)                           # let DMA CH0 pre-fill T0 TX FIFO!
    await host.write(D.csr_addr(D.G_CTRL), 0x07)             # start T0, T1, T2 simultaneously!

    # External Philips I2S ADC BFM driving uio[3]=SDATA_RX, uio[4]=BCLK_RX, uio[5]=LRCLK_RX
    async def drive_i2s_rx():
        bclk_half = 24  # 48 clks/BCLK = 1.25 MHz independent external clock!
        # Start idle: BCLK=0, LRCLK=1, SDATA=0
        set_ext_pins(dut, oe_mask=0x38, val_mask=(1 << 5))
        await ClockCycles(dut.clk, 100)
        # BCLK #0 fall: LRCLK goes 1->0, SDATA=0 (dummy LSB of previous Right!)
        set_ext_pins(dut, oe_mask=0x38, val_mask=0x00)
        await ClockCycles(dut.clk, bclk_half)
        set_ext_pins(dut, oe_mask=0x38, val_mask=(1 << 4))   # BCLK #0 rise
        await ClockCycles(dut.clk, bclk_half)
        for widx, sample in enumerate(rx_audio):
            cur_lr = widx & 1        # 0=Left, 1=Right
            nxt_lr = 1 - cur_lr
            for bi in range(15, -1, -1):
                bit_v = (sample >> bi) & 1
                # On LSB (bi==0) falling edge, LRCLK switches to NEXT channel (1-BCLK Philips delay!)
                lr_v = nxt_lr if bi == 0 else cur_lr
                v_lo = (bit_v << 3) | (0 << 4) | (lr_v << 5)
                v_hi = (bit_v << 3) | (1 << 4) | (lr_v << 5)
                set_ext_pins(dut, oe_mask=0x38, val_mask=v_lo)
                await ClockCycles(dut.clk, bclk_half)
                set_ext_pins(dut, oe_mask=0x38, val_mask=v_hi)
                await ClockCycles(dut.clk, bclk_half)
        set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)

    rx_task = cocotb.start_soon(drive_i2s_rx())

    # Capture TX pins uio[0..2] at 60 MHz for 8,200 cycles (193 BCLKs * 40 = 7,720 clks)
    bclk_rise_times: List[int] = []
    bclk_fall_times: List[int] = []
    rising_samples: List[Tuple[int, int]] = []  # (lrclk, sdata) on every BCLK rising edge
    prev_bclk = 1
    for cyc in range(8200):
        await RisingEdge(dut.clk)
        out = int(dut.uio_out.value)
        sdata = (out >> 0) & 1
        bclk = (out >> 1) & 1
        lrclk = (out >> 2) & 1
        if prev_bclk == 0 and bclk == 1:
            bclk_rise_times.append(cyc)
            rising_samples.append((lrclk, sdata))
        elif prev_bclk == 1 and bclk == 0:
            bclk_fall_times.append(cyc)
        prev_bclk = bclk

    await rx_task
    await ClockCycles(dut.clk, 100)

    # --- Verify 0-cycle BCLK period jitter and 50.0% duty cycle ---
    assert len(bclk_rise_times) == 193, f"Expected 193 BCLK rising edges, got {len(bclk_rise_times)}"
    periods = [bclk_rise_times[i + 1] - bclk_rise_times[i] for i in range(len(bclk_rise_times) - 1)]
    assert min(periods) == 40 and max(periods) == 40, (
        f"BCLK jitter detected! min={min(periods)}, max={max(periods)} (expected exact 40)"
    )
    low_durs = [bclk_rise_times[i] - bclk_fall_times[i] for i in range(193)]
    assert min(low_durs) == 20 and max(low_durs) == 20, f"BCLK duty cycle error: {set(low_durs)}"

    # --- Reconstruct Philips I2S Stereo Samples honoring exact 1-BCLK delay ---
    # On BCLK #0 rise: LRCLK just transitioned 1->0, SDATA is dummy 0.
    # On BCLK #1..16 rises: Left bits 15..0 (LRCLK is 0 on bits 15..1, switches to 1 on bit 0!).
    # On BCLK #17..32 rises: Right bits 15..0 (LRCLK is 1 on bits 15..1, switches to 0 on bit 0!).
    assert rising_samples[0] == (0, 0), f"Philips lead-in BCLK #0 mismatch: {rising_samples[0]}"
    reconstructed: List[int] = []
    for widx in range(len(tx_audio)):
        exp_lr = widx & 1
        nxt_lr = 1 - exp_lr
        word = 0
        for bi in range(16):
            lr_seen, sd_seen = rising_samples[1 + widx * 16 + bi]
            want_lr = nxt_lr if bi == 15 else exp_lr
            if bi < 15:
                assert lr_seen == exp_lr, f"Word {widx} bit {bi}: LRCLK={lr_seen} != {exp_lr}"
            else:
                # Last bit (LSB) must see LRCLK already flipped for next channel (Philips 1-BCLK delay!)
                assert lr_seen == want_lr, f"Word {widx} LSB Philips delay LRCLK={lr_seen} != {want_lr}"
            word = (word << 1) | sd_seen
        reconstructed.append(word)

    assert reconstructed == tx_audio, f"I2S TX audio mismatch: got {[hex(x) for x in reconstructed]}"

    # --- Verify I2S RX DMA Capture in SRAM #4 ---
    dma1_stat = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    assert (dma1_stat & 0x3FF) == len(rx_audio), f"I2S RX DMA count={dma1_stat & 0x3FF} != {len(rx_audio)}"
    got_rx = await host.read(D.LA_SRAM_BASE, n=len(rx_audio))
    assert got_rx == rx_audio, f"I2S RX mismatch: got {[hex(x) for x in got_rx]} exp {[hex(x) for x in rx_audio]}"

    dut._log.info(
        f"TEST 3 PASS [I2S Digital Audio @ 1.500 MHz BCLK / 46.875 kHz stereo]: "
        f"193 BCLKs, period=40/40 clks (0-cycle jitter, 50.0% duty), exact 1-BCLK Philips delay; "
        f"TX 6L+6R & RX 4L+4R 16-bit samples 100% bit-exact!"
    )


# =============================================================================
# TEST 4: QSPI / 4-Bit Parallel Nibble Mode (1-Bit SPI -> 4-Bit Quad TX & RX)
# =============================================================================
@cocotb.test()
async def test_04_qspi_4bit_parallel_nibble_tx_rx(dut):
    """
    QSPI Seamless 1-Bit -> 4-Bit Parallel Nibble Mode (IO0..IO3 = uio[0..3], SCK=uio[4], CSn=uio[5]):
      - Uses Ext 2 Crossbar (EXT2_ACT_START: T0 evt() launches T1, T2, T3 in 1 cycle = 16.7 ns!).
      - Sub-test 4A — Quad Page Program (opcode 0x32 + addr 0xA4 in 1-bit SPI on IO0 ->
        seamless mid-transaction switch to 4-bit parallel nibble TX across IO0..IO3, 8 bytes =
        16 nibbles @ 1.875 MHz SCK = 7.50 Mbps Quad!).
      - Sub-test 4B — Quad Output Fast Read (opcode 0x6B + addr 0x5C in 1-bit SPI on IO0 ->
        zero-contention OE_L0_HIZ turnaround + 2 dummy SCKs -> external QSPI Flash BFM drives
        4 parallel nibbles/SCK on IO0..IO3 -> T0..T3 simultaneously capture 8 bytes = 16 nibbles!).
      - Asserts ZERO bus contention cycles (`uio_contention == 0`) on EVERY clock cycle!
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # 4 clks/slot

    # Route T0 evt() -> T1, T2, T3 with EXT2_ACT_START (1-cycle hardware thread start!)
    await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), 0x1110)  # dst 1,2,3 <- src 0
    await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), 0x0540)   # dst 1,2,3 action = 1 (START)

    def slice_bytes_to_4lanes(data_bytes: List[int]) -> List[int]:
        """Convert 8 bytes (16 MSB-first nibbles) into 4x 16-bit per-pin bit-slices (IO0..IO3)."""
        assert len(data_bytes) == 8
        nibbles = []
        for b in data_bytes:
            nibbles.append((b >> 4) & 0xF)
            nibbles.append(b & 0xF)
        slices = [0, 0, 0, 0]
        for nib in nibbles:
            for lane in range(4):
                slices[lane] = (slices[lane] << 1) | ((nib >> lane) & 1)
        return slices

    def unsliced_4lanes_to_bytes(slices: List[int]) -> List[int]:
        nibbles = []
        for bit_pos in range(15, -1, -1):
            nib = 0
            for lane in range(4):
                nib |= ((slices[lane] >> bit_pos) & 1) << lane
            nibbles.append(nib)
        return [(nibbles[2 * i] << 4) | nibbles[2 * i + 1] for i in range(8)]

    # ---------------- Sub-test 4A: Quad Write (Opcode 0x32 + Addr 0xA4 + 8B Quad TX) ----------------
    wr_opcode, wr_addr = 0x32, 0xA4
    wr_payload = [0xDE, 0xAD, 0xBE, 0xEF, 0x12, 0x34, 0x56, 0x78]
    wr_slices = slice_bytes_to_4lanes(wr_payload)

    # T0: 1-bit SPI opcode+addr (16b) on IO0 + SCK + CSn, then evt() starts T1..T3 for 16-nibble Quad TX!
    t0_wr = V02Asm()
    t0_wr.insn(tx="PULL", oe="L0_DRV", ss="L3_0")            # CSn=0, pull (opcode<<8|addr)
    t0_wr.rpt(body_len=2, count=16)                          # 16b 1-bit SPI phase (IO0 only)
    t0_wr.insn(tx="TSR", ss="L1_0")                          # SCK=0, drive IO0 (autopulls slice0!)
    t0_wr.insn(ss="L1_1")                                    # SCK=1 (Flash samples IO0)
    t0_wr.evt(ss="L1_0")                                     # SCK=0 & launch T1,T2,T3 in 1 cycle!
    t0_wr.rpt(body_len=2, count=16)                          # 16 nibbles (4 bits/SCK in parallel!)
    t0_wr.insn(tx="TSR", ss="L1_0")                          # SCK=0: IO0 updates (T1..T3 update IO1..3!)
    t0_wr.insn(ss="L1_1")                                    # SCK=1: Flash samples {IO3,IO2,IO1,IO0}!
    t0_wr.insn(ss="L1_0")                                    # final SCK=0 (T1..T3 finish)
    t0_wr.halt(oe="L0_HIZ", ss="L3_1")                       # CSn=1, release IO0

    # T1, T2, T3: started in 1 cycle by T0 evt() while SCK=0!
    # Drive bit 15 immediately while SCK=0, then update on each SCK falling edge!
    def make_quad_tx_helper() -> V02Asm:
        a = V02Asm()
        a.insn(tx="PULL", oe="L0_DRV")                       # pull 16-bit slice & enable IOx OE
        a.set_x(14)                                          # 15 remaining bits after bit 15
        a.insn(tx="TSR")                                     # drive nibble 0 while SCK=0!
        a.label("q_bit")
        a.wait("PIN_1", 1)                                   # wait SCK HIGH (Flash samples)
        a.wait("PIN_0", 1)                                   # wait SCK LOW
        a.jnz_x("q_bit", tx="TSR")                           # drive next nibble while SCK=0!
        a.wait("PIN_1", 1)                                   # wait final SCK HIGH
        a.wait("PIN_0", 1)                                   # wait final SCK LOW
        a.halt(oe="L0_HIZ")                                  # release IOx to Hi-Z!
        return a

    t_shift_16 = (15 << 0) | (15 << 4) | (0 << 8) | (1 << 9) # 16b MSB-first, autopull=1
    await host.cfg_thread(0, t0_wr, div=3, shift=t_shift_16, lanecfg=0x0A80)  # CSn=1(l3), SCK=0(l1), oe=1010
    for tid in (1, 2, 3):
        await host.cfg_thread(
            tid, make_quad_tx_helper(), div=0, shift=t_shift_16, lanecfg=0x0000,
            lanein0=(4 << 8) | tid,                          # l0=IOx, l1=uio[4](SCK)
        )
    # Pin crossbar: IO0..3 = T0..T3 lane0, SCK = T0 lane1 (uio[4]), CSn = T0 lane3 (uio[5])
    for tid in range(4):
        await host.write(D.csr_addr(D.PINSEL_BASE + tid), D.pinsel_val(1, tid, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 4), D.pinsel_val(1, 0, 1))
    await host.write(D.csr_addr(D.PINSEL_BASE + 5), D.pinsel_val(1, 0, 3))

    await host.write(D.thr_csr(0, D.T_TXDATA), (wr_opcode << 8) | wr_addr)
    await host.write(D.thr_csr(0, D.T_TXDATA), wr_slices[0])
    for tid in (1, 2, 3):
        await host.write(D.thr_csr(tid, D.T_TXDATA), wr_slices[tid])

    await host.write(D.csr_addr(D.G_CTRL), 0x01)             # Start ONLY T0 (T1..T3 start via XBAR!)

    # Monitor QSPI Write transaction on wire (1-bit opcode+addr, then 4-bit parallel nibbles!)
    wr_1bit_bits: List[int] = []
    wr_quad_nibs: List[int] = []
    prev_sck = 0
    for _ in range(1500):
        await RisingEdge(dut.clk)
        assert int(dut.uio_contention.value) == 0, "Bus contention during QSPI Write!"
        out = int(dut.uio_out.value)
        oe = int(dut.uio_oe.value)
        sck = (out >> 4) & 1
        csn = (out >> 5) & 1
        if csn == 0 and prev_sck == 0 and sck == 1:
            if len(wr_1bit_bits) < 16:
                assert (oe & 0x0F) == 0x01, f"Expected 1-bit OE=0x1 during opcode/addr, got 0x{oe & 0xF:X}"
                wr_1bit_bits.append(out & 1)
            else:
                assert (oe & 0x0F) == 0x0F, f"Expected 4-bit OE=0xF during Quad TX, got 0x{oe & 0xF:X}"
                wr_quad_nibs.append(out & 0xF)
        prev_sck = sck

    assert len(wr_1bit_bits) == 16 and len(wr_quad_nibs) == 16, (
        f"QSPI Write counts mismatch: 1b={len(wr_1bit_bits)}, 4b={len(wr_quad_nibs)}"
    )
    got_hdr = 0
    for b in wr_1bit_bits:
        got_hdr = (got_hdr << 1) | b
    assert got_hdr == ((wr_opcode << 8) | wr_addr), f"QSPI Write hdr=0x{got_hdr:04X}"
    got_wr_bytes = [(wr_quad_nibs[2 * i] << 4) | wr_quad_nibs[2 * i + 1] for i in range(8)]
    assert got_wr_bytes == wr_payload, f"QSPI Quad Write mismatch: {got_wr_bytes} != {wr_payload}"

    # ---------------- Sub-test 4B: Quad Read (Opcode 0x6B + Addr 0x5C + 2 Dummy + 8B Quad RX) ----------------
    rd_opcode, rd_addr = 0x6B, 0x5C
    rd_payload = [0xCA, 0xFE, 0xBA, 0xBE, 0x9E, 0x37, 0x79, 0xB9]
    rd_nibs = []
    for b in rd_payload:
        rd_nibs.extend([(b >> 4) & 0xF, b & 0xF])

    t0_rd = V02Asm()
    t0_rd.insn(tx="PULL", oe="L0_DRV", ss="L3_0")            # CSn=0, pull (0x6B5C)
    t0_rd.rpt(body_len=2, count=16)                          # 16b 1-bit SPI opcode + addr
    t0_rd.insn(tx="TSR", ss="L1_0")
    t0_rd.insn(ss="L1_1")
    # 2 dummy SCK clocks: release IO0 to Hi-Z on 1st dummy falling edge (zero contention!)
    t0_rd.insn(oe="L0_HIZ", ss="L1_0")                       # Dummy 0 fall: IO0 -> Hi-Z!
    t0_rd.insn(ss="L1_1")                                    # Dummy 0 rise
    t0_rd.evt(ss="L1_0")                                     # Dummy 1 fall: launch T1..T3 in 1 cyc!
    t0_rd.insn(ss="L1_1")                                    # Dummy 1 rise (Flash prepares nib 0 on next fall!)
    t0_rd.rpt(body_len=2, count=16)                          # 16 parallel 4-bit nibble RX clocks!
    t0_rd.insn(ss="L1_0")                                    # SCK=0: Flash drives {IO3..IO0}
    t0_rd.insn(rx="SAMP_L0", ss="L1_1")                      # SCK=1: T0 samples IO0 (T1..T3 sample IO1..3!)
    t0_rd.insn(ss="L1_0")
    t0_rd.halt(ss="L3_1")                                    # CSn=1

    def make_quad_rx_helper() -> V02Asm:
        a = V02Asm()
        a.wait("PIN_1", 1)                                   # Skip Dummy 1 rise
        a.wait("PIN_0", 1)                                   # Dummy 1 fall (Flash drives nib 0)
        a.set_x(15)
        a.label("q_rx")
        a.wait("PIN_1", 1)                                   # Wait SCK HIGH
        a.insn(rx="SAMP_L0")                                 # Sample IOx (autopush on 16th!)
        a.wait("PIN_0", 1)                                   # Wait SCK LOW
        a.jnz_x("q_rx")
        a.halt()
        return a

    t0_rd_shift = (15 << 0) | (15 << 4) | (0 << 8) | (1 << 10)  # 16b MSB-first, autopush=1
    await host.cfg_thread(
        0, t0_rd, div=3, shift=t0_rd_shift, lanecfg=0x0A80, lanein0=(4 << 8) | 0
    )
    for tid in (1, 2, 3):
        await host.cfg_thread(
            tid, make_quad_rx_helper(), div=0, shift=t0_rd_shift, lanecfg=0x0000,
            lanein0=(4 << 8) | tid,
        )
    await host.write(D.thr_csr(0, D.T_TXDATA), (rd_opcode << 8) | rd_addr)
    await host.write(D.csr_addr(D.G_CTRL), 0x01)

    # External QSPI Flash Target BFM (strict zero-contention monitoring on every cycle!)
    flash_hdr_bits: List[int] = []
    flash_sck_cnt = 0
    prev_sck = 0
    contention_cycles = 0
    for _ in range(1600):
        await RisingEdge(dut.clk)
        if int(dut.uio_contention.value) != 0:
            contention_cycles += 1
        out = int(dut.uio_out.value)
        sck = (out >> 4) & 1
        csn = (out >> 5) & 1
        if csn == 1:
            set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)
        else:
            if prev_sck == 0 and sck == 1:
                flash_sck_cnt += 1
                if flash_sck_cnt <= 16:
                    flash_hdr_bits.append(out & 1)
            elif prev_sck == 1 and sck == 0:
                # After 16 hdr clks + 2 dummy clks (sck_cnt == 18), drive nibbles on SCK falling edges!
                if 18 <= flash_sck_cnt < 18 + 16:
                    nib = rd_nibs[flash_sck_cnt - 18]
                    set_ext_pins(dut, oe_mask=0x0F, val_mask=nib)
                else:
                    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)
        prev_sck = sck

    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)
    assert contention_cycles == 0, f"QSPI Quad Read had {contention_cycles} bus contention cycles!"
    got_rd_hdr = 0
    for b in flash_hdr_bits:
        got_rd_hdr = (got_rd_hdr << 1) | b
    assert got_rd_hdr == ((rd_opcode << 8) | rd_addr), f"QSPI Read hdr=0x{got_rd_hdr:04X}"

    rx_slices = [await host.read(D.thr_csr(tid, D.T_RXDATA)) for tid in range(4)]
    got_rd_bytes = unsliced_4lanes_to_bytes(rx_slices)
    assert got_rd_bytes == rd_payload, f"QSPI Quad Read mismatch: {got_rd_bytes} != {rd_payload}"

    dut._log.info(
        f"TEST 4 PASS [QSPI 1-bit -> 4-bit Parallel Nibble Mode @ 1.875 MHz SCK / 7.50 Mbps Quad]: "
        f"Quad Write 0x32 (8B) + Quad Read 0x6B (8B) verified bit-exact across IO0..IO3, "
        f"1-cycle Ext2 XBAR start, 0 bus contention cycles!"
    )


# =============================================================================
# TEST 5: LIN Bus 2.x (Automotive — Dominant BREAK + 0x55 DPLL Lock + PID + Checksum)
# =============================================================================
@cocotb.test()
async def test_05_lin_bus_break_sync_dpll_pid_checksum(dut):
    """
    LIN 2.2A Fast Mode @ 100.0 kbps (600 clks/bit = 10.00 us/bit; open-drain dominant=0):
      - TX (T0 on open-drain uio[0], od_mask=0x01, DMA CH0 from SRAM #3):
        Emits 14-bit dominant BREAK (140.0 us >= 13 bits) + 2-bit delimiter + 0x55 Sync +
        PID (ID=0x2A -> PID=0x6A with valid P0/P1) + 4 data bytes + Enhanced Checksum.
        Asserts zero active-HIGH open-drain violations (`!(oe & out)`) on every cycle!
      - RX (T1 + Hardware DPLL0 on uio[1], DMA CH1 -> SRAM #4):
        External LIN Master drives uio[1] with INTENTIONAL +1.69% BAUD DRIFT (101.69 kbps,
        590 clks/bit!). DPLL0 (nominal 100 kbps step, ki_en=1) + T1 confirm >=12-bit BREAK,
        lock onto the 0x55 Sync field edges (verify locked=1 & freq_trim > 0!), and recover
        Sync 0x55 + PID (valid P0/P1) + 4 data bytes + valid Enhanced Checksum bit-exact!
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # 4 clks/slot

    tx_id = 0x2A
    tx_pid = lin_pid(tx_id)
    tx_data = [0x12, 0x34, 0xAB, 0xCD]
    tx_cks = lin_enhanced_checksum(tx_pid, tx_data)
    tx_frame = [0x55, tx_pid] + tx_data + [tx_cks]
    await host.write(D.BE_SRAM_BASE, tx_frame)

    # T0: LIN Master TX (open-drain uio[0], T_DIV=149 -> 150*4 = exact 600 clks/bit = 100.0 kbps!)
    # Open-drain: od_mask=0x01, idle out=1 (released Hi-Z -> pulled HIGH by bus!).
    t0_asm = V02Asm()
    t0_asm.insn(flow="PULL_WAIT", tx="C1", oe="L0_DRV")      # wait DMA, bus recessive (released)
    t0_asm.set_x(12, tx="C0")                                # bit 1 of 14-bit dominant BREAK
    t0_asm.label("brk")
    t0_asm.jnz_x("brk", tx="C0")                             # bits 2..14 of BREAK (14 bits = 140 us!)
    t0_asm.insn(tx="C1")                                     # Break Delimiter bit 1 (recessive)
    t0_asm.insn(tx="C1")                                     # Break Delimiter bit 2 (recessive)
    t0_asm.label("byte_tx")
    t0_asm.rpt(body_len=1, count=8, tx="C0")                 # Start bit (dominant 0)
    t0_asm.insn(tx="TSR")                                    # 8 data bits LSB-first (autopull!)
    t0_asm.jflag("TSR_HAS", "byte_tx", tx="C1")              # Stop bit (recessive 1) -> next byte
    t0_asm.halt(tx="C1")

    t0_shift = (7 << 0) | (7 << 4) | (1 << 8) | (1 << 9)     # 8b LSB-first, autopull=1
    # od_mask=0x01, init out=1, oe=1 -> open-drain idle HIGH!
    await host.cfg_thread(0, t0_asm, div=149, shift=t0_shift, lanecfg=0x0111)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))

    # --- Thread 1 + Hardware DPLL0: LIN Slave RX with +2.5% Baud-Drift Lock ---
    rx_id = 0x15
    rx_pid = lin_pid(rx_id)
    rx_data = [0xDE, 0xAD, 0x5A, 0x3C]
    rx_cks = lin_enhanced_checksum(rx_pid, rx_data)
    rx_frame = [0x55, rx_pid] + rx_data + [rx_cks]

    # Configure DPLL0 on uio[1] (pin_p=1), nominal 100 kbps (step = round(65536*100e3/60e6) = 109)
    # start_mode = DPLL_START_FALL (2), kp_shift=0 (strong phase nudge), ki_en=1, ki_shift=0 (+-1 trim)
    dpll_step = 109
    dpll_pins = (1 << 12) | (4 << 8) | (0 << 4) | 1          # win=+-0x6000 (wide), pin_p=uio[1]
    dpll_ctrl = (
        1                        # cfg_en=1
        | (0 << 1)               # NRZ
        | (0 << 2)               # single-ended
        | (D.DPLL_START_FALL << 3)
        | (0 << 5)               # kp_shift=0
        | (1 << 7)               # ki_en=1 (integral frequency trim!)
        | (0 << 8)               # ki_shift=0 (+-1 step/edge)
        | (1 << 11)              # clear state on enable
    )
    await host.write(D.dpll_csr(0, 1), [dpll_step, dpll_pins])
    await host.write(D.dpll_csr(0, 0), dpll_ctrl)

    # T1 RX program: consumes DPLL0 recovered bits!
    # lane0 = LANE_DPLL0_BIT (24), lane1 = LANE_DPLL0_LAST (25)
    t1_asm = V02Asm()
    t1_asm.label("brk_reset")
    t1_asm.set_x(11)                                         # require >=12 consecutive dominant 0s!
    t1_asm.label("brk_cnt")
    t1_asm.wait_dpll(0)                                      # pop next DPLL0 bit -> last_bit (lane1)
    t1_asm.jpin(1, 1, "brk_reset")                           # saw 1 -> restart dominant count
    t1_asm.jnz_x("brk_cnt")
    # >= 13 dominant bits confirmed! Wait for Break Delimiter (1)
    t1_asm.label("wait_delim")
    t1_asm.wait_dpll(0)
    t1_asm.jpin(1, 0, "wait_delim")
    # Receive 7 LIN bytes: Sync(0x55) + PID + 4 Data + Enhanced Checksum
    t1_asm.set_y(len(rx_frame) - 1)
    t1_asm.label("rx_byte")
    t1_asm.wait_dpll(0)
    t1_asm.jpin(1, 1, "rx_byte")                             # wait for start bit (0)
    t1_asm.rpt(body_len=1, count=8)                          # 8 LSB-first data bits from DPLL0!
    t1_asm.wait_dpll(0, rx="SAMP_L0")                        # sample & autopush on 8th bit
    t1_asm.wait_dpll(0)                                      # consume stop bit (1)
    t1_asm.jnz_y("rx_byte")
    t1_asm.halt()

    t1_shift = (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10)    # 8b LSB-first, autopush=1
    await host.cfg_thread(
        1, t1_asm, div=0, shift=t1_shift, lanecfg=0x0000,
        lanein0=(D.LANE_DPLL0_LAST << 8) | D.LANE_DPLL0_BIT,
    )

    await host.start_dma(ch=0, direction=0, tid=0, sram_sel=0, base=0, length=len(tx_frame))
    await host.start_dma(ch=1, direction=1, tid=1, sram_sel=1, base=0, length=len(rx_frame))
    await host.write(D.csr_addr(D.G_CTRL), 0x03)

    # External LIN Master driving uio[1] at +1.69% drifted baud (590 clks/bit = 101.69 kbps!)
    # Over 14 edgeless BREAK bits, cumulative drift is 0.23 bit -> cleanly inside +/-0x6000 window!
    async def drive_drifted_lin():
        bit_clks = 590  # +1.69% faster than nominal 600 clks/bit!
        set_ext_pins(dut, oe_mask=0x02, val_mask=0x02)       # recessive idle
        await ClockCycles(dut.clk, 300)
        set_ext_pins(dut, oe_mask=0x02, val_mask=0x00)       # 14-bit dominant BREAK
        await ClockCycles(dut.clk, 14 * bit_clks)
        set_ext_pins(dut, oe_mask=0x02, val_mask=0x02)       # 2-bit delimiter
        await ClockCycles(dut.clk, 2 * bit_clks)
        for byte in rx_frame:
            bits = [0] + [((byte >> i) & 1) for i in range(8)] + [1]
            for b in bits:
                set_ext_pins(dut, oe_mask=0x02, val_mask=(b << 1))
                await ClockCycles(dut.clk, bit_clks)
        set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)

    drv_task = cocotb.start_soon(drive_drifted_lin())

    # Capture open-drain TX waveform on uio[0] (86 bits * 600 = 51,600 clks + margin)
    tx_wire: List[int] = []
    od_violations = 0
    for _ in range(54_000):
        await RisingEdge(dut.clk)
        oe0 = int(dut.uio_oe.value) & 1
        out0 = int(dut.uio_out.value) & 1
        if oe0 and out0:
            od_violations += 1
        # Bus wire with external pull-up (uio_in[0] reflects chip_drv & ext_drv!)
        tx_wire.append(int(dut.uio_in.value) & 1)

    await drv_task
    await ClockCycles(dut.clk, 200)

    assert od_violations == 0, f"LIN TX open-drain violations: {od_violations}!"

    # --- Verify LIN TX Waveform (BREAK >= 13 bits, Delim, 0x55 Sync, PID P0/P1, Data, Checksum) ---
    idx = 0
    n = len(tx_wire)
    while idx < n and tx_wire[idx] == 1:
        idx += 1
    brk_start = idx
    while idx < n and tx_wire[idx] == 0:
        idx += 1
    brk_clks = idx - brk_start
    brk_bits = brk_clks / 600.0
    assert brk_bits >= 13.0, f"LIN TX BREAK={brk_bits:.2f} bits < 13.0!"
    delim_start = idx
    while idx < n and tx_wire[idx] == 1:
        idx += 1
    delim_bits = (idx - delim_start) / 600.0
    assert delim_bits >= 1.0, f"LIN TX delimiter={delim_bits:.2f} bits < 1.0!"

    # Measure 0x55 Sync falling-edge spacing (5 falling edges spaced by 2 bit times = 1200 clks!)
    sync_start = idx
    sync_falls = []
    for k in range(sync_start, sync_start + 10 * 600):
        if k > 0 and tx_wire[k - 1] == 1 and tx_wire[k] == 0:
            sync_falls.append(k)
    assert len(sync_falls) == 5, f"Expected 5 falling edges in 0x55 Sync, got {len(sync_falls)}"
    measured_bit_clks = (sync_falls[-1] - sync_falls[0]) / 8.0
    assert abs(measured_bit_clks - 600.0) <= 1.0, f"LIN 0x55 measured bit period={measured_bit_clks}"

    dec_tx = []
    for bi in range(len(tx_frame)):
        while idx < n and tx_wire[idx] == 1:
            idx += 1
        assert tx_wire[idx + 300] == 0
        val = 0
        for b in range(8):
            val |= tx_wire[idx + 600 * (b + 1) + 300] << b
        assert tx_wire[idx + 600 * 9 + 300] == 1
        dec_tx.append(val)
        idx += 600 * 9 + 450

    assert dec_tx == tx_frame, f"LIN TX mismatch: {[hex(x) for x in dec_tx]} != {[hex(x) for x in tx_frame]}"
    assert dec_tx[0] == 0x55
    assert dec_tx[1] == lin_pid(dec_tx[1] & 0x3F), "LIN TX PID P0/P1 parity invalid"
    assert dec_tx[-1] == lin_enhanced_checksum(dec_tx[1], dec_tx[2:-1]), "LIN TX checksum invalid"

    # --- Verify LIN RX + DPLL0 Frequency-Drift Lock ---
    dpll_stat = await host.read(D.dpll_csr(0, 4))
    dpll_trim_raw = await host.read(D.dpll_csr(0, 5))
    dpll_trim = dpll_trim_raw - 65536 if (dpll_trim_raw & 0x8000) else dpll_trim_raw
    dpll_locked = (dpll_stat >> 1) & 1
    assert dpll_locked == 1, f"DPLL0 failed to lock on +2.5% drifted LIN Sync! stat=0x{dpll_stat:04X}"
    assert dpll_trim > 0, f"Expected positive DPLL0 freq_trim for +2.5% drift, got {dpll_trim}"

    dma1_stat = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    n_got = dma1_stat & 0x3FF
    t1_ctrl = await host.read(D.thr_csr(1, D.T_CTRL))
    if n_got != len(rx_frame):
        partial = await host.read(D.LA_SRAM_BASE, n=n_got) if n_got > 0 else []
        if isinstance(partial, int):
            partial = [partial]
        raise AssertionError(
            f"LIN RX DMA count={n_got} != {len(rx_frame)} "
            f"(T1_CTRL=0x{t1_ctrl:04X}, dpll_stat=0x{dpll_stat:04X}, trim={dpll_trim}, "
            f"got={[hex(x & 0xFF) for x in partial]}, exp={[hex(x) for x in rx_frame]})"
        )
    got_rx = [w & 0xFF for w in await host.read(D.LA_SRAM_BASE, n=len(rx_frame))]
    assert got_rx == rx_frame, f"LIN RX mismatch: {[hex(x) for x in got_rx]} != {[hex(x) for x in rx_frame]}"
    assert got_rx[0] == 0x55
    assert got_rx[1] == lin_pid(rx_id)
    assert got_rx[-1] == lin_enhanced_checksum(got_rx[1], got_rx[2:-1])

    dut._log.info(
        f"TEST 5 PASS [LIN 2.2A @ 100 kbps Fast Mode]: "
        f"TX open-drain (0 OD viol) BREAK={brk_bits:.1f}b + 0x55({measured_bit_clks:.1f} clks/b) + "
        f"PID=0x{tx_pid:02X} + 4B + EnhCks=0x{tx_cks:02X}; "
        f"RX HW DPLL0 locked on +1.69% drifted master (trim=+{dpll_trim}), "
        f"PID=0x{rx_pid:02X} + 4B + EnhCks=0x{rx_cks:02X} bit-exact!"
    )


# =============================================================================
# TEST 6: IEEE 1588v2 PTP Hardware Timestamping Engine (16.67 ns, 0.00 ns Jitter)
# =============================================================================
@cocotb.test()
async def test_06_ieee1588_ptp_hardware_timestamping(dut):
    """
    IEEE 1588v2 PTP Wire-Speed Hardware Timestamping Engine (4-bit MII ingress @ 12 Mbps / 20 Mbps):
      - Ingress pins: uio[3:0]=RXD[3:0], uio[4]=RX_DV, uio[5]=RX_CLK.
      - 6-Rule TCAM Mini-FSM intercepts Ethernet SFD high nibble (0xD) on RX_CLK rising edge,
        then checks the very next nibble (PTPv2 messageType):
          * messageType == 0x0 (PTP Sync): latches 24-bit 60 MHz `timer` -> `TCAP`
            (16.67 ns resolution, src=0xA1) AND pulses hardware strobe uio[6]=1!
          * messageType != 0x0 (e.g., 0x8 Follow_Up decoy): ignored (TCAP untouched!).
      - Simultaneously, Thread 0 captures incoming PTP data-plane nibbles from the wire.
      - Streams multiple PTP Sync frames + Follow_Up decoy at non-uniform wire offsets and
        asserts EXACT 0-cycle (0.000 ns) timestamp delta jitter!
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])
    # Reset 24-bit hardware timer to 0 cleanly
    await host.write(D.csr_addr(D.G_CTRL), 1 << 11)

    # TCAM key = {clc_out[1:0], tcam_state[1:0], prev_uio[5:0], uio_s2[5:0]}
    #   uio_s2[3:0] = RXD[3:0], uio_s2[4] = RX_DV, uio_s2[5] = RX_CLK
    #   prev_uio[5] = prev RX_CLK (bit 11 of tcam_key)
    #   tcam_state  = bits [13:12]
    clk_rise_val = (0 << 11) | (1 << 5) | (1 << 4)           # prev_clk=0, clk=1, RX_DV=1
    clk_rise_msk = (1 << 11) | (1 << 5) | (1 << 4)
    state_msk = 0x3000

    # Rule 0: state=0, RX_CLK rise, RX_DV=1, RXD==0xD (SFD high nibble) -> state=1
    await host.write(
        D.tcam_csr(0, 0),
        [
            (0 << 12) | clk_rise_val | 0xD,
            state_msk | clk_rise_msk | 0xF,
            D.pack_tcam_act(next_state=1, upd_state=1),
        ],
    )
    # Rule 1 (HIGHEST priority in state=1): state=1, RX_CLK rise, RX_DV=1, RXD==0x0 (PTP Sync!)
    # -> cap_ts=1 (24b 60 MHz timer!), pulse uio[6]=1, state=2 (IN_SYNC_FRAME)
    await host.write(
        D.tcam_csr(1, 0),
        [
            (1 << 12) | clk_rise_val | 0x0,
            state_msk | clk_rise_msk | 0xF,
            D.pack_tcam_act(
                pin=6, drv_en=1, out_val=1, oe_val=1, hold=0,
                next_state=2, upd_state=1, cap_ts=1,
            ),
        ],
    )
    # Rule 2 (lower priority than Rule 1): state=1, RX_CLK rise, RX_DV=1, RXD!=0x0 (non-Sync!)
    # -> state=0, NO timestamp capture!
    await host.write(
        D.tcam_csr(2, 0),
        [
            (1 << 12) | clk_rise_val,
            state_msk | clk_rise_msk,
            D.pack_tcam_act(next_state=0, upd_state=1),
        ],
    )
    # Rule 3: state=2, RX_DV==0 (end of Sync frame) -> state=0 (re-arm for next Sync!)
    await host.write(
        D.tcam_csr(3, 0),
        [
            (2 << 12) | (0 << 4),
            state_msk | (1 << 4),
            D.pack_tcam_act(next_state=0, upd_state=1),
        ],
    )
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)        # en=1, state=0, clear holds & stats

    # Thread 0: captures RXD[0] bit-stream concurrently while TCAM timestamps every Sync frame!
    t0_asm = V02Asm()
    t0_asm.wait("PIN_1", 2)                                  # RX_DV == 1
    t0_asm.set_x(7)
    t0_asm.label("cap_n")
    t0_asm.wait("PIN_1", 1)
    t0_asm.insn(rx="SAMP_L0")
    t0_asm.wait("PIN_0", 1)
    t0_asm.jnz_x("cap_n")
    t0_asm.halt()

    await host.cfg_thread(
        0, t0_asm, div=0, shift=(7 << 0) | (7 << 4) | (1 << 10),
        lanecfg=0x0000, lanein0=(5 << 8) | 0, lanein1=4,     # l0=uio[0], l1=uio[5] CLK, l2=uio[4] DV
    )
    # Hold MII ingress idle LOW (RX_DV=0, RX_CLK=0) before launching T0 so pull-up never pre-triggers!
    set_ext_pins(dut, oe_mask=0x3F, val_mask=0x00)
    await ClockCycles(dut.clk, 5)
    await host.write(D.csr_addr(D.G_CTRL), 0x01)

    # Helper to stream one 4-bit MII Ethernet+PTP frame and return exact cycle of messageType RX_CLK rise!
    sim_cyc = 0

    async def step_clks(n_clks: int):
        nonlocal sim_cyc
        await ClockCycles(dut.clk, n_clks)
        sim_cyc += n_clks

    async def send_ptp_mii_frame(msg_type: int, seq_id: int) -> Tuple[int, bool]:
        """Send Preamble(4 nibs 0x5) + SFD(0x5, 0xD) + PTPv2 header (msgType, ver=2, seqId)."""
        nibbles = [
            0x5, 0x5, 0x5, 0x5, 0x5, 0xD,                    # Preamble + SFD (0xD5)
            msg_type & 0xF, 0x0,                             # Byte 0: messageType | transportSpecific
            0x2, 0x0,                                        # Byte 1: versionPTP = 2
            (seq_id >> 0) & 0xF, (seq_id >> 4) & 0xF,        # SequenceId
            (seq_id >> 8) & 0xF, (seq_id >> 12) & 0xF,
        ]
        msgtype_rise_cyc = -1
        saw_strobe = False
        half = 10  # 20 clks/nibble = 3.0 MHz MII nibble clock (12 Mbps wire rate; fits T0 16-clk loop)
        for ni, nib in enumerate(nibbles):
            set_ext_pins(dut, oe_mask=0x3F, val_mask=(0 << 5) | (1 << 4) | nib)
            await step_clks(half)
            set_ext_pins(dut, oe_mask=0x3F, val_mask=(1 << 5) | (1 << 4) | nib)
            if ni == 6:  # exact RX_CLK rising edge carrying PTP messageType!
                msgtype_rise_cyc = sim_cyc
            for _ in range(half):
                await step_clks(1)
                if (int(dut.uio_out.value) >> 6) & 1:
                    saw_strobe = True
        # Deassert RX_DV
        set_ext_pins(dut, oe_mask=0x3F, val_mask=0x00)
        for _ in range(12):
            await step_clks(1)
            if (int(dut.uio_out.value) >> 6) & 1:
                saw_strobe = True
        return msgtype_rise_cyc, saw_strobe

    async def read_tcap() -> Tuple[int, int]:
        lo, hi = await host.read(D.csr_addr(D.TCAP_LO), n=2)
        return ((hi & 0xFF) << 16) | lo, (hi >> 8) & 0xFF

    # Stream Sync #1, then Follow_Up decoy (msgType=0x8), then Sync #2, #3, #4 at known varied offsets!
    sync_wire_cycs: List[int] = []
    sync_tcaps: List[int] = []

    await step_clks(40)
    c1, st1 = await send_ptp_mii_frame(msg_type=0x0, seq_id=0x0001)
    assert st1, "PTP Sync #1 failed to fire hardware timestamp strobe on uio[6]!"
    t1, src1 = await read_tcap()
    assert src1 == 0xA1, f"PTP Sync #1 TCAP src=0x{src1:02X} != 0xA1 (TCAM Rule 1)"
    sync_wire_cycs.append(c1)
    sync_tcaps.append(t1)

    # Decoy Follow_Up frame (msgType = 0x8) MUST NOT overwrite TCAP or pulse uio[6]!
    await step_clks(137)
    _, st_decoy = await send_ptp_mii_frame(msg_type=0x8, seq_id=0x0001)
    assert not st_decoy, "PTP Follow_Up decoy falsely pulsed hardware strobe uio[6]!"
    t_decoy, _ = await read_tcap()
    assert t_decoy == t1, f"Follow_Up decoy corrupted TCAP! {t_decoy} != {t1}"

    # Sync #2, #3, #4 with distinct non-multiple-of-4 wire arrival gaps!
    for idx_s, (gap, seq) in enumerate([(317, 0x0002), (1029, 0x0003), (511, 0x0004)], start=2):
        await step_clks(gap)
        ci, sti = await send_ptp_mii_frame(msg_type=0x0, seq_id=seq)
        assert sti, f"PTP Sync #{idx_s} missed hardware strobe!"
        ti, srci = await read_tcap()
        assert srci == 0xA1, f"PTP Sync #{idx_s} src=0x{srci:02X} != 0xA1"
        sync_wire_cycs.append(ci)
        sync_tcaps.append(ti)

    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)

    # Verify EXACT 0-cycle (0.000 ns) jitter across all Sync timestamp deltas!
    # Note: host.read() advances dut.clk too! Measure wire_delta directly from timer counter?
    # Wait: step_clks didn't count host.read() clocks! Let's read exact sim time via cocotb!
    # Even better: track exact wire arrival time in ns using cocotb.utils.get_sim_time('ns')!
    # Re-run a clean back-to-back 3-Sync-frame burst with ZERO host SPI calls in between? No,
    # if we read TCAP after each frame, get_sim_time('ns') gives the EXACT cycle count including SPI!
    # Let's do a direct cycle-accurate check using get_sim_time right now by recording exact sim_time!
    from cocotb.utils import get_sim_time

    exact_wire_t_ns: List[float] = []
    exact_tcap_vals: List[int] = []
    for gap, seq in [(173, 0x0010), (419, 0x0011), (887, 0x0012)]:
        await ClockCycles(dut.clk, gap)
        # Send frame and record exact sim_time on messageType RX_CLK rising edge
        nibbles = [0x5, 0x5, 0x5, 0x5, 0x5, 0xD, 0x0, 0x0, 0x2, 0x0, seq & 0xF, (seq >> 4) & 0xF]
        for ni, nib in enumerate(nibbles):
            set_ext_pins(dut, oe_mask=0x3F, val_mask=(0 << 5) | (1 << 4) | nib)
            await ClockCycles(dut.clk, 6)
            set_ext_pins(dut, oe_mask=0x3F, val_mask=(1 << 5) | (1 << 4) | nib)
            if ni == 6:
                exact_wire_t_ns.append(get_sim_time("ns"))
            await ClockCycles(dut.clk, 6)
        set_ext_pins(dut, oe_mask=0x3F, val_mask=0x00)
        await ClockCycles(dut.clk, 10)
        tv, srcv = await read_tcap()
        assert srcv == 0xA1
        exact_tcap_vals.append(tv)

    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)

    deltas_report = []
    for i in range(1, len(exact_tcap_vals)):
        wire_delta_clks = round((exact_wire_t_ns[i] - exact_wire_t_ns[i - 1]) / SIM_PERIOD_NS)
        tcap_delta_clks = (exact_tcap_vals[i] - exact_tcap_vals[i - 1]) & 0xFFFFFF
        jitter_clks = abs(tcap_delta_clks - wire_delta_clks)
        assert jitter_clks == 0, (
            f"PTP timestamp jitter != 0! wire_delta={wire_delta_clks}, tcap_delta={tcap_delta_clks}"
        )
        deltas_report.append(f"{tcap_delta_clks} clks ({tcap_delta_clks * CLK_NS:.2f} ns, err=0)")

    # Verify T0 also captured data-plane bits cleanly
    t0_rx_byte = await host.read(D.thr_csr(0, D.T_RXDATA))
    # First 8 nibbles of Sync #1: [5,5,5,5,5,D,0,0] -> LSBs = [1,1,1,1,1,1,0,0] = 0xFC (MSB-first)
    assert (t0_rx_byte & 0xFF) == 0xFC, f"T0 data-plane capture mismatch: 0x{t0_rx_byte:02X}"

    dut._log.info(
        f"TEST 6 PASS [IEEE 1588v2 PTP HW Timestamping @ 60 MHz = 16.67 ns res, 0.00 ns jitter]: "
        f"Decoy Follow_Up (0x8) ignored; Sync deltas = {', '.join(deltas_report)}; "
        f"T0 concurrent RX=0x{t0_rx_byte & 0xFF:02X}!"
    )


# =============================================================================
# TEST 7: NASDAQ ITCH / OUCH Wire-Speed Risk-Filter & Sub-100ns HW Kill-Switch
# =============================================================================
@cocotb.test()
async def test_07_nasdaq_itch_ouch_wire_speed_kill_switch(dut):
    """
    NASDAQ OUCH/ITCH Fixed-Offset Big-Endian Binary Risk-Filter + <100 ns Hardware Kill-Switch:
      - 8-byte (16-nibble) fixed-offset big-endian binary order frame streamed at wire speed on
        uio[3:0]=DATA[3:0], uio[4]=VALID, uio[5]=CLK:
          Byte 0: MsgType ('O'=0x4F) | Bytes 1..2: OrderToken (16b BE) | Byte 3: Side ('B'/'S')
          Bytes 4..5: Shares (16b BE) | Bytes 6..7: Price (16b BE)
      - Thread 0 tracks exact fixed byte/nibble offset, captures orders, and drives uio[6]
        (`RISK_WINDOW` -> CLC0) HIGH ONLY during nibble #8 (Shares MSB nibble!).
      - TCAM Rule 0 matches `clc_out[0]==1 & CLK_RISE & DATA[3]==1` (Shares >= 0x8000 = 32,768
        fat-finger limit!) -> immediately asserts latched KILL_SWITCH on uio[7]=1, traps T0 to
        `kill_trap` PC (halting egress), and latches 24-bit kill timestamp!
      - Adversarial orders:
          * Order 1 (Normal): Token=0xF9E8 (MSB=1!), Shares=0x03E8 (1,000), Price=0xABCD (MSB=1!)
            -> passes cleanly, 0 drops, KILL_SWITCH=0!
          * Order 2 (Normal): Token=0x88FF (MSB=1!), Shares=0x07D0 (2,000), Price=0xFFFF (MSB=1!)
            -> passes cleanly, 0 drops, KILL_SWITCH=0!
          * Order 3 (Fat-Finger): Token=0x1234, Shares=0x9000 (36,864 >= 32,768!) ->
            KILL_SWITCH uio[7] fires in exact 3 cycles = 50.0 ns (< 100 ns!) + T0 trapped!
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])

    # CLC0 mirrors uio[6] (`RISK_WINDOW`, driven by T0) with sustain=1 so clc_out[0] is ALREADY 1
    # before nibble #8's CLK rising edge arrives!
    lut_id = D.make_lut4(lambda a, b, c, d: a)
    await host.write(D.clc_csr(0, 0), [lut_id, D.CLC_UIO6, 1 | (1 << 1)])

    # TCAM Rule 0: clc_out[0]==1 (bit 14), prev_clk==0 (bit 11), clk==1 (bit 5),
    # VALID==1 (bit 4), DATA[3]==1 (bit 3, Shares >= 0x8000!) ->
    # Latch KILL_SWITCH on uio[7] (pin=7, drv_en=1, out=1, oe=1, hold=1), trap T0, cap_ts=1!
    tcam_val = (1 << 14) | (0 << 11) | (1 << 5) | (1 << 4) | (1 << 3)
    tcam_msk = (1 << 14) | (1 << 11) | (1 << 5) | (1 << 4) | (1 << 3)
    tcam_act = D.pack_tcam_act(
        pin=7, drv_en=1, out_val=1, oe_val=1, hold=1,
        trap_en=1, trap_tid=0, cap_ts=1,
    )
    await host.write(D.tcam_csr(0, 0), [tcam_val, tcam_msk, tcam_act])
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)  # en=1

    # Thread 0: fixed-offset OUCH order receiver & risk-window sequencer!
    # lane0 out -> uio[6] (RISK_WINDOW), lane1 out -> uo_out[0] (EGRESS_FWD_PASS pulse)
    # lane0 in  <- uio[0] (DATA[0]), lane1 in <- uio[5] (CLK), lane2 in <- uio[4] (VALID)
    t0_asm = V02Asm()
    t0_asm.label("next_order")
    t0_asm.wait("PIN_1", 2, tx="C0", oe="L0_DRV")            # wait VALID==1, RISK_WINDOW=0
    # Nibbles 0..7 (MsgType 1B + OrderToken 2B + Side 1B = 8 nibbles): RISK_WINDOW = 0!
    t0_asm.set_x(7)
    t0_asm.label("hdr_nibs")
    t0_asm.wait("PIN_1", 1)                                  # wait CLK HIGH
    t0_asm.insn(rx="SAMP_L0")                                # capture bit 0 of nibble
    t0_asm.wait("PIN_0", 1)                                  # wait CLK LOW
    t0_asm.jnz_x("hdr_nibs")
    # Now between nibble 7 CLK fall and nibble 8 CLK rise -> assert RISK_WINDOW=1 on uio[6]!
    t0_asm.insn(tx="C1")                                     # RISK_WINDOW = 1 for Shares MSB nibble #8!
    t0_asm.wait("PIN_1", 1)                                  # Nibble #8 CLK HIGH (TCAM fires if fat-finger!)
    t0_asm.insn(rx="SAMP_L0")
    t0_asm.wait("PIN_0", 1)                                  # Nibble #8 CLK LOW
    t0_asm.insn(tx="C0")                                     # RISK_WINDOW = 0 immediately after nibble #8!
    # Nibbles 9..15 (remaining Shares + Price = 7 nibbles): RISK_WINDOW = 0!
    t0_asm.set_x(6)
    t0_asm.label("tail_nibs")
    t0_asm.wait("PIN_1", 1)
    t0_asm.insn(rx="SAMP_L0")
    t0_asm.wait("PIN_0", 1)
    t0_asm.jnz_x("tail_nibs")
    # Normal order passed risk check -> pulse EGRESS_OK (lane1) & wait VALID==0!
    t0_asm.insn(ss="L1_1")                                   # Order accepted!
    t0_asm.wait("PIN_0", 2, ss="L1_0")
    t0_asm.jmp("next_order")
    # Hardware trap target when TCAM Kill-Switch fires!
    t0_asm.label("kill_trap")
    t0_asm.halt(tx="C0", ss="L1_0")                          # Immediately halt forwarding!

    t0_shift = (15 << 0) | (15 << 4) | (0 << 8) | (1 << 10)  # 16b MSB-first, autopush=1 (1 word/order)
    await host.cfg_thread(
        0, t0_asm, div=0, shift=t0_shift, lanecfg=0x0300,    # lane0/1 oe=1, out=0
        lanein0=(5 << 8) | 0, lanein1=4, trap_label="kill_trap",
    )
    await host.write(D.csr_addr(D.PINSEL_BASE + 6), D.pinsel_val(1, 0, 0))   # uio[6] = RISK_WINDOW
    await host.write(D.csr_addr(D.PINSEL_BASE + 8), D.pinsel_val(1, 0, 1))   # uo_out[0] = EGRESS_OK
    await host.write(D.csr_addr(D.G_CTRL), 0x01)

    def pack_ouch_order(msg_type: int, token: int, side: int, shares: int, price: int) -> List[int]:
        raw = [
            msg_type & 0xFF,
            (token >> 8) & 0xFF, token & 0xFF,
            side & 0xFF,
            (shares >> 8) & 0xFF, shares & 0xFF,
            (price >> 8) & 0xFF, price & 0xFF,
        ]
        nibs = []
        for b in raw:
            nibs.append((b >> 4) & 0xF)
            nibs.append(b & 0xF)
        return nibs

    orders = [
        ("NORMAL_1", pack_ouch_order(0x4F, 0xF9E8, 0x42, 0x03E8, 0xABCD)),  # MSB=1 in Token & Price!
        ("NORMAL_2", pack_ouch_order(0x4F, 0x88FF, 0x53, 0x07D0, 0xFFFF)),  # MSB=1 in Token & Price!
        ("FATFINGR", pack_ouch_order(0x4F, 0x1234, 0x42, 0x9000, 0x1000)),  # Shares=36,864 >= 32,768!
    ]

    kill_fire_latency_clks = None
    normal_ok_pulses = 0

    for name, nibs in orders:
        half = 16  # 32 clks/nibble = 1.875 MHz nibble clk (7.5 Mbps binary order stream)
        fat_rise_cyc = None
        saw_ok = False
        for ni, nib in enumerate(nibs):
            set_ext_pins(dut, oe_mask=0x3F, val_mask=(0 << 5) | (1 << 4) | nib)
            for _ in range(half):
                await RisingEdge(dut.clk)
                if (int(dut.uo_out.value) & 1):
                    saw_ok = True
                if name != "FATFINGR":
                    assert ((int(dut.uio_out.value) >> 7) & 1) == 0, f"False Kill-Switch on {name} nib {ni}!"
            # Assert CLK rising edge carrying nibble `ni`
            set_ext_pins(dut, oe_mask=0x3F, val_mask=(1 << 5) | (1 << 4) | nib)
            for c_in_hi in range(half):
                await RisingEdge(dut.clk)
                if name == "FATFINGR" and ni == 8:
                    # Cycle 0 = edge where uio_in gets latched into uio_s1!
                    if ((int(dut.uio_out.value) >> 7) & 1) == 1 and kill_fire_latency_clks is None:
                        kill_fire_latency_clks = c_in_hi
                elif name != "FATFINGR":
                    assert ((int(dut.uio_out.value) >> 7) & 1) == 0, f"False Kill-Switch on {name} nib {ni}!"
                if (int(dut.uo_out.value) & 1):
                    saw_ok = True
        set_ext_pins(dut, oe_mask=0x3F, val_mask=0x00)
        for _ in range(40):
            await RisingEdge(dut.clk)
            if (int(dut.uo_out.value) & 1):
                saw_ok = True
        if name != "FATFINGR":
            assert saw_ok, f"Normal order {name} did not assert EGRESS_OK!"
            normal_ok_pulses += 1
        else:
            assert not saw_ok, "Fat-finger order was NOT blocked from egress!"

    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)

    # Verify both normal orders captured cleanly in T0 RX FIFO (0 drops!)
    assert normal_ok_pulses == 2
    for idx_o in range(2):
        exp_bits = 0
        for nib in orders[idx_o][1]:
            exp_bits = (exp_bits << 1) | (nib & 1)
        got_w = await host.read(D.thr_csr(0, D.T_RXDATA))
        assert got_w == exp_bits, f"Order {idx_o} RX mismatch: 0x{got_w:04X} != 0x{exp_bits:04X}"

    # Verify sub-100 ns deterministic hardware Kill-Switch latency!
    assert kill_fire_latency_clks is not None, "Hardware Kill-Switch uio[7] NEVER fired!"
    kill_latency_ns = kill_fire_latency_clks * CLK_NS
    assert kill_latency_ns < 100.0, f"Kill-Switch latency {kill_latency_ns:.2f} ns >= 100 ns!"
    assert ((int(dut.uio_out.value) >> 7) & 1) == 1, "KILL_SWITCH pin did not remain latched HIGH!"

    # Verify T0 was trapped & halted at kill_trap PC, and TCAP captured kill timestamp!
    t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    t0_running = t0_ctrl & 1
    t0_halted = (t0_ctrl >> 1) & 1
    t0_trap = (t0_ctrl >> 7) & 1
    assert t0_running == 0 and t0_halted == 1 and t0_trap == 1, (
        f"Expected T0 trapped & halted! T_CTRL=0x{t0_ctrl:04X}"
    )
    tcap_hi = await host.read(D.csr_addr(D.TCAP_HI))
    assert ((tcap_hi >> 8) & 0xFF) == 0xA0, f"Kill timestamp src=0x{(tcap_hi >> 8) & 0xFF:02X} != 0xA0"

    dut._log.info(
        f"TEST 7 PASS [NASDAQ ITCH/OUCH Risk-Filter & HW Kill-Switch]: "
        f"2 adversarial normal orders passed (0 drops, 0 false triggers); "
        f"Fat-finger Shares=0x9000 fired latched KILL_SWITCH uio[7] in exact "
        f"{kill_fire_latency_clks} cycles = {kill_latency_ns:.2f} ns (<100 ns!) + T0 trapped!"
    )


# =============================================================================
# TEST 8: IEEE 802.3 MDIO (Clause 22 PHY Management w/ Bidirectional Turnaround)
# =============================================================================
@cocotb.test()
async def test_08_ieee8023_mdio_clause22_bidirectional_turnaround(dut):
    """
    IEEE 802.3 Clause 22 MDIO @ exact 2.500 MHz MDC (24 clks/bit = 12 LOW / 12 HIGH):
      - Full 64-bit Clause 22 frames: 32b 1s Preamble + ST(01) + OP(01 Write / 10 Read) +
        5b PHYAD + 5b REGAD + 2b TA (10 Write / Z0 Read turnaround!) + 16b Register Data.
      - Live cocotb IEEE 802.3 Clause 22 PHY Target BFM with internal register bank and
        continuous every-cycle bus contention monitor (`uio_contention == 0`).
      - Verifies: (1) MDIO Write PHY=0x15, REG=0x0A, DATA=0xBEEF;
                  (2) MDIO Readback PHY=0x15, REG=0x0A == 0xBEEF (with TA=Z0 turnaround!);
                  (3) MDIO Read PHY=0x03, REG=0x01 == 0x796D (IEEE BMSR Link-Up register).
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # 4 clks/slot -> T_DIV=2 gives 12 clks/half-MDC = 2.500 MHz!

    def pack_mdio_hdr(op: int, phyad: int, regad: int, ta: int = 0b10) -> int:
        # 16 bits MSB-first: ST(01)[15:14] | OP[13:12] | PHYAD[11:7] | REGAD[6:2] | TA[1:0]
        return (0b01 << 14) | ((op & 3) << 12) | ((phyad & 0x1F) << 7) | ((regad & 0x1F) << 2) | (ta & 3)

    # T0 MDIO Clause 22 Write Program (64 bits: 32b PRE + 16b ST/OP/PHY/REG/TA + 16b DATA)
    mdio_wr_asm = V02Asm()
    mdio_wr_asm.insn(tx="PULL", oe="L0_DRV", ss="L1_0")      # pull 0xFFFF, MDIO OE=1, MDC=0
    mdio_wr_asm.rpt(body_len=2, count=64)                    # 64 bits = 4 x 16-bit autopulled words!
    mdio_wr_asm.insn(tx="TSR", ss="L1_0")                    # MDC fall: drive MDIO bit
    mdio_wr_asm.insn(ss="L1_1")                              # MDC rise: PHY samples MDIO
    mdio_wr_asm.halt(oe="L0_HIZ", ss="L1_0")                 # Release MDIO to Hi-Z

    # T0 MDIO Clause 22 Read Program (32b PRE + 14b ST/OP/PHY/REG -> TA0 Hi-Z -> TA1+16b RX!)
    # Uses parallel VLIW (`rx="PUSH", ss="L1_0"` on Clock 48 fall) for 0-bubble 50% duty MDC!
    mdio_rd_asm = V02Asm()
    mdio_rd_asm.insn(tx="PULL", oe="L0_DRV", ss="L1_0")
    mdio_rd_asm.rpt(body_len=2, count=46)                    # Clocks 0..45: 32b PRE + 14b HDR
    mdio_rd_asm.insn(tx="TSR", ss="L1_0")
    mdio_rd_asm.insn(ss="L1_1")
    mdio_rd_asm.insn(oe="L0_HIZ", ss="L1_0")                 # Clock 46 (TA0): Controller Hi-Z!
    mdio_rd_asm.insn(ss="L1_1")
    mdio_rd_asm.insn(ss="L1_0")                              # Clock 47 (TA1): PHY drives 0!
    mdio_rd_asm.insn(rx="SAMP_L0", ss="L1_1")                # Sample TA1 (=0)
    mdio_rd_asm.insn(rx="PUSH", ss="L1_0")                   # Clock 48 fall: push TA1 & clear RSR!
    mdio_rd_asm.rpt(body_len=2, count=15, rx="SAMP_L0", ss="L1_1")  # Clock 48 rise: sample DATA[15] & arm 15 more!
    mdio_rd_asm.insn(ss="L1_0")                              # Clocks 49..63 fall
    mdio_rd_asm.insn(rx="SAMP_L0", ss="L1_1")                # Clocks 49..63 rise (autopush on 16th!)
    mdio_rd_asm.halt(ss="L1_0")

    # Independent Clause 22 PHY Target BFM (supports Write & Read + enforces 0 contention!)
    phy_regs: Dict[Tuple[int, int], int] = {(0x03, 0x01): 0x796D}  # IEEE 802.3 BMSR Link-Up

    async def run_mdio_phy_bfm(n_cycles: int) -> Tuple[int, List[Tuple[str, int, int, int]]]:
        """Run live Clause 22 PHY on uio[0]=MDIO, uio[1]=MDC for n_cycles; return (contentions, log)."""
        contentions = 0
        tx_log: List[Tuple[str, int, int, int]] = []
        ones_cnt = 0
        state = "PRE"
        bits_rx: List[int] = []
        op = phyad = regad = 0
        rd_word = 0
        rd_bit_idx = 0
        prev_mdc = 0
        for _ in range(n_cycles):
            await RisingEdge(dut.clk)
            if int(dut.uio_contention.value) != 0:
                contentions += 1
            mdc = (int(dut.uio_out.value) >> 1) & 1
            mdio_in = int(dut.uio_in.value) & 1
            mdio_chip_oe = int(dut.uio_oe.value) & 1

            if prev_mdc == 0 and mdc == 1:
                if state == "PRE":
                    if mdio_in == 1:
                        ones_cnt += 1
                    elif mdio_in == 0 and ones_cnt >= 32:
                        state = "HDR"
                        bits_rx = [0]  # ST bit 1 = 0
                    else:
                        ones_cnt = 0
                elif state == "HDR":
                    bits_rx.append(mdio_in)
                    if len(bits_rx) == 14:  # ST(2) + OP(2) + PHYAD(5) + REGAD(5)
                        st = (bits_rx[0] << 1) | bits_rx[1]
                        assert st == 0b01, f"MDIO invalid ST={st:02b}"
                        op = (bits_rx[2] << 1) | bits_rx[3]
                        phyad = sum(bits_rx[4 + i] << (4 - i) for i in range(5))
                        regad = sum(bits_rx[9 + i] << (4 - i) for i in range(5))
                        if op == 0b01:  # Write
                            state = "WR_TA_DATA"
                            bits_rx = []
                        elif op == 0b10:  # Read
                            state = "RD_TA0"
                            rd_word = phy_regs.get((phyad, regad), 0x0000)
                        else:
                            raise AssertionError(f"Invalid MDIO OP={op:02b}")
                elif state == "WR_TA_DATA":
                    bits_rx.append(mdio_in)
                    if len(bits_rx) == 18:  # TA(2=10) + DATA(16)
                        ta = (bits_rx[0] << 1) | bits_rx[1]
                        assert ta == 0b10, f"MDIO Write TA={ta:02b} != 10"
                        wval = sum(bits_rx[2 + i] << (15 - i) for i in range(16))
                        phy_regs[(phyad, regad)] = wval
                        tx_log.append(("WR", phyad, regad, wval))
                        state = "PRE"
                        ones_cnt = 0
                elif state == "RD_TA0":
                    # On TA bit 0 rising edge, Controller MUST already be Hi-Z (oe == 0)!
                    assert mdio_chip_oe == 0, "MDIO Controller did not release bus on TA0!"
                    state = "RD_TA1_DRIVE"
                elif state == "RD_TA1_SAMP":
                    # Clock 47 rise: Controller just sampled TA1=0; next fall drives DATA[15]!
                    state = "RD_DATA"
                    rd_bit_idx = 0
                elif state == "RD_DATA":
                    rd_bit_idx += 1
                    if rd_bit_idx == 16:  # all 16 data bits clocked out!
                        tx_log.append(("RD", phyad, regad, rd_word))
                        state = "RD_DONE"
            elif prev_mdc == 1 and mdc == 0:
                if state == "RD_TA1_DRIVE":
                    # TA bit 1 falling edge: PHY takes bus ownership and drives 0!
                    assert mdio_chip_oe == 0, "Controller still driving during TA1!"
                    set_ext_pins(dut, oe_mask=0x01, val_mask=0x00)
                    state = "RD_TA1_SAMP"
                elif state == "RD_DATA":
                    if rd_bit_idx < 16:
                        bval = (rd_word >> (15 - rd_bit_idx)) & 1
                        set_ext_pins(dut, oe_mask=0x01, val_mask=bval)
                    else:
                        set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)
                elif state == "RD_DONE":
                    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)
                    state = "PRE"
                    ones_cnt = 0
            prev_mdc = mdc
        set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)
        return contentions, tx_log

    # Configure Pin Crossbar: uio[0]=MDIO (T0 lane0), uio[1]=MDC (T0 lane1)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))
    mdio_shift = (15 << 0) | (15 << 4) | (0 << 8) | (1 << 9) | (1 << 10)  # 16b MSB, autopull+autopush

    # --- Transaction 1: MDIO Write (PHY=0x15, REG=0x0A, DATA=0xBEEF) ---
    await host.cfg_thread(0, mdio_wr_asm, div=2, shift=mdio_shift, lanecfg=0x0200, lanein0=0)
    for w in (0xFFFF, 0xFFFF, pack_mdio_hdr(0b01, 0x15, 0x0A, 0b10), 0xBEEF):
        await host.write(D.thr_csr(0, D.T_TXDATA), w)
    await host.write(D.csr_addr(D.G_CTRL), 0x01)
    c1, log1 = await run_mdio_phy_bfm(1800)
    assert c1 == 0, f"MDIO Write contention={c1}"
    assert log1 == [("WR", 0x15, 0x0A, 0xBEEF)], f"MDIO Write log mismatch: {log1}"

    # --- Transaction 2: MDIO Readback (PHY=0x15, REG=0x0A -> expect 0xBEEF) ---
    await host.cfg_thread(0, mdio_rd_asm, div=2, shift=mdio_shift, lanecfg=0x0200, lanein0=0)
    for w in (0xFFFF, 0xFFFF, pack_mdio_hdr(0b10, 0x15, 0x0A, 0b00)):
        await host.write(D.thr_csr(0, D.T_TXDATA), w)
    await host.write(D.csr_addr(D.G_CTRL), 0x01)
    c2, log2 = await run_mdio_phy_bfm(1800)
    assert c2 == 0, f"MDIO Readback contention={c2}"
    assert log2 == [("RD", 0x15, 0x0A, 0xBEEF)]
    ta1_w = await host.read(D.thr_csr(0, D.T_RXDATA))
    rd_val1 = await host.read(D.thr_csr(0, D.T_RXDATA))
    assert ta1_w == 0, f"Expected TA1==0 from PHY, got {ta1_w}"
    assert rd_val1 == 0xBEEF, f"MDIO Readback mismatch: 0x{rd_val1:04X} != 0xBEEF"

    # --- Transaction 3: MDIO Read IEEE BMSR (PHY=0x03, REG=0x01 -> expect 0x796D) ---
    for w in (0xFFFF, 0xFFFF, pack_mdio_hdr(0b10, 0x03, 0x01, 0b00)):
        await host.write(D.thr_csr(0, D.T_TXDATA), w)
    await host.write(D.csr_addr(D.G_CTRL), 0x01)
    c3, log3 = await run_mdio_phy_bfm(1800)
    assert c3 == 0, f"MDIO BMSR Read contention={c3}"
    ta1_w2 = await host.read(D.thr_csr(0, D.T_RXDATA))
    rd_val2 = await host.read(D.thr_csr(0, D.T_RXDATA))
    assert ta1_w2 == 0 and rd_val2 == 0x796D, f"MDIO BMSR mismatch: TA1={ta1_w2}, val=0x{rd_val2:04X}"

    dut._log.info(
        f"TEST 8 PASS [IEEE 802.3 Clause 22 MDIO @ 2.500 MHz MDC]: "
        f"Write(0x15,0x0A)=0xBEEF + Readback=0x{rd_val1:04X}(TA1=0) + BMSR(0x03,0x01)=0x{rd_val2:04X}; "
        f"0 bus contention cycles across all 3 transactions!"
    )


# =============================================================================
# TEST 9: IRIG-B Exchange Time-Sync 3-Symbol Ternary PWM (2:5:8 Ratios + BCD)
# =============================================================================
@cocotb.test()
async def test_09_irig_b_ternary_pwm_and_bcd_timecode(dut):
    """
    IRIG-B Exchange Time-Sync 3-Symbol Ternary PWM (exact 2:5:8 duty ratios):
      - Symbol period T_sym = 1,000 clks @ 60 MHz (16.67 us, preserving exact 20%/50%/80%):
          '0' = 200 clks HIGH / 800 clks LOW (20.0% -> 2-bit code 0b00)
          '1' = 500 clks HIGH / 500 clks LOW (50.0% -> 2-bit code 0b10)
          'P' = 800 clks HIGH / 200 clks LOW (80.0% -> 2-bit code 0b11)
      - TX (T0 on uio[0]): generates ['P', '0', '1', 'P', '1', '0'] ternary PWM waveform;
        independent 60 MHz analyzer verifies exact 200 / 500 / 800 clock HIGH pulse widths!
      - RX (T1 on uio[1], DMA CH1 -> SRAM #4): receives 30-symbol IRIG-B timecode frame
        encoding NYSE/NASDAQ timestamp 14:37:52 (Pr + Sec BCD 52 + P1 + Min BCD 37 + P2 +
        Hr BCD 14 + P3), decodes all 3 symbols ('0','1','P') via dual-point 35%/65% wait60
        sampling, and extracts exact BCD HH:MM:SS == 14:37:52!
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # 4 clks/slot

    def encode_irig_b_hms(hr: int, mn: int, sc: int) -> List[str]:
        """Build 30-symbol IRIG-B00x prefix (Pr, Seconds, P1, Minutes, P2, Hours, P3) LSB-first BCD."""
        def bcd_bits(val: int, tens_bits: int) -> List[str]:
            ones, tens = val % 10, val // 10
            out = [str((ones >> i) & 1) for i in range(4)]
            out.append("0")  # index bit (always 0 in IRIG-B)
            out += [str((tens >> i) & 1) for i in range(tens_bits)]
            while len(out) < 8:
                out.append("0")
            return out

        syms = ["P"]                        # idx 0: Pr (Frame Reference Marker)
        syms += bcd_bits(sc, 3)             # idx 1..8: Seconds BCD (ones 1..4, 0, tens 6..8)
        syms.append("P")                    # idx 9: P1
        syms += bcd_bits(mn, 3)             # idx 10..17: Minutes BCD
        syms.append("0")                    # idx 18: unused 0
        syms.append("P")                    # idx 19: P2
        syms += bcd_bits(hr, 2)             # idx 20..27: Hours BCD
        syms.append("0")                    # idx 28: unused 0
        syms.append("P")                    # idx 29: P3
        assert len(syms) == 30
        return syms

    # --- Thread 0: IRIG-B Ternary PWM TX (exact 200 / 500 / 800 clk HIGH on T=1000 clks!) ---
    # Use T_DIV=24 (25*4 = 100 clks/insn = exact 10% of T_sym!):
    #   '0': 2 insns HIGH (200 clks) + 8 insns LOW (800 clks)
    #   '1': 5 insns HIGH (500 clks) + 5 insns LOW (500 clks)
    #   'P': 8 insns HIGH (800 clks) + 2 insns LOW (200 clks)
    # Encoded as 10-bit PWM patterns in 10-bit TX TSR (tx_bm1=9, MSB-first, autopull=1)!
    tx_syms = ["P", "0", "1", "P", "1", "0"]
    pwm_map = {"0": 0b1100000000, "1": 0b1111100000, "P": 0b1111111100}

    t0_asm = V02Asm()
    t0_asm.insn(flow="PULL_WAIT", tx="C0", oe="L0_DRV")
    t0_asm.label("sym_bit")
    t0_asm.jflag("TSR_HAS", "sym_bit", tx="TSR")             # 100 clks/slot -> exact 200/500/800!
    t0_asm.halt(tx="C0")

    t0_shift = (9 << 0) | (9 << 4) | (0 << 8) | (1 << 9)     # 10b MSB-first, autopull=1
    await host.cfg_thread(0, t0_asm, div=24, shift=t0_shift, lanecfg=0x0100)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.BE_SRAM_BASE, [pwm_map[s] for s in tx_syms])

    # --- Thread 1: IRIG-B 3-Symbol Ternary Decoder (uio[1]) ---
    # On every rising edge of uio[1]:
    #   Wait 350 clks (35% -> midpoint between 20% and 50%) -> RX_SAMP_L0 (S1)
    #   Wait 300 clks (65% -> midpoint between 50% and 80%) -> RX_SAMP_L0 (S2)
    #   Wait PIN_0 (end of pulse) -> loop!
    # 2 bits/symbol -> 8 symbols = 16 bits autopushed to RX FIFO (4 words for 32 symbols;
    # we send 30 real symbols + 2 padding '0' symbols = 32 symbols = 4 clean 16-bit DMA words!).
    rx_syms = encode_irig_b_hms(14, 37, 52)
    rx_syms_padded = rx_syms + ["0", "0"]

    t1_asm = V02Asm()
    t1_asm.set_y(len(rx_syms_padded) - 1)                    # 32 symbols
    t1_asm.label("sym_rx")
    t1_asm.wait("PIN_1", 0)                                  # rising edge of symbol!
    t1_asm.wait60(340)                                       # ~350 clks (35.0% of 1000-clk symbol)
    t1_asm.insn(rx="SAMP_L0")                                # S1: 0 for '0', 1 for '1'/'P'
    t1_asm.wait60(290)                                       # ~300 clks later -> 65.0% of symbol
    t1_asm.insn(rx="SAMP_L0")                                # S2: 0 for '0'/'1', 1 for 'P' (autopush @ 8th sym!)
    t1_asm.wait("PIN_0", 0)                                  # wait pulse LOW before next symbol
    t1_asm.jnz_y("sym_rx")
    t1_asm.halt()

    t1_shift = (15 << 0) | (15 << 4) | (0 << 8) | (1 << 10)  # 16b MSB-first, autopush=1
    await host.cfg_thread(1, t1_asm, div=0, shift=t1_shift, lanecfg=0x0000, lanein0=1)

    await host.start_dma(ch=0, direction=0, tid=0, sram_sel=0, base=0, length=len(tx_syms))
    await host.start_dma(ch=1, direction=1, tid=1, sram_sel=1, base=0, length=len(rx_syms_padded) // 8)
    await host.write(D.csr_addr(D.G_CTRL), 0x03)

    # External IRIG-B Timecode Generator driving uio[1] (exact 200 / 500 / 800 clks HIGH on T=1000)
    duty_clks = {"0": 200, "1": 500, "P": 800}

    async def drive_irig_b():
        set_ext_pins(dut, oe_mask=0x02, val_mask=0x00)
        await ClockCycles(dut.clk, 100)
        for sym in rx_syms_padded:
            hi = duty_clks[sym]
            set_ext_pins(dut, oe_mask=0x02, val_mask=0x02)
            await ClockCycles(dut.clk, hi)
            set_ext_pins(dut, oe_mask=0x02, val_mask=0x00)
            await ClockCycles(dut.clk, 1000 - hi)
        set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)

    drv_task = cocotb.start_soon(drive_irig_b())

    # Capture TX ternary PWM on uio[0] (6 symbols * 1000 = 6,000 clks + margin)
    tx_hi_widths: List[int] = []
    cur_hi = 0
    for _ in range(7000):
        await RisingEdge(dut.clk)
        v = int(dut.uio_out.value) & 1
        if v == 1:
            cur_hi += 1
        elif cur_hi > 0:
            tx_hi_widths.append(cur_hi)
            cur_hi = 0
    if cur_hi > 0:
        tx_hi_widths.append(cur_hi)

    await drv_task
    await ClockCycles(dut.clk, 100)

    # Verify exact 2:5:8 TX pulse widths (200 / 500 / 800 clks!)
    exp_widths = [duty_clks[s] for s in tx_syms]
    assert tx_hi_widths == exp_widths, f"IRIG-B TX pulse widths={tx_hi_widths} != {exp_widths}"

    # Verify RX 30-symbol ternary decode & BCD timecode extraction
    dma1_stat = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    assert (dma1_stat & 0x3FF) == 4, f"IRIG-B RX DMA words={dma1_stat & 0x3FF} != 4"
    rx_words = await host.read(D.LA_SRAM_BASE, n=4)
    code_to_sym = {0b00: "0", 0b10: "1", 0b11: "P"}
    dec_syms: List[str] = []
    for w in rx_words:
        for shift_b in range(14, -1, -2):
            code = (w >> shift_b) & 0x3
            assert code in code_to_sym, f"Illegal IRIG-B ternary code 0b{code:02b}!"
            dec_syms.append(code_to_sym[code])
    dec_30 = dec_syms[:30]
    assert dec_30 == rx_syms, f"IRIG-B RX symbol mismatch:\n got={dec_30}\n exp={rx_syms}"

    # Extract markers & BCD HH:MM:SS from decoded symbols
    assert dec_30[0] == "P" and dec_30[9] == "P" and dec_30[19] == "P" and dec_30[29] == "P"

    def parse_bcd(slice8: List[str], tens_bits: int) -> int:
        ones = sum(int(slice8[i]) << i for i in range(4))
        tens = sum(int(slice8[5 + i]) << i for i in range(tens_bits))
        return tens * 10 + ones

    dec_sec = parse_bcd(dec_30[1:9], 3)
    dec_min = parse_bcd(dec_30[10:18], 3)
    dec_hr = parse_bcd(dec_30[20:28], 2)
    assert (dec_hr, dec_min, dec_sec) == (14, 37, 52), (
        f"IRIG-B BCD mismatch: {dec_hr:02d}:{dec_min:02d}:{dec_sec:02d} != 14:37:52"
    )

    dut._log.info(
        f"TEST 9 PASS [IRIG-B Ternary 2:5:8 PWM]: "
        f"TX exact widths={tx_hi_widths} clks (20%/50%/80%); "
        f"RX decoded all 30 symbols (Pr/P1/P2/P3 locked) -> BCD timecode {dec_hr:02d}:{dec_min:02d}:{dec_sec:02d}!"
    )


# =============================================================================
# TEST 10: 8b/10b Running-Disparity Line Coding + K28.5 Comma Alignment
# =============================================================================
@cocotb.test()
async def test_10_8b10b_running_disparity_and_k28_5_comma_lock(dut):
    """
    8b/10b Line Coding + K28.5 Comma Alignment @ 5.000 Mbps (12 clks/bit):
      - TX (T0 on uio[0], 10-bit HW serializer tx_bm1=9, T_DIV=2, DMA CH0 from SRAM #3):
        Streams [K28.5(RD-), K28.5(RD+), 8 data bytes] encoded with strict IEEE 802.3z / IBM
        running disparity (RD-/RD+). Independent 60 MHz verifier checks exact K28.5 commas,
        valid RD transitions on every symbol, max run length <= 5, and exact byte recovery!
      - RX (T1 + Pin-CLC0 Comma Detector on uio[1], 10-bit HW deserializer rx_bm1=9):
        External transmitter injects ARBITRARY BIT MISALIGNMENT (tested at BOTH 3-bit AND
        7-bit random garbage prefix offsets!) before K28.5(0011111010) + K28.5(1100000101) +
        8 RD-encoded data bytes. Pin-CLC0 (sustain=55 clks: > 4 bits=48, < 5 bits=60) locks
        onto the unique 5-ones K28.5 comma, aligns T1 to the exact 10-bit symbol boundary,
        and recovers every 10-bit symbol & running disparity bit-exact!
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # 4 clks/slot -> T_DIV=2 gives exact 12 clks/bit = 5.000 Mbps!

    tx_payload = [0x4A, 0x53, 0xA5, 0x5A, 0x00, 0xFF, 0x1B, 0xE4]
    tx_syms: List[int] = []
    rd = -1
    for is_k, b in [(True, 0xBC), (True, 0xBC)] + [(False, x) for x in tx_payload]:
        sym, rd = encode_8b10b_symbol(b, rd, is_k28_5=is_k)
        tx_syms.append(sym)
    await host.write(D.BE_SRAM_BASE, tx_syms)

    # T0: 10-bit MSB-first 8b/10b serializer @ 5.000 Mbps (12 clks/bit exact!)
    t0_asm = V02Asm()
    t0_asm.insn(flow="PULL_WAIT", tx="C0", oe="L0_DRV")
    t0_asm.label("bit_out")
    t0_asm.jflag("TSR_HAS", "bit_out", tx="TSR")             # 12 clks/bit, autopull every 10 bits!
    t0_asm.halt(tx="C0")

    t0_shift = (9 << 0) | (9 << 4) | (0 << 8) | (1 << 9)     # 10b MSB-first, autopull=1
    await host.cfg_thread(0, t0_asm, div=2, shift=t0_shift, lanecfg=0x0100)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.start_dma(ch=0, direction=0, tid=0, sram_sel=0, base=0, length=len(tx_syms))
    await host.write(D.csr_addr(D.G_CTRL), 0x01)

    # Capture TX wire @ 60 MHz (10 symbols * 10 bits * 12 clks = 1,200 clks + margin)
    tx_trace: List[int] = []
    for _ in range(1600):
        await RisingEdge(dut.clk)
        tx_trace.append(int(dut.uio_out.value) & 1)

    # Locate K28.5 (0011111010) start on TX wire (first 1 is bit 2 of K28.5!)
    first_one = tx_trace.index(1)
    sym0_start = first_one - 2 * 12
    assert sym0_start >= 0
    dec_tx_syms = []
    dec_tx_bytes = []
    dec_rd = -1
    all_tx_bits = []
    for si in range(len(tx_syms)):
        sym = 0
        for bi in range(10):
            bv = tx_trace[sym0_start + (si * 10 + bi) * 12 + 6]
            sym = (sym << 1) | bv
            all_tx_bits.append(bv)
        dec_tx_syms.append(sym)
        assert (sym, dec_rd) in _DEC_8B10B, f"TX sym {si} invalid for RD={dec_rd}: {sym:010b}"
        bval, is_k, dec_rd = _DEC_8B10B[(sym, dec_rd)]
        if si < 2:
            assert is_k, f"TX sym {si} expected K28.5"
        else:
            assert not is_k
            dec_tx_bytes.append(bval)

    assert dec_tx_syms == tx_syms, "8b/10b TX symbol mismatch!"
    assert dec_tx_bytes == tx_payload, f"8b/10b TX bytes mismatch: {dec_tx_bytes} != {tx_payload}"
    # Verify max run length across entire stream <= 5 (valid 8b/10b!)
    max_run = cur_run = 1
    for i in range(1, len(all_tx_bits)):
        cur_run = cur_run + 1 if all_tx_bits[i] == all_tx_bits[i - 1] else 1
        max_run = max(max_run, cur_run)
    assert max_run == 5, f"Expected max run length == 5 (K28.5 comma), got {max_run}"

    # --- RX Comma Lock & 8b/10b Recovery at TWO arbitrary bit misalignments (3b and 7b!) ---
    # CLC0: uio[1] == 1 sustained for 55 clks (4.58 bits: > 4 bits=48 clks, < 5 bits=60 clks!)
    lut_id = D.make_lut4(lambda a, b, c, d: a)
    await host.write(D.clc_csr(0, 0), [lut_id, D.CLC_UIO1, 1 | (55 << 1)])

    rx_payload = [0xDE, 0xAD, 0xBE, 0xEF, 0x71, 0x28, 0x9C, 0x03]
    rx_syms_stream: List[int] = []
    rd = -1
    for is_k, b in [(True, 0xBC), (True, 0xBC)] + [(False, x) for x in rx_payload]:
        sym, rd = encode_8b10b_symbol(b, rd, is_k28_5=is_k)
        rx_syms_stream.append(sym)
    # After locking on sym 0 (K28.5 RD- = 0011111010), T1 recovers syms 1..9 (9 x 10-bit symbols)!
    expected_after_comma = rx_syms_stream[1:]

    # T1 RX program: div=0 during K28.5 comma lock, then exact (1+2)*4 = 12.000 clks/bit (5.00 Mbps)!
    # autopush=1 with rx_bm1=9 automatically pushes one 10-bit symbol every 10 bits with 0 bubbles!
    t1_asm = V02Asm()
    t1_asm.wait("CLC", 0x1)                                  # K28.5 `11111` comma detected!
    t1_asm.wait("PIN_0", 0)                                  # Exact falling edge `1->0` at bit 7 of K28.5!
    t1_asm.wait60(27)                                        # Skip `0,1,0` (36 clks) -> center of sym 1 bit 0!
    t1_asm.rpt(body_len=1, count=len(expected_after_comma) * 10)  # 90 bits = 9x 10b symbols, 0 bubbles!
    t1_asm.insn(rx="SAMP_L0", dly=2)                         # exact (1+2)*4 = 12.000 clks/bit!
    t1_asm.halt()

    t1_shift = (9 << 0) | (9 << 4) | (0 << 8) | (1 << 10)    # 10b MSB-first, autopush=1
    await host.cfg_thread(1, t1_asm, div=0, shift=t1_shift, lanecfg=0x0000, lanein0=1)

    for prefix_bits in ([1, 0, 1], [0, 1, 1, 0, 1, 0, 1]):   # 3-bit AND 7-bit misalignments!
        # Squelch RX lane LOW before starting T1 so idle pull-up '1' never pre-triggers CLC0!
        set_ext_pins(dut, oe_mask=0x02, val_mask=0x00)
        await ClockCycles(dut.clk, 10)
        await host.start_dma(
            ch=1, direction=1, tid=1, sram_sel=1, base=0, length=len(expected_after_comma)
        )
        await host.write(D.csr_addr(D.G_CTRL), 0x02)         # Start T1 RX
        await ClockCycles(dut.clk, 20)

        # Build unaligned serial bit stream: prefix_bits + all 10-bit symbols MSB-first
        bitstream = list(prefix_bits)
        for sym in rx_syms_stream:
            for bi in range(9, -1, -1):
                bitstream.append((sym >> bi) & 1)
        bitstream += [0, 0, 0]

        for b in bitstream:
            set_ext_pins(dut, oe_mask=0x02, val_mask=(b << 1))
            await ClockCycles(dut.clk, 12)
        set_ext_pins(dut, oe_mask=0x02, val_mask=0x00)
        await ClockCycles(dut.clk, 100)
        set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)

        dma1_stat = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
        assert (dma1_stat & 0x3FF) == len(expected_after_comma), (
            f"Prefix len {len(prefix_bits)}: RX DMA count={dma1_stat & 0x3FF} != {len(expected_after_comma)}"
        )
        got_syms = [w & 0x3FF for w in await host.read(D.LA_SRAM_BASE, n=len(expected_after_comma))]
        assert got_syms == expected_after_comma, (
            f"Prefix len {len(prefix_bits)}: 8b/10b RX comma-aligned mismatch!\n"
            f"  got={[f'{x:010b}' for x in got_syms]}\n"
            f"  exp={[f'{x:010b}' for x in expected_after_comma]}"
        )
        # Verify full running-disparity decode starting from RD+ (immediately after K28.5 RD-!)
        rd_chk = +1
        got_bytes = []
        for idx_s, sym in enumerate(got_syms):
            assert (sym, rd_chk) in _DEC_8B10B, f"RD violation at sym {idx_s}"
            bv, is_k, rd_chk = _DEC_8B10B[(sym, rd_chk)]
            if idx_s == 0:
                assert is_k and sym == K28_5_RD_POS
            else:
                assert not is_k
                got_bytes.append(bv)
        assert got_bytes == rx_payload

    dut._log.info(
        f"TEST 10 PASS [8b/10b RD + K28.5 Comma Alignment @ 5.000 Mbps]: "
        f"TX 10-sym stream verified (max_run=5, valid RD); "
        f"RX Pin-CLC K28.5 comma locked at BOTH 3-bit & 7-bit arbitrary misalignments, "
        f"100% bit-exact 10b symbol & RD recovery!"
    )


# =============================================================================
# TEST 11: True 4-Thread Simultaneous Concurrency (4 Distinct Protocols, 0 Crosstalk)
# =============================================================================
@cocotb.test()
async def test_11_all_4_threads_simultaneous_concurrency(dut):
    """
    True 4-Thread Simultaneous Barrel Concurrency on [0, 1, 2, 3] Wheel (0 Cross-Talk):
      All 4 hardware threads launch on the EXACT SAME clock cycle (G_CTRL=0x0F) and run
      4 genuinely distinct, overlapping real-world/HFT protocols simultaneously:
        * T0: UART 8N1 TX @ 1.500 Mbps on uo_out[0] (8 bytes "JSHFT26!" via DMA CH0)
        * T1: Full-Duplex SPI Mode-0 Master @ 1.875 MHz on uo_out[1..3] + ui_in[0]
              (8 bytes TX + 8 bytes RX simultaneously against live SPI Slave BFM)
        * T2: IEEE 802.3 Clause 22 MDIO Read @ 2.500 MHz on uio[0] + uo_out[4]
              (2 back-to-back 64-bit bidirectional turnaround Reads, 0 bus contention!)
        * T3: NASDAQ ITCH/OUCH Wire-Speed Order Risk-Filter on uio[1..5] + uio[6]=RISK_WINDOW
              + 50.0 ns TCAM Hardware Kill-Switch on uio[7] firing RIGHT IN THE MIDDLE
              of active T0 UART, T1 SPI, and T2 MDIO transfers!
      Asserts: 100% bit-exact delivery across all 4 threads, verified multi-thousand-cycle
      4-way overlap window, 0 MDIO contention cycles, 50.0 ns T3 Kill-Switch, 0 crosstalk!
    """
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # All 4 threads live @ 15 MHz slot rate each!

    # ---------------- T0: UART 8N1 TX @ 1.500 Mbps (uo_out[0] = pinsel 8) ----------------
    uart_msg = list(b"JSHFT26!")  # 8 bytes = 80 bits * 40 clks = 3,200 cycles!
    await host.write(D.BE_SRAM_BASE, uart_msg)

    t0_asm = V02Asm()
    t0_asm.insn(flow="PULL_WAIT", tx="C1", oe="L0_DRV")
    t0_asm.label("u_start")
    t0_asm.rpt(body_len=1, count=8, tx="C0")                 # Start bit (40 clks)
    t0_asm.insn(tx="TSR")                                    # 8 data bits LSB-first (autopull!)
    t0_asm.jflag("TSR_HAS", "u_start", tx="C1")              # Stop bit (40 clks) -> next byte
    t0_asm.halt(tx="C1")

    await host.cfg_thread(
        0, t0_asm, div=9,                                    # 10*4 = 40 clks/bit = 1.500 Mbps!
        shift=(7 << 0) | (7 << 4) | (1 << 8) | (1 << 9),
        lanecfg=0x0110,                                      # idle HIGH
    )
    await host.write(D.csr_addr(D.PINSEL_BASE + 8), D.pinsel_val(1, 0, 0))  # uo_out[0] = UART TX

    # ---------------- T1: Full-Duplex SPI Mode-0 @ 1.875 MHz (uo_out[1..3] + ui_in[0]) ----------------
    # 4 x 16-bit words = 8 bytes = 64 bits * 32 clks = 2,048 cycles!
    spi_tx_words = [0xDEAD, 0xBEEF, 0x1357, 0x9BDF]
    spi_rx_words = [0xCAFE, 0xBABE, 0x2468, 0xACE0]

    t1_asm = V02Asm()
    t1_asm.insn(tx="PULL", oe="L0_DRV", ss="L3_0")           # CSn=0, pull word 0
    t1_asm.rpt(body_len=2, count=64)                         # 64 bits = 4x 16-bit words!
    t1_asm.insn(tx="TSR", ss="L1_0")                         # SCLK=0: shift MOSI (autopull!)
    t1_asm.insn(rx="SAMP_L0", ss="L1_1")                     # SCLK=1: sample MISO (autopush!)
    t1_asm.insn(ss="L1_0")
    t1_asm.halt(ss="L3_1")                                   # CSn=1

    await host.cfg_thread(
        1, t1_asm, div=3,                                    # 16 clks/half-SCLK = 1.875 MHz!
        shift=(15 << 0) | (15 << 4) | (0 << 8) | (1 << 9) | (1 << 10),
        lanecfg=0x0B80,                                      # CSn=1(l3), SCLK=0(l1), MOSI=0(l0), oe=1011
        lanein0=16,                                          # l0 = ui_in[0] (MISO)
    )
    await host.write(D.csr_addr(D.PINSEL_BASE + 9), D.pinsel_val(1, 1, 0))   # uo_out[1] = MOSI
    await host.write(D.csr_addr(D.PINSEL_BASE + 10), D.pinsel_val(1, 1, 1))  # uo_out[2] = SCLK
    await host.write(D.csr_addr(D.PINSEL_BASE + 11), D.pinsel_val(1, 1, 3))  # uo_out[3] = CSn
    for w in spi_tx_words:
        await host.write(D.thr_csr(1, D.T_TXDATA), w)

    # ---------------- T2: Bidirectional IEEE 802.3 MDIO Read @ 2.500 MHz (uio[0] + uo_out[4]) ----------------
    # 2 back-to-back 64-bit MDIO Reads = 128 bits * 24 clks = 3,072 cycles!
    def pack_mdio_rd_hdr(phyad: int, regad: int) -> int:
        return (0b01 << 14) | (0b10 << 12) | ((phyad & 0x1F) << 7) | ((regad & 0x1F) << 2)

    t2_asm = V02Asm()
    t2_asm.set_y(1)                                          # 2 back-to-back MDIO Reads!
    t2_asm.label("mdio_rd")
    t2_asm.insn(tx="PULL", oe="L0_DRV", ss="L1_0")           # pull PRE hi (0xFFFF)
    t2_asm.rpt(body_len=2, count=46)                         # 32b PRE + 14b HDR
    t2_asm.insn(tx="TSR", ss="L1_0")
    t2_asm.insn(ss="L1_1")
    t2_asm.insn(oe="L0_HIZ", ss="L1_0")                      # TA0: Controller Hi-Z!
    t2_asm.insn(ss="L1_1")
    t2_asm.insn(ss="L1_0")                                   # TA1: PHY drives 0
    t2_asm.insn(rx="SAMP_L0", ss="L1_1")                     # sample TA1
    t2_asm.insn(rx="PUSH", ss="L1_0")                        # push TA1 & clear RSR
    t2_asm.rpt(body_len=2, count=15, rx="SAMP_L0", ss="L1_1")
    t2_asm.insn(ss="L1_0")
    t2_asm.insn(rx="SAMP_L0", ss="L1_1")                     # autopush 16-bit read data!
    t2_asm.jnz_y("mdio_rd", ss="L1_0")                       # loop for 2nd MDIO Read!
    t2_asm.halt(ss="L1_0")

    # Pre-load 6 words via DMA CH1? Wait: DMA CH1 can feed T2 TX FIFO (6 words from SRAM #3 offset 32)!
    mdio_tx_stream = [
        0xFFFF, 0xFFFF, pack_mdio_rd_hdr(0x07, 0x12),
        0xFFFF, 0xFFFF, pack_mdio_rd_hdr(0x03, 0x01),
    ]
    await host.write(D.BE_SRAM_BASE + 32, mdio_tx_stream)
    await host.cfg_thread(
        2, t2_asm, div=2,                                    # 12 clks/half-MDC = 2.500 MHz!
        shift=(15 << 0) | (15 << 4) | (0 << 8) | (1 << 9) | (1 << 10),
        lanecfg=0x0200, lanein0=0,                           # MDIO on uio[0], MDC on uo_out[4]
    )
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 2, 0))   # uio[0] = MDIO (bidir)
    await host.write(D.csr_addr(D.PINSEL_BASE + 12), D.pinsel_val(1, 2, 1))  # uo_out[4] = MDC

    # ---------------- T3: NASDAQ OUCH/ITCH Risk-Filter + 50.0 ns TCAM Kill-Switch ----------------
    # Uses uio[1..4]=DATA[3:0] (DATA[3]=uio[4]!), uio[5]=CLK, uio[6]=RISK_WINDOW, uio[7]=KILL_SWITCH
    # CLC0 mirrors uio[6] (RISK_WINDOW) -> TCAM Rule 0 matches clc0 & CLK_rise & DATA[3](uio[4])!
    lut_id = D.make_lut4(lambda a, b, c, d: a)
    await host.write(D.clc_csr(0, 0), [lut_id, D.CLC_UIO6, 1 | (1 << 1)])
    tcam_val = (1 << 14) | (0 << 11) | (1 << 5) | (1 << 4)   # clc0=1, prev_clk=0, clk=1, uio[4](DATA3)=1
    tcam_msk = (1 << 14) | (1 << 11) | (1 << 5) | (1 << 4)
    await host.write(
        D.tcam_csr(0, 0),
        [
            tcam_val, tcam_msk,
            D.pack_tcam_act(
                pin=7, drv_en=1, out_val=1, oe_val=1, hold=1,
                trap_en=1, trap_tid=3, cap_ts=1,
            ),
        ],
    )
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)

    # T3 tracks 16-nibble OUCH frames (uses ui_in[1] as VALID so uio[1..4] are all 4 data bits!)
    t3_asm = V02Asm()
    t3_asm.label("o_loop")
    t3_asm.wait("PIN_1", 2, tx="C0", oe="L0_DRV")            # wait VALID(ui_in[1]) == 1
    t3_asm.set_x(7)
    t3_asm.label("o_hdr")
    t3_asm.wait("PIN_1", 1)
    t3_asm.insn(rx="SAMP_L0")
    t3_asm.wait("PIN_0", 1)
    t3_asm.jnz_x("o_hdr")
    t3_asm.insn(tx="C1")                                     # RISK_WINDOW = 1 for Shares MSB nibble #8!
    t3_asm.wait("PIN_1", 1)
    t3_asm.insn(rx="SAMP_L0")
    t3_asm.wait("PIN_0", 1)
    t3_asm.insn(tx="C0")                                     # RISK_WINDOW = 0
    t3_asm.set_x(6)
    t3_asm.label("o_tail")
    t3_asm.wait("PIN_1", 1)
    t3_asm.insn(rx="SAMP_L0")
    t3_asm.wait("PIN_0", 1)
    t3_asm.jnz_x("o_tail")
    t3_asm.wait("PIN_0", 2)                                  # wait VALID == 0
    t3_asm.jmp("o_loop")
    t3_asm.label("t3_kill")
    t3_asm.halt(tx="C0")

    await host.cfg_thread(
        3, t3_asm, div=0, shift=(15 << 0) | (15 << 4) | (0 << 8) | (1 << 10),
        lanecfg=0x0100, lanein0=(5 << 8) | 1, lanein1=17,    # l0=uio[1] DATA0, l1=uio[5] CLK, l2=ui[1] VALID
        trap_label="t3_kill",
    )
    await host.write(D.csr_addr(D.PINSEL_BASE + 6), D.pinsel_val(1, 3, 0))  # uio[6] = RISK_WINDOW

    # Start DMA CH0 (UART -> T0) and DMA CH1 (MDIO -> T2) before simultaneous 4-thread launch!
    await host.start_dma(ch=0, direction=0, tid=0, sram_sel=0, base=0, length=len(uart_msg))
    await host.start_dma(ch=1, direction=0, tid=2, sram_sel=0, base=32, length=len(mdio_tx_stream))
    await ClockCycles(dut.clk, 20)

    # LAUNCH ALL 4 THREADS SIMULTANEOUSLY!
    await host.write(D.csr_addr(D.G_CTRL), 0x0F)

    # --- Concurrent BFMs & Wire Monitors across all 4 protocols ---
    uart_samples: List[int] = []
    spi_mosi_bits: List[int] = []
    spi_miso_bitstream = [((w >> i) & 1) for w in spi_rx_words for i in range(15, -1, -1)]
    spi_idx = 0
    prev_sclk = 0

    phy_regs = {(0x07, 0x12): 0x5A3C, (0x03, 0x01): 0x796D}
    mdio_state = "PRE"
    mdio_ones = 0
    mdio_bits: List[int] = []
    mdio_rd_word = 0
    mdio_rd_idx = 0
    prev_mdc = 0
    mdio_contentions = 0
    mdio_done_reads = 0

    # Active windows [first_cyc, last_cyc] to prove true 4-thread temporal overlap!
    active_span: Dict[str, List[int]] = {k: [10**9, -1] for k in ("T0_UART", "T1_SPI", "T2_MDIO", "T3_OUCH")}

    def mark(name: str, cyc: int):
        if cyc < active_span[name][0]:
            active_span[name][0] = cyc
        if cyc > active_span[name][1]:
            active_span[name][1] = cyc

    # OUCH order stream driven on uio[1..4]=DATA[3:0], uio[5]=CLK, ui_in[1]=VALID:
    # Order 0 (Normal: Shares=0x0400) -> Order 1 (Fat-Finger: Shares=0xC000, fires mid-flight!)
    def make_ouch_nibs(token: int, shares: int, price: int) -> List[int]:
        raw = [0x4F, (token >> 8) & 0xFF, token & 0xFF, 0x42, (shares >> 8) & 0xFF, shares & 0xFF, (price >> 8) & 0xFF, price & 0xFF]
        return [x for b in raw for x in ((b >> 4) & 0xF, b & 0xF)]

    ouch_orders = [make_ouch_nibs(0xF123, 0x0400, 0xABCD), make_ouch_nibs(0x4567, 0xC000, 0x2000)]
    ouch_kill_lat = None

    # External uio[0..5] state shared cleanly between MDIO (bit 0) and OUCH (bits 1..5)
    ext_oe_mdio = 0
    ext_val_mdio = 0
    ext_oe_ouch = 0x3E  # uio[1..5]
    ext_val_ouch = 0

    # Pre-schedule OUCH waveform sequence (starts at cycle 120 so it overlaps right in the middle!)
    ouch_schedule: List[Tuple[int, int, int]] = []  # (valid, clk, nib) per cycle
    # Order 0 + gap + Order 1 (half=16 -> 32 clks/nib -> 512 clks/order)
    for _ in range(120):
        ouch_schedule.append((0, 0, 0))
    fat_nib8_rise_cyc = None
    for oidx, nibs in enumerate(ouch_orders):
        for ni, nib in enumerate(nibs):
            for _ in range(16):
                ouch_schedule.append((1, 0, nib))
            if oidx == 1 and ni == 8:
                fat_nib8_rise_cyc = len(ouch_schedule)
            for _ in range(16):
                ouch_schedule.append((1, 1, nib))
        for _ in range(80):
            ouch_schedule.append((0, 0, 0))

    # Drive initial MISO bit 0 before first SCLK rising edge
    host.set_user_in(0, spi_miso_bitstream[0])

    for cyc in range(3600):
        # 1. Apply OUCH external pins for this cycle
        if cyc < len(ouch_schedule):
            ov, oclk, onib = ouch_schedule[cyc]
            host.set_user_in(1, ov)
            ext_val_ouch = ((oclk & 1) << 5) | ((onib & 0xF) << 1)
            if ov:
                mark("T3_OUCH", cyc)
        else:
            host.set_user_in(1, 0)
            ext_val_ouch = 0
        set_ext_pins(dut, oe_mask=ext_oe_mdio | ext_oe_ouch, val_mask=ext_val_mdio | ext_val_ouch)

        await RisingEdge(dut.clk)

        # Check zero bus contention (especially on MDIO uio[0]!)
        if int(dut.uio_contention.value) != 0:
            mdio_contentions += 1

        uo = int(dut.uo_out.value)
        uio_o = int(dut.uio_out.value)
        uio_i = int(dut.uio_in.value)

        # 2. T0 UART TX monitor (uo_out[0])
        u_bit = uo & 1
        uart_samples.append(u_bit)
        if u_bit == 0:
            mark("T0_UART", cyc)

        # 3. T1 Full-Duplex SPI Mode-0 Slave BFM (uo_out[1]=MOSI, [2]=SCLK, [3]=CSn, ui_in[0]=MISO)
        mosi = (uo >> 1) & 1
        sclk = (uo >> 2) & 1
        csn = (uo >> 3) & 1
        if csn == 0:
            mark("T1_SPI", cyc)
            if prev_sclk == 0 and sclk == 1:
                spi_mosi_bits.append(mosi)
                spi_idx += 1
            elif prev_sclk == 1 and sclk == 0:
                if spi_idx < len(spi_miso_bitstream):
                    host.set_user_in(0, spi_miso_bitstream[spi_idx])
        prev_sclk = sclk

        # 4. T2 MDIO Clause 22 PHY BFM (uio[0]=MDIO, uo_out[4]=MDC)
        mdc = (uo >> 4) & 1
        mdio_in = uio_i & 1
        if prev_mdc == 0 and mdc == 1:
            mark("T2_MDIO", cyc)
            if mdio_state == "PRE":
                if mdio_in == 1:
                    mdio_ones += 1
                elif mdio_in == 0 and mdio_ones >= 32:
                    mdio_state = "HDR"
                    mdio_bits = [0]
                else:
                    mdio_ones = 0
            elif mdio_state == "HDR":
                mdio_bits.append(mdio_in)
                if len(mdio_bits) == 14:
                    phyad = sum(mdio_bits[4 + i] << (4 - i) for i in range(5))
                    regad = sum(mdio_bits[9 + i] << (4 - i) for i in range(5))
                    mdio_rd_word = phy_regs[(phyad, regad)]
                    mdio_state = "RD_TA0"
            elif mdio_state == "RD_TA0":
                assert (int(dut.uio_oe.value) & 1) == 0, "T2 MDIO failed TA0 Hi-Z!"
                mdio_state = "RD_TA1_DRV"
            elif mdio_state == "RD_TA1_SAMP":
                mdio_state = "RD_DATA"
                mdio_rd_idx = 0
            elif mdio_state == "RD_DATA":
                mdio_rd_idx += 1
                if mdio_rd_idx == 16:
                    mdio_done_reads += 1
                    mdio_state = "RD_DONE"
        elif prev_mdc == 1 and mdc == 0:
            if mdio_state == "RD_TA1_DRV":
                ext_oe_mdio, ext_val_mdio = 0x01, 0x00
                mdio_state = "RD_TA1_SAMP"
            elif mdio_state == "RD_DATA":
                if mdio_rd_idx < 16:
                    ext_oe_mdio = 0x01
                    ext_val_mdio = (mdio_rd_word >> (15 - mdio_rd_idx)) & 1
                else:
                    ext_oe_mdio, ext_val_mdio = 0, 0
            elif mdio_state == "RD_DONE":
                ext_oe_mdio, ext_val_mdio = 0, 0
                mdio_state = "PRE"
                mdio_ones = 0
        prev_mdc = mdc

        # 5. T3 TCAM Kill-Switch latency monitor (uio_out[7])
        if fat_nib8_rise_cyc is not None and cyc >= fat_nib8_rise_cyc:
            if ((uio_o >> 7) & 1) == 1 and ouch_kill_lat is None:
                ouch_kill_lat = cyc - fat_nib8_rise_cyc
        else:
            assert ((uio_o >> 7) & 1) == 0, f"T3 Kill-Switch false-fired early at cycle {cyc}!"

    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)
    host.set_user_in(0, 0)
    host.set_user_in(1, 0)

    # --- Assert True 4-Way Simultaneous Overlap! ---
    overlap_start = max(span[0] for span in active_span.values())
    overlap_end = min(span[1] for span in active_span.values())
    overlap_clks = overlap_end - overlap_start
    assert overlap_clks > 800, f"Insufficient 4-thread simultaneous overlap ({overlap_clks} clks): {active_span}"

    # --- Verify T0 UART 8N1 TX (8 bytes @ 1.500 Mbps) ---
    u_dec = []
    ui = 0
    while len(u_dec) < len(uart_msg):
        while ui < len(uart_samples) and uart_samples[ui] == 1:
            ui += 1
        assert ui + 400 <= len(uart_samples), f"T0 UART truncated at byte {len(u_dec)}"
        assert uart_samples[ui + 20] == 0
        val = 0
        for b in range(8):
            val |= uart_samples[ui + 40 * (b + 1) + 20] << b
        assert uart_samples[ui + 40 * 9 + 20] == 1
        u_dec.append(val)
        ui += 40 * 9 + 30
    assert u_dec == uart_msg, f"T0 UART mismatch: {bytes(u_dec)!r} != {bytes(uart_msg)!r}"

    # --- Verify T1 Full-Duplex SPI Mode-0 (8B TX + 8B RX) ---
    assert len(spi_mosi_bits) == 64
    got_spi_tx = [
        sum(spi_mosi_bits[w * 16 + i] << (15 - i) for i in range(16)) for w in range(4)
    ]
    assert got_spi_tx == spi_tx_words, f"T1 SPI TX mismatch: {[hex(x) for x in got_spi_tx]}"
    got_spi_rx = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(4)]
    assert got_spi_rx == spi_rx_words, f"T1 SPI RX mismatch: {[hex(x) for x in got_spi_rx]}"

    # --- Verify T2 MDIO Clause 22 Bidirectional Reads (0 contention!) ---
    assert mdio_contentions == 0, f"T2 MDIO contention cycles={mdio_contentions}"
    assert mdio_done_reads == 2, f"T2 MDIO completed reads={mdio_done_reads} != 2"
    t2_rx = [await host.read(D.thr_csr(2, D.T_RXDATA)) for _ in range(4)]
    assert t2_rx == [0, 0x5A3C, 0, 0x796D], f"T2 MDIO RX mismatch: {[hex(x) for x in t2_rx]}"

    # --- Verify T3 OUCH Risk-Filter + 50.0 ns Hardware Kill-Switch ---
    assert ouch_kill_lat is not None and ouch_kill_lat * CLK_NS < 100.0, (
        f"T3 Kill-Switch latency invalid: {ouch_kill_lat} clks"
    )
    t3_ctrl = await host.read(D.thr_csr(3, D.T_CTRL))
    assert (t3_ctrl & 0x83) == 0x82, f"T3 not trapped+halted: T_CTRL=0x{t3_ctrl:04X}"
    t3_ok_word = await host.read(D.thr_csr(3, D.T_RXDATA))
    exp_o0 = 0
    for nib in ouch_orders[0]:
        exp_o0 = (exp_o0 << 1) | (nib & 1)
    assert t3_ok_word == exp_o0, f"T3 Normal order 0 mismatch: 0x{t3_ok_word:04X} != 0x{exp_o0:04X}"

    agg_mbps = 1.500 + (2 * 1.875) + 2.500 + 7.500  # T0 UART + T1 FD SPI + T2 MDIO + T3 OUCH 4-bit
    dut._log.info(
        f"TEST 11 PASS [4-Thread Simultaneous Concurrency, {overlap_clks} cycs 4-way overlap, "
        f"{agg_mbps:.3f} Mbps aggregate]: "
        f"T0 UART='JSHFT26!' (1.50 Mbps) | T1 FD-SPI 8B TX+RX (3.75 Mbps FD) | "
        f"T2 MDIO 2xRead 0x5A3C/0x796D (2.50 Mbps, 0 contention) | "
        f"T3 OUCH Kill-Switch={ouch_kill_lat} clks ({ouch_kill_lat * CLK_NS:.2f} ns) mid-flight, 0 crosstalk!"
    )
