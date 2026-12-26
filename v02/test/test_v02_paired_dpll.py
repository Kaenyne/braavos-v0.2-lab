"""
BRAAVOS v0.2 Wave 7C — Unified `braavos_pair` + 2x Hardware DPLL Live RTL Suite:
  1. Hardware pair comparator contract (equal pairs, Fault 1 data mismatch in both
     arrival orders, Fault 2 same-producer overrun in both orders, Fault 3 exact
     skew-window deadline boundary G=W+1 vs G=W+2, and both-silent).
  2. Live paired 64-byte (512-bit) 10BASE-T Ethernet with oppositely drifting peers
     (+1.0% vs -1.0%, 2.0% relative skew, >10 bit-periods accumulated skew) into
     DPLL0 (T0) + DPLL1 (T1) -> braavos_pair (32/32 matched words, 12-byte SPI verdict).
  3. Same oppositely drifting 64-byte 10BASE-T peers with a single 1-bit flip in
     byte #41 of Peer B -> exact count=20, Fault 1, and frozen disagreeing 16-bit words.
  4. Live paired 32-byte (36-byte wire, >300 stuffed NRZI bits) USB 1.1 Low-Speed
     with opposite drift (+1.5% vs -1.5%, 3.0% relative skew, mid-packet lead crossover)
     and Ext 1 EMI glitch filtering -> bit-exact 36/36 match AND single-byte fault
     localization.
  5. Backwards compatibility: disabling PAIR_CTRL cleanly restores normal T0/T1 RX
     FIFO operation on the same run without reset.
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

    async def read_with_bytes(self, addr: int, n: int = 1):
        tx = [0x03, (addr >> 8) & 0xFF, addr & 0xFF, 0x00] + [0x00] * (2 * n)
        rx = await self.xfer(tx)
        d = rx[4:]
        words = [(d[2 * i] << 8) | d[2 * i + 1] for i in range(n)]
        return words, len(tx)

    async def load_program(self, tid: int, prog, origin: int = 0):
        await self.write(D.code_addr_lo(tid, origin), prog.to_u16_words())

    async def set_wheel(self, slots, enable: bool = True):
        tdm_cfg, w0, w1 = D.pack_wheel(slots)
        if not enable:
            tdm_cfg &= ~(1 << 3)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)
        return tdm_cfg


_clk_task = None
_powered_up = False


async def _power_up(dut):
    """Gate-level only: initialize PDK flops/latches with POWERUP_SEED if not pre-seeded."""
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
        # Flat Yosys $_* cell netlists pre-initialize every flop via +POWERUP_SEED in cells_randinit.v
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
        f"power-up (POWERUP_SEED={seed}): {len(flops)} flops and {len(latches)} latches randomized"
    )


async def reset_dut(dut, period_ns: float = 16.668) -> V02Host:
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
        await _power_up(dut)
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return V02Host(dut)


def _s16(val: int) -> int:
    return val - 0x10000 if (val & 0x8000) else val


def _pack_pair_ctrl(enable: bool, window: int = 0) -> int:
    return ((window & 0xFF) << 8) | (1 if enable else 0)


def _decode_pair_status(status: int) -> dict:
    return {
        "fault": status & 0x3,
        "enabled": (status >> 2) & 0x1,
        "pending": (status >> 3) & 0x1,
        "first_tid": (status >> 4) & 0x1,
        "age": (status >> 8) & 0xFF,
    }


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


# Loopback program: pulls `count` 16-bit words from TX FIFO, shifts LSB-first
# out lane0 -> uio[tid] -> lane_in[0] -> RSR autopush (16-bit).
# On a 4-slot wheel (4 clks/slot), tx=TSR -> 2-FF sync (2 clks) -> next slot rx=SAMP_L0.
_LOOPBACK_PROG = assemble("""
word_loop:
    pull_wait rx=CLR
    rpt 2, 16
    insn tx=TSR oe=L0_DRV
    insn rx=SAMP_L0
    jnz_x word_loop
    halt oe=L0_HIZ
""")


async def _run_loopback_pair(
    host: V02Host,
    dut,
    t0_words,
    t1_words,
    wheel,
    pair_window: int,
    t0_prog=_LOOPBACK_PROG,
    t1_prog=_LOOPBACK_PROG,
    pair_enable: bool = True,
):
    """Run deterministic 16-bit word sequences on T0 (uio[0]) and T1 (uio[1])."""
    # Pause wheel at wheel_idx=0 so T0 and T1 launch with deterministic phase
    await host.set_wheel(wheel, enable=False)
    await host.write(D.csr_addr(D.G_CTRL), 0x00F0)  # stop all threads

    # Map T0 lane0 -> uio[0], T1 lane0 -> uio[1]
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 1, 0))

    shift_16 = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10)  # 16b TX/RX, LSB-first, autopush
    await host.load_program(0, t0_prog)
    await host.load_program(1, t1_prog)

    for tid, words in ((0, t0_words), (1, t1_words)):
        await host.write(D.thr_csr(tid, D.T_SHIFT), shift_16)
        await host.write(D.thr_csr(tid, D.T_LANEIN0), tid)
        await host.write(D.thr_csr(tid, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(tid, D.T_XREG), max(len(words) - 1, 0))
        for w in words:
            await host.write(D.thr_csr(tid, D.T_TXDATA), w)

    await host.write(D.csr_addr(D.PAIR_CTRL), _pack_pair_ctrl(pair_enable, pair_window))

    # Start threads while wheel is paused, then enable wheel from slot 0
    start_mask = (1 if t0_words else 0) | (2 if t1_words else 0)
    await host.write(D.csr_addr(D.G_CTRL), start_mask)
    await host.set_wheel(wheel, enable=True)

    await ClockCycles(dut.clk, 1600)
    return await host.read(D.csr_addr(D.PAIR_STATUS), n=4)


# =============================================================================
# TEST 1: Hardware Pair Comparator Contract (All 5 States + Exact Skew Boundary)
# =============================================================================
@cocotb.test()
async def test_01_pair_monitor_contract(dut):
    """Verify all 5 braavos_pair states on live RTL: equal pairs, Fault 1 mismatch
    in both arrival orders, Fault 2 duplicate producer in both orders, Fault 3
    deadline timeout at exact boundary G=W+1 vs G=W+2, and both-silent."""
    host = await reset_dut(dut)

    # 1. Equal pairs: 4 distinct 16-bit words match cleanly
    seq_eq = [0x1234, 0xABCD, 0x55AA, 0xBEEF]
    st, cnt, w1, w2 = await _run_loopback_pair(
        host, dut, seq_eq, seq_eq, wheel=[0, 1, 2, 3], pair_window=16
    )
    d = _decode_pair_status(st)
    assert d["enabled"] == 1 and d["fault"] == 0 and d["pending"] == 0, f"Equal pairs status={d}"
    assert cnt == 4, f"Expected count=4, got {cnt}"

    # Verify PAIR_CTRL write clears prior evidence cleanly
    await host.write(D.csr_addr(D.PAIR_CTRL), _pack_pair_ctrl(True, 16))
    st, cnt, w1, w2 = await host.read(D.csr_addr(D.PAIR_STATUS), n=4)
    assert cnt == 0 and w1 == 0 and w2 == 0 and _decode_pair_status(st)["fault"] == 0

    # 2a. Fault 1 (data mismatch, T0-first arrival order)
    seq_a = [0x1001, 0x2002, 0x55AA, 0x9999]
    seq_b = [0x1001, 0x2002, 0x55AB, 0x9999]
    st, cnt, w1, w2 = await _run_loopback_pair(
        host, dut, seq_a, seq_b, wheel=[0, 1, 2, 3], pair_window=16
    )
    d = _decode_pair_status(st)
    assert d["fault"] == 1 and d["first_tid"] == 0 and d["pending"] == 0, f"Fault1 T0-first status={d}"
    assert cnt == 2, f"Expected count=2 before mismatch, got {cnt}"
    assert w1 == 0x55AA and w2 == 0x55AB, f"Frozen operands wrong: first=0x{w1:04X}, second=0x{w2:04X}"

    # 2b. Fault 1 (data mismatch, T1-first arrival order via wheel [1, 0, 2, 3])
    seq_a2 = [0xCAFE, 0xBEEF, 0x3333]
    seq_b2 = [0xCAFE, 0xDEAD, 0x3333]
    st, cnt, w1, w2 = await _run_loopback_pair(
        host, dut, seq_a2, seq_b2, wheel=[1, 0, 2, 3], pair_window=16
    )
    d = _decode_pair_status(st)
    assert d["fault"] == 1 and d["first_tid"] == 1 and d["pending"] == 0, f"Fault1 T1-first status={d}"
    assert cnt == 1, f"Expected count=1 before mismatch, got {cnt}"
    assert w1 == 0xDEAD and w2 == 0xBEEF, f"T1-first operands wrong: first=0x{w1:04X}, second=0x{w2:04X}"

    # 3a. Fault 2 (same producer twice: T0 pushes twice while T1 does not run)
    st, cnt, w1, w2 = await _run_loopback_pair(
        host, dut, [0x1111, 0x2222], [], wheel=[0, 1, 2, 3], pair_window=250
    )
    d = _decode_pair_status(st)
    assert d["fault"] == 2 and d["first_tid"] == 0, f"Fault2 T0-lead status={d}"
    assert cnt == 0 and w1 == 0x1111 and w2 == 0x2222, (
        f"Fault2 T0-lead evidence: cnt={cnt}, w1=0x{w1:04X}, w2=0x{w2:04X}"
    )

    # 3b. Fault 2 (same producer twice: T1 pushes twice while T0 does not run)
    st, cnt, w1, w2 = await _run_loopback_pair(
        host, dut, [], [0x3333, 0x4444], wheel=[0, 1, 2, 3], pair_window=250
    )
    d = _decode_pair_status(st)
    assert d["fault"] == 2 and d["first_tid"] == 1, f"Fault2 T1-lead status={d}"
    assert cnt == 0 and w1 == 0x3333 and w2 == 0x4444, (
        f"Fault2 T1-lead evidence: cnt={cnt}, w1=0x{w1:04X}, w2=0x{w2:04X}"
    )

    # 4. Fault 3 (missing partner timeout at exact skew boundary G=W+1 vs G=W+2)
    # On 4-slot wheel [0, 1, 2, 3] launched from wheel_idx=0:
    #   T0 commits rx=PUSH at clock 6; T1 with dly=2 commits rx=PUSH at clock 15 => gap G = 9 clocks.
    #   Window W=8 accepts gaps 1..9 (PASS); Window W=7 accepts gaps 1..8 (Fault 3 at age=7).
    dut.uio_ext_oe.value = 0x3
    dut.uio_ext_val.value = 0x3
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), 0)
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), 0)

    prog_t0_exact = assemble("""
        insn rx=SAMP_L0
        insn rx=PUSH
        halt
    """)
    prog_t1_gap9 = assemble("""
        insn rx=SAMP_L0 [2]
        insn rx=PUSH
        halt
    """)

    for win, exp_fault, exp_cnt in ((8, 0, 1), (7, 3, 0)):
        await host.set_wheel([0, 1, 2, 3], enable=False)
        await host.write(D.csr_addr(D.G_CTRL), 0x00F0)
        await host.load_program(0, prog_t0_exact)
        await host.load_program(1, prog_t1_gap9)
        no_ap = (15 << 0) | (15 << 4) | (1 << 8)  # 16b LSB-first, autopush=0
        for tid in (0, 1):
            await host.write(D.thr_csr(tid, D.T_SHIFT), no_ap)
            await host.write(D.thr_csr(tid, D.T_LANEIN0), tid)
            await host.write(D.thr_csr(tid, D.T_PC_CFG), 0)
        await host.write(D.csr_addr(D.PAIR_CTRL), _pack_pair_ctrl(True, win))
        await host.write(D.csr_addr(D.G_CTRL), 0x0003)
        await host.set_wheel([0, 1, 2, 3], enable=True)
        await ClockCycles(dut.clk, 80)

        st, cnt, w1, w2 = await host.read(D.csr_addr(D.PAIR_STATUS), n=4)
        d = _decode_pair_status(st)
        assert d["fault"] == exp_fault and cnt == exp_cnt, (
            f"Skew boundary W={win} (G=9): expected fault={exp_fault} cnt={exp_cnt}, "
            f"got status={d} cnt={cnt}"
        )
        if exp_fault == 3:
            assert d["age"] == 7 and d["first_tid"] == 0 and w1 == 0x8000 and w2 == 0, (
                f"Fault3 boundary evidence mismatch: status={d}, w1=0x{w1:04X}, w2=0x{w2:04X}"
            )

    # 5. Both-silent: enabled comparator with idle threads records count=0, fault=0
    silent_prog = assemble("""
        nop [7]
        halt
    """)
    await host.set_wheel([0, 1, 2, 3], enable=False)
    await host.load_program(0, silent_prog)
    await host.load_program(1, silent_prog)
    await host.write(D.csr_addr(D.PAIR_CTRL), _pack_pair_ctrl(True, 16))
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)
    await host.set_wheel([0, 1, 2, 3], enable=True)
    await ClockCycles(dut.clk, 120)

    st, cnt, w1, w2 = await host.read(D.csr_addr(D.PAIR_STATUS), n=4)
    d = _decode_pair_status(st)
    assert d["enabled"] == 1 and d["fault"] == 0 and d["pending"] == 0 and cnt == 0, (
        f"Both-silent mismatch: status={d}, cnt={cnt}"
    )

    dut._log.info("TEST 1 PASS: All 5 braavos_pair states + exact G=W+1/W+2 boundary verified.")


# =============================================================================
# Helper for Tests 2 & 3: Dual Independently Drifting 10BASE-T Peers -> 2x DPLL -> braavos_pair
# =============================================================================
async def _run_paired_10baset_64b(
    dut,
    words_a,
    words_b,
    drift_a: float = +0.010,
    drift_b: float = -0.010,
    pair_window: int = 96,
):
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2])  # 3-slot wheel (20 MHz per thread)

    # Differential RX inputs: Peer A on uio[0:1] (DPLL0 -> T0), Peer B on uio[2:3] (DPLL1 -> T1)
    dut.uio_ext_oe.value = 0x0F
    dut.uio_ext_val.value = 0x00

    rx_prog_t0 = assemble("""
    word_loop:
        rpt 1, 16
        wait_dpll 0, 1 rx=SAMP_L0
        jflag NOT_EOF word_loop
        halt
    """)
    rx_prog_t1 = assemble("""
    word_loop:
        rpt 1, 16
        wait_dpll 1, 1 rx=SAMP_L0
        jflag NOT_EOF word_loop
        halt
    """)

    await host.load_program(0, rx_prog_t0)
    await host.load_program(1, rx_prog_t1)

    shift_16 = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10)  # 16-bit LSB-first autopush
    await host.write(D.thr_csr(0, D.T_SHIFT), shift_16)
    await host.write(D.thr_csr(0, D.T_LANEIN0), D.LANE_DPLL0_BIT)
    await host.write(D.thr_csr(0, D.T_PC_CFG), 0)

    await host.write(D.thr_csr(1, D.T_SHIFT), shift_16)
    await host.write(D.thr_csr(1, D.T_LANEIN0), D.LANE_DPLL1_BIT)
    await host.write(D.thr_csr(1, D.T_PC_CFG), 0)

    # Configure DPLL0 (uio[0]=RD+, uio[1]=RD-) and DPLL1 (uio[2]=RD+, uio[3]=RD-)
    dpll_ctrl = (
        (1 << 0)                         # en
        | (1 << 1)                       # manchester=1
        | (1 << 2)                       # diff_en=1
        | (D.DPLL_START_CARRIER << 3)    # start on differential carrier
        | (0 << 5)                       # kp_shift=0 (err/2)
        | (1 << 7)                       # ki_en=1
        | (2 << 8)                       # ki_shift=2 (+/-4 per edge)
    )
    for unit, (pin_p, pin_n) in ((0, (0, 1)), (1, (2, 3))):
        await host.write(D.dpll_csr(unit, 1), 10923)  # round(65536 * 10e6 / 60e6)
        await host.write(D.dpll_csr(unit, 2), (pin_p << 0) | (pin_n << 4) | (4 << 8))
        await host.write(D.dpll_csr(unit, 0), dpll_ctrl)

    # Enable hardware lockstep comparator before starting T0 and T1
    await host.write(D.csr_addr(D.PAIR_CTRL), _pack_pair_ctrl(True, pair_window))
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)  # start T0 and T1
    await ClockCycles(dut.clk, 12)

    bits_a = [(w >> b) & 1 for w in words_a for b in range(16)]
    bits_b = [(w >> b) & 1 for w in words_b for b in range(16)]
    hb_a = (6.0 / (1.0 + drift_a)) / 2.0
    hb_b = (6.0 / (1.0 + drift_b)) / 2.0
    total_hb = len(bits_a) * 2
    init_a, init_b = 1.3, 2.1
    total_clks = int(max(init_a + total_hb * hb_a, init_b + total_hb * hb_b)) + 4

    for c in range(total_clks):
        val = 0
        ta = c - init_a
        if ta >= 0.0:
            ha = int(ta / hb_a)
            if ha < total_hb:
                ba = bits_a[ha >> 1]
                pa, na = (1 - ba, ba) if (ha & 1) == 0 else (ba, 1 - ba)
                val |= (pa << 0) | (na << 1)

        tb = c - init_b
        if tb >= 0.0:
            hb = int(tb / hb_b)
            if hb < total_hb:
                bb = bits_b[hb >> 1]
                pb, nb = (1 - bb, bb) if (hb & 1) == 0 else (bb, 1 - bb)
                val |= (pb << 2) | (nb << 3)

        dut.uio_ext_val.value = val
        await RisingEdge(dut.clk)

    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 140)

    t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    t1_ctrl = await host.read(D.thr_csr(1, D.T_CTRL))
    dpll0_stat = await host.read(D.dpll_csr(0, 4))
    dpll0_trim = _s16(await host.read(D.dpll_csr(0, 5)))
    dpll1_stat = await host.read(D.dpll_csr(1, 4))
    dpll1_trim = _s16(await host.read(D.dpll_csr(1, 5)))
    verdict_words, spi_verdict_bytes = await host.read_with_bytes(D.csr_addr(D.PAIR_STATUS), n=4)

    return {
        "t0_ctrl": t0_ctrl,
        "t1_ctrl": t1_ctrl,
        "dpll0_stat": dpll0_stat,
        "dpll0_trim": dpll0_trim,
        "dpll1_stat": dpll1_stat,
        "dpll1_trim": dpll1_trim,
        "verdict": verdict_words,
        "spi_verdict_bytes": spi_verdict_bytes,
    }


# =============================================================================
# TEST 2: Paired Oppositely Drifting 64-Byte 10BASE-T Ethernet Match (+1% vs -1%)
# =============================================================================
@cocotb.test()
async def test_02_drifting_paired_10baset_64b_match(dut):
    """Run two independently clocked 10BASE-T peers with opposite drift (+1.0% vs -1.0%,
    2.0% relative skew, >10 bit-periods accumulated skew) into DPLL0/DPLL1 -> braavos_pair
    and verify 32/32 matched 16-bit checkpoint words with compact 12-byte SPI verdict readback."""
    rng = random.Random(0xC403_10B7)
    rx_words = [0x5555, 0xD555] + [rng.getrandbits(16) for _ in range(30)]
    assert len(rx_words) == 32

    res = await _run_paired_10baset_64b(dut, rx_words, rx_words, drift_a=+0.010, drift_b=-0.010)
    st, cnt, w1, w2 = res["verdict"]
    d = _decode_pair_status(st)

    assert (res["t0_ctrl"] & 0x3) == 0x2, f"T0 did not halt cleanly: 0x{res['t0_ctrl']:04X}"
    assert (res["t1_ctrl"] & 0x3) == 0x2, f"T1 did not halt cleanly: 0x{res['t1_ctrl']:04X}"
    assert (res["t0_ctrl"] & (1 << 4)) != 0, "T0 RX FIFO should remain empty in pair_mode"
    assert (res["t1_ctrl"] & (1 << 4)) != 0, "T1 RX FIFO should remain empty in pair_mode"

    assert (res["dpll0_stat"] & (1 << 1)) != 0 and (res["dpll0_stat"] & (1 << 3)) == 0
    assert (res["dpll1_stat"] & (1 << 1)) != 0 and (res["dpll1_stat"] & (1 << 3)) == 0
    assert res["dpll0_trim"] > 0, f"Expected positive DPLL0 trim for +1.0%, got {res['dpll0_trim']}"
    assert res["dpll1_trim"] < 0, f"Expected negative DPLL1 trim for -1.0%, got {res['dpll1_trim']}"

    assert d["enabled"] == 1 and d["fault"] == 0 and d["pending"] == 0, f"Pair status={d}"
    assert cnt == 32, f"Expected PAIR_COUNT=32, got {cnt}"
    assert res["spi_verdict_bytes"] == 12, f"Expected 12-byte SPI verdict burst, got {res['spi_verdict_bytes']}"

    dut._log.info(
        f"TEST 2 PASS: 64B (512b) paired 10BASE-T (+1.0% vs -1.0%) matched {cnt}/32 words, "
        f"fault=0, DPLL0 trim={res['dpll0_trim']:+d}, DPLL1 trim={res['dpll1_trim']:+d}, "
        f"host verdict={res['spi_verdict_bytes']}B SPI (vs 136B dual-frame readback)."
    )


# =============================================================================
# TEST 3: Paired Oppositely Drifting 64-Byte 10BASE-T Single-Bit Fault (Byte #41)
# =============================================================================
@cocotb.test()
async def test_03_drifting_paired_10baset_64b_single_bit_fault(dut):
    """Inject a single 1-bit flip in byte #41 (word #20, bit 11) of Peer B during
    oppositely drifting (+1.0% vs -1.0%) 64-byte 10BASE-T reception and verify exact
    count=20, Fault 1, and frozen disagreeing words in PAIR_FIRST / PAIR_SECOND."""
    rng = random.Random(0xC403_FA17)
    words_a = [0x5555, 0xD555] + [rng.getrandbits(16) for _ in range(30)]
    words_b = list(words_a)
    # Byte #41 (0-indexed) is the high byte of word #20; flip bit 3 of byte #41 -> bit 11 of word #20
    fault_word_idx = 20
    flip_mask = 1 << 11
    words_b[fault_word_idx] ^= flip_mask

    res = await _run_paired_10baset_64b(dut, words_a, words_b, drift_a=+0.010, drift_b=-0.010)
    st, cnt, w1, w2 = res["verdict"]
    d = _decode_pair_status(st)

    assert (res["t0_ctrl"] & 0x3) == 0x2 and (res["t1_ctrl"] & 0x3) == 0x2
    assert (res["dpll0_stat"] & (1 << 1)) != 0 and (res["dpll0_stat"] & (1 << 3)) == 0
    assert (res["dpll1_stat"] & (1 << 1)) != 0 and (res["dpll1_stat"] & (1 << 3)) == 0
    assert res["dpll0_trim"] > 0 and res["dpll1_trim"] < 0

    assert d["enabled"] == 1 and d["fault"] == 1 and d["pending"] == 0, f"Expected Fault 1, got {d}"
    assert d["first_tid"] == 0, f"Fast +1.0% Peer A (T0) should arrive first at word 20, got tid={d['first_tid']}"
    assert cnt == fault_word_idx, f"Expected exact count={fault_word_idx}, got {cnt}"
    assert w1 == words_a[fault_word_idx] and w2 == words_b[fault_word_idx], (
        f"Frozen mismatch wrong: got (0x{w1:04X}, 0x{w2:04X}), "
        f"exp (0x{words_a[fault_word_idx]:04X}, 0x{words_b[fault_word_idx]:04X})"
    )
    assert (w1 ^ w2) == flip_mask, f"Expected single-bit delta 0x{flip_mask:04X}, got 0x{w1 ^ w2:04X}"

    dut._log.info(
        f"TEST 3 PASS: Single-bit flip in byte #41 localized at word #{cnt} "
        f"(first=0x{w1:04X}, second=0x{w2:04X}, xor=0x{w1 ^ w2:04X}, first_tid={d['first_tid']})."
    )


# =============================================================================
# TEST 4: Paired Drifting USB 1.1 LS NRZI (+1.5% vs -1.5%) + Ext 1 Glitch Filter
# =============================================================================
def _make_usb_dpll_rx_prog(dpll_unit: int):
    return assemble(f"""
    rx_init:
        set_x 6
        set_y 15
    p1_sJ_chk:
        jnz_x p1_sJ_samp
    p1_sJ_samp:
        wait_dpll {dpll_unit} rx=SAMP_L0
        jpin 1 0 p1_sJ_to_sK
        jnz_y p1_sJ_chk
        jmp p2_sJ_chk
    p1_sJ_to_sK:
        set_x 6
        jnz_y p1_sK_chk
        jmp p2_sK_chk

    p1_sK_chk:
        jnz_x p1_sK_samp
    p1_sK_samp:
        wait_dpll {dpll_unit} rx=SAMP_L0_INV
        jpin 1 1 p1_sK_to_sJ
        jnz_y p1_sK_chk
        jmp p2_sK_chk
    p1_sK_to_sJ:
        set_x 6
        jnz_y p1_sJ_chk
        jmp p2_sJ_chk

    p2_sJ_chk:
        jnz_x p2_sJ_samp
        wait_dpll {dpll_unit}
        set_x 6
        jmp p2_sK_chk
    p2_sJ_samp:
        wait_dpll {dpll_unit} rx=SAMP_L0
        jpin 1 0 p2_sJ_to_sK
        jmp p2_sJ_chk
    p2_sJ_to_sK:
        set_x 6
        jmp p2_sK_chk

    p2_sK_chk:
        jnz_x p2_sK_samp
        wait_dpll {dpll_unit}
        set_x 6
        jmp p2_sJ_chk
    p2_sK_samp:
        wait_dpll {dpll_unit} rx=SAMP_L0_INV
        jpin 1 1 p2_sK_to_sJ
        jmp p2_sK_chk
    p2_sK_to_sJ:
        set_x 6
        jmp p2_sJ_chk

    se0_trap:
        halt rx=CLR
    """)


async def _run_paired_usb_ls(dut, payload_a: bytes, payload_b: bytes):
    nrzi_a, exp_a, stuff_a = _encode_usb_ls_wire_packet(0x80, 0xC3, payload_a)
    nrzi_b, exp_b, stuff_b = _encode_usb_ls_wire_packet(0x80, 0xC3, payload_b)
    assert stuff_a >= 10 and stuff_b >= 10

    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])

    # Hold both USB pairs in idle J (Peer A: uio[0]=D-=1, uio[1]=D+=0; Peer B: uio[2]=D-=1, uio[3]=D+=0)
    dut.uio_ext_oe.value = 0x0F
    dut.uio_ext_val.value = 0x05  # bits 0 and 2 high (idle J)
    await ClockCycles(dut.clk, 12)

    # Enable Ext 1 Majority-3 + Symmetric Deglitcher (thresh=2, rejects 1-cycle EMI spikes) on uio[0..3]
    thresh0 = (2 << 0) | (2 << 3) | (2 << 6) | (2 << 9) | (2 << 12)
    await host.write(D.csr_addr(D.EXT1_THRESH0), thresh0)
    await host.write(D.csr_addr(D.EXT1_MAJ3_EN), 0x000F)
    await host.write(D.csr_addr(D.EXT1_DEGL_EN), 0x000F)
    await host.write(D.csr_addr(D.EXT1_BYPASS), 0x1FFF & ~0x000F)
    await host.write(D.csr_addr(D.EXT1_GLITCH_CNT), 0)
    await host.write(D.csr_addr(D.EXT1_GLITCH_FLG), 0x1FFF)
    await ClockCycles(dut.clk, 10)

    prog_t0 = _make_usb_dpll_rx_prog(0)
    prog_t1 = _make_usb_dpll_rx_prog(1)
    await host.load_program(0, prog_t0)
    await host.load_program(1, prog_t1)

    shift_8 = (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10)  # 8-bit LSB-first autopush
    await host.write(D.thr_csr(0, D.T_SHIFT), shift_8)
    await host.write(D.thr_csr(0, D.T_LANECFG), 0x1 << 12)  # trap on Pin-CLC0 (Peer A SE0)
    await host.write(D.thr_csr(0, D.T_LANEIN0), (D.LANE_DPLL0_LAST << 8) | D.LANE_DPLL0_BIT)
    await host.write(D.thr_csr(0, D.T_PC_CFG), (prog_t0.labels["se0_trap"] << 8) | 0)

    await host.write(D.thr_csr(1, D.T_SHIFT), shift_8)
    await host.write(D.thr_csr(1, D.T_LANECFG), 0x2 << 12)  # trap on Pin-CLC1 (Peer B SE0)
    await host.write(D.thr_csr(1, D.T_LANEIN0), (D.LANE_DPLL1_LAST << 8) | D.LANE_DPLL1_BIT)
    await host.write(D.thr_csr(1, D.T_PC_CFG), (prog_t1.labels["se0_trap"] << 8) | 0)

    # Pin-CLC0: Peer A SE0 (uio[0]==0 & uio[1]==0, sustain=4 clks)
    # Pin-CLC1: Peer B SE0 (uio[2]==0 & uio[3]==0, sustain=4 clks)
    se0_lut = D.make_lut4(lambda dm, dp, _c, _d: (dm == 0) and (dp == 0))
    clc0_in = (D.CLC_UIO0 << 0) | (D.CLC_UIO1 << 4) | (D.CLC_CONST1 << 8) | (D.CLC_CONST1 << 12)
    clc1_in = (D.CLC_UIO2 << 0) | (D.CLC_UIO3 << 4) | (D.CLC_CONST1 << 8) | (D.CLC_CONST1 << 12)
    await host.write(D.clc_csr(0, 0), [se0_lut, clc0_in, 1 | (4 << 1)])
    await host.write(D.clc_csr(1, 0), [se0_lut, clc1_in, 1 | (4 << 1)])

    # Configure DPLL0 (Peer A, +1.5%) and DPLL1 (Peer B, -1.5%) for USB 1.1 LS (1.5 Mbps)
    dpll_ctrl = (
        (1 << 0)                     # en
        | (0 << 1)                   # manchester=0 (NRZ/NRZI)
        | (1 << 2)                   # diff_en=1
        | (D.DPLL_START_FALL << 3)   # start on J->K falling edge of D-
        | (0 << 5)                   # kp_shift=0 (err/2)
        | (1 << 7)                   # ki_en=1
        | (1 << 8)                   # ki_shift=1 (+/-2 per edge)
    )
    for unit, (pin_p, pin_n) in ((0, (0, 1)), (1, (2, 3))):
        await host.write(D.dpll_csr(unit, 1), 1638)  # round(65536 * 1.5e6 / 60e6)
        await host.write(
            D.dpll_csr(unit, 2), (pin_p << 0) | (pin_n << 4) | (4 << 8) | (1 << 12)
        )
        await host.write(D.dpll_csr(unit, 0), dpll_ctrl)

    # Enable braavos_pair with window=250 (accepts up to 251 clocks of arrival skew)
    await host.write(D.csr_addr(D.PAIR_CTRL), _pack_pair_ctrl(True, 250))
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)  # start T0 and T1
    await ClockCycles(dut.clk, 20)

    # Opposite clock drift: Peer A (+1.5% fast) starts 180 clks after Peer B (-1.5% slow)
    # so the 360-clock total relative skew is centered across [-180, +180] clocks:
    # Peer B leads the first half, Peer A overtakes mid-packet and leads the second half.
    bit_clks_a = 40.0 / 1.015
    bit_clks_b = 40.0 / 0.985
    start_a = 180.0
    start_b = 0.0
    eop_se0_clks = 80.0

    end_a = start_a + len(nrzi_a) * bit_clks_a
    end_b = start_b + len(nrzi_b) * bit_clks_b
    total_clks = int(max(end_a, end_b) + eop_se0_clks) + 80

    for c in range(total_clks):
        # Peer A state (bits 0=D-, 1=D+)
        if c < start_a:
            a_bits = 0x1  # idle J
        elif c < end_a:
            idx_a = int((c - start_a) / bit_clks_a)
            dm_a = nrzi_a[min(idx_a, len(nrzi_a) - 1)]
            # Inject 1-cycle EMI glitch in mid-bit every 400 clocks (rejected by Ext 1)
            if (c % 400) == 220:
                dm_a = 1 - dm_a
            a_bits = (dm_a << 0) | ((1 - dm_a) << 1)
        elif c < end_a + eop_se0_clks:
            a_bits = 0x0  # SE0
        else:
            a_bits = 0x1  # idle J

        # Peer B state (bits 2=D-, 3=D+)
        if c < end_b:
            idx_b = int((c - start_b) / bit_clks_b)
            dm_b = nrzi_b[min(idx_b, len(nrzi_b) - 1)]
            if (c % 400) == 310:
                dm_b = 1 - dm_b
            b_bits = (dm_b << 2) | ((1 - dm_b) << 3)
        elif c < end_b + eop_se0_clks:
            b_bits = 0x0  # SE0
        else:
            b_bits = 0x4  # idle J (bit 2 high)

        dut.uio_ext_val.value = a_bits | b_bits
        await RisingEdge(dut.clk)

    dut.uio_ext_val.value = 0x05
    await ClockCycles(dut.clk, 120)

    t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    t1_ctrl = await host.read(D.thr_csr(1, D.T_CTRL))
    dpll0_stat = await host.read(D.dpll_csr(0, 4))
    dpll0_trim = _s16(await host.read(D.dpll_csr(0, 5)))
    dpll1_stat = await host.read(D.dpll_csr(1, 4))
    dpll1_trim = _s16(await host.read(D.dpll_csr(1, 5)))
    glitch_cnt = await host.read(D.csr_addr(D.EXT1_GLITCH_CNT))
    verdict = await host.read(D.csr_addr(D.PAIR_STATUS), n=4)

    return {
        "t0_ctrl": t0_ctrl,
        "t1_ctrl": t1_ctrl,
        "dpll0_stat": dpll0_stat,
        "dpll0_trim": dpll0_trim,
        "dpll1_stat": dpll1_stat,
        "dpll1_trim": dpll1_trim,
        "glitch_cnt": glitch_cnt,
        "verdict": verdict,
        "exp_a": exp_a,
        "exp_b": exp_b,
        "wire_bits": (len(nrzi_a), len(nrzi_b)),
    }


@cocotb.test()
async def test_04_drifting_paired_usb_32b_match_and_fault(dut):
    """Run two oppositely drifting USB 1.1 LS NRZI peers (+1.5% vs -1.5%, 3.0% relative
    skew) through Ext 1 glitch filtering + DPLL0/DPLL1 -> braavos_pair and verify both
    bit-exact 36/36 match and single-byte fault localization."""
    payload = bytes([
        0xFF, 0x7E, 0xFE, 0xFF, 0xA5, 0x5A, 0xFF, 0xFF,
        0x01, 0x02, 0x03, 0xFC, 0xFF, 0x80, 0x7F, 0xFF,
        0xDE, 0xAD, 0xBE, 0xEF, 0xFF, 0xFF, 0x55, 0xAA,
        0x13, 0x37, 0xFF, 0xE7, 0x00, 0xFF, 0xFF, 0xC3,
    ])
    assert len(payload) == 32

    # Part A: Bit-exact match across 36 bytes (~300+ wire bits) with live EMI spikes
    res_ok = await _run_paired_usb_ls(dut, payload, payload)
    st, cnt, w1, w2 = res_ok["verdict"]
    d = _decode_pair_status(st)

    assert (res_ok["t0_ctrl"] & (1 << 7)) != 0 and (res_ok["t0_ctrl"] & 0x3) == 0x2
    assert (res_ok["t1_ctrl"] & (1 << 7)) != 0 and (res_ok["t1_ctrl"] & 0x3) == 0x2
    assert (res_ok["dpll0_stat"] & (1 << 1)) != 0 and (res_ok["dpll0_stat"] & (1 << 3)) == 0
    assert (res_ok["dpll1_stat"] & (1 << 1)) != 0 and (res_ok["dpll1_stat"] & (1 << 3)) == 0
    assert res_ok["dpll0_trim"] > 8, f"Expected DPLL0 trim > 8, got {res_ok['dpll0_trim']}"
    assert res_ok["dpll1_trim"] < -8, f"Expected DPLL1 trim < -8, got {res_ok['dpll1_trim']}"
    assert res_ok["glitch_cnt"] > 0, f"Expected Ext 1 to reject live EMI spikes, got {res_ok['glitch_cnt']}"
    assert d["enabled"] == 1 and d["fault"] == 0 and d["pending"] == 0, f"USB match status={d}"
    assert cnt == 36, f"Expected 36 matched USB bytes, got {cnt}"

    # Part B: Single-byte fault localization (flip 1 bit in payload byte #19 -> overall byte #21)
    bad_payload = bytearray(payload)
    bad_payload[19] ^= 0x04  # 0xEF -> 0xEB
    res_bad = await _run_paired_usb_ls(dut, payload, bytes(bad_payload))
    st_b, cnt_b, wb1, wb2 = res_bad["verdict"]
    db = _decode_pair_status(st_b)

    fault_byte_idx = 2 + 19  # SYNC + PID + 19 payload bytes = 21
    exp_byte_a = res_bad["exp_a"][fault_byte_idx]
    exp_byte_b = res_bad["exp_b"][fault_byte_idx]
    assert db["enabled"] == 1 and db["fault"] == 1 and db["pending"] == 0, f"USB fault status={db}"
    assert cnt_b == fault_byte_idx, f"Expected exact count={fault_byte_idx}, got {cnt_b}"
    if db["first_tid"] == 0:
        assert (wb1 & 0xFF) == exp_byte_a and (wb2 & 0xFF) == exp_byte_b, (
            f"USB fault operands (T0-first): got (0x{wb1:04X}, 0x{wb2:04X}), "
            f"exp (0x{exp_byte_a:02X}, 0x{exp_byte_b:02X})"
        )
    else:
        assert (wb1 & 0xFF) == exp_byte_b and (wb2 & 0xFF) == exp_byte_a, (
            f"USB fault operands (T1-first): got (0x{wb1:04X}, 0x{wb2:04X}), "
            f"exp (0x{exp_byte_b:02X}, 0x{exp_byte_a:02X})"
        )

    dut._log.info(
        f"TEST 4 PASS: Paired USB 1.1 LS (+1.5% vs -1.5%, {res_ok['wire_bits'][0]} wire bits, "
        f"Ext1 glitches rejected={res_ok['glitch_cnt']}) matched {cnt}/36 bytes "
        f"(trims {res_ok['dpll0_trim']:+d}/{res_ok['dpll1_trim']:+d}) and localized single-bit "
        f"fault at byte #{cnt_b} (first=0x{wb1:04X}, second=0x{wb2:04X})."
    )


# =============================================================================
# TEST 5: Backwards Compatibility — Disabling PAIR_CTRL Restores T0/T1 RX FIFOs
# =============================================================================
@cocotb.test()
async def test_05_pair_backwards_compat_fifo_mode(dut):
    """Verify enabling PAIR_CTRL compares T0/T1 without filling RX FIFOs, and then
    disabling PAIR_CTRL on the same run cleanly restores normal T0/T1 RX FIFO reads."""
    host = await reset_dut(dut)

    # Phase A: Pair mode enabled
    pair_words = [0x1357, 0x2468, 0xACE0, 0xBDF1]
    st, cnt, _, _ = await _run_loopback_pair(
        host, dut, pair_words, pair_words, wheel=[0, 1, 2, 3], pair_window=32, pair_enable=True
    )
    d = _decode_pair_status(st)
    assert d["enabled"] == 1 and d["fault"] == 0 and cnt == 4
    t0_ctrl_a = await host.read(D.thr_csr(0, D.T_CTRL))
    t1_ctrl_a = await host.read(D.thr_csr(1, D.T_CTRL))
    assert (t0_ctrl_a & (1 << 4)) != 0 and (t1_ctrl_a & (1 << 4)) != 0, (
        f"RX FIFOs should stay empty in pair mode: T0=0x{t0_ctrl_a:04X}, T1=0x{t1_ctrl_a:04X}"
    )

    # Phase B: Disable PAIR_CTRL (no reset) and verify normal independent T0/T1 RX FIFO capture
    t0_fifo_words = [0xA101, 0xA102, 0xA103, 0xA104]
    t1_fifo_words = [0xB201, 0xB202, 0xB203, 0xB204]
    st_b, cnt_b, _, _ = await _run_loopback_pair(
        host,
        dut,
        t0_fifo_words,
        t1_fifo_words,
        wheel=[0, 1, 2, 3],
        pair_window=0,
        pair_enable=False,
    )
    db = _decode_pair_status(st_b)
    assert db["enabled"] == 0 and db["fault"] == 0 and cnt_b == 0, f"Disabled pair status={db}, cnt={cnt_b}"

    t0_ctrl_b = await host.read(D.thr_csr(0, D.T_CTRL))
    t1_ctrl_b = await host.read(D.thr_csr(1, D.T_CTRL))
    assert (t0_ctrl_b & (1 << 4)) == 0, "T0 RX FIFO should be non-empty in normal FIFO mode"
    assert (t1_ctrl_b & (1 << 4)) == 0, "T1 RX FIFO should be non-empty in normal FIFO mode"

    got_t0 = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(4)]
    got_t1 = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(4)]
    assert got_t0 == t0_fifo_words, f"T0 RX FIFO mismatch: got {got_t0} != exp {t0_fifo_words}"
    assert got_t1 == t1_fifo_words, f"T1 RX FIFO mismatch: got {got_t1} != exp {t1_fifo_words}"

    dut._log.info("TEST 5 PASS: Disabling PAIR_CTRL cleanly restores normal T0/T1 RX FIFO operation.")
