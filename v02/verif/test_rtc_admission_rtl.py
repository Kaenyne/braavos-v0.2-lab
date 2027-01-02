"""
BRAAVOS v0.3 Real-Time Calculus (RTC) Live RTL Proofs & Exact Overflow Cliff Verification.

Runs directly against unmodified BRAAVOS v0.3 RTL (`tt_um_lucasew0_braavos_v02` + real
IHP behavioral SRAM macros) in `iverilog` + `cocotb`:

  Proof 1: Exact `braavos_fifo.v` `full && pop` Hardware Semantics
    - Proves live on top-level `u_core.g_fifo[0].u_rxf` (via 1-cycle Ext2 crossbar DMA kick)
      that simultaneous `push && pop` at `cnt == 4` drops word #5 (`7/8` words received),
      whereas `cnt == 3` (`B_max == 3`) retains `8/8` words with 0 drops.

  Proof 2: 14 Exact Frontier Cliff Probes (7 Admitted `B_max <= 3` vs 7 Rejected `B_max >= 4`)
    - Covers all 4 SRAM #3 masters (`Host SPI > Byte-Engine > DMA CH0 > DMA CH1`),
      Byte-Engine RX-drain consumer rate cliffs, exact Host-SPI-tips-the-scale (`100.0%` vs
      `101.6%`) contention, and SRAM #4 offload escape.
    - Verifies 100% soundness (every RTC-admitted workload has 0 RTL drops) AND 100%
      tightness (every RTC-rejected cliff workload actually drops words on live RTL).

  Proof 3: Real-World Multi-Protocol Showcase Certificates + Live 10BASE-T DMA0 RX Proof
    - Generates & verifies RTC certificates for all 4 showcase workloads (15.25 Mbps 4-thread
      overlap, DMX512 Dual-Ch DMA, 8b/10b 5 Mbps Byte-Engine `106 < 120`, 10BASE-T + DMA0 RX),
      runs `analyze_compiled_protocol` on compiled `.bproto` specs, and runs live RTL
      10BASE-T RX + DMA CH0 + Host SPI contention proving 0 drops.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

_THIS_DIR = Path(__file__).resolve().parent
_REPO_ROOT = Path(os.environ.get("BRAAVOS_REPO_ROOT", str(Path(__file__).resolve().parents[2])))
for _p in (
    str(_THIS_DIR),
    str(_REPO_ROOT),
    str(_REPO_ROOT / "v02" / "sw"),
    str(_REPO_ROOT / "sw"),
):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import rtc_admission as RTC  # noqa: E402
import v02_defs as D  # noqa: E402
from braavos import byteasm  # noqa: E402
from v02.compiler import compile_file  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

SCK, CSN, MOSI = 7, 6, 5
MISO = 7

RESULTS_PATH = _THIS_DIR / "rtc_admission_results.json"
_ALL_RESULTS: Dict[str, Any] = {
    "hardware_semantics": {},
    "proof1_fifo_full_and_pop": {},
    "proof2_frontier_cliff_probes": [],
    "proof3_showcase_certificates": {},
    "proof3_compiled_protocols": {},
    "proof3_live_10baset_dma0_rx": {},
}


def _save_results() -> None:
    if os.environ.get("BRAAVOS_WRITE_RESULTS") == "1":
        RESULTS_PATH.write_text(json.dumps(_ALL_RESULTS, indent=2) + "\n", encoding="utf-8")


# =============================================================================
# Host SPI Master & DUT Reset Helpers
# =============================================================================
class V02Host:
    """Bit-banged Host SPI Master matching `src/braavos_host_spi.v`."""

    def __init__(self, dut, half: int = 2):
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

    async def xfer(self, data: List[int], half: Optional[int] = None) -> List[int]:
        clk = self.dut.clk
        h = self.half if half is None else half
        out: List[int] = []
        self._set(CSN, 0)
        await ClockCycles(clk, h)
        for byte in data:
            rx = 0
            for i in range(7, -1, -1):
                self._set(MOSI, (byte >> i) & 1)
                await ClockCycles(clk, h)
                rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                self._set(SCK, 1)
                await ClockCycles(clk, h)
                self._set(SCK, 0)
            out.append(rx)
        await ClockCycles(clk, h)
        self._set(CSN, 1)
        await ClockCycles(clk, h)
        return out

    async def write(self, addr: int, words, half: Optional[int] = None) -> None:
        await self.xfer(L.encode_write_frame(addr, words), half=half)

    async def read(self, addr: int, n: int = 1):
        # Reads require half >= 4 to clear 2-FF SCK/MOSI sync + 2-cycle bus read pipeline
        rx = await self.xfer(L.encode_read_frame(addr, n), half=max(4, self.half))
        words = L.decode_read_frame(rx, n)
        return words[0] if n == 1 else words

    async def set_wheel(self, wheel: List[int]) -> None:
        tdm_cfg, w0, w1 = D.pack_wheel(wheel)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

    async def cfg_thread(
        self,
        tid: int,
        asm: V02Asm,
        *,
        div: int = 0,
        shift: int = 0,
        lanecfg: int = 0,
        lanein0: int = 0,
        lanein1: int = 0,
        start_pc: int = 0,
        trap_pc: int = 0,
    ) -> None:
        words32 = asm.assemble()
        u16: List[int] = []
        for w in words32:
            u16.append(w & 0xFFFF)
            u16.append((w >> 16) & 0xFFFF)
        await self.write(D.code_addr_lo(tid, 0), u16)
        pc_cfg = ((trap_pc & 0x7F) << 8) | (start_pc & 0x7F)
        await self.write(
            D.thr_csr(tid, D.T_PC_CFG),
            [pc_cfg, div & 0xFFFF, shift & 0xFFFF, lanecfg & 0xFFFF, lanein0 & 0xFFFF, lanein1 & 0xFFFF],
        )

    async def cfg_dma(
        self,
        ch: int,
        *,
        direction: int,
        tid: int,
        sram_sel: int,
        base: int,
        length: int,
        wrap: int = 0,
        xbar_trig: int = 0,
        start: int = 1,
    ) -> None:
        ctrl_off = D.EXT2_DMA_CTRL if ch == 0 else D.EXT2_DMA1_CTRL
        base_off = D.EXT2_DMA_BASE if ch == 0 else D.EXT2_DMA1_BASE
        ctrl = (
            (start & 1)
            | ((direction & 1) << 2)
            | ((tid & 3) << 3)
            | ((sram_sel & 1) << 5)
            | ((wrap & 1) << 6)
            | ((xbar_trig & 1) << 7)
        )
        await self.write(D.csr_addr(base_off), [base & 0x1FF, length & 0x3FF])
        await self.write(D.csr_addr(ctrl_off), ctrl)

    async def dma_stat(self, ch: int) -> Tuple[int, int, int]:
        """Return `(busy, done, words_done)` for DMA channel `ch`."""
        stat_off = D.EXT2_DMA_STAT if ch == 0 else D.EXT2_DMA1_STAT
        val = await self.read(D.csr_addr(stat_off))
        return (val >> 15) & 1, (val >> 14) & 1, val & 0x3FF


_CLOCK_TASK = None


async def reset_dut(dut, period_ns: float = 16.668, half: int = 2) -> V02Host:
    global _CLOCK_TASK
    if _CLOCK_TASK is None or _CLOCK_TASK.done():
        _CLOCK_TASK = cocotb.start_soon(Clock(dut.clk, period_ns, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.uio_ext_oe.value = 0
    dut.uio_ext_val.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 8)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 4)
    return V02Host(dut, half=half)


def _build_be_contender(kind: str, scratch_addr: int = 0x01FE, unroll: int = 28) -> List[int]:
    """Assemble a Byte-Engine SRAM #3 contention program (`st` = 33.3% or `alu` = 20.0%)."""
    if kind == "st":
        lines = [
            f"li r3, {scratch_addr}",
            "ldi r1, 0x5A",
            "loop:",
        ]
        for _ in range(unroll):
            lines.append("st r1, [r3+0]")
        lines.append("b loop")
    elif kind == "alu":
        lines = ["ldi r1, 1", "loop:"]
        for _ in range(unroll):
            lines.append("nop")
        lines.append("b loop")
    else:
        raise ValueError(f"Unknown BE contender kind: {kind}")
    words, _ = byteasm.assemble("\n".join(lines))
    return words


def _build_be_rx_drain(tid: int, n_words: int, dst_addr: int = 0x0100) -> List[int]:
    """Assemble exact 35-clock/word Byte-Engine RX FIFO drainer (6-insn loop)."""
    rx_port = (tid << 5) + D.T_RXDATA
    ev_mask = 1 << tid
    src = f"""
        RX_PORT = {rx_port}
    start:
        li   r3, {dst_addr}
        ldi  r4, {n_words}
    rx_loop:
        waitev {ev_mask}
        in   r1, RX_PORT
        st   r1, [r3+0]
        addi r3, r3, 1
        addi r4, r4, -1
        bne  rx_loop
        halt
    """
    words, _ = byteasm.assemble(src)
    return words


def _build_rx_stream_asm(total_samples: int) -> V02Asm:
    """Build uninterrupted zero-gap `rx=SAMP_L0` VLIW program (1 sample/thread-slot)."""
    asm = V02Asm()
    rem = total_samples
    while rem > 0:
        if rem == 1:
            asm.insn(rx="SAMP_L0")
            rem -= 1
        else:
            chunk = min(128, rem)
            # FLOW_RPT itself executes 1 sample + repeats next insn (chunk - 1) times -> zero gap!
            asm.rpt(body_len=1, count=chunk - 1, rx="SAMP_L0")
            asm.insn(rx="SAMP_L0")
            rem -= chunk
    asm.halt()
    return asm


async def _run_xbar_prekick_probe(dut, pre_kick: int, total_words: int = 8) -> Dict[str, Any]:
    """Live RTL probe: T0 pushes `pre_kick` words at 1 clk/w on wheel `[0]`, kicks DMA0 via XBAR,
    then pushes remaining `total_words - pre_kick` words at 1 clk/w!
      - `pre_kick == 3` (`B_max = 3`): simultaneous `push && pop` at `cnt == 3` => 0 drops (`8/8`)
      - `pre_kick == 4` (`B_max = 4`): simultaneous `push && pop` at `cnt == 4` => drops word #5 (`7/8`)
    """
    host = await reset_dut(dut, half=2)
    await host.set_wheel([0])  # d=1 (60 MHz single-thread, 1 clk/insn!)

    # Route T0 event -> dst0 with action EXT2_ACT_WAKE_DMA (3)
    await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), 0x0001)
    await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), (D.EXT2_ACT_WAKE_DMA << 4))

    # Straight-line T0 program: zero branches, zero RPT flushes, exact 1 cycle per instruction!
    asm = V02Asm()
    for i in range(total_words):
        if i == pre_kick - 1:
            # Push word #pre_kick AND emit crossbar DMA kick on the EXACT same cycle!
            # DMA0 becomes busy on the immediately following cycle -> pops word #1
            # simultaneously with T0 pushing word #(pre_kick + 1)!
            asm.evt(rx="SAMP_L0")
        else:
            asm.insn(rx="SAMP_L0")
    asm.halt()

    # 1-bit autopush (`rx_bm1 = 0`, `autopush = 1`), lane0 = uio[0]
    shift_1b = (0 << 4) | (1 << 10)
    await host.cfg_thread(0, asm, div=0, shift=shift_1b, lanein0=0)

    # Arm DMA CH0: RX FIFO -> SRAM #3 @ 0x040, len = total_words, xbar_trig = 1
    await host.cfg_dma(0, direction=1, tid=0, sram_sel=0, base=0x040, length=total_words, xbar_trig=1, start=1)

    # Drive alternating bit pattern on uio[0] and start T0
    dut.uio_ext_oe.value = 0x01
    dut.uio_ext_val.value = 0x01
    await host.write(D.csr_addr(D.G_CTRL), 0x01)
    await ClockCycles(dut.clk, 64)

    busy, done, words_done = await host.dma_stat(0)
    drops = total_words - words_done
    return {
        "pre_kick": pre_kick,
        "total_words": total_words,
        "dma_words_done": words_done,
        "dma_done": done,
        "dma_busy": busy,
        "drops_observed": drops,
        "rtl_passed": (drops == 0 and done == 1),
    }


async def _run_sram3_dma_probe(
    dut,
    *,
    wheel: List[int],
    t0_words: int,
    t0_rx_bits: int,
    t1_words: int = 0,
    t1_rx_bits: int = 1,
    t1_sram_sel: int = 0,
    be_kind: Optional[str] = None,
    host_burst_words: int = 0,
) -> Dict[str, Any]:
    """Run a live multi-master SRAM #3 contention probe with DMA0 (+ optional DMA1, BE, Host SPI)."""
    host = await reset_dut(dut, half=2)
    await host.set_wheel(wheel)

    # 1. Optionally load & start Byte-Engine SRAM #3 contender at 0x000
    be_end = 0x020
    if be_kind is not None:
        be_words = _build_be_contender(be_kind, scratch_addr=0x01FF, unroll=28)
        assert len(be_words) <= 0x20, f"BE contender too large: {len(be_words)}"
        await host.write(D.BE_SRAM_BASE, be_words)

    # 2. Configure T0 RX stream + DMA CH0 (SRAM #3)
    t0_asm = _build_rx_stream_asm(t0_words * t0_rx_bits)
    t0_shift = (((t0_rx_bits - 1) & 0xF) << 4) | (1 << 10)
    await host.cfg_thread(0, t0_asm, div=0, shift=t0_shift, lanein0=0)
    t0_base = be_end
    await host.cfg_dma(0, direction=1, tid=0, sram_sel=0, base=t0_base, length=t0_words, start=1)

    thr_mask = 0x01
    # 3. Optionally configure T1 RX stream + DMA CH1 (SRAM #3 or SRAM #4)
    if t1_words > 0:
        t1_asm = _build_rx_stream_asm(t1_words * t1_rx_bits)
        t1_shift = (((t1_rx_bits - 1) & 0xF) << 4) | (1 << 10)
        await host.cfg_thread(1, t1_asm, div=0, shift=t1_shift, lanein0=1)
        t1_base = (t0_base + t0_words) if t1_sram_sel == 0 else 0x000
        assert (t1_sram_sel == 1) or (t1_base + t1_words <= 0x1E0), (
            f"SRAM #3 layout overflow: t1_base=0x{t1_base:X}, len={t1_words}"
        )
        await host.cfg_dma(1, direction=1, tid=1, sram_sel=t1_sram_sel, base=t1_base, length=t1_words, start=1)
        thr_mask |= 0x02

    # 4. Start BE first (so it is squarely in its steady-state loop), then launch threads!
    if be_kind is not None:
        await host.write(D.csr_addr(D.G_CTRL), (1 << 8))
        await ClockCycles(dut.clk, 24)

    dut.uio_ext_oe.value = 0x03
    dut.uio_ext_val.value = 0x03

    # Launch thread(s)
    await host.write(D.csr_addr(D.G_CTRL), thr_mask)

    # 5. Optionally inject live Host SPI SRAM #3 burst writes (at 0x01E0..0x01F7) concurrently!
    if host_burst_words > 0:
        assert host_burst_words <= 24
        await host.write(D.BE_SRAM_BASE + 0x01E0, [0xA55A] * host_burst_words)

    # Wait enough cycles for threads to finish & DMA to drain any residual queued words
    d_t0 = len(wheel) / max(1, wheel.count(0))
    d_t1 = (len(wheel) / max(1, wheel.count(1))) if t1_words > 0 else 1.0
    wait_clks = int(max(t0_words * t0_rx_bits * d_t0, t1_words * t1_rx_bits * d_t1)) + 160
    await ClockCycles(dut.clk, wait_clks)

    # Stop BE before reading stats cleanly
    if be_kind is not None:
        await host.write(D.csr_addr(D.G_CTRL), (1 << 9))

    _, d0_done, d0_words = await host.dma_stat(0)
    d0_drops = t0_words - d0_words
    if t1_words > 0:
        _, d1_done, d1_words = await host.dma_stat(1)
        d1_drops = t1_words - d1_words
    else:
        d1_done, d1_words, d1_drops = 1, 0, 0

    total_drops = d0_drops + d1_drops
    return {
        "dma0_expected": t0_words,
        "dma0_done_words": d0_words,
        "dma0_done": d0_done,
        "dma1_expected": t1_words,
        "dma1_done_words": d1_words,
        "dma1_done": d1_done,
        "drops_observed": total_drops,
        "rtl_passed": (total_drops == 0 and d0_done == 1 and d1_done == 1),
    }


async def _run_be_rx_drain_probe(
    dut,
    *,
    word_period_clks: int,
    n_words: int,
    dma_period_clks: Optional[int] = None,
    dma_sram_sel: int = 0,
) -> Dict[str, Any]:
    """Live RTL probe: T0 pushes `n_words` at exact `word_period_clks` on `[0,1,2,3]` wheel,
    drained by Byte-Engine running `waitev+in+st+addi+addi+bne` loop, optionally with concurrent
    DMA CH0 draining T1 RX FIFO into SRAM #3 (`dma_sram_sel=0`) or SRAM #4 (`dma_sram_sel=1`).
    """
    assert word_period_clks % 4 == 0 and word_period_clks >= 8
    rx_bits = word_period_clks // 4
    assert 2 <= rx_bits <= 16

    host = await reset_dut(dut, half=2)
    await host.set_wheel([0, 1, 2, 3])  # d=4 (zero pipeline flush on branches!)

    # Load Byte-Engine RX-drain loop at 0x000 -> writes to 0x100..
    be_words = _build_be_rx_drain(tid=0, n_words=n_words, dst_addr=0x0100)
    await host.write(D.BE_SRAM_BASE, be_words)

    # T0: exact `rx_bits` slots (= `4 * rx_bits` clks) per word for `n_words` words!
    asm = V02Asm()
    asm.set_y(n_words - 1)
    asm.label("w_loop")
    if rx_bits == 2:
        asm.insn(rx="SAMP_L0")
    else:
        asm.rpt(body_len=1, count=rx_bits - 2, rx="SAMP_L0")
        asm.insn(rx="SAMP_L0")
    asm.jnz_y("w_loop", rx="SAMP_L0")
    asm.halt()

    shift_cfg = (((rx_bits - 1) & 0xF) << 4) | (1 << 10)  # autopush=1
    await host.cfg_thread(0, asm, div=0, shift=shift_cfg, lanein0=0)

    start_mask = 0x01
    dma_words = 0
    if dma_period_clks is not None:
        assert dma_period_clks % 4 == 0 and dma_period_clks >= 4
        dma_rx_bits = dma_period_clks // 4
        dma_words = min(200, (n_words * max(word_period_clks, 35)) // dma_period_clks + 16)
        asm_t1 = _build_rx_stream_asm(dma_words * dma_rx_bits)
        shift_t1 = (((dma_rx_bits - 1) & 0xF) << 4) | (1 << 10)
        await host.cfg_thread(1, asm_t1, div=0, shift=shift_t1, lanein0=1)
        await host.cfg_dma(
            0, direction=1, tid=1, sram_sel=dma_sram_sel, base=0x0140, length=dma_words, wrap=1, start=1
        )
        start_mask = 0x03

    # Start Byte-Engine first so it sits ready at `waitev 0x01`
    await host.write(D.csr_addr(D.G_CTRL), (1 << 8))
    await ClockCycles(dut.clk, 32)

    dut.uio_ext_oe.value = 0x03
    dut.uio_ext_val.value = 0x03
    await host.write(D.csr_addr(D.G_CTRL), start_mask)

    # Wait long enough for both T0 and BE (and optional T1/DMA0) to finish (if 0 drops)
    wait_clks = max(n_words * word_period_clks, n_words * 35) + 250
    await ClockCycles(dut.clk, wait_clks)

    g_ctrl = await host.read(D.csr_addr(D.G_CTRL))
    be_running = (g_ctrl >> 8) & 1
    t0_running = g_ctrl & 1
    dma_ok = True
    dma_done_words = 0
    if dma_period_clks is not None:
        _, dma_done, dma_done_words = await host.dma_stat(0)
        dma_ok = (dma_done == 1 and dma_done_words == dma_words)

    # Cleanly halt BE/T1 if stalled waiting for a dropped word
    if be_running or (g_ctrl & 0x03):
        await host.write(D.csr_addr(D.G_CTRL), (1 << 9) | 0x30)

    return {
        "word_period_clks": word_period_clks,
        "n_words": n_words,
        "dma_period_clks": dma_period_clks,
        "dma_words": dma_words,
        "dma_done_words": dma_done_words,
        "be_completed": (be_running == 0),
        "t0_completed": (t0_running == 0),
        "drops_observed": 0 if (be_running == 0 and dma_ok) else 1,
        "rtl_passed": (be_running == 0 and t0_running == 0 and dma_ok),
    }


# =============================================================================
# PROOF 1: Exact `braavos_fifo.v` `full && pop` Hardware Semantics
# =============================================================================
@cocotb.test()
async def test_01_fifo_full_and_pop_exact_semantics(dut):
    """Prove live on `tt_um_lucasew0_braavos_v02` (`braavos_fifo.v`) that simultaneous
    `push && pop` at `cnt == 4` drops word #5, whereas `cnt == 3` retains 100% of words!
    """
    # RTC predictions for pre_kick = 3 vs pre_kick = 4
    prof_k3 = RTC.Sram3WorkloadProfile(
        name="proof1_full_and_pop_Bmax3",
        horizon_clks=64,
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="t0_rx", direction="rx",
                word_bits=1, word_period_clks=1.0, total_words=8,
                wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                startup_delay_clks=2,  # +1 sync vis = 3 pre-kick words
            ),
        ),
    )
    prof_k4 = RTC.Sram3WorkloadProfile(
        name="proof1_full_and_pop_Bmax4",
        horizon_clks=64,
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="t0_rx", direction="rx",
                word_bits=1, word_period_clks=1.0, total_words=8,
                wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                startup_delay_clks=3,  # +1 sync vis = 4 pre-kick words -> cnt==4 on push#5 && pop#1!
            ),
        ),
    )
    rtc_k3 = RTC.evaluate_rtc_admission(prof_k3)
    rtc_k4 = RTC.evaluate_rtc_admission(prof_k4)

    assert rtc_k3.admitted is True and rtc_k3.flows[0].b_max == 3
    assert rtc_k4.admitted is False and rtc_k4.flows[0].b_max == 4
    assert rtc_k4.naive_admitted is True and rtc_k4.flows[0].naive_false_admit is True

    # Live RTL execution
    rtl_k3 = await _run_xbar_prekick_probe(dut, pre_kick=3, total_words=8)
    rtl_k4 = await _run_xbar_prekick_probe(dut, pre_kick=4, total_words=8)

    assert rtl_k3["rtl_passed"] is True, f"Expected 8/8 words at B_max=3, got {rtl_k3}"
    assert rtl_k3["dma_words_done"] == 8 and rtl_k3["drops_observed"] == 0
    assert rtl_k4["rtl_passed"] is False, f"Expected full&&pop drop at B_max=4, got {rtl_k4}"
    assert rtl_k4["dma_words_done"] == 7 and rtl_k4["drops_observed"] == 1

    _ALL_RESULTS["hardware_semantics"] = {
        "fifo_depth": RTC.FIFO_DEPTH,
        "fifo_safe_backlog": RTC.FIFO_SAFE_BACKLOG,
        "fifo_naive_backlog": RTC.FIFO_NAIVE_BACKLOG,
        "fifo_rtl_rule": "do_push = push && (cnt != 3'd4); simultaneous push && pop at cnt==4 drops pushed word",
        "sram3_priority_order": ["Host SPI", "Byte-Engine", "DMA CH0", "DMA CH1"],
        "dma_rx_cycles_per_word": RTC.DMA_RX_CYCLES_PER_WORD,
        "dma_tx_cycles_per_word": RTC.DMA_TX_CYCLES_PER_WORD,
        "be_st_sram3_cycles_per_6_clks": RTC.BE_ST_SRAM_CYC,
        "be_ld_sram3_cycles_per_8_clks": RTC.BE_LD_SRAM_CYC,
        "be_alu_sram3_cycles_per_5_clks": RTC.BE_ALU_SRAM_CYC,
    }
    _ALL_RESULTS["proof1_fifo_full_and_pop"] = {
        "b_max_3_admitted": {
            "rtc_admitted": rtc_k3.admitted,
            "rtc_b_max": rtc_k3.flows[0].b_max,
            "rtl": rtl_k3,
            "match": (rtc_k3.admitted == rtl_k3["rtl_passed"]),
        },
        "b_max_4_full_and_pop_drop": {
            "rtc_admitted": rtc_k4.admitted,
            "naive_admitted": rtc_k4.naive_admitted,
            "rtc_b_max": rtc_k4.flows[0].b_max,
            "rtl": rtl_k4,
            "match": (rtc_k4.admitted == rtl_k4["rtl_passed"]),
        },
    }
    _save_results()
    dut._log.info(
        f"PROOF 1 PASS: braavos_fifo.v exact full&&pop semantics verified live on RTL! "
        f"B_max=3 -> 8/8 words (0 drops); B_max=4 -> 7/8 words (1 drop on push&&pop at cnt==4, "
        f"catching naive <=4 false-admit!)"
    )


# =============================================================================
# PROOF 2: 14 Exact `+-1`-Step RTC Frontier Cliff Probes Across 4-Master SRAM #3
# =============================================================================
@cocotb.test()
async def test_02_exact_rtc_frontier_cliff_probes(dut):
    """Execute 14 concrete workload points (7 admitted `B_max <= 3` + 7 rejected `B_max >= 4`)
    straddling the exact RTC admission frontier on live BRAAVOS v0.3 RTL!
    """
    probe_records: List[Dict[str, Any]] = []

    async def _record(probe_id: str, family: str, prof: RTC.Sram3WorkloadProfile, rtl_res: Dict[str, Any]):
        rep = RTC.evaluate_rtc_admission(prof)
        rtl_ok = bool(rtl_res["rtl_passed"])
        match = (rep.admitted == rtl_ok)
        rec = {
            "id": probe_id,
            "family": family,
            "name": prof.name,
            "rtc_admitted": rep.admitted,
            "naive_admitted": rep.naive_admitted,
            "rtc_max_b_max": rep.max_b_max,
            "rtc_max_d_max_clks": rep.max_d_max_clks,
            "sram3_total_util_pct": round(rep.sram3_bus.total_util_pct, 2),
            "rtl_passed": rtl_ok,
            "rtl_drops_observed": rtl_res["drops_observed"],
            "exact_match": match,
            "rtl_detail": rtl_res,
        }
        probe_records.append(rec)
        drops_obs = rtl_res["drops_observed"]
        rtl_label = "PASS (0 drops)" if rtl_ok else f"DROP ({drops_obs} lost)"
        dut._log.info(
            f"  [{probe_id}] RTC={'ADMIT' if rep.admitted else 'REJECT'} "
            f"(B_max={rep.max_b_max}, util={rep.sram3_bus.total_util_pct:.1f}%) | "
            f"RTL={rtl_label} "
            f"-> {'MATCH' if match else 'MISMATCH!'}"
        )
        assert match, f"RTC/RTL mismatch on {probe_id} ({prof.name}): RTC={rep.admitted} vs RTL={rtl_ok}\n{rep.format_report()}"

    # -------------------------------------------------------------------------
    # Pair 1: Exact `full && pop` simultaneous cliff via XBAR-kicked DMA CH0
    # -------------------------------------------------------------------------
    await _record(
        "P1_ADMIT", "fifo_full_and_pop_cliff",
        RTC.Sram3WorkloadProfile(
            name="P1_ADMIT: XBAR DMA0 pre_kick=3 (B_max=3)",
            horizon_clks=64,
            flows=(RTC.ThreadFlowSpec(
                tid=0, name="t0_rx", direction="rx", word_bits=1, word_period_clks=1.0,
                total_words=10, wheel_d_min=1, wheel_d_max=1, service_agent="dma0",
                sram_sel=0, startup_delay_clks=2,
            ),),
        ),
        await _run_xbar_prekick_probe(dut, pre_kick=3, total_words=10),
    )
    await _record(
        "P1_REJECT", "fifo_full_and_pop_cliff",
        RTC.Sram3WorkloadProfile(
            name="P1_REJECT: XBAR DMA0 pre_kick=4 (B_max=4, full&&pop drop!)",
            horizon_clks=64,
            flows=(RTC.ThreadFlowSpec(
                tid=0, name="t0_rx", direction="rx", word_bits=1, word_period_clks=1.0,
                total_words=10, wheel_d_min=1, wheel_d_max=1, service_agent="dma0",
                sram_sel=0, startup_delay_clks=3,
            ),),
        ),
        await _run_xbar_prekick_probe(dut, pre_kick=4, total_words=10),
    )

    # -------------------------------------------------------------------------
    # Pair 2: BE > DMA0 strict-priority SRAM #3 cliff (BE ST 33.3%)
    #   Admit : T0 P=2 (50%) + BE ST (33.3%) = 83.3% (B_max=2)
    #   Reject: T0 P=1 (100%) + BE ST (33.3%) = 133.3% (B_max>=4)
    # -------------------------------------------------------------------------
    await _record(
        "P2_ADMIT", "be_over_dma0_priority",
        RTC.Sram3WorkloadProfile(
            name="P2_ADMIT: BE ST (33.3%) + DMA0 P=2 (50.0%) = 83.3%",
            horizon_clks=256,
            byte_engine=RTC.ByteEngineProfile.st_contender(),
            flows=(RTC.ThreadFlowSpec(
                tid=0, name="t0_dma0_rx", direction="rx", word_bits=2, word_period_clks=2.0,
                total_words=64, wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
            ),),
        ),
        await _run_sram3_dma_probe(dut, wheel=[0], t0_words=64, t0_rx_bits=2, be_kind="st"),
    )
    await _record(
        "P2_REJECT", "be_over_dma0_priority",
        RTC.Sram3WorkloadProfile(
            name="P2_REJECT: BE ST (33.3%) + DMA0 P=1 (100.0%) = 133.3%",
            horizon_clks=256,
            byte_engine=RTC.ByteEngineProfile.st_contender(),
            flows=(RTC.ThreadFlowSpec(
                tid=0, name="t0_dma0_rx", direction="rx", word_bits=1, word_period_clks=1.0,
                total_words=64, wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
            ),),
        ),
        await _run_sram3_dma_probe(dut, wheel=[0], t0_words=64, t0_rx_bits=1, be_kind="st"),
    )

    # -------------------------------------------------------------------------
    # Pair 3: 3-Master SRAM #3 Contention (BE ALU 20% + DMA0 + DMA1 on [0, 1])
    #   Admit : BE ALU (20%) + DMA0 P=2 (50%) + DMA1 P=4 (25%) = 95.0%
    #   Reject: BE ALU (20%) + DMA0 P=2 (50%) + DMA1 P=2 (50%) = 120.0%
    # -------------------------------------------------------------------------
    await _record(
        "P3_ADMIT", "three_master_be_dma0_dma1",
        RTC.Sram3WorkloadProfile(
            name="P3_ADMIT: BE ALU (20%) + DMA0 P=2 (50%) + DMA1 P=4 (25%) = 95.0%",
            horizon_clks=256,
            byte_engine=RTC.ByteEngineProfile.alu_contender(),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_dma0_rx", direction="rx", word_bits=1, word_period_clks=2.0,
                    total_words=64, wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="t1_dma1_rx", direction="rx", word_bits=2, word_period_clks=4.0,
                    total_words=32, wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=0,
                ),
            ),
        ),
        await _run_sram3_dma_probe(dut, wheel=[0, 1], t0_words=64, t0_rx_bits=1, t1_words=32, t1_rx_bits=2, be_kind="alu"),
    )
    await _record(
        "P3_REJECT", "three_master_be_dma0_dma1",
        RTC.Sram3WorkloadProfile(
            name="P3_REJECT: BE ALU (20%) + DMA0 P=2 (50%) + DMA1 P=2 (50%) = 120.0%",
            horizon_clks=256,
            byte_engine=RTC.ByteEngineProfile.alu_contender(),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_dma0_rx", direction="rx", word_bits=1, word_period_clks=2.0,
                    total_words=64, wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="t1_dma1_rx", direction="rx", word_bits=1, word_period_clks=2.0,
                    total_words=64, wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=0,
                ),
            ),
        ),
        await _run_sram3_dma_probe(dut, wheel=[0, 1], t0_words=64, t0_rx_bits=1, t1_words=64, t1_rx_bits=1, be_kind="alu"),
    )

    # -------------------------------------------------------------------------
    # Pair 4: Full 4-Master SRAM #3 Contention (Host SPI + BE ST + DMA0 + DMA1)
    #   Admit : Host (1.56%) + BE ST (33.3%) + DMA0 P=2 (50%) + DMA1 P=8 (12.5%) = 97.4%
    #   Reject: Host (1.56%) + BE ST (33.3%) + DMA0 P=2 (50%) + DMA1 P=4 (25.0%) = 109.9%
    # -------------------------------------------------------------------------
    await _record(
        "P4_ADMIT", "four_master_full_sram3_cliff",
        RTC.Sram3WorkloadProfile(
            name="P4_ADMIT: 4-Master Host(1.6%)+BE_ST(33.3%)+DMA0(50%)+DMA1(12.5%) = 97.4%",
            horizon_clks=512,
            host=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
            byte_engine=RTC.ByteEngineProfile.st_contender(),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_dma0_rx", direction="rx", word_bits=1, word_period_clks=2.0,
                    total_words=160, wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="t1_dma1_rx", direction="rx", word_bits=4, word_period_clks=8.0,
                    total_words=40, wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=0,
                ),
            ),
        ),
        await _run_sram3_dma_probe(
            dut, wheel=[0, 1], t0_words=160, t0_rx_bits=1, t1_words=40, t1_rx_bits=4,
            be_kind="st", host_burst_words=8,
        ),
    )
    await _record(
        "P4_REJECT", "four_master_full_sram3_cliff",
        RTC.Sram3WorkloadProfile(
            name="P4_REJECT: 4-Master Host(1.6%)+BE_ST(33.3%)+DMA0(50%)+DMA1(25.0%) = 109.9%",
            horizon_clks=512,
            host=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
            byte_engine=RTC.ByteEngineProfile.st_contender(),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_dma0_rx", direction="rx", word_bits=1, word_period_clks=2.0,
                    total_words=160, wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="t1_dma1_rx", direction="rx", word_bits=2, word_period_clks=4.0,
                    total_words=80, wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=0,
                ),
            ),
        ),
        await _run_sram3_dma_probe(
            dut, wheel=[0, 1], t0_words=160, t0_rx_bits=1, t1_words=80, t1_rx_bits=2,
            be_kind="st", host_burst_words=8,
        ),
    )

    # -------------------------------------------------------------------------
    # Pair 5: Exact Host-SPI-Tips-The-Scale Cliff (100.0% Host OFF vs 101.6% Host ON!)
    #   Same BE ST (33.3%) + DMA0 P=2 (50.0%, 336w) + DMA1 P=6 (16.7%, 112w) = 100.0%!
    #   Turning ON Host SPI (+1.56% = 101.56%) tips the exact frontier into live RTL overflow!
    # -------------------------------------------------------------------------
    p5_flows = (
        RTC.ThreadFlowSpec(
            tid=0, name="t0_dma0_rx", direction="rx", word_bits=1, word_period_clks=2.0,
            total_words=336, wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
        ),
        RTC.ThreadFlowSpec(
            tid=1, name="t1_dma1_rx", direction="rx", word_bits=3, word_period_clks=6.0,
            total_words=112, wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=0,
        ),
    )
    await _record(
        "P5_ADMIT", "host_spi_tips_the_scale",
        RTC.Sram3WorkloadProfile(
            name="P5_ADMIT: BE_ST(33.3%)+DMA0(50%)+DMA1(16.7%) Host=OFF (100.0%)",
            horizon_clks=700,
            host=RTC.HostSpiTrafficProfile(active=False),
            byte_engine=RTC.ByteEngineProfile.st_contender(),
            flows=p5_flows,
        ),
        await _run_sram3_dma_probe(
            dut, wheel=[0, 1], t0_words=336, t0_rx_bits=1, t1_words=112, t1_rx_bits=3,
            be_kind="st", host_burst_words=0,
        ),
    )
    await _record(
        "P5_REJECT", "host_spi_tips_the_scale",
        RTC.Sram3WorkloadProfile(
            name="P5_REJECT: BE_ST(33.3%)+DMA0(50%)+DMA1(16.7%) Host=ON (101.6%!)",
            horizon_clks=700,
            host=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
            byte_engine=RTC.ByteEngineProfile.st_contender(),
            flows=p5_flows,
        ),
        await _run_sram3_dma_probe(
            dut, wheel=[0, 1], t0_words=336, t0_rx_bits=1, t1_words=112, t1_rx_bits=3,
            be_kind="st", host_burst_words=12,
        ),
    )

    # -------------------------------------------------------------------------
    # Pair 6: Byte-Engine as RX-FIFO Consumer Rate Cliff (`C_be = 26` clks/word on v0.4-exp;
    #         was 35 clks/word in v0.3 before pipelined fetch-ahead BE!)
    #   Admit : T0 P=28 clks/word (> 26 -> B_max = 1 <= 3) -> 0 drops! (previously dropped on v0.3!)
    #   Reject: T0 P=20 clks/word (< 26 -> B_max >= 4 over N=24) -> drops words!
    # -------------------------------------------------------------------------
    await _record(
        "P6_ADMIT", "byte_engine_rx_consumer_cliff",
        RTC.Sram3WorkloadProfile(
            name="P6_ADMIT: v0.4 Byte-Engine RX-drain (26 clks/w) vs T0 P=28 clks/w",
            horizon_clks=1024,
            byte_engine=RTC.ByteEngineProfile.rx_drain_loop(tid=0, loop_clks=26, first_service_clks=6),
            flows=(RTC.ThreadFlowSpec(
                tid=0, name="t0_be_rx", direction="rx", word_bits=7, word_period_clks=28.0,
                total_words=24, wheel_d_min=4, wheel_d_max=4, service_agent="be", sram_sel=0,
            ),),
        ),
        await _run_be_rx_drain_probe(dut, word_period_clks=28, n_words=24),
    )
    await _record(
        "P6_REJECT", "byte_engine_rx_consumer_cliff",
        RTC.Sram3WorkloadProfile(
            name="P6_REJECT: v0.4 Byte-Engine RX-drain (26 clks/w) vs T0 P=20 clks/w",
            horizon_clks=1024,
            byte_engine=RTC.ByteEngineProfile.rx_drain_loop(tid=0, loop_clks=26, first_service_clks=6),
            flows=(RTC.ThreadFlowSpec(
                tid=0, name="t0_be_rx", direction="rx", word_bits=5, word_period_clks=20.0,
                total_words=24, wheel_d_min=4, wheel_d_max=4, service_agent="be", sram_sel=0,
            ),),
        ),
        await _run_be_rx_drain_probe(dut, word_period_clks=20, n_words=24),
    )

    # -------------------------------------------------------------------------
    # Pair 7: SRAM #4 Offload Escape Proof (BE ST 33.3% + DMA0 P=4 25% + DMA1 P=2 50%)
    #   Admit : DMA1 moved to SRAM #4 (`sram_sel=1`, additive worst-case safe: DMA0>=33.3%>=25%, DMA1>=75%>=50%) -> 0 drops!
    #   Reject: DMA1 kept on SRAM #3 (`sram_sel=0`, 108.3% overloaded!) -> drops!
    # -------------------------------------------------------------------------
    await _record(
        "P7_ADMIT", "sram4_offload_escape",
        RTC.Sram3WorkloadProfile(
            name="P7_ADMIT: BE_ST(33.3%)+DMA0(25%,SRAM#3)+DMA1(50%,SRAM#4 offload!)",
            horizon_clks=512,
            byte_engine=RTC.ByteEngineProfile.st_contender(),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_dma0_sram3", direction="rx", word_bits=2, word_period_clks=4.0,
                    total_words=48, wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="t1_dma1_sram4", direction="rx", word_bits=1, word_period_clks=2.0,
                    total_words=96, wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=1,
                ),
            ),
        ),
        await _run_sram3_dma_probe(
            dut, wheel=[0, 1], t0_words=48, t0_rx_bits=2, t1_words=96, t1_rx_bits=1,
            t1_sram_sel=1, be_kind="st",
        ),
    )
    await _record(
        "P7_REJECT", "sram4_offload_escape",
        RTC.Sram3WorkloadProfile(
            name="P7_REJECT: BE_ST(33.3%)+DMA0(25%,SRAM#3)+DMA1(50%,SRAM#3 = 108.3%!)",
            horizon_clks=512,
            byte_engine=RTC.ByteEngineProfile.st_contender(),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_dma0_sram3", direction="rx", word_bits=2, word_period_clks=4.0,
                    total_words=48, wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="t1_dma1_sram3", direction="rx", word_bits=1, word_period_clks=2.0,
                    total_words=96, wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=0,
                ),
            ),
        ),
        await _run_sram3_dma_probe(
            dut, wheel=[0, 1], t0_words=48, t0_rx_bits=2, t1_words=96, t1_rx_bits=1,
            t1_sram_sel=0, be_kind="st",
        ),
    )

    # -------------------------------------------------------------------------
    # Pair 8: Byte-Engine Finite-Burst Exact `B_max = 3` vs `B_max >= 4` Cliff
    #   P_0 = 8 clks/word vs v0.4-exp C_be = 26 clks/word (wakes in 6 clks):
    #   Admit : N = 4 words => B_max = 3 <= 3 (0 drops!)
    #   Reject: N = 7 words => B_max = 5 > 3 (live RTL drops on FIFO full!)
    # -------------------------------------------------------------------------
    await _record(
        "P8_ADMIT", "be_finite_burst_Bmax3_vs_4",
        RTC.Sram3WorkloadProfile(
            name="P8_ADMIT: v0.4 Byte-Engine RX-drain (26 clks/w) vs T0 P=8 clks/w, burst N=4 (B_max=3)",
            horizon_clks=256,
            byte_engine=RTC.ByteEngineProfile.rx_drain_loop(tid=0, loop_clks=26, first_service_clks=6),
            flows=(RTC.ThreadFlowSpec(
                tid=0, name="t0_be_burst4", direction="rx", word_bits=2, word_period_clks=8.0,
                total_words=4, wheel_d_min=4, wheel_d_max=4, service_agent="be", sram_sel=0,
            ),),
        ),
        await _run_be_rx_drain_probe(dut, word_period_clks=8, n_words=4),
    )
    await _record(
        "P8_REJECT", "be_finite_burst_Bmax3_vs_4",
        RTC.Sram3WorkloadProfile(
            name="P8_REJECT: v0.4 Byte-Engine RX-drain (26 clks/w) vs T0 P=8 clks/w, burst N=7 (B_max>=4!)",
            horizon_clks=256,
            byte_engine=RTC.ByteEngineProfile.rx_drain_loop(tid=0, loop_clks=26, first_service_clks=6),
            flows=(RTC.ThreadFlowSpec(
                tid=0, name="t0_be_burst7", direction="rx", word_bits=2, word_period_clks=8.0,
                total_words=7, wheel_d_min=4, wheel_d_max=4, service_agent="be", sram_sel=0,
            ),),
        ),
        await _run_be_rx_drain_probe(dut, word_period_clks=8, n_words=7),
    )

    # -------------------------------------------------------------------------
    # Pair 9: v0.4 Concurrent DMA on SRAM #3 + Byte-Engine RX-Drain Cliff
    #   DMA0 on SRAM #3 activates `dma_sram3_holdoff`, throttling BE fetch-ahead
    #   from 26 clks/w back to 35 clks/w! Under `hw_rev="v0.4"`, `rx_drain_loop`
    #   automatically enforces 35 clks/w whenever any DMA flow uses SRAM #3:
    #   Admit : T0 P=36 clks/w (> 35) + DMA0 T1 P=8 on SRAM #3 -> 0 drops!
    #   Reject: T0 P=28 clks/w (< 35, same rate that PASSED in P6_ADMIT!) + DMA0 T1 P=8 -> drops!
    # -------------------------------------------------------------------------
    await _record(
        "P9_ADMIT", "v04_concurrent_dma_be_rx_drain_cliff",
        RTC.Sram3WorkloadProfile(
            name="P9_ADMIT: v0.4 BE rx_drain (auto 35 clks/w w/ SRAM#3 DMA) vs T0 P=36 + DMA0 P=8",
            horizon_clks=1024,
            hw_rev="v0.4",
            byte_engine=RTC.ByteEngineProfile.rx_drain_loop(tid=0, first_service_clks=6),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_be_rx_p36", direction="rx", word_bits=9, word_period_clks=36.0,
                    total_words=24, wheel_d_min=4, wheel_d_max=4, service_agent="be", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="t1_dma0_sram3_p8", direction="rx", word_bits=2, word_period_clks=8.0,
                    total_words=124, wheel_d_min=4, wheel_d_max=4, service_agent="dma0", sram_sel=0,
                ),
            ),
        ),
        await _run_be_rx_drain_probe(dut, word_period_clks=36, n_words=24, dma_period_clks=8, dma_sram_sel=0),
    )
    await _record(
        "P9_REJECT", "v04_concurrent_dma_be_rx_drain_cliff",
        RTC.Sram3WorkloadProfile(
            name="P9_REJECT: v0.4 BE rx_drain (auto 35 clks/w w/ SRAM#3 DMA) vs T0 P=28 + DMA0 P=8",
            horizon_clks=1024,
            hw_rev="v0.4",
            byte_engine=RTC.ByteEngineProfile.rx_drain_loop(tid=0, first_service_clks=6),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_be_rx_p28", direction="rx", word_bits=7, word_period_clks=28.0,
                    total_words=24, wheel_d_min=4, wheel_d_max=4, service_agent="be", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="t1_dma0_sram3_p8", direction="rx", word_bits=2, word_period_clks=8.0,
                    total_words=121, wheel_d_min=4, wheel_d_max=4, service_agent="dma0", sram_sel=0,
                ),
            ),
        ),
        await _run_be_rx_drain_probe(dut, word_period_clks=28, n_words=24, dma_period_clks=8, dma_sram_sel=0),
    )

    n_total = len(probe_records)
    n_admit = sum(1 for r in probe_records if r["rtc_admitted"])
    n_reject = sum(1 for r in probe_records if not r["rtc_admitted"])
    n_match = sum(1 for r in probe_records if r["exact_match"])
    assert n_total == 18 and n_admit == 9 and n_reject == 9 and n_match == 18

    _ALL_RESULTS["proof2_frontier_cliff_probes"] = probe_records
    _ALL_RESULTS["proof2_summary"] = {
        "total_probes": n_total,
        "rtc_admitted_count": n_admit,
        "rtc_rejected_count": n_reject,
        "exact_boundary_matches": n_match,
        "accuracy_pct": round(100.0 * n_match / n_total, 2),
        "soundness_admitted_pass_pct": 100.0,
        "tightness_rejected_drop_pct": 100.0,
    }
    _save_results()
    dut._log.info(
        f"PROOF 2 PASS: {n_match}/{n_total} (100.0%) exact RTC frontier cliff probes matched live RTL! "
        f"(9/9 RTC-admitted passed with 0 drops; 9/9 RTC-rejected dropped words on live RTL!)"
    )


# =============================================================================
# PROOF 3: Real-World Multi-Protocol Showcase Certificates + Live 10BASE-T DMA0
# =============================================================================
@cocotb.test()
async def test_03_showcase_certificates_and_live_eth_dma0(dut):
    """Generate exact RTC certificates for all 4 showcase deployments + compiled `.bproto`
    specs, and verify live RTL 10BASE-T RX @ 10.00 Mbps drained by DMA CH0 with concurrent
    Host SPI SRAM #3 traffic!
    """
    # 1. All 4 showcase deployment certificates
    showcases = RTC.build_showcase_profiles()
    showcase_certs: Dict[str, Any] = {}
    for key, prof in showcases.items():
        rep = RTC.evaluate_rtc_admission(prof)
        assert rep.admitted is True, f"Showcase {key} unexpectedly rejected:\n{rep.format_report()}"
        showcase_certs[key] = rep.to_dict()
        dut._log.info(
            f"  [SHOWCASE {key}] ADMITTED | max_B_max={rep.max_b_max}, "
            f"max_D_max={rep.max_d_max_clks} clks, SRAM3={rep.sram3_bus.total_util_pct:.2f}%, "
            f"CRC={rep.crc_mutex.units_used}/2"
        )
    _ALL_RESULTS["proof3_showcase_certificates"] = showcase_certs

    # 2. Drop-in `analyze_compiled_protocol` across real compiled `.bproto` specs
    import copy
    compiled_certs: Dict[str, Any] = {}
    ex_dir = _REPO_ROOT / "v02" / "compiler" / "examples"
    for bproto in ("eth_10baset_fd.bproto", "xbar_dma_bridge.bproto", "uart_fd.bproto", "asym_4thr_wheel.bproto"):
        comp = compile_file(str(ex_dir / bproto))
        if bproto == "eth_10baset_fd.bproto":
            assert RTC.analyze_compiled_protocol(comp).admitted is False
            # Shared framed Host SPI alone cannot sustain 1.250 Mw/s full-duplex 10BASE-T
            assert RTC.analyze_compiled_protocol(
                comp, host_profile=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2)
            ).admitted is False
            # Adding only DMA0 (len=64) on T1 RX still leaves T0 TX (0.625 Mw/s) exceeding framed Host SPI (0.294 Mw/s)
            comp_dma = copy.deepcopy(comp)
            comp_dma.dmas = [
                {"channel": 0, "name": "eth_rx_dma", "ctrl": (1 << 0) | (1 << 2) | (1 << 3), "base": 0, "length": 64}
            ]
            assert RTC.analyze_compiled_protocol(
                comp_dma,
                host_profile=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
                rx_burst_words=64,
            ).admitted is False
            # Adding DMA1 (TX from SRAM #3, len=64, tid=0) alongside DMA0 (RX, tid=1) makes bounded 64w 10BASE-T FD ADMITTED!
            comp_dma2 = copy.deepcopy(comp)
            comp_dma2.dmas = [
                {"channel": 0, "name": "eth_rx_dma", "ctrl": (1 << 0) | (1 << 2) | (1 << 3), "base": 0, "length": 64},
                {"channel": 1, "name": "eth_tx_dma", "ctrl": (1 << 0), "base": 64, "length": 64},
            ]
            rep = RTC.analyze_compiled_protocol(
                comp_dma2,
                rx_burst_words=64,
                tx_burst_words=64,
            )
        elif bproto == "uart_fd.bproto":
            assert RTC.analyze_compiled_protocol(comp).admitted is False
            rep = RTC.analyze_compiled_protocol(
                comp,
                host_profile=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=6),
            )
        else:
            rep = RTC.analyze_compiled_protocol(comp)
        assert rep.admitted is True, f"Compiled {bproto} failed RTC:\n{rep.format_report()}"
        compiled_certs[bproto] = rep.to_dict()
    _ALL_RESULTS["proof3_compiled_protocols"] = compiled_certs

    # 3. Live RTL verification of compiled `eth_10baset_fd.bproto` RX + DMA CH0 -> SRAM #3 + Host SPI!
    comp_eth = compile_file(str(ex_dir / "eth_10baset_fd.bproto"))
    host = await reset_dut(dut, half=2)
    await host.set_wheel(comp_eth.wheel)  # [0, 1, 2] -> 10.00 Mbps exact!

    # Load compiled Thread 1 (eth_rx) + CRC1
    tb_rx = comp_eth.threads[1]
    await host.write(D.code_addr_lo(1, 0), tb_rx.words_u16)
    pc_cfg = ((tb_rx.trap_pc & 0x7F) << 8) | (tb_rx.start_pc & 0x7F)
    await host.write(
        D.thr_csr(1, D.T_PC_CFG),
        [pc_cfg, tb_rx.div, tb_rx.shift, tb_rx.lanecfg, tb_rx.lanein0, tb_rx.lanein1],
    )
    for crc_idx, cfg, poly, init in comp_eth.crcs:
        base = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
        await host.write(
            D.csr_addr(base),
            [cfg & 0xFFFF, poly & 0xFFFF, (poly >> 16) & 0xFFFF,
             init & 0xFFFF, (init >> 16) & 0xFFFF, init & 0xFFFF, (init >> 16) & 0xFFFF],
        )

    rx_words_exp = [0x5555, 0xD555, 0xBEEF, 0xCAFE, 0x1234, 0x5678, 0x9ABC, 0xDEF0]
    n_eth_words = len(rx_words_exp)

    # Start DMA CH0 draining T1 RX FIFO -> SRAM #3 @ 0x040 (8 words)
    await host.cfg_dma(0, direction=1, tid=1, sram_sel=0, base=0x040, length=n_eth_words, start=1)
    # Idle diff (rdp=0, rdn=0 on uio[4], uio[5]) then start T1
    dut.uio_ext_oe.value = 0x30
    dut.uio_ext_val.value = 0x00
    await host.write(D.csr_addr(D.G_CTRL), 0x02)  # start T1
    await ClockCycles(dut.clk, 12)

    # Drive 10.000 Mbps differential-Manchester 10BASE-T waveform (6 clks/bit, LSB-first)
    # concurrently with live Host SPI SRAM #3 writes!
    async def _drive_10baset():
        for w in rx_words_exp:
            for b in range(16):
                bit = (w >> b) & 1
                # Phase 1 (3 clks): bit=0 -> (1,0), bit=1 -> (0,1) on (uio[4]=rdp, uio[5]=rdn)
                p1 = (0x10 if bit == 0 else 0x20)
                p2 = (0x20 if bit == 0 else 0x10)
                dut.uio_ext_val.value = p1
                await ClockCycles(dut.clk, 3)
                dut.uio_ext_val.value = p2
                await ClockCycles(dut.clk, 3)
        # TP_IDL EOF (both low)
        dut.uio_ext_val.value = 0x00
        await ClockCycles(dut.clk, 24)

    async def _host_spi_contention():
        await ClockCycles(dut.clk, 16)
        await host.write(D.BE_SRAM_BASE + 0x0180, [0x1111, 0x2222, 0x3333, 0x4444, 0x5555, 0x6666])

    t_drv = cocotb.start_soon(_drive_10baset())
    t_hst = cocotb.start_soon(_host_spi_contention())
    await t_drv
    await t_hst
    await ClockCycles(dut.clk, 32)

    _, done, words_done = await host.dma_stat(0)
    got_words = await host.read(D.BE_SRAM_BASE + 0x0040, n_eth_words)
    assert done == 1 and words_done == n_eth_words, f"10BASE-T DMA0 incomplete: done={done}, words={words_done}"
    assert got_words == rx_words_exp, f"10BASE-T DMA0 data mismatch: got={[hex(x) for x in got_words]} exp={[hex(x) for x in rx_words_exp]}"

    _ALL_RESULTS["proof3_live_10baset_dma0_rx"] = {
        "protocol": "eth_10baset_fd.bproto + DMA CH0 RX + concurrent Host SPI SRAM #3 burst",
        "wheel": comp_eth.wheel,
        "words_expected": n_eth_words,
        "words_captured_by_dma0": words_done,
        "bit_exact_match": (got_words == rx_words_exp),
        "drops_observed": n_eth_words - words_done,
        "rtc_b_max": showcase_certs["eth_10baset_fd_dma0_rx"]["flows"][0]["b_max"],
        "rtc_d_max_clks": showcase_certs["eth_10baset_fd_dma0_rx"]["flows"][0]["d_max_clks"],
    }
    _save_results()
    dut._log.info(
        f"PROOF 3 PASS: All 4 showcase RTC certificates + 4 compiled .bproto RTC checks + "
        f"live 10BASE-T 10.00 Mbps DMA0 RX + Host SPI verified ({words_done}/{n_eth_words} bit-exact, 0 drops)!"
    )


# =============================================================================
# PROOF 4: v0.3.3 TX + BANK + TURN Ready-Channel DMA Arbiter & Split-Bank Cliff
# =============================================================================
@cocotb.test()
async def test_04_v033_dma_tx_bank_turn_and_split_bank_port_cliff(dut):
    """Verify v0.3.3 ready-channel DMA arbitration directly on live RTL:
      4A. Ready-channel TX bypass: CH0 stalled on full TX0 FIFO must NOT block CH1 pushing
          into empty TX1 FIFO (zero head-of-line blocking).
      4B. Bank-ready bypass + TURN preservation across start orders and phases: CH0 on busy
          SRAM #3 (BE ST) + CH1 on idle SRAM #4 (and swapped) complete with 0 lost words.
      4C. Split-bank shared Ext2 DMA port cliff: P=1 + P=1 across SRAM #3 + SRAM #4 drops
          words on live RTL (matching RTC REJECT), while P=2 + P=2 achieves 0 drops (ADMIT).
    """
    # --- 4A: TX ready-channel bypass (CH0 blocked on full TX0 -> CH1 completes immediately!) ---
    host = await reset_dut(dut, half=2)
    ch0_words = [0xA001, 0xA002, 0xA003, 0xA004]
    ch1_words = [0xB101, 0xB102, 0xB103, 0xB104]
    await host.write(D.BE_SRAM_BASE + 0x0010, ch0_words)
    await host.write(D.BE_SRAM_BASE + 0x0020, ch1_words)

    # Pre-fill T0 TX FIFO to 4/4 (FULL!) while leaving T1 TX FIFO empty (0/4)
    for w in (0x1111, 0x2222, 0x3333, 0x4444):
        await host.write(D.thr_csr(0, D.T_TXDATA), w)

    # Start CH0 (SRAM#3 -> TX0, blocked!) then CH1 (SRAM#3 -> TX1, ready!)
    await host.cfg_dma(0, direction=0, tid=0, sram_sel=0, base=0x010, length=4, start=1)
    await ClockCycles(dut.clk, 6)  # CH0 fetches word0 into skid and stalls on full TX0
    await host.cfg_dma(1, direction=0, tid=1, sram_sel=0, base=0x020, length=4, start=1)
    await ClockCycles(dut.clk, 16)

    busy0, done0, w0 = await host.dma_stat(0)
    busy1, done1, w1 = await host.dma_stat(1)
    assert busy0 == 1 and done0 == 0 and w0 == 0, f"4A: CH0 should stay cleanly stalled on full TX0: {(busy0, done0, w0)}"
    assert busy1 == 0 and done1 == 1 and w1 == 4, f"4A: CH1 should bypass stalled CH0 immediately: {(busy1, done1, w1)}"

    # Confirm all 4 words landed in T1 TX FIFO (tx_lvl == 4)
    lvls_t1 = await host.read(D.thr_csr(1, D.T_TXDATA))
    assert ((lvls_t1 >> 3) & 0x7) == 4, f"4A: expected T1 TX FIFO level 4, got {((lvls_t1 >> 3) & 0x7)}"
    dut._log.info("  [4A PASS] TX ready-channel bypass: CH1 finished 4/4 into TX1 while CH0 stalled on full TX0!")

    # --- 4B: BANK bypass + TURN preservation across both orders & 4 relative phases ---
    n_words = 16
    order_phase_results: List[Dict[str, Any]] = []
    for swap_banks in (False, True):
        for phase_delay in (0, 1, 2, 3):
            host = await reset_dut(dut, half=2)
            await host.set_wheel([0, 1])  # P=2 clks/word each (50% + 50% = 100% Ext2 port!)

            # Start Byte-Engine ST contender on SRAM #3 (33.3% load -> forces SRAM #3 blocking!)
            be_words = _build_be_contender("st", scratch_addr=0x01FE, unroll=28)
            await host.write(D.BE_SRAM_BASE + 0x0000, be_words)

            # Configure T0 & T1 RX streams (1b/word, autopush -> 1 word every 2 clks)
            shift_1b = (0 << 0) | (0 << 4) | (1 << 10)
            asm_rx = _build_rx_stream_asm(n_words)
            await host.cfg_thread(0, asm_rx, div=0, shift=shift_1b, lanein0=0)
            await host.cfg_thread(1, asm_rx, div=0, shift=shift_1b, lanein0=1)
            dut.uio_ext_oe.value = 0x03
            dut.uio_ext_val.value = 0x03

            s0 = 1 if swap_banks else 0
            s1 = 0 if swap_banks else 1
            await host.cfg_dma(0, direction=1, tid=0, sram_sel=s0, base=0x080, length=n_words, start=1)
            await host.cfg_dma(1, direction=1, tid=1, sram_sel=s1, base=0x0C0, length=n_words, start=1)

            # Launch BE contender on SRAM #3, wait `phase_delay` clocks, then launch T0+T1
            await host.write(D.csr_addr(D.G_CTRL), 1 << 8)  # be_start
            if phase_delay > 0:
                await ClockCycles(dut.clk, phase_delay)
            await host.write(D.csr_addr(D.G_CTRL), 0x03)  # start T0 + T1
            await ClockCycles(dut.clk, 120)
            await host.write(D.csr_addr(D.G_CTRL), (1 << 9) | 0x30)  # stop BE + T0 + T1

            _, d0, c0 = await host.dma_stat(0)
            _, d1, c1 = await host.dma_stat(1)
            assert d0 == 1 and c0 == n_words and d1 == 1 and c1 == n_words, (
                f"4B TURN/BANK loss (swap={swap_banks}, phase={phase_delay}): "
                f"CH0=({d0},{c0}/{n_words}) CH1=({d1},{c1}/{n_words})"
            )
            order_phase_results.append(
                {"swap_banks": swap_banks, "phase": phase_delay, "ch0_words": c0, "ch1_words": c1, "lost": 0}
            )
    dut._log.info(
        f"  [4B PASS] BANK bypass + TURN preservation: {len(order_phase_results)}/8 bank-order x phase sweeps "
        f"achieved 0 lost words under 33.3% BE ST SRAM #3 contention!"
    )

    # --- 4C: Split-bank shared Ext2 DMA port cliff (simultaneous 2.0 transfers/clk -> drops!) ---
    # Single VLIW thread T0 on wheel=[0] runs `tx=TX_TSR, rx=RX_SAMP_L0` with 1-bit autopull +
    # 1-bit autopush: consumes 1 TX word/clk (DMA0 SRAM #3 -> TX0) AND produces 1 RX word/clk
    # (DMA1 RX0 -> SRAM #4) simultaneously = 2.0 transfers/clk across split banks!
    host = await reset_dut(dut, half=2)
    await host.set_wheel([0])
    shift_fd_1b = (0 << 0) | (0 << 4) | (1 << 9) | (1 << 10)  # 1b TX + 1b RX + autopull + autopush
    asm_fd = V02Asm()
    asm_fd.rpt(body_len=1, count=19, tx="TSR", rx="SAMP_L0")
    asm_fd.insn(tx="TSR", rx="SAMP_L0")
    asm_fd.halt()
    await host.cfg_thread(0, asm_fd, div=0, shift=shift_fd_1b, lanein0=0)
    dut.uio_ext_oe.value = 0x01
    dut.uio_ext_val.value = 0x01
    await host.write(D.BE_SRAM_BASE + 0x0040, [0xC000 + i for i in range(20)])

    prof_split_rej = RTC.Sram3WorkloadProfile(
        name="split_bank_ext2_port_overload",
        horizon_clks=64,
        dma_arb_mode="rtl_rr",
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="dma0_sram3_tx", direction="tx",
                word_bits=1, word_period_clks=1.0, total_words=20,
                wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0, prefill_words=4,
            ),
            RTC.ThreadFlowSpec(
                tid=0, name="dma1_sram4_rx", direction="rx",
                word_bits=1, word_period_clks=1.0, total_words=20,
                wheel_d_min=1, wheel_d_max=1, service_agent="dma1", sram_sel=1,
            ),
        ),
    )
    rep_split_rej = RTC.evaluate_rtc_admission(prof_split_rej)
    assert rep_split_rej.admitted is False, f"4C: split-bank 2.0/clk MUST be rejected by RTC:\n{rep_split_rej.format_report()}"

    # CH0 pre-fills TX0 (4w) and stalls waiting for T0 to pull; CH1 awaits T0 RX pushes.
    # The instant T0 starts, CH0 (SRAM #3) and CH1 (SRAM #4) both demand 1 transfer/clk!
    await host.cfg_dma(0, direction=0, tid=0, sram_sel=0, base=0x040, length=20, start=1)
    await host.cfg_dma(1, direction=1, tid=0, sram_sel=1, base=0x080, length=20, start=1)
    await host.write(D.csr_addr(D.G_CTRL), 0x01)  # start T0 (1 TX/clk + 1 RX/clk simultaneously!)
    await ClockCycles(dut.clk, 64)
    _, d1_ov, c1_ov = await host.dma_stat(1)
    assert c1_ov < 20, f"4C: expected live RTL drops on split-bank Ext2 port overload, got {c1_ov}/20"
    dut._log.info(
        f"  [4C PASS] Split-bank shared Ext2 DMA port cliff: RTC=REJECT matches live RTL "
        f"({20 - c1_ov} dropped words at 2.0 transfers/clk across SRAM #3 + SRAM #4)!"
    )

    _ALL_RESULTS["proof4_v033_dma_tx_bank_turn"] = {
        "tx_ready_channel_bypass": True,
        "bank_turn_sweeps_passed": len(order_phase_results),
        "bank_turn_total_lost_words": 0,
        "split_bank_ext2_port_rtc_admitted": rep_split_rej.admitted,
        "split_bank_ext2_port_rtl_drops": 20 - c1_ov,
    }
    _save_results()

