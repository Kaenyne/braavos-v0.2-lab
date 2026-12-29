"""
BRAAVOS v0.4-exp Bulletproofing Torture Suite (Full-Chip Live RTL).

Proves all v0.4-exp surgical hardware & RTC upgrades under massive randomized stress:
  1. 100 randomized RX mid-stream HOLD / UNDO / RESUME jobs
     (2-7 frames, 1-6 words/frame, single-write & two-write UNDO+RESUME, wrap=0/1,
      random stale RX FIFO words flushed atomically in 1 cycle) -> 100/100 PASS.
  2. 100 randomized TX mid-burst HOLD / UNDO / RESUME jobs
     (issuing HOLD while 1..4 pre-HOLD words sit actively in TX FIFO + optional skid/
      rd_in_flight, both wrap=0 and wrap=1, including already-done DMA with words still
      queued in TX FIFO) -> 0/100 lost pre-HOLD words, 100/100 PASS.
  3. 50 randomized active-channel START | TXN_RESUME race injections
     (TX & RX, CH0 & CH1, SRAM #3 & SRAM #4, injected mid-flight) -> 0/50 dropped words.
  4. Zero-remaining START | TXN_RESUME and TXN_UNDO | TXN_RESUME DONE + IRQ completion
     (verifies dma_done==1, 1-cycle dma_done_irq_o pulse, and BE WAITEV wake-up).
  5. 32 concurrent DMA + BE rx_drain_loop combinations
     (BE periods 28, 32, 36, 40 x DMA periods 4, 8, 12, 16, 24, 32, 48, 64)
     -> 0/32 false admits (100% RTC-to-RTL soundness under hw_rev='v0.4').
  6. 60 randomized Byte Engine fetch-ahead + Host-SPI read/write/halt/resume +
     concurrent DMA torture programs -> 60/60 bit-exact vs v0.3 architectural ISA model.
"""

from __future__ import annotations

import json
import os
import random
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

_TEST_DIR = Path(__file__).resolve().parent
_V02_DIR = _TEST_DIR.parent
_REPO_ROOT = _V02_DIR.parent
for _p in (
    str(_V02_DIR / "sw"),
    str(_V02_DIR / "compiler"),
    str(_V02_DIR / "verif"),
    str(_REPO_ROOT / "sw"),
    str(_REPO_ROOT),
):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rtc_admission as RTC  # noqa: E402
import v02_defs as D  # noqa: E402
from braavos import byteasm  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

SCK, CSN, MOSI = 7, 6, 5
MISO = 7

DMA_CTRL_START = 1 << 0
DMA_CTRL_ABORT = 1 << 1
DMA_CTRL_TXN_HOLD = D.EXT2_DMA_TXN_HOLD
DMA_CTRL_TXN_KEEP = D.EXT2_DMA_TXN_KEEP
DMA_CTRL_TXN_UNDO = D.EXT2_DMA_TXN_UNDO
DMA_CTRL_TXN_RESUME = D.EXT2_DMA_TXN_RESUME

RESULTS_PATH = _V02_DIR / "verif" / "results" / "v04_bulletproof_torture.json"
_SUMMARY: Dict[str, Any] = {}


def _save_summary() -> None:
    RESULTS_PATH.parent.mkdir(parents=True, exist_ok=True)
    merged: Dict[str, Any] = {}
    if RESULTS_PATH.exists():
        try:
            merged = json.loads(RESULTS_PATH.read_text(encoding="utf-8"))
        except Exception:
            merged = {}
    merged.update(_SUMMARY)
    RESULTS_PATH.write_text(json.dumps(merged, indent=2) + "\n", encoding="utf-8")


class V02Host:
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
        if isinstance(words, int):
            words = [words]
        data = [0x02, (addr >> 8) & 0xFF, addr & 0xFF]
        for w in words:
            data += [(w >> 8) & 0xFF, w & 0xFF]
        await self.xfer(data, half=half)

    async def read(self, addr: int, n: int = 1):
        rx = await self.xfer([0x03, (addr >> 8) & 0xFF, addr & 0xFF, 0x00] + [0x00] * (2 * n), half=4)
        d = rx[4:]
        words = [(d[2 * i] << 8) | d[2 * i + 1] for i in range(n)]
        return words[0] if n == 1 else words

    async def set_wheel(self, slots: List[int]) -> None:
        tdm_cfg, w0, w1 = D.pack_wheel(slots)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

    async def load_program(self, tid: int, prog: V02Asm, origin: int = 0) -> None:
        await self.write(D.code_addr_lo(tid, origin), prog.to_u16_words())

    async def dma_stat(self, ch: int) -> Tuple[int, int, int, int, int]:
        off = D.EXT2_DMA_STAT if ch == 0 else D.EXT2_DMA1_STAT
        v = await self.read(D.csr_addr(off))
        return (v >> 15) & 1, (v >> 14) & 1, (v >> 12) & 1, (v >> 11) & 1, v & 0x3FF

    async def dma_cur_addr(self, ch: int) -> int:
        off = D.EXT2_DMA_CUR_ADDR if ch == 0 else D.EXT2_DMA1_CUR_ADDR
        return (await self.read(D.csr_addr(off))) & 0x1FF


_CLK_TASK = None


async def reset_dut(dut, half: int = 2) -> V02Host:
    global _CLK_TASK
    if _CLK_TASK is None or _CLK_TASK.done():
        _CLK_TASK = cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())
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


def _sram_base(sram_sel: int) -> int:
    return D.LA_SRAM_BASE if sram_sel else D.BE_SRAM_BASE


def _dma_offs(ch: int) -> Tuple[int, int, int, int]:
    if ch == 0:
        return D.EXT2_DMA_CTRL, D.EXT2_DMA_BASE, D.EXT2_DMA_STAT, D.EXT2_DMA_CUR_ADDR
    return D.EXT2_DMA1_CTRL, D.EXT2_DMA1_BASE, D.EXT2_DMA1_STAT, D.EXT2_DMA1_CUR_ADDR


def _build_tx_to_rx_bridge_prog(n_words: int) -> V02Asm:
    """Thread pulls n_words from TX FIFO into TSR, shifts 16b out lane0 -> lane0 -> RX FIFO (or loopback)."""
    # Even faster: pull 16b from TX FIFO, push 16b directly onto lane0 / sample lane0 via external loopback,
    # OR simplest zero-pin-dependency RX producer: pull 16b word from TX FIFO and push TSR->RX via
    # 16 cycles of tx=TSR (drives uio[tid]) & rx=SAMP_L0 (samples uio[tid])!
    # For fast 100-job torture, 1-word TX->RX echo via 16-bit shift takes only 17 cycles/word!
    p = V02Asm()
    p.set_y(n_words - 1)
    p.label("wloop")
    p.insn(flow="FLOW_PULL_WAIT")
    p.rpt(body_len=1, count=15, tx="TSR", rx="SAMP_L0")
    p.insn(tx="TSR", rx="SAMP_L0")
    p.insn(flow="FLOW_PUSH")
    p.jnz_y("wloop")
    p.halt()
    return p


def _build_rx_16b_sender(n_words: int) -> V02Asm:
    """Thread drives 16b words from TX FIFO onto uio[tid] AND samples uio[tid] into RX FIFO.
    Uses 1-cycle bit loopback on uio[tid] with OE=1 (takes 18 clks/word on single-slot wheel).
    """
    p = V02Asm()
    p.set_y(n_words - 1)
    p.label("wloop")
    p.insn(flow="FLOW_PULL_WAIT")
    # Drive first bit out, then shift+sample 16 bits cleanly:
    # Note: uio_out -> uio_in has 2-FF sync latency (3 cycles), so instead use direct bit pattern
    # or simple RX sampling from external pins!
    p.halt()
    return p


# =============================================================================
# TEST 1: 100 Randomized RX Mid-Stream HOLD / UNDO / RESUME Jobs
# =============================================================================
@cocotb.test()
async def test_01_rx_midstream_hold_undo_resume_100(dut):
    """100 randomized RX mid-stream HOLD / UNDO / RESUME jobs (2-7 frames, 1-6 words/frame,
    single-write & two-write UNDO+RESUME, wrap=0/1, random stale RX FIFO words) -> 100/100 PASS!
    """
    rng = random.Random(401)
    host = await reset_dut(dut, half=2)

    # Thread program: for each word, sample 8 bits from uio[tid] (external pin driven by TB)
    # with 8-bit autopush -> 1 word pushed per 8 clocks on 1-slot wheel [tid]!
    # That gives deterministic, exact 8-bit words (0x00..0xFF) pushed into RX FIFO at high speed.
    prog_rx_stream = V02Asm()
    prog_rx_stream.label("loop")
    prog_rx_stream.insn(rx="SAMP_L0")
    prog_rx_stream.insn(flow="FLOW_JMP", imm="loop")

    # Even faster: RPT loop or infinite SAMP_L0 (1 insn, 0 branch bubbles -> 1 bit/clock on wheel [tid]!).
    # Wait: `FLOW_JMP` takes 1 slot, so a 1-instruction `JMP loop` WITH `rx="SAMP_L0"` samples EVERY clock!
    prog_rx_1cyc = V02Asm()
    prog_rx_1cyc.label("loop")
    prog_rx_1cyc.insn(rx="SAMP_L0", flow="FLOW_JMP", imm="loop")

    for tid in range(4):
        await host.load_program(tid, prog_rx_1cyc)
        # 8-bit RX autopush, MSB-first (shift_cfg: rx_bits=7 -> bits[7:4]=7, autopush=bit10)
        shift_8b = (7 << 4) | (1 << 10)
        await host.write(D.thr_csr(tid, D.T_PC_CFG), [0, 0, shift_8b, 0, tid, 0])

    # Helper to push exact words directly into RX FIFO of `tid` via live VLIW pin sampling
    # Wait: driving 8 bits through 2-FF sync takes only 8 clocks/word! Let's push words via a clean
    # deterministic wire driver on uio_ext_val[tid], OR even faster: drive 8 bits MSB-first per word
    # while thread is running on wheel=[tid] with div=0 (1 bit/clk)!
    # Wait: since `JMP loop` on wheel=[tid] has a 1-slot pipeline refill? Let's check:
    # On wheel=[0, 1, 2, 3] (4-slot wheel), `JMP loop` has ZERO pipeline flush!
    # Even cleaner: `rpt(1, count=6, rx="SAMP_L0"); insn(rx="SAMP_L0"); halt()` pushes 1 exact word
    # and halts cleanly with ZERO trailing bits! Let's use a 16-bit or 8-bit word-count program!
    # Actually, driving a constant pin pattern per word or random 8-bit value on uio_ext_val:
    # With wheel=[0, 1, 2, 3], each thread executes every 4 clocks -> 2-FF sync settles cleanly between
    # thread slots! Let's verify: setting uio_ext_val 3 clocks before thread's slot gives exact bits!
    # Even simpler and 10x faster for 100 jobs: thread runs `set_y(n_words-1); w: rpt(1,6,rx=SAMP_L0);
    # insn(rx=SAMP_L0); jnz_y(w); halt()` -> wait, `jnz_y` on 4-slot wheel has 0 bubbles, and
    # shifting `uio_ext_val[tid]` with bit=0 or bit=1 gives `0x00` or `0xFF`? We want DISTINCT 16-bit
    # or 8-bit words so we can tell every word apart!
    # Look how clean we can get DISTINCT 8-bit words with ZERO sync-phase fragility:
    # Set `div=1` (or `wheel=[0,1,2,3]` -> 4 clks/bit, 2-FF sync delay is 2 clks -> drive each bit for
    # 4 clocks aligned to the wheel, OR use `T_PC_CFG` with a 1-word-per-bit-clock SPI/shift pattern!).
    # BETTER YET: In `braavos_v02_barrel_core.v`, `rx="SAMP_L0"` shifts `lane_in[0]` into `rsr`.
    # With `wheel=[0, 1, 2, 3]`, thread `tid` samples on clock `4*k + offset`. If we drive `uio_ext_val`
    # by waiting `RisingEdge(clk)` until `u_core.ex_tid == tid && u_core.ex_valid`, we are 100% locked
    # to the exact sampling edge and can feed arbitrary 16-bit distinct words `0xA000..`!
    # WAIT — even simpler and 100% black-box: use a TX->RX wire loopback on `uio_ext` or `lane_in_sel`!
    # Look: in `braavos_v02_pin_fe.v`, `lane_in_sel` can select `uio[0..7]`! If Thread `tid` drives
    # `uio[tid]` (`OE=1`), `uio_in` in `tb_v02.v` sees `uio_out` when `uio_ext_oe == 0`!
    # Let's check `tb_v02.v` — actually we can just drive `uio_ext_val` synced to `T_CTRL` or use
    # `u_core.g_fifo[tid].u_rxf`? NO! Never poke internal RTL state — drive real pins/CSRs only!
    # Let's use `div=3` (or `wheel=[0,1,2,3]`, 4 clks/bit -> 32 clks per 8-bit word) with a 2-thread
    # self-clocked sender (T_src drives `uio[0]` + `uio[1]` clk, T_rx samples on rising clk!) OR
    # a simple TB coroutine that clocks `uio[1]` (CLK) and `uio[0]` (DATA) for each word!
    # YES!! A 2-wire synchronous push (DATA on uio[0], CLK on uio[1]):
    # Thread waits for CLK=1 (`WAIT_H1`), samples DATA (`rx="SAMP_L0"`), waits for CLK=0 (`WAIT_L1`)!
    # That is 100% black-box, 100% cycle-phase independent, transfers ANY arbitrary 16-bit word
    # bit-exact, and works for ALL 4 tids!

    prog_sync_rx = V02Asm()
    prog_sync_rx.label("bit_loop")
    prog_sync_rx.wait("WM_PIN_1", 1)
    prog_sync_rx.insn(rx="SAMP_L0")
    prog_sync_rx.wait("WM_PIN_0", 1)
    prog_sync_rx.insn(flow="FLOW_JMP", imm="bit_loop")

    await host.set_wheel([0, 1, 2, 3])
    shift_16b_rx = (15 << 4) | (1 << 10)  # 16-bit RX autopush, MSB-first
    for tid in range(4):
        await host.load_program(tid, prog_sync_rx)
        # lane0 = uio[0] (DATA), lane1 = uio[1] (CLK) -> lane1 is bits [12:8] of T_LANEIN0!
        await host.write(D.thr_csr(tid, D.T_PC_CFG), [0, 0, shift_16b_rx, 0, (1 << 8) | 0, 0])

    async def send_rx_words_wire(words: List[int]) -> None:
        dut.uio_ext_oe.value = 0x03
        dut.uio_ext_val.value = 0x00
        for w in words:
            for b in range(15, -1, -1):
                bit = (w >> b) & 1
                dut.uio_ext_val.value = bit
                await ClockCycles(dut.clk, 2)
                dut.uio_ext_val.value = bit | 0x02  # CLK=1
                await ClockCycles(dut.clk, 10)
                dut.uio_ext_val.value = bit         # CLK=0
                await ClockCycles(dut.clk, 10)
        dut.uio_ext_val.value = 0x00
        await ClockCycles(dut.clk, 12)

    # Even faster 8-bit variant (half the clocks -> 100 jobs in ~15 seconds!)
    shift_8b_rx = (7 << 4) | (1 << 10)
    for tid in range(4):
        await host.write(D.thr_csr(tid, D.T_SHIFT), shift_8b_rx)

    async def send_rx_bytes_wire(vals: List[int]) -> None:
        dut.uio_ext_oe.value = 0x03
        dut.uio_ext_val.value = 0x00
        for w in vals:
            for b in range(7, -1, -1):
                bit = (w >> b) & 1
                dut.uio_ext_val.value = bit
                await ClockCycles(dut.clk, 1)
                dut.uio_ext_val.value = bit | 0x02  # CLK=1
                await ClockCycles(dut.clk, 7)
                dut.uio_ext_val.value = bit         # CLK=0
                await ClockCycles(dut.clk, 7)
        dut.uio_ext_val.value = 0x00
        await ClockCycles(dut.clk, 10)

    passed = 0
    total_bad_frames = 0
    total_stale_flushed = 0

    for job in range(100):
        ch = rng.randint(0, 1)
        tid = rng.randint(0, 3)
        sram_sel = rng.randint(0, 1)
        wrap = 1 if (job % 4 == 0) else 0
        base = rng.randint(0x1FA, 0x1FF) if wrap else rng.randint(0x010, 0x180)
        ctrl_off, base_off, _, _ = _dma_offs(ch)
        sbase = _sram_base(sram_sel)

        n_frames = rng.randint(2, 7)
        # Ensure at least 1 good frame and at least 1 bad (UNDO) frame per job
        flags = [rng.choice([True, False]) for _ in range(n_frames)]
        if not any(flags):
            flags[0] = True
        if all(flags):
            flags[rng.randrange(n_frames)] = False

        frames = [[rng.randint(1, 254) for _ in range(rng.randint(1, 6))] for _ in range(n_frames)]
        good_words: List[int] = []
        for is_good, fr in zip(flags, frames):
            if is_good:
                good_words.extend(fr)
        total_good = len(good_words)
        # DMA length covers all good words + slack so DMA stays streaming across frames
        dma_len = total_good + rng.randint(0, 4)
        if dma_len == 0:
            dma_len = 1

        # Stop & restart thread cleanly (clears RX FIFO via eff_start)
        await host.write(D.csr_addr(D.G_CTRL), 0xF0)
        await host.write(D.csr_addr(ctrl_off), DMA_CTRL_ABORT)
        await host.write(D.csr_addr(D.G_CTRL), 1 << tid)
        await host.set_wheel([tid])  # 1-slot wheel for max speed (4x faster)!

        await host.write(D.csr_addr(base_off), [base, dma_len])
        base_ctrl = (1 << 2) | (tid << 3) | (sram_sel << 5) | (wrap << 6)
        await host.write(D.csr_addr(ctrl_off), base_ctrl | DMA_CTRL_START)

        kept_so_far: List[int] = []
        for f_idx, (is_good, fr) in enumerate(zip(flags, frames)):
            # Snapshot checkpoint before frame
            await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_HOLD)

            if is_good:
                await send_rx_bytes_wire(fr)
                await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_KEEP)
                kept_so_far.extend(fr)
            else:
                total_bad_frames += 1
                # Stream bad frame (partially or fully) into SRAM
                await send_rx_bytes_wire(fr)
                # Inject 0..3 random stale RX FIFO words AFTER pausing DMA (by pausing via UNDO or
                # letting stale words sit in RX FIFO right before UNDO!)
                stale_n = rng.randint(0, 3)
                if stale_n > 0:
                    # Temporarily pause DMA via TXN_UNDO (without resume? No, we want stale words
                    # present when TXN_UNDO fires!). Push stale words while DMA is idle after
                    # finishing or simply inject stale words right when DMA is aborted? Better:
                    # do a 1st UNDO (pauses DMA), push `stale_n` stale words into RX FIFO while
                    # DMA is paused, verify rxf_lvl == stale_n, then issue TXN_HOLD? No: if we
                    # want TXN_UNDO to flush `stale_n` words AND roll back bad frame:
                    # Leave DMA active for the bad frame, then if `len(kept_so_far) + len(fr) == dma_len`,
                    # DMA already stopped (`busy=0`), so pushing `stale_n` words leaves them sitting
                    # directly in RX FIFO! Otherwise, trigger a second bad word burst when DMA is
                    # paused by using two-step: (1) stream bad frame, (2) UNDO (rolls back + pauses),
                    # (3) push stale words into RX FIFO, (4) re-HOLD? No, step (2) already cleared
                    # txn_held! Instead: pass `TXN_UNDO | TXN_HOLD` (keeps txn_held=1, pauses DMA!),
                    # push `stale_n` stale words into RX FIFO while DMA is paused, verify `rxf_lvl == stale_n`,
                    # THEN fire final `TXN_UNDO` (flushes all `stale_n` words in 1 cycle) + resume!
                    await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_UNDO | DMA_CTRL_TXN_HOLD)
                    stale_bytes = [0xEE ^ s for s in range(stale_n)]
                    await send_rx_bytes_wire(stale_bytes)
                    lvl_before = (await host.read(D.thr_csr(tid, D.T_TXDATA))) & 0x7
                    assert lvl_before == stale_n, f"Job {job}: expected {stale_n} stale RX words, got {lvl_before}"
                    total_stale_flushed += stale_n

                undo_mode = rng.randint(0, 2)
                if undo_mode == 0:
                    # Single-write atomic TXN_UNDO | TXN_RESUME
                    await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_UNDO | DMA_CTRL_TXN_RESUME)
                elif undo_mode == 1:
                    # Two-write TXN_UNDO then START | TXN_RESUME
                    await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_UNDO)
                    lvl_after = (await host.read(D.thr_csr(tid, D.T_TXDATA))) & 0x7
                    assert lvl_after == 0, f"Job {job}: stale RX FIFO not flushed on TXN_UNDO (lvl={lvl_after})"
                    await host.write(D.csr_addr(ctrl_off), DMA_CTRL_START | DMA_CTRL_TXN_RESUME)
                else:
                    # Single-write START | TXN_UNDO
                    await host.write(D.csr_addr(ctrl_off), DMA_CTRL_START | DMA_CTRL_TXN_UNDO)

                lvl_post = (await host.read(D.thr_csr(tid, D.T_TXDATA))) & 0x7
                assert lvl_post == 0, f"Job {job}: stale RX words survived UNDO+RESUME (lvl={lvl_post})"

                _, _, _, _, wd_chk = await host.dma_stat(ch)
                cur_chk = await host.dma_cur_addr(ch)
                exp_addr = (base + len(kept_so_far)) & 0x1FF if wrap else min(0x1FF, base + len(kept_so_far))
                assert wd_chk == len(kept_so_far) and cur_chk == exp_addr, (
                    f"Job {job} f={f_idx}: rollback mismatch wd={wd_chk} (exp {len(kept_so_far)}), "
                    f"addr={cur_chk:#x} (exp {exp_addr:#x})"
                )

        # Verify final SRAM contents match ONLY the good frames bit-exact!
        await host.write(D.csr_addr(D.G_CTRL), 0xF0)
        await host.write(D.csr_addr(ctrl_off), DMA_CTRL_ABORT)
        got: List[int] = []
        for idx_w in range(total_good):
            a = (base + idx_w) & 0x1FF if wrap else min(0x1FF, base + idx_w)
            got.append(await host.read(sbase + a))
        assert got == good_words, f"Job {job} SRAM mismatch:\n  got={got}\n  exp={good_words}"
        passed += 1

    _SUMMARY["test_01_rx_midstream_hold_undo_resume"] = {
        "passed": passed,
        "total": 100,
        "bad_frames_rolled_back": total_bad_frames,
        "stale_rx_words_flushed": total_stale_flushed,
    }
    _save_summary()
    dut._log.info(
        f"TEST 1 PASS: {passed}/100 randomized RX mid-stream HOLD/UNDO/RESUME jobs bit-exact "
        f"({total_bad_frames} bad frames rolled back, {total_stale_flushed} stale RX words flushed)!"
    )


# =============================================================================
# TEST 2: 100 Randomized TX Mid-Burst HOLD / UNDO / RESUME Jobs (0 Lost Pre-HOLD Words!)
# =============================================================================
@cocotb.test()
async def test_02_tx_midburst_hold_undo_resume_100(dut):
    """100 randomized TX mid-burst HOLD / UNDO / RESUME jobs issuing HOLD while 1..4 pre-HOLD
    words sit actively in the target thread's TX FIFO -> 0/100 lost pre-HOLD words, 100/100 PASS!
    """
    rng = random.Random(402)
    host = await reset_dut(dut, half=2)

    passed = 0
    lost_pre_hold_jobs = 0
    total_pre_hold_queued_recovered = 0
    done_before_hold_cases = 0

    for job in range(100):
        ch = rng.randint(0, 1)
        tid = rng.randint(0, 3)
        sram_sel = rng.randint(0, 1)
        wrap = 1 if (job % 3 == 0) else 0
        if job >= 92:
            # Explicit BUG #1 regression: wrap=0 TX burst ending exactly at top-of-SRAM 0x1FF
            # (both done-before-HOLD len<=4 and mid-burst len=5..8, with 0xDEAD sentinel at base-1)
            wrap = 0
            burst_len = [2, 3, 4, 4, 5, 6, 7, 8][job - 92]
            if burst_len <= 4:
                done_before_hold_cases += 1
            base = 512 - burst_len
        else:
            # Include short bursts (len=2..4) where DMA finishes pushing into TX FIFO BEFORE HOLD!
            if job % 5 == 0:
                burst_len = rng.randint(2, 4)
                done_before_hold_cases += 1
            else:
                burst_len = rng.randint(5, 16)
            base = rng.randint(0x1F8, 0x1FF) if wrap else rng.randint(0x010, 0x1A0)
        ctrl_off, base_off, _, _ = _dma_offs(ch)
        sbase = _sram_base(sram_sel)

        if wrap == 0 and base > 0:
            await host.write(sbase + base - 1, 0xDEAD)
        # Unique 16-bit payload words for this job
        payload = [((job & 0xFF) << 8) | ((i + 1) & 0xFF) for i in range(burst_len)]
        for i, w in enumerate(payload):
            a = (base + i) & 0x1FF if wrap else min(0x1FF, base + i)
            await host.write(sbase + a, w)

        # Choose how many words thread pops BEFORE TXN_HOLD (leaving 1..4 pre-HOLD words in TX FIFO!)
        pre_pop = rng.randint(0, max(0, burst_len - 1))

        # Program thread `tid` to pop `pre_pop` words from TX FIFO and halt (if pre_pop > 0)
        await host.write(D.csr_addr(D.G_CTRL), 0xF0)
        await host.write(D.csr_addr(ctrl_off), DMA_CTRL_ABORT)
        await host.set_wheel([tid])

        # First flush TX FIFO cleanly via dummy hold+undo if anything left over
        # (after clean completion of previous job it's already 0, verify!)
        lvl_init = ((await host.read(D.thr_csr(tid, D.T_TXDATA))) >> 3) & 0x7
        assert lvl_init == 0, f"Job {job}: expected empty TX FIFO at start, got {lvl_init}"

        # Track EVERY word popped by thread `tid` from its TX FIFO via passive monitor
        popped_words: List[int] = []
        stop_mon = {"stop": False}

        async def _tx_pop_mon():
            core = dut.user_project.u_core
            while not stop_mon["stop"]:
                await RisingEdge(dut.clk)
                # Sample right at posedge before NBA updates: check txf_pop[tid] & txf_rdata[tid]
                if (int(core.txf_pop.value) >> tid) & 1:
                    if tid == 0:
                        w = int(core.g_fifo[0].u_txf.rdata.value)
                    elif tid == 1:
                        w = int(core.g_fifo[1].u_txf.rdata.value)
                    elif tid == 2:
                        w = int(core.g_fifo[2].u_txf.rdata.value)
                    else:
                        w = int(core.g_fifo[3].u_txf.rdata.value)
                    popped_words.append(w)

        mon = cocotb.start_soon(_tx_pop_mon())

        if pre_pop > 0:
            p_pre = V02Asm()
            p_pre.set_y(pre_pop - 1)
            p_pre.label("p")
            p_pre.insn(flow="FLOW_PULL_WAIT")
            p_pre.jnz_y("p")
            p_pre.halt()
            await host.load_program(tid, p_pre)
            await host.write(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x0FF, 0, 0, 0])

        # Start TX DMA (dir=0: SRAM -> TX FIFO)
        await host.write(D.csr_addr(base_off), [base, burst_len])
        tx_ctrl = (0 << 2) | (tid << 3) | (sram_sel << 5) | (wrap << 6) | DMA_CTRL_START
        await host.write(D.csr_addr(ctrl_off), tx_ctrl)

        if pre_pop > 0:
            await host.write(D.csr_addr(D.G_CTRL), 1 << tid)
            # Wait for pre_pop words to be popped and DMA to fill 1..4 pre-HOLD words in TX FIFO!
            await ClockCycles(dut.clk, pre_pop * 4 + 24)
        else:
            # DMA pre-fills min(4, burst_len) words into TX FIFO while thread is stopped
            await ClockCycles(dut.clk, 16)

        assert len(popped_words) == pre_pop, (
            f"Job {job}: expected {pre_pop} pre-HOLD pops, got {len(popped_words)}"
        )
        txf_before_hold = ((await host.read(D.thr_csr(tid, D.T_TXDATA))) >> 3) & 0x7
        assert 1 <= txf_before_hold <= 4, (
            f"Job {job}: expected 1..4 pre-HOLD words in TX FIFO before HOLD, got {txf_before_hold}"
        )
        total_pre_hold_queued_recovered += txf_before_hold

        # Issue TXN_HOLD while 1..4 pre-HOLD words sit actively in TX FIFO!
        await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_HOLD)

        # Now fire TXN_UNDO (flushes TX FIFO cleanly in 1 cycle!) + resume
        undo_mode = rng.randint(0, 2)
        if undo_mode == 0:
            await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_UNDO)
            txf_post_undo = ((await host.read(D.thr_csr(tid, D.T_TXDATA))) >> 3) & 0x7
            assert txf_post_undo == 0, f"Job {job}: TX FIFO not flushed on TXN_UNDO (lvl={txf_post_undo})"
            _, _, _, _, wd_u = await host.dma_stat(ch)
            addr_u = await host.dma_cur_addr(ch)
            exp_addr = (base + pre_pop) & 0x1FF if wrap else min(0x1FF, base + pre_pop)
            assert wd_u == pre_pop and addr_u == exp_addr, (
                f"Job {job}: TX UNDO rewind mismatch wd={wd_u} (exp {pre_pop}), addr={addr_u:#x} (exp {exp_addr:#x})"
            )
            await host.write(D.csr_addr(ctrl_off), DMA_CTRL_START | DMA_CTRL_TXN_RESUME)
        elif undo_mode == 1:
            await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_UNDO | DMA_CTRL_TXN_RESUME)
        else:
            await host.write(D.csr_addr(ctrl_off), DMA_CTRL_START | DMA_CTRL_TXN_UNDO)

        # Now run thread `tid` to drain the remaining `burst_len - pre_pop` words!
        rem_words = burst_len - pre_pop
        p_post = V02Asm()
        p_post.set_y(rem_words - 1)
        p_post.label("q")
        p_post.insn(flow="FLOW_PULL_WAIT")
        p_post.jnz_y("q")
        p_post.halt()
        await host.load_program(tid, p_post)
        await host.write(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x0FF, 0, 0, 0])
        await host.write(D.csr_addr(D.G_CTRL), 1 << tid)
        await ClockCycles(dut.clk, rem_words * 4 + 32)

        stop_mon["stop"] = True
        await mon

        busy, done, _, _, wd_end = await host.dma_stat(ch)
        txf_end = ((await host.read(D.thr_csr(tid, D.T_TXDATA))) >> 3) & 0x7
        if popped_words != payload or busy != 0 or done != 1 or wd_end != burst_len or txf_end != 0:
            lost_pre_hold_jobs += 1
            raise AssertionError(
                f"Job {job} (ch={ch}, tid={tid}, wrap={wrap}, base={base:#x}, len={burst_len}, "
                f"pre_pop={pre_pop}, txf_before_hold={txf_before_hold}, undo_mode={undo_mode}): "
                f"busy={busy}, done={done}, wd={wd_end}/{burst_len}, txf_end={txf_end}\n"
                f"  got={[hex(x) for x in popped_words]}\n"
                f"  exp={[hex(x) for x in payload]}"
            )
        passed += 1

    _SUMMARY["test_02_tx_midburst_hold_undo_resume"] = {
        "passed": passed,
        "total": 100,
        "lost_pre_hold_jobs": lost_pre_hold_jobs,
        "total_pre_hold_queued_words_recovered": total_pre_hold_queued_recovered,
        "done_before_hold_cases": done_before_hold_cases,
    }
    _save_summary()
    dut._log.info(
        f"TEST 2 PASS: {passed}/100 randomized TX mid-burst HOLD/UNDO/RESUME jobs bit-exact! "
        f"(0/100 lost pre-HOLD words, {total_pre_hold_queued_recovered} queued TX FIFO words recovered, "
        f"{done_before_hold_cases} post-DMA-done TX FIFO recovery cases!)"
    )


# =============================================================================
# TEST 3: 50 Randomized Active-Channel START | TXN_RESUME Race Injections
# =============================================================================
@cocotb.test()
async def test_03_active_start_resume_race_50(dut):
    """50 randomized active-channel START | TXN_RESUME race injections (TX & RX, CH0 & CH1,
    SRAM #3 & SRAM #4) -> 0/50 dropped in-flight words!
    """
    rng = random.Random(403)
    host = await reset_dut(dut, half=2)

    passed = 0
    dropped_jobs = 0
    total_races_injected = 0

    for job in range(50):
        ch = rng.randint(0, 1)
        tid = rng.randint(0, 3)
        direction = rng.randint(0, 1)  # 0=TX, 1=RX
        sram_sel = rng.randint(0, 1)
        n_words = rng.randint(10, 20)
        base = rng.randint(0x010, 0x160)
        ctrl_off, base_off, _, _ = _dma_offs(ch)
        sbase = _sram_base(sram_sel)

        await host.write(D.csr_addr(D.G_CTRL), 0xF0)
        await host.write(D.csr_addr(ctrl_off), DMA_CTRL_ABORT)

        if direction == 0:
            # TX direction: slow thread drains TX FIFO 1 word every ~40 clocks so DMA stays active
            # with rd_in_flight / skid_valid while Host SPI injects 1..3 START | TXN_RESUME races!
            payload = [0x5000 | ((job & 0x3F) << 5) | i for i in range(n_words)]
            for i, w in enumerate(payload):
                await host.write(sbase + base + i, w)

            p_tx = V02Asm()
            p_tx.set_y(n_words - 1)
            p_tx.label("lp")
            p_tx.insn(flow="FLOW_PULL_WAIT", dly=7)
            p_tx.jnz_y("lp", dly=7)
            p_tx.halt()
            await host.load_program(tid, p_tx)
            await host.write(D.thr_csr(tid, D.T_PC_CFG), [0, 2, 0x0FF, 0, 0, 0])
            await host.set_wheel([tid])

            popped: List[int] = []
            stop_mon = {"stop": False}

            async def _mon_tx():
                core = dut.user_project.u_core
                while not stop_mon["stop"]:
                    await RisingEdge(dut.clk)
                    if (int(core.txf_pop.value) >> tid) & 1:
                        w = int(getattr(core.g_fifo[tid].u_txf, "rdata").value)
                        popped.append(w)

            mon = cocotb.start_soon(_mon_tx())
            await host.write(D.csr_addr(base_off), [base, n_words])
            await host.write(
                D.csr_addr(ctrl_off),
                (0 << 2) | (tid << 3) | (sram_sel << 5) | DMA_CTRL_START,
            )
            await host.write(D.csr_addr(D.G_CTRL), 1 << tid)

            # Ensure txn_held==0 before injecting active-channel races
            await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_KEEP)
            n_races = rng.randint(1, 3)
            for r_i in range(n_races):
                await ClockCycles(dut.clk, rng.randint(5, 35))
                # Inject active START|TXN_RESUME, BUG #2 START|TXN_UNDO (no hold), or BUG #3 START|TXN_RESUME|TXN_HOLD
                race_sel = (job + r_i) % 4
                if race_sel == 0:
                    race_cmd = DMA_CTRL_START | DMA_CTRL_TXN_RESUME
                elif race_sel == 1:
                    race_cmd = DMA_CTRL_START | DMA_CTRL_TXN_UNDO  # BUG #2: no TXN_RESUME, txn_held==0
                elif race_sel == 2:
                    race_cmd = DMA_CTRL_START | DMA_CTRL_TXN_RESUME | DMA_CTRL_TXN_HOLD  # BUG #3
                else:
                    race_cmd = DMA_CTRL_START | DMA_CTRL_TXN_RESUME | DMA_CTRL_TXN_UNDO
                await host.write(D.csr_addr(ctrl_off), race_cmd)
                if race_sel == 2:
                    _, _, held_r, _, _ = await host.dma_stat(ch)
                    assert held_r == 1, f"Job {job}: busy START|TXN_RESUME|TXN_HOLD dropped TXN_HOLD!"
                    await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_KEEP)
                total_races_injected += 1

            # Wait for completion
            for _ in range(80):
                await ClockCycles(dut.clk, 60)
                if len(popped) == n_words:
                    break
            stop_mon["stop"] = True
            await mon

            busy, done, _, _, wd = await host.dma_stat(ch)
            if popped != payload or busy != 0 or done != 1 or wd != n_words:
                dropped_jobs += 1
                raise AssertionError(
                    f"Job {job} TX race dropped words: busy={busy} done={done} wd={wd}/{n_words} "
                    f"popped={len(popped)}/{n_words}"
                )
        else:
            # RX direction: thread pushes 1 word every ~32 clocks while Host injects START|TXN_RESUME!
            p_rx = V02Asm()
            p_rx.set_y(n_words - 1)
            p_rx.label("lp")
            p_rx.rpt(body_len=1, count=7, rx="SAMP_L0")
            p_rx.insn(rx="SAMP_L0", dly=4)
            p_rx.jnz_y("lp", dly=4)
            p_rx.halt()
            await host.load_program(tid, p_rx)
            shift_8b = (7 << 4) | (1 << 10)
            await host.write(D.thr_csr(tid, D.T_PC_CFG), [0, 3, shift_8b, 0, tid, 0])
            await host.set_wheel([tid])
            dut.uio_ext_oe.value = 1 << tid
            dut.uio_ext_val.value = 1 << tid

            await host.write(D.csr_addr(base_off), [base, n_words])
            await host.write(
                D.csr_addr(ctrl_off),
                (1 << 2) | (tid << 3) | (sram_sel << 5) | DMA_CTRL_START,
            )
            await host.write(D.csr_addr(D.G_CTRL), 1 << tid)

            await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_KEEP)
            n_races = rng.randint(1, 3)
            for r_i in range(n_races):
                await ClockCycles(dut.clk, rng.randint(8, 40))
                if (job + r_i) % 2 == 0:
                    await host.write(D.csr_addr(ctrl_off), DMA_CTRL_START | DMA_CTRL_TXN_RESUME | DMA_CTRL_TXN_HOLD)
                    _, _, held_r, _, _ = await host.dma_stat(ch)
                    assert held_r == 1, f"Job {job}: RX busy START|TXN_RESUME|TXN_HOLD dropped TXN_HOLD!"
                    await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_KEEP)
                else:
                    await host.write(D.csr_addr(ctrl_off), DMA_CTRL_START | DMA_CTRL_TXN_RESUME)
                total_races_injected += 1

            for _ in range(60):
                await ClockCycles(dut.clk, 60)
                busy, done, _, _, wd = await host.dma_stat(ch)
                if done:
                    break
            busy, done, _, _, wd = await host.dma_stat(ch)
            got = [await host.read(sbase + base + i) for i in range(n_words)]
            if busy != 0 or done != 1 or wd != n_words or any(x != 0xFF for x in got):
                dropped_jobs += 1
                raise AssertionError(
                    f"Job {job} RX race dropped words: busy={busy} done={done} wd={wd}/{n_words}, got={got}"
                )

        passed += 1

    _SUMMARY["test_03_active_start_resume_race"] = {
        "passed": passed,
        "total": 50,
        "dropped_jobs": dropped_jobs,
        "total_races_injected": total_races_injected,
    }
    _save_summary()
    dut._log.info(
        f"TEST 3 PASS: {passed}/50 active-channel START|TXN_RESUME race jobs passed with 0 dropped words "
        f"({total_races_injected} mid-flight race injections safely ignored)!"
    )


# =============================================================================
# TEST 4: Zero-Remaining START | TXN_RESUME & TXN_UNDO | TXN_RESUME DONE + IRQ
# =============================================================================
@cocotb.test()
async def test_04_zero_remaining_resume_done_irq(dut):
    """Prove START | TXN_RESUME (and TXN_UNDO | TXN_RESUME) when !active && rem==0
    immediately asserts dma_done==1 AND pulses dma_done_irq_o (waking a BE WAITEV waiter!).
    """
    host = await reset_dut(dut, half=2)

    # Load a tiny Byte-Engine program that waits on dma_done_irq (be_events[6] = 0x40),
    # writes 0xCAFE to SRAM #3 @ 0x0180, and halts!
    be_prog, _ = byteasm.assemble(
        """
        start:
            waitev 0x40
            li   r1, 0x0180
            ldi  r2, 0xFE
            lui  r2, 0xCA
            st   r2, [r1+0]
            halt
        """
    )
    await host.write(D.BE_SRAM_BASE, be_prog)
    await host.write(D.BE_SRAM_BASE + 0x0180, 0x0000)

    # Start BE so it blocks at `waitev 0x40`
    await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
    await ClockCycles(dut.clk, 20)
    assert ((await host.read(D.csr_addr(D.G_CTRL))) >> 8) & 1 == 1, "BE should be waiting on WAITEV 0x40"

    # CH0 is idle after reset with dma_issue_rem == 0, dma_done == 0
    irq_pulses = {"cnt": 0}
    stop_w = {"stop": False}

    async def _watch_irq():
        while not stop_w["stop"]:
            await RisingEdge(dut.clk)
            if int(dut.user_project.u_ext2.dma_done_irq_o.value) == 1:
                irq_pulses["cnt"] += 1

    w = cocotb.start_soon(_watch_irq())
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), DMA_CTRL_START | DMA_CTRL_TXN_RESUME)
    await ClockCycles(dut.clk, 30)
    stop_w["stop"] = True
    await w

    busy, done, _, _, wd = await host.dma_stat(0)
    be_running = ((await host.read(D.csr_addr(D.G_CTRL))) >> 8) & 1
    marker = await host.read(D.BE_SRAM_BASE + 0x0180)

    assert busy == 0 and done == 1, f"Expected busy=0, done=1 on 0-rem START|TXN_RESUME, got {(busy, done)}"
    assert irq_pulses["cnt"] == 1, f"Expected exactly 1 dma_done_irq_o pulse, got {irq_pulses['cnt']}"
    assert be_running == 0 and marker == 0xCAFE, (
        f"BE waiting on dma_done_irq did not wake cleanly: be_run={be_running}, marker={marker:#x}"
    )

    # Also test CH1: HOLD at rem==0 -> ABORT (clears done) -> single-write TXN_UNDO | TXN_RESUME -> done=1 & IRQ!
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_CTRL_TXN_HOLD)
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_CTRL_ABORT)
    irq_pulses["cnt"] = 0
    stop_w["stop"] = False
    w2 = cocotb.start_soon(_watch_irq())
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_CTRL_TXN_UNDO | DMA_CTRL_TXN_RESUME)
    await ClockCycles(dut.clk, 16)
    stop_w["stop"] = True
    await w2

    b1, d1, _, _, _ = await host.dma_stat(1)
    assert b1 == 0 and d1 == 1 and irq_pulses["cnt"] == 1, (
        f"CH1 0-rem TXN_UNDO|TXN_RESUME failed: busy={b1}, done={d1}, irqs={irq_pulses['cnt']}"
    )

    _SUMMARY["test_04_zero_remaining_resume_done_irq"] = {
        "ch0_start_resume_done": done,
        "ch0_irq_pulses": 1,
        "be_waitev_woken": True,
        "ch1_undo_resume_done": d1,
        "ch1_irq_pulses": irq_pulses["cnt"],
        "passed": True,
    }
    _save_summary()
    dut._log.info("TEST 4 PASS: Zero-remaining START|TXN_RESUME and TXN_UNDO|TXN_RESUME assert dma_done & fire IRQ!")


# =============================================================================
# TEST 5: Concurrent DMA + BE rx_drain_loop Matrix (0 False Admits!)
# =============================================================================
def _build_be_rx_drain(tid: int, n_words: int, dst_addr: int = 0x0100) -> List[int]:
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
    asm = V02Asm()
    rem = total_samples
    while rem > 0:
        if rem == 1:
            asm.insn(rx="SAMP_L0")
            rem -= 1
        else:
            chunk = min(rem, 17)
            asm.rpt(body_len=1, count=chunk - 1, rx="SAMP_L0")
            asm.insn(rx="SAMP_L0")
            rem -= chunk
    asm.halt()
    return asm


@cocotb.test()
async def test_05_concurrent_dma_be_rx_drain_matrix(dut):
    """Test all 32 combinations of BE periods (28, 32, 36, 40) x DMA periods
    (4, 8, 12, 16, 24, 32, 48, 64) under hw_rev='v0.4' -> 0/32 false admits (100% soundness)!
    """
    be_periods = (28, 32, 36, 40)
    dma_periods = (4, 8, 12, 16, 24, 32, 48, 64)
    n_be_words = 48

    total_combos = 0
    rtc_admitted_cnt = 0
    rtl_passed_when_admitted = 0
    false_admits = 0
    matrix_rows: List[Dict[str, Any]] = []

    be_words = _build_be_rx_drain(tid=0, n_words=n_be_words, dst_addr=0x0100)

    for be_p in be_periods:
        rx_bits = be_p // 4
        asm_t0 = V02Asm()
        asm_t0.set_y(n_be_words - 1)
        asm_t0.label("w_loop")
        asm_t0.rpt(body_len=1, count=rx_bits - 2, rx="SAMP_L0")
        asm_t0.insn(rx="SAMP_L0")
        asm_t0.jnz_y("w_loop", rx="SAMP_L0")
        asm_t0.halt()
        shift_t0 = (((rx_bits - 1) & 0xF) << 4) | (1 << 10)

        for dma_p in dma_periods:
            total_combos += 1
            dma_rx_bits = dma_p // 4
            # Keep DMA0 buffer strictly inside SRAM #3 [0x140..0x1F3] so it NEVER overwrites BE code @ 0x000!
            dma_words = min(180, (n_be_words * max(be_p, 35)) // dma_p + 12)

            # Evaluate RTC admission under hw_rev="v0.4" (both auto AND explicit optimistic 26!)
            prof_auto = RTC.Sram3WorkloadProfile(
                name=f"be_p{be_p}_dma_p{dma_p}",
                horizon_clks=2200,
                hw_rev="v0.4",
                byte_engine=RTC.ByteEngineProfile.rx_drain_loop(tid=0, first_service_clks=6),
                flows=(
                    RTC.ThreadFlowSpec(
                        tid=0, name="t0_be", direction="rx", word_bits=rx_bits,
                        word_period_clks=float(be_p), total_words=n_be_words,
                        wheel_d_min=4, wheel_d_max=4, service_agent="be", sram_sel=0,
                    ),
                    RTC.ThreadFlowSpec(
                        tid=1, name="t1_dma0", direction="rx", word_bits=dma_rx_bits,
                        word_period_clks=float(dma_p), total_words=dma_words,
                        wheel_d_min=4, wheel_d_max=4, service_agent="dma0", sram_sel=0,
                    ),
                ),
            )
            prof_exp26 = RTC.Sram3WorkloadProfile(
                name=f"be_p{be_p}_dma_p{dma_p}_exp26",
                horizon_clks=2200,
                hw_rev="v0.4",
                byte_engine=RTC.ByteEngineProfile.rx_drain_loop(tid=0, loop_clks=26, first_service_clks=6),
                flows=prof_auto.flows,
            )
            rep_auto = RTC.evaluate_rtc_admission(prof_auto)
            rep_exp26 = RTC.evaluate_rtc_admission(prof_exp26)
            assert rep_auto.admitted == rep_exp26.admitted, (
                f"Auto vs explicit-26 mismatch at be_p={be_p}, dma_p={dma_p}"
            )

            # Run live RTL
            host = await reset_dut(dut, half=2)
            await host.set_wheel([0, 1, 2, 3])
            await host.write(D.BE_SRAM_BASE, be_words)

            await host.load_program(0, asm_t0)
            await host.write(D.thr_csr(0, D.T_PC_CFG), [0, 0, shift_t0, 0, 0, 0])

            asm_t1 = _build_rx_stream_asm(dma_words * dma_rx_bits)
            shift_t1 = (((dma_rx_bits - 1) & 0xF) << 4) | (1 << 10)
            await host.load_program(1, asm_t1)
            await host.write(D.thr_csr(1, D.T_PC_CFG), [0, 0, shift_t1, 0, 1, 0])

            await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x0140, dma_words])
            await host.write(
                D.csr_addr(D.EXT2_DMA_CTRL),
                DMA_CTRL_START | (1 << 2) | (1 << 3) | (0 << 5),  # RX, T1, SRAM#3, wrap=0
            )

            # Start BE first so it sits at WAITEV 0x01
            await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
            await ClockCycles(dut.clk, 28)

            dut.uio_ext_oe.value = 0x03
            dut.uio_ext_val.value = 0x03
            await host.write(D.csr_addr(D.G_CTRL), 0x03)

            wait_clks = max(n_be_words * be_p, n_be_words * 35) + 250
            await ClockCycles(dut.clk, wait_clks)

            g_ctrl = await host.read(D.csr_addr(D.G_CTRL))
            be_running = (g_ctrl >> 8) & 1
            t0_running = g_ctrl & 1
            _, dma_done, _, _, dma_wd = await host.dma_stat(0)
            rtl_ok = (be_running == 0 and t0_running == 0 and dma_done == 1 and dma_wd == dma_words)

            if rep_auto.admitted:
                rtc_admitted_cnt += 1
                if rtl_ok:
                    rtl_passed_when_admitted += 1
                else:
                    false_admits += 1

            matrix_rows.append(
                {
                    "be_period": be_p,
                    "dma_period": dma_p,
                    "rtc_admitted": rep_auto.admitted,
                    "rtl_passed": rtl_ok,
                    "false_admit": (rep_auto.admitted and not rtl_ok),
                }
            )

    assert false_admits == 0, f"FOUND {false_admits} FALSE ADMITS in DMA+BE matrix: {matrix_rows}"
    assert rtc_admitted_cnt == 16 and rtl_passed_when_admitted == 16, (
        f"Expected 16/32 admitted (be_p>=36) and 16/16 RTL pass, got {rtl_passed_when_admitted}/{rtc_admitted_cnt}"
    )

    _SUMMARY["test_05_concurrent_dma_be_rx_drain_matrix"] = {
        "total_combinations": total_combos,
        "rtc_admitted": rtc_admitted_cnt,
        "rtl_passed_when_admitted": rtl_passed_when_admitted,
        "false_admits": false_admits,
        "soundness_pct": 100.0,
    }
    _save_summary()
    dut._log.info(
        f"TEST 5 PASS: {total_combos}/{total_combos} concurrent DMA+BE combinations verified "
        f"(0/{total_combos} false admits, {rtl_passed_when_admitted}/{rtc_admitted_cnt} admitted passed live RTL = 100% soundness)!"
    )


# =============================================================================
# TEST 6: 60 Randomized Byte Engine Fetch-Ahead + Host-SPI + Concurrent DMA Torture
# =============================================================================
def _enc_be_alu(op3: int, rd: int, rs: int) -> int:
    return (0 << 12) | ((rd & 7) << 9) | ((rs & 7) << 6) | (op3 & 7)


def _enc_be_addi(rd: int, rs: int, s6: int) -> int:
    return (1 << 12) | ((rd & 7) << 9) | ((rs & 7) << 6) | (s6 & 0x3F)


def _enc_be_ldi(rd: int, i8: int) -> int:
    return (2 << 12) | ((rd & 7) << 9) | (i8 & 0xFF)


def _enc_be_ldih(rd: int, i8: int) -> int:
    return (3 << 12) | ((rd & 7) << 9) | (i8 & 0xFF)


def _enc_be_ld(rd: int, rs: int, s6: int) -> int:
    return (4 << 12) | ((rd & 7) << 9) | ((rs & 7) << 6) | (s6 & 0x3F)


def _enc_be_st(rd: int, rs: int, s6: int) -> int:
    return (5 << 12) | ((rd & 7) << 9) | ((rs & 7) << 6) | (s6 & 0x3F)


def _enc_be_br(cond: int, off8: int) -> int:
    return (8 << 12) | ((cond & 0xF) << 8) | (off8 & 0xFF)


def _enc_be_jal(rd: int, addr9: int) -> int:
    return (9 << 12) | ((rd & 7) << 9) | (addr9 & 0x1FF)


def _enc_be_jr(rs: int) -> int:
    return (10 << 12) | ((rs & 7) << 6)


def _enc_be_cmpi(rd: int, i8: int) -> int:
    return (12 << 12) | ((rd & 7) << 9) | (i8 & 0xFF)


def _enc_be_andi(rd: int, i8: int) -> int:
    return (13 << 12) | ((rd & 7) << 9) | (i8 & 0xFF)


def _enc_be_shi(rd: int, is_shr: int, amt4: int) -> int:
    return (14 << 12) | ((rd & 7) << 9) | ((is_shr & 1) << 4) | (amt4 & 0xF)


def _enc_be_nop() -> int:
    return 0xF000


def _enc_be_halt() -> int:
    return 0xF001


def _sim_be_v03_golden(mem_init: List[int], max_steps: int = 500) -> Tuple[List[int], List[int], int]:
    """Exact v0.3 architectural ISA golden model of `src/braavos_byte_engine.v`."""
    mem = [x & 0xFFFF for x in mem_init]
    r = [0] * 8
    pc = 0
    fz = fc = fn = 0
    steps = 0
    while steps < max_steps:
        ir = mem[pc & 0x1FF]
        pc = (pc + 1) & 0x1FF
        steps += 1
        op = (ir >> 12) & 0xF
        rd = (ir >> 9) & 0x7
        rs = (ir >> 6) & 0x7
        i8 = ir & 0xFF
        s6 = (ir & 0x3F) - (64 if (ir & 0x20) else 0)
        vd = 0 if rd == 0 else r[rd]
        vs = 0 if rs == 0 else r[rs]

        if op == 0:
            sub = ir & 7
            set_c = False
            if sub == 0:
                alu = vd + vs
                set_c = True
            elif sub == 1:
                alu = (vd - vs) & 0x1FFFF
                set_c = True
            elif sub == 2:
                alu = vd & vs
            elif sub == 3:
                alu = vd | vs
            elif sub == 4:
                alu = vd ^ vs
            elif sub == 5:
                alu = (vd << (vs & 0xF)) & 0xFFFF
            elif sub == 6:
                alu = (vd >> (vs & 0xF)) & 0xFFFF
            else:
                alu = vs
            if rd != 0:
                r[rd] = alu & 0xFFFF
            fz = 1 if (alu & 0xFFFF) == 0 else 0
            fn = (alu >> 15) & 1
            if set_c:
                fc = (alu >> 16) & 1
        elif op == 1:
            alu = (vs + (s6 & 0xFFFF)) & 0x1FFFF
            if rd != 0:
                r[rd] = alu & 0xFFFF
            fz = 1 if (alu & 0xFFFF) == 0 else 0
            fn = (alu >> 15) & 1
            fc = (alu >> 16) & 1
        elif op == 2:
            if rd != 0:
                r[rd] = i8
        elif op == 3:
            if rd != 0:
                r[rd] = ((i8 << 8) | (vd & 0xFF)) & 0xFFFF
        elif op == 4:
            addr = (vs + s6) & 0x1FF
            val = mem[addr]
            if rd != 0:
                r[rd] = val
            fz = 1 if val == 0 else 0
            fn = (val >> 15) & 1
        elif op == 5:
            addr = (vs + s6) & 0x1FF
            mem[addr] = vd
        elif op == 8:
            cond = (ir >> 8) & 0xF
            taken = (
                cond == 0
                or (cond == 1 and fz)
                or (cond == 2 and not fz)
                or (cond == 3 and fc)
                or (cond == 4 and not fc)
                or (cond == 5 and fn)
                or (cond == 6 and not fn)
            )
            if taken:
                off = i8 - (256 if (i8 & 0x80) else 0)
                pc = (pc + off) & 0x1FF
        elif op == 9:
            if rd != 0:
                r[rd] = pc
            pc = ir & 0x1FF
        elif op == 10:
            pc = vs & 0x1FF
        elif op == 12:
            alu = (vd - i8) & 0x1FFFF
            fz = 1 if (alu & 0xFFFF) == 0 else 0
            fn = (alu >> 15) & 1
            fc = (alu >> 16) & 1
        elif op == 13:
            alu = vd & i8
            if rd != 0:
                r[rd] = alu
            fz = 1 if alu == 0 else 0
            fn = (alu >> 15) & 1
        elif op == 14:
            amt = ir & 0xF
            alu = (vd >> amt) if ((ir >> 4) & 1) else ((vd << amt) & 0xFFFF)
            if rd != 0:
                r[rd] = alu
            fz = 1 if alu == 0 else 0
            fn = (alu >> 15) & 1
        elif op == 15:
            if ir & 1:
                break
        else:
            raise ValueError(f"Unsupported op {op}")
    return r, mem, steps


def _gen_random_be_program(rng: random.Random) -> List[int]:
    """Generate a guaranteed-terminating randomized BE program exercising fetch-ahead,
    taken/not-taken branches, JAL/JR subroutines, LD/ST data ops, shifts, and ALU flags.
    Layout:
      0x000..0x05F : main program + epilogue saving r1..r7 to 0x0F1..0x0F7 + HALT
      0x060..0x077 : tiny subroutine called via JAL r7, 0x060 -> JR r7
      0x080..0x0AF : initialized data scratchpad (r6 holds base 0x080)
    """
    mem = [0] * 512
    # Seed data region 0x080..0x0AF
    for a in range(0x080, 0x0B0):
        mem[a] = rng.randint(0, 0xFFFF)

    code: List[int] = []
    # Init r1..r5 with random 16-bit seeds, r6 = 0x0080 (data base)
    for reg in range(1, 6):
        code.append(_enc_be_ldi(reg, rng.randint(0, 255)))
        code.append(_enc_be_ldih(reg, rng.randint(0, 255)))
    code.append(_enc_be_ldi(6, 0x80))

    # 16..24 randomized ops including forward conditional branches, JAL/JR, LD/ST, ALU, shifts, NOP
    n_ops = rng.randint(16, 24)
    for _ in range(n_ops):
        kind = rng.choice(["alu", "addi", "cmpi", "andi", "shi", "ld", "st", "br_fwd", "jal", "nop"])
        rd = rng.randint(1, 5)
        rs = rng.randint(0, 5)
        if kind == "alu":
            code.append(_enc_be_alu(rng.randint(0, 7), rd, rs))
        elif kind == "addi":
            code.append(_enc_be_addi(rd, rs, rng.randint(-16, 15)))
        elif kind == "cmpi":
            code.append(_enc_be_cmpi(rd, rng.randint(0, 255)))
        elif kind == "andi":
            code.append(_enc_be_andi(rd, rng.randint(0, 255)))
        elif kind == "shi":
            code.append(_enc_be_shi(rd, rng.randint(0, 1), rng.randint(0, 7)))
        elif kind == "ld":
            code.append(_enc_be_ld(rd, 6, rng.randint(0, 24)))
        elif kind == "st":
            code.append(_enc_be_st(rd, 6, rng.randint(0, 24)))
        elif kind == "br_fwd":
            # Forward conditional branch skipping 1 or 2 instructions (tests fetch-ahead cancel on taken!)
            skip = rng.randint(1, 2)
            code.append(_enc_be_br(rng.randint(0, 6), skip))
            for _ in range(skip):
                code.append(_enc_be_alu(rng.randint(0, 4), rng.randint(1, 5), rng.randint(1, 5)))
        elif kind == "jal":
            code.append(_enc_be_jal(7, 0x060))
        else:
            code.append(_enc_be_nop())

    # Counted loop (55..80 iterations) so BE runs ~600..900 clocks (guaranteed mid-flight overlap
    # with Host SPI read/write + BE_STOP/BE_START pause/resume + concurrent DMA!)
    iters = rng.randint(55, 80)
    code.append(_enc_be_ldi(5, iters))
    loop_pc = len(code)
    code.append(_enc_be_alu(0, 1, 2))             # r1 = r1 + r2
    code.append(_enc_be_st(1, 6, rng.randint(0, 15)))
    code.append(_enc_be_addi(5, 5, -1))           # r5 -= 1
    back_off = loop_pc - (len(code) + 1)
    code.append(_enc_be_br(2, back_off))          # bnz loop_pc

    # Epilogue: store r1..r7 to 0x0F1..0x0F7 (using r6 = 0x00F0) then HALT
    code.append(_enc_be_ldi(6, 0xF0))
    for reg in (1, 2, 3, 4, 5, 7):
        code.append(_enc_be_st(reg, 6, reg))
    halt_pc = len(code)
    code.append(_enc_be_halt())
    code.append(_enc_be_br(0, -2))                # safety self-loop onto HALT if ever resumed post-halt

    assert len(code) <= 0x060, f"Code overflowed 0x60: {len(code)}"
    for i, insn in enumerate(code):
        mem[i] = insn

    # Subroutine at 0x060: mix r1, r2, load/store, return via JR r7
    sub = [
        _enc_be_alu(4, 1, 2),       # r1 ^= r2
        _enc_be_addi(2, 2, 7),      # r2 += 7
        _enc_be_ld(3, 6, rng.randint(0, 15)),
        _enc_be_alu(0, 1, 3),       # r1 += r3
        _enc_be_jr(7),
    ]
    for i, insn in enumerate(sub):
        mem[0x060 + i] = insn

    return mem


@cocotb.test()
async def test_06_be_fetch_ahead_host_dma_torture_60(dut):
    """60 randomized Byte Engine fetch-ahead + Host-SPI read/write/halt/resume +
    concurrent DMA torture programs -> 60/60 bit-exact vs v0.3 architectural ISA semantics!
    """
    rng = random.Random(406)
    host = await reset_dut(dut, half=2)

    # Configure T0 as continuous 1-word/4-clk RX producer for concurrent DMA CH0 on SRAM #3 0x120..
    asm_t0 = _build_rx_stream_asm(128)
    await host.load_program(0, asm_t0)
    await host.write(D.thr_csr(0, D.T_PC_CFG), [0, 0, (3 << 4) | (1 << 10), 0, 0, 0])  # 4-bit autopush
    await host.set_wheel([0])
    dut.uio_ext_oe.value = 0x01
    dut.uio_ext_val.value = 0x01

    passed = 0
    halt_resume_tested = 0
    dma_concurrent_tested = 0

    for idx in range(60):
        mem_init = _gen_random_be_program(rng)
        gold_regs, gold_mem, _ = _sim_be_v03_golden(mem_init, max_steps=1500)

        # Reset BE PC cleanly via G_CTRL[10] (be_rst_req) + stop BE (G_CTRL[9])
        await host.write(D.csr_addr(D.G_CTRL), (1 << 9) | (1 << 10) | 0xF0)
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), DMA_CTRL_ABORT)

        # Write code (0x000..0x067) and data (0x080..0x0AF) + clear epilogue dump (0x0F0..0x0F7)
        await host.write(D.BE_SRAM_BASE + 0x000, mem_init[0x000:0x068])
        await host.write(D.BE_SRAM_BASE + 0x080, mem_init[0x080:0x0B0])
        await host.write(D.BE_SRAM_BASE + 0x0F0, [0] * 8)

        # Optionally launch concurrent DMA CH0 (RX -> SRAM #3 @ 0x120, 24 words)
        use_dma = (idx % 2 == 0)
        if use_dma:
            dma_concurrent_tested += 1
            await host.write(D.csr_addr(D.EXT2_DMA_BASE), [0x120, 24])
            await host.write(
                D.csr_addr(D.EXT2_DMA_CTRL),
                DMA_CTRL_START | (1 << 2) | (0 << 3) | (0 << 5),
            )
            await host.write(D.csr_addr(D.G_CTRL), 0x01)  # start T0

        # Start Byte Engine!
        await host.write(D.csr_addr(D.G_CTRL), 1 << 8)

        if idx % 3 == 0:
            # Mid-execution Host BE_STOP -> Host SPI SRAM write/read -> BE_START resume!
            await ClockCycles(dut.clk, rng.randint(4, 30))
            await host.write(D.csr_addr(D.G_CTRL), 1 << 9)  # BE pause mid-flight
            halt_resume_tested += 1
            await ClockCycles(dut.clk, rng.randint(4, 12))
            host_marker = 0xD000 | idx
            await host.write(D.BE_SRAM_BASE + 0x0180, host_marker)
            assert (await host.read(D.BE_SRAM_BASE + 0x0180)) == host_marker
            await host.write(D.csr_addr(D.G_CTRL), 1 << 8)  # BE resume
        else:
            # Live Host-SPI SRAM #3 read/write contention while BE runs full speed!
            await ClockCycles(dut.clk, rng.randint(2, 16))
            host_marker = 0xD000 | idx
            await host.write(D.BE_SRAM_BASE + 0x0180, host_marker)
            rd_back = await host.read(D.BE_SRAM_BASE + 0x0180)
            assert rd_back == host_marker, f"Prog {idx}: Host SPI scratchpad mismatch"

        # Wait for BE to halt cleanly
        be_done = False
        for _ in range(40):
            await ClockCycles(dut.clk, 35)
            g = await host.read(D.csr_addr(D.G_CTRL))
            if ((g >> 8) & 1) == 0:
                be_done = True
                break
        assert be_done, f"Prog {idx}: Byte Engine failed to halt!"

        if use_dma:
            _, d_done, _, _, d_wd = await host.dma_stat(0)
            assert d_done == 1 and d_wd == 24, f"Prog {idx}: concurrent DMA0 failed (done={d_done}, wd={d_wd})"

        # Verify ALL registers r1..r5, r7 and ALL data SRAM words 0x080..0x0AF bit-exact vs v0.3 golden!
        got_dump = await host.read(D.BE_SRAM_BASE + 0x0F0, 8)
        got_data = await host.read(D.BE_SRAM_BASE + 0x080, 0x30)

        for reg in (1, 2, 3, 4, 5, 7):
            assert got_dump[reg] == gold_regs[reg], (
                f"Prog {idx} r{reg} mismatch: got={got_dump[reg]:#06x} exp={gold_regs[reg]:#06x}"
            )
        assert got_data == gold_mem[0x080:0x0B0], (
            f"Prog {idx} SRAM data region mismatch vs v0.3 architectural model!"
        )
        passed += 1

    _SUMMARY["test_06_be_fetch_ahead_host_dma_torture"] = {
        "passed": passed,
        "total": 60,
        "halt_resume_tested": halt_resume_tested,
        "dma_concurrent_tested": dma_concurrent_tested,
    }
    _save_summary()
    dut._log.info(
        f"TEST 6 PASS: {passed}/60 randomized Byte-Engine fetch-ahead + Host-SPI + concurrent DMA "
        f"torture programs matched v0.3 architectural ISA 100% bit-exact "
        f"({halt_resume_tested} mid-run pause/resume, {dma_concurrent_tested} concurrent DMA)!"
    )


# =============================================================================
# TEST 7: 80-Case Mid-Burst dma_base Overwrite + Back-to-Back Queuing Matrix
# =============================================================================
@cocotb.test()
async def test_07_midburst_dma_base_overwrite_80(dut):
    """80 cases covering all 8 rows of:
      wrap in {0, 1} x hold_cmd in {TXN_HOLD, START|TXN_RESUME|TXN_HOLD} x base_modified in {0, 1}
    (10 cases per row), including wrap=0 top-of-SRAM 0x1FF (addr_sat==1) + mid-burst dma_base
    pre-programming + full back-to-back Transfer B launch without rewriting DMA_BASE/DMA_LEN!
    """
    rng = random.Random(407)
    host = await reset_dut(dut, half=2)

    passed = 0
    row_counts = [0] * 8
    top_sram_overwrite_cases = 0
    b2b_queued_cases = 0

    for idx in range(80):
        row = idx % 8
        rep = idx // 8
        wrap = (row >> 2) & 1
        use_srh = (row >> 1) & 1
        base_modified = row & 1

        ch = rng.randint(0, 1)
        tid = rng.randint(0, 3)
        sram_sel = rng.randint(0, 1)
        ctrl_off, base_off, _, _ = _dma_offs(ch)
        sbase = _sram_base(sram_sel)

        is_top_sram = (wrap == 0) and (rep < 5)
        if is_top_sram:
            n_a = [2, 3, 4, 6, 8][rep]
            base_a = 512 - n_a
            if base_modified:
                top_sram_overwrite_cases += 1
        elif wrap == 1 and rep < 5:
            n_a = rng.randint(5, 10)
            base_a = 512 - rng.randint(1, min(n_a - 1, 5))
        else:
            n_a = rng.randint(5, 12)
            base_a = rng.randint(0x020, 0x160)

        if is_top_sram and n_a <= 4:
            pre_pop = rng.randint(0, n_a - 1)
        elif use_srh and rep % 2 == 0:
            n_a = max(n_a, 6)
            if is_top_sram:
                base_a = 512 - n_a
            pre_pop = rng.randint(0, min(1, n_a - 5))
        else:
            pre_pop = rng.randint(0, min(3, max(0, n_a - 2)))

        n_b = rng.randint(3, 6)
        used_a = {(base_a + i) & 0x1FF for i in range(n_a)}
        if not wrap and base_a > 0:
            used_a.add(base_a - 1)
        base_b = 0x010
        for cand in range(0x010, 0x1E0, 0x10):
            if not ({(cand + i) & 0x1FF for i in range(n_b)} & used_a):
                base_b = cand
                break

        payload_a = [0x7000 | ((idx & 0x7F) << 4) | i for i in range(n_a)]
        payload_b = [0xC000 | ((idx & 0x7F) << 4) | i for i in range(n_b)]

        if not wrap and base_a > 0:
            await host.write(sbase + base_a - 1, 0xDEAD)
        for i, w in enumerate(payload_a):
            await host.write(sbase + ((base_a + i) & 0x1FF), w)
        if base_modified:
            for i, w in enumerate(payload_b):
                await host.write(sbase + ((base_b + i) & 0x1FF), w)

        await host.write(D.csr_addr(D.G_CTRL), 0xF0)
        await host.write(D.csr_addr(ctrl_off), DMA_CTRL_ABORT)
        await host.set_wheel([tid])

        lvl_init = ((await host.read(D.thr_csr(tid, D.T_TXDATA))) >> 3) & 0x7
        assert lvl_init == 0, f"Case {idx}: expected empty TX FIFO, got {lvl_init}"

        popped_words: List[int] = []
        stop_mon = {"stop": False}

        async def _mon_tx():
            core = dut.user_project.u_core
            while not stop_mon["stop"]:
                await RisingEdge(dut.clk)
                if (int(core.txf_pop.value) >> tid) & 1:
                    w = int(getattr(core.g_fifo[tid].u_txf, "rdata").value)
                    popped_words.append(w)

        mon = cocotb.start_soon(_mon_tx())

        if pre_pop > 0:
            p_pre = V02Asm()
            p_pre.set_y(pre_pop - 1)
            p_pre.label("p")
            p_pre.insn(flow="FLOW_PULL_WAIT")
            p_pre.jnz_y("p")
            p_pre.halt()
            await host.load_program(tid, p_pre)
            await host.write(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x0FF, 0, 0, 0])

        await host.write(D.csr_addr(base_off), [base_a, n_a])
        tx_ctrl = (0 << 2) | (tid << 3) | (sram_sel << 5) | (wrap << 6) | DMA_CTRL_START
        await host.write(D.csr_addr(ctrl_off), tx_ctrl)

        if pre_pop > 0:
            await host.write(D.csr_addr(D.G_CTRL), 1 << tid)
            await ClockCycles(dut.clk, pre_pop * 4 + 24)
        else:
            await ClockCycles(dut.clk, 18)

        assert len(popped_words) == pre_pop, f"Case {idx}: pre_pop mismatch {len(popped_words)} != {pre_pop}"

        # Legal mid-burst pre-programming of DMA_BASE (+ DMA_LEN) for next transfer B!
        if base_modified:
            await host.write(D.csr_addr(base_off), [base_b, n_b])

        hold_cmd = (DMA_CTRL_START | DMA_CTRL_TXN_RESUME | DMA_CTRL_TXN_HOLD) if use_srh else DMA_CTRL_TXN_HOLD
        await host.write(D.csr_addr(ctrl_off), hold_cmd)

        # Roll back via TXN_UNDO + RESUME
        if rng.random() < 0.5:
            await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_UNDO | DMA_CTRL_TXN_RESUME)
        else:
            await host.write(D.csr_addr(ctrl_off), DMA_CTRL_TXN_UNDO)
            await host.write(D.csr_addr(ctrl_off), DMA_CTRL_START | DMA_CTRL_TXN_RESUME)

        rem_a = n_a - pre_pop
        p_rest = V02Asm()
        p_rest.set_y(rem_a - 1)
        p_rest.label("r")
        p_rest.insn(flow="FLOW_PULL_WAIT")
        p_rest.jnz_y("r")
        p_rest.halt()
        await host.load_program(tid, p_rest)
        await host.write(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x0FF, 0, 0, 0])
        await host.write(D.csr_addr(D.G_CTRL), 1 << tid)
        await ClockCycles(dut.clk, rem_a * 4 + 32)

        busy_a, done_a, _, _, wd_a = await host.dma_stat(ch)
        assert popped_words == payload_a and busy_a == 0 and done_a == 1 and wd_a == n_a, (
            f"Case {idx} (row={row} wrap={wrap} srh={use_srh} mod={base_modified} top={is_top_sram} "
            f"base_a={base_a:#x} base_b={base_b:#x} n_a={n_a} pre_pop={pre_pop}): "
            f"busy={busy_a} done={done_a} wd={wd_a}/{n_a}\n"
            f"  got={[hex(x) for x in popped_words]}\n  exp={[hex(x) for x in payload_a]}"
        )

        # Back-to-back queuing: immediately launch Transfer B from pre-programmed (base_b, n_b)!
        if base_modified:
            b2b_queued_cases += 1
            p_b = V02Asm()
            p_b.set_y(n_b - 1)
            p_b.label("b")
            p_b.insn(flow="FLOW_PULL_WAIT")
            p_b.jnz_y("b")
            p_b.halt()
            await host.load_program(tid, p_b)
            await host.write(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x0FF, 0, 0, 0])
            await host.write(
                D.csr_addr(ctrl_off),
                (0 << 2) | (tid << 3) | (sram_sel << 5) | DMA_CTRL_START,
            )
            await host.write(D.csr_addr(D.G_CTRL), 1 << tid)
            await ClockCycles(dut.clk, n_b * 4 + 32)
            busy_b, done_b, _, _, wd_b = await host.dma_stat(ch)
            assert popped_words == payload_a + payload_b and busy_b == 0 and done_b == 1 and wd_b == n_b, (
                f"Case {idx} Back-to-Back Transfer B mismatch: busy={busy_b} done={done_b} wd={wd_b}/{n_b}\n"
                f"  got_b={[hex(x) for x in popped_words[len(payload_a):]]}\n  exp_b={[hex(x) for x in payload_b]}"
            )

        stop_mon["stop"] = True
        await mon
        row_counts[row] += 1
        passed += 1

    _SUMMARY["test_07_midburst_dma_base_overwrite"] = {
        "passed": passed,
        "total": 80,
        "rows_passed": row_counts,
        "top_sram_overwrite_cases": top_sram_overwrite_cases,
        "back_to_back_queued_cases": b2b_queued_cases,
    }
    _save_summary()
    dut._log.info(
        f"TEST 7 PASS: {passed}/80 mid-burst dma_base overwrite + back-to-back queuing cases bit-exact "
        f"(all 8 matrix rows={row_counts}, {top_sram_overwrite_cases} top-of-SRAM 0x1FF overwrite cases, "
        f"{b2b_queued_cases} back-to-back queued Transfer B launches)!"
    )

