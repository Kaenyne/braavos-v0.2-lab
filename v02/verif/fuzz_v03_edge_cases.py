#!/usr/bin/env python3
"""Track 11C Part 1: Full-Chip Black-Box Corner-Case Chaos Fuzzer for BRAAVOS v0.3.1 (6a3d276).

Runs 5 nasty black-box stress classes against unmodified live iverilog RTL
(v02/rtl/ + src/ + behavioral IHP 512x16 SRAM macros):
  1. Mid-flight G_CTRL Stop/Restart + Dynamic TDM Wheel Hot-Switch Storm (6 seeds)
  2. Simultaneous TCAM Trap + FLOW_RPT Rollback + Ext3 Auto-Fuzzer Collision Storm + RLE LA (6 seeds)
  3. braavos_pair Corner-Transition Fuzzing + T2/T3 Isolation (6 seeds)
  4. Live Ext1 Mode Switching + 4-Master SRAM #3 Contention Storm + BE Golden Model (6 seeds)
  5. Randomized 10-30 Mbps Native Manchester DPLL Sweep (25 randomized configs)

Saves structured JSON report to /tmp/wave11_chaos_ood/edge_case_chaos_results.json.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

REPO_ROOT = Path(__file__).resolve().parents[2]
V02_DIR = REPO_ROOT / "v02"
V02_RTL = V02_DIR / "rtl"
V01_SRC = REPO_ROOT / "src"
SRAM_DIR = REPO_ROOT / "test" / "sram_model"
SW_DIR = V02_DIR / "sw"
SPEC_DIR = V02_DIR / "spec"
VERIF_DIR = V02_DIR / "verif"
TB_V = V02_DIR / "test" / "tb_v02.v"

for _p in (str(SW_DIR), str(SPEC_DIR), str(VERIF_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm, assemble  # noqa: E402
from fuzz_v02_soc import BeAsm, ByteEngineModel  # noqa: E402


# =============================================================================
# Helper: Manchester continuous-time waveform generator (60 MHz quantized)
# =============================================================================
def build_manchester_60m(
    words_16: Sequence[int],
    rate_mbps: float,
    drift_frac: float,
    phi0_clks: float,
) -> List[Tuple[int, int]]:
    """Generate 60 MHz sampled IEEE 802.3 differential Manchester (bit b -> first=~b, second=b).

    Samples continuous-time waveform with bit period T_bit = 60.0 / (rate_mbps * (1 + drift_frac))
    at integer clock instants n = 0, 1, 2, ... starting at phase offset phi0_clks in [0, 1).
    """
    eff_rate = rate_mbps * (1.0 + drift_frac)
    t_bit = 60.0 / eff_rate
    bits = [(w >> (15 - i)) & 1 for w in words_16 for i in range(16)]
    total_time = len(bits) * t_bit
    samples: List[Tuple[int, int]] = []
    n = 0
    while True:
        t = n + phi0_clks
        if t >= total_time:
            break
        bit_idx = int(t / t_bit)
        if bit_idx >= len(bits):
            break
        frac = (t - bit_idx * t_bit) / t_bit
        b = bits[bit_idx]
        val = (1 - b) if frac < 0.5 else b
        samples.append((val, 1 - val))
        n += 1
    return samples


# =============================================================================
# Cocotb Live RTL Execution
# =============================================================================
if os.environ.get("CHAOS_FUZZ_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    SCK, CSN, MOSI = 7, 6, 5
    MISO = 7

    class FastHost:
        def __init__(self, dut, half: int = 4):
            self.dut = dut
            self.half = half
            self.ui = 1 << CSN
            dut.ui_in.value = self.ui

        def set_ui_proto(self, mask5: int) -> None:
            self.ui = (self.ui & 0xE0) | (mask5 & 0x1F)
            self.dut.ui_in.value = self.ui

        def _set(self, bit: int, val: int) -> None:
            if val:
                self.ui |= 1 << bit
            else:
                self.ui &= ~(1 << bit)
            self.dut.ui_in.value = self.ui

        async def xfer(self, data: bytes) -> List[int]:
            clk = self.dut.clk
            out: List[int] = []
            self._set(CSN, 0)
            try:
                await ClockCycles(clk, self.half)
                for byte in data:
                    rx = 0
                    for i in range(7, -1, -1):
                        self._set(MOSI, (byte >> i) & 1)
                        await ClockCycles(clk, self.half)
                        v_str = str(self.dut.uo_out.value)
                        if "x" in v_str.lower() or "z" in v_str.lower():
                            raise RuntimeError(f"X/Z on uo_out={v_str} during SPI xfer frame={data.hex()} (MISO={v_str[0]})")
                        rx = (rx << 1) | ((int(v_str, 2) >> MISO) & 1)
                        self._set(SCK, 1)
                        await ClockCycles(clk, self.half)
                        self._set(SCK, 0)
                    out.append(rx)
                await ClockCycles(clk, self.half)
            finally:
                self._set(SCK, 0)
                self._set(CSN, 1)
                await ClockCycles(clk, self.half)
            return out

        async def write(self, addr: int, words) -> None:
            await self.xfer(L.encode_write_frame(addr, words))

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n))
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

        async def set_wheel(self, slots: Sequence[Optional[int]]) -> None:
            tdm_cfg, w0, w1 = D.pack_wheel(list(slots))
            await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
            await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        async def load_prog(self, tid: int, words32: Sequence[int]) -> None:
            u16: List[int] = []
            for w in words32:
                u16.append(w & 0xFFFF)
                u16.append((w >> 16) & 0xFFFF)
            await self.write(D.code_addr_lo(tid, 0), u16)

    async def hard_reset(dut, host: FastHost) -> None:
        dut.ena.value = 1
        host.ui = 1 << CSN
        dut.ui_in.value = host.ui
        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 6)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 4)

    # -------------------------------------------------------------------------
    # CLASS 1: Mid-flight G_CTRL Stop/Restart + Dynamic TDM Wheel Hot-Switch Storm
    # -------------------------------------------------------------------------
    def _build_class1_thread_prog(
        tid: int,
        n_words: int,
        dly: int,
        rpt_body_len: int,
        use_wait: bool,
        bit_pattern: int,
    ) -> Tuple[List[int], List[int]]:
        """Build a timing-invariant deterministic VLIW thread program combining
        FLOW_RPT, FLOW_WAIT, dly>0, TX FIFO pull/shift, and RX FIFO autopush.

        Lane 0 reads ui_in[0] (constant 1). So RX_SAMP_L0 shifts in 1 and RX_SAMP_L0_INV
        shifts in 0, producing exact timing-invariant 16-bit words into RX FIFO while
        exercising TX FIFO pull, FLOW_RPT, FLOW_WAIT, and dly>0 across wheel switches!
        """
        # Create a 16-bit word formed by rpt_body_len instructions repeated 16/rpt_body_len times
        # rpt_body_len in {1, 2}:
        #   if 1: 16x of RX_SAMP_L0 (0xFFFF) or RX_SAMP_L0_INV (0x0000) -> wait, vary per word!
        #   Even better: use 2 words per outer iteration: word A (via rpt 2, 8 -> 0xAAAA or 0x5555)
        #   and word B (via rpt 1, 16 -> 0xFFFF or 0x0000), or alternate using X counter!
        asm = V02Asm()
        asm.set_x(n_words - 1)
        asm.label("outer")
        if use_wait:
            # Wait for ui_in[0] == 1 (always met when external ui_in[0]=1, or blocks when cleared!)
            asm.wait("WM_PIN_1", 0, tx="TX_PULL", dly=dly)
        else:
            asm.insn(flow="FLOW_PULL_WAIT", dly=dly)
        # Build a 16-bit word using FLOW_RPT + TX_TSR + RX_SAMP_L0/INV + dly
        if rpt_body_len == 2:
            if bit_pattern & 1:
                asm.rpt(2, 8)
                asm.insn(tx="TX_TSR", rx="RX_SAMP_L0", dly=dly)
                asm.insn(tx="TX_TSR", rx="RX_SAMP_L0_INV", dly=0)
                exp_w = 0xAAAA
            else:
                asm.rpt(2, 8)
                asm.insn(tx="TX_TSR", rx="RX_SAMP_L0_INV", dly=0)
                asm.insn(tx="TX_TSR", rx="RX_SAMP_L0", dly=dly)
                exp_w = 0x5555
        else:
            if bit_pattern & 1:
                asm.rpt(1, 16)
                asm.insn(tx="TX_TSR", rx="RX_SAMP_L0", dly=dly)
                exp_w = 0xFFFF
            else:
                asm.rpt(1, 16)
                asm.insn(tx="TX_TSR", rx="RX_SAMP_L0_INV", dly=dly)
                exp_w = 0x0000
        asm.jnz_x("outer")
        asm.set_y(0x100 + tid)
        asm.halt()
        return asm.assemble(), [exp_w] * n_words

    async def run_class1_seed(dut, host: FastHost, seed: int) -> Dict[str, Any]:
        rng = random.Random(seed)
        await hard_reset(dut, host)
        # ui_in[0] = 1 (lane 0 input source = 8 -> ui_in[0])
        host.set_ui_proto(0x01)
        await ClockCycles(dut.clk, 4)

        n_words = 3  # fits cleanly inside 4-entry TX & RX FIFOs without overflow!
        progs: Dict[int, List[int]] = {}
        exp_rx: Dict[int, List[int]] = {}
        tx_words: Dict[int, List[int]] = {}
        dlys: Dict[int, int] = {}

        for tid in range(4):
            dly = rng.randint(1, 3)
            rpt_bl = rng.choice([1, 2])
            use_wait = rng.choice([True, False])
            pat = rng.randint(0, 1)
            prog, exp_w = _build_class1_thread_prog(tid, n_words, dly, rpt_bl, use_wait, pat)
            progs[tid] = prog
            exp_rx[tid] = exp_w
            dlys[tid] = dly
            tx_words[tid] = [rng.randint(0, 0xFFFF) for _ in range(n_words)]

            await host.load_prog(tid, prog)
            await host.write(D.thr_csr(tid, D.T_PC_CFG), 0)
            await host.write(D.thr_csr(tid, D.T_DIV), rng.randint(0, 1))
            # 16-bit TX & RX, MSB-first, autopush=1
            await host.write(D.thr_csr(tid, D.T_SHIFT), 15 | (15 << 4) | (1 << 10))
            await host.write(D.thr_csr(tid, D.T_LANECFG), (1 << 8))  # L0 oe=1
            # Lane 0 input = ui_in[0] (index 16 in pin_fe src_vec = {dpll_in, 3'd0, ui_s2[4:0], 2'd0, uo_obs_r, uio_s2})
            await host.write(D.thr_csr(tid, D.T_LANEIN0), 16)
            await host.write(D.csr_addr(D.PINSEL_BASE + tid), D.pinsel_val(1, tid, 0))
            for w in tx_words[tid]:
                await host.write(D.thr_csr(tid, D.T_TXDATA), w)

        # Start all 4 threads on [0, 1, 2, 3]
        await host.set_wheel([0, 1, 2, 3])
        await host.write(D.csr_addr(D.G_CTRL), 0x0F)
        await ClockCycles(dut.clk, rng.randint(12, 28))

        # Abruptly halt a random subset (1 or 2 threads) mid-flight via G_CTRL
        stop_cnt = rng.choice([1, 2])
        stop_tids = sorted(rng.sample([0, 1, 2, 3], stop_cnt))
        surv_tids = [t for t in range(4) if t not in stop_tids]
        stop_mask = sum(1 << t for t in stop_tids)
        await host.write(D.csr_addr(D.G_CTRL), stop_mask << 4)

        # Dynamic TDM Wheel Hot-Switch Storm while surviving threads run mid-flight!
        # Required sequence: [0,1,2,3] -> [0,1,0,2,0,1,0,3] -> [0,0,0,0] -> [0,1,2] -> [0,1,2,3]
        wheel_seq = [
            [0, 1, 0, 2, 0, 1, 0, 3],
            [0, 0, 0, 0],
            [0, 1, 2],
            [0, 1, 2, 3],
        ]
        for wslots in wheel_seq:
            await host.set_wheel(wslots)
            await ClockCycles(dut.clk, rng.randint(15, 35))

        # Wait for surviving threads to finish cleanly
        for _ in range(80):
            await ClockCycles(dut.clk, 20)
            all_surv_done = True
            for t in surv_tids:
                c = await host.read(D.thr_csr(t, D.T_CTRL))
                if not (c & 0x2):
                    all_surv_done = False
                    break
            if all_surv_done:
                break

        errors: List[str] = []
        for t in surv_tids:
            c = await host.read(D.thr_csr(t, D.T_CTRL))
            yreg = await host.read(D.thr_csr(t, D.T_YREG))
            if not (c & 0x2):
                errors.append(f"Surviving T{t} hung/deadlocked (T_CTRL=0x{c:04X})")
            elif (c & 0x80):
                errors.append(f"Surviving T{t} unexpected trap (T_CTRL=0x{c:04X})")
            elif yreg != (0x100 + t):
                errors.append(f"Surviving T{t} Y reg corrupted: 0x{yreg:04X} != 0x{0x100+t:04X}")
            else:
                got = [await host.read(D.thr_csr(t, D.T_RXDATA)) for _ in range(n_words)]
                if got != exp_rx[t]:
                    errors.append(f"Surviving T{t} RX corrupted: {[hex(x) for x in got]} != {[hex(x) for x in exp_rx[t]]}")

        # Now reset PCs/FIFOs for stopped threads and restart them cleanly!
        for t in stop_tids:
            # Verify stopped thread is genuinely stopped
            c = await host.read(D.thr_csr(t, D.T_CTRL))
            if c & 0x1:
                errors.append(f"Stopped T{t} still running (T_CTRL=0x{c:04X})")
            # Check remaining TX FIFO level and top up to n_words so restart has exact words
            lvls = await host.read(D.thr_csr(t, D.T_TXDATA))
            tx_lvl = (lvls >> 3) & 0x7
            need = max(0, n_words - tx_lvl)
            for _ in range(need):
                await host.write(D.thr_csr(t, D.T_TXDATA), rng.randint(0, 0xFFFF))
            await host.write(D.thr_csr(t, D.T_PC_CFG), 0)

        # Restart stopped threads & switch wheel once more mid-recovery
        await host.write(D.csr_addr(D.G_CTRL), stop_mask)
        await ClockCycles(dut.clk, rng.randint(10, 25))
        await host.set_wheel([0, 1, 0, 2, 0, 1, 0, 3])
        await ClockCycles(dut.clk, rng.randint(20, 40))
        await host.set_wheel([0, 1, 2, 3])

        for _ in range(80):
            await ClockCycles(dut.clk, 20)
            if all([(await host.read(D.thr_csr(t, D.T_CTRL))) & 0x2 for t in stop_tids]):
                break

        for t in stop_tids:
            c = await host.read(D.thr_csr(t, D.T_CTRL))
            yreg = await host.read(D.thr_csr(t, D.T_YREG))
            if not (c & 0x2):
                errors.append(f"Restarted T{t} hung/deadlocked (T_CTRL=0x{c:04X})")
            elif yreg != (0x100 + t):
                errors.append(f"Restarted T{t} Y reg mismatch: 0x{yreg:04X} != 0x{0x100+t:04X}")
            else:
                got = [await host.read(D.thr_csr(t, D.T_RXDATA)) for _ in range(n_words)]
                if got != exp_rx[t]:
                    errors.append(f"Restarted T{t} RX mismatch: {[hex(x) for x in got]} != {[hex(x) for x in exp_rx[t]]}")

        # Bonus corner probe: hot-restart via single G_CTRL write (g_start while thread is actively running in Turbo [0,0,0,0]!)
        # Probe whether an in-flight ID/EX instruction leaks across hot-restart!
        probe_asm = V02Asm()
        probe_asm.set_x(0x0A5)        # PC 0
        probe_asm.set_y(0x000)        # PC 1
        probe_asm.label("spin")
        probe_asm.insn(rx="RX_SAMP_L0")  # PC 2
        probe_asm.jmp("spin")            # PC 3 -> sets Y=0 never reached, wait let's put a sentinel!
        # Better hot-restart leak detector:
        # PC 0: set_x 0x333
        # PC 1: wait_60 120 (stalls cleanly after restart unless stale insn sets Y or pushes RX!)
        # Actually, let's have PC 0..2 clear/set X=1, then spin pushing 0xAAAA at PC 4..5;
        # after hot-restart while running, we check if T0 cleanly restarts at PC 0 and completes exact expected count!
        p2 = V02Asm()
        p2.set_y(0x222)             # PC 0
        p2.rpt(1, 16)               # PC 1
        p2.insn(rx="RX_SAMP_L0")    # PC 2 -> pushes 0xFFFF
        p2.rpt(1, 16)               # PC 3
        p2.insn(rx="RX_SAMP_L0_INV")# PC 4 -> pushes 0x0000
        p2.halt()                   # PC 5
        await host.write(D.csr_addr(D.G_CTRL), 0xF0)
        await host.set_wheel([0, 0, 0, 0])
        await host.load_prog(0, p2.assemble())
        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_DIV), 2)
        await host.write(D.thr_csr(0, D.T_SHIFT), 15 | (15 << 4) | (1 << 10))
        await host.write(D.csr_addr(D.G_CTRL), 0x01)
        await ClockCycles(dut.clk, rng.randint(5, 18))
        # Hot-restart T0 WITHOUT stopping first! (g_start[0]=1 while t_running[0]==1)
        await host.write(D.csr_addr(D.G_CTRL), 0x01)
        for _ in range(30):
            await ClockCycles(dut.clk, 15)
            if (await host.read(D.thr_csr(0, D.T_CTRL))) & 0x2:
                break
        hot_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
        hot_lvls = await host.read(D.thr_csr(0, D.T_TXDATA))
        hot_rx_lvl = hot_lvls & 0x7
        hot_restart_note = None
        try:
            hot_got = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(hot_rx_lvl)]
            if not (hot_ctrl & 0x2) or hot_got != [0xFFFF, 0x0000]:
                hot_restart_note = (
                    f"Hot-restart-while-running (g_start[0] while t_running[0]==1) anomaly: "
                    f"T_CTRL=0x{hot_ctrl:04X}, rx_lvl={hot_rx_lvl}, got={[hex(x) for x in hot_got]} != [0xffff, 0x0]"
                )
                errors.append(hot_restart_note)
        except Exception as exc:
            hot_restart_note = (
                f"Hot-restart-while-running (g_start[0] while t_running[0]==1) X/Z FAULT: "
                f"T_CTRL=0x{hot_ctrl:04X}, T_TXDATA_lvls=0x{hot_lvls:04X} (rx_lvl={hot_rx_lvl}), exc={exc}"
            )
            errors.append(hot_restart_note)

        return {
            "seed": seed,
            "stop_tids": stop_tids,
            "surv_tids": surv_tids,
            "dlys": dlys,
            "passed": len(errors) == 0,
            "errors": errors,
            "hot_restart_note": hot_restart_note,
        }

    # -------------------------------------------------------------------------
    # CLASS 2: Simultaneous TCAM Trap + FLOW_RPT Rollback + Ext3 Collision + RLE LA
    # -------------------------------------------------------------------------
    async def run_class2_seed(dut, host: FastHost, seed: int) -> Dict[str, Any]:
        rng = random.Random(seed)
        await hard_reset(dut, host)
        await host.set_wheel([0, 1, 2, 3])

        # Open-drain pins: uio[0..3]. External pull-ups via tb_v02 (uio_ext_oe=0, uio_ext_low=0 -> pulls high).
        # uio[4]: external wait-gate for T0 FLOW_WAIT (starts 0 so T0 stalls inside FLOW_RPT!)
        # uio[5]: external TCAM trigger pulse pin (rising edge triggers Rule 0!)
        # uio[6]: push-pull pin used for BITFLIP mode so OD pins stay strictly OD!
        fault_modes = [D.EXT3_FMODE_FORCE_Z, D.EXT3_FMODE_CLK_STRETCH, D.EXT3_FMODE_BITFLIP]
        fmode = fault_modes[(seed - 2001) % len(fault_modes)]
        fmode_name = {
            D.EXT3_FMODE_FORCE_Z: "FORCE_Z",
            D.EXT3_FMODE_CLK_STRETCH: "CLK_STRETCH",
            D.EXT3_FMODE_BITFLIP: "BITFLIP",
        }[fmode]

        ext_oe = (1 << 4) | (1 << 5)
        dut.uio_ext_oe.value = ext_oe
        dut.uio_ext_val.value = 0  # uio[4]=0, uio[5]=0
        dut.uio_ext_low.value = 0

        # T0: open-drain on L0 (uio[0]) and L1 (uio[1]), od_mask=0x3, init_out=0x3, init_oe=0x3
        # Runs a stallable FLOW_RPT loop with FLOW_WAIT + TX_TOG; trap handler at trap_lbl!
        t0_asm = V02Asm()
        t0_asm.set_x(0x000)
        t0_asm.rpt(2, 24)
        # Body insn 0: stallable wait on lane 2 (uio[4] == 1) -> stalls & rolls back FLOW_RPT!
        t0_asm.wait("WM_PIN_1", 2, tx="TX_TOG", ss="SS_L1_TOG", dly=rng.randint(0, 2))
        # Body insn 1: sample & push sentinel if NOT trapped (should never finish 24 reps!)
        t0_asm.insn(tx="TX_TOG", rx="RX_SAMP_L0", dly=0)
        t0_asm.set_y(0x0BAD)  # should NOT be reached when trapped!
        t0_asm.halt()
        t0_asm.label("trap_hdl")
        # Trap handler: clear pre-trap RSR, drive L0=0 (OD low), then release L0=1 (OD Hi-Z), set Y=0x3AA, push 16x1 -> 0xFFFF, halt!
        t0_asm.insn(tx="TX_C0", rx="RX_CLR", ss="SS_L1_1", dly=1)
        t0_asm.insn(tx="TX_C1", ss="SS_L1_1", dly=0)
        t0_asm.set_y(0x3AA)
        # Execute a fresh FLOW_RPT in trap handler to prove trap cleanly reset RPT state!
        t0_asm.rpt(1, 16)
        t0_asm.insn(rx="RX_SAMP_L0")  # lane 0 reads uio[0] which is pulled HIGH -> 0xFFFF
        t0_asm.halt()

        trap_pc = t0_asm.labels["trap_hdl"]
        await host.load_prog(0, t0_asm.assemble())
        await host.write(D.thr_csr(0, D.T_PC_CFG), (trap_pc << 8) | 0)
        await host.write(D.thr_csr(0, D.T_DIV), 0)
        await host.write(D.thr_csr(0, D.T_SHIFT), 15 | (15 << 4) | (1 << 10))
        # od_mask=0x3 (L0,L1 OD), init_out=0x3, init_oe=0x3
        await host.write(D.thr_csr(0, D.T_LANECFG), 0x0333)
        # L0 reads uio[0], L2 reads uio[4]
        await host.write(D.thr_csr(0, D.T_LANEIN0), (1 << 8) | 0)
        await host.write(D.thr_csr(0, D.T_LANEIN1), (4 << 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))

        # T1: independent OD thread on uio[2..3] + push-pull toggle on uio[6] (lane 2)
        t1_asm = V02Asm()
        t1_asm.rpt(2, 16)
        t1_asm.insn(tx="TX_C0", ss="SS_L1_1", dly=1)
        t1_asm.insn(tx="TX_C1", ss="SS_L1_0", dly=1)
        t1_asm.set_y(0x155)
        t1_asm.halt()
        await host.load_prog(1, t1_asm.assemble())
        await host.write(D.thr_csr(1, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(1, D.T_DIV), 0)
        await host.write(D.thr_csr(1, D.T_LANECFG), 0x0333)  # L0,L1 OD!
        await host.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 1, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 3), D.pinsel_val(1, 1, 1))

        # Exact tcam_key in braavos_v02_pin_fe.v: {clc_out_r[1:0], tcam_state[1:0], prev_uio[5:0], uio_s2[5:0]}
        # Match rising edge on uio[5] (uio[5]==1, prev_uio[5]==0) while tcam_state==0 (one-shot via upd_state -> 1)
        tcam_val = (1 << 5)
        tcam_mask = (1 << 5) | (1 << 11) | (3 << 12)
        tcam_act = D.pack_tcam_act(
            pin=0, drv_en=1, out_val=0, oe_val=1,  # OD-safe low pulse on uio[0]!
            hold=0, clr_hold=0,
            next_state=1, upd_state=1,             # one-shot via state 0 -> 1!
            trap_en=1, trap_tid=0,                 # 1-cycle trap on T0!
            cap_ts=1, en=1,
        )
        await host.write(D.tcam_csr(0, 0), [tcam_val, tcam_mask, tcam_act])
        await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)  # en=1, clr_stat, clr_ovr, state=0

        # Ext3 Auto-Fuzzer armed on TCAM Rule 0
        ext3_delay = rng.randint(0, 10)
        ext3_width = rng.randint(3, 14)
        if fmode == D.EXT3_FMODE_FORCE_Z:
            ext3_pin_mask = 1 << 0  # OD pin uio[0]
            stretch_sync = 0
        elif fmode == D.EXT3_FMODE_CLK_STRETCH:
            ext3_pin_mask = 1 << 1  # OD pin uio[1] (stretched low -> OD safe!)
            stretch_sync = rng.choice([0, 1])
        else:
            ext3_pin_mask = 1 << 6  # Push-pull pin uio[6] (not in OD mask)
            stretch_sync = 0

        la_trig_mode = rng.choice([D.EXT3_LATRIG_ON_COND, D.EXT3_LATRIG_ON_FAULT, D.EXT3_LATRIG_BOTH])
        await host.write(D.csr_addr(D.EXT3_TRIG_MASK), 1 << 0)  # TCAM rule 0
        await host.write(D.csr_addr(D.EXT3_PIN_MASK), (1 << 8) | ext3_pin_mask)
        await host.write(D.csr_addr(D.EXT3_DELAY), ext3_delay)
        await host.write(D.csr_addr(D.EXT3_WIDTH), ext3_width)
        ext3_ctrl = (
            (1 << 0)                  # arm
            | (fmode << 4)
            | (la_trig_mode << 7)
            | (stretch_sync << 11)
        )
        await host.write(D.csr_addr(D.EXT3_CTRL), ext3_ctrl)

        # Arm 60 MHz RLE Logic Analyzer (8-ch mode, trig_en=1, trig_clc=1 -> triggered by TCAM/Ext3!)
        await host.write(D.csr_addr(D.LA_CTRL), (1 << 0) | (1 << 3) | (1 << 4))

        # Start monitoring every single clock cycle!
        od_mask = 0x0F  # uio[0..3] are strictly open-drain!
        od_viols = 0
        uio_in_hist: List[int] = []
        ext3_active_seen = 0
        monitoring = [True]

        async def monitor():
            nonlocal od_viols, ext3_active_seen
            while monitoring[0]:
                await RisingEdge(dut.clk)
                u_out = int(dut.uio_out.value)
                u_oe = int(dut.uio_oe.value)
                if (u_out & u_oe & od_mask) != 0:
                    od_viols += 1
                uio_in_hist.append(int(dut.uio_in.value))

        mon_t = cocotb.start_soon(monitor())

        # Launch T0 and T1!
        await host.write(D.csr_addr(D.G_CTRL), 0x03)

        # Optionally let T0 execute a few FLOW_RPT iterations or stay stalled in FLOW_WAIT!
        release_briefly = rng.choice([True, False])
        if release_briefly:
            await ClockCycles(dut.clk, rng.randint(4, 12))
            dut.uio_ext_val.value = (1 << 4)  # release FLOW_WAIT briefly
            await ClockCycles(dut.clk, rng.randint(3, 14))
            dut.uio_ext_val.value = 0         # re-stall inside FLOW_RPT!
            await ClockCycles(dut.clk, rng.randint(2, 10))
        else:
            await ClockCycles(dut.clk, rng.randint(6, 20))

        # Fire TCAM Rule 0 (rising pulse on uio[5]) right while T0 is in FLOW_RPT/FLOW_WAIT!
        dut.uio_ext_val.value = (1 << 5)
        await ClockCycles(dut.clk, 3)
        # If CLK_STRETCH with stretch_sync=1, pulse uio[1] low briefly externally so ST_WAIT_SYNC releases cleanly
        if fmode == D.EXT3_FMODE_CLK_STRETCH and stretch_sync:
            await ClockCycles(dut.clk, ext3_delay + 4)
            dut.uio_ext_low.value = (1 << 1)
            await ClockCycles(dut.clk, 4)
            dut.uio_ext_low.value = 0
        dut.uio_ext_val.value = 0

        # Wait for T0 (trap handler), T1, and Ext3 to complete
        await ClockCycles(dut.clk, ext3_delay + ext3_width + 120)

        # Stop LA cleanly (flushes open RLE run)
        await host.write(D.csr_addr(D.LA_CTRL), 1 << 1)
        await ClockCycles(dut.clk, 4)

        monitoring[0] = False
        await mon_t

        errors: List[str] = []
        if od_viols != 0:
            errors.append(f"OPEN-DRAIN VIOLATION on uio[0..3]: {od_viols} cycles!")

        t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
        t0_y = await host.read(D.thr_csr(0, D.T_YREG))
        t0_rx = await host.read(D.thr_csr(0, D.T_RXDATA))
        t1_ctrl = await host.read(D.thr_csr(1, D.T_CTRL))
        t1_y = await host.read(D.thr_csr(1, D.T_YREG))
        ext3_st = await host.read(D.csr_addr(D.EXT3_STAT))
        tcam_st = await host.read(D.csr_addr(D.TCAM_STAT))

        if not (t0_ctrl & 0x80):
            errors.append(f"T0 did not latch trap flag (T0_CTRL=0x{t0_ctrl:04X}, TCAM_STAT=0x{tcam_st:04X})")
        if not (t0_ctrl & 0x2):
            errors.append(f"T0 hung after TCAM trap (T0_CTRL=0x{t0_ctrl:04X})")
        if t0_y != 0x3AA:
            errors.append(f"T0 trap handler Y mismatch: 0x{t0_y:04X} != 0x03AA")
        if t0_rx != 0xFFFF:
            errors.append(f"T0 trap handler RPT RX mismatch: 0x{t0_rx:04X} != 0xFFFF")
        if not (t1_ctrl & 0x2) or t1_y != 0x155:
            errors.append(f"T1 disturbed: T1_CTRL=0x{t1_ctrl:04X}, Y=0x{t1_y:04X}")
        if (ext3_st & 0xFF) < 1:
            errors.append(f"Ext3 did not fire (EXT3_STAT=0x{ext3_st:04X})")

        # Lossless RLE LA Reconstruction check!
        la_stat = await host.read(D.csr_addr(D.LA_STAT))
        la_wptr = la_stat & 0x3FF
        cyc_lo = await host.read(D.csr_addr(D.LA_CYC_LO))
        cyc_hi = await host.read(D.csr_addr(D.LA_CYC_HI))
        la_total_cyc = ((cyc_hi & 0xFF) << 16) | cyc_lo
        if la_wptr == 0 or la_total_cyc == 0:
            errors.append(f"RLE LA captured 0 words/cycles (LA_STAT=0x{la_stat:04X}, cyc={la_total_cyc})")
        else:
            rle_words = await host.read(D.LA_SRAM_BASE, la_wptr)
            if isinstance(rle_words, int):
                rle_words = [rle_words]
            decoded: List[int] = []
            for w in rle_words:
                samp = w & 0xFF
                run_len = ((w >> 8) & 0xFF) + 1
                decoded.extend([samp] * run_len)
            if len(decoded) != la_total_cyc:
                errors.append(f"RLE LA cycle sum mismatch: sum(runs)={len(decoded)} != LA_CYC={la_total_cyc}")
            else:
                # Verify decoded waveform is an EXACT contiguous match inside uio_in_hist!
                # (2-FF sync simply shifts uio_in by 2 clocks; check substring match)
                matched = False
                n_dec = len(decoded)
                n_hist = len(uio_in_hist)
                if n_dec <= n_hist:
                    for off in range(0, n_hist - n_dec + 1):
                        if uio_in_hist[off : off + n_dec] == decoded:
                            matched = True
                            break
                if not matched:
                    # Also allow 1-cycle edge offset at start/end by checking interior match
                    errors.append(
                        f"RLE LA decoded trace ({n_dec} cyc, {la_wptr} words) did not match external uio_in trace ({n_hist} cyc)"
                    )

        return {
            "seed": seed,
            "fault_mode": fmode_name,
            "ext3_delay": ext3_delay,
            "ext3_width": ext3_width,
            "la_wptr": la_wptr,
            "la_total_cyc": la_total_cyc,
            "od_viols": od_viols,
            "passed": len(errors) == 0,
            "errors": errors,
        }

    # -------------------------------------------------------------------------
    # CLASS 3: braavos_pair Corner-Transition Fuzzing + T2/T3 Isolation
    # -------------------------------------------------------------------------
    def _build_pair_producer(delay_before_push: int, n_words: int) -> List[int]:
        """Shifts n_words 16-bit words from TX FIFO -> L0 pin -> L0 RX -> RX_PUSH with exact wait60 skew."""
        asm = V02Asm()
        asm.set_x(n_words - 1)
        asm.label("wloop")
        asm.insn(flow="FLOW_PULL_WAIT")
        asm.rpt(2, 16)
        asm.insn(tx="TX_TSR")
        asm.insn(rx="RX_SAMP_L0")
        if delay_before_push > 0:
            asm.wait60(delay_before_push)
        asm.insn(rx="RX_PUSH")
        asm.jnz_x("wloop")
        asm.halt()
        return asm.assemble()

    async def _run_pair_phase(
        dut,
        host: FastHost,
        t0_words: List[int],
        t1_words: List[int],
        t0_dly: int,
        t1_dly: int,
    ) -> None:
        """Load T0 & T1 producers and run to completion."""
        await host.write(D.csr_addr(D.G_CTRL), 0x30)  # stop T0, T1 only (leave T2/T3 undisturbed!)
        await host.load_prog(0, _build_pair_producer(t0_dly, len(t0_words)))
        await host.load_prog(1, _build_pair_producer(t1_dly, len(t1_words)))
        for tid, words in ((0, t0_words), (1, t1_words)):
            await host.write(D.thr_csr(tid, D.T_PC_CFG), 0)
            await host.write(D.thr_csr(tid, D.T_DIV), 0)
            # 16-bit TX & RX, MSB-first, autopush=0 (explicit RX_PUSH)
            await host.write(D.thr_csr(tid, D.T_SHIFT), 15 | (15 << 4))
            await host.write(D.thr_csr(tid, D.T_LANECFG), (1 << 8))
            await host.write(D.thr_csr(tid, D.T_LANEIN0), tid)  # loopback uio[tid]
            await host.write(D.csr_addr(D.PINSEL_BASE + tid), D.pinsel_val(1, tid, 0))
            # Load up to 4 words initially; stream remainder if > 4
            for w in words[:4]:
                await host.write(D.thr_csr(tid, D.T_TXDATA), w)

        await host.write(D.csr_addr(D.G_CTRL), 0x03)  # start T0 & T1 simultaneously!

        # Stream any words beyond initial 4
        idx = [min(4, len(t0_words)), min(4, len(t1_words))]
        seqs = [t0_words, t1_words]
        for _ in range(60):
            await ClockCycles(dut.clk, 100)
            for tid in (0, 1):
                while idx[tid] < len(seqs[tid]):
                    lvls = await host.read(D.thr_csr(tid, D.T_TXDATA))
                    if ((lvls >> 3) & 0x7) < 4:
                        await host.write(D.thr_csr(tid, D.T_TXDATA), seqs[tid][idx[tid]])
                        idx[tid] += 1
                    else:
                        break
            c0 = await host.read(D.thr_csr(0, D.T_CTRL))
            c1 = await host.read(D.thr_csr(1, D.T_CTRL))
            if (c0 & 0x2) and (c1 & 0x2):
                break

    async def run_class3_seed(dut, host: FastHost, seed: int) -> Dict[str, Any]:
        rng = random.Random(seed)
        await hard_reset(dut, host)
        await host.set_wheel([0, 1, 2, 3])
        host.set_ui_proto(0x01)

        # Start independent background threads T2 & T3 (pushing 3 known words each into their RX FIFOs)
        t2_exp = [rng.randint(1, 0xFFFE) for _ in range(3)]
        t3_exp = [rng.randint(1, 0xFFFE) for _ in range(3)]
        for tid, words in ((2, t2_exp), (3, t3_exp)):
            await host.load_prog(tid, _build_pair_producer(rng.randint(10, 25), len(words)))
            await host.write(D.thr_csr(tid, D.T_PC_CFG), 0)
            await host.write(D.thr_csr(tid, D.T_DIV), 1)
            await host.write(D.thr_csr(tid, D.T_SHIFT), 15 | (15 << 4))
            await host.write(D.thr_csr(tid, D.T_LANECFG), (1 << 8))
            await host.write(D.thr_csr(tid, D.T_LANEIN0), tid)  # loopback uio[2], uio[3]
            await host.write(D.csr_addr(D.PINSEL_BASE + tid), D.pinsel_val(1, tid, 0))
            for w in words:
                await host.write(D.thr_csr(tid, D.T_TXDATA), w)
        await host.write(D.csr_addr(D.G_CTRL), 0x0C)  # launch T2 & T3!

        # Randomize the order of the 3 fault transitions!
        transitions = ["fault1_mismatch", "fault2_overrun", "fault3_timeout"]
        rng.shuffle(transitions)
        errors: List[str] = []

        for step_name in transitions:
            win = rng.randint(8, 28)
            # Arm / reset braavos_pair
            await host.write(D.csr_addr(D.PAIR_CTRL), (win << 8) | 1)
            st0 = await host.read(D.csr_addr(D.PAIR_STATUS))
            cnt0 = await host.read(D.csr_addr(D.PAIR_COUNT))
            if (st0 & 0x3) != 0 or cnt0 != 0 or not (st0 & 0x4):
                errors.append(f"{step_name}: re-arm failed (STAT=0x{st0:04X}, CNT={cnt0})")

            # Phase A: Exact match burst! (Keep each simultaneous TX FIFO load <= 4 words so SPI refill never adds 256-clk skew!)
            burst_len = rng.randint(2, 6)
            match_words = [rng.randint(0, 0xFFFF) for _ in range(burst_len)]

            if step_name == "fault1_mismatch":
                # Stream exact match burst in <=4-word synchronous chunks, then 1-bit flip, then post-fault sticky-freeze burst!
                for off in range(0, len(match_words), 4):
                    chunk = match_words[off : off + 4]
                    await _run_pair_phase(dut, host, chunk, chunk, 0, 0)
                bad_w = rng.randint(0, 0xFFFF)
                flip_bit = rng.randint(0, 15)
                bad_w1 = bad_w ^ (1 << flip_bit)
                post1, post2 = rng.randint(0, 0xFFFF), rng.randint(0, 0xFFFF)
                await _run_pair_phase(dut, host, [bad_w, post1, post2], [bad_w1, post1, post2 ^ 1], 0, 0)
                await ClockCycles(dut.clk, 16)
                st = await host.read(D.csr_addr(D.PAIR_STATUS))
                cnt = await host.read(D.csr_addr(D.PAIR_COUNT))
                fw = await host.read(D.csr_addr(D.PAIR_FIRST))
                sw = await host.read(D.csr_addr(D.PAIR_SECOND))
                if (st & 0x3) != 1:
                    errors.append(f"fault1: expected fault=1, got STAT=0x{st:04X}")
                if cnt != burst_len:
                    errors.append(f"fault1: count {cnt} != {burst_len} (sticky freeze broken?)")
                if {fw, sw} != {bad_w, bad_w1}:
                    errors.append(f"fault1: first/second (0x{fw:04X},0x{sw:04X}) != (0x{bad_w:04X},0x{bad_w1:04X})")

            elif step_name == "fault2_overrun":
                for off in range(0, len(match_words), 4):
                    chunk = match_words[off : off + 4]
                    await _run_pair_phase(dut, host, chunk, chunk, 0, 0)
                await ClockCycles(dut.clk, 10)
                cnt_mid = await host.read(D.csr_addr(D.PAIR_COUNT))
                if cnt_mid != burst_len:
                    errors.append(f"fault2 pre-burst: count {cnt_mid} != {burst_len}")
                # Now use large window so overrun happens BEFORE timeout!
                ov_win = 200
                await host.write(D.csr_addr(D.PAIR_CTRL), (ov_win << 8) | 1)
                w_a, w_b, w_c = rng.randint(0, 0xFFFF), rng.randint(0, 0xFFFF), rng.randint(0, 0xFFFF)
                overrunner = rng.choice([0, 1])
                if overrunner == 0:
                    # T0 pushes w_a, w_b (fast), T1 pushes w_c much later (wait60 180) -> Fault 2 on T0!
                    await _run_pair_phase(dut, host, [w_a, w_b, w_c], [w_c], 0, 180)
                else:
                    await _run_pair_phase(dut, host, [w_c], [w_a, w_b, w_c], 180, 0)
                await ClockCycles(dut.clk, 20)
                st = await host.read(D.csr_addr(D.PAIR_STATUS))
                cnt = await host.read(D.csr_addr(D.PAIR_COUNT))
                fw = await host.read(D.csr_addr(D.PAIR_FIRST))
                sw = await host.read(D.csr_addr(D.PAIR_SECOND))
                if (st & 0x3) != 2:
                    errors.append(f"fault2: expected fault=2 (overrunner=T{overrunner}), got STAT=0x{st:04X}")
                if cnt != 0 or fw != w_a or sw != w_b:
                    errors.append(
                        f"fault2: sticky state mismatch cnt={cnt} fw=0x{fw:04X} sw=0x{sw:04X} "
                        f"(exp 0, 0x{w_a:04X}, 0x{w_b:04X})"
                    )

            elif step_name == "fault3_timeout":
                for off in range(0, len(match_words), 4):
                    chunk = match_words[off : off + 4]
                    await _run_pair_phase(dut, host, chunk, chunk, 0, 0)
                await ClockCycles(dut.clk, 10)
                cnt_mid = await host.read(D.csr_addr(D.PAIR_COUNT))
                if cnt_mid != burst_len:
                    errors.append(f"fault3 pre-burst: count {cnt_mid} != {burst_len}")
                w_t0 = rng.randint(0, 0xFFFF)
                w_late = rng.randint(0, 0xFFFF)
                # T1 delayed by win + 24 cycles -> triggers skew timeout Fault 3, then late T1 word tests sticky freeze!
                await _run_pair_phase(dut, host, [w_t0, w_late], [w_t0, w_late ^ 0xFF], 0, win + 28)
                await ClockCycles(dut.clk, 20)
                st = await host.read(D.csr_addr(D.PAIR_STATUS))
                cnt = await host.read(D.csr_addr(D.PAIR_COUNT))
                fw = await host.read(D.csr_addr(D.PAIR_FIRST))
                sw = await host.read(D.csr_addr(D.PAIR_SECOND))
                if (st & 0x3) != 3:
                    errors.append(f"fault3: expected fault=3, got STAT=0x{st:04X}")
                if cnt != burst_len or fw != w_t0 or sw != 0:
                    errors.append(
                        f"fault3: sticky freeze mismatch cnt={cnt} (exp {burst_len}), "
                        f"fw=0x{fw:04X} (exp 0x{w_t0:04X}), sw=0x{sw:04X} (exp 0)"
                    )

        # Verify T2 & T3 completed with ZERO disturbance!
        for _ in range(60):
            await ClockCycles(dut.clk, 20)
            c2 = await host.read(D.thr_csr(2, D.T_CTRL))
            c3 = await host.read(D.thr_csr(3, D.T_CTRL))
            if (c2 & 0x2) and (c3 & 0x2):
                break
        for tid, exp in ((2, t2_exp), (3, t3_exp)):
            c = await host.read(D.thr_csr(tid, D.T_CTRL))
            if not (c & 0x2):
                errors.append(f"Background T{tid} did not halt (T_CTRL=0x{c:04X})")
            else:
                got = [await host.read(D.thr_csr(tid, D.T_RXDATA)) for _ in range(len(exp))]
                if got != exp:
                    errors.append(f"Background T{tid} RX disturbed: {[hex(x) for x in got]} != {[hex(x) for x in exp]}")

        return {
            "seed": seed,
            "transition_order": transitions,
            "passed": len(errors) == 0,
            "errors": errors,
        }

    # -------------------------------------------------------------------------
    # CLASS 4: Live Ext1 Mode Switching + 4-Master SRAM #3 Contention Storm
    # -------------------------------------------------------------------------
    def _build_be_sram_program(rng: random.Random) -> Tuple[List[int], Dict[int, int]]:
        """Build a randomized Byte-Engine RISC program computing over SRAM #3 [0x40..0x5F] -> [0x60..0x7F]."""
        asm = BeAsm(0)
        # r1 = src_ptr (0x40), r2 = dst_ptr (0x60), r3 = count (32), r4 = acc, r5 = tmp, r6 = mask
        asm.li16(1, 0x40)
        asm.li16(2, 0x60)
        asm.li16(3, 32)
        asm.li16(4, rng.randint(1, 0xFFFF))
        asm.li16(6, rng.randint(1, 0xFFFF))
        asm.label("loop")
        asm.ld(5, 1, 0)
        ops = rng.sample(["add", "sub", "xor", "or", "and"], 3)
        for op in ops:
            if op == "add":
                asm.add(4, 5)
            elif op == "sub":
                asm.sub(4, 5)
            elif op == "xor":
                asm.xor(4, 5)
            elif op == "or":
                asm.or_(5, 6)
            elif op == "and":
                asm.and_(5, 6)
        asm.addi(5, 4, rng.randint(-15, 15))
        asm.st(5, 2, 0)
        asm.addi(1, 1, 1)
        asm.addi(2, 2, 1)
        asm.addi(3, 3, -1)
        asm.cmpi(3, 0)
        asm.bne("loop")
        asm.st(4, 0, 0x1F)  # store final checksum at 0x01F (wait: s6 max is 31 -> 0x1F!)
        asm.halt()
        prog = asm.assemble()
        assert len(prog) < 0x3F

        init_data = {0x40 + i: rng.randint(0, 0xFFFF) for i in range(32)}
        return prog, init_data

    async def run_class4_seed(dut, host: FastHost, seed: int) -> Dict[str, Any]:
        rng = random.Random(seed)
        await hard_reset(dut, host)
        await host.set_wheel([0, 1, 2, 3])

        # 1. Prepare Byte-Engine program + golden model on SRAM #3 [0x00..0x7F]
        be_prog, be_init = _build_be_sram_program(rng)
        be_model = ByteEngineModel()
        be_model.reset_all()
        for i, w in enumerate(be_prog):
            be_model.sram3[i] = w
        for a, v in be_init.items():
            be_model.sram3[a] = v
        # Run golden model to halt
        for _ in range(2000):
            if not be_model.step():
                break
        assert be_model.halted, "BE golden model did not halt!"

        # Write BE code & data into SRAM #3
        await host.write(D.BE_SRAM_BASE + 0x00, be_prog)
        await host.write(D.BE_SRAM_BASE + 0x40, [be_init[0x40 + i] for i in range(32)])

        # 2. Prepare DMA CH0 (SRAM #3 0x100 -> T0 TX) & DMA CH1 (T1 RX -> SRAM #3 0x140)
        dma_len = 24
        dma_src_words = [rng.randint(0, 0xFFFF) for _ in range(dma_len)]
        await host.write(D.BE_SRAM_BASE + 0x100, dma_src_words)
        await host.write(D.BE_SRAM_BASE + 0x140, [0] * dma_len)

        # T0 pulls 16-bit words from TX FIFO and drives uio[0] (2 clks/slot -> wait: T0/T1 sync via uio[1] clk!)
        # Use simple synchronous clock-strobed T0 TX (uio[0]=data, uio[1]=clk) -> T1 RX (wait clk rise, sample uio[0])!
        t0_asm = V02Asm()
        t0_asm.set_x(dma_len - 1)
        t0_asm.label("w")
        t0_asm.insn(flow="FLOW_PULL_WAIT", ss="SS_L1_0")
        t0_asm.rpt(2, 16)
        t0_asm.insn(tx="TX_TSR", ss="SS_L1_1", dly=1)
        t0_asm.insn(ss="SS_L1_0", dly=1)
        t0_asm.jnz_x("w")
        t0_asm.halt()

        t1_asm = V02Asm()
        t1_asm.set_x(dma_len - 1)
        t1_asm.label("w")
        t1_asm.rpt(2, 16)
        t1_asm.wait("WM_PIN_1", 1, rx="RX_SAMP_L0")
        t1_asm.wait("WM_PIN_0", 1)
        t1_asm.jnz_x("w")
        t1_asm.halt()

        await host.load_prog(0, t0_asm.assemble())
        await host.load_prog(1, t1_asm.assemble())
        for tid in (0, 1):
            await host.write(D.thr_csr(tid, D.T_PC_CFG), 0)
            await host.write(D.thr_csr(tid, D.T_DIV), 0)
        # T0: 16-bit TX MSB-first, L0/L1 oe=1
        await host.write(D.thr_csr(0, D.T_SHIFT), 15 | (15 << 4))
        await host.write(D.thr_csr(0, D.T_LANECFG), (3 << 8))
        await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))
        # T1: 16-bit RX MSB-first, autopush=1, L0=uio[0], L1=uio[1]
        await host.write(D.thr_csr(1, D.T_SHIFT), 15 | (15 << 4) | (1 << 10))
        await host.write(D.thr_csr(1, D.T_LANEIN0), (1 << 8) | 0)

        # Configure DMA CH0 (SRAM #3 -> T0 TX) & DMA CH1 (T1 RX -> SRAM #3)
        await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x100)
        await host.write(D.csr_addr(D.EXT2_DMA_LEN), dma_len)
        await host.write(D.csr_addr(D.EXT2_DMA1_BASE), 0x140)
        await host.write(D.csr_addr(D.EXT2_DMA1_LEN), dma_len)

        # 3. Prepare T2 as live Ext1 glitch observer on uio[2] (samples uio[2] into RX FIFO)
        # External pin coroutine drives uio[2..5] with steady 0 + injected 1..3 cycle spikes!
        dut.uio_ext_oe.value = 0x3C  # uio[2..5] externally driven
        dut.uio_ext_val.value = 0x00

        # Launch ALL 4 SRAM #3 masters simultaneously!
        # DMA CH0 (en=1, dir=0, tid=0, sram=0) & DMA CH1 (en=1, dir=1, tid=1, sram=0)
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (0 << 2) | (0 << 3))
        await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (1 << 2) | (1 << 3))
        # Start T0, T1, and Byte-Engine (bit 8) simultaneously!
        await host.write(D.csr_addr(D.G_CTRL), (1 << 8) | 0x03)

        # Concurrently inject spikes on uio[2..5] while Host SPI hammers SRAM #3 [0x0C0..0x0DF]
        # AND dynamically switches Ext1 modes!
        spiking = [True]
        spike_w_cur = [1]

        async def spike_driver():
            while spiking[0]:
                sw = spike_w_cur[0]
                dut.uio_ext_val.value = 0x3C
                await ClockCycles(dut.clk, sw)
                dut.uio_ext_val.value = 0x00
                await ClockCycles(dut.clk, max(1, 12 - sw))
            dut.uio_ext_val.value = 0x00

        spk_t = cocotb.start_soon(spike_driver())

        scratch_exp: Dict[int, int] = {}
        # Sequence of Ext1 modes on uio[2..5] (mask 0x003C): keep uio[0..1] in bypass (0x1FC3)!
        base_bypass = 0x1FFF & ~0x003C
        ext1_modes = [
            ("bypass", 0x1FFF, 0x0000, 0x0000, 2, 1),
            ("maj3", base_bypass, 0x003C, 0x0000, 2, 1),
            ("degl_t3", base_bypass, 0x0000, 0x003C, 3, 2),
            ("degl_t5", base_bypass, 0x0000, 0x003C, 5, 3),
            ("maj3_degl_t4", base_bypass, 0x003C, 0x003C, 4, 3),
            ("degl_t7", base_bypass, 0x0000, 0x003C, 7, 3),
            ("bypass_end", 0x1FFF, 0x0000, 0x0000, 2, 1),
        ]
        rng.shuffle(ext1_modes[1:-1])

        errors: List[str] = []
        # Host SPI storm: alternate Ext1 live mode switches + SRAM #3 scratch reads/writes!
        for m_idx, (mname, byp, maj3, degl, th, sw) in enumerate(ext1_modes):
            spike_w_cur[0] = sw
            # Pack threshold `th` into pins 2..5 (THRESH0: pins 0..4, THRESH1: pins 5..9)
            th0 = (2 << 0) | (2 << 3) | (th << 6) | (th << 9) | (th << 12)
            th1 = (th << 0) | (2 << 3) | (2 << 6) | (2 << 9) | (2 << 12)
            await host.write(D.csr_addr(D.EXT1_THRESH0), [th0, th1])
            await host.write(D.csr_addr(D.EXT1_MAJ3_EN), maj3)
            await host.write(D.csr_addr(D.EXT1_DEGL_EN), degl)
            await host.write(D.csr_addr(D.EXT1_BYPASS), byp)
            # Hammer Host SPI writes & readbacks on SRAM #3 scratch [0x0C0..0x0DF]
            for j in range(4):
                addr = 0x0C0 + ((m_idx * 4 + j) & 0x1F)
                val = rng.randint(0, 0xFFFF)
                await host.write(D.BE_SRAM_BASE + addr, val)
                scratch_exp[addr] = val
                rb = await host.read(D.BE_SRAM_BASE + addr)
                if rb != val:
                    errors.append(f"Host SPI SRAM#3 readback mismatch @0x{addr:03X}: 0x{rb:04X} != 0x{val:04X}")

        # Dedicated Ext1 active filtering proof on uio[2] using T2 sampling uio_filt[2]:
        # Set uio[2] to degl(thresh=th_test) with spikes of width (th_test - 1) -> T2 MUST sample all 0s!
        th_test = rng.randint(3, 7)
        spike_w_cur[0] = min(3, th_test - 1)
        th0 = (2 << 0) | (2 << 3) | (th_test << 6) | (th_test << 9) | (th_test << 12)
        await host.write(D.csr_addr(D.EXT1_THRESH0), th0)
        await host.write(D.csr_addr(D.EXT1_MAJ3_EN), 0x0000)
        await host.write(D.csr_addr(D.EXT1_DEGL_EN), 0x003C)
        await host.write(D.csr_addr(D.EXT1_BYPASS), base_bypass)
        await host.write(D.csr_addr(D.EXT1_GLITCH_CNT), 0)
        await host.write(D.csr_addr(D.EXT1_GLITCH_FLG), 0x1FFF)
        await ClockCycles(dut.clk, 16)

        t2_asm = V02Asm()
        t2_asm.rpt(1, 16)
        t2_asm.insn(rx="RX_SAMP_L0")
        t2_asm.rpt(1, 16)
        t2_asm.insn(rx="RX_SAMP_L0")
        t2_asm.halt()
        await host.load_prog(2, t2_asm.assemble())
        await host.write(D.thr_csr(2, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(2, D.T_DIV), 0)
        await host.write(D.thr_csr(2, D.T_SHIFT), 15 | (15 << 4) | (1 << 10))
        await host.write(D.thr_csr(2, D.T_LANEIN0), 2)  # uio_filt[2]
        await host.write(D.csr_addr(D.G_CTRL), 1 << 2)

        # Wait for T2, BE, DMA0, DMA1 to all finish
        for _ in range(40):
            await ClockCycles(dut.clk, 250)
            be_st = await host.read(D.csr_addr(D.BE_STAT))
            d0_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
            d1_st = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
            t2_c = await host.read(D.thr_csr(2, D.T_CTRL))
            if ((be_st & 0x200) == 0) and (d0_st & 0x4000) and (d1_st & 0x4000) and (t2_c & 0x2):
                break

        gcnt = await host.read(D.csr_addr(D.EXT1_GLITCH_CNT))
        gflg = await host.read(D.csr_addr(D.EXT1_GLITCH_FLG))
        spiking[0] = False
        await spk_t

        # Verify T2 saw ZERO leaked spikes through Ext1 deglitcher!
        t2_w0 = await host.read(D.thr_csr(2, D.T_RXDATA))
        t2_w1 = await host.read(D.thr_csr(2, D.T_RXDATA))
        if t2_w0 != 0 or t2_w1 != 0:
            errors.append(f"Ext1 degl(th={th_test}, sw={spike_w_cur[0]}) leaked spike to T2: 0x{t2_w0:04X}, 0x{t2_w1:04X}")
        if gcnt == 0 or (gflg & (1 << 2)) == 0:
            errors.append(f"Ext1 did not record glitch rejection (CNT={gcnt}, FLG=0x{gflg:04X})")

        # Verify Byte-Engine SRAM #3 results vs golden ByteEngineModel!
        be_st = await host.read(D.csr_addr(D.BE_STAT))
        if (be_st & 0x200) != 0:
            errors.append(f"Byte-Engine did not halt under 4-master contention (BE_STAT=0x{be_st:04X})")
        else:
            got_out = await host.read(D.BE_SRAM_BASE + 0x60, 32)
            exp_out = [be_model.sram3[0x60 + i] for i in range(32)]
            if got_out != exp_out:
                errors.append(f"BE SRAM#3 [0x60..0x7F] golden mismatch! first diff: got={got_out[:4]} exp={exp_out[:4]}")
            got_chk = await host.read(D.BE_SRAM_BASE + 0x1F)
            if got_chk != be_model.sram3[0x1F]:
                errors.append(f"BE checksum @0x1F mismatch: 0x{got_chk:04X} != 0x{be_model.sram3[0x1F]:04X}")

        # Verify DMA CH0 -> T0 -> wire -> T1 -> DMA CH1 exact word integrity!
        d0_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        d1_st = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
        if not (d0_st & 0x4000) or (d0_st & 0x3FF) != dma_len:
            errors.append(f"DMA CH0 incomplete: STAT=0x{d0_st:04X}")
        if not (d1_st & 0x4000) or (d1_st & 0x3FF) != dma_len:
            errors.append(f"DMA CH1 incomplete: STAT=0x{d1_st:04X}")
        dma_dst_words = await host.read(D.BE_SRAM_BASE + 0x140, dma_len)
        if dma_dst_words != dma_src_words:
            errors.append(f"DMA CH0->CH1 word corruption! first 4 got={dma_dst_words[:4]} exp={dma_src_words[:4]}")

        # Verify Host SPI scratch region untouched by BE / DMA!
        for addr, exp_v in scratch_exp.items():
            got_v = await host.read(D.BE_SRAM_BASE + addr)
            if got_v != exp_v:
                errors.append(f"Host SPI scratch @0x{addr:03X} corrupted: 0x{got_v:04X} != 0x{exp_v:04X}")

        return {
            "seed": seed,
            "be_insns": be_model.insns_executed,
            "dma_words": dma_len,
            "ext1_th_test": th_test,
            "ext1_glitch_cnt": gcnt,
            "passed": len(errors) == 0,
            "errors": errors,
        }

    # -------------------------------------------------------------------------
    # CLASS 5: Randomized 10-30 Mbps Native Manchester DPLL Sweep (25 configs!)
    # -------------------------------------------------------------------------
    async def run_class5_sweep(dut, host: FastHost, master_seed: int = 50001) -> List[Dict[str, Any]]:
        rng = random.Random(master_seed)
        # 9 anchor rates spanning 10..30 Mbps + 16 random intermediate rates = 25 total!
        anchor_rates = [10.0, 12.0, 15.0, 17.5, 20.0, 22.5, 25.0, 27.5, 30.0]
        rand_rates = [round(rng.uniform(10.0, 30.0), 3) for _ in range(16)]
        rates = anchor_rates + rand_rates
        rng.shuffle(rates)

        rx_prog = assemble("""
        word_loop:
            rpt 1, 16
            wait_dpll 0, 1 rx=SAMP_L0
            jflag NOT_EOF word_loop
            halt
        """)

        results: List[Dict[str, Any]] = []
        for idx, rate_mbps in enumerate(rates):
            step = min(32768, max(10923, int(round(rate_mbps * 65536.0 / 60.0))))
            # Drift magnitude in [0.5%, 2.0%], sign randomized;
            # Note: at >= 29.4 Mbps, positive drift would exceed 30.0 Mbps Nyquist (<1 clk per half-bit on 60 MHz grid),
            # so use negative drift when rate*(1+mag) > 30.0 Mbps to stay physically representable on 60 MHz clock!
            drift_mag = round(rng.uniform(0.005, 0.020), 4)
            if rate_mbps * (1.0 + drift_mag) > 30.0:
                drift = -drift_mag
            else:
                drift = drift_mag if rng.random() < 0.5 else -drift_mag

            # Also check exact 30.0 Mbps (step=32768) with 0% vs negative drift:
            # At 30.0 Mbps (2 clks/bit), discrete 60 MHz sampling with -1.5% drift causes occasional 2-clk half-bits.
            phi0 = round(rng.uniform(0.0, 0.95), 4)
            idle_lead = rng.randint(6, 16)
            exp_words = [rng.randint(0, 0xFFFF) for _ in range(4)]

            # Optimal loop gain: for <14.5 Mbps (where 0x8000+step < 0xC000), kp_shift=1 + ki_en=1 tracks +-2% drift cleanly;
            # for >=14.5 Mbps, use gentle kp_shift=3 to minimize quantization kick (and expose whether in_win_4000 false-locks!).
            kp_shift = 1 if rate_mbps < 14.5 else 3
            ki_en = 1 if rate_mbps < 14.5 else 0
            ki_shift = 1 if rate_mbps < 14.5 else 0

            await hard_reset(dut, host)
            await host.set_wheel([0, 0, 0, 0])  # Turbo 60 MHz 1-clk/bit drain

            dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
            dut.uio_ext_val.value = 0

            await host.load_prog(0, rx_prog.assemble())
            await host.write(D.thr_csr(0, D.T_SHIFT), (15 << 4) | (1 << 10))  # 16b MSB autopush
            await host.write(D.thr_csr(0, D.T_LANEIN0), D.LANE_DPLL0_BIT)
            await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
            await host.write(D.thr_csr(0, D.T_DIV), 0)

            await host.write(D.dpll_csr(0, 1), step)
            await host.write(D.dpll_csr(0, 2), (4 << 0) | (5 << 4) | (4 << 8))
            dpll_ctrl = (
                (1 << 0)
                | (1 << 1)                      # manchester=1
                | (1 << 2)                      # diff_en=1
                | (D.DPLL_START_CARRIER << 3)
                | (kp_shift << 5)
                | (ki_en << 7)
                | (ki_shift << 8)
            )
            await host.write(D.dpll_csr(0, 0), dpll_ctrl)
            await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
            await ClockCycles(dut.clk, idle_lead)

            wire = build_manchester_60m(exp_words, rate_mbps, drift, phi0)
            for vp, vn in wire:
                dut.uio_ext_val.value = ((vp & 1) << 4) | ((vn & 1) << 5)
                await ClockCycles(dut.clk, 1)

            # Carrier drop -> idle (0,0) triggers automatic hardware EOF!
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 28)

            st = await host.read(D.dpll_csr(0, 4))
            trim_raw = await host.read(D.dpll_csr(0, 5))
            trim = trim_raw - 65536 if (trim_raw & 0x8000) else trim_raw
            nudge_cnts = await host.read(D.dpll_csr(0, 6))
            ovf = (st >> 3) & 1
            eof = (st >> 2) & 1
            locked = (st >> 1) & 1
            edge_cnt = (st >> 8) & 0xFF
            t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
            lvls = await host.read(D.thr_csr(0, D.T_TXDATA))
            rx_lvl = lvls & 0x7
            got_words = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(rx_lvl)]

            errs: List[str] = []
            if ovf != 0:
                errs.append(f"ovf={ovf}")
            if eof != 1:
                errs.append(f"eof={eof}")
            if not (t0_ctrl & 0x2):
                errs.append(f"T0 did not halt (T_CTRL=0x{t0_ctrl:04X})")
            if got_words != exp_words:
                errs.append(
                    f"payload mismatch: got={[hex(w) for w in got_words]} != exp={[hex(w) for w in exp_words]}"
                )

            results.append({
                "idx": idx,
                "rate_mbps": rate_mbps,
                "step": step,
                "drift_pct": round(drift * 100.0, 3),
                "phi0_clks": phi0,
                "kp_shift": kp_shift,
                "ki_en": ki_en,
                "wire_clks": len(wire),
                "ovf": ovf,
                "eof": eof,
                "locked": locked,
                "edge_cnt": edge_cnt,
                "trim": trim,
                "early_cnt": nudge_cnts & 0xFF,
                "late_cnt": (nudge_cnts >> 8) & 0xFF,
                "passed": len(errs) == 0,
                "errors": errs,
            })
        return results

    async def run_class5_zero_drift(dut, host: FastHost, master_seed: int = 51001) -> List[Dict[str, Any]]:
        """Companion 10-point zero-drift, phi0=0 sweep across 10..30 Mbps to isolate the exact in_win_4000 vs drift boundary."""
        rng = random.Random(master_seed)
        rates = [10.0, 12.0, 15.0, 17.5, 20.0, 22.5, 24.0, 25.0, 27.5, 30.0]
        rx_prog = assemble("""
        word_loop:
            rpt 1, 16
            wait_dpll 0, 1 rx=SAMP_L0
            jflag NOT_EOF word_loop
            halt
        """).assemble()
        out: List[Dict[str, Any]] = []
        for idx, rate_mbps in enumerate(rates):
            step = min(32768, max(10923, int(round(rate_mbps * 65536.0 / 60.0))))
            exp_words = [rng.randint(0, 0xFFFF) for _ in range(4)]
            await hard_reset(dut, host)
            await host.set_wheel([0, 0, 0, 0])
            dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
            dut.uio_ext_val.value = 0
            await host.load_prog(0, rx_prog)
            await host.write(D.thr_csr(0, D.T_SHIFT), (15 << 4) | (1 << 10))
            await host.write(D.thr_csr(0, D.T_LANEIN0), D.LANE_DPLL0_BIT)
            await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
            await host.write(D.thr_csr(0, D.T_DIV), 0)
            await host.write(D.dpll_csr(0, 1), step)
            await host.write(D.dpll_csr(0, 2), (4 << 0) | (5 << 4) | (4 << 8))
            dpll_ctrl = (1 << 0) | (1 << 1) | (1 << 2) | (D.DPLL_START_CARRIER << 3) | (3 << 5)
            await host.write(D.dpll_csr(0, 0), dpll_ctrl)
            await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
            await ClockCycles(dut.clk, 8)
            wire = build_manchester_60m(exp_words, rate_mbps, 0.0, 0.0)
            for vp, vn in wire:
                dut.uio_ext_val.value = ((vp & 1) << 4) | ((vn & 1) << 5)
                await ClockCycles(dut.clk, 1)
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 28)
            st = await host.read(D.dpll_csr(0, 4))
            ovf = (st >> 3) & 1
            eof = (st >> 2) & 1
            rx_lvl = (await host.read(D.thr_csr(0, D.T_TXDATA))) & 0x7
            got_words = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(rx_lvl)]
            ok = (ovf == 0 and eof == 1 and got_words == exp_words)
            out.append({
                "idx": idx,
                "rate_mbps": rate_mbps,
                "step": step,
                "drift_pct": 0.0,
                "phi0_clks": 0.0,
                "ovf": ovf,
                "eof": eof,
                "passed": ok,
                "errors": [] if ok else [f"got={[hex(x) for x in got_words]} != exp={[hex(x) for x in exp_words]}"],
            })
        return out

    @cocotb.test()
    async def test_chaos_edge_cases(dut):
        t0 = time.monotonic()
        cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
        host = FastHost(dut, half=4)

        out_path = Path(os.environ["CHAOS_OUT_JSON"])

        dut._log.info("Starting Class 1: G_CTRL + TDM hot-switch storm (6 seeds)")
        c1_res = [await run_class1_seed(dut, host, s) for s in range(1001, 1007)]
        dut._log.info(f"Class 1 DONE: {sum(r['passed'] for r in c1_res)}/{len(c1_res)} ({time.monotonic()-t0:.1f}s)")
        for r in c1_res:
            if not r["passed"]:
                dut._log.warning(f"  C1 seed={r['seed']} FAIL: {r['errors']}")

        dut._log.info("Starting Class 2: TCAM + FLOW_RPT + Ext3 + RLE LA (6 seeds)")
        c2_res = [await run_class2_seed(dut, host, s) for s in range(2001, 2007)]
        dut._log.info(f"Class 2 DONE: {sum(r['passed'] for r in c2_res)}/{len(c2_res)} ({time.monotonic()-t0:.1f}s)")
        for r in c2_res:
            if not r["passed"]:
                dut._log.warning(f"  C2 seed={r['seed']} FAIL: {r['errors']}")

        dut._log.info("Starting Class 3: braavos_pair corners + T2/T3 isolation (6 seeds)")
        c3_res = [await run_class3_seed(dut, host, s) for s in range(3001, 3007)]
        dut._log.info(f"Class 3 DONE: {sum(r['passed'] for r in c3_res)}/{len(c3_res)} ({time.monotonic()-t0:.1f}s)")
        for r in c3_res:
            if not r["passed"]:
                dut._log.warning(f"  C3 seed={r['seed']} FAIL: {r['errors']}")

        dut._log.info("Starting Class 4: Ext1 live switch + 4-master SRAM#3 storm (6 seeds)")
        c4_res = [await run_class4_seed(dut, host, s) for s in range(4001, 4007)]
        dut._log.info(f"Class 4 DONE: {sum(r['passed'] for r in c4_res)}/{len(c4_res)} ({time.monotonic()-t0:.1f}s)")
        for r in c4_res:
            if not r["passed"]:
                dut._log.warning(f"  C4 seed={r['seed']} FAIL: {r['errors']}")

        dut._log.info("Starting Class 5: 10-30 Mbps Manchester DPLL sweep (25 drifted + 10 0-drift)")
        c5_res = await run_class5_sweep(dut, host, 50001)
        c5b_res = await run_class5_zero_drift(dut, host, 51001)
        dut._log.info(
            f"Class 5 DONE: drifted={sum(r['passed'] for r in c5_res)}/{len(c5_res)}, "
            f"zero_drift={sum(r['passed'] for r in c5b_res)}/{len(c5b_res)} ({time.monotonic()-t0:.1f}s)"
        )
        for r in c5_res:
            if not r["passed"]:
                dut._log.warning(f"  C5 idx={r['idx']} rate={r['rate_mbps']}M drift={r['drift_pct']}% FAIL: {r['errors']}")
        for r in c5b_res:
            if not r["passed"]:
                dut._log.warning(f"  C5b idx={r['idx']} rate={r['rate_mbps']}M 0-drift FAIL: {r['errors']}")

        classes = {
            "class1_gctrl_tdm_storm": {
                "passed": sum(1 for r in c1_res if r["passed"]),
                "total": len(c1_res),
                "trials": c1_res,
            },
            "class2_tcam_rpt_ext3_la": {
                "passed": sum(1 for r in c2_res if r["passed"]),
                "total": len(c2_res),
                "trials": c2_res,
            },
            "class3_braavos_pair_corners": {
                "passed": sum(1 for r in c3_res if r["passed"]),
                "total": len(c3_res),
                "trials": c3_res,
            },
            "class4_ext1_sram3_storm": {
                "passed": sum(1 for r in c4_res if r["passed"]),
                "total": len(c4_res),
                "trials": c4_res,
            },
            "class5_manchester_10_30m_sweep": {
                "passed": sum(1 for r in c5_res if r["passed"]),
                "total": len(c5_res),
                "trials": c5_res,
            },
            "class5b_manchester_0drift_10_30m": {
                "passed": sum(1 for r in c5b_res if r["passed"]),
                "total": len(c5b_res),
                "trials": c5b_res,
            },
        }
        tot_p = sum(c["passed"] for c in classes.values())
        tot_n = sum(c["total"] for c in classes.values())

        doc = {
            "target": "BRAAVOS v0.3.1 (6a3d276) Full-Chip Black-Box Corner-Case Chaos Fuzzer",
            "wall_time_s": round(time.monotonic() - t0, 2),
            "summary": {
                "passed": tot_p,
                "total": tot_n,
                "failed": tot_n - tot_p,
            },
            "classes": classes,
        }
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
        dut._log.info(f"Chaos Fuzzer DONE: {tot_p}/{tot_n} passed in {doc['wall_time_s']}s")


# =============================================================================
# Standalone CLI Launcher
# =============================================================================
def _ccfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def main() -> int:
    ap = argparse.ArgumentParser(description="BRAAVOS v0.3.1 Full-Chip Corner-Case Chaos Fuzzer")
    ap.add_argument(
        "--json-out",
        type=Path,
        default=Path("/tmp/wave11_chaos_ood/edge_case_chaos_results.json"),
    )
    args = ap.parse_args()

    build_dir = Path(tempfile.mkdtemp(prefix="chaos_v03_"))
    try:
        vvp_path = build_dir / "sim_chaos.vvp"
        sources = [
            SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            V01_SRC / "braavos_host_spi.v",
            V01_SRC / "braavos_fifo.v",
            V01_SRC / "braavos_crc.v",
            V01_SRC / "braavos_byte_engine.v",
            V01_SRC / "sram_bb.v",
            V02_RTL / "braavos_v02_barrel_core.v",
            V02_RTL / "braavos_v02_pin_fe.v",
            V02_RTL / "braavos_v02_la_fuzzer.v",
            V02_RTL / "braavos_v02_dpll.v",
            V02_RTL / "ext1_pin_glitch_filter.v",
            V02_RTL / "ext2_thread_xbar_dma.v",
            V02_RTL / "ext3_tcam_auto_fuzzer.v",
            V02_RTL / "braavos_pair.v",
            V02_RTL / "braavos_v02_top.v",
            TB_V,
        ]
        subprocess.run(
            [
                "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
                f"-I{V02_RTL}", "-s", "tb_v02",
                "-o", str(vvp_path),
                *(str(s) for s in sources),
            ],
            check=True,
            capture_output=True,
            text=True,
        )

        vpi_entry = _ccfg("--lib-entry", "vpi", "icarus")
        pygpi_bin = _ccfg("--python-bin")
        gpi_users = f"{_ccfg('--libpython')};{_ccfg('--pygpi-entry-point')}"

        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = pygpi_bin
        env["GPI_USERS"] = gpi_users
        env["CHAOS_FUZZ_COCOTB"] = "1"
        env["CHAOS_OUT_JSON"] = str(args.json_out.resolve())
        env["COCOTB_TEST_MODULES"] = "fuzz_v03_edge_cases"
        env["COCOTB_TOPLEVEL"] = "tb_v02"
        env["COCOTB_RESULTS_FILE"] = str(build_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "INFO"
        env["PYTHONDONTWRITEBYTECODE"] = "1"
        env["PYTHONPATH"] = f"{Path(__file__).resolve().parent}:{REPO_ROOT}:{SW_DIR}:{SPEC_DIR}:{VERIF_DIR}"

        rp = subprocess.run(["vvp", "-m", vpi_entry, str(vvp_path)], cwd=build_dir, env=env)
        if not args.json_out.exists():
            print("ERROR: Chaos fuzzer did not produce JSON report!")
            return 1

        doc = json.loads(args.json_out.read_text(encoding="utf-8"))
        print(f"\n=== BRAAVOS v0.3.1 Edge-Case Chaos Fuzzer Summary ({doc['wall_time_s']}s) ===")
        for cname, cdata in doc["classes"].items():
            print(f"  {cname:<34s}: {cdata['passed']}/{cdata['total']} PASS")
            for tr in cdata["trials"]:
                if not tr["passed"]:
                    print(f"    [FAIL] {tr}")
        s = doc["summary"]
        print(f"  TOTAL: {s['passed']}/{s['total']} PASS ({s['failed']} FAIL)")
        return 0 if (rp.returncode == 0 and s["failed"] == 0) else 1
    finally:
        shutil.rmtree(build_dir, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
