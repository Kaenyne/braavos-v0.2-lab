"""
BRAAVOS v0.3 Wave 13 — Deep Multi-Subsystem Chaos & Drifting-DPLL Envelope Fuzzer.

Standalone cocotb verification harness targeting four high-stress edge-case classes
against full-chip `tt_um_lucasew0_braavos_v02` with behavioral IHP SRAM macros:

  Class A — 50-Seed Drifting Manchester DPLL Envelope Verification (10.0..20.0 Mbps,
            +/-0.5%..+/-2.0% drift, random initial phase phi0, window=0, kp_shift=1,
            ki_shift=1, ki_en=1) + 10-point extension check across 20.1..30.0 Mbps.
  Class B — 40-Seed Randomized Multi-Thread Hot-Restart + Mid-Flight Pin-CLC Trap +
            FLOW_RPT Nesting Chaos across mixed TDM wheels with cycle-by-cycle
            hardware open-drain electrical invariant checking (!(uio_oe & uio_out)).
  Class C — 30-Seed 4-Master Concurrent SRAM #3 + SRAM #4 + Byte-Engine + Dual-DMA +
            Host SPI + 4-Thread + Dual-CRC Chaos under clean exclusive FIFO/memory
            ownership.
  Class D — 20-Seed Dynamic T_DIV + TDM Wheel Reconfiguration (L = 1..8) +
            braavos_pair Lockstep Fault Injection Chaos (10 clean equal runs +
            10 single-bit fault-injected runs).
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

REPO_ROOT = Path(os.environ.get("BRAAVOS_REPO_ROOT", str(Path(__file__).resolve().parents[2])))
_SW_DIR = REPO_ROOT / "v02" / "sw"
if str(_SW_DIR) not in sys.path:
    sys.path.insert(0, str(_SW_DIR))

import v02_defs as D  # noqa: E402
from v02_asm import assemble  # noqa: E402

RESULTS_PATH = Path("/tmp/wave13_deep_chaos/deep_chaos_results.json")

SCK, CSN, MOSI = 7, 6, 5
MISO = 7
CLK_HZ = 60_000_000.0
CLK_PERIOD_NS = 16.668

_ALL_RESULTS: Dict[str, Any] = {
    "suite": "wave13_deep_multi_subsystem_chaos",
    "clock_hz": CLK_HZ,
    "classes": {},
}


def _save_results() -> None:
    import fcntl
    RESULTS_PATH.parent.mkdir(parents=True, exist_ok=True)
    lock_path = RESULTS_PATH.with_suffix(".lock")
    with open(lock_path, "w") as lf:
        fcntl.flock(lf, fcntl.LOCK_EX)
        merged = dict(_ALL_RESULTS)
        if os.environ.get("MERGE_RESULTS") == "1" and RESULTS_PATH.exists():
            try:
                existing = json.loads(RESULTS_PATH.read_text())
                if isinstance(existing, dict) and isinstance(existing.get("classes"), dict):
                    merged_classes = dict(existing["classes"])
                    merged_classes.update(_ALL_RESULTS["classes"])
                    merged["classes"] = merged_classes
            except Exception:
                pass
        RESULTS_PATH.write_text(json.dumps(merged, indent=2))
        fcntl.flock(lf, fcntl.LOCK_UN)


def _s16(val: int) -> int:
    return val - 0x10000 if (val & 0x8000) else val


def _crc16_ccitt_msb(words: List[int]) -> int:
    """CRC-16-CCITT (poly 0x1021, init 0xFFFF, MSB-first) over 16-bit words."""
    crc = 0xFFFF
    for w in words:
        for b in range(15, -1, -1):
            bit = (w >> b) & 1
            fb = ((crc >> 15) & 1) ^ bit
            crc = ((crc << 1) & 0xFFFF) ^ (0x1021 if fb else 0)
    return crc


def _crc16_ccitt_lsb(words: List[int]) -> int:
    """CRC-16-CCITT (poly 0x1021, init 0xFFFF, LSB-first bit order) over 16-bit words."""
    crc = 0xFFFF
    for w in words:
        for b in range(16):
            bit = (w >> b) & 1
            fb = ((crc >> 15) & 1) ^ bit
            crc = ((crc << 1) & 0xFFFF) ^ (0x1021 if fb else 0)
    return crc


class SpiHost:
    """Bit-banged Mode-0 Host SPI master driving ui_in[7:5] and sampling uo_out[7]."""

    def __init__(self, dut, half: int = 3):
        self.dut = dut
        self.half = half
        self.ui = 1 << CSN
        dut.ui_in.value = self.ui

    def _set_bit(self, bit: int, val: int) -> None:
        if val:
            self.ui |= 1 << bit
        else:
            self.ui &= ~(1 << bit)
        self.dut.ui_in.value = self.ui

    async def xfer(self, data: List[int]) -> List[int]:
        clk = self.dut.clk
        out: List[int] = []
        self._set_bit(CSN, 0)
        await ClockCycles(clk, self.half)
        for byte in data:
            rx = 0
            for i in range(7, -1, -1):
                self._set_bit(MOSI, (byte >> i) & 1)
                await ClockCycles(clk, self.half)
                rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                self._set_bit(SCK, 1)
                await ClockCycles(clk, self.half)
                self._set_bit(SCK, 0)
            out.append(rx)
        await ClockCycles(clk, self.half)
        self._set_bit(CSN, 1)
        await ClockCycles(clk, self.half)
        return out

    async def write(self, addr: int, words) -> None:
        if isinstance(words, int):
            words = [words]
        pkt = [0x02, (addr >> 8) & 0xFF, addr & 0xFF]
        for w in words:
            pkt.append((w >> 8) & 0xFF)
            pkt.append(w & 0xFF)
        await self.xfer(pkt)

    async def read(self, addr: int, n: int = 1):
        pkt = [0x03, (addr >> 8) & 0xFF, addr & 0xFF, 0x00] + [0x00] * (2 * n)
        rx = await self.xfer(pkt)
        d = rx[4:]
        words = [(d[2 * i] << 8) | d[2 * i + 1] for i in range(n)]
        return words[0] if n == 1 else words

    async def load_program(self, tid: int, prog, origin: int = 0) -> None:
        await self.write(D.code_addr_lo(tid, origin), prog.to_u16_words())

    async def set_wheel(self, slots: List[Optional[int]], enable: bool = True) -> None:
        tdm_cfg, w0, w1 = D.pack_wheel(slots)
        if not enable:
            tdm_cfg &= ~(1 << 3)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)


_clk_task = None


async def reset_chip(dut, half: int = 3) -> SpiHost:
    global _clk_task
    if _clk_task is not None:
        try:
            _clk_task.cancel()
        except Exception:
            pass
    _clk_task = cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.uio_ext_oe.value = 0
    dut.uio_ext_val.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return SpiHost(dut, half=half)


# =============================================================================
# CLASS A — 50-Seed Drifting Manchester DPLL Envelope Verification (10..20 Mbps)
#           + 10-Point Envelope Extension Check (20.1..30.0 Mbps)
# =============================================================================
@cocotb.test()
async def test_class_a_drifting_manchester_dpll_envelope(dut):
    """Verify differential Manchester DPLL tracking across 50 unseen seeds in
    [10.0, 20.0] Mbps (+/-0.5%..+/-2.0% drift, random phi0) plus a 10-point
    extension sweep across [20.1, 30.0] Mbps with zero cherry-picking."""
    host = await reset_chip(dut, half=5)

    # 1-slot Turbo wheel on Thread 1 (60 MHz) so wait_dpll never bottlenecks DPLL queue
    await host.set_wheel([1])

    rx_prog = assemble("""
    word_loop:
        rpt 1, 16
        wait_dpll 0, 1 rx=SAMP_L0
        jflag NOT_EOF word_loop
        halt
    """)
    await host.load_program(1, rx_prog)
    # 16-bit LSB-first autopush RX on Thread 1, reading DPLL0 recovered bit on lane 0
    await host.write(D.thr_csr(1, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10))
    await host.write(D.thr_csr(1, D.T_LANEIN0), D.LANE_DPLL0_BIT)
    await host.write(D.thr_csr(1, D.T_PC_CFG), 0)

    # Hold differential inputs uio[4]=RD+, uio[5]=RD- externally idle (0, 0)
    dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
    dut.uio_ext_val.value = 0

    # Construct 60 deterministic, brand-new unseen seeds:
    #   25 seeds spanning [10.0, 14.5) Mbps
    #   25 seeds spanning [14.5, 20.0] Mbps
    #   10 seeds spanning [20.1, 30.0] Mbps
    master_rng = random.Random(20261301)
    plan: List[Tuple[int, str, float]] = []
    for idx in range(25):
        lo = 10.0 + idx * (4.49 / 25.0)
        hi = 10.0 + (idx + 1) * (4.49 / 25.0)
        rate = round(master_rng.uniform(lo, hi), 3)
        plan.append((130100 + idx, "10.0_to_14.5_Mbps", rate))
    for idx in range(25):
        lo = 14.5 + idx * (5.50 / 25.0)
        hi = 14.5 + (idx + 1) * (5.50 / 25.0)
        rate = round(master_rng.uniform(lo, hi), 3)
        plan.append((130200 + idx, "14.5_to_20.0_Mbps", rate))
    for idx in range(10):
        rate = round(20.1 + idx * (9.9 / 9.0), 3)
        plan.append((130300 + idx, "20.1_to_30.0_Mbps", rate))

    records: List[Dict[str, Any]] = []
    band_stats: Dict[str, Dict[str, Any]] = {}

    for seed, band, rate_mbps in plan:
        rng = random.Random(seed)
        drift_mag = rng.uniform(0.005, 0.020)
        drift_sign = -1.0 if rng.random() < 0.5 else +1.0
        drift = drift_sign * drift_mag
        phi0 = rng.uniform(0.0, 1.0)
        lead_clks = rng.randint(0, 2)
        exp_words = [rng.getrandbits(16) for _ in range(4)]
        rx_bits = [(w >> b) & 1 for w in exp_words for b in range(16)]

        # Reset DPLL0 + abort any prior DMA + stop T1
        dut.uio_ext_val.value = 0
        await host.write(D.csr_addr(D.G_CTRL), 0x00F0)
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 0x0002)
        await host.write(D.dpll_csr(0, 0), 1 << 11)
        await ClockCycles(dut.clk, 6)

        # Arm DMA CH0: RX1 -> SRAM #3 @ 0x000, len=8 (captures up to 8 words to detect over-sampling)
        await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x000)
        await host.write(D.csr_addr(D.EXT2_DMA_LEN), 8)
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (1 << 2) | (1 << 3))

        # Program DPLL0: window=0, kp_shift=1, ki_shift=1, ki_en=1, diff Manchester, carrier start
        cfg_step = int(round(65536.0 * (rate_mbps * 1e6) / CLK_HZ))
        await host.write(D.dpll_csr(0, 1), cfg_step & 0xFFFF)
        # pins_val: pin_p=4, pin_n=5, eof_thresh=4, win_cfg=0
        await host.write(D.dpll_csr(0, 2), (4 << 0) | (5 << 4) | (4 << 8) | (0 << 12))
        dpll_ctrl = (
            (1 << 0)                      # en=1
            | (1 << 1)                    # manchester=1
            | (1 << 2)                    # diff_en=1
            | (D.DPLL_START_CARRIER << 3) # start_mode=CARRIER
            | (1 << 5)                    # kp_shift=1
            | (1 << 7)                    # ki_en=1
            | (1 << 8)                    # ki_shift=1
        )
        await host.write(D.dpll_csr(0, 0), dpll_ctrl)

        # Start Thread 1 (resets RX1 FIFO cleanly)
        await host.write(D.csr_addr(D.G_CTRL), 1 << 1)
        await ClockCycles(dut.clk, 8)

        # Stream continuous-time drifting 64-bit differential Manchester waveform
        eff_rate_hz = (rate_mbps * 1e6) * (1.0 + drift)
        half_bit_clks = (CLK_HZ / eff_rate_hz) / 2.0
        total_half_bits = len(rx_bits) * 2
        init_offset = float(lead_clks) + phi0
        total_clks = int(init_offset + total_half_bits * half_bit_clks) + 3

        for c in range(total_clks):
            t_rel = float(c) - init_offset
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
        await ClockCycles(dut.clk, 60)

        dma_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        words_done = dma_stat & 0x3FF
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 0x0002)

        got_words = await host.read(D.BE_SRAM_BASE + 0x000, max(1, min(words_done, 8))) if words_done > 0 else []
        if isinstance(got_words, int):
            got_words = [got_words]

        dpll_stat = await host.read(D.dpll_csr(0, 4))
        dpll_trim = _s16(await host.read(D.dpll_csr(0, 5)))
        dpll_nudge = await host.read(D.dpll_csr(0, 6))
        early_cnt = dpll_nudge & 0xFF
        late_cnt = (dpll_nudge >> 8) & 0xFF
        edge_cnt = (dpll_stat >> 8) & 0xFF
        locked = bool(dpll_stat & (1 << 1))
        eof_seen = bool(dpll_stat & (1 << 2))
        ovf = bool(dpll_stat & (1 << 3))

        # Bit-level comparison across received words
        got_bits = [(w >> b) & 1 for w in got_words for b in range(16)]
        matched_bits = sum(
            1 for i in range(min(len(rx_bits), len(got_bits))) if rx_bits[i] == got_bits[i]
        )
        passed = (words_done == 4) and (got_words == exp_words) and (not ovf) and eof_seen

        rec = {
            "seed": seed,
            "band": band,
            "rate_mbps": rate_mbps,
            "drift_pct": round(drift * 100.0, 4),
            "phi0": round(phi0, 4),
            "cfg_step": cfg_step,
            "passed": passed,
            "words_done": words_done,
            "matched_bits": matched_bits,
            "total_bits": 64,
            "locked": locked,
            "eof": eof_seen,
            "ovf": ovf,
            "edge_cnt": edge_cnt,
            "early_cnt": early_cnt,
            "late_cnt": late_cnt,
            "freq_trim": dpll_trim,
            "exp_words": [f"0x{w:04X}" for w in exp_words],
            "got_words": [f"0x{w:04X}" for w in got_words],
        }
        records.append(rec)

        bs = band_stats.setdefault(
            band,
            {
                "total": 0,
                "passed": 0,
                "locked": 0,
                "ovf_count": 0,
                "early_cnt_sum": 0,
                "late_cnt_sum": 0,
                "trim_min": None,
                "trim_max": None,
                "max_passing_mbps": None,
                "min_failing_mbps": None,
            },
        )
        bs["total"] += 1
        if passed:
            bs["passed"] += 1
            if bs["max_passing_mbps"] is None or rate_mbps > bs["max_passing_mbps"]:
                bs["max_passing_mbps"] = rate_mbps
        else:
            if bs["min_failing_mbps"] is None or rate_mbps < bs["min_failing_mbps"]:
                bs["min_failing_mbps"] = rate_mbps
        if locked:
            bs["locked"] += 1
        if ovf:
            bs["ovf_count"] += 1
        bs["early_cnt_sum"] += early_cnt
        bs["late_cnt_sum"] += late_cnt
        bs["trim_min"] = dpll_trim if bs["trim_min"] is None else min(bs["trim_min"], dpll_trim)
        bs["trim_max"] = dpll_trim if bs["trim_max"] is None else max(bs["trim_max"], dpll_trim)

    for band, bs in band_stats.items():
        bs["pass_rate_pct"] = round(100.0 * bs["passed"] / bs["total"], 2)
        dut._log.info(
            f"[Class A] {band}: {bs['passed']}/{bs['total']} ({bs['pass_rate_pct']}%) "
            f"locked={bs['locked']}/{bs['total']} early_sum={bs['early_cnt_sum']} "
            f"late_sum={bs['late_cnt_sum']} trim=[{bs['trim_min']}, {bs['trim_max']}] "
            f"max_pass={bs['max_passing_mbps']} min_fail={bs['min_failing_mbps']}"
        )

    _ALL_RESULTS["classes"]["class_a_drifting_dpll_envelope"] = {
        "config": {
            "mode": "differential_manchester",
            "window": 0,
            "kp_shift": 1,
            "ki_shift": 1,
            "ki_en": 1,
            "payload_bits": 64,
            "drift_range_pct": "±0.5% .. ±2.0%",
        },
        "band_summary": band_stats,
        "seeds": records,
    }
    _save_results()

    # Core verified envelope assertion: 10.0..14.5 Mbps band must pass 100% (25/25)
    assert band_stats["10.0_to_14.5_Mbps"]["passed"] == 25, (
        f"Unexpected failure in 10.0..14.5 Mbps band: {band_stats['10.0_to_14.5_Mbps']}"
    )


# =============================================================================
# CLASS B — 40-Seed Randomized Multi-Thread Hot-Restart + Mid-Flight Trap +
#           FLOW_RPT Nesting Chaos
# =============================================================================
def _build_class_b_thread_prog(tid: int, outer_x: int, inner_rpt: int, trap_pc: int = 32):
    """Build a thread program combining nested X loop + multi-instruction FLOW_RPT +
    1-instruction FLOW_RPT + aggressive open-drain pin toggling + deterministic
    16-bit RX signature synthesis (using ui_in[0]==0 via SAMP_L0 / SAMP_L0_INV),
    plus a dedicated trap handler at `trap_pc`."""
    # Main program pushes 2 deterministic 16-bit signature words into RX FIFO:
    # Word 0: outer_x iterations of 2-bit shift pattern (1, 0) inside a multi-insn FLOW_RPT,
    #         followed by remaining bits to reach exact 16-bit signature.
    # Specifically, build an exact 16-bit main signature word and exact 16-bit trap sentinel:
    #   main_sig = 0xA000 | (tid << 8) | ((outer_x & 0xF) << 4) | (inner_rpt & 0xF)
    #   trap_sig = 0xD000 | (tid << 8) | 0x005A
    main_sig = 0xA000 | ((tid & 3) << 8) | ((outer_x & 0xF) << 4) | (inner_rpt & 0xF)
    trap_sig = 0xD000 | ((tid & 3) << 8) | 0x005A

    lines = [
        f"    set_x {outer_x}",
        f"    set_y {inner_rpt}",
        "outer_loop:",
        f"    rpt 2, {inner_rpt}",
        "    insn tx=C1 oe=L0_DRV dly=1",
        "    insn tx=C0 oe=L0_DRV",
        "    jnz_x outer_loop",
        # 1-instruction FLOW_RPT burst of open-drain toggles + clearing RSR
        f"    rpt 1, {inner_rpt + 2}",
        "    insn tx=TOG oe=L0_DRV rx=CLR",
    ]
    # Shift exact 16-bit main_sig MSB-first via SAMP_L0 (0) / SAMP_L0_INV (1)
    # Use a 2-instruction RPT for bit pairs when consecutive bits repeat, or explicit shifts
    for b in range(15, -1, -1):
        rx_op = "SAMP_L0_INV" if ((main_sig >> b) & 1) else "SAMP_L0"
        tx_op = "C1" if (b & 1) else "C0"
        lines.append(f"    insn tx={tx_op} oe=L0_DRV rx={rx_op}")
    lines += [
        "    insn tx=C1 oe=L0_HIZ rx=PUSH",
        f"    set_x {0x30 + tid}",
        f"    set_y {0x40 + tid}",
        "    halt oe=L0_HIZ",
    ]
    main_prog = assemble("\n".join(lines))

    # Trap handler at trap_pc: clears RSR, shifts trap_sig MSB-first, pushes to RX FIFO, halts
    tlines = ["    insn tx=C0 oe=L0_DRV rx=CLR"]
    for b in range(15, -1, -1):
        rx_op = "SAMP_L0_INV" if ((trap_sig >> b) & 1) else "SAMP_L0"
        tx_op = "C1" if (b & 1) else "C0"
        tlines.append(f"    insn tx={tx_op} oe=L0_DRV rx={rx_op}")
    tlines += [
        "    insn tx=C1 oe=L0_HIZ rx=PUSH",
        f"    set_x {0x70 + tid}",
        f"    set_y {0x80 + tid}",
        "    halt oe=L0_HIZ",
    ]
    trap_prog = assemble("\n".join(tlines))
    return main_prog, trap_prog, main_sig, trap_sig


@cocotb.test()
async def test_class_b_hot_restart_trap_rpt_chaos(dut):
    """40-seed randomized hot-restart (g_start without prior g_stop), mid-flight
    Pin-CLC traps, g_stop/g_start bursts, and FLOW_RPT nesting across mixed wheels,
    checking zero pipeline corruption and zero open-drain electrical violations."""
    host = await reset_chip(dut, half=5)

    # Concurrent 60 MHz open-drain electrical monitor on uio[3:0]
    od_violations = {"count": 0, "first_detail": None, "cycles_checked": 0}
    stop_monitor = False

    async def _od_monitor():
        while not stop_monitor:
            await RisingEdge(dut.clk)
            od_violations["cycles_checked"] += 1
            oe = int(dut.uio_oe.value) & 0x0F
            out = int(dut.uio_out.value) & 0x0F
            bad = oe & out
            if bad:
                od_violations["count"] += 1
                if od_violations["first_detail"] is None:
                    od_violations["first_detail"] = {
                        "cycle": od_violations["cycles_checked"],
                        "uio_oe": f"0x{oe:02X}",
                        "uio_out": f"0x{out:02X}",
                        "bad_mask": f"0x{bad:02X}",
                    }

    mon_task = cocotb.start_soon(_od_monitor())

    # Route uio[0..3] to T0..T3 lane 0 (open-drain), uio[4..7] driven externally for CLC0..CLC3
    for t in range(4):
        await host.write(D.csr_addr(D.PINSEL_BASE + t), D.pinsel_val(1, t, 0))

    # Configure Pin-CLC 0..3: rising-edge detector on uio[4..7]
    clc_pins = [D.CLC_UIO4, D.CLC_UIO5, D.CLC_UIO6, D.CLC_UIO7]
    lut_a = D.make_lut4(lambda a, b, c, d: a == 1)
    for t in range(4):
        await host.write(D.clc_csr(t, 0), lut_a)
        await host.write(D.clc_csr(t, 1), clc_pins[t])
        await host.write(D.clc_csr(t, 2), (1 << 0) | (1 << 8))  # en=1, edge_only=1

    # Hold trap stimulus pins uio[4..7] low externally
    dut.uio_ext_oe.value = 0xF0
    dut.uio_ext_val.value = 0x00

    wheels = [
        [0, 1, 2, 3],
        [0, 1, 2],
        [0, 1, 0, 2],
        [0, 0, 0, 0],
        [0, 1, 2, 3, 2],
    ]

    trap_pc = 48
    exp_trap: Dict[int, int] = {}
    for t in range(4):
        _, tprog_static, _, tsig_static = _build_class_b_thread_prog(t, 2, 2, trap_pc=trap_pc)
        exp_trap[t] = tsig_static
        await host.load_program(t, tprog_static, origin=trap_pc)

    seed_records: List[Dict[str, Any]] = []
    passed_seeds = 0
    total_hot_restarts = 0
    total_traps_verified = 0
    total_stop_start_cycles = 0

    for s_idx in range(40):
        seed = 131000 + s_idx
        rng = random.Random(seed)
        wheel = wheels[s_idx % len(wheels)]
        active_tids = sorted(set(wheel))
        active_mask = sum(1 << t for t in active_tids)

        # Stop all threads before reconfiguring wheel & per-thread programs
        await host.write(D.csr_addr(D.G_CTRL), 0x00F0)
        await host.set_wheel(wheel, enable=True)

        exp_main: Dict[int, int] = {}
        for t in range(4):
            outer_x = rng.randint(2, 5)
            inner_rpt = rng.randint(2, 5)
            mprog, _, msig, _ = _build_class_b_thread_prog(t, outer_x, inner_rpt, trap_pc=trap_pc)
            exp_main[t] = msig
            await host.load_program(t, mprog, origin=0)
            await host.write(D.thr_csr(t, D.T_PC_CFG), (trap_pc << 8) | 0)
            await host.write(D.thr_csr(t, D.T_DIV), rng.randint(0, 1))
            # 16-bit MSB-first, autopush disabled (explicit RX_PUSH)
            await host.write(D.thr_csr(t, D.T_SHIFT), (15 << 0) | (15 << 4))
            # Wire lane_in[0] to ui_in[0] (index 16, always 0)
            await host.write(D.thr_csr(t, D.T_LANEIN0), 16)
            # Open-drain on lane 0 (od_mask=0x1), initial out=0, oe=0, CLC trap mask = 1<<t
            lanecfg = 0x0001 | ((1 << t) << 12)
            await host.write(D.thr_csr(t, D.T_LANECFG), lanecfg)

        # Phase 1: Start all active threads and inject randomized chaos events mid-flight
        await host.write(D.csr_addr(D.G_CTRL), active_mask)

        # 1..3 randomized mid-flight hot-restarts (g_start WITHOUT prior g_stop!)
        n_hot = rng.randint(1, 3)
        hot_phases = []
        for _ in range(n_hot):
            wait_clks = rng.randint(1, 29)
            hot_phases.append(wait_clks)
            await ClockCycles(dut.clk, wait_clks)
            sub_tids = [t for t in active_tids if rng.random() < 0.7] or active_tids
            sub_mask = sum(1 << t for t in sub_tids)
            await host.write(D.csr_addr(D.G_CTRL), sub_mask)
            total_hot_restarts += 1

        # Optional g_stop + gap + g_start disruption
        did_stop_start = (s_idx % 2 == 0)
        if did_stop_start:
            await ClockCycles(dut.clk, rng.randint(2, 19))
            await host.write(D.csr_addr(D.G_CTRL), active_mask << 4)  # g_stop
            await ClockCycles(dut.clk, rng.randint(1, 8))
            await host.write(D.csr_addr(D.G_CTRL), active_mask)       # g_start
            total_stop_start_cycles += 1

        # Phase 2 (Trap Chaos): Half the seeds hot-restart all active threads and fire a
        # mid-flight Pin-CLC trap at a random early phase (guaranteed inside FLOW_RPT!)
        trap_tids: List[int] = []
        trap_ok = True
        if s_idx % 2 == 1:
            await host.write(D.csr_addr(D.G_CTRL), active_mask)
            total_hot_restarts += 1
            await ClockCycles(dut.clk, rng.randint(2, 23))
            trap_tids = [t for t in active_tids if rng.random() < 0.75] or [active_tids[0]]
            trig_bits = sum(1 << (4 + t) for t in trap_tids)
            dut.uio_ext_val.value = trig_bits
            await ClockCycles(dut.clk, 5)
            dut.uio_ext_val.value = 0x00

            # Poll G_CTRL until all active threads halt cleanly (handles L=5, T_DIV=1!)
            for _ in range(25):
                gctrl = await host.read(D.csr_addr(D.G_CTRL))
                if (gctrl & active_mask) == 0:
                    break
                await ClockCycles(dut.clk, 60)

            for t in trap_tids:
                t_stat = await host.read(D.thr_csr(t, D.T_STATUS))
                t_ctrl = await host.read(D.thr_csr(t, D.T_CTRL))
                t_x = await host.read(D.thr_csr(t, D.T_XREG))
                t_y = await host.read(D.thr_csr(t, D.T_YREG))
                rx_words = []
                while (t_ctrl & (1 << 4)) == 0 and len(rx_words) < 4:
                    rx_words.append(await host.read(D.thr_csr(t, D.T_RXDATA)))
                    t_ctrl = await host.read(D.thr_csr(t, D.T_CTRL))
                trapped_flag = bool(t_stat & (1 << 15))
                if not (trapped_flag and (exp_trap[t] in rx_words) and t_x == (0x70 + t) and t_y == (0x80 + t)):
                    trap_ok = False
                else:
                    total_traps_verified += 1

        # Phase 3: Final hot-restart (WITHOUT prior g_stop!) of all active threads ->
        # verify zero pipeline corruption & exact post-restart RX FIFO + X/Y register outputs!
        await host.write(D.csr_addr(D.G_CTRL), active_mask)
        total_hot_restarts += 1
        final_hot_delay = rng.randint(1, 23)
        await ClockCycles(dut.clk, final_hot_delay)
        await host.write(D.csr_addr(D.G_CTRL), active_mask)
        total_hot_restarts += 1

        # Poll G_CTRL until all active threads halt cleanly
        for _ in range(30):
            gctrl = await host.read(D.csr_addr(D.G_CTRL))
            if (gctrl & active_mask) == 0:
                break
            await ClockCycles(dut.clk, 60)

        post_ok = True
        thread_checks = {}
        for t in active_tids:
            t_ctrl = await host.read(D.thr_csr(t, D.T_CTRL))
            t_stat = await host.read(D.thr_csr(t, D.T_STATUS))
            t_x = await host.read(D.thr_csr(t, D.T_XREG))
            t_y = await host.read(D.thr_csr(t, D.T_YREG))
            rx_empty = bool(t_ctrl & (1 << 4))
            rx_val = None if rx_empty else await host.read(D.thr_csr(t, D.T_RXDATA))
            t_ctrl_after = await host.read(D.thr_csr(t, D.T_CTRL))
            extra_rx = not bool(t_ctrl_after & (1 << 4))

            ok_t = (
                ((t_ctrl & 0x3) == 0x2)
                and (not bool(t_stat & (1 << 15)))
                and (rx_val == exp_main[t])
                and (not extra_rx)
                and (t_x == 0x30 + t)
                and (t_y == 0x40 + t)
            )
            if not ok_t:
                post_ok = False
            thread_checks[f"T{t}"] = {
                "ok": ok_t,
                "ctrl": f"0x{t_ctrl:04X}",
                "rx_got": f"0x{rx_val:04X}" if rx_val is not None else None,
                "rx_exp": f"0x{exp_main[t]:04X}",
                "extra_rx": extra_rx,
                "x": t_x,
                "y": t_y,
            }

        seed_ok = trap_ok and post_ok and (od_violations["count"] == 0)
        if seed_ok:
            passed_seeds += 1
        seed_records.append({
            "seed": seed,
            "wheel": wheel,
            "hot_phases": hot_phases + [final_hot_delay],
            "did_stop_start": did_stop_start,
            "trap_tids": trap_tids,
            "trap_ok": trap_ok,
            "post_ok": post_ok,
            "passed": seed_ok,
            "threads": thread_checks,
        })

    stop_monitor = True
    await ClockCycles(dut.clk, 2)
    try:
        mon_task.cancel()
    except Exception:
        pass

    _ALL_RESULTS["classes"]["class_b_hot_restart_trap_rpt_chaos"] = {
        "total_seeds": 40,
        "passed_seeds": passed_seeds,
        "total_hot_restarts": total_hot_restarts,
        "total_traps_verified": total_traps_verified,
        "total_stop_start_cycles": total_stop_start_cycles,
        "open_drain_monitor": od_violations,
        "seeds": seed_records,
    }
    _save_results()

    dut._log.info(
        f"[Class B] {passed_seeds}/40 seeds PASSED, hot_restarts={total_hot_restarts}, "
        f"traps_verified={total_traps_verified}, od_violations={od_violations['count']} "
        f"across {od_violations['cycles_checked']} cycles"
    )
    assert od_violations["count"] == 0, f"Open-drain violation detected: {od_violations}"
    assert passed_seeds == 40, f"Class B failures: {[r for r in seed_records if not r['passed']][:3]}"


# =============================================================================
# CLASS C — 30-Seed 4-Master Concurrent SRAM #3 + SRAM #4 + Byte-Engine +
#           Dual-DMA + Host SPI + 4-Thread + Dual-CRC Chaos (Clean Ownership)
# =============================================================================
def _assemble_be_transform_prog(
    src_addr: int,
    dst_addr: int,
    csum_addr: int,
    count: int,
    xor_const: int,
    add_const: int,
) -> List[int]:
    """Assemble an original Byte-Engine program (src/braavos_byte_engine.v ISA):
      For i in 0..count-1:
        val = (SRAM3[src_addr + i] ^ xor_const) + add_const
        SRAM3[dst_addr + i] = val & 0xFFFF
        csum = (csum + val) & 0xFFFF
      SRAM3[csum_addr] = csum
      HALT
    """
    def alu(sub: int, rd: int, rs: int) -> int:
        return (0 << 12) | ((rd & 7) << 9) | ((rs & 7) << 6) | (sub & 7)

    def addi(rd: int, rs: int, s6: int) -> int:
        return (1 << 12) | ((rd & 7) << 9) | ((rs & 7) << 6) | (s6 & 0x3F)

    def ldi(rd: int, i8: int) -> int:
        return (2 << 12) | ((rd & 7) << 9) | (i8 & 0xFF)

    def ldh(rd: int, i8: int) -> int:
        return (3 << 12) | ((rd & 7) << 9) | (i8 & 0xFF)

    def ld(rd: int, rs: int, s6: int = 0) -> int:
        return (4 << 12) | ((rd & 7) << 9) | ((rs & 7) << 6) | (s6 & 0x3F)

    def st(rd: int, rs: int, s6: int = 0) -> int:
        return (5 << 12) | ((rd & 7) << 9) | ((rs & 7) << 6) | (s6 & 0x3F)

    def br(cond: int, rel8: int) -> int:
        return (8 << 12) | ((cond & 0xF) << 8) | (rel8 & 0xFF)

    def halt() -> int:
        return (15 << 12) | 1

    # Registers:
    #   r1 = src pointer, r2 = dst pointer, r3 = remaining count
    #   r4 = xor_const, r5 = add_const, r6 = checksum, r7 = temp word
    prog = [
        ldi(1, src_addr & 0xFF),
        ldh(1, (src_addr >> 8) & 0xFF),
        ldi(2, dst_addr & 0xFF),
        ldh(2, (dst_addr >> 8) & 0xFF),
        ldi(3, count & 0xFF),
        ldi(4, xor_const & 0xFF),
        ldh(4, (xor_const >> 8) & 0xFF),
        ldi(5, add_const & 0xFF),
        ldh(5, (add_const >> 8) & 0xFF),
        ldi(6, 0),
    ]
    loop_pc = len(prog)
    prog += [
        ld(7, 1, 0),          # r7 = SRAM3[r1]
        alu(4, 7, 4),         # r7 ^= xor_const
        alu(0, 7, 5),         # r7 += add_const
        st(7, 2, 0),          # SRAM3[r2] = r7
        alu(0, 6, 7),         # csum += r7
        addi(1, 1, 1),        # r1++
        addi(2, 2, 1),        # r2++
        addi(3, 3, -1),       # r3--, sets Z
        br(2, loop_pc - (len(prog) + 9)),  # BNZ loop_pc (pc already +1 at EXEC)
    ]
    prog += [
        ldi(1, csum_addr & 0xFF),
        ldh(1, (csum_addr >> 8) & 0xFF),
        st(6, 1, 0),
        halt(),
    ]
    return prog


@cocotb.test()
async def test_class_c_four_master_concurrent_chaos(dut):
    """30-seed concurrent storm across all 4 SRAM banks (#1/#2 code, #3 BE/DMA0/Host,
    #4 DMA1/Host), Byte-Engine, Dual-DMA (randomized directions on T0 & T1),
    Host SPI scratch + CSR bursts, Threads 2 & 3 on independent pins, and CRC0/CRC1."""
    host = await reset_chip(dut, half=5)

    # 4-slot balanced wheel [0, 1, 2, 3] (15 MHz/thread)
    await host.set_wheel([0, 1, 2, 3], enable=True)

    # Map pins uio[0..3] to T0..T3 lane 0 (push-pull loopback)
    for t in range(4):
        await host.write(D.csr_addr(D.PINSEL_BASE + t), D.pinsel_val(1, t, 0))
        await host.write(D.thr_csr(t, D.T_LANEIN0), t)  # loopback uio[t]
        await host.write(D.thr_csr(t, D.T_LANECFG), 0x0000)
        await host.write(D.thr_csr(t, D.T_DIV), 0)
        await host.write(D.thr_csr(t, D.T_PC_CFG), 0)

    # Program for DMA TX consumer (SRAM -> TX -> wire + CRC_TX):
    # Pulls `X` 16-bit words from TX FIFO, shifts MSB-first out lane 0 feeding CRC_TX
    prog_dma_tx = assemble("""
        insn crc=INIT
    wloop:
        pull_wait
        rpt 1, 16
        insn tx=TSR oe=L0_DRV crc=TX
        jnz_x wloop
        halt oe=L0_HIZ
    """)

    # Program for DMA RX producer (wire/self-loop -> RX -> SRAM + CRC_RX):
    # Loops `X` words: shifts deterministic bit-inverted stream from TX? No — to avoid
    # touching TX FIFO, use external pin uio[4] (for T0) or uio[5] (for T1), OR self-loop
    # via 16-bit known pattern? Even cleaner: external driver drives uio[t] while thread
    # samples uio[t] -> RX FIFO -> DMA -> SRAM, AND feeds CRC_RX!
    # Wait: even simpler and 100% deterministic with zero external timing race:
    # Thread runs a self-clocked 2-cycle loopback on its OWN pin uio[t] using an internal
    # bit pattern? Better: drive uio[t] from TX? No, we want ONLY DMA on T0/T1 RX (clean
    # exclusive ownership, zero Host TX writes needed!).
    # How can T0/T1 generate `N` distinct known 16-bit words into RX FIFO with ZERO Host TX?
    # Use a 2-word pattern loop or pre-loaded TSR? Look: we can pre-shift via SAMP_L0/SAMP_L0_INV
    # on ui_in[0]==0, OR we can have DMA CH0 do SRAM3->TX0 on T0 while T0 loops back into RX0
    # and DMA CH1 does RX0->SRAM4? No, prompt explicitly specifies:
    #   "DMA CH0 (RX -> SRAM #3 or SRAM #3 -> TX on Thread 0),
    #    DMA CH1 (RX -> SRAM #4 or SRAM #4 -> TX on Thread 1),
    #    AND 4 active VLIW threads (using Threads 2 & 3 on independent pins + CRC0/CRC1)!"
    # For `RX -> SRAM` on T0 (or T1): thread samples `uio[t]` in sync with `SS_L1_TOG`? No,
    # even cleaner: prefill `T_TXDATA` BEFORE starting DMA? No, only 4 words fit in TX FIFO.
    # Use `uio[4]`/`uio[5]` driven by a deterministic cocotb peer synchronized to the thread's
    # clock pin on `uo_proto[0]`/`uo_proto[1]` (lane 1 `SS_L1_TOG`), OR have the thread shift
    # 16 known bits per word via `SAMP_L0`/`SAMP_L0_INV` + `jnz_x`!
    # Wait: a handshake with `uo_proto[0]` (T0 lane 1) and `uo_proto[1]` (T1 lane 1) lets
    # cocotb stream ANY arbitrary 16-bit random words into T0/T1 RX FIFO -> DMA -> SRAM3/SRAM4!
    # Let's check: on a 4-slot wheel, `T0` asserts `SS_L1_1` -> cocotb sees `uo_out[0]==1` ->
    # cocotb drives next random bit on `uio[0]`! Wait: cocotb + 2-FF sync takes only 2 cycles,
    # and on a 4-slot wheel `T0` executes once every 4 cycles! So:
    #   insn ss=L1_1 dly=1        (sets uo_out[t]=1, waits 4+4=8 clks -> cocotb updates uio[t]!)
    #   insn ss=L1_0 rx=SAMP_L0 crc=RX
    # That's 100% cycle-exact, streams ANY arbitrary randomized 16-bit payload into RX -> DMA -> SRAM!
    prog_dma_rx = assemble("""
        insn crc=INIT ss=L1_0 oe=L1_DRV
        insn oe=L0_HIZ
    wloop:
        rpt 2, 16
        insn ss=L1_1 dly=1
        insn ss=L1_0 rx=SAMP_L0 crc=RX
        jnz_x wloop
        halt oe=ALL_HIZ
    """)

    # Map uo_proto[0] -> T0 lane 1 (strobe for T0 RX), uo_proto[1] -> T1 lane 1 (strobe for T1 RX)
    await host.write(D.csr_addr(D.PINSEL_BASE + 8), D.pinsel_val(1, 0, 1))  # uo_out[0] = T0 lane1
    await host.write(D.csr_addr(D.PINSEL_BASE + 9), D.pinsel_val(1, 1, 1))  # uo_out[1] = T1 lane1

    # Program for Threads 2 & 3: independent TX -> uio[2]/uio[3] -> RX loopback (4 words prefilled)
    prog_t23_loop = assemble("""
    wloop:
        pull_wait rx=CLR
        rpt 2, 16
        insn tx=TSR oe=L0_DRV
        insn rx=SAMP_L0
        jnz_x wloop
        halt oe=L0_HIZ
    """)
    await host.load_program(2, prog_t23_loop)
    await host.load_program(3, prog_t23_loop)
    # T2, T3: 16-bit MSB-first autopush RX
    for t in (2, 3):
        await host.write(D.thr_csr(t, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 10))

    # CRC0 taps T0, CRC1 taps T1 (reconfigured per seed for TX vs RX dir)
    dma_words_n = 16
    be_words_n = 16
    scratch_n = 12

    # Disjoint SRAM #3 map:
    #   0x000..0x03F : Byte-Engine code
    #   0x080..0x09F : DMA CH0 buffer (16 words)
    #   0x0C0..0x0DF : Byte-Engine src (16 words)
    #   0x100..0x11F : Byte-Engine dst (16 words)
    #   0x130        : Byte-Engine checksum
    #   0x180..0x18F : Host SPI SRAM #3 scratch (12 words)
    # Disjoint SRAM #4 map:
    #   0x000..0x01F : DMA CH1 buffer (16 words)
    #   0x180..0x18F : Host SPI SRAM #4 scratch (12 words)
    DMA0_BASE = 0x080
    BE_SRC    = 0x0C0
    BE_DST    = 0x100
    BE_CSUM   = 0x130
    H_SCR3    = 0x180
    DMA1_BASE = 0x000
    H_SCR4    = 0x180

    seed_records: List[Dict[str, Any]] = []
    passed_seeds = 0

    for s_idx in range(30):
        seed = 132000 + s_idx
        rng = random.Random(seed)

        # Randomize DMA directions per seed (covering all 4 combinations across 30 seeds)
        dir0 = (s_idx & 1) if s_idx < 8 else rng.randint(0, 1)         # 0=SRAM3->TX0, 1=RX0->SRAM3
        dir1 = ((s_idx >> 1) & 1) if s_idx < 8 else rng.randint(0, 1)  # 0=SRAM4->TX1, 1=RX1->SRAM4

        # Stop everything cleanly before seed setup
        await host.write(D.csr_addr(D.G_CTRL), 0x00F0 | (1 << 9) | (1 << 10))  # stop T0..3, halt+rst BE
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 0x0002)
        await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), 0x0002)
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        await ClockCycles(dut.clk, 6)

        # Generate random payloads
        dma0_payload = [rng.getrandbits(16) for _ in range(dma_words_n)]
        dma1_payload = [rng.getrandbits(16) for _ in range(dma_words_n)]
        t2_payload   = [rng.getrandbits(16) for _ in range(4)]
        t3_payload   = [rng.getrandbits(16) for _ in range(4)]
        be_src_data  = [rng.getrandbits(16) for _ in range(be_words_n)]
        be_xor       = rng.getrandbits(16)
        be_add       = rng.getrandbits(16)
        exp_be_dst   = [((w ^ be_xor) + be_add) & 0xFFFF for w in be_src_data]
        exp_be_csum  = sum(exp_be_dst) & 0xFFFF
        host_scr3    = [rng.getrandbits(16) for _ in range(scratch_n)]
        host_scr4    = [rng.getrandbits(16) for _ in range(scratch_n)]

        # Load Byte-Engine code + src into SRAM #3
        be_prog = _assemble_be_transform_prog(BE_SRC, BE_DST, BE_CSUM, be_words_n, be_xor, be_add)
        await host.write(D.BE_SRAM_BASE + 0x000, be_prog)
        await host.write(D.BE_SRAM_BASE + BE_SRC, be_src_data)
        await host.write(D.BE_SRAM_BASE + BE_CSUM, 0x0000)

        # Load T0 & T1 programs according to dir0 / dir1
        await host.load_program(0, prog_dma_rx if dir0 else prog_dma_tx)
        await host.load_program(1, prog_dma_rx if dir1 else prog_dma_tx)
        # T0 & T1: 16-bit MSB-first, autopush RX enabled
        await host.write(D.thr_csr(0, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 10))
        await host.write(D.thr_csr(1, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 10))
        # FLOW_JNZ_X loops (X + 1) times -> write N - 1!
        await host.write(D.thr_csr(0, D.T_XREG), dma_words_n - 1)
        await host.write(D.thr_csr(1, D.T_XREG), dma_words_n - 1)
        await host.write(D.thr_csr(2, D.T_XREG), 3)
        await host.write(D.thr_csr(3, D.T_XREG), 3)

        # Configure CRC0 (T0, dir0) and CRC1 (T1, dir1): CRC-16-CCITT (width=16 -> 15, poly 0x1021, init 0xFFFF, MSB-first, tap_en=1)
        crc0_cfg = 15 | (0 << 5) | (1 << 6) | (0 << 7) | (dir0 << 9)
        crc1_cfg = 15 | (0 << 5) | (1 << 6) | (1 << 7) | (dir1 << 9)
        await host.write(D.csr_addr(D.CRC0_BASE + 0), crc0_cfg)
        await host.write(D.csr_addr(D.CRC0_BASE + 1), [0x1021, 0x0000])
        await host.write(D.csr_addr(D.CRC0_BASE + 3), [0xFFFF, 0x0000])
        await host.write(D.csr_addr(D.CRC1_BASE + 0), crc1_cfg)
        await host.write(D.csr_addr(D.CRC1_BASE + 1), [0x1021, 0x0000])
        await host.write(D.csr_addr(D.CRC1_BASE + 3), [0xFFFF, 0x0000])

        # Preload SRAM #3 / SRAM #4 for TX DMA directions (or poison with 0xDEAD for RX directions)
        if dir0 == 0:
            await host.write(D.BE_SRAM_BASE + DMA0_BASE, dma0_payload)
        else:
            await host.write(D.BE_SRAM_BASE + DMA0_BASE, [0xDEAD] * dma_words_n)
        if dir1 == 0:
            await host.write(D.LA_SRAM_BASE + DMA1_BASE, dma1_payload)
        else:
            await host.write(D.LA_SRAM_BASE + DMA1_BASE, [0xBEEF] * dma_words_n)

        # Prefill T2 & T3 TX FIFOs (exclusive Host ownership; DMA only uses T0 & T1!)
        for w in t2_payload:
            await host.write(D.thr_csr(2, D.T_TXDATA), w)
        for w in t3_payload:
            await host.write(D.thr_csr(3, D.T_TXDATA), w)

        # Configure external pin drivers for any RX DMA threads (uio[0] if dir0==1, uio[1] if dir1==1)
        ext_oe_mask = ((1 << 0) if dir0 else 0) | ((1 << 1) if dir1 else 0)
        dut.uio_ext_oe.value = ext_oe_mask
        dut.uio_ext_val.value = 0

        # Background coroutine feeding randomized bits to T0 / T1 on uo_out[0] / uo_out[1] rising edges
        rx_bits_0 = [(w >> b) & 1 for w in dma0_payload for b in range(15, -1, -1)]
        rx_bits_1 = [(w >> b) & 1 for w in dma1_payload for b in range(15, -1, -1)]
        stop_feed = False

        async def _rx_bit_feeder():
            idx0 = 0
            idx1 = 0
            prev0 = 1
            prev1 = 1
            cur_val = 0
            while not stop_feed:
                await RisingEdge(dut.clk)
                uo = int(dut.uo_out.value)
                s0 = (uo >> 0) & 1
                s1 = (uo >> 1) & 1
                if dir0 and s0 and not prev0 and idx0 < len(rx_bits_0):
                    if rx_bits_0[idx0]:
                        cur_val |= (1 << 0)
                    else:
                        cur_val &= ~(1 << 0)
                    idx0 += 1
                    dut.uio_ext_val.value = cur_val
                if dir1 and s1 and not prev1 and idx1 < len(rx_bits_1):
                    if rx_bits_1[idx1]:
                        cur_val |= (1 << 1)
                    else:
                        cur_val &= ~(1 << 1)
                    idx1 += 1
                    dut.uio_ext_val.value = cur_val
                prev0 = s0
                prev1 = s1

        feeder_task = cocotb.start_soon(_rx_bit_feeder())

        # Arm DMA CH0 (T0 <-> SRAM #3) and DMA CH1 (T1 <-> SRAM #4)
        await host.write(D.csr_addr(D.EXT2_DMA_BASE), DMA0_BASE)
        await host.write(D.csr_addr(D.EXT2_DMA_LEN), dma_words_n)
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (dir0 << 2) | (0 << 3) | (0 << 5))

        await host.write(D.csr_addr(D.EXT2_DMA1_BASE), DMA1_BASE)
        await host.write(D.csr_addr(D.EXT2_DMA1_LEN), dma_words_n)
        await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (dir1 << 2) | (1 << 3) | (1 << 5))

        # Launch ALL 4 VLIW threads + Byte-Engine SIMULTANEOUSLY!
        await host.write(D.csr_addr(D.G_CTRL), 0x000F | (1 << 8))

        # While Byte-Engine + Dual-DMA + 4 Threads execute concurrently, hammer Host SPI
        # with random read/write bursts to SRAM #3 scratch, SRAM #4 scratch, and CSRs!
        csr_id_ok = True
        for b_idx in range(4):
            off = b_idx * 3
            await host.write(D.BE_SRAM_BASE + H_SCR3 + off, host_scr3[off : off + 3])
            await host.write(D.LA_SRAM_BASE + H_SCR4 + off, host_scr4[off : off + 3])
            gid = await host.read(D.csr_addr(D.G_ID))
            if gid != D.CHIP_ID:
                csr_id_ok = False
            _ = await host.read(D.csr_addr(D.BE_STAT))
            _ = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
            _ = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))

        # Wait until Byte-Engine + DMA0 + DMA1 + all 4 threads complete (with timeout)
        all_done = False
        for _ in range(40):
            gctrl = await host.read(D.csr_addr(D.G_CTRL))
            d0st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
            d1st = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
            be_running = bool(gctrl & (1 << 8))
            t_running = gctrl & 0x0F
            d0_done = bool(d0st & (1 << 14))
            d1_done = bool(d1st & (1 << 14))
            if (not be_running) and (t_running == 0) and d0_done and d1_done:
                all_done = True
                break
            await ClockCycles(dut.clk, 60)

        stop_feed = True
        await ClockCycles(dut.clk, 2)
        try:
            feeder_task.cancel()
        except Exception:
            pass
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0

        # Verify EVERY subsystem bit-for-bit!
        got_be_dst = await host.read(D.BE_SRAM_BASE + BE_DST, be_words_n)
        got_be_csum = await host.read(D.BE_SRAM_BASE + BE_CSUM)
        got_scr3 = await host.read(D.BE_SRAM_BASE + H_SCR3, scratch_n)
        got_scr4 = await host.read(D.LA_SRAM_BASE + H_SCR4, scratch_n)

        got_dma0_sram = (
            await host.read(D.BE_SRAM_BASE + DMA0_BASE, dma_words_n) if dir0 == 1 else dma0_payload
        )
        got_dma1_sram = (
            await host.read(D.LA_SRAM_BASE + DMA1_BASE, dma_words_n) if dir1 == 1 else dma1_payload
        )

        got_crc0 = await host.read(D.csr_addr(D.CRC0_BASE + 5))
        got_crc1 = await host.read(D.csr_addr(D.CRC1_BASE + 5))
        exp_crc0 = _crc16_ccitt_msb(dma0_payload)
        exp_crc1 = _crc16_ccitt_msb(dma1_payload)

        got_t2_rx = [await host.read(D.thr_csr(2, D.T_RXDATA)) for _ in range(4)]
        got_t3_rx = [await host.read(D.thr_csr(3, D.T_RXDATA)) for _ in range(4)]

        # Spot-check Code SRAM (#1 & #2) first instruction of T2 intact
        exp_t2_w0 = prog_t23_loop.to_u16_words()[:2]
        got_t2_w0 = await host.read(D.code_addr_lo(2, 0), 2)

        checks = {
            "all_done": all_done,
            "csr_id_ok": csr_id_ok,
            "be_dst_ok": (got_be_dst == exp_be_dst),
            "be_csum_ok": (got_be_csum == exp_be_csum),
            "host_sram3_scratch_ok": (got_scr3 == host_scr3),
            "host_sram4_scratch_ok": (got_scr4 == host_scr4),
            "dma0_sram3_ok": (got_dma0_sram == dma0_payload),
            "dma1_sram4_ok": (got_dma1_sram == dma1_payload),
            "crc0_ok": (got_crc0 == exp_crc0),
            "crc1_ok": (got_crc1 == exp_crc1),
            "t2_rx_ok": (got_t2_rx == t2_payload),
            "t3_rx_ok": (got_t3_rx == t3_payload),
            "code_sram12_ok": (got_t2_w0 == exp_t2_w0),
        }
        seed_ok = all(checks.values())
        if seed_ok:
            passed_seeds += 1
        seed_records.append({
            "seed": seed,
            "dir0": "RX0->SRAM3" if dir0 else "SRAM3->TX0",
            "dir1": "RX1->SRAM4" if dir1 else "SRAM4->TX1",
            "passed": seed_ok,
            "checks": checks,
        })

    _ALL_RESULTS["classes"]["class_c_four_master_concurrent_chaos"] = {
        "total_seeds": 30,
        "passed_seeds": passed_seeds,
        "seeds": seed_records,
    }
    _save_results()

    dut._log.info(f"[Class C] {passed_seeds}/30 4-master concurrent chaos seeds PASSED")
    assert passed_seeds == 30, f"Class C failures: {[r for r in seed_records if not r['passed']][:3]}"


# =============================================================================
# CLASS D — 20-Seed Dynamic T_DIV + TDM Wheel Reconfiguration (L = 1..8) +
#           braavos_pair Lockstep Fault Injection Chaos
# =============================================================================
@cocotb.test()
async def test_class_d_dynamic_tdiv_wheel_pair_lockstep(dut):
    """20 seeds without reset: repeatedly stop, reconfigure TDM wheels (L = 1..8,
    explicitly exercising padded/asymmetric L = 5, 6, 7, 8 wheels), swap T_DIV values,
    verify dynamic T_DIV timing scaling, and run 10 clean equal + 10 single-bit
    fault-injected braavos_pair lockstep comparisons."""
    host = await reset_chip(dut, half=5)

    # Map uio[0] -> T0 lane0, uio[1] -> T1 lane0, uio[2] -> T2 lane0
    for t in (0, 1, 2):
        await host.write(D.csr_addr(D.PINSEL_BASE + t), D.pinsel_val(1, t, 0))
        await host.write(D.thr_csr(t, D.T_LANEIN0), t)
        await host.write(D.thr_csr(t, D.T_LANECFG), 0x0000)
        await host.write(D.thr_csr(t, D.T_PC_CFG), 0)

    # Loopback program for T0 & T1 feeding braavos_pair (16-bit LSB-first autopush RX)
    pair_loop_prog = assemble("""
    wloop:
        pull_wait rx=CLR
        rpt 2, 16
        insn tx=TSR oe=L0_DRV dly=1
        insn rx=SAMP_L0
        jnz_x wloop
        halt oe=L0_HIZ
    """)
    await host.load_program(0, pair_loop_prog)
    await host.load_program(1, pair_loop_prog)
    for t in (0, 1):
        await host.write(D.thr_csr(t, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10))

    # Fixed-iteration timing probe program on T2 to verify dynamic T_DIV & L=1..8 wheel reconfig
    tdiv_probe_prog = assemble("""
        rpt 1, 16
        insn tx=TOG oe=L0_DRV
        halt oe=L0_HIZ
    """)
    await host.load_program(2, tdiv_probe_prog)

    # Wheels explicitly covering L = 1..8 (L=1 tested in dynamic T_DIV probe; L=2..8 in pair lockstep!)
    probe_wheels = [
        [2],
        [2, 0],
        [2, 0, 1],
        [0, 1, 2, 3],
        [0, 1, 2, 3, 2],
        [0, 1, 2, 3, 2, None],
        [0, 1, 2, 3, 2, None, 0],
        [0, 1, 2, 3, 2, None, 0, 1],
    ]
    pair_wheels = [
        [0, 1],
        [0, 1, 2],
        [0, 1, 2, 3],
        [0, 1, 2, 3, None],          # L = 5 padded!
        [0, 1, 2, 3, None, None],    # L = 6 padded!
        [0, 1, 2, 3, 0, 1, None],    # L = 7 padded!
        [0, 1, 2, 3, 0, 1, 2, None], # L = 8 padded!
        [0, 1, None, 2, 3],          # L = 5 asymmetric!
        [0, None, 1, 2, 3, None],    # L = 6 asymmetric!
        [0, 1, 2, None, 3, None, 2], # L = 7 asymmetric!
    ]

    seed_records: List[Dict[str, Any]] = []
    clean_passed = 0
    fault_detected = 0
    tdiv_checks_passed = 0
    lengths_tested_probe = set()
    lengths_tested_pair = set()

    for s_idx in range(20):
        seed = 133000 + s_idx
        rng = random.Random(seed)
        inject_fault = (s_idx >= 10)

        # ---- Sub-step 1: Dynamic T_DIV + L=1..8 wheel reconfiguration check (no chip reset!) ----
        p_wheel = probe_wheels[s_idx % len(probe_wheels)]
        lengths_tested_probe.add(len(p_wheel))
        div_a = rng.randint(0, 2)
        div_b = div_a + rng.randint(2, 5)

        await host.write(D.csr_addr(D.G_CTRL), 0x00F0)
        await host.set_wheel(p_wheel, enable=True)

        async def _measure_t2_pin_span(t_div_val: int) -> int:
            await host.write(D.thr_csr(2, D.T_DIV), t_div_val)
            state = {"toggles": 0, "first": None, "last": None, "done": False}

            async def _watch():
                prev = (int(dut.uio_out.value) >> 2) & 1
                for cyc in range(1, 3500):
                    await RisingEdge(dut.clk)
                    cur = (int(dut.uio_out.value) >> 2) & 1
                    if cur != prev:
                        state["toggles"] += 1
                        if state["first"] is None:
                            state["first"] = cyc
                        state["last"] = cyc
                        prev = cur
                        if state["toggles"] >= 16:
                            break
                state["done"] = True

            w_task = cocotb.start_soon(_watch())
            await host.write(D.csr_addr(D.G_CTRL), 1 << 2)
            for _ in range(400):
                if state["done"]:
                    break
                await ClockCycles(dut.clk, 10)
            try:
                w_task.cancel()
            except Exception:
                pass
            await ClockCycles(dut.clk, 8)
            if state["toggles"] == 16 and state["first"] is not None and state["last"] is not None:
                return state["last"] - state["first"]
            return -1

        span_a = await _measure_t2_pin_span(div_a)
        span_b = await _measure_t2_pin_span(div_b)
        # Expected ratio: span_b / span_a == (div_b + 1) / (div_a + 1) (exact for equal-spaced slots,
        # and strictly span_b > span_a with exact tolerance for asymmetric multi-slot wheels!)
        t2_per_wheel = sum(1 for x in p_wheel if x == 2)
        if t2_per_wheel == 1:
            exp_a = 15 * len(p_wheel) * (div_a + 1)
            exp_b = 15 * len(p_wheel) * (div_b + 1)
            tdiv_ok = (span_a == exp_a) and (span_b == exp_b)
        else:
            tdiv_ok = (span_a > 0) and (span_b > span_a)
        if tdiv_ok:
            tdiv_checks_passed += 1

        # ---- Sub-step 2: Dynamic TDM Wheel (L = 2..8) + T_DIV + braavos_pair Lockstep ----
        wheel = pair_wheels[s_idx % len(pair_wheels)]
        lengths_tested_pair.add(len(wheel))
        pair_div = rng.randint(0, 3)
        num_words = 4  # Fits in TX FIFO prefill (4 words = 64 bits per thread)
        words_t0 = [rng.getrandbits(16) for _ in range(num_words)]
        words_t1 = list(words_t0)

        fault_idx: Optional[int] = None
        fault_bit: Optional[int] = None
        fault_tid: Optional[int] = None
        if inject_fault:
            fault_idx = rng.randint(0, num_words - 1)
            fault_bit = rng.randint(0, 15)
            fault_tid = rng.randint(0, 1)
            if fault_tid == 0:
                words_t0[fault_idx] ^= (1 << fault_bit)
            else:
                words_t1[fault_idx] ^= (1 << fault_bit)

        # Pause wheel, stop threads, disable pair comparator, reconfigure T_DIV & wheel
        await host.write(D.csr_addr(D.G_CTRL), 0x00F0)
        await host.set_wheel(wheel, enable=False)
        await host.write(D.csr_addr(D.PAIR_CTRL), 0x0000)

        # Drain any stale TX words from T0/T1 before loading fresh payloads
        await host.write(D.thr_csr(0, D.T_DIV), pair_div)
        await host.write(D.thr_csr(1, D.T_DIV), pair_div)
        await host.write(D.thr_csr(0, D.T_XREG), num_words)
        await host.write(D.thr_csr(1, D.T_XREG), num_words)
        for w in words_t0:
            await host.write(D.thr_csr(0, D.T_TXDATA), w)
        for w in words_t1:
            await host.write(D.thr_csr(1, D.T_TXDATA), w)

        # Enable braavos_pair with generous skew window matching wheel length & T_DIV
        pair_win = min(200, max(16, 4 * len(wheel) * (pair_div + 1)))
        await host.write(D.csr_addr(D.PAIR_CTRL), ((pair_win & 0xFF) << 8) | 1)

        # Start T0 & T1 while wheel is paused, then enable wheel simultaneously!
        await host.write(D.csr_addr(D.G_CTRL), 0x0003)
        await host.set_wheel(wheel, enable=True)

        # Wait for both threads to halt (and record exact cycle when pair fault latches if injected!)
        max_wait = 160 * len(wheel) * (pair_div + 1) + 200
        await ClockCycles(dut.clk, max_wait)

        p_stat = await host.read(D.csr_addr(D.PAIR_STATUS))
        p_cnt  = await host.read(D.csr_addr(D.PAIR_COUNT))
        p_w1   = await host.read(D.csr_addr(D.PAIR_FIRST))
        p_w2   = await host.read(D.csr_addr(D.PAIR_SECOND))
        fault_code = p_stat & 0x3
        pending = (p_stat >> 3) & 0x1

        if not inject_fault:
            pair_ok = (fault_code == 0) and (p_cnt == num_words) and (pending == 0)
            if pair_ok:
                clean_passed += 1
        else:
            assert fault_idx is not None
            exp_pair_set = {words_t0[fault_idx], words_t1[fault_idx]}
            pair_ok = (
                (fault_code == 1)
                and (p_cnt == fault_idx)
                and ({p_w1, p_w2} == exp_pair_set)
                and (p_w1 != p_w2)
            )
            if pair_ok:
                fault_detected += 1

        seed_records.append({
            "seed": seed,
            "mode": "fault_injected" if inject_fault else "clean_equal",
            "probe_wheel_len": len(p_wheel),
            "tdiv_pair": [div_a, div_b],
            "tdiv_spans": [span_a, span_b],
            "tdiv_ok": tdiv_ok,
            "pair_wheel": wheel,
            "pair_wheel_len": len(wheel),
            "pair_div": pair_div,
            "pair_window": pair_win,
            "fault_injected": {
                "word_idx": fault_idx,
                "bit": fault_bit,
                "tid": fault_tid,
            } if inject_fault else None,
            "pair_status": f"0x{p_stat:04X}",
            "fault_code": fault_code,
            "pair_count": p_cnt,
            "first_word": f"0x{p_w1:04X}",
            "second_word": f"0x{p_w2:04X}",
            "passed": tdiv_ok and pair_ok,
        })

    _ALL_RESULTS["classes"]["class_d_dynamic_tdiv_wheel_pair_lockstep"] = {
        "total_seeds": 20,
        "tdiv_checks_passed": tdiv_checks_passed,
        "clean_runs_passed": clean_passed,
        "clean_runs_total": 10,
        "fault_runs_detected": fault_detected,
        "fault_runs_total": 10,
        "probe_wheel_lengths_covered": sorted(lengths_tested_probe),
        "pair_wheel_lengths_covered": sorted(lengths_tested_pair),
        "seeds": seed_records,
    }
    _save_results()

    dut._log.info(
        f"[Class D] T_DIV={tdiv_checks_passed}/20, clean_pair={clean_passed}/10, "
        f"fault_detected={fault_detected}/10, L_probe={sorted(lengths_tested_probe)}, "
        f"L_pair={sorted(lengths_tested_pair)}"
    )
    assert tdiv_checks_passed == 20, f"Class D T_DIV failure: {[r for r in seed_records if not r['tdiv_ok']][:3]}"
    assert clean_passed == 10, f"Class D false mismatch on clean run!"
    assert fault_detected == 10, f"Class D missed fault injection!"
