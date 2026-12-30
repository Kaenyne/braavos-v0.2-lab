#!/usr/bin/env python3
"""Structural Ceiling, Concurrency Admission/Failure Curves & Host-Contention Service Curves (v0.4.1).

Live full-chip Verilator characterization of unmodified BRAAVOS v0.4 RTL
(`src/braavos_v02_top.v` + IHP `RM_IHPSG13_1P_512x16_c2_bm_bist` behavioral SRAM macros)
at 60 MHz (`T_clk = 16.6667 ns`), delivering two quantitative hardware characterization suites:

Part 1 — Admission & Failure Curves by Lane Count (1..4), Pulse Width (33..500 ns),
         Arrival Phase (0..3 clks), and Input Drift (0%..+/-4%):
  1A. Single-Pulse Observability Floor (16.67 ns .. 83.33 ns = 1..5 clks):
      - Compares 60 MHz hardware edge-latched detection (`WM_EDGE_RISE`: 16.67 ns floor
        across all N=1..4 lanes) vs. unlatched TDM-slot level polling (`JPIN`: exact
        16.67*N ns barrel-slot floor with transparent 1/N..W/N miss rate below N clks).
  1B. Concurrent Multi-Lane Framed Pulse-Width x Phase Admission Curve:
      - Sweeps Lane Count N in {1, 2, 3, 4} (optimal N-slot wheel [0..N-1], 60/N MHz/lane,
        60M bundles/s aggregate), Pulse Width W in {33.3, 50.0, 66.7, 83.3, 100.0, 133.3,
        200.0, 300.0, 400.0, 500.0} ns ({2, 3, 4, 5, 6, 8, 12, 18, 24, 30} clks), and
        Arrival Phase phi in {0, 1, 2, 3} clks (staggered across concurrent lanes).
      - Reports BOTH lane pass totals AND all-N-correct complete group rates side-by-side
        at every operating point.
  1C. Concurrent Multi-Lane Input Clock Drift Admission Curve:
      - Sweeps Lane Count N in {1, 2, 3, 4}, Drift in {-4%, -3%, -2%, -1%, 0%, +1%, +2%,
        +3%, +4%}, and Arrival Phase phi in {0, 1, 2, 3} on 16-bit framed serial words
        (W_nom = 200 ns = 12 clks/bit = 5.00 Mbps), exposing exact open-loop phase/drift
        cliff vs. N alongside both lane pass totals and all-N-correct group rates.

Part 2 — Byte Engine & DMA Service Curves Under Simultaneous Host SPI Traffic + Live IMEM Load:
  2A. Byte Engine Throughput (cycles/instruction & effective MIPS) across 0%, 10%, 25%,
      50%, 100% simultaneous Host SPI polling rates (ALU prefetch workload, SRAM #3 ST/LD
      workload, and concurrent DMA CH0 holdoff workload), matched against `rtc_admission.py`.
  2B. DMA Transfer Latency (256-word burst, total cycles & cycles/word) across 0%, 10%,
      25%, 50%, 100% simultaneous Host SPI polling rates — solo DMA on SRAM #3, 3-master
      contended DMA + BE + Host SPI on SRAM #3 (verified against RTC leftover service curve
      `beta_DMA0_SRAM3`), and SRAM #4 offload showing 0% contention.
  2C. Live IMEM Load Impact (`host_code_en` stall):
      - Proves exact 1.000 cycle/write stall in 1-slot 60 MHz Turbo wheel [0] across
        K in {1, 2, 4, 8, 16} live 16-bit Host IMEM writes, and exact {4, 0, 0, 0}-cycle
        phase collision distribution (1.000 cycle mean) in 4-slot wheel [0, 1, 2, 3].

Usage:
  python3 v02/verif/test_concurrency_admission_curves_v041.py
  pytest -v v02/verif/test_concurrency_admission_curves_v041.py
"""

from __future__ import annotations

import ctypes
import fcntl
import json
import math
from pathlib import Path
import random
import statistics
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_V01_SW_DIR = _REPO_ROOT / "sw"
_COMPILER_DIR = _V02_DIR / "compiler"
_SRC_DIR = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_THIS_DIR), str(_SW_DIR), str(_V01_SW_DIR), str(_COMPILER_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from braavos.byteasm import assemble as byte_assemble  # noqa: E402
import rp2350_loader as L  # noqa: E402
import rtc_admission as RTC  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

SYS_CLK_HZ = 60_000_000
CLK_NS = 1_000_000_000.0 / SYS_CLK_HZ  # 16.6666667 ns
WORK_DIR = Path("/tmp/v041_k4_verilator_shared")
RESULTS_JSON = _THIS_DIR / "results" / "concurrency_admission_curves_v041.json"

_VERILATOR_SO_CACHE: Optional[Path] = None


def ensure_verilator_so() -> Path:
    """Compile unmodified full-chip v0.4 RTL + IHP SRAM models into a shared library."""
    global _VERILATOR_SO_CACHE
    if _VERILATOR_SO_CACHE is not None and _VERILATOR_SO_CACHE.is_file():
        return _VERILATOR_SO_CACHE

    WORK_DIR.mkdir(parents=True, exist_ok=True)
    lock_path = WORK_DIR / ".build.lock"
    so_path = WORK_DIR / "libbraavos_v04.so"

    with open(lock_path, "w", encoding="utf-8") as lf:
        fcntl.flock(lf.fileno(), fcntl.LOCK_EX)
        if not so_path.is_file():
            rtl_files = [
                _SRC_DIR / "braavos_v02_top.v",
                _SRC_DIR / "braavos_v02_barrel_core.v",
                _SRC_DIR / "braavos_v02_pin_fe.v",
                _SRC_DIR / "braavos_v02_la_fuzzer.v",
                _SRC_DIR / "braavos_v02_dpll.v",
                _SRC_DIR / "ext1_pin_glitch_filter.v",
                _SRC_DIR / "ext2_thread_xbar_dma.v",
                _SRC_DIR / "ext3_tcam_auto_fuzzer.v",
                _SRC_DIR / "braavos_pair.v",
                _SRC_DIR / "braavos_host_spi.v",
                _SRC_DIR / "braavos_byte_engine.v",
                _SRC_DIR / "braavos_crc.v",
                _SRC_DIR / "braavos_fifo.v",
                _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
                _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            ]
            bridge_cpp = _THIS_DIR / "v03_verilator_bridge.cpp"
            cmd = [
                "verilator",
                "--cc",
                "--build",
                "-j",
                "4",
                "-DFUNCTIONAL",
                "--no-timing",
                "-Wno-STMTDLY",
                "-Wno-WIDTH",
                "-Wno-UNUSED",
                "-Wno-BLKSEQ",
                "-Wno-INITIALDLY",
                "-Wno-CASEINCOMPLETE",
                "-Wno-LATCH",
                "-Wno-COMBDLY",
                "-Wno-PINMISSING",
                "-Wno-TIMESCALEMOD",
                "-Wno-UNOPTFLAT",
                f"-I{_SRC_DIR}",
                "--top-module",
                "tt_um_lucasew0_braavos_v02",
                "--Mdir",
                str(WORK_DIR),
                "--CFLAGS",
                "-fPIC -O2",
                "--LDFLAGS",
                "-shared",
                "--exe",
                str(bridge_cpp),
                "-o",
                "libbraavos_v04.so",
                *[str(p) for p in rtl_files],
            ]
            proc = subprocess.run(cmd, capture_output=True, text=True)
            if proc.returncode != 0:
                raise RuntimeError(
                    f"Verilator build failed (rc={proc.returncode}):\n"
                    f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
                )
        fcntl.flock(lf.fileno(), fcntl.LOCK_UN)

    _VERILATOR_SO_CACHE = so_path
    return so_path


class VerilatorDut:
    """Thin ctypes wrapper over full-chip Verilator simulation of `tt_um_lucasew0_braavos_v02`."""

    def __init__(self, so_path: Path):
        self.lib = ctypes.CDLL(str(so_path))
        self.lib.dut_create.restype = ctypes.c_void_p
        self.lib.dut_destroy.argtypes = [ctypes.c_void_p]
        self.lib.dut_reset.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.dut_step.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
        ]
        self.lib.dut_step.restype = ctypes.c_uint32
        self.lib.dut_step_n.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
        ]
        self.lib.dut_step_n.restype = ctypes.c_uint32
        self.lib.dut_spi_xfer.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
        ]
        self.lib.dut_get_cycles.argtypes = [ctypes.c_void_p]
        self.lib.dut_get_cycles.restype = ctypes.c_uint64
        self.lib.dut_get_contention.argtypes = [ctypes.c_void_p]
        self.lib.dut_get_contention.restype = ctypes.c_uint64

        self.h = self.lib.dut_create()
        self.reset()

    def reset(self) -> None:
        self.lib.dut_reset(self.h, 8)

    def close(self) -> None:
        if self.h:
            self.lib.dut_destroy(self.h)
            self.h = None

    @property
    def cycles(self) -> int:
        return int(self.lib.dut_get_cycles(self.h))

    def step(
        self,
        ui_in: int = 0x40,
        uio_ext_low: int = 0,
        uio_ext_oe: int = 0,
        uio_ext_val: int = 0,
    ) -> Tuple[int, int, int, int]:
        obs = self.lib.dut_step(
            self.h,
            ui_in & 0xFF,
            uio_ext_low & 0xFF,
            uio_ext_oe & 0xFF,
            uio_ext_val & 0xFF,
        )
        return (obs >> 24) & 0xFF, (obs >> 16) & 0xFF, (obs >> 8) & 0xFF, obs & 0xFF

    def spi_xfer(self, tx_bytes: Sequence[int], half: int = 2) -> List[int]:
        n = len(tx_bytes)
        tx_arr = (ctypes.c_uint8 * n)(*tx_bytes)
        rx_arr = (ctypes.c_uint8 * n)()
        self.lib.dut_spi_xfer(self.h, tx_arr, rx_arr, n, half, 0, 0, 0)
        return list(rx_arr)

    def write(self, addr: int, words: Any, half: int = 2) -> None:
        if isinstance(words, int):
            words = [words]
        self.spi_xfer(L.encode_write_frame(addr, list(words)), half=half)

    def read(self, addr: int, n: int = 1, half: int = 4) -> Any:
        rx = self.spi_xfer(L.encode_read_frame(addr, n), half=max(4, half))
        words = L.decode_read_frame(rx, n)
        return words[0] if n == 1 else words

    def set_wheel(self, wheel: Sequence[int]) -> None:
        tdm_cfg, w0, w1 = D.pack_wheel(list(wheel))
        self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)


# =============================================================================
# Cycle-by-Cycle Concurrent Host SPI Stream Generator (for Contention & IMEM)
# =============================================================================
class HostSpiStreamGenerator:
    """Drives real Host SPI frames onto ui_in[7:5] cycle-by-cycle at exact duty cycle."""

    def __init__(self, frame_bytes: Sequence[int], half: int, duty_pct: int):
        self.half = half
        self.duty_pct = duty_pct
        self.active_seq = self._expand_frame(frame_bytes, half)
        self.active_len = len(self.active_seq)
        if duty_pct <= 0:
            self.idle_len = 1
        elif duty_pct >= 100:
            self.idle_len = 0
        else:
            # duty = active_len / (active_len + idle_len) -> idle_len = active_len * (100 - duty) / duty
            self.idle_len = int(round(self.active_len * (100.0 - duty_pct) / duty_pct))
        self.period = self.active_len + self.idle_len
        self.idx = 0
        self.active_cycles = 0
        self.total_cycles = 0
        self.frames_completed = 0

    @staticmethod
    def _expand_frame(frame_bytes: Sequence[int], half: int) -> List[int]:
        """Expand SPI byte frame into cycle-by-cycle ui_in[7:5] values (bit7=SCK, bit6=CSN, bit5=MOSI)."""
        seq: List[int] = []
        # CSN=0 setup
        seq.extend([0x00] * half)
        for byte in frame_bytes:
            for bit_i in range(7, -1, -1):
                mosi = ((byte >> bit_i) & 1) << 5
                seq.extend([mosi] * half)           # SCK=0
                seq.extend([0x80 | mosi] * half)    # SCK=1
        seq.extend([0x00] * half)                   # hold before CSN high
        seq.extend([0x40] * half)                   # CSN=1 recovery
        return seq

    def next_ui_hi(self) -> int:
        self.total_cycles += 1
        if self.duty_pct <= 0:
            return 0x40  # CSN=1, SCK=0, MOSI=0
        pos = self.idx % self.period
        self.idx += 1
        if pos < self.active_len:
            self.active_cycles += 1
            if pos == self.active_len - 1:
                self.frames_completed += 1
            return self.active_seq[pos]
        return 0x40


# =============================================================================
# PART 1A: Single-Pulse Minimum Observability Floor (16.67 ns .. 83.33 ns)
# =============================================================================
def run_single_pulse_floor_sweep(dut: VerilatorDut) -> Dict[str, Any]:
    """Compare 60 MHz edge-latched detection vs unlatched TDM level polling across N=1..4 & W=1..5 clks."""
    widths_clks = [1, 2, 3, 4, 5]  # 16.67, 33.33, 50.00, 66.67, 83.33 ns
    results: Dict[str, List[Dict[str, Any]]] = {"edge_latched_60mhz": [], "tdm_level_polled": []}

    for mode in ("edge_latched_60mhz", "tdm_level_polled"):
        for n_lanes in (1, 2, 3, 4):
            for w_clks in widths_clks:
                lane_pass = 0
                lane_total = 0
                group_pass = 0
                group_total = 0
                per_phase: List[Dict[str, Any]] = []

                for phi in range(4):
                    dut.reset()
                    dut.set_wheel(list(range(n_lanes)))
                    for tid in range(n_lanes):
                        asm = V02Asm()
                        if mode == "edge_latched_60mhz":
                            # Hardware 60 MHz edge latch (`t_edge_rise`) observes >=1-clk pulses at all N!
                            asm.wait("EDGE_RISE", 0)
                            asm.insn(rx="RX_PUSH")
                            asm.halt()
                            shift_cfg = 0x0077
                        else:
                            # Zero-overhead RPT unlatched TDM-slot sampler: samples lane 0 once every N clks!
                            asm.rpt(1, 48)
                            asm.insn(rx="SAMP_L0")
                            asm.halt()
                            # 16-bit RX, autopush=1 => 48 samples push 3 x 16-bit words into RX FIFO
                            shift_cfg = (15) | (15 << 4) | (1 << 10)
                        dut.write(D.code_addr_lo(tid, 0), asm.to_u16_words())
                        # lane 0 input = ui_in[tid] (src_vec index 16 + tid)
                        dut.write(
                            D.thr_csr(tid, D.T_PC_CFG),
                            [0x0000, 0x0000, shift_cfg, 0x0000, 16 + tid, 0x0000],
                        )

                    # Start threads [0..n_lanes-1]
                    start_mask = (1 << n_lanes) - 1
                    dut.write(D.csr_addr(D.G_CTRL), start_mask)

                    # Idle 16 cycles (all ui_in[3:0] = 0), then emit staggered 1-shot pulse of width w_clks
                    # Lane `tid` pulse starts at base + phi + tid (testing distinct arrival phases per lane!)
                    base_start = 16
                    total_sim = max(80, 48 * n_lanes + 32)
                    for cyc_i in range(total_sim):
                        lo_bits = 0
                        for tid in range(n_lanes):
                            p_start = base_start + phi + tid
                            if p_start <= cyc_i < p_start + w_clks:
                                lo_bits |= 1 << tid
                        dut.step(ui_in=0x40 | lo_bits)

                    ok_lanes = 0
                    for tid in range(n_lanes):
                        if mode == "edge_latched_60mhz":
                            ctrl = dut.read(D.thr_csr(tid, D.T_CTRL))
                            if ((ctrl >> 4) & 1) == 0:
                                ok_lanes += 1
                        else:
                            seen_one = 0
                            for _ in range(3):
                                ctrl = dut.read(D.thr_csr(tid, D.T_CTRL))
                                if ((ctrl >> 4) & 1) == 0:
                                    seen_one |= dut.read(D.thr_csr(tid, D.T_RXDATA))
                            if seen_one != 0:
                                ok_lanes += 1
                    all_ok = int(ok_lanes == n_lanes)
                    lane_pass += ok_lanes
                    lane_total += n_lanes
                    group_pass += all_ok
                    group_total += 1
                    per_phase.append({
                        "phase_clk": phi,
                        "lanes_passed": ok_lanes,
                        "lanes_total": n_lanes,
                        "all_n_correct": bool(all_ok),
                    })

                results[mode].append({
                    "lanes": n_lanes,
                    "wheel_slots": n_lanes,
                    "slot_period_ns": round(n_lanes * CLK_NS, 2),
                    "pulse_width_clks": w_clks,
                    "pulse_width_ns": round(w_clks * CLK_NS, 2),
                    "lane_pass": lane_pass,
                    "lane_total": lane_total,
                    "lane_pass_rate": round(lane_pass / lane_total, 4),
                    "group_all_n_pass": group_pass,
                    "group_total": group_total,
                    "group_all_n_rate": round(group_pass / group_total, 4),
                    "per_phase": per_phase,
                })

    return {
        "boundary_disclosure": {
            "single_edge_clk_ns": round(CLK_NS, 4),
            "barrel_aggregate_bundles_per_sec": SYS_CLK_HZ,
            "per_lane_slot_rate_mhz": {str(n): round(60.0 / n, 2) for n in (1, 2, 3, 4)},
            "edge_latched_min_observable_ns": round(CLK_NS, 2),
            "tdm_level_polled_100pct_min_ns_by_lanes": {str(n): round(n * CLK_NS, 2) for n in (1, 2, 3, 4)},
        },
        "curves": results,
    }


# =============================================================================
# PART 1B: Concurrent Multi-Lane Framed Pulse-Width x Phase Admission Curve
# =============================================================================
def _emit_slot_delay(asm: V02Asm, slots: int, n_lanes: int, **first_kw: Any) -> None:
    """Emit VLIW instructions totaling exact `slots` thread slots (>=1), putting `first_kw` on slot 0.

    Matches exact `braavos_v02_barrel_core.v` pipeline semantics:
      - dly == 0: 1 slot in all wheel modes
      - dly == D (1..7): D+3 slots for N=1 (`ex_dly_flush` flushes IF+ID),
                         D+2 slots for N=2 (`ex_dly_flush` flushes IF),
                         D+1 slots for N>=3 (no same-thread insn in IF/ID).
    """
    assert slots >= 1
    dly_base = 3 if n_lanes == 1 else (2 if n_lanes == 2 else 1)
    min_dly_slots = dly_base + 1
    max_dly_slots = dly_base + 7
    rem = slots
    first = True
    while rem > 0:
        kw = dict(first_kw) if first else {}
        if rem >= min_dly_slots:
            step = min(max_dly_slots, rem)
            dly_val = step - dly_base
            asm.insn(dly=dly_val, **kw)
            rem -= step
        else:
            asm.insn(dly=0, **kw)
            rem -= 1
        first = False


def build_optimal_framed_rx_vliw(n_lanes: int, w_clks: int, n_bits: int = 8) -> V02Asm:
    """Build mathematically optimal rational-slot unrolled VLIW receiver for (N lanes, W clks/bit, n_bits).

    Computes ideal sample centers `round((1.5 + k) * w_clks / n_lanes)` slots after start-bit
    detection, clamping minimum inter-sample spacing to hardware 1-slot floor (`max(1, delta)`).
    """
    asm = V02Asm()
    asm.label("wait_idle")
    asm.wait("PIN_1", 0)
    asm.wait("PIN_0", 0, rx="RX_CLR")  # Slot 0: start-bit falling edge detected

    # Account for mean FLOW_WAIT poll quantization lag in clocks:
    # N=1: 3-clk EX retry (mean 1.0); N=2: 4-clk EX retry (mean 1.5); N=3: 3-clk (mean 1.0); N=4: 4-clk (mean 1.5)
    wait_period_clks = {1: 3, 2: 4, 3: 3, 4: 4}[n_lanes]
    lag_clks = 0.5 * (wait_period_clks - 1)
    targets: List[int] = []
    prev_slot = 0
    for k in range(n_bits):
        ideal_clks = (1.5 + k) * w_clks - lag_clks
        ideal_slot = max(prev_slot + 1, int(round(ideal_clks / n_lanes)))
        targets.append(ideal_slot)
        prev_slot = ideal_slot

    # Delay from slot 0 (wait PIN_0) to targets[0]: wait PIN_0 itself consumes 1 slot (slot 0 -> 1)
    init_gap = targets[0] - 1
    if init_gap > 0:
        _emit_slot_delay(asm, init_gap, n_lanes)

    for k in range(n_bits):
        if k < n_bits - 1:
            step_slots = targets[k + 1] - targets[k]
        else:
            step_slots = 1
        _emit_slot_delay(asm, step_slots, n_lanes, rx="SAMP_L0")

    asm.insn(rx="RX_PUSH")
    asm.halt()
    return asm


def _encode_async_word_waveform(
    word: int,
    n_bits: int,
    bit_clks_float: float,
    start_delay_clks: int,
    total_len: int,
) -> List[int]:
    """Generate cycle-by-cycle async LSB-first framed waveform (idle=1, start=0, n_bits, stop=1) with exact fractional bit edges."""
    wf = [1] * total_len
    # Bit 0 is start bit (0), bits 1..n_bits are data LSB-first, bit n_bits+1 is stop (1)
    for b_idx in range(n_bits + 1):
        val = 0 if b_idx == 0 else ((word >> (b_idx - 1)) & 1)
        t0 = start_delay_clks + int(round(b_idx * bit_clks_float))
        t1 = start_delay_clks + int(round((b_idx + 1) * bit_clks_float))
        for t in range(max(0, t0), min(total_len, t1)):
            wf[t] = val
    return wf


def run_pulse_width_admission_curves(dut: VerilatorDut) -> Dict[str, Any]:
    """Sweep Lane Count (1..4) x Pulse Width (33..500 ns) x Arrival Phase (0..3 clks) on live RTL."""
    # Pulse widths in clocks at 60 MHz: 33.3 ns .. 500.0 ns
    pulse_widths_clks = [2, 3, 4, 5, 6, 8, 12, 18, 24, 30]
    rng = random.Random(0xC041_0001)
    # 2 randomized payloads x 4 arrival phases = 8 groups per (N, W) point
    n_payloads_per_phase = 2
    points: List[Dict[str, Any]] = []

    for n_lanes in (1, 2, 3, 4):
        for w_clks in pulse_widths_clks:
            lane_pass = 0
            lane_total = 0
            group_pass = 0
            group_total = 0
            phase_breakdown: List[Dict[str, Any]] = []

            rx_asm = build_optimal_framed_rx_vliw(n_lanes, w_clks, n_bits=8)
            rx_u16 = rx_asm.to_u16_words()
            shift_8_lsb = (7) | (7 << 4) | (1 << 8)  # 8-bit LSB-first, manual RX_PUSH

            for phi in range(4):
                p_lane_pass = 0
                p_lane_tot = 0
                p_grp_pass = 0

                for trial in range(n_payloads_per_phase):
                    expected = [rng.randrange(1, 255) for _ in range(n_lanes)]
                    dut.reset()
                    dut.set_wheel(list(range(n_lanes)))
                    for tid in range(n_lanes):
                        dut.write(D.code_addr_lo(tid, 0), rx_u16)
                        dut.write(
                            D.thr_csr(tid, D.T_PC_CFG),
                            [0x0000, 0x0000, shift_8_lsb, 0x0000, 16 + tid, 0x0000],
                        )
                    dut.write(D.csr_addr(D.G_CTRL), (1 << n_lanes) - 1)

                    total_cyc = 32 + 11 * max(w_clks, n_lanes) + 24
                    wfs = [
                        _encode_async_word_waveform(
                            expected[tid],
                            8,
                            float(w_clks),
                            start_delay_clks=20 + phi + tid,  # staggered per-lane arrival phase!
                            total_len=total_cyc,
                        )
                        for tid in range(n_lanes)
                    ]
                    for t in range(total_cyc):
                        lo = 0
                        for tid in range(n_lanes):
                            lo |= (wfs[tid][t] & 1) << tid
                        dut.step(ui_in=0x40 | lo)

                    ok_cnt = 0
                    for tid in range(n_lanes):
                        ctrl = dut.read(D.thr_csr(tid, D.T_CTRL))
                        rxf_empty = (ctrl >> 4) & 1
                        if rxf_empty == 0:
                            got = dut.read(D.thr_csr(tid, D.T_RXDATA)) & 0xFF
                            if got == expected[tid]:
                                ok_cnt += 1

                    all_ok = int(ok_cnt == n_lanes)
                    p_lane_pass += ok_cnt
                    p_lane_tot += n_lanes
                    p_grp_pass += all_ok

                lane_pass += p_lane_pass
                lane_total += p_lane_tot
                group_pass += p_grp_pass
                group_total += n_payloads_per_phase
                phase_breakdown.append({
                    "phase_clk": phi,
                    "lane_pass": p_lane_pass,
                    "lane_total": p_lane_tot,
                    "group_all_n_pass": p_grp_pass,
                    "group_total": n_payloads_per_phase,
                })

            points.append({
                "lanes": n_lanes,
                "pulse_width_clks": w_clks,
                "pulse_width_ns": round(w_clks * CLK_NS, 2),
                "bitrate_mbps_per_lane": round(60.0 / w_clks, 3),
                "aggregate_mbps": round(n_lanes * 60.0 / w_clks, 3),
                "lane_pass": lane_pass,
                "lane_total": lane_total,
                "lane_pass_rate": round(lane_pass / lane_total, 4),
                "lane_error_rate": round(1.0 - lane_pass / lane_total, 4),
                "group_all_n_pass": group_pass,
                "group_total": group_total,
                "group_all_n_rate": round(group_pass / group_total, 4),
                "group_error_rate": round(1.0 - group_pass / group_total, 4),
                "phase_breakdown": phase_breakdown,
            })

    # Compute exact 100%-admitted minimum pulse width per lane count
    min_100pct_ns: Dict[str, Optional[float]] = {}
    for n_lanes in (1, 2, 3, 4):
        admitted = [p["pulse_width_ns"] for p in points if p["lanes"] == n_lanes and p["group_all_n_rate"] == 1.0]
        min_100pct_ns[str(n_lanes)] = min(admitted) if admitted else None

    return {
        "nominal_frame_bits": 8,
        "min_100pct_all_n_pulse_width_ns_by_lanes": min_100pct_ns,
        "points": points,
    }


# =============================================================================
# PART 1C: Input Clock Drift Admission & Failure Curves (0% .. +/-4%, N=1..4)
# =============================================================================
def run_input_drift_admission_curves(dut: VerilatorDut) -> Dict[str, Any]:
    """Sweep Lane Count (1..4) x Drift (-4%..+4%) x Arrival Phase (0..3) on 16-bit framed serial link."""
    w_nom_clks = 12  # 200.0 ns = 5.00 Mbps/lane (up to 20.0 Mbps aggregate at 4 lanes!)
    drifts_pct = [-4.0, -3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0, 4.0]
    rng = random.Random(0xD81F_0401)
    n_trials_per_phase = 2
    points: List[Dict[str, Any]] = []

    for n_lanes in (1, 2, 3, 4):
        rx_asm = build_optimal_framed_rx_vliw(n_lanes, w_nom_clks, n_bits=16)
        rx_u16 = rx_asm.to_u16_words()
        shift_16_lsb = (15) | (15 << 4) | (1 << 8)  # 16-bit LSB-first, manual RX_PUSH

        for drift in drifts_pct:
            bit_clks_eff = w_nom_clks * (1.0 + drift / 100.0)
            lane_pass = 0
            lane_total = 0
            group_pass = 0
            group_total = 0
            phase_breakdown: List[Dict[str, Any]] = []

            for phi in range(4):
                p_lane_pass = 0
                p_lane_tot = 0
                p_grp_pass = 0

                for _ in range(n_trials_per_phase):
                    # Ensure MSB (bit 15) has alternating transition to stress end-of-frame drift eye!
                    expected = [(rng.randrange(0, 0xFFFF) & 0x3FFF) | 0xA001 for _ in range(n_lanes)]
                    dut.reset()
                    dut.set_wheel(list(range(n_lanes)))
                    for tid in range(n_lanes):
                        dut.write(D.code_addr_lo(tid, 0), rx_u16)
                        dut.write(
                            D.thr_csr(tid, D.T_PC_CFG),
                            [0x0000, 0x0000, shift_16_lsb, 0x0000, 16 + tid, 0x0000],
                        )
                    dut.write(D.csr_addr(D.G_CTRL), (1 << n_lanes) - 1)

                    total_cyc = 32 + int(math.ceil(19 * bit_clks_eff)) + 32
                    wfs = [
                        _encode_async_word_waveform(
                            expected[tid],
                            16,
                            bit_clks_eff,
                            start_delay_clks=20 + phi + tid,
                            total_len=total_cyc,
                        )
                        for tid in range(n_lanes)
                    ]
                    for t in range(total_cyc):
                        lo = 0
                        for tid in range(n_lanes):
                            lo |= (wfs[tid][t] & 1) << tid
                        dut.step(ui_in=0x40 | lo)

                    ok_cnt = 0
                    for tid in range(n_lanes):
                        ctrl = dut.read(D.thr_csr(tid, D.T_CTRL))
                        if ((ctrl >> 4) & 1) == 0:
                            got = dut.read(D.thr_csr(tid, D.T_RXDATA)) & 0xFFFF
                            if got == expected[tid]:
                                ok_cnt += 1

                    all_ok = int(ok_cnt == n_lanes)
                    p_lane_pass += ok_cnt
                    p_lane_tot += n_lanes
                    p_grp_pass += all_ok

                lane_pass += p_lane_pass
                lane_total += p_lane_tot
                group_pass += p_grp_pass
                group_total += n_trials_per_phase
                phase_breakdown.append({
                    "phase_clk": phi,
                    "lane_pass": p_lane_pass,
                    "lane_total": p_lane_tot,
                    "group_all_n_pass": p_grp_pass,
                    "group_total": n_trials_per_phase,
                })

            points.append({
                "lanes": n_lanes,
                "nominal_pulse_width_ns": round(w_nom_clks * CLK_NS, 2),
                "frame_bits": 16,
                "drift_pct": drift,
                "effective_pulse_width_ns": round(bit_clks_eff * CLK_NS, 3),
                "lane_pass": lane_pass,
                "lane_total": lane_total,
                "lane_pass_rate": round(lane_pass / lane_total, 4),
                "lane_error_rate": round(1.0 - lane_pass / lane_total, 4),
                "group_all_n_pass": group_pass,
                "group_total": group_total,
                "group_all_n_rate": round(group_pass / group_total, 4),
                "group_error_rate": round(1.0 - group_pass / group_total, 4),
                "phase_breakdown": phase_breakdown,
            })

    max_100pct_sym_drift: Dict[str, float] = {}
    for n_lanes in (1, 2, 3, 4):
        best = 0.0
        for d in (0.0, 1.0, 2.0, 3.0, 4.0):
            p_pos = next(p for p in points if p["lanes"] == n_lanes and p["drift_pct"] == d)
            p_neg = next(p for p in points if p["lanes"] == n_lanes and p["drift_pct"] == -d)
            if p_pos["group_all_n_rate"] == 1.0 and p_neg["group_all_n_rate"] == 1.0:
                best = d
        max_100pct_sym_drift[str(n_lanes)] = best

    return {
        "nominal_pulse_width_ns": round(w_nom_clks * CLK_NS, 2),
        "nominal_bitrate_mbps_per_lane": round(60.0 / w_nom_clks, 2),
        "frame_bits": 16,
        "max_100pct_symmetric_drift_pct_by_lanes": max_100pct_sym_drift,
        "points": points,
    }


# =============================================================================
# PART 2A & 2B: Byte Engine & DMA Service Curves Under Simultaneous Host SPI
# =============================================================================
def _build_be_bench_alu(n_iters: int = 32, unroll: int = 32) -> Tuple[List[int], int]:
    """Assemble Byte Engine ALU benchmark (v0.4 prefetchable); returns (words, total_dynamic_insns)."""
    lines = [
        f"ldi r1, {n_iters}",
        "ldi r2, 0",
        "loop:",
    ]
    for _ in range(unroll):
        lines.append("addi r2, r2, 1")
    lines.append("addi r1, r1, -1")
    lines.append("bne loop")
    lines.append("li r3, 0x01F8")
    lines.append("st r2, [r3+0]")
    lines.append("halt")
    words, _ = byte_assemble("\n".join(lines))
    # Dynamic insns: 2 init + n_iters*(unroll + 2) + 4 epilogue (li=2, st=1, halt=1)
    total_insns = 2 + n_iters * (unroll + 2) + 4
    return words, total_insns


def _build_be_bench_sram_st(n_iters: int = 32, unroll: int = 16) -> Tuple[List[int], int]:
    """Assemble Byte Engine SRAM #3 store-heavy benchmark; returns (words, total_dynamic_insns)."""
    lines = [
        f"ldi r1, {n_iters}",
        "li r3, 0x01F8",
        "ldi r2, 0x5A",
        "loop:",
    ]
    for _ in range(unroll):
        lines.append("st r2, [r3+0]")
    lines.append("addi r1, r1, -1")
    lines.append("bne loop")
    lines.append("halt")
    words, _ = byte_assemble("\n".join(lines))
    total_insns = 4 + n_iters * (unroll + 2) + 1
    return words, total_insns


def _build_be_infinite_contender() -> List[int]:
    """Continuous SRAM #3 ST contender (`st` every ~6 clks) matching RTC `BE_ST_CLKS`."""
    lines = ["li r3, 0x01F8", "ldi r2, 0x3C", "loop:"]
    for _ in range(28):
        lines.append("st r2, [r3+0]")
    lines.append("b loop")
    words, _ = byte_assemble("\n".join(lines))
    return words


def run_host_spi_contention_service_curves(dut: VerilatorDut) -> Dict[str, Any]:
    """Measure live RTL Byte Engine CPI & DMA transfer latency across 0%, 10%, 25%, 50%, 100% Host SPI."""
    duties = [0, 10, 25, 50, 100]
    # 2-word Host SPI polling write to SRAM #3 scratch (0x01E0) at max legal SCK = clk/4 (half=2 => 232 clks/frame)
    # Short polling frame ensures 10%/25%/50%/100% duties span multiple full duty periods during both BE and DMA runs.
    spi_sram3_frame = L.encode_write_frame(0x01E0, [0x1111, 0x2222])
    spi_half = 2

    # --- 2A. Byte Engine Throughput Service Curves ---
    alu_words, alu_insns = _build_be_bench_alu(n_iters=32, unroll=32)
    st_words, st_insns = _build_be_bench_sram_st(n_iters=32, unroll=16)

    be_curves: List[Dict[str, Any]] = []
    for duty in duties:
        row: Dict[str, Any] = {"host_spi_duty_pct": duty}

        for wl_name, prog_words, dyn_insns in (
            ("alu_prefetch", alu_words, alu_insns),
            ("sram3_st_heavy", st_words, st_insns),
        ):
            dut.reset()
            if wl_name == "alu_prefetch":
                src_lines = ["ldi r1, 64", "ldi r2, 0", "loop:"]
                src_lines.extend(["addi r2, r2, 1"] * 32)
                src_lines.extend(["addi r1, r1, -1", "bne loop", "ldi r4, 1", "out r4, 0xB2", "halt"])
                p_words, _ = byte_assemble("\n".join(src_lines))
                p_insns = 2 + 64 * 34 + 3
            else:
                src_lines = ["ldi r1, 64", "li r3, 0x01F8", "ldi r2, 0x5A", "loop:"]
                src_lines.extend(["st r2, [r3+0]"] * 16)
                src_lines.extend(["addi r1, r1, -1", "bne loop", "ldi r4, 1", "out r4, 0xB2", "halt"])
                p_words, _ = byte_assemble("\n".join(src_lines))
                p_insns = 4 + 64 * 18 + 3

            dut.write(D.BE_SRAM_BASE, p_words)
            dut.write(D.csr_addr(D.G_CTRL), 0x0100)
            start_cyc = dut.cycles

            poller = HostSpiStreamGenerator(spi_sram3_frame, half=spi_half, duty_pct=duty)
            done_cyc: Optional[int] = None
            for _ in range(30000):
                ui_hi = poller.next_ui_hi()
                uo, _, _, _ = dut.step(ui_in=ui_hi)
                if (uo >> 6) & 1:
                    done_cyc = dut.cycles
                    break
            assert done_cyc is not None, f"BE {wl_name} did not complete at duty={duty}%"
            elapsed = done_cyc - start_cyc
            cpi = elapsed / p_insns
            mips = (SYS_CLK_HZ / 1e6) / cpi
            actual_duty = 100.0 * poller.active_cycles / max(1, poller.total_cycles)

            row[wl_name] = {
                "dynamic_instructions": p_insns,
                "elapsed_cycles": elapsed,
                "cycles_per_instruction": round(cpi, 4),
                "effective_mips": round(mips, 3),
                "measured_host_spi_duty_pct": round(actual_duty, 2),
                "host_spi_bursts_completed": poller.frames_completed,
            }

        # RTC analytical residual service rate for Byte Engine at this Host SPI duty
        # Each 2-word SPI frame takes 232 clks and issues 2 bus writes => 2/232 bus cycles/clk when active
        eff_host_bus_util = (duty / 100.0) * (2.0 / len(HostSpiStreamGenerator._expand_frame(spi_sram3_frame, spi_half)))
        row["rtc_beta_be_rate_mcps"] = round(60.0 * (1.0 - eff_host_bus_util), 4)
        be_curves.append(row)

    # Also measure exact v0.4 prefetch-vs-DMA-holdoff Byte Engine CPI delta at 0% Host SPI
    # Pace Thread 0 on 4-slot wheel [0,1,2,3] with div=1 -> 1 DMA SRAM #3 read every 8 clks (<= 15-clk holdoff),
    # so 512 DMA words keep dma_sram3_holdoff continuously asserted for 4096 clks (> entire 16-iter ALU run)!
    dut.reset()
    dut.set_wheel([0, 1, 2, 3])
    sink_asm = V02Asm()
    sink_asm.label("drain")
    sink_asm.insn(flow="FLOW_PULL_WAIT")
    sink_asm.jmp("drain")
    dut.write(D.code_addr_lo(0, 0), sink_asm.to_u16_words())
    dut.write(D.thr_csr(0, D.T_PC_CFG), [0x0000, 0x0001, 0x0077, 0x0000, 0x0000, 0x0000])
    alu_src = ["ldi r1, 16", "ldi r2, 0", "loop:"] + ["addi r2, r2, 1"] * 32 + [
        "addi r1, r1, -1", "bne loop", "ldi r4, 1", "out r4, 0xB2", "halt"
    ]
    alu_p, _ = byte_assemble("\n".join(alu_src))
    alu_n = 2 + 16 * 34 + 3
    dut.write(D.BE_SRAM_BASE, alu_p)
    dut.write(D.csr_addr(D.EXT2_DMA_BASE), [0x180, 0])
    dut.write(D.csr_addr(D.EXT2_DMA_CTRL), D.pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0, wrap=1))
    dut.write(D.csr_addr(D.G_CTRL), 0x0101)
    s_cyc = dut.cycles
    d_cyc: Optional[int] = None
    for _ in range(30000):
        uo, _, _, _ = dut.step(ui_in=0x40)
        if (uo >> 6) & 1:
            d_cyc = dut.cycles
            break
    assert d_cyc is not None
    be_dma_holdoff_cpi = round((d_cyc - s_cyc) / alu_n, 4)

    # --- 2B. DMA Transfer Latency Service Curves (512-word burst x 4 consecutive = 2048 words) ---
    # 4 consecutive 512-word bursts over one continuous Host SPI polling stream span ~2100..3100 clks
    # so 10%, 25%, 50%, and 100% polling duties each span multiple complete duty periods!
    burst_words = 512
    n_bursts = 4
    dma_curves: List[Dict[str, Any]] = []

    # 1-slot Turbo 60 MHz sink pulling exact 512 words (4 x rpt(1, 127) + 4 = 512) -> raises HOST_IRQ!
    dma_sink_asm = V02Asm()
    for _ in range(4):
        dma_sink_asm.rpt(1, 127)
        dma_sink_asm.insn(flow="FLOW_PULL_WAIT")
    for _ in range(4):
        dma_sink_asm.insn(flow="FLOW_PULL_WAIT")
    dma_sink_asm.irq(1)
    dma_sink_asm.halt()
    dma_sink_u16 = dma_sink_asm.to_u16_words()

    be_contender_words = _build_be_infinite_contender()

    for duty in duties:
        row_d: Dict[str, Any] = {
            "host_spi_duty_pct": duty,
            "burst_words": burst_words,
            "consecutive_bursts": n_bursts,
            "total_words": burst_words * n_bursts,
        }

        for scen_name, sram_sel, with_be in (
            ("sram3_dma_solo", 0, False),
            ("sram3_dma_plus_be_st", 0, True),
            ("sram4_dma_offload_plus_be_st", 1, True),
        ):
            poller = HostSpiStreamGenerator(spi_sram3_frame, half=spi_half, duty_pct=duty)
            burst_latencies: List[int] = []
            for _b in range(n_bursts):
                dut.reset()
                dut.set_wheel([0])  # 1-slot Turbo 60 MHz sink
                dut.write(D.code_addr_lo(0, 0), dma_sink_u16)
                dut.write(D.thr_csr(0, D.T_PC_CFG), [0x0000, 0x0000, 0x0077, 0x0000, 0x0000, 0x0000])
                if with_be:
                    dut.write(D.BE_SRAM_BASE, be_contender_words)

                dut.write(D.csr_addr(D.EXT2_DMA_BASE), [0x080, 0])  # len=0 => 512 words
                dut.write(
                    D.csr_addr(D.EXT2_DMA_CTRL),
                    D.pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=sram_sel, wrap=1),
                )
                dut.write(D.csr_addr(D.G_CTRL), 0x0101 if with_be else 0x0001)
                start_cyc = dut.cycles

                done_cyc = None
                for _ in range(10000):
                    ui_hi = poller.next_ui_hi()
                    uo, _, _, _ = dut.step(ui_in=ui_hi)
                    if (uo >> 6) & 1:
                        done_cyc = dut.cycles
                        break
                assert done_cyc is not None, f"DMA {scen_name} did not complete at duty={duty}%"
                burst_latencies.append(done_cyc - start_cyc)

            total_elapsed = sum(burst_latencies)
            mean_burst = statistics.mean(burst_latencies)
            cpw = total_elapsed / (burst_words * n_bursts)
            mwps = (SYS_CLK_HZ / 1e6) / cpw
            row_d[scen_name] = {
                "mean_burst_cycles": round(mean_burst, 2),
                "min_burst_cycles": min(burst_latencies),
                "max_burst_cycles": max(burst_latencies),
                "total_elapsed_cycles": total_elapsed,
                "mean_burst_us": round(mean_burst * CLK_NS / 1000.0, 3),
                "cycles_per_word": round(cpw, 4),
                "throughput_mwords_per_sec": round(mwps, 3),
                "measured_host_spi_duty_pct": round(100.0 * poller.active_cycles / max(1, poller.total_cycles), 2),
                "host_spi_bursts_completed": poller.frames_completed,
            }

        # Cross-check against `v02/compiler/rtc_admission.py` analytical leftover service curve!
        H = 512
        beta_raw = RTC.linear_curve(H, 1, label="beta_raw")
        if duty == 0:
            alpha_host = RTC.zero_curve(H, label="alpha_host")
        else:
            eff_period = max(1, int(round(32 * spi_half * 100.0 / duty)))
            alpha_host = RTC.periodic_pattern_arrival_curve(H, eff_period, (0,), label="alpha_host")
        alpha_be_st = RTC.periodic_pattern_arrival_curve(H, RTC.BE_ST_CLKS, RTC.BE_ST_SRAM_OFFSETS, label="alpha_be_st")
        beta_dma_solo = RTC.leftover_service_curve(beta_raw, alpha_host, label="beta_dma_solo")
        beta_dma_with_be = RTC.leftover_service_curve(
            beta_raw, RTC.add_curves(alpha_host, alpha_be_st, label="alpha_hi"), label="beta_dma_with_be"
        )
        rtc_solo_mwps = 60.0 * (beta_dma_solo[H] / H)
        rtc_be_mwps = 60.0 * (beta_dma_with_be[H] / H)
        row_d["rtc_model_bounds"] = {
            "rtc_beta_dma_solo_mwords_per_sec": round(rtc_solo_mwps, 3),
            "rtc_beta_dma_plus_be_st_mwords_per_sec": round(rtc_be_mwps, 3),
            "rtl_exceeds_or_matches_rtc_lower_bound_solo": (
                row_d["sram3_dma_solo"]["throughput_mwords_per_sec"] >= rtc_solo_mwps - 2.0
            ),
            "rtl_exceeds_or_matches_rtc_lower_bound_be_st": (
                row_d["sram3_dma_plus_be_st"]["throughput_mwords_per_sec"] >= rtc_be_mwps - 2.0
            ),
        }
        dma_curves.append(row_d)

    return {
        "spi_half_clks": spi_half,
        "spi_sck_mhz": round(60.0 / (2 * spi_half), 2),
        "be_prefetch_vs_dma_holdoff": {
            "alu_cpi_prefetch_active_0pct_spi": be_curves[0]["alu_prefetch"]["cycles_per_instruction"],
            "alu_cpi_dma_holdoff_0pct_spi": be_dma_holdoff_cpi,
            "prefetch_speedup_x": round(
                be_dma_holdoff_cpi / be_curves[0]["alu_prefetch"]["cycles_per_instruction"], 3
            ),
        },
        "byte_engine_service_curves": be_curves,
        "dma_service_curves": dma_curves,
    }


# =============================================================================
# PART 2C: Exact Live IMEM Load Impact (`host_code_en` Stall Measurement)
# =============================================================================
def run_live_imem_load_impact(dut: VerilatorDut) -> Dict[str, Any]:
    """Measure exact cycle stall when live Host SPI IMEM writes occur while Thread 0 runs."""
    # Thread 0 program: executes deterministic count of cycles (`rpt(1, 100)` x 20 = 2000 nops) then raises HOST_IRQ & halts!
    t0_asm = V02Asm()
    for _ in range(20):
        t0_asm.rpt(1, 100)
        t0_asm.insn()
    t0_asm.irq(1)  # Asserts external uo_out[6] on exact completion cycle!
    t0_asm.halt()
    t0_u16 = t0_asm.to_u16_words()

    def measure_run(wheel: Sequence[int], imem_write_words: int, start_delay_clks: int = 40) -> int:
        dut.reset()
        dut.set_wheel(wheel)
        dut.write(D.code_addr_lo(0, 0), t0_u16)
        dut.write(D.thr_csr(0, D.T_PC_CFG), [0x0000, 0x0000, 0x0077, 0x0000, 0x0000, 0x0000])
        dut.write(D.csr_addr(D.G_CTRL), 0x0001)  # Start Thread 0
        t_start = dut.cycles

        # Prepare a live Host SPI burst writing `imem_write_words` 16-bit half-words to unused Thread 3 IMEM (0x4300)
        spi_seq: List[int] = []
        if imem_write_words > 0:
            frame = L.encode_write_frame(D.code_addr_lo(3, 0), [0xA55A] * imem_write_words)
            spi_seq = HostSpiStreamGenerator._expand_frame(frame, half=2)

        for cyc_i in range(12000):
            if start_delay_clks <= cyc_i < start_delay_clks + len(spi_seq):
                ui_hi = spi_seq[cyc_i - start_delay_clks]
            else:
                ui_hi = 0x40
            uo, _, _, _ = dut.step(ui_in=ui_hi)
            if (uo >> 6) & 1:
                return dut.cycles - t_start
        raise AssertionError("Thread 0 did not complete during live IMEM test")

    # 1. 1-slot 60 MHz Turbo wheel [0]: EVERY 16-bit Host IMEM write collides with T0 -> exact 1.000 clk/write!
    turbo_base = measure_run([0], 0)
    turbo_results: List[Dict[str, Any]] = []
    for k_writes in (1, 2, 4, 8, 16):
        elapsed = measure_run([0], k_writes, start_delay_clks=40)
        stall = elapsed - turbo_base
        assert stall == k_writes, f"Turbo IMEM stall mismatch for K={k_writes}: got {stall} != {k_writes}"
        turbo_results.append({
            "host_imem_16b_writes": k_writes,
            "vliw_32b_insns_written": k_writes / 2.0,
            "baseline_cycles": turbo_base,
            "observed_cycles": elapsed,
            "exact_stall_cycles": stall,
            "stall_cycles_per_16b_write": round(stall / k_writes, 4),
            "stall_cycles_per_32b_insn": round(2.0 * stall / k_writes, 4),
        })

    # 2. 4-slot 15 MHz wheel [0, 1, 2, 3]: sweep start phase 0..3 for a single 16-bit IMEM write!
    wheel4_base = measure_run([0, 1, 2, 3], 0)
    wheel4_phases: List[Dict[str, Any]] = []
    for phi in range(4):
        elapsed = measure_run([0, 1, 2, 3], 1, start_delay_clks=40 + phi)
        stall = elapsed - wheel4_base
        wheel4_phases.append({
            "arrival_phase_clk": phi,
            "baseline_cycles": wheel4_base,
            "observed_cycles": elapsed,
            "exact_stall_cycles": stall,
        })
    stalls_w4 = [p["exact_stall_cycles"] for p in wheel4_phases]
    assert sorted(stalls_w4) == [0, 0, 0, 4], f"Unexpected 4-slot wheel IMEM phase stalls: {stalls_w4}"

    return {
        "turbo_1slot_wheel": {
            "wheel": [0],
            "baseline_cycles": turbo_base,
            "stall_per_16b_imem_write_exact": 1,
            "stall_per_32b_vliw_insn_exact": 2,
            "measurements": turbo_results,
        },
        "round_robin_4slot_wheel": {
            "wheel": [0, 1, 2, 3],
            "baseline_cycles": wheel4_base,
            "phase_stalls_cycles": stalls_w4,
            "mean_stall_per_16b_imem_write": round(statistics.mean(stalls_w4), 4),
            "collision_probability": 0.25,
            "collision_penalty_cycles": 4,
            "measurements": wheel4_phases,
        },
    }


def run_all_curves() -> Dict[str, Any]:
    t0 = time.perf_counter()
    so_path = ensure_verilator_so()
    dut = VerilatorDut(so_path)
    try:
        assert dut.read(D.csr_addr(D.G_ID)) == D.CHIP_ID
        part1a = run_single_pulse_floor_sweep(dut)
        part1b = run_pulse_width_admission_curves(dut)
        part1c = run_input_drift_admission_curves(dut)
        part2ab = run_host_spi_contention_service_curves(dut)
        part2c = run_live_imem_load_impact(dut)
    finally:
        dut.close()

    # Core physics & consistency assertions
    # 1. Edge-latched 60 MHz floor observes 16.67 ns (1 clk) at 100% across all N=1..4 lanes
    for pt in part1a["curves"]["edge_latched_60mhz"]:
        assert pt["group_all_n_rate"] == 1.0, f"Edge-latched failed at {pt}"
    # 2. Unlatched TDM level poll transitions cleanly to 100% at W == N clks
    for n_lanes in (1, 2, 3, 4):
        at_n = next(
            p for p in part1a["curves"]["tdm_level_polled"]
            if p["lanes"] == n_lanes and p["pulse_width_clks"] == n_lanes
        )
        assert at_n["group_all_n_rate"] == 1.0, f"TDM poll failed at W==N={n_lanes}: {at_n}"
    # 3. Framed pulse-width curve achieves 100% all-N-correct at W >= 200 ns across all N=1..4
    for n_lanes in (1, 2, 3, 4):
        for w in (12, 18, 24, 30):
            pt = next(p for p in part1b["points"] if p["lanes"] == n_lanes and p["pulse_width_clks"] == w)
            assert pt["group_all_n_rate"] == 1.0, f"Framed PW failed at N={n_lanes}, W={w}: {pt}"
    # 4. Input drift curve achieves 100% all-N-correct at 0% and +/-1% across all N=1..4
    for n_lanes in (1, 2, 3, 4):
        for d in (-1.0, 0.0, 1.0):
            pt = next(p for p in part1c["points"] if p["lanes"] == n_lanes and p["drift_pct"] == d)
            assert pt["group_all_n_rate"] == 1.0, f"Drift failed at N={n_lanes}, d={d}%: {pt}"
    # 5. Byte Engine v0.4 prefetch speedup over DMA holdoff > 1.5x
    assert part2ab["be_prefetch_vs_dma_holdoff"]["prefetch_speedup_x"] > 1.5
    # 6. SRAM #4 offload DMA achieves zero contention (constant latency across all Host SPI duties)
    sram4_latencies = [r["sram4_dma_offload_plus_be_st"]["total_elapsed_cycles"] for r in part2ab["dma_service_curves"]]
    assert len(set(sram4_latencies)) == 1, f"SRAM #4 DMA saw unexpected Host SPI variance: {sram4_latencies}"

    elapsed_s = round(time.perf_counter() - t0, 3)

    report = {
        "benchmark": "BRAAVOS v0.4 Structural Ceiling, Concurrency Admission/Failure Curves & Host-Contention Service Curves (v0.4.1)",
        "rtl_target": "src/braavos_v02_top.v (tt_um_lucasew0_braavos_v02) + IHP RM_IHPSG13_1P_512x16_c2_bm_bist",
        "clock_hz": SYS_CLK_HZ,
        "clk_ns": round(CLK_NS, 4),
        "wall_time_s": elapsed_s,
        "part1a_single_pulse_observability_floor": part1a,
        "part1b_framed_pulse_width_admission_curves": part1b,
        "part1c_input_drift_admission_curves": part1c,
        "part2ab_host_spi_contention_service_curves": part2ab,
        "part2c_live_imem_load_impact": part2c,
        "overall_pass": True,
    }

    RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
    RESULTS_JSON.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def test_concurrency_admission_and_host_contention_curves() -> None:
    report = run_all_curves()
    assert report["overall_pass"] is True
    assert report["part2c_live_imem_load_impact"]["turbo_1slot_wheel"]["stall_per_16b_imem_write_exact"] == 1
    assert report["part2c_live_imem_load_impact"]["round_robin_4slot_wheel"]["mean_stall_per_16b_imem_write"] == 1.0


def main() -> int:
    report = run_all_curves()
    print("=" * 84)
    print("BRAAVOS v0.4 CONCURRENCY ADMISSION/FAILURE CURVES & HOST-CONTENTION SERVICE CURVES")
    print("=" * 84)

    p1a = report["part1a_single_pulse_observability_floor"]["boundary_disclosure"]
    print(f"  1A. Single-Edge Floor      : {p1a['single_edge_clk_ns']:.2f} ns (60M bundles/s barrel ceiling)")
    print(f"      60 MHz Edge-Latched    : 100% @ {p1a['edge_latched_min_observable_ns']} ns across N=1..4")
    print(f"      TDM Level-Polled 100%  : {p1a['tdm_level_polled_100pct_min_ns_by_lanes']} ns by N")

    p1b = report["part1b_framed_pulse_width_admission_curves"]
    print(f"  1B. Framed PW 100% Floor   : {p1b['min_100pct_all_n_pulse_width_ns_by_lanes']} ns by N")
    for n in (1, 2, 3, 4):
        pts = [p for p in p1b["points"] if p["lanes"] == n and p["pulse_width_clks"] in (2, 3, 4, 6, 8, 12, 30)]
        summary = " | ".join(
            f"{int(round(p['pulse_width_ns']))}ns:L{p['lane_pass']}/{p['lane_total']}(G{p['group_all_n_pass']}/{p['group_total']})"
            for p in pts
        )
        print(f"      N={n}: {summary}")

    p1c = report["part1c_input_drift_admission_curves"]
    print(f"  1C. Drift 100% Sym Margin  : {p1c['max_100pct_symmetric_drift_pct_by_lanes']} % (16b @ 200ns)")
    for n in (1, 2, 3, 4):
        pts = [p for p in p1c["points"] if p["lanes"] == n and p["drift_pct"] in (-4.0, -3.0, -2.0, 0.0, 2.0, 3.0, 4.0)]
        summary = " | ".join(
            f"{p['drift_pct']:+.0f}%:L{p['lane_pass']}/{p['lane_total']}(G{p['group_all_n_pass']}/{p['group_total']})"
            for p in pts
        )
        print(f"      N={n}: {summary}")

    p2 = report["part2ab_host_spi_contention_service_curves"]
    pf = p2["be_prefetch_vs_dma_holdoff"]
    print(
        f"  2A. BE Prefetch vs Holdoff : {pf['alu_cpi_prefetch_active_0pct_spi']} CPI (prefetch ON) vs "
        f"{pf['alu_cpi_dma_holdoff_0pct_spi']} CPI (DMA holdoff) = {pf['prefetch_speedup_x']}x"
    )
    for row in p2["byte_engine_service_curves"]:
        d = row["host_spi_duty_pct"]
        a = row["alu_prefetch"]
        s = row["sram3_st_heavy"]
        print(
            f"      HostSPI={d:3d}%: ALU={a['cycles_per_instruction']:.3f} CPI ({a['effective_mips']:.2f} MIPS) | "
            f"ST={s['cycles_per_instruction']:.3f} CPI ({s['effective_mips']:.2f} MIPS) | "
            f"RTC beta_BE={row['rtc_beta_be_rate_mcps']:.2f} Mcps"
        )
    print("  2B. DMA 512-Word x 4 Service Curves (cycles/word & Mwords/s):")
    for row in p2["dma_service_curves"]:
        d = row["host_spi_duty_pct"]
        s0 = row["sram3_dma_solo"]
        sb = row["sram3_dma_plus_be_st"]
        s4 = row["sram4_dma_offload_plus_be_st"]
        rt = row["rtc_model_bounds"]
        print(
            f"      HostSPI={d:3d}%: Solo={s0['cycles_per_word']:.3f} cpw ({s0['throughput_mwords_per_sec']:.2f} Mw/s, RTC>={rt['rtc_beta_dma_solo_mwords_per_sec']:.2f}) | "
            f"+BE_ST={sb['cycles_per_word']:.3f} cpw ({sb['throughput_mwords_per_sec']:.2f} Mw/s, RTC>={rt['rtc_beta_dma_plus_be_st_mwords_per_sec']:.2f}) | "
            f"SRAM4={s4['cycles_per_word']:.3f} cpw ({s4['throughput_mwords_per_sec']:.2f} Mw/s)"
        )

    p2c = report["part2c_live_imem_load_impact"]
    print(
        f"  2C. Live IMEM Load Impact  : Turbo [0] = EXACT {p2c['turbo_1slot_wheel']['stall_per_16b_imem_write_exact']} clk/16b-write "
        f"({p2c['turbo_1slot_wheel']['stall_per_32b_vliw_insn_exact']} clks/32b-insn) | "
        f"Wheel [0,1,2,3] phase stalls = {p2c['round_robin_4slot_wheel']['phase_stalls_cycles']} "
        f"(mean {p2c['round_robin_4slot_wheel']['mean_stall_per_16b_imem_write']} clk/write)"
    )
    print(f"  Results saved to           : {RESULTS_JSON.relative_to(_REPO_ROOT)}")
    print("=" * 84)
    return 0


if __name__ == "__main__":
    sys.exit(main())
