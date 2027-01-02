"""
BRAAVOS v0.3 / v0.4 Adversarial Instruction-Structure Superoptimizer & Joint
Normalized-Wheel + Hardware-Offload Synthesizer.

Self-contained, clean-room module providing four integrated layers that operate
identically on frozen v0.3 (`5c15dbb`) and experimental v0.4 (`hw_rev="v0.3"` /
`"v0.4"`):

  1. Independent Clean-Room 32-bit VLIW Word Decoder & Cycle-Exact RTL Model:
       - Directly decodes raw emitted 32-bit VLIW machine words (`words32`),
         `T_DIV`, and TDM `wheel` with ZERO shared timing-prediction code from
         `scheduler.py` or `timing_verifier.py`.
       - Models every exact `braavos_v02_barrel_core.v` & `braavos_v02_top.v`
         microarchitectural rule:
           * Separate drain of `t_dly_slots` and `t_div_cnt` (additive, never
             multiplied).
           * `ex_dly_flush` when `ex_dly != 0` and `(id_valid && id_tid == ex_tid)
             || (if_tid == ex_tid)` (next wheel gap < 3).
           * `ex_rpt_1inst_flush` on `FLOW_RPT` with 1-instruction body in ID
             (`d_min == 1, div == 0`).
           * Zero-overhead `FLOW_RPT` EX->IF forwarding (`if_fwd_rpt`) and
             architectural rollback (`t_rpt_en_arch`, `t_rpt_cnt_arch`) on stall
             or flush.
           * 2-FF input synchronizer latency (`ui_s1 -> ui_s2`, `uio_s1 -> uio_s2`)
             plus 60 MHz edge-latch registers (`t_prev_in`, `t_edge_rise`,
             `t_edge_fall`) and exact NBA clear priority on `FLOW_WAIT`.

  2. Adversarial Instruction-Structure Search + Z3 SMT Bound Refutation:
       - `synthesize_adversarial_rx`: Enumerates uniform `FLOW_RPT` loops,
         nominal unrolled schedules, exact minimax `dly`/`NOP`-distributed
         unrolled schedules, and `FLOW_WAIT_60`-hybrid schedules. Independently
         decodes every candidate's `words32` across all launch phases and
         sub-clock start-poll quantization `[0, g_prev)` to maximize guaranteed
         worst-case post-start edge displacement (eye margin), backed by Z3 SMT
         UNSAT refutation and tight SAT failure-witness generation.
       - `synthesize_adversarial_tx`: Enumerates looped vs unrolled Bresenham /
         `dly`-balanced TX structures for `async`, `nrz`, `manch`, and `pwm`,
         minimizing worst-case absolute edge error and symmetric period error.
       - `synthesize_spi_target_rx`: Enumerates level-polled vs latched-edge
         (`WM_EDGE_RISE`/`WM_EDGE_FALL` fused with `RX_SAMP`) VLIW structures
         for SPI Mode 0/1/2/3, pushing preselected Mode-0 target RX from 8 clks
         down to 5 clks per half-period (6 MHz SCK @ 60 MHz on `[0,1,2,3]`).

  3. Canonical Normalized 4-Thread Wheel Catalog (`L = 4..8`) & Joint Offload
     Synthesizer:
       - `enumerate_normalized_4thread_wheels(max_len=8)`: Cached canonical
         catalog of all 287 unlabeled normalized 4-thread TDM wheel patterns
         (modulo cyclic rotation & S_4 thread relabeling, covering all 6,620
         rotation-distinct labeled wheels and all 1,544 distinct labeled
         `(d_max_vec, d_min_vec)` signatures) with sub-millisecond indexed
         lookup.
       - `synthesize_joint_4thread_bundle`: Jointly optimizes 2x 60 MHz
         hardware PI-DPLL offload assignment (`DPLL0`/`DPLL1`), optional
         Pin-CLC/TCAM reflex, optimal `L=4..8` normalized wheel + thread-slot
         permutation, per-thread adversarial VLIW structure synthesis, and the
         whole-chip Real-Time Calculus (RTC) admission gate for both
         `hw_rev="v0.3"` and `hw_rev="v0.4"`.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from fractions import Fraction
import functools
import inspect
import itertools
import math
import time
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

try:
    import z3  # type: ignore
except ImportError:  # pragma: no cover - z3 is preinstalled in verification env
    z3 = None


# =============================================================================
# Section 1: Clean-Room VLIW ISA Constants (Independent of scheduler/verifier)
# =============================================================================
CLOCK_HZ_DEFAULT: float = 60_000_000.0
IMEM_WORDS_PER_THREAD: int = 128
NUM_THREADS: int = 4
NUM_DPLLS: int = 2
NUM_CLCS: int = 4
NUM_TCAM_RULES: int = 6
VALID_HW_REVS: Tuple[str, ...] = ("v0.3", "v0.4")


class CandidateInfeasibleError(ValueError):
    """Raised when a synthesized VLIW candidate schedule is infeasible/unsatisfiable."""


class SolverTimeoutError(RuntimeError):
    """Raised when an optimizer or SMT verification step exceeds its timeout."""


class SolverUnavailableError(RuntimeError):
    """Raised when a required external solver backend is unavailable."""


def _require_finite_positive(value: Any, name: str) -> float:
    """Validate that `value` is a finite, strictly positive real number (rejecting bool/NaN/inf/<=0)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite positive number, got {value!r} ({type(value).__name__})")
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"{name} must be finite and > 0, got {value!r}")
    return val


def _require_finite_range(
    value: Any,
    name: str,
    *,
    lo: float,
    hi: float,
    lo_inclusive: bool = True,
    hi_inclusive: bool = True,
) -> float:
    """Validate that `value` is a finite real number within `[lo, hi]` (rejecting bool/NaN/inf)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number, got {value!r} ({type(value).__name__})")
    val = float(value)
    if not math.isfinite(val):
        raise ValueError(f"{name} must be finite, got {value!r}")
    too_low = (val < lo) if lo_inclusive else (val <= lo)
    too_high = (val > hi) if hi_inclusive else (val >= hi)
    if too_low or too_high:
        lb = "[" if lo_inclusive else "("
        rb = "]" if hi_inclusive else ")"
        raise ValueError(f"{name} must be in {lb}{lo}, {hi}{rb}, got {value!r}")
    return val


def _require_exact_int(value: Any, name: str, lo: int, hi: Optional[int] = None) -> int:
    """Validate that `value` is an exact int (rejecting bool/float) within `[lo, hi]`."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} must be an exact int, got {value!r} ({type(value).__name__})")
    if value < lo or (hi is not None and value > hi):
        bound = f"{lo}..{hi}" if hi is not None else f">= {lo}"
        raise ValueError(f"{name} must be in {bound}, got {value}")
    return value

# TX_OP [31:28]
TX_NOP = 0x0
TX_TSR = 0x1
TX_TSR_PEEK = 0x2
TX_TSR_INV = 0x3
TX_DIFF_PEEK = 0x4
TX_DIFF_SHIFT = 0x5
TX_C0 = 0x6
TX_C1 = 0x7
TX_TOG = 0x8
TX_SE0 = 0x9
TX_DIFF_J = 0xA
TX_DIFF_K = 0xB
TX_PULL = 0xC
TX_L2_0 = 0xD
TX_L2_1 = 0xE
TX_IDLE_DIFF = 0xF

# RX_OP [27:25]
RX_NOP = 0x0
RX_SAMP_L0 = 0x1
RX_SAMP_L2 = 0x2
RX_SAMP_DIFF = 0x3
RX_PUSH = 0x4
RX_SAMP_L0_INV = 0x5
RX_CLR = 0x6
RX_ARB_CHK = 0x7

# OE_OP [24:22]
OE_KEEP = 0x0
OE_L0_DRV = 0x1
OE_L0_HIZ = 0x2
OE_DIFF_DRV = 0x3
OE_DIFF_HIZ = 0x4
OE_L1_DRV = 0x5
OE_L1_HIZ = 0x6
OE_ALL_HIZ = 0x7

# SS_OP [21:19]
SS_NONE = 0x0
SS_L1_0 = 0x1
SS_L1_1 = 0x2
SS_L1_TOG = 0x3
SS_L3_0 = 0x4
SS_L3_1 = 0x5
SS_L1_HIZ = 0x6
SS_L1_OD0 = 0x7

# CRC_OP [18:17]
CRC_NONE = 0x0
CRC_TX = 0x1
CRC_RX = 0x2
CRC_INIT = 0x3

# FLOW_OP [16:13]
FLOW_NEXT = 0x0
FLOW_JMP = 0x1
FLOW_JNZ_X = 0x2
FLOW_JNZ_Y = 0x3
FLOW_JPIN = 0x4
FLOW_JFLAG = 0x5
FLOW_RPT = 0x6
FLOW_WAIT = 0x7
FLOW_SET_X = 0x8
FLOW_SET_Y = 0x9
FLOW_IRQ = 0xA
FLOW_PULL_WAIT = 0xB
FLOW_HALT = 0xC
FLOW_WAIT_60 = 0xD
FLOW_WAIT_DPLL = 0xE
FLOW_EVT = 0xF

# FLOW_WAIT modes in IMM[9:7]
WM_PIN_0 = 0x0
WM_PIN_1 = 0x1
WM_DIFF_ACT = 0x2
WM_TX_NEMPTY = 0x3
WM_CLC = 0x4
WM_EDGE_RISE = 0x5
WM_EDGE_FALL = 0x6
WM_DIFF_IDLE = 0x7

# FLOW_JFLAG modes in IMM[9:7]
JF_EOF = 0x0
JF_NOT_EOF = 0x1
JF_ARB = 0x2
JF_TX_EMPTY = 0x3
JF_TX_NEMPTY = 0x4
JF_TSR_HAS = 0x5
JF_DIFF_IDLE = 0x6
JF_CLC_HIT = 0x7

_TX_NAMES = {
    0: "TX_NOP", 1: "TX_TSR", 2: "TX_TSR_PEEK", 3: "TX_TSR_INV",
    4: "TX_DIFF_PEEK", 5: "TX_DIFF_SHIFT", 6: "TX_C0", 7: "TX_C1",
    8: "TX_TOG", 9: "TX_SE0", 10: "TX_DIFF_J", 11: "TX_DIFF_K",
    12: "TX_PULL", 13: "TX_L2_0", 14: "TX_L2_1", 15: "TX_IDLE_DIFF",
}
_RX_NAMES = {
    0: "RX_NOP", 1: "RX_SAMP_L0", 2: "RX_SAMP_L2", 3: "RX_SAMP_DIFF",
    4: "RX_PUSH", 5: "RX_SAMP_L0_INV", 6: "RX_CLR", 7: "RX_ARB_CHK",
}
_FLOW_NAMES = {
    0: "FLOW_NEXT", 1: "FLOW_JMP", 2: "FLOW_JNZ_X", 3: "FLOW_JNZ_Y",
    4: "FLOW_JPIN", 5: "FLOW_JFLAG", 6: "FLOW_RPT", 7: "FLOW_WAIT",
    8: "FLOW_SET_X", 9: "FLOW_SET_Y", 10: "FLOW_IRQ", 11: "FLOW_PULL_WAIT",
    12: "FLOW_HALT", 13: "FLOW_WAIT_60", 14: "FLOW_WAIT_DPLL", 15: "FLOW_EVT",
}
_WM_NAMES = {
    0: "WM_PIN_0", 1: "WM_PIN_1", 2: "WM_DIFF_ACT", 3: "WM_TX_NEMPTY",
    4: "WM_CLC", 5: "WM_EDGE_RISE", 6: "WM_EDGE_FALL", 7: "WM_DIFF_IDLE",
}


def encode_word32(
    *,
    tx: int = TX_NOP,
    rx: int = RX_NOP,
    oe: int = OE_KEEP,
    ss: int = SS_NONE,
    crc: int = CRC_NONE,
    flow: int = FLOW_NEXT,
    dly: int = 0,
    imm: int = 0,
) -> int:
    """Encode a raw 32-bit VLIW instruction word."""
    return (
        ((tx & 0xF) << 28)
        | ((rx & 0x7) << 25)
        | ((oe & 0x7) << 22)
        | ((ss & 0x7) << 19)
        | ((crc & 0x3) << 17)
        | ((flow & 0xF) << 13)
        | ((dly & 0x7) << 10)
        | (imm & 0x3FF)
    )


def pack_shift_csr(
    *,
    tx_bits: int = 8,
    rx_bits: int = 8,
    lsb_first: bool = True,
    autopull: bool = False,
    autopush: bool = True,
) -> int:
    """Pack per-thread T_SHIFT CSR value."""
    return (
        ((tx_bits - 1) & 0xF)
        | (((rx_bits - 1) & 0xF) << 4)
        | ((1 if lsb_first else 0) << 8)
        | ((1 if autopull else 0) << 9)
        | ((1 if autopush else 0) << 10)
    )


def words32_to_u16(words32: Sequence[int]) -> List[int]:
    """Split 32-bit VLIW words into [lo16, hi16, ...] for Host SPI SRAM loading."""
    out: List[int] = []
    for w in words32:
        out.append(w & 0xFFFF)
        out.append((w >> 16) & 0xFFFF)
    return out


@dataclass(frozen=True)
class DecodedVliwWord:
    """Independently decoded 32-bit VLIW machine instruction."""

    raw: int
    tx: int
    rx: int
    oe: int
    ss: int
    crc: int
    flow: int
    dly: int
    imm: int

    @property
    def imm_hi(self) -> int:
        return (self.imm >> 7) & 0x7

    @property
    def imm_lo(self) -> int:
        return self.imm & 0x7F

    @property
    def is_rx_sample(self) -> bool:
        return self.rx in (RX_SAMP_L0, RX_SAMP_L2, RX_SAMP_DIFF, RX_SAMP_L0_INV)

    @property
    def is_tx_drive(self) -> bool:
        return self.tx not in (TX_NOP, TX_PULL) or self.ss != SS_NONE

    def mnemonic(self) -> str:
        parts: List[str] = []
        if self.tx != TX_NOP:
            parts.append(_TX_NAMES.get(self.tx, f"TX_{self.tx}"))
        if self.rx != RX_NOP:
            parts.append(_RX_NAMES.get(self.rx, f"RX_{self.rx}"))
        if self.oe != OE_KEEP:
            parts.append(f"OE={self.oe}")
        if self.ss != SS_NONE:
            parts.append(f"SS={self.ss}")
        if self.flow != FLOW_NEXT:
            fn = _FLOW_NAMES.get(self.flow, f"FLOW_{self.flow}")
            if self.flow == FLOW_WAIT:
                wm = _WM_NAMES.get(self.imm_hi, str(self.imm_hi))
                parts.append(f"{fn}({wm}, l={self.imm & 0x3})")
            elif self.flow == FLOW_RPT:
                parts.append(f"{fn}(len={self.imm_hi + 1}, cnt={self.imm_lo})")
            else:
                parts.append(f"{fn}(0x{self.imm:x})")
        if self.dly != 0:
            parts.append(f"DLY={self.dly}")
        return " | ".join(parts) if parts else "NOP"


def decode_word32(word: int) -> DecodedVliwWord:
    """Clean-room decode of a raw 32-bit VLIW instruction word."""
    w = int(word) & 0xFFFFFFFF
    return DecodedVliwWord(
        raw=w,
        tx=(w >> 28) & 0xF,
        rx=(w >> 25) & 0x7,
        oe=(w >> 22) & 0x7,
        ss=(w >> 19) & 0x7,
        crc=(w >> 17) & 0x3,
        flow=(w >> 13) & 0xF,
        dly=(w >> 10) & 0x7,
        imm=w & 0x3FF,
    )


def disassemble_words32(words32: Sequence[int]) -> List[str]:
    """Return human-readable disassembly of raw 32-bit VLIW words."""
    return [f"{pc:03d}: 0x{w & 0xFFFFFFFF:08X}  {decode_word32(w).mnemonic()}" for pc, w in enumerate(words32)]


# =============================================================================
# Section 1B: Cycle-Exact Clean-Room RTL Pipeline Simulator
# =============================================================================
@dataclass
class CleanRoomSimTrace:
    """Exact cycle-level trace produced by CleanRoomBarrelSim."""

    cycles_run: int
    commits: List[Tuple[int, int, int]]              # (clk, pc, word32)
    wait_commits: List[Tuple[int, int, int]]         # (clk, pc, wait_mode)
    wait_polls: List[Tuple[int, int, bool]]          # (clk, pc, met)
    rx_samples: List[Tuple[int, int, int, int]]      # (clk, pc, bit, rsr_after)
    tx_events: List[Tuple[int, int, int, int]]       # (clk, pc, out4, oe4)
    tx_edges: List[Tuple[int, int, int, int]]        # (clk, pc, new_out4, prev_out4)
    rx_pushed: List[Tuple[int, int]]                 # (clk, word16)
    dly_flushes: int
    rpt_1inst_flushes: int
    halted: bool
    pin_changes: List[Tuple[int, int, int]] = field(default_factory=list)  # (clk_visible, wire_out4, wire_oe4)
    od_violations: int = 0


class CleanRoomBarrelSim:
    """Cycle-exact clean-room simulator of one thread inside `braavos_v02_barrel_core.v`.

    Directly executes raw 32-bit VLIW words on an arbitrary TDM wheel (length 1..8)
    with exact IF -> ID -> EX pipeline stages, 2-FF input synchronizer, separate
    `t_dly_slots` and `t_div_cnt` drain, `ex_dly_flush`, `ex_rpt_1inst_flush`,
    `FLOW_RPT` forwarding/rollback, `FLOW_WAIT_60`, `FLOW_WAIT_DPLL`, and 4-entry
    FWFT FIFOs (`do_push = push && cnt != 4`).
    """

    def __init__(
        self,
        words32: Sequence[int],
        wheel: Sequence[int],
        tid: int = 0,
        div: int = 0,
        shift: int = 0x577,
        init_out: int = 0xF,
        init_oe: int = 0xF,
        od_mask: int = 0x0,
        start_pc: int = 0,
        init_wheel_idx: int = 0,
        init_ext_in: int = 0xF,
        tx_fifo_init: Sequence[int] = (),
        use_2ff_sync: bool = True,
    ) -> None:
        if not wheel or len(wheel) > 8:
            raise ValueError(f"wheel length must be in 1..8, got {len(wheel)}")
        if not (0 <= tid < 4):
            raise ValueError(f"tid must be in 0..3, got {tid}")
        if len(words32) > IMEM_WORDS_PER_THREAD:
            raise ValueError(f"program exceeds {IMEM_WORDS_PER_THREAD} words: {len(words32)}")

        self.imem: List[int] = [int(w) & 0xFFFFFFFF for w in words32]
        self.decoded: List[DecodedVliwWord] = [decode_word32(w) for w in self.imem]
        self.wheel: Tuple[int, ...] = tuple(int(x) for x in wheel)
        self.wheel_len: int = len(self.wheel)
        self.tid: int = int(tid)
        self.t_div: int = int(div) & 0xFFFF
        self.t_shift: int = int(shift) & 0x7FF
        self.od_mask: int = int(od_mask) & 0xF
        self.use_2ff_sync: bool = bool(use_2ff_sync)

        # Shift config fields
        self.tx_bm1 = self.t_shift & 0xF
        self.rx_bm1 = (self.t_shift >> 4) & 0xF
        self.lsb = (self.t_shift >> 8) & 1
        self.autopull = (self.t_shift >> 9) & 1
        self.autopush = (self.t_shift >> 10) & 1

        # Wheel & pipeline registers
        self.wheel_idx: int = int(init_wheel_idx) % self.wheel_len
        self.id_valid: bool = False
        self.id_tid: int = 0
        self.id_pc: int = 0
        self.ex_valid: bool = False
        self.ex_tid: int = 0
        self.ex_pc: int = 0
        self.ex_ir: int = 0

        # Thread architectural context (mirrors eff_start reset in barrel_core.v)
        self.t_running: bool = True
        self.t_halted: bool = False
        self.t_pc: int = int(start_pc) & 0x7F
        self.t_div_cnt: int = 0
        self.t_dly_slots: int = 0
        self.t_wait60: int = 0
        self.t_wait60_armed: bool = False
        self.t_rpt_en: bool = False
        self.t_rpt_cnt: int = 0
        self.t_rpt_start: int = 0
        self.t_rpt_end: int = 0
        self.t_rpt_en_arch: bool = False
        self.t_rpt_cnt_arch: int = 0
        self.t_tsr: int = 0
        self.t_rsr: int = 0
        self.t_tx_cnt: int = 0
        self.t_rx_cnt: int = 0
        self.t_x: int = 0
        self.t_y: int = 0
        self.t_out: int = int(init_out) & 0xF
        self.t_oe: int = int(init_oe) & 0xF
        self.t_flag_eof: bool = False
        self.t_flag_arb: bool = False

        # 2-FF input synchronizer & 60 MHz edge detector
        v0 = int(init_ext_in) & 0xF
        self.sync_s1: int = v0
        self.sync_s2: int = v0
        self.t_prev_in: int = v0
        self.t_edge_rise: int = 0
        self.t_edge_fall: int = 0

        # 4-entry FWFT FIFOs
        self.tx_fifo: List[int] = [int(x) & 0xFFFF for x in tx_fifo_init[:4]]
        self.rx_fifo: List[int] = []

    def _fetch_word(self, pc: int) -> int:
        if 0 <= pc < len(self.imem):
            return self.imem[pc]
        return 0

    def run(
        self,
        max_cycles: int,
        *,
        ext_in_fn: Optional[Callable[[int], int]] = None,
        dpll_fn: Optional[Callable[[int], Tuple[bool, int, bool]]] = None,
        stop_on_rx_samples: Optional[int] = None,
        stop_on_tx_events: Optional[int] = None,
        stop_on_halt: bool = True,
    ) -> CleanRoomSimTrace:
        """Simulate up to `max_cycles` 60 MHz rising clock edges."""
        commits: List[Tuple[int, int, int]] = []
        wait_commits: List[Tuple[int, int, int]] = []
        wait_polls: List[Tuple[int, int, bool]] = []
        rx_samples: List[Tuple[int, int, int, int]] = []
        tx_events: List[Tuple[int, int, int, int]] = []
        tx_edges: List[Tuple[int, int, int, int]] = []
        rx_pushed: List[Tuple[int, int]] = []
        dly_flushes = 0
        rpt_1inst_flushes = 0
        od_m = self.od_mask
        od_inv = (~od_m) & 0xF
        cur_wout = self.t_out & od_inv
        cur_woe = (od_m & (self.t_oe & ((~self.t_out) & 0xF))) | (od_inv & self.t_oe)
        pin_changes: List[Tuple[int, int, int]] = [(0, cur_wout, cur_woe)]
        od_violations = 1 if ((cur_woe & cur_wout) & od_m) != 0 else 0

        rsr_lsb_mask = (1 << self.rx_bm1) & 0xFFFF
        rx_target_cnt = self.rx_bm1 + 1

        # Registered SRAM output from previous IF cycle
        id_ir_reg = 0
        id_dw_reg: Optional[DecodedVliwWord] = None
        ex_dw: Optional[DecodedVliwWord] = None
        nop_dw = decode_word32(0)

        cyc = 0
        while cyc < max_cycles:
            ext_in = (ext_in_fn(cyc) & 0xF) if ext_in_fn is not None else self.sync_s1
            lane_in = self.sync_s2 if self.use_2ff_sync else ext_in

            # Current IF slot
            cur_slot = self.wheel[self.wheel_idx]
            if_slot_valid = (0 <= cur_slot < 4)
            if_tid = cur_slot if if_slot_valid else -1

            # --- EX combinational evaluation ---
            ex_active = self.ex_valid and (self.ex_tid == self.tid) and self.t_running
            dw = ex_dw if ex_active else None

            ex_stall = False
            ex_start_wait60 = False
            ex_clr_wait60 = False
            dpll_have_bit = False
            dpll_bit_val = 0
            dpll_is_eof = False

            if ex_active and dw is not None:
                if dw.flow == FLOW_WAIT:
                    wm = dw.imm_hi
                    lidx = dw.imm & 0x3
                    if wm == WM_PIN_0:
                        wait_met = ((lane_in >> lidx) & 1) == 0
                    elif wm == WM_PIN_1:
                        wait_met = ((lane_in >> lidx) & 1) == 1
                    elif wm == WM_DIFF_ACT:
                        wait_met = ((lane_in >> 2) & 1) != ((lane_in >> 3) & 1)
                    elif wm == WM_TX_NEMPTY:
                        wait_met = len(self.tx_fifo) > 0
                    elif wm == WM_EDGE_RISE:
                        wait_met = ((self.t_edge_rise >> lidx) & 1) == 1
                    elif wm == WM_EDGE_FALL:
                        wait_met = ((self.t_edge_fall >> lidx) & 1) == 1
                    elif wm == WM_DIFF_IDLE:
                        wait_met = ((lane_in >> 2) & 1) == ((lane_in >> 3) & 1)
                    else:
                        wait_met = True
                    wait_polls.append((cyc, self.ex_pc, wait_met))
                    if not wait_met:
                        ex_stall = True
                elif dw.flow == FLOW_PULL_WAIT:
                    if len(self.tx_fifo) == 0:
                        ex_stall = True
                elif dw.flow == FLOW_WAIT_60:
                    if not self.t_wait60_armed:
                        if dw.imm != 0:
                            ex_stall = True
                            ex_start_wait60 = True
                    elif self.t_wait60 != 0:
                        ex_stall = True
                    else:
                        ex_clr_wait60 = True
                elif dw.flow == FLOW_WAIT_DPLL:
                    if dpll_fn is not None:
                        dpll_have_bit, dpll_bit_val, dpll_eof_sig = dpll_fn(cyc)
                    else:
                        dpll_have_bit, dpll_bit_val, dpll_eof_sig = (True, 0, False)
                    dpll_is_eof = bool((dw.imm >> 1) & 1) and (not dpll_have_bit) and dpll_eof_sig
                    if not (dpll_have_bit or dpll_is_eof):
                        ex_stall = True

            ex_commit = ex_active and (not ex_stall)

            # Next TX / OE / SS / TSR state
            next_out = self.t_out
            next_oe = self.t_oe
            next_tsr = self.t_tsr
            next_txc = self.t_tx_cnt
            do_tx_pop = False

            # Next RX / RSR state
            next_rsr = self.t_rsr
            next_rxc = self.t_rx_cnt
            next_eof = self.t_flag_eof
            next_arb = self.t_flag_arb
            do_rx_push = False
            rx_push_val = self.t_rsr
            rx_did_samp = False
            rx_samp_bit = 0

            # Branch / X / Y / RPT / HALT
            ex_branch_taken = False
            ex_branch_tgt = 0
            next_x = self.t_x
            next_y = self.t_y
            ex_set_rpt = False
            ex_halt_now = False

            if ex_active and dw is not None:
                # 1. OE_OP
                if dw.oe == OE_L0_DRV:
                    next_oe |= 0x1
                elif dw.oe == OE_L0_HIZ:
                    next_oe &= ~0x1
                elif dw.oe == OE_DIFF_DRV:
                    next_oe |= 0x3
                elif dw.oe == OE_DIFF_HIZ:
                    next_oe &= ~0x3
                elif dw.oe == OE_L1_DRV:
                    next_oe |= 0x2
                elif dw.oe == OE_L1_HIZ:
                    next_oe &= ~0x2
                elif dw.oe == OE_ALL_HIZ:
                    next_oe = 0

                tsr_bit = (self.t_tsr & 1) if self.lsb else ((self.t_tsr >> self.tx_bm1) & 1)
                tsr_shifted = (self.t_tsr >> 1) if self.lsb else ((self.t_tsr << 1) & 0xFFFF)
                txc_dec = (self.t_tx_cnt - 1) if self.t_tx_cnt != 0 else 0
                txf_emp = (len(self.tx_fifo) == 0)
                txf_hd = self.tx_fifo[0] if not txf_emp else 0

                # 2. TX_OP
                if dw.tx == TX_TSR:
                    next_out = (next_out & ~0x1) | tsr_bit
                    if txc_dec == 0 and self.autopull and not txf_emp:
                        next_tsr = txf_hd
                        next_txc = self.tx_bm1 + 1
                        do_tx_pop = True
                    else:
                        next_tsr = tsr_shifted
                        next_txc = txc_dec
                elif dw.tx == TX_TSR_PEEK:
                    next_out = (next_out & ~0x1) | tsr_bit
                elif dw.tx == TX_TSR_INV:
                    next_out = (next_out & ~0x1) | (1 - tsr_bit)
                    if txc_dec == 0 and self.autopull and not txf_emp:
                        next_tsr = txf_hd
                        next_txc = self.tx_bm1 + 1
                        do_tx_pop = True
                    else:
                        next_tsr = tsr_shifted
                        next_txc = txc_dec
                elif dw.tx == TX_DIFF_PEEK:
                    next_out = (next_out & ~0x3) | ((tsr_bit << 1) | (1 - tsr_bit))
                elif dw.tx == TX_DIFF_SHIFT:
                    next_out = (next_out & ~0x3) | (((1 - tsr_bit) << 1) | tsr_bit)
                    if txc_dec == 0 and self.autopull and not txf_emp:
                        next_tsr = txf_hd
                        next_txc = self.tx_bm1 + 1
                        do_tx_pop = True
                    else:
                        next_tsr = tsr_shifted
                        next_txc = txc_dec
                elif dw.tx == TX_C0:
                    next_out &= ~0x1
                elif dw.tx == TX_C1:
                    next_out |= 0x1
                elif dw.tx == TX_TOG:
                    next_out ^= 0x1
                elif dw.tx == TX_SE0:
                    next_out &= ~0x3
                elif dw.tx == TX_DIFF_J:
                    next_out = (next_out & ~0x3) | 0x1
                elif dw.tx == TX_DIFF_K:
                    next_out = (next_out & ~0x3) | 0x2
                elif dw.tx == TX_PULL:
                    if not txf_emp:
                        next_tsr = txf_hd
                        next_txc = self.tx_bm1 + 1
                        do_tx_pop = True
                elif dw.tx == TX_L2_0:
                    next_out &= ~0x4
                elif dw.tx == TX_L2_1:
                    next_out |= 0x4
                elif dw.tx == TX_IDLE_DIFF:
                    next_out &= ~0x3
                    next_oe &= ~0x3

                if dw.flow == FLOW_PULL_WAIT and not txf_emp:
                    next_tsr = txf_hd
                    next_txc = self.tx_bm1 + 1
                    do_tx_pop = True

                # 3. SS_OP
                if dw.ss == SS_L1_0:
                    next_out &= ~0x2
                    next_oe |= 0x2
                elif dw.ss == SS_L1_1:
                    next_out |= 0x2
                    next_oe |= 0x2
                elif dw.ss == SS_L1_TOG:
                    next_out ^= 0x2
                    next_oe |= 0x2
                elif dw.ss == SS_L3_0:
                    next_out &= ~0x8
                    next_oe |= 0x8
                elif dw.ss == SS_L3_1:
                    next_out |= 0x8
                    next_oe |= 0x8
                elif dw.ss == SS_L1_HIZ:
                    next_oe &= ~0x2
                elif dw.ss == SS_L1_OD0:
                    next_out &= ~0x2
                    next_oe |= 0x2

                # 4. RX_OP
                eff_lin0 = dpll_bit_val if (dw.flow == FLOW_WAIT_DPLL and dpll_have_bit) else (lane_in & 1)
                if dw.rx == RX_SAMP_L0:
                    rx_samp_bit = eff_lin0
                    rx_did_samp = True
                elif dw.rx == RX_SAMP_L2:
                    rx_samp_bit = (lane_in >> 2) & 1
                    rx_did_samp = True
                elif dw.rx == RX_SAMP_DIFF:
                    if ((lane_in >> 2) & 1) == ((lane_in >> 3) & 1):
                        next_eof = True
                    else:
                        next_eof = False
                        rx_samp_bit = (lane_in >> 2) & 1
                        rx_did_samp = True
                elif dw.rx == RX_PUSH:
                    do_rx_push = True
                    rx_push_val = self.t_rsr
                    next_rsr = 0
                    next_rxc = 0
                elif dw.rx == RX_SAMP_L0_INV:
                    rx_samp_bit = 1 - eff_lin0
                    rx_did_samp = True
                elif dw.rx == RX_CLR:
                    next_rsr = 0
                    next_rxc = 0
                elif dw.rx == RX_ARB_CHK:
                    next_arb = (lane_in & 1) != (self.t_out & 1)

                if dw.flow == FLOW_WAIT_DPLL:
                    if dpll_have_bit:
                        next_eof = False
                    elif dpll_is_eof:
                        next_eof = True
                        rx_did_samp = False

                if rx_did_samp:
                    if self.lsb:
                        next_rsr = ((self.t_rsr >> 1) & (~rsr_lsb_mask & 0xFFFF)) | (
                            rsr_lsb_mask if rx_samp_bit else 0
                        )
                    else:
                        next_rsr = ((self.t_rsr << 1) & 0xFFFF) | rx_samp_bit
                    if (self.t_rx_cnt + 1) >= rx_target_cnt and self.autopush:
                        do_rx_push = True
                        rx_push_val = next_rsr
                        next_rsr = 0
                        next_rxc = 0
                    else:
                        next_rxc = self.t_rx_cnt + 1

                # 5. FLOW control
                ex_branch_tgt = dw.imm_lo
                if ex_commit:
                    if dw.flow == FLOW_JMP:
                        ex_branch_taken = True
                    elif dw.flow == FLOW_JNZ_X:
                        if self.t_x != 0:
                            next_x = (self.t_x - 1) & 0xFFFF
                            ex_branch_taken = True
                    elif dw.flow == FLOW_JNZ_Y:
                        if self.t_y != 0:
                            next_y = (self.t_y - 1) & 0xFFFF
                            ex_branch_taken = True
                    elif dw.flow == FLOW_JPIN:
                        pin_l = (dw.imm >> 7) & 0x3
                        pin_v = (dw.imm >> 9) & 0x1
                        if ((lane_in >> pin_l) & 1) == pin_v:
                            ex_branch_taken = True
                    elif dw.flow == FLOW_JFLAG:
                        jf = dw.imm_hi
                        if jf == JF_EOF:
                            hit = next_eof
                        elif jf == JF_NOT_EOF:
                            hit = not next_eof
                        elif jf == JF_ARB:
                            hit = next_arb
                        elif jf == JF_TX_EMPTY:
                            hit = txf_emp
                        elif jf == JF_TX_NEMPTY:
                            hit = not txf_emp
                        elif jf == JF_TSR_HAS:
                            hit = next_txc != 0
                        elif jf == JF_DIFF_IDLE:
                            hit = ((lane_in >> 2) & 1) == ((lane_in >> 3) & 1)
                        else:
                            hit = False
                        if hit:
                            ex_branch_taken = True
                    elif dw.flow == FLOW_SET_X:
                        next_x = dw.imm
                    elif dw.flow == FLOW_SET_Y:
                        next_y = dw.imm

                ex_set_rpt = (dw.flow == FLOW_RPT)
                ex_halt_now = (dw.flow == FLOW_HALT)

            # Architectural RPT rollback & flush detection (exact RTL lines 701-756)
            rpt_cnt_src = (dw.imm_lo if (dw is not None and dw.imm_lo != 0) else (self.t_x & 0x7F))
            ex_rpt_start_w = (self.ex_pc + 1) & 0x7F
            ex_rpt_end_w = (self.ex_pc + 1 + (dw.imm_hi if dw is not None else 0)) & 0x7F
            ex_rpt_cnt_init = (rpt_cnt_src - 1) if rpt_cnt_src > 1 else 0
            ex_rpt_en_init = rpt_cnt_src > 1

            arch_rpt_en_cur = self.t_rpt_en_arch
            arch_rpt_cnt_cur = self.t_rpt_cnt_arch
            ex_rpt_start_cur = self.t_rpt_start
            ex_rpt_end_hit = arch_rpt_en_cur and (self.ex_pc == self.t_rpt_end)
            arch_rpt_dec_en = arch_rpt_cnt_cur > 1
            arch_rpt_dec_cnt = (arch_rpt_cnt_cur - 1) if arch_rpt_dec_en else 0

            if ex_halt_now or ex_branch_taken:
                commit_arch_rpt_en = False
            elif ex_set_rpt:
                commit_arch_rpt_en = ex_rpt_en_init
            elif ex_rpt_end_hit:
                commit_arch_rpt_en = arch_rpt_dec_en
            else:
                commit_arch_rpt_en = arch_rpt_en_cur

            if ex_set_rpt:
                commit_arch_rpt_cnt = ex_rpt_cnt_init
            elif ex_rpt_end_hit:
                commit_arch_rpt_cnt = arch_rpt_dec_cnt
            else:
                commit_arch_rpt_cnt = arch_rpt_cnt_cur

            next_arch_rpt_en = arch_rpt_en_cur if ex_stall else commit_arch_rpt_en
            next_arch_rpt_cnt = arch_rpt_cnt_cur if ex_stall else commit_arch_rpt_cnt

            ex_dly_flush = (
                ex_active
                and (not ex_stall)
                and (dw is not None)
                and (dw.dly != 0)
                and ((self.id_valid and self.id_tid == self.ex_tid) or (if_slot_valid and if_tid == self.ex_tid))
            )
            ex_rpt_1inst_flush = (
                ex_active
                and ex_set_rpt
                and ex_rpt_en_init
                and (dw is not None)
                and (dw.imm_hi == 0)
                and self.id_valid
                and (self.id_tid == self.ex_tid)
                and (self.id_pc == ex_rpt_start_w)
            )

            ex_redirect = False
            ex_redirect_pc = self.ex_pc
            ex_flush_same = False
            if ex_active:
                if ex_stall:
                    ex_redirect = True
                    ex_redirect_pc = self.ex_pc
                    ex_flush_same = True
                elif ex_branch_taken:
                    ex_redirect = True
                    ex_redirect_pc = ex_branch_tgt
                    ex_flush_same = True
                elif ex_halt_now:
                    ex_flush_same = True
                elif ex_dly_flush:
                    ex_redirect = True
                    ex_redirect_pc = ex_rpt_start_cur if ((not ex_set_rpt) and ex_rpt_end_hit) else ((self.ex_pc + 1) & 0x7F)
                    ex_flush_same = True
                    dly_flushes += 1
                elif ex_rpt_1inst_flush:
                    ex_redirect = True
                    ex_redirect_pc = ex_rpt_start_w
                    ex_flush_same = True
                    rpt_1inst_flushes += 1

            # --- IF combinational forwarding (RTL lines 823-831) ---
            if_killed_by_ex = ex_flush_same and (self.ex_tid == if_tid)
            if_fwd_rpt = ex_set_rpt and (self.ex_tid == if_tid)
            eff_rpt_en = ex_rpt_en_init if if_fwd_rpt else self.t_rpt_en
            eff_rpt_start = ex_rpt_start_w if if_fwd_rpt else self.t_rpt_start
            eff_rpt_end = ex_rpt_end_w if if_fwd_rpt else self.t_rpt_end
            eff_rpt_cnt = ex_rpt_cnt_init if if_fwd_rpt else self.t_rpt_cnt
            if_will_fetch = (
                if_slot_valid
                and (if_tid == self.tid)
                and self.t_running
                and (not if_killed_by_ex)
                and (self.t_dly_slots == 0)
                and (self.t_div_cnt == 0)
            )
            if_used_fwd_rpt = if_will_fetch and if_fwd_rpt and eff_rpt_en and (self.t_pc == eff_rpt_end)

            # --- Compute NBA next state (exact posedge ordering!) ---
            n_wheel_idx = 0 if (self.wheel_idx >= self.wheel_len - 1) else (self.wheel_idx + 1)

            # 2-FF input synchronizer NBA
            n_sync_s1 = ext_in
            n_sync_s2 = self.sync_s1

            # 60 MHz background edge latches & wait60 timer NBA
            n_prev_in = lane_in
            n_edge_rise = (self.t_edge_rise | (lane_in & (~self.t_prev_in & 0xF))) & 0xF
            n_edge_fall = (self.t_edge_fall | ((~lane_in & 0xF) & self.t_prev_in)) & 0xF
            n_wait60 = (self.t_wait60 - 1) if self.t_wait60 != 0 else 0

            # Start from current state for thread registers
            n_pc = self.t_pc
            n_div_cnt = self.t_div_cnt
            n_dly_slots = self.t_dly_slots
            n_rpt_en = self.t_rpt_en
            n_rpt_cnt = self.t_rpt_cnt
            n_rpt_start = self.t_rpt_start
            n_rpt_end = self.t_rpt_end
            n_rpt_en_arch = self.t_rpt_en_arch
            n_rpt_cnt_arch = self.t_rpt_cnt_arch
            n_wait60_armed = self.t_wait60_armed
            n_running = self.t_running
            n_halted = self.t_halted

            # Stage 1 (IF -> ID)
            if if_slot_valid and (if_tid == self.tid) and self.t_running and (not if_killed_by_ex):
                if self.t_dly_slots != 0:
                    n_dly_slots = self.t_dly_slots - 1
                    n_id_valid = False
                    n_id_tid = self.id_tid
                    n_id_pc = self.id_pc
                    n_id_ir = id_ir_reg
                    n_id_dw = id_dw_reg
                elif self.t_div_cnt != 0:
                    n_div_cnt = self.t_div_cnt - 1
                    n_id_valid = False
                    n_id_tid = self.id_tid
                    n_id_pc = self.id_pc
                    n_id_ir = id_ir_reg
                    n_id_dw = id_dw_reg
                else:
                    n_id_valid = True
                    n_id_tid = self.tid
                    n_id_pc = self.t_pc
                    if 0 <= self.t_pc < len(self.imem):
                        n_id_ir = self.imem[self.t_pc]
                        n_id_dw = self.decoded[self.t_pc]
                    else:
                        n_id_ir = 0
                        n_id_dw = nop_dw
                    n_div_cnt = self.t_div
                    if eff_rpt_en and (self.t_pc == eff_rpt_end):
                        n_pc = eff_rpt_start
                        if eff_rpt_cnt <= 1:
                            n_rpt_en = False
                            n_rpt_cnt = 0
                        else:
                            n_rpt_cnt = eff_rpt_cnt - 1
                    else:
                        n_pc = (self.t_pc + 1) & 0x7F
            else:
                n_id_valid = False
                n_id_tid = self.id_tid
                n_id_pc = self.id_pc
                n_id_ir = id_ir_reg
                n_id_dw = id_dw_reg

            # Stage 2 (ID -> EX)
            if self.id_valid and (self.id_tid == self.tid) and self.t_running and (not (ex_flush_same and self.ex_tid == self.id_tid)):
                n_ex_valid = True
                n_ex_tid = self.id_tid
                n_ex_pc = self.id_pc
                n_ex_ir = id_ir_reg
                n_ex_dw = id_dw_reg
            else:
                n_ex_valid = False
                n_ex_tid = self.ex_tid
                n_ex_pc = self.ex_pc
                n_ex_ir = self.ex_ir
                n_ex_dw = ex_dw

            # Stage 3 (EX -> WB) — overrides Stage 1 NBA assignments where applicable!
            if ex_active and dw is not None:
                if ex_start_wait60:
                    n_wait60 = dw.imm
                    n_wait60_armed = True
                elif ex_clr_wait60:
                    n_wait60_armed = False

                n_rpt_en_arch = next_arch_rpt_en
                n_rpt_cnt_arch = next_arch_rpt_cnt

                if ex_redirect:
                    n_pc = ex_redirect_pc
                if ex_flush_same:
                    n_rpt_en = next_arch_rpt_en
                if ex_stall or ex_dly_flush or ex_rpt_1inst_flush:
                    n_rpt_cnt = next_arch_rpt_cnt

                if ex_commit:
                    commits.append((cyc, self.ex_pc, self.ex_ir))
                    if dw.flow == FLOW_WAIT:
                        wait_commits.append((cyc, self.ex_pc, dw.imm_hi))
                        if dw.imm_hi == WM_EDGE_RISE:
                            n_edge_rise &= ~(1 << (dw.imm & 0x3))
                        elif dw.imm_hi == WM_EDGE_FALL:
                            n_edge_fall &= ~(1 << (dw.imm & 0x3))

                    prev_out = self.t_out
                    self.t_out = next_out
                    self.t_oe = next_oe
                    self.t_tsr = next_tsr
                    self.t_tx_cnt = next_txc
                    self.t_rsr = next_rsr
                    self.t_rx_cnt = next_rxc
                    self.t_flag_eof = next_eof
                    self.t_flag_arb = next_arb
                    self.t_x = next_x
                    self.t_y = next_y

                    if dw.is_tx_drive:
                        tx_events.append((cyc, self.ex_pc, next_out, next_oe))
                        if next_out != prev_out:
                            tx_edges.append((cyc, self.ex_pc, next_out, prev_out))

                    if rx_did_samp:
                        rx_samples.append((cyc, self.ex_pc, rx_samp_bit, rx_push_val if do_rx_push else next_rsr))

                    if do_tx_pop and len(self.tx_fifo) > 0:
                        self.tx_fifo.pop(0)
                    if do_rx_push:
                        # Exact braavos_fifo.v: do_push = push && (cnt != 4)
                        if len(self.rx_fifo) < 4:
                            self.rx_fifo.append(rx_push_val & 0xFFFF)
                        rx_pushed.append((cyc, rx_push_val & 0xFFFF))

                    if dw.dly != 0:
                        n_dly_slots = dw.dly

                    if ex_set_rpt:
                        n_rpt_start = ex_rpt_start_w
                        n_rpt_end = ex_rpt_end_w
                        if not ex_flush_same:
                            if if_used_fwd_rpt:
                                n_rpt_en = ex_rpt_cnt_init > 1
                                n_rpt_cnt = (ex_rpt_cnt_init - 1) if ex_rpt_cnt_init > 1 else 0
                            elif ex_rpt_en_init:
                                n_rpt_en = True
                                n_rpt_cnt = ex_rpt_cnt_init
                            else:
                                n_rpt_en = False
                                n_rpt_cnt = 0

                    if ex_halt_now:
                        n_running = False
                        n_halted = True
                        n_rpt_en = False

            # Commit NBA state
            self.wheel_idx = n_wheel_idx
            self.sync_s1 = n_sync_s1
            self.sync_s2 = n_sync_s2
            self.t_prev_in = n_prev_in
            self.t_edge_rise = n_edge_rise
            self.t_edge_fall = n_edge_fall
            self.t_wait60 = n_wait60
            self.t_wait60_armed = n_wait60_armed
            self.t_pc = n_pc
            self.t_div_cnt = n_div_cnt
            self.t_dly_slots = n_dly_slots
            self.t_rpt_en = n_rpt_en
            self.t_rpt_cnt = n_rpt_cnt
            self.t_rpt_start = n_rpt_start
            self.t_rpt_end = n_rpt_end
            self.t_rpt_en_arch = n_rpt_en_arch
            self.t_rpt_cnt_arch = n_rpt_cnt_arch
            self.t_running = n_running
            self.t_halted = n_halted
            self.id_valid = n_id_valid
            self.id_tid = n_id_tid
            self.id_pc = n_id_pc
            id_ir_reg = n_id_ir
            id_dw_reg = n_id_dw
            self.ex_valid = n_ex_valid
            self.ex_tid = n_ex_tid
            self.ex_pc = n_ex_pc
            self.ex_ir = n_ex_ir
            ex_dw = n_ex_dw

            cyc += 1
            nw_out = self.t_out & od_inv
            nw_oe = (od_m & (self.t_oe & ((~self.t_out) & 0xF))) | (od_inv & self.t_oe)
            if ((nw_oe & nw_out) & od_m) != 0:
                od_violations += 1
            if nw_out != cur_wout or nw_oe != cur_woe:
                pin_changes.append((cyc, nw_out, nw_oe))
                cur_wout = nw_out
                cur_woe = nw_oe
            if stop_on_rx_samples is not None and len(rx_samples) >= stop_on_rx_samples:
                break
            if stop_on_tx_events is not None and len(tx_events) >= stop_on_tx_events:
                break
            if stop_on_halt and self.t_halted:
                break

        return CleanRoomSimTrace(
            cycles_run=cyc,
            commits=commits,
            wait_commits=wait_commits,
            wait_polls=wait_polls,
            rx_samples=rx_samples,
            tx_events=tx_events,
            tx_edges=tx_edges,
            rx_pushed=rx_pushed,
            dly_flushes=dly_flushes,
            rpt_1inst_flushes=rpt_1inst_flushes,
            halted=self.t_halted,
            pin_changes=pin_changes,
            od_violations=od_violations,
        )


def wheel_positions(wheel: Sequence[int], tid: int) -> List[int]:
    """Return sorted slot indices where `tid` appears in `wheel`."""
    return [i for i, t in enumerate(wheel) if t == tid]


def wheel_gap_profile(wheel: Sequence[int], tid: int) -> Tuple[int, ...]:
    """Return exact cyclic inter-slot gap sequence for `tid` in `wheel`."""
    pos = wheel_positions(wheel, tid)
    if not pos:
        return ()
    L = len(wheel)
    k = len(pos)
    return tuple(((pos[(i + 1) % k] - pos[i]) % L) or L for i in range(k))


def extract_rx_sample_schedule(
    words32: Sequence[int],
    wheel: Sequence[int],
    tid: int,
    div: int,
    n_bits: int,
    *,
    idle_level: int = 1,
    lane: int = 0,
    shift: Optional[int] = None,
    max_cycles: Optional[int] = None,
) -> Dict[int, Dict[str, Any]]:
    """Independently decode `words32` on `wheel` across ALL launch phases `p in P_tid`.

    For each launch phase `p` (wheel slot index of the start-bit `FLOW_WAIT` fetch),
    triggers the start-bit level just in time for the poll at phase `p` (after at
    least one full idle poll cycle) and records:
      - `poll_gap_clks` (`g_prev`): exact clocks since the previous poll of `tid`
      - `sample_offsets_clks`: exact list `[s_0, ..., s_{n-1}]` clocks after `t_poll`
      - `dly_flushes`, `rpt_1inst_flushes`
    """
    pos = wheel_positions(wheel, tid)
    if not pos:
        raise ValueError(f"tid={tid} does not appear in wheel={list(wheel)}")
    L = len(wheel)
    eff_shift = pack_shift_csr(tx_bits=n_bits, rx_bits=n_bits, lsb_first=True, autopush=True) if shift is None else shift
    idle_mask = (0xF if idle_level == 1 else 0x0)
    act_mask = (idle_mask ^ (1 << lane)) & 0xF
    # Generous cycle cap
    cap = max_cycles if max_cycles is not None else max(400, (n_bits + 4) * L * (div + 10) * 4)

    gaps_all = wheel_gap_profile(wheel, tid)
    k_pos = len(pos)
    schedules: Dict[int, Dict[str, Any]] = {}
    rot_cache: Dict[Tuple[int, ...], Dict[str, Any]] = {}
    for p_idx, p_slot in enumerate(pos):
        rot_sig = gaps_all[p_idx:] + gaps_all[:p_idx]
        if rot_sig in rot_cache:
            c_rec = dict(rot_cache[rot_sig])
            c_rec["phase_slot"] = p_slot
            schedules[p_slot] = c_rec
            continue
        # Step 1: Run idle for 2 full wheel revolutions*(div+1) + 4L cycles to locate exact poll cycles
        idle_sim = CleanRoomBarrelSim(
            words32=words32,
            wheel=wheel,
            tid=tid,
            div=div,
            shift=eff_shift,
            init_wheel_idx=0,
            init_ext_in=idle_mask,
            use_2ff_sync=True,
        )
        probe_clks = max(4 * L * (div + 1) + 16, 48)
        probe = idle_sim.run(probe_clks, ext_in_fn=lambda _c: idle_mask, stop_on_halt=False)
        if len(probe.wait_polls) < 2:
            raise CandidateInfeasibleError("RX program did not reach start-bit FLOW_WAIT polling loop")

        # Find a poll cycle whose fetch wheel slot equals `p_slot` (EX is 2 clks after IF)
        chosen_poll: Optional[Tuple[int, int]] = None  # (t_poll, g_prev)
        for idx in range(1, len(probe.wait_polls)):
            t_cur = probe.wait_polls[idx][0]
            t_prev = probe.wait_polls[idx - 1][0]
            if_slot = (t_cur - 2) % L
            if if_slot == p_slot:
                chosen_poll = (t_cur, t_cur - t_prev)
                break
        if chosen_poll is None:
            # Fallback if div skips certain phases: try starting wheel at p_slot
            sim_alt = CleanRoomBarrelSim(
                words32=words32,
                wheel=wheel,
                tid=tid,
                div=div,
                shift=eff_shift,
                init_wheel_idx=p_slot,
                init_ext_in=idle_mask,
                use_2ff_sync=True,
            )
            probe2 = sim_alt.run(probe_clks, ext_in_fn=lambda _c: idle_mask, stop_on_halt=False)
            if len(probe2.wait_polls) < 2:
                raise CandidateInfeasibleError("RX program did not poll start bit on alternate phase")
            t_cur = probe2.wait_polls[1][0]
            t_prev = probe2.wait_polls[0][0]
            init_widx = p_slot
            chosen_poll = (t_cur, t_cur - t_prev)
        else:
            init_widx = 0

        t_poll, g_prev = chosen_poll
        # With 2-FF sync, changing ext_in at cycle (t_poll - 2) first appears on lane_in at t_poll!
        assert t_poll >= 2
        t_ext_drop = t_poll - 2

        def _wave(c: int, drop_c: int = t_ext_drop) -> int:
            return act_mask if c >= drop_c else idle_mask

        sim = CleanRoomBarrelSim(
            words32=words32,
            wheel=wheel,
            tid=tid,
            div=div,
            shift=eff_shift,
            init_wheel_idx=init_widx,
            init_ext_in=idle_mask,
            use_2ff_sync=True,
        )
        tr = sim.run(cap, ext_in_fn=_wave, stop_on_rx_samples=n_bits, stop_on_halt=True)
        if not tr.wait_commits:
            raise CandidateInfeasibleError(f"RX program never committed start-bit wait at phase {p_slot}")
        t_commit = tr.wait_commits[0][0]
        if len(tr.rx_samples) < n_bits:
            raise CandidateInfeasibleError(
                f"RX program produced only {len(tr.rx_samples)}/{n_bits} samples at phase {p_slot}"
            )
        offsets = [s[0] - t_commit for s in tr.rx_samples[:n_bits]]
        entry = {
            "phase_slot": p_slot,
            "t_poll_commit": t_commit,
            "poll_gap_clks": g_prev,
            "sample_offsets_clks": offsets,
            "dly_flushes": tr.dly_flushes,
            "rpt_1inst_flushes": tr.rpt_1inst_flushes,
        }
        schedules[p_slot] = entry
        rot_cache[rot_sig] = entry
    return schedules


def extract_tx_edge_schedule(
    words32: Sequence[int],
    wheel: Sequence[int],
    tid: int,
    div: int,
    expected_events: int,
    *,
    tx_word: int = 0x5555,
    tx_bits: int = 8,
    lsb_first: bool = True,
    autopull: bool = True,
    init_out: int = 0xF,
    max_cycles: Optional[int] = None,
) -> Dict[int, Dict[str, Any]]:
    """Independently decode `words32` TX event timestamps across ALL launch wheel phases."""
    pos = wheel_positions(wheel, tid)
    if not pos:
        raise ValueError(f"tid={tid} does not appear in wheel={list(wheel)}")
    L = len(wheel)
    shift = pack_shift_csr(tx_bits=tx_bits, rx_bits=tx_bits, lsb_first=lsb_first, autopull=autopull, autopush=False)
    cap = max_cycles if max_cycles is not None else max(400, (expected_events + 4) * L * (div + 10) * 4)

    schedules: Dict[int, Dict[str, Any]] = {}
    for p_slot in pos:
        sim = CleanRoomBarrelSim(
            words32=words32,
            wheel=wheel,
            tid=tid,
            div=div,
            shift=shift,
            init_out=init_out,
            init_oe=0xF,
            init_wheel_idx=p_slot,
            tx_fifo_init=(tx_word, tx_word, tx_word, tx_word),
            use_2ff_sync=True,
        )
        tr = sim.run(cap, stop_on_tx_events=expected_events, stop_on_halt=True)
        if len(tr.tx_events) < expected_events:
            raise CandidateInfeasibleError(
                f"TX program produced only {len(tr.tx_events)}/{expected_events} drive events at phase {p_slot}"
            )
        t0 = tr.tx_events[0][0]
        event_offsets = [ev[0] - t0 for ev in tr.tx_events[:expected_events]]
        edge_offsets = [ed[0] - t0 for ed in tr.tx_edges]
        schedules[p_slot] = {
            "phase_slot": p_slot,
            "t_first_event": t0,
            "event_offsets_clks": event_offsets,
            "edge_offsets_clks": edge_offsets,
            "dly_flushes": tr.dly_flushes,
            "rpt_1inst_flushes": tr.rpt_1inst_flushes,
        }
    return schedules


# =============================================================================
# Section 2: Z3 SMT Formal Bound Refutation & Tight Failure Witness
# =============================================================================
@dataclass
class Z3EyeProof:
    """Formal Z3 SMT eye-margin certificate + tight boundary failure witness."""

    verified: bool
    status: str                           # "unsat", "sat", "skipped"
    certified_displacement_clks: float
    setup_hold_clks: float
    discrete_sixteenths: bool
    witness_delta_clks: Optional[float] = None
    witness_found: bool = False
    witness: Optional[Dict[str, Any]] = None
    solve_time_ms: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        return {
            "verified": self.verified,
            "status": self.status,
            "certified_displacement_clks": self.certified_displacement_clks,
            "setup_hold_clks": self.setup_hold_clks,
            "discrete_sixteenths": self.discrete_sixteenths,
            "witness_delta_clks": self.witness_delta_clks,
            "witness_found": self.witness_found,
            "witness": self.witness,
            "solve_time_ms": round(self.solve_time_ms, 3),
        }


def _to_z3_rat(val: float, max_denom: int = 10000) -> Any:
    fr = Fraction(val).limit_denominator(max_denom)
    return z3.Q(fr.numerator, fr.denominator)


def verify_rx_eye_bound_z3(
    schedules_by_phase: Dict[int, Dict[str, Any]],
    period_clks: float,
    bound_clks: float,
    *,
    setup_hold_clks: float = 1.0 / 16.0,
    discrete_sixteenths: bool = True,
    witness_delta_clks: float = 0.25,
) -> Z3EyeProof:
    """Prove via Z3 SMT that NO poll phase and NO edge shift in [-bound, +bound]
    can produce an out-of-window sample, AND synthesize a tight SAT counterexample
    at `bound_clks + witness_delta_clks`.
    """
    if z3 is None:
        return Z3EyeProof(
            verified=False,
            status="skipped",
            certified_displacement_clks=bound_clks,
            setup_hold_clks=setup_hold_clks,
            discrete_sixteenths=discrete_sixteenths,
        )

    t0 = time.perf_counter()
    P_q = _to_z3_rat(period_clks)
    sh_q = _to_z3_rat(setup_hold_clks)

    def _check_bound(b_val: float) -> Tuple[str, Optional[Dict[str, Any]]]:
        b_q = _to_z3_rat(b_val)
        s = z3.Solver()
        phi = z3.Real("phi")
        e_shift = z3.Real("e_shift")
        phase_id = z3.Int("phase_id")
        bit_k = z3.Int("bit_k")
        side_right = z3.Bool("side_right")

        s.add(e_shift >= -b_q, e_shift <= b_q)

        clauses = []
        for p_slot, sc in sorted(schedules_by_phase.items()):
            g_prev = int(sc["poll_gap_clks"])
            offs = sc["sample_offsets_clks"]
            if discrete_sixteenths:
                # Odd sixteenths: phi = (2*m + 1) / 16 for m in 0 .. 8*g_prev - 1
                m_int = z3.Int(f"m_p{p_slot}")
                phi_dom = z3.And(
                    m_int >= 0,
                    m_int < 8 * g_prev,
                    phi == (2 * m_int + 1) * z3.Q(1, 16),
                )
            else:
                phi_dom = z3.And(phi >= z3.Q(0, 1), phi <= z3.Q(g_prev, 1) - sh_q)

            for k, s_k in enumerate(offs):
                t_samp = z3.Q(int(s_k), 1) + phi
                left_edge = z3.Q(k + 1, 1) * P_q + e_shift
                right_edge = z3.Q(k + 2, 1) * P_q + e_shift
                bad_left = z3.And(
                    phase_id == p_slot,
                    bit_k == k,
                    z3.Not(side_right),
                    phi_dom,
                    t_samp < left_edge + sh_q,
                )
                bad_right = z3.And(
                    phase_id == p_slot,
                    bit_k == k,
                    side_right,
                    phi_dom,
                    t_samp > right_edge - sh_q,
                )
                clauses.append(bad_left)
                clauses.append(bad_right)

        s.add(z3.Or(*clauses))
        res = s.check()
        if res == z3.unsat:
            return "unsat", None
        if res == z3.sat:
            mdl = s.model()
            p_val = mdl.eval(phase_id).as_long()
            k_val = mdl.eval(bit_k).as_long()
            is_r = z3.is_true(mdl.eval(side_right))
            phi_f = float(mdl.eval(phi).as_fraction())
            e_f = float(mdl.eval(e_shift).as_fraction())
            s_k_val = schedules_by_phase[p_val]["sample_offsets_clks"][k_val]
            t_samp_f = s_k_val + phi_f
            nom_edge = (k_val + (2 if is_r else 1)) * period_clks
            return "sat", {
                "phase_slot": p_val,
                "bit_index": k_val,
                "edge_side": "right" if is_r else "left",
                "poll_phase_clks": round(phi_f, 6),
                "sample_clk": round(t_samp_f, 6),
                "nominal_edge_clk": round(nom_edge, 6),
                "edge_displacement_clks": round(e_f, 6),
                "shifted_edge_clk": round(nom_edge + e_f, 6),
            }
        return str(res), None

    st, _ = _check_bound(bound_clks)
    witness_found = False
    witness: Optional[Dict[str, Any]] = None
    if st == "unsat" and witness_delta_clks > 0:
        wst, wmodel = _check_bound(bound_clks + witness_delta_clks)
        if wst == "sat":
            witness_found = True
            witness = wmodel

    dt_ms = (time.perf_counter() - t0) * 1000.0
    return Z3EyeProof(
        verified=(st == "unsat"),
        status=st,
        certified_displacement_clks=bound_clks,
        setup_hold_clks=setup_hold_clks,
        discrete_sixteenths=discrete_sixteenths,
        witness_delta_clks=witness_delta_clks,
        witness_found=witness_found,
        witness=witness,
        solve_time_ms=dt_ms,
    )


@dataclass
class Z3TxProof:
    """Formal Z3 SMT TX absolute-edge error certificate."""

    verified: bool
    status: str
    bound_abs_err_clks: float
    solve_time_ms: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        return {
            "verified": self.verified,
            "status": self.status,
            "bound_abs_err_clks": self.bound_abs_err_clks,
            "solve_time_ms": round(self.solve_time_ms, 3),
        }


def verify_tx_edge_bound_z3(
    schedules_by_phase: Dict[int, Dict[str, Any]],
    ideal_offsets_clks: Sequence[float],
    bound_abs_err_clks: float,
) -> Z3TxProof:
    """Prove via Z3 SMT that across all launch phases every TX event stays within
    `±bound_abs_err_clks` of `ideal_offsets_clks`."""
    if z3 is None:
        return Z3TxProof(verified=False, status="skipped", bound_abs_err_clks=bound_abs_err_clks)
    t0 = time.perf_counter()
    s = z3.Solver()
    b_q = _to_z3_rat(bound_abs_err_clks)
    clauses = []
    for p_slot, sc in sorted(schedules_by_phase.items()):
        offs = sc["event_offsets_clks"]
        for k, ideal_t in enumerate(ideal_offsets_clks):
            if k >= len(offs):
                break
            err = z3.Q(int(offs[k]), 1) - _to_z3_rat(ideal_t)
            clauses.append(z3.Or(err > b_q, err < -b_q))
    if not clauses:
        return Z3TxProof(verified=True, status="unsat", bound_abs_err_clks=bound_abs_err_clks)
    s.add(z3.Or(*clauses))
    res = s.check()
    dt_ms = (time.perf_counter() - t0) * 1000.0
    return Z3TxProof(
        verified=(res == z3.unsat),
        status="unsat" if res == z3.unsat else str(res),
        bound_abs_err_clks=bound_abs_err_clks,
        solve_time_ms=dt_ms,
    )


@dataclass
class Z3SpiProof:
    """Formal Z3 SMT proof for latched-edge synchronous target RX hold & overrun safety."""

    verified: bool
    status: str
    d_max: int
    half_period_clks: float
    min_hold_margin_clks: float
    solve_time_ms: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        return {
            "verified": self.verified,
            "status": self.status,
            "d_max": self.d_max,
            "half_period_clks": self.half_period_clks,
            "min_hold_margin_clks": self.min_hold_margin_clks,
            "solve_time_ms": round(self.solve_time_ms, 3),
        }


def verify_spi_rx_bound_z3(
    d_max: int,
    half_period_clks: float,
    *,
    skew_clks: float = 0.0,
) -> Z3SpiProof:
    """Prove via Z3 SMT that latched-edge SPI target RX (`RX_SAMP | FLOW_WAIT(WM_EDGE_*)`)
    samples valid MOSI before it changes at `t_edge + half_period_clks` AND clears
    the edge latch before the next active SCK edge arrives (`t_edge + 2*half_period_clks`).

    Exact RTL timing (verified directly against `braavos_v02_top.v` & `braavos_v02_barrel_core.v`):
      - External SCK active edge arrives in `(k-1, k]` -> captured in `s1` at posedge `k`,
        `s2` at posedge `k+1`, `t_edge_rise/fall` updated after posedge `k+2`, so EX FIRST
        sees `t_edge_* == 1` at posedge `k+3`, and commits no later than `k + 2 + d_max`.
      - External MOSI transitions to bit `i+1` at `t_edge + H - skew`: if it arrives in
        `(k + m - 1, k + m]` where `m = floor(H - skew)` (worst case over continuous phase
        `tau in (0, 1]`), `s1_mosi` captures new MOSI at `k + m`, `s2_mosi` updates AFTER
        `k + m + 1`, so EX reads OLD (valid!) MOSI at all posedges `<= k + m + 1`!
      - Next SCK active edge arrives at `t_edge + 2*H`, setting `t_edge_*` after
        `k + floor(2*H) + 2`, so clearing at `<= k + 2 + d_max` has zero edge loss whenever
        `d_max < floor(2*H)`.
    """
    if z3 is None:
        return Z3SpiProof(
            verified=False,
            status="skipped",
            d_max=d_max,
            half_period_clks=half_period_clks,
            min_hold_margin_clks=0.0,
        )
    t0 = time.perf_counter()
    s = z3.Solver()
    tau = z3.Real("tau")           # sub-clock arrival offset in (0, 1]
    ex_off = z3.Int("ex_off")      # EX commit offset after edge latch in 1..d_max
    k_mosi = z3.Int("k_mosi")      # integer posedge capturing next MOSI in s1
    k_next_sck = z3.Int("k_next")  # integer posedge capturing next SCK active edge in s1

    H_q = _to_z3_rat(half_period_clks)
    sk_q = _to_z3_rat(skew_clks)

    s.add(tau > z3.Q(0, 1), tau <= z3.Q(1, 1))
    s.add(ex_off >= 1, ex_off <= d_max)
    # First posedge >= (tau - 1) + H - skew  (since SCK in (0,1] -> captured at k=1)
    t_mosi = tau + H_q - sk_q
    s.add(z3.ToReal(k_mosi) >= t_mosi, z3.ToReal(k_mosi) < t_mosi + z3.Q(1, 1))
    # First posedge >= tau + 2*H
    t_next = tau + z3.Q(2, 1) * H_q
    s.add(z3.ToReal(k_next_sck) >= t_next, z3.ToReal(k_next_sck) < t_next + z3.Q(1, 1))

    # SCK captured at posedge k=1 -> s2 at 2 -> t_edge latched after 3 -> EX commit at 3 + ex_off
    t_ex_commit = 3 + ex_off
    # EX reads valid OLD MOSI at all posedges <= k_mosi + 1
    bad_hold = t_ex_commit > k_mosi + 1
    # Next SCK sets t_edge after k_next_sck + 2; must clear strictly before k_next_sck + 2
    bad_overrun = t_ex_commit >= k_next_sck + 2

    s.add(z3.Or(bad_hold, bad_overrun))
    res = s.check()
    dt_ms = (time.perf_counter() - t0) * 1000.0
    min_margin = float(math.floor(half_period_clks - skew_clks) + 1 - (d_max + 2))
    return Z3SpiProof(
        verified=(res == z3.unsat),
        status="unsat" if res == z3.unsat else str(res),
        d_max=d_max,
        half_period_clks=half_period_clks,
        min_hold_margin_clks=min_margin,
        solve_time_ms=dt_ms,
    )


# =============================================================================
# Section 3: Adversarial Instruction-Structure Synthesizers
# =============================================================================
def _encode_slot_gap_words(
    base_word: int,
    slot_gap: int,
    div: int,
    *,
    allow_wait60: bool = False,
    mean_slot_clks: float = 4.0,
) -> Optional[List[int]]:
    """Encode a base instruction followed by optional NOPs so the next instruction
    fetches exactly `slot_gap` thread slots later (for `d_min >= 3`, where each
    instruction with `dly in 0..7` consumes `1 + div + dly` thread slots).

    Returns list of 32-bit VLIW words, or None if `slot_gap` is unreachable.
    """
    step_min = 1 + div
    step_max = 1 + div + 7
    if slot_gap < step_min:
        return None
    if slot_gap <= step_max:
        dly = slot_gap - step_min
        w = (base_word & ~(0x7 << 10)) | ((dly & 0x7) << 10)
        return [w]

    # Exact decomposition: k instructions each taking in [step_min, step_max]
    # k * step_min <= slot_gap <= k * step_max
    max_k = min(32, slot_gap // step_min)
    for k in range(2, max_k + 1):
        if k * step_min <= slot_gap <= k * step_max:
            rem = slot_gap - k * step_min
            dlys = [0] * k
            # Distribute delay greedily from first instruction
            for i in range(k):
                take = min(7, rem)
                dlys[i] = take
                rem -= take
            words = [(base_word & ~(0x7 << 10)) | ((dlys[0] & 0x7) << 10)]
            for i in range(1, k):
                words.append(encode_word32(flow=FLOW_NEXT, dly=dlys[i]))
            return words

    # Optional FLOW_WAIT_60 fallback for large periods when div == 0
    if allow_wait60 and div == 0:
        # base_word (dly=0 -> 1 slot) + FLOW_WAIT_60(N) (~ceil((N+1)/d) + 1 slots)
        rem_slots = slot_gap - 2
        if rem_slots >= 2:
            n_clks = int(round((rem_slots - 0.5) * mean_slot_clks))
            if 1 <= n_clks <= 1023:
                w0 = base_word & ~(0x7 << 10)
                w1 = encode_word32(flow=FLOW_WAIT_60, imm=n_clks)
                return [w0, w1]
    return None


def _eval_rx_schedules(
    schedules: Dict[int, Dict[str, Any]],
    period_clks: float,
) -> Tuple[float, float, float]:
    """Compute exact (guaranteed_displacement_clks, sym_period_err_ppm, sym_clock_drift_ppm)
    directly from independently decoded RX sample schedules across all launch phases."""
    min_disp = float("inf")
    max_per_err = 0.0
    min_drift = float("inf")

    for sc in schedules.values():
        g_prev = float(sc["poll_gap_clks"])
        offs = sc["sample_offsets_clks"]
        for k, s_k in enumerate(offs):
            left_m = float(s_k) - (k + 1) * period_clks
            right_m = (k + 2) * period_clks - (float(s_k) + g_prev)
            m_k = min(left_m, right_m)
            if m_k < min_disp:
                min_disp = m_k
            # Symmetric clock drift ppm
            d_left = left_m / ((k + 1) * period_clks)
            d_right = right_m / ((k + 2) * period_clks)
            d_k = min(d_left, d_right)
            if d_k < min_drift:
                min_drift = d_k
            if k > 0:
                step = float(s_k - offs[k - 1])
                per_err = abs(step - period_clks) / period_clks
                if per_err > max_per_err:
                    max_per_err = per_err

    return (
        min_disp,
        max_per_err * 1_000_000.0,
        min_drift * 1_000_000.0,
    )


def _slot_offset_to_clks(wheel: Sequence[int], tid: int, start_slot: int, n_slots: int) -> int:
    """Exact clock delta from slot `start_slot` advancing `n_slots` occurrences of `tid`."""
    pos = wheel_positions(wheel, tid)
    L = len(wheel)
    k = len(pos)
    idx = pos.index(start_slot)
    full_revs, rem = divmod(n_slots, k)
    end_idx = (idx + rem) % k
    rem_clks = (pos[end_idx] - pos[idx]) % L
    if rem > 0 and rem_clks == 0:
        rem_clks = L
    return full_revs * L + rem_clks


@dataclass
class AdversarialRxResult:
    """Synthesized and independently verified adversarial RX VLIW microprogram."""

    words32: List[int]
    div: int
    shift: int
    wheel: Tuple[int, ...]
    tid: int
    period_clks: float
    n_bits: int
    structure_kind: str
    guaranteed_displacement_clks: float
    symmetric_period_err_ppm: float
    symmetric_clock_drift_ppm: float
    sample_offsets_by_phase: Dict[int, List[int]]
    poll_gap_by_phase: Dict[int, int]
    z3_proof: Optional[Z3EyeProof]
    candidates_summary: List[Dict[str, Any]]
    search_time_ms: float
    rejected_candidates: Dict[str, int] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "words32": list(self.words32),
            "word_count": len(self.words32),
            "div": self.div,
            "shift": self.shift,
            "wheel": list(self.wheel),
            "tid": self.tid,
            "period_clks": self.period_clks,
            "n_bits": self.n_bits,
            "structure_kind": self.structure_kind,
            "guaranteed_displacement_clks": round(self.guaranteed_displacement_clks, 6),
            "symmetric_period_err_ppm": round(self.symmetric_period_err_ppm, 2),
            "symmetric_clock_drift_ppm": round(self.symmetric_clock_drift_ppm, 2),
            "sample_offsets_by_phase": {str(k): v for k, v in self.sample_offsets_by_phase.items()},
            "poll_gap_by_phase": {str(k): v for k, v in self.poll_gap_by_phase.items()},
            "z3_proof": self.z3_proof.to_dict() if self.z3_proof is not None else None,
            "candidates_summary": self.candidates_summary,
            "search_time_ms": round(self.search_time_ms, 3),
            "rejected_candidates": dict(self.rejected_candidates),
        }


def synthesize_adversarial_rx(
    period_clks: float,
    wheel: Sequence[int] = (0, 1, 2, 3),
    tid: int = 0,
    div: Optional[int] = None,
    n_bits: int = 8,
    *,
    idle_level: int = 1,
    lsb_first: bool = True,
    max_words: int = 128,
    verify_z3: bool = True,
    include_stop_wait: bool = True,
    loop_forever: bool = True,
    lane: int = 0,
    structure_filter: Optional[str] = None,
) -> AdversarialRxResult:
    """Adversarial RX instruction-structure superoptimizer.

    Enumerates legal 32-bit VLIW RX structures:
      1. `tuned_loop`: `FLOW_WAIT` + optional delay + `FLOW_RPT` uniform loop
      2. `nominal_unrolled`: greedy nearest-slot unrolled sampling
      3. `adversarial_unrolled`: exact minimax DP over per-bit `dly`/`NOP`
         slot placement across ALL wheel launch phases simultaneously
      4. `wait60_hybrid`: `div=0` start-bit poll + `FLOW_WAIT_60` pacing (for
         large bit periods where `div > 0` would hurt start-poll quantization)

    Every candidate's raw `words32` is independently decoded & simulated via
    `CleanRoomBarrelSim` before scoring, and the winner is formally certified
    via Z3 SMT (`verify_rx_eye_bound_z3`).
    """
    t_start = time.perf_counter()
    period_clks = _require_finite_positive(period_clks, "period_clks")
    wheel_t = tuple(int(x) for x in wheel)
    pos = wheel_positions(wheel_t, tid)
    if not pos:
        raise ValueError(f"tid={tid} not present in wheel={wheel_t}")
    gaps = wheel_gap_profile(wheel_t, tid)
    d_min = min(gaps)
    d_max = max(gaps)
    mean_d = len(wheel_t) / float(len(pos))

    wm_start = WM_PIN_0 if idle_level == 1 else WM_PIN_1
    wm_stop = WM_PIN_1 if idle_level == 1 else WM_PIN_0
    rx_op = RX_SAMP_L0 if lane == 0 else RX_SAMP_L2
    shift = pack_shift_csr(tx_bits=n_bits, rx_bits=n_bits, lsb_first=lsb_first, autopull=False, autopush=True)

    wait_start_base = encode_word32(flow=FLOW_WAIT, imm=(wm_start << 7) | (lane & 0x3))
    samp_base = encode_word32(rx=rx_op)
    tail_words: List[int] = []
    if include_stop_wait:
        tail_words.append(encode_word32(flow=FLOW_WAIT, imm=(wm_stop << 7) | (lane & 0x3)))
    if loop_forever:
        tail_words.append(encode_word32(flow=FLOW_JMP, imm=0))
    else:
        tail_words.append(encode_word32(flow=FLOW_HALT))

    # Determine candidate div values to sweep.
    # For RX, div=0 minimizes start-bit poll quantization (`d_max` vs `(1+div)*d_max`);
    # only add targeted div>0 values when period_clks is large enough that div>0
    # might yield a more compact loop.
    if div is not None:
        div_list = [int(div)]
    else:
        div_set = {0}
        if period_clks >= 32.0:
            max_div = max(0, min(32, int(period_clks // max(1.0, mean_d * 4.0))))
            for mult in (4, 6, 8):
                d_est = int(round(period_clks / (mean_d * mult))) - 1
                if 1 <= d_est <= max_div:
                    div_set.add(d_est)
        div_list = sorted(div_set)

    raw_candidates: List[Tuple[str, int, List[int]]] = []

    def _add_cand(kind: str, d_val: int, wlist: Optional[List[int]]) -> None:
        if wlist is None:
            return
        if structure_filter is not None and kind != structure_filter:
            return
        if len(wlist) <= max_words:
            raw_candidates.append((kind, d_val, wlist))

    # Account for extra 1 slot consumed by ex_dly_flush when dly > 0 on d_min == 2
    # or 2 slots on d_min == 1 (exact simulator catches all effects; this guides generation)
    flush_slots = 1 if (d_min == 2) else (2 if d_min == 1 else 0)

    for d_val in div_list:
        step_min = 1 + d_val
        step_clks = step_min * mean_d

        # -----------------------------------------------------------------
        # Structure 1: Tuned uniform FLOW_RPT loop
        # -----------------------------------------------------------------
        # Wait + optional 1 NOP + FLOW_RPT(n_bits, len=1) + RX_SAMP(dly_step)
        est_step_slots = max(step_min, int(round(period_clks / mean_d)))
        for step_slots in sorted({max(step_min, est_step_slots - 1), est_step_slots, est_step_slots + 1}):
            # Check if 1-word or 2-word loop body can achieve step_slots
            body_words = _encode_slot_gap_words(samp_base, step_slots - (flush_slots if step_slots > step_min else 0), d_val)
            if body_words is None or len(body_words) > 8:
                continue
            rpt_word = encode_word32(flow=FLOW_RPT, imm=((len(body_words) - 1) << 7) | (n_bits & 0x7F))
            # Optimal initial offset to center the drifted uniform loop across all n_bits
            # Total span of loop = (n_bits - 1) * step_slots * mean_d
            # Center of bit windows = ((n_bits + 1) / 2.0 + 0.5) * period_clks - g_prev_est / 2
            g_prev_est = step_min * d_max
            ideal_mid_sample = (1.5 + 0.5 * (n_bits - 1)) * period_clks - 0.5 * g_prev_est
            ideal_s0 = ideal_mid_sample - 0.5 * (n_bits - 1) * (step_slots * mean_d)
            # FLOW_RPT itself consumes `step_min` slots (no dly on FLOW_RPT)
            est_init_slots = max(step_min + step_min, int(round(ideal_s0 / mean_d)))
            for init_slots in range(max(2 * step_min, est_init_slots - 2), est_init_slots + 3):
                pre_slots = init_slots - step_min  # slots from FLOW_WAIT to FLOW_RPT
                pre_words = _encode_slot_gap_words(wait_start_base, pre_slots, d_val)
                if pre_words is None:
                    continue
                _add_cand("tuned_loop", d_val, pre_words + [rpt_word] + body_words + tail_words)

        # -----------------------------------------------------------------
        # Structure 2 & 3: Nominal unrolled vs Adversarial Minimax DP unrolled
        # -----------------------------------------------------------------
        if d_min >= 3 or d_val > 0 or period_clks <= 120.0:
            g_prev_by_p = {}
            for p_slot in pos:
                # Exact poll cadence for phase p_slot
                g_prev_by_p[p_slot] = _slot_offset_to_clks(wheel_t, tid, p_slot, step_min)
                # Note: backwards gap equals forward gap of previous occurrence
                idx_p = pos.index(p_slot)
                prev_idx = (idx_p - step_min) % len(pos)
                g_prev_by_p[p_slot] = _slot_offset_to_clks(wheel_t, tid, pos[prev_idx], step_min)

            # Build per-bit candidate slot indices q_k (total thread slots after t_poll)
            # Nominal: single rounded choice; Adversarial: DP over neighborhood [-3..+3] slots
            def _eval_slot_margin(bit_k: int, q_slots: int) -> Tuple[float, float]:
                worst_m = float("inf")
                sum_m = 0.0
                for p_slot in pos:
                    s_clk = _slot_offset_to_clks(wheel_t, tid, p_slot, q_slots)
                    g_p = g_prev_by_p[p_slot]
                    lm = s_clk - (bit_k + 1) * period_clks
                    rm = (bit_k + 2) * period_clks - (s_clk + g_p)
                    m = min(lm, rm)
                    if m < worst_m:
                        worst_m = m
                    sum_m += m
                return worst_m, sum_m / len(pos)

            # Nominal greedy unrolled (targets nominal bit-center (k + 1.5)*P without
            # worst-case start-poll quantization shift compensation)
            nom_qs: List[int] = []
            for k in range(n_bits):
                ideal_clk = (k + 1.5) * period_clks
                q_k = max((k + 1) * step_min, int(round(ideal_clk / mean_d)))
                if nom_qs and q_k < nom_qs[-1] + step_min:
                    q_k = nom_qs[-1] + step_min
                nom_qs.append(q_k)

            # Assemble nominal unrolled
            def _assemble_qs(qs: Sequence[int], allow_w60: bool = False) -> Optional[List[int]]:
                out_w: List[int] = []
                # Wait -> sample 0
                seg0 = _encode_slot_gap_words(wait_start_base, qs[0], d_val, allow_wait60=allow_w60, mean_slot_clks=mean_d)
                if seg0 is None:
                    return None
                out_w.extend(seg0)
                for k in range(len(qs) - 1):
                    delta_q = qs[k + 1] - qs[k]
                    seg = _encode_slot_gap_words(samp_base, delta_q, d_val, allow_wait60=allow_w60, mean_slot_clks=mean_d)
                    if seg is None:
                        return None
                    out_w.extend(seg)
                # Final sample word (with dly matching last spacing or 0)
                last_dly = 0
                if include_stop_wait and len(qs) >= 2:
                    # Wait a bit before polling stop bit so we don't catch data bit 7 == idle prematurely
                    delta_end = max(step_min, int(round(0.75 * period_clks / mean_d)))
                    last_dly = min(7, max(0, delta_end - step_min))
                out_w.append(encode_word32(rx=rx_op, dly=last_dly))
                out_w.extend(tail_words)
                return out_w

            _add_cand("nominal_unrolled", d_val, _assemble_qs(nom_qs, allow_w60=False))

            # Adversarial exact minimax DP over slot positions
            # Candidate slot positions for each bit k: within +/- 3 slots of nominal
            bit_cands: List[List[Tuple[int, float, float]]] = []
            for k in range(n_bits):
                ideal_clk = (k + 1.5) * period_clks - 0.5 * (sum(g_prev_by_p.values()) / len(pos))
                q_c = max(step_min, int(round(ideal_clk / mean_d)))
                c_list: List[Tuple[int, float, float]] = []
                for dq in range(-3, 4):
                    q_try = q_c + dq
                    if q_try >= (k + 1) * step_min:
                        wm, avgm = _eval_slot_margin(k, q_try)
                        c_list.append((q_try, wm, avgm))
                # Sort by worst margin descending
                c_list.sort(key=lambda x: (x[1], x[2]), reverse=True)
                bit_cands.append(c_list[:5])

            # Check reachability of slot gaps for this div
            def _gap_word_cost(delta_q: int) -> Optional[int]:
                if delta_q < step_min:
                    return None
                if delta_q <= step_min + 7:
                    return 1
                max_k = min(16, delta_q // step_min)
                for kk in range(2, max_k + 1):
                    if kk * step_min <= delta_q <= kk * (step_min + 7):
                        return kk
                return None

            # DP: state at bit k is q_k -> (min_margin, sum_margin, -word_cost, path)
            dp: Dict[int, Tuple[float, float, int, List[int]]] = {}
            for q0, wm0, avg0 in bit_cands[0]:
                wc0 = _gap_word_cost(q0)
                if wc0 is not None:
                    dp[q0] = (wm0, avg0, -wc0, [q0])

            for k in range(1, n_bits):
                ndp: Dict[int, Tuple[float, float, int, List[int]]] = {}
                for q_cur, wm_c, avg_c in bit_cands[k]:
                    best_state: Optional[Tuple[float, float, int, List[int]]] = None
                    for q_prev, (pm, pavg, pwc, ppath) in dp.items():
                        wc = _gap_word_cost(q_cur - q_prev)
                        if wc is None:
                            continue
                        tot_wc = pwc - wc
                        if -tot_wc + len(tail_words) + 1 > max_words:
                            continue
                        cand_st = (min(pm, wm_c), pavg + avg_c, tot_wc, ppath + [q_cur])
                        if best_state is None or cand_st[:3] > best_state[:3]:
                            best_state = cand_st
                    if best_state is not None:
                        ndp[q_cur] = best_state
                dp = ndp
                if not dp:
                    break

            if dp:
                # Take top-3 distinct DP solutions to guard against any flush edge effects
                ranked_dp = sorted(dp.values(), key=lambda x: x[:3], reverse=True)
                for _, _, _, best_qs in ranked_dp[:3]:
                    _add_cand("adversarial_unrolled", d_val, _assemble_qs(best_qs, allow_w60=False))

    # -----------------------------------------------------------------
    # Structure 4: div=0 + FLOW_WAIT_60 hybrid (for large periods >= 36 clks)
    # -----------------------------------------------------------------
    if (div is None or div == 0) and period_clks >= 36.0 and mean_d >= 3.0:
        # Keeps start-poll cadence minimal (`d_max`, not `(1+div)*d_max`)!
        g_prev_avg = mean_d
        init_clk_target = 1.5 * period_clks - 0.5 * g_prev_avg
        # FLOW_WAIT(dly=0) -> +mean_d, FLOW_WAIT_60(N) -> +ceil((N+1)/mean_d)*mean_d + mean_d
        n_init_est = max(1, int(round(init_clk_target - 2.0 * mean_d)))
        n_step_est = max(1, int(round(period_clks - 2.0 * mean_d)))
        if 1 <= n_init_est <= 1020 and 1 <= n_step_est <= 1020:
            w_rpt = [
                wait_start_base,
                encode_word32(flow=FLOW_WAIT_60, imm=n_init_est),
                encode_word32(flow=FLOW_RPT, imm=(1 << 7) | (n_bits & 0x7F)),
                samp_base,
                encode_word32(flow=FLOW_WAIT_60, imm=n_step_est),
            ] + tail_words
            _add_cand("wait60_hybrid", 0, w_rpt)
            # Also unrolled FLOW_WAIT_60 with exact alternating N_k for fractional periods!
            if 2 * n_bits + 4 <= max_words:
                w_unr = [wait_start_base, encode_word32(flow=FLOW_WAIT_60, imm=n_init_est)]
                cur_clk = float(math.ceil((n_init_est + 1) / mean_d) * mean_d + 2 * mean_d)
                for k in range(n_bits - 1):
                    target_next = (k + 2.5) * period_clks - 0.5 * g_prev_avg
                    want_delta = max(2.0 * mean_d, target_next - cur_clk)
                    nk = max(1, min(1023, int(round(want_delta - 2.0 * mean_d))))
                    w_unr.append(samp_base)
                    w_unr.append(encode_word32(flow=FLOW_WAIT_60, imm=nk))
                    cur_clk += math.ceil((nk + 1) / mean_d) * mean_d + 2 * mean_d
                w_unr.append(samp_base)
                w_unr.extend(tail_words)
                _add_cand("wait60_hybrid", 0, w_unr)

    # -----------------------------------------------------------------
    # Independent Clean-Room Evaluation of ALL Candidates
    # -----------------------------------------------------------------
    sched_cache: Dict[Tuple[int, Tuple[int, ...]], Optional[Tuple[Dict[int, Dict[str, Any]], float, float, float]]] = {}
    kind_prio = {
        "adversarial_unrolled": 3,
        "wait60_hybrid": 2,
        "nominal_unrolled": 1,
        "tuned_loop": 0,
    }
    best_by_kind: Dict[str, Dict[str, Any]] = {}
    best_overall: Optional[Dict[str, Any]] = None
    rejected_counts: Dict[str, int] = {
        "infeasible": 0,
        "timeout": 0,
        "solver_unavailable": 0,
    }

    for kind, d_val, wlist in raw_candidates:
        sig = (d_val, tuple(wlist))
        if sig not in sched_cache:
            try:
                scheds = extract_rx_sample_schedule(
                    wlist,
                    wheel_t,
                    tid,
                    d_val,
                    n_bits,
                    idle_level=idle_level,
                    lane=lane,
                    shift=shift,
                )
                disp, per_ppm, drift_ppm = _eval_rx_schedules(scheds, period_clks)
                sched_cache[sig] = (scheds, disp, per_ppm, drift_ppm)
            except (CandidateInfeasibleError, ValueError):
                rejected_counts["infeasible"] += 1
                sched_cache[sig] = None
            except (SolverTimeoutError, TimeoutError):
                rejected_counts["timeout"] += 1
                sched_cache[sig] = None
            except SolverUnavailableError:
                rejected_counts["solver_unavailable"] += 1
                sched_cache[sig] = None
        cached = sched_cache[sig]
        if cached is None:
            continue
        scheds, disp, per_ppm, drift_ppm = cached
        rec = {
            "structure_kind": kind,
            "div": d_val,
            "words32": wlist,
            "word_count": len(wlist),
            "guaranteed_displacement_clks": disp,
            "symmetric_period_err_ppm": per_ppm,
            "symmetric_clock_drift_ppm": drift_ppm,
            "schedules": scheds,
        }
        # Rank key: maximize guaranteed displacement, then clock drift, then minimize words & period err
        rank = (
            round(disp, 6),
            round(drift_ppm, 2),
            -len(wlist),
            -round(per_ppm, 2),
            kind_prio.get(kind, 0),
        )
        rec["_rank"] = rank
        if kind not in best_by_kind or rank > best_by_kind[kind]["_rank"]:
            best_by_kind[kind] = rec
        if best_overall is None or rank > best_overall["_rank"]:
            best_overall = rec

    if best_overall is None:
        raise CandidateInfeasibleError(
            f"No feasible VLIW RX structure found for period={period_clks} clks on wheel={wheel_t} tid={tid} "
            f"(rejected={rejected_counts})"
        )

    # Build Z3 formal eye-margin certificate on the winning independently decoded schedule
    z3_proof: Optional[Z3EyeProof] = None
    if verify_z3 and z3 is not None:
        # Certify down to clean 1/16-clock boundary (matches odd-sixteenth discrete model)
        raw_disp = best_overall["guaranteed_displacement_clks"]
        cert_bound = math.floor(raw_disp * 16.0) / 16.0
        if cert_bound >= 0.0:
            z3_proof = verify_rx_eye_bound_z3(
                best_overall["schedules"],
                period_clks=period_clks,
                bound_clks=cert_bound,
                setup_hold_clks=1.0 / 16.0,
                discrete_sixteenths=True,
                witness_delta_clks=0.25,
            )

    summary_rows = [
        {
            "structure_kind": k,
            "div": v["div"],
            "word_count": v["word_count"],
            "guaranteed_displacement_clks": round(v["guaranteed_displacement_clks"], 6),
            "symmetric_period_err_ppm": round(v["symmetric_period_err_ppm"], 2),
            "symmetric_clock_drift_ppm": round(v["symmetric_clock_drift_ppm"], 2),
        }
        for k, v in sorted(best_by_kind.items())
    ]

    dt_ms = (time.perf_counter() - t_start) * 1000.0
    return AdversarialRxResult(
        words32=best_overall["words32"],
        div=best_overall["div"],
        shift=shift,
        wheel=wheel_t,
        tid=tid,
        period_clks=period_clks,
        n_bits=n_bits,
        structure_kind=best_overall["structure_kind"],
        guaranteed_displacement_clks=best_overall["guaranteed_displacement_clks"],
        symmetric_period_err_ppm=best_overall["symmetric_period_err_ppm"],
        symmetric_clock_drift_ppm=best_overall["symmetric_clock_drift_ppm"],
        sample_offsets_by_phase={p: sc["sample_offsets_clks"] for p, sc in best_overall["schedules"].items()},
        poll_gap_by_phase={p: sc["poll_gap_clks"] for p, sc in best_overall["schedules"].items()},
        z3_proof=z3_proof,
        candidates_summary=summary_rows,
        search_time_ms=dt_ms,
        rejected_candidates=rejected_counts,
    )


# -----------------------------------------------------------------------------
# Section 3.2: Adversarial TX Structure Search (async / nrz / manch / pwm)
# -----------------------------------------------------------------------------
@dataclass
class AdversarialTxResult:
    """Synthesized and independently verified adversarial TX VLIW microprogram."""

    words32: List[int]
    div: int
    shift: int
    wheel: Tuple[int, ...]
    tid: int
    family: str
    period_clks: float
    n_bits: int
    structure_kind: str
    max_abs_edge_err_clks: float
    max_period_err_ppm: float
    mean_period_clks: float
    event_offsets_by_phase: Dict[int, List[int]]
    z3_proof: Optional[Z3TxProof]
    candidates_summary: List[Dict[str, Any]]
    search_time_ms: float
    rejected_candidates: Dict[str, int] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "words32": list(self.words32),
            "word_count": len(self.words32),
            "div": self.div,
            "shift": self.shift,
            "wheel": list(self.wheel),
            "tid": self.tid,
            "family": self.family,
            "period_clks": self.period_clks,
            "n_bits": self.n_bits,
            "structure_kind": self.structure_kind,
            "max_abs_edge_err_clks": round(self.max_abs_edge_err_clks, 6),
            "max_period_err_ppm": round(self.max_period_err_ppm, 2),
            "mean_period_clks": round(self.mean_period_clks, 6),
            "event_offsets_by_phase": {str(k): v for k, v in self.event_offsets_by_phase.items()},
            "z3_proof": self.z3_proof.to_dict() if self.z3_proof is not None else None,
            "candidates_summary": self.candidates_summary,
            "search_time_ms": round(self.search_time_ms, 3),
            "rejected_candidates": dict(self.rejected_candidates),
        }


def synthesize_adversarial_tx(
    period_clks: float,
    wheel: Sequence[int] = (0, 1, 2, 3),
    tid: int = 0,
    div: Optional[int] = None,
    n_bits: int = 8,
    *,
    family: str = "async",
    idle_level: int = 1,
    lsb_first: bool = True,
    duty_ratio: float = 0.5,
    max_words: int = 128,
    verify_z3: bool = True,
    loop_forever: bool = False,
) -> AdversarialTxResult:
    """Adversarial TX instruction-structure superoptimizer for `async`, `nrz`,
    `manch`, and `pwm`.

    Enumerates uniform `FLOW_RPT` loops vs unrolled Bresenham / absolute-edge
    `dly`-balanced structures, independently decodes `words32` across ALL launch
    phases via `CleanRoomBarrelSim`, minimizes worst-case absolute edge error and
    symmetric period error, and verifies via Z3 SMT.
    """
    t_start = time.perf_counter()
    period_clks = _require_finite_positive(period_clks, "period_clks")
    duty_ratio = _require_finite_range(duty_ratio, "duty_ratio", lo=0.0, hi=1.0, lo_inclusive=False, hi_inclusive=False)
    if family not in ("async", "nrz", "manch", "pwm"):
        raise ValueError(f"Unsupported TX family {family!r}")
    wheel_t = tuple(int(x) for x in wheel)
    pos = wheel_positions(wheel_t, tid)
    if not pos:
        raise ValueError(f"tid={tid} not present in wheel={wheel_t}")
    gaps = wheel_gap_profile(wheel_t, tid)
    mean_d = len(wheel_t) / float(len(pos))

    tx_start_op = TX_C0 if idle_level == 1 else TX_C1
    tx_stop_op = TX_C1 if idle_level == 1 else TX_C0
    shift = pack_shift_csr(tx_bits=n_bits, rx_bits=n_bits, lsb_first=lsb_first, autopull=True, autopush=False)

    # Define the ideal sequence of (tx_op_word, ideal_offset_clks) events
    events: List[Tuple[int, float]] = []
    if family == "async":
        # Start bit + n_bits data + stop bit
        events.append((encode_word32(tx=tx_start_op), 0.0))
        for k in range(n_bits):
            events.append((encode_word32(tx=TX_TSR), (k + 1) * period_clks))
        events.append((encode_word32(tx=tx_stop_op), (n_bits + 1) * period_clks))
    elif family == "nrz":
        # Active start pulse + n_bits data + idle return
        events.append((encode_word32(tx=tx_start_op), 0.0))
        for k in range(n_bits):
            events.append((encode_word32(tx=TX_TSR), (k + 1) * period_clks))
        events.append((encode_word32(tx=tx_stop_op), (n_bits + 1) * period_clks))
    elif family == "manch":
        # Each bit has two half-bit transitions: TX_TSR_PEEK then TX_TSR_INV
        half_p = 0.5 * period_clks
        for k in range(n_bits):
            events.append((encode_word32(tx=TX_TSR_PEEK), (2 * k) * half_p))
            events.append((encode_word32(tx=TX_TSR_INV), (2 * k + 1) * half_p))
        events.append((encode_word32(tx=tx_stop_op), (2 * n_bits) * half_p))
    elif family == "pwm":
        # Preserve exact asymmetric pulse-high & pulse-low durations!
        high_clks = duty_ratio * period_clks
        for k in range(max(1, n_bits)):
            events.append((encode_word32(tx=TX_C1), k * period_clks))
            events.append((encode_word32(tx=TX_C0), k * period_clks + high_clks))

    n_ev = len(events)
    ideal_offs = [ev[1] for ev in events]
    pre_words_pull = [] if family == "pwm" else [encode_word32(tx=TX_PULL)]
    tail_w = [encode_word32(flow=FLOW_JMP, imm=0)] if loop_forever else [encode_word32(flow=FLOW_HALT)]

    # Determine candidate divs
    min_seg = min(
        (ideal_offs[i + 1] - ideal_offs[i] for i in range(n_ev - 1)),
        default=period_clks,
    )
    if div is not None:
        div_list = [int(div)]
    else:
        max_div = max(0, min(64, int(min_seg // max(1.0, mean_d))))
        div_set = {0}
        for d_try in range(1, min(max_div + 1, 16)):
            div_set.add(d_try)
        for mult in range(1, 9):
            de = int(round(min_seg / (mean_d * mult))) - 1
            for dt in (-1, 0, 1):
                if 0 <= de + dt <= max_div:
                    div_set.add(de + dt)
        div_list = sorted(div_set)

    raw_cands: List[Tuple[str, int, List[int]]] = []

    def _add_tx(kind: str, d_val: int, wlist: Optional[List[int]]) -> None:
        if wlist is not None and len(wlist) <= max_words:
            raw_cands.append((kind, d_val, wlist))

    for d_val in div_list:
        step_min = 1 + d_val

        # -----------------------------------------------------------------
        # Candidate A: Uniform looped FLOW_RPT (for async / nrz / manch / pwm)
        # -----------------------------------------------------------------
        if family in ("async", "nrz"):
            est_step = max(step_min, int(round(period_clks / mean_d)))
            for s_slots in sorted({max(step_min, est_step - 1), est_step, est_step + 1}):
                # Wait: FLOW_RPT takes `step_min` slots between start bit and first data bit!
                start_seg = _encode_slot_gap_words(events[0][0], s_slots - step_min, d_val)
                body_seg = _encode_slot_gap_words(encode_word32(tx=TX_TSR), s_slots, d_val)
                if start_seg is not None and body_seg is not None and len(body_seg) <= 8:
                    rpt = encode_word32(flow=FLOW_RPT, imm=((len(body_seg) - 1) << 7) | (n_bits & 0x7F))
                    _add_tx("uniform_loop", d_val, pre_words_pull + start_seg + [rpt] + body_seg + [events[-1][0]] + tail_w)
        elif family == "manch":
            est_half = max(step_min, int(round((0.5 * period_clks) / mean_d)))
            for h_slots in sorted({max(step_min, est_half - 1), est_half, est_half + 1}):
                s1 = _encode_slot_gap_words(encode_word32(tx=TX_TSR_PEEK), h_slots, d_val)
                s2 = _encode_slot_gap_words(encode_word32(tx=TX_TSR_INV), h_slots, d_val)
                if s1 is not None and s2 is not None and len(s1) + len(s2) <= 8:
                    body = s1 + s2
                    rpt = encode_word32(flow=FLOW_RPT, imm=((len(body) - 1) << 7) | (n_bits & 0x7F))
                    _add_tx("uniform_loop", d_val, pre_words_pull + [rpt] + body + [events[-1][0]] + tail_w)
        elif family == "pwm":
            est_hi = max(step_min, int(round((duty_ratio * period_clks) / mean_d)))
            est_lo = max(step_min, int(round(((1.0 - duty_ratio) * period_clks) / mean_d)))
            for hi_s in sorted({max(step_min, est_hi - 1), est_hi, est_hi + 1}):
                for lo_s in sorted({max(step_min, est_lo - 1), est_lo, est_lo + 1}):
                    s1 = _encode_slot_gap_words(encode_word32(tx=TX_C1), hi_s, d_val)
                    s2 = _encode_slot_gap_words(encode_word32(tx=TX_C0), lo_s, d_val)
                    if s1 is not None and s2 is not None and len(s1) + len(s2) <= 8:
                        body = s1 + s2
                        rpt = encode_word32(flow=FLOW_RPT, imm=((len(body) - 1) << 7) | (n_bits & 0x7F))
                        _add_tx("uniform_loop", d_val, [rpt] + body + tail_w)

        # -----------------------------------------------------------------
        # Candidate B: Unrolled Bresenham / Absolute-Edge Balanced
        # -----------------------------------------------------------------
        # Try slight global phase biases (-0.5..+0.5 slots) to find minimax absolute error
        for bias in (0.0, -0.25, 0.25):
            qs = [0]
            ok = True
            for k in range(1, n_ev):
                q_k = max(qs[-1] + step_min, int(round(ideal_offs[k] / mean_d + bias)))
                qs.append(q_k)
            w_unr: List[int] = list(pre_words_pull)
            for k in range(n_ev - 1):
                seg = _encode_slot_gap_words(events[k][0], qs[k + 1] - qs[k], d_val, allow_wait60=True, mean_slot_clks=mean_d)
                if seg is None:
                    ok = False
                    break
                w_unr.extend(seg)
            if ok:
                w_unr.append(events[-1][0])
                w_unr.extend(tail_w)
                _add_tx("bresenham_unrolled", d_val, w_unr)

    # Independent Clean-Room Evaluation
    seen = set()
    best_by_kind: Dict[str, Dict[str, Any]] = {}
    best_overall: Optional[Dict[str, Any]] = None
    rejected_counts: Dict[str, int] = {
        "infeasible": 0,
        "timeout": 0,
        "solver_unavailable": 0,
    }

    for kind, d_val, wlist in raw_cands:
        sig = (d_val, tuple(wlist))
        if sig in seen:
            continue
        seen.add(sig)
        try:
            scheds = extract_tx_edge_schedule(
                wlist,
                wheel_t,
                tid,
                d_val,
                n_ev,
                tx_word=0x5555,
                tx_bits=n_bits,
                lsb_first=lsb_first,
                autopull=True,
                init_out=(0xF if idle_level == 1 else 0x0),
            )
        except (CandidateInfeasibleError, ValueError):
            rejected_counts["infeasible"] += 1
            continue
        except (SolverTimeoutError, TimeoutError):
            rejected_counts["timeout"] += 1
            continue
        except SolverUnavailableError:
            rejected_counts["solver_unavailable"] += 1
            continue

        max_abs_err = 0.0
        max_per_err = 0.0
        total_span = 0.0
        n_spans = 0
        for sc in scheds.values():
            offs = sc["event_offsets_clks"]
            for k in range(n_ev):
                err = abs(float(offs[k]) - ideal_offs[k])
                if err > max_abs_err:
                    max_abs_err = err
                if k > 0:
                    ideal_step = ideal_offs[k] - ideal_offs[k - 1]
                    if ideal_step > 0:
                        pe = abs((offs[k] - offs[k - 1]) - ideal_step) / ideal_step
                        if pe > max_per_err:
                            max_per_err = pe
            if n_ev >= 2 and ideal_offs[-1] > 0:
                total_span += float(offs[-1]) * (period_clks / ideal_offs[-1])
                n_spans += 1

        mean_p = (total_span / n_spans) if n_spans > 0 else period_clks
        rec = {
            "structure_kind": kind,
            "div": d_val,
            "words32": wlist,
            "word_count": len(wlist),
            "max_abs_edge_err_clks": max_abs_err,
            "max_period_err_ppm": max_per_err * 1_000_000.0,
            "mean_period_clks": mean_p,
            "schedules": scheds,
        }
        # Minimize worst-case absolute edge error, then period error, then word count
        rank = (
            -round(max_abs_err, 6),
            -round(max_per_err * 1_000_000.0, 2),
            -len(wlist),
        )
        rec["_rank"] = rank
        if kind not in best_by_kind or rank > best_by_kind[kind]["_rank"]:
            best_by_kind[kind] = rec
        if best_overall is None or rank > best_overall["_rank"]:
            best_overall = rec

    if best_overall is None:
        raise CandidateInfeasibleError(
            f"No feasible VLIW TX structure found for family={family}, period={period_clks} on wheel={wheel_t} "
            f"(rejected={rejected_counts})"
        )

    z3_proof: Optional[Z3TxProof] = None
    if verify_z3 and z3 is not None:
        cert_err = math.ceil(best_overall["max_abs_edge_err_clks"] * 16.0) / 16.0
        z3_proof = verify_tx_edge_bound_z3(best_overall["schedules"], ideal_offs, cert_err)

    summary_rows = [
        {
            "structure_kind": k,
            "div": v["div"],
            "word_count": v["word_count"],
            "max_abs_edge_err_clks": round(v["max_abs_edge_err_clks"], 6),
            "max_period_err_ppm": round(v["max_period_err_ppm"], 2),
            "mean_period_clks": round(v["mean_period_clks"], 6),
        }
        for k, v in sorted(best_by_kind.items())
    ]

    dt_ms = (time.perf_counter() - t_start) * 1000.0
    return AdversarialTxResult(
        words32=best_overall["words32"],
        div=best_overall["div"],
        shift=shift,
        wheel=wheel_t,
        tid=tid,
        family=family,
        period_clks=period_clks,
        n_bits=n_bits,
        structure_kind=best_overall["structure_kind"],
        max_abs_edge_err_clks=best_overall["max_abs_edge_err_clks"],
        max_period_err_ppm=best_overall["max_period_err_ppm"],
        mean_period_clks=best_overall["mean_period_clks"],
        event_offsets_by_phase={p: sc["event_offsets_clks"] for p, sc in best_overall["schedules"].items()},
        z3_proof=z3_proof,
        candidates_summary=summary_rows,
        search_time_ms=dt_ms,
        rejected_candidates=rejected_counts,
    )


# -----------------------------------------------------------------------------
# Section 3.3: Tight Synchronous Target RX Structure Search (SPI Mode 0/1/2/3)
# -----------------------------------------------------------------------------
@dataclass
class AdversarialSpiRxResult:
    """Synthesized and verified SPI target RX VLIW microprogram."""

    words32: List[int]
    div: int
    shift: int
    wheel: Tuple[int, ...]
    tid: int
    spi_mode: int
    preselected: bool
    half_period_clks: float
    min_half_period_clks: int
    baseline_min_half_period_clks: int
    structure_kind: str
    all_phases_pass: bool
    verified_bytes: int
    z3_proof: Optional[Z3SpiProof]
    candidates_summary: List[Dict[str, Any]]
    search_time_ms: float

    def to_dict(self) -> Dict[str, Any]:
        return {
            "words32": list(self.words32),
            "word_count": len(self.words32),
            "div": self.div,
            "shift": self.shift,
            "wheel": list(self.wheel),
            "tid": self.tid,
            "spi_mode": self.spi_mode,
            "preselected": self.preselected,
            "half_period_clks": self.half_period_clks,
            "min_half_period_clks": self.min_half_period_clks,
            "baseline_min_half_period_clks": self.baseline_min_half_period_clks,
            "structure_kind": self.structure_kind,
            "all_phases_pass": self.all_phases_pass,
            "verified_bytes": self.verified_bytes,
            "z3_proof": self.z3_proof.to_dict() if self.z3_proof is not None else None,
            "candidates_summary": self.candidates_summary,
            "search_time_ms": round(self.search_time_ms, 3),
        }


def _simulate_spi_clean_room(
    words32: Sequence[int],
    wheel: Sequence[int],
    tid: int,
    shift: int,
    n_bits: int,
    spi_mode: int,
    half_period_clks: int,
    test_bytes: Sequence[int],
    *,
    lsb_first: bool = False,
    data_lane: int = 0,
    clk_lane: int = 1,
    cs_lane: int = 2,
    preselected: bool = True,
) -> Tuple[bool, int]:
    """Verify SPI target RX bit-exactness across ALL wheel launch phases and test bytes."""
    cpol = (spi_mode >> 1) & 1
    cpha = spi_mode & 1
    L = len(wheel)
    passed = 0
    total = 0

    for widx in range(L):
        for byte_val in test_bytes:
            total += 1
            bits = [
                ((byte_val >> k) & 1) if lsb_first else ((byte_val >> (n_bits - 1 - k)) & 1)
                for k in range(n_bits)
            ]
            # Start frame after 4*L idle clocks so thread is armed at its first WAIT
            t_frame_start = 4 * L + widx

            def _spi_wave(c: int, t0: int = t_frame_start, b_seq: List[int] = bits) -> int:
                # Idle state: CS=0 if preselected else 1, SCK=cpol, MOSI=b_seq[0] if cpha==0 else 0
                cs_v = 0 if preselected else 1
                sck_v = cpol
                mosi_v = 0
                if c >= t0:
                    cs_v = 0
                    rel = c - t0
                    if cpha == 0:
                        # Bit k valid on [2*k*H, (2*k+2)*H); SCK active on [(2*k+1)*H, (2*k+2)*H)
                        bit_idx = rel // (2 * half_period_clks)
                        in_bit = rel % (2 * half_period_clks)
                        if bit_idx < n_bits:
                            mosi_v = b_seq[bit_idx]
                            sck_v = (1 - cpol) if in_bit >= half_period_clks else cpol
                        else:
                            mosi_v = 0
                            sck_v = cpol
                            if not preselected and rel >= n_bits * 2 * half_period_clks + half_period_clks:
                                cs_v = 1
                    else:
                        # CPHA=1: SCK first goes active on [2*k*H, (2*k+1)*H) while driving MOSI;
                        # sample edge is return to CPOL at (2*k+1)*H, MOSI held until (2*k+2)*H!
                        bit_idx = rel // (2 * half_period_clks)
                        in_bit = rel % (2 * half_period_clks)
                        if bit_idx < n_bits:
                            mosi_v = b_seq[bit_idx]
                            sck_v = (1 - cpol) if in_bit < half_period_clks else cpol
                        else:
                            mosi_v = 0
                            sck_v = cpol
                            if not preselected and rel >= n_bits * 2 * half_period_clks + half_period_clks:
                                cs_v = 1
                return ((cs_v & 1) << cs_lane) | ((sck_v & 1) << clk_lane) | ((mosi_v & 1) << data_lane)

            init_in = ((0 if preselected else 1) << cs_lane) | (cpol << clk_lane)
            sim = CleanRoomBarrelSim(
                words32=words32,
                wheel=wheel,
                tid=tid,
                div=0,
                shift=shift,
                init_wheel_idx=widx,
                init_ext_in=init_in,
                use_2ff_sync=True,
            )
            max_c = t_frame_start + (n_bits + 3) * 2 * half_period_clks + 4 * L
            tr = sim.run(max_c, ext_in_fn=_spi_wave, stop_on_halt=True)
            if len(tr.rx_pushed) >= 1 and (tr.rx_pushed[0][1] & ((1 << n_bits) - 1)) == byte_val:
                passed += 1
            else:
                return False, passed

    return (passed == total), passed


def synthesize_spi_target_rx(
    half_period_clks: float,
    wheel: Sequence[int] = (0, 1, 2, 3),
    tid: int = 0,
    n_bits: int = 8,
    *,
    spi_mode: int = 0,
    preselected: bool = True,
    lsb_first: bool = False,
    data_lane: int = 0,
    clk_lane: int = 1,
    cs_lane: int = 2,
    verify_z3: bool = True,
    loop_forever: bool = False,
) -> AdversarialSpiRxResult:
    """Enumerate and verify SPI target RX VLIW structures (Modes 0, 1, 2, 3).

    Compares:
      1. `level_polled_baseline`: `WAIT(active_level); RX_SAMP; WAIT(idle_level)`
         -> requires `half_period >= 2 * d_max` (8 clks on `[0,1,2,3]`).
      2. `latched_edge_rpt`: `FLOW_RPT n_bits { RX_SAMP | FLOW_WAIT(WM_EDGE_RISE/FALL) }`
         -> 3 words, pushes `half_period` down to `d_max + 1` (5 clks on `[0,1,2,3]`).
      3. `latched_edge_unrolled`: `n_bits` fused `RX_SAMP | FLOW_WAIT(WM_EDGE_RISE/FALL)`
         -> `n_bits + 1` words, zero RPT overhead, `half_period` down to `d_max + 1`!
    """
    t_start = time.perf_counter()
    if spi_mode not in (0, 1, 2, 3):
        raise ValueError(f"spi_mode must be 0..3, got {spi_mode}")
    wheel_t = tuple(int(x) for x in wheel)
    gaps = wheel_gap_profile(wheel_t, tid)
    if not gaps:
        raise ValueError(f"tid={tid} not present in wheel={wheel_t}")
    d_max = max(gaps)

    cpol = (spi_mode >> 1) & 1
    cpha = spi_mode & 1
    # Mode 0 (0,0) & Mode 3 (1,1) sample on RISING edge; Mode 1 (0,1) & Mode 2 (1,0) on FALLING edge
    sample_on_rise = (cpol == cpha)
    wm_edge = WM_EDGE_RISE if sample_on_rise else WM_EDGE_FALL
    wm_active = WM_PIN_1 if sample_on_rise else WM_PIN_0
    wm_idle = WM_PIN_0 if sample_on_rise else WM_PIN_1

    rx_op = RX_SAMP_L0 if data_lane == 0 else RX_SAMP_L2
    shift = pack_shift_csr(tx_bits=n_bits, rx_bits=n_bits, lsb_first=lsb_first, autopull=False, autopush=True)
    tail_w = [encode_word32(flow=FLOW_JMP, imm=0)] if loop_forever else [encode_word32(flow=FLOW_HALT)]
    pre_cs = [] if preselected else [encode_word32(flow=FLOW_WAIT, imm=(WM_PIN_0 << 7) | (cs_lane & 0x3))]

    fused_samp = encode_word32(rx=rx_op, flow=FLOW_WAIT, imm=(wm_edge << 7) | (clk_lane & 0x3))

    # Candidate 1: Baseline unfused level-polled (`wait_high sck; shift_in mosi; wait_low sck;`)
    w_level = (
        pre_cs
        + [
            encode_word32(flow=FLOW_RPT, imm=(2 << 7) | (n_bits & 0x7F)),
            encode_word32(flow=FLOW_WAIT, imm=(wm_active << 7) | (clk_lane & 0x3)),
            encode_word32(rx=rx_op),
            encode_word32(flow=FLOW_WAIT, imm=(wm_idle << 7) | (clk_lane & 0x3)),
        ]
        + tail_w
    )
    # Candidate 2: Compact latched-edge FLOW_RPT (3 words when preselected!)
    w_rpt = (
        pre_cs
        + [
            encode_word32(flow=FLOW_RPT, imm=(0 << 7) | (n_bits & 0x7F)),
            fused_samp,
        ]
        + tail_w
    )
    # Candidate 3: Unrolled latched-edge (zero RPT overhead, works identically for all d >= 1)
    w_unr = pre_cs + [fused_samp] * n_bits + tail_w

    test_bytes = (0xA5, 0x5A, 0x81, 0x3C, 0xFF, 0x00, 0x01, 0x80)
    H_int = max(1, int(math.floor(half_period_clks)))

    cands = [
        ("level_polled_baseline", w_level, 2 * d_max),
        ("latched_edge_rpt", w_rpt, d_max + 1),
        ("latched_edge_unrolled", w_unr, d_max + 1),
    ]

    summary_rows: List[Dict[str, Any]] = []
    best_cand: Optional[Dict[str, Any]] = None

    for kind, wlist, theo_h_min in cands:
        # Find exact empirical minimum half_period_clks where all phases & bytes pass
        ok_at_target, n_pass = _simulate_spi_clean_room(
            wlist, wheel_t, tid, shift, n_bits, spi_mode, H_int, test_bytes,
            lsb_first=lsb_first, data_lane=data_lane, clk_lane=clk_lane,
            cs_lane=cs_lane, preselected=preselected,
        )
        # Probe exact empirical minimum H in range [d_max, 2*d_max + 2]
        emp_min_h = 2 * d_max + 2
        for h_try in range(max(2, d_max), 2 * d_max + 3):
            ok_h, _ = _simulate_spi_clean_room(
                wlist, wheel_t, tid, shift, n_bits, spi_mode, h_try, (0xA5, 0x5A, 0x81, 0x3C),
                lsb_first=lsb_first, data_lane=data_lane, clk_lane=clk_lane,
                cs_lane=cs_lane, preselected=preselected,
            )
            if ok_h:
                emp_min_h = h_try
                break

        row = {
            "structure_kind": kind,
            "word_count": len(wlist),
            "passes_target_half_period": ok_at_target,
            "empirical_min_half_period_clks": emp_min_h,
            "theoretical_min_half_period_clks": theo_h_min,
            "verified_runs": n_pass,
            "words32": wlist,
        }
        summary_rows.append({k: v for k, v in row.items() if k != "words32"})
        # Prefer passing target, lowest min_half_period, fewest words
        rank = (1 if ok_at_target else 0, -emp_min_h, -len(wlist))
        if best_cand is None or rank > best_cand["_rank"]:
            row["_rank"] = rank
            best_cand = row

    assert best_cand is not None
    z3_proof: Optional[Z3SpiProof] = None
    if verify_z3 and z3 is not None:
        z3_proof = verify_spi_rx_bound_z3(d_max=d_max, half_period_clks=half_period_clks)

    baseline_min = next(
        (r["empirical_min_half_period_clks"] for r in summary_rows if r["structure_kind"] == "level_polled_baseline"),
        2 * d_max,
    )
    dt_ms = (time.perf_counter() - t_start) * 1000.0
    return AdversarialSpiRxResult(
        words32=best_cand["words32"],
        div=0,
        shift=shift,
        wheel=wheel_t,
        tid=tid,
        spi_mode=spi_mode,
        preselected=preselected,
        half_period_clks=half_period_clks,
        min_half_period_clks=best_cand["empirical_min_half_period_clks"],
        baseline_min_half_period_clks=baseline_min,
        structure_kind=best_cand["structure_kind"],
        all_phases_pass=best_cand["passes_target_half_period"],
        verified_bytes=len(test_bytes),
        z3_proof=z3_proof,
        candidates_summary=summary_rows,
        search_time_ms=dt_ms,
    )


# =============================================================================
# Section 4: Canonical Normalized 4-Thread Wheel Catalog (L = 4..8)
# =============================================================================
@dataclass(frozen=True)
class NormalizedWheelPattern:
    """One canonical normalized TDM wheel pattern (modulo rotation & thread relabeling)."""

    wheel: Tuple[int, ...]
    length: int
    num_threads: int
    is_primitive: bool
    counts: Tuple[int, ...]           # slot count per thread role 0..k-1
    d_max_vec: Tuple[int, ...]        # max inter-slot gap per thread role 0..k-1
    d_min_vec: Tuple[int, ...]        # min inter-slot gap per thread role 0..k-1
    gaps_per_role: Tuple[Tuple[int, ...], ...]
    d_max_sorted: Tuple[int, ...]
    d_min_sorted: Tuple[int, ...]


def _is_primitive_wheel(w: Tuple[int, ...]) -> bool:
    L = len(w)
    for p in range(1, L):
        if L % p == 0 and w[:p] * (L // p) == w:
            return False
    return True


def _canonicalize_wheel(w: Tuple[int, ...], num_threads: int) -> Tuple[int, ...]:
    """Canonical representative under cyclic rotation AND S_k thread relabeling."""
    L = len(w)
    best: Optional[Tuple[int, ...]] = None
    for rot in range(L):
        r = w[rot:] + w[:rot]
        mp = [-1] * num_threads
        nxt = 0
        out = [0] * L
        for i, x in enumerate(r):
            m = mp[x]
            if m == -1:
                m = nxt
                mp[x] = m
                nxt += 1
            out[i] = m
        t = tuple(out)
        if best is None or t < best:
            best = t
    assert best is not None
    return best


def _generate_rgs(length: int, num_threads: int) -> List[Tuple[int, ...]]:
    """Generate all restricted growth strings of length `length` using ALL `0..num_threads-1`."""
    res: List[Tuple[int, ...]] = []
    buf = [0] * length

    def rec(pos: int, nxt: int) -> None:
        rem = length - pos
        if rem < num_threads - nxt:
            return
        if pos == length:
            res.append(tuple(buf))
            return
        for v in range(nxt):
            buf[pos] = v
            rec(pos + 1, nxt)
        if nxt < num_threads:
            buf[pos] = nxt
            rec(pos + 1, nxt + 1)

    buf[0] = 0
    rec(1, 1)
    return res


class NormalizedWheelCatalog:
    """Fast indexed catalog of canonical normalized TDM wheel patterns.

    Provides O(ms) lookup by required `(req_d_max, req_d_min)` constraints across
    all canonical patterns and their S_k thread permutations.
    """

    def __init__(
        self,
        num_threads: int,
        max_len: int,
        patterns: Tuple[NormalizedWheelPattern, ...],
        gen_time_ms: float,
    ) -> None:
        self.num_threads = num_threads
        self.max_len = max_len
        self.patterns = patterns
        self.primitive_patterns = tuple(p for p in patterns if p.is_primitive)
        self.gen_time_ms = gen_time_ms

        # Index by length
        by_len: Dict[int, List[NormalizedWheelPattern]] = {}
        for p in patterns:
            by_len.setdefault(p.length, []).append(p)
        self.by_length: Dict[int, Tuple[NormalizedWheelPattern, ...]] = {
            k: tuple(v) for k, v in sorted(by_len.items())
        }

        # Build fast lookup index by labeled `(d_max_vec, d_min_vec)` -> best canonical wheel
        # (shortest L, fewest non-uniform gaps)
        idx_map: Dict[Tuple[Tuple[int, ...], Tuple[int, ...]], Tuple[int, ...]] = {}
        perms = list(itertools.permutations(range(num_threads)))
        for pat in self.primitive_patterns:
            seen_role_sigs = set()
            for perm in perms:
                # perm[tid] = role assigned to logical thread `tid`
                dm = tuple(pat.d_max_vec[perm[t]] for t in range(num_threads))
                dn = tuple(pat.d_min_vec[perm[t]] for t in range(num_threads))
                key = (dm, dn)
                if key in seen_role_sigs:
                    continue
                seen_role_sigs.add(key)
                if key not in idx_map or len(pat.wheel) < len(idx_map[key]):
                    # Remap role -> logical tid (inverse permutation)
                    inv = [0] * num_threads
                    for tid_i, role_i in enumerate(perm):
                        inv[role_i] = tid_i
                    idx_map[key] = tuple(inv[r] for r in pat.wheel)
        self.labeled_dmax_dmin_index: Dict[
            Tuple[Tuple[int, ...], Tuple[int, ...]], Tuple[int, ...]
        ] = idx_map
        # Flat pre-indexed table for sub-millisecond query() without re-permuting wheels
        self._indexed_entries: Tuple[
            Tuple[Tuple[int, ...], Tuple[int, ...], Tuple[int, ...], int, int, int], ...
        ] = tuple(
            (
                dm,
                dn,
                wh,
                len(wh),
                sum(dm[t] - dn[t] for t in range(num_threads)),
                sum(1 for t in range(num_threads) if dn[t] >= 3),
            )
            for (dm, dn), wh in idx_map.items()
        )

    def __len__(self) -> int:
        return len(self.patterns)

    def __iter__(self):
        return iter(self.patterns)

    def __getitem__(self, idx: int) -> NormalizedWheelPattern:
        return self.patterns[idx]

    def summary(self) -> Dict[str, Any]:
        return {
            "num_threads": self.num_threads,
            "max_len": self.max_len,
            "canonical_patterns": len(self.patterns),
            "primitive_patterns": len(self.primitive_patterns),
            "labeled_dmax_dmin_entries": len(self.labeled_dmax_dmin_index),
            "counts_by_length": {str(k): len(v) for k, v in self.by_length.items()},
            "gen_time_ms": round(self.gen_time_ms, 3),
        }

    def query(
        self,
        req_d_max: Sequence[int],
        req_d_min: Optional[Sequence[int]] = None,
        *,
        limit: int = 32,
        prefer_d_min_ge3: bool = True,
        lane_weights: Optional[Sequence[float]] = None,
    ) -> List[Tuple[Tuple[int, ...], Tuple[int, ...], Tuple[int, ...]]]:
        """O(ms) indexed lookup over all labeled `(d_max_vec, d_min_vec)` entries
        satisfying `d_max[t] <= req_d_max[t]` and `d_min[t] >= req_d_min[t]` for all `t`.
        """
        k = self.num_threads
        if len(req_d_max) != k:
            raise ValueError(f"Expected {k} entries in req_d_max, got {len(req_d_max)}")
        r_max = tuple(int(x) for x in req_d_max)
        r_min = tuple(int(x) for x in req_d_min) if req_d_min is not None else (1,) * k
        weights = tuple(float(w) for w in lane_weights) if lane_weights is not None else None
        active_idx = tuple(t for t in range(k) if weights is not None and weights[t] > 0.0)

        matches: List[Tuple[Tuple[float, ...], Tuple[int, ...], Tuple[int, ...], Tuple[int, ...]]] = []

        for dm, dn, wh, wlen, jitter_pen, d3_cnt in self._indexed_entries:
            ok = True
            for t in range(k):
                if dm[t] > r_max[t] or dn[t] < r_min[t]:
                    ok = False
                    break
            if not ok:
                continue

            d3_bonus = d3_cnt if prefer_d_min_ge3 else 0
            if weights is not None:
                weighted_gain = sum(weights[t] * (r_max[t] - dm[t]) for t in range(k))
                max_active_dm = max(dm[t] for t in active_idx) if active_idx else max(dm)
                score = (
                    float(-max_active_dm),
                    float(d3_bonus),
                    float(-jitter_pen),
                    round(weighted_gain, 6),
                    float(-wlen),
                )
            else:
                min_slack = min(r_max[t] - dm[t] for t in range(k))
                sum_slack = sum(r_max[t] - dm[t] for t in range(k))
                score = (
                    float(min_slack),
                    float(d3_bonus),
                    float(-jitter_pen),
                    float(sum_slack),
                    float(-wlen),
                )
            matches.append((score, wh, dm, dn))

        matches.sort(key=lambda x: x[0], reverse=True)
        return [(wh, dm, dn) for _, wh, dm, dn in matches[:limit]]


@functools.lru_cache(maxsize=16)
def enumerate_normalized_wheels(num_threads: int = 4, max_len: int = 8) -> NormalizedWheelCatalog:
    """Enumerate and cache all canonical normalized `num_threads`-thread TDM wheels
    of length `num_threads .. max_len`."""
    if not (1 <= num_threads <= 4):
        raise ValueError(f"num_threads must be in 1..4, got {num_threads}")
    if not (num_threads <= max_len <= 8):
        raise ValueError(f"max_len must be in {num_threads}..8, got {max_len}")

    t0 = time.perf_counter()
    patterns: List[NormalizedWheelPattern] = []
    for L in range(num_threads, max_len + 1):
        seen = set()
        for w in _generate_rgs(L, num_threads):
            seen.add(_canonicalize_wheel(w, num_threads))
        for cw in sorted(seen):
            gaps_all = tuple(wheel_gap_profile(cw, t) for t in range(num_threads))
            dm = tuple(max(g) for g in gaps_all)
            dn = tuple(min(g) for g in gaps_all)
            cnts = tuple(len(g) for g in gaps_all)
            patterns.append(
                NormalizedWheelPattern(
                    wheel=cw,
                    length=L,
                    num_threads=num_threads,
                    is_primitive=_is_primitive_wheel(cw),
                    counts=cnts,
                    d_max_vec=dm,
                    d_min_vec=dn,
                    gaps_per_role=gaps_all,
                    d_max_sorted=tuple(sorted(dm)),
                    d_min_sorted=tuple(sorted(dn)),
                )
            )
    dt_ms = (time.perf_counter() - t0) * 1000.0
    return NormalizedWheelCatalog(
        num_threads=num_threads,
        max_len=max_len,
        patterns=tuple(patterns),
        gen_time_ms=dt_ms,
    )


def enumerate_normalized_4thread_wheels(max_len: int = 8) -> NormalizedWheelCatalog:
    """Cached canonical set of normalized 4-thread TDM wheel patterns (`L = 4..max_len`).

    For `max_len=8`, returns all 287 canonical unlabeled 4-thread patterns (286
    primitive), indexing all 1,544 distinct labeled `(d_max_vec, d_min_vec)`
    signatures and covering 100% of the 6,620 rotation-distinct labeled wheels.
    """
    return enumerate_normalized_wheels(num_threads=4, max_len=max_len)


# =============================================================================
# Section 5: Joint 4-Thread Offload + Wheel + Structure + Dual-Rev RTC Gate
# =============================================================================
@dataclass
class LaneSpec:
    """Concurrent protocol thread specification for joint 4-thread synthesis."""

    family: str                           # "async", "nrz", "manch", "pwm", "ppm", "sync", "sync2", "reply", "spi_target"
    direction: str                        # "rx", "tx", "both"
    period_clks: float                    # Bit period in 60 MHz clocks
    shortest_ns: Optional[float] = None   # Shortest wire feature in ns
    rx_jitter_budget: float = 0.05        # Worst-case jitter fraction of bit period (e.g. 0.35 = 35% UI)
    n_bits: int = 8
    m_words: int = 1
    idle_level: int = 1
    lsb_first: bool = True
    pol: int = 0                          # Manchester polarity
    spi_mode: int = 0                     # SPI mode 0..3
    duty_ratio: float = 0.5               # PWM duty ratio
    needs_turnaround_reflex: bool = False
    uses_dma: bool = False
    dma_ch: Optional[int] = None
    uses_crc: bool = False
    name: str = ""

    def __post_init__(self) -> None:
        self.period_clks = _require_finite_positive(self.period_clks, "period_clks")
        self.rx_jitter_budget = _require_finite_range(
            self.rx_jitter_budget,
            "rx_jitter_budget",
            lo=0.0,
            hi=1.0,
            lo_inclusive=True,
            hi_inclusive=False,
        )
        self.duty_ratio = _require_finite_range(
            self.duty_ratio,
            "duty_ratio",
            lo=0.0,
            hi=1.0,
            lo_inclusive=False,
            hi_inclusive=False,
        )
        self.n_bits = _require_exact_int(self.n_bits, "n_bits", 1)
        self.m_words = _require_exact_int(self.m_words, "m_words", 1)
        self.idle_level = _require_exact_int(self.idle_level, "idle_level", 0, 1)
        self.pol = _require_exact_int(self.pol, "pol", 0, 1)
        self.spi_mode = _require_exact_int(self.spi_mode, "spi_mode", 0, 3)

        clk_ns = 1e9 / CLOCK_HZ_DEFAULT
        if self.shortest_ns is None:
            if self.family in ("manch", "sync", "sync2", "spi_target"):
                derived_ns = 0.5 * self.period_clks * clk_ns
            else:
                derived_ns = self.period_clks * clk_ns
            self.shortest_ns = _require_finite_positive(derived_ns, "shortest_ns")
        else:
            self.shortest_ns = _require_finite_positive(self.shortest_ns, "shortest_ns")

    @property
    def shortest_clks(self) -> float:
        return (self.shortest_ns or 0.0) * (CLOCK_HZ_DEFAULT / 1e9)

    @property
    def bitrate_hz(self) -> float:
        return CLOCK_HZ_DEFAULT / self.period_clks

    @classmethod
    def from_any(cls, obj: Any, idx: int = 0) -> "LaneSpec":
        if isinstance(obj, cls):
            return obj
        if isinstance(obj, dict):
            if "period_clks" in obj:
                raw_period = _require_finite_positive(obj["period_clks"], "period_clks")
            elif "T_ns" in obj:
                raw_period = _require_finite_positive(obj["T_ns"], "T_ns") * CLOCK_HZ_DEFAULT / 1e9
            elif "shortest_ns" in obj:
                raw_period = _require_finite_positive(obj["shortest_ns"], "shortest_ns") * CLOCK_HZ_DEFAULT / 1e9
            else:
                raise ValueError("LaneSpec dict must supply 'period_clks', 'T_ns', or 'shortest_ns'")
            raw_shortest = (
                _require_finite_positive(obj["shortest_ns"], "shortest_ns")
                if obj.get("shortest_ns") is not None
                else None
            )
            return cls(
                family=str(obj.get("family", obj.get("fam", "async"))),
                direction=str(obj.get("direction", obj.get("dir", "rx"))),
                period_clks=raw_period,
                shortest_ns=raw_shortest,
                rx_jitter_budget=obj.get("rx_jitter_budget", 0.05),
                n_bits=obj.get("n_bits", obj.get("W", 8)),
                m_words=obj.get("m_words", obj.get("m", 1)),
                idle_level=obj.get("idle_level", obj.get("idle", 1)),
                lsb_first=bool(obj.get("lsb_first", True)),
                pol=obj.get("pol", 0),
                spi_mode=obj.get("spi_mode", 0),
                duty_ratio=obj.get("duty_ratio", 0.5),
                needs_turnaround_reflex=bool(obj.get("needs_turnaround_reflex", False)),
                uses_dma=bool(obj.get("uses_dma", False)),
                dma_ch=obj.get("dma_ch"),
                uses_crc=bool(obj.get("uses_crc", False)),
                name=str(obj.get("name", obj.get("id", f"lane{idx}"))),
            )
        raise TypeError(f"Unsupported lane spec type: {type(obj).__name__}")


@dataclass
class DpllOffloadConfig:
    """Hardware 60 MHz fractional PI-DPLL configuration for an offloaded RX lane."""

    unit: int                  # 0 or 1
    tid: int
    lane_idx: int
    step: int                  # round(65536 * bitrate / 60e6)
    manchester: bool
    diff_en: bool
    start_mode: int            # 0=FREE, 1=ANY, 2=FALL, 3=CARRIER
    kp_shift: int
    ki_en: bool
    ki_shift: int
    win_cfg: int               # 0=+/-25%, 1=+/-37.5%, 2=+/-18.75%, 3=+/-12.5%
    eof_thresh: int
    words32: List[int]
    shift: int

    def to_dict(self) -> Dict[str, Any]:
        return {
            "unit": self.unit,
            "tid": self.tid,
            "lane_idx": self.lane_idx,
            "step": self.step,
            "manchester": self.manchester,
            "diff_en": self.diff_en,
            "start_mode": self.start_mode,
            "kp_shift": self.kp_shift,
            "ki_en": self.ki_en,
            "ki_shift": self.ki_shift,
            "win_cfg": self.win_cfg,
            "eof_thresh": self.eof_thresh,
            "word_count": len(self.words32),
            "shift": self.shift,
        }


@dataclass
class RtcGateResult:
    """Dual-hardware (`v0.3` / `v0.4`) whole-chip Real-Time Calculus admission gate result."""

    hw_rev: str
    admitted: bool
    max_b_max: int
    be_rx_drain_loop_clks: int
    tx_dma_arb_policy: str
    violations: Tuple[str, ...]
    report_dict: Dict[str, Any]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "hw_rev": self.hw_rev,
            "admitted": self.admitted,
            "max_b_max": self.max_b_max,
            "be_rx_drain_loop_clks": self.be_rx_drain_loop_clks,
            "tx_dma_arb_policy": self.tx_dma_arb_policy,
            "violations": list(self.violations),
        }


@dataclass
class JointBundleResult:
    """Complete jointly synthesized 4-thread hardware-offload + wheel + VLIW bundle."""

    feasible: bool
    hw_rev: str
    wheel: Tuple[int, ...]
    d_max_vec: Tuple[int, ...]
    d_min_vec: Tuple[int, ...]
    dpll_assignments: Dict[int, DpllOffloadConfig]
    clc_tcam_reflex_lanes: Tuple[int, ...]
    thread_programs: Dict[int, Dict[str, Any]]
    rtc_gate: RtcGateResult
    score: float
    min_rx_displacement_clks: Optional[float]
    max_tx_abs_err_clks: Optional[float]
    total_words32: int
    evaluated_wheel_candidates: int
    search_time_ms: float
    reason: Optional[str] = None

    def to_dict(self) -> Dict[str, Any]:
        return {
            "feasible": self.feasible,
            "hw_rev": self.hw_rev,
            "wheel": list(self.wheel),
            "d_max_vec": list(self.d_max_vec),
            "d_min_vec": list(self.d_min_vec),
            "dpll_assignments": {str(k): v.to_dict() for k, v in self.dpll_assignments.items()},
            "clc_tcam_reflex_lanes": list(self.clc_tcam_reflex_lanes),
            "thread_programs": {
                str(tid): {
                    k: v for k, v in prog.items() if k != "result_obj"
                }
                for tid, prog in self.thread_programs.items()
            },
            "rtc_gate": self.rtc_gate.to_dict(),
            "score": round(self.score, 4),
            "min_rx_displacement_clks": (
                round(self.min_rx_displacement_clks, 4)
                if self.min_rx_displacement_clks is not None
                else None
            ),
            "max_tx_abs_err_clks": (
                round(self.max_tx_abs_err_clks, 4)
                if self.max_tx_abs_err_clks is not None
                else None
            ),
            "total_words32": self.total_words32,
            "evaluated_wheel_candidates": self.evaluated_wheel_candidates,
            "search_time_ms": round(self.search_time_ms, 3),
            "reason": self.reason,
        }


def _is_dpll_eligible(spec: LaneSpec) -> bool:
    """Check whether a lane can be cleanly offloaded to a 60 MHz hardware PI-DPLL."""
    if spec.bitrate_hz > 29_500_000.0 or spec.bitrate_hz < 1_000.0:
        return False
    step = int(round(65536.0 * spec.bitrate_hz / CLOCK_HZ_DEFAULT))
    if not (1 <= step <= 32768):
        return False
    if spec.family == "nrz" and spec.direction == "rx":
        return True
    if spec.family == "reply" and spec.direction == "both":
        return True
    if spec.family == "async" and spec.direction == "rx":
        return True
    if spec.family == "manch" and spec.direction == "rx" and (spec.idle_level != spec.pol):
        return True
    return False


def _build_dpll_offload_config(spec: LaneSpec, unit: int, tid: int, lane_idx: int) -> DpllOffloadConfig:
    """Build exact 60 MHz hardware PI-DPLL configuration and compact VLIW drain program."""
    step = max(1, min(32768, int(round(65536.0 * spec.bitrate_hz / CLOCK_HZ_DEFAULT))))
    is_manch = spec.family == "manch"
    start_mode = 2 if (spec.idle_level == 1 and not is_manch) else 1  # FALL or ANY
    # Under heavy per-edge jitter (>= 20% UI), use narrow +/-12.5% lock window & gentle Kp
    if spec.rx_jitter_budget >= 0.20:
        win_cfg = 3  # +/- 12.5% UI
        kp_shift = 2
        ki_en = True
        ki_shift = 1
    else:
        win_cfg = 0  # +/- 25% UI
        kp_shift = 1
        ki_en = True
        ki_shift = 0

    shift = pack_shift_csr(
        tx_bits=spec.n_bits + (2 if spec.family == "reply" else 0),
        rx_bits=spec.n_bits,
        lsb_first=spec.lsb_first,
        autopull=(spec.direction != "rx"),
        autopush=True,
    )

    # Compact VLIW program draining DPLL `unit` (lane 0 wired to LANE_DPLL{unit}_BIT):
    # Wait/discard start bit (for async/nrz/reply), then repeat n_bits { wait_dpll + rx_samp_l0 }
    wait_dpll_w = encode_word32(flow=FLOW_WAIT_DPLL, imm=unit & 1)
    samp_dpll_w = encode_word32(rx=RX_SAMP_L0, flow=FLOW_WAIT_DPLL, imm=unit & 1)
    words: List[int] = []
    if is_manch:
        words.append(encode_word32(flow=FLOW_RPT, imm=(0 << 7) | ((spec.n_bits * spec.m_words) & 0x7F)))
        words.append(samp_dpll_w)
    else:
        # Discard start bit, then sample n_bits data bits
        words.append(wait_dpll_w)
        words.append(encode_word32(flow=FLOW_RPT, imm=(0 << 7) | ((spec.n_bits * spec.m_words) & 0x7F)))
        words.append(samp_dpll_w)
    words.append(encode_word32(flow=FLOW_HALT))

    return DpllOffloadConfig(
        unit=unit,
        tid=tid,
        lane_idx=lane_idx,
        step=step,
        manchester=is_manch,
        diff_en=False,
        start_mode=start_mode,
        kp_shift=kp_shift,
        ki_en=ki_en,
        ki_shift=ki_shift,
        win_cfg=win_cfg,
        eof_thresh=15,
        words32=words,
        shift=shift,
    )


def _lane_slot_requirements(spec: LaneSpec, offloaded_dpll: bool) -> Tuple[int, int]:
    """Compute `(req_d_max, req_d_min)` slot constraints for one lane."""
    P = spec.period_clks
    S = spec.shortest_clks

    if offloaded_dpll:
        # 4-entry hardware sample queue drains 1 bit per slot (fused RX_SAMP | FLOW_WAIT_DPLL).
        # For bursts > 4 bits, sustained drain requires mean_d <= P (safe upper bound d_max <= floor(P)).
        # Only short bursts (<= 4 bits) can absorb d_max > P via the 4-entry queue.
        total_bits = spec.n_bits * spec.m_words
        if total_bits <= 4:
            d_max = max(1, min(8, int(math.floor(2.0 * P))))
        else:
            # Allow slight burst absorption up to (total_bits / (total_bits - 3)) * P, capped at 8
            eff_max = P * (total_bits / max(1.0, total_bits - 3.0))
            d_max = max(1, min(8, int(math.floor(min(eff_max, P * 1.05)))))
        return d_max, 1

    if spec.family in ("sync", "sync2", "spi_target") and spec.direction == "rx":
        # Latched-edge SPI/sync RX needs d_max <= floor(H) - 1 (for H=5 -> d_max <= 4)
        half_p = 0.5 * P
        if spec.family == "sync2":
            # 2 samples per clock edge: needs 2 instructions per period
            d_max = max(1, min(8, int(math.floor(half_p)) - 1))
        else:
            d_max = max(1, min(8, int(math.floor(half_p)) - 1))
        return d_max, 1

    if spec.direction == "rx" or spec.direction == "both":
        if spec.family in ("async", "nrz", "reply"):
            # Need eye margin >= rx_jitter_budget * P: (P - d_max) / 2 >= jitter * P
            # => d_max <= P * (1 - 2 * jitter)
            eff_budget = min(0.45, max(0.0, spec.rx_jitter_budget))
            max_poll = P * (1.0 - 2.0 * eff_budget)
            # Also must be able to execute at least 1 instruction per bit
            d_max = max(1, min(8, int(math.floor(min(P, max_poll)))))
            return d_max, 1
        if spec.family == "manch":
            # Half-bit sampling: need d_max <= half-bit period
            d_max = max(1, min(8, int(math.floor(0.5 * P))))
            return d_max, 1
        if spec.family in ("pwm", "ppm"):
            # Pulse-width / edge discrimination requires sampling well within shortest pulse
            d_max = max(1, min(8, int(math.floor(0.65 * S))))
            return d_max, 1

    # TX lanes: shortest transition interval must be >= d_max
    if spec.family in ("sync", "sync2"):
        d_max = max(1, min(8, int(math.floor(0.5 * P))))
        return d_max, 1
    if spec.family == "manch":
        d_max = max(1, min(8, int(math.floor(0.5 * P))))
        return d_max, 1
    d_max = max(1, min(8, int(math.floor(S))))
    return d_max, 1


def _run_dual_rev_rtc_gate(
    lane_specs: Sequence[LaneSpec],
    wheel: Tuple[int, ...],
    hw_rev: str,
    *,
    host_profile: Optional[Any] = None,
    be_profile: Optional[Any] = None,
    extra_dma_flows: Optional[Sequence[Any]] = None,
) -> RtcGateResult:
    """Run whole-chip Real-Time Calculus (RTC) admission gate supporting BOTH
    `hw_rev="v0.3"` and `hw_rev="v0.4"` identically across both repo revisions."""
    if hw_rev not in VALID_HW_REVS:
        raise ValueError(f"Invalid hw_rev {hw_rev!r}; expected one of {VALID_HW_REVS}")

    from . import rtc_admission as rtc  # local import to keep Section 1 clean-room

    flows: List[Any] = []
    crc_claims: List[Any] = []
    crc_next = 0
    dma_next = 0

    for tid, sp in enumerate(lane_specs):
        word_period = max(8.0, float(sp.period_clks * sp.n_bits))
        gaps_t = wheel_gap_profile(wheel, tid)
        d_min_t = min(gaps_t) if gaps_t else 4
        d_max_t = max(gaps_t) if gaps_t else 4
        if sp.uses_dma and dma_next < 2:
            ch = sp.dma_ch if sp.dma_ch is not None else dma_next
            dma_next += 1
            fdir = "rx" if sp.direction == "rx" else "tx"
            flows.append(
                rtc.ThreadFlowSpec(
                    tid=tid,
                    name=sp.name or f"t{tid}_{sp.family}",
                    direction=fdir,
                    word_bits=sp.n_bits,
                    word_period_clks=word_period,
                    burst_words=max(1, min(3, sp.m_words)),
                    wheel_d_min=d_min_t,
                    wheel_d_max=d_max_t,
                    service_agent=f"dma{ch & 1}",
                    sram_sel=0,
                    prefill_words=2 if fdir == "tx" else 0,
                )
            )
        if sp.uses_crc and crc_next < 2:
            crc_claims.append(
                rtc.CrcClaim(
                    unit=crc_next,
                    tid=tid,
                    direction="rx" if sp.direction == "rx" else "tx",
                    owner_name=sp.name or f"t{tid}",
                )
            )
            crc_next += 1

    if extra_dma_flows:
        flows.extend(extra_dma_flows)

    any_dma_sram3 = any(
        getattr(f, "service_agent", "") in ("dma0", "dma1") and getattr(f, "sram_sel", 0) == 0
        for f in flows
    )
    # Exact v0.3 vs v0.4 Byte-Engine rx_drain_loop timing & TX DMA arbitration policy:
    # - v0.3: BE rx_drain_loop = 35 clks/word; static CH0 > CH1 TX FIFO push priority
    # - v0.4: BE rx_drain_loop = 26 clks/word with 0 DMA on SRAM #3, throttled to 35 clks/word
    #         whenever any DMA flow targets SRAM #3; fair RR CH0/CH1 TX FIFO push arbiter!
    if hw_rev == "v0.4":
        be_loop_clks = 35 if any_dma_sram3 else 26
        tx_arb_policy = "fair_rr_v04"
    else:
        be_loop_clks = 35
        tx_arb_policy = "static_ch0_over_ch1_v03"

    eff_host = host_profile if host_profile is not None else rtc.HostSpiTrafficProfile(active=False)
    if be_profile is not None:
        eff_be = be_profile
        # Enforce v0.4 DMA-aware BE prefetch throttle when DMA targets SRAM #3
        if hw_rev == "v0.4" and any_dma_sram3 and eff_be.active and eff_be.loop_clks < 35:
            eff_be = rtc.ByteEngineProfile.rx_drain_loop(
                tid=eff_be.serviced_tid or 0,
                loop_clks=35,
            )
    else:
        eff_be = rtc.ByteEngineProfile(active=False)

    # Construct Sram3WorkloadProfile compatibly on both v0.3 and v0.4-exp repos
    prof_sig = inspect.signature(rtc.Sram3WorkloadProfile)
    prof_kwargs: Dict[str, Any] = {
        "name": f"adv_superopt_bundle_{hw_rev}",
        "clock_hz": CLOCK_HZ_DEFAULT,
        "horizon_clks": 512,
        "host": eff_host,
        "byte_engine": eff_be,
        "flows": tuple(flows),
        "crc_claims": tuple(crc_claims),
        "dma_arb_mode": "rtl_rr",
    }
    if "hw_rev" in prof_sig.parameters:
        prof_kwargs["hw_rev"] = hw_rev

    profile = rtc.Sram3WorkloadProfile(**prof_kwargs)
    eval_sig = inspect.signature(rtc.evaluate_rtc_admission)
    if "hw_rev" in eval_sig.parameters:
        rep = rtc.evaluate_rtc_admission(profile, hw_rev=hw_rev)
    else:
        rep = rtc.evaluate_rtc_admission(profile)

    return RtcGateResult(
        hw_rev=hw_rev,
        admitted=bool(rep.admitted),
        max_b_max=int(rep.max_b_max),
        be_rx_drain_loop_clks=be_loop_clks,
        tx_dma_arb_policy=tx_arb_policy,
        violations=tuple(rep.violations),
        report_dict=rep.to_dict(),
    )


def synthesize_joint_4thread_bundle(
    lane_specs: Sequence[Any],
    *,
    hw_rev: str = "v0.3",
    max_time_ms: float = 500.0,
    verify_z3: bool = True,
    allow_dpll: bool = True,
    allow_clc_tcam: bool = True,
    max_wheel_len: int = 8,
    forced_wheel: Optional[Sequence[int]] = None,
    host_profile: Optional[Any] = None,
    be_profile: Optional[Any] = None,
    extra_dma_flows: Optional[Sequence[Any]] = None,
) -> JointBundleResult:
    """Jointly synthesize hardware offload + optimal `L=4..8` normalized wheel +
    per-thread adversarial VLIW microprograms + dual-rev RTC admission gate.

    Parameters
    ----------
    lane_specs : Sequence[LaneSpec | dict]
        1 to 4 concurrent protocol thread requirements.
    hw_rev : str
        Target silicon revision (`"v0.3"` or `"v0.4"`).
    max_time_ms : float
        Search time budget in milliseconds.
    verify_z3 : bool
        Run Z3 SMT refutation on the winning per-thread structures.
    """
    t0 = time.perf_counter()
    if hw_rev not in VALID_HW_REVS:
        raise ValueError(f"Invalid hw_rev {hw_rev!r}; expected one of {VALID_HW_REVS}")
    specs = [LaneSpec.from_any(s, idx=i) for i, s in enumerate(lane_specs)]
    k = len(specs)
    if not (1 <= k <= NUM_THREADS):
        raise ValueError(f"lane_specs must contain 1..4 lanes, got {k}")

    catalog = enumerate_normalized_wheels(num_threads=k, max_len=max(k, min(8, max_wheel_len)))

    # Step 1: Enumerate legal 2x DPLL offload subsets (sorted by priority: tightest/highest-jitter RX)
    eligible = [i for i, sp in enumerate(specs) if allow_dpll and _is_dpll_eligible(sp)]
    # Priority key: highest jitter pressure / smallest period first
    eligible.sort(key=lambda i: (specs[i].period_clks * (1.0 - 2.0 * specs[i].rx_jitter_budget), specs[i].period_clks))

    offload_sets: List[Tuple[int, ...]] = []
    if allow_dpll and len(eligible) >= 2:
        for pair in itertools.combinations(eligible, 2):
            offload_sets.append(pair)
    if allow_dpll and len(eligible) >= 1:
        for single in eligible:
            offload_sets.append((single,))
    offload_sets.append(())

    # Pin-CLC / TCAM reflex allocation for tight turnaround lanes
    clc_tcam_lanes: Tuple[int, ...] = ()
    if allow_clc_tcam:
        reflex = [
            i for i, sp in enumerate(specs)
            if sp.needs_turnaround_reflex or (sp.family == "reply" and sp.shortest_clks <= 4.0)
        ]
        clc_tcam_lanes = tuple(reflex[:NUM_CLCS])

    # Step 2: Score `(offload_set, wheel)` pairs across the full normalized catalog!
    best_plan: Optional[Dict[str, Any]] = None
    evaluated_candidates = 0

    for off_set in offload_sets:
        if (time.perf_counter() - t0) * 1000.0 > max_time_ms * 0.75 and best_plan is not None:
            break
        off_lookup = set(off_set)
        req_d_max = []
        req_d_min = []
        for i, sp in enumerate(specs):
            dm_r, dn_r = _lane_slot_requirements(sp, offloaded_dpll=(i in off_lookup))
            req_d_max.append(dm_r)
            req_d_min.append(dn_r)

        lane_weights = [
            0.0 if i in off_lookup else (1.0 / max(1.0, sp.shortest_clks))
            for i, sp in enumerate(specs)
        ]

        if forced_wheel is not None:
            fw = tuple(int(x) for x in forced_wheel)
            if all(len(wheel_positions(fw, t)) > 0 for t in range(k)):
                dm_f = tuple(max(wheel_gap_profile(fw, t)) for t in range(k))
                dn_f = tuple(min(wheel_gap_profile(fw, t)) for t in range(k))
                wheel_cands = [(fw, dm_f, dn_f)]
            else:
                wheel_cands = []
        else:
            wheel_cands = catalog.query(
                req_d_max, req_d_min, limit=16, prefer_d_min_ge3=True, lane_weights=lane_weights
            )
            # If strict req_d_max had no match (e.g. extreme 20ns feature), relax slightly to find best-effort wheel
            if not wheel_cands:
                relaxed_d_max = [min(8, r + 1) for r in req_d_max]
                wheel_cands = catalog.query(
                    relaxed_d_max, req_d_min, limit=8, prefer_d_min_ge3=False, lane_weights=lane_weights
                )

        for wh, dm_v, dn_v in wheel_cands:
            evaluated_candidates += 1
            # Compute analytic joint margin score across all k lanes
            feasible_all = True
            worst_margin_ratio = float("inf")
            worst_barrel_margin_ratio = float("inf")
            sum_margin_ratio = 0.0
            sum_barrel_margin_ratio = 0.0
            n_barrel = 0
            for i, sp in enumerate(specs):
                if i in off_lookup:
                    # 60 MHz hardware DPLL: fractional phase tracking gives ~0.45 UI eye margin
                    m_ratio = 0.45 - sp.rx_jitter_budget
                elif sp.family in ("sync", "sync2", "spi_target") and sp.direction == "rx":
                    half_p = 0.5 * sp.period_clks
                    margin_clks = math.floor(half_p) - (dm_v[i] + 1)
                    if margin_clks < 0:
                        feasible_all = False
                    m_ratio = margin_clks / max(1.0, half_p)
                    n_barrel += 1
                    sum_barrel_margin_ratio += m_ratio
                    if m_ratio < worst_barrel_margin_ratio:
                        worst_barrel_margin_ratio = m_ratio
                elif sp.direction in ("rx", "both") and sp.family in ("async", "nrz", "reply"):
                    # Best achievable eye margin is ~0.5 * (P - d_max)
                    est_disp = 0.5 * (sp.period_clks - dm_v[i])
                    margin_clks = est_disp - sp.rx_jitter_budget * sp.period_clks
                    if margin_clks < 0.0:
                        feasible_all = False
                    m_ratio = margin_clks / sp.period_clks
                    n_barrel += 1
                    sum_barrel_margin_ratio += m_ratio
                    if m_ratio < worst_barrel_margin_ratio:
                        worst_barrel_margin_ratio = m_ratio
                else:
                    # TX / manch / pwm / ppm slot resolution ratio
                    margin_clks = sp.shortest_clks - dm_v[i]
                    if margin_clks < 0.0:
                        feasible_all = False
                    m_ratio = margin_clks / max(1.0, sp.shortest_clks)
                    n_barrel += 1
                    sum_barrel_margin_ratio += m_ratio
                    if m_ratio < worst_barrel_margin_ratio:
                        worst_barrel_margin_ratio = m_ratio

                if m_ratio < worst_margin_ratio:
                    worst_margin_ratio = m_ratio
                sum_margin_ratio += m_ratio

            if n_barrel == 0:
                worst_barrel_margin_ratio = worst_margin_ratio
                avg_barrel_margin_ratio = sum_margin_ratio / k
            else:
                avg_barrel_margin_ratio = sum_barrel_margin_ratio / n_barrel

            # Prefer feasible plans, higher barrel worst-case & average margin, d_min>=3, low wheel jitter
            d3_cnt = sum(1 for x in dn_v if x >= 3)
            plan_score = (
                (1000.0 if feasible_all else 0.0)
                + 120.0 * worst_margin_ratio
                + 80.0 * worst_barrel_margin_ratio
                + 30.0 * avg_barrel_margin_ratio
                + 10.0 * (sum_margin_ratio / k)
                + 0.4 * d3_cnt
                - 0.05 * len(wh)
                - 0.3 * sum(dm_v[i] - dn_v[i] for i in range(k))
            )
            if best_plan is None or plan_score > best_plan["score"]:
                best_plan = {
                    "score": plan_score,
                    "feasible_analytic": feasible_all,
                    "wheel": wh,
                    "d_max_vec": dm_v,
                    "d_min_vec": dn_v,
                    "off_set": off_set,
                }

    if best_plan is None:
        # Fallback uniform wheel
        wh = tuple(range(k))
        dm_v = (k,) * k
        dn_v = (k,) * k
        best_plan = {
            "score": -999.0,
            "feasible_analytic": False,
            "wheel": wh,
            "d_max_vec": dm_v,
            "d_min_vec": dn_v,
            "off_set": (),
        }

    win_wheel: Tuple[int, ...] = best_plan["wheel"]
    win_dm: Tuple[int, ...] = best_plan["d_max_vec"]
    win_dn: Tuple[int, ...] = best_plan["d_min_vec"]
    win_off: Tuple[int, ...] = best_plan["off_set"]

    # Step 3: Synthesize concrete per-thread VLIW microprograms & DPLL configs
    dpll_assignments: Dict[int, DpllOffloadConfig] = {}
    for u_idx, lane_i in enumerate(win_off):
        dpll_assignments[lane_i] = _build_dpll_offload_config(specs[lane_i], unit=u_idx, tid=lane_i, lane_idx=lane_i)

    thread_programs: Dict[int, Dict[str, Any]] = {}
    min_rx_disp: Optional[float] = None
    max_tx_err: Optional[float] = None
    total_words = 0
    all_threads_ok = True
    fail_reasons: List[str] = []

    for tid, sp in enumerate(specs):
        if tid in dpll_assignments:
            dc = dpll_assignments[tid]
            total_words += len(dc.words32)
            # Hardware 60 MHz DPLL effective post-start displacement is ~0.45*P
            dpll_disp = 0.45 * sp.period_clks
            if min_rx_disp is None or dpll_disp < min_rx_disp:
                min_rx_disp = dpll_disp
            thread_programs[tid] = {
                "tid": tid,
                "name": sp.name or f"t{tid}_{sp.family}_{sp.direction}",
                "mode": "hw_dpll_offload",
                "dpll_unit": dc.unit,
                "words32": list(dc.words32),
                "word_count": len(dc.words32),
                "div": 0,
                "shift": dc.shift,
                "guaranteed_displacement_clks": round(dpll_disp, 4),
            }
            continue

        try:
            if sp.family in ("async", "nrz", "reply") and sp.direction in ("rx", "both"):
                rx_res = synthesize_adversarial_rx(
                    period_clks=sp.period_clks,
                    wheel=win_wheel,
                    tid=tid,
                    n_bits=sp.n_bits,
                    idle_level=sp.idle_level,
                    lsb_first=sp.lsb_first,
                    verify_z3=verify_z3,
                    include_stop_wait=(sp.family in ("async", "reply")),
                    loop_forever=False,
                )
                total_words += len(rx_res.words32)
                if min_rx_disp is None or rx_res.guaranteed_displacement_clks < min_rx_disp:
                    min_rx_disp = rx_res.guaranteed_displacement_clks
                if rx_res.guaranteed_displacement_clks < 0.0:
                    all_threads_ok = False
                    fail_reasons.append(f"t{tid} RX negative eye margin ({rx_res.guaranteed_displacement_clks:.2f} clks)")
                thread_programs[tid] = {
                    "tid": tid,
                    "name": sp.name or f"t{tid}_{sp.family}_{sp.direction}",
                    "mode": rx_res.structure_kind,
                    "words32": list(rx_res.words32),
                    "word_count": len(rx_res.words32),
                    "div": rx_res.div,
                    "shift": rx_res.shift,
                    "guaranteed_displacement_clks": round(rx_res.guaranteed_displacement_clks, 4),
                    "z3_verified": rx_res.z3_proof.verified if rx_res.z3_proof else None,
                    "result_obj": rx_res,
                }
            elif sp.family in ("sync", "sync2", "spi_target") and sp.direction == "rx":
                spi_res = synthesize_spi_target_rx(
                    half_period_clks=0.5 * sp.period_clks,
                    wheel=win_wheel,
                    tid=tid,
                    n_bits=sp.n_bits,
                    spi_mode=sp.spi_mode,
                    preselected=True,
                    lsb_first=sp.lsb_first,
                    verify_z3=verify_z3,
                )
                total_words += len(spi_res.words32)
                if not spi_res.all_phases_pass:
                    all_threads_ok = False
                    fail_reasons.append(f"t{tid} SPI RX failed at H={0.5*sp.period_clks:.2f} clks (min={spi_res.min_half_period_clks})")
                thread_programs[tid] = {
                    "tid": tid,
                    "name": sp.name or f"t{tid}_{sp.family}_rx",
                    "mode": spi_res.structure_kind,
                    "words32": list(spi_res.words32),
                    "word_count": len(spi_res.words32),
                    "div": spi_res.div,
                    "shift": spi_res.shift,
                    "min_half_period_clks": spi_res.min_half_period_clks,
                    "all_phases_pass": spi_res.all_phases_pass,
                    "z3_verified": spi_res.z3_proof.verified if spi_res.z3_proof else None,
                    "result_obj": spi_res,
                }
            elif sp.direction == "tx" and sp.family in ("async", "nrz", "manch", "pwm"):
                tx_res = synthesize_adversarial_tx(
                    period_clks=sp.period_clks,
                    wheel=win_wheel,
                    tid=tid,
                    n_bits=sp.n_bits,
                    family=sp.family,
                    idle_level=sp.idle_level,
                    lsb_first=sp.lsb_first,
                    duty_ratio=sp.duty_ratio,
                    verify_z3=verify_z3,
                )
                total_words += len(tx_res.words32)
                if max_tx_err is None or tx_res.max_abs_edge_err_clks > max_tx_err:
                    max_tx_err = tx_res.max_abs_edge_err_clks
                thread_programs[tid] = {
                    "tid": tid,
                    "name": sp.name or f"t{tid}_{sp.family}_tx",
                    "mode": tx_res.structure_kind,
                    "words32": list(tx_res.words32),
                    "word_count": len(tx_res.words32),
                    "div": tx_res.div,
                    "shift": tx_res.shift,
                    "max_abs_edge_err_clks": round(tx_res.max_abs_edge_err_clks, 4),
                    "z3_verified": tx_res.z3_proof.verified if tx_res.z3_proof else None,
                    "result_obj": tx_res,
                }
            else:
                # Generic slot-checked lane (ppm / sync tx / manch rx non-DPLL)
                ok_slot = win_dm[tid] <= max(1, int(math.floor(sp.shortest_clks)))
                if not ok_slot:
                    all_threads_ok = False
                    fail_reasons.append(f"t{tid} {sp.family}_{sp.direction} needs d_max<={sp.shortest_clks:.2f}, got {win_dm[tid]}")
                thread_programs[tid] = {
                    "tid": tid,
                    "name": sp.name or f"t{tid}_{sp.family}_{sp.direction}",
                    "mode": "wheel_scheduled_generic",
                    "words32": [],
                    "word_count": 0,
                    "div": 0,
                    "shift": pack_shift_csr(tx_bits=sp.n_bits, rx_bits=sp.n_bits, lsb_first=sp.lsb_first),
                    "slot_feasible": ok_slot,
                }
        except (CandidateInfeasibleError, ValueError) as exc:
            all_threads_ok = False
            fail_reasons.append(f"t{tid}: {exc}")
            thread_programs[tid] = {
                "tid": tid,
                "name": sp.name or f"t{tid}_{sp.family}_{sp.direction}",
                "mode": "infeasible",
                "failure_reason": "infeasible",
                "words32": [],
                "word_count": 0,
                "error": str(exc),
            }
        except (SolverTimeoutError, TimeoutError) as exc:
            all_threads_ok = False
            fail_reasons.append(f"t{tid} timeout: {exc}")
            thread_programs[tid] = {
                "tid": tid,
                "name": sp.name or f"t{tid}_{sp.family}_{sp.direction}",
                "mode": "timeout",
                "failure_reason": "timeout",
                "words32": [],
                "word_count": 0,
                "error": str(exc),
            }
        except SolverUnavailableError as exc:
            all_threads_ok = False
            fail_reasons.append(f"t{tid} solver_unavailable: {exc}")
            thread_programs[tid] = {
                "tid": tid,
                "name": sp.name or f"t{tid}_{sp.family}_{sp.direction}",
                "mode": "solver_unavailable",
                "failure_reason": "solver_unavailable",
                "words32": [],
                "word_count": 0,
                "error": str(exc),
            }

    # Step 4: Whole-chip Dual-Hardware RTC Admission Gate (`v0.3` / `v0.4`)
    rtc_gate = _run_dual_rev_rtc_gate(
        specs,
        win_wheel,
        hw_rev=hw_rev,
        host_profile=host_profile,
        be_profile=be_profile,
        extra_dma_flows=extra_dma_flows,
    )
    if not rtc_gate.admitted:
        all_threads_ok = False
        fail_reasons.extend(rtc_gate.violations)

    dt_ms = (time.perf_counter() - t0) * 1000.0
    return JointBundleResult(
        feasible=all_threads_ok and best_plan["feasible_analytic"],
        hw_rev=hw_rev,
        wheel=win_wheel,
        d_max_vec=win_dm,
        d_min_vec=win_dn,
        dpll_assignments=dpll_assignments,
        clc_tcam_reflex_lanes=clc_tcam_lanes,
        thread_programs=thread_programs,
        rtc_gate=rtc_gate,
        score=best_plan["score"],
        min_rx_displacement_clks=min_rx_disp,
        max_tx_abs_err_clks=max_tx_err,
        total_words32=total_words,
        evaluated_wheel_candidates=evaluated_candidates,
        search_time_ms=dt_ms,
        reason="; ".join(fail_reasons) if fail_reasons else None,
    )


__all__ = [
    "CLOCK_HZ_DEFAULT",
    "VALID_HW_REVS",
    "CandidateInfeasibleError",
    "SolverTimeoutError",
    "SolverUnavailableError",
    "DecodedVliwWord",
    "CleanRoomSimTrace",
    "CleanRoomBarrelSim",
    "Z3EyeProof",
    "Z3TxProof",
    "Z3SpiProof",
    "AdversarialRxResult",
    "AdversarialTxResult",
    "AdversarialSpiRxResult",
    "NormalizedWheelPattern",
    "NormalizedWheelCatalog",
    "LaneSpec",
    "DpllOffloadConfig",
    "RtcGateResult",
    "JointBundleResult",
    "encode_word32",
    "decode_word32",
    "disassemble_words32",
    "pack_shift_csr",
    "words32_to_u16",
    "wheel_positions",
    "wheel_gap_profile",
    "extract_rx_sample_schedule",
    "extract_tx_edge_schedule",
    "verify_rx_eye_bound_z3",
    "verify_tx_edge_bound_z3",
    "verify_spi_rx_bound_z3",
    "synthesize_adversarial_rx",
    "synthesize_adversarial_tx",
    "synthesize_spi_target_rx",
    "enumerate_normalized_wheels",
    "enumerate_normalized_4thread_wheels",
    "synthesize_joint_4thread_bundle",
]
