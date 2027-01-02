"""
BRAAVOS v0.3 Real-Time Calculus (RTC) End-to-End Whole-Chip Resource Admission Engine.

Implements discrete-time Real-Time Calculus (ETH Zurich Modular Performance Analysis /
Thiele & Le Boudec Network Calculus formulation) over 60 MHz system clock horizons
`t = 0 .. T_H`, parameterized directly from verified BRAAVOS v0.3 RTL semantics:

  1. Exact `src/braavos_fifo.v` 4x16 FWFT FIFO Full-Push Rejection Semantics:
       `do_push = push && (cnt != 3'd4)`
       `do_pop  = pop  && (cnt != 3'd0)`
     When `cnt == 4` (`full == 1`), a simultaneous `push && pop` REJECTS the pushed word
     (`do_push == 0`), silently dropping it while decrementing `cnt` from 4 to 3.
     Consequently, the exact hardware-safe backlog threshold for non-synchronized streams
     is `B_max <= 3` (strictly `< 4`), NOT the naive `<= 4` assumed for bypass FIFOs.

  2. Exact 4-Master Shared SRAM #3 Arbitration Hierarchy
     (`v02/rtl/braavos_v02_top.v` & `v02/rtl/ext2_thread_xbar_dma.v`):
       Priority 0 (Highest): Host SPI (`u_host`, `h_req`) -> `beta_Host(t) = t`
       Priority 1          : Byte-Engine (`u_be`, `be_gnt = be_req & ~h_req`)
                             -> `beta_BE(t) = sup_{0 <= s <= t} (s - alpha_Host(s))`
       Priority 2          : DMA CH0 (`u_dma0`, `dma_gnt_sram3 = ~be_sram_men`,
                             strict priority on TX push bus & RR-first on SRAM port)
                             -> `beta_DMA0(t)` residual after Host + BE
       Priority 3          : DMA CH1 (`u_dma1`, residual after Host + BE + DMA0)
                             -> `beta_DMA1(t) = sup_{0 <= s <= t} (beta_DMA(s) - alpha_DMA0(s))`

  3. Exact Hardware Cycle Costs (from RTL):
       - DMA RX -> SRAM: 1 cycle/word sustained (`sram_we=1` & `rx_fifo_pop=1` same cycle),
         1-cycle synchronous FIFO push-to-visible latency (`L_rx = 1`).
       - DMA SRAM -> TX: 1 cycle/word sustained, 1-cycle SRAM read pipeline fill (`L_tx = 1`).
       - Byte-Engine (`src/braavos_byte_engine.v` + 2-cycle unified bus read):
           * ALU / Branch / NOP : 5 clks total, 1 SRAM #3 fetch cycle
           * ST (SRAM #3 store) : 6 clks total, 2 SRAM #3 cycles (fetch + store, offsets [0, 2])
           * OUT (CSR write)    : 6 clks total, 1 SRAM #3 fetch cycle
           * LD (SRAM #3 load)  : 8 clks total, 2 SRAM #3 cycles (fetch + load, offsets [0, 2])
           * IN (CSR read)      : 8 clks total, 1 SRAM #3 fetch cycle
           * WAITEV (ready)     : 6 clks total, 1 SRAM #3 fetch cycle
       - Host SPI (`src/braavos_host_spi.v`, SCK <= clk/4):
           * 1 bus word transaction per `32 * spi_half_clks` clocks (`64` clks @ `half=2`).

  4. CRC0 / CRC1 2-Unit Resource Mutex Check (`src/braavos_crc.v`):
       Each of the 2 hardware CRC units binds to a single `(tid, dir)` tap (`cfg[8:7]`,
       `cfg[9]`). Concurrent protocols cannot claim >2 units or share one unit across
       distinct active `(tid, dir)` flows.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple


# =============================================================================
# Verified BRAAVOS v0.3 Silicon Constants (Extracted Directly from RTL)
# =============================================================================
DEFAULT_CLOCK_HZ: float = 60_000_000.0

# Real RP2350 board Host SPI operating envelope (docs/PHYSICAL_TIMING_AND_PMODS.md)
DEFAULT_HOST_SPI_HZ: float = 5_000_000.0
MAX_BOARD_HOST_SPI_HZ: float = 7_500_000.0
DEFAULT_HOST_SPI_HALF_CLKS: int = 6  # 5 MHz SCK at 60 MHz sys_clk


class RtcViolationCode(str, Enum):
    """Typed machine-readable RTC admission violation codes (H3)."""

    NO_CONFIGURED_FIFO_SERVICER = "NO_CONFIGURED_FIFO_SERVICER"
    UNSTABLE_FLOW_RATE = "UNSTABLE_FLOW_RATE"
    FIFO_BACKLOG_EXCEEDED = "FIFO_BACKLOG_EXCEEDED"
    HARD_DEADLINE_TX_MISS = "HARD_DEADLINE_TX_MISS"
    DMA_DESCRIPTOR_SHORT = "DMA_DESCRIPTOR_SHORT"
    DMA_OUT_OF_BOUNDS = "DMA_OUT_OF_BOUNDS"
    PAIR_MODE_RX_DMA_ILLEGAL = "PAIR_MODE_RX_DMA_ILLEGAL"
    HORIZON_TRUNCATED = "HORIZON_TRUNCATED"
    IMEM_STEAL_STARVATION = "IMEM_STEAL_STARVATION"
    CRC_MUTEX_CONFLICT = "CRC_MUTEX_CONFLICT"
    FIFO_OWNERSHIP_CONFLICT = "FIFO_OWNERSHIP_CONFLICT"


# src/braavos_fifo.v: 4-word FWFT FIFO with `do_push = push && (cnt != 3'd4)`
FIFO_DEPTH: int = 4
FIFO_SAFE_BACKLOG: int = 3          # Exact safe limit (full && pop drops push at cnt==4!)
FIFO_NAIVE_BACKLOG: int = 4         # Unsound idealized bypass-FIFO limit
FIFO_PUSH_VISIBILITY_CLKS: int = 1  # Synchronous push at posedge k -> !empty at k+1

# v02/rtl/ext2_thread_xbar_dma.v
DMA_RX_CYCLES_PER_WORD: int = 1     # Single-cycle pop + SRAM write when granted
DMA_RX_STARTUP_CLKS: int = 1        # Synchronous FIFO push-to-visible latency
DMA_TX_CYCLES_PER_WORD: int = 1     # Pipelined 1-word/cycle SRAM read -> TX FIFO push
DMA_TX_STARTUP_CLKS: int = 1        # 1-cycle SRAM read latency to first tx_fifo_push

# src/braavos_byte_engine.v + v02/rtl/braavos_v02_top.v (2-cycle read pipeline)
BE_ALU_CLKS: int = 5
BE_ALU_SRAM_CYC: int = 1
BE_ST_CLKS: int = 6
BE_ST_SRAM_CYC: int = 2
BE_ST_SRAM_OFFSETS: Tuple[int, ...] = (0, 2)
BE_OUT_CLKS: int = 6
BE_OUT_SRAM_CYC: int = 1
BE_LD_CLKS: int = 8
BE_LD_SRAM_CYC: int = 2
BE_LD_SRAM_OFFSETS: Tuple[int, ...] = (0, 2)
BE_IN_CLKS: int = 8
BE_IN_SRAM_CYC: int = 1
BE_WAITEV_CLKS: int = 6
BE_WAITEV_SRAM_CYC: int = 1
BE_RX_DRAIN_LOOP_CLKS_V03: int = 35  # 6-insn RX drain loop (v0.3, or v0.4 throttled by DMA on SRAM #3)
BE_RX_DRAIN_LOOP_CLKS_V04: int = 26  # 6-insn RX drain loop with v0.4 fetch-ahead (0 DMA on SRAM #3)

# src/braavos_crc.v & chip-wide resource counts
NUM_CRC_UNITS: int = 2
NUM_DMA_CHANNELS: int = 2
NUM_THREADS: int = 4


# =============================================================================
# Core Discrete-Time Real-Time Calculus (RTC) Curve Primitives
# =============================================================================
@dataclass(frozen=True)
class DiscreteCurve:
    """Discrete-time non-decreasing curve f[t] defined over clock steps t = 0..horizon."""

    values: Tuple[int, ...]
    asymptotic_rate: float = 0.0
    label: str = ""

    def __post_init__(self) -> None:
        if not self.values:
            raise ValueError("DiscreteCurve requires at least one sample (t=0)")
        if self.values[0] != 0:
            raise ValueError(f"DiscreteCurve must satisfy f(0) == 0, got {self.values[0]}")

    @property
    def horizon(self) -> int:
        return len(self.values) - 1

    def __getitem__(self, t: int) -> int:
        if t < 0:
            return 0
        if t >= len(self.values):
            return self.values[-1]
        return self.values[t]

    def __len__(self) -> int:
        return len(self.values)


def _validate_positive_int(value: Any, name: str) -> int:
    """Validate that `value` is a strictly positive int (rejecting bool and non-int)."""
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ValueError(f"{name} must be a positive int (> 0), got {value!r}")
    return value


def _validate_nonneg_int(value: Any, name: str) -> int:
    """Validate that `value` is a non-negative int (rejecting bool and non-int)."""
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(f"{name} must be a non-negative int (>= 0), got {value!r}")
    return value


def _validate_positive_finite_float(value: Any, name: str) -> float:
    """Validate that `value` is a strictly positive finite real number (rejecting bool/NaN/Inf)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a positive finite number (> 0), got {value!r}")
    fval = float(value)
    if not math.isfinite(fval) or fval <= 0.0:
        raise ValueError(f"{name} must be a positive finite number (> 0), got {value!r}")
    return fval


def _validate_nonneg_finite_float(value: Any, name: str) -> float:
    """Validate that `value` is a non-negative finite real number (rejecting bool/NaN/Inf)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a non-negative finite number (>= 0), got {value!r}")
    fval = float(value)
    if not math.isfinite(fval) or fval < 0.0:
        raise ValueError(f"{name} must be a non-negative finite number (>= 0), got {value!r}")
    return fval


def zero_curve(horizon: int, label: str = "0") -> DiscreteCurve:
    """Identically zero curve f(t) = 0 for all t = 0..horizon."""
    horizon = _validate_nonneg_int(horizon, "horizon")
    return DiscreteCurve(tuple([0] * (horizon + 1)), asymptotic_rate=0.0, label=label)


def linear_curve(horizon: int, rate: int = 1, label: str = "t") -> DiscreteCurve:
    """Exact discrete linear curve f(t) = rate * t for t = 0..horizon."""
    horizon = _validate_nonneg_int(horizon, "horizon")
    rate = _validate_nonneg_int(rate, "rate")
    return DiscreteCurve(
        tuple(rate * t for t in range(horizon + 1)),
        asymptotic_rate=float(rate),
        label=label,
    )


def pjd_arrival_curve(
    horizon: int,
    period_clks: float,
    *,
    jitter_clks: float = 0.0,
    burst_words: int = 1,
    min_spacing_clks: float = 1.0,
    max_words: Optional[int] = None,
    label: str = "alpha_pjd",
) -> DiscreteCurve:
    """Exact discrete-time Periodic-with-Jitter-and-Burst (PJD) upper arrival curve.

    For any clock window of length `t >= 1` cycles (with `alpha^u(0) = 0`):
      `alpha^u(t) = min(ceil(t / min_spacing_clks), (burst_words - 1) + ceil((t + jitter_clks) / period_clks))`
    optionally capped at `max_words` for finite transfers.
    """
    horizon = _validate_nonneg_int(horizon, "horizon")
    period_clks = _validate_positive_finite_float(period_clks, "period_clks")
    min_spacing_clks = _validate_positive_finite_float(min_spacing_clks, "min_spacing_clks")
    burst_words = _validate_positive_int(burst_words, "burst_words")
    jitter_clks = _validate_nonneg_finite_float(jitter_clks, "jitter_clks")
    if max_words is not None:
        max_words = _validate_nonneg_int(max_words, "max_words")

    eps = 1e-9
    vals = [0] * (horizon + 1)
    for t in range(1, horizon + 1):
        peak_cap = int(math.ceil(t / min_spacing_clks - eps))
        pjd_val = (burst_words - 1) + int(math.ceil((t + jitter_clks) / period_clks - eps))
        v = min(peak_cap, pjd_val)
        if max_words is not None and v > max_words:
            v = max_words
        if v < vals[t - 1]:
            v = vals[t - 1]
        vals[t] = v

    asymp = 0.0 if max_words is not None else (1.0 / period_clks)
    return DiscreteCurve(tuple(vals), asymptotic_rate=asymp, label=label)


def periodic_pattern_arrival_curve(
    horizon: int,
    period: int,
    active_offsets: Sequence[int],
    *,
    max_events: Optional[int] = None,
    label: str = "alpha_pattern",
) -> DiscreteCurve:
    """Exact tightest subadditive upper arrival curve of a repeating hardware cycle pattern.

    Given a repeating cycle pattern of length `period` with active accesses at cycle
    offsets `active_offsets` (mod `period`), returns:
      `alpha^u(t) = max_{0 <= phi < period} #{k in [0, t) : (phi + k) mod period in active_offsets}`
    This captures exact cycle-level SRAM #3 access patterns such as Byte-Engine `ST`
    (`[0, 2]` mod 6), `LD` (`[0, 2]` mod 8), `ALU` (`[0]` mod 5), and Host SPI (`[0]` mod 64).
    """
    horizon = _validate_nonneg_int(horizon, "horizon")
    period = _validate_positive_int(period, "period")
    if max_events is not None:
        max_events = _validate_nonneg_int(max_events, "max_events")
    norm_offsets = sorted({o % period for o in active_offsets})
    if not norm_offsets:
        return zero_curve(horizon, label=label)

    # Prefix sum of two periods to answer any window of length r < period in O(1)
    m = len(norm_offsets)
    marks = [0] * (2 * period)
    for o in norm_offsets:
        marks[o] = 1
        marks[o + period] = 1
    pref = [0] * (2 * period + 1)
    for i in range(2 * period):
        pref[i + 1] = pref[i] + marks[i]

    # Exact max over all starting phases for remainders r = 0..period-1
    rem_max = [0] * period
    for r in range(1, period):
        best = 0
        for phi in range(period):
            cnt = pref[phi + r] - pref[phi]
            if cnt > best:
                best = cnt
        rem_max[r] = best

    vals = [0] * (horizon + 1)
    for t in range(1, horizon + 1):
        full, rem = divmod(t, period)
        v = full * m + rem_max[rem]
        if max_events is not None and v > max_events:
            v = max_events
        vals[t] = v

    asymp = 0.0 if max_events is not None else (float(m) / float(period))
    return DiscreteCurve(tuple(vals), asymptotic_rate=asymp, label=label)


def burst_blocker_arrival_curve(
    horizon: int,
    burst_clks: int,
    *,
    repeat_period: Optional[int] = None,
    label: str = "alpha_burst",
) -> DiscreteCurve:
    """Upper arrival curve for a contiguous blocking burst of `burst_clks` cycles.

    If `repeat_period` is None, models a single worst-case burst (`min(t, burst_clks)`).
    If `repeat_period` is given, models `burst_clks` contiguous cycles every `repeat_period`.
    """
    horizon = _validate_nonneg_int(horizon, "horizon")
    burst_clks = _validate_nonneg_int(burst_clks, "burst_clks")
    if repeat_period is not None:
        repeat_period = _validate_positive_int(repeat_period, "repeat_period")
    if burst_clks == 0:
        return zero_curve(horizon, label=label)
    if repeat_period is None:
        vals = tuple(min(t, burst_clks) for t in range(horizon + 1))
        return DiscreteCurve(vals, asymptotic_rate=0.0, label=label)
    if repeat_period < burst_clks:
        raise ValueError(f"repeat_period ({repeat_period}) must be >= burst_clks ({burst_clks})")
    return periodic_pattern_arrival_curve(
        horizon,
        repeat_period,
        list(range(burst_clks)),
        label=label,
    )


def add_curves(*curves: DiscreteCurve, label: str = "sum") -> DiscreteCurve:
    """Pointwise superposition of discrete curves over a common horizon."""
    if not curves:
        raise ValueError("add_curves requires at least one curve")
    horizon = curves[0].horizon
    for c in curves[1:]:
        if c.horizon != horizon:
            raise ValueError(f"Curve horizon mismatch: {c.horizon} != {horizon}")
    vals = [0] * (horizon + 1)
    for c in curves:
        cv = c.values
        for t in range(horizon + 1):
            vals[t] += cv[t]
    asymp = sum(c.asymptotic_rate for c in curves)
    return DiscreteCurve(tuple(vals), asymptotic_rate=asymp, label=label)


def min_curves(*curves: DiscreteCurve, label: str = "min") -> DiscreteCurve:
    """Pointwise minimum of discrete curves over a common horizon."""
    if not curves:
        raise ValueError("min_curves requires at least one curve")
    horizon = curves[0].horizon
    for c in curves[1:]:
        if c.horizon != horizon:
            raise ValueError(f"Curve horizon mismatch: {c.horizon} != {horizon}")
    vals = [min(c.values[t] for c in curves) for t in range(horizon + 1)]
    asymp = min(c.asymptotic_rate for c in curves)
    return DiscreteCurve(tuple(vals), asymptotic_rate=asymp, label=label)


def leftover_service_curve(
    beta: DiscreteCurve,
    alpha_hi: DiscreteCurve,
    *,
    label: str = "beta_residual",
) -> DiscreteCurve:
    """Exact Real-Time Calculus strict-priority left-over (residual) service curve.

    Computes the Thiele / Le Boudec left-over service curve:
      `beta_rem(t) = sup_{0 <= s <= t} (beta(s) - alpha_hi(s))`
    Since `beta(0) - alpha_hi(0) = 0`, the result is non-negative and non-decreasing.
    """
    if beta.horizon != alpha_hi.horizon:
        raise ValueError(f"Horizon mismatch: beta={beta.horizon} vs alpha_hi={alpha_hi.horizon}")
    horizon = beta.horizon
    bv = beta.values
    av = alpha_hi.values
    vals = [0] * (horizon + 1)
    run_max = 0
    for t in range(1, horizon + 1):
        diff = bv[t] - av[t]
        if diff > run_max:
            run_max = diff
        vals[t] = run_max
    asymp = max(0.0, beta.asymptotic_rate - alpha_hi.asymptotic_rate)
    return DiscreteCurve(tuple(vals), asymptotic_rate=asymp, label=label)


def rr_two_channel_service_curve(
    beta_pool: DiscreteCurve,
    alpha_peer: DiscreteCurve,
    *,
    is_ch0: bool,
    label: str = "beta_rr",
) -> DiscreteCurve:
    """Exact 1:1 Round-Robin service curve for DMA CH0/CH1 sharing `beta_pool` SRAM cycles.

    In `ext2_thread_xbar_dma.v`, `rr_prio` resets to 0 (CH0 wins first tie) and toggles on
    every simultaneous `ch0_sram_req && ch1_sram_req && sram_gnt`. Therefore, a continuously
    backlogged channel is guaranteed at least:
      - `max(leftover(beta_pool, alpha_peer), ceil(beta_pool / 2))` for CH0 (wins first tie),
      - `max(leftover(beta_pool, alpha_peer), floor(beta_pool / 2))` for CH1.
    """
    strict_rem = leftover_service_curve(beta_pool, alpha_peer, label=label)
    horizon = beta_pool.horizon
    bv = beta_pool.values
    sv = strict_rem.values
    vals = [0] * (horizon + 1)
    for t in range(1, horizon + 1):
        rr_share = (bv[t] + 1) // 2 if is_ch0 else (bv[t] // 2)
        vals[t] = max(sv[t], rr_share)
    asymp = max(strict_rem.asymptotic_rate, 0.5 * beta_pool.asymptotic_rate)
    return DiscreteCurve(tuple(vals), asymptotic_rate=asymp, label=label)


def scale_service_to_words(
    beta_cyc: DiscreteCurve,
    cycles_per_word: int,
    *,
    startup_clks: int = 0,
    first_service_clks: Optional[int] = None,
    label: str = "beta_words",
) -> DiscreteCurve:
    """Convert a bus-cycle service curve `beta_cyc(t)` into a word-level service curve.

    Parameters
    ----------
    beta_cyc : DiscreteCurve
        Lower service curve in bus clock cycles available to this master.
    cycles_per_word : int
        Exact bus-available clock cycles needed to service 1 word (`>= 1`).
    startup_clks : int
        Clock shift before the master can begin servicing a freshly arrived word
        (e.g., `1` cycle for synchronous FIFO push -> `!empty` visibility on DMA RX,
        or `K` cycles when DMA is held off by a crossbar trigger).
    first_service_clks : Optional[int]
        If specified (e.g., Byte-Engine woken from `WAITEV`, popping word #1 in `6`
        bus-available clocks and subsequent words every `cycles_per_word` clocks),
        computes `1 + floor((c - first_service_clks) / cycles_per_word)` once
        `c >= first_service_clks`; otherwise uses worst-case asynchronous phase
        `floor(c / cycles_per_word)`.
    """
    cycles_per_word = _validate_positive_int(cycles_per_word, "cycles_per_word")
    startup_clks = _validate_nonneg_int(startup_clks, "startup_clks")
    if first_service_clks is not None:
        first_service_clks = _validate_positive_int(first_service_clks, "first_service_clks")

    horizon = beta_cyc.horizon
    bv = beta_cyc.values
    vals = [0] * (horizon + 1)
    for t in range(1, horizon + 1):
        eff_t = t - startup_clks
        if eff_t <= 0:
            vals[t] = 0
            continue
        c = bv[eff_t]
        if first_service_clks is not None:
            if c < first_service_clks:
                vals[t] = 0
            else:
                vals[t] = 1 + (c - first_service_clks) // cycles_per_word
        else:
            vals[t] = c // cycles_per_word

    asymp = beta_cyc.asymptotic_rate / float(cycles_per_word)
    return DiscreteCurve(tuple(vals), asymptotic_rate=asymp, label=label)


def _import_analyze_wheel_under_code_steals():
    """Import `analyze_wheel_under_code_steals` cleanly under both package & script imports."""
    try:
        from .scheduler import analyze_wheel_under_code_steals
        return analyze_wheel_under_code_steals
    except ImportError:
        import os
        import sys
        repo_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        if repo_root not in sys.path:
            sys.path.insert(0, repo_root)
        from v02.compiler.scheduler import analyze_wheel_under_code_steals
        return analyze_wheel_under_code_steals


def thread_slot_service_curve(
    wheel: Sequence[int],
    tid: int,
    imem_steal_period: Optional[int],
    horizon: int,
    *,
    label: str = "",
) -> DiscreteCurve:
    """Exact discrete lower service curve `beta_slot^l(dt)` for thread `tid` fetch slots.

    Computes the guaranteed minimum number of surviving instruction fetch slots delivered
    to thread `tid` over ANY contiguous window of `dt` clocks (`0 <= dt <= horizon`),
    minimized over all starting clock offsets and all periodic code-SRAM steal phases
    `phase in 0..imem_steal_period-1`.

    If `tid` is starved in ANY phase, returns `zero_curve(horizon)` (asymptotic rate 0.0).
    """
    horizon = _validate_positive_int(horizon, "horizon")
    tid = _validate_nonneg_int(tid, "tid")
    wheel_t = tuple(_validate_nonneg_int(s, "wheel slot") for s in wheel)
    if not wheel_t:
        raise ValueError("wheel must be non-empty")
    L = len(wheel_t)
    lbl = label or (f"beta_slots_T{tid}_p{imem_steal_period}" if imem_steal_period is not None else f"beta_slots_T{tid}")

    if imem_steal_period is not None:
        p = _validate_positive_int(imem_steal_period, "imem_steal_period")
    else:
        p = None

    pos_in_wheel = [idx for idx, s in enumerate(wheel_t) if s == tid]
    if not pos_in_wheel:
        return zero_curve(horizon, label=lbl)

    if p is None:
        M = L
        g = 1
    else:
        M = math.lcm(L, p)
        g = math.gcd(L, p)

    # Exact periodic window minimization across all phase cosets r in 0..g-1
    if M <= 256:
        min_curve_vals: Optional[List[int]] = None
        min_slots_per_M = M + 1
        for r in range(g):
            ind = [
                1 if (wheel_t[t % L] == tid and (p is None or (t % p != r))) else 0
                for t in range(M)
            ]
            s_phase = sum(ind)
            if s_phase < min_slots_per_M:
                min_slots_per_M = s_phase
            if s_phase == 0:
                return zero_curve(horizon, label=lbl)
            # Prefix sums over 2*M to cover wrap-around windows of length 0..M
            pref = [0] * (2 * M + 1)
            acc = 0
            for t in range(2 * M):
                acc += ind[t % M]
                pref[t + 1] = acc
            min_rem = [0] * (M + 1)
            for dt in range(1, M + 1):
                best_dt = M + 1
                for t0 in range(M):
                    c = pref[t0 + dt] - pref[t0]
                    if c < best_dt:
                        best_dt = c
                        if best_dt == 0:
                            break
                min_rem[dt] = best_dt
            phase_vals = [0] * (horizon + 1)
            for dt in range(1, horizon + 1):
                q, rem = divmod(dt, M)
                phase_vals[dt] = q * s_phase + min_rem[rem]
            if min_curve_vals is None:
                min_curve_vals = phase_vals
            else:
                for dt in range(1, horizon + 1):
                    if phase_vals[dt] < min_curve_vals[dt]:
                        min_curve_vals[dt] = phase_vals[dt]
        assert min_curve_vals is not None
        return DiscreteCurve(
            tuple(min_curve_vals),
            asymptotic_rate=float(min_slots_per_M) / float(M),
            label=lbl,
        )

    # Large joint period M > 256: sound exact-rate / worst-gap lower envelope
    analyzer = _import_analyze_wheel_under_code_steals()
    analysis = analyzer(wheel_t, p, active_threads=(tid,))
    if analysis.starved or analysis.worst_surviving_gap is None:
        return zero_curve(horizon, label=lbl)
    w_gap = int(analysis.worst_surviving_gap)
    s_min = int(analysis.min_surviving_slots_per_period[tid])
    rate = float(s_min) / float(M)
    vals = [0] * (horizon + 1)
    for dt in range(1, horizon + 1):
        # Conservative latency-rate lower bound: 0 for dt < w_gap, then floor((dt - w_gap) * rate) + 1
        if dt < w_gap:
            vals[dt] = 0
        else:
            vals[dt] = max(dt // w_gap, int(math.floor((dt - w_gap) * rate + 1e-12)) + 1)
    # Enforce monotonicity
    for dt in range(1, horizon + 1):
        if vals[dt] < vals[dt - 1]:
            vals[dt] = vals[dt - 1]
    return DiscreteCurve(tuple(vals), asymptotic_rate=rate, label=lbl)


def backlog_bound(alpha: DiscreteCurve, beta: DiscreteCurve) -> Tuple[int, int]:
    """Exact RTC worst-case backlog bound: `B_max = sup_{0 <= t <= T_H} [alpha^u(t) - beta^l(t)]`.

    Returns `(B_max, t_star)` where `t_star` is the earliest clock horizon achieving `B_max`.
    """
    horizon = min(alpha.horizon, beta.horizon)
    av = alpha.values
    bv = beta.values
    b_max = 0
    t_star = 0
    for t in range(horizon + 1):
        diff = av[t] - bv[t]
        if diff > b_max:
            b_max = diff
            t_star = t
    return b_max, t_star


def delay_bound(alpha: DiscreteCurve, beta: DiscreteCurve) -> Tuple[Optional[int], int]:
    """Exact RTC worst-case end-to-end latency bound (horizontal deviation):

      `D_max = sup_{0 <= t <= T_H} inf { tau >= 0 : alpha^u(t) <= beta^l(t + tau) }`

    Returns `(D_max_clks, t_star)`. If `alpha^u(t)` exceeds `beta^l(T_H)` within the
    evaluated horizon (unbounded delay), returns `(None, t_star)`.
    """
    horizon = min(alpha.horizon, beta.horizon)
    av = alpha.values
    bv = beta.values
    d_max = 0
    t_star = 0
    u = 0  # Monotone two-pointer scan: O(horizon) total!
    for t in range(horizon + 1):
        req = av[t]
        if req <= 0:
            continue
        if u < t:
            u = t
        while u <= horizon and bv[u] < req:
            u += 1
        if u > horizon:
            return None, t
        tau = u - t
        if tau > d_max:
            d_max = tau
            t_star = t
    return d_max, t_star


# =============================================================================
# BRAAVOS v0.3 Workload & Hardware Contention Specification Dataclasses
# =============================================================================
@dataclass(frozen=True)
class HostSpiTrafficProfile:
    """Host SPI Master (Priority 0 on SRAM #3 and shared 16-bit bus).

    Models both worst-case contiguous SRAM #3 bus contention (arrival curve) and
    realistic per-word CSR FIFO transaction service overhead (command byte + 2-byte
    address + dummy/turnaround byte + CS framing + MCU/bus contention clocks).
    Defaults to the real RP2350 board rate (`spi_half_clks=6` => 5 MHz at 60 MHz).
    """

    active: bool = False
    spi_half_clks: int = DEFAULT_HOST_SPI_HALF_CLKS  # SCK = clk / (2 * half); half=6 => 5 MHz @ 60 MHz
    host_spi_hz: Optional[float] = None              # Optional explicit SCK rate in Hz
    burst_words: Optional[int] = None                # None = continuous streaming
    targets_sram3: bool = True                       # False = CSR/Code/LA only (stalls BE, not SRAM #3 DMA)
    explicit_burst_clks: int = 0                     # Optional contiguous bus-blocking burst
    explicit_period_clks: Optional[int] = None
    # Realistic SPI transaction framing overhead (BRAAVOS 0x02/0x03 wire protocol)
    cmd_bytes: int = 1
    addr_bytes: int = 2
    dummy_bytes: int = 1
    cs_framing_sck_cycles: int = 2
    words_per_txn: int = 1
    contention_overhead_clks: int = 4
    include_protocol_overhead: bool = True

    def __post_init__(self) -> None:
        _validate_positive_int(self.spi_half_clks, "spi_half_clks")
        if self.host_spi_hz is not None:
            _validate_positive_finite_float(self.host_spi_hz, "host_spi_hz")
        if self.burst_words is not None:
            _validate_nonneg_int(self.burst_words, "burst_words")
        _validate_nonneg_int(self.explicit_burst_clks, "explicit_burst_clks")
        if self.explicit_period_clks is not None:
            _validate_positive_int(self.explicit_period_clks, "explicit_period_clks")
            if self.explicit_burst_clks > 0 and self.explicit_period_clks < self.explicit_burst_clks:
                raise ValueError(
                    f"explicit_period_clks ({self.explicit_period_clks}) must be >= "
                    f"explicit_burst_clks ({self.explicit_burst_clks})"
                )
        _validate_nonneg_int(self.cmd_bytes, "cmd_bytes")
        _validate_nonneg_int(self.addr_bytes, "addr_bytes")
        _validate_nonneg_int(self.dummy_bytes, "dummy_bytes")
        _validate_nonneg_int(self.cs_framing_sck_cycles, "cs_framing_sck_cycles")
        _validate_positive_int(self.words_per_txn, "words_per_txn")
        _validate_nonneg_int(self.contention_overhead_clks, "contention_overhead_clks")

    @classmethod
    def from_spi_hz(
        cls,
        host_spi_hz: float = DEFAULT_HOST_SPI_HZ,
        *,
        clock_hz: float = DEFAULT_CLOCK_HZ,
        active: bool = True,
        **kwargs: Any,
    ) -> "HostSpiTrafficProfile":
        """Construct a HostSpiTrafficProfile from an explicit Host SPI clock rate in Hz."""
        clk = _validate_positive_finite_float(clock_hz, "clock_hz")
        spi_hz = _validate_positive_finite_float(host_spi_hz, "host_spi_hz")
        if spi_hz > clk / 2.0 + 1e-6:
            raise ValueError(
                f"host_spi_hz ({spi_hz:g} Hz) exceeds half system clock ({clk / 2.0:g} Hz)"
            )
        half = max(1, int(math.ceil(clk / (2.0 * spi_hz) - 1e-12)))
        return cls(active=active, spi_half_clks=half, host_spi_hz=spi_hz, **kwargs)

    def effective_spi_half_clks(self, clock_hz: float = DEFAULT_CLOCK_HZ) -> int:
        if self.host_spi_hz is not None:
            clk = _validate_positive_finite_float(clock_hz, "clock_hz")
            return max(1, int(math.ceil(clk / (2.0 * self.host_spi_hz) - 1e-12)))
        return self.spi_half_clks

    def effective_spi_hz(self, clock_hz: float = DEFAULT_CLOCK_HZ) -> float:
        eff_half = self.effective_spi_half_clks(clock_hz)
        return float(clock_hz) / float(2 * eff_half)

    def service_clks_per_word(self, clock_hz: float = DEFAULT_CLOCK_HZ) -> int:
        """Return system clocks required per serviced 16-bit FIFO word including SPI framing overhead."""
        eff_half = self.effective_spi_half_clks(clock_hz)
        if not self.include_protocol_overhead:
            return max(1, 32 * eff_half)
        header_sck = 8 * (self.cmd_bytes + self.addr_bytes + self.dummy_bytes) + self.cs_framing_sck_cycles
        total_sck_per_txn = header_sck + 16 * self.words_per_txn
        total_clks_per_txn = total_sck_per_txn * (2 * eff_half) + self.contention_overhead_clks
        return max(1, int(math.ceil(total_clks_per_txn / float(self.words_per_txn))))

    def effective_words_per_sec(self, clock_hz: float = DEFAULT_CLOCK_HZ) -> float:
        """Return sustained 16-bit FIFO words/second deliverable by Host SPI under this profile."""
        cpw = self.service_clks_per_word(clock_hz)
        return float(clock_hz) / float(cpw)

    def service_metadata(self, clock_hz: float = DEFAULT_CLOCK_HZ) -> Dict[str, Any]:
        """Serialize Host SPI service assumptions for `compiled.metadata['host_service']`."""
        eff_half = self.effective_spi_half_clks(clock_hz)
        eff_spi_hz = self.effective_spi_hz(clock_hz)
        cpw = self.service_clks_per_word(clock_hz)
        eff_wps = float(clock_hz) / float(cpw)
        return {
            "active": bool(self.active),
            "host_spi_hz": float(self.host_spi_hz if self.host_spi_hz is not None else eff_spi_hz),
            "effective_host_spi_hz": float(eff_spi_hz),
            "spi_half_clks": int(eff_half),
            "clks_per_word": int(cpw),
            "effective_words_per_sec": round(eff_wps, 3),
            "board_default_spi_hz": DEFAULT_HOST_SPI_HZ,
            "board_max_spi_hz": MAX_BOARD_HOST_SPI_HZ,
            "exceeds_board_cap": bool(eff_spi_hz > MAX_BOARD_HOST_SPI_HZ + 1e-6),
            "overhead_model": {
                "mode": "framed_csr" if self.include_protocol_overhead else "ideal_wire",
                "cmd_bytes": int(self.cmd_bytes),
                "addr_bytes": int(self.addr_bytes),
                "dummy_bytes": int(self.dummy_bytes),
                "cs_framing_sck_cycles": int(self.cs_framing_sck_cycles),
                "words_per_txn": int(self.words_per_txn),
                "contention_overhead_clks": int(self.contention_overhead_clks),
            },
        }

    def sram3_arrival_curve(self, horizon: int) -> DiscreteCurve:
        if not self.active or not self.targets_sram3:
            return zero_curve(horizon, label="alpha_host_sram3")
        return self._build_curve(horizon, label="alpha_host_sram3")

    def bus_arrival_curve(self, horizon: int) -> DiscreteCurve:
        if not self.active:
            return zero_curve(horizon, label="alpha_host_bus")
        return self._build_curve(horizon, label="alpha_host_bus")

    def _build_curve(self, horizon: int, label: str) -> DiscreteCurve:
        if self.explicit_burst_clks > 0:
            return burst_blocker_arrival_curve(
                horizon,
                self.explicit_burst_clks,
                repeat_period=self.explicit_period_clks,
                label=label,
            )
        word_period = max(1, 32 * self.spi_half_clks)
        return periodic_pattern_arrival_curve(
            horizon,
            word_period,
            (0,),
            max_events=self.burst_words,
            label=label,
        )


@dataclass(frozen=True)
class ByteEngineProfile:
    """Byte-Engine (Priority 1 on SRAM #3; code fetch + LD/ST share SRAM #3)."""

    active: bool = False
    mode: str = "idle"                      # "idle", "contender", "fifo_consumer", "fifo_producer"
    serviced_tid: Optional[int] = None
    serviced_dir: str = "rx"                # "rx" (BE drains RX FIFO) or "tx" (BE feeds TX FIFO)
    loop_clks: int = 35                     # Clocks per BE loop iteration / per serviced word
    sram3_offsets: Tuple[int, ...] = (0, 2) # Exact SRAM #3 access cycle offsets mod loop_clks
    first_service_clks: Optional[int] = None
    max_sram3_accesses: Optional[int] = None
    auto_loop_clks: bool = False

    def __post_init__(self) -> None:
        _validate_positive_int(self.loop_clks, "loop_clks")
        if self.first_service_clks is not None:
            _validate_positive_int(self.first_service_clks, "first_service_clks")
        if self.max_sram3_accesses is not None:
            _validate_nonneg_int(self.max_sram3_accesses, "max_sram3_accesses")

    @classmethod
    def st_contender(cls) -> "ByteEngineProfile":
        """Tight SRAM #3 `ST` burst loop: 2 SRAM #3 cycles every 6 clocks (33.33%)."""
        return cls(
            active=True,
            mode="contender",
            loop_clks=BE_ST_CLKS,
            sram3_offsets=BE_ST_SRAM_OFFSETS,
        )

    @classmethod
    def ld_contender(cls) -> "ByteEngineProfile":
        """Tight SRAM #3 `LD` burst loop: 2 SRAM #3 cycles every 8 clocks (25.00%)."""
        return cls(
            active=True,
            mode="contender",
            loop_clks=BE_LD_CLKS,
            sram3_offsets=BE_LD_SRAM_OFFSETS,
        )

    @classmethod
    def alu_contender(cls) -> "ByteEngineProfile":
        """Tight ALU/NOP instruction fetch loop: 1 SRAM #3 cycle every 5 clocks (20.00%)."""
        return cls(
            active=True,
            mode="contender",
            loop_clks=BE_ALU_CLKS,
            sram3_offsets=(0,),
        )

    @classmethod
    def rx_drain_loop(
        cls,
        tid: int,
        loop_clks: Optional[int] = None,
        sram3_offsets: Optional[Tuple[int, ...]] = None,
        first_service_clks: Optional[int] = None,
    ) -> "ByteEngineProfile":
        """Byte-Engine draining thread `tid`'s RX FIFO into SRAM #3.

        When `loop_clks is None`, defaults to 35 clks/word under `hw_rev="v0.3"` and
        automatically selects 26 clks/word (zero DMA on SRAM #3) or 35 clks/word
        (any DMA flow touching SRAM #3, due to DMA-aware prefetch throttle) under
        `hw_rev="v0.4"`. Even if an explicit `loop_clks < 35` is passed under
        `hw_rev="v0.4"`, `evaluate_rtc_admission` enforces `>= 35` whenever any DMA
        flow targets SRAM #3.
        """
        auto_mode = loop_clks is None
        eff_clks = BE_RX_DRAIN_LOOP_CLKS_V03 if auto_mode else loop_clks
        eff_clks = _validate_positive_int(eff_clks, "loop_clks")
        if sram3_offsets is None:
            # Default 6-insn loop (waitev+in+st+addi+addi+bne = 35 clks, 7 SRAM #3 cycles)
            if eff_clks >= 35:
                sram3_offsets = (0, 6, 14, 16, 20, 25, 30)
            else:
                step = max(2, eff_clks // max(1, eff_clks // 5))
                sram3_offsets = tuple(range(0, eff_clks, step))
        return cls(
            active=True,
            mode="fifo_consumer",
            serviced_tid=tid,
            serviced_dir="rx",
            loop_clks=eff_clks,
            sram3_offsets=sram3_offsets,
            first_service_clks=first_service_clks,
            auto_loop_clks=auto_mode,
        )

    def sram3_arrival_curve(self, horizon: int) -> DiscreteCurve:
        if not self.active or self.mode == "idle":
            return zero_curve(horizon, label="alpha_be_sram3")
        return periodic_pattern_arrival_curve(
            horizon,
            self.loop_clks,
            self.sram3_offsets,
            max_events=self.max_sram3_accesses,
            label="alpha_be_sram3",
        )


@dataclass(frozen=True)
class ThreadFlowSpec:
    """One active thread TX consumption or RX production word flow."""

    tid: int
    name: str
    direction: str                          # "rx" (thread -> FIFO -> drain) or "tx" (feed -> FIFO -> thread)
    word_bits: int = 8                      # Bits per FIFO word (1..16)
    bitrate_hz: Optional[float] = None      # Wire bit rate (f_bit); used if word_period_clks is None
    word_period_clks: Optional[float] = None  # Exact clocks per word (overrides bitrate_hz)
    burst_words: int = 1                    # Initial burst size B >= 1
    total_words: Optional[int] = None       # Finite transfer word count N (None = steady-state)
    wheel_d_min: int = 4                    # Minimum TDM wheel gap (clocks)
    wheel_d_max: int = 4                    # Maximum TDM wheel gap (clocks)
    service_agent: str = "dma0"             # "dma0", "dma1", "be", "host", "prefill_only", "none"
    sram_sel: int = 0                       # 0 = SRAM #3 (BE), 1 = SRAM #4 (LA)
    prefill_words: int = 0                  # Initial TX FIFO prefill Q_0 (0..4)
    startup_delay_clks: int = 0             # Extra hold-off before service begins (e.g., crossbar kick delay)
    min_word_spacing_clks: Optional[float] = None
    max_service_words: Optional[int] = None  # One-shot service cap (e.g. non-wrapping DMA descriptor length)
    hard_deadline_tx: bool = False          # True for non-blocking TX_PULL deadlines (no WAIT_TX stall tolerance)
    initial_tx_prefill: Optional[int] = None  # Optional explicit TX prefill override (0..4); defaults to prefill_words
    first_tx_demand_cycle: Optional[int] = None  # Cycle of first non-blocking TX_PULL relative to service launch t=0
    dma_base: Optional[int] = None          # Optional 9-bit DMA SRAM base address (0..511) for static bounds guard
    dma_len: Optional[int] = None           # Optional raw DMA descriptor length (0..512; 0 encodes 512)
    dma_wrap: bool = False                  # DMA address wrap mode (False=non-wrapping, True=circular)

    def __post_init__(self) -> None:
        if self.direction not in ("rx", "tx"):
            raise ValueError(
                f"Flow '{self.name}': direction must be 'rx' or 'tx', got {self.direction!r}"
            )
        _validate_positive_int(self.word_bits, f"Flow '{self.name}': word_bits")
        if self.word_period_clks is not None:
            _validate_positive_finite_float(self.word_period_clks, f"Flow '{self.name}': word_period_clks")
        if self.bitrate_hz is not None:
            _validate_positive_finite_float(self.bitrate_hz, f"Flow '{self.name}': bitrate_hz")
        _validate_positive_int(self.burst_words, f"Flow '{self.name}': burst_words")
        if self.total_words is not None:
            _validate_nonneg_int(self.total_words, f"Flow '{self.name}': total_words")
        _validate_positive_int(self.wheel_d_min, f"Flow '{self.name}': wheel_d_min")
        _validate_positive_int(self.wheel_d_max, f"Flow '{self.name}': wheel_d_max")
        _validate_nonneg_int(self.startup_delay_clks, f"Flow '{self.name}': startup_delay_clks")
        if self.min_word_spacing_clks is not None:
            _validate_positive_finite_float(
                self.min_word_spacing_clks, f"Flow '{self.name}': min_word_spacing_clks"
            )
        if self.max_service_words is not None:
            _validate_nonneg_int(self.max_service_words, f"Flow '{self.name}': max_service_words")
        if self.dma_base is not None:
            if isinstance(self.dma_base, bool) or not isinstance(self.dma_base, int) or not (0 <= self.dma_base <= 511):
                raise ValueError(
                    f"Flow '{self.name}': dma_base must be in [0, 511], got {self.dma_base!r}"
                )
        if self.dma_len is not None:
            if isinstance(self.dma_len, bool) or not isinstance(self.dma_len, int) or not (0 <= self.dma_len <= 512):
                raise ValueError(
                    f"Flow '{self.name}': dma_len must be in [0, 512] (0 encodes 512), got {self.dma_len!r}"
                )
        if self.hard_deadline_tx and self.direction != "tx":
            raise ValueError(
                f"Flow '{self.name}': hard_deadline_tx=True is only valid for direction='tx' "
                f"(got {self.direction!r})"
            )
        if self.first_tx_demand_cycle is not None:
            if isinstance(self.first_tx_demand_cycle, bool) or not isinstance(self.first_tx_demand_cycle, int) or self.first_tx_demand_cycle < 0:
                raise ValueError(
                    f"Flow '{self.name}': first_tx_demand_cycle must be >= 0, got {self.first_tx_demand_cycle}"
                )
        if isinstance(self.prefill_words, bool) or not isinstance(self.prefill_words, int) or not (0 <= self.prefill_words <= FIFO_DEPTH):
            raise ValueError(
                f"Flow '{self.name}': prefill_words must be in [0, {FIFO_DEPTH}], got {self.prefill_words}"
            )
        if self.initial_tx_prefill is not None:
            if isinstance(self.initial_tx_prefill, bool) or not isinstance(self.initial_tx_prefill, int) or not (0 <= self.initial_tx_prefill <= FIFO_DEPTH):
                raise ValueError(
                    f"Flow '{self.name}': initial_tx_prefill must be in [0, {FIFO_DEPTH}], "
                    f"got {self.initial_tx_prefill}"
                )
            if self.prefill_words != 0 and self.initial_tx_prefill != self.prefill_words:
                raise ValueError(
                    f"Flow '{self.name}': conflicting prefill_words={self.prefill_words} "
                    f"and initial_tx_prefill={self.initial_tx_prefill}"
                )

    def effective_tx_prefill(self) -> int:
        """Return the effective initial TX FIFO prefill count Q_0 in words."""
        val = self.prefill_words if self.initial_tx_prefill is None else self.initial_tx_prefill
        if isinstance(val, bool) or not isinstance(val, int) or not (0 <= val <= FIFO_DEPTH):
            raise ValueError(f"Flow '{self.name}': TX prefill must be in [0, {FIFO_DEPTH}], got {val}")
        return int(val)

    def effective_word_period_clks(self, clock_hz: float) -> float:
        clock_hz = _validate_positive_finite_float(clock_hz, "clock_hz")
        if self.word_period_clks is not None:
            return _validate_positive_finite_float(self.word_period_clks, f"Flow '{self.name}': word_period_clks")
        if self.bitrate_hz is None or not math.isfinite(float(self.bitrate_hz)) or float(self.bitrate_hz) <= 0.0:
            raise ValueError(f"Flow '{self.name}' requires either word_period_clks or bitrate_hz > 0")
        return (float(self.word_bits) * clock_hz) / float(self.bitrate_hz)

    @property
    def wheel_jitter_clks(self) -> float:
        return float(max(0, self.wheel_d_max - self.wheel_d_min))

    def arrival_curve(self, horizon: int, clock_hz: float) -> DiscreteCurve:
        period = self.effective_word_period_clks(clock_hz)
        min_sp = (
            float(self.min_word_spacing_clks)
            if self.min_word_spacing_clks is not None
            else float(max(1, self.wheel_d_min))
        )
        min_sp = min(min_sp, period)
        return pjd_arrival_curve(
            horizon,
            period,
            jitter_clks=self.wheel_jitter_clks,
            burst_words=self.burst_words,
            min_spacing_clks=min_sp,
            max_words=self.total_words,
            label=f"alpha_T{self.tid}_{self.direction}",
        )


@dataclass(frozen=True)
class CrcClaim:
    """Hardware CRC unit assignment claim (2 physical units: CRC0, CRC1)."""

    crc_idx: int
    tid: int
    direction: str = "tx"                   # "tx" or "rx"
    name: str = ""


VALID_DMA_ARB_MODES: Tuple[str, ...] = ("rtl_rr", "strict_priority")
VALID_HW_REVS: Tuple[str, ...] = ("v0.3", "v0.4")


def _validate_dma_arb_mode(mode: Any) -> str:
    """Validate DMA arbitration mode, rejecting unknown or mistyped values."""
    if not isinstance(mode, str) or mode not in VALID_DMA_ARB_MODES:
        valid_str = ", ".join(repr(m) for m in VALID_DMA_ARB_MODES)
        raise ValueError(
            f"Invalid dma_arb_mode {mode!r}; expected one of ({valid_str})"
        )
    return mode


def _validate_hw_rev(hw_rev: Any) -> str:
    """Validate silicon hardware revision ('v0.3' default or 'v0.4' fair RR TX DMA)."""
    if not isinstance(hw_rev, str) or hw_rev not in VALID_HW_REVS:
        valid_str = ", ".join(repr(r) for r in VALID_HW_REVS)
        raise ValueError(
            f"Invalid hw_rev {hw_rev!r}; expected one of ({valid_str})"
        )
    return hw_rev


@dataclass(frozen=True)
class Sram3WorkloadProfile:
    """Whole-chip BRAAVOS v0.3 / v0.4 workload & resource contention specification."""

    name: str = "unnamed_workload"
    clock_hz: float = DEFAULT_CLOCK_HZ
    horizon_clks: int = 2048
    host: HostSpiTrafficProfile = field(default_factory=HostSpiTrafficProfile)
    byte_engine: ByteEngineProfile = field(default_factory=ByteEngineProfile)
    flows: Tuple[ThreadFlowSpec, ...] = ()
    crc_claims: Tuple[CrcClaim, ...] = ()
    la_sram4_burst_clks: int = 0            # Optional LA RLE write burst blocking SRAM #4
    la_sram4_period_clks: Optional[int] = None
    dma_arb_mode: str = "rtl_rr"            # "rtl_rr" (exact RTL RR) or "strict_priority" (DMA0>DMA1)
    hw_rev: str = "v0.3"                    # "v0.3" (static CH0>CH1 TX push) or "v0.4" (fair RR TX push)
    pair_mode: bool = False                 # True when braavos_pair lockstep comparator owns T0/T1 RX FIFOs
    wheel: Optional[Tuple[int, ...]] = None # Optional TDM wheel for code-SRAM steal interference analysis
    imem_steal_period: Optional[int] = None # Optional periodic code-SRAM access period p (clocks)
    active_threads: Optional[Tuple[int, ...]] = None  # Optional explicit active thread IDs for wheel check

    def __post_init__(self) -> None:
        _validate_dma_arb_mode(self.dma_arb_mode)
        _validate_hw_rev(self.hw_rev)
        _validate_positive_finite_float(self.clock_hz, "clock_hz")
        _validate_positive_int(self.horizon_clks, "horizon_clks")
        _validate_nonneg_int(self.la_sram4_burst_clks, "la_sram4_burst_clks")
        if self.la_sram4_period_clks is not None:
            _validate_positive_int(self.la_sram4_period_clks, "la_sram4_period_clks")
            if self.la_sram4_burst_clks > 0 and self.la_sram4_period_clks < self.la_sram4_burst_clks:
                raise ValueError(
                    f"la_sram4_period_clks ({self.la_sram4_period_clks}) must be >= "
                    f"la_sram4_burst_clks ({self.la_sram4_burst_clks})"
                )
        if self.imem_steal_period is not None:
            _validate_positive_int(self.imem_steal_period, "imem_steal_period")
        if self.wheel is not None:
            if len(self.wheel) == 0:
                raise ValueError("wheel must be non-empty when specified")
            for s in self.wheel:
                _validate_nonneg_int(s, "wheel slot")
        if self.active_threads is not None:
            if len(self.active_threads) == 0:
                raise ValueError("active_threads must be non-empty when specified")
            for t in self.active_threads:
                _validate_nonneg_int(t, "active thread id")


# =============================================================================
# Admission Report Dataclasses
# =============================================================================
@dataclass(frozen=True)
class FlowAdmissionResult:
    """Per-flow Real-Time Calculus backlog, latency, and FIFO admission certificate."""

    tid: int
    name: str
    direction: str
    service_agent: str
    sram_sel: int
    word_period_clks: float
    b_max: int
    b_max_t_star: int
    safe_threshold: int
    naive_threshold: int
    naive_false_admit: bool                 # True when naive <=4 admits, but exact <=3 rejects!
    d_max_clks: Optional[int]
    d_max_ns: Optional[float]
    d_max_t_star: int
    arrival_rate_mwps: float
    service_rate_mwps: float
    stable: bool
    admitted: bool
    reason: str
    hard_deadline_tx: bool = False
    hard_deadline_ok: Optional[bool] = None
    violation_codes: Tuple[str, ...] = ()

    def to_dict(self) -> Dict[str, Any]:
        d: Dict[str, Any] = {
            "tid": self.tid,
            "name": self.name,
            "direction": self.direction,
            "service_agent": self.service_agent,
            "sram_sel": self.sram_sel,
            "word_period_clks": round(self.word_period_clks, 4),
            "b_max": self.b_max,
            "b_max_t_star": self.b_max_t_star,
            "safe_threshold": self.safe_threshold,
            "naive_threshold": self.naive_threshold,
            "naive_false_admit": self.naive_false_admit,
            "d_max_clks": self.d_max_clks,
            "d_max_ns": round(self.d_max_ns, 3) if self.d_max_ns is not None else None,
            "d_max_t_star": self.d_max_t_star,
            "arrival_rate_mwps": round(self.arrival_rate_mwps, 6),
            "service_rate_mwps": round(self.service_rate_mwps, 6),
            "stable": self.stable,
            "admitted": self.admitted,
            "reason": self.reason,
            "violation_codes": list(self.violation_codes),
        }
        if self.hard_deadline_tx:
            d["hard_deadline_tx"] = True
            d["hard_deadline_ok"] = self.hard_deadline_ok
        return d


@dataclass(frozen=True)
class HardDeadlineTxSupplyReport:
    """Exact pre-edge visible-supply check result for hard-deadline non-blocking TX pulls."""

    safe: bool
    initial_prefill: int
    total_demands: int
    miss_count: int
    first_miss_index: Optional[int]
    first_miss_cycle: Optional[int]
    first_miss_demanded: int
    first_miss_visible_supply: int
    min_slack_words: int
    reason: str

    def to_dict(self) -> Dict[str, Any]:
        return {
            "safe": self.safe,
            "initial_prefill": self.initial_prefill,
            "total_demands": self.total_demands,
            "miss_count": self.miss_count,
            "first_miss_index": self.first_miss_index,
            "first_miss_cycle": self.first_miss_cycle,
            "first_miss_demanded": self.first_miss_demanded,
            "first_miss_visible_supply": self.first_miss_visible_supply,
            "min_slack_words": self.min_slack_words,
            "reason": self.reason,
        }


@dataclass(frozen=True)
class CrcMutexReport:
    """Verification of the 2-unit CRC0/CRC1 hardware mutex constraint."""

    units_used: int
    units_available: int
    admitted: bool
    conflicts: Tuple[str, ...]
    assignments: Tuple[Dict[str, Any], ...]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "units_used": self.units_used,
            "units_available": self.units_available,
            "admitted": self.admitted,
            "conflicts": list(self.conflicts),
            "assignments": list(self.assignments),
        }


@dataclass(frozen=True)
class ImemStealReport:
    """Periodic code-SRAM steal interference & thread slot service-curve report."""

    wheel: Tuple[int, ...]
    imem_steal_period: int
    active_threads: Tuple[int, ...]
    starved: bool
    starved_threads: Tuple[int, ...]
    worst_surviving_gap: Optional[int]
    nominal_worst_gap: Optional[int]
    per_thread: Tuple[Dict[str, Any], ...]
    admitted: bool
    reason: str

    def to_dict(self) -> Dict[str, Any]:
        return {
            "wheel": list(self.wheel),
            "imem_steal_period": self.imem_steal_period,
            "active_threads": list(self.active_threads),
            "starved": self.starved,
            "starved_threads": list(self.starved_threads),
            "worst_surviving_gap": self.worst_surviving_gap,
            "nominal_worst_gap": self.nominal_worst_gap,
            "per_thread": list(self.per_thread),
            "admitted": self.admitted,
            "reason": self.reason,
        }


@dataclass(frozen=True)
class Sram3BusSummary:
    """4-Master SRAM #3 utilization & residual service-rate summary."""

    host_util_pct: float
    be_util_pct: float
    dma0_util_pct: float
    dma1_util_pct: float
    total_util_pct: float
    beta_host_rate_mcps: float
    beta_be_rate_mcps: float
    beta_dma0_rate_mcps: float
    beta_dma1_rate_mcps: float
    dma_arb_mode: str

    def __post_init__(self) -> None:
        _validate_dma_arb_mode(self.dma_arb_mode)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "host_util_pct": round(self.host_util_pct, 4),
            "be_util_pct": round(self.be_util_pct, 4),
            "dma0_util_pct": round(self.dma0_util_pct, 4),
            "dma1_util_pct": round(self.dma1_util_pct, 4),
            "total_util_pct": round(self.total_util_pct, 4),
            "beta_host_rate_mcps": round(self.beta_host_rate_mcps, 4),
            "beta_be_rate_mcps": round(self.beta_be_rate_mcps, 4),
            "beta_dma0_rate_mcps": round(self.beta_dma0_rate_mcps, 4),
            "beta_dma1_rate_mcps": round(self.beta_dma1_rate_mcps, 4),
            "dma_arb_mode": self.dma_arb_mode,
        }


@dataclass(frozen=True)
class RtcAdmissionReport:
    """Complete whole-chip Real-Time Calculus admission certificate."""

    name: str
    clock_hz: float
    horizon_clks: int
    admitted: bool
    naive_admitted: bool
    fifo_safe_threshold: int
    flows: Tuple[FlowAdmissionResult, ...]
    sram3_bus: Sram3BusSummary
    crc_mutex: CrcMutexReport
    violations: Tuple[str, ...]
    hw_rev: str = "v0.3"
    imem_steal: Optional[ImemStealReport] = None
    violation_codes: Tuple[str, ...] = ()

    @property
    def max_b_max(self) -> int:
        return max((f.b_max for f in self.flows), default=0)

    @property
    def max_d_max_clks(self) -> Optional[int]:
        if not self.flows:
            return 0
        if any(f.d_max_clks is None for f in self.flows):
            return None
        return max(f.d_max_clks for f in self.flows if f.d_max_clks is not None)

    def to_dict(self) -> Dict[str, Any]:
        d: Dict[str, Any] = {
            "name": self.name,
            "hw_rev": self.hw_rev,
            "clock_hz": self.clock_hz,
            "horizon_clks": self.horizon_clks,
            "admitted": self.admitted,
            "naive_admitted": self.naive_admitted,
            "fifo_safe_threshold": self.fifo_safe_threshold,
            "max_b_max": self.max_b_max,
            "max_d_max_clks": self.max_d_max_clks,
            "sram3_bus": self.sram3_bus.to_dict(),
            "crc_mutex": self.crc_mutex.to_dict(),
            "flows": [f.to_dict() for f in self.flows],
            "violations": list(self.violations),
            "violation_codes": list(self.violation_codes),
        }
        if self.imem_steal is not None:
            d["imem_steal"] = self.imem_steal.to_dict()
        return d

    def format_report(self) -> str:
        status = "ADMITTED" if self.admitted else "REJECTED"
        lines = [
            f"BRAAVOS {self.hw_rev} Real-Time Calculus Admission Report: {self.name} [{status}]",
            "=" * 78,
            f"Hardware Rev : {self.hw_rev}",
            f"Clock: {self.clock_hz / 1e6:.3f} MHz | Horizon: {self.horizon_clks} clks | "
            f"FIFO Safe Limit: B_max <= {self.fifo_safe_threshold} (braavos_fifo.v full&&pop drop at 4)",
            (
                f"SRAM #3 4-Master Utilization ({self.sram3_bus.dma_arb_mode}): "
                f"Host={self.sram3_bus.host_util_pct:.2f}% + "
                f"BE={self.sram3_bus.be_util_pct:.2f}% + "
                f"DMA0={self.sram3_bus.dma0_util_pct:.2f}% + "
                f"DMA1={self.sram3_bus.dma1_util_pct:.2f}% = "
                f"{self.sram3_bus.total_util_pct:.2f}%"
            ),
            (
                f"Residual Service Rates (Mcyc/s): "
                f"Host={self.sram3_bus.beta_host_rate_mcps:.2f}, "
                f"BE={self.sram3_bus.beta_be_rate_mcps:.2f}, "
                f"DMA0={self.sram3_bus.beta_dma0_rate_mcps:.2f}, "
                f"DMA1={self.sram3_bus.beta_dma1_rate_mcps:.2f}"
            ),
            f"CRC Mutex: {self.crc_mutex.units_used}/{self.crc_mutex.units_available} units "
            f"[{'PASS' if self.crc_mutex.admitted else 'FAIL'}]",
        ]
        if self.imem_steal is not None:
            gap_str = (
                "STARVED(inf)"
                if self.imem_steal.starved
                else f"worst_gap={self.imem_steal.worst_surviving_gap} clks"
            )
            lines.append(
                f"Code-SRAM Steal (p={self.imem_steal.imem_steal_period}, wheel={list(self.imem_steal.wheel)}): "
                f"{gap_str} [{'PASS' if self.imem_steal.admitted else 'FAIL'}]"
            )
        lines.append("Flows:")
        for fl in self.flows:
            st = "PASS" if fl.admitted else "FAIL"
            d_str = f"{fl.d_max_clks} clks ({fl.d_max_ns:.1f} ns)" if fl.d_max_clks is not None else "UNBOUNDED"
            naive_tag = " [NAIVE <=4 FALSE-ADMIT!]" if fl.naive_false_admit else ""
            lines.append(
                f"  [{st}] T{fl.tid} {fl.name} ({fl.direction.upper()}, {fl.service_agent}, "
                f"SRAM#{3 if fl.sram_sel == 0 else 4}): "
                f"B_max={fl.b_max}/{fl.safe_threshold} @t={fl.b_max_t_star}, "
                f"D_max={d_str}, arr={fl.arrival_rate_mwps:.3f} Mw/s, "
                f"srv={fl.service_rate_mwps:.3f} Mw/s{naive_tag}"
            )
        if self.violations:
            lines.append("Violations:")
            for v in self.violations:
                lines.append(f"  - {v}")
        return "\n".join(lines)


# =============================================================================
# Whole-Chip RTC Admission Analyzer
# =============================================================================
def verify_crc_mutex(claims: Sequence[CrcClaim]) -> CrcMutexReport:
    """Verify BRAAVOS 2-unit CRC0/CRC1 exclusive hardware tap assignment."""
    conflicts: List[str] = []
    by_idx: Dict[int, List[CrcClaim]] = {}
    assignments: List[Dict[str, Any]] = []

    for c in claims:
        assignments.append(
            {
                "crc_idx": c.crc_idx,
                "tid": c.tid,
                "direction": c.direction,
                "name": c.name or f"T{c.tid}_{c.direction}",
            }
        )
        if c.crc_idx not in (0, 1):
            conflicts.append(
                f"CRC unit index {c.crc_idx} out of hardware range [0, {NUM_CRC_UNITS - 1}] "
                f"(claimed by T{c.tid} {c.direction})"
            )
            continue
        by_idx.setdefault(c.crc_idx, []).append(c)

    if len(claims) > NUM_CRC_UNITS:
        conflicts.append(
            f"Requested {len(claims)} concurrent CRC claims, exceeding {NUM_CRC_UNITS} physical CRC units"
        )

    for cidx, clist in sorted(by_idx.items()):
        distinct = {(c.tid, c.direction) for c in clist}
        if len(distinct) > 1:
            desc = ", ".join(f"T{t}.{d}" for t, d in sorted(distinct))
            conflicts.append(f"CRC{cidx} resource mutex conflict across concurrent flows: {desc}")

    return CrcMutexReport(
        units_used=len(by_idx),
        units_available=NUM_CRC_UNITS,
        admitted=(len(conflicts) == 0),
        conflicts=tuple(conflicts),
        assignments=tuple(assignments),
    )


def _dma_tx_sram_arrival_curve(
    alpha_thread: DiscreteCurve,
    *,
    initial_prefill: int,
    max_service_words: Optional[int] = None,
    label: str = "alpha_dma_tx_sram",
) -> DiscreteCurve:
    """Exact SRAM-port upper arrival curve for an `ext2_dma_ch` TX DMA channel.

    In `v02/rtl/ext2_thread_xbar_dma.v`, whenever a TX DMA channel (`dma_dir == 0`)
    starts with `initial_prefill` words in its 4-word TX FIFO (`0..4`), it immediately
    issues an autonomous startup burst of up to `(FIFO_DEPTH - initial_prefill) + 1`
    consecutive SRAM reads to fill the remaining `4 - prefill` TX FIFO slots PLUS the
    1-word `skid_data` register — regardless of how slow the TX thread's `word_period_clks`
    is. Including this autonomous refill + skid burst (capped by `dma_len` when finite,
    since hardware `wrap` only wraps `dma_cur_addr` while `dma_issue_rem` still halts
    after `dma_len` words) ensures peer DMA channels accurately account for startup
    SRAM/Ext2-port contention.
    """
    horizon = alpha_thread.horizon
    refill_burst = (FIFO_DEPTH - int(initial_prefill)) + 1
    dma_cap: Optional[int] = None
    if max_service_words is not None:
        dma_cap = _validate_nonneg_int(max_service_words, "max_service_words")
        refill_burst = min(dma_cap, refill_burst)

    av = alpha_thread.values
    vals = [0] * (horizon + 1)
    for t in range(1, horizon + 1):
        v = min(t, av[t] + refill_burst)
        if dma_cap is not None and v > dma_cap:
            v = dma_cap
        vals[t] = v

    asymp = 0.0 if (dma_cap is not None or alpha_thread.asymptotic_rate == 0.0) else alpha_thread.asymptotic_rate
    return DiscreteCurve(tuple(vals), asymptotic_rate=asymp, label=label)


def verify_hard_deadline_tx_supply(
    demand_cycles: Sequence[int],
    dma_supply_cycles: Sequence[int],
    initial_prefill: int = 0,
    *,
    push_visibility_clks: int = FIFO_PUSH_VISIBILITY_CLKS,
    fifo_depth: int = FIFO_DEPTH,
    skid_words: int = 1,
    service_curve_cyc: Optional[DiscreteCurve] = None,
    startup_delay_clks: int = 0,
    max_service_words: Optional[int] = None,
) -> HardDeadlineTxSupplyReport:
    """Verify exact pre-edge visible TX FIFO supply for non-blocking hard-deadline pulls.

    In `src/braavos_fifo.v`, a synchronous TX FIFO push on rising edge `s` updates
    `cnt` / `!empty` after that clock edge, so the pushed word is visible to a
    non-blocking `TX_PULL` only on strictly later cycles `t >= s + push_visibility_clks`
    (`s < t` when `push_visibility_clks == 1`). Unlike elastic blocking `WAIT_TX` flows
    that stall until DMA pushes word 0, a non-blocking `TX_PULL` on an empty FIFO
    immediately underflows at the demand edge.

    Enforces:
      1. Exact pre-edge cumulative supply from `t = 0`:
           `initial_prefill + supplied_strictly_before(t) >= demanded_up_to(t)`
         with physical pre-demand buffer capacity capped at `fifo_depth + skid_words`
         (4-word TX FIFO + 1-word `skid_data` register for DMA, or 4-word FIFO alone
         for non-DMA agents) so pre-demand idle cycles (`t < first_demand`) never credit
         buffering more than physical hardware capacity.
      2. When `service_curve_cyc` is supplied, exact shift-invariant post-full renewal
         bounds modeling frozen `ext2_thread_xbar_dma.v` 2-cycle post-full skid-drain
         restart latency: once TX FIFO reaches `cnt == 4` with `skid_valid == 1` (or
         `rd_in_flight == 1`), on the first pop cycle `d_k`, `tx_fifo_full` blocks
         `can_push_tx` and `can_issue_rd`; on `d_k + 1`, `skid_valid` drains to the FIFO
         (visible at `d_k + 2`) while STILL blocking `can_issue_rd`; new SRAM reads
         resume only at `d_k + 2` (visible from `d_k + 4` onward, eligible SRAM grant
         window `max(0, t - d_k - 2 - push_visibility_clks)`).
    """
    initial_prefill = _validate_nonneg_int(initial_prefill, "initial_prefill")
    push_visibility_clks = _validate_positive_int(push_visibility_clks, "push_visibility_clks")
    fifo_depth = _validate_positive_int(fifo_depth, "fifo_depth")
    skid_words = _validate_nonneg_int(skid_words, "skid_words")
    startup_delay_clks = _validate_nonneg_int(startup_delay_clks, "startup_delay_clks")
    if max_service_words is not None:
        max_service_words = _validate_nonneg_int(max_service_words, "max_service_words")

    demands = sorted(int(t) for t in demand_cycles)
    supplies = sorted(int(s) for s in dma_supply_cycles)
    n_dem = len(demands)
    if n_dem == 0:
        return HardDeadlineTxSupplyReport(
            safe=True,
            initial_prefill=initial_prefill,
            total_demands=0,
            miss_count=0,
            first_miss_index=None,
            first_miss_cycle=None,
            first_miss_demanded=0,
            first_miss_visible_supply=initial_prefill,
            min_slack_words=initial_prefill,
            reason="PASS: 0 hard-deadline TX demands",
        )

    # Physical pre-demand buffer ceiling when operating purely from concrete supply_cycles
    # without a shift-invariant service_curve_cyc: a 4-word TX FIFO + 1-word skid buffer
    # can never accumulate more than `fifo_depth + skid_words` total words before `demands[0]`.
    max_buf = fifo_depth + skid_words
    if service_curve_cyc is None:
        first_dem = demands[0]
        max_pre_supplies = max(0, max_buf - initial_prefill)
        pre_kept: List[int] = []
        post_kept: List[int] = []
        for s in supplies:
            if s + push_visibility_clks <= first_dem:
                if len(pre_kept) < max_pre_supplies:
                    pre_kept.append(s)
            else:
                post_kept.append(s)
        supplies = pre_kept + post_kept

    # Precompute strictly non-dominated reachable full(+skid) renewal points (k, d_k).
    # Because `service_curve_cyc` has sub-unit slope (beta[L+1] - beta[L] <= 1), any
    # later renewal k2 with (d_{k2} - k2) <= (d_{k1} - k1) is algebraically dominated by k1.
    renewal_points: List[Tuple[int, int]] = []
    total_cap: Optional[int] = (
        initial_prefill + max_service_words if max_service_words is not None else None
    )
    if service_curve_cyc is not None:
        best_gap: Optional[int] = None
        for k, d_k in enumerate(demands):
            if k > 0 and d_k == demands[k - 1]:
                continue
            reads_needed = max_buf + k - initial_prefill
            if reads_needed < 1:
                continue
            if (d_k - startup_delay_clks) < reads_needed:
                continue
            if max_service_words is not None and reads_needed > max_service_words:
                continue
            gap = d_k - k
            if best_gap is None or gap > best_gap:
                best_gap = gap
                renewal_points.append((k, d_k))

    miss_count = 0
    first_miss_idx: Optional[int] = None
    first_miss_cyc: Optional[int] = None
    first_miss_dem = 0
    first_miss_vis = 0
    min_slack: Optional[int] = None

    sup_ptr = 0
    n_sup = len(supplies)
    ren_ptr = 0
    n_ren = len(renewal_points)
    active_renewals: List[Tuple[int, int]] = []

    for idx, t in enumerate(demands):
        while sup_ptr < n_sup and supplies[sup_ptr] + push_visibility_clks <= t:
            sup_ptr += 1
        while ren_ptr < n_ren and renewal_points[ren_ptr][0] <= idx:
            active_renewals.append(renewal_points[ren_ptr])
            ren_ptr += 1

        demanded = idx + 1
        visible = initial_prefill + sup_ptr

        if service_curve_cyc is not None and active_renewals:
            for k_ren, d_k in active_renewals:
                if skid_words > 0:
                    if t < d_k + 1 + push_visibility_clks:
                        # Cycle d_k: tx_fifo_full blocks push_from_skid; cycle d_k+1: skid pushes
                        # to FIFO and becomes visible only at d_k + 1 + push_visibility_clks.
                        vis_k = k_ren + fifo_depth
                    else:
                        # Cycle d_k+2: can_issue_rd resumes after 2-cycle post-full skid-drain stall;
                        # read issued at s >= d_k+2 is pushed at s+1 and visible at s+1+vis <= t.
                        win = t - d_k - 2 - push_visibility_clks
                        extra = service_curve_cyc[win] if win > 0 else 0
                        vis_k = k_ren + max_buf + extra
                else:
                    win = t - d_k
                    extra = service_curve_cyc[win] if win > 0 else 0
                    vis_k = k_ren + fifo_depth + extra
                if total_cap is not None and vis_k > total_cap:
                    vis_k = total_cap
                if vis_k < visible:
                    visible = vis_k

        slack = visible - demanded
        if min_slack is None or slack < min_slack:
            min_slack = slack
        if visible < demanded:
            miss_count += 1
            if first_miss_idx is None:
                first_miss_idx = idx
                first_miss_cyc = t
                first_miss_dem = demanded
                first_miss_vis = visible

    assert min_slack is not None
    if miss_count == 0:
        return HardDeadlineTxSupplyReport(
            safe=True,
            initial_prefill=initial_prefill,
            total_demands=n_dem,
            miss_count=0,
            first_miss_index=None,
            first_miss_cycle=None,
            first_miss_demanded=0,
            first_miss_visible_supply=0,
            min_slack_words=min_slack,
            reason=(
                f"PASS: hard-deadline non-blocking TX pre-edge supply holds across all "
                f"{n_dem} demand(s) (prefill={initial_prefill}, min_slack={min_slack} words)"
            ),
        )

    deficit = first_miss_dem - first_miss_vis
    if initial_prefill == 0:
        reason = (
            f"REJECT: hard-deadline non-blocking TX requires prefill >= 1 or waiting pull "
            f"(first miss idx={first_miss_idx} @ t={first_miss_cyc} clks: "
            f"demanded={first_miss_dem} > visible_supply={first_miss_vis}, deficit={deficit} word(s))"
        )
    else:
        req_prefill = initial_prefill + deficit
        reason = (
            f"REJECT: hard-deadline non-blocking TX pre-edge supply deficit "
            f"(prefill={initial_prefill} insufficient; first miss idx={first_miss_idx} @ "
            f"t={first_miss_cyc} clks: demanded={first_miss_dem} > visible_supply={first_miss_vis}; "
            f"requires prefill >= {req_prefill} or waiting pull)"
        )
    return HardDeadlineTxSupplyReport(
        safe=False,
        initial_prefill=initial_prefill,
        total_demands=n_dem,
        miss_count=miss_count,
        first_miss_index=first_miss_idx,
        first_miss_cycle=first_miss_cyc,
        first_miss_demanded=first_miss_dem,
        first_miss_visible_supply=first_miss_vis,
        min_slack_words=min_slack,
        reason=reason,
    )


def evaluate_rtc_admission(
    profile: Sram3WorkloadProfile,
    *,
    hw_rev: Optional[str] = None,
    imem_steal_period: Optional[int] = None,
    wheel: Optional[Sequence[int]] = None,
) -> RtcAdmissionReport:
    """Run exact discrete-time Real-Time Calculus whole-chip resource admission analysis.

    Computes:
      1. Exact 4-master strict-priority (or RTL round-robin DMA) residual service curves
         on SRAM #3 (`Host SPI > Byte-Engine > DMA CH0 > DMA CH1`) and SRAM #4 (`LA > DMA`).
      2. Optional periodic code-SRAM steal interference (`imem_steal_period`) pricing
         exact surviving thread slot service curves `beta_slot^l(dt)` and rejecting
         starved TDM wheels.
      3. Per-flow exact worst-case backlog `B_max = sup_{t >= 0} [alpha^u(t) - beta^l(t)]`
         enforcing `braavos_fifo.v` `full && pop` rejection (`B_max <= 3`).
      4. Per-flow exact worst-case delay `D_max = sup_{t >= 0} inf{tau : alpha^u(t) <= beta^l(t+tau)}`.
      5. CRC0/CRC1 2-unit resource mutex verification.

    Parameters
    ----------
    hw_rev : Optional[str]
        Optional silicon revision override (`"v0.3"` or `"v0.4"`). Defaults to
        `profile.hw_rev` (which defaults to `"v0.3"` for 100% backwards compatibility).
        When `"v0.4"` and `dma_arb_mode == "rtl_rr"`, models the fair round-robin
        CH0/CH1 TX FIFO push arbiter (`tx_rr_last`, `<= 1` ready-cycle wait) instead
        of v0.3's static CH0-over-CH1 TX push priority.
    imem_steal_period : Optional[int]
        Optional periodic code-SRAM access period `p` (clocks). Defaults to
        `profile.imem_steal_period`. When provided, prices periodic code-SRAM steals
        into thread fetch-slot service curves, wheel jitter, and Host/BE bus residual
        curves, and rejects starved TDM wheels (`worst_surviving_gap = inf`).
    wheel : Optional[Sequence[int]]
        Optional TDM wheel override when `imem_steal_period` is active. Defaults to
        `profile.wheel` or hardware default `(0, 1, 2, 3)`.
    """
    _validate_dma_arb_mode(profile.dma_arb_mode)
    eff_hw_rev = _validate_hw_rev(getattr(profile, "hw_rev", "v0.3") if hw_rev is None else hw_rev)
    H = _validate_positive_int(profile.horizon_clks, "horizon_clks")
    f_clk = _validate_positive_finite_float(profile.clock_hz, "clock_hz")
    la_burst = _validate_nonneg_int(profile.la_sram4_burst_clks, "la_sram4_burst_clks")
    if profile.la_sram4_period_clks is not None:
        la_period = _validate_positive_int(profile.la_sram4_period_clks, "la_sram4_period_clks")
        if la_burst > 0 and la_period < la_burst:
            raise ValueError(
                f"la_sram4_period_clks ({la_period}) must be >= la_sram4_burst_clks ({la_burst})"
            )
    else:
        la_period = None
    eff_imem_steal_period = (
        profile.imem_steal_period
        if imem_steal_period is None
        else _validate_positive_int(imem_steal_period, "imem_steal_period")
    )
    clk_ns = 1e9 / f_clk
    mcps = f_clk / 1e6

    # H9: Validate any provided TDM wheel strictly BEFORE any RTC computation
    def _validate_rtc_wheel(raw_wheel: Any, req_tids: Optional[Sequence[int]] = None) -> Tuple[int, ...]:
        try:
            from .scheduler import validate_wheel as _vw
        except ImportError:
            import os
            import sys
            repo_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
            if repo_root not in sys.path:
                sys.path.insert(0, repo_root)
            from v02.compiler.scheduler import validate_wheel as _vw
        return tuple(_vw(raw_wheel, active_tids=req_tids, field_name="wheel"))

    explicit_wheel_raw = wheel if wheel is not None else profile.wheel
    if explicit_wheel_raw is not None:
        if profile.active_threads is not None:
            req_active_tids: Optional[Tuple[int, ...]] = tuple(sorted(set(profile.active_threads)))
        elif profile.flows:
            req_active_tids = tuple(sorted({fl.tid for fl in profile.flows}))
        else:
            req_active_tids = None
        _validated_wheel: Optional[Tuple[int, ...]] = _validate_rtc_wheel(
            explicit_wheel_raw, req_tids=req_active_tids
        )
    else:
        _validated_wheel = None

    # Optional periodic code-SRAM steal analysis & per-thread fetch-slot service curves
    imem_steal_report: Optional[ImemStealReport] = None
    imem_steal_analysis: Any = None
    thread_slot_curves: Dict[int, DiscreteCurve] = {}
    imem_steal_ok = True
    if eff_imem_steal_period is not None:
        eff_wheel = _validated_wheel if _validated_wheel is not None else (0, 1, 2, 3)
        if profile.active_threads is not None:
            active_tids = tuple(sorted(set(profile.active_threads)))
        elif profile.flows:
            active_tids = tuple(sorted({fl.tid for fl in profile.flows}))
        else:
            active_tids = tuple(sorted(set(eff_wheel)))
        _validate_rtc_wheel(eff_wheel, req_tids=active_tids)
        analyzer = _import_analyze_wheel_under_code_steals()
        imem_steal_analysis = analyzer(eff_wheel, eff_imem_steal_period, active_threads=active_tids)
        per_thr_rows: List[Dict[str, Any]] = []
        for tid in active_tids:
            slot_curve = thread_slot_service_curve(
                eff_wheel,
                tid,
                eff_imem_steal_period,
                H,
                label=f"beta_slots_T{tid}_p{eff_imem_steal_period}",
            )
            thread_slot_curves[tid] = slot_curve
            nom_slots = imem_steal_analysis.nominal_slots_per_period.get(tid, 0)
            nom_rate_mcps = (
                (float(nom_slots) / float(imem_steal_analysis.joint_period)) * mcps
                if imem_steal_analysis.joint_period > 0
                else 0.0
            )
            per_thr_rows.append(
                {
                    "tid": tid,
                    "nominal_d_min": imem_steal_analysis.nominal_min_gap.get(tid),
                    "nominal_d_max": imem_steal_analysis.nominal_max_gap.get(tid),
                    "worst_surviving_gap": imem_steal_analysis.worst_surviving_gap_by_tid.get(tid),
                    "nominal_slot_rate_mcps": round(nom_rate_mcps, 6),
                    "surviving_slot_rate_mcps": round(slot_curve.asymptotic_rate * mcps, 6),
                    "surviving_rate_ratio": round(imem_steal_analysis.surviving_rate_ratio.get(tid, 0.0), 6),
                    "beta_slots_at_horizon": slot_curve[H],
                    "starved": tid in imem_steal_analysis.starved_threads,
                }
            )
        if imem_steal_analysis.starved:
            imem_steal_ok = False
            starved_str = ", ".join(f"T{t}" for t in imem_steal_analysis.starved_threads)
            steal_reason = (
                f"REJECT: code-SRAM steal period p={eff_imem_steal_period} starves thread(s) "
                f"[{starved_str}] on wheel {list(eff_wheel)} (worst_surviving_gap=inf)"
            )
        else:
            steal_reason = (
                f"PASS: wheel {list(eff_wheel)} survives code-SRAM steal period "
                f"p={eff_imem_steal_period} (worst_surviving_gap="
                f"{imem_steal_analysis.worst_surviving_gap} clks, nominal="
                f"{imem_steal_analysis.nominal_worst_gap} clks)"
            )
        imem_steal_report = ImemStealReport(
            wheel=eff_wheel,
            imem_steal_period=eff_imem_steal_period,
            active_threads=active_tids,
            starved=imem_steal_analysis.starved,
            starved_threads=imem_steal_analysis.starved_threads,
            worst_surviving_gap=imem_steal_analysis.worst_surviving_gap,
            nominal_worst_gap=imem_steal_analysis.nominal_worst_gap,
            per_thread=tuple(per_thr_rows),
            admitted=not imem_steal_analysis.starved,
            reason=steal_reason,
        )

    # 1. Raw resource curves
    beta_host_sram3 = linear_curve(H, rate=1, label="beta_Host")
    beta_raw_sram4 = linear_curve(H, rate=1, label="beta_SRAM4_raw")

    # 2. Priority 0 (Host SPI) & Priority 1 (Byte-Engine)
    # Under hw_rev="v0.4", DMA-aware BE fetch-ahead slows rx_drain_loop from 26 -> 35 clks/word
    # whenever ANY DMA flow touches SRAM #3 (`dma_sram3_holdoff`); 26 clks/word applies ONLY
    # when zero DMA flows target SRAM #3.
    has_dma_sram3 = any(
        fl.service_agent in ("dma0", "dma1") and fl.sram_sel == 0
        for fl in profile.flows
    )
    eff_be = profile.byte_engine
    if (
        eff_hw_rev == "v0.4"
        and eff_be.active
        and eff_be.mode == "fifo_consumer"
        and eff_be.serviced_dir == "rx"
    ):
        target_clks: Optional[int] = None
        if has_dma_sram3 and eff_be.loop_clks < BE_RX_DRAIN_LOOP_CLKS_V03:
            target_clks = BE_RX_DRAIN_LOOP_CLKS_V03
        elif (not has_dma_sram3) and eff_be.auto_loop_clks:
            target_clks = BE_RX_DRAIN_LOOP_CLKS_V04
        if target_clks is not None:
            rebuilt = ByteEngineProfile.rx_drain_loop(
                tid=eff_be.serviced_tid if eff_be.serviced_tid is not None else 0,
                loop_clks=target_clks,
                first_service_clks=eff_be.first_service_clks,
            )
            eff_be = ByteEngineProfile(
                active=rebuilt.active,
                mode=rebuilt.mode,
                serviced_tid=rebuilt.serviced_tid,
                serviced_dir=rebuilt.serviced_dir,
                loop_clks=rebuilt.loop_clks,
                sram3_offsets=rebuilt.sram3_offsets,
                first_service_clks=rebuilt.first_service_clks,
                max_sram3_accesses=eff_be.max_sram3_accesses,
                auto_loop_clks=eff_be.auto_loop_clks,
            )

    alpha_host_sram3 = profile.host.sram3_arrival_curve(H)
    alpha_host_bus = profile.host.bus_arrival_curve(H)
    if eff_imem_steal_period is not None:
        # Periodic Host code-SRAM accesses occupy 1 cycle every `p` clocks on the shared Host/BE bus
        alpha_imem_bus = pjd_arrival_curve(
            H,
            float(eff_imem_steal_period),
            burst_words=1,
            min_spacing_clks=float(eff_imem_steal_period),
            label=f"alpha_imem_bus_p{eff_imem_steal_period}",
        )
        alpha_host_bus = add_curves(alpha_host_bus, alpha_imem_bus, label="alpha_Host_plus_imem_bus")

    # Exact left-over service curve for Byte-Engine on shared 16-bit bus / SRAM #3
    beta_be_cyc = leftover_service_curve(beta_host_sram3, alpha_host_bus, label="beta_BE")
    alpha_be_sram3 = eff_be.sram3_arrival_curve(H)

    # Total higher-priority demand preempting DMA on SRAM #3: Host(SRAM #3) + BE(SRAM #3)
    # Note: Even when Host collides with BE on a cycle, Host takes cycle k and BE shifts to k+1,
    # so combined SRAM #3 cycles taken by Host+BE is bounded by alpha_host_sram3 + alpha_be_sram3.
    alpha_hi_sram3 = add_curves(alpha_host_sram3, alpha_be_sram3, label="alpha_Host_plus_BE")
    beta_dma_sram3_pool = leftover_service_curve(beta_host_sram3, alpha_hi_sram3, label="beta_DMA_SRAM3_pool")

    # SRAM #4 residual service after optional Logic Analyzer RLE writes
    if la_burst > 0:
        alpha_la_sram4 = burst_blocker_arrival_curve(
            H,
            la_burst,
            repeat_period=la_period,
            label="alpha_LA_SRAM4",
        )
        beta_dma_sram4_pool = leftover_service_curve(beta_raw_sram4, alpha_la_sram4, label="beta_DMA_SRAM4_pool")
    else:
        beta_dma_sram4_pool = beta_raw_sram4

    # 3. Precompute DMA0 and DMA1 SRAM #3 & SRAM #4 demand curves (1 SRAM cycle per word,
    #    including autonomous TX FIFO refill + 1-word skid startup burst!)
    flow_alphas: Dict[int, DiscreteCurve] = {}
    dma0_sram3_curves: List[DiscreteCurve] = []
    dma1_sram3_curves: List[DiscreteCurve] = []
    dma0_sram4_curves: List[DiscreteCurve] = []
    dma1_sram4_curves: List[DiscreteCurve] = []
    dma0_tx_curves: List[DiscreteCurve] = []
    dma1_tx_curves: List[DiscreteCurve] = []
    dma0_tx_active = False
    dma1_tx_active = False

    for idx, fl in enumerate(profile.flows):
        if imem_steal_analysis is not None:
            w_gap = imem_steal_analysis.worst_surviving_gap_by_tid.get(fl.tid)
            if w_gap is not None and w_gap > fl.wheel_d_max:
                period_eff = fl.effective_word_period_clks(f_clk)
                min_sp_eff = (
                    float(fl.min_word_spacing_clks)
                    if fl.min_word_spacing_clks is not None
                    else float(max(1, fl.wheel_d_min))
                )
                min_sp_eff = min(min_sp_eff, period_eff)
                ac = pjd_arrival_curve(
                    H,
                    period_eff,
                    jitter_clks=float(max(0, w_gap - fl.wheel_d_min)),
                    burst_words=fl.burst_words,
                    min_spacing_clks=min_sp_eff,
                    max_words=fl.total_words,
                    label=f"alpha_T{fl.tid}_{fl.direction}_imem_p{eff_imem_steal_period}",
                )
            else:
                ac = fl.arrival_curve(H, f_clk)
        else:
            ac = fl.arrival_curve(H, f_clk)
        flow_alphas[idx] = ac
        if fl.service_agent in ("dma0", "dma1"):
            if fl.direction == "tx":
                sram_ac = _dma_tx_sram_arrival_curve(
                    ac,
                    initial_prefill=fl.effective_tx_prefill(),
                    max_service_words=fl.max_service_words,
                    label=f"alpha_{fl.service_agent}_tx_T{fl.tid}",
                )
            else:
                sram_ac = ac
            if fl.service_agent == "dma0":
                if fl.direction == "tx":
                    dma0_tx_active = True
                    dma0_tx_curves.append(sram_ac)
                if fl.sram_sel == 0:
                    dma0_sram3_curves.append(sram_ac)
                else:
                    dma0_sram4_curves.append(sram_ac)
            else:
                if fl.direction == "tx":
                    dma1_tx_active = True
                    dma1_tx_curves.append(sram_ac)
                if fl.sram_sel == 0:
                    dma1_sram3_curves.append(sram_ac)
                else:
                    dma1_sram4_curves.append(sram_ac)

    alpha_dma0_sram3 = (
        add_curves(*dma0_sram3_curves, label="alpha_DMA0_SRAM3")
        if dma0_sram3_curves
        else zero_curve(H, label="alpha_DMA0_SRAM3")
    )
    alpha_dma1_sram3 = (
        add_curves(*dma1_sram3_curves, label="alpha_DMA1_SRAM3")
        if dma1_sram3_curves
        else zero_curve(H, label="alpha_DMA1_SRAM3")
    )
    alpha_dma0_sram4 = (
        add_curves(*dma0_sram4_curves, label="alpha_DMA0_SRAM4")
        if dma0_sram4_curves
        else zero_curve(H, label="alpha_DMA0_SRAM4")
    )
    alpha_dma1_sram4 = (
        add_curves(*dma1_sram4_curves, label="alpha_DMA1_SRAM4")
        if dma1_sram4_curves
        else zero_curve(H, label="alpha_DMA1_SRAM4")
    )
    alpha_dma0_tx = (
        add_curves(*dma0_tx_curves, label="alpha_DMA0_TX")
        if dma0_tx_curves
        else zero_curve(H, label="alpha_DMA0_TX")
    )
    alpha_dma1_tx = (
        add_curves(*dma1_tx_curves, label="alpha_DMA1_TX")
        if dma1_tx_curves
        else zero_curve(H, label="alpha_DMA1_TX")
    )

    # 4. Exact DMA CH0 and CH1 SRAM #3 & SRAM #4 service curves (additive bank + Ext2 port contention)
    # In `ext2_thread_xbar_dma.v`, DMA CH0 and CH1 share a single `sram_req` command port even when
    # targeting different banks (CH0 -> SRAM #3, CH1 -> SRAM #4). Because SRAM #3 blocking (Host + BE)
    # and peer DMA Ext2 port cycles can occur on disjoint clocks, peer port demand (`alpha_dma*_all`)
    # must be applied directly to each bank's residual pool (`beta_dma_sram*_pool`), never via `min`.
    has_dma0 = bool(dma0_sram3_curves or dma0_sram4_curves)
    has_dma1 = bool(dma1_sram3_curves or dma1_sram4_curves)
    alpha_dma0_all = add_curves(alpha_dma0_sram3, alpha_dma0_sram4, label="alpha_DMA0_all")
    alpha_dma1_all = add_curves(alpha_dma1_sram3, alpha_dma1_sram4, label="alpha_DMA1_all")

    if profile.dma_arb_mode == "rtl_rr":
        beta_dma0_sram3_cyc = (
            rr_two_channel_service_curve(beta_dma_sram3_pool, alpha_dma1_all, is_ch0=True, label="beta_DMA0_SRAM3")
            if has_dma1
            else beta_dma_sram3_pool
        )
        beta_dma1_sram3_cyc = (
            rr_two_channel_service_curve(beta_dma_sram3_pool, alpha_dma0_all, is_ch0=False, label="beta_DMA1_SRAM3")
            if has_dma0
            else beta_dma_sram3_pool
        )
        beta_dma0_sram4_cyc = (
            rr_two_channel_service_curve(beta_dma_sram4_pool, alpha_dma1_all, is_ch0=True, label="beta_DMA0_SRAM4")
            if has_dma1
            else beta_dma_sram4_pool
        )
        beta_dma1_sram4_cyc = (
            rr_two_channel_service_curve(beta_dma_sram4_pool, alpha_dma0_all, is_ch0=False, label="beta_DMA1_SRAM4")
            if has_dma0
            else beta_dma_sram4_pool
        )
    elif profile.dma_arb_mode == "strict_priority":
        # Strict-priority residual service hierarchy: Host > BE > DMA0 > DMA1
        beta_dma0_sram3_cyc = beta_dma_sram3_pool
        beta_dma1_sram3_cyc = (
            leftover_service_curve(beta_dma_sram3_pool, alpha_dma0_all, label="beta_DMA1_SRAM3")
            if has_dma0
            else beta_dma_sram3_pool
        )
        beta_dma0_sram4_cyc = beta_dma_sram4_pool
        beta_dma1_sram4_cyc = (
            leftover_service_curve(beta_dma_sram4_pool, alpha_dma0_all, label="beta_DMA1_SRAM4")
            if has_dma0
            else beta_dma_sram4_pool
        )
    else:
        _validate_dma_arb_mode(profile.dma_arb_mode)
        raise AssertionError("unreachable")

    # v0.4 fair round-robin TX FIFO push bus service curves (FINDING-1 fix: <=1 ready-cycle wait)
    beta_tx_bus = linear_curve(H, rate=1, label="beta_TX_push_bus")
    beta_dma0_tx_rr = rr_two_channel_service_curve(beta_tx_bus, alpha_dma1_tx, is_ch0=True, label="beta_DMA0_tx_rr")
    beta_dma1_tx_rr = rr_two_channel_service_curve(beta_tx_bus, alpha_dma0_tx, is_ch0=False, label="beta_DMA1_tx_rr")

    # 5. Evaluate each thread flow against its exact service curve and FIFO limit
    flow_results: List[FlowAdmissionResult] = []
    violations: List[str] = []
    violation_codes: List[str] = []
    dma_static_guards_ok = True

    # Precompute Host SPI & Byte-Engine shared word-service pools for multi-flow sharing
    host_cpw = profile.host.service_clks_per_word(f_clk)
    host_flow_indices = [i for i, f in enumerate(profile.flows) if f.service_agent == "host"]
    be_flow_indices = [i for i, f in enumerate(profile.flows) if f.service_agent == "be"]

    for idx, fl in enumerate(profile.flows):
        alpha = flow_alphas[idx]
        period_clks = fl.effective_word_period_clks(f_clk)
        dma_base_cyc: Optional[DiscreteCurve] = None

        # Select service curve for this flow
        if fl.service_agent == "dma0":
            base_cyc = beta_dma0_sram3_cyc if fl.sram_sel == 0 else beta_dma0_sram4_cyc
            if (
                eff_hw_rev == "v0.4"
                and profile.dma_arb_mode == "rtl_rr"
                and fl.direction == "tx"
                and dma1_tx_active
            ):
                # v0.4 fair round-robin TX push arbiter (`tx_rr_last`): CH0 & CH1 share the
                # 1-push/clk TX bus fairly (<= 1 ready-cycle wait on ties for both channels).
                base_cyc = min_curves(
                    base_cyc,
                    beta_dma0_tx_rr,
                    label=f"beta_DMA0_tx_v04_sram{3 if fl.sram_sel == 0 else 4}",
                )
            dma_base_cyc = base_cyc
            cpw = DMA_RX_CYCLES_PER_WORD if fl.direction == "rx" else DMA_TX_CYCLES_PER_WORD
            base_lat = DMA_RX_STARTUP_CLKS if fl.direction == "rx" else DMA_TX_STARTUP_CLKS
            beta_words = scale_service_to_words(
                base_cyc,
                cpw,
                startup_clks=base_lat + fl.startup_delay_clks,
                label=f"beta_T{fl.tid}_dma0",
            )
        elif fl.service_agent == "dma1":
            if fl.direction == "tx" and dma0_tx_active:
                if eff_hw_rev == "v0.4" and profile.dma_arb_mode == "rtl_rr":
                    # v0.4 fair round-robin TX push arbiter (`tx_rr_last`, FINDING-1 fix):
                    # CH1 is guaranteed <= 1 ready-cycle wait against CH0 instead of len0 starvation.
                    sram_cyc = beta_dma1_sram3_cyc if fl.sram_sel == 0 else beta_dma1_sram4_cyc
                    base_cyc = min_curves(
                        sram_cyc,
                        beta_dma1_tx_rr,
                        label=f"beta_DMA1_tx_v04_sram{3 if fl.sram_sel == 0 else 4}",
                    )
                else:
                    # v0.3 hardware `ch1_tx_full_eff = tx_fifo_full | {4{ch0_tx_want}}` gives CH0 static
                    # priority over CH1 on the shared TX FIFO push bus on BOTH SRAM #3 and SRAM #4.
                    # Apply strict-priority leftover directly to the bank residual pool (no double subtraction!).
                    bank_pool = beta_dma_sram3_pool if fl.sram_sel == 0 else beta_dma_sram4_pool
                    base_cyc = leftover_service_curve(
                        bank_pool,
                        alpha_dma0_all,
                        label=f"beta_DMA1_tx_sram{3 if fl.sram_sel == 0 else 4}",
                    )
            else:
                base_cyc = beta_dma1_sram3_cyc if fl.sram_sel == 0 else beta_dma1_sram4_cyc
            dma_base_cyc = base_cyc
            cpw = DMA_RX_CYCLES_PER_WORD if fl.direction == "rx" else DMA_TX_CYCLES_PER_WORD
            base_lat = DMA_RX_STARTUP_CLKS if fl.direction == "rx" else DMA_TX_STARTUP_CLKS
            beta_words = scale_service_to_words(
                base_cyc,
                cpw,
                startup_clks=base_lat + fl.startup_delay_clks,
                label=f"beta_T{fl.tid}_dma1",
            )
        elif fl.service_agent == "be":
            be_cpw = max(1, eff_be.loop_clks)
            beta_words = scale_service_to_words(
                beta_be_cyc,
                be_cpw,
                startup_clks=fl.startup_delay_clks,
                first_service_clks=eff_be.first_service_clks,
                label=f"beta_T{fl.tid}_be",
            )
            peer_be = [flow_alphas[j] for j in be_flow_indices if j != idx]
            if peer_be:
                beta_words = leftover_service_curve(
                    beta_words,
                    add_curves(*peer_be, label="alpha_BE_peers"),
                    label=f"beta_T{fl.tid}_be_shared",
                )
        elif fl.service_agent == "host":
            beta_words = scale_service_to_words(
                beta_host_sram3,
                host_cpw,
                startup_clks=FIFO_PUSH_VISIBILITY_CLKS + fl.startup_delay_clks,
                label=f"beta_T{fl.tid}_host",
            )
            peer_host = [flow_alphas[j] for j in host_flow_indices if j != idx]
            if peer_host:
                beta_words = leftover_service_curve(
                    beta_words,
                    add_curves(*peer_host, label="alpha_Host_peers"),
                    label=f"beta_T{fl.tid}_host_shared",
                )
        elif fl.service_agent in ("prefill_only", "none"):
            beta_words = zero_curve(H, label=f"beta_T{fl.tid}_none")
        else:
            raise ValueError(f"Unknown service_agent '{fl.service_agent}' on flow '{fl.name}'")

        # Price periodic code-SRAM steals directly into each thread's effective word service curve
        flow_imem_starved = False
        flow_imem_reason = ""
        if imem_steal_analysis is not None:
            if fl.tid in imem_steal_analysis.starved_threads:
                flow_imem_starved = True
                beta_words = zero_curve(H, label=f"beta_T{fl.tid}_imem_starved")
                starved_ph = list(imem_steal_analysis.starved_phases.get(fl.tid, ()))
                flow_imem_reason = (
                    f"REJECT: code-SRAM steal period p={eff_imem_steal_period} starves T{fl.tid} "
                    f"on wheel {list(imem_steal_analysis.wheel)} (worst_surviving_gap=inf, "
                    f"starved_phases={starved_ph})"
                )
            elif fl.service_agent not in ("prefill_only", "none") and fl.tid in thread_slot_curves:
                beta_words = min_curves(
                    beta_words,
                    thread_slot_curves[fl.tid],
                    label=f"{beta_words.label}_imem_p{eff_imem_steal_period}",
                )

        # Capture uncapped service curve & rate before optional one-shot descriptor length cap
        beta_words_uncapped = beta_words
        uncapped_srv_rate = beta_words.asymptotic_rate
        if fl.max_service_words is not None:
            cap = max(0, int(fl.max_service_words))
            beta_words = DiscreteCurve(
                values=tuple(min(v, cap) for v in beta_words.values),
                asymptotic_rate=0.0,
                label=f"{beta_words.label}_cap{cap}",
            )

        b_max, b_t_star = backlog_bound(alpha, beta_words)
        if flow_imem_starved:
            d_max, d_t_star = None, 0
        elif fl.service_agent in ("prefill_only", "none"):
            d_max, d_t_star = 0, 0
        else:
            d_max, d_t_star = delay_bound(alpha, beta_words)

        arr_rate = alpha.asymptotic_rate
        srv_rate = beta_words.asymptotic_rate
        # Active-window arrival rate (words/clock) even for finite transfers
        active_arr_rate = 1.0 / period_clks if period_clks > 0.0 else arr_rate
        # One-shot service capacity check (e.g. non-wrapping DMA descriptor shorter than thread demand)
        descriptor_short = (fl.max_service_words is not None) and (
            fl.total_words is None or fl.total_words > fl.max_service_words
        )
        # Finite transfers are always asymptotically stable; infinite streams need arr <= srv
        stable = (not flow_imem_starved) and ((fl.total_words is not None) or (arr_rate <= srv_rate + 1e-12))
        # Fail-closed horizon truncation guard: never admit an accumulating finite transfer
        # whose arrival curve was cut off before `total_words` arrived within horizon `H`.
        horizon_truncated = (
            fl.total_words is not None
            and alpha[H] < fl.total_words
            and active_arr_rate > uncapped_srv_rate + 1e-12
        )

        hard_deadline_ok: Optional[bool] = None
        hd_reason = ""
        if fl.direction == "rx":
            safe_thresh = FIFO_SAFE_BACKLOG  # 3 (exact braavos_fifo.v full && pop drop at 4!)
            naive_thresh = FIFO_NAIVE_BACKLOG
            # For a finite pre-sized RX buffer with no active drainer ("none"/"prefill_only"),
            # exact FIFO capacity without simultaneous push&&pop is still capped at FIFO_DEPTH
            # if <=4 total words, or <=3 if concurrent drain can collide at cnt==4.
            if fl.service_agent in ("none", "prefill_only"):
                safe_thresh = FIFO_DEPTH
        else:
            eff_prefill = fl.effective_tx_prefill()
            safe_thresh = eff_prefill if fl.service_agent in ("prefill_only", "none") else max(eff_prefill, FIFO_SAFE_BACKLOG)
            naive_thresh = max(safe_thresh, FIFO_NAIVE_BACKLOG)
            if fl.hard_deadline_tx:
                first_demand = 0 if fl.first_tx_demand_cycle is None else int(fl.first_tx_demand_cycle)
                if first_demand > H:
                    hard_deadline_ok = False
                    hd_reason = (
                        f"REJECT: hard-deadline non-blocking TX first_tx_demand_cycle={first_demand} "
                        f"exceeds evaluation horizon H={H} clks"
                    )
                else:
                    alpha_hd = fl.arrival_curve(H - first_demand + 1, f_clk)
                    demand_cycles: List[int] = []
                    for dt in range(1, H - first_demand + 2):
                        delta_d = alpha_hd[dt] - alpha_hd[dt - 1]
                        if delta_d > 0:
                            demand_cycles.extend([first_demand + dt - 1] * delta_d)
                    push_offset = 0 if fl.service_agent == "be" else FIFO_PUSH_VISIBILITY_CLKS
                    supply_cycles: List[int] = []
                    for t_s in range(1, H + 1):
                        delta_s = beta_words[t_s] - beta_words[t_s - 1]
                        if delta_s > 0:
                            supply_cycles.extend([t_s - push_offset] * delta_s)
                    is_dma_tx = fl.service_agent in ("dma0", "dma1")
                    hd_service_curve = (
                        dma_base_cyc
                        if is_dma_tx
                        else (beta_words_uncapped if fl.service_agent in ("be", "host") else None)
                    )
                    hd_rep = verify_hard_deadline_tx_supply(
                        demand_cycles,
                        supply_cycles,
                        initial_prefill=eff_prefill,
                        fifo_depth=FIFO_DEPTH,
                        skid_words=1 if is_dma_tx else 0,
                        service_curve_cyc=hd_service_curve,
                        startup_delay_clks=fl.startup_delay_clks,
                        max_service_words=fl.max_service_words,
                    )
                    hard_deadline_ok = hd_rep.safe
                    hd_reason = hd_rep.reason

        # Static v0.4 DMA hardware guards:
        # (a) Non-wrapping (wrap=0) bursts must satisfy base + eff_len <= 512 (len==0 encodes 512)
        # (b) pair_mode owns Thread 0/1 RX FIFOs and masks core_dma_rx_flush[1:0]
        dma_oob = False
        dma_oob_reason = ""
        if fl.service_agent in ("dma0", "dma1") and fl.dma_base is not None:
            raw_len = fl.dma_len if fl.dma_len is not None else fl.max_service_words
            if raw_len is not None:
                eff_dma_len = 512 if int(raw_len) == 0 else int(raw_len)
                if (not fl.dma_wrap) and (fl.dma_base + eff_dma_len > 512):
                    dma_oob = True
                    dma_static_guards_ok = False
                    dma_oob_reason = (
                        f"REJECT: {fl.service_agent} non-wrapping (wrap=0) burst "
                        f"base=0x{fl.dma_base:03X} + eff_len={eff_dma_len} (= {fl.dma_base + eff_dma_len}) > 512; "
                        f"overshooting 0x1FF clamps repeated words onto 0x1FF and breaks TXN_HOLD exact address rewind"
                    )
        pair_mode_illegal = bool(
            profile.pair_mode
            and fl.service_agent in ("dma0", "dma1")
            and fl.direction == "rx"
            and fl.tid in (0, 1)
        )
        pair_mode_reason = ""
        if pair_mode_illegal:
            dma_static_guards_ok = False
            pair_mode_reason = (
                f"REJECT: {fl.service_agent} RX DMA on T{fl.tid} is illegal when pair_mode is enabled — "
                f"braavos_pair lockstep comparator owns Thread 0/1 RX FIFOs and masks core_dma_rx_flush[1:0]"
            )

        admitted_flow = (
            (b_max <= safe_thresh)
            and stable
            and (not flow_imem_starved)
            and (not horizon_truncated)
            and (not descriptor_short)
            and (not dma_oob)
            and (not pair_mode_illegal)
            and (hard_deadline_ok is not False)
        )
        naive_false_admit = (
            (not admitted_flow)
            and stable
            and (not flow_imem_starved)
            and (not horizon_truncated)
            and (not descriptor_short)
            and (not dma_oob)
            and (not pair_mode_illegal)
            and (b_max <= naive_thresh)
            and (fl.direction == "rx")
        )

        flow_codes: List[str] = []
        if dma_oob:
            violations.append(f"T{fl.tid} ({fl.name}): {dma_oob_reason}")
            flow_codes.append(RtcViolationCode.DMA_OUT_OF_BOUNDS.value)
        if pair_mode_illegal:
            violations.append(f"T{fl.tid} ({fl.name}): {pair_mode_reason}")
            flow_codes.append(RtcViolationCode.PAIR_MODE_RX_DMA_ILLEGAL.value)

        if admitted_flow:
            hd_tag = ", hard-deadline pre-edge supply verified" if fl.hard_deadline_tx else ""
            reason = f"PASS: B_max={b_max} <= {safe_thresh} (stable, margin={safe_thresh - b_max} words{hd_tag})"
        elif flow_imem_starved:
            reason = flow_imem_reason
            violations.append(f"T{fl.tid} ({fl.name}): {reason}")
            flow_codes.append(RtcViolationCode.IMEM_STEAL_STARVATION.value)
        elif dma_oob:
            reason = dma_oob_reason
        elif pair_mode_illegal:
            reason = pair_mode_reason
        elif descriptor_short:
            demand_desc = "unbounded" if fl.total_words is None else f"{fl.total_words} words"
            reason = (
                f"REJECT: {fl.service_agent} descriptor length ({fl.max_service_words} words) "
                f"is shorter than {fl.direction.upper()} thread demand ({demand_desc}); "
                f"increase DMA len or bound burst <= {fl.max_service_words} "
                f"(note: hardware wrap only wraps SRAM address, dma_issue_rem still halts after len words)"
            )
            violations.append(f"T{fl.tid} ({fl.name}): {reason}")
            flow_codes.append(RtcViolationCode.DMA_DESCRIPTOR_SHORT.value)
        elif horizon_truncated:
            reason = (
                f"REJECT: evaluation horizon H={H} clks covers only {alpha[H]}/{fl.total_words} words "
                f"of accumulating transfer (arr={active_arr_rate * mcps:.3f} > srv={uncapped_srv_rate * mcps:.3f} Mw/s); "
                f"increase horizon_clks for a complete-transfer certificate"
            )
            violations.append(f"T{fl.tid} ({fl.name}): {reason}")
            flow_codes.append(RtcViolationCode.HORIZON_TRUNCATED.value)
        elif not stable and fl.service_agent in ("none", "prefill_only"):
            reason = (
                f"REJECT: unbounded {fl.direction.upper()} stream with no configured reader/feeder "
                f"(arrival {active_arr_rate * mcps:.3f} Mw/s, service=0.000 Mw/s, B_max={b_max} over H={H})"
            )
            violations.append(f"T{fl.tid} ({fl.name}): {reason}")
            flow_codes.append(RtcViolationCode.NO_CONFIGURED_FIFO_SERVICER.value)
        elif not stable:
            reason = (
                f"REJECT: unstable rate (arrival {active_arr_rate * mcps:.3f} Mw/s > "
                f"residual service {srv_rate * mcps:.3f} Mw/s, B_max={b_max} over H={H})"
            )
            violations.append(f"T{fl.tid} ({fl.name}): {reason}")
            flow_codes.append(RtcViolationCode.UNSTABLE_FLOW_RATE.value)
        elif hard_deadline_ok is False:
            reason = hd_reason
            violations.append(f"T{fl.tid} ({fl.name}): {reason}")
            flow_codes.append(RtcViolationCode.HARD_DEADLINE_TX_MISS.value)
        else:
            extra = " [braavos_fifo.v full&&pop drops push at cnt==4!]" if b_max == 4 and fl.direction == "rx" else ""
            reason = f"REJECT: B_max={b_max} > safe limit {safe_thresh} @ t={b_t_star}{extra}"
            violations.append(f"T{fl.tid} ({fl.name}): {reason}")
            flow_codes.append(RtcViolationCode.FIFO_BACKLOG_EXCEEDED.value)

        violation_codes.extend(flow_codes)

        reported_srv_rate = (
            uncapped_srv_rate
            if (fl.max_service_words is not None and fl.total_words is not None and not descriptor_short)
            else srv_rate
        )
        flow_results.append(
            FlowAdmissionResult(
                tid=fl.tid,
                name=fl.name,
                direction=fl.direction,
                service_agent=fl.service_agent,
                sram_sel=fl.sram_sel,
                word_period_clks=period_clks,
                b_max=b_max,
                b_max_t_star=b_t_star,
                safe_threshold=safe_thresh,
                naive_threshold=naive_thresh,
                naive_false_admit=naive_false_admit,
                d_max_clks=d_max,
                d_max_ns=(d_max * clk_ns) if d_max is not None else None,
                d_max_t_star=d_t_star,
                arrival_rate_mwps=active_arr_rate * mcps,
                service_rate_mwps=reported_srv_rate * mcps,
                stable=stable and (not descriptor_short),
                admitted=admitted_flow,
                reason=reason,
                hard_deadline_tx=fl.hard_deadline_tx,
                hard_deadline_ok=hard_deadline_ok,
                violation_codes=tuple(flow_codes),
            )
        )

    # 5b. Whole-wheel code-SRAM steal starvation check (catches starved active threads even with 0 FIFO flows)
    if imem_steal_report is not None and not imem_steal_report.admitted:
        violations.append(imem_steal_report.reason)
        violation_codes.append(RtcViolationCode.IMEM_STEAL_STARVATION.value)

    # 6. CRC0/CRC1 2-unit hardware mutex verification
    crc_report = verify_crc_mutex(profile.crc_claims)
    if not crc_report.admitted:
        violations.extend(crc_report.conflicts)
        violation_codes.extend([RtcViolationCode.CRC_MUTEX_CONFLICT.value] * len(crc_report.conflicts))

    # 6b. Per-FIFO (tid, direction) exclusive-ownership contract check:
    # `braavos_v02_barrel_core.v` muxes Host/BE CSR TX push / RX pop with DMA TX push / RX pop
    # onto a single `eff_tx_push` / `eff_rx_pop` port per thread, so concurrent active agents
    # (e.g. Host SPI + DMA, or DMA0 + DMA1) must never share the same `(tid, direction)` FIFO.
    fifo_owners: Dict[Tuple[int, str], List[ThreadFlowSpec]] = {}
    for fl in profile.flows:
        if fl.service_agent in ("none", "prefill_only"):
            continue
        fifo_owners.setdefault((fl.tid, fl.direction), []).append(fl)
    fifo_ownership_ok = True
    for (tid, direction), owners in sorted(fifo_owners.items()):
        if len(owners) > 1:
            agents = ", ".join(f"{o.service_agent}('{o.name}')" for o in owners)
            agent_set = {o.service_agent for o in owners}
            dma_clobber_note = (
                " (dual-channel same-(tid, direction) sharing causes cross-channel FIFO push/pop & TXN_UNDO flush clobber)"
                if {"dma0", "dma1"}.issubset(agent_set)
                else ""
            )
            fifo_ownership_ok = False
            violations.append(
                f"FIFO ownership conflict on T{tid} {direction.upper()}: concurrent active masters "
                f"[{agents}] violate exclusive (tid, dir) FIFO ownership contract{dma_clobber_note}"
            )
            violation_codes.append(RtcViolationCode.FIFO_OWNERSHIP_CONFLICT.value)

    # 7. Compute active-window SRAM #3 bus utilization across all 4 masters
    def _eff_rate(c: DiscreteCurve) -> float:
        if c.asymptotic_rate > 0.0:
            return c.asymptotic_rate
        if H > 0 and c[H] > 0:
            return float(c[H]) / float(H)
        return 0.0

    host_u = _eff_rate(alpha_host_sram3) * 100.0
    be_u = _eff_rate(alpha_be_sram3) * 100.0
    dma0_u = sum(
        (100.0 / fl.effective_word_period_clks(f_clk))
        for fl in profile.flows
        if fl.service_agent == "dma0" and fl.sram_sel == 0
    )
    dma1_u = sum(
        (100.0 / fl.effective_word_period_clks(f_clk))
        for fl in profile.flows
        if fl.service_agent == "dma1" and fl.sram_sel == 0
    )
    sram3_summary = Sram3BusSummary(
        host_util_pct=host_u,
        be_util_pct=be_u,
        dma0_util_pct=dma0_u,
        dma1_util_pct=dma1_u,
        total_util_pct=host_u + be_u + dma0_u + dma1_u,
        beta_host_rate_mcps=beta_host_sram3.asymptotic_rate * mcps,
        beta_be_rate_mcps=beta_be_cyc.asymptotic_rate * mcps,
        beta_dma0_rate_mcps=beta_dma0_sram3_cyc.asymptotic_rate * mcps,
        beta_dma1_rate_mcps=beta_dma1_sram3_cyc.asymptotic_rate * mcps,
        dma_arb_mode=profile.dma_arb_mode,
    )

    overall_admitted = (len(violations) == 0)
    naive_admitted = (
        crc_report.admitted
        and fifo_ownership_ok
        and dma_static_guards_ok
        and imem_steal_ok
        and all((f.stable and f.b_max <= f.naive_threshold) for f in flow_results)
    )

    return RtcAdmissionReport(
        name=profile.name,
        clock_hz=f_clk,
        horizon_clks=H,
        admitted=overall_admitted,
        naive_admitted=naive_admitted,
        fifo_safe_threshold=FIFO_SAFE_BACKLOG,
        flows=tuple(flow_results),
        sram3_bus=sram3_summary,
        crc_mutex=crc_report,
        violations=tuple(violations),
        hw_rev=eff_hw_rev,
        imem_steal=imem_steal_report,
        violation_codes=tuple(violation_codes),
    )


# =============================================================================
# Seamless Integration Helper for `v02/compiler/backend.py:CompiledProtocol`
# =============================================================================
def _wheel_gaps_for_tid(wheel: Sequence[int], tid: int) -> Tuple[int, int]:
    """Compute exact circular `(d_min, d_max)` slot gap for `tid` on TDM `wheel` (H9).

    Raises `ValueError` if `wheel` is illegal or `tid` does not appear in `wheel`
    (never substitutes a fictitious default gap).
    """
    try:
        from .scheduler import validate_wheel as _vw
    except ImportError:
        import os
        import sys
        repo_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        if repo_root not in sys.path:
            sys.path.insert(0, repo_root)
        from v02.compiler.scheduler import validate_wheel as _vw
    clean_wheel = _vw(wheel, active_tids=(tid,), field_name="wheel")
    positions = [i for i, x in enumerate(clean_wheel) if x == tid]
    wlen = len(clean_wheel)
    gaps: List[int] = []
    for i, pos in enumerate(positions):
        nxt = positions[(i + 1) % len(positions)]
        g = (nxt - pos) if nxt > pos else (wlen - pos + nxt)
        gaps.append(g)
    return min(gaps), max(gaps)


def _estimate_thread_rx_words(
    words32: Sequence[int],
    rx_bits: int,
    autopush: bool,
    start_pc: int = 0,
    max_steps: int = 16384,
) -> Optional[int]:
    """Statically estimate worst-case RX FIFO word pushes for one compiled VLIW thread.

    Returns:
      - `0`    if the thread never pushes or (with `autopush=True`) samples RX bits,
      - `int`  exact/upper-bound finite RX word count for bounded programs (`repeat N`, straight-line),
      - `None` if an unbounded loop produces RX words indefinitely or DFS budget is exhausted (fail-closed).
    """
    n = len(words32)
    if n == 0:
        return 0

    # Fast check: does the thread contain any explicit RX_PUSH or (when autopush) RX sample op?
    has_rx_op = False
    for w in words32:
        rx_op = (int(w) >> 25) & 0x7
        if rx_op == 4 or (autopush and rx_op in (1, 2, 3, 5)):
            has_rx_op = True
            break
    if not has_rx_op:
        return 0

    rx_w = max(1, int(rx_bits))
    steps_used = 0
    max_words = 0
    unbounded = False

    # DFS over abstract state (pc, x_reg, y_reg, rpt_act, rpt_start, rpt_end, rpt_rem, rx_cnt)
    # Path dictionary maps control state -> total RX bit-equivalents pushed/sampled at entry
    # so even 1-bit-per-iteration autopush loops (rx_bits > 1) are detected as unbounded!
    def _dfs(
        pc: int,
        x_reg: int,
        y_reg: int,
        rpt_act: bool,
        rpt_start: int,
        rpt_end: int,
        rpt_rem: int,
        rx_cnt: int,
        words: int,
        rx_progress: int,
        path_progress: Dict[Tuple[int, int, int, bool, int, int, int], int],
    ) -> None:
        nonlocal steps_used, max_words, unbounded
        while not unbounded and 0 <= pc < n:
            if words > max_words:
                max_words = words
            if steps_used >= max_steps:
                # Fail closed whenever DFS exploration truncates before exhausting the thread CFG
                # (e.g. a long leading delay loop preceding an unvisited RX burst).
                unbounded = True
                return
            steps_used += 1

            ctrl_key = (pc, x_reg, y_reg, rpt_act, rpt_start, rpt_end, rpt_rem)
            if ctrl_key in path_progress:
                if rx_progress > path_progress[ctrl_key]:
                    unbounded = True
                return
            path_progress[ctrl_key] = rx_progress

            w = int(words32[pc])
            rx_op = (w >> 25) & 0x7
            flow_op = (w >> 13) & 0xF
            imm = w & 0x3FF

            # Apply RX slot effect
            if rx_op == 4:  # RX_PUSH
                words += 1
                rx_progress += rx_w
                rx_cnt = 0
            elif rx_op == 6:  # RX_CLR
                rx_cnt = 0
            elif rx_op in (1, 2, 3, 5):  # RX_SAMP_*
                rx_cnt += 1
                if autopush:
                    rx_progress += 1
                    if rx_cnt >= rx_w:
                        words += 1
                        rx_cnt = 0

            if words > max_words:
                max_words = words

            # Default sequential next PC (honoring active zero-overhead FLOW_RPT loop)
            def _seq_next() -> Tuple[int, bool, int]:
                if rpt_act and pc == rpt_end:
                    if rpt_rem > 0:
                        return rpt_start, True, rpt_rem - 1
                    return pc + 1, False, 0
                return pc + 1, rpt_act, rpt_rem

            if flow_op == 0xC:  # FLOW_HALT
                return
            elif flow_op == 0x1:  # FLOW_JMP
                pc = imm & 0x7F
                rpt_act = False
                rpt_rem = 0
            elif flow_op == 0x2:  # FLOW_JNZ_X
                if x_reg != 0:
                    x_reg = (x_reg - 1) & 0xFFFF
                    pc = imm & 0x7F
                    rpt_act = False
                    rpt_rem = 0
                else:
                    pc, rpt_act, rpt_rem = _seq_next()
            elif flow_op == 0x3:  # FLOW_JNZ_Y
                if y_reg != 0:
                    y_reg = (y_reg - 1) & 0xFFFF
                    pc = imm & 0x7F
                    rpt_act = False
                    rpt_rem = 0
                else:
                    pc, rpt_act, rpt_rem = _seq_next()
            elif flow_op in (0x4, 0x5):  # FLOW_JPIN / FLOW_JFLAG -> explore both arms
                tgt = imm & 0x7F
                nxt_pc, nxt_ra, nxt_rr = _seq_next()
                _dfs(tgt, x_reg, y_reg, False, 0, 0, 0, rx_cnt, words, rx_progress, dict(path_progress))
                if unbounded:
                    return
                pc, rpt_act, rpt_rem = nxt_pc, nxt_ra, nxt_rr
            elif flow_op == 0x6:  # FLOW_RPT
                blen_m1 = (imm >> 7) & 0x7
                cnt = imm & 0x7F
                if cnt == 0:
                    cnt = x_reg & 0x7F
                rpt_start = pc + 1
                rpt_end = pc + 1 + blen_m1
                rpt_rem = (cnt - 1) if cnt > 1 else 0
                rpt_act = cnt > 0
                pc = pc + 1
            elif flow_op == 0x8:  # FLOW_SET_X
                x_reg = imm
                pc, rpt_act, rpt_rem = _seq_next()
            elif flow_op == 0x9:  # FLOW_SET_Y
                y_reg = imm
                pc, rpt_act, rpt_rem = _seq_next()
            else:
                pc, rpt_act, rpt_rem = _seq_next()

    _dfs(int(start_pc) % n, 0, 0, False, 0, 0, 0, 0, 0, 0, {})
    return None if unbounded else max_words


def _estimate_thread_tx_words(
    words32: Sequence[int],
    tx_bits: int,
    autopull: bool,
    start_pc: int = 0,
    max_steps: int = 16384,
) -> Optional[int]:
    """Statically estimate worst-case TX FIFO word pulls for one compiled VLIW thread.

    Returns:
      - `0`    if the thread never pulls or (with `autopull=True`) shifts TX bits,
      - `int`  exact/upper-bound finite TX word count for bounded programs,
      - `None` if an unbounded loop consumes TX words indefinitely or DFS budget is exhausted (fail-closed).
    """
    n = len(words32)
    if n == 0:
        return 0

    has_tx_op = False
    for w in words32:
        tx_op = (int(w) >> 28) & 0xF
        flow_op = (int(w) >> 13) & 0xF
        if tx_op == 0xC or flow_op == 0xB or (autopull and tx_op in (0x1, 0x3, 0x5)):
            has_tx_op = True
            break
    if not has_tx_op:
        return 0

    tx_w = max(1, int(tx_bits))
    steps_used = 0
    max_words = 0
    unbounded = False

    def _dfs(
        pc: int,
        x_reg: int,
        y_reg: int,
        rpt_act: bool,
        rpt_start: int,
        rpt_end: int,
        rpt_rem: int,
        tx_cnt: int,
        words: int,
        tx_progress: int,
        path_progress: Dict[Tuple[int, int, int, bool, int, int, int], int],
    ) -> None:
        nonlocal steps_used, max_words, unbounded
        while not unbounded and 0 <= pc < n:
            if words > max_words:
                max_words = words
            if steps_used >= max_steps:
                # Fail closed whenever DFS exploration truncates before exhausting the thread CFG
                # (e.g. a long leading delay loop preceding an unvisited TX burst).
                unbounded = True
                return
            steps_used += 1

            ctrl_key = (pc, x_reg, y_reg, rpt_act, rpt_start, rpt_end, rpt_rem)
            if ctrl_key in path_progress:
                if tx_progress > path_progress[ctrl_key]:
                    unbounded = True
                return
            path_progress[ctrl_key] = tx_progress

            w = int(words32[pc])
            tx_op = (w >> 28) & 0xF
            flow_op = (w >> 13) & 0xF
            imm = w & 0x3FF

            # Explicit TX_PULL or FLOW_PULL_WAIT consumes 1 word from TX FIFO
            if tx_op == 0xC or flow_op == 0xB:
                words += 1
                tx_progress += tx_w
                tx_cnt = tx_w
            elif tx_op in (0x1, 0x3, 0x5):  # TX_TSR / TX_TSR_INV / TX_DIFF_SHIFT
                if autopull:
                    if tx_cnt <= 0:
                        words += 1
                        tx_cnt = tx_w
                    tx_cnt -= 1
                    tx_progress += 1
                elif tx_cnt > 0:
                    tx_cnt -= 1

            if words > max_words:
                max_words = words

            def _seq_next() -> Tuple[int, bool, int]:
                if rpt_act and pc == rpt_end:
                    if rpt_rem > 0:
                        return rpt_start, True, rpt_rem - 1
                    return pc + 1, False, 0
                return pc + 1, rpt_act, rpt_rem

            if flow_op == 0xC:  # FLOW_HALT
                return
            elif flow_op == 0x1:  # FLOW_JMP
                pc = imm & 0x7F
                rpt_act = False
                rpt_rem = 0
            elif flow_op == 0x2:  # FLOW_JNZ_X
                if x_reg != 0:
                    x_reg = (x_reg - 1) & 0xFFFF
                    pc = imm & 0x7F
                    rpt_act = False
                    rpt_rem = 0
                else:
                    pc, rpt_act, rpt_rem = _seq_next()
            elif flow_op == 0x3:  # FLOW_JNZ_Y
                if y_reg != 0:
                    y_reg = (y_reg - 1) & 0xFFFF
                    pc = imm & 0x7F
                    rpt_act = False
                    rpt_rem = 0
                else:
                    pc, rpt_act, rpt_rem = _seq_next()
            elif flow_op in (0x4, 0x5):  # FLOW_JPIN / FLOW_JFLAG
                tgt = imm & 0x7F
                nxt_pc, nxt_ra, nxt_rr = _seq_next()
                _dfs(tgt, x_reg, y_reg, False, 0, 0, 0, tx_cnt, words, tx_progress, dict(path_progress))
                if unbounded:
                    return
                pc, rpt_act, rpt_rem = nxt_pc, nxt_ra, nxt_rr
            elif flow_op == 0x6:  # FLOW_RPT
                blen_m1 = (imm >> 7) & 0x7
                cnt = imm & 0x7F
                if cnt == 0:
                    cnt = x_reg & 0x7F
                rpt_start = pc + 1
                rpt_end = pc + 1 + blen_m1
                rpt_rem = (cnt - 1) if cnt > 1 else 0
                rpt_act = cnt > 0
                pc = pc + 1
            elif flow_op == 0x8:  # FLOW_SET_X
                x_reg = imm
                pc, rpt_act, rpt_rem = _seq_next()
            elif flow_op == 0x9:  # FLOW_SET_Y
                y_reg = imm
                pc, rpt_act, rpt_rem = _seq_next()
            else:
                pc, rpt_act, rpt_rem = _seq_next()

    _dfs(int(start_pc) % n, 0, 0, False, 0, 0, 0, 0, 0, 0, {})
    return None if unbounded else max_words


def analyze_compiled_protocol(
    comp: Any,
    sram3_profile: Optional[Sram3WorkloadProfile] = None,
    *,
    horizon_clks: int = 2048,
    host_profile: Optional[HostSpiTrafficProfile] = None,
    be_profile: Optional[ByteEngineProfile] = None,
    dma_arb_mode: str = "rtl_rr",
    hw_rev: Optional[str] = None,
    pair_mode: Optional[bool] = None,
    extra_flows: Sequence[ThreadFlowSpec] = (),
    rx_burst_words: Optional[int] = None,
    tx_burst_words: Optional[int] = None,
    imem_steal_period: Optional[int] = None,
) -> RtcAdmissionReport:
    """Drop-in RTC admission verifier for any `CompiledProtocol` from `v02/compiler/`.

    Extracts:
      - Exact TDM wheel circular gap jitter `(d_min, d_max)` per thread
      - Per-thread word width `W` from `T_SHIFT` (`[3:0]+1` TX, `[7:4]+1` RX)
      - Per-thread achieved bitrates from `comp.timing_reports` (fallback: `step_clks`)
      - ALL autonomous DMA CH0/CH1 descriptors from `comp.dmas` (preserving duplicate claims so
        same-FIFO ownership conflicts are never masked, enforcing `wrap=0` `base + eff_len <= 512`
        bounds, and capping one-shot service at `len`)
      - `pair_compare` lockstep mode (`comp.pair_compare & 1`) so RX DMA on T0/T1 fails closed
      - Independent Byte-Engine consumer/producer bindings (never masked by DMA `if/elif`)
      - Hardware CRC0/CRC1 unit claims from `comp.crcs` (`cfg[6]`, `cfg[8:7]`, `cfg[9]`)
      - Static RX & TX word production/consumption counts (`_estimate_thread_rx_words` /
        `_estimate_thread_tx_words`) so unbacked bursts `> 4` words, short one-shot DMA
        descriptors (`demand > len`), and unbounded loops fail closed
      - Optional Host SPI and Byte-Engine contention overlays from `sram3_profile` or kwargs
    """
    clock_hz = _validate_positive_finite_float(getattr(comp, "clock_hz", DEFAULT_CLOCK_HZ), "clock_hz")
    horizon_clks = _validate_positive_int(horizon_clks, "horizon_clks")
    if rx_burst_words is not None:
        rx_burst_words = _validate_nonneg_int(rx_burst_words, "rx_burst_words")
    if tx_burst_words is not None:
        tx_burst_words = _validate_nonneg_int(tx_burst_words, "tx_burst_words")
    threads = getattr(comp, "threads", {})
    raw_wheel = getattr(comp, "wheel", [0, 1, 2, 3])
    try:
        from .scheduler import validate_wheel as _vw
    except ImportError:
        import os
        import sys
        repo_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        if repo_root not in sys.path:
            sys.path.insert(0, repo_root)
        from v02.compiler.scheduler import validate_wheel as _vw
    active_thread_ids = sorted(threads.keys()) if isinstance(threads, dict) else []
    wheel = _vw(raw_wheel, active_tids=active_thread_ids, field_name="wheel")
    timing_reports = getattr(comp, "timing_reports", [])
    dmas = getattr(comp, "dmas", [])
    crcs = getattr(comp, "crcs", [])
    name = str(getattr(comp, "name", "compiled_protocol"))

    # Map tid -> fastest achieved bitrate from timing_reports
    tid_bitrate: Dict[int, float] = {}
    for tr in timing_reports:
        tid = int(tr.tid)
        hz = float(tr.achieved_hz)
        if math.isfinite(hz) and hz > 0.0:
            tid_bitrate[tid] = max(tid_bitrate.get(tid, 0.0), hz)

    # Map (tid, dir) -> LIST of ALL DMA entries (never overwrite conflicting channels!)
    dma_by_key: Dict[Tuple[int, str], List[Dict[str, Any]]] = {}
    for dm in dmas:
        ctrl_raw = dm.get("ctrl", 0)
        ctrl = int(ctrl_raw, 0) if isinstance(ctrl_raw, str) else int(ctrl_raw)
        ch = int(dm.get("channel", 0))
        d_dir = "rx" if ((ctrl >> 2) & 1) else "tx"
        d_tid = (ctrl >> 3) & 0x3
        d_sram = (ctrl >> 5) & 1
        d_wrap = bool((ctrl >> 6) & 1)
        d_base = _validate_nonneg_int(dm.get("base", 0), "dma base")
        if d_base > 511:
            raise ValueError(f"dma base must be in [0, 511], got {d_base}")
        d_len_raw = _validate_nonneg_int(dm.get("length", 64), "dma length")
        if d_len_raw > 512:
            raise ValueError(f"dma length must be in [0, 512] (0 encodes 512), got {d_len_raw}")
        d_len = 512 if d_len_raw == 0 else d_len_raw
        dma_by_key.setdefault((d_tid, d_dir), []).append(
            {
                "channel": ch,
                "sram_sel": d_sram,
                "wrap": d_wrap,
                "base": d_base,
                "raw_length": d_len_raw,
                "length": d_len,
                "name": str(dm.get("name", f"dma{ch}")),
            }
        )

    # Resolve Host SPI & Byte-Engine profiles
    eff_host = (
        host_profile
        if host_profile is not None
        else (sram3_profile.host if sram3_profile is not None else HostSpiTrafficProfile())
    )
    eff_be = (
        be_profile
        if be_profile is not None
        else (sram3_profile.byte_engine if sram3_profile is not None else ByteEngineProfile())
    )
    _validate_dma_arb_mode(dma_arb_mode)
    eff_arb = _validate_dma_arb_mode(
        sram3_profile.dma_arb_mode if sram3_profile is not None else dma_arb_mode
    )
    eff_horizon = _validate_positive_int(
        sram3_profile.horizon_clks if sram3_profile is not None else horizon_clks,
        "horizon_clks",
    )

    # Build ThreadFlowSpec list from compiled threads + ALL DMA & BE bindings (no silent masking!)
    flows: List[ThreadFlowSpec] = []
    for tid, tb in sorted(threads.items()):
        d_min, d_max = _wheel_gaps_for_tid(wheel, tid)
        shift = int(getattr(tb, "shift", 0))
        tx_bits = (shift & 0xF) + 1
        rx_bits = ((shift >> 4) & 0xF) + 1
        autopull = bool((shift >> 9) & 1)
        autopush = bool((shift >> 10) & 1)
        step_clks = max(1, int(getattr(tb, "step_clks", d_max * (1 + int(getattr(tb, "div", 0))))))
        role = str(getattr(tb, "role", f"thread_{tid}"))
        words32 = getattr(tb, "words32", ())
        start_pc = int(getattr(tb, "start_pc", 0))
        est_rx_words = _estimate_thread_rx_words(words32, rx_bits, autopush, start_pc=start_pc)
        est_tx_words = _estimate_thread_tx_words(words32, tx_bits, autopull, start_pc=start_pc)

        # Determine bit period in clocks
        if tid in tid_bitrate and tid_bitrate[tid] > 0.0:
            bit_hz = tid_bitrate[tid]
        else:
            # Conservative estimate from thread step_clks
            bit_hz = clock_hz / float(step_clks)

        # --- RX flows: emit EVERY active master independently so ownership conflicts are caught ---
        rx_dmas = dma_by_key.get((tid, "rx"), [])
        eff_rx_demand = rx_burst_words if rx_burst_words is not None else est_rx_words
        for dm in rx_dmas:
            flows.append(
                ThreadFlowSpec(
                    tid=tid,
                    name=f"{role}_rx_{dm['name']}",
                    direction="rx",
                    word_bits=rx_bits,
                    bitrate_hz=bit_hz,
                    total_words=eff_rx_demand,
                    wheel_d_min=d_min,
                    wheel_d_max=d_max,
                    service_agent=f"dma{dm['channel']}",
                    sram_sel=dm["sram_sel"],
                    max_service_words=dm["length"],
                    dma_base=dm["base"],
                    dma_len=dm["raw_length"],
                    dma_wrap=dm["wrap"],
                )
            )
        be_claims_rx = (
            eff_be.active
            and eff_be.mode == "fifo_consumer"
            and eff_be.serviced_tid == tid
            and eff_be.serviced_dir == "rx"
        )
        if be_claims_rx:
            flows.append(
                ThreadFlowSpec(
                    tid=tid,
                    name=f"{role}_rx_be",
                    direction="rx",
                    word_bits=rx_bits,
                    bitrate_hz=bit_hz,
                    total_words=eff_rx_demand,
                    wheel_d_min=d_min,
                    wheel_d_max=d_max,
                    service_agent="be",
                    sram_sel=0,
                )
            )
        if not rx_dmas and not be_claims_rx and (est_rx_words is None or est_rx_words > 0):
            # Unbound RX producer (autopush or explicit RX_PUSH):
            # If Host SPI is active, check against shared Host SPI drain rate; otherwise model exact
            # no-reader accumulation (admits finite bursts <= 4 words, rejects > 4 or unbounded!).
            flows.append(
                ThreadFlowSpec(
                    tid=tid,
                    name=f"{role}_rx",
                    direction="rx",
                    word_bits=rx_bits,
                    bitrate_hz=bit_hz,
                    total_words=eff_rx_demand,
                    wheel_d_min=d_min,
                    wheel_d_max=d_max,
                    service_agent="host" if eff_host.active else "none",
                    sram_sel=0,
                )
            )

        # --- TX flows: emit EVERY active master independently so ownership conflicts are caught ---
        tx_dmas = dma_by_key.get((tid, "tx"), [])
        eff_tx_demand = tx_burst_words if tx_burst_words is not None else est_tx_words
        for dm in tx_dmas:
            flows.append(
                ThreadFlowSpec(
                    tid=tid,
                    name=f"{role}_tx_{dm['name']}",
                    direction="tx",
                    word_bits=tx_bits,
                    bitrate_hz=bit_hz,
                    total_words=eff_tx_demand,
                    wheel_d_min=d_min,
                    wheel_d_max=d_max,
                    service_agent=f"dma{dm['channel']}",
                    sram_sel=dm["sram_sel"],
                    prefill_words=FIFO_SAFE_BACKLOG,
                    max_service_words=dm["length"],
                    dma_base=dm["base"],
                    dma_len=dm["raw_length"],
                    dma_wrap=dm["wrap"],
                )
            )
        be_claims_tx = (
            eff_be.active
            and eff_be.mode == "fifo_producer"
            and eff_be.serviced_tid == tid
            and eff_be.serviced_dir == "tx"
        )
        if be_claims_tx:
            flows.append(
                ThreadFlowSpec(
                    tid=tid,
                    name=f"{role}_tx_be",
                    direction="tx",
                    word_bits=tx_bits,
                    bitrate_hz=bit_hz,
                    total_words=eff_tx_demand,
                    wheel_d_min=d_min,
                    wheel_d_max=d_max,
                    service_agent="be",
                    sram_sel=0,
                    prefill_words=FIFO_SAFE_BACKLOG,
                )
            )
        if not tx_dmas and not be_claims_tx and (est_tx_words is None or est_tx_words > 0):
            # Unbound TX consumer: admit finite prefill <= 4 words without feeder;
            # reject > 4 words or unbounded TX loops unless Host SPI (or explicit tx_burst_words <= 4) backs it.
            flows.append(
                ThreadFlowSpec(
                    tid=tid,
                    name=f"{role}_tx",
                    direction="tx",
                    word_bits=tx_bits,
                    bitrate_hz=bit_hz,
                    total_words=eff_tx_demand,
                    wheel_d_min=d_min,
                    wheel_d_max=d_max,
                    service_agent="host" if eff_host.active else "prefill_only",
                    sram_sel=0,
                    prefill_words=FIFO_DEPTH,
                )
            )

    if sram3_profile is not None and sram3_profile.flows:
        flows.extend(sram3_profile.flows)
    if extra_flows:
        flows.extend(extra_flows)

    # Extract CRC claims from `comp.crcs` = [(crc_idx, cfg, poly, init), ...]
    crc_claims: List[CrcClaim] = []
    for row in crcs:
        cidx = int(row[0])
        cfg = int(row[1])
        tap_en = bool((cfg >> 6) & 1)
        eng = (cfg >> 7) & 0x3
        dir_rx = bool((cfg >> 9) & 1)
        if tap_en:
            crc_claims.append(
                CrcClaim(
                    crc_idx=cidx,
                    tid=eng,
                    direction="rx" if dir_rx else "tx",
                    name=f"CRC{cidx}_T{eng}_{'rx' if dir_rx else 'tx'}",
                )
            )
    if sram3_profile is not None and sram3_profile.crc_claims:
        crc_claims.extend(sram3_profile.crc_claims)

    eff_hw_rev = (
        hw_rev
        if hw_rev is not None
        else (sram3_profile.hw_rev if sram3_profile is not None else "v0.3")
    )
    pair_ctrl_raw = getattr(comp, "pair_compare", None)
    comp_pair_mode = bool(pair_ctrl_raw is not None and (int(pair_ctrl_raw) & 1))
    eff_pair_mode = (
        bool(pair_mode)
        if pair_mode is not None
        else bool(comp_pair_mode or (sram3_profile.pair_mode if sram3_profile is not None else False))
    )
    eff_imem_steal_period = (
        imem_steal_period
        if imem_steal_period is not None
        else (sram3_profile.imem_steal_period if sram3_profile is not None else None)
    )
    eff_active_threads = (
        tuple(sorted(int(t) for t in threads.keys()))
        if threads
        else (sram3_profile.active_threads if sram3_profile is not None else None)
    )
    merged_profile = Sram3WorkloadProfile(
        name=name,
        clock_hz=clock_hz,
        horizon_clks=eff_horizon,
        host=eff_host,
        byte_engine=eff_be,
        flows=tuple(flows),
        crc_claims=tuple(crc_claims),
        la_sram4_burst_clks=sram3_profile.la_sram4_burst_clks if sram3_profile is not None else 0,
        la_sram4_period_clks=sram3_profile.la_sram4_period_clks if sram3_profile is not None else None,
        dma_arb_mode=eff_arb,
        hw_rev=eff_hw_rev,
        pair_mode=eff_pair_mode,
        wheel=tuple(wheel) if wheel else None,
        imem_steal_period=eff_imem_steal_period,
        active_threads=eff_active_threads,
    )
    return evaluate_rtc_admission(merged_profile)


# =============================================================================
# Showcase Workload Certificate Builders (BRAAVOS v0.3 Multi-Protocol Profiles)
# =============================================================================
def build_showcase_profiles() -> Dict[str, Sram3WorkloadProfile]:
    """Build exact RTC workload profiles for the 4 BRAAVOS v0.3 showcase deployments."""
    return {
        # 1. 15.250 Mbps 4-Thread Simultaneous Overlap (TEST 11):
        #    T0: UART 1.500 Mbps (10b/byte = 400 clks/word) via DMA CH0 SRAM #3
        #    T1: Full-Duplex SPI 1.875 MHz (3.75 Mbps, 16b = 512 clks/word), 4w prefilled
        #    T2: IEEE 802.3 MDIO 2.500 MHz (16b = 384 clks/word) via DMA CH1 SRAM #3
        #    T3: NASDAQ OUCH/ITCH Risk-Filter 7.500 Mbps (4b nibble bus, 16b word = 128 clks/w)
        "overlap_4thr_15p25mbps": Sram3WorkloadProfile(
            name="15.250 Mbps 4-Thread Simultaneous Overlap (UART+SPI+MDIO+OUCH)",
            clock_hz=DEFAULT_CLOCK_HZ,
            horizon_clks=4096,
            host=HostSpiTrafficProfile(active=False),
            byte_engine=ByteEngineProfile(active=False),
            flows=(
                ThreadFlowSpec(
                    tid=0, name="uart_tx_1p5mbps", direction="tx",
                    word_bits=8, word_period_clks=400.0, total_words=8,
                    wheel_d_min=4, wheel_d_max=4, service_agent="dma0", sram_sel=0, prefill_words=3,
                ),
                ThreadFlowSpec(
                    tid=1, name="spi_fd_tx_1p875mhz", direction="tx",
                    word_bits=16, word_period_clks=512.0, total_words=4,
                    wheel_d_min=4, wheel_d_max=4, service_agent="prefill_only", sram_sel=0, prefill_words=4,
                ),
                ThreadFlowSpec(
                    tid=1, name="spi_fd_rx_1p875mhz", direction="rx",
                    word_bits=16, word_period_clks=512.0, total_words=4,
                    wheel_d_min=4, wheel_d_max=4, service_agent="prefill_only", sram_sel=0,
                ),
                ThreadFlowSpec(
                    tid=2, name="mdio_tx_2p5mhz", direction="tx",
                    word_bits=16, word_period_clks=384.0, total_words=6,
                    wheel_d_min=4, wheel_d_max=4, service_agent="dma1", sram_sel=0, prefill_words=3,
                ),
                ThreadFlowSpec(
                    tid=3, name="ouch_risk_rx_7p5mbps", direction="rx",
                    word_bits=16, word_period_clks=128.0, total_words=4,
                    wheel_d_min=4, wheel_d_max=4, service_agent="prefill_only", sram_sel=0,
                ),
            ),
            dma_arb_mode="rtl_rr",
        ),
        # 2. DMX512 Dual-Channel Autonomous DMA (TEST 2):
        #    250.0 kbaud 8N2 = 11 bits * 240 clks/bit = 2,640 clks/slot
        #    T0 TX fed by DMA CH0 (SRAM #3, 25 slots); T1 RX drained by DMA CH1 (SRAM #4, 25 slots)
        "dmx512_dual_ch_dma": Sram3WorkloadProfile(
            name="DMX512-A 250.0 kbaud 8N2 Dual-Ch Autonomous DMA (SRAM#3 + SRAM#4)",
            clock_hz=DEFAULT_CLOCK_HZ,
            horizon_clks=4096,
            host=HostSpiTrafficProfile(active=False),
            byte_engine=ByteEngineProfile(active=False),
            flows=(
                ThreadFlowSpec(
                    tid=0, name="dmx512_tx_250k", direction="tx",
                    word_bits=8, word_period_clks=2640.0, total_words=25,
                    wheel_d_min=4, wheel_d_max=4, service_agent="dma0", sram_sel=0, prefill_words=3,
                ),
                ThreadFlowSpec(
                    tid=1, name="dmx512_rx_250k", direction="rx",
                    word_bits=8, word_period_clks=2640.0, total_words=25,
                    wheel_d_min=4, wheel_d_max=4, service_agent="dma1", sram_sel=1,
                ),
            ),
            dma_arb_mode="rtl_rr",
        ),
        # 3. 8b/10b 5.00 Mbps On-Chip Byte-Engine Decoder (TEST 10):
        #    10-bit symbols @ 5.00 Mbps = 120 clks/symbol; Byte-Engine decodes via SRAM #3 LUTs
        #    in 106 clks/symbol (< 120 clks/symbol -> B_max = 1 <= 3, zero backlog accumulation!)
        "line8b10b_5mbps_be_decoder": Sram3WorkloadProfile(
            name="8b/10b 5.00 Mbps On-Chip Byte-Engine Decoder (106 < 120 clks/sym)",
            clock_hz=DEFAULT_CLOCK_HZ,
            horizon_clks=2048,
            host=HostSpiTrafficProfile(active=False),
            byte_engine=ByteEngineProfile(
                active=True,
                mode="fifo_consumer",
                serviced_tid=1,
                serviced_dir="rx",
                loop_clks=106,
                # 17 instructions (1 waitev, 1 in, 2 ld, 1 st, 12 alu/br = 20 SRAM#3 cycles / 106 clks)
                sram3_offsets=(0, 6, 14, 19, 24, 29, 34, 36, 42, 47, 52, 57, 62, 67, 72, 74, 80, 85, 90, 96),
                first_service_clks=6,
            ),
            flows=(
                ThreadFlowSpec(
                    tid=1, name="rx_8b10b_5mbps", direction="rx",
                    word_bits=10, bitrate_hz=5_000_000.0, total_words=None,
                    wheel_d_min=4, wheel_d_max=4, service_agent="be", sram_sel=0,
                ),
            ),
            dma_arb_mode="rtl_rr",
        ),
        # 4. 10BASE-T Ethernet Full-Duplex + DMA0 RX + Dual CRC0/CRC1 (with Host SPI polling!):
        #    10.00 Mbps on 3-slot wheel [0, 1, 2] (d_min=d_max=3), 16-bit words = 96 clks/word
        #    DMA CH0 drains RX FIFO -> SRAM #3, DMA CH1 feeds TX FIFO <- SRAM #3, Host SPI active!
        "eth_10baset_fd_dma0_rx": Sram3WorkloadProfile(
            name="10BASE-T 10.00 Mbps Full-Duplex + DMA0 RX + DMA1 TX + Dual CRC32 + Host SPI",
            clock_hz=DEFAULT_CLOCK_HZ,
            horizon_clks=2048,
            host=HostSpiTrafficProfile(active=True, spi_half_clks=2, targets_sram3=True),
            byte_engine=ByteEngineProfile(active=False),
            flows=(
                ThreadFlowSpec(
                    tid=1, name="eth_10baset_rx", direction="rx",
                    word_bits=16, bitrate_hz=10_000_000.0, total_words=None,
                    wheel_d_min=3, wheel_d_max=3, service_agent="dma0", sram_sel=0,
                ),
                ThreadFlowSpec(
                    tid=0, name="eth_10baset_tx", direction="tx",
                    word_bits=16, bitrate_hz=10_000_000.0, total_words=None,
                    wheel_d_min=3, wheel_d_max=3, service_agent="dma1", sram_sel=0, prefill_words=3,
                ),
            ),
            crc_claims=(
                CrcClaim(crc_idx=0, tid=0, direction="tx", name="IEEE802.3_TX_CRC32"),
                CrcClaim(crc_idx=1, tid=1, direction="rx", name="IEEE802.3_RX_CRC32"),
            ),
            dma_arb_mode="rtl_rr",
        ),
    }


__all__ = [
    "BE_ALU_CLKS",
    "BE_ALU_SRAM_CYC",
    "BE_IN_CLKS",
    "BE_IN_SRAM_CYC",
    "BE_LD_CLKS",
    "BE_LD_SRAM_CYC",
    "BE_LD_SRAM_OFFSETS",
    "BE_OUT_CLKS",
    "BE_OUT_SRAM_CYC",
    "BE_ST_CLKS",
    "BE_ST_SRAM_CYC",
    "BE_ST_SRAM_OFFSETS",
    "BE_WAITEV_CLKS",
    "BE_WAITEV_SRAM_CYC",
    "ByteEngineProfile",
    "CrcClaim",
    "CrcMutexReport",
    "DEFAULT_CLOCK_HZ",
    "DEFAULT_HOST_SPI_HALF_CLKS",
    "DEFAULT_HOST_SPI_HZ",
    "DMA_RX_CYCLES_PER_WORD",
    "DMA_RX_STARTUP_CLKS",
    "DMA_TX_CYCLES_PER_WORD",
    "DMA_TX_STARTUP_CLKS",
    "DiscreteCurve",
    "FIFO_DEPTH",
    "FIFO_NAIVE_BACKLOG",
    "FIFO_PUSH_VISIBILITY_CLKS",
    "FIFO_SAFE_BACKLOG",
    "FlowAdmissionResult",
    "HardDeadlineTxSupplyReport",
    "HostSpiTrafficProfile",
    "MAX_BOARD_HOST_SPI_HZ",
    "NUM_CRC_UNITS",
    "NUM_DMA_CHANNELS",
    "NUM_THREADS",
    "RtcAdmissionReport",
    "RtcViolationCode",
    "Sram3BusSummary",
    "Sram3WorkloadProfile",
    "ThreadFlowSpec",
    "VALID_DMA_ARB_MODES",
    "add_curves",
    "analyze_compiled_protocol",
    "backlog_bound",
    "build_showcase_profiles",
    "burst_blocker_arrival_curve",
    "delay_bound",
    "evaluate_rtc_admission",
    "leftover_service_curve",
    "linear_curve",
    "min_curves",
    "periodic_pattern_arrival_curve",
    "pjd_arrival_curve",
    "rr_two_channel_service_curve",
    "scale_service_to_words",
    "verify_crc_mutex",
    "verify_hard_deadline_tx_supply",
    "zero_curve",
]
