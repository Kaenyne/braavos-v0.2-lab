#!/usr/bin/env python3
"""BRAAVOS v0.4.1 Top-4 Compiler & Timing-Certificate Upgrade Verification Suite.

Verifies and produces the quantitative proof receipt
`v02/verif/results/v041_compiler_wheel_and_pwm_proof.json` for 3 major compiler &
timing-certificate upgrades:

  1. Interference-Aware TDM Wheel Gap Analysis & RTC Integration:
     - `analyze_wheel_under_code_steals(wheel, steal_period)` exact worst-case
       circular slot gap across all initial phases `0..steal_period-1` (`None`/`inf`
       when any active thread is starved).
     - `solve_interference_tolerant_wheel(active_threads, steal_period, max_len=8)`
       minimizing `(worst_surviving_gap, nominal_max_gap, len)`: proves `[0,1,2,3]`
       starves (`inf`) at `steal_period=4` while `[0,1,2,3,1,0,3,2]` achieves
       `(worst=8, nominal=5, len=8)`, and preserves `[0,1,2,3]` when `steal_period=None`.
     - `imem_steal_period: Optional[int] = None` wired into `rtc_admission.py`,
       explicitly pricing periodic code-SRAM traffic into thread service curves and
       rejecting starved wheels.

  2. Cumulative 8-Bit Fractional-Remainder Pulse Scheduler & Prefix Certificate:
     - `CumulativePulseScheduler` supporting unlike `(t0_hi_ns, t0_lo_ns)` and
       `(t1_hi_ns, t1_lo_ns)` duration pairs (PWM & PPM) on the 60 MHz (`16.667 ns`)
       single-edge grid.
     - `certify_cumulative_pulse_schedule` formal O(L^2) prefix-state verifier over
       ALL `(i, j)` counts of `1`-bits up to frame length `L`, certifying strict edge
       ordering and global worst-case edge error `<= 0.4 * min_feature` across nominal
       AND `45%–55%` duty/jitter margins.
     - 40-case benchmark of slow & fast asymmetric PWM/PPM specifications comparing
       cumulative Q.8 fractional scheduling against naive independent interval rounding.
     - Live `v0.4.1` RTL (`iverilog` + `vvp` against `tt_um_lucasew0_braavos_v02` +
       IHP behavioral SRAM macros) simulation of compiled PWM & PPM frames confirming
       exact wire-pin edge tolerances.

  3. Enforceable Timing Certificate + One-Clock-Too-Tight Rejection Proof:
     - `verify_boundary_certificate_pair()` proving tight protocols pass admission at
       their exact legal deadline `L` AND are rejected at `L - 1` clocks with exact
       failing path, worst slot gap, and requested-vs-achieved bounds.
     - Live `v0.4.1` RTL confirmation that the admitted build meets its deadline on
       wire pins while forcing the 1-clock-too-tight build misses by `+1` clock.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import re
import shutil
import statistics
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

import pytest

_COMPILER_DIR = Path(__file__).resolve().parent
_V02_DIR = _COMPILER_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_EXAMPLES_DIR = _COMPILER_DIR / "examples"
_PROOF_JSON_PATH = _V02_DIR / "verif" / "results" / "v041_compiler_wheel_and_pwm_proof.json"


def _require_rtl_simulators() -> None:
    """Require iverilog/vvp; fail closed in CI or release runs, skip only on minimal dev setups."""
    if shutil.which("iverilog") and shutil.which("vvp"):
        return
    strict = os.environ.get("CI", "").strip().lower() in ("1", "true", "yes") or (
        os.environ.get("BRAAVOS_REQUIRE_RTL", "").strip().lower() in ("1", "true", "yes")
    )
    msg = "iverilog/vvp not installed"
    if strict:
        pytest.fail(f"FAIL-CLOSED (release/CI requires RTL simulator): {msg}")
    pytest.skip(msg)

for _p in (str(_REPO_ROOT), str(_SW_DIR), str(_COMPILER_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from v02.compiler import (  # noqa: E402
    CumulativePulseScheduler,
    analyze_wheel_under_code_steals,
    certify_cumulative_pulse_schedule,
    certify_independent_pulse_schedule,
    compile_protocol,
    solve_interference_tolerant_wheel,
    verify_boundary_certificate_pair,
)
from v02.compiler import rtc_admission as RTC  # noqa: E402
from test_superopt import run_compiled_on_live_rtl  # noqa: E402


# =============================================================================
# 40-Case Slow & Fast Asymmetric PWM / PPM Benchmark Suite
# =============================================================================
def build_40_case_pulse_benchmark() -> List[Dict[str, Any]]:
    """Return 40 diverse slow & fast asymmetric PWM, PPM, and 4-unlike pulse specs.

    Every specification targets the 60 MHz (`16.6667 ns`) single-edge grid with
    non-integer clock durations covering:
      - 10 fast asymmetric PWM specs (`min_feature` 45–130 ns, `L=24` or `L=32`)
      - 10 fast asymmetric PPM specs (`min_feature` 48–140 ns, `L=24` or `L=32`)
      - 10 slow asymmetric PWM specs (`min_feature` 260–1450 ns, `L=24` or `L=32`)
      - 10 slow asymmetric PPM & 4-unlike specs (`min_feature` 310–5600 ns, `L=24` or `L=32`)
    """
    specs: List[Tuple[str, str, float, float, float, float, int]] = [
        # --- 10 Fast Asymmetric PWM (equal symbol period T0 == T1, non-integer 60 MHz clks) ---
        ("fast_pwm_01_45ns",  "fast_pwm", 45.0,  95.0,  95.0,  45.0,  24),
        ("fast_pwm_02_52ns",  "fast_pwm", 52.0,  104.0, 104.0, 52.0,  24),
        ("fast_pwm_03_58ns",  "fast_pwm", 58.0,  118.0, 118.0, 58.0,  32),
        ("fast_pwm_04_63ns",  "fast_pwm", 63.0,  127.0, 127.0, 63.0,  24),
        ("fast_pwm_05_72ns",  "fast_pwm", 72.0,  138.0, 138.0, 72.0,  32),
        ("fast_pwm_06_78ns",  "fast_pwm", 78.0,  164.0, 164.0, 78.0,  24),
        ("fast_pwm_07_87ns",  "fast_pwm", 87.0,  173.0, 173.0, 87.0,  32),
        ("fast_pwm_08_94ns",  "fast_pwm", 94.0,  181.0, 181.0, 94.0,  24),
        ("fast_pwm_09_108ns", "fast_pwm", 108.0, 202.0, 202.0, 108.0, 32),
        ("fast_pwm_10_122ns", "fast_pwm", 122.0, 236.0, 236.0, 122.0, 32),
        # --- 10 Fast Asymmetric PPM (equal mark, unlike space -> T0 != T1) ---
        ("fast_ppm_01_48ns",  "fast_ppm", 48.0,  76.0,  48.0,  142.0, 24),
        ("fast_ppm_02_54ns",  "fast_ppm", 54.0,  89.0,  54.0,  171.0, 24),
        ("fast_ppm_03_61ns",  "fast_ppm", 61.0,  93.0,  61.0,  185.0, 32),
        ("fast_ppm_04_68ns",  "fast_ppm", 68.0,  106.0, 68.0,  204.0, 24),
        ("fast_ppm_05_74ns",  "fast_ppm", 74.0,  112.0, 74.0,  218.0, 32),
        ("fast_ppm_06_82ns",  "fast_ppm", 82.0,  126.0, 82.0,  242.0, 24),
        ("fast_ppm_07_88ns",  "fast_ppm", 88.0,  118.0, 88.0,  222.0, 32),
        ("fast_ppm_08_96ns",  "fast_ppm", 96.0,  142.0, 96.0,  276.0, 24),
        ("fast_ppm_09_112ns", "fast_ppm", 112.0, 162.0, 112.0, 314.0, 32),
        ("fast_ppm_10_128ns", "fast_ppm", 128.0, 186.0, 128.0, 358.0, 32),
        # --- 10 Slow Asymmetric PWM (LED / sensor / bus pulse widths) ---
        ("slow_pwm_01_260ns",  "slow_pwm", 260.0,  512.0,  512.0,  260.0,  24),
        ("slow_pwm_02_295ns",  "slow_pwm", 295.0,  615.0,  615.0,  295.0,  24),
        ("slow_pwm_03_340ns",  "slow_pwm", 340.0,  685.0,  690.0,  335.0,  32),
        ("slow_pwm_04_375ns",  "slow_pwm", 375.0,  815.0,  775.0,  415.0,  24),
        ("slow_pwm_05_425ns",  "slow_pwm", 425.0,  865.0,  865.0,  425.0,  32),
        ("slow_pwm_06_472ns",  "slow_pwm", 472.0,  936.0,  936.0,  472.0,  32),
        ("slow_pwm_07_540ns",  "slow_pwm", 540.0,  1122.0, 1090.0, 572.0,  32),
        ("slow_pwm_08_625ns",  "slow_pwm", 625.0,  1285.0, 1285.0, 625.0,  32),
        ("slow_pwm_09_810ns",  "slow_pwm", 810.0,  1632.0, 1632.0, 810.0,  32),
        ("slow_pwm_10_1140ns", "slow_pwm", 1140.0, 2288.0, 2288.0, 1140.0, 32),
        # --- 10 Slow Asymmetric PPM & 4-Unlike Pulse Specs (IR / RF / telemetry) ---
        ("slow_ppm_01_310ns",  "slow_ppm", 310.0,  428.0,  310.0,  842.0,  24),
        ("slow_ppm_02_356ns",  "slow_ppm", 356.0,  518.0,  356.0,  1026.0, 32),
        ("slow_ppm_03_442ns",  "slow_ppm", 442.0,  614.0,  442.0,  1236.0, 24),
        ("slow_ppm_04_522ns",  "slow_ppm", 522.0,  736.0,  522.0,  1474.0, 32),
        ("slow_ppm_05_642ns",  "slow_ppm", 642.0,  892.0,  642.0,  1786.0, 32),
        ("slow_ppm_06_788ns",  "slow_ppm", 788.0,  1104.0, 788.0,  2208.0, 32),
        ("slow_asym_07_412ns", "slow_asym", 412.0, 678.0,  588.0,  1124.0, 32),
        ("slow_asym_08_562ns", "slow_asym", 562.0, 912.0,  824.0,  1538.0, 32),
        ("slow_asym_09_876ns", "slow_asym", 876.0, 1412.0, 1272.0, 2342.0, 32),
        ("slow_asym_10_1422ns","slow_asym", 1422.0, 2142.0, 1988.0, 3654.0, 32),
    ]
    assert len(specs) == 40
    return [
        {
            "name": name,
            "category": cat,
            "t0_hi_ns": t0_hi,
            "t0_lo_ns": t0_lo,
            "t1_hi_ns": t1_hi,
            "t1_lo_ns": t1_lo,
            "frame_len": flen,
        }
        for (name, cat, t0_hi, t0_lo, t1_hi, t1_lo, flen) in specs
    ]


def _extract_pin_edges(trace: Sequence[Tuple[int, int, int]], pin_bit: int = 0) -> List[Tuple[int, int]]:
    """Extract `(cycle, new_level)` edge transitions for `uio_out[pin_bit]` from live RTL trace."""
    edges: List[Tuple[int, int]] = []
    prev_val: Optional[int] = None
    for cyc, out_val, _oe_val in trace:
        lvl = (out_val >> pin_bit) & 1
        if prev_val is None:
            prev_val = lvl
            continue
        if lvl != prev_val:
            edges.append((cyc, lvl))
            prev_val = lvl
    return edges


def _run_pulse_live_rtl_case(
    name: str,
    t0_hi_ns: float,
    t0_lo_ns: float,
    t1_hi_ns: float,
    t1_lo_ns: float,
    bits: Sequence[int],
) -> Dict[str, Any]:
    """Compile a `CumulativePulseScheduler` waveform to `.bproto` and verify on live v0.4.1 RTL."""
    sched_obj = CumulativePulseScheduler(t0_hi_ns, t0_lo_ns, t1_hi_ns, t1_lo_ns)
    cert = certify_cumulative_pulse_schedule(sched_obj, len(bits))
    cert_ind = certify_independent_pulse_schedule(sched_obj, len(bits))
    cum_res = sched_obj.schedule_bits(bits)
    ind_res = sched_obj.schedule_bits_independent(bits)

    bproto_src = sched_obj.emit_bproto(
        bits,
        protocol_name=f"LIVE_{name.upper()}",
        pin_name="sig",
        uio_idx=0,
        trailing_mark_clks=2,
    )
    comp = compile_protocol(bproto_src)
    assert comp.wheel == [0]

    # Run on unmodified frozen v0.4.1 RTL (tt_um_lucasew0_braavos_v02 + IHP SRAM macros)
    sim = run_compiled_on_live_rtl(
        comp,
        run_clks=cum_res.total_clks + 400,
        trace_mask=0x01,
    )
    assert sim["od_viol"] == 0
    assert sim["cont_viol"] == 0

    pin_edges = _extract_pin_edges(sim["trace"], pin_bit=0)
    # Expected: 2*len(bits) transitions (rise, fall per bit) + 1 trailing marker rise (+ 1 final drop)
    expected_n_edges = 2 * len(bits) + 1
    assert len(pin_edges) >= expected_n_edges, (
        f"{name}: expected >= {expected_n_edges} pin edges, got {len(pin_edges)}"
    )
    t0_clk = pin_edges[0][0]
    assert pin_edges[0][1] == 1, f"{name}: first pin edge must be rising"

    dt_ns = sched_obj.dt_ns
    max_rtl_clk_mismatch = 0
    max_wire_edge_err_ns = 0.0
    for idx, expected_edge in enumerate(cum_res.edges):
        obs_clk, obs_lvl = pin_edges[idx]
        rel_clk = obs_clk - t0_clk
        expected_lvl = 0 if expected_edge.edge_kind == "fall" else 1
        assert obs_lvl == expected_lvl, (
            f"{name} edge#{idx}: expected level {expected_lvl}, got {obs_lvl}"
        )
        clk_diff = abs(rel_clk - expected_edge.actual_clk)
        if clk_diff > max_rtl_clk_mismatch:
            max_rtl_clk_mismatch = clk_diff
        wire_err_ns = abs(rel_clk * dt_ns - expected_edge.ideal_ns)
        if wire_err_ns > max_wire_edge_err_ns:
            max_wire_edge_err_ns = wire_err_ns

    assert max_rtl_clk_mismatch == 0, (
        f"{name}: live RTL pin edge mismatch {max_rtl_clk_mismatch} clks != 0"
    )
    limit_ns = 0.4 * sched_obj.min_feature_ns
    assert max_wire_edge_err_ns <= limit_ns + 1e-9, (
        f"{name}: live RTL wire edge error {max_wire_edge_err_ns:.3f} ns > limit {limit_ns:.3f} ns"
    )

    return {
        "name": name,
        "coding_kind": sched_obj.coding_kind,
        "t0_hi_ns": t0_hi_ns,
        "t0_lo_ns": t0_lo_ns,
        "t1_hi_ns": t1_hi_ns,
        "t1_lo_ns": t1_lo_ns,
        "frame_len": len(bits),
        "bits": "".join(str(b) for b in bits),
        "vliw_insns": comp.total_vliw_insns,
        "edges_verified_on_rtl": len(cum_res.edges),
        "max_rtl_clk_mismatch": max_rtl_clk_mismatch,
        "min_feature_ns": sched_obj.min_feature_ns,
        "edge_err_limit_ns": round(limit_ns, 4),
        "live_rtl_max_wire_edge_err_ns": round(max_wire_edge_err_ns, 4),
        "live_rtl_max_wire_err_ratio": round(max_wire_edge_err_ns / sched_obj.min_feature_ns, 6),
        "cumulative_cert_pass": cert.certified,
        "cumulative_cert_worst_ns": round(cert.global_worst_edge_err_ns, 4),
        "independent_frame_max_err_ns": round(ind_res.max_abs_edge_err_ns, 4),
        "independent_cert_pass": cert_ind.certified,
        "independent_cert_worst_ns": round(cert_ind.global_worst_edge_err_ns, 4),
        "rtl_pass": True,
    }


def _run_boundary_live_rtl_proof(
    case_name: str,
    *,
    source_template: Optional[str] = None,
    legal_deadline_clks: Optional[int] = None,
    sclk_pin_bit: int = 0,
) -> Dict[str, Any]:
    """Verify boundary certificate pair AND confirm legal-pass / 1-clk-tighter-miss on live RTL."""
    pair = verify_boundary_certificate_pair(
        source_template,
        legal_deadline_clks=legal_deadline_clks,
        tighter_delta_clks=1,
    )
    assert pair.boundary_tight
    assert pair.admitted.status == "ADMITTED"
    assert pair.rejected.status == "REJECTED"
    assert pair.admitted_compiled is not None

    sim = run_compiled_on_live_rtl(
        pair.admitted_compiled,
        run_clks=400,
        trace_mask=(1 << sclk_pin_bit),
    )
    assert sim["od_viol"] == 0
    assert sim["cont_viol"] == 0

    pin_edges = _extract_pin_edges(sim["trace"], pin_bit=sclk_pin_bit)
    rise_clks = [cyc for cyc, lvl in pin_edges if lvl == 1]
    assert len(rise_clks) >= 6, f"{case_name}: expected >= 6 rising edges, got {len(rise_clks)}"
    periods = [rise_clks[i + 1] - rise_clks[i] for i in range(len(rise_clks) - 1)]

    max_obs = max(periods)
    min_obs = min(periods)
    admitted_misses = sum(1 for p in periods if p > pair.legal_deadline_clks)
    forced_tighter_misses = sum(1 for p in periods if p > pair.too_tight_deadline_clks)

    assert max_obs == pair.admitted.achieved_worst_clks, (
        f"{case_name}: live RTL max period {max_obs} != static certificate {pair.admitted.achieved_worst_clks}"
    )
    assert min_obs == pair.admitted.achieved_best_clks, (
        f"{case_name}: live RTL min period {min_obs} != static certificate {pair.admitted.achieved_best_clks}"
    )
    assert admitted_misses == 0, f"{case_name}: admitted build missed legal deadline on RTL"
    assert forced_tighter_misses > 0, (
        f"{case_name}: forced 1-clock-too-tight build did NOT miss deadline on RTL"
    )

    return {
        "case_name": case_name,
        "certificate_pair": pair.to_dict(),
        "live_rtl": {
            "observed_sclk_periods_clks": periods,
            "observed_min_clks": min_obs,
            "observed_max_clks": max_obs,
            "legal_deadline_clks": pair.legal_deadline_clks,
            "legal_deadline_misses": admitted_misses,
            "legal_rtl_pass": admitted_misses == 0,
            "forced_too_tight_deadline_clks": pair.too_tight_deadline_clks,
            "forced_too_tight_misses": forced_tighter_misses,
            "forced_too_tight_max_overshoot_clks": max_obs - pair.too_tight_deadline_clks,
            "forced_too_tight_rtl_missed": forced_tighter_misses > 0,
        },
    }


# =============================================================================
# 1. Interference-Aware Wheel Gap Analysis & RTC Admission Tests
# =============================================================================
def _brute_force_wheel_steal_oracle(
    wheel: Sequence[int],
    steal_period: int,
    active_threads: Sequence[int],
) -> Tuple[bool, Optional[int], Dict[int, Optional[int]]]:
    """Independent brute-force oracle simulating every phase `0..p-1` over `M = lcm(L, p)`."""
    L = len(wheel)
    p = steal_period
    M = math.lcm(L, p)
    worst_by_tid: Dict[int, Optional[int]] = {t: 0 for t in active_threads}
    for ph in range(p):
        for t in active_threads:
            pos = [c for c in range(M) if (c % p != ph) and (wheel[c % L] == t)]
            if not pos:
                worst_by_tid[t] = None
            elif worst_by_tid[t] is not None:
                gaps = [((pos[(k + 1) % len(pos)] - pos[k]) % M) or M for k in range(len(pos))]
                worst_by_tid[t] = max(worst_by_tid[t], max(gaps))
    starved = any(v is None for v in worst_by_tid.values())
    overall = None if starved else max(v for v in worst_by_tid.values() if v is not None)
    return starved, overall, worst_by_tid


def test_wheel_steal_analysis_starvation_and_exact_oracle_parity() -> None:
    # Core theorem: [0,1,2,3] starves under p=4; [0,1,2,3,1,0,3,2] achieves (worst=8, nominal=5)
    a_naive = analyze_wheel_under_code_steals([0, 1, 2, 3], steal_period=4)
    assert a_naive.starved is True
    assert a_naive.starved_threads == (0, 1, 2, 3)
    assert a_naive.worst_surviving_gap is None
    assert math.isinf(a_naive.worst_surviving_gap_float)
    assert a_naive.starved_phases == {0: (0,), 1: (1,), 2: (2,), 3: (3,)}
    assert all(r == 0.0 for r in a_naive.surviving_rate_ratio.values())

    a_opt = analyze_wheel_under_code_steals([0, 1, 2, 3, 1, 0, 3, 2], steal_period=4)
    assert a_opt.starved is False
    assert a_opt.starved_threads == ()
    assert a_opt.worst_surviving_gap == 8
    assert a_opt.worst_surviving_gap_float == 8.0
    assert a_opt.nominal_worst_gap == 5
    assert a_opt.nominal_min_gap == {0: 3, 1: 3, 2: 3, 3: 3}
    assert a_opt.nominal_max_gap == {0: 5, 1: 5, 2: 5, 3: 5}
    assert a_opt.worst_surviving_gap_by_tid == {0: 8, 1: 8, 2: 8, 3: 8}
    assert all(abs(r - 0.5) < 1e-12 for r in a_opt.surviving_rate_ratio.values())

    # No steals -> nominal bounds
    a_none = analyze_wheel_under_code_steals([0, 1, 2, 3], steal_period=None)
    assert a_none.starved is False
    assert a_none.worst_surviving_gap == 4
    assert a_none.nominal_worst_gap == 4

    # Cross-check phase-coset reduction against brute-force phase-by-phase oracle
    test_wheels = [
        [0],
        [0, 1],
        [0, 1, 1, 0],
        [0, 1, 2],
        [0, 1, 2, 3],
        [0, 1, 2, 3, 0],
        [0, 1, 2, 0, 2, 1],
        [0, 1, 2, 3, 1, 0, 3, 2],
        [0, 1, 2, 3, 2, 1, 0, 3],
    ]
    for w in test_wheels:
        tids = sorted(set(w))
        for p in range(1, 14):
            got = analyze_wheel_under_code_steals(w, p, active_threads=tids)
            exp_starved, exp_overall, exp_by_tid = _brute_force_wheel_steal_oracle(w, p, tids)
            assert got.starved == exp_starved, f"wheel={w} p={p}"
            assert got.worst_surviving_gap == exp_overall, f"wheel={w} p={p}"
            assert got.worst_surviving_gap_by_tid == exp_by_tid, f"wheel={w} p={p}"


def test_solve_interference_tolerant_wheel_optima() -> None:
    # 4 active threads, steal_period=4 -> exact [0,1,2,3,1,0,3,2] with (worst=8, nominal=5, len=8)
    sol_p4 = solve_interference_tolerant_wheel([0, 1, 2, 3], steal_period=4, max_len=8)
    assert sol_p4.feasible is True
    assert sol_p4.wheel == [0, 1, 2, 3, 1, 0, 3, 2]
    assert sol_p4.worst_surviving_gap == 8
    assert sol_p4.nominal_max_gap == 5
    assert sol_p4.nominal_min_gap == 3
    assert sol_p4.length == 8
    assert sol_p4.objective == (8.0, 5.0, 8)

    # 4 active threads, steal_period=None -> keeps [0,1,2,3] with (worst=4, nominal=4, len=4)
    sol_none = solve_interference_tolerant_wheel([0, 1, 2, 3], steal_period=None, max_len=8)
    assert sol_none.feasible is True
    assert sol_none.wheel == [0, 1, 2, 3]
    assert sol_none.worst_surviving_gap == 4
    assert sol_none.nominal_max_gap == 4
    assert sol_none.length == 4
    assert sol_none.objective == (4.0, 4.0, 4)

    # 4 active threads, steal_period=2 -> [0,1,2,3,1,0,3,2] ALSO survives p=2 with (worst=8, nominal=5)!
    sol_p2 = solve_interference_tolerant_wheel([0, 1, 2, 3], steal_period=2, max_len=8)
    assert sol_p2.feasible is True
    assert sol_p2.wheel == [0, 1, 2, 3, 1, 0, 3, 2]
    assert sol_p2.worst_surviving_gap == 8
    assert sol_p2.nominal_max_gap == 5

    # 2 active threads, steal_period=2 -> avoids [0,1] starvation, finds len=4 worst=4!
    sol_2t_p2 = solve_interference_tolerant_wheel([0, 1], steal_period=2, max_len=8)
    assert sol_2t_p2.feasible is True
    assert sol_2t_p2.worst_surviving_gap == 4
    assert sol_2t_p2.length == 4

    # 3 active threads, steal_period=3 -> avoids [0,1,2] starvation, finds len=6 worst=6!
    sol_3t_p3 = solve_interference_tolerant_wheel([0, 1, 2], steal_period=3, max_len=8)
    assert sol_3t_p3.feasible is True
    assert sol_3t_p3.worst_surviving_gap == 6
    assert sol_3t_p3.length == 6

    # steal_period=1 -> every clock stolen -> infeasible
    sol_p1 = solve_interference_tolerant_wheel([0, 1, 2, 3], steal_period=1, max_len=8)
    assert sol_p1.feasible is False
    assert sol_p1.wheel is None
    assert sol_p1.worst_surviving_gap is None
    assert math.isinf(sol_p1.worst_surviving_gap_float)


def test_rtc_admission_imem_steal_period_integration() -> None:
    # 1. Exact thread_slot_service_curve checks
    beta_starved = RTC.thread_slot_service_curve([0, 1, 2, 3], tid=0, imem_steal_period=4, horizon=64)
    assert beta_starved.asymptotic_rate == 0.0
    assert beta_starved[64] == 0

    beta_opt = RTC.thread_slot_service_curve(
        [0, 1, 2, 3, 1, 0, 3, 2], tid=0, imem_steal_period=4, horizon=64
    )
    assert abs(beta_opt.asymptotic_rate - 0.125) < 1e-12  # 1 surviving slot per 8 clks = 7.5 Mslots/s
    assert beta_opt[7] == 0
    assert beta_opt[8] == 1
    assert beta_opt[64] == 8

    # 2. Whole-chip RTC admission: [0,1,2,3] REJECTED under imem_steal_period=4;
    #    [0,1,2,3,1,0,3,2] ADMITTED for feasible rate and REJECTED when rate exceeds surviving slots!
    def _make_4t_profile(wheel: Tuple[int, ...], word_period_clks: float, p: Optional[int]) -> RTC.Sram3WorkloadProfile:
        return RTC.Sram3WorkloadProfile(
            name=f"imem_test_w{len(wheel)}_p{p}",
            horizon_clks=512,
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_rx", direction="rx", word_bits=8,
                    word_period_clks=word_period_clks, wheel_d_min=3, wheel_d_max=5,
                    service_agent="dma0", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="t1_rx", direction="rx", word_bits=8,
                    word_period_clks=word_period_clks, wheel_d_min=3, wheel_d_max=5,
                    service_agent="dma1", sram_sel=1,
                ),
            ),
            wheel=wheel,
            imem_steal_period=p,
            active_threads=(0, 1, 2, 3),
        )

    # Without code steals, [0,1,2,3] admits easily
    rep_no_steal = RTC.evaluate_rtc_admission(_make_4t_profile((0, 1, 2, 3), 24.0, None))
    assert rep_no_steal.admitted is True
    assert rep_no_steal.imem_steal is None

    # With imem_steal_period=4, [0,1,2,3] is REJECTED (starved!)
    rep_starved = RTC.evaluate_rtc_admission(_make_4t_profile((0, 1, 2, 3), 24.0, 4))
    assert rep_starved.admitted is False
    assert rep_starved.naive_admitted is False
    assert rep_starved.imem_steal is not None
    assert rep_starved.imem_steal.starved is True
    assert rep_starved.imem_steal.worst_surviving_gap is None
    assert all(not f.admitted and not f.stable and f.d_max_clks is None for f in rep_starved.flows)

    # With imem_steal_period=4 and [0,1,2,3,1,0,3,2], 24 clks/word (2.5 Mw/s <= 7.5 Mslots/s) ADMITS!
    rep_opt_ok = RTC.evaluate_rtc_admission(_make_4t_profile((0, 1, 2, 3, 1, 0, 3, 2), 24.0, 4))
    assert rep_opt_ok.admitted is True
    assert rep_opt_ok.imem_steal is not None
    assert rep_opt_ok.imem_steal.starved is False
    assert rep_opt_ok.imem_steal.worst_surviving_gap == 8
    # Service rate is explicitly capped at surviving 7.5 Mslots/s (60 MHz / 8)!
    assert all(f.service_rate_mwps <= 7.5 + 1e-6 for f in rep_opt_ok.flows)
    # BE residual bus rate also explicitly reflects 1/4 code-SRAM bus steals (45.0 Mcyc/s vs 60.0)
    assert abs(rep_opt_ok.sram3_bus.beta_be_rate_mcps - 45.0) < 1e-4

    # With imem_steal_period=4 and [0,1,2,3,1,0,3,2], 6 clks/word (10 Mw/s > 7.5 Mslots/s) REJECTS!
    rep_opt_over = RTC.evaluate_rtc_admission(_make_4t_profile((0, 1, 2, 3, 1, 0, 3, 2), 6.0, 4))
    assert rep_opt_over.admitted is False
    assert all(not f.stable for f in rep_opt_over.flows)

    # 3. Drop-in analyze_compiled_protocol(comp, imem_steal_period=4) check
    proto_tmpl = """protocol FOUR_T_IMEM {{
        clock 60 MHz;
        wheel = {wheel};
        pins {{
            p0: uio[0] push_pull init=0;
            p1: uio[1] push_pull init=0;
            p2: uio[2] push_pull init=0;
            p3: uio[3] push_pull init=0;
        }}
        thread t0 [mode=tx] {{ drive p0=1; halt; }}
        thread t1 [mode=tx] {{ drive p1=1; halt; }}
        thread t2 [mode=tx] {{ drive p2=1; halt; }}
        thread t3 [mode=tx] {{ drive p3=1; halt; }}
    }}"""
    c_naive = compile_protocol(proto_tmpl.format(wheel="[0, 1, 2, 3]"))
    c_opt = compile_protocol(proto_tmpl.format(wheel="[0, 1, 2, 3, 1, 0, 3, 2]"))
    assert RTC.analyze_compiled_protocol(c_naive, imem_steal_period=None).admitted is True
    assert RTC.analyze_compiled_protocol(c_naive, imem_steal_period=4).admitted is False
    r_opt_comp = RTC.analyze_compiled_protocol(c_opt, imem_steal_period=4)
    assert r_opt_comp.admitted is True
    assert r_opt_comp.imem_steal is not None and r_opt_comp.imem_steal.worst_surviving_gap == 8


# =============================================================================
# 2. Cumulative 8-Bit Fractional-Remainder Pulse Scheduler Tests
# =============================================================================
def test_cumulative_pulse_certificate_matches_exhaustive_2_to_L() -> None:
    """Verify O(L^2) prefix-state certificate matches exhaustive 2^8 = 256 frame enumeration."""
    test_specs = [
        (72.0, 138.0, 138.0, 72.0),   # fast asymmetric PWM
        (88.0, 118.0, 88.0, 222.0),   # fast asymmetric PPM
        (412.0, 678.0, 588.0, 1124.0),  # 4-unlike asymmetric pulse
    ]
    L = 8
    for (t0_hi, t0_lo, t1_hi, t1_lo) in test_specs:
        sched = CumulativePulseScheduler(t0_hi, t0_lo, t1_hi, t1_lo)
        cert = certify_cumulative_pulse_schedule(sched, L)
        assert cert.certified is True
        assert cert.strictly_ordered is True
        assert cert.commutativity_verified is True
        assert cert.states_checked == (L + 1) * (L + 2) // 2
        assert cert.transitions_checked == L * (L + 1)

        brute_max_nom = 0.0
        for mask in range(1 << L):
            bits = [(mask >> k) & 1 for k in range(L)]
            r = sched.schedule_bits(bits)
            assert r.strictly_ordered is True
            if r.max_abs_edge_err_ns > brute_max_nom:
                brute_max_nom = r.max_abs_edge_err_ns
        assert abs(cert.nominal_max_edge_err_ns - brute_max_nom) < 1e-9

    # Edge-error bound violation (10 ns feature -> 0.4*10 = 4 ns < 7.5 ns worst error) must be REJECTED
    too_tight_err = CumulativePulseScheduler(10.0, 40.0, 40.0, 10.0)
    cert_err = certify_cumulative_pulse_schedule(too_tight_err, 16)
    assert cert_err.certified is False
    assert cert_err.global_worst_edge_err_ns > cert_err.edge_err_limit_ns

    # Sub-half-clock pulse (5 ns < 8.33 ns -> q_hi collapses to 0) violates strict edge ordering
    imposs = CumulativePulseScheduler(5.0, 45.0, 45.0, 5.0)
    cert_bad = certify_cumulative_pulse_schedule(imposs, 16)
    assert cert_bad.certified is False
    assert cert_bad.strictly_ordered is False
    assert cert_bad.order_violations > 0


def test_cumulative_pulse_40_case_benchmark() -> None:
    """Prove CumulativePulseScheduler beats independent rounding across 40 PWM/PPM specs."""
    cases = build_40_case_pulse_benchmark()
    assert len(cases) == 40

    cum_passed = 0
    ind_passed = 0
    cum_ratios: List[float] = []
    ind_ratios: List[float] = []
    err_reductions: List[float] = []

    for c in cases:
        sched = CumulativePulseScheduler(
            c["t0_hi_ns"], c["t0_lo_ns"], c["t1_hi_ns"], c["t1_lo_ns"]
        )
        cert_c = certify_cumulative_pulse_schedule(sched, c["frame_len"])
        cert_i = certify_independent_pulse_schedule(sched, c["frame_len"])

        assert cert_c.certified is True, f"{c['name']} failed cumulative cert: {cert_c.reason}"
        assert cert_c.strictly_ordered is True
        assert cert_c.commutativity_verified is True
        assert cert_c.global_worst_edge_err_ns <= 0.4 * sched.min_feature_ns + 1e-9
        assert cert_c.nominal_max_edge_err_ns <= cert_i.nominal_max_edge_err_ns + 1e-9

        cum_passed += int(cert_c.certified)
        ind_passed += int(cert_i.certified)
        cum_ratios.append(cert_c.global_worst_err_ratio)
        ind_ratios.append(cert_i.global_worst_err_ratio)
        if cert_c.nominal_max_edge_err_ns > 0:
            err_reductions.append(cert_i.nominal_max_edge_err_ns / cert_c.nominal_max_edge_err_ns)

    assert cum_passed == 40
    assert ind_passed <= 5, f"Expected independent rounding to fail majority of 40 cases, passed {ind_passed}"
    assert statistics.median(err_reductions) >= 10.0


def test_cumulative_pulse_live_v041_rtl_pwm_and_ppm() -> None:
    """Run live v0.4.1 RTL (iverilog) on representative compiled PWM & PPM frames."""
    _require_rtl_simulators()

    pwm_res = _run_pulse_live_rtl_case(
        "fast_asym_pwm",
        t0_hi_ns=72.0,
        t0_lo_ns=138.0,
        t1_hi_ns=138.0,
        t1_lo_ns=72.0,
        bits=[1, 0, 1, 1, 0, 1, 0, 0, 1, 1, 1, 0, 0, 0, 1, 0],
    )
    assert pwm_res["rtl_pass"] is True
    assert pwm_res["max_rtl_clk_mismatch"] == 0
    assert pwm_res["live_rtl_max_wire_err_ratio"] < 0.15
    assert pwm_res["independent_cert_pass"] is False

    ppm_res = _run_pulse_live_rtl_case(
        "fast_asym_ppm",
        t0_hi_ns=88.0,
        t0_lo_ns=118.0,
        t1_hi_ns=88.0,
        t1_lo_ns=222.0,
        bits=[0, 1, 1, 0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 0, 1],
    )
    assert ppm_res["rtl_pass"] is True
    assert ppm_res["max_rtl_clk_mismatch"] == 0
    assert ppm_res["live_rtl_max_wire_err_ratio"] < 0.15
    assert ppm_res["independent_cert_pass"] is False

    slow_pwm_res = _run_pulse_live_rtl_case(
        "slow_asym_pwm",
        t0_hi_ns=340.0,
        t0_lo_ns=685.0,
        t1_hi_ns=690.0,
        t1_lo_ns=335.0,
        bits=[1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 1, 0],
    )
    assert slow_pwm_res["rtl_pass"] is True
    assert slow_pwm_res["max_rtl_clk_mismatch"] == 0
    assert slow_pwm_res["live_rtl_max_wire_err_ratio"] < 0.05


# =============================================================================
# 3. Enforceable Timing Certificate + One-Clock-Too-Tight Rejection Proof
# =============================================================================
_UNIFORM_BOUNDARY_TEMPLATE = """protocol UNIFORM_BOUNDARY_CERT {{
    clock 60 MHz;
    wheel = [0, 1, 2, 3];
    pins {{
        sclk: uio[0] push_pull init=0;
        aux1: uio[1] push_pull init=0;
        aux2: uio[2] push_pull init=0;
        aux3: uio[3] push_pull init=0;
    }}
    thread fast_tx [mode=tx] {{
        repeat 8 {{
            at_rate {deadline_ns:.6f} ns {{
                drive sclk=0;
                drive sclk=1;
                drive sclk=1;
            }}
        }}
        drive sclk=0;
        halt;
    }}
    thread peer1 [mode=tx] {{ drive aux1=1; halt; }}
    thread peer2 [mode=tx] {{ drive aux2=1; halt; }}
    thread peer3 [mode=tx] {{ drive aux3=1; halt; }}
}}
"""


def test_verify_boundary_certificate_pair_static() -> None:
    # Case A: Non-uniform interference-tolerant wheel [0,1,2,3,1,0,3,2] (13 clks legal vs 12 clks rejected)
    pair_nu = verify_boundary_certificate_pair(imem_steal_period=4)
    assert pair_nu.boundary_tight is True
    assert pair_nu.legal_deadline_clks == 13
    assert pair_nu.too_tight_deadline_clks == 12
    assert pair_nu.admitted.status == "ADMITTED"
    assert pair_nu.admitted.achieved_worst_clks == 13
    assert pair_nu.admitted.achieved_best_clks == 11
    assert pair_nu.admitted.worst_slot_gap == 5
    assert pair_nu.admitted.worst_surviving_slot_gap == 8
    assert abs(pair_nu.admitted.slack_clks) < 1e-4

    assert pair_nu.rejected.status == "REJECTED"
    assert pair_nu.rejected.achieved_worst_clks == 13
    assert abs(pair_nu.rejected.requested_deadline_clks - 12.0) < 1e-4
    assert abs(pair_nu.rejected.overshoot_clks - 1.0) < 1e-4
    assert pair_nu.rejected.worst_slot_gap == 5
    assert pair_nu.rejected.failing_thread == "fast_tx"
    assert pair_nu.rejected.failing_path is not None
    assert "fast_tx" in pair_nu.rejected.failing_path
    assert "worst_slot_gap=5" in pair_nu.rejected.failing_path
    assert "overshoot=+1.00 clks" in pair_nu.rejected.failing_path

    # Case B: Uniform wheel [0,1,2,3] (12 clks legal vs 11 clks rejected)
    pair_u = verify_boundary_certificate_pair(
        _UNIFORM_BOUNDARY_TEMPLATE,
        legal_deadline_clks=12,
    )
    assert pair_u.boundary_tight is True
    assert pair_u.admitted.achieved_worst_clks == 12
    assert pair_u.admitted.worst_slot_gap == 4
    assert pair_u.rejected.achieved_worst_clks == 12
    assert abs(pair_u.rejected.overshoot_clks - 1.0) < 1e-4
    assert pair_u.rejected.worst_slot_gap == 4
    assert pair_u.rejected.failing_path is not None


def test_boundary_certificate_pair_live_v041_rtl() -> None:
    """Confirm admitted build passes on live v0.4.1 RTL while forced 1-clk-tighter build misses."""
    _require_rtl_simulators()

    nu_rtl = _run_boundary_live_rtl_proof("nonuniform_wheel_13_vs_12")
    assert nu_rtl["live_rtl"]["legal_rtl_pass"] is True
    assert nu_rtl["live_rtl"]["forced_too_tight_rtl_missed"] is True
    assert nu_rtl["live_rtl"]["forced_too_tight_max_overshoot_clks"] == 1

    u_rtl = _run_boundary_live_rtl_proof(
        "uniform_wheel_12_vs_11",
        source_template=_UNIFORM_BOUNDARY_TEMPLATE,
        legal_deadline_clks=12,
    )
    assert u_rtl["live_rtl"]["legal_rtl_pass"] is True
    assert u_rtl["live_rtl"]["forced_too_tight_rtl_missed"] is True
    assert u_rtl["live_rtl"]["forced_too_tight_max_overshoot_clks"] == 1


# =============================================================================
# 4. Quantitative Proof Receipt Builder (`v041_compiler_wheel_and_pwm_proof.json`)
# =============================================================================
def generate_proof_receipt(write_to: Optional[Path] = None) -> Dict[str, Any]:
    """Run all 3 quantitative proofs + live v0.4.1 RTL checks and assemble the JSON receipt."""
    # --- Part 1: Interference-Aware Wheel Gap Analysis & RTC Admission ---
    naive_p4 = analyze_wheel_under_code_steals([0, 1, 2, 3], steal_period=4)
    opt_p4 = solve_interference_tolerant_wheel([0, 1, 2, 3], steal_period=4, max_len=8)
    opt_none = solve_interference_tolerant_wheel([0, 1, 2, 3], steal_period=None, max_len=8)

    sweep_4t: List[Dict[str, Any]] = []
    for p in (None, 1, 2, 3, 4, 5, 6, 7, 8):
        na = analyze_wheel_under_code_steals([0, 1, 2, 3], steal_period=p)
        so = solve_interference_tolerant_wheel([0, 1, 2, 3], steal_period=p, max_len=8)
        sweep_4t.append(
            {
                "steal_period": p,
                "baseline_0123_starved": na.starved,
                "baseline_0123_worst_gap": na.worst_surviving_gap,
                "optimal_feasible": so.feasible,
                "optimal_wheel": so.wheel,
                "optimal_worst_surviving_gap": so.worst_surviving_gap,
                "optimal_nominal_max_gap": so.nominal_max_gap,
                "optimal_nominal_min_gap": so.nominal_min_gap,
                "optimal_len": so.length,
                "candidates_evaluated": so.candidates_evaluated,
            }
        )

    def _rtc_case(wheel: Tuple[int, ...], word_period_clks: float, p: Optional[int]) -> Dict[str, Any]:
        prof = RTC.Sram3WorkloadProfile(
            name=f"rtc_w{len(wheel)}_wp{word_period_clks:g}_p{p}",
            horizon_clks=512,
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_rx", direction="rx", word_bits=8,
                    word_period_clks=word_period_clks, wheel_d_min=3, wheel_d_max=5,
                    service_agent="dma0", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="t1_rx", direction="rx", word_bits=8,
                    word_period_clks=word_period_clks, wheel_d_min=3, wheel_d_max=5,
                    service_agent="dma1", sram_sel=1,
                ),
            ),
            wheel=wheel,
            imem_steal_period=p,
            active_threads=(0, 1, 2, 3),
        )
        rep = RTC.evaluate_rtc_admission(prof)
        return {
            "wheel": list(wheel),
            "word_period_clks": word_period_clks,
            "imem_steal_period": p,
            "admitted": rep.admitted,
            "imem_starved": rep.imem_steal.starved if rep.imem_steal else False,
            "worst_surviving_gap": rep.imem_steal.worst_surviving_gap if rep.imem_steal else None,
            "beta_be_rate_mcps": round(rep.sram3_bus.beta_be_rate_mcps, 4),
            "flow_service_rates_mwps": [round(f.service_rate_mwps, 4) for f in rep.flows],
            "violations": list(rep.violations),
        }

    rtc_matrix = {
        "naive_0123_no_steal": _rtc_case((0, 1, 2, 3), 24.0, None),
        "naive_0123_p4_starved": _rtc_case((0, 1, 2, 3), 24.0, 4),
        "tolerant_8slot_p4_feasible": _rtc_case((0, 1, 2, 3, 1, 0, 3, 2), 24.0, 4),
        "tolerant_8slot_p4_oversubscribed": _rtc_case((0, 1, 2, 3, 1, 0, 3, 2), 6.0, 4),
    }

    # --- Part 2: 40-Case Cumulative Pulse Benchmark + Live v0.4.1 RTL ---
    bench_specs = build_40_case_pulse_benchmark()
    bench_rows: List[Dict[str, Any]] = []
    cum_pass_cnt = 0
    ind_pass_cnt = 0
    nom_reductions: List[float] = []
    cum_nom_errs: List[float] = []
    ind_nom_errs: List[float] = []
    cum_global_ratios: List[float] = []
    ind_global_ratios: List[float] = []

    for c in bench_specs:
        sched = CumulativePulseScheduler(
            c["t0_hi_ns"], c["t0_lo_ns"], c["t1_hi_ns"], c["t1_lo_ns"]
        )
        cc = certify_cumulative_pulse_schedule(sched, c["frame_len"])
        ci = certify_independent_pulse_schedule(sched, c["frame_len"])
        cum_pass_cnt += int(cc.certified)
        ind_pass_cnt += int(ci.certified)
        red = (
            ci.nominal_max_edge_err_ns / cc.nominal_max_edge_err_ns
            if cc.nominal_max_edge_err_ns > 0
            else 1.0
        )
        nom_reductions.append(red)
        cum_nom_errs.append(cc.nominal_max_edge_err_ns)
        ind_nom_errs.append(ci.nominal_max_edge_err_ns)
        cum_global_ratios.append(cc.global_worst_err_ratio)
        ind_global_ratios.append(ci.global_worst_err_ratio)
        bench_rows.append(
            {
                "name": c["name"],
                "category": c["category"],
                "coding_kind": sched.coding_kind,
                "t0_hi_ns": c["t0_hi_ns"],
                "t0_lo_ns": c["t0_lo_ns"],
                "t1_hi_ns": c["t1_hi_ns"],
                "t1_lo_ns": c["t1_lo_ns"],
                "frame_len": c["frame_len"],
                "states_checked": cc.states_checked,
                "min_feature_ns": round(sched.min_feature_ns, 4),
                "edge_err_limit_ns": round(cc.edge_err_limit_ns, 4),
                "cumulative_certified": cc.certified,
                "cumulative_nominal_max_err_ns": round(cc.nominal_max_edge_err_ns, 4),
                "cumulative_global_worst_err_ns": round(cc.global_worst_edge_err_ns, 4),
                "cumulative_worst_ratio": round(cc.global_worst_err_ratio, 6),
                "independent_certified": ci.certified,
                "independent_nominal_max_err_ns": round(ci.nominal_max_edge_err_ns, 4),
                "independent_global_worst_err_ns": round(ci.global_worst_edge_err_ns, 4),
                "independent_worst_ratio": round(ci.global_worst_err_ratio, 6),
                "nominal_error_reduction_x": round(red, 3),
            }
        )

    pulse_live_rtl = [
        _run_pulse_live_rtl_case(
            "fast_asym_pwm",
            72.0, 138.0, 138.0, 72.0,
            [1, 0, 1, 1, 0, 1, 0, 0, 1, 1, 1, 0, 0, 0, 1, 0],
        ),
        _run_pulse_live_rtl_case(
            "fast_asym_ppm",
            88.0, 118.0, 88.0, 222.0,
            [0, 1, 1, 0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 0, 1],
        ),
        _run_pulse_live_rtl_case(
            "slow_asym_pwm",
            340.0, 685.0, 690.0, 335.0,
            [1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 1, 0],
        ),
    ]

    # --- Part 3: Enforceable Timing Certificate + 1-Clock-Too-Tight Live RTL Proof ---
    boundary_proofs = [
        _run_boundary_live_rtl_proof("nonuniform_wheel_13_vs_12"),
        _run_boundary_live_rtl_proof(
            "uniform_wheel_12_vs_11",
            source_template=_UNIFORM_BOUNDARY_TEMPLATE,
            legal_deadline_clks=12,
        ),
    ]

    receipt: Dict[str, Any] = {
        "schema": "braavos.v041.compiler_wheel_and_pwm_proof.v1",
        "clock_hz": 60_000_000.0,
        "grid_ns": round(1e9 / 60_000_000.0, 6),
        "interference_aware_wheel": {
            "baseline_0123_p4": naive_p4.to_dict(),
            "optimal_4thread_p4": opt_p4.to_dict(),
            "optimal_4thread_no_steal": opt_none.to_dict(),
            "four_thread_steal_period_sweep": sweep_4t,
            "rtc_admission_matrix": rtc_matrix,
        },
        "cumulative_pulse_scheduler": {
            "benchmark_summary": {
                "total_cases": len(bench_rows),
                "cumulative_certified_count": cum_pass_cnt,
                "independent_certified_count": ind_pass_cnt,
                "cumulative_pass_rate_pct": round(100.0 * cum_pass_cnt / len(bench_rows), 2),
                "independent_pass_rate_pct": round(100.0 * ind_pass_cnt / len(bench_rows), 2),
                "cumulative_max_nominal_err_ns": round(max(cum_nom_errs), 4),
                "independent_max_nominal_err_ns": round(max(ind_nom_errs), 4),
                "cumulative_median_nominal_err_ns": round(statistics.median(cum_nom_errs), 4),
                "independent_median_nominal_err_ns": round(statistics.median(ind_nom_errs), 4),
                "cumulative_max_global_ratio": round(max(cum_global_ratios), 6),
                "independent_max_global_ratio": round(max(ind_global_ratios), 6),
                "median_nominal_error_reduction_x": round(statistics.median(nom_reductions), 3),
                "max_nominal_error_reduction_x": round(max(nom_reductions), 3),
                "duty_margins_checked": [0.45, 0.50, 0.55],
                "err_ratio_limit": 0.4,
            },
            "benchmark_cases": bench_rows,
            "live_v041_rtl_verification": pulse_live_rtl,
        },
        "timing_boundary_certificates": {
            "cases": boundary_proofs,
            "all_boundary_tight": all(b["certificate_pair"]["boundary_tight"] for b in boundary_proofs),
            "all_legal_rtl_passed": all(b["live_rtl"]["legal_rtl_pass"] for b in boundary_proofs),
            "all_too_tight_rtl_missed": all(b["live_rtl"]["forced_too_tight_rtl_missed"] for b in boundary_proofs),
        },
        "overall_pass": (
            naive_p4.starved
            and opt_p4.wheel == [0, 1, 2, 3, 1, 0, 3, 2]
            and opt_p4.worst_surviving_gap == 8
            and opt_p4.nominal_max_gap == 5
            and opt_none.wheel == [0, 1, 2, 3]
            and cum_pass_cnt == 40
            and all(r["rtl_pass"] for r in pulse_live_rtl)
            and all(b["certificate_pair"]["boundary_tight"] for b in boundary_proofs)
            and all(b["live_rtl"]["legal_rtl_pass"] for b in boundary_proofs)
            and all(b["live_rtl"]["forced_too_tight_rtl_missed"] for b in boundary_proofs)
        ),
    }

    if write_to is not None:
        write_to.parent.mkdir(parents=True, exist_ok=True)
        encoded = json.dumps(receipt, indent=2, allow_nan=False) + "\n"
        write_to.write_text(encoded, encoding="utf-8")

    return receipt


_REQUIRED_COMMITTED_EXAMPLES = (
    "arm_swd.bproto",
    "asym_4thr_wheel.bproto",
    "dpll_eth_rx.bproto",
    "eth_10baset_fd.bproto",
    "i2c_tcam_clc.bproto",
    "pair_lockstep_rx.bproto",
    "spi_mode0.bproto",
    "uart_fd.bproto",
    "ws2812b.bproto",
    "xbar_dma_bridge.bproto",
)


def validate_proof_receipt_schema_and_hygiene(raw: str) -> Dict[str, Any]:
    """Validate receipt hygiene, release schema identity, check inventory, and proof invariants."""
    sep = chr(47)
    forbidden = re.compile(
        r"(?:(?<![A-Za-z0-9_])" + re.escape(sep + "home" + sep)
        + r"|(?<![A-Za-z0-9_])" + re.escape(sep + "Users" + sep) + r")"
    )
    assert not forbidden.search(raw), "Found hardcoded home path in proof receipt JSON"

    data = json.loads(raw)
    assert data.get("schema") == "braavos.v041.compiler_wheel_and_pwm_proof.v1"
    assert data["overall_pass"] is True
    assert data["interference_aware_wheel"]["baseline_0123_p4"]["starved"] is True
    assert data["interference_aware_wheel"]["optimal_4thread_p4"]["wheel"] == [0, 1, 2, 3, 1, 0, 3, 2]
    assert data["interference_aware_wheel"]["optimal_4thread_p4"]["worst_surviving_gap"] == 8
    assert data["interference_aware_wheel"]["optimal_4thread_p4"]["nominal_max_gap"] == 5
    assert data["interference_aware_wheel"]["optimal_4thread_no_steal"]["wheel"] == [0, 1, 2, 3]
    summary = data["cumulative_pulse_scheduler"]["benchmark_summary"]
    assert summary["total_cases"] == 40
    assert summary["cumulative_certified_count"] == 40
    assert summary["independent_certified_count"] < summary["cumulative_certified_count"]
    assert len(data["cumulative_pulse_scheduler"]["benchmark_cases"]) == 40
    assert len(data["cumulative_pulse_scheduler"]["live_v041_rtl_verification"]) >= 3
    assert all(r["rtl_pass"] for r in data["cumulative_pulse_scheduler"]["live_v041_rtl_verification"])
    assert data["timing_boundary_certificates"]["all_boundary_tight"] is True
    assert data["timing_boundary_certificates"]["all_legal_rtl_passed"] is True
    assert data["timing_boundary_certificates"]["all_too_tight_rtl_missed"] is True
    return data


def normalize_proof_receipt(data: Dict[str, Any]) -> Dict[str, Any]:
    """Return a canonical normalized view of a proof receipt for freshness comparisons (ECR T8)."""
    return json.loads(json.dumps(data, sort_keys=True, allow_nan=False))


def compare_normalized_proof_receipts(live: Dict[str, Any], committed: Dict[str, Any]) -> None:
    """Assert that a freshly regenerated proof receipt matches the committed receipt."""
    norm_live = normalize_proof_receipt(live)
    norm_committed = normalize_proof_receipt(committed)
    if norm_live != norm_committed:
        live_keys = set(norm_live.keys())
        comm_keys = set(norm_committed.keys())
        diff_keys = sorted(
            k for k in (live_keys | comm_keys)
            if norm_live.get(k) != norm_committed.get(k)
        )
        raise AssertionError(
            f"Committed compiler proof receipt is stale relative to live generation "
            f"(diverging top-level keys: {diff_keys}). Re-run "
            f"`python3 v02/compiler/test_v041_top4_compiler.py` to refresh."
        )


def test_committed_bproto_examples_present() -> None:
    """Fail closed (never skip) if any committed `.bproto` example is missing (ECR T11)."""
    for fname in _REQUIRED_COMMITTED_EXAMPLES:
        ex_path = _EXAMPLES_DIR / fname
        assert ex_path.is_file(), f"Required committed example missing: {ex_path}"


def test_proof_receipt_committed_schema_and_hygiene() -> None:
    """Validate committed JSON receipt independently without mutating tracked files (ECR T8, T9)."""
    assert _PROOF_JSON_PATH.is_file(), (
        f"Committed proof receipt missing: {_PROOF_JSON_PATH} "
        "(generate explicitly via `python3 v02/compiler/test_v041_top4_compiler.py`)"
    )
    raw = _PROOF_JSON_PATH.read_text(encoding="utf-8")
    validate_proof_receipt_schema_and_hygiene(raw)


def test_proof_receipt_live_generation_matches_committed(tmp_path: Path) -> None:
    """Always regenerate proof receipt live into tmp_path and verify freshness vs committed receipt (ECR T8, T9)."""
    _require_rtl_simulators()
    scratch_receipt = tmp_path / "v041_compiler_wheel_and_pwm_proof.json"
    generate_proof_receipt(write_to=scratch_receipt)
    assert scratch_receipt.is_file()

    live_raw = scratch_receipt.read_text(encoding="utf-8")
    live_data = validate_proof_receipt_schema_and_hygiene(live_raw)

    assert _PROOF_JSON_PATH.is_file(), f"Committed proof receipt missing: {_PROOF_JSON_PATH}"
    committed_data = json.loads(_PROOF_JSON_PATH.read_text(encoding="utf-8"))
    compare_normalized_proof_receipts(live_data, committed_data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Generate v0.4.1 compiler wheel & PWM proof receipt.")
    parser.add_argument(
        "--out",
        type=Path,
        default=_PROOF_JSON_PATH,
        help="Destination JSON path for proof receipt.",
    )
    args = parser.parse_args()
    receipt = generate_proof_receipt(write_to=args.out)
    print(json.dumps(receipt["cumulative_pulse_scheduler"]["benchmark_summary"], indent=2))
    print("overall_pass:", receipt["overall_pass"])
    sys.exit(0 if receipt["overall_pass"] else 1)
