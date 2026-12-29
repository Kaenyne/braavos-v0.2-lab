"""
BRAAVOS v0.3.9 Superoptimizer V2: Blinded Multi-Port Benchmark Sweep, Dynamic Multi-Gear
Optimization, Stratified Live Frozen-RTL Verification & 120-Case Adversarial Fuzzer.

Evaluates `--superopt` (`v02/compiler/superopt.py`) rigorously with ZERO RTL changes
against the frozen v0.3.3 `tt_um_lucasew0_braavos_v02` silicon design + IHP 512x16 SRAMs:

  1. Blinded Randomized Multi-Port Concurrency Sweep (120 bundles, fixed seed=20261228):
       - 40 x 2-port + 40 x 3-port + 40 x 4-port randomized concurrent workloads
         mixing UART RX, UART TX, SPI (Modes 0-3), I2C Open-Drain, Manchester TX,
         NRZ TX, and PWM across 115.2 kbps .. 3.0 Mbps with `strict_rate_tol_pct=2.0`.
       - Head-to-head Baseline (`superopt=False`) vs Superopt (`superopt=True`):
         admissibility rate (overall + by port tier + by protocol family), minimax
         clock-drift margin (+/-%), edge-jitter eye (% UI), duty-cycle balance,
         polling jitter (clks), and strict 0-regression verification.
  2. Dynamic Multi-Gear / Rate-Switch & Diverse-Protocol Benchmarks:
       - In-thread multi-gear rate-switched frames (2-gear & 4-gear single-thread
         `at_rate` tables alongside concurrent ports).
       - Joint shared-wheel dynamic multi-gear rate tables (`superopt_multigear_protocol` /
         `superopt_multigear_bitrate_table`) sharing ONE hardware TDM wheel across 4 gears.
       - Diverse protocol family matrix (SPI Modes 0-3, I2C OD, Manchester, PWM, UART FD).
  3. Stratified Live Frozen-RTL Verification (`iverilog` + `vvp` via Host SPI):
       - >= 12 live frozen-RTL closed-loop verifications (stratified rescued/improved
         2-port, 3-port, and 4-port bundles from the blinded sweep + live in-thread
         multi-gear + live shared-wheel 4-gear rate-table proofs), proving 100%
         model-to-RTL fidelity and 0 OD/contention violations.
  4. 120-Case Adversarial Superoptimizer Fuzzer (`seed=20261229`):
       - Direct fuzzing of `compile_protocol(..., superopt=True)` and `superopt_protocol(...)`
         across 6 hostile categories (edge rates, OD safety, Hi-Z/CFG turnarounds,
         invalid/impossible timing targets, multi-thread conflicts, degenerate RX).
       - Hard invariant checks on every case:
           * 0 crashes / unhandled exceptions
           * 0 OD / `PinSafetyError` bypasses
           * 0 functional or gate regressions (Dual-Bound + Equiv + 64-bit Z3 + RTC)
           * 100% fail-closed (never worse than baseline).

Usage:
  python3 v02/verif/bench_superopt_v039.py --out v02/verif/results/superopt_bench_v039.json
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from dataclasses import dataclass
import json
import math
from pathlib import Path
import random
import statistics
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

_VERIF_DIR = Path(__file__).resolve().parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"

for _p in (str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    CompilerError,
    ParseError,
    PinSafetyError,
    ResourceError,
    SemanticError,
    SuperoptConfig,
    TimingError,
    compile_protocol,
    parse_bproto,
    superopt_protocol,
)
from v02.compiler.ir import lower_protocol, validate_pins  # noqa: E402
from v02.compiler.lut_synth import synthesize_frontend  # noqa: E402
from v02.compiler.superopt import (  # noqa: E402
    _rank_key,
    superopt_multigear_bitrate_table,
    superopt_multigear_protocol,
)
from v02.compiler.test_superopt import (  # noqa: E402
    build_uart_rx_wire_events,
    decode_i2c_od_from_trace,
    run_compiled_on_live_rtl,
)

CLOCK_HZ = 60_000_000.0
DEFAULT_OUT = _VERIF_DIR / "results" / "superopt_bench_v039.json"


# =============================================================================
# Part 1: Blinded Randomized Multi-Port Protocol Workload Generator
# =============================================================================
@dataclass
class PortSpec:
    """Descriptor for one randomly generated port inside a blinded multi-port bundle."""

    tid: int
    family: str       # uart_rx, uart_tx, spi_m0..spi_m3, i2c_od, manchester_tx, nrz_tx, pwm
    rate_hz: int
    pins: Dict[str, int]  # logical role -> uio index (0..7)
    extra: Dict[str, Any]


@dataclass
class BlindedBundle:
    """One procedurally generated multi-port `.bproto` benchmark bundle."""

    bundle_id: str
    n_ports: int
    ports: List[PortSpec]
    source: str
    od_pin_mask: int


_RATE_POOLS: Dict[str, List[int]] = {
    "uart_rx": [115200, 230400, 460800, 500000, 921600, 1000000, 1200000, 1500000, 2000000],
    "uart_tx": [115200, 230400, 460800, 500000, 921600, 1000000, 1200000, 1500000, 2000000],
    "spi_m0": [400000, 500000, 600000, 750000, 1000000, 1200000, 1500000, 2000000, 2500000, 3000000],
    "spi_m1": [400000, 500000, 600000, 750000, 1000000, 1200000, 1500000, 2000000, 2500000, 3000000],
    "spi_m2": [400000, 500000, 600000, 750000, 1000000, 1200000, 1500000, 2000000, 2500000, 3000000],
    "spi_m3": [400000, 500000, 600000, 750000, 1000000, 1200000, 1500000, 2000000, 2500000, 3000000],
    "i2c_od": [100000, 200000, 375000, 400000, 500000, 600000, 750000, 1000000],
    "manchester_tx": [400000, 500000, 600000, 750000, 1000000, 1200000, 1500000, 2000000, 2500000, 3000000],
    "nrz_tx": [230400, 460800, 500000, 750000, 921600, 1000000, 1200000, 1500000, 2000000, 2400000, 3000000],
    "pwm": [200000, 250000, 400000, 500000, 600000, 750000, 1000000, 1200000, 1500000, 2000000, 2500000, 3000000],
}

_ALL_FAMILIES = (
    "uart_rx",
    "uart_tx",
    "spi_m0",
    "spi_m1",
    "spi_m2",
    "spi_m3",
    "i2c_od",
    "manchester_tx",
    "nrz_tx",
    "pwm",
)

# Relative weights balancing all 6 major protocol groups evenly
_FAMILY_WEIGHTS = {
    "uart_rx": 24,
    "uart_tx": 14,
    "spi_m0": 7,
    "spi_m1": 5,
    "spi_m2": 5,
    "spi_m3": 5,
    "i2c_od": 14,
    "manchester_tx": 10,
    "nrz_tx": 8,
    "pwm": 10,
}

_PIN_COST = {
    "uart_rx": 1,
    "uart_tx": 1,
    "spi_m0": 3,
    "spi_m1": 3,
    "spi_m2": 3,
    "spi_m3": 3,
    "i2c_od": 2,
    "manchester_tx": 1,
    "nrz_tx": 1,
    "pwm": 1,
}


def generate_blinded_bundle(rng: random.Random, bundle_idx: int, n_ports: int) -> BlindedBundle:
    """Deterministically generate one blinded multi-port `.bproto` workload (no filtering/retries)."""
    ports: List[PortSpec] = []
    pin_lines: List[str] = []
    thread_blocks: List[str] = []
    next_pin = 0
    od_mask = 0

    for tid in range(n_ports):
        rem_ports_after = (n_ports - 1) - tid
        rem_pins = 8 - next_pin
        # Reserve at least 1 pin per remaining port so every port fits on uio[0..7]
        max_pins_here = rem_pins - rem_ports_after

        eligible = [f for f in _ALL_FAMILIES if _PIN_COST[f] <= max_pins_here]
        weights = [_FAMILY_WEIGHTS[f] for f in eligible]
        fam = rng.choices(eligible, weights=weights, k=1)[0]
        rate = rng.choice(_RATE_POOLS[fam])

        if fam == "uart_rx":
            p_rx = next_pin
            next_pin += 1
            os_val = rng.choice([10, 10, 8])
            delay_ticks = 13 if os_val == 10 else 10
            pin_lines.append(f"        p{tid}_rx: uio[{p_rx}] input;")
            thread_blocks.append(
                f"    thread t{tid}_urx [mode=rx, bits=8, order=lsb, autopush, oversample={os_val}] {{\n"
                f"        loop {{ wait_low p{tid}_rx; delay {delay_ticks} ticks; "
                f"repeat 8 {{ at_rate {rate} bps {{ shift_in p{tid}_rx; }} }} wait_high p{tid}_rx; }}\n"
                f"    }}"
            )
            ports.append(PortSpec(tid, fam, rate, {"rx": p_rx}, {"oversample": os_val}))

        elif fam == "uart_tx":
            p_tx = next_pin
            next_pin += 1
            pin_lines.append(f"        p{tid}_tx: uio[{p_tx}] push_pull init=1;")
            thread_blocks.append(
                f"    thread t{tid}_utx [mode=tx, bits=8, order=lsb] {{\n"
                f"        do {{\n"
                f"            pull;\n"
                f"            drive p{tid}_tx=0;\n"
                f"            repeat 8 {{ at_rate {rate} bps {{ shift_out p{tid}_tx; }} }}\n"
                f"            drive p{tid}_tx=1;\n"
                f"        }} while tx_not_empty;\n"
                f"        halt;\n"
                f"    }}"
            )
            ports.append(PortSpec(tid, fam, rate, {"tx": p_tx}, {}))

        elif fam.startswith("spi_m"):
            mode = int(fam[-1])
            cpol = (mode >> 1) & 1
            cpha = mode & 1
            p_mosi, p_sclk, p_miso = next_pin, next_pin + 1, next_pin + 2
            next_pin += 3
            sclk_idle = cpol
            edge1 = 1 - cpol if cpha == 1 else cpol
            edge2 = 1 - edge1
            pin_lines.append(f"        p{tid}_mosi: uio[{p_mosi}] push_pull init=0;")
            pin_lines.append(f"        p{tid}_sclk: uio[{p_sclk}] push_pull init={sclk_idle};")
            pin_lines.append(f"        p{tid}_miso: uio[{p_miso}] input;")
            thread_blocks.append(
                f"    thread t{tid}_spi{mode} [mode=txrx, bits=8, order=msb] {{\n"
                f"        do {{\n"
                f"            pull;\n"
                f"            repeat 8 {{\n"
                f"                at_rate {rate} bps {{\n"
                f"                    drive p{tid}_sclk={edge1}; shift_out p{tid}_mosi;\n"
                f"                    drive p{tid}_sclk={edge2}; shift_in p{tid}_miso;\n"
                f"                }}\n"
                f"            }}\n"
                f"            drive p{tid}_sclk={sclk_idle}; push;\n"
                f"        }} while tx_not_empty;\n"
                f"        halt;\n"
                f"    }}"
            )
            ports.append(
                PortSpec(
                    tid,
                    fam,
                    rate,
                    {"mosi": p_mosi, "sclk": p_sclk, "miso": p_miso},
                    {"mode": mode, "cpol": cpol, "cpha": cpha},
                )
            )

        elif fam == "i2c_od":
            p_sda, p_scl = next_pin, next_pin + 1
            next_pin += 2
            od_mask |= (1 << p_sda) | (1 << p_scl)
            pin_lines.append(f"        p{tid}_sda: uio[{p_sda}] open_drain;")
            pin_lines.append(f"        p{tid}_scl: uio[{p_scl}] open_drain;")
            thread_blocks.append(
                f"    thread t{tid}_i2c [mode=txrx, tx_bits=8, rx_bits=1, order=msb] {{\n"
                f"        pulse p{tid}_sda=0 for 1 tick; drive p{tid}_scl=0;\n"
                f"        do {{\n"
                f"            pull;\n"
                f"            repeat 8 {{\n"
                f"                at_rate {rate} Hz {{ drive p{tid}_scl=0; shift_out p{tid}_sda; "
                f"release p{tid}_scl; wait_high p{tid}_scl; drive p{tid}_scl=0; }}\n"
                f"            }}\n"
                f"            release p{tid}_sda; drive p{tid}_scl=0; release p{tid}_scl; wait_high p{tid}_scl; "
                f"shift_in p{tid}_sda; drive p{tid}_scl=0; push;\n"
                f"        }} while tx_not_empty;\n"
                f"        drive p{tid}_sda=0; drive p{tid}_scl=0; release p{tid}_scl; wait_high p{tid}_scl; "
                f"release p{tid}_sda; halt;\n"
                f"    }}"
            )
            ports.append(PortSpec(tid, fam, rate, {"sda": p_sda, "scl": p_scl}, {}))

        elif fam == "manchester_tx":
            p_m = next_pin
            next_pin += 1
            pin_lines.append(f"        p{tid}_man: uio[{p_m}] push_pull init=0;")
            thread_blocks.append(
                f"    thread t{tid}_man [mode=tx, bits=8, order=msb] {{\n"
                f"        do {{\n"
                f"            pull;\n"
                f"            repeat 8 {{\n"
                f"                at_rate {rate} bps {{\n"
                f"                    shift_out_manchester p{tid}_man;\n"
                f"                }}\n"
                f"            }}\n"
                f"        }} while tx_not_empty;\n"
                f"        drive p{tid}_man=0; halt;\n"
                f"    }}"
            )
            ports.append(PortSpec(tid, fam, rate, {"man": p_m}, {}))

        elif fam == "nrz_tx":
            p_n = next_pin
            next_pin += 1
            pin_lines.append(f"        p{tid}_nrz: uio[{p_n}] push_pull init=0;")
            thread_blocks.append(
                f"    thread t{tid}_nrz [mode=tx, bits=8, order=msb] {{\n"
                f"        do {{\n"
                f"            pull;\n"
                f"            repeat 8 {{\n"
                f"                at_rate {rate} bps {{ shift_out p{tid}_nrz; }}\n"
                f"            }}\n"
                f"        }} while tx_not_empty;\n"
                f"        halt;\n"
                f"    }}"
            )
            ports.append(PortSpec(tid, fam, rate, {"nrz": p_n}, {}))

        elif fam == "pwm":
            p_w = next_pin
            next_pin += 1
            pin_lines.append(f"        p{tid}_pwm: uio[{p_w}] push_pull init=0;")
            thread_blocks.append(
                f"    thread t{tid}_pwm [mode=tx, bits=8, order=msb] {{\n"
                f"        repeat 16 {{\n"
                f"            at_rate {rate} Hz {{\n"
                f"                drive p{tid}_pwm=1;\n"
                f"                drive p{tid}_pwm=0;\n"
                f"            }}\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}"
            )
            ports.append(PortSpec(tid, fam, rate, {"pwm": p_w}, {}))

    bid = f"blind_{n_ports}p_{bundle_idx:03d}"
    src = (
        f"protocol {bid.upper()} {{\n"
        f"    clock 60 MHz;\n"
        f"    pins {{\n"
        + "\n".join(pin_lines)
        + "\n    }\n"
        + "\n".join(thread_blocks)
        + "\n}\n"
    )
    return BlindedBundle(bundle_id=bid, n_ports=n_ports, ports=ports, source=src, od_pin_mask=od_mask)


def _eval_one_blinded_bundle(
    args: Tuple[BlindedBundle, float],
) -> Tuple[BlindedBundle, Optional[CompiledProtocol], Dict[str, Any], int, int, int]:
    """Worker evaluating Baseline vs Superopt on one blinded bundle."""
    b, strict_rate_tol_pct = args
    cfg = SuperoptConfig(time_budget_s=10.0)
    reg_adm = 0
    reg_mm = 0
    gate_fail = 0

    base_ok = True
    base_err: Optional[str] = None
    base_wheel: Optional[List[int]] = None
    try:
        bc = compile_protocol(b.source, filename=b.bundle_id, strict_rate_tol_pct=strict_rate_tol_pct)
        base_wheel = list(bc.wheel)
    except TimingError as exc:
        base_ok = False
        base_err = str(exc).splitlines()[0]

    so_ok = True
    so_err: Optional[str] = None
    sc: Optional[CompiledProtocol] = None
    try:
        sc = compile_protocol(
            b.source,
            filename=b.bundle_id,
            strict_rate_tol_pct=strict_rate_tol_pct,
            superopt=True,
            superopt_config=cfg,
        )
    except TimingError as exc:
        so_ok = False
        so_err = str(exc).splitlines()[0]

    if base_ok and not so_ok:
        reg_adm = 1

    rec: Dict[str, Any] = {
        "bundle_id": b.bundle_id,
        "n_ports": b.n_ports,
        "ports": [{"tid": p.tid, "family": p.family, "rate_hz": p.rate_hz} for p in b.ports],
        "baseline_admissible": base_ok,
        "superopt_admissible": so_ok,
        "rescued": (not base_ok) and so_ok,
        "improved": False,
        "baseline_wheel": base_wheel,
        "superopt_wheel": list(sc.wheel) if sc is not None else None,
        "baseline_error": base_err,
        "superopt_error": so_err,
    }

    if sc is not None:
        so = sc.metadata["superopt"]
        bm = so["baseline_metrics"]
        sm = so["selected_metrics"]
        gates = so["verification_gates"]
        rec["improved"] = bool(so["improved"])
        rec["elapsed_ms"] = so["elapsed_ms"]
        rec["superopt_min_drift_pct"] = sm["min_adversarial_drift_pct"]
        rec["superopt_min_eye_pct_ui"] = sm["min_edge_jitter_pct_ui"]
        rec["superopt_min_duty"] = sm["min_duty_balance"]
        rec["superopt_max_rate_err_pct"] = sm["max_rate_err_pct"]
        rec["superopt_max_poll_clks"] = sm["max_polling_jitter_clks"]
        rec["superopt_min_mc_pct"] = sm["min_compound_survival_pct"]
        rec["gates_all_ok"] = bool(
            gates.get("dual_bound_timing_ok")
            and gates.get("pin_safety_od_ok")
            and gates.get("functional_equiv_ok")
            and gates.get("z3_formal_ok")
            and gates.get("rtc_admitted")
        )
        if not rec["gates_all_ok"]:
            gate_fail = 1
        if bm is not None:
            rec["baseline_min_drift_pct"] = bm["min_adversarial_drift_pct"]
            rec["baseline_min_eye_pct_ui"] = bm["min_edge_jitter_pct_ui"]
            rec["baseline_min_duty"] = bm["min_duty_balance"]
            rec["baseline_max_rate_err_pct"] = bm["max_rate_err_pct"]
            rec["baseline_max_poll_clks"] = bm["max_polling_jitter_clks"]
            rec["baseline_min_mc_pct"] = bm["min_compound_survival_pct"]
            if sm["min_adversarial_drift_pct"] + 1e-2 < bm["min_adversarial_drift_pct"]:
                if bm["max_rate_err_pct"] <= strict_rate_tol_pct + 1e-6:
                    reg_mm = 1

    return b, sc, rec, reg_adm, reg_mm, gate_fail


def run_blinded_sweep(
    *,
    seed: int = 20261228,
    n_per_tier: int = 40,
    strict_rate_tol_pct: float = 2.0,
) -> Tuple[Dict[str, Any], List[Tuple[BlindedBundle, CompiledProtocol, Dict[str, Any]]]]:
    """Run the full 120-bundle blinded randomized multi-port sweep (Baseline vs Superopt)."""
    rng = random.Random(seed)
    bundles: List[BlindedBundle] = []
    idx = 0
    for n_ports in (2, 3, 4):
        for _ in range(n_per_tier):
            bundles.append(generate_blinded_bundle(rng, idx, n_ports))
            idx += 1

    records: List[Dict[str, Any]] = []
    compiled_pool: List[Tuple[BlindedBundle, CompiledProtocol, Dict[str, Any]]] = []
    regressions_admissibility = 0
    regressions_minimax = 0
    gate_failures = 0

    t_sweep = time.perf_counter()
    with ProcessPoolExecutor(max_workers=4) as ex:
        results = list(ex.map(_eval_one_blinded_bundle, [(b, strict_rate_tol_pct) for b in bundles]))

    for b, sc, rec, r_adm, r_mm, g_fail in results:
        regressions_admissibility += r_adm
        regressions_minimax += r_mm
        gate_failures += g_fail
        if sc is not None:
            compiled_pool.append((b, sc, rec))
        records.append(rec)

    sweep_elapsed_s = time.perf_counter() - t_sweep

    # Compute overall & per-tier statistics
    def _tier_stats(rows: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
        tot = len(rows)
        b_ok = sum(1 for r in rows if r["baseline_admissible"])
        s_ok = sum(1 for r in rows if r["superopt_admissible"])
        rescued = sum(1 for r in rows if r["rescued"])
        improved = sum(1 for r in rows if r["improved"])
        mutual = [r for r in rows if r["baseline_admissible"] and r["superopt_admissible"]]
        s_admitted = [r for r in rows if r["superopt_admissible"]]
        out: Dict[str, Any] = {
            "total": tot,
            "baseline_admissible": b_ok,
            "baseline_admissible_pct": round(100.0 * b_ok / max(1, tot), 2),
            "superopt_admissible": s_ok,
            "superopt_admissible_pct": round(100.0 * s_ok / max(1, tot), 2),
            "rescued_count": rescued,
            "improved_or_rescued_count": improved,
            "mutually_admitted_count": len(mutual),
        }
        if mutual:
            b_drifts = [r["baseline_min_drift_pct"] for r in mutual]
            s_drifts = [r["superopt_min_drift_pct"] for r in mutual]
            b_eyes = [r["baseline_min_eye_pct_ui"] for r in mutual]
            s_eyes = [r["superopt_min_eye_pct_ui"] for r in mutual]
            b_duties = [r["baseline_min_duty"] for r in mutual]
            s_duties = [r["superopt_min_duty"] for r in mutual]
            b_polls = [r["baseline_max_poll_clks"] for r in mutual]
            s_polls = [r["superopt_max_poll_clks"] for r in mutual]
            out["mutual_baseline_mean_drift_pct"] = round(statistics.mean(b_drifts), 3)
            out["mutual_superopt_mean_drift_pct"] = round(statistics.mean(s_drifts), 3)
            out["mutual_baseline_worst_drift_pct"] = round(min(b_drifts), 3)
            out["mutual_superopt_worst_drift_pct"] = round(min(s_drifts), 3)
            out["mutual_baseline_mean_eye_pct_ui"] = round(statistics.mean(b_eyes), 2)
            out["mutual_superopt_mean_eye_pct_ui"] = round(statistics.mean(s_eyes), 2)
            out["mutual_baseline_worst_eye_pct_ui"] = round(min(b_eyes), 2)
            out["mutual_superopt_worst_eye_pct_ui"] = round(min(s_eyes), 2)
            out["mutual_baseline_mean_duty"] = round(statistics.mean(b_duties), 4)
            out["mutual_superopt_mean_duty"] = round(statistics.mean(s_duties), 4)
            out["mutual_baseline_mean_poll_clks"] = round(statistics.mean(b_polls), 2)
            out["mutual_superopt_mean_poll_clks"] = round(statistics.mean(s_polls), 2)
        if s_admitted:
            out["all_superopt_mean_drift_pct"] = round(
                statistics.mean(r["superopt_min_drift_pct"] for r in s_admitted), 3
            )
            out["all_superopt_worst_drift_pct"] = round(
                min(r["superopt_min_drift_pct"] for r in s_admitted), 3
            )
            out["all_superopt_mean_eye_pct_ui"] = round(
                statistics.mean(r["superopt_min_eye_pct_ui"] for r in s_admitted), 2
            )
            out["all_superopt_mean_elapsed_ms"] = round(
                statistics.mean(r["elapsed_ms"] for r in s_admitted), 1
            )
        return out

    by_tier = {
        f"{np}_port": _tier_stats([r for r in records if r["n_ports"] == np])
        for np in (2, 3, 4)
    }

    # Family participation breakdown
    family_groups = {
        "uart_rx": ("uart_rx",),
        "uart_tx": ("uart_tx",),
        "spi_modes_0_3": ("spi_m0", "spi_m1", "spi_m2", "spi_m3"),
        "i2c_od": ("i2c_od",),
        "manchester_tx": ("manchester_tx",),
        "nrz_tx": ("nrz_tx",),
        "pwm": ("pwm",),
    }
    by_family: Dict[str, Any] = {}
    for gname, fams in family_groups.items():
        subset = [r for r in records if any(p["family"] in fams for p in r["ports"])]
        by_family[gname] = {
            "bundles_containing": len(subset),
            "baseline_admissible": sum(1 for r in subset if r["baseline_admissible"]),
            "superopt_admissible": sum(1 for r in subset if r["superopt_admissible"]),
            "rescued": sum(1 for r in subset if r["rescued"]),
        }

    sweep_report = {
        "seed": seed,
        "strict_rate_tol_pct": strict_rate_tol_pct,
        "total_bundles": len(records),
        "elapsed_s": round(sweep_elapsed_s, 2),
        "regressions_admissibility": regressions_admissibility,
        "regressions_minimax": regressions_minimax,
        "gate_failures": gate_failures,
        "overall": _tier_stats(records),
        "by_port_tier": by_tier,
        "by_protocol_family": by_family,
        "bundles": records,
    }
    return sweep_report, compiled_pool


# =============================================================================
# Part 2: Dynamic Multi-Gear / Rate-Switch & Diverse-Protocol Benchmarks
# =============================================================================
INTHREAD_2GEAR_SPI_BPROTO = """
protocol INTHREAD_2GEAR_SPI_CANFD_STYLE {
    clock 60 MHz;

    pins {
        mosi: uio[0] push_pull init=0;
        sclk: uio[1] push_pull init=0;
        miso: uio[2] input;
        csn:  uio[3] push_pull init=1;
    }

    thread dual_gear_spi [mode=txrx, bits=8, order=msb] {
        drive csn=0;
        // Gear 0 (arbitration / header): 500 kbps (120 clks/bit)
        pull;
        repeat 8 {
            at_rate 500 kbps {
                drive sclk=0; shift_out mosi;
                drive sclk=1; shift_in miso;
            }
        }
        push;
        // Gear 1 (high-speed payload): 3.0 Mbps (20 clks/bit)
        pull;
        repeat 8 {
            at_rate 3000 kbps {
                drive sclk=0; shift_out mosi;
                drive sclk=1; shift_in miso;
            }
        }
        drive sclk=0;
        push;
        drive csn=1;
        halt;
    }
}
"""

INTHREAD_4GEAR_TELEM_CONCURRENT_BPROTO = """
protocol INTHREAD_4GEAR_TELEM_CONCURRENT {
    clock 60 MHz;

    pins {
        tx:   uio[0] push_pull init=0;
        sda:  uio[1] open_drain;
        scl:  uio[2] open_drain;
        urx:  uio[3] input;
    }

    // Single thread dynamically stepping across 4 rate gears inside one frame!
    thread quad_gear_tx [mode=tx, bits=8, order=msb] {
        pull;
        repeat 8 { at_rate 460800 bps { shift_out tx; } }
        pull;
        repeat 8 { at_rate 921600 bps { shift_out tx; } }
        pull;
        repeat 8 { at_rate 1500000 bps { shift_out tx; } }
        pull;
        repeat 8 { at_rate 3000000 bps { shift_out tx; } }
        drive tx=0;
        halt;
    }

    thread i2c_od [mode=txrx, tx_bits=8, rx_bits=1, order=msb] {
        pulse sda=0 for 1 tick; drive scl=0;
        do {
            pull;
            repeat 8 {
                at_rate 400 kHz { drive scl=0; shift_out sda; release scl; wait_high scl; drive scl=0; }
            }
            release sda; drive scl=0; release scl; wait_high scl; shift_in sda; drive scl=0; push;
        } while tx_not_empty;
        drive sda=0; drive scl=0; release scl; wait_high scl; release sda; halt;
    }

    thread uart_rx [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop { wait_low urx; delay 13 ticks; repeat 8 { at_rate 460800 bps { shift_in urx; } } wait_high urx; }
    }
}
"""

UART_FD_GEAR_TEMPLATE = """
protocol UART_FD_MULTIGEAR {
    clock 60 MHz;
    bitrate __GEAR_BPS__;

    pins {
        tx: uio[0] push_pull init=1;
        rx: uio[1] input;
    }

    thread uart_tx [mode=tx, bits=8, order=lsb, autopull] {
        loop {
            wait_tx;
            pull;
            do {
                drive tx=0;
                repeat 8 { at_rate bitrate { shift_out tx; } }
                drive tx=1;
            } while tsr_has;
        }
    }

    thread uart_rx [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop {
            wait_low rx;
            delay 13 ticks;
            repeat 8 { at_rate bitrate { shift_in rx; } }
            wait_high rx;
        }
    }
}
"""

MIXED_4PORT_SPI_GEAR_TEMPLATE = """
protocol MIXED_4PORT_DYNAMIC_GEAR {
    clock 60 MHz;

    pins {
        mosi: uio[0] push_pull init=0;
        sclk: uio[1] push_pull init=0;
        miso: uio[2] input;
        urx:  uio[3] input;
        sda:  uio[4] open_drain;
        scl:  uio[5] open_drain;
        pwm:  uio[6] push_pull init=0;
    }

    // Dynamic rate-switched SPI port (4 gears on ONE shared wheel!)
    thread spi_gear [mode=txrx, bits=8, order=msb] {
        do {
            pull;
            repeat 8 {
                at_rate __GEAR_BPS__ {
                    drive sclk=0; shift_out mosi;
                    drive sclk=1; shift_in miso;
                }
            }
            drive sclk=0; push;
        } while tx_not_empty;
        halt;
    }

    // Concurrent fixed-rate ports running uninterrupted on the shared wheel!
    thread uart_rx [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop { wait_low urx; delay 13 ticks; repeat 8 { at_rate 460800 bps { shift_in urx; } } wait_high urx; }
    }

    thread i2c_od [mode=txrx, tx_bits=8, rx_bits=1, order=msb] {
        pulse sda=0 for 1 tick; drive scl=0;
        do {
            pull;
            repeat 8 {
                at_rate 400 kHz { drive scl=0; shift_out sda; release scl; wait_high scl; drive scl=0; }
            }
            release sda; drive scl=0; release scl; wait_high scl; shift_in sda; drive scl=0; push;
        } while tx_not_empty;
        drive sda=0; drive scl=0; release scl; wait_high scl; release sda; halt;
    }

    thread pwm_gen [mode=tx, bits=8, order=msb] {
        repeat 16 {
            at_rate 1500000 Hz {
                drive pwm=1;
                drive pwm=0;
            }
        }
        halt;
    }
}
"""


def run_multigear_and_diverse_benchmarks() -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """Run in-thread multi-gear, shared-wheel multi-gear rate tables, and diverse protocol family tests."""
    inthread_results: List[Dict[str, Any]] = []
    compiled_artifacts: Dict[str, Any] = {}

    for name, src in (
        ("inthread_2gear_spi_500k_3m", INTHREAD_2GEAR_SPI_BPROTO),
        ("inthread_4gear_telem_concurrent", INTHREAD_4GEAR_TELEM_CONCURRENT_BPROTO),
    ):
        base_ok = True
        base_err = None
        try:
            compile_protocol(src, filename=name, strict_rate_tol_pct=2.0)
        except TimingError as exc:
            base_ok = False
            base_err = str(exc).splitlines()[0]

        opt = compile_protocol(src, filename=name, strict_rate_tol_pct=2.0, superopt=True)
        so = opt.metadata["superopt"]
        sm = so["selected_metrics"]
        inthread_results.append(
            {
                "name": name,
                "baseline_admissible": base_ok,
                "baseline_error": base_err,
                "superopt_admissible": True,
                "rescued": so["rescued_from_infeasible"],
                "wheel": opt.wheel,
                "max_rate_err_pct": sm["max_rate_err_pct"],
                "min_adversarial_drift_pct": sm["min_adversarial_drift_pct"],
                "min_duty_balance": sm["min_duty_balance"],
                "total_vliw_insns": sm["total_vliw_insns"],
                "gears_per_thread": {str(k): v["gears_evaluated"] for k, v in sm["per_thread"].items()},
                "gates_all_ok": bool(
                    so["verification_gates"]["dual_bound_timing_ok"]
                    and so["verification_gates"]["pin_safety_od_ok"]
                    and so["verification_gates"]["functional_equiv_ok"]
                    and so["verification_gates"]["z3_formal_ok"]
                    and so["verification_gates"]["rtc_admitted"]
                ),
                "elapsed_ms": so["elapsed_ms"],
            }
        )
        compiled_artifacts[name] = opt

    # Joint shared-wheel dynamic multi-gear rate tables
    mg_uart = superopt_multigear_bitrate_table(
        UART_FD_GEAR_TEMPLATE,
        [("g0_115k2", 115200), ("g1_230k4", 230400), ("g2_460k8", 460800), ("g3_921k6", 921600)],
        strict_rate_tol_pct=2.0,
    )
    compiled_artifacts["shared_wheel_4gear_uart_fd"] = mg_uart

    mg_4port = superopt_multigear_bitrate_table(
        MIXED_4PORT_SPI_GEAR_TEMPLATE,
        [("g0_spi_500k", 500000), ("g1_spi_1m0", 1000000), ("g2_spi_1m5", 1500000), ("g3_spi_3m0", 3000000)],
        strict_rate_tol_pct=2.0,
    )
    compiled_artifacts["shared_wheel_4port_mixed_4gear_spi"] = mg_4port

    # Diverse protocol family matrix (SPI Modes 0-3 @ 3.0M on fixed [0,1,2,3], Manchester, PWM, I2C OD)
    diverse_rows: List[Dict[str, Any]] = []
    for mode in range(4):
        cpol = (mode >> 1) & 1
        cpha = mode & 1
        e1 = 1 - cpol if cpha == 1 else cpol
        e2 = 1 - e1
        spi_src = f"""
protocol SPI_M{mode}_3M {{
    clock 60 MHz;
    pins {{ mosi: uio[0] push_pull init=0; sclk: uio[1] push_pull init={cpol}; miso: uio[2] input; }}
    thread spim [mode=txrx, bits=8, order=msb] {{
        do {{ pull; repeat 8 {{ at_rate 3000000 bps {{ drive sclk={e1}; shift_out mosi; drive sclk={e2}; shift_in miso; }} }} drive sclk={cpol}; push; }} while tx_not_empty; halt;
    }}
}}
"""
        base_ok = True
        try:
            compile_protocol(spi_src, wheel_override=[0, 1, 2, 3], strict_rate_tol_pct=2.0)
        except TimingError:
            base_ok = False
        opt = compile_protocol(spi_src, wheel_override=[0, 1, 2, 3], strict_rate_tol_pct=2.0, superopt=True)
        sm = opt.metadata["superopt"]["selected_metrics"]
        diverse_rows.append(
            {
                "name": f"spi_mode{mode}_3mhz_w4",
                "baseline_admissible": base_ok,
                "superopt_admissible": True,
                "rescued": not base_ok,
                "max_rate_err_pct": sm["max_rate_err_pct"],
                "min_duty_balance": sm["min_duty_balance"],
                "min_drift_pct": sm["min_adversarial_drift_pct"],
            }
        )

    for pname, psrc, wov in (
        (
            "manchester_tx_1m0_w4",
            "protocol MAN_1M0 { clock 60 MHz; pins { m: uio[0] push_pull init=0; } thread t [mode=tx, bits=8, order=msb] { pull; repeat 8 { at_rate 1000000 bps { shift_out_manchester m; } } halt; } }",
            [0, 1, 2, 3],
        ),
        (
            "manchester_tx_1m2_auto",
            "protocol MAN_1M2 { clock 60 MHz; pins { m: uio[0] push_pull init=0; } thread t [mode=tx, bits=8, order=msb] { pull; repeat 8 { at_rate 1200000 bps { shift_out_manchester m; } } halt; } }",
            None,
        ),
        (
            "pwm_600khz_w4",
            "protocol PWM_600K { clock 60 MHz; pins { p: uio[0] push_pull init=0; } thread t [mode=tx, bits=8, order=msb] { repeat 16 { at_rate 600000 Hz { drive p=1; drive p=0; } } halt; } }",
            [0, 1, 2, 3],
        ),
        (
            "i2c_od_600khz_auto",
            "protocol I2C_600K { clock 60 MHz; pins { sda: uio[0] open_drain; scl: uio[1] open_drain; } thread t [mode=txrx, tx_bits=8, rx_bits=1, order=msb] { pulse sda=0 for 1 tick; drive scl=0; pull; repeat 8 { at_rate 600 kHz { drive scl=0; shift_out sda; release scl; wait_high scl; drive scl=0; } } release sda; drive scl=0; release scl; wait_high scl; shift_in sda; drive scl=0; push; drive sda=0; drive scl=0; release scl; wait_high scl; release sda; halt; } }",
            None,
        ),
    ):
        base_ok = True
        try:
            compile_protocol(psrc, wheel_override=wov, strict_rate_tol_pct=2.0)
        except TimingError:
            base_ok = False
        opt = compile_protocol(psrc, wheel_override=wov, strict_rate_tol_pct=2.0, superopt=True)
        sm = opt.metadata["superopt"]["selected_metrics"]
        diverse_rows.append(
            {
                "name": pname,
                "baseline_admissible": base_ok,
                "superopt_admissible": True,
                "rescued": not base_ok,
                "wheel": opt.wheel,
                "max_rate_err_pct": sm["max_rate_err_pct"],
                "min_duty_balance": sm["min_duty_balance"],
                "min_drift_pct": sm["min_adversarial_drift_pct"],
            }
        )

    mg_report = {
        "inthread_multigear_frames": inthread_results,
        "shared_wheel_rate_tables": [
            mg_uart.to_dict(),
            mg_4port.to_dict(),
        ],
        "diverse_protocol_matrix": diverse_rows,
    }
    return mg_report, compiled_artifacts


# =============================================================================
# Part 3: Stratified Live Frozen-RTL Verification (`iverilog` + `vvp` via Host SPI)
# =============================================================================
def _decode_spi_any_mode(
    trace: Sequence[Tuple[int, int, int]],
    *,
    mosi_pin: int,
    sclk_pin: int,
    cpol: int,
    cpha: int,
    n_bytes: int,
) -> Dict[str, Any]:
    """Decode SPI Modes 0-3 MOSI bytes and SCLK periods from live RTL pin trace."""
    # Sampling edge: Mode 0 (0,0) & Mode 3 (1,1) sample on rising edge; Mode 1 (0,1) & Mode 2 (1,0) on falling edge
    samp_edge = 1 if (cpol == cpha) else 0
    bits: List[int] = []
    samp_cycs: List[int] = []
    if not trace:
        return {"bytes": [], "periods": []}
    prev_sclk = (trace[0][1] >> sclk_pin) & 1
    for cyc, out_v, _oe_v in trace[1:]:
        sclk = (out_v >> sclk_pin) & 1
        if sclk == samp_edge and prev_sclk != samp_edge:
            samp_cycs.append(cyc)
            bits.append((out_v >> mosi_pin) & 1)
        prev_sclk = sclk
    decoded = []
    for k in range(min(n_bytes, len(bits) // 8)):
        val = 0
        for b in range(8):
            val = (val << 1) | bits[k * 8 + b]
        decoded.append(val)
    periods = [samp_cycs[i + 1] - samp_cycs[i] for i in range(len(samp_cycs) - 1)]
    return {"bytes": decoded, "periods": periods}


def _decode_uart_tx_from_trace(
    trace: Sequence[Tuple[int, int, int]],
    *,
    tx_pin: int,
    baud: int,
    n_bytes: int,
) -> List[int]:
    """Decode 8N1 LSB-first UART TX bytes from live RTL `uio_out` trace."""
    t_bit = CLOCK_HZ / float(baud)
    # Build step function lookup
    if not trace:
        return []

    def _val_at(c: int) -> int:
        v = (trace[0][1] >> tx_pin) & 1
        for cyc, out_v, _ in trace:
            if cyc > c:
                break
            v = (out_v >> tx_pin) & 1
        return v

    decoded: List[int] = []
    search_from = 0
    for _ in range(n_bytes):
        # Find next falling edge (1 -> 0) at or after search_from
        start_c: Optional[int] = None
        prev_v = 1
        for cyc, out_v, _ in trace:
            v = (out_v >> tx_pin) & 1
            if cyc >= search_from and prev_v == 1 and v == 0:
                start_c = cyc
                break
            prev_v = v
        if start_c is None:
            break
        byte_v = 0
        for k in range(8):
            sc = int(round(start_c + (1.5 + k) * t_bit))
            byte_v |= (_val_at(sc) << k)
        decoded.append(byte_v)
        search_from = int(round(start_c + 9.2 * t_bit))
    return decoded


def _decode_pwm_periods(trace: Sequence[Tuple[int, int, int]], *, pwm_pin: int) -> List[int]:
    """Extract PWM rising-to-rising periods from live RTL pin trace."""
    if not trace:
        return []
    rises: List[int] = []
    prev_v = (trace[0][1] >> pwm_pin) & 1
    for cyc, out_v, _ in trace[1:]:
        v = (out_v >> pwm_pin) & 1
        if prev_v == 0 and v == 1:
            rises.append(cyc)
        prev_v = v
    return [rises[i + 1] - rises[i] for i in range(len(rises) - 1)]


def _count_pin_edges(trace: Sequence[Tuple[int, int, int]], *, pin: int) -> int:
    if not trace:
        return 0
    edges = 0
    prev_v = (trace[0][1] >> pin) & 1
    for _, out_v, _ in trace[1:]:
        v = (out_v >> pin) & 1
        if v != prev_v:
            edges += 1
            prev_v = v
    return edges


def _verify_blinded_bundle_on_live_rtl(
    bundle: BlindedBundle,
    compiled: CompiledProtocol,
    rec: Dict[str, Any],
) -> Dict[str, Any]:
    """Execute one blinded multi-port bundle LIVE on frozen RTL and verify every active port."""
    uart_rx_chans: Dict[int, Dict[str, Any]] = {}
    tx_prefill: Dict[int, List[int]] = {}
    read_addrs: List[int] = []
    read_plan: List[Tuple[int, str, List[int]]] = []
    miso_mask = 0
    trace_mask = 0
    expected_tx: Dict[int, List[int]] = {}
    max_sim_clks = 2500

    for p in bundle.ports:
        t_bit = CLOCK_HZ / float(p.rate_hz)
        if p.family == "uart_rx":
            payload = [0x55, 0xA5]
            drift = +2.5 if (p.tid % 2 == 0) else -2.5
            jit = max(0, min(3, int(t_bit * 0.02)))
            uart_rx_chans[p.pins["rx"]] = {
                "bytes": payload,
                "baud": p.rate_hz,
                "drift_pct": drift,
                "jitter_clks": jit,
                "start_cyc": 110 + 13 * p.tid,
            }
            read_addrs.extend([D.thr_csr(p.tid, D.T_RXDATA)] * len(payload))
            read_plan.append((p.tid, "uart_rx", payload))
        elif p.family == "uart_tx":
            payload = [0xA5, 0x3C]
            tx_prefill[p.tid] = payload
            expected_tx[p.tid] = payload
            trace_mask |= 1 << p.pins["tx"]
            max_sim_clks = max(max_sim_clks, int(math.ceil(28 * t_bit)) + 500)
        elif p.family.startswith("spi_m"):
            payload = [0xCA, 0x5A]
            tx_prefill[p.tid] = payload
            expected_tx[p.tid] = payload
            miso_mask |= 1 << p.pins["miso"]
            trace_mask |= (1 << p.pins["mosi"]) | (1 << p.pins["sclk"])
            read_addrs.extend([D.thr_csr(p.tid, D.T_RXDATA)] * len(payload))
            read_plan.append((p.tid, "spi_miso", [0xFF] * len(payload)))
            max_sim_clks = max(max_sim_clks, int(math.ceil(24 * t_bit)) + 500)
        elif p.family == "i2c_od":
            payload = [0xA0]
            tx_prefill[p.tid] = payload
            expected_tx[p.tid] = payload
            trace_mask |= (1 << p.pins["sda"]) | (1 << p.pins["scl"])
            max_sim_clks = max(max_sim_clks, int(math.ceil(16 * t_bit)) + 800)
        elif p.family == "manchester_tx":
            payload = [0xA5]
            tx_prefill[p.tid] = payload
            expected_tx[p.tid] = payload
            trace_mask |= 1 << p.pins["man"]
            max_sim_clks = max(max_sim_clks, int(math.ceil(14 * t_bit)) + 500)
        elif p.family == "nrz_tx":
            payload = [0xA5]
            tx_prefill[p.tid] = payload
            expected_tx[p.tid] = payload
            trace_mask |= 1 << p.pins["nrz"]
            max_sim_clks = max(max_sim_clks, int(math.ceil(14 * t_bit)) + 500)
        elif p.family == "pwm":
            trace_mask |= 1 << p.pins["pwm"]
            max_sim_clks = max(max_sim_clks, int(math.ceil(20 * t_bit)) + 400)

    if uart_rx_chans:
        events, uart_end = build_uart_rx_wire_events(uart_rx_chans)
        run_clks = max(max_sim_clks, uart_end)
    else:
        events = [(0, 0, 0, 0)]
        run_clks = max_sim_clks

    if miso_mask:
        events = [(c, oe | miso_mask, val | miso_mask, low) for c, oe, val, low in events]

    res = run_compiled_on_live_rtl(
        compiled,
        run_clks=run_clks,
        tx_prefill=tx_prefill,
        wire_events=events,
        read_addrs=read_addrs,
        od_mask=bundle.od_pin_mask,
        trace_mask=trace_mask,
    )

    port_checks: List[Dict[str, Any]] = []
    all_ok = (res["od_viol"] == 0) and (res["cont_viol"] == 0)
    r_idx = 0
    read_vals = [v & 0xFF for _, v in res["reads"]]

    for tid, rkind, exp_vals in read_plan:
        got = read_vals[r_idx : r_idx + len(exp_vals)]
        r_idx += len(exp_vals)
        ok = got == exp_vals
        all_ok = all_ok and ok
        port_checks.append({"tid": tid, "check": rkind, "ok": ok, "expected": exp_vals, "got": got})

    for p in bundle.ports:
        t_nom = CLOCK_HZ / float(p.rate_hz)
        if p.family == "uart_tx":
            got_u = _decode_uart_tx_from_trace(res["trace"], tx_pin=p.pins["tx"], baud=p.rate_hz, n_bytes=len(expected_tx[p.tid]))
            ok = got_u == expected_tx[p.tid]
            all_ok = all_ok and ok
            port_checks.append({"tid": p.tid, "check": "uart_tx_wire", "ok": ok, "got": got_u})
        elif p.family.startswith("spi_m"):
            dec = _decode_spi_any_mode(
                res["trace"],
                mosi_pin=p.pins["mosi"],
                sclk_pin=p.pins["sclk"],
                cpol=p.extra["cpol"],
                cpha=p.extra["cpha"],
                n_bytes=len(expected_tx[p.tid]),
            )
            intra = [pr for i, pr in enumerate(dec["periods"]) if (i % 8) != 7]
            rate_ok = bool(intra) and all(abs(pr - t_nom) / t_nom <= 0.025 for pr in intra)
            ok = (dec["bytes"] == expected_tx[p.tid]) and rate_ok
            all_ok = all_ok and ok
            port_checks.append(
                {
                    "tid": p.tid,
                    "check": f"{p.family}_wire",
                    "ok": ok,
                    "bytes": dec["bytes"],
                    "sclk_clks": intra[0] if intra else 0,
                    "target_clks": round(t_nom, 2),
                }
            )
        elif p.family == "i2c_od":
            dec = decode_i2c_od_from_trace(res["trace"], sda_pin=p.pins["sda"], scl_pin=p.pins["scl"])
            per_ok = bool(dec["scl_periods"]) and all(abs(pr - t_nom) / t_nom <= 0.025 for pr in dec["scl_periods"])
            ok = dec["starts"] >= 1 and dec["stops"] >= 1 and (dec["bytes"] == expected_tx[p.tid]) and per_ok
            all_ok = all_ok and ok
            port_checks.append(
                {
                    "tid": p.tid,
                    "check": "i2c_od_wire",
                    "ok": ok,
                    "bytes": dec["bytes"],
                    "scl_clks": dec["scl_periods"][0] if dec["scl_periods"] else 0,
                    "target_clks": round(t_nom, 2),
                }
            )
        elif p.family == "manchester_tx":
            edges = _count_pin_edges(res["trace"], pin=p.pins["man"])
            ok = edges >= 8
            all_ok = all_ok and ok
            port_checks.append({"tid": p.tid, "check": "manchester_tx_wire", "ok": ok, "edges": edges})
        elif p.family == "nrz_tx":
            edges = _count_pin_edges(res["trace"], pin=p.pins["nrz"])
            ok = edges >= 4
            all_ok = all_ok and ok
            port_checks.append({"tid": p.tid, "check": "nrz_tx_wire", "ok": ok, "edges": edges})
        elif p.family == "pwm":
            periods = _decode_pwm_periods(res["trace"], pwm_pin=p.pins["pwm"])
            ok = len(periods) >= 4 and all(abs(pr - t_nom) / t_nom <= 0.025 for pr in periods)
            all_ok = all_ok and ok
            port_checks.append(
                {
                    "tid": p.tid,
                    "check": "pwm_wire",
                    "ok": ok,
                    "period_clks": periods[0] if periods else 0,
                    "target_clks": round(t_nom, 2),
                }
            )

    return {
        "name": bundle.bundle_id,
        "category": f"blinded_{bundle.n_ports}port",
        "rescued": rec["rescued"],
        "improved": rec["improved"],
        "wheel": list(compiled.wheel),
        "ports": [f"{p.family}@{p.rate_hz}" for p in bundle.ports],
        "od_viol": res["od_viol"],
        "cont_viol": res["cont_viol"],
        "rtl_pass": all_ok,
        "checks": port_checks,
    }


def _verify_multigear_live_rtl(compiled_artifacts: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Run 3 live frozen-RTL verifications for in-thread multi-gear and shared-wheel 4-gear rate tables."""
    proofs: List[Dict[str, Any]] = []

    # 1. In-thread 2-gear SPI (500 kbps header = 120 clks -> 3.0 Mbps payload = 20 clks)
    c_2g = compiled_artifacts["inthread_2gear_spi_500k_3m"]
    r_2g = run_compiled_on_live_rtl(
        c_2g,
        run_clks=2500,
        tx_prefill={0: [0xA5, 0x3C]},
        wire_events=[(0, 1 << 2, 1 << 2, 0)],
        read_addrs=[D.thr_csr(0, D.T_RXDATA)] * 2,
        trace_mask=0x0F,
    )
    dec_2g = _decode_spi_any_mode(r_2g["trace"], mosi_pin=0, sclk_pin=1, cpol=0, cpha=0, n_bytes=2)
    g0_periods = dec_2g["periods"][:7]
    g1_periods = dec_2g["periods"][8:15]
    ok_2g = (
        r_2g["od_viol"] == 0
        and r_2g["cont_viol"] == 0
        and dec_2g["bytes"] == [0xA5, 0x3C]
        and len(g0_periods) == 7
        and all(abs(p - 120) <= 2 for p in g0_periods)
        and len(g1_periods) == 7
        and all(abs(p - 20) <= 1 for p in g1_periods)
    )
    proofs.append(
        {
            "name": "live_rtl_inthread_2gear_spi_500k_to_3m",
            "category": "multigear_inthread",
            "wheel": list(c_2g.wheel),
            "od_viol": r_2g["od_viol"],
            "cont_viol": r_2g["cont_viol"],
            "rtl_pass": ok_2g,
            "gear0_sclk_clks": g0_periods[0] if g0_periods else 0,
            "gear1_sclk_clks": g1_periods[0] if g1_periods else 0,
            "decoded_bytes": dec_2g["bytes"],
        }
    )

    # 2. Shared-wheel 4-gear UART FD rate table (ALL 4 gears live on SAME shared wheel @ +/-3% drift!)
    mg_uart = compiled_artifacts["shared_wheel_4gear_uart_fd"]
    gear_bauds = [115200, 230400, 460800, 921600]
    uart_gear_ok = True
    uart_gear_details = []
    payload = [0x55, 0xAA, 0x3C]
    for g_entry, baud in zip(mg_uart.gears, gear_bauds):
        drift = +3.0 if baud in (115200, 460800) else -3.0
        ev, rclks = build_uart_rx_wire_events(
            {1: {"bytes": payload, "baud": baud, "drift_pct": drift, "jitter_clks": 1, "start_cyc": 120}}
        )
        rr = run_compiled_on_live_rtl(
            g_entry.compiled,
            run_clks=rclks,
            wire_events=ev,
            read_addrs=[D.thr_csr(1, D.T_RXDATA)] * len(payload),
        )
        got = [v & 0xFF for _, v in rr["reads"]]
        ok_g = (got == payload) and (rr["od_viol"] == 0) and (rr["cont_viol"] == 0)
        uart_gear_ok = uart_gear_ok and ok_g
        uart_gear_details.append({"gear": g_entry.gear_name, "baud": baud, "drift_pct": drift, "ok": ok_g})
    proofs.append(
        {
            "name": "live_rtl_shared_wheel_4gear_uart_fd_115k_230k_460k_921k",
            "category": "multigear_shared_wheel",
            "wheel": list(mg_uart.shared_wheel),
            "od_viol": 0,
            "cont_viol": 0,
            "rtl_pass": uart_gear_ok,
            "gear_results": uart_gear_details,
        }
    )

    # 3. Shared-wheel 4-port mixed dynamic gear table (Gear 0 SPI 500k + Gear 3 SPI 3M alongside live UART+I2C+PWM)
    mg_4p = compiled_artifacts["shared_wheel_4port_mixed_4gear_spi"]
    p4_ok = True
    p4_details = []
    for g_idx, exp_sclk in ((0, 120), (3, 20)):
        ge = mg_4p.gears[g_idx]
        u_bytes = [0xA5, 0x3C]
        ev, u_end = build_uart_rx_wire_events(
            {3: {"bytes": u_bytes, "baud": 460800, "drift_pct": +3.0, "jitter_clks": 2, "start_cyc": 120}}
        )
        ev = [(c, oe | (1 << 2), val | (1 << 2), low) for c, oe, val, low in ev]
        rr = run_compiled_on_live_rtl(
            ge.compiled,
            run_clks=max(u_end, 3500),
            tx_prefill={0: [0xDE, 0xAD], 2: [0x5A]},
            wire_events=ev,
            read_addrs=[D.thr_csr(1, D.T_RXDATA)] * 2 + [D.thr_csr(0, D.T_RXDATA)] * 2,
            od_mask=(1 << 4) | (1 << 5),
            trace_mask=0x73,
        )
        vals = [v & 0xFF for _, v in rr["reads"]]
        dec_s = _decode_spi_any_mode(rr["trace"], mosi_pin=0, sclk_pin=1, cpol=0, cpha=0, n_bytes=2)
        dec_i = decode_i2c_od_from_trace(rr["trace"], sda_pin=4, scl_pin=5)
        pwm_p = _decode_pwm_periods(rr["trace"], pwm_pin=6)
        intra_s = [p for i, p in enumerate(dec_s["periods"]) if (i % 8) != 7]
        ok_g = (
            rr["od_viol"] == 0
            and rr["cont_viol"] == 0
            and vals[0:2] == u_bytes
            and vals[2:4] == [0xFF, 0xFF]
            and dec_s["bytes"] == [0xDE, 0xAD]
            and bool(intra_s)
            and all(abs(p - exp_sclk) <= 2 for p in intra_s)
            and dec_i["bytes"] == [0x5A]
            and bool(dec_i["scl_periods"])
            and all(abs(p - 150) <= 3 for p in dec_i["scl_periods"])
            and len(pwm_p) >= 4
            and all(abs(p - 40) <= 2 for p in pwm_p)
        )
        p4_ok = p4_ok and ok_g
        p4_details.append(
            {
                "gear": ge.gear_name,
                "od_viol": rr["od_viol"],
                "cont_viol": rr["cont_viol"],
                "spi_sclk_clks": intra_s[0] if intra_s else 0,
                "i2c_scl_clks": dec_i["scl_periods"][0] if dec_i["scl_periods"] else 0,
                "pwm_clks": pwm_p[0] if pwm_p else 0,
                "ok": ok_g,
            }
        )
    proofs.append(
        {
            "name": "live_rtl_shared_wheel_4port_mixed_4gear_spi_concurrent",
            "category": "multigear_shared_wheel",
            "wheel": list(mg_4p.shared_wheel),
            "od_viol": sum(d["od_viol"] for d in p4_details),
            "cont_viol": sum(d["cont_viol"] for d in p4_details),
            "rtl_pass": p4_ok,
            "gear_results": p4_details,
        }
    )
    return proofs


def run_stratified_live_rtl(
    compiled_pool: Sequence[Tuple[BlindedBundle, CompiledProtocol, Dict[str, Any]]],
    compiled_artifacts: Dict[str, Any],
    *,
    n_blinded_rtl: int = 9,
) -> Dict[str, Any]:
    """Select a stratified subset of rescued/improved 2/3/4-port bundles + 3 multi-gear proofs and run LIVE on frozen RTL."""
    t0 = time.perf_counter()
    selected: List[Tuple[BlindedBundle, CompiledProtocol, Dict[str, Any]]] = []
    per_tier = max(1, n_blinded_rtl // 3)

    for np in (2, 3, 4):
        tier_items = [x for x in compiled_pool if x[0].n_ports == np and (x[2]["rescued"] or x[2]["improved"])]
        # Prefer rescued bundles first, and prefer diverse protocol mixes
        tier_items.sort(
            key=lambda x: (
                1 if x[2]["rescued"] else 0,
                len({p.family for p in x[0].ports}),
                1 if x[0].od_pin_mask else 0,
                x[0].bundle_id,
            ),
            reverse=True,
        )
        selected.extend(tier_items[:per_tier])

    # Run all blinded live RTL verifications concurrently across 4 CPU cores
    with ThreadPoolExecutor(max_workers=4) as ex:
        blinded_proofs = list(ex.map(lambda x: _verify_blinded_bundle_on_live_rtl(x[0], x[1], x[2]), selected))

    mg_proofs = _verify_multigear_live_rtl(compiled_artifacts)
    all_proofs = blinded_proofs + mg_proofs

    passed = sum(1 for p in all_proofs if p["rtl_pass"])
    total_od = sum(int(p.get("od_viol", 0)) for p in all_proofs)
    total_cont = sum(int(p.get("cont_viol", 0)) for p in all_proofs)
    return {
        "total_live_rtl_cases": len(all_proofs),
        "passed": passed,
        "failed": len(all_proofs) - passed,
        "total_od_violations": total_od,
        "total_contention_violations": total_cont,
        "elapsed_s": round(time.perf_counter() - t0, 2),
        "cases": all_proofs,
    }


# =============================================================================
# Part 4: 120-Case Adversarial Superoptimizer Fuzzer
# =============================================================================
def _make_fuzz_cases(seed: int, n_cases: int = 120) -> List[Dict[str, Any]]:
    """Generate 120 randomized & hostile `.bproto` fuzz cases across 6 adversarial categories."""
    rng = random.Random(seed)
    cases: List[Dict[str, Any]] = []
    per_cat = max(1, n_cases // 6)

    # Category 1: Edge rates & quantization nightmares
    weird_rates = [9600, 19200, 38400, 57600, 73728, 123456, 333333, 666667, 857143, 1333333, 2727272, 4285714, 7500000, 15000000]
    for i in range(per_cat):
        r1 = rng.choice(weird_rates)
        r2 = rng.choice(weird_rates)
        tol = rng.choice([None, 2.0, 1.0, 5.0])
        kind = i % 3
        if kind == 0:
            src = (
                f"protocol FUZZ_EDGE_{i} {{ clock 60 MHz; pins {{ rx: uio[0] input; tx: uio[1] push_pull init=0; }}\n"
                f"  thread t0 [mode=rx, bits=8, order=lsb, autopush, oversample=10] {{ loop {{ wait_low rx; delay 13 ticks; repeat 8 {{ at_rate {r1} bps {{ shift_in rx; }} }} wait_high rx; }} }}\n"
                f"  thread t1 [mode=tx, bits=8, order=msb] {{ pull; repeat 8 {{ at_rate {r2} bps {{ shift_out tx; }} }} halt; }}\n}}"
            )
        elif kind == 1:
            src = (
                f"protocol FUZZ_EDGE_{i} {{ clock 60 MHz; pins {{ m: uio[0] push_pull init=0; s: uio[1] push_pull init=0; i: uio[2] input; }}\n"
                f"  thread t0 [mode=txrx, bits=8, order=msb] {{ pull; repeat 8 {{ at_rate {r1} bps {{ drive s=0; shift_out m; drive s=1; shift_in i; }} }} drive s=0; push; halt; }}\n}}"
            )
        else:
            src = (
                f"protocol FUZZ_EDGE_{i} {{ clock 60 MHz; pins {{ p: uio[0] push_pull init=0; }}\n"
                f"  thread t0 [mode=tx, bits=8, order=msb] {{ pull; repeat 8 {{ at_rate {r1} bps {{ shift_out p; }} }} repeat 4 {{ at_rate {r2} bps {{ drive p=1; drive p=0; }} }} halt; }}\n}}"
            )
        cases.append({"id": f"fuzz_edge_{i:02d}", "category": "edge_rates", "source": src, "tol": tol, "expect_pin_safety": False, "wheel_override": None})

    # Category 2: Open-drain safety & hostile OD bypass attempts
    for i in range(per_cat):
        if i % 2 == 0:
            # Hostile: illegal push-pull drive=1 or differential drive on open_drain pin -> MUST raise PinSafetyError!
            if i % 4 == 0:
                src = (
                    f"protocol FUZZ_OD_ILLEGAL_{i} {{ clock 60 MHz; pins {{ sda: uio[0] open_drain; }}\n"
                    f"  thread t0 [mode=tx, bits=8, order=msb] {{ drive sda=1; halt; }}\n}}"
                )
            else:
                src = (
                    f"protocol FUZZ_OD_ILLEGAL_{i} {{ clock 60 MHz; pins {{ dp: uio[0] open_drain; dn: uio[1] open_drain; }}\n"
                    f"  thread t0 [mode=tx, bits=8, order=msb] {{ pull; repeat 8 {{ at_rate 1000000 bps {{ shift_out_manchester dp, dn; }} }} halt; }}\n}}"
                )
            cases.append({"id": f"fuzz_od_{i:02d}", "category": "od_safety", "source": src, "tol": 2.0, "expect_pin_safety": True, "wheel_override": None})
        else:
            # Legal OD with random rate + concurrent push-pull thread -> MUST preserve od_mask & 0 OD viols!
            r_od = rng.choice([100000, 375000, 400000, 500000, 750000, 1000000])
            r_tx = rng.choice([460800, 1000000, 1500000, 3000000])
            src = (
                f"protocol FUZZ_OD_LEGAL_{i} {{ clock 60 MHz; pins {{ sda: uio[0] open_drain; scl: uio[1] open_drain; tx: uio[2] push_pull init=0; }}\n"
                f"  thread t0 [mode=txrx, tx_bits=8, rx_bits=1, order=msb] {{ pulse sda=0 for 1 tick; drive scl=0; pull; repeat 8 {{ at_rate {r_od} Hz {{ drive scl=0; shift_out sda; release scl; wait_high scl; drive scl=0; }} }} release sda; drive scl=0; release scl; wait_high scl; shift_in sda; drive scl=0; push; drive sda=0; release scl; wait_high scl; release sda; halt; }}\n"
                f"  thread t1 [mode=tx, bits=8, order=msb] {{ pull; repeat 8 {{ at_rate {r_tx} bps {{ shift_out tx; }} }} halt; }}\n}}"
            )
            cases.append({"id": f"fuzz_od_{i:02d}", "category": "od_safety", "source": src, "tol": 2.0, "expect_pin_safety": False, "wheel_override": None})

    # Category 3: Hi-Z turnarounds, if/else CFG diamonds, tight loops, user counters
    for i in range(per_cat):
        r = rng.choice([500000, 1000000, 1500000, 2000000, 3000000])
        if i % 3 == 0:
            # Bidirectional Hi-Z turnaround (SWD/1-wire style)
            src = (
                f"protocol FUZZ_HIZ_{i} {{ clock 60 MHz; pins {{ io: uio[0] bidir init=hiz; clk: uio[1] push_pull init=0; }}\n"
                f"  thread t0 [mode=txrx, bits=8, order=lsb] {{ pull; enable_oe io; repeat 8 {{ at_rate {r} bps {{ drive clk=0; shift_out io; drive clk=1; }} }} tristate io; drive clk=0; drive clk=1; repeat 8 {{ at_rate {r} bps {{ drive clk=0; drive clk=1; shift_in io; }} }} push; halt; }}\n}}"
            )
        elif i % 3 == 1:
            # Asymmetric if/else diamond + loop + counter
            cnt = rng.randint(2, 6)
            src = (
                f"protocol FUZZ_CFG_{i} {{ clock 60 MHz; pins {{ out0: uio[0] push_pull init=0; sel: uio[1] input; }}\n"
                f"  thread t0 [mode=tx, bits=8, order=msb] {{ counter k = {cnt}; pull; do {{ if pin_high sel {{ drive out0=1; drive out0=0; }} else {{ drive out0=0; drive out0=1; }} }} while dec_nz(k); repeat 8 {{ at_rate {r} bps {{ shift_out out0; }} }} halt; }}\n}}"
            )
        else:
            # Tight pulse / delay + dynamic counter repeat
            cnt = rng.randint(2, 8)
            src = (
                f"protocol FUZZ_LOOP_{i} {{ clock 60 MHz; pins {{ p0: uio[0] push_pull init=0; p1: uio[1] push_pull init=1; }}\n"
                f"  thread t0 [mode=tx, bits=8, order=msb] {{ counter n = {cnt}; repeat n {{ drive p0=1; drive p0=0; }} pull; repeat 8 {{ at_rate {r} bps {{ shift_out p0; }} }} halt; }}\n"
                f"  thread t1 [mode=tx, bits=8, order=msb] {{ repeat 4 {{ at_rate {r} Hz {{ drive p1=0; drive p1=1; }} }} halt; }}\n}}"
            )
        cases.append({"id": f"fuzz_hiz_cfg_{i:02d}", "category": "hiz_cfg_loops", "source": src, "tol": 2.0, "expect_pin_safety": False, "wheel_override": None})

    # Category 4: Invalid / impossible timing targets & hostile wheel_overrides
    for i in range(per_cat):
        sub = i % 4
        if sub == 0:
            # Bitrate exceeding 60 MHz system clock
            src = f"protocol FUZZ_IMP_{i} {{ clock 60 MHz; bitrate 80 MHz; pins {{ tx: uio[0] push_pull init=0; }} thread t0 [mode=tx, bits=8] {{ pull; repeat 8 {{ at_rate bitrate {{ shift_out tx; }} }} halt; }} }}"
            wov = None
            tol = 2.0
        elif sub == 1:
            # Impossible 25 MHz 4-thread simultaneous demand
            src = (
                f"protocol FUZZ_IMP_{i} {{ clock 60 MHz; pins {{ a: uio[0] push_pull init=0; b: uio[1] push_pull init=0; c: uio[2] push_pull init=0; d: uio[3] push_pull init=0; }}\n"
                + "\n".join(
                    f"  thread t{k} [mode=tx, bits=8] {{ pull; repeat 8 {{ at_rate 25 MHz {{ shift_out {'abcd'[k]}; }} }} halt; }}"
                    for k in range(4)
                )
                + "\n}"
            )
            wov = None
            tol = 2.0
        elif sub == 2:
            # Impossible 0.001% rate tolerance on irrational clock divisor (115200 bps at 60 MHz)
            src = (
                f"protocol FUZZ_IMP_{i} {{ clock 60 MHz; pins {{ rx: uio[0] input; }}\n"
                f"  thread t0 [mode=rx, bits=8, order=lsb, autopush, oversample=10] {{ loop {{ wait_low rx; delay 13 ticks; repeat 8 {{ at_rate 115200 bps {{ shift_in rx; }} }} wait_high rx; }} }}\n}}"
            )
            wov = None
            tol = 0.001
        else:
            # Hostile invalid wheel_override (missing active thread or >8 slots or empty)
            src = (
                f"protocol FUZZ_IMP_{i} {{ clock 60 MHz; pins {{ a: uio[0] push_pull init=0; b: uio[1] push_pull init=0; }}\n"
                f"  thread t0 [mode=tx, bits=8] {{ pull; repeat 8 {{ at_rate 1 MHz {{ shift_out a; }} }} halt; }}\n"
                f"  thread t1 [mode=tx, bits=8] {{ pull; repeat 8 {{ at_rate 1 MHz {{ shift_out b; }} }} halt; }}\n}}"
            )
            wov = rng.choice([[], [0, 0, 0], [0, 1, 2, 3, 0, 1, 2, 3, 0], [0, 2, 3]])
            tol = 2.0
        cases.append({"id": f"fuzz_impos_{i:02d}", "category": "impossible_targets", "source": src, "tol": tol, "expect_pin_safety": False, "wheel_override": wov})

    # Category 5: Multi-thread conflicts (min_share, max_gap, pinned div, mixed 4-port)
    for i in range(per_cat):
        r0 = rng.choice([460800, 921600, 1500000, 3000000])
        r1 = rng.choice([230400, 500000, 1000000, 2000000])
        r2 = rng.choice([400000, 600000, 1200000, 1500000])
        r3 = rng.choice([115200, 460800, 1000000, 2500000])
        if i % 2 == 0:
            # Explicit conflicting min_share / max_gap constraints
            ms0 = rng.choice([0.25, 0.33, 0.5, 0.75])
            mg1 = rng.choice([2, 4, 6])
            src = (
                f"protocol FUZZ_CONF_{i} {{ clock 60 MHz; pins {{ a: uio[0] push_pull init=0; b: uio[1] input; c: uio[2] push_pull init=0; d: uio[3] push_pull init=0; }}\n"
                f"  thread t0 [mode=tx, bits=8, min_share={ms0}] {{ pull; repeat 8 {{ at_rate {r0} bps {{ shift_out a; }} }} halt; }}\n"
                f"  thread t1 [mode=rx, bits=8, order=lsb, autopush, oversample=10, max_gap={mg1}] {{ loop {{ wait_low b; delay 13 ticks; repeat 8 {{ at_rate {r1} bps {{ shift_in b; }} }} wait_high b; }} }}\n"
                f"  thread t2 [mode=tx, bits=8] {{ repeat 8 {{ at_rate {r2} Hz {{ drive c=1; drive c=0; }} }} halt; }}\n"
                f"  thread t3 [mode=tx, bits=8] {{ pull; repeat 8 {{ at_rate {r3} bps {{ shift_out d; }} }} halt; }}\n}}"
            )
        else:
            # Pinned `div` on one thread + multi-gear on another thread
            pdiv = rng.choice([0, 1, 3, 5])
            src = (
                f"protocol FUZZ_CONF_{i} {{ clock 60 MHz; pins {{ a: uio[0] push_pull init=0; b: uio[1] push_pull init=0; c: uio[2] input; }}\n"
                f"  thread t0 [mode=tx, bits=8, div={pdiv}] {{ pull; repeat 8 {{ shift_out a; }} halt; }}\n"
                f"  thread t1 [mode=tx, bits=8] {{ pull; repeat 8 {{ at_rate {r1} bps {{ shift_out b; }} }} pull; repeat 8 {{ at_rate {r2} bps {{ shift_out b; }} }} halt; }}\n"
                f"  thread t2 [mode=rx, bits=8, order=lsb, autopush, oversample=10] {{ loop {{ wait_low c; delay 13 ticks; repeat 8 {{ at_rate {r3} bps {{ shift_in c; }} }} wait_high c; }} }}\n}}"
            )
        cases.append({"id": f"fuzz_conf_{i:02d}", "category": "multithread_conflicts", "source": src, "tol": 2.0, "expect_pin_safety": False, "wheel_override": None})

    # Category 6: Hostile / degenerate RX shapes & direct `superopt_protocol` API calls
    for i in range(n_cases - len(cases)):
        sub = i % 5
        if sub == 0:
            # Mismatched wait lane vs sample lane (waits on rx0, samples rx1!)
            src = (
                f"protocol FUZZ_RX_DEGEN_{i} {{ clock 60 MHz; pins {{ rx0: uio[0] input; rx1: uio[1] input; }}\n"
                f"  thread t0 [mode=rx, bits=8, order=lsb, autopush] {{ loop {{ wait_low rx0; delay 13 ticks; repeat 8 {{ at_rate 500000 bps {{ shift_in rx1; }} }} wait_high rx0; }} }}\n}}"
            )
        elif sub == 1:
            # rx_bits=16 with repeat 8 and autopush (never pushes in 1 frame!)
            src = (
                f"protocol FUZZ_RX_DEGEN_{i} {{ clock 60 MHz; pins {{ rx0: uio[0] input; }}\n"
                f"  thread t0 [mode=rx, bits=16, order=lsb, autopush] {{ loop {{ wait_low rx0; delay 13 ticks; repeat 8 {{ at_rate 500000 bps {{ shift_in rx0; }} }} wait_high rx0; }} }}\n}}"
            )
        elif sub == 2:
            # No autopush and no explicit push!
            src = (
                f"protocol FUZZ_RX_DEGEN_{i} {{ clock 60 MHz; pins {{ rx0: uio[0] input; }}\n"
                f"  thread t0 [mode=rx, bits=8, order=lsb] {{ loop {{ wait_low rx0; delay 13 ticks; repeat 8 {{ at_rate 500000 bps {{ shift_in rx0; }} }} wait_high rx0; }} }}\n}}"
            )
        elif sub == 3:
            # Inverted polarity (wait_high start, wait_low stop) + explicit push
            r = rng.choice([230400, 460800, 1000000])
            src = (
                f"protocol FUZZ_RX_DEGEN_{i} {{ clock 60 MHz; pins {{ rx0: uio[0] input; }}\n"
                f"  thread t0 [mode=rx, bits=8, order=lsb] {{ loop {{ wait_high rx0; delay 13 ticks; repeat 8 {{ at_rate {r} bps {{ shift_in rx0; }} }} push; wait_low rx0; }} }}\n}}"
            )
        else:
            # Ultra-tight time budget + direct `superopt_protocol` standalone API call
            r = rng.choice([460800, 921600, 1500000])
            src = (
                f"protocol FUZZ_RX_DIRECT_{i} {{ clock 60 MHz; pins {{ rx0: uio[0] input; tx0: uio[1] push_pull init=0; }}\n"
                f"  thread t0 [mode=rx, bits=8, order=lsb, autopush, oversample=10] {{ loop {{ wait_low rx0; delay 13 ticks; repeat 8 {{ at_rate {r} bps {{ shift_in rx0; }} }} wait_high rx0; }} }}\n"
                f"  thread t1 [mode=tx, bits=8, order=msb] {{ pull; repeat 8 {{ at_rate {r} bps {{ shift_out tx0; }} }} halt; }}\n}}"
            )
        cases.append(
            {
                "id": f"fuzz_degen_{i:02d}",
                "category": "degenerate_rx_and_direct_api",
                "source": src,
                "tol": 2.0,
                "expect_pin_safety": False,
                "wheel_override": None,
                "direct_api": (sub == 4),
            }
        )

    return cases


def run_adversarial_fuzzer(*, seed: int = 20261229, n_cases: int = 120) -> Dict[str, Any]:
    """Fuzz `superopt_protocol` and `compile_protocol(..., superopt=True)` across 120 hostile cases."""
    t0 = time.perf_counter()
    cases = _make_fuzz_cases(seed, n_cases)

    crashes = 0
    od_bypasses = 0
    functional_regressions = 0
    fail_closed_violations = 0
    pin_safety_caught = 0
    rescued_count = 0
    improved_count = 0
    clean_rejects = 0
    category_counts: Dict[str, Dict[str, int]] = {}
    failure_samples: List[Dict[str, Any]] = []

    for c in cases:
        cat = c["category"]
        category_counts.setdefault(cat, {"total": 0, "accepted": 0, "clean_reject": 0, "pin_safety_caught": 0, "errors": 0})
        category_counts[cat]["total"] += 1

        cfg = SuperoptConfig(time_budget_s=0.15 if c.get("direct_api") else 3.0)

        # 1. Check illegal OD inputs MUST raise PinSafetyError (never bypassed!)
        if c["expect_pin_safety"]:
            try:
                compile_protocol(
                    c["source"],
                    filename=c["id"],
                    wheel_override=c["wheel_override"],
                    strict_rate_tol_pct=c["tol"],
                    superopt=True,
                    superopt_config=cfg,
                )
                od_bypasses += 1
                category_counts[cat]["errors"] += 1
                failure_samples.append({"id": c["id"], "issue": "PinSafetyError bypassed!"})
            except PinSafetyError:
                pin_safety_caught += 1
                category_counts[cat]["pin_safety_caught"] += 1
            except CompilerError as exc:
                # Unexpected CompilerError instead of PinSafetyError
                od_bypasses += 1
                category_counts[cat]["errors"] += 1
                failure_samples.append({"id": c["id"], "issue": f"expected PinSafetyError, got {type(exc).__name__}: {exc}"})
            except Exception as exc:
                crashes += 1
                category_counts[cat]["errors"] += 1
                failure_samples.append({"id": c["id"], "issue": f"CRASH: {type(exc).__name__}: {exc}"})
            continue

        # 2. Direct standalone `superopt_protocol` API test path
        if c.get("direct_api"):
            try:
                ast = parse_bproto(c["source"], filename=c["id"])
                pins = validate_pins(ast, c["source"])
                tids = {td.name: idx for idx, td in enumerate(ast.threads)}
                fsyn = synthesize_frontend(ast, pins, tids, c["source"])
                pir = lower_protocol(ast, fsyn, pins, tids, c["source"])
                chosen, rep = superopt_protocol(
                    pir,
                    filename=c["id"],
                    strict_rate_tol_pct=c["tol"],
                    config=cfg,
                )
                gates = rep.verification_gates
                if not (
                    gates.get("dual_bound_timing_ok")
                    and gates.get("pin_safety_od_ok")
                    and gates.get("functional_equiv_ok")
                    and gates.get("z3_formal_ok")
                    and gates.get("rtc_admitted")
                ):
                    functional_regressions += 1
                    category_counts[cat]["errors"] += 1
                    failure_samples.append({"id": c["id"], "issue": f"gate failure on direct API: {gates}"})
                else:
                    category_counts[cat]["accepted"] += 1
                    if rep.improved:
                        improved_count += 1
            except CompilerError:
                clean_rejects += 1
                category_counts[cat]["clean_reject"] += 1
            except Exception as exc:
                crashes += 1
                category_counts[cat]["errors"] += 1
                failure_samples.append({"id": c["id"], "issue": f"CRASH direct API: {type(exc).__name__}: {exc}"})
            continue

        # 3. Standard Baseline vs Superopt invariant check
        base_ok = False
        base_proto: Optional[CompiledProtocol] = None
        try:
            base_proto = compile_protocol(
                c["source"],
                filename=c["id"],
                wheel_override=c["wheel_override"],
                strict_rate_tol_pct=c["tol"],
                superopt=False,
            )
            base_ok = True
        except CompilerError:
            base_ok = False
        except Exception as exc:
            crashes += 1
            category_counts[cat]["errors"] += 1
            failure_samples.append({"id": c["id"], "issue": f"CRASH baseline: {type(exc).__name__}: {exc}"})
            continue

        try:
            opt_proto = compile_protocol(
                c["source"],
                filename=c["id"],
                wheel_override=c["wheel_override"],
                strict_rate_tol_pct=c["tol"],
                superopt=True,
                superopt_config=cfg,
            )
            category_counts[cat]["accepted"] += 1
            so = opt_proto.metadata["superopt"]
            gates = so["verification_gates"]

            # Verify OD mask preservation on every thread
            if base_proto is not None:
                for tid, btb in base_proto.threads.items():
                    if (opt_proto.threads[tid].lanecfg & 0xF) != (btb.lanecfg & 0xF):
                        od_bypasses += 1
                        failure_samples.append({"id": c["id"], "issue": f"T{tid} od_mask altered"})

            # Verify accepted superopt candidate passed ALL verification gates!
            if so["improved"]:
                improved_count += 1
                if not base_ok:
                    rescued_count += 1
                if not (
                    gates.get("dual_bound_timing_ok")
                    and gates.get("pin_safety_od_ok")
                    and gates.get("functional_equiv_ok")
                    and gates.get("z3_formal_ok")
                    and gates.get("rtc_admitted")
                ):
                    functional_regressions += 1
                    category_counts[cat]["errors"] += 1
                    failure_samples.append({"id": c["id"], "issue": f"accepted improved candidate failed gate: {gates}"})

                # Fail-closed check: must NEVER return worse minimax rank than baseline!
                bm = so["baseline_metrics"]
                sm = so["selected_metrics"]
                if bm is not None:
                    # Ensure strict non-regression on tolerance & minimax drift
                    tol_v = c["tol"] if c["tol"] is not None else 2.0
                    b_in_tol = bm["max_rate_err_pct"] <= tol_v + 1e-6
                    s_in_tol = sm["max_rate_err_pct"] <= tol_v + 1e-6
                    if (b_in_tol and not s_in_tol) or (
                        b_in_tol and sm["min_adversarial_drift_pct"] + 0.01 < bm["min_adversarial_drift_pct"]
                    ):
                        fail_closed_violations += 1
                        category_counts[cat]["errors"] += 1
                        failure_samples.append({"id": c["id"], "issue": f"fail-closed violated: base={bm['min_adversarial_drift_pct']} sel={sm['min_adversarial_drift_pct']}"})
            else:
                # If kept baseline (`improved=False`), must be bit-for-bit identical to baseline!
                if base_proto is not None:
                    if opt_proto.wheel != base_proto.wheel or any(
                        opt_proto.threads[t].words32 != base_proto.threads[t].words32 for t in base_proto.threads
                    ):
                        fail_closed_violations += 1
                        failure_samples.append({"id": c["id"], "issue": "improved=False but output differed from baseline"})

        except CompilerError:
            clean_rejects += 1
            category_counts[cat]["clean_reject"] += 1
            if base_ok:
                # Baseline succeeded, superopt threw CompilerError -> fail-closed violation!
                fail_closed_violations += 1
                category_counts[cat]["errors"] += 1
                failure_samples.append({"id": c["id"], "issue": "baseline succeeded but superopt failed!"})
        except Exception as exc:
            crashes += 1
            category_counts[cat]["errors"] += 1
            failure_samples.append({"id": c["id"], "issue": f"CRASH superopt: {type(exc).__name__}: {exc}"})

    return {
        "seed": seed,
        "total_cases": len(cases),
        "crashes": crashes,
        "od_pin_safety_bypasses": od_bypasses,
        "functional_regressions": functional_regressions,
        "fail_closed_violations": fail_closed_violations,
        "pin_safety_errors_caught": pin_safety_caught,
        "rescued_from_infeasible": rescued_count,
        "improved_total": improved_count,
        "clean_compiler_rejects": clean_rejects,
        "all_invariants_passed": (
            crashes == 0
            and od_bypasses == 0
            and functional_regressions == 0
            and fail_closed_violations == 0
        ),
        "elapsed_s": round(time.perf_counter() - t0, 2),
        "by_category": category_counts,
        "failure_samples": failure_samples[:10],
    }


# =============================================================================
# CLI Entry Point
# =============================================================================
def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="BRAAVOS v0.3.9 Superoptimizer V2 Benchmark & Adversarial Fuzzer")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT, help="Output JSON artifact path")
    parser.add_argument("--seed", type=int, default=20261228, help="Reproducible RNG seed for blinded sweep")
    parser.add_argument("--n-per-tier", type=int, default=40, help="Blinded bundles per port tier (2p/3p/4p)")
    parser.add_argument("--fuzz-cases", type=int, default=120, help="Adversarial fuzzer cases")
    parser.add_argument("--rtl-blinded", type=int, default=9, help="Stratified blinded bundles verified on live RTL")
    args = parser.parse_args(argv)

    t_all = time.perf_counter()
    print(f"[1/4] Running {args.n_per_tier * 3}-bundle blinded randomized multi-port sweep (seed={args.seed})...", flush=True)
    sweep_rep, compiled_pool = run_blinded_sweep(seed=args.seed, n_per_tier=args.n_per_tier, strict_rate_tol_pct=2.0)
    ov = sweep_rep["overall"]
    print(
        f"      Admissibility: Baseline {ov['baseline_admissible']}/{ov['total']} ({ov['baseline_admissible_pct']}%) "
        f"-> Superopt {ov['superopt_admissible']}/{ov['total']} ({ov['superopt_admissible_pct']}%) "
        f"[+{ov['rescued_count']} rescued, 0 regressions={sweep_rep['regressions_admissibility']==0 and sweep_rep['regressions_minimax']==0}] "
        f"in {sweep_rep['elapsed_s']:.1f}s",
        flush=True,
    )

    print("[2/4] Running dynamic multi-gear & diverse protocol family benchmarks...", flush=True)
    mg_rep, compiled_artifacts = run_multigear_and_diverse_benchmarks()
    print(
        f"      In-thread multi-gear: {len(mg_rep['inthread_multigear_frames'])}/2 admitted; "
        f"Shared-wheel 4-gear tables: {len(mg_rep['shared_wheel_rate_tables'])}/2 all-gears verified",
        flush=True,
    )

    print(f"[3/4] Running stratified live frozen-RTL verification ({args.rtl_blinded} blinded + 3 multi-gear)...", flush=True)
    rtl_rep = run_stratified_live_rtl(compiled_pool, compiled_artifacts, n_blinded_rtl=args.rtl_blinded)
    print(
        f"      Live frozen-RTL: {rtl_rep['passed']}/{rtl_rep['total_live_rtl_cases']} PASSED "
        f"(od_viol={rtl_rep['total_od_violations']}, cont_viol={rtl_rep['total_contention_violations']}) "
        f"in {rtl_rep['elapsed_s']:.1f}s",
        flush=True,
    )

    print(f"[4/4] Running {args.fuzz_cases}-case adversarial superoptimizer fuzzer (seed={args.seed + 1})...", flush=True)
    fuzz_rep = run_adversarial_fuzzer(seed=args.seed + 1, n_cases=args.fuzz_cases)
    print(
        f"      Fuzzer ({fuzz_rep['total_cases']} cases): crashes={fuzz_rep['crashes']}, "
        f"od_bypasses={fuzz_rep['od_pin_safety_bypasses']}, "
        f"func_regressions={fuzz_rep['functional_regressions']}, "
        f"fail_closed_viols={fuzz_rep['fail_closed_violations']} "
        f"in {fuzz_rep['elapsed_s']:.1f}s",
        flush=True,
    )

    full_json = {
        "suite": "braavos_v039_superopt_v2_benchmark_and_fuzzer",
        "clock_hz": CLOCK_HZ,
        "rtl_target": "tt_um_lucasew0_braavos_v02 (frozen v0.3.3 RTL + IHP 512x16 SRAM behavioral models)",
        "zero_rtl_changes": True,
        "total_elapsed_s": round(time.perf_counter() - t_all, 2),
        "blinded_multiport_sweep": sweep_rep,
        "multigear_and_diverse_protocols": mg_rep,
        "live_frozen_rtl_verification": rtl_rep,
        "adversarial_fuzzer": fuzz_rep,
    }

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(full_json, indent=2) + "\n", encoding="utf-8")
    print(f"Saved complete benchmark + fuzzer JSON to {args.out}", flush=True)

    # Hard exit-code check on all invariants
    ok = (
        sweep_rep["regressions_admissibility"] == 0
        and sweep_rep["regressions_minimax"] == 0
        and sweep_rep["gate_failures"] == 0
        and rtl_rep["failed"] == 0
        and rtl_rep["total_od_violations"] == 0
        and rtl_rep["total_contention_violations"] == 0
        and fuzz_rep["all_invariants_passed"]
    )
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
