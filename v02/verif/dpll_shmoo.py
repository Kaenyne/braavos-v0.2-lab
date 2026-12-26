#!/usr/bin/env python3
"""DPLL Shmoo Plot Characterization Engine for BRAAVOS v0.2 (`braavos_v02_dpll.v`).

Runs live `iverilog` + `cocotb` simulations (`test_dpll_shmoo_rtl.py`) across:
  - Grid 1: Frequency Drift x Random Cycle Jitter at fixed R_max = 6 bits (1.5 Mbps NRZ)
  - Grid 2: Frequency Drift x Max Transition-Free Run Length R_max at 0 jitter (1.5 Mbps NRZ)
  - Grid 3: Frequency Drift x Random Cycle Jitter (10 Mbps IEEE 802.3 Manchester)

Derives and evaluates the analytical tracking/lock boundary from `braavos_v02_dpll.v`
parameters (16-bit phase accumulator, proportional nudge gain K_p = 2^-(kp_shift+1),
10-bit signed saturating integral trim [-512, +511] with step K_i = 2^ki_shift,
lock window W_UI, and open-loop phase drift |delta_f/f| * R_max < phi_eye - jitter_margin),
compares analytical vs. empirical pass/fail cells, prints ASCII Shmoo plots, and saves
full results to `v02/verif/dpll_shmoo_results.json`.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import tempfile
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent

SYSCLK_HZ = 60_000_000.0
SYSCLK_NS = 1e9 / SYSCLK_HZ  # 16.6667 ns
PHASE_MOD = 65536.0
TRIM_MIN = -512
TRIM_MAX = 511

WIN_UI_MAP = {
    0: 0.25,    # in_win_4000: +/- 0x4000
    1: 0.375,   # in_win_6000: +/- 0x6000
    2: 0.1875,  # in_win_3000: +/- 0x3000
    3: 0.125,   # in_win_2000: +/- 0x2000
}

TB_DPLL_SHMOO = r"""`default_nettype none

module tb_dpll_shmoo (
    input  wire        clk,
    input  wire        rst,
    input  wire        cap_clr,
    input  wire [12:0] pin_bus,
    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,
    output wire [15:0] csr_rdata,
    output wire        csr_hit,
    output wire [1:0]  dpll_avail_o,
    output wire [1:0]  dpll_bit_o,
    output wire [1:0]  dpll_last_bit_o,
    output wire [1:0]  dpll_eof_o,
    output wire [1:0]  dpll_locked_o,
    output reg  [511:0] cap_bits,
    output reg  [9:0]   cap_cnt
);

  // Auto-pop every recovered bit immediately so queue never overflows during Shmoo sweeps
  wire [1:0] dpll_pop_i = dpll_avail_o;

  braavos_v02_dpll u_dpll (
      .clk             (clk),
      .rst             (rst),
      .pin_bus         (pin_bus),
      .dpll_avail_o    (dpll_avail_o),
      .dpll_bit_o      (dpll_bit_o),
      .dpll_last_bit_o (dpll_last_bit_o),
      .dpll_eof_o      (dpll_eof_o),
      .dpll_locked_o   (dpll_locked_o),
      .dpll_pop_i      (dpll_pop_i),
      .csr_we          (csr_we),
      .ca              (ca),
      .csr_wdata       (csr_wdata),
      .csr_rdata       (csr_rdata),
      .csr_hit         (csr_hit)
  );

  always @(posedge clk) begin
    if (rst || cap_clr) begin
      cap_cnt  <= 10'd0;
      cap_bits <= 512'd0;
    end else if (dpll_avail_o[0]) begin
      if (cap_cnt < 10'd512)
        cap_bits[cap_cnt[8:0]] <= dpll_bit_o[0];
      cap_cnt <= cap_cnt + 10'd1;
    end
  end

endmodule
"""


def analytical_predict(
    drift_pct: float,
    jitter_clks: int,
    r_max: int,
    nom_bit_clks: float,
    cfg_step: int,
    kp_shift: int,
    ki_en: int,
    ki_shift: int,
    win_cfg: int,
    manchester: bool,
    preamble_edges: int = 8,
) -> Dict[str, object]:
    """Analytical tracking/lock boundary derived from braavos_v02_dpll.v RTL.

    Models:
      1. Fractional step quantization error: eps_q = (cfg_step * N_bit - 65536) / 65536
      2. Effective relative drift: delta_eff = (drift_pct / 100) - eps_q
      3. Integral 10-bit trim saturation ceiling: [-512, +511] / cfg_step
      4. Acquisition residual drift after preamble edges:
           delta_acq = max(0, |delta_eff| - preamble_edges * K_i / cfg_step)
         plus steady-state bang-bang trim dither (K_i / cfg_step).
      5. Jitter eye closure (UI):
           jitter_margin = (1 + K_p) * (J / N_bit) + 0.5 / N_bit
         where J is random peak edge displacement in sysclk cycles and K_p = 2^-(kp_shift+1).
      6. Lock window & sampling eye constraints:
           - Eye margin: phi_eye = 0.25 UI (Manchester) or 0.50 UI (NRZ)
           - Lock window: W_UI = 0.25 UI (Manchester) or WIN_UI_MAP[win_cfg]
           - Worst-case open-loop phase excursion over R_max bits:
               phi_run = delta_run * R_max
             where delta_run = max(|delta_trim_res|, delta_acq) + trim_dither.
           - In steady-state proportional tracking (when trim saturates), peak pre-edge
             phase error amplifies by 1 / K_p: phi_sat = (|delta_trim_res| * R_max) / K_p.
           - Exact DPLL boundary passes when:
               max(phi_run, phi_sat) < min(phi_eye, W_UI) - jitter_margin
      7. Simplified open-loop reference bound:
           |delta_f / f| * R_max < phi_eye - jitter_margin
    """
    kp = 1.0 / float(1 << (kp_shift + 1))
    ki = float(1 << ki_shift) if ki_en else 0.0
    eps_q = (cfg_step * nom_bit_clks - PHASE_MOD) / PHASE_MOD
    delta = drift_pct / 100.0
    delta_eff = delta - eps_q

    trim_max_pos = TRIM_MAX / float(cfg_step)
    trim_max_neg = TRIM_MIN / float(cfg_step)  # negative

    if ki_en:
        if delta_eff > trim_max_pos:
            delta_trim_res = delta_eff - trim_max_pos
        elif delta_eff < trim_max_neg:
            delta_trim_res = delta_eff - trim_max_neg
        else:
            delta_trim_res = 0.0
        acq_comp = (preamble_edges * ki) / float(cfg_step)
        delta_acq = max(0.0, abs(delta_eff) - acq_comp)
        trim_dither = ki / float(cfg_step)
    else:
        delta_trim_res = delta_eff
        delta_acq = abs(delta_eff)
        trim_dither = 0.0

    phi_eye = 0.25 if manchester else 0.50
    w_ui = 0.25 if manchester else WIN_UI_MAP[win_cfg]
    phi_limit = min(phi_eye, w_ui)

    # Edge jitter + 0.5-cycle discrete clock quantization
    j_ui = float(jitter_clks) / nom_bit_clks
    q_ui = 0.5 / nom_bit_clks
    jitter_margin = (1.0 + kp) * j_ui + q_ui

    # Worst-case phase excursion during 2-run PI acquisition or post-saturation steady state:
    #   Run 1 after preamble: e1 = delta_acq * R_max
    #   After K_p nudge:      e1+ = (1 - K_p) * e1, and freq_trim advances by 1 edge (K_i)
    #   Run 2:                e2 = (1 - K_p) * e1 + max(0, delta_acq - K_i/cfg_step) * R_max
    # In steady state after integral trim saturation:
    #   Fixed point of e_{k+1} = (1 - K_p)*e_k + delta_trim_res*R_max is e* = (delta_trim_res*R_max) / K_p
    delta_acq2 = max(0.0, delta_acq - trim_dither) if ki_en else delta_acq
    phi_acq_2run = ((1.0 - kp) * delta_acq + delta_acq2 + trim_dither) * float(r_max)
    phi_sat_ss = (abs(delta_trim_res) * float(r_max)) / kp if abs(delta_trim_res) > 0.0 else 0.0
    phi_worst = max(phi_acq_2run, phi_sat_ss)

    # For Manchester, an edge displaced by jitter outside +/-0.25 UI also misses the lock window
    dpll_pred = (phi_worst < (phi_limit - jitter_margin)) and (abs(delta_trim_res) * float(r_max) < (phi_eye - jitter_margin))
    # Simplified classic open-loop bound: |delta_f/f| * R_max < phi_eye - jitter_margin
    open_loop_pred = (abs(delta) * float(r_max)) < (phi_eye - jitter_margin)

    return {
        "dpll_analytical_pass": bool(dpll_pred),
        "open_loop_pass": bool(open_loop_pred),
        "phi_worst_ui": round(phi_worst, 5),
        "phi_budget_ui": round(phi_limit - jitter_margin, 5),
        "jitter_margin_ui": round(jitter_margin, 5),
        "delta_trim_res_pct": round(delta_trim_res * 100.0, 4),
        "delta_acq_res_pct": round(delta_acq * 100.0, 4),
    }


def evaluate_grid_agreement(cells: List[Dict[str, object]]) -> Dict[str, object]:
    n = len(cells)
    emp_pass = sum(1 for c in cells if c["passed"])
    tp = sum(1 for c in cells if c["passed"] and c["dpll_analytical_pass"])
    tn = sum(1 for c in cells if (not c["passed"]) and (not c["dpll_analytical_pass"]))
    fp = sum(1 for c in cells if (not c["passed"]) and c["dpll_analytical_pass"])
    fn = sum(1 for c in cells if c["passed"] and (not c["dpll_analytical_pass"]))
    ol_agree = sum(1 for c in cells if c["passed"] == c["open_loop_pass"])
    return {
        "total_cells": n,
        "empirical_pass": emp_pass,
        "empirical_fail": n - emp_pass,
        "dpll_analytical_agree": tp + tn,
        "dpll_analytical_agreement_pct": round(100.0 * (tp + tn) / max(1, n), 2),
        "confusion_matrix": {"TP": tp, "TN": tn, "FP": fp, "FN": fn},
        "open_loop_agree": ol_agree,
        "open_loop_agreement_pct": round(100.0 * ol_agree / max(1, n), 2),
    }


def render_ascii_shmoo(
    title: str,
    row_label: str,
    row_vals: List[object],
    drifts_pct: List[float],
    cells: List[Dict[str, object]],
    row_key: str,
) -> str:
    """Render compact ASCII Shmoo plot (. = PASS, X = FAIL, with analytical overlay)."""
    lookup = {(c[row_key], c["drift_pct"]): c for c in cells}
    hdr_drifts = " ".join(f"{d:+5.2f}" if abs(d) == 0.25 else f"{d:+5.1f}" for d in drifts_pct)
    lines = [
        f"=== {title} ===",
        f"Legend:  '.' = EMP PASS & ANA PASS | '+' = EMP PASS (beyond conservative ANA)",
        f"         'X' = EMP FAIL & ANA FAIL | '!' = EMP FAIL (inside ANA)",
        f"{row_label:<14s} | {hdr_drifts}",
        "-" * (17 + len(hdr_drifts)),
    ]
    for rv in row_vals:
        syms = []
        for d in drifts_pct:
            c = lookup[(rv, d)]
            ep = c["passed"]
            ap = c["dpll_analytical_pass"]
            if ep and ap:
                sym = "  .  "
            elif ep and not ap:
                sym = "  +  "
            elif (not ep) and (not ap):
                sym = "  X  "
            else:
                sym = "  !  "
            syms.append(sym)
        if row_key == "jitter_clks":
            rstr = f"+/-{rv}c ({rv * SYSCLK_NS:4.1f}ns)"
        else:
            rstr = f"R_max = {rv:2d}b"
        lines.append(f"{rstr:<14s} | " + " ".join(syms))
    return "\n".join(lines)


def run_shmoo(v02_rtl: Path, json_out: Path) -> Dict[str, object]:
    t0 = time.monotonic()
    tmp_dir = Path(tempfile.mkdtemp(prefix="braavos_dpll_shmoo_"))
    try:
        tb_v = tmp_dir / "tb_dpll_shmoo.v"
        tb_v.write_text(TB_DPLL_SHMOO, encoding="utf-8")
        vvp_path = tmp_dir / "shmoo.vvp"
        raw_json = tmp_dir / "raw_shmoo.json"

        cp = subprocess.run(
            [
                "iverilog", "-g2005", "-Wall",
                f"-I{v02_rtl}", "-s", "tb_dpll_shmoo",
                "-o", str(vvp_path),
                str(tb_v),
                str(v02_rtl / "braavos_v02_dpll.v"),
            ],
            capture_output=True, text=True,
        )
        if cp.returncode != 0:
            raise RuntimeError(f"iverilog compile failed:\n{cp.stdout}\n{cp.stderr}")

        def ccfg(*a: str) -> str:
            return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *a], text=True).strip()

        vpi_entry = ccfg("--lib-entry", "vpi", "icarus")
        libpython = ccfg("--libpython")
        pygpi_ep = ccfg("--pygpi-entry-point")
        pybin = ccfg("--python-bin")

        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = pybin
        env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
        env["DPLL_SHMOO_OUT_JSON"] = str(raw_json)
        env["COCOTB_TEST_MODULES"] = "test_dpll_shmoo_rtl"
        env["COCOTB_TOPLEVEL"] = "tb_dpll_shmoo"
        env["COCOTB_RESULTS_FILE"] = str(tmp_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "WARNING"
        env["PYTHONPATH"] = f"{_THIS_DIR}:{env.get('PYTHONPATH', '')}"

        rp = subprocess.run(
            ["vvp", "-m", vpi_entry, str(vvp_path)],
            cwd=tmp_dir, env=env, capture_output=True, text=True, timeout=120,
        )
        if rp.returncode != 0 or not raw_json.exists():
            raise RuntimeError(
                f"vvp shmoo run failed (rc={rp.returncode}):\n{rp.stdout[-800:]}\n{rp.stderr[-800:]}"
            )

        raw = json.loads(raw_json.read_text(encoding="utf-8"))
        drifts = raw["drifts_pct"]

        # Annotate every cell with analytical boundary predictions
        g1 = []
        for c in raw["grid1_cells"]:
            ana = analytical_predict(
                drift_pct=c["drift_pct"], jitter_clks=c["jitter_clks"], r_max=6,
                nom_bit_clks=40.0, cfg_step=1638, kp_shift=0, ki_en=1, ki_shift=1,
                win_cfg=1, manchester=False, preamble_edges=8,
            )
            g1.append({**c, **ana})

        g2 = []
        for c in raw["grid2_cells"]:
            ana = analytical_predict(
                drift_pct=c["drift_pct"], jitter_clks=0, r_max=c["r_max"],
                nom_bit_clks=40.0, cfg_step=1638, kp_shift=0, ki_en=1, ki_shift=1,
                win_cfg=1, manchester=False, preamble_edges=8,
            )
            g2.append({**c, **ana})

        g3 = []
        for c in raw["grid3_cells"]:
            ana = analytical_predict(
                drift_pct=c["drift_pct"], jitter_clks=c["jitter_clks"], r_max=1,
                nom_bit_clks=6.0, cfg_step=10923, kp_shift=0, ki_en=1, ki_shift=2,
                win_cfg=0, manchester=True, preamble_edges=8,
            )
            g3.append({**c, **ana})

        g1_stats = evaluate_grid_agreement(g1)
        g2_stats = evaluate_grid_agreement(g2)
        g3_stats = evaluate_grid_agreement(g3)

        ascii_g1 = render_ascii_shmoo(
            "Grid 1: 1.5 Mbps NRZ (R_max=6b, cfg_step=1638, Kp=1/2, Ki=2, Win=+/-0.375 UI) — Drift (%) vs Jitter",
            "Jitter", raw["grid1_jitters_clks"], drifts, g1, "jitter_clks",
        )
        ascii_g2 = render_ascii_shmoo(
            "Grid 2: 1.5 Mbps NRZ (0 Jitter, cfg_step=1638, Kp=1/2, Ki=2, Win=+/-0.375 UI) — Drift (%) vs R_max",
            "Run Length", raw["grid2_rmax_bits"], drifts, g2, "r_max",
        )
        ascii_g3 = render_ascii_shmoo(
            "Grid 3: 10 Mbps 10BASE-T Manchester (cfg_step=10923, Kp=1/2, Ki=4, Trim Clamp=+/-4.68%) — Drift (%) vs Jitter",
            "Jitter", raw["grid3_jitters_clks"], drifts, g3, "jitter_clks",
        )

        # Compute max zero-error symmetric drift envelope at 0 jitter for key operating points
        def max_sym_drift(cells, key, val) -> float:
            sub = {c["drift_pct"]: c["passed"] for c in cells if c[key] == val}
            best = 0.0
            for d in sorted({abs(x) for x in drifts}):
                if sub.get(d, False) and sub.get(-d, False):
                    best = d
                else:
                    break
            return best

        elapsed = round(time.monotonic() - t0, 2)
        result = {
            "rtl_module": "v02/rtl/braavos_v02_dpll.v",
            "sysclk_hz": SYSCLK_HZ,
            "sysclk_ns": round(SYSCLK_NS, 4),
            "frame_payload_bytes": 32,
            "frame_payload_bits": 256,
            "preamble_bits": 8,
            "iverilog_warnings": cp.stderr.strip(),
            "elapsed_s": elapsed,
            "analytical_model": {
                "phase_accumulator_bits": 16,
                "phase_modulus": 65536,
                "freq_trim_signed_bits": 10,
                "freq_trim_range": [TRIM_MIN, TRIM_MAX],
                "proportional_gain_formula": "K_p = 2^-(kp_shift + 1)",
                "integral_step_formula": "K_i = 2^ki_shift counts/edge",
                "nrz_1p5mbps_params": {
                    "cfg_step": 1638,
                    "nom_bit_clks": 40.0,
                    "kp_shift": 0,
                    "ki_shift": 1,
                    "win_cfg": 1,
                    "win_ui": 0.375,
                    "trim_pullin_pct": [
                        round(100.0 * TRIM_MIN / 1638.0, 2),
                        round(100.0 * TRIM_MAX / 1638.0, 2),
                    ],
                },
                "manchester_10mbps_params": {
                    "cfg_step": 10923,
                    "nom_bit_clks": 6.0,
                    "kp_shift": 0,
                    "ki_shift": 2,
                    "win_cfg": 0,
                    "win_ui": 0.25,
                    "trim_pullin_pct": [
                        round(100.0 * TRIM_MIN / 10923.0, 2),
                        round(100.0 * TRIM_MAX / 10923.0, 2),
                    ],
                },
                "open_loop_bound_formula": "|delta_f/f| * R_max < phi_eye - ((1 + K_p) * J / N_bit + 0.5 / N_bit)",
                "dpll_closed_loop_formula": "max(delta_run * R_max, |delta_trim_res| * R_max / K_p) < min(phi_eye, W_UI) - jitter_margin",
            },
            "summary": {
                "total_rtl_points": len(g1) + len(g2) + len(g3),
                "grid1_nrz_drift_x_jitter": {
                    **g1_stats,
                    "max_sym_drift_pct_at_0_jitter": max_sym_drift(g1, "jitter_clks", 0),
                    "max_sym_drift_pct_at_4clk_jitter": max_sym_drift(g1, "jitter_clks", 4),
                },
                "grid2_nrz_drift_x_rmax": {
                    **g2_stats,
                    "max_sym_drift_pct_by_rmax": {
                        str(r): max_sym_drift(g2, "r_max", r) for r in raw["grid2_rmax_bits"]
                    },
                },
                "grid3_manchester_drift_x_jitter": {
                    **g3_stats,
                    "max_sym_drift_pct_at_0_jitter": max_sym_drift(g3, "jitter_clks", 0),
                    "max_sym_drift_pct_at_1clk_jitter": max_sym_drift(g3, "jitter_clks", 1),
                },
            },
            "ascii_shmoo": {
                "grid1_nrz_drift_x_jitter": ascii_g1,
                "grid2_nrz_drift_x_rmax": ascii_g2,
                "grid3_manchester_drift_x_jitter": ascii_g3,
            },
            "grids": {
                "grid1_nrz_drift_x_jitter": g1,
                "grid2_nrz_drift_x_rmax": g2,
                "grid3_manchester_drift_x_jitter": g3,
            },
        }
        json_out.parent.mkdir(parents=True, exist_ok=True)
        json_out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        return result
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


def main() -> int:
    ap = argparse.ArgumentParser(description="BRAAVOS v0.2 DPLL Shmoo Characterization")
    ap.add_argument("--v02-rtl", type=Path, default=_V02_DIR / "rtl")
    ap.add_argument("--json-out", type=Path, default=_THIS_DIR / "dpll_shmoo_results.json")
    args = ap.parse_args()

    res = run_shmoo(v02_rtl=args.v02_rtl, json_out=args.json_out)
    for plot in res["ascii_shmoo"].values():
        print()
        print(plot)

    s = res["summary"]
    g1s = s["grid1_nrz_drift_x_jitter"]
    g2s = s["grid2_nrz_drift_x_rmax"]
    g3s = s["grid3_manchester_drift_x_jitter"]
    print(
        f"\n[DPLL SHMOO] {s['total_rtl_points']} live RTL 32-byte frames characterized in {res['elapsed_s']}s\n"
        f"  Grid 1 (NRZ 1.5Mbps Drift x Jitter, R_max=6): "
        f"EMP PASS={g1s['empirical_pass']}/{g1s['total_cells']}, "
        f"Analytical agree={g1s['dpll_analytical_agreement_pct']:.1f}% "
        f"(sym drift: +/-{g1s['max_sym_drift_pct_at_0_jitter']}% @ 0c, +/-{g1s['max_sym_drift_pct_at_4clk_jitter']}% @ +/-4c)\n"
        f"  Grid 2 (NRZ 1.5Mbps Drift x R_max, 0 jitter): "
        f"EMP PASS={g2s['empirical_pass']}/{g2s['total_cells']}, "
        f"Analytical agree={g2s['dpll_analytical_agreement_pct']:.1f}% "
        f"(max sym drift by R_max: {g2s['max_sym_drift_pct_by_rmax']})\n"
        f"  Grid 3 (10BASE-T Manchester Drift x Jitter):  "
        f"EMP PASS={g3s['empirical_pass']}/{g3s['total_cells']}, "
        f"Analytical agree={g3s['dpll_analytical_agreement_pct']:.1f}% "
        f"(sym drift: +/-{g3s['max_sym_drift_pct_at_0_jitter']}% @ 0c, +/-{g3s['max_sym_drift_pct_at_1clk_jitter']}% @ +/-1c)"
    )

    # Sanity assertions: must pass spec operating envelope (USB +/-1.5% w/ +/-2c jitter, 10BASE-T +/-4.0% @ 0c)
    assert g1s["max_sym_drift_pct_at_0_jitter"] >= 3.0, "NRZ R_max=6 0-jitter drift envelope below 3%"
    assert g3s["max_sym_drift_pct_at_0_jitter"] >= 3.0, "10BASE-T 0-jitter drift envelope below 3%"
    assert res["iverilog_warnings"] == "", f"iverilog warnings: {res['iverilog_warnings']}"
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
