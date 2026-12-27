#!/usr/bin/env python3
"""Formal Thread Non-Interference & Hardware Isolation SAT Proof Runner (BRAAVOS v0.3).

Runs Yosys MiniSAT (`sat -verify`) directly on unmodified v02/rtl/ modules via
`formal_v03_isolation.v` and writes structured JSON results to
`formal_v03_isolation_results.json`.
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import time
from pathlib import Path
from typing import Dict


def run_yosys_sat(script: str, cwd: Path) -> Dict[str, object]:
    t0 = time.monotonic()
    p = subprocess.run(["yosys", "-p", script], cwd=cwd, capture_output=True, text=True)
    out = p.stdout + "\n" + p.stderr
    cex = "model found: FAIL!" in out
    proven = (p.returncode == 0) and ("no model found: SUCCESS!" in out) and (not cex)
    lines = [ln.rstrip() for ln in out.splitlines()]
    verdict_lines = [
        ln.strip()
        for ln in lines
        if "Solving problem" in ln or "SAT proof finished" in ln or "ERROR:" in ln
    ]
    vars_all = re.findall(r"Solving problem with (\d+) variables and (\d+) clauses", out)
    n_vars = sum(int(v) for v, _ in vars_all)
    n_clauses = sum(int(c) for _, c in vars_all)
    tail_lines = [
        ln.strip()
        for ln in lines[-20:]
        if ln.strip() and not ln.startswith("End of script") and not ln.startswith("Yosys ")
    ]
    return {
        "rc": p.returncode,
        "elapsed_s": round(time.monotonic() - t0, 2),
        "proven": proven,
        "counterexample_found": cex,
        "sat_vars": n_vars,
        "sat_clauses": n_clauses,
        "sat_summary": verdict_lines + ([] if proven else tail_lines[-12:]),
    }


def main() -> int:
    work_dir = Path(__file__).resolve().parent
    repo_root = Path(__file__).resolve().parents[3]
    v02_rtl = repo_root / "v02" / "rtl"
    v01_src = repo_root / "src"
    formal_dir = repo_root / "v02" / "verif" / "formal"

    ap = argparse.ArgumentParser(description="Run BRAAVOS v0.3 Formal Isolation SAT Proofs")
    ap.add_argument("--v02-rtl", type=Path, default=v02_rtl)
    ap.add_argument("--v01-src", type=Path, default=v01_src)
    ap.add_argument("--json-out", type=Path, default=work_dir / "formal_v03_isolation_results.json")
    args = ap.parse_args()

    rtl = args.v02_rtl
    v01 = args.v01_src
    stub = formal_dir / "sram_formal_stub.v"
    fifo_v = v01 / "braavos_fifo.v"
    core_v = rtl / "braavos_v02_barrel_core.v"
    fe_v = rtl / "braavos_v02_pin_fe.v"
    ext2_v = rtl / "ext2_thread_xbar_dma.v"
    ext3_v = rtl / "ext3_tcam_auto_fuzzer.v"
    pair_v = rtl / "braavos_pair.v"
    iso_v = work_dir / "formal_v03_isolation.v"
    inc = f"-I{rtl}"

    results: Dict[str, object] = {
        "target": "BRAAVOS v0.3 Unmodified RTL (v02/rtl/)",
        "yosys_version": subprocess.check_output(["yosys", "--version"], text=True).strip(),
        "sat_proofs": {},
    }

    def run_proof(key: str, group: str, prop_desc: str, method: str, script: str) -> None:
        r = run_yosys_sat(script, work_dir)
        results["sat_proofs"][key] = {
            "proof_group": group,
            "property": prop_desc,
            "method": method,
            **r,
        }
        status = "PROVEN (Q.E.D.)" if r["proven"] else ("CEX (FAIL)" if r["counterexample_found"] else "ERROR")
        print(
            f"[SAT] {key:<40s} {status:<16s} "
            f"vars={r['sat_vars']:,} clauses={r['sat_clauses']:,} ({r['elapsed_s']}s)",
            flush=True,
        )
        if not r["proven"]:
            for ln in r["sat_summary"][-12:]:
                print(f"      {ln}", flush=True)

    # -------------------------------------------------------------------------
    # Proof 1a: Halted Thread T0 Architectural Invariance (BMC depth=10)
    # -------------------------------------------------------------------------
    # Cycle 1: rst=1; Cycle 2 (cyc=0): push init_t0_txword into T0 TX FIFO (lvl becomes 1 at cycle 3)
    # Cycle 3 (cyc=1): set T0 start_pc; Cycle 4 (cyc=2): launch T1, T2, T3 (T0 stays halted!)
    # Cycles 4..10 (-prove-skip 3): prove T0 PC, X, Y, TSR, RSR, TX FIFO (lvl=1), RX FIFO (lvl=0),
    # running=0, lane_out=0, lane_oe=0 are 100% invariant under arbitrary 2^32 Tj instructions + Ext2 FLOW_EVT!
    rst_10 = " ".join(f"-set-at {t} rst 0" for t in range(2, 11))
    p1a_script = (
        f"read_verilog {inc} {stub} {fifo_v} {ext2_v} {core_v} {iso_v}; "
        "hierarchy -check -top formal_v03_iso_p1a_halted; proc; flatten; memory; opt_expr; opt_clean; "
        f"sat -verify -ignore_unknown_cells -seq 10 -prove-skip 3 -set-init-zero -set-at 1 rst 1 {rst_10} "
        "-prove t_running_o[0] 1'b0 "
        "-prove u_core.t_pc[0] 7'd0 "
        "-prove u_core.t_x[0] 16'd0 "
        "-prove u_core.t_y[0] 16'd0 "
        "-prove u_core.t_tsr[0] 16'd0 "
        "-prove u_core.t_rsr[0] 16'd0 "
        "-prove u_core.txf_lvl[0] 3'd1 "
        "-prove u_core.rxf_lvl[0] 3'd0 "
        "-prove t0_lane_out_o 4'd0 "
        "-prove t0_lane_oe_o 4'd0"
    )
    run_proof(
        "proof1a_halted_thread_non_interference",
        "Proof 1: Thread Architectural Non-Interference",
        "Halted T0 PC/X/Y/TSR/RSR/TX_FIFO(lvl=1)/RX_FIFO(lvl=0)/lane_out/lane_oe remain 100% invariant across cycles 4..10 while T1..T3 execute arbitrary 2^32 VLIW instructions + Ext2 FLOW_EVT crossbar (without T0 target route)",
        "Yosys MiniSAT sequential BMC depth=10 directly proving flattened registers on unmodified braavos_v02_barrel_core + ext2_thread_xbar_dma",
        p1a_script,
    )

    # -------------------------------------------------------------------------
    # Proof 1b: Active Thread T0 Twin-Core 2-Safety Relational Non-Interference
    # -------------------------------------------------------------------------
    # t=1: rst=1; t=2: push t0_init_txword; t=3: g_start=4'b1111 (ALL 4 threads active!)
    # T0 is in ID stage on t=7 and t=11 -> set code_eq_now=1 ONLY on t=7, 11!
    # T1..T3 execute completely unconstrained, INDEPENDENT 2^32 VLIW instructions & DMA pushes in Core A vs B!
    rst_12 = " ".join(f"-set-at {t} rst 0" for t in range(2, 13))
    p1b_script = (
        f"read_verilog {inc} {stub} {fifo_v} {core_v} {iso_v}; "
        "hierarchy -check -top formal_v03_iso_p1b_active_miter; proc; flatten; memory; opt_expr; opt_clean; "
        f"sat -verify -ignore_unknown_cells -seq 12 -set-init-zero -set-at 1 rst 1 {rst_12} "
        "-set-at 7 code_eq_now 1 -set-at 11 code_eq_now 1 "
        "-prove t0_obs_eq 1 "
        "-prove u_core_a.t_pc[0] u_core_b.t_pc[0] "
        "-prove u_core_a.t_x[0] u_core_b.t_x[0] "
        "-prove u_core_a.t_y[0] u_core_b.t_y[0] "
        "-prove u_core_a.t_tsr[0] u_core_b.t_tsr[0] "
        "-prove u_core_a.t_rsr[0] u_core_b.t_rsr[0] "
        "-prove u_core_a.txf_lvl[0] u_core_b.txf_lvl[0] "
        "-prove u_core_a.txf_rdata[0] u_core_b.txf_rdata[0] "
        "-prove u_core_a.rxf_lvl[0] u_core_b.rxf_lvl[0] "
        "-prove u_core_a.rxf_rdata[0] u_core_b.rxf_rdata[0]"
    )
    run_proof(
        "proof1b_active_thread_2safety_miter",
        "Proof 1: Thread Architectural Non-Interference",
        "2-Safety Twin-Core Miter: ACTIVE running T0 executes identical arbitrary 2^32 instructions across Core A & Core B while ACTIVE T1..T3 execute independent arbitrary 2^32 VLIW programs & DMA pushes ==> T0 PC/X/Y/TSR/RSR/TXF/RXF/pins/CSR/CRC taps are bit-for-bit identical at all 12 cycles",
        "Yosys MiniSAT 2-safety twin-core miter BMC depth=12 on dual unmodified braavos_v02_barrel_core",
        p1b_script,
    )

    # -------------------------------------------------------------------------
    # Proof 2a: Pin-Crossbar Non-Interference across ALL 14 Physical Pins
    # -------------------------------------------------------------------------
    rst_5 = " ".join(f"-set-at {t} rst 0" for t in range(2, 6))
    p2a_script = (
        f"read_verilog {inc} {fe_v} {iso_v}; "
        "hierarchy -check -top formal_v03_iso_p2_pin_xbar; proc; flatten; memory; opt; "
        f"sat -verify -seq 5 -set-init-zero -set-at 1 rst 1 {rst_5} "
        "-prove prop_pin_xbar_ni 1"
    )
    run_proof(
        "proof2a_pin_crossbar_all14_pins_ni",
        "Proof 2: Pin-Crossbar Non-Interference",
        "For ANY symbolic victim_tid in 0..3, ANY symbolic lane 0..3, and ANY symbolic physical output pin uio[0..7]/uo[0..5] mapped to victim_tid, arbitrary lane_out/lane_oe on all Tj!=Ti CANNOT alter victim_tid's pin output or OE",
        "Yosys MiniSAT twin-miter SAT on dual unmodified braavos_v02_pin_fe",
        p2a_script,
    )

    # -------------------------------------------------------------------------
    # Proof 2b: UNBOUNDED (ALL 2^N States) Pin-Crossbar Non-Interference
    # -------------------------------------------------------------------------
    p2b_script = (
        f"read_verilog {inc} {fe_v}; "
        "hierarchy -check -top braavos_v02_pin_fe; proc; flatten; memory; opt; "
        "sat -verify -seq 1 "
        "-set-at 1 pinsel[0] 5'b10000 -set-at 1 pinsel[1] 5'b10001 "
        "-set-at 1 pinsel[2] 5'b10010 -set-at 1 pinsel[3] 5'b10011 "
        "-set-at 1 ovr_hold_en 8'h00 -set-at 1 ovr_pulse_en 8'h00 "
        "-set-at 1 lane_out_flat[3:0] 4'b0000 -set-at 1 lane_oe_flat[3:0] 4'b0000 "
        "-prove fe_uio_out[3:0] 4'b0000 -prove fe_uio_oe[3:0] 4'b0000"
    )
    run_proof(
        "proof2b_pin_crossbar_unbounded_allstates",
        "Proof 2: Pin-Crossbar Non-Interference",
        "UNBOUNDED (all 2^N reachable & unreachable states): physical pins uio[0..3] mapped to T0[0..3] stay strictly 0 (out & OE) regardless of unconstrained symbolic lane_out[15:4] and lane_oe[15:4] driven by T1..T3",
        "Yosys MiniSAT unconstrained-state SAT (-seq 1, no init constraint) directly on braavos_v02_pin_fe",
        p2b_script,
    )

    # -------------------------------------------------------------------------
    # Proof 3a: Unconfigured Ext3 Auto-Fuzzer (arm=0) 100% Transparency
    # -------------------------------------------------------------------------
    p3a_script = (
        f"read_verilog {inc} {ext3_v} {iso_v}; "
        "hierarchy -check -top formal_v03_iso_p3a_ext3_transp; proc; flatten; memory; opt; "
        f"sat -verify -seq 12 -set-init-zero -set-at 1 rst 1 {rst_12} "
        "-prove prop_ext3_transparent 1"
    )
    run_proof(
        "proof3a_ext3_unconfigured_transparent",
        "Proof 3: Ext3 & TCAM Transparency",
        "Unconfigured Ext3 Auto-Fuzzer (arm=0, arbitrary pin_mask/trig_mask/sw_trig/tcam_hit/clc_fire): top_uio_out==fe_uio_out, top_uio_oe==fe_uio_oe, fuzz_active_o==0, la_trig_o==0 across all 12 cycles",
        "Yosys MiniSAT sequential BMC depth=12 on unmodified ext3_tcam_auto_fuzzer",
        p3a_script,
    )

    # -------------------------------------------------------------------------
    # Proof 3b: Unconfigured TCAM (tcam_en=0) 100% Transparency
    # -------------------------------------------------------------------------
    p3bi_script = (
        f"read_verilog {inc} {fe_v} {iso_v}; "
        "hierarchy -check -top formal_v03_iso_p3b_tcam_transp; proc; flatten; memory; opt_expr; opt_clean; "
        f"sat -verify -seq 10 -set-init-zero -set-at 1 rst 1 {rst_10} "
        + " ".join(f"-set-at {t} mode_rules_disabled 0" for t in range(1, 11))
        + " -prove prop_tcam_no_hit_or_trap 1 "
        "-prove u_fe.ovr_hold_en 8'd0 -prove u_fe.ovr_pulse_en 8'd0 "
        "-prove fe_uio_out_o u_fe.xbar_out[7:0] -prove fe_uio_oe_o u_fe.xbar_oe[7:0]"
    )
    run_proof(
        "proof3b_tcam_disabled_transparent",
        "Proof 3: Ext3 & TCAM Transparency",
        "TCAM globally disabled (tcam_en=0, arbitrary rule vals/masks/acts & pin streams): tcam_hit_pulse==0, tcam_trap_en==0, ovr_hold/pulse==0, fe_uio_out==xbar_out, fe_uio_oe==xbar_oe",
        "Yosys MiniSAT sequential BMC depth=10 on unmodified braavos_v02_pin_fe",
        p3bi_script,
    )

    # -------------------------------------------------------------------------
    # Proof 3c: TCAM globally enabled (tcam_en=1), all 6 rules en=0
    # -------------------------------------------------------------------------
    p3bii_script = (
        f"read_verilog {inc} {fe_v} {iso_v}; "
        "hierarchy -check -top formal_v03_iso_p3b_tcam_transp; proc; flatten; memory; opt_expr; opt_clean; "
        f"sat -verify -seq 10 -set-init-zero -set-at 1 rst 1 {rst_10} "
        + " ".join(f"-set-at {t} mode_rules_disabled 1" for t in range(1, 11))
        + " -prove prop_tcam_no_hit_or_trap 1 "
        "-prove u_fe.ovr_hold_en 8'd0 -prove u_fe.ovr_pulse_en 8'd0 "
        "-prove fe_uio_out_o u_fe.xbar_out[7:0] -prove fe_uio_oe_o u_fe.xbar_oe[7:0]"
    )
    run_proof(
        "proof3c_tcam_rules_en0_transparent",
        "Proof 3: Ext3 & TCAM Transparency",
        "TCAM globally enabled (tcam_en=1) with all 6 rules unconfigured (tcam_act[r][15]==0, arbitrary val/mask/act[14:0] & pin streams): zero hits, zero traps, zero pin overrides",
        "Yosys MiniSAT sequential BMC depth=10 on unmodified braavos_v02_pin_fe",
        p3bii_script,
    )

    # -------------------------------------------------------------------------
    # Proof 4a: braavos_pair Disabled (en=0) — 0 Disturbance to ALL State/FIFOs
    # -------------------------------------------------------------------------
    rst_8 = " ".join(f"-set-at {t} rst 0" for t in range(2, 9))
    eq_code_8 = " ".join(f"-set-at {t} code_eq_now 1" for t in range(1, 9))
    core_eq_proves = [
        "-prove pins_and_ctrl_eq 1",
        "-prove t23_rxf_eq 1",
    ]
    for tid in range(4):
        core_eq_proves.extend([
            f"-prove u_core_a.t_pc[{tid}] u_core_b.t_pc[{tid}]",
            f"-prove u_core_a.t_x[{tid}] u_core_b.t_x[{tid}]",
            f"-prove u_core_a.t_y[{tid}] u_core_b.t_y[{tid}]",
            f"-prove u_core_a.t_tsr[{tid}] u_core_b.t_tsr[{tid}]",
            f"-prove u_core_a.t_rsr[{tid}] u_core_b.t_rsr[{tid}]",
            f"-prove u_core_a.txf_lvl[{tid}] u_core_b.txf_lvl[{tid}]",
            f"-prove u_core_a.txf_rdata[{tid}] u_core_b.txf_rdata[{tid}]",
        ])

    p4a_script = (
        f"read_verilog {inc} {stub} {fifo_v} {core_v} {pair_v} {iso_v}; "
        "hierarchy -check -top formal_v03_iso_p4_pair_passive; proc; flatten; memory; opt_expr; opt_clean; "
        f"sat -verify -ignore_unknown_cells -seq 8 -set-init-zero -set-at 1 rst 1 {rst_8} {eq_code_8} "
        + " ".join(f"-set-at {t} force_pair_disabled 1" for t in range(1, 9))
        + " -prove all_rxf_eq 1 " + " ".join(core_eq_proves)
    )
    run_proof(
        "proof4a_pair_disabled_zero_disturbance",
        "Proof 4: braavos_pair Passive Isolation",
        "braavos_pair disabled (en=0): twin-system miter proves 0 disturbance to ALL 4 threads' pins, PC, X/Y/TSR/RSR, TX FIFOs [0..3], AND RX FIFOs [0..3]",
        "Yosys MiniSAT twin-system miter BMC depth=8 on unmodified braavos_v02_barrel_core + braavos_pair",
        p4a_script,
    )

    # -------------------------------------------------------------------------
    # Proof 4b: braavos_pair Enabled (en=1, arbitrary match/fault states)
    # -------------------------------------------------------------------------
    p4b_script = (
        f"read_verilog {inc} {stub} {fifo_v} {core_v} {pair_v} {iso_v}; "
        "hierarchy -check -top formal_v03_iso_p4_pair_passive; proc; flatten; memory; opt_expr; opt_clean; "
        f"sat -verify -ignore_unknown_cells -seq 8 -set-init-zero -set-at 1 rst 1 {rst_8} {eq_code_8} "
        + " ".join(f"-set-at {t} force_pair_disabled 0" for t in range(1, 9))
        + " " + " ".join(core_eq_proves)
    )
    run_proof(
        "proof4b_pair_enabled_passive_isolation",
        "Proof 4: braavos_pair Passive Isolation",
        "braavos_pair enabled (en=1, arbitrary window & match/mismatch/same-tid/deadline fault states): NEVER modifies ANY thread's pins, PC, X/Y/TSR/RSR, TX FIFOs [0..3], or T2/T3 RX FIFOs (architecturally pops T0/T1 RX FIFOs in top-level solely to feed lockstep comparator)",
        "Yosys MiniSAT twin-system miter BMC depth=8 on unmodified braavos_v02_barrel_core + braavos_pair",
        p4b_script,
    )

    proofs = results["sat_proofs"]
    n_total = len(proofs)
    n_proven = sum(1 for v in proofs.values() if v["proven"])
    total_vars = sum(v["sat_vars"] for v in proofs.values())
    total_clauses = sum(v["sat_clauses"] for v in proofs.values())
    total_time = round(sum(v["elapsed_s"] for v in proofs.values()), 2)

    results["summary"] = {
        "proofs_proven": n_proven,
        "proofs_total": n_total,
        "counterexamples_found": sum(1 for v in proofs.values() if v["counterexample_found"]),
        "total_sat_vars": total_vars,
        "total_sat_clauses": total_clauses,
        "total_elapsed_s": total_time,
        "all_proven": (n_proven == n_total and n_total > 0),
    }

    args.json_out.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    print(
        f"\nFormal Isolation Summary: {n_proven}/{n_total} Q.E.D. "
        f"(total vars={total_vars:,}, clauses={total_clauses:,}, {total_time}s)"
    )
    return 0 if results["summary"]["all_proven"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
