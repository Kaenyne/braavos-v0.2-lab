#!/usr/bin/env python3
"""Formal Verification Runner for BRAAVOS using Yosys (`read_verilog -formal` + `sat -prove`).

1. Syntax-verifies all three formal harnesses with `yosys -p "read_verilog -formal ..."`
   (ready for SymbiYosys `sby -f *.sby` when `sby` + `z3` are installed).
2. Runs real mathematical SAT proofs directly via Yosys's built-in MiniSAT engine (`sat -prove`):
   - Pack 1a (`od_safety_unconditional_all_states`): Unconditional combinational SAT proof
     directly on `braavos_bit_engine`: whenever `l_od == 4'b1111`, `lane_out == 4'b0000`,
     hence `!(lane_oe & lane_out)` across ALL reachable AND unreachable states (unbounded!).
   - Pack 1b (`od_safety_bmc10`): Black-box sequential SAT proof over `formal_od_safety`
     (depth=10) with arbitrary CSR writes, instructions, and inputs.
   - Pack 2 (`fifo_integrity_bmc12`): Sequential SAT proof over all push/pop sequences &
     symbolic 16-bit data words proving flag consistency, overflow/underflow safety,
     and strict FIFO ordering.
   - Pack 3 (`formal_coder_bijection`): Symbolic 8-bit TX->RX SAT checks proving:
       * 1-tick NRZI TX->RX bijection holds for all 256 bytes (PROVEN on v0.1)
       * Differential Manchester complementary safety FAILS with SAT counterexample on v0.1
       * 2-tick 5-bit stuffing uniform width FAILS with SAT counterexample on v0.1
"""

from __future__ import annotations

import argparse
import json
import subprocess
import time
from pathlib import Path
from typing import Dict


def run_yosys_syntax(script: str, cwd: Path) -> Dict[str, object]:
    t0 = time.monotonic()
    p = subprocess.run(["yosys", "-q", "-p", script], cwd=cwd, capture_output=True, text=True)
    return {
        "rc": p.returncode,
        "elapsed_s": round(time.monotonic() - t0, 2),
        "stderr": p.stderr,
    }


def run_yosys_sat(script: str, cwd: Path) -> Dict[str, object]:
    t0 = time.monotonic()
    p = subprocess.run(["yosys", "-p", script], cwd=cwd, capture_output=True, text=True)
    out = p.stdout + "\n" + p.stderr
    proven = "no model found: SUCCESS!" in out
    cex = "model found: FAIL!" in out
    lines = [ln.rstrip() for ln in out.splitlines()]
    # Capture SAT verdict & failing-cycle tail of witness table
    verdict_lines = [ln.strip() for ln in lines if "Solving problem" in ln or "SAT proof finished" in ln]
    tail_lines = [ln.strip() for ln in lines[-35:] if ln.strip() and not ln.startswith("End of script") and not ln.startswith("Yosys ")]
    summary_lines = verdict_lines + tail_lines[-25:]
    return {
        "rc": p.returncode,
        "elapsed_s": round(time.monotonic() - t0, 2),
        "proven": proven,
        "counterexample_found": cex,
        "sat_summary": summary_lines,
    }


def main() -> int:
    formal_dir = Path(__file__).resolve().parent
    vf_dir = formal_dir.parent
    repo_root = vf_dir.parent.parent

    ap = argparse.ArgumentParser(description="Run Yosys formal syntax checks and SAT proofs")
    ap.add_argument("--src-dir", type=Path, default=repo_root / "src")
    ap.add_argument("--json-out", type=Path, default=vf_dir / "formal_results.json")
    args = ap.parse_args()

    src = args.src_dir
    fifo_v = src / "braavos_fifo.v"
    be_v = src / "braavos_bit_engine.v"

    results: Dict[str, object] = {
        "yosys_version": subprocess.check_output(["yosys", "--version"], text=True).strip(),
        "syntax_checks": {},
        "sat_proofs": {},
    }

    # 1. Syntax-verify all formal harnesses with `read_verilog -formal`
    harnesses = [
        ("formal_od_safety", [fifo_v, be_v, formal_dir / "formal_od_safety.v"]),
        ("formal_fifo", [fifo_v, formal_dir / "formal_fifo.v"]),
        ("formal_coder_bijection_v01", [fifo_v, be_v, formal_dir / "formal_coder_bijection.v"]),
        ("formal_coder_bijection_v02", [fifo_v, be_v, formal_dir / "formal_coder_bijection.v"]),
    ]
    for name, files in harnesses:
        top = name.replace("_v01", "").replace("_v02", "")
        extra = "-DCHECK_V02_REQUIREMENTS" if name.endswith("_v02") else ""
        flist = " ".join(str(f) for f in files)
        script = f"read_verilog -formal {extra} {flist}; prep -top {top}"
        r = run_yosys_syntax(script, formal_dir)
        ok = (r["rc"] == 0)
        results["syntax_checks"][name] = {
            "ok": ok,
            "elapsed_s": r["elapsed_s"],
            "error": "" if ok else r["stderr"][-400:],
        }
        print(f"[syntax] {name:<30s} {'PASS' if ok else 'FAIL'} ({r['elapsed_s']}s)")

    # 2a. UNCONDITIONAL All-States SAT proof directly on braavos_bit_engine (unbounded, ALL 2^N flip-flop states!)
    # With -seq 1 and NO -set-init-zero, every flip-flop in the entire engine is an unconstrained symbolic variable!
    od_uncond_script = (
        f"read_verilog {fifo_v} {be_v}; "
        "hierarchy -check -top braavos_bit_engine; proc; flatten; memory; "
        "sat -verify -seq 1 -set-at 1 l_od 4'b1111 -prove lane_out 4'b0000"
    )
    r_od_uncond = run_yosys_sat(od_uncond_script, formal_dir)
    results["sat_proofs"]["od_safety_unconditional_all_states"] = {
        "property": "UNCONDITIONAL (all 2^N reachable & unreachable states): l_od == 4'b1111 ==> lane_out == 4'b0000 ==> !(lane_oe & lane_out)",
        "method": "Yosys MiniSAT unconstrained-state SAT proof directly on braavos_bit_engine (unbounded)",
        **r_od_uncond,
    }
    print(f"[SAT] od_safety_unconditional         proven={r_od_uncond['proven']} ({r_od_uncond['elapsed_s']}s)")

    # 2b. Black-box sequential SAT proof of formal_od_safety (depth 10, arbitrary CSR writes/instructions)
    od_rst_seq = " ".join([f"-set-at {t} rst 0" for t in range(2, 11)])
    od_bmc_script = (
        f"read_verilog {fifo_v} {be_v} {formal_dir / 'formal_od_safety.v'}; "
        "hierarchy -check -top formal_od_safety; proc; flatten; memory; opt; "
        f"sat -verify -seq 10 -set-init-zero -set-at 1 rst 1 {od_rst_seq} "
        "-prove prop_od_no_drive_high 1"
    )
    r_od_bmc = run_yosys_sat(od_bmc_script, formal_dir)
    results["sat_proofs"]["od_safety_bmc10"] = {
        "property": "!(lane_oe[i] & lane_out[i]) whenever l_od[i] is set (black-box CSR shadow, arbitrary instructions/CSR writes)",
        "method": "Yosys MiniSAT sequential BMC depth=10 over flattened formal_od_safety",
        **r_od_bmc,
    }
    print(f"[SAT] od_safety_bmc10                 proven={r_od_bmc['proven']} ({r_od_bmc['elapsed_s']}s)")

    # 2c. FIFO Integrity & Strict Ordering (sequential SAT depth=12 over all push/pop/wdata sequences)
    fifo_sets = " ".join([f"-set-at {t} rst 0" for t in range(2, 13)])
    fifo_script = (
        f"read_verilog {fifo_v} {formal_dir / 'formal_fifo.v'}; "
        "hierarchy -check -top formal_fifo; proc; flatten; memory; opt; "
        f"sat -verify -seq 12 -set-init-zero -set-at 1 rst 1 {fifo_sets} "
        "-prove prop_flags_ok 1 -prove prop_no_ovf_udf_ok 1 -prove prop_order_data_ok 1 -prove prop_all_ok 1"
    )
    r_fifo = run_yosys_sat(fifo_script, formal_dir)
    results["sat_proofs"]["fifo_integrity_bmc12"] = {
        "property": "FIFO flags, overflow/underflow non-corruption, and strict data ordering vs independent reference queue",
        "method": "Yosys MiniSAT sequential BMC depth=12 over all symbolic push/pop/wdata[15:0] sequences",
        **r_fifo,
    }
    print(f"[SAT] fifo_integrity_bmc12            proven={r_fifo['proven']} ({r_fifo['elapsed_s']}s)")

    # 2d. 1-Tick NRZI TX->RX Bijection across ALL 256 symbolic bytes (expected PROVEN on v0.1)
    rst_seq_18 = " ".join([f"-set-at {t} rst 0" for t in range(2, 19)])
    nrzi_script = (
        f"read_verilog {fifo_v} {be_v} {formal_dir / 'formal_coder_bijection.v'}; "
        "hierarchy -check -top formal_coder_bijection; proc; flatten; memory; opt; "
        f"sat -verify -seq 18 -set-init-zero -set-at 1 rst 1 {rst_seq_18} "
        "-prove prop_nrzi_1tick_bijection 1"
    )
    r_nrzi = run_yosys_sat(nrzi_script, formal_dir)
    results["sat_proofs"]["coder_nrzi_1tick_bijection"] = {
        "property": "1-tick .wrap NRZI TX->RX recovers exact symbolic byte for all 256 byte values",
        "expected_on_v01": "PROVEN",
        "method": "Yosys MiniSAT sequential BMC depth=18 over symbolic sym_tx_byte[7:0]",
        **r_nrzi,
    }
    print(f"[SAT] coder_nrzi_1tick_bijection      proven={r_nrzi['proven']} ({r_nrzi['elapsed_s']}s)")

    # 2e. Differential Manchester Complementary Safety (expected COUNTEREXAMPLE on v0.1, PROVEN on v0.2!)
    man_script = (
        f"read_verilog {fifo_v} {be_v} {formal_dir / 'formal_coder_bijection.v'}; "
        "hierarchy -check -top formal_coder_bijection; proc; flatten; memory; opt; "
        f"sat -verify -seq 18 -set-init-zero -set-at 1 rst 1 {rst_seq_18} "
        "-show latched_byte -show a_out -show prop_diff_man_complementary "
        "-prove prop_diff_man_complementary 1"
    )
    r_man = run_yosys_sat(man_script, formal_dir)
    results["sat_proofs"]["coder_diff_manchester_safety"] = {
        "property": "Differential Manchester maintains lane_out[1] == ~lane_out[0] on both Phase 0 and Phase 1",
        "expected_on_v01": "FAIL (SAT counterexample exposing Phase-0 bug in braavos_bit_engine.v:355-366)",
        "expected_on_v02": "PROVEN",
        "method": "Yosys MiniSAT sequential BMC depth=18 over symbolic sym_tx_byte[7:0]",
        **r_man,
    }
    print(f"[SAT] coder_diff_manchester_safety    proven={r_man['proven']} cex={r_man['counterexample_found']} ({r_man['elapsed_s']}s)")

    # 2f. 2-Tick CAN 5-Bit Stuffing Uniform Bit Width (expected COUNTEREXAMPLE on v0.1, PROVEN on v0.2!)
    rst_seq_22 = " ".join([f"-set-at {t} rst 0" for t in range(2, 23)])
    stuff_script = (
        f"read_verilog {fifo_v} {be_v} {formal_dir / 'formal_coder_bijection.v'}; "
        "hierarchy -check -top formal_coder_bijection; proc; flatten; memory; opt; "
        f"sat -verify -seq 22 -set-init-zero -set-at 1 rst 1 {rst_seq_22} "
        "-show latched_byte -show prop_stuff_uniform_bit_width "
        "-prove prop_stuff_uniform_bit_width 1"
    )
    r_stuff = run_yosys_sat(stuff_script, formal_dir)
    results["sat_proofs"]["coder_2tick_stuff_uniform_width"] = {
        "property": "2-tick (OUT+JMP) CAN 5-bit stuffing emits uniform 2-tick bits (never replays OUT for 1-tick half-width stuff bit)",
        "expected_on_v01": "FAIL (SAT counterexample exposing OUT replay bug in braavos_bit_engine.v:368-373)",
        "expected_on_v02": "PROVEN",
        "method": "Yosys MiniSAT sequential BMC depth=22 over symbolic sym_tx_byte[7:0]",
        **r_stuff,
    }
    print(f"[SAT] coder_2tick_stuff_uniform_width proven={r_stuff['proven']} cex={r_stuff['counterexample_found']} ({r_stuff['elapsed_s']}s)")

    args.json_out.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
