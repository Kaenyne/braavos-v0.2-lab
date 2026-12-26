#!/usr/bin/env python3
"""Post-Synthesis Gate-Level Simulation with Randomized Flop Init (`POWERUP_SEED`).

Synthesizes the complete BRAAVOS v0.3 chip (`tt_um_lucasew0_braavos_v02`, all `v02/rtl/*.v`
plus reused `src/*.v`, blackboxing the 4 IHP 512x16 SRAM macros via `src/sram_bb.v`)
down to a flat gate-level netlist using Yosys + ABC, generates a behavioral standard-gate
library (`cells_randinit.v`) where EVERY synthesized flip-flop initializes at `t=0` via a
deterministic per-instance PRNG seeded by `+POWERUP_SEED=<N>` (plus `+POWERUP_ALL1` and
`+POWERUP_X` modes) BEFORE `rst_n` is pulsed, and executes live cocotb verification against
the flat gate-level netlist across multiple seeds.

Emits structured results to `v02/verif/synth_gl_randinit_results.json`.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import re
import shutil
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Tuple


CELLS_RANDINIT_V = r"""`timescale 1ns / 1ps

// Deterministic per-instance flip-flop power-up PRNG supporting:
//   +POWERUP_SEED=<N>  : xorshift32 per-flop 0/1 initialization (default seed=1)
//   +POWERUP_ALL1      : every flop wakes up to 1'b1
//   +POWERUP_X         : every flop wakes up to 1'bx (4-state X-propagation audit)
module gl_powerup_prng;
  reg        init_done;
  reg        use_x;
  reg        use_all1;
  reg [31:0] lfsr;
  integer    seed_val;
  integer    flops_inited;
  integer    flops_one;
  integer    flops_x;

  function automatic reg get_init_bit;
    input reg dummy;
    integer s;
    reg [31:0] x;
    begin
      if (init_done !== 1'b1) begin
        init_done    = 1'b1;
        flops_inited = 0;
        flops_one    = 0;
        flops_x      = 0;
        use_x        = $test$plusargs("POWERUP_X");
        use_all1     = $test$plusargs("POWERUP_ALL1");
        s            = 1;
        if ($value$plusargs("POWERUP_SEED=%d", s)) begin
          seed_val = s;
        end else begin
          seed_val = 1;
        end
        lfsr = seed_val ^ 32'h9E3779B9;
        if (lfsr == 32'd0) lfsr = 32'hA5A55A5A;
      end
      flops_inited = flops_inited + 1;
      if (use_x) begin
        flops_x      = flops_x + 1;
        get_init_bit = 1'bx;
      end else if (use_all1) begin
        flops_one    = flops_one + 1;
        get_init_bit = 1'b1;
      end else begin
        x = lfsr;
        x = x ^ (x << 13);
        x = x ^ (x >> 17);
        x = x ^ (x << 5);
        lfsr = x;
        if (x[0]) flops_one = flops_one + 1;
        get_init_bit = x[0];
      end
    end
  endfunction

  initial begin
    #1;
    $display("[GL_RANDINIT] seed=%0d use_x=%0d use_all1=%0d flops_inited=%0d flops_one=%0d flops_x=%0d",
             seed_val, use_x, use_all1, flops_inited, flops_one, flops_x);
    $fflush;
  end
endmodule

// ---------------------------------------------------------------------------
// Combinational Yosys gate primitives (matching /usr/share/yosys/simcells.v)
// ---------------------------------------------------------------------------
module \$_BUF_ (input A, output Y);
  assign Y = A;
endmodule

module \$_NOT_ (input A, output Y);
  assign Y = ~A;
endmodule

module \$_AND_ (input A, input B, output Y);
  assign Y = A & B;
endmodule

module \$_NAND_ (input A, input B, output Y);
  assign Y = ~(A & B);
endmodule

module \$_OR_ (input A, input B, output Y);
  assign Y = A | B;
endmodule

module \$_NOR_ (input A, input B, output Y);
  assign Y = ~(A | B);
endmodule

module \$_XOR_ (input A, input B, output Y);
  assign Y = A ^ B;
endmodule

module \$_XNOR_ (input A, input B, output Y);
  assign Y = ~(A ^ B);
endmodule

module \$_ANDNOT_ (input A, input B, output Y);
  assign Y = A & ~B;
endmodule

module \$_ORNOT_ (input A, input B, output Y);
  assign Y = A | ~B;
endmodule

module \$_MUX_ (input A, input B, input S, output Y);
  assign Y = S ? B : A;
endmodule

// ---------------------------------------------------------------------------
// Sequential Yosys DFF primitives with deterministic randomized power-up init
// ---------------------------------------------------------------------------
module \$_DFF_P_ (input D, input C, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) Q <= D;
endmodule

module \$_DFF_N_ (input D, input C, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(negedge C) Q <= D;
endmodule

module \$_DFFE_PP_ (input D, input C, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) if (E) Q <= D;
endmodule

module \$_DFFE_PN_ (input D, input C, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) if (!E) Q <= D;
endmodule

module \$_SDFF_PP0_ (input D, input C, input R, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (R == 1'b1) Q <= 1'b0;
    else           Q <= D;
  end
endmodule

module \$_SDFF_PP1_ (input D, input C, input R, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (R == 1'b1) Q <= 1'b1;
    else           Q <= D;
  end
endmodule

module \$_SDFF_PN0_ (input D, input C, input R, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (R == 1'b0) Q <= 1'b0;
    else           Q <= D;
  end
endmodule

module \$_SDFF_PN1_ (input D, input C, input R, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (R == 1'b0) Q <= 1'b1;
    else           Q <= D;
  end
endmodule

module \$_SDFFE_PP0P_ (input D, input C, input R, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (R == 1'b1)      Q <= 1'b0;
    else if (E == 1'b1) Q <= D;
  end
endmodule

module \$_SDFFE_PP0N_ (input D, input C, input R, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (R == 1'b1)      Q <= 1'b0;
    else if (E == 1'b0) Q <= D;
  end
endmodule

module \$_SDFFE_PP1P_ (input D, input C, input R, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (R == 1'b1)      Q <= 1'b1;
    else if (E == 1'b1) Q <= D;
  end
endmodule

module \$_SDFFE_PP1N_ (input D, input C, input R, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (R == 1'b1)      Q <= 1'b1;
    else if (E == 1'b0) Q <= D;
  end
endmodule

module \$_SDFFE_PN0P_ (input D, input C, input R, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (R == 1'b0)      Q <= 1'b0;
    else if (E == 1'b1) Q <= D;
  end
endmodule

module \$_SDFFE_PN1P_ (input D, input C, input R, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (R == 1'b0)      Q <= 1'b1;
    else if (E == 1'b1) Q <= D;
  end
endmodule

module \$_SDFFCE_PP0P_ (input D, input C, input R, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (E == 1'b1) begin
      if (R == 1'b1) Q <= 1'b0;
      else           Q <= D;
    end
  end
endmodule

module \$_SDFFCE_PP1P_ (input D, input C, input R, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (E == 1'b1) begin
      if (R == 1'b1) Q <= 1'b1;
      else           Q <= D;
    end
  end
endmodule

module \$_SDFFCE_PN0P_ (input D, input C, input R, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (E == 1'b1) begin
      if (R == 1'b0) Q <= 1'b0;
      else           Q <= D;
    end
  end
endmodule

module \$_SDFFCE_PN1P_ (input D, input C, input R, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (E == 1'b1) begin
      if (R == 1'b0) Q <= 1'b1;
      else           Q <= D;
    end
  end
endmodule

module \$_SDFFCE_PP0N_ (input D, input C, input R, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (E == 1'b0) begin
      if (R == 1'b1) Q <= 1'b0;
      else           Q <= D;
    end
  end
endmodule

module \$_SDFFCE_PN0N_ (input D, input C, input R, input E, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C) begin
    if (E == 1'b0) begin
      if (R == 1'b0) Q <= 1'b0;
      else           Q <= D;
    end
  end
endmodule

module \$_ADFF_PP0_ (input D, input C, input R, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C or posedge R) begin
    if (R == 1'b1) Q <= 1'b0;
    else           Q <= D;
  end
endmodule

module \$_ADFF_PP1_ (input D, input C, input R, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C or posedge R) begin
    if (R == 1'b1) Q <= 1'b1;
    else           Q <= D;
  end
endmodule

module \$_ADFF_PN0_ (input D, input C, input R, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C or negedge R) begin
    if (R == 1'b0) Q <= 1'b0;
    else           Q <= D;
  end
endmodule

module \$_ADFF_PN1_ (input D, input C, input R, output reg Q);
  initial Q = gl_powerup_prng.get_init_bit(1'b0);
  always @(posedge C or negedge R) begin
    if (R == 1'b0) Q <= 1'b1;
    else           Q <= D;
  end
endmodule
"""


def _cocotb_cfg() -> Tuple[str, str, str, str]:
    cc = lambda *a: subprocess.check_output(["python3", "-m", "cocotb_tools.config", *a], text=True).strip()
    return (
        cc("--lib-entry", "vpi", "icarus"),
        cc("--libpython"),
        cc("--pygpi-entry-point"),
        cc("--python-bin"),
    )


def parse_yosys_stat(output: str) -> Dict[str, object]:
    cells: Dict[str, int] = {}
    in_cells = False
    for line in output.splitlines():
        if "Number of cells:" in line:
            in_cells = True
            continue
        if in_cells:
            m = re.match(r"^\s+(\S+)\s+(\d+)\s*$", line)
            if m:
                cells[m.group(1)] = int(m.group(2))
            elif line.strip() == "":
                in_cells = False

    dff_cells = {k: v for k, v in cells.items() if "DFF" in k}
    sram_cells = {k: v for k, v in cells.items() if "RM_IHPSG13" in k}
    comb_cells = {k: v for k, v in cells.items() if k not in dff_cells and k not in sram_cells}
    return {
        "total_cells": sum(cells.values()),
        "total_flops": sum(dff_cells.values()),
        "total_comb_gates": sum(comb_cells.values()),
        "total_sram_macros": sum(sram_cells.values()),
        "flops_by_type": dict(sorted(dff_cells.items())),
        "comb_by_type": dict(sorted(comb_cells.items())),
        "sram_macros": dict(sorted(sram_cells.items())),
    }


def parse_cocotb_xml(xml_path: Path) -> Tuple[int, int, List[str]]:
    if not xml_path.exists():
        return 0, 1, ["missing_results_xml"]
    tree = ET.parse(xml_path)
    root = tree.getroot()
    total = 0
    failed: List[str] = []
    for tc in root.iter("testcase"):
        total += 1
        if tc.find("failure") is not None or tc.find("error") is not None:
            failed.append(tc.attrib.get("name", "unknown"))
    return total, len(failed), failed


def run_gl_case(
    vvp_path: Path,
    work_dir: Path,
    test_module: str,
    py_paths: List[Path],
    cc_info: Tuple[str, str, str, str],
    plusargs: List[str],
    label: str,
    test_filter: str = "",
    timeout_s: int = 180,
) -> Dict[str, object]:
    vpi_entry, libpython, pygpi_ep, pybin = cc_info
    xml_path = work_dir / f"results_{label}.xml"
    env = os.environ.copy()
    env["PYGPI_PYTHON_BIN"] = pybin
    env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
    env["COCOTB_TEST_MODULES"] = test_module
    env["COCOTB_TOPLEVEL"] = "tb_v02"
    env["COCOTB_RESULTS_FILE"] = str(xml_path)
    env["COCOTB_LOG_LEVEL"] = "INFO"
    env["GATES"] = "yes"
    env["WAVES"] = "0"
    if test_filter:
        env["COCOTB_TEST_FILTER"] = test_filter
    env["PYTHONPATH"] = ":".join(str(p) for p in py_paths) + ":" + env.get("PYTHONPATH", "")

    t0 = time.monotonic()
    cmd = ["vvp", "-m", vpi_entry, str(vvp_path), *plusargs]
    p = subprocess.run(cmd, cwd=work_dir, env=env, capture_output=True, text=True, timeout=timeout_s)
    elapsed = round(time.monotonic() - t0, 2)

    out = p.stdout + "\n" + p.stderr
    m_prng = re.search(
        r"\[GL_RANDINIT\]\s+seed=(-?\d+)\s+use_x=(\d+)\s+use_all1=(\d+)\s+"
        r"flops_inited=(\d+)\s+flops_one=(\d+)\s+flops_x=(\d+)",
        out,
    )
    prng_info = {
        "seed": int(m_prng.group(1)),
        "use_x": bool(int(m_prng.group(2))),
        "use_all1": bool(int(m_prng.group(3))),
        "flops_inited": int(m_prng.group(4)),
        "flops_one": int(m_prng.group(5)),
        "flops_x": int(m_prng.group(6)),
    } if m_prng else {}

    total, n_fail, failed = parse_cocotb_xml(xml_path)
    passed = (p.returncode == 0) and (total > 0) and (n_fail == 0)
    tail_err = ""
    if not passed:
        err_lines = [ln for ln in out.splitlines() if "AssertionError" in ln or "ERROR" in ln or "FAIL" in ln]
        tail_err = "\n".join(err_lines[-8:]) if err_lines else out[-500:]

    return {
        "label": label,
        "test_module": test_module,
        "test_filter": test_filter,
        "plusargs": plusargs,
        "passed": passed,
        "tests_total": total,
        "tests_passed": total - n_fail,
        "tests_failed": n_fail,
        "failed_tests": failed,
        "prng": prng_info,
        "elapsed_s": elapsed,
        "error_excerpt": tail_err,
    }


def main() -> int:
    verif_dir = Path(__file__).resolve().parent
    v02_dir = verif_dir.parent
    repo_root = v02_dir.parent

    ap = argparse.ArgumentParser(description="Post-Synthesis Gate-Level Randomized Flop-Init Verification")
    ap.add_argument("--v02-rtl", type=Path, default=v02_dir / "rtl")
    ap.add_argument("--v01-src", type=Path, default=repo_root / "src")
    ap.add_argument("--sram-dir", type=Path, default=repo_root / "test" / "sram_model")
    ap.add_argument("--seeds", type=str, default="1,42,1337,2026", help="Comma-separated POWERUP_SEED ints")
    ap.add_argument("--workers", type=int, default=min(3, os.cpu_count() or 2), help="Parallel vvp seed workers")
    ap.add_argument("--skip-x-init", action="store_true", help="Skip +POWERUP_X check")
    ap.add_argument("--with-paired-dpll", action="store_true", help="Also run test_v02_paired_dpll contract on seed=42")
    ap.add_argument("--json-out", type=Path, default=verif_dir / "synth_gl_randinit_results.json")
    args = ap.parse_args()

    seeds = [int(s.strip()) for s in args.seeds.split(",") if s.strip()]
    tmp_dir = Path(tempfile.mkdtemp(prefix="braavos_gl_randinit_"))
    try:
        netlist_v = tmp_dir / "braavos_v03_gl_flat.v"
        cells_v = tmp_dir / "cells_randinit.v"
        vvp_path = tmp_dir / "sim_gl.vvp"

        rtl_sources = [
            args.v01_src / "sram_bb.v",
            args.v01_src / "braavos_host_spi.v",
            args.v01_src / "braavos_fifo.v",
            args.v01_src / "braavos_crc.v",
            args.v01_src / "braavos_byte_engine.v",
            args.v02_rtl / "braavos_v02_barrel_core.v",
            args.v02_rtl / "braavos_v02_pin_fe.v",
            args.v02_rtl / "braavos_v02_la_fuzzer.v",
            args.v02_rtl / "braavos_v02_dpll.v",
            args.v02_rtl / "ext1_pin_glitch_filter.v",
            args.v02_rtl / "ext2_thread_xbar_dma.v",
            args.v02_rtl / "ext3_tcam_auto_fuzzer.v",
            args.v02_rtl / "braavos_pair.v",
            args.v02_rtl / "braavos_v02_top.v",
        ]

        print("[1/3] Synthesizing full-chip tt_um_lucasew0_braavos_v02 with Yosys + ABC...", flush=True)
        t_syn = time.monotonic()
        yosys_cmd = (
            f"read_verilog -I{args.v02_rtl} {' '.join(str(s) for s in rtl_sources)}; "
            "synth -top tt_um_lucasew0_braavos_v02 -flatten; "
            "abc -g AND,NAND,OR,NOR,XOR,XNOR,MUX; "
            "opt_clean; "
            "stat; "
            f"write_verilog -noattr -noexpr {netlist_v}"
        )
        yp = subprocess.run(["yosys", "-p", yosys_cmd], capture_output=True, text=True)
        syn_elapsed = round(time.monotonic() - t_syn, 2)
        if yp.returncode != 0:
            raise SystemExit(f"Yosys synthesis failed:\n{yp.stderr[-800:]}")

        synth_stats = parse_yosys_stat(yp.stdout + "\n" + yp.stderr)
        print(
            f"      Synthesized in {syn_elapsed}s: {synth_stats['total_cells']:,} cells "
            f"({synth_stats['total_flops']:,} flip-flops, "
            f"{synth_stats['total_comb_gates']:,} comb gates, "
            f"{synth_stats['total_sram_macros']} SRAM macros)",
            flush=True,
        )

        # Write randomized flop-init behavioral gate library
        cells_v.write_text(CELLS_RANDINIT_V, encoding="utf-8")

        # Compile flat gate-level netlist with Icarus Verilog
        print("[2/3] Compiling flat gate-level netlist with cells_randinit.v (iverilog)...", flush=True)
        t_cmp = time.monotonic()
        sim_sources = [
            args.sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            args.sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            cells_v,
            netlist_v,
            v02_dir / "test" / "tb_v02.v",
        ]
        cp = subprocess.run(
            [
                "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM", "-DGL_TEST",
                "-s", "tb_v02", "-s", "gl_powerup_prng",
                "-o", str(vvp_path),
                *[str(s) for s in sim_sources],
            ],
            capture_output=True, text=True,
        )
        cmp_elapsed = round(time.monotonic() - t_cmp, 2)
        if cp.returncode != 0:
            raise SystemExit(f"iverilog compile failed:\n{cp.stderr[-1200:]}")
        print(f"      Compiled {vvp_path.name} cleanly in {cmp_elapsed}s (0 errors).", flush=True)

        cc_info = _cocotb_cfg()
        py_paths = [verif_dir, v02_dir / "test", v02_dir / "sw", v02_dir / "spec", v02_dir / "examples"]

        print(
            f"[3/3] Running gate-level cocotb verification across POWERUP_SEED matrix ({args.workers} workers)...",
            flush=True,
        )
        specs: List[Tuple[str, str, List[str], str]] = []
        for s in seeds:
            specs.append((f"seed_{s}", "test_v02_gl_randinit", [f"+POWERUP_SEED={s}"], ""))
        specs.append(("all1", "test_v02_gl_randinit", ["+POWERUP_ALL1"], ""))
        if not args.skip_x_init:
            specs.append(("x_init", "test_v02_gl_randinit", ["+POWERUP_X"], ""))
        if args.with_paired_dpll:
            specs.append(("paired_dpll_seed42", "test_v02_paired_dpll", ["+POWERUP_SEED=42"], "test_01_pair_monitor_contract"))

        run_map: Dict[str, Dict[str, object]] = {}
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as ex:
            fut_map = {
                ex.submit(
                    run_gl_case,
                    vvp_path, tmp_dir, mod, py_paths, cc_info, pa, lbl, tflt, 300,
                ): lbl
                for lbl, mod, pa, tflt in specs
            }
            for fut in concurrent.futures.as_completed(fut_map):
                r = fut.result()
                run_map[r["label"]] = r
                pr = r["prng"]
                detail = (
                    f"{pr.get('flops_x', 0)} X"
                    if pr.get("use_x")
                    else f"{pr.get('flops_one', 0)} ones"
                )
                print(
                    f"      [GL] {r['label']:<18s} {'PASS' if r['passed'] else 'FAIL':<4s} "
                    f"({r['tests_passed']}/{r['tests_total']} tests, "
                    f"flops={pr.get('flops_inited', 0)} [{detail}], {r['elapsed_s']}s)",
                    flush=True,
                )
                if not r["passed"]:
                    print(f"           {r['error_excerpt']}", flush=True)

        runs = [run_map[lbl] for lbl, _, _, _ in specs]

        n_runs = len(runs)
        n_pass = sum(1 for r in runs if r["passed"])
        all_flops_verified = (n_runs > 0) and all(
            bool(r["prng"]) and r["prng"].get("flops_inited", 0) == synth_stats["total_flops"]
            for r in runs
        )
        payload = {
            "target": "tt_um_lucasew0_braavos_v02 (BRAAVOS v0.3 flat post-synthesis gate-level netlist)",
            "yosys_version": subprocess.check_output(["yosys", "--version"], text=True).strip(),
            "synth_elapsed_s": syn_elapsed,
            "compile_elapsed_s": cmp_elapsed,
            "synth_stats": synth_stats,
            "runs": runs,
            "summary": {
                "runs_passed": n_pass,
                "runs_total": n_runs,
                "total_flops_tested": synth_stats["total_flops"],
                "all_flops_initialized": all_flops_verified,
                "all_passed": (n_pass == n_runs and n_runs > 0 and all_flops_verified),
            },
        }
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        print(
            f"\nGate-Level Rand-Init Summary: {n_pass}/{n_runs} runs PASS "
            f"({synth_stats['total_flops']:,} flops randomized across seeds {seeds} + ALL1 + X-init)"
        )
        return 0 if payload["summary"]["all_passed"] else 1
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
