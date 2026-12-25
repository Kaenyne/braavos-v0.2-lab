#!/usr/bin/env python3
"""Automated Parallel RTL Mutation-Testing Runner for BRAAVOS (v0.1 & v0.2).

Generates targeted, realistic Verilog mutants across:
  - src/braavos_bit_engine.v  (16 mutants)
  - src/braavos_crc.v         (6 mutants)
  - src/braavos_fifo.v        (6 mutants)
  - src/braavos_byte_engine.v (8 mutants)

Compiles and runs each mutant in an isolated temporary directory in parallel
(ProcessPoolExecutor) against the cocotb baseline suite (`test/test.py`),
classifying every mutant as KILLED, SURVIVED, or ERROR, computing exact
per-module and overall Mutation Scores, and emitting:
  - mutation_results.json
  - MUTATION_REPORT.md
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple


@dataclass(frozen=True)
class MutantSpec:
    id: str
    module: str
    category: str
    description: str
    find: str
    replace: str
    occurrence: int = 1  # 1-indexed occurrence to replace


MUTANTS: List[MutantSpec] = [
    # ---------------- braavos_bit_engine.v (16 mutants) ----------------
    MutantSpec(
        id="BE_OD_OE_POL",
        module="braavos_bit_engine.v",
        category="open_drain_safety",
        description="Invert open-drain OE polarity (~lane_val -> lane_val)",
        find="assign lane_oe[gi]  = l_od[gi] ? ~lane_val[gi] : l_oe[gi];",
        replace="assign lane_oe[gi]  = l_od[gi] ? lane_val[gi] : l_oe[gi];",
    ),
    MutantSpec(
        id="BE_OD_DRIVE_HIGH",
        module="braavos_bit_engine.v",
        category="open_drain_safety",
        description="Drive lane_out=1 in open-drain mode (electrical bus-short hazard!)",
        find="assign lane_out[gi] = l_od[gi] ? 1'b0 : (lane_val[gi] ^ l_invo[gi]);",
        replace="assign lane_out[gi] = l_od[gi] ? 1'b1 : (lane_val[gi] ^ l_invo[gi]);",
    ),
    MutantSpec(
        id="BE_JMP_X_ZERO",
        module="braavos_bit_engine.v",
        category="alu_branch_flip",
        description="Flip JMP x-- condition (x_reg != 0 -> x_reg == 0)",
        find="4'd1:    cond_raw = (x_reg != 8'd0);",
        replace="4'd1:    cond_raw = (x_reg == 8'd0);",
    ),
    MutantSpec(
        id="BE_JMP_INV_XOR",
        module="braavos_bit_engine.v",
        category="alu_branch_flip",
        description="Drop jump condition inversion XOR (ignores !cond)",
        find="wire jmp_taken = cond_raw ^ instr[12];",
        replace="wire jmp_taken = cond_raw;",
    ),
    MutantSpec(
        id="BE_WRAP_DISABLE",
        module="braavos_bit_engine.v",
        category="alu_branch_flip",
        description="Disable .wrap program counter wraparound",
        find="wire [5:0] next_pc_seq = (pc == cfg_wrap_top) ? cfg_wrap_bot : (pc + 6'd1);",
        replace="wire [5:0] next_pc_seq = (pc + 6'd1);",
    ),
    MutantSpec(
        id="BE_DIV_TICK_OFF1",
        module="braavos_bit_engine.v",
        category="alu_branch_flip",
        description="Off-by-one divider tick comparison (div_cnt <= 1 -> div_cnt == 0)",
        find="wire        tick  = run && (div_cnt <= 16'd1);",
        replace="wire        tick  = run && (div_cnt == 16'd0);",
    ),
    MutantSpec(
        id="BE_TX_STUFF_OFF",
        module="braavos_bit_engine.v",
        category="bit_stuffing_coder",
        description="Disable TX bit-stuffing detector (is_stuff forced 0)",
        find="is_stuff = tx_stuff && (tx_run == stuff_n);",
        replace="is_stuff = 1'b0;",
    ),
    MutantSpec(
        id="BE_NRZI_TX_POL",
        module="braavos_bit_engine.v",
        category="bit_stuffing_coder",
        description="Invert TX NRZI polarity (toggle on 1 instead of 0)",
        find="else if (tx_code == CODE_NRZI) lane_n[a_lane] = line_bit ? lane_val[a_lane] : ~lane_val[a_lane];",
        replace="else if (tx_code == CODE_NRZI) lane_n[a_lane] = line_bit ? ~lane_val[a_lane] : lane_val[a_lane];",
    ),
    MutantSpec(
        id="BE_MAN_RX_ERR",
        module="braavos_bit_engine.v",
        category="bit_stuffing_coder",
        description="Invert Manchester RX mid-bit violation check (== -> !=)",
        find="if (man_s0 == lin[a_lane]) err_n = 1'b1;",
        replace="if (man_s0 != lin[a_lane]) err_n = 1'b1;",
    ),
    MutantSpec(
        id="BE_DPLL_DISABLE",
        module="braavos_bit_engine.v",
        category="bit_stuffing_coder",
        description="Disable DPLL edge divider reload (keep only explicit WAIT resync)",
        find="else if (resync || (dpll_en && (lin[dpll_lane] != lane_d[dpll_lane]))) begin",
        replace="else if (resync) begin",
    ),
    MutantSpec(
        id="BE_REFLEX_MASK_OR",
        module="braavos_bit_engine.v",
        category="reflex_match",
        description="Corrupt reflex bit-0 mask operation (& -> |)",
        find="if ((in_al0[7:0] & rf_mask[m]) == rf_match[m]) begin",
        replace="if ((in_al0[7:0] | rf_mask[m]) == rf_match[m]) begin",
    ),
    MutantSpec(
        id="BE_REFLEX_IGN_CNT",
        module="braavos_bit_engine.v",
        category="reflex_match",
        description="Ignore bit-count match qualifier in reflex table",
        find="if (rf_ctl[m][7] && rf_ctl[m][4:0] == in_cnt) begin",
        replace="if (rf_ctl[m][7]) begin",
    ),
    MutantSpec(
        id="BE_COLL_DISABLE",
        module="braavos_bit_engine.v",
        category="open_drain_safety",
        description="Disable open-drain bus arbitration collision detection",
        find="if ((l_od[a_lane] | l_oe[a_lane]) && lane_val[a_lane] && !lin[a_lane])",
        replace="if (1'b0)",
    ),
    MutantSpec(
        id="BE_TX_LSB_SWAP",
        module="braavos_bit_engine.v",
        category="alu_branch_flip",
        description="Swap TX shift bit selection (eff_tsr[0] <-> eff_tsr[15])",
        find="data_bit = tx_lsb ? eff_tsr[0] : eff_tsr[15];",
        replace="data_bit = tx_lsb ? eff_tsr[15] : eff_tsr[0];",
    ),
    MutantSpec(
        id="BE_SS_TOGGLE_NOP",
        module="braavos_bit_engine.v",
        category="alu_branch_flip",
        description="Break side-set toggle (~lane_val -> lane_val)",
        find="default: lane_n[cfg_ss[1:0]] = ~lane_val[cfg_ss[1:0]];",
        replace="default: lane_n[cfg_ss[1:0]] = lane_val[cfg_ss[1:0]];",
    ),
    MutantSpec(
        id="BE_RST_LANEVAL_0",
        module="braavos_bit_engine.v",
        category="reset_logic",
        description="Reset lane_val to 4'h0 instead of 4'hF (idle low vs idle high)",
        find="lane_val <= 4'hF;",
        replace="lane_val <= 4'h0;",
    ),

    # ---------------- braavos_crc.v (6 mutants) ----------------
    MutantSpec(
        id="CRC_REFL_FB_AND",
        module="braavos_crc.v",
        category="crc_feedback_tap",
        description="Corrupt reflected CRC feedback gate (XOR -> AND)",
        find="fb   = c[0] ^ bitv;",
        replace="fb   = c[0] & bitv;",
    ),
    MutantSpec(
        id="CRC_NORM_FB_AND",
        module="braavos_crc.v",
        category="crc_feedback_tap",
        description="Corrupt normal (MSB-first) CRC feedback gate (XOR -> AND)",
        find="fb   = c[top] ^ bitv;",
        replace="fb   = c[top] & bitv;",
    ),
    MutantSpec(
        id="CRC_MASK_OFF1",
        module="braavos_crc.v",
        category="crc_feedback_tap",
        description="Off-by-one CRC width mask (wm1 + 1 -> wm1)",
        find="wire [31:0] mask = (wm1 == 5'd31) ? 32'hFFFF_FFFF : ((32'd1 << (wm1 + 5'd1)) - 32'd1);",
        replace="wire [31:0] mask = (wm1 == 5'd31) ? 32'hFFFF_FFFF : ((32'd1 << wm1) - 32'd1);",
    ),
    MutantSpec(
        id="CRC_TAP_DISABLE",
        module="braavos_crc.v",
        category="crc_feedback_tap",
        description="Disable bit-engine hardware CRC tap strobe",
        find="tap_v   <= tap_en & (dir_rx ? rx_v[eng]    : tx_v[eng]);",
        replace="tap_v   <= 1'b0;",
    ),
    MutantSpec(
        id="CRC_TAP_INIT_OFF",
        module="braavos_crc.v",
        category="crc_feedback_tap",
        description="Disable hardware crcinit strobe reload",
        find="if (tap_ini)                crc <= init & mask;",
        replace="if (1'b0)                   crc <= init & mask;",
    ),
    MutantSpec(
        id="CRC_FEED_LSB_SWAP",
        module="braavos_crc.v",
        category="crc_feedback_tap",
        description="Swap host byte-FEED LSB/MSB bit order",
        find="wire       feed_bit = cfg[10] ? feed_sr[0] : feed_sr[7];",
        replace="wire       feed_bit = cfg[10] ? feed_sr[7] : feed_sr[0];",
    ),

    # ---------------- braavos_fifo.v (6 mutants) ----------------
    MutantSpec(
        id="FIFO_NO_OVF_GUARD",
        module="braavos_fifo.v",
        category="fifo_guards",
        description="Remove FIFO full overflow guard on push (cnt != 4 removed)",
        find="wire do_push = push && (cnt != 3'd4);",
        replace="wire do_push = push;",
    ),
    MutantSpec(
        id="FIFO_NO_UDF_GUARD",
        module="braavos_fifo.v",
        category="fifo_guards",
        description="Remove FIFO empty underflow guard on pop (cnt != 0 removed)",
        find="wire do_pop  = pop  && (cnt != 3'd0);",
        replace="wire do_pop  = pop;",
    ),
    MutantSpec(
        id="FIFO_EMPTY_OFF1",
        module="braavos_fifo.v",
        category="fifo_guards",
        description="Corrupt FIFO empty condition (cnt == 0 -> cnt == 1)",
        find="assign empty = (cnt == 3'd0);",
        replace="assign empty = (cnt == 3'd1);",
    ),
    MutantSpec(
        id="FIFO_FULL_DEPTH3",
        module="braavos_fifo.v",
        category="fifo_guards",
        description="Assert FIFO full prematurely at depth 3 instead of 4",
        find="assign full  = (cnt == 3'd4);",
        replace="assign full  = (cnt == 3'd3);",
    ),
    MutantSpec(
        id="FIFO_WP_STRIDE2",
        module="braavos_fifo.v",
        category="fifo_guards",
        description="Corrupt FIFO write pointer increment (+1 -> +2)",
        find="if (do_push) wp <= wp + 2'd1;",
        replace="if (do_push) wp <= wp + 2'd2;",
    ),
    MutantSpec(
        id="FIFO_RST_CNT1",
        module="braavos_fifo.v",
        category="reset_logic",
        description="Reset FIFO count to 1 instead of 0",
        find="cnt <= 3'd0;",
        replace="cnt <= 3'd1;",
    ),

    # ---------------- braavos_byte_engine.v (8 mutants) ----------------
    MutantSpec(
        id="BYTE_ADDI_TO_SUB",
        module="braavos_byte_engine.v",
        category="byte_engine_alu_branch",
        description="Flip ADDI addition to subtraction",
        find="4'd1:  begin alu = {1'b0, vs} + {1'b0, s6}; wr_en = 1'b1; wr_val = alu[15:0]; set_flags = 1'b1; set_c = 1'b1; end",
        replace="4'd1:  begin alu = {1'b0, vs} - {1'b0, s6}; wr_en = 1'b1; wr_val = alu[15:0]; set_flags = 1'b1; set_c = 1'b1; end",
    ),
    MutantSpec(
        id="BYTE_SUB_TO_ADD",
        module="braavos_byte_engine.v",
        category="byte_engine_alu_branch",
        description="Flip register SUB to ADD",
        find="3'd1: begin alu = {1'b0, vd} - {1'b0, vs}; set_c = 1'b1; end",
        replace="3'd1: begin alu = {1'b0, vd} + {1'b0, vs}; set_c = 1'b1; end",
    ),
    MutantSpec(
        id="BYTE_BR_EQ_INV",
        module="braavos_byte_engine.v",
        category="byte_engine_alu_branch",
        description="Invert BEQ branch condition (fz -> ~fz)",
        find="4'd1: br_taken = fz;",
        replace="4'd1: br_taken = ~fz;",
    ),
    MutantSpec(
        id="BYTE_BR_CARRY_INV",
        module="braavos_byte_engine.v",
        category="byte_engine_alu_branch",
        description="Invert BC (carry) branch condition (fc -> ~fc)",
        find="4'd3: br_taken = fc;",
        replace="4'd3: br_taken = ~fc;",
    ),
    MutantSpec(
        id="BYTE_FLAG_Z_INV",
        module="braavos_byte_engine.v",
        category="byte_engine_alu_branch",
        description="Invert zero flag computation (== 0 -> != 0)",
        find="fz <= (alu[15:0] == 16'd0);",
        replace="fz <= (alu[15:0] != 16'd0);",
    ),
    MutantSpec(
        id="BYTE_R0_NOT_ZERO",
        module="braavos_byte_engine.v",
        category="byte_engine_alu_branch",
        description="Break r0 hardwired-zero read mux on vs",
        find="wire [15:0] vs = (rs == 3'd0) ? 16'd0 : r[rs];",
        replace="wire [15:0] vs = (rs == 3'd0) ? 16'hFFFF : r[rs];",
    ),
    MutantSpec(
        id="BYTE_WAITEV_OR",
        module="braavos_byte_engine.v",
        category="byte_engine_alu_branch",
        description="Corrupt WAITEV event mask check (& -> |)",
        find="if ((events & i8) != 8'd0) state <= S_FETCH;",
        replace="if ((events | i8) != 8'd0) state <= S_FETCH;",
    ),
    MutantSpec(
        id="BYTE_HALT_DISABLE",
        module="braavos_byte_engine.v",
        category="byte_engine_alu_branch",
        description="Disable byte-engine HALT instruction",
        find="4'd15: if (ir[0]) begin halted <= 1'b1; hlt <= 1'b1; end",
        replace="4'd15: if (ir[0]) begin halted <= 1'b0; hlt <= 1'b0; end",
    ),
]


def _get_cocotb_env_info() -> Dict[str, str]:
    def ccfg(*args: str) -> str:
        return subprocess.check_output(
            ["python3", "-m", "cocotb_tools.config", *args], text=True
        ).strip()

    return {
        "vpi_entry": ccfg("--lib-entry", "vpi", "icarus"),
        "libpython": ccfg("--libpython"),
        "pygpi_ep": ccfg("--pygpi-entry-point"),
        "pybin": ccfg("--python-bin"),
    }


def _apply_mutation(src_text: str, spec: MutantSpec) -> Optional[str]:
    count = src_text.count(spec.find)
    if count < spec.occurrence:
        return None
    parts = src_text.split(spec.find)
    idx = spec.occurrence
    mutated = spec.find.join(parts[:idx]) + spec.replace + spec.find.join(parts[idx:])
    return mutated


def _parse_results_xml(xml_path: Path) -> Tuple[int, int, List[str]]:
    if not xml_path.exists():
        return 0, 0, []
    try:
        root = ET.parse(xml_path).getroot()
    except ET.ParseError:
        return 0, 0, []
    total = 0
    failed = 0
    failed_names: List[str] = []
    for tc in root.iter("testcase"):
        total += 1
        fail = tc.find("failure")
        err = tc.find("error")
        if fail is not None or err is not None:
            failed += 1
            failed_names.append(tc.attrib.get("name", "unknown"))
    return total, failed, failed_names


def _run_one(args: Tuple[Optional[MutantSpec], str, str, str, Dict[str, str], int]) -> Dict[str, object]:
    spec, src_dir_s, test_dir_s, sw_dir_s, cocotb_info, timeout_s = args
    src_dir = Path(src_dir_s)
    test_dir = Path(test_dir_s)
    sw_dir = Path(sw_dir_s)
    mid = "BASELINE" if spec is None else spec.id
    t0 = time.monotonic()

    with tempfile.TemporaryDirectory(prefix=f"braavos_mut_{mid}_") as td:
        work = Path(td)
        mut_src = work / "src"
        shutil.copytree(src_dir, mut_src)

        if spec is not None:
            target = mut_src / spec.module
            if not target.exists():
                return {
                    "id": spec.id, "module": spec.module, "category": spec.category,
                    "description": spec.description, "status": "ERROR",
                    "detail": f"missing module {spec.module}", "elapsed_s": round(time.monotonic() - t0, 2),
                }
            orig = target.read_text(encoding="utf-8")
            mutated = _apply_mutation(orig, spec)
            if mutated is None:
                return {
                    "id": spec.id, "module": spec.module, "category": spec.category,
                    "description": spec.description, "status": "ERROR",
                    "detail": f"pattern not found in {spec.module}", "elapsed_s": round(time.monotonic() - t0, 2),
                }
            target.write_text(mutated, encoding="utf-8")

        project_sources = [
            "project.v", "braavos_host_spi.v", "braavos_bit_engine.v",
            "braavos_fifo.v", "braavos_crc.v", "braavos_byte_engine.v",
            "braavos_store.v", "sram_bb.v",
        ]
        sram_sources = [
            test_dir / "sram_model/RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            test_dir / "sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        ]
        all_sources = (
            [str(s) for s in sram_sources]
            + [str(mut_src / s) for s in project_sources]
            + [str(test_dir / "tb.v")]
        )
        vvp_path = work / "sim.vvp"
        comp = subprocess.run(
            ["iverilog", "-g2012", "-o", str(vvp_path), "-DFUNCTIONAL", "-DSIM", f"-I{mut_src}"] + all_sources,
            capture_output=True, text=True,
        )
        if comp.returncode != 0:
            return {
                "id": mid,
                "module": "baseline" if spec is None else spec.module,
                "category": "baseline" if spec is None else spec.category,
                "description": "unmutated baseline" if spec is None else spec.description,
                "status": "ERROR",
                "detail": f"iverilog compile failed: {comp.stderr.strip()[:300]}",
                "elapsed_s": round(time.monotonic() - t0, 2),
            }

        results_xml = work / "results.xml"
        env = os.environ.copy()
        env["PYTHONPATH"] = f"{test_dir}:{sw_dir}:{env.get('PYTHONPATH', '')}"
        env["PYGPI_PYTHON_BIN"] = cocotb_info["pybin"]
        env["GPI_USERS"] = f"{cocotb_info['libpython']};{cocotb_info['pygpi_ep']}"
        env["COCOTB_TEST_MODULES"] = "test"
        env["COCOTB_TOPLEVEL"] = "tb"
        env["COCOTB_RESULTS_FILE"] = str(results_xml)

        try:
            sim = subprocess.run(
                ["vvp", "-m", cocotb_info["vpi_entry"], str(vvp_path), "-fst"],
                cwd=work, env=env, capture_output=True, text=True, timeout=timeout_s,
            )
            total, failed, failed_names = _parse_results_xml(results_xml)
            elapsed = round(time.monotonic() - t0, 2)
            if total == 0:
                status = "ERROR"
                detail = f"no testcases recorded (rc={sim.returncode})"
            elif failed > 0:
                status = "KILLED" if spec is not None else "FAILED"
                detail = f"failed {failed}/{total}: {', '.join(failed_names)}"
            else:
                status = "SURVIVED" if spec is not None else "PASS"
                detail = f"all {total}/{total} baseline tests passed"
            return {
                "id": mid,
                "module": "baseline" if spec is None else spec.module,
                "category": "baseline" if spec is None else spec.category,
                "description": "unmutated baseline" if spec is None else spec.description,
                "status": status,
                "kill_mode": "ASSERT_FAIL" if status == "KILLED" else ("NONE" if status == "SURVIVED" else "ERROR"),
                "tests_total": total,
                "tests_failed": failed,
                "failed_tests": failed_names,
                "detail": detail,
                "elapsed_s": elapsed,
            }
        except subprocess.TimeoutExpired:
            elapsed = round(time.monotonic() - t0, 2)
            return {
                "id": mid,
                "module": "baseline" if spec is None else spec.module,
                "category": "baseline" if spec is None else spec.category,
                "description": "unmutated baseline" if spec is None else spec.description,
                "status": "KILLED" if spec is not None else "TIMEOUT",
                "kill_mode": "TIMEOUT" if spec is not None else "TIMEOUT",
                "tests_total": 0,
                "tests_failed": 0,
                "failed_tests": ["<simulation_timeout>"],
                "detail": f"timed out after {timeout_s}s (infinite hang / deadlock)",
                "elapsed_s": elapsed,
            }


def _write_markdown_report(out_md: Path, summary: Dict[str, object]) -> None:
    lines: List[str] = []
    lines.append("# BRAAVOS RTL Mutation-Testing Report\n")
    lines.append(f"- **Target RTL:** `{summary['src_dir']}`")
    lines.append(f"- **Test Suite:** `{summary['test_dir']}/test.py` (baseline: {summary['baseline']['detail']})")
    lines.append(f"- **Total Mutants:** **{summary['total_mutants']}**")
    lines.append(f"- **Killed:** **{summary['killed']}** ({summary['killed_by_assert']} assertion fail, {summary['killed_by_timeout']} timeout)")
    lines.append(f"- **Survived:** **{summary['survived']}**")
    lines.append(f"- **Errors:** **{summary['errors']}**")
    lines.append(f"- **Overall Mutation Score:** **`{summary['mutation_score_pct']:.2f}%`** (`{summary['killed']} / {summary['valid_mutants']}`)\n")
    lines.append(f"- **Wall-Clock Runtime:** {summary['wall_time_s']:.2f}s ({summary['workers']} parallel workers)\n")

    lines.append("## Per-Module Mutation Score\n")
    lines.append("| Module | Total | Killed | Survived | Error | Mutation Score |")
    lines.append("|---|---:|---:|---:|---:|---:|")
    for mod, st in summary["by_module"].items():
        lines.append(
            f"| `{mod}` | {st['total']} | {st['killed']} | {st['survived']} | {st['errors']} | **{st['score_pct']:.1f}%** |"
        )

    lines.append("\n## Per-Category Mutation Score\n")
    lines.append("| Category | Total | Killed | Survived | Mutation Score |")
    lines.append("|---|---:|---:|---:|---:|")
    for cat, st in summary["by_category"].items():
        lines.append(
            f"| `{cat}` | {st['total']} | {st['killed']} | {st['survived']} | **{st['score_pct']:.1f}%** |"
        )

    lines.append("\n## Verification Blind Spots (All SURVIVED Mutants)\n")
    survived = [r for r in summary["results"] if r["status"] == "SURVIVED"]
    if not survived:
        lines.append("None! Every valid mutant was killed.\n")
    else:
        lines.append("| Mutant ID | Module | Category | Injected Fault (Uncaught by `test/test.py`) |")
        lines.append("|---|---|---|---|")
        for r in survived:
            lines.append(f"| `{r['id']}` | `{r['module']}` | `{r['category']}` | {r['description']} |")

    lines.append("\n## Full Mutant Matrix\n")
    lines.append("| Mutant ID | Module | Category | Status | Mode | Time (s) | Detail |")
    lines.append("|---|---|---|---|---|---:|---|")
    for r in summary["results"]:
        lines.append(
            f"| `{r['id']}` | `{r['module']}` | `{r['category']}` | **{r['status']}** | "
            f"{r.get('kill_mode', '')} | {r['elapsed_s']:.1f} | {r['detail']} |"
        )
    out_md.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    repo_root = Path(__file__).resolve().parents[2]
    out_dir = Path(__file__).resolve().parent

    ap = argparse.ArgumentParser(description="Parallel RTL Mutation-Testing Runner for BRAAVOS")
    ap.add_argument("--src-dir", type=Path, default=repo_root / "src")
    ap.add_argument("--test-dir", type=Path, default=repo_root / "test")
    ap.add_argument("--sw-dir", type=Path, default=repo_root / "sw")
    ap.add_argument("--workers", type=int, default=os.cpu_count() or 4)
    ap.add_argument("--timeout", type=int, default=45, help="Per-mutant sim timeout in seconds")
    ap.add_argument("--json-out", type=Path, default=out_dir / "mutation_results.json")
    ap.add_argument("--md-out", type=Path, default=out_dir / "MUTATION_REPORT.md")
    args = ap.parse_args()

    t_start = time.monotonic()
    cocotb_info = _get_cocotb_env_info()

    print(f"[mutate_rtl] Running unmutated baseline against {args.test_dir}/test.py ...", flush=True)
    baseline = _run_one((None, str(args.src_dir), str(args.test_dir), str(args.sw_dir), cocotb_info, args.timeout))
    print(f"[mutate_rtl] Baseline: {baseline['status']} ({baseline['detail']}) in {baseline['elapsed_s']}s", flush=True)
    if baseline["status"] != "PASS":
        print("[mutate_rtl] ERROR: Unmutated baseline did not pass; aborting.", file=sys.stderr)
        return 1

    print(f"[mutate_rtl] Launching {len(MUTANTS)} mutants across {args.workers} parallel workers...", flush=True)
    jobs = [
        (m, str(args.src_dir), str(args.test_dir), str(args.sw_dir), cocotb_info, args.timeout)
        for m in MUTANTS
    ]

    results_by_id: Dict[str, Dict[str, object]] = {}
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.workers) as pool:
        future_map = {pool.submit(_run_one, job): job[0].id for job in jobs}
        done_cnt = 0
        for fut in concurrent.futures.as_completed(future_map):
            res = fut.result()
            results_by_id[res["id"]] = res
            done_cnt += 1
            print(
                f"  [{done_cnt:02d}/{len(MUTANTS)}] {res['id']:<20s} {res['status']:<8s} "
                f"({res['elapsed_s']:4.1f}s)  {res['detail']}",
                flush=True,
            )

    # Preserve deterministic declaration order
    ordered = [results_by_id[m.id] for m in MUTANTS]

    killed = sum(1 for r in ordered if r["status"] == "KILLED")
    killed_assert = sum(1 for r in ordered if r["status"] == "KILLED" and r.get("kill_mode") == "ASSERT_FAIL")
    killed_timeout = sum(1 for r in ordered if r["status"] == "KILLED" and r.get("kill_mode") == "TIMEOUT")
    survived = sum(1 for r in ordered if r["status"] == "SURVIVED")
    errors = sum(1 for r in ordered if r["status"] == "ERROR")
    valid = killed + survived
    score = (100.0 * killed / valid) if valid else 0.0

    by_module: Dict[str, Dict[str, object]] = {}
    by_category: Dict[str, Dict[str, object]] = {}
    for r in ordered:
        for bucket, key in ((by_module, r["module"]), (by_category, r["category"])):
            st = bucket.setdefault(key, {"total": 0, "killed": 0, "survived": 0, "errors": 0, "score_pct": 0.0})
            st["total"] += 1
            if r["status"] == "KILLED":
                st["killed"] += 1
            elif r["status"] == "SURVIVED":
                st["survived"] += 1
            else:
                st["errors"] += 1
    for bucket in (by_module, by_category):
        for st in bucket.values():
            v = st["killed"] + st["survived"]
            st["score_pct"] = round(100.0 * st["killed"] / v, 2) if v else 0.0

    wall = round(time.monotonic() - t_start, 2)
    summary = {
        "src_dir": str(args.src_dir),
        "test_dir": str(args.test_dir),
        "workers": args.workers,
        "wall_time_s": wall,
        "baseline": baseline,
        "total_mutants": len(ordered),
        "valid_mutants": valid,
        "killed": killed,
        "killed_by_assert": killed_assert,
        "killed_by_timeout": killed_timeout,
        "survived": survived,
        "errors": errors,
        "mutation_score_pct": round(score, 2),
        "by_module": by_module,
        "by_category": by_category,
        "survived_ids": [r["id"] for r in ordered if r["status"] == "SURVIVED"],
        "results": ordered,
    }

    args.json_out.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    _write_markdown_report(args.md_out, summary)
    print(
        f"\n[mutate_rtl] DONE in {wall}s: Mutation Score = {score:.2f}% "
        f"({killed}/{valid} killed, {survived} survived, {errors} errors)",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
