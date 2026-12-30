#!/usr/bin/env python3
"""BRAAVOS v0.2 Wave 9 Track A — Compiler Mutation Testing Engine (30 Non-Equivalent Mutants).

Injects 30 surgical, realistic bugs across all 5 compiler passes AND Compiler v2 features
into isolated `/tmp/braavos_cmut_*` copies of `v02/compiler/` (NEVER modifying tracked
`v02/compiler/` files in-place) and evaluates our combined verification stack:

  Stage 1 — Fast Static/Unit + Adversarial & v2 Negative/Oracle Suite:
            * `v02/compiler/test_compiler_unit.py`
            * `v02/verif/fuzz_compiler_adversarial.py` (44 negative cases + frontend LUT check)
            * `v02/verif/fuzz_compiler_v2.py` (40 v2 negative cases + static CSR/fusion/wheel/DCE checks)
  Stage 2 — Live RTL Differential Compiler Fuzzers (`iverilog` + `cocotb`):
            * Executes compiled binaries from the mutated compiler live on
              `tt_um_lucasew0_braavos_v02` vs `ref_interp` (adversarial families A/B/C/D
              and Compiler v2 families V2-A/B/C/D/E).

Mutant distribution (30 mutants across all 5 passes + Compiler v2 features):
  - Frontend / LUT Synth (3): truth-table flip, polarity inversion, missing precedence
  - IR / Lowering        (4): drop PIN_OUT<->PIN_OE edge, drop TX_PULL/JF_TX_EMPTY edge,
                              break arb_check Lane-0 binding, FLOW_RPT count off-by-one
  - Scheduler / Packer   (5): illegal peephole merge into FLOW_RPT body, untimed dly-=1
                              absorption, drop shift<->crc DAG edge, back-to-back FLOW_RPT
                              slot collision, ignore div==0 branch padding separation
  - Timing Verifier      (4): replace d_max with avg L/w_i, drop d<=2 branch-stall penalty,
                              off-by-one at_rate/oversample check, CFG min-path vs max-path
  - Backend              (4): VLIW imm_hi bitfield shift corruption, IMEM label offset +1,
                              hardcoded wheel CSR packing, drop dly bitfield
  - Compiler v2 Features(10): user counter live_regs clobber, dec_jz polarity inversion,
                              wait_dpll auto-fusion break, DPLL CTRL-before-STEP CSR order,
                              wait_event bit-9 drop, DMA direction bit inversion,
                              branch-and-bound d_max cap bypass, Pareto max_d_max wheel drop,
                              Stage-3 DCE dead-code leak, Stage-4 cross-bundle TX slot clobber

Writes structured results to `v02/verif/mutation_compiler_results.json`.
"""

from __future__ import annotations

import argparse
import concurrent.futures
from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Tuple

_VERIF_DIR = Path(__file__).resolve().parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_COMPILER_DIR = _V02_DIR / "compiler"
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"


@dataclass(frozen=True)
class CompilerMutant:
    """One surgical, realistic compiler bug injected into an isolated temp copy."""

    id: str
    compiler_pass: str
    file: str
    description: str
    find: str
    replace: str
    # Optional second coordinated replacement in the same file (for clean non-redundant sabotage)
    find2: Optional[str] = None
    replace2: Optional[str] = None
    # Fast targeted RTL filter (substring of case_id/family) to run first in Stage 2
    rtl_filter: str = ""
    # Which Stage-2 RTL fuzzer suite to run: "adversarial" or "v2"
    rtl_suite: str = "adversarial"


MUTANTS: List[CompilerMutant] = [
    # =========================================================================
    # Pass 0 / 5: Frontend & Pin-CLC LUT4 Synthesizer (3 mutants)
    # =========================================================================
    CompilerMutant(
        id="M01_LUT_TRUTH_FLIP",
        compiler_pass="frontend_lut_synth",
        file="lut_synth.py",
        description="Pin-CLC LUT4 truth-table bit flip (corrupts entry 0x0 of every synthesized LUT4)",
        find="    lut = 0\n    for idx in range(16):\n        b = ((idx >> 0) & 1, (idx >> 1) & 1, (idx >> 2) & 1, (idx >> 3) & 1)\n        if _eval_bool_expr(trig.expr, pins_by_name, prior_clcs, clc_idx, seen, b, source):\n            lut |= 1 << idx",
        replace="    lut = 0\n    for idx in range(16):\n        b = ((idx >> 0) & 1, (idx >> 1) & 1, (idx >> 2) & 1, (idx >> 3) & 1)\n        if _eval_bool_expr(trig.expr, pins_by_name, prior_clcs, clc_idx, seen, b, source):\n            lut |= 1 << idx\n    lut ^= 0x0001",
        rtl_filter="adv_c_03",
    ),
    CompilerMutant(
        id="M02_LUT_POL_INV",
        compiler_pass="frontend_lut_synth",
        file="lut_synth.py",
        description="Pin-CLC boolean polarity inversion (drops unary '!' negation in LUT4 synthesis)",
        find="return 1 ^ _eval_bool_expr(expr.operand, pins_by_name, prior_clcs, clc_idx, seen, bits, source)",
        replace="return _eval_bool_expr(expr.operand, pins_by_name, prior_clcs, clc_idx, seen, bits, source)",
        rtl_filter="adv_c_03",
    ),
    CompilerMutant(
        id="M03_FE_BOOL_PREC",
        compiler_pass="frontend_lut_synth",
        file="frontend.py",
        description="Missing boolean operator precedence (parses |, ^, & flat left-to-right so a | b & c -> (a | b) & c)",
        find=(
            "    def _parse_bool_or(self) -> BoolExpr:\n"
            "        left = self._parse_bool_xor()\n"
            "        while self._cur().kind == \"PIPE\" or (self._cur().kind == \"IDENT\" and self._cur().value == \"or\"):\n"
            "            op_tok = self._advance()\n"
            "            right = self._parse_bool_xor()\n"
            "            left = BinaryBool(\"|\", left, right, op_tok.loc)\n"
            "        return left"
        ),
        replace=(
            "    def _parse_bool_or(self) -> BoolExpr:\n"
            "        left = self._parse_bool_unary()\n"
            "        while self._cur().kind in (\"PIPE\", \"CARET\", \"AMP\") or (self._cur().kind == \"IDENT\" and self._cur().value in (\"or\", \"xor\", \"and\")):\n"
            "            op_tok = self._advance()\n"
            "            op = \"|\" if (op_tok.kind == \"PIPE\" or op_tok.value == \"or\") else (\"^\" if (op_tok.kind == \"CARET\" or op_tok.value == \"xor\") else \"&\")\n"
            "            right = self._parse_bool_unary()\n"
            "            left = BinaryBool(op, left, right, op_tok.loc)\n"
            "        return left"
        ),
        rtl_filter="adv_c_03",
    ),

    # =========================================================================
    # Pass 1: IR & Lowering (4 mutants)
    # =========================================================================
    CompilerMutant(
        id="M04_IR_PIN_OUT_OE_EDGE",
        compiler_pass="ir_lowering",
        file="scheduler.py",
        description="Drop same-lane PIN_OUT <-> PIN_OE dependency edges (allows tristate/enable_oe hoisting across drive)",
        find="            if ui_out_lanes & vj_oe_lanes:",
        replace="            if False and (ui_out_lanes & vj_oe_lanes):",
        find2="            if ui_oe_lanes & vj_out_lanes:",
        replace2="            if False and (ui_oe_lanes & vj_out_lanes):",
        rtl_filter="adv_d_03",
    ),
    CompilerMutant(
        id="M05_IR_TX_PULL_HAZARD",
        compiler_pass="ir_lowering",
        file="ir.py",
        description="Drop TX_FIFO hazard read annotation on JF_TX_EMPTY/JF_TX_NEMPTY (allows TX_PULL + jflag TX_EMPTY same-cycle pack)",
        find="        elif code in (D.JF_TX_EMPTY, D.JF_TX_NEMPTY):\n            flag_reads.add(\"TX_FIFO\")",
        replace="        elif code in (D.JF_TX_EMPTY, D.JF_TX_NEMPTY):\n            pass  # MUTANT: dropped TX_FIFO hazard",
        rtl_filter="adv_d_01",
    ),
    CompilerMutant(
        id="M06_IR_ARB_LANE0",
        compiler_pass="ir_lowering",
        file="ir.py",
        description="Break arb_check Lane-0 binding in allocate_thread_lanes (allows open-drain bus on Lane 1)",
        find="    if usage.arb_pins:",
        replace="    if False and usage.arb_pins:",
        rtl_filter="adv_d_00",
    ),
    CompilerMutant(
        id="M07_IR_RPT_OFF1",
        compiler_pass="ir_lowering",
        file="scheduler.py",
        description="FLOW_RPT repeat count off-by-one (emits nd.count - 1 instead of nd.count)",
        find="rpt_imm = (((b_cnt - 1) & 0x7) << 7) | (nd.count & 0x7F)",
        replace="rpt_imm = (((b_cnt - 1) & 0x7) << 7) | (max(1, nd.count - 1) & 0x7F)",
        rtl_filter="adv_b_00",
    ),

    # =========================================================================
    # Pass 2 / 3: Scheduler & VLIW Bundle Packer (5 mutants)
    # =========================================================================
    CompilerMutant(
        id="M08_SCH_PEEPHOLE_RPT",
        compiler_pass="scheduler_packer",
        file="scheduler.py",
        description="Allow illegal peephole branch/halt merge into preceding FLOW_RPT loop body",
        find="    if prev_b.in_rpt_body or branch_b.in_rpt_body:",
        replace="    if False and (prev_b.in_rpt_body or branch_b.in_rpt_body):",
        find2="            inside_rpt = (rpt_remaining > 0) or cur.bundle.in_rpt_body",
        replace2="            inside_rpt = False",
        rtl_filter="adv_b_00",
    ),
    CompilerMutant(
        id="M09_SCH_DLY_ABSORB_UNTIMED",
        compiler_pass="scheduler_packer",
        file="scheduler.py",
        description="Allow trailing dly-=1 branch absorption on untimed delay/non-pulse bundles",
        find="                        and is_timed_pulse",
        replace="                        and True",
        rtl_filter="adv_b_02",
    ),
    CompilerMutant(
        id="M10_SCH_SHIFT_CRC_EDGE",
        compiler_pass="scheduler_packer",
        file="scheduler.py",
        description="Drop shift<->crc same-cycle pin & combinational forwarding edge (CRC taps shifted-out next bit)",
        find="        if vj.pin_same_cycle_with is not None and vj.pin_same_cycle_with in uid_to_idx:",
        replace="        if False and vj.pin_same_cycle_with is not None and vj.pin_same_cycle_with in uid_to_idx:",
        find2="    if u.slot == \"TX\" and v.op == \"CRC_TX\":",
        replace2="    if False and (u.slot == \"TX\" and v.op == \"CRC_TX\"):",
        rtl_filter="adv_b_00",
    ),
    CompilerMutant(
        id="M11_SCH_RPT_BACK2BACK",
        compiler_pass="scheduler_packer",
        file="scheduler.py",
        description="Allow back-to-back FLOW_RPT slot collision across repeat-end label/body barrier in _get_last_bundle",
        find=(
            "            if it.kind == \"bundle\":\n"
            "                if it.bundle is not None and it.bundle.in_rpt_body:\n"
            "                    return None\n"
            "                return it.bundle\n"
            "            if it.kind == \"label\":\n"
            "                return None"
        ),
        replace=(
            "            if it.kind == \"bundle\":\n"
            "                return it.bundle\n"
            "            if False and it.kind == \"label\":\n"
            "                return None"
        ),
        rtl_filter="adv_b_03",
    ),
    CompilerMutant(
        id="M12_SCH_DIV0_BRANCH_PAD",
        compiler_pass="scheduler_packer",
        file="timing_verifier.py",
        description="Ignore div==0 merged-branch side-effect splitting during at_rate padding (inserts pad BEFORE I/O op)",
        find="                            if has_side_effect:",
        replace="                            if False and has_side_effect:",
        rtl_filter="adv_a_03",
    ),

    # =========================================================================
    # Pass 4: Static Timing Verifier (4 mutants)
    # =========================================================================
    CompilerMutant(
        id="M13_TV_DMAX_TO_AVG",
        compiler_pass="timing_verifier",
        file="timing_verifier.py",
        description="Replace circular wheel d_max with average L/w_i (breaks Wave 7B Dual-Bound theorem)",
        find="        d_min, d_max, gaps = wheel_gap_stats(st.wheel, tir.tid)",
        replace="        d_min, d_max, gaps = wheel_d, wheel_d, [wheel_d]",
        rtl_filter="adv_a_03",
    ),
    CompilerMutant(
        id="M14_TV_DROP_D2_STALL",
        compiler_pass="timing_verifier",
        file="timing_verifier.py",
        description="Drop d<=2 branch-stall & dly-flush penalty in _bundle_slots",
        find="    if eff_d_min < 3 and flushes:",
        replace="    if False and eff_d_min < 3 and flushes:",
        rtl_filter="adv_a_08",
    ),
    CompilerMutant(
        id="M15_TV_AT_RATE_OS_OFF1",
        compiler_pass="timing_verifier",
        file="timing_verifier.py",
        description="Off-by-one slack in at_rate exact/oversampling budget check (allows +1 slot / +10% overshoot)",
        find="            budget_exceeded = (\n                (not sym_baud_mode and div == 0 and overshoot_clks > 1e-6)\n                or (overshoot_clks > 1e-6 and overshoot_pct > max_over_pct + 1e-6)\n            )",
        replace="            budget_exceeded = (\n                (not sym_baud_mode and div == 0 and overshoot_clks > wheel_d + 1e-6)\n                or (overshoot_clks > 1e-6 and overshoot_pct > 10.0)\n            )",
        rtl_filter="adv_a_00",
    ),
    CompilerMutant(
        id="M16_TV_CFG_MAX_PATH",
        compiler_pass="timing_verifier",
        file="timing_verifier.py",
        description="Replace CFG max-path DP with min-path DP (checks short if/else arm instead of worst-case arm)",
        find="        dp_max[u] = max(max_c + dp_max[v] for v, _, max_c, _, _ in out_edges)",
        replace="        dp_max[u] = min(max_c + dp_max[v] for v, _, max_c, _, _ in out_edges)",
        rtl_filter="adv_a_02",
    ),

    # =========================================================================
    # Pass 5 / Backend: VLIW Encoder & CSR Packer (4 mutants)
    # =========================================================================
    CompilerMutant(
        id="M17_BE_VLIW_BITFIELD",
        compiler_pass="backend",
        file="backend.py",
        description="Corrupt imm_hi bitfield shift (<< 7 -> << 6) in VLIW Lane-0/1/2/3 branch/wait encoding",
        find="            imm_val = ((b.imm_hi & 0x7) << 7) | (tgt_pc & 0x7F)",
        replace="            imm_val = ((b.imm_hi & 0x7) << 6) | (tgt_pc & 0x7F)",
        find2="                imm_val = ((b.imm_hi & 0x7) << 7) | (int(b.imm) & 0x7F)",
        replace2="                imm_val = ((b.imm_hi & 0x7) << 6) | (int(b.imm) & 0x7F)",
        rtl_filter="adv_a_01",
    ),
    CompilerMutant(
        id="M18_BE_IMEM_OFFSET",
        compiler_pass="backend",
        file="backend.py",
        description="Corrupt IMEM label base offset by +1 (labels[it.label] = pc + 1)",
        find="            labels[it.label] = pc",
        replace="            labels[it.label] = pc + 1",
        rtl_filter="adv_a_01",
    ),
    CompilerMutant(
        id="M19_BE_WHEEL_PACK",
        compiler_pass="backend",
        file="backend.py",
        description="Corrupt TDM wheel CSR packing (hardcodes [0,1,2,3] instead of solved wheel_sol.wheel)",
        find="    csr_writes = _build_expected_csr_writes(\n        wheel=wheel_sol.wheel,",
        replace="    csr_writes = _build_expected_csr_writes(\n        wheel=[0, 1, 2, 3],",
        rtl_filter="adv_c_00",
    ),
    CompilerMutant(
        id="M20_BE_DROP_DLY",
        compiler_pass="backend",
        file="backend.py",
        description="Drop 3-bit dly bitfield during VLIW word encoding (forces dly=0)",
        find="            dly=b.dly,",
        replace="            dly=0,",
        rtl_filter="adv_b_02",
    ),

    # =========================================================================
    # Compiler v2 Features (10 mutants across counters, DPLL, XBAR/DMA, TDM, Peephole)
    # =========================================================================
    CompilerMutant(
        id="M21_V2_CNT_LIVE_REGS",
        compiler_pass="v2_counters",
        file="scheduler.py",
        description="Drop user_counter_regs from init_live_regs (allows compiler repeat/delay loops to clobber user X/Y)",
        find="    init_live_regs = set(tir.user_counter_regs)",
        replace="    init_live_regs = set()  # MUTANT: dropped user counter register reservation",
        rtl_filter="v2_a_08",
        rtl_suite="v2",
    ),
    CompilerMutant(
        id="M22_V2_CNT_DEC_JZ_INV",
        compiler_pass="v2_counters",
        file="ir.py",
        description="Invert dec_jz branch polarity in _emit_cond_jump (treats dec_jz identically to dec_nz)",
        find="            want_jnz = (cond.kind == \"dec_nz\" and not eff_neg) or (cond.kind == \"dec_jz\" and eff_neg)",
        replace="            want_jnz = (cond.kind == \"dec_nz\" and not eff_neg) or (cond.kind == \"dec_jz\" and not eff_neg)",
        rtl_filter="v2_a_02",
        rtl_suite="v2",
    ),
    CompilerMutant(
        id="M23_V2_DPLL_NO_FUSE",
        compiler_pass="v2_dpll",
        file="ir.py",
        description="Disable wait_dpll + shift_in <ch>.bit atomic VLIW bundle fusion",
        find="                if si_pin is not None and si_pin.bank == \"dpll\" and si_pin.index == expected_bit_sel:",
        replace="                if False and si_pin is not None and si_pin.bank == \"dpll\" and si_pin.index == expected_bit_sel:",
        rtl_filter="v2_b_00",
        rtl_suite="v2",
    ),
    CompilerMutant(
        id="M24_V2_DPLL_CSR_ORDER",
        compiler_pass="v2_dpll",
        file="ir.py",
        description="Corrupt DPLL CSR write ordering (writes DPLL_CTRL enable before DPLL_STEP/DPLL_PINS)",
        find=(
            "        writes = [\n"
            "            (base + 1, self.step & 0xFFFF),\n"
            "            (base + 2, self.pins & 0xFFFF),\n"
            "        ]\n"
            "        if self.phase != 0:\n"
            "            writes.append((base + 3, self.phase & 0xFFFF))\n"
            "        writes.append((base + 0, self.ctrl & 0xFFFF))"
        ),
        replace=(
            "        writes = [\n"
            "            (base + 0, self.ctrl & 0xFFFF),\n"
            "            (base + 1, self.step & 0xFFFF),\n"
            "            (base + 2, self.pins & 0xFFFF),\n"
            "        ]\n"
            "        if self.phase != 0:\n"
            "            writes.append((base + 3, self.phase & 0xFFFF))"
        ),
        rtl_filter="v2_b_00",
        rtl_suite="v2",
    ),
    CompilerMutant(
        id="M25_V2_XBAR_WAIT_BIT",
        compiler_pass="v2_xbar_dma",
        file="ir.py",
        description="Drop wait-mode bit 9 in WaitEventStmt lowering (lowers wait_event as emit_event)",
        find=(
            "            elif isinstance(s, WaitEventStmt):\n"
            "                cur_ops.append(\n"
            "                    self._op(\n"
            "                        slot=\"FLOW\",\n"
            "                        op=\"FLOW_EVT\",\n"
            "                        imm=(1 << 9),"
        ),
        replace=(
            "            elif isinstance(s, WaitEventStmt):\n"
            "                cur_ops.append(\n"
            "                    self._op(\n"
            "                        slot=\"FLOW\",\n"
            "                        op=\"FLOW_EVT\",\n"
            "                        imm=0,"
        ),
        rtl_filter="v2_c_08",
        rtl_suite="v2",
    ),
    CompilerMutant(
        id="M26_V2_DMA_DIR_BIT",
        compiler_pass="v2_xbar_dma",
        file="ir.py",
        description="Invert Ext2 DMA direction bit in _compile_dmas (swaps sram_to_tx and rx_to_sram)",
        find="        dir_bit = 0 if dd.direction == \"sram_to_tx\" else 1",
        replace="        dir_bit = 1 if dd.direction == \"sram_to_tx\" else 0",
        rtl_filter="v2_c_00",
        rtl_suite="v2",
    ),
    CompilerMutant(
        id="M27_V2_TDM_DMAX_CAP",
        compiler_pass="v2_tdm_synth",
        file="scheduler.py",
        description="Bypass d_max cap check in branch-and-bound _find_min_dmax_arrangement (accepts violating gaps)",
        find="                if dx > caps[t] or dm < min_dmin.get(t, 1):",
        replace="                if False and (dx > caps[t] or dm < min_dmin.get(t, 1)):",
        find2="        if ideal_dmax[t] > cap:",
        replace2="        if False and ideal_dmax[t] > cap:",
        rtl_filter="v2_e_04",
        rtl_suite="v2",
    ),
    CompilerMutant(
        id="M28_V2_TDM_PARETO_DROP",
        compiler_pass="v2_tdm_synth",
        file="scheduler.py",
        description="Drop Pareto-constrained max_d_max candidate synthesis in solve_tdm_wheel (re-introduces BUG-9A-01)",
        find="            if max_dmax_t:\n                wt_c = _find_min_dmax_arrangement(counts_t, max_dmax_t)",
        replace="            if False and max_dmax_t:\n                wt_c = _find_min_dmax_arrangement(counts_t, max_dmax_t)",
        find2="        if seeded_wheel is not None and not any(w == seeded_wheel for w, _ in candidates):",
        replace2="        if False and seeded_wheel is not None and not any(w == seeded_wheel for w, _ in candidates):",
        rtl_filter="v2_e_04",
        rtl_suite="v2",
    ),
    CompilerMutant(
        id="M29_V2_PEEP_DCE_LEAK",
        compiler_pass="v2_peephole",
        file="scheduler.py",
        description="Disable Stage-3 dead-code elimination after unconditional FLOW_JMP/FLOW_HALT in _peephole_optimize_items",
        find=(
            "            elif it.kind == \"bundle\" and it.bundle is not None:\n"
            "                if dead:\n"
            "                    continue"
        ),
        replace=(
            "            elif it.kind == \"bundle\" and it.bundle is not None:\n"
            "                if False and dead:\n"
            "                    continue"
        ),
        rtl_filter="v2_a_24",
        rtl_suite="v2",
    ),
    CompilerMutant(
        id="M30_V2_PEEP_TX_CLOBBER",
        compiler_pass="v2_peephole",
        file="scheduler.py",
        description="Drop TX slot disjointness check in Stage-4 _can_merge_disjoint_bundles (silently clobbers TX ops)",
        find="    if prev_b.tx != \"TX_NOP\" and next_b.tx != \"TX_NOP\":\n        return False",
        replace="    if False and prev_b.tx != \"TX_NOP\" and next_b.tx != \"TX_NOP\":\n        return False",
        rtl_filter="v2_a_28",
        rtl_suite="v2",
    ),
]


def _build_shared_vvp(tmp_root: Path) -> Path:
    """Compile BRAAVOS v0.2 RTL once into a shared .vvp for Stage-2 RTL mutant kills."""
    vvp_path = tmp_root / "braavos_v02_cmut.vvp"
    v01_src = _REPO_ROOT / "src"
    v02_rtl = _V02_DIR / "rtl"
    v02_test = _V02_DIR / "test"
    sram_dir = _REPO_ROOT / "test" / "sram_model"
    sources = [
        sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        v01_src / "braavos_host_spi.v",
        v01_src / "braavos_fifo.v",
        v01_src / "braavos_crc.v",
        v01_src / "braavos_byte_engine.v",
        v01_src / "sram_bb.v",
        v02_rtl / "braavos_v02_barrel_core.v",
        v02_rtl / "braavos_v02_pin_fe.v",
        v02_rtl / "braavos_v02_la_fuzzer.v",
        v02_rtl / "braavos_v02_dpll.v",
        v02_rtl / "ext1_pin_glitch_filter.v",
        v02_rtl / "ext2_thread_xbar_dma.v",
        v02_rtl / "ext3_tcam_auto_fuzzer.v",
        v02_rtl / "braavos_pair.v",
        v02_rtl / "braavos_v02_top.v",
        v02_test / "tb_v02.v",
    ]
    subprocess.run(
        [
            "iverilog",
            "-g2005",
            "-DFUNCTIONAL",
            "-DSIM",
            f"-I{v02_rtl}",
            "-s",
            "tb_v02",
            "-o",
            str(vvp_path),
            *(str(s) for s in sources),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    return vvp_path


def _ccfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _create_mutated_sandbox(mutant: CompilerMutant) -> Path:
    """Create isolated `/tmp/braavos_cmut_*` package shadow containing mutated `v02/compiler/`."""
    sb = Path(tempfile.mkdtemp(prefix=f"braavos_cmut_{mutant.id}_"))
    v02_pkg = sb / "v02"
    v02_pkg.mkdir(parents=True)
    (v02_pkg / "__init__.py").write_text("", encoding="utf-8")

    # Copy v02/compiler cleanly (ignoring __pycache__ / sim_build)
    dst_comp = v02_pkg / "compiler"
    shutil.copytree(
        _COMPILER_DIR,
        dst_comp,
        ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "sim_build", "*.vvp", "*.fst", "*.vcd"),
    )
    # Symlink read-only sw/spec, and copy verif python scripts so Path(__file__).resolve() stays inside sandbox
    for sub in ("sw", "spec"):
        os.symlink(_V02_DIR / sub, v02_pkg / sub)
    dst_verif = v02_pkg / "verif"
    dst_verif.mkdir(parents=True)
    for fname in ("fuzz_compiler_adversarial.py", "test_fuzz_adversarial_rtl.py", "fuzz_compiler_v2.py"):
        shutil.copy2(_VERIF_DIR / fname, dst_verif / fname)

    target_file = dst_comp / mutant.file
    src = target_file.read_text(encoding="utf-8")
    cnt1 = src.count(mutant.find)
    if cnt1 != 1:
        shutil.rmtree(sb, ignore_errors=True)
        raise RuntimeError(f"Mutant {mutant.id}: expected 1 match for find in {mutant.file}, got {cnt1}")
    mut_src = src.replace(mutant.find, mutant.replace, 1)

    if mutant.find2 is not None and mutant.replace2 is not None:
        cnt2 = mut_src.count(mutant.find2)
        if cnt2 != 1:
            shutil.rmtree(sb, ignore_errors=True)
            raise RuntimeError(f"Mutant {mutant.id}: expected 1 match for find2 in {mutant.file}, got {cnt2}")
        mut_src = mut_src.replace(mutant.find2, mutant.replace2, 1)

    target_file.write_text(mut_src, encoding="utf-8")
    return sb


_STAGE1_DRIVER = r"""
import sys, os, json
from pathlib import Path

sb = os.environ["CMUT_SANDBOX"]
import v02.compiler as comp
assert os.path.realpath(comp.__file__).startswith(os.path.realpath(sb)), (
    f"Sandbox escape! Loaded {comp.__file__} instead of {sb}"
)

# 1. Run all compiler unit tests via pytest
import pytest
rc_unit = pytest.main(["-q", "--tb=short", os.path.join(sb, "v02/compiler/test_compiler_unit.py")])
if rc_unit != 0:
    print("KILLED_BY=stage1_unit_tests")
    sys.exit(10)

# 2. Run 44 adversarial negative cases (dual-bound d_max, d<=2 stall, CFG max path, oversample, etc.)
from v02.verif.fuzz_compiler_adversarial import (
    run_adversarial_negative_suite,
    generate_adversarial_valid_suite,
)
neg = run_adversarial_negative_suite()
if neg["failed"] > 0:
    first = neg["failures"][0]
    print(f"KILLED_BY=stage1_adversarial_negative:{first['case_id']} ({first['reason']})")
    sys.exit(11)

# 3. Structural & semantic compiler oracle checks (operator precedence, LUT4 truth table,
#    dly encoding, untimed delay absorption, RPT boundary, div==0 branch padding separation)
from v02.compiler import compile_protocol, parse_bproto
from v02.compiler.ref_interp import eval_triggers_and_reflexes
import v02_defs as D
import isa_spec as S

# 3a. Boolean operator precedence check: `a | b & c` MUST equal `a | (b & c)`, NOT `(a | b) & c`
#     For (a=1, b=0, c=0): a | (b & c) == 1, whereas (a | b) & c == 0!
prec_src = (
    "protocol PREC_CHK {\n"
    "    clock 60 MHz;\n"
    "    pins { a: uio[0] input; b: uio[1] input; c: uio[2] input; }\n"
    "    trigger t_prec = a | b & c sustain 1;\n"
    "    trigger t_neg  = !a & b sustain 1;\n"
    "    thread t0 { halt; }\n"
    "}\n"
)
cp = compile_protocol(prec_src)
lut_prec = cp.clcs[0][1]
# idx=0b001 (a=1,b=0,c=0) -> must be 1; idx=0b000 (0,0,0) -> must be 0
if ((lut_prec >> 1) & 1) != 1 or ((lut_prec >> 0) & 1) != 0:
    print(f"KILLED_BY=stage1_lut_precedence:lut=0x{lut_prec:04X}")
    sys.exit(12)
lut_neg = cp.clcs[1][1]
# !a & b: idx=0b010 (a=0,b=1) -> 1, idx=0b011 (a=1,b=1) -> 0
if ((lut_neg >> 2) & 1) != 1 or ((lut_neg >> 3) & 1) != 0:
    print(f"KILLED_BY=stage1_lut_negation:lut=0x{lut_neg:04X}")
    sys.exit(13)

# 3b. Untimed delay followed by halt/branch must NOT lose 1 slot via dly-=1 absorption!
dly_src = (
    "protocol DLY_UNTIMED {\n"
    "    clock 60 MHz;\n"
    "    pins { p: uio[0] push_pull init=0; }\n"
    "    thread t0 [div=0] {\n"
    "        drive p=1;\n"
    "        delay 3 slots;\n"
    "        halt;\n"
    "    }\n"
    "}\n"
)
cd = compile_protocol(dly_src)
w0 = cd.threads[0].words32[0]
dly0 = (w0 >> 10) & 0x7
if dly0 != 3:
    print(f"KILLED_BY=stage1_untimed_dly_absorb:expected_dly=3,got={dly0}")
    sys.exit(14)

# 3c. div==0 merged-branch at_rate padding separation: padding must come AFTER I/O op, BEFORE branch
pad_src = (
    "protocol PAD_SEP {\n"
    "    clock 60 MHz;\n"
    "    pins { tx: uio[0] push_pull init=0; }\n"
    "    thread t0 [mode=tx, bits=8, order=msb, div=0] {\n"
    "        pull;\n"
    "        do {\n"
    "            at_rate 3000 kHz { shift_out tx; }\n"
    "        } while tsr_has;\n"
    "        halt;\n"
    "    }\n"
    "}\n"
)
cpad = compile_protocol(pad_src)
# First word in do-loop (PC 1) must be shift_out (tx=TX_TSR) BEFORE any padding nop!
w_loop = cpad.threads[0].words32[1]
tx_op = (w_loop >> 28) & 0xF
if tx_op != S.TX_OP["TX_TSR"]:
    print(f"KILLED_BY=stage1_div0_branch_pad_sep:pc1_tx_op={tx_op}!=TX_TSR")
    sys.exit(15)

# 3d. Back-to-back FLOW_RPT must not collide with previous FLOW_RPT body
b2b_src = (
    "protocol B2B_RPT {\n"
    "    clock 60 MHz;\n"
    "    pins { a: uio[0] push_pull init=0; b: uio[1] push_pull init=0; }\n"
    "    thread t0 [div=0] {\n"
    "        repeat 4 { drive a=1; drive a=0; }\n"
    "        repeat 5 { drive b=1; drive b=0; }\n"
    "        halt;\n"
    "    }\n"
    "}\n"
)
cb2b = compile_protocol(b2b_src)
# Second FLOW_RPT must not overwrite the FLOW slot of the 2nd body bundle of first FLOW_RPT
flow_pc2 = (cb2b.threads[0].words32[2] >> 13) & 0xF
if flow_pc2 != S.FLOW_OP["FLOW_NEXT"]:
    print(f"KILLED_BY=stage1_b2b_rpt_collision:pc2_flow={flow_pc2}!=FLOW_NEXT")
    sys.exit(16)

# 3e. Shift<->CRC same-cycle pinning check: CRC_TX must occupy the SAME VLIW word as TX_TSR!
crc_src = (
    "protocol CRC_PIN {\n"
    "    clock 60 MHz;\n"
    "    pins { tx: uio[0] push_pull init=0; }\n"
    "    crc c0 = crc16_usb on tx(t0);\n"
    "    thread t0 [mode=tx, bits=8, order=lsb] {\n"
    "        crc_init; pull;\n"
    "        repeat 8 { shift_out tx crc; }\n"
    "        halt;\n"
    "    }\n"
    "}\n"
)
ccrc = compile_protocol(crc_src)
has_same_cycle = any(
    ((w >> 28) & 0xF) == S.TX_OP["TX_TSR"] and ((w >> 17) & 0x3) == S.CRC_OP["CRC_TX"]
    for w in ccrc.threads[0].words32
)
if not has_same_cycle:
    print("KILLED_BY=stage1_shift_crc_same_cycle:CRC_TX_detached_from_TX_TSR")
    sys.exit(17)

# 3f. 2-open-drain-pin arb_check Lane-0 binding check (M06_IR_ARB_LANE0):
#     scl declared first, sda with arb_check declared second. Because general open-drain pins
#     prefer Lane 0 over Lane 1 (BUG-W14D-02), breaking `if usage.arb_pins:` causes scl to take
#     Lane 0 and forces sda onto Lane 1, failing arb_check Lane-0 binding.
arb2_src = (
    "protocol ARB_TWO_OD {\n"
    "    clock 60 MHz;\n"
    "    pins {\n"
    "        scl: uio[0] open_drain;\n"
    "        sda: uio[1] open_drain;\n"
    "    }\n"
    "    thread t0 [div=0] {\n"
    "        drive scl=0;\n"
    "        drive sda=0;\n"
    "        release scl;\n"
    "        release sda;\n"
    "        arb_check sda;\n"
    "        halt;\n"
    "    }\n"
    "}\n"
)
try:
    carb2 = compile_protocol(arb2_src)
except Exception as exc:
    print(f"KILLED_BY=stage1_arb_lane0_2od:{exc}")
    sys.exit(19)
if carb2.threads[0].lane_map.get(0) != "sda":
    print(f"KILLED_BY=stage1_arb_lane0_2od:lane0={carb2.threads[0].lane_map.get(0)}!=sda")
    sys.exit(19)

# 2b. Run 40 Compiler v2 negative cases (infeasible L<=8 wheels, counter exhaustion, peripheral limits)
from v02.verif.fuzz_compiler_v2 import run_v2_negative_suite
neg_v2 = run_v2_negative_suite()
if neg_v2["failed"] > 0:
    first = neg_v2["failures"][0]
    print(f"KILLED_BY=stage1_v2_negative:{first['case_id']} ({first['reason']})")
    sys.exit(18)

print("STAGE1_SURVIVED")
sys.exit(0)
"""


def _evaluate_one_mutant(
    mutant: CompilerMutant,
    vvp_path_str: str,
    vpi_entry: str,
    pygpi_bin: str,
    gpi_users: str,
    run_rtl_for_all: bool = False,
) -> Dict[str, Any]:
    """Evaluate a single compiler mutant in an isolated `/tmp/braavos_cmut_*` sandbox."""
    t0 = time.monotonic()
    sb = _create_mutated_sandbox(mutant)
    try:
        env = os.environ.copy()
        env["CMUT_SANDBOX"] = str(sb)
        env["PYTHONPATH"] = f"{sb}:{_SW_DIR}:{_SPEC_DIR}"
        env["PYTHONDONTWRITEBYTECODE"] = "1"

        # Stage 1: Unit tests + adversarial & v2 negative suites + structural compiler checks
        p1 = subprocess.run(
            ["python3", "-c", _STAGE1_DRIVER],
            cwd=sb,
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
        )
        stage1_killed = (p1.returncode != 0)
        stage1_reason = ""
        for line in (p1.stdout + "\n" + p1.stderr).splitlines():
            if line.startswith("KILLED_BY="):
                stage1_reason = line.split("=", 1)[1].strip()
                break
        if stage1_killed and not stage1_reason:
            stage1_reason = f"stage1_rc_{p1.returncode}: {(p1.stdout + p1.stderr).strip().splitlines()[-1][:140]}"

        stage2_killed = False
        stage2_reason = ""
        stage2_ran = False

        # Stage 2: Live RTL Differential Fuzzer (always run on Stage 1 survivors, or if requested)
        if (not stage1_killed) or run_rtl_for_all:
            stage2_ran = True
            rtl_out = sb / "rtl_mut_out.json"
            env2 = env.copy()
            env2["PYGPI_PYTHON_BIN"] = pygpi_bin
            env2["GPI_USERS"] = gpi_users
            env2["COCOTB_TOPLEVEL"] = "tb_v02"
            env2["COCOTB_RESULTS_FILE"] = str(sb / "results.xml")
            env2["COCOTB_LOG_LEVEL"] = "WARNING"
            if mutant.rtl_suite == "v2":
                env2["COCOTB_TEST_MODULES"] = "fuzz_compiler_v2"
                env2["V2_FUZZ_OUT_JSON"] = str(rtl_out)
                if mutant.rtl_filter:
                    env2["V2_FUZZ_FILTER"] = mutant.rtl_filter
            else:
                env2["COCOTB_TEST_MODULES"] = "test_fuzz_adversarial_rtl"
                env2["ADV_FUZZ_OUT_JSON"] = str(rtl_out)
                if mutant.rtl_filter:
                    env2["ADV_FUZZ_FILTER"] = mutant.rtl_filter
            env2["PYTHONPATH"] = f"{sb}:{sb / 'v02' / 'verif'}:{_SW_DIR}:{_SPEC_DIR}"

            p2 = subprocess.run(
                ["vvp", "-m", vpi_entry, vvp_path_str],
                cwd=sb,
                env=env2,
                capture_output=True,
                text=True,
                timeout=120,
            )
            if rtl_out.exists():
                rdata = json.loads(rtl_out.read_text(encoding="utf-8"))
                if rdata.get("failures"):
                    stage2_killed = True
                    ff = rdata["failures"][0]
                    stage2_reason = f"rtl_diff:{ff['case_id']} ({ff['error'][:120]})"
                elif rdata.get("negative_programs", {}).get("failures"):
                    stage2_killed = True
                    nf = rdata["negative_programs"]["failures"][0]
                    stage2_reason = f"rtl_neg:{nf['case_id']} ({nf['reason'][:120]})"
            if not stage2_killed and (sb / "results.xml").exists():
                xml_txt = (sb / "results.xml").read_text(encoding="utf-8", errors="ignore")
                if "<failure" in xml_txt:
                    stage2_killed = True
                    stage2_reason = "rtl_cocotb_failure"
            if not stage2_killed and p2.returncode != 0:
                stage2_killed = True
                stage2_reason = f"rtl_rc_{p2.returncode}"

        killed = stage1_killed or stage2_killed
        killed_stage = "stage1_unit_neg_oracle" if stage1_killed else ("stage2_live_rtl_fuzz" if stage2_killed else "SURVIVED")
        kill_reason = stage1_reason if stage1_killed else (stage2_reason if stage2_killed else "SURVIVED")

        return {
            "id": mutant.id,
            "compiler_pass": mutant.compiler_pass,
            "file": mutant.file,
            "description": mutant.description,
            "killed": killed,
            "killed_stage": killed_stage,
            "kill_reason": kill_reason,
            "stage1_killed": stage1_killed,
            "stage1_reason": stage1_reason,
            "stage2_ran": stage2_ran,
            "stage2_killed": stage2_killed,
            "stage2_reason": stage2_reason,
            "elapsed_s": round(time.monotonic() - t0, 2),
        }
    finally:
        shutil.rmtree(sb, ignore_errors=True)


def _verify_unmutated_baseline() -> None:
    """Assert that the unmutated compiler passes Stage 1 cleanly (eliminates false-positive kills)."""
    sb = Path(tempfile.mkdtemp(prefix="braavos_cmut_baseline_"))
    try:
        v02_pkg = sb / "v02"
        v02_pkg.mkdir(parents=True)
        (v02_pkg / "__init__.py").write_text("", encoding="utf-8")
        shutil.copytree(
            _COMPILER_DIR,
            v02_pkg / "compiler",
            ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "sim_build", "*.vvp", "*.fst", "*.vcd"),
        )
        for sub in ("sw", "spec", "verif"):
            os.symlink(_V02_DIR / sub, v02_pkg / sub)
        env = os.environ.copy()
        env["CMUT_SANDBOX"] = str(sb)
        env["PYTHONPATH"] = f"{sb}:{_SW_DIR}:{_SPEC_DIR}"
        env["PYTHONDONTWRITEBYTECODE"] = "1"
        p = subprocess.run(
            ["python3", "-c", _STAGE1_DRIVER],
            cwd=sb,
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
        )
        if p.returncode != 0:
            raise RuntimeError(
                f"Unmutated baseline compiler FAILED Stage 1 (rc={p.returncode})!\n"
                f"STDOUT:\n{p.stdout}\nSTDERR:\n{p.stderr}"
            )
    finally:
        shutil.rmtree(sb, ignore_errors=True)


def run_compiler_mutation_suite(
    workers: int = 4,
    run_rtl_for_all: bool = False,
    json_out: Path = _VERIF_DIR / "mutation_compiler_results.json",
) -> Dict[str, Any]:
    """Run all 30 compiler mutants in parallel isolated `/tmp/braavos_cmut_*` sandboxes."""
    t0 = time.monotonic()
    _verify_unmutated_baseline()
    shared_tmp = Path(tempfile.mkdtemp(prefix="braavos_cmut_vvp_"))
    try:
        vvp_path = _build_shared_vvp(shared_tmp)
        vpi_entry = _ccfg("--lib-entry", "vpi", "icarus")
        pygpi_bin = _ccfg("--python-bin")
        gpi_users = f"{_ccfg('--libpython')};{_ccfg('--pygpi-entry-point')}"

        results: List[Dict[str, Any]] = []
        with concurrent.futures.ProcessPoolExecutor(max_workers=workers) as ex:
            futs = [
                ex.submit(
                    _evaluate_one_mutant,
                    m,
                    str(vvp_path),
                    vpi_entry,
                    pygpi_bin,
                    gpi_users,
                    run_rtl_for_all,
                )
                for m in MUTANTS
            ]
            for fut in futs:
                results.append(fut.result())
    finally:
        shutil.rmtree(shared_tmp, ignore_errors=True)

    # Preserve canonical mutant ordering
    order = {m.id: idx for idx, m in enumerate(MUTANTS)}
    results.sort(key=lambda r: order[r["id"]])

    killed_cnt = sum(1 for r in results if r["killed"])
    survived = [r["id"] for r in results if not r["killed"]]
    by_pass: Dict[str, Dict[str, int]] = {}
    for r in results:
        bp = by_pass.setdefault(r["compiler_pass"], {"total": 0, "killed": 0, "survived": 0})
        bp["total"] += 1
        if r["killed"]:
            bp["killed"] += 1
        else:
            bp["survived"] += 1

    doc = {
        "suite": "BRAAVOS v0.2 Wave 9 Track A Compiler Mutation Testing (30 Mutants)",
        "total_mutants": len(results),
        "killed": killed_cnt,
        "survived": len(survived),
        "mutation_score_pct": round(100.0 * killed_cnt / max(1, len(results)), 2),
        "survived_ids": survived,
        "by_compiler_pass": by_pass,
        "stage1_kills": sum(1 for r in results if r["stage1_killed"]),
        "stage2_only_kills": sum(1 for r in results if (not r["stage1_killed"]) and r["stage2_killed"]),
        "wall_time_s": round(time.monotonic() - t0, 2),
        "mutants": results,
    }
    json_out.parent.mkdir(parents=True, exist_ok=True)
    json_out.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    return doc


def main() -> int:
    ap = argparse.ArgumentParser(description="BRAAVOS v0.2 Compiler Mutation Testing (30 mutants)")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--rtl-all", action="store_true", help="Also run Stage 2 live RTL on every mutant")
    ap.add_argument("--json-out", type=Path, default=_VERIF_DIR / "mutation_compiler_results.json")
    args = ap.parse_args()

    doc = run_compiler_mutation_suite(
        workers=args.workers,
        run_rtl_for_all=args.rtl_all,
        json_out=args.json_out,
    )
    print(
        f"Compiler Mutation Testing Summary: {doc['killed']}/{doc['total_mutants']} KILLED "
        f"({doc['mutation_score_pct']}%) in {doc['wall_time_s']}s "
        f"[stage1={doc['stage1_kills']}, stage2_only={doc['stage2_only_kills']}]"
    )
    for r in doc["mutants"]:
        tag = "KILL" if r["killed"] else "SURV"
        print(f"  [{tag}] {r['id']:26s} ({r['compiler_pass']:18s}) -> {r['kill_reason'][:90]}")
    return 0 if doc["survived"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
