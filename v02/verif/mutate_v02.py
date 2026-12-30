#!/usr/bin/env python3
"""Parallel RTL Mutation-Testing Engine for BRAAVOS v0.2 Hybrid RTL.

Evaluates 40 realistic, non-equivalent hardware mutants across:
  - v02/rtl/braavos_v02_barrel_core.v (16 mutants)
  - v02/rtl/braavos_v02_pin_fe.v      (12 mutants)
  - v02/rtl/braavos_v02_la_fuzzer.v   (12 mutants)

Two-stage evaluation (ProcessPoolExecutor in isolated temp dirs):
  Stage 1 — Baseline Suite: runs all 40 mutants against `v02/test/test_v02.py`
            to establish the exact Baseline v0.2 Mutation Score and pinpoint
            concrete verification blind spots.
  Stage 2 — Wave 3B Combined Verification Stack: runs every baseline survivor
            against:
              * `v02/verif/test_v02_mutkill.py` (targeted cocotb regression suite)
              * `v02/verif/fuzz_v02_barrel.py`  (multi-thread differential fuzzer)
              * `v02/verif/formal/run_formal_v02.py` (Yosys MiniSAT formal proofs)
            to measure multi-layer kill attribution and drive combined v0.2
            Mutation Score >= 90%.

Emits:
  - v02/verif/mutation_v02_results.json
  - v02/verif/MUTATION_V02_REPORT.md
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
    occurrence: int = 1
    formal_proof: str = ""  # optional fast Yosys SAT proof key that catches this mutant
    extra_suite: str = ""   # optional cocotb test module (e.g. test_v04_upgrades, test_rtc_admission_rtl)


MUTANTS: List[MutantSpec] = [
    # =========================================================================
    # braavos_v02_barrel_core.v (16 mutants)
    # =========================================================================
    MutantSpec(
        id="CORE_TDM_WRAP_OFF",
        module="braavos_v02_barrel_core.v",
        category="tdm_wheel",
        description="Corrupt TDM wheel wrap length comparison (wheel_idx >= wheel_len_m1 -> == 7)",
        find="if (wheel_idx >= wheel_len_m1)",
        replace="if (wheel_idx == 3'd7)",
    ),
    MutantSpec(
        id="CORE_TDM_SLOT4_MUX",
        module="braavos_v02_barrel_core.v",
        category="tdm_wheel",
        description="Corrupt upper TDM wheel slot 4 mux (wheel1[2:0] -> wheel0[2:0])",
        find="3'd4: cur_slot_enc = wheel1[2:0];",
        replace="3'd4: cur_slot_enc = wheel0[2:0];",
    ),
    MutantSpec(
        id="CORE_OD_DRIVE_HIGH",
        module="braavos_v02_barrel_core.v",
        category="open_drain_guard",
        description="Remove hardware open-drain output clamp (allows driving 1 in OD mode!)",
        find="assign lane_out_flat[gf*4 +: 4] = t_out[gf] & ~od_m;",
        replace="assign lane_out_flat[gf*4 +: 4] = t_out[gf];",
        formal_proof="proof1a_od_core_unbounded",
    ),
    MutantSpec(
        id="CORE_OD_OE_POL",
        module="braavos_v02_barrel_core.v",
        category="open_drain_guard",
        description="Invert open-drain OE polarity (~t_out -> t_out)",
        find="assign lane_oe_flat[gf*4 +: 4]  = (od_m & (t_oe[gf] & ~t_out[gf])) | (~od_m & t_oe[gf]);",
        replace="assign lane_oe_flat[gf*4 +: 4]  = (od_m & (t_oe[gf] & t_out[gf])) | (~od_m & t_oe[gf]);",
    ),
    MutantSpec(
        id="CORE_RPT_FWD_OFF",
        module="braavos_v02_barrel_core.v",
        category="rpt_loop",
        description="Disable EX-to-IF RPT forwarding (breaks d=1 60 MHz Turbo RPT loop)",
        find="wire       if_fwd_rpt      = ex_set_rpt && (ex_tid == if_tid);",
        replace="wire       if_fwd_rpt      = 1'b0;",
    ),
    MutantSpec(
        id="CORE_RPT_CNT_OFF1",
        module="braavos_v02_barrel_core.v",
        category="rpt_loop",
        description="Off-by-one RPT repeat count init (drops -1, executes extra iteration)",
        find="wire [6:0] ex_rpt_cnt_init = (rpt_cnt_src > 7'd1) ? (rpt_cnt_src - 7'd1) : 7'd0;",
        replace="wire [6:0] ex_rpt_cnt_init = rpt_cnt_src;",
    ),
    MutantSpec(
        id="CORE_RPT_XSRC_OFF",
        module="braavos_v02_barrel_core.v",
        category="rpt_loop",
        description="Disable dynamic X-register RPT count when imm[6:0]==0",
        find="wire [6:0] rpt_cnt_src     = (ex_imm[6:0] != 7'd0) ? ex_imm[6:0] : ex_x_cur[6:0];",
        replace="wire [6:0] rpt_cnt_src     = ex_imm[6:0];",
    ),
    MutantSpec(
        id="CORE_OE_L0_HIZ_NOP",
        module="braavos_v02_barrel_core.v",
        category="dynamic_oe",
        description="Break dynamic OE_L0_HIZ turnaround (keeps lane0 driven -> bus contention)",
        find="OE_L0_HIZ:   next_oe[0]   = 1'b0;",
        replace="OE_L0_HIZ:   next_oe[0]   = 1'b1;",
    ),
    MutantSpec(
        id="CORE_DIFF_PEEK_CM",
        module="braavos_v02_barrel_core.v",
        category="diff_manchester",
        description="Corrupt TX_DIFF_PEEK complementary lane1 (l1 = ~tsr_bit -> common-mode violation)",
        find="        next_out[0] = ~ex_tsr_bit;\n        next_out[1] =  ex_tsr_bit;",
        replace="        next_out[0] = ~ex_tsr_bit;\n        next_out[1] = ~ex_tsr_bit;",
        formal_proof="proof2_diff_manchester_v02_bmc36",
    ),
    MutantSpec(
        id="CORE_DIFF_SHIFT_CM",
        module="braavos_v02_barrel_core.v",
        category="diff_manchester",
        description="Corrupt TX_DIFF_SHIFT complementary lane1 (l1 = tsr_bit -> common-mode violation)",
        find="        next_out[0] =  ex_tsr_bit;\n        next_out[1] = ~ex_tsr_bit;",
        replace="        next_out[0] =  ex_tsr_bit;\n        next_out[1] =  ex_tsr_bit;",
        formal_proof="proof2_diff_manchester_v02_bmc36",
    ),
    MutantSpec(
        id="CORE_JNZ_X_INV",
        module="braavos_v02_barrel_core.v",
        category="flow_control",
        description="Invert FLOW_JNZ_X branch condition (ex_x_cur != 0 -> == 0)",
        find="          if (ex_x_cur != 16'd0) begin",
        replace="          if (ex_x_cur == 16'd0) begin",
    ),
    MutantSpec(
        id="CORE_JNZ_Y_INV",
        module="braavos_v02_barrel_core.v",
        category="flow_control",
        description="Invert FLOW_JNZ_Y branch condition (ex_y_cur != 0 -> == 0)",
        find="          if (ex_y_cur != 16'd0) begin",
        replace="          if (ex_y_cur == 16'd0) begin",
    ),
    MutantSpec(
        id="CORE_ARB_CHK_OFF",
        module="braavos_v02_barrel_core.v",
        category="rx_datapath",
        description="Disable RX_ARB_CHK bus arbitration collision flag",
        find="        next_arb = (ex_lin[0] != ex_out_cur[0]);",
        replace="        next_arb = 1'b0;",
    ),
    MutantSpec(
        id="CORE_WAIT60_NOP",
        module="braavos_v02_barrel_core.v",
        category="flow_control",
        description="Disable FLOW_WAIT_60 countdown stall",
        find="        end else if (ex_wait60_cur != 10'd0) begin",
        replace="        end else if (1'b0) begin",
    ),
    MutantSpec(
        id="CORE_TRAP_NO_RPT_CLR",
        module="braavos_v02_barrel_core.v",
        category="hardware_trap",
        description="Fail to clear t_rpt_en and t_rpt_en_arch on 1-cycle hardware trap override",
        find="          t_trap[i]         <= 1'b1;\n          t_pc[i]           <= t_trap_pc[i];\n          t_rpt_en[i]       <= 1'b0;\n          t_rpt_cnt[i]      <= 7'd0;\n          t_rpt_en_arch[i]  <= 1'b0;",
        replace="          t_trap[i]         <= 1'b1;\n          t_pc[i]           <= t_trap_pc[i];\n          t_rpt_en[i]       <= t_rpt_en[i];\n          t_rpt_cnt[i]      <= 7'd0;\n          t_rpt_en_arch[i]  <= t_rpt_en_arch[i];",
    ),
    MutantSpec(
        id="CORE_RST_WHEEL_DIS",
        module="braavos_v02_barrel_core.v",
        category="reset_logic",
        description="Reset wheel_en to 0 instead of 1 (disables default 4-slot wheel after reset)",
        find="      wheel_len_m1 <= 3'd3;           // default 4-slot wheel [0,1,2,3]\n      wheel_en     <= 1'b1;",
        replace="      wheel_len_m1 <= 3'd3;           // default 4-slot wheel [0,1,2,3]\n      wheel_en     <= 1'b0;",
    ),
    MutantSpec(
        id="CORE_RPT_ROLLBACK_OFF",
        module="braavos_v02_barrel_core.v",
        category="rpt_loop",
        description="Disable speculative t_rpt_cnt rollback from architectural state on EX stall/flush",
        find="        if (ex_stall || ex_dly_flush || ex_rpt_1inst_flush) begin\n          t_rpt_cnt[ex_tid] <= next_arch_rpt_cnt;\n        end",
        replace="        if (1'b0) begin\n          t_rpt_cnt[ex_tid] <= next_arch_rpt_cnt;\n        end",
        formal_proof="proof6_rpt_stall_preserves_arch_cnt",
    ),
    MutantSpec(
        id="CORE_RPT_1INST_FLUSH_OFF",
        module="braavos_v02_barrel_core.v",
        category="rpt_loop",
        description="Disable d=1 Turbo 1-instruction FLOW_RPT body flush/redirect in EX",
        find="  wire ex_rpt_1inst_flush = ex_set_rpt && ex_rpt_en_init && (ex_imm[9:7] == 3'd0) &&\n                            id_valid && (id_tid == ex_tid) && (id_pc == ex_rpt_start_w);",
        replace="  wire ex_rpt_1inst_flush = 1'b0;",
    ),

    # =========================================================================
    # braavos_v02_pin_fe.v (12 mutants)
    # =========================================================================
    MutantSpec(
        id="FE_CLC_LUT_IDX",
        module="braavos_v02_pin_fe.v",
        category="pin_clc",
        description="Swap Pin-CLC LUT4 input bits s1/s0 (breaks asymmetric LUT4 truth tables)",
        find="wire [3:0] lut_idx = {clc_src_bus[s3], clc_src_bus[s2], clc_src_bus[s1], clc_src_bus[s0]};",
        replace="wire [3:0] lut_idx = {clc_src_bus[s3], clc_src_bus[s2], clc_src_bus[s0], clc_src_bus[s1]};",
    ),
    MutantSpec(
        id="FE_CLC_SUSTAIN_OFF",
        module="braavos_v02_pin_fe.v",
        category="pin_clc",
        description="Bypass Pin-CLC sustain filter (allows 1-cycle glitches to false-trigger)",
        find="if ((clc_cfg[i][7:1] <= 7'd1) || ({1'b0, clc_scnt[i]} + 8'd1 >= {1'b0, clc_cfg[i][7:1]})) begin",
        replace="if (1'b1) begin",
    ),
    MutantSpec(
        id="FE_CLC_CHAIN0_OFF",
        module="braavos_v02_pin_fe.v",
        category="pin_clc",
        description="Break Pin-CLC chaining input CLC_CHAIN0 (ties bit 14 to 0)",
        find="      clc_out_r[0],      // 14: CLC_CHAIN0",
        replace="      1'b0,              // 14: CLC_CHAIN0",
    ),
    MutantSpec(
        id="FE_CLC_W1C_BROKEN",
        module="braavos_v02_pin_fe.v",
        category="pin_clc",
        description="Break CLC_STAT W1C sticky latch clear",
        find="          clc_latched <= (clc_latched & ~csr_wdata[7:4]) | clc_fire_now; // W1C (preserves same-cycle CLC fire)",
        replace="          clc_latched <= clc_latched | clc_fire_now; // W1C broken",
    ),
    MutantSpec(
        id="FE_TCAM_MASK_OR",
        module="braavos_v02_pin_fe.v",
        category="tcam_reflex",
        description="Corrupt TCAM wildcard mask operator (& -> | ~mask, breaks don't-care bits)",
        find="(((tcam_key ^ tcam_val[gr]) & tcam_mask[gr]) == 16'd0);",
        replace="(((tcam_key ^ tcam_val[gr]) | ~tcam_mask[gr]) == 16'd0);",
    ),
    MutantSpec(
        id="FE_TCAM_PRIO_SWAP",
        module="braavos_v02_pin_fe.v",
        category="tcam_reflex",
        description="Swap TCAM priority encoder order (Rule 1 beats Rule 0)",
        find="    if      (tcam_match[0]) begin tcam_win = 1'b1; tcam_win_idx = 3'd0; tcam_win_act = tcam_act0; end\n    else if (tcam_match[1]) begin tcam_win = 1'b1; tcam_win_idx = 3'd1; tcam_win_act = tcam_act1; end",
        replace="    if      (tcam_match[1]) begin tcam_win = 1'b1; tcam_win_idx = 3'd1; tcam_win_act = tcam_act1; end\n    else if (tcam_match[0]) begin tcam_win = 1'b1; tcam_win_idx = 3'd0; tcam_win_act = tcam_act0; end",
    ),
    MutantSpec(
        id="FE_TCAM_PULSE_OFF",
        module="braavos_v02_pin_fe.v",
        category="tcam_reflex",
        description="Disable 1-cycle TCAM pulse pin override (hold==0)",
        find="            ovr_pulse_en[win_pin]  <= 1'b1;",
        replace="            ovr_pulse_en[win_pin]  <= 1'b0;",
    ),
    MutantSpec(
        id="FE_TCAM_CLRHOLD_OFF",
        module="braavos_v02_pin_fe.v",
        category="tcam_reflex",
        description="Disable TCAM act_clr_hold override release",
        find="        if (tcam_win_act[7]) begin // act_clr_hold",
        replace="        if (1'b0) begin // act_clr_hold disabled",
    ),
    MutantSpec(
        id="FE_TCAM_OVR_MUX_OFF",
        module="braavos_v02_pin_fe.v",
        category="tcam_reflex",
        description="Bypass TCAM hold override mux on fe_uio_oe",
        find="                              ovr_hold_en[go]  ? ovr_hold_oe[go]   : xbar_oe[go];",
        replace="                              xbar_oe[go];",
    ),
    MutantSpec(
        id="FE_TMR_NO_INC",
        module="braavos_v02_pin_fe.v",
        category="timer_24b",
        description="Freeze 24-bit 60 MHz timestamp counter",
        find="        timer <= timer + 24'd1;",
        replace="        timer <= timer;",
    ),
    MutantSpec(
        id="FE_TMR_RST_OFF",
        module="braavos_v02_pin_fe.v",
        category="timer_24b",
        description="Disable synchronous tmr_rst reset on 24-bit timer",
        find="      if (tmr_rst)",
        replace="      if (1'b0)",
    ),
    MutantSpec(
        id="FE_UO_IDLE_LOW",
        module="braavos_v02_pin_fe.v",
        category="crossbar",
        description="Break output-only fe_uo_proto idle-high default when enabled & released",
        find="                       (~xbar_oe[13:8] & {pinsel[13][4], pinsel[12][4], pinsel[11][4],\n                                          pinsel[10][4], pinsel[9][4],  pinsel[8][4]});",
        replace="                       (~xbar_oe[13:8] & 6'd0);",
    ),

    # =========================================================================
    # braavos_v02_la_fuzzer.v (12 mutants)
    # =========================================================================
    MutantSpec(
        id="LA_RLE_NO_COMP",
        module="braavos_v02_la_fuzzer.v",
        category="rle_la",
        description="Disable RLE run compression (emits 1 SRAM word per cycle)",
        find="          end else if ((s_now == cur_samp) && (cur_cnt != max_cnt)) begin",
        replace="          end else if (1'b0) begin",
    ),
    MutantSpec(
        id="LA_RLE_MAXCNT_OVF",
        module="braavos_v02_la_fuzzer.v",
        category="rle_la",
        description="Remove cur_cnt != max_cnt RLE flush guard (silently overflows RLE counter!)",
        find="          end else if ((s_now == cur_samp) && (cur_cnt != max_cnt)) begin",
        replace="          end else if (s_now == cur_samp) begin",
        formal_proof="proof4b_la_rle_flush_8ch_unbounded",
    ),
    MutantSpec(
        id="LA_MODE4CH_MAX",
        module="braavos_v02_la_fuzzer.v",
        category="rle_la",
        description="Truncate 4-ch 12-bit max_cnt to 8-bit 0x0FF",
        find="  wire [11:0] max_cnt = la_mode_4ch ? 12'hFFF : 12'h0FF;",
        replace="  wire [11:0] max_cnt = 12'h0FF;",
        formal_proof="proof4c_la_rle_flush_4ch_unbounded",
    ),
    MutantSpec(
        id="LA_TRIG_PAT_INV",
        module="braavos_v02_la_fuzzer.v",
        category="rle_la",
        description="Invert LA pin-pattern trigger comparison (== 0 -> != 0)",
        find="  wire pat_match  = ((raw_samp ^ la_trig_val) & la_trig_mask) == 8'd0;",
        replace="  wire pat_match  = ((raw_samp ^ la_trig_val) & la_trig_mask) != 8'd0;",
    ),
    MutantSpec(
        id="LA_TRIG_CLC_OFF",
        module="braavos_v02_la_fuzzer.v",
        category="rle_la",
        description="Disable Pin-CLC/TCAM hardware trigger mux in LA",
        find="                        (la_trig_clc ? clc_tcam_event : pat_match)",
        replace="                        pat_match",
    ),
    MutantSpec(
        id="LA_FULL_NO_STOP",
        module="braavos_v02_la_fuzzer.v",
        category="rle_la",
        description="Disable SRAM 512-word full stop (writes past address 511 / overwrites SRAM!)",
        find="            if (la_wptr == 10'd511 && !la_wrap) begin",
        replace="            if (1'b0) begin",
        formal_proof="proof4d_la_sram511_stop_unbounded",
    ),
    MutantSpec(
        id="LA_WRAP_NO_RING",
        module="braavos_v02_la_fuzzer.v",
        category="rle_la",
        description="Break ring-buffer pointer wrap when la_wrap==1",
        find="              la_wptr  <= la_wrap ? {1'b0, la_wptr[8:0] + 9'd1} : (la_wptr + 10'd1);",
        replace="              la_wptr  <= (la_wptr + 10'd1);",
    ),
    MutantSpec(
        id="LA_STOP_NO_FLUSH",
        module="braavos_v02_la_fuzzer.v",
        category="rle_la",
        description="Skip flushing open RLE run on LA stop_cmd",
        find="        if (la_running && has_cur && (!la_full || la_wrap)) begin",
        replace="        if (1'b0) begin",
    ),
    MutantSpec(
        id="FUZZ_DLY_OFF1",
        module="braavos_v02_la_fuzzer.v",
        category="glitch_fuzzer",
        description="Off-by-one glitch fuzzer delay countdown (fuzz_dly - 1 -> fuzz_dly)",
        find="                fuzz_cnt      <= fuzz_dly - 24'd1;",
        replace="                fuzz_cnt      <= fuzz_dly;",
    ),
    MutantSpec(
        id="FUZZ_TMR_TRIG_OFF",
        module="braavos_v02_la_fuzzer.v",
        category="glitch_fuzzer",
        description="Disable 24-bit hardware timer-match trigger in Glitch Fuzzer",
        find="          if (timer_i == fuzz_dly) begin",
        replace="          if (1'b0) begin",
    ),
    MutantSpec(
        id="FUZZ_OP_INVERT_OFF",
        module="braavos_v02_la_fuzzer.v",
        category="glitch_fuzzer",
        description="Break FUZZ_INVERT polarity (passes non-inverted fe_uio_out)",
        find="        FUZZ_INVERT:  begin out_mux[fuzz_pin] = ~fe_uio_out[fuzz_pin]; oe_mux[fuzz_pin] = 1'b1; end",
        replace="        FUZZ_INVERT:  begin out_mux[fuzz_pin] =  fe_uio_out[fuzz_pin]; oe_mux[fuzz_pin] = 1'b1; end",
    ),
    MutantSpec(
        id="FUZZ_OP_FORCEZ_OFF",
        module="braavos_v02_la_fuzzer.v",
        category="glitch_fuzzer",
        description="Break FUZZ_FORCE_Z tri-state override (drives oe=1 instead of 0)",
        find="        FUZZ_FORCE_Z: begin                                          oe_mux[fuzz_pin] = 1'b0; end",
        replace="        FUZZ_FORCE_Z: begin                                          oe_mux[fuzz_pin] = 1'b1; end",
    ),

    # =========================================================================
    # braavos_v02_dpll.v (10 mutants)
    # =========================================================================
    MutantSpec(
        id="DPLL_PROP_NUDGE_OFF",
        module="braavos_v02_dpll.v",
        category="dpll_phase_loop",
        description="Disable proportional phase nudge on incoming signal edges",
        find="  wire [15:0] phase_delta = do_nudge ? nudge_step : eff_step_r;",
        replace="  wire [15:0] phase_delta = eff_step_r;",
    ),
    MutantSpec(
        id="DPLL_PROP_NUDGE_INV",
        module="braavos_v02_dpll.v",
        category="dpll_phase_loop",
        description="Invert proportional phase nudge sign (positive feedback diverges phase!)",
        find="  wire [15:0] nudge_step  = eff_step_r - prop_nudge;",
        replace="  wire [15:0] nudge_step  = eff_step_r + prop_nudge;",
    ),
    MutantSpec(
        id="DPLL_KI_TRIM_FREEZE",
        module="braavos_v02_dpll.v",
        category="dpll_freq_trim",
        description="Disconnect integral freq_trim from eff_step_r phase accumulator increment",
        find="      eff_step_r    <= cfg_step + trim_sext;",
        replace="      eff_step_r    <= cfg_step;",
    ),
    MutantSpec(
        id="DPLL_TRIM_SAT_POS_OFF",
        module="braavos_v02_dpll.v",
        category="dpll_freq_trim",
        description="Remove positive +511 10-bit saturation clamp on freq_trim (allows wrap to -512)",
        find="  wire [9:0]  trim_inc_sat = (trim_inc[10:9] == 2'b01) ? 10'h1FF : trim_inc[9:0];",
        replace="  wire [9:0]  trim_inc_sat = trim_inc[9:0];",
        formal_proof="proof8a_dpll_trim_sat_pos_unbounded",
    ),
    MutantSpec(
        id="DPLL_TRIM_SAT_NEG_OFF",
        module="braavos_v02_dpll.v",
        category="dpll_freq_trim",
        description="Remove negative -512 10-bit saturation clamp on freq_trim (allows wrap to +511)",
        find="  wire [9:0]  trim_dec_sat = (trim_dec[10:9] == 2'b10) ? 10'h200 : trim_dec[9:0];",
        replace="  wire [9:0]  trim_dec_sat = trim_dec[9:0];",
        formal_proof="proof8b_dpll_trim_sat_neg_unbounded",
    ),
    MutantSpec(
        id="DPLL_MANCH_WIN_OFF",
        module="braavos_v02_dpll.v",
        category="dpll_manchester",
        description="Disable Manchester +/-0x4000 mid-bit lock window (corrupts lock on boundary edges)",
        find="      case (cfg_win_cfg)\n        2'd2:    err_in_win = in_win_3000;\n        2'd3:    err_in_win = in_win_2000;\n        default: err_in_win = in_win_4000;\n      endcase",
        replace="      err_in_win = 1'b1;",
    ),
    MutantSpec(
        id="DPLL_MANCH_SAMP_PHASE",
        module="braavos_v02_dpll.v",
        category="dpll_manchester",
        description="Corrupt Manchester sample crossing phase (0x4000 -> 0x8000 bit boundary)",
        find="                    ? ((!(phase[15] ^ phase[14])) && (phase_next[15] ^ phase_next[14]))",
        replace="                    ? ((phase[15]    == 1'b0)  && (phase_next[15]    == 1'b1))",
    ),
    MutantSpec(
        id="DPLL_EDGE_FALL_POL",
        module="braavos_v02_dpll.v",
        category="dpll_edge_start",
        description="Invert edge_fall start-trigger polarity (falling -> rising edge)",
        find="  wire       edge_fall = prev_sig & ~sig_now;",
        replace="  wire       edge_fall = ~prev_sig & sig_now;",
    ),
    MutantSpec(
        id="DPLL_EOF_THRESH_OFF",
        module="braavos_v02_dpll.v",
        category="dpll_eof",
        description="Disable differential SE0/carrier-loss EOF detector",
        find="          if (cfg_diff_en && !diff_act) begin",
        replace="          if (1'b0) begin",
    ),
    MutantSpec(
        id="DPLL_Q_POP_PTR_FREEZE",
        module="braavos_v02_dpll.v",
        category="dpll_sample_queue",
        description="Freeze recovered bit queue read pointer q_rp on pop",
        find="        q_rp     <= q_rp + 2'd1;",
        replace="        q_rp     <= q_rp;",
    ),

    # =========================================================================
    # ext1_pin_glitch_filter.v (8 mutants)
    # =========================================================================
    MutantSpec(
        id="EXT1_BYPASS_FORCE_RAW",
        module="ext1_pin_glitch_filter.v",
        category="ext1_bypass",
        description="Force Ext 1 pin_out mux to always bypass filter (passes raw unfiltered pins)",
        find="      assign pin_out[g] = cfg_bypass[g] ? pin_in[g] : filt_q[g];",
        replace="      assign pin_out[g] = pin_in[g];",
    ),
    MutantSpec(
        id="EXT1_MAJ3_BYPASS",
        module="ext1_pin_glitch_filter.v",
        category="ext1_maj3",
        description="Bypass Majority-3 voter stage (stage_a ignores cfg_maj3_en)",
        find="      assign stage_a[g] = cfg_maj3_en[g] ? maj3_raw[g] : pin_in[g];",
        replace="      assign stage_a[g] = pin_in[g];",
    ),
    MutantSpec(
        id="EXT1_MAJ3_TERM_DROP",
        module="ext1_pin_glitch_filter.v",
        category="ext1_maj3",
        description="Drop (pin_in & sr2) product term from 3-tap majority voter",
        find="                           (pin_in[g] & sr2[g]);",
        replace="                           1'b0;",
    ),
    MutantSpec(
        id="EXT1_DEGL_THRESH_OFF",
        module="ext1_pin_glitch_filter.v",
        category="ext1_deglitch",
        description="Bypass symmetric deglitcher consecutive-sample threshold check",
        find="          end else if (degl_cnt[i] >= eff_th_m1[i]) begin",
        replace="          end else if (1'b1) begin",
    ),
    MutantSpec(
        id="EXT1_DEGL_CLAMP_OFF",
        module="ext1_pin_glitch_filter.v",
        category="ext1_deglitch",
        description="Remove <2 threshold clamp in deglitcher (thresh=0 underflows eff_th_m1 to 7)",
        find="      wire [2:0] eff_th_w = (cfg_thresh[g] < 3'd2) ? 3'd2 : cfg_thresh[g];",
        replace="      wire [2:0] eff_th_w = cfg_thresh[g];",
    ),
    MutantSpec(
        id="EXT1_RST_BYPASS_ZERO",
        module="ext1_pin_glitch_filter.v",
        category="ext1_reset",
        description="Reset cfg_bypass to 0 instead of all-1s (breaks zero-latency default after reset)",
        find="      cfg_bypass    <= {N_PINS{1'b1}};",
        replace="      cfg_bypass    <= {N_PINS{1'b0}};",
    ),
    MutantSpec(
        id="EXT1_GLITCH_CNT_FREEZE",
        module="ext1_pin_glitch_filter.v",
        category="ext1_diag",
        description="Freeze saturating rejected-glitch diagnostic counter",
        find="          glitch_cnt <= glitch_cnt + 16'd1;",
        replace="          glitch_cnt <= glitch_cnt;",
    ),
    MutantSpec(
        id="EXT1_GLITCH_W1C_OFF",
        module="ext1_pin_glitch_filter.v",
        category="ext1_diag",
        description="Break W1C clear on EXT1_GLITCH_FLG sticky register",
        find="          CSR_EXT1_GLITCH_FLG: glitch_sticky <= (glitch_sticky & ~csr_wdata[N_PINS-1:0]) | pin_glitch_det;",
        replace="          CSR_EXT1_GLITCH_FLG: glitch_sticky <= glitch_sticky | pin_glitch_det;",
    ),

    # =========================================================================
    # ext2_thread_xbar_dma.v (10 mutants)
    # =========================================================================
    MutantSpec(
        id="EXT2_XBAR_MASK_OFF",
        module="ext2_thread_xbar_dma.v",
        category="ext2_xbar",
        description="Zero out 4x4 crossbar source routing mask (blocks all inter-thread events)",
        find="      masked_src = eff_evt & xbar_route[j_comb*4 +: 4];",
        replace="      masked_src = 4'd0;",
    ),
    MutantSpec(
        id="EXT2_XBAR_W1C_OFF",
        module="ext2_thread_xbar_dma.v",
        category="ext2_xbar",
        description="Break W1C clear of doorbell_pend sticky flags in EXT2_XBAR_STAT",
        find="          CSR_EXT2_XBAR_STAT:  doorbell_pend <= (doorbell_pend & ~csr_wdata[3:0]) | xbar_hit;",
        replace="          CSR_EXT2_XBAR_STAT:  doorbell_pend <= doorbell_pend | xbar_hit;",
    ),
    MutantSpec(
        id="EXT2_XBAR_ACT_START_OFF",
        module="ext2_thread_xbar_dma.v",
        category="ext2_xbar",
        description="Disable EXT2_ACT_START direct thread-start pulse",
        find="            EXT2_ACT_START:    t_start_o[j_seq] <= 1'b1;",
        replace="            EXT2_ACT_START:    t_start_o[j_seq] <= 1'b0;",
    ),
    MutantSpec(
        id="EXT2_XBAR_ACT_TRAP_OFF",
        module="ext2_thread_xbar_dma.v",
        category="ext2_xbar",
        description="Disable EXT2_ACT_TRAP direct thread-trap pulse",
        find="            EXT2_ACT_TRAP:     t_trap_o[j_seq]  <= 1'b1;",
        replace="            EXT2_ACT_TRAP:     t_trap_o[j_seq]  <= 1'b0;",
    ),
    MutantSpec(
        id="EXT2_XBAR_DMA_KICK_OFF",
        module="ext2_thread_xbar_dma.v",
        category="ext2_xbar",
        description="Disable EXT2_ACT_WAKE_DMA autonomous DMA trigger kick",
        find="        if (xbar_action[j_comb*2 +: 2] == EXT2_ACT_WAKE_DMA)\n          xbar_dma_kick_c = 1'b1;",
        replace="        if (1'b0)\n          xbar_dma_kick_c = 1'b1;",
    ),
    MutantSpec(
        id="EXT2_DMA_RR_STUCK_CH0",
        module="ext2_thread_xbar_dma.v",
        category="ext2_dma_arb",
        description="Starve DMA CH1 in shared SRAM arbiter (grant_ch1 forced to 0)",
        find="  wire grant_ch1 = ch1_elig && (!ch0_elig || rr_prio);",
        replace="  wire grant_ch1 = 1'b0;",
    ),
    MutantSpec(
        id="EXT2_DMA_TX_ADDR_FREEZE",
        module="ext2_thread_xbar_dma.v",
        category="ext2_dma_tx",
        description="Freeze SRAM->TX DMA address pointer increment",
        find="          if (do_issue_rd) begin\n            if (!dma_wrap && (dma_cur_addr == 9'h1FF)) begin\n              dma_cur_addr <= 9'h1FF;\n              addr_sat     <= 1'b1;\n            end else begin\n              dma_cur_addr <= dma_cur_addr + 9'd1;\n            end",
        replace="          if (do_issue_rd) begin\n            dma_cur_addr <= dma_cur_addr;",
    ),
    MutantSpec(
        id="EXT2_DMA_RX_ADDR_FREEZE",
        module="ext2_thread_xbar_dma.v",
        category="ext2_dma_rx",
        description="Freeze RX->SRAM DMA address pointer increment",
        find="          if (do_rx_to_sram) begin\n            if (!dma_wrap && (dma_cur_addr == 9'h1FF)) begin\n              dma_cur_addr <= 9'h1FF;\n              addr_sat     <= 1'b1;\n            end else begin\n              dma_cur_addr <= dma_cur_addr + 9'd1;\n            end",
        replace="          if (do_rx_to_sram) begin\n            dma_cur_addr <= dma_cur_addr;",
    ),
    MutantSpec(
        id="EXT2_DMA_REM_NO_DEC",
        module="ext2_thread_xbar_dma.v",
        category="ext2_dma_rx",
        description="Freeze RX->SRAM remaining word counter decrement (never finishes burst)",
        find="              dma_issue_rem  <= dma_issue_rem - 10'd1;",
        replace="              dma_issue_rem  <= dma_issue_rem;",
        formal_proof="proof9a_ext2_dma_bounds_cons_bmc8",
    ),
    MutantSpec(
        id="EXT2_DMA_DONE_FLAG_OFF",
        module="ext2_thread_xbar_dma.v",
        category="ext2_dma_tx",
        description="Suppress TX DMA completion dma_done flag & IRQ pulse",
        find="            dma_done       <= 1'b1;\n            dma_done_irq_o <= 1'b1;",
        replace="            dma_done       <= 1'b0;\n            dma_done_irq_o <= 1'b0;",
    ),

    # =========================================================================
    # ext3_tcam_auto_fuzzer.v (8 mutants)
    # =========================================================================
    MutantSpec(
        id="EXT3_TRIG_MASK_OFF",
        module="ext3_tcam_auto_fuzzer.v",
        category="ext3_trigger",
        description="Zero out Ext 3 hardware trigger source mask (blocks TCAM/CLC triggers)",
        find="  wire [9:0] masked_trig = trig_vec & cfg_trig_mask;",
        replace="  wire [9:0] masked_trig = 10'd0;",
    ),
    MutantSpec(
        id="EXT3_TRIG_ALL_MODE_OFF",
        module="ext3_tcam_auto_fuzzer.v",
        category="ext3_trigger",
        description="Disable AND match-all trigger mode (falls back to OR match-any)",
        find="                           (cfg_trig_all ? (masked_trig == cfg_trig_mask)",
        replace="                           (1'b0         ? (masked_trig == cfg_trig_mask)",
    ),
    MutantSpec(
        id="EXT3_DELAY_OFF1",
        module="ext3_tcam_auto_fuzzer.v",
        category="ext3_timing",
        description="Off-by-one delay counter initialization (cfg_delay - 1 -> cfg_delay)",
        find="              dly_cnt <= cfg_delay - 16'd1;",
        replace="              dly_cnt <= cfg_delay;",
    ),
    MutantSpec(
        id="EXT3_BITFLIP_POL_OFF",
        module="ext3_tcam_auto_fuzzer.v",
        category="ext3_fault_mode",
        description="Break EXT3_FMODE_BITFLIP inversion (passes non-inverted pin value)",
        find="              top_uio_out[k] = fe_uio_oe[k] ? ~fe_uio_out[k] : ~uio_obs[k];",
        replace="              top_uio_out[k] = fe_uio_oe[k] ?  fe_uio_out[k] :  uio_obs[k];",
    ),
    MutantSpec(
        id="EXT3_FORCE_Z_OE_OFF",
        module="ext3_tcam_auto_fuzzer.v",
        category="ext3_fault_mode",
        description="Break EXT3_FMODE_FORCE_Z tri-state override (drives oe=1 instead of 0)",
        find="            EXT3_FMODE_FORCE_Z: begin\n              top_uio_oe[k]  = 1'b0;",
        replace="            EXT3_FMODE_FORCE_Z: begin\n              top_uio_oe[k]  = 1'b1;",
        formal_proof="proof10a_ext3_od_safety_unbounded",
    ),
    MutantSpec(
        id="EXT3_STRETCH_SYNC_OFF",
        module="ext3_tcam_auto_fuzzer.v",
        category="ext3_clk_stretch",
        description="Disable stretch_sync SCL-low synchronization (glitches high SCL phase)",
        find="  wire need_sync        = (cfg_fault_mode == EXT3_FMODE_CLK_STRETCH) && cfg_stretch_sync;",
        replace="  wire need_sync        = 1'b0;",
        formal_proof="proof10c_ext3_stretch_sync_unbounded",
    ),
    MutantSpec(
        id="EXT3_LA_TRIG_FAULT_OFF",
        module="ext3_tcam_auto_fuzzer.v",
        category="ext3_la_trig",
        description="Disable simultaneous RLE LA trigger pulse on delayed fault start",
        find="            end else begin\n              state   <= ST_ACTIVE;\n              rem_cnt <= eff_width;\n              if ((cfg_la_trig_mode == EXT3_LATRIG_ON_FAULT) || (cfg_la_trig_mode == EXT3_LATRIG_BOTH))\n                la_trig_o <= 1'b1;",
        replace="            end else begin\n              state   <= ST_ACTIVE;\n              rem_cnt <= eff_width;\n              if (1'b0)\n                la_trig_o <= 1'b1;",
    ),
    MutantSpec(
        id="EXT3_REARM_MAXSHOTS_OFF",
        module="ext3_tcam_auto_fuzzer.v",
        category="ext3_rearm",
        description="Disable auto_rearm multi-shot re-arming logic",
        find="  wire can_rearm        = cfg_auto_rearm &&\n                          ((cfg_max_shots == 8'd0) || (next_shots < cfg_max_shots));",
        replace="  wire can_rearm        = 1'b0;",
    ),

    # =========================================================================
    # braavos_pair.v (8 mutants)
    # =========================================================================
    MutantSpec(
        id="PAIR_EN_GATE_OFF",
        module="braavos_pair.v",
        category="pair_control",
        description="Bypass enabled gate on paired lockstep comparator",
        find="    end else if (enabled && (fault == 2'd0)) begin",
        replace="    end else if (fault == 2'd0) begin",
        formal_proof="proof11b_pair_first_fault_freeze_unbounded",
    ),
    MutantSpec(
        id="PAIR_FAULT_NO_FREEZE",
        module="braavos_pair.v",
        category="pair_fault_latch",
        description="Remove fault==0 freeze guard (allows later events to overwrite first divergence!)",
        find="    end else if (enabled && (fault == 2'd0)) begin",
        replace="    end else if (enabled) begin",
        formal_proof="proof11b_pair_first_fault_freeze_unbounded",
    ),
    MutantSpec(
        id="PAIR_SAME_TID_OFF",
        module="braavos_pair.v",
        category="pair_fault_detect",
        description="Disable Fault 2 same-thread overrun check (accepts duplicate lane words as pair)",
        find="          if (event_valid[1] == first_tid)",
        replace="          if (1'b0)",
        formal_proof="proof11b_pair_first_fault_freeze_unbounded",
    ),
    MutantSpec(
        id="PAIR_DATA_CMP_INV",
        module="braavos_pair.v",
        category="pair_fault_detect",
        description="Invert paired lane word mismatch comparison (!= -> ==)",
        find="          else if (event_word != first_word)",
        replace="          else if (event_word == first_word)",
        formal_proof="proof11b_pair_first_fault_freeze_unbounded",
    ),
    MutantSpec(
        id="PAIR_COUNT_NO_SAT",
        module="braavos_pair.v",
        category="pair_counter",
        description="Remove 16-bit saturation clamp on count (wraps 0xFFFF -> 0x0000)",
        find="          else if (!(&count))",
        replace="          else if (1'b1)",
        formal_proof="proof11a_pair_count_sat_unbounded",
    ),
    MutantSpec(
        id="PAIR_COUNT_NO_INC",
        module="braavos_pair.v",
        category="pair_counter",
        description="Freeze matched-pair counter increment",
        find="            count <= count + 16'd1;",
        replace="            count <= count;",
    ),
    MutantSpec(
        id="PAIR_DEADLINE_OFF1",
        module="braavos_pair.v",
        category="pair_window",
        description="Off-by-one skew window deadline check (age == window -> age > window)",
        find="        if (age == window) begin",
        replace="        if (age > window) begin",
        formal_proof="proof11c_pair_contract_bmc16",
    ),
    MutantSpec(
        id="PAIR_CFG_NO_CLR",
        module="braavos_pair.v",
        category="pair_control",
        description="Skip clearing latched fault & count on PAIR_CTRL reconfiguration",
        find="      fault       <= 2'd0;\n      count       <= 16'd0;",
        replace="      fault       <= rst ? 2'd0 : fault;\n      count       <= rst ? 16'd0 : count;",
    ),

    # =========================================================================
    # v0.4-exp Targeted Upgrade Mutants (4 mutants)
    # =========================================================================
    MutantSpec(
        id="V04_EXT2_TX_RR_REGRESS",
        module="ext2_thread_xbar_dma.v",
        category="v04_dma_tx_rr",
        description="Regress fair RR TX push arbiter back to static CH0-starves-CH1 (FINDING-1)",
        find="  wire tx_grant_ch1 = ch1_tx_want && (!ch0_tx_want || tx_rr_last);",
        replace="  wire tx_grant_ch1 = ch1_tx_want && !ch0_tx_want;",
        extra_suite="test_v04_upgrades",
    ),
    MutantSpec(
        id="V04_EXT1_C12_W1C_DROP",
        module="ext1_pin_glitch_filter.v",
        category="v04_c12_w1c",
        description="Regress C12 same-cycle glitch preservation on EXT1_GLITCH_FLG W1C write",
        find="          CSR_EXT1_GLITCH_FLG: glitch_sticky <= (glitch_sticky & ~csr_wdata[N_PINS-1:0]) | pin_glitch_det;",
        replace="          CSR_EXT1_GLITCH_FLG: glitch_sticky <= glitch_sticky & ~csr_wdata[N_PINS-1:0];",
        extra_suite="test_v04_upgrades",
    ),
    MutantSpec(
        id="V04_EXT2_TXN_UNDO_OFF",
        module="ext2_thread_xbar_dma.v",
        category="v04_dma_txn",
        description="Disable 1-cycle transactional TXN_UNDO rollback on Ext 2 DMA",
        find="  wire       csr_txn_undo      = reg_we && (reg_off == 3'd0) && csr_wdata[10];",
        replace="  wire       csr_txn_undo      = 1'b0;",
        extra_suite="test_v04_txn_packet_filter",
    ),
    MutantSpec(
        id="V04_TOP_DMA_PREFETCH_HOLDOFF_OFF",
        module="braavos_v02_top.v",
        category="v04_dma_prefetch",
        description="Disable DMA-aware SRAM #3 holdoff on Byte Engine speculative prefetch (starves P3_ADMIT)",
        find="  wire        dma_sram3_busy = (dma_sram3_holdoff != 4'd0);",
        replace="  wire        dma_sram3_busy = 1'b0;",
        extra_suite="test_rtc_admission_rtl",
    ),
    MutantSpec(
        id="V04_EXT2_TXN_RESUME_OFF",
        module="ext2_thread_xbar_dma.v",
        category="v04_dma_txn_resume",
        description="Disable mid-stream TXN_RESUME (CTRL[11]) so resumed starts overwrite from base_addr",
        find="  wire       csr_txn_resume    = reg_we && (reg_off == 3'd0) && csr_wdata[11];",
        replace="  wire       csr_txn_resume    = 1'b0;",
        extra_suite="test_v04_txn_packet_filter",
    ),
    MutantSpec(
        id="V04_EXT2_TXN_UNDO_FLUSH_OFF",
        module="ext2_thread_xbar_dma.v",
        category="v04_dma_txn_flush",
        description="Disable 1-cycle synchronous RX/TX FIFO flush on TXN_UNDO (leaks stale FIFO words)",
        find="    if (do_txn_undo) begin\n      if (dma_dir)\n        rxf_flush_o[dma_tid] = 1'b1;",
        replace="    if (1'b0) begin\n      if (dma_dir)\n        rxf_flush_o[dma_tid] = 1'b1;",
        extra_suite="test_v04_txn_packet_filter",
    ),
    MutantSpec(
        id="V04_EXT2_TX_HOLD_TXF_CNT_OFF",
        module="ext2_thread_xbar_dma.v",
        category="v04_dma_tx_hold_rewind",
        description="Ignore queued TX FIFO occupancy (txf_cnt_i) on TX-direction TXN_HOLD (loses pre-HOLD words on TXN_UNDO)",
        find="  wire [2:0] hold_eff_tx_q     = (!dma_dir) ?\n                                 (({7'd0, sel_txf_cnt} > dma_words_done) ? dma_words_done[2:0] : sel_txf_cnt) :\n                                 3'd0;",
        replace="  wire [2:0] hold_eff_tx_q     = 3'd0;",
        extra_suite="test_v04_txn_packet_filter",
    ),
    MutantSpec(
        id="V04_EXT2_ACTIVE_RESUME_GUARD_OFF",
        module="ext2_thread_xbar_dma.v",
        category="v04_dma_active_resume_guard",
        description="Remove active-channel START|TXN_RESUME guard (clobbers in-flight skid/read when written mid-burst)",
        find="  wire       ignore_act_resume = csr_dma_start && is_resume_start && dma_busy && !do_txn_undo;",
        replace="  wire       ignore_act_resume = 1'b0;",
        extra_suite="test_v04_txn_packet_filter",
    ),
    MutantSpec(
        id="V04_EXT2_NOWRAP_TOP_HOLD_OFF",
        module="ext2_thread_xbar_dma.v",
        category="v04_dma_nowrap_top_hold",
        description="Regress wrap==0 hold_chk_addr back to dma_base + hold_chk_wdone (corrupted by mid-burst dma_base overwrite)",
        find="  wire [8:0] hold_chk_addr     = dma_wrap ? (dma_cur_addr - {5'd0, hold_tx_rewind})\n                                          : (hold_nowrap_sub[9] ? 9'h1FF : hold_nowrap_sub[8:0]);",
        replace="  wire [9:0] hold_mut_sum      = {1'b0, dma_base} + hold_chk_wdone;\n  wire [8:0] hold_chk_addr     = dma_wrap ? (dma_cur_addr - {5'd0, hold_tx_rewind})\n                                          : (hold_mut_sum[9] ? 9'h1FF : hold_mut_sum[8:0]);",
        extra_suite="test_v04_txn_packet_filter",
    ),
    MutantSpec(
        id="V04_EXT2_BUSY_START_UNDO_GUARD_OFF",
        module="ext2_thread_xbar_dma.v",
        category="v04_dma_busy_start_undo_guard",
        description="Regress ignore_act_resume to check csr_txn_resume only (drops TX words on busy START|TXN_UNDO with !txn_held)",
        find="  wire       ignore_act_resume = csr_dma_start && is_resume_start && dma_busy && !do_txn_undo;",
        replace="  wire       ignore_act_resume = csr_dma_start && csr_txn_resume && dma_busy && !do_txn_undo;",
        extra_suite="test_v04_txn_packet_filter",
    ),
    MutantSpec(
        id="V04_EXT2_BUSY_RESUME_HOLD_DROP",
        module="ext2_thread_xbar_dma.v",
        category="v04_dma_busy_resume_hold",
        description="Drop orthogonal TXN_HOLD snapshot when active-channel START|TXN_RESUME|TXN_HOLD triggers ignore_act_resume",
        find="              end else if (csr_txn_hold) begin\n                // Active-channel resume ignored, but honor orthogonal TXN_HOLD snapshot cleanly",
        replace="              end else if (1'b0) begin\n                // Active-channel resume ignored, but honor orthogonal TXN_HOLD snapshot cleanly",
        extra_suite="test_v04_txn_packet_filter",
    ),
    MutantSpec(
        id="V04_EXT2_ADDR_SAT_OFF",
        module="ext2_thread_xbar_dma.v",
        category="v04_dma_addr_sat",
        description="Disable 1-FF addr_sat saturation bit in unsat_addr (off-by-1 TXN_HOLD rewind on wrap==0 top-of-SRAM 0x1FF)",
        find="  wire [9:0] unsat_addr        = addr_sat ? 10'd512 : {1'b0, dma_cur_addr};",
        replace="  wire [9:0] unsat_addr        = {1'b0, dma_cur_addr};",
        extra_suite="test_v04_txn_packet_filter",
    ),

    # =========================================================================
    # v0.4.1 Hardware Safety, Diagnostics & Strict-Decode Mutants (10 mutants)
    # =========================================================================
    MutantSpec(
        id="V041_TOP_PIN_OD_CLAMP_OFF",
        module="braavos_v02_top.v",
        category="v041_postmux_od_clamp",
        description="Remove hard post-mux pin_od_mask output clamp (allows TCAM/LA/Ext3 push-pull HIGH on OD-masked pins)",
        find="      assign uio_out[god] = pin_od_mask[god] ? 1'b0 : final_uio_out[god];",
        replace="      assign uio_out[god] = final_uio_out[god];",
        formal_proof="proof1f_od_postmux_top_unbounded",
        extra_suite="test_v041_rtl_safety",
    ),
    MutantSpec(
        id="V041_CORE_TX_FLUSH_PRIO_OFF",
        module="braavos_v02_barrel_core.v",
        category="v041_tx_flush_prio",
        description="Remove consumer-side txf_flush_i priority over TX_PULL/FLOW_PULL_WAIT (allows stale head latch on TXN_UNDO)",
        find="  wire [3:0]  eff_txf_empty = txf_empty | txf_flush_i;",
        replace="  wire [3:0]  eff_txf_empty = txf_empty;",
        extra_suite="test_v041_rtl_safety",
    ),
    MutantSpec(
        id="V041_TOP_BE_RST_DRAIN_OFF",
        module="braavos_v02_top.v",
        category="v041_be_rst_drain",
        description="Remove hardware-safe be_rst_req read-pipe drain (allows stale rd_by_be to leak across 1-cycle BE soft-reset)",
        find=(
            "      rd1         <= (be_rst_req && b_by_be) ? 1'b0 : (b_req & ~b_we);\n"
            "      rd2         <= ((be_rst_req || be_rst_now) && rd_by_be1) ? 1'b0 : rd1;\n"
            "      rd_by_be1   <= be_rst_req ? 1'b0 : b_by_be;\n"
            "      rd_by_be2   <= (be_rst_req || be_rst_now) ? 1'b0 : rd_by_be1;"
        ),
        replace=(
            "      rd1         <= b_req & ~b_we;\n"
            "      rd2         <= rd1;\n"
            "      rd_by_be1   <= b_by_be;\n"
            "      rd_by_be2   <= rd_by_be1;"
        ),
        extra_suite="test_v041_rtl_safety",
    ),
    MutantSpec(
        id="V041_EXT2_NOWRAP_CLAMP_OFF",
        module="ext2_thread_xbar_dma.v",
        category="v041_dma_nowrap_clamp",
        description="Disable hardware wrap=0 in-bounds eff_len clamp (allows raw-CSR base+len>512 overshoot)",
        find="  wire [9:0] eff_len           = nowrap_ovf ? max_nowrap_len : raw_eff_len;",
        replace="  wire [9:0] eff_len           = raw_eff_len;",
        extra_suite="test_v041_rtl_safety",
    ),
    MutantSpec(
        id="V041_EXT2_PAIR_RX_REJECT_OFF",
        module="ext2_thread_xbar_dma.v",
        category="v041_dma_pair_reject",
        description="Disable hardware pair_mode RX-DMA rejection for tid in {0,1}",
        find="  wire       pair_rx_conflict  = pair_mode_i && req_dir && !req_tid[1];",
        replace="  wire       pair_rx_conflict  = 1'b0;",
        extra_suite="test_v041_rtl_safety",
    ),
    MutantSpec(
        id="V041_EXT2_PEER_CONFLICT_OFF",
        module="ext2_thread_xbar_dma.v",
        category="v041_dma_peer_reject",
        description="Disable hardware dual-channel same-(tid, dir) DMA conflict rejection",
        find="  wire       peer_conflict     = peer_active_i && (req_dir == peer_dir_i) && (req_tid == peer_tid_i);",
        replace="  wire       peer_conflict     = 1'b0;",
        extra_suite="test_v041_rtl_safety",
    ),
    MutantSpec(
        id="V041_TOP_DROP_W1C_RACE_OFF",
        module="braavos_v02_top.v",
        category="v041_fifo_drop_stat",
        description="Break race-free W1C on CSR_FIFO_DROP_STAT (loses same-cycle drop events on W1C clear)",
        find="        fifo_drop_stat <= (fifo_drop_stat & ~b_wdata[11:0]) | fifo_drop_events;",
        replace="        fifo_drop_stat <= (fifo_drop_stat & ~b_wdata[11:0]);",
        extra_suite="test_v041_rtl_safety",
    ),
    MutantSpec(
        id="V041_FE_TMR_ATOMIC_SNAP_OFF",
        module="braavos_v02_pin_fe.v",
        category="v041_atomic_tmr_snap",
        description="Disable atomic TMR_HI read-latching snapshot (allows 24-bit timestamp tearing across rollover)",
        find="      csr_rdata = {8'd0, tmr_snap_valid ? tmr_hi_snap : timer[23:16]};",
        replace="      csr_rdata = {8'd0, timer[23:16]};",
        extra_suite="test_v041_rtl_safety",
    ),
    MutantSpec(
        id="V041_LA_WRAPPED_FLAG_OFF",
        module="braavos_v02_la_fuzzer.v",
        category="v041_la_wrapped",
        description="Hide sticky la_wrapped flag in CSR_LA_STAT[15] (prevents chronological wrap rotation)",
        find="        csr_rdata = {la_wrapped, 1'b0, la_done, la_full, la_running, la_armed, la_wptr};",
        replace="        csr_rdata = {2'd0, la_done, la_full, la_running, la_armed, la_wptr};",
        extra_suite="test_v041_rtl_safety",
    ),
    MutantSpec(
        id="V041_TOP_STRICT_DECODE_OFF",
        module="braavos_v02_top.v",
        category="v041_strict_bus_decode",
        description="Relax CSR window decode back to b_addr[15:12]==4'h8 (re-introduces undocumented 0x8200..0x8FFF aliases)",
        find="  wire sel_csr     = (b_addr[15:9]  == 7'b1000_000);",
        replace="  wire sel_csr     = (b_addr[15:12] == 4'h8);",
        extra_suite="test_v041_rtl_safety",
    ),
]


def apply_mutant(rtl_dir: Path, m: MutantSpec) -> None:
    target = rtl_dir / m.module
    text = target.read_text(encoding="utf-8")
    count = text.count(m.find)
    if count < m.occurrence:
        raise ValueError(f"Mutant {m.id}: pattern not found (count={count}) in {m.module}")
    if m.occurrence == 1 and count != 1:
        raise ValueError(f"Mutant {m.id}: pattern matched {count} times (ambiguous!) in {m.module}")
    idx = -1
    for _ in range(m.occurrence):
        idx = text.find(m.find, idx + 1)
    mutated = text[:idx] + m.replace + text[idx + len(m.find):]
    target.write_text(mutated, encoding="utf-8")


def parse_cocotb_xml(xml_path: Path) -> Tuple[int, int, List[str]]:
    if not xml_path.exists():
        return 0, 1, ["missing_results_xml"]
    tree = ET.parse(xml_path)
    root = tree.getroot()
    total = 0
    failed_names: List[str] = []
    for tc in root.iter("testcase"):
        total += 1
        if tc.find("failure") is not None or tc.find("error") is not None:
            failed_names.append(tc.attrib.get("name", "unknown"))
    return total, len(failed_names), failed_names


def _cocotb_cfg() -> Tuple[str, str, str, str]:
    cc = lambda *a: subprocess.check_output(["python3", "-m", "cocotb_tools.config", *a], text=True).strip()
    return (
        cc("--lib-entry", "vpi", "icarus"),
        cc("--libpython"),
        cc("--pygpi-entry-point"),
        cc("--python-bin"),
    )


def run_cocotb_suite(
    rtl_dir: Path,
    v01_src: Path,
    sram_dir: Path,
    tb_v: Path,
    test_module: str,
    py_paths: List[Path],
    work_dir: Path,
    cc_info: Tuple[str, str, str, str],
    timeout_s: int = 45,
) -> Dict[str, object]:
    vpi_entry, libpython, pygpi_ep, pybin = cc_info
    vvp_path = work_dir / "sim_mut.vvp"
    if not vvp_path.exists():
        sources = [
            sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            v01_src / "braavos_host_spi.v",
            v01_src / "braavos_fifo.v",
            v01_src / "braavos_crc.v",
            v01_src / "braavos_byte_engine.v",
            rtl_dir / "braavos_v02_barrel_core.v",
            rtl_dir / "braavos_v02_pin_fe.v",
            rtl_dir / "braavos_v02_la_fuzzer.v",
            rtl_dir / "braavos_v02_dpll.v",
            rtl_dir / "ext1_pin_glitch_filter.v",
            rtl_dir / "ext2_thread_xbar_dma.v",
            rtl_dir / "ext3_tcam_auto_fuzzer.v",
            rtl_dir / "braavos_pair.v",
            rtl_dir / "braavos_v02_top.v",
            tb_v,
        ]
        cp = subprocess.run(
            [
                "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
                f"-I{rtl_dir}", "-s", "tb_v02",
                "-o", str(vvp_path),
                *[str(s) for s in sources],
            ],
            capture_output=True, text=True,
        )
        if cp.returncode != 0:
            return {"status": "ERROR", "failed_tests": [], "detail": f"compile error: {cp.stderr[-300:]}"}

    xml_path = work_dir / f"results_{test_module}.xml"
    env = os.environ.copy()
    env["PYGPI_PYTHON_BIN"] = pybin
    env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
    env["COCOTB_TEST_MODULES"] = test_module
    env["COCOTB_TOPLEVEL"] = "tb_v02"
    env["COCOTB_RESULTS_FILE"] = str(xml_path)
    env["COCOTB_LOG_LEVEL"] = "ERROR"
    env["WAVES"] = "0"
    env["PYTHONPATH"] = ":".join([str(p) for p in py_paths]) + ":" + env.get("PYTHONPATH", "")

    try:
        rp = subprocess.run(
            ["vvp", "-m", vpi_entry, str(vvp_path)],
            cwd=work_dir, env=env, capture_output=True, text=True, timeout=timeout_s,
        )
    except subprocess.TimeoutExpired:
        return {"status": "KILLED", "kill_reason": "timeout", "failed_tests": ["TIMEOUT"]}

    total, n_fail, failed = parse_cocotb_xml(xml_path)
    if total == 0:
        return {"status": "ERROR", "failed_tests": [], "detail": f"0 tests ran (rc={rp.returncode})"}
    if n_fail > 0:
        return {"status": "KILLED", "kill_reason": "assertion", "failed_tests": failed}
    return {"status": "SURVIVED", "kill_reason": "", "failed_tests": []}


def evaluate_mutant_worker(args_tuple) -> Dict[str, object]:
    m, v02_rtl, v01_src, sram_dir, tb_v, v02_test_dir, verif_dir, sw_dir, spec_dir, cc_info, run_stage2 = args_tuple
    t0 = time.monotonic()
    tmp_dir = Path(tempfile.mkdtemp(prefix=f"mut_v02_{m.id}_"))
    try:
        mut_rtl = tmp_dir / "rtl"
        shutil.copytree(v02_rtl, mut_rtl)
        apply_mutant(mut_rtl, m)

        # Stage 1: Baseline `v02/test/test_v02.py`
        b_res = run_cocotb_suite(
            rtl_dir=mut_rtl, v01_src=v01_src, sram_dir=sram_dir, tb_v=tb_v,
            test_module="test_v02",
            py_paths=[v02_test_dir, sw_dir, spec_dir],
            work_dir=tmp_dir, cc_info=cc_info, timeout_s=45,
        )

        killers: List[str] = []
        stage2_detail: Dict[str, object] = {}
        if b_res["status"] == "KILLED":
            killers.append(f"baseline:test_v02({','.join(b_res['failed_tests'][:2])})")

        # Stage 2: Run full verification stack on all baseline survivors
        if run_stage2 and b_res["status"] == "SURVIVED":
            # 2a. Targeted regression killer suite (`test_v02_mutkill.py`)
            mk_res = run_cocotb_suite(
                rtl_dir=mut_rtl, v01_src=v01_src, sram_dir=sram_dir, tb_v=tb_v,
                test_module="test_v02_mutkill",
                py_paths=[verif_dir, sw_dir, spec_dir],
                work_dir=tmp_dir, cc_info=cc_info, timeout_s=50,
            )
            stage2_detail["mutkill"] = mk_res
            if mk_res["status"] == "KILLED":
                killers.append(f"mutkill:test_v02_mutkill({','.join(mk_res['failed_tests'][:2])})")

            # 2b. Multi-thread differential fuzzer (`fuzz_v02_barrel.py`) for barrel_core & pin_fe mutants
            if m.module in ("braavos_v02_barrel_core.v", "braavos_v02_pin_fe.v"):
                f_json = tmp_dir / "fuzz.json"
                fp = subprocess.run(
                    [
                        sys.executable, str(verif_dir / "fuzz_v02_barrel.py"),
                        "--v02-rtl", str(mut_rtl),
                        "--v01-src", str(v01_src),
                        "--sram-dir", str(sram_dir),
                        "--programs", "24",
                        "--cycles", "80",
                        "--seed", "202602",
                        "--json-out", str(f_json),
                    ],
                    capture_output=True, text=True, timeout=45,
                )
                fuzz_killed = (fp.returncode != 0)
                stage2_detail["fuzzer_killed"] = fuzz_killed
                if fuzz_killed:
                    killers.append("fuzzer:fuzz_v02_barrel")

            # 2c. Formal SAT proof check for formal-covered safety properties
            if m.formal_proof:
                fm_json = tmp_dir / "formal.json"
                fmp = subprocess.run(
                    [
                        sys.executable, str(verif_dir / "formal" / "run_formal_v02.py"),
                        "--v02-rtl", str(mut_rtl),
                        "--v01-src", str(v01_src),
                        "--only", m.formal_proof,
                        "--json-out", str(fm_json),
                    ],
                    capture_output=True, text=True, timeout=60,
                )
                formal_killed = (fmp.returncode != 0)
                stage2_detail["formal_killed"] = formal_killed
                if formal_killed:
                    killers.append(f"formal:{m.formal_proof}")

            # 2d. Targeted v0.4 upgrade / RTC cocotb suite check
            if m.extra_suite and not killers:
                repo_root = v02_test_dir.parent.parent
                extra_paths = [
                    v02_test_dir,
                    verif_dir,
                    v02_test_dir.parent / "compiler",
                    sw_dir,
                    spec_dir,
                    repo_root / "sw",
                    repo_root,
                ]
                ex_res = run_cocotb_suite(
                    rtl_dir=mut_rtl, v01_src=v01_src, sram_dir=sram_dir, tb_v=tb_v,
                    test_module=m.extra_suite,
                    py_paths=extra_paths,
                    work_dir=tmp_dir, cc_info=cc_info, timeout_s=90,
                )
                stage2_detail["extra_suite"] = ex_res
                if ex_res["status"] == "KILLED":
                    killers.append(f"extra:{m.extra_suite}({','.join(ex_res['failed_tests'][:2])})")

        combined_status = "ERROR" if b_res["status"] == "ERROR" else ("KILLED" if killers else "SURVIVED")
        return {
            **asdict(m),
            "baseline_status": b_res["status"],
            "baseline_failed_tests": b_res.get("failed_tests", []),
            "combined_status": combined_status,
            "killers": killers,
            "stage2_detail": stage2_detail,
            "elapsed_s": round(time.monotonic() - t0, 2),
        }
    except Exception as exc:
        return {
            **asdict(m),
            "baseline_status": "ERROR",
            "baseline_failed_tests": [],
            "combined_status": "ERROR",
            "killers": [],
            "stage2_detail": {"error": str(exc)},
            "elapsed_s": round(time.monotonic() - t0, 2),
        }
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


ALL_MODULES = (
    "braavos_v02_barrel_core.v",
    "braavos_v02_pin_fe.v",
    "braavos_v02_la_fuzzer.v",
    "braavos_v02_dpll.v",
    "ext1_pin_glitch_filter.v",
    "ext2_thread_xbar_dma.v",
    "ext3_tcam_auto_fuzzer.v",
    "braavos_pair.v",
    "braavos_v02_top.v",
)


def render_markdown_report(res: Dict[str, object]) -> str:
    s = res["summary"]
    mod_list = ", ".join(f"`{m}`" for m in ALL_MODULES)
    lines: List[str] = [
        "# BRAAVOS v0.2 Hybrid — Full-Chip Parallel RTL Mutation-Testing Report",
        "",
        f"- **Target RTL:** `v02/rtl/` ({mod_list})",
        f"- **Total Mutants Evaluated:** **{s['total']}** (Errors: **{s['errors']}**)",
        f"- **Baseline v0.2 Mutation Score (`v02/test/test_v02.py` only):** **{s['baseline_score_pct']:.2f}%** (**{s['baseline_killed']} / {s['total']} KILLED**, **{s['baseline_survived']} SURVIVED**)",
        f"- **Combined Full-Chip Mutation Score (`test_v02` + `test_v02_mutkill` + `fuzz_v02_barrel` + `formal_sat`):** **{s['combined_score_pct']:.2f}%** (**{s['combined_killed']} / {s['total']} KILLED**, **{s['combined_survived']} SURVIVED**)",
        f"- **Score Lift:** **+{s['combined_score_pct'] - s['baseline_score_pct']:.2f} percentage points**",
        f"- **Wall-Clock Time ({res['workers']} parallel workers):** `{res['elapsed_s']}s`",
        "",
        "## Per-Module Mutation Score Breakdown",
        "",
        "| RTL Module | Mutants | Baseline Killed | Baseline Score | Combined Killed | Combined Score |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for mod, st in res["by_module"].items():
        lines.append(
            f"| `{mod}` | {st['total']} | {st['baseline_killed']} | {st['baseline_score_pct']:.1f}% "
            f"| {st['combined_killed']} | **{st['combined_score_pct']:.1f}%** |"
        )
    lines.append(
        f"| **OVERALL** | **{s['total']}** | **{s['baseline_killed']}** | **{s['baseline_score_pct']:.2f}%** "
        f"| **{s['combined_killed']}** | **{s['combined_score_pct']:.2f}%** |"
    )

    lines.extend([
        "",
        "## Per-Mutant Detailed Kill Matrix",
        "",
        "| # | Mutant ID | Module | Category | Baseline (`test_v02`) | Combined | Kill Attribution |",
        "|---:|---|---|---|---|---|---|",
    ])
    for idx, m in enumerate(res["mutants"], 1):
        ks = "; ".join(m["killers"]) if m["killers"] else "—"
        lines.append(
            f"| {idx} | `{m['id']}` | `{m['module']}` | `{m['category']}` "
            f"| {m['baseline_status']} | **{m['combined_status']}** | {ks} |"
        )

    lines.append("")
    return "\n".join(lines)


def main() -> int:
    verif_dir = Path(__file__).resolve().parent
    v02_dir = verif_dir.parent
    repo_root = v02_dir.parent

    ap = argparse.ArgumentParser(description="Parallel RTL mutation tester for BRAAVOS v0.2 Hybrid")
    ap.add_argument("--v02-rtl", type=Path, default=v02_dir / "rtl")
    ap.add_argument("--v01-src", type=Path, default=repo_root / "src")
    ap.add_argument("--sram-dir", type=Path, default=repo_root / "test" / "sram_model")
    ap.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 2))
    ap.add_argument("--baseline-only", action="store_true")
    ap.add_argument("--json-out", type=Path, default=verif_dir / "mutation_v02_results.json")
    ap.add_argument("--md-out", type=Path, default=None)
    ap.add_argument("--ckpt", type=Path, default=None, help="Optional checkpoint JSON to resume/save per-mutant results")
    args = ap.parse_args()

    t0 = time.monotonic()

    # Pre-validate all mutant find patterns uniquely match before spawning workers
    for m in MUTANTS:
        txt = (args.v02_rtl / m.module).read_text(encoding="utf-8")
        c = txt.count(m.find)
        if c != 1 and m.occurrence == 1:
            raise SystemExit(f"Pre-check failed for {m.id} in {m.module}: pattern matched {c} times!")
    print(f"[PRECHECK] All {len(MUTANTS)} mutant patterns uniquely matched in v02/rtl/.")

    cc_info = _cocotb_cfg()
    tb_v = v02_dir / "test" / "tb_v02.v"
    v02_test_dir = v02_dir / "test"
    sw_dir = v02_dir / "sw"
    spec_dir = v02_dir / "spec"

    results_map: Dict[str, Dict[str, object]] = {}
    if args.ckpt and args.ckpt.exists():
        loaded = json.loads(args.ckpt.read_text(encoding="utf-8"))
        valid_ids = {m.id for m in MUTANTS}
        results_map = {k: v for k, v in loaded.items() if k in valid_ids}
        print(f"[RESUME] Loaded {len(results_map)}/{len(MUTANTS)} completed mutants from {args.ckpt}")

    tasks = [
        (
            m, args.v02_rtl, args.v01_src, args.sram_dir, tb_v,
            v02_test_dir, verif_dir, sw_dir, spec_dir, cc_info, not args.baseline_only,
        )
        for m in MUTANTS
        if m.id not in results_map
    ]

    with concurrent.futures.ProcessPoolExecutor(max_workers=args.workers) as ex:
        futs = {ex.submit(evaluate_mutant_worker, t): t[0] for t in tasks}
        done_n = len(results_map)
        for fut in concurrent.futures.as_completed(futs):
            r = fut.result()
            results_map[r["id"]] = r
            if args.ckpt:
                args.ckpt.write_text(json.dumps(results_map), encoding="utf-8")
            done_n += 1
            print(
                f"[{done_n:02d}/{len(MUTANTS)}] {r['id']:<24s} "
                f"base={r['baseline_status']:<8s} -> comb={r['combined_status']:<8s} "
                f"({r['elapsed_s']}s) {', '.join(r['killers'][:2])}",
                flush=True,
            )

    ordered = [results_map[m.id] for m in MUTANTS]
    total = len(ordered)
    errors = sum(1 for r in ordered if r["combined_status"] == "ERROR")
    base_killed = sum(1 for r in ordered if r["baseline_status"] == "KILLED")
    base_surv = sum(1 for r in ordered if r["baseline_status"] == "SURVIVED")
    comb_killed = sum(1 for r in ordered if r["combined_status"] == "KILLED")
    comb_surv = sum(1 for r in ordered if r["combined_status"] == "SURVIVED")
    denom = max(1, total - errors)

    by_module: Dict[str, Dict[str, object]] = {}
    for mod in ALL_MODULES:
        ms = [r for r in ordered if r["module"] == mod]
        bk = sum(1 for r in ms if r["baseline_status"] == "KILLED")
        ck = sum(1 for r in ms if r["combined_status"] == "KILLED")
        by_module[mod] = {
            "total": len(ms),
            "baseline_killed": bk,
            "baseline_survived": len(ms) - bk,
            "baseline_score_pct": round(100.0 * bk / len(ms), 2) if ms else 0.0,
            "combined_killed": ck,
            "combined_survived": len(ms) - ck,
            "combined_score_pct": round(100.0 * ck / len(ms), 2) if ms else 0.0,
        }

    # Count distinct verification layer kills among baseline survivors
    mutkill_kills = sum(1 for r in ordered if any(k.startswith("mutkill:") for k in r["killers"]))
    fuzzer_kills = sum(1 for r in ordered if any(k.startswith("fuzzer:") for k in r["killers"]))
    formal_kills = sum(1 for r in ordered if any(k.startswith("formal:") for k in r["killers"]))

    elapsed = round(time.monotonic() - t0, 2)
    payload: Dict[str, object] = {
        "target": "BRAAVOS v0.3 Hybrid Full-Chip RTL (8 modules)",
        "workers": args.workers,
        "elapsed_s": elapsed,
        "summary": {
            "total": total,
            "errors": errors,
            "baseline_killed": base_killed,
            "baseline_survived": base_surv,
            "baseline_score_pct": round(100.0 * base_killed / denom, 2),
            "combined_killed": comb_killed,
            "combined_survived": comb_surv,
            "combined_score_pct": round(100.0 * comb_killed / denom, 2),
            "layer_kills_on_baseline_survivors": {
                "test_v02_mutkill": mutkill_kills,
                "fuzz_v02_barrel": fuzzer_kills,
                "formal_sat_v02": formal_kills,
            },
        },
        "by_module": by_module,
        "mutants": ordered,
    }

    args.json_out.parent.mkdir(parents=True, exist_ok=True)
    args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    if args.md_out is not None:
        args.md_out.write_text(render_markdown_report(payload), encoding="utf-8")

    print(
        f"\n=== BRAAVOS v0.2 FULL-CHIP MUTATION SCORE ===\n"
        f"Baseline (test_v02.py only): {base_killed}/{total} = {payload['summary']['baseline_score_pct']:.2f}%\n"
        f"Combined (Full-Chip Stack):  {comb_killed}/{total} = {payload['summary']['combined_score_pct']:.2f}%\n"
        f"Errors: {errors} | Wall time: {elapsed}s"
    )
    return 0 if (errors == 0 and payload["summary"]["combined_score_pct"] >= 95.0) else 1


if __name__ == "__main__":
    raise SystemExit(main())
