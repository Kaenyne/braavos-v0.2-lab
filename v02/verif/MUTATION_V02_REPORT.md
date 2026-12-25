# BRAAVOS v0.2 Hybrid — Parallel RTL Mutation-Testing Report

- **Target RTL:** `v02/rtl/` (`braavos_v02_barrel_core.v`, `braavos_v02_pin_fe.v`, `braavos_v02_la_fuzzer.v`)
- **Total Mutants Evaluated:** **40** (Errors: **0**)
- **Baseline v0.2 Mutation Score (`v02/test/test_v02.py` only):** **30.00%** (**12 / 40 KILLED**, **28 SURVIVED**)
- **Combined Wave 3B Mutation Score (`test_v02` + `test_v02_mutkill` + `fuzz_v02_barrel` + `formal_sat`):** **100.00%** (**40 / 40 KILLED**, **0 SURVIVED**)
- **Score Lift:** **+70.00 percentage points**
- **Wall-Clock Time (4 parallel workers):** `96.16s`

## Per-Module Mutation Score Breakdown

| RTL Module | Mutants | Baseline Killed | Baseline Score | Combined Killed | Combined Score |
|---|---:|---:|---:|---:|---:|
| `braavos_v02_barrel_core.v` | 16 | 6 | 37.5% | 16 | **100.0%** |
| `braavos_v02_pin_fe.v` | 12 | 3 | 25.0% | 12 | **100.0%** |
| `braavos_v02_la_fuzzer.v` | 12 | 3 | 25.0% | 12 | **100.0%** |
| **OVERALL** | **40** | **12** | **30.00%** | **40** | **100.00%** |

## Per-Mutant Detailed Kill Matrix

| # | Mutant ID | Module | Category | Baseline (`test_v02`) | Combined Wave 3B | Kill Attribution |
|---:|---|---|---|---|---|---|
| 1 | `CORE_TDM_WRAP_OFF` | `braavos_v02_barrel_core.v` | `tdm_wheel` | KILLED | **KILLED** | baseline:test_v02(test_02_10baset_full_duplex_3slot,test_06_turbo_60mhz_rpt_and_4thread_concurrency) |
| 2 | `CORE_TDM_SLOT4_MUX` | `braavos_v02_barrel_core.v` | `tdm_wheel` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk01_core_od_wheel_rpt_flow_arb); fuzzer:fuzz_v02_barrel |
| 3 | `CORE_OD_DRIVE_HIGH` | `braavos_v02_barrel_core.v` | `open_drain_guard` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk01_core_od_wheel_rpt_flow_arb); fuzzer:fuzz_v02_barrel; formal:proof1a_od_core_unbounded |
| 4 | `CORE_OD_OE_POL` | `braavos_v02_barrel_core.v` | `open_drain_guard` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk01_core_od_wheel_rpt_flow_arb); fuzzer:fuzz_v02_barrel |
| 5 | `CORE_RPT_FWD_OFF` | `braavos_v02_barrel_core.v` | `rpt_loop` | KILLED | **KILLED** | baseline:test_v02(test_06_turbo_60mhz_rpt_and_4thread_concurrency) |
| 6 | `CORE_RPT_CNT_OFF1` | `braavos_v02_barrel_core.v` | `rpt_loop` | KILLED | **KILLED** | baseline:test_v02(test_03_half_duplex_turnaround_and_pin_clc_trap,test_06_turbo_60mhz_rpt_and_4thread_concurrency) |
| 7 | `CORE_RPT_XSRC_OFF` | `braavos_v02_barrel_core.v` | `rpt_loop` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk01_core_od_wheel_rpt_flow_arb) |
| 8 | `CORE_OE_L0_HIZ_NOP` | `braavos_v02_barrel_core.v` | `dynamic_oe` | KILLED | **KILLED** | baseline:test_v02(test_03_half_duplex_turnaround_and_pin_clc_trap,test_06_turbo_60mhz_rpt_and_4thread_concurrency) |
| 9 | `CORE_DIFF_PEEK_CM` | `braavos_v02_barrel_core.v` | `diff_manchester` | KILLED | **KILLED** | baseline:test_v02(test_02_10baset_full_duplex_3slot) |
| 10 | `CORE_DIFF_SHIFT_CM` | `braavos_v02_barrel_core.v` | `diff_manchester` | KILLED | **KILLED** | baseline:test_v02(test_02_10baset_full_duplex_3slot) |
| 11 | `CORE_JNZ_X_INV` | `braavos_v02_barrel_core.v` | `flow_control` | SURVIVED | **KILLED** | fuzzer:fuzz_v02_barrel |
| 12 | `CORE_JNZ_Y_INV` | `braavos_v02_barrel_core.v` | `flow_control` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk01_core_od_wheel_rpt_flow_arb); fuzzer:fuzz_v02_barrel |
| 13 | `CORE_ARB_CHK_OFF` | `braavos_v02_barrel_core.v` | `rx_datapath` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk01_core_od_wheel_rpt_flow_arb); fuzzer:fuzz_v02_barrel |
| 14 | `CORE_WAIT60_NOP` | `braavos_v02_barrel_core.v` | `flow_control` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk01_core_od_wheel_rpt_flow_arb); fuzzer:fuzz_v02_barrel |
| 15 | `CORE_TRAP_NO_RPT_CLR` | `braavos_v02_barrel_core.v` | `hardware_trap` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk01_core_od_wheel_rpt_flow_arb) |
| 16 | `CORE_RST_WHEEL_DIS` | `braavos_v02_barrel_core.v` | `reset_logic` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk01_core_od_wheel_rpt_flow_arb) |
| 17 | `FE_CLC_LUT_IDX` | `braavos_v02_pin_fe.v` | `pin_clc` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk01_core_od_wheel_rpt_flow_arb,test_mk02_pin_fe_clc_tcam_timer_uo); fuzzer:fuzz_v02_barrel |
| 18 | `FE_CLC_SUSTAIN_OFF` | `braavos_v02_pin_fe.v` | `pin_clc` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk02_pin_fe_clc_tcam_timer_uo); fuzzer:fuzz_v02_barrel |
| 19 | `FE_CLC_CHAIN0_OFF` | `braavos_v02_pin_fe.v` | `pin_clc` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk02_pin_fe_clc_tcam_timer_uo); fuzzer:fuzz_v02_barrel |
| 20 | `FE_CLC_W1C_BROKEN` | `braavos_v02_pin_fe.v` | `pin_clc` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk02_pin_fe_clc_tcam_timer_uo) |
| 21 | `FE_TCAM_MASK_OR` | `braavos_v02_pin_fe.v` | `tcam_reflex` | KILLED | **KILLED** | baseline:test_v02(test_04_tcam_wildcard_1cycle_reflex) |
| 22 | `FE_TCAM_PRIO_SWAP` | `braavos_v02_pin_fe.v` | `tcam_reflex` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk02_pin_fe_clc_tcam_timer_uo); fuzzer:fuzz_v02_barrel |
| 23 | `FE_TCAM_PULSE_OFF` | `braavos_v02_pin_fe.v` | `tcam_reflex` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk02_pin_fe_clc_tcam_timer_uo); fuzzer:fuzz_v02_barrel |
| 24 | `FE_TCAM_CLRHOLD_OFF` | `braavos_v02_pin_fe.v` | `tcam_reflex` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk02_pin_fe_clc_tcam_timer_uo); fuzzer:fuzz_v02_barrel |
| 25 | `FE_TCAM_OVR_MUX_OFF` | `braavos_v02_pin_fe.v` | `tcam_reflex` | KILLED | **KILLED** | baseline:test_v02(test_04_tcam_wildcard_1cycle_reflex) |
| 26 | `FE_TMR_NO_INC` | `braavos_v02_pin_fe.v` | `timer_24b` | KILLED | **KILLED** | baseline:test_v02(test_01_host_spi_sram_and_csrs) |
| 27 | `FE_TMR_RST_OFF` | `braavos_v02_pin_fe.v` | `timer_24b` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk02_pin_fe_clc_tcam_timer_uo) |
| 28 | `FE_UO_IDLE_LOW` | `braavos_v02_pin_fe.v` | `crossbar` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk02_pin_fe_clc_tcam_timer_uo); fuzzer:fuzz_v02_barrel |
| 29 | `LA_RLE_NO_COMP` | `braavos_v02_la_fuzzer.v` | `rle_la` | KILLED | **KILLED** | baseline:test_v02(test_05_rle_la_capture_and_deterministic_glitch_fuzzer) |
| 30 | `LA_RLE_MAXCNT_OVF` | `braavos_v02_la_fuzzer.v` | `rle_la` | KILLED | **KILLED** | baseline:test_v02(test_05_rle_la_capture_and_deterministic_glitch_fuzzer) |
| 31 | `LA_MODE4CH_MAX` | `braavos_v02_la_fuzzer.v` | `rle_la` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk03_la_and_glitch_fuzzer_corners); formal:proof4c_la_rle_flush_4ch_unbounded |
| 32 | `LA_TRIG_PAT_INV` | `braavos_v02_la_fuzzer.v` | `rle_la` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk03_la_and_glitch_fuzzer_corners) |
| 33 | `LA_TRIG_CLC_OFF` | `braavos_v02_la_fuzzer.v` | `rle_la` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk03_la_and_glitch_fuzzer_corners) |
| 34 | `LA_FULL_NO_STOP` | `braavos_v02_la_fuzzer.v` | `rle_la` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk03_la_and_glitch_fuzzer_corners); formal:proof4d_la_sram511_stop_unbounded |
| 35 | `LA_WRAP_NO_RING` | `braavos_v02_la_fuzzer.v` | `rle_la` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk03_la_and_glitch_fuzzer_corners) |
| 36 | `LA_STOP_NO_FLUSH` | `braavos_v02_la_fuzzer.v` | `rle_la` | KILLED | **KILLED** | baseline:test_v02(test_05_rle_la_capture_and_deterministic_glitch_fuzzer) |
| 37 | `FUZZ_DLY_OFF1` | `braavos_v02_la_fuzzer.v` | `glitch_fuzzer` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk03_la_and_glitch_fuzzer_corners) |
| 38 | `FUZZ_TMR_TRIG_OFF` | `braavos_v02_la_fuzzer.v` | `glitch_fuzzer` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk03_la_and_glitch_fuzzer_corners) |
| 39 | `FUZZ_OP_INVERT_OFF` | `braavos_v02_la_fuzzer.v` | `glitch_fuzzer` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk03_la_and_glitch_fuzzer_corners) |
| 40 | `FUZZ_OP_FORCEZ_OFF` | `braavos_v02_la_fuzzer.v` | `glitch_fuzzer` | SURVIVED | **KILLED** | mutkill:test_v02_mutkill(test_mk03_la_and_glitch_fuzzer_corners) |
