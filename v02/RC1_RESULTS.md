# BRAAVOS v0.2.0-rc.1 — Pre-Tapeout Fixes, Full Re-Verification & Tiny Tapeout Staging

**Branch:** `wave4/v02-rc1-fixes`  
**Target:** Tiny Tapeout `ttihp27a` · IHP `sg13cmos5l` · 8×4 tiles · 60 MHz (`16.667 ns`) · 4× `RM_IHPSG13_1P_512x16_c2_bm_bist` (with validated 3-SRAM fallback)

---

## 1. Pre-Tapeout RTL Fixes Applied (All 3 Wave 3 Action Items Closed)

### Fix 1 — P0 Timing: Speculative Code-SRAM Read (`v02/rtl/braavos_v02_barrel_core.v`)
- **Change:** Replaced gated `if_can_fetch` on `sram_{lo,hi}_men` (`A_MEN`) with registered speculative read enable `if_can_fetch = wheel_en && (|t_running) && !host_code_en;` (removing `!if_killed_by_ex`, divider/delay compares, and trap muxes from `A_MEN`). Stage 1 (`IF -> ID`) retains full gating (`wheel_en && if_slot_valid && t_running[if_tid] && !host_code_en && !trap_req[if_tid] && !if_killed_by_ex` plus `t_dly_slots == 0 && t_div_cnt == 0`) on `id_valid <= 1'b1`.
- **Safety:** Speculative reads execute with `A_WEN = 0`, never mutate SRAM contents, and are cleanly squashed in ID (`id_valid <= 1'b0`) with zero behavioral change.
- **Measured Impact:** Code-SRAM `A_MEN` combinational depth dropped from **28 CMOS / 53 NAND → 4 CMOS / 8 NAND** (**−24 CMOS / −45 NAND**, −85.7%); worst SRAM-input path (`A_ADDR`) dropped from **28 CMOS / 53 NAND → 11 CMOS / 23 NAND**.

### Fix 2 — P1 Timing: Registered `fe_uo_proto` Loopback (`v02/rtl/braavos_v02_pin_fe.v`)
- **Change:** Added registered `uo_obs_r <= fe_uo_proto;` (reset to `6'd0`, matching `uio_s2`) and fed `uo_obs_r` into `src_vec` instead of combinational `fe_uo_proto`, breaking the double-crossbar (`16:1 -> 32:1`) loopback from `u_core.t_out` back into `u_core` EX-stage control.
- **Loopback Audit:** No test in `test_v02.py`, `test_v02_protocols.py`, or `vcd_verify_v02.py` relied on 0-cycle combinational `fe_uo_proto` loopback. `fuzz_v02_barrel.py`'s golden model was updated to model 1-cycle `uo_obs_r` and passed 120/120 multi-thread programs (322,080 signal checks, 0 mismatches).
- **Measured Impact:** Full-chip `tt_um_lucasew0_braavos_v02` max combinational depth (`ltp -noff`) dropped from **35 CMOS / 71 NAND → 31 CMOS / 65 NAND** (**7 CMOS / 12 NAND shallower than proven 60 MHz v0.1's 38 CMOS / 77 NAND**). Remaining 30–31 CMOS floor is the standalone `barrel_core` EX stage (`30 CMOS / 63 NAND`) and reused v0.1 `byte_engine` (`29–30 CMOS / 59 NAND`).

### Fix 3 — Silicon Erratum `ERRATA_V02_PIN_FE_CLC_SCNT_WRAP` (`v02/rtl/braavos_v02_pin_fe.v:306`)
- **Change:** Widened Pin-CLC sustain counter comparison from 7-bit (`clc_scnt[i] + 7'd1 >= clc_cfg[i][7:1]`) to 8-bit (`{1'b0, clc_scnt[i]} + 8'd1 >= {1'b0, clc_cfg[i][7:1]}`), ensuring `clc_scnt[i]` saturates cleanly at `7'h7F` (`127`) and never wraps to `0` at cycle 128 on steady-high inputs.
- **Verification Closure:**
  - Updated `v02/verif/fuzz_v02_barrel.py` golden model to clean 8-bit saturating behavior: **120/120 PASS, `clc_scnt_wrap_erratum_hits = 0`, `discovered_rtl_errata = []`** (eliminated all 3 spurious wrap re-fires: `6,147 -> 6,144` CLC fires).
  - Added `test_07_pin_clc_steady_high_no_wrap` to `v02/test/test_v02.py` verifying >400 cycles steady-high (`sustain=4` and `sustain=127`) fires exactly **once** each with 0 drops and 0 re-triggers.
  - Added 12th unbounded MiniSAT SAT proof `proof_clc_no_wrap` to `v02/verif/formal/run_formal_v02.py` proving Q.E.D. across all $2^N$ states and all 128 sustain settings (`0..127`) that saturated `clc_scnt[0] == 7'h7F` stays `7'h7F`, keeps `clc_out_r[0] == 1`, and never asserts `clc_fire_r[0]`.
  - Updated `FE_CLC_SUSTAIN_OFF` mutant target in `v02/verif/mutate_v02.py` to match the fixed 8-bit compare.

---

## 2. Before vs. After Timing-Depth Summary (`Yosys 0.33 ltp -noff`)

| Metric | Proven 60 MHz v0.1 | v0.2 Wave 3 (Pre-Fix) | v0.2.0-rc.1 (Post-Fix) | Delta (RC1 vs Pre-Fix) |
|---|---:|---:|---:|---:|
| **Full-Chip Top Max Depth (NAND)** | 77 | 71 | **65** | **−6 NAND** (−12 vs v0.1) |
| **Full-Chip Top Max Depth (CMOS)** | 38 | 35 | **31** | **−4 CMOS** (−7 vs v0.1) |
| **Code-SRAM `A_MEN` Depth (CMOS / NAND)** | 1 / — | 28 / 53 | **4 / 8** | **−24 CMOS / −45 NAND** |
| **Worst SRAM-Input Overall (CMOS / NAND)** | 1 / — | 28 / 53 (`A_MEN`) | **11 / 23** (`A_ADDR`) | **−17 CMOS / −30 NAND** |
| **Worst SRAM-Output (`A_DOUT -> FF`, CMOS)** | 6 | 9 (`ex_ir = 0`) | **9** (`ex_ir = 0`) | Unchanged (safe) |
| **Flattened Synthesis Cells (`synth_check.ys`)** | — | — | **33,766** (4× SRAM) | Clean, 0 errors |

---

## 3. Full Verification & Synthesis Gate Results (Zero Regressions)

| Gate | Command | Result |
|---|---|---|
| **Core RTL Suite + Pin-CLC Regression** | `make -C v02/test` | **7/7 PASS** (6 core + `test_07_pin_clc_steady_high_no_wrap`) |
| **All 8 Protocols + RP2350 Loader RTL** | `make -C v02/test protocols` | **9/9 PASS** |
| **Python SW, PDN & Log-Parser Unit Tests** | `pytest -v v02/sw/test_rp2350_loader.py v02/physical/test_pdn_v02.py v02/physical/test_parse_librelane_summary.py` | **24/24 PASS** (`16 + 5 + 3`) |
| **Formal Mathematical SAT Proofs** | `python3 v02/verif/formal/run_formal_v02.py` | **5/5 syntax PASS; 12/12 Q.E.D.** (`5,934,558` vars / `15,973,818` clauses, 0 CEXs; includes `proof_clc_no_wrap`) |
| **Multi-Thread Differential Fuzzer** | `python3 v02/verif/fuzz_v02_barrel.py` | **120/120 PASS** (`14,640` cyc, `322,080` checks, `91,744` OD checks / 0 viol, **0 mismatches, 0 errata hits**) |
| **Independent Wire-Level VCD Checkers** | `python3 v02/verif/vcd_verify_v02.py` | **5/5 PASS, 0 violations** |
| **Parallel 40-Mutant RTL Mutation Suite** | `python3 v02/verif/mutate_v02.py --workers 4` | **40/40 KILLED = 100.00%** (baseline `test_v02.py` rose `30.00% -> 35.00%` / `14/40`, 0 errors) |
| **Yosys Synthesis & Timing Audit** | `yosys -s v02/synth_check.ys && python3 v02/physical/generate_timing_report.py --run-yosys` | **PASS** (`PASS_60MHZ_SIGNOFF_READY`, `33,766` cells, `4` SRAMs) |
| **Floorplan Validator (4-SRAM & 3-SRAM)** | `python3 v02/physical/validate_floorplan.py` | **9/9 PASS** on both `config_4sram.json` and `config_3sram.json --allow-subset` |

---

## 4. One-Command Tiny Tapeout `ttihp27a` Hardening Staging (`v02/physical/stage_tapeout.py`)

Generates a complete, self-contained Tiny Tapeout submission directory (`info.yaml`, `src/*.v`, `src/braavos_v02_defs.vh`, `src/config.json`, `src/pdn_cfg.tcl`, `librelane_plugin_sram_pdn.py`, `odb_stripes.py`, `irdrop_lef.py`, `irdrop_db.tcl`, `test/Makefile`, `test/tb.v`, `test/test.py`, `test/sram_model/*`, `docs/info.md`) and automatically validates both `iverilog` simulation and synthesis/blackbox compilation:

```bash
# Stage primary 4-SRAM submission
python3 v02/physical/stage_tapeout.py --mode 4sram --out /tmp/tt_braavos_v02

# Stage compact 3-SRAM fallback submission
python3 v02/physical/stage_tapeout.py --mode 3sram --out /tmp/tt_braavos_v02_3sram
```

Verified cleanly in both `4sram` and `3sram` modes into `/tmp/tt_stage_test` (25 files staged, both `iverilog` simulation & synthesis/blackbox compiles PASS; `/tmp/tt_stage_test` removed afterward).
