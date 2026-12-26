# BRAAVOS v0.2 / v0.3 physical readiness and hardening guide

> **Status: First local 4-SRAM LibreLane 3.1.0 diagnostic run (`2026-12-25`, commit `8048af1`)
> routed cleanly and closed 60 MHz in all 3 corners (`+0.639 ns` slow setup, `+0.158 ns` fast
> hold, `67.5%` util, `0` route DRC/antenna/LVS, `0.35 mV` VPWR / `0.29 mV` VGND IR drop).**
> Official sign-off is pending Run 3 on `v0.3.0-beta.1` (which fixes the `ext2` shared loop
> variable, tunes `MAX_TRANSITION_CONSTRAINT` / resizer margins to clear slow-corner slew
> violations, and adds KLayout DRC + Tiny Tapeout precheck + `GATES=yes` simulation).

Target: Tiny Tapeout `ttihp27a`, IHP `sg13cmos5l`, 8x4 tiles (`1724.16 x 710.64 um`, core
`1718.40 x 703.08 um`), 60 MHz (`16.667 ns`), 4x `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM macros
(with a 3-SRAM fallback configuration).

## 1. Floorplan geometry (4-SRAM primary and 3-SRAM fallback)

IHP `sg13cmos5l_stdcell` sites are `0.48 um x 3.78 um`. The Tiny Tapeout `ttihp27a` 8x4 die is
`1724.16 x 710.64 um` (`3592 x 0.48` by `188 x 3.78`), with core box
`[2.88, 3.78, 1721.28, 706.86] um`. Because the Metal4 vertical PDN pitch is
`PDN_VPITCH = 44.96 um` (`4 x 11.24 um` SRAM column pitch) and `44.96 / 0.48 = 93.6667`, exact
simultaneous alignment to both the standard-cell site grid and the PDN pitch occurs every:

`lcm(0.48, 44.96) = 3 * 44.96 = 134.88 um = 281 * 0.48 um`

Placing the left corridor at `x = 3.36 um` and the right corridor at
`x = 3.36 + 10 * 134.88 = 1352.16 um` (`30 * PDN_VPITCH`) gives `0.000 um` site-grid error and
`0.000 um` PDN phase error while limiting SRAM Metal4 power stripes to two vertical corridors.

| Flattened instance name | Role | Location `[x, y]` (um) | Orient | Pin face | Site `(x, y)` |
|---|---|---|---:|---:|---:|
| `u_core.u_code_sram_lo` | Code store LO16 (SRAM #1) | `[3.36, 3.78]` | `FS` | TOP (`195.08`) | `(7, 1)` |
| `u_core.u_code_sram_hi` | Code store HI16 (SRAM #2) | `[3.36, 396.90]` | `N` | BOTTOM (`396.90`) | `(7, 105)` |
| `u_be_sram` | Byte-engine SRAM (#3) | `[1352.16, 3.78]` | `FS` | TOP (`195.08`) | `(2817, 1)` |
| `u_la_fuzz.u_la_sram` (4-SRAM only) | RLE LA SRAM (#4) | `[1352.16, 396.90]` | `N` | BOTTOM (`396.90`) | `(2817, 105)` |

Key dimensions and validator checks (`python3 v02/physical/validate_floorplan.py`):

- Central standard-cell sea: `1112.00 x 703.08 um` (`781.8k um2` continuous open core).
- Vertical pin-facing bay in both corridors: `201.82 um`.
- Clearance below top-edge Tiny Tapeout I/O pins: `118.66 um`; east core margin: `132.32 um`.
- Macro area: `181,199 um2` (`15.00%` core / `14.79%` die) for `config_4sram.json`;
  `135,900 um2` (`11.25%` core / `11.09%` die) for `config_3sram.json`.
- Floorplan maps: `v02/physical/floorplan_4sram.svg` and `v02/physical/floorplan_3sram.svg`.
- Validator status: 9/9 checks pass on both `config_4sram.json` and
  `config_3sram.json --allow-subset` (containment, overlaps, site grid, PDN pitch, Verilog
  hierarchy match, and `PDN_MACRO_CONNECTIONS` coverage).

## 2. Multi-SRAM PDN and IR-drop audit (`odb_stripes_v02.py` / `irdrop_lef_v02.py`)

Auditing v0.1's single-SRAM physical scripts for 3-4 vertically stacked SRAMs on SG13CMOS5L's
single-layer Metal4 PDN uncovered defects in the v0.1 stack fixed under `v02/physical/`:

| v0.1 file | Multi-SRAM issue found | Drop-in v0.2 fix |
|---|---|---|
| `odb_stripes.py` | 1. Pass-2 on an upper stacked SRAM clobbers Pass-1 stripes, pin boxes, and rail vias on the same X-corridor.<br>2. Global flattened `sram_cols` union masks off-column Metal4 shorts if stacked SRAMs are misaligned in X.<br>3. Rail-via placement and `tidy()` only guard the current macro bbox rather than all `sram_rects`, and lack `(cx, ry)` deduplication.<br>4. Orientation guard (`R0`/`MX`) runs after geometry extraction.<br>5. No upfront stacked-SRAM corridor alignment check. | `v02/physical/odb_stripes_v02.py`: groups vertically overlapping SRAMs into X-corridors, validates orientation and alignment upfront, allocates per-corridor column intersections once, checks `point_inside_any_sram()` across all macros, and deduplicates via coordinates. |
| `librelane_plugin_sram_pdn.py` & `irdrop_db.tcl` | Space-joined `CHECK_LEFS` breaks Tcl lists on paths with spaces; no config hook for `--sram-all-columns`. | `librelane_plugin_sram_pdn_v02.py` & `irdrop_db_v02.tcl`: newline-delimited `CHECK_LEFS_LIST` and optional `EXTEND_STRIPES_SRAM_ALL_COLUMNS`. |
| `irdrop_lef.py` | Crashes if a multi-macro config includes a non-Metal4 macro; misses compact `LAYER Metal4;` syntax; runs `convert()` at import time. | `v02/physical/irdrop_lef_v02.py`: warns and passes through non-Metal4 macros, strips `;` on layer tokens, guards `if __name__ == "__main__"`. |
| `src/config.json` & `src/pdn_cfg.tcl` | `src/config.json` hardcodes v0.1's single `"sram"` instance (`pdn_cfg.tcl` already iterates all `PDN_MACRO_CONNECTIONS`). | `config_4sram.json`, `config_3sram.json`, and `pdn_cfg_v02.tcl` (adds explicit startup logging of all 8 macro power rules). |

Unit test status: `python3 v02/physical/test_pdn_v02.py` passes 5/5 tests against a mock OpenDB
block. Real LibreLane 3.1.0 execution (`results/2026-12-25_4sram_librelane-3.1.0/run2_diagnostic/`)
confirmed all 4 SRAMs grouped cleanly into 2 corridors with 0 alignment warnings, 0 `PSM-0043`/
`PSM-0069` errors at sign-off, and `0.35 mV` (`0.03%`) VPWR / `0.29 mV` (`0.02%`) VGND drop.

## 3. Yosys `ltp` combinational timing-depth audit

Measured with Yosys 0.33 (`v02/physical/audit_timing_depth.ys` and
`v02/physical/generate_timing_report.py`, `ltp -noff` excluding FFs and SRAM blackboxes):

| Module / boundary | Proven 60 MHz v0.1 (CMOS / NAND) | v0.3 Beta 1 (CMOS / NAND) |
|---|---:|---:|
| Full flattened top | 38 / 77 | 34 / 73 |
| Core engine (`bit_engine` vs `barrel_core`) | 30 / 60 | 30 / 63 |
| Code-SRAM `A_MEN` setup path | 1 / — | 4 / 8 |
| Worst SRAM-input overall | 1 / — | 16 / 24 (`u_la_fuzz.u_la_sram.A_WEN[0]`) |
| Worst SRAM-output (`A_DOUT -> FF`) | 6 / — | 9 / — (`A_DOUT -> ex_ir` is 0 gates) |

## 4. First LibreLane 3.1.0 diagnostic run (`2026-12-25`) and Run 3 sign-off workflow

Archived reports live under `v02/physical/results/2026-12-25_4sram_librelane-3.1.0/` (from
commit `8048af1`, LibreLane 3.1.0 Docker, `ihp-sg13cmos5l`, 8x4 tiles, 16.667 ns clock):

- **Run 1 (`run1_stock_failed/`):** Failed at step 8 (`YosysSynthChecks`) due to shared
  `integer j` across combinational and clocked blocks in `ext2_thread_xbar_dma.v` (now fixed
  via `j_comb`/`j_seq` in `v0.3.0-beta.1`).
- **Run 2 (`run2_diagnostic/`, `ERROR_ON_SYNTH_CHECKS=false`):** Completed all 72 steps at
  `67.5%` core utilization (`61.8%` stdcells), 3-corner 60 MHz closure (`+0.639 ns` slow setup,
  `+6.616 ns` typ setup, `+0.158 ns` fast hold, `0 ns` TNS), `0` router DRC / antenna / LVS,
  `0.35 mV` VPWR / `0.29 mV` VGND IR drop (`21.3 mW`), and `1,114` slow-corner max-slew
  violations caused by the legacy `PL_RESIZER_SETUP_SLACK_MARGIN: 7.0` setting.
- **Config tuning for Run 3 (`config_4sram.json` & `config_3sram.json`):** Lowered
  `PL_RESIZER_SETUP_SLACK_MARGIN` to `1.5` (`GRT_RESIZER_SETUP_SLACK_MARGIN: 0.5`), tightened
  `MAX_TRANSITION_CONSTRAINT` to `0.55` (below the `0.595 ns` IHP SRAM `A_DIN` slow-corner
  limit), and set `MAX_FANOUT_CONSTRAINT: 10` with 20% slew/cap resizer margins.

Reproducing Run 3 on a Docker host with `tt-support-tools`:

```bash
# 1. Stage primary 4-SRAM submission (or --mode 3sram for fallback)
python3 v02/physical/stage_tapeout.py --mode 4sram --out ~/tt_braavos_v03

# 2. Initialize staged folder as a git repo and clone tt-support-tools (`main` branch) into tt/
cd ~/tt_braavos_v03
git init && git add . && git commit -m "stage v0.3.0-beta.1"
git clone https://github.com/TinyTapeout/tt-support-tools.git tt

# 3. Run local LibreLane hardening + Tiny Tapeout precheck (runs KLayout DRC)
export PDK=ihp-sg13cmos5l
export PDK_ROOT="${PDK_ROOT:-$HOME/ttsetup/pdk}"
python3 tt/tt_tool.py --create-user-config --pdk "$PDK"
python3 tt/tt_tool.py --harden --pdk "$PDK"
python3 tt/tt_tool.py --run-precheck --pdk "$PDK"

# 4. Summarize the run (<= 25 lines: status, area, 3-corner WNS/TNS, DRV slews, top setup+hold, DRC/LVS/IR)
python3 /path/to/repo/v02/physical/parse_librelane_summary.py runs/wokwi
```

Post-hardening sign-off checklist:

1. Stock `YosysSynthChecks` passes with 0 errors (no `ERROR_ON_SYNTH_CHECKS` override).
2. `ExtendPowerStripes` groups all 4 SRAMs into 2 X-corridors with 0 alignment warnings and
   `irdrop.rpt` confirms 0 `PSM-0043`/`PSM-0069` errors (verified in Run 2).
3. 3-corner 60 MHz OpenSTA closes (`setup/hold WNS >= 0.0 ns`) with 0 (or bounded) max-slew
   violations on all SRAM pins (`u_be_sram/A_DIN[*] < 0.595 ns`).
4. KLayout DRC (via `--run-precheck`), LVS, antenna, and Tiny Tapeout precheck pass cleanly.
5. Gate-level simulation (`make -C test GATES=yes`) passes against the final post-P&R netlist.
