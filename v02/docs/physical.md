# BRAAVOS v0.2 physical readiness and hardening guide

> **Status: LibreLane place-and-route has not been run yet on BRAAVOS v0.2.**
> All geometry checks, PDN unit tests, Yosys logic-depth audits, and staging builds below are
> pre-P&R checks. Actual 60 MHz 3-corner timing closure (OpenSTA), routing congestion around
> 4 SRAM macros, LVS, KLayout DRC, and static IR drop remain to be confirmed in a local
> LibreLane (`ttihp27a`) run.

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

## 2. Multi-SRAM PDN and IR-drop audit (`odb_stripes.py` / `irdrop_lef.py`)

Auditing v0.1's single-SRAM physical scripts for 3-4 vertically stacked SRAMs on SG13CMOS5L's
single-layer Metal4 PDN uncovered defects in the v0.1 stack that require drop-in replacements
under `v02/physical/`:

| v0.1 file | Multi-SRAM issue found | Drop-in v0.2 fix |
|---|---|---|
| `odb_stripes.py` | 1. Pass-2 on an upper stacked SRAM clobbers Pass-1 stripes, pin boxes, and rail vias on the same X-corridor.<br>2. Global flattened `sram_cols` union masks off-column Metal4 shorts if stacked SRAMs are misaligned in X.<br>3. Rail-via placement and `tidy()` only guard the current macro bbox rather than all `sram_rects`, and lack `(cx, ry)` deduplication.<br>4. Orientation guard (`R0`/`MX`) runs after geometry extraction.<br>5. No upfront stacked-SRAM corridor alignment check. | `v02/physical/odb_stripes_v02.py`: groups vertically overlapping SRAMs into X-corridors, validates orientation and alignment upfront, allocates per-corridor column intersections once, checks `point_inside_any_sram()` across all macros, and deduplicates via coordinates. |
| `librelane_plugin_sram_pdn.py` & `irdrop_db.tcl` | Space-joined `CHECK_LEFS` breaks Tcl lists on paths with spaces; no config hook for `--sram-all-columns`. | `librelane_plugin_sram_pdn_v02.py` & `irdrop_db_v02.tcl`: newline-delimited `CHECK_LEFS_LIST` and optional `EXTEND_STRIPES_SRAM_ALL_COLUMNS`. |
| `irdrop_lef.py` | Crashes if a multi-macro config includes a non-Metal4 macro; misses compact `LAYER Metal4;` syntax; runs `convert()` at import time. | `v02/physical/irdrop_lef_v02.py`: warns and passes through non-Metal4 macros, strips `;` on layer tokens, guards `if __name__ == "__main__"`. |
| `src/config.json` & `src/pdn_cfg.tcl` | `src/config.json` hardcodes v0.1's single `"sram"` instance (`pdn_cfg.tcl` already iterates all `PDN_MACRO_CONNECTIONS`). | `config_4sram.json`, `config_3sram.json`, and `pdn_cfg_v02.tcl` (adds explicit startup logging of all 8 macro power rules). |

Unit test status: `python3 v02/physical/test_pdn_v02.py` passes 5/5 tests against a mock OpenDB
block modeling the 8x4 die and `RM_IHPSG13_1P_512x16_c2_bm_bist` Metal4 columns (4-SRAM dual
corridor with 0 vias inside any SRAM bbox and 0 duplicates, 3-SRAM fallback, fail-fast
misalignment detection, fail-fast orientation check, and compact LEF parsing).

## 3. Yosys `ltp` combinational timing-depth audit

Measured with Yosys 0.33 (`v02/physical/audit_timing_depth.ys` and
`v02/physical/generate_timing_report.py`, `ltp -noff` excluding FFs and SRAM blackboxes). Two
pre-tapeout RTL changes were applied to v0.2 before this measurement: speculative code-SRAM
`A_MEN` enable in `braavos_v02_barrel_core.v` (cutting `A_MEN` depth from 28 to 4 CMOS gates)
and registered `uo_obs_r` loopback in `braavos_v02_pin_fe.v`.

| Module / boundary | Proven 60 MHz v0.1 (CMOS / NAND) | v0.2 RC (CMOS / NAND) |
|---|---:|---:|
| Full flattened top | 38 / 77 | 30 / 63 |
| Core engine (`bit_engine` vs `barrel_core`) | 30 / 60 | 30 / 63 |
| Pin front-end (`braavos_v02_pin_fe`) | — | 17 / 40 |
| RLE LA and fuzzer (`braavos_v02_la_fuzzer`) | — | 24 / 49 |
| Byte-engine (reused v0.1) | 29 / 59 | 29 / 59 |
| CRC (reused v0.1) | 19 / 42 | 19 / 42 |
| Code-SRAM `A_MEN` setup path | 1 / — | 4 / 8 |
| Worst SRAM-input overall | 1 / — | 11 / 23 (`u_code_sram_hi.A_ADDR[0]`) |
| Worst SRAM-output (`A_DOUT -> FF`) | 6 / — | 9 / — (`A_DOUT -> ex_ir` is 0 gates) |

Note: Yosys logic depth is a pre-layout proxy only. Wire delay across the 8x4 die and slow-corner
SRAM setup/hold times (`nom_slow_1p08V_125C`, `nom_fast_1p32V_m40C`) must be verified by OpenSTA
after place-and-route.

## 4. Staging and LibreLane hardening workflow

`v02/physical/stage_tapeout.py` builds a self-contained 25-file Tiny Tapeout `ttihp27a`
directory (`info.yaml`, `src/`, `test/`, `docs/info.md` copied from `v02/docs/info.md`, and the
patched PDN scripts) and verifies both simulation and `-Wall` blackbox `iverilog` compiles:

```bash
# 1. Stage primary 4-SRAM submission (or --mode 3sram for fallback)
python3 v02/physical/stage_tapeout.py --mode 4sram --out /tmp/tt_braavos_v02

# 2. Run local LibreLane hardening on a Docker host with tt-support-tools (ttihp27a branch)
cd /tmp/tt_braavos_v02
export PDK=ihp-sg13cmos5l
export PDK_ROOT="${PDK_ROOT:-$HOME/ttsetup/pdk}"
python3 /path/to/tt/tt_tool.py --create-user-config --pdk "$PDK"
python3 /path/to/tt/tt_tool.py --harden --pdk "$PDK"

# 3. Summarize the run into <= 25 lines (area, 3-corner WNS/TNS, top-5 paths, DRC/LVS/IR)
python3 /path/to/repo/v02/physical/parse_librelane_summary.py runs/wokwi
```

`v02/physical/parse_librelane_summary.py` is unit-tested (`test_parse_librelane_summary.py`,
3/3 pass) and extracts die utilization, 3-corner setup/hold WNS and TNS, top-5 critical paths,
DRC/LVS/antenna counts, and static IR drop from any LibreLane run directory.

Post-hardening sign-off checklist (all items currently open):

1. `ExtendPowerStripes` log confirms 4 SRAMs grouped into 2 X-corridors with zero alignment
   warnings.
2. `irdrop.rpt` confirms all `VPWR`/`VGND` shapes connected, 0 `PSM-0043`/`PSM-0069` errors,
   and static IR drop within budget.
3. 3-corner STA closes at 60 MHz (`setup WNS >= 0.0 ns` slow corner, `hold WNS >= 0.0 ns` fast
   corner). If 4-SRAM routing overflows, re-stage with `--mode 3sram`.
4. KLayout DRC, LVS, antenna, and Tiny Tapeout precheck pass cleanly.
5. Gate-level simulation (`make -C test GATES=yes`) passes against the final post-P&R netlist.
