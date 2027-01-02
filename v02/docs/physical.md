# BRAAVOS v0.4.1 Physical Readiness, Floorplan, and Hardening Guide

> **Current Tapeout Release (`v0.4.1`, frozen silicon `734b7c4` / `v0.4.1-silicon`):**
> Authoritative 3-corner STA, SRAM-pin slew audit (`0/0/0`), power-grid/IR-drop analysis
> (`0.272 mV`), and board-level timing limits live in
> [`docs/RELEASE_MANIFEST.md`](../../docs/RELEASE_MANIFEST.md),
> [`docs/PHYSICAL_TIMING_AND_PMODS.md`](../../docs/PHYSICAL_TIMING_AND_PMODS.md), and
> [`docs/KNOWN_LIMITATIONS.md`](../../docs/KNOWN_LIMITATIONS.md) (original Cloud CI GDS Run
> `53101752250` on `734b7c4`, `53/53` strict PASS; GDS reverification Run `53217822005` on
> `6b52869`, `4/4` workflows green). The active tapeout PnR recipe is
> [`src/config.json`](../../src/config.json) with the frozen root LibreLane plugin
> [`librelane_plugin_sram_pdn.py`](../../librelane_plugin_sram_pdn.py) (`Project.ExtendPowerStripes`,
> `Project.RepairSramSlewPostGRT`, `Project.IRDropReport`) and helpers
> [`odb_buffer_sram_inputs.py`](../../odb_buffer_sram_inputs.py),
> [`repair_sram_slew_postgrt.tcl`](../../repair_sram_slew_postgrt.tcl),
> [`odb_stripes.py`](../../odb_stripes.py), [`irdrop_lef.py`](../../irdrop_lef.py),
> [`irdrop_db.tcl`](../../irdrop_db.tcl), and [`src/pdn_cfg.tcl`](../../src/pdn_cfg.tcl).
>
> *Historical Bring-Up Note ([`docs/HISTORY.md`](../../docs/HISTORY.md)):* Section 4 preserves
> the early `2026-12-25`–`2026-12-26` LibreLane 3.1.0 bring-up chronology (Runs 1–4, commit
> `9f7c47a`, pre-`v0.4` RTL) that established the 2-corridor 4-SRAM floorplan geometry. Those
> early numbers belong strictly to `9f7c47a` and do not substitute for the `v0.4.1` sign-off
> receipt.

Target: Tiny Tapeout `ttihp27a`, IHP `sg13cmos5l`, 8x4 tiles (`1724.16 x 710.64 um`, core
`1718.40 x 703.08 um`), 60 MHz (`16.667 ns`), 4x `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM macros.
The 3-SRAM floorplan (`v02/physical/config_3sram.json`) is strictly an **experimental subset**
omitting `u_la_fuzz.u_la_sram` while production RTL instantiates all 4 SRAM macros; production
staging blocks `--mode 3sram` unless `--experimental-allow-subset` is explicitly passed.

## 1. Floorplan geometry (4-SRAM production and experimental 3-SRAM subset)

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
| `u_la_fuzz.u_la_sram` (4-SRAM production) | RLE LA SRAM (#4) | `[1352.16, 396.90]` | `N` | BOTTOM (`396.90`) | `(2817, 105)` |

Key dimensions and validator checks (`python3 v02/physical/validate_floorplan.py`):

- Central standard-cell sea: `1112.00 x 703.08 um` (`781.8k um2` continuous open core).
- Vertical pin-facing bay in both corridors: `201.82 um`.
- Clearance below top-edge Tiny Tapeout I/O pins: `118.66 um`; east core margin: `132.32 um`.
- Macro area: `181,199 um2` (`15.00%` core / `14.79%` die) for `config_4sram.json`;
  `135,900 um2` (`11.25%` core / `11.09%` die) for experimental `config_3sram.json`.
- Floorplan maps: `v02/physical/floorplan_4sram.svg` and `v02/physical/floorplan_3sram.svg`.
- Validator status: 9/9 checks pass on `config_4sram.json` (containment, overlaps, site grid,
  PDN pitch, Verilog hierarchy match, and `PDN_MACRO_CONNECTIONS` coverage). Experimental
  `config_3sram.json` requires `--allow-subset` and emits an explicit warning that
  `u_la_fuzz.u_la_sram` is omitted.

## 2. Production Multi-SRAM PDN, Slew Repair, and Active Hardware Source List

All production physical scripts live at the frozen repository root (audited byte-for-byte by
`v02/verif/check_source_manifest.py` against `v02/spec/source_manifest.json` and preserved
unchanged since `v0.4.1-silicon` commit `734b7c4`):

| Frozen Production File | Role in `v0.4.1` LibreLane Flow |
|---|---|
| `librelane_plugin_sram_pdn.py` | Registers custom steps `Project.ExtendPowerStripes`, `Project.RepairSramSlewPostGRT`, and `Project.IRDropReport` with newline-safe `CHECK_LEFS_LIST` handling. |
| `odb_stripes.py` | Corridor-aware multi-SRAM Metal4 PDN stripe extender: groups vertically overlapping SRAMs into X-corridors, validates orientation/alignment upfront, checks `point_inside_any_sram()` across all macros, and deduplicates rail vias. |
| `odb_buffer_sram_inputs.py` & `repair_sram_slew_postgrt.tcl` | Surgical post-GRT SRAM input buffer insertion (`buf_2` + `300 um` HPWL fanout guard) eliminating all SRAM `.lib` max-transition violations across slow/typ/fast corners (`0/0/0`). |
| `irdrop_lef.py` & `irdrop_db.tcl` | Generates GDS Metal4 check-LEFs (handling non-Metal4 macros cleanly) and builds the post-route OpenROAD check database for `Project.IRDropReport`. |
| `src/config.json` & `src/pdn_cfg.tcl` | Production 4-SRAM LibreLane configuration (unmodified official `base.sdc`, `MAX_FANOUT_CONSTRAINT = 8`, `MAX_TRANSITION_CONSTRAINT = 0.75 ns`) and 8-rule macro PDN script. |

**Active tapeout Verilog source list (`info.yaml`):** `14` Verilog files (`braavos_v02_top.v`,
`braavos_v02_barrel_core.v`, `braavos_v02_pin_fe.v`, `braavos_v02_la_fuzzer.v`,
`braavos_v02_dpll.v`, `ext1_pin_glitch_filter.v`, `ext2_thread_xbar_dma.v`,
`ext3_tcam_auto_fuzzer.v`, `braavos_pair.v`, `braavos_host_spi.v`, `braavos_byte_engine.v`,
`braavos_crc.v`, `braavos_fifo.v`, `sram_bb.v`) plus header `braavos_v02_defs.vh`. Three legacy
`v0.1` files in `src/` (`project.v`, `braavos_bit_engine.v`, `braavos_store.v`) are excluded by
`info.yaml` and inactive in the `v0.4.1` build, retained untouched solely to preserve the frozen
silicon tree.

Unit test status: `python3 v02/physical/test_pdn_v02.py` passes 5/5 tests against a mock OpenDB
block, and official Cloud CI GDS Run `53101752250` (`734b7c4`) + reverification Run `53217822005`
(`6b52869`) confirmed all 4 SRAMs grouped cleanly into 2 corridors with `0` alignment warnings,
`0` `PSM-0043`/`PSM-0069` errors at Step-60 IR-drop sign-off (`0.272 mV` worst static drop,
`100%` `VPWR`/`VGND` connectivity), and `0/0/0` SRAM `.lib` slew violations.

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

## 4. LibreLane 3.1.0 hardening runs (`2026-12-25` to `2026-12-26`)

Archived reports live under `v02/physical/results/` (`2026-12-25_4sram_librelane-3.1.0/`,
`2026-12-26_4sram_v03_run3/`, and `2026-12-26_4sram_v03_run4/`; LibreLane 3.1.0 Docker,
`ihp-sg13cmos5l`, 8x4 tiles, 16.667 ns clock):

- **Run 1 (`run1_stock_failed/`, commit `8048af1`):** Failed at step 8 (`YosysSynthChecks`) due
  to shared `integer j` across combinational and clocked blocks in `ext2_thread_xbar_dma.v`
  (fixed via `j_comb`/`j_seq` in `v0.3.0-beta.1`).
- **Run 2 (`run2_diagnostic/`, commit `8048af1`, `ERROR_ON_SYNTH_CHECKS=false`):** Completed all
  72 steps at `67.5%` core utilization (`61.8%` stdcells), 3-corner 60 MHz closure (`+0.639 ns`
  slow setup, `+6.616 ns` typ setup, `+0.158 ns` fast hold, `0 ns` TNS), `0` router DRC /
  antenna / LVS, `0.35 mV` VPWR / `0.29 mV` VGND IR drop (`21.3 mW`), and `1,114` slow-corner
  max-slew violations (`1,105` above `1.0 ns`; `19` SRAM pins above `0.595 ns`).
- **Run 3 (`2026-12-26_4sram_v03_run3/`, commit `364b473`, stock 4-SRAM):**
  - Stock `YosysSynthChecks` passed with `0` problems and Tiny Tapeout precheck passed `10/10`
    (`0` KLayout DRC/route DRC/antenna/LVS/PDN errors).
  - Exited `1` due to a single slow-corner setup miss of `-0.125 ns` (`h_req -> rd_q1[3]`), `2`
    SRAM pins above `0.595 ns`, and `7/8` GL tests failing on internal RTL probes.
- **Run 4 (`2026-12-26_4sram_v03_run4/`, commit `9f7c47a`, stock 4-SRAM — GREEN SIGN-OFF):**
  - **LibreLane exited `0` (stock, 0 flow errors, 0 `YosysSynthChecks` problems)** at `70.4%`
    utilization (`65.2%` stdcells, `91,050` insts, `2,166,160 um` wirelength).
  - **3-corner 60 MHz timing ALL MET (`0.000 ns` setup/hold TNS):**
    - Slow (`1.08V, 125C`): setup WNS **`+0.893 ns`** (`h_req -> rd_q1[13]`, `~63.4 MHz` worst
      corner), hold WNS **`+0.444 ns`**.
    - Typical (`1.20V, 25C`): setup WNS **`+6.749 ns`** (`~100.8 MHz`), hold WNS **`+0.181 ns`**.
    - Fast (`1.32V, -40C`): setup WNS **`+9.995 ns`**, hold WNS **`+0.035 ns`** (note: thin
      `35 ps` hold margin; `GRT_RESIZER_HOLD_SLACK_MARGIN` is `0.05`).
  - **Slew & DRV:** **0 SRAM pin slew violations in any corner**; `0/0` typ/fast slew; `0`
    max-cap; slow-corner standard-cell slew reduced from `1,849` (Run 3) to `33` vs `0.75 ns`
    (only `6` pins above `1.0 ns`, worst `1.155 ns`, within the `1.5 ns` cell library limit);
    `1` max-fanout (`9` vs `8`).
  - **Physical sign-off & Precheck:** **10/10 official Tiny Tapeout precheck PASS** (`0` KLayout
    SG13CMOS5L DRC, `0` pin-label, `0` zero-area), **0 IHP KLayout antenna deck violations**
    (`run_drc.py --antenna_only`, clearing OpenROAD's single heuristic Metal2 `209.87/200`
    flag), `0` router DRC, `0` LVS, `0` PDN connectivity errors (`VPWR 0.28 mV / 0.02%`,
    `VGND 0.24 mV / 0.02%`, `22.4 mW` typ).
  - **Post-layout PDK Gate-Level Simulation (`GATES=yes`, `iverilog 13`, `4,211` real IHP PDK
    flops randomized):** **8/8 PASS** on `.nl.v` (`POWERUP_SEED=1` and `POWERUP_SEED=42`) and
    **8/8 PASS** on `.pnl.v` (`POWERUP_SEED=1`, functional sim without SDF using patched
    simulation copies because the behavioral SRAM model lacks `VDD!`/`VDDARRAY!`/`VSS!` ports).
  - **Staging fix applied post-Run 4:** Run 4 exposed that `stage_tapeout.py` unconditionally
    set `-DUSE_POWER_PINS` in the staged Makefile (breaking Tiny Tapeout's `.nl.v` `gl_test`)
    and `tb_v02.v` tied `inout VPWR/VGND` to constants. Fixed in `stage_tapeout.py`
    (`USE_POWER_PINS ?= 0`, `COCOTB_PLUSARGS`, wire ties for `VPWR`/`VGND`) and `tb_v02.v`
    with zero RTL changes.

## 5. Production Staging Recipe (`v02/physical/stage_tapeout.py`) & Summary Audit

`v02/physical/stage_tapeout.py` stages a self-contained Tiny Tapeout `ttihp27a` submission tree
with strict production safeguards:

- **Frozen production inputs (`H7`):** Copies the frozen root `info.yaml`, `src/config.json`,
  `src/pdn_cfg.tcl`, `librelane_plugin_sram_pdn.py`, `odb_buffer_sram_inputs.py`,
  `repair_sram_slew_postgrt.tcl`, `odb_stripes.py`, `irdrop_lef.py`, and `irdrop_db.tcl`,
  verifying exact SHA-256 parity on every staged physical file.
- **Isolated custom-step verification (`H7`):** Runs an isolated subprocess (`python3 -I` with
  the repository root stripped from `sys.path`) confirming that every `Project.*` step in
  `src/config.json` (`Project.ExtendPowerStripes`, `Project.RepairSramSlewPostGRT`,
  `Project.IRDropReport`) registers from the staged `librelane_plugin_sram_pdn.py` and resolves
  its helpers inside the staged directory.
- **Experimental 3-SRAM guard (`M4`):** Production staging blocks `--mode 3sram` unless
  `--experimental-allow-subset` is explicitly passed (because frozen RTL instantiates all 4
  SRAM macros while `config_3sram.json` omits `u_la_fuzz.u_la_sram`).
- **Safe atomic staging destinations (`M5`):** Builds in a temporary sibling directory, verifies
  plugins and `iverilog` compile checks before promotion, writes `.braavos_stage_marker`, refuses
  unsafe destinations (`$HOME`, `/`, repo root, ancestors, unsafe symlinks), and requires
  `--force` plus an existing `.braavos_stage_marker` to overwrite a non-empty target.

Reproducing the staged `v0.4.1` 4-SRAM flow on a Docker host with `tt-support-tools`:

```bash
# 1. Stage production 4-SRAM submission (copies frozen root plugins + slew-repair helpers,
#    runs isolated step registration & iverilog checks, writes .braavos_stage_marker)
python3 v02/physical/stage_tapeout.py --mode 4sram --out /tmp/tt_braavos_v041_stage

#    (Optional experimental subset only — blocked without --experimental-allow-subset:)
# python3 v02/physical/stage_tapeout.py --mode 3sram --experimental-allow-subset --out /tmp/tt_braavos_3sram_exp

# 2. Initialize staged folder as a git repo and clone tt-support-tools (`main` branch) into tt/
cd /tmp/tt_braavos_v041_stage
git init && git add . && git commit -m "stage v0.4.1 production 4-SRAM"
git clone https://github.com/TinyTapeout/tt-support-tools.git tt

# 3. Run local LibreLane hardening + Tiny Tapeout submission + official precheck (KLayout DRC)
#    Note: precheck.py reads PDK_ROOT from the environment (no --pdk-root flag) and expects
#    to run from tt/precheck against the tt_submission/ output produced by --create-tt-submission.
export PDK=ihp-sg13cmos5l
export PDK_ROOT="${PDK_ROOT:-$HOME/ttsetup/pdk}"
python3 tt/tt_tool.py --create-user-config --pdk "$PDK"
python3 tt/tt_tool.py --harden --pdk "$PDK"
python3 tt/tt_tool.py --create-tt-submission --pdk "$PDK"
(cd tt/precheck && python3 precheck.py --gds ../../tt_submission/tt_um_lucasew0_braavos_v02.gds --tech "$PDK")

# 4. Run post-layout gate-level simulation (requires Tiny Tapeout's iverilog 13 build;
#    uses the non-power-pinned .nl.v netlist matching ttihp27a gl_test and USE_POWER_PINS=0)
cp runs/wokwi/final/nl/tt_um_lucasew0_braavos_v02.nl.v test/gate_level_netlist.v
make -C test GATES=yes WAVES=0 POWERUP_SEED=1
make -C test GATES=yes WAVES=0 POWERUP_SEED=42

# 5. Summarize the run (reports PASS, WARN, FAIL, or INCOMPLETE if mandatory metrics are missing/null)
python3 /path/to/repo/v02/physical/parse_librelane_summary.py runs/wokwi
```

Post-hardening sign-off checklist (`v0.4.1` verified in Cloud CI Run `53101752250` on `734b7c4`
and reverified in Run `53217822005` on `6b52869`, `53/53` strict PASS):

1. Stock `YosysSynthChecks` passes with `0` errors and `0` inferred latches.
2. `Project.ExtendPowerStripes` groups all 4 SRAMs into 2 X-corridors with `0` alignment warnings
   and Step-60 `Project.IRDropReport` confirms `0` `PSM-0043`/`PSM-0069` errors (`0.272 mV` worst
   static IR drop, `100%` `VPWR`/`VGND` connectivity).
3. 3-corner 60 MHz OpenSTA closes (`+1.167 ns` slow setup / `64.52 MHz` internal Fmax, `+0.109 ns`
   fast hold) with **`0/0/0` SRAM `.lib` max-slew violations** (`Project.RepairSramSlewPostGRT`),
   `0` max-cap, and `0` max-fanout across slow, typ, and fast corners.
4. Official Tiny Tapeout precheck (`10/10` exact names, `0` KLayout SG13CMOS5L DRC, `0` pin-label,
   `0` zero-area), Netgen LVS (`0`), router DRC (`0`), and antenna (`0`) pass cleanly.
5. Hosted post-layout gate-level simulation (`make -C test GATES=yes WAVES=0` on `.nl.v`) passes
   `8/8`, and `signoff_audit.py --mode release` confirms `53/53` strict gates PASS with complete
   OpenSTA slew row-count reconciliation (`parse_librelane_summary.py` reports `INCOMPLETE` if
   any mandatory corner, IR-drop, DRC, LVS, or antenna field is absent or null).
