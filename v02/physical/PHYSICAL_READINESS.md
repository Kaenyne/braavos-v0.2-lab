# BRAAVOS v0.2 Hybrid — 60 MHz Physical Readiness & Hardening Guide

**Target:** Tiny Tapeout `ttihp27a` · IHP `sg13cmos5l` · **8×4 tiles** (`1724.16 × 710.64 µm`, core `1718.40 × 703.08 µm`) · **60 MHz** (`16.667 ns`) · **4× `RM_IHPSG13_1P_512x16_c2_bm_bist`** (with validated 3-SRAM fallback)

---

## 1. Readiness Summary & Deliverables Inventory

All physical blockers for multi-SRAM 60 MHz LibreLane hardening have been audited, solved, mathematically validated, and unit-tested under `v02/physical/`:

| Deliverable | Path | Purpose & Verified Status |
|---|---|---|
| **Multi-SRAM PDN Audit** | `v02/physical/PDN_AUDIT.md` | Line-by-line audit of v0.1 PDN stack — uncovered **5 multi-SRAM bugs in `odb_stripes.py`** (including stacked-SRAM Pass-2 stripe/via clobbering & global `sram_cols` misalignment masking). |
| **Patched PDN/IR-Drop Stack** | `odb_stripes_v02.py`, `librelane_plugin_sram_pdn_v02.py`, `irdrop_lef_v02.py`, `irdrop_db_v02.tcl`, `pdn_cfg_v02.tcl` | Corridor-aware multi-SRAM drop-in replacements; **5 / 5 unit tests PASS** (`test_pdn_v02.py`). |
| **Primary 4-SRAM Floorplan** | `config_4sram.json` + `floorplan_4sram.svg` | Dual-corridor perimeter layout (`x = 3.36 µm` & `x = 1352.16 µm`); **9 / 9 validator checks PASS** (`0.000 µm` PDN & site-grid error). |
| **Fallback 3-SRAM Floorplan** | `config_3sram.json` + `floorplan_3sram.svg` | Compact 3-SRAM fallback (shared BE + LA SRAM #3); **9 / 9 validator checks PASS** (`--allow-subset`). |
| **Tiny Tapeout Manifest** | `v02/physical/info_v02.yaml` | Complete `ttihp27a` `info.yaml` for `tt_um_lucasew0_braavos_v02` (`60 MHz`, `8x4` tiles, v0.1-compatible pinout). |
| **Floorplan Validator & SVG** | `v02/physical/validate_floorplan.py` | Exact `Decimal`-arithmetic check of containment, overlaps, `0.48×3.78 µm` sites, `44.96 µm` PDN pitch, Verilog hierarchy match, and `PDN_MACRO_CONNECTIONS` coverage. |
| **Yosys `ltp` Timing Audit** | `audit_timing_depth.ys`, `generate_timing_report.py`, `timing_depth_report.json` | Exact combinational gate depth vs proven 60 MHz v0.1 (**71 vs 77 NAND; 35 vs 38 CMOS**) + **caught P0 1-line `u_code_sram_{lo,hi}.A_MEN` setup fix (`28 -> 4` CMOS gates)**. |
| **Compact Log Parser** | `parse_librelane_summary.py` + `test_parse_librelane_summary.py` | Compresses any LibreLane run directory or log into **≤ 25 lines** (area, 3-corner WNS/TNS, top-5 paths, DRC/LVS/Antenna/IR-drop); **3 / 3 unit tests PASS**. |

---

## 2. Validated 8×4 Floorplan Geometry (4-SRAM Primary & 3-SRAM Fallback)

### Key Lattice Identity (Site Grid ∩ PDN Pitch)
- IHP `sg13cmos5l_stdcell` site: **`0.48 µm × 3.78 µm`**
- Tiny Tapeout `ttihp27a` 8×4 die: **`1724.16 × 710.64 µm`** (`3592 × 0.48` by `188 × 3.78`)
- Core box (`LEFT/RIGHT_MARGIN_MULT=6`, `TOP/BOTTOM_MARGIN_MULT=1`): **`[2.88, 3.78, 1721.28, 706.86] µm`** (`1718.40 × 703.08 µm`)
- PDN vertical pitch (`PDN_VPITCH = 44.96 µm = 4 × 11.24 µm` SRAM column pitch): notice `44.96 / 0.48 = 93.6667` is **not** an integer, so exact simultaneous site-grid AND PDN-pitch alignment occurs every:
  $$\operatorname{lcm}(0.48, 44.96) = 3 \times 44.96 = 134.88\ \mu\text{m} = 281 \times 0.48\ \mu\text{m}$$
- Placing Left Corridor at `x = 3.36 µm` (`m = 0`) and Right Corridor at `x = 3.36 + 10 × 134.88 = 1352.16 µm` (`m = 10`, `30 × PDN_VPITCH`) achieves **`0.000 µm` site error AND `0.000 µm` PDN phase error**!

### Exact Macro Placement Table (`config_4sram.json`)

| Exact Flattened Instance Name | Role | Location `[x, y]` (µm) | Orient | Pin Face | Site Index `(x, y)` | PDN Pitch Offset |
|---|---|---|---:|---:|---:|---:|
| `u_core.u_code_sram_lo` | Code Store LO16 (SRAM #1) | `[3.36, 3.78]` | `FS` | TOP (`195.08`) | `(7, 1)` | `0 × 44.96` |
| `u_core.u_code_sram_hi` | Code Store HI16 (SRAM #2) | `[3.36, 396.90]` | `N` | BOTTOM (`396.90`) | `(7, 105)` | `0 × 44.96` |
| `u_be_sram` | Byte-Engine SRAM (#3) | `[1352.16, 3.78]` | `FS` | TOP (`195.08`) | `(2817, 1)` | `30 × 44.96` |
| `u_la_fuzz.u_la_sram` *(4-SRAM only)* | RLE LA / Fuzzer SRAM (#4) | `[1352.16, 396.90]` | `N` | BOTTOM (`396.90`) | `(2817, 105)` | `30 × 44.96` |

### Verified Routing Channels & Area Metrics
- **Central standard-cell sea:** `1112.00 × 703.08 µm` (`781.8k µm²` continuous open core!)
- **Vertical pin-facing bay (left & right corridors):** `201.82 µm` (5× above 40 µm floor)
- **Top Tiny Tapeout I/O pin corridor clearance:** `118.66 µm` unobstructed below all top-edge signal pins (`ui_in`, `uo_out`, `uio_*`, `clk`, `rst_n`)
- **East core margin:** `132.32 µm`
- **Shared X-corridors:** Only **2 corridors** carry SRAM Metal4 power stripes (halving Metal4 blockage vs. 4 separate columns!)
- **Macro area:** `181,199 µm²` (`15.00%` core / `14.79%` die) for 4-SRAM; `135,900 µm²` (`11.25%` core / `11.09%` die) for 3-SRAM
- **Visual maps:** Open `v02/physical/floorplan_4sram.svg` and `v02/physical/floorplan_3sram.svg`

---

## 3. Yosys `ltp` Combinational Timing-Depth Audit (v0.1 vs. v0.2)

Reproduce anytime from repo root:
```bash
yosys -s v02/physical/audit_timing_depth.ys > /tmp/audit_timing_depth.log 2>&1
python3 v02/physical/generate_timing_report.py --log /tmp/audit_timing_depth.log
```

### Side-by-Side Logic Depth Comparison (`ltp -noff`, excluding FFs, latches, SRAM blackboxes)

| Module | v0.1 NAND Depth | v0.1 CMOS Depth | v0.2 NAND Depth | v0.2 CMOS Depth | Assessment |
|---|---:|---:|---:|---:|---|
| **Full Flattened Top** | **77** (`tt_um_lucasew0_braavos`) | **38** | **71** (`tt_um_lucasew0_braavos_v02`) | **35** | **v0.2 is 6 NAND / 3 CMOS SHALLOWER than proven 60 MHz v0.1** |
| **Core Engine** | **60** (`braavos_bit_engine`) | **30** | **63** (`braavos_v02_barrel_core`) | **30** | Matches v0.1 CMOS depth (`30 == 30`) |
| **Pin Front-End** | — | — | **40** (`braavos_v02_pin_fe`) | **17** | Very shallow (high 60 MHz margin) |
| **RLE LA & Fuzzer** | — | — | **49** (`braavos_v02_la_fuzzer`) | **24** | Clean (24-bit `fuzz_cnt` adder) |
| **Byte-Engine (reused)** | **59** | **29** | **59** | **29** | Proven 60 MHz in v0.1 |
| **CRC (reused)** | **42** | **19** | **42** | **19** | Proven 60 MHz in v0.1 |
| **Worst SRAM-Output (`A_DOUT -> FF`)** | — | **6** | — | **9** | `u_code_sram.A_DOUT -> ex_ir` is **0 gates**! `bus_rdata -> u_be.fz` is 9 CMOS (safe) |
| **Worst SRAM-Input (`FF -> SRAM`)** | — | **1** | **53** | **28** | **P0 ACTION ITEM BELOW (`u_code_sram_{lo,hi}.A_MEN`)** |

### Pre-Hardening Surgical RTL Recommendations (Before Promotion to `src/`)
1. **[P0 — HIGHEST LEVERAGE] Speculative Code-SRAM Read (`v02/rtl/braavos_v02_barrel_core.v:241–242`):**
   - **Problem:** `if_can_fetch` gates `sram_{lo,hi}_men` (`A_MEN`) with `!if_killed_by_ex`, creating a **28 CMOS / 53 NAND** path from `u_core.t_out -> u_pin_fe -> EX -> ex_flush_same -> A_MEN`. Because `RM_IHPSG13_1P_512x16_c2_bm_bist` has a large slow-corner `A_MEN` setup time (~2–3 ns), this path is the #1 slow-corner risk at 60 MHz.
   - **1-line fix (0 behavior change):** Remove `!if_killed_by_ex` from `if_can_fetch` (used by `sram_lo_men`/`sram_hi_men`) and keep `&& !if_killed_by_ex` only on `id_valid <= if_can_fetch && !if_killed_by_ex;`. Reading with `A_WEN=0` never modifies SRAM contents and is cleanly squashed in ID — slashing `A_MEN` depth from **28 CMOS -> ~4 CMOS** (+3.5–4.5 ns slow-corner setup margin!).
2. **[P1 — OPTIONAL] Break `fe_uo_proto` Loopback (`v02/rtl/braavos_v02_pin_fe.v:72`):**
   - **Problem:** `src_vec` reads combinational `fe_uo_proto` (driven by `u_core.t_out` via a 16:1 mux) back into `lane_in_flat` (32:1 mux), accounting for ~11 CMOS levels on the #1 overall path (`35 CMOS / 71 NAND`, `u_core.t_out[3][1] -> u_core.t_rpt_cnt[0][5].D`).
   - **1-line fix:** Register `uo_obs_r <= fe_uo_proto;` (matching `uio_s2`) for `src_vec`, dropping max full-chip depth from **35 CMOS -> ~24 CMOS** (+2 ns slow-corner headroom).

---

## 4. Copy-Paste Local LibreLane 60 MHz Hardening Commands

Run on any Linux/WSL2 host with Docker and Tiny Tapeout `tt-support-tools` (`ttihp27a`, LibreLane `3.1.0rc1` / `ttihp27a` tag):

### Step 1 — Verify Pre-Hardening Gates Locally (No Docker Needed, < 5s)
```bash
# 1. Verify multi-SRAM PDN & IR-drop patches (5/5 tests)
python3 v02/physical/test_pdn_v02.py

# 2. Verify floorplan geometry, PDN alignment, Verilog names, and PDN_MACRO_CONNECTIONS (9/9 checks)
python3 v02/physical/validate_floorplan.py v02/physical/config_4sram.json \
    --svg v02/physical/floorplan_4sram.svg

# 3. Verify compact log parser (3/3 tests)
python3 v02/physical/test_parse_librelane_summary.py

# 4. Run full v0.2 cocotb RTL regression (6/6 tests)
make -C v02/test
```

### Step 2 — Stage BRAAVOS v0.2 Into a Hardening Branch (Do Not Clobber `v0.1-baseline`)
```bash
git checkout -b harden/v02-60mhz

# Stage v0.2 RTL into src/ alongside reused v0.1 mid-plane modules
cp v02/rtl/braavos_v02_*.v v02/rtl/braavos_v02_defs.vh src/

# Install v0.2 Tiny Tapeout manifest, 4-SRAM floorplan config, and multi-SRAM PDN plugin stack
cp v02/physical/info_v02.yaml info.yaml
cp v02/physical/config_4sram.json src/config.json
cp v02/physical/pdn_cfg_v02.tcl src/pdn_cfg_v02.tcl
cp v02/physical/librelane_plugin_sram_pdn_v02.py librelane_plugin_sram_pdn.py
cp v02/physical/odb_stripes_v02.py odb_stripes_v02.py
cp v02/physical/irdrop_lef_v02.py irdrop_lef_v02.py
cp v02/physical/irdrop_db_v02.tcl irdrop_db_v02.tcl
```

### Step 3 — Run Local Tiny Tapeout `ttihp27a` Hardening & Precheck
```bash
# One-time setup (if not already cloned):
# git clone -b ttihp27a https://github.com/TinyTapeout/tt-support-tools tt
export PDK=ihp-sg13cmos5l
export PDK_ROOT="${PDK_ROOT:-$HOME/ttsetup/pdk}"

# Generate LibreLane user config & run full 60 MHz RTL-to-GDS flow
python3 tt/tt_tool.py --create-user-config --pdk $PDK
python3 tt/tt_tool.py --harden --pdk $PDK

# Summarize the entire run in <= 25 lines (ideal for pasting into PRs / AI debugging!)
python3 v02/physical/parse_librelane_summary.py runs/wokwi

# Run Tiny Tapeout precheck (KLayout DRC, pin check, zero-area, manifest)
python3 tt/tt_tool.py --create-svg --pdk $PDK
```

### Step 4 — Post-Hardening Sign-Off Checklist
1. **ExtendPowerStripes log (`runs/wokwi/*-project-extendpowerstripes/*.log`):** Confirm `discovered 4 SRAM macro(s) grouped into 2 X-corridor(s)`, zero misalignment warnings, and clean `tidy` counts.
2. **IR-Drop (`runs/wokwi/*-project-irdropreport/irdrop.rpt`):** Confirm `All shapes on net VPWR/VGND are connected`, `0` PSM-0043/PSM-0069 errors, and worst static drop < 10 mV.
3. **3-Corner STA (`parse_librelane_summary.py runs/wokwi`):** Confirm `setup WNS >= 0.0 ns` at `nom_slow_1p08V_125C` and `hold WNS >= 0.0 ns` at `nom_fast_1p32V_m40C`.
   - *If slow setup fails on `u_code_sram_{lo,hi}.A_MEN`:* apply the P0 1-line fix from Section 3.
   - *If routing congestion overflows with 4 SRAMs:* switch `src/config.json` to `v02/physical/config_3sram.json` and time-share `u_be_sram` with RLE LA.
4. **Gate-Level Simulation (`GATES=yes`):** Re-run `v02/test` against `runs/wokwi/final/nl/tt_um_lucasew0_braavos_v02.nl.v` with `sg13cmos5l_stdcell` + IHP SRAM behavioral models to verify 6/6 functional equivalence.
