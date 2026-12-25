# BRAAVOS v0.2 — Multi-SRAM PDN & IR-Drop Plugin Audit

**Scope:** Line-by-line audit of the v0.1 physical PDN & IR-drop stack for scaling from **1×** to **3–4× `RM_IHPSG13_1P_512x16_c2_bm_bist`** SRAM macros on Tiny Tapeout `ttihp27a` (IHP `sg13cmos5l`, 8×4 tiles, single-layer vertical Metal4 PDN).

**Audited Files:**
- `odb_stripes.py` (730 lines)
- `librelane_plugin_sram_pdn.py` (120 lines)
- `irdrop_lef.py` (63 lines)
- `irdrop_db.tcl` (8 lines)
- `src/pdn_cfg.tcl` (196 lines)
- `src/config.json` (146 lines)

---

## 1. Executive Verdict

| File | Hardcodes `"sram"`? | Safe for 3–4 SRAMs As-Is? | Bugs / Gaps Found | Drop-In v0.2 Patch |
|---|:---:|:---:|---:|---|
| `odb_stripes.py` | No (uses `is_sram()`) | **NO** (unsafe when stacked vertically) | **5** (2 Critical, 1 High, 2 Medium) | `v02/physical/odb_stripes_v02.py` |
| `librelane_plugin_sram_pdn.py` | No (iterates `MACROS`) | Partial (space-path & option gaps) | **2** (Medium/Low) | `v02/physical/librelane_plugin_sram_pdn_v02.py` |
| `irdrop_lef.py` | No (master-level) | Partial (crashes on non-M4 macros) | **3** (Low/Medium) | `v02/physical/irdrop_lef_v02.py` |
| `irdrop_db.tcl` | No | Yes (except whitespace paths) | **1** (Low) | `v02/physical/irdrop_db_v02.tcl` |
| `src/pdn_cfg.tcl` | No (`set_global_connections`) | **Yes** | **0** (added sanity log) | `v02/physical/pdn_cfg_v02.tcl` |
| `src/config.json` | **YES** (`"sram"` @ L74, L88–89) | **NO** | **2** (Critical) | `v02/physical/config_{4,3}sram.json` |

---

## 2. Detailed Line-by-Line Findings

### A. `odb_stripes.py` (5 Multi-SRAM Bugs)

#### Finding 1 — **CRITICAL**: Pass-2 Stacked-SRAM Clobbering of Pass-1 Stripes, Pin Boxes & Rail Vias
- **Lines:** `odb_stripes.py:538–540`, `odb_stripes.py:592–634` (specifically `L592`, `L597–619`, `L625–631`)
- **What happens:**
  - `allocate_sram(inst, grid)` runs independently for each SRAM instance (`L538–540`) without grouping vertically stacked SRAMs that share an X-corridor (e.g., `u_core.u_code_sram_lo` at `[3.36, 3.78]` and `u_core.u_code_sram_hi` at `[3.36, 396.90]`).
  - During Pass 1 (`u_code_sram_lo`), `L619` appends the newly created full-height Metal4 stripes back into `stripes`.
  - During Pass 2 (`u_code_sram_hi`, same X), `L592` computes `crossing = [b for b in stripes if b.xMax() > x0 and b.xMin() < x1]`, which **matches and destroys every stripe, pin box, and rail via that Pass 1 just created** (`L601–616`) — directly contradicting the author's comment on `L594–596` (*"a second SRAM on the same columns (which finds nothing to replace)"*).
  - If two stacked SRAMs ever pick slightly different column subsets (due to asymmetric pin/rail obstructions), Pass 2 deletes Pass 1's stripes and leaves Pass 1 under-powered or shorted.
- **Fix (`odb_stripes_v02.py`):** Group vertically overlapping SRAMs into X-corridors (`group_sram_corridors`), run `allocate_corridor()` **once per corridor** on the intersection of legal power columns across all SRAMs in that corridor, and execute stripe replacement & rail-via generation **once per corridor**.

#### Finding 2 — **CRITICAL**: Global Flattened `sram_cols` Masks Stacked-SRAM Off-Column Shorts
- **Lines:** `odb_stripes.py:138`, `odb_stripes.py:150–160`, `odb_stripes.py:172–173`, `odb_stripes.py:209–221`
- **What happens:**
  - `sram_cols = {"VPWR": [], "VGND": []}` merges every SRAM instance's columns into one flat global list (`L160`, `L173`).
  - `on_sram_column(x0, x1, nn)` (`L216–221`) iterates over each `sram_boxes` entry and checks `any(... for (c0, c1) in sram_cols[nn])`.
  - If two vertically overlapping SRAMs are accidentally offset in X (e.g., `x = 3.36` and `x = 4.32`), a stripe on `SRAM_A`'s column passes `on_sram_column()` when checking `SRAM_B` because `SRAM_A`'s column is present in the global `sram_cols` union — silently permitting a Metal4 short across `SRAM_B`!
- **Fix (`odb_stripes_v02.py`):** Store columns **per SRAM instance** in `sram_entries`, and require `on_sram_column(x0, x1, nn)` to match a same-net column inside **each** crossed SRAM instance independently.

#### Finding 3 — **HIGH**: Rail-Via Creation Only Guards Current Macro `ib` (Not All `sram_rects`) & Lacks Deduplication
- **Lines:** `odb_stripes.py:317–325` (`tidy`), `odb_stripes.py:624–631` (SRAM loop)
- **What happens:**
  - `L626` checks `(r.yMax() <= ib.yMin() or r.yMin() >= ib.yMax())` against ONLY the current macro bbox `ib`, ignoring all other macros in `sram_rects`.
  - `tidy()` (`L317–325`) checks `near_pin_face(cx, ry)` but never checks `sram_rects` at all.
  - Any Metal1 rail segment overlapping another stacked SRAM can receive illegal `Via1+Via2+Via3` stacks inside the macro, and multiple passes lack `(cx, ry)` coordinate deduplication.
- **Fix (`odb_stripes_v02.py`):** Enforce `point_inside_any_sram(cx, ry)` across ALL `sram_rects` in both corridor rail-via placement and `tidy()`, plus exact `(cx, ry)` deduplication via `placed_via_coords`.

#### Finding 4 — **MEDIUM**: Late Orientation Guard (`R0` / `MX` Only) Runs After Coordinate Extraction
- **Lines:** `odb_stripes.py:125–132`, `odb_stripes.py:148–160`, `odb_stripes.py:365–383`, `odb_stripes.py:571–575`
- **What happens:**
  - `odb_stripes.py` only supports `R0` (`N`) and `MX` (`FS`), which preserve macro X coordinates (`ox + box.xMin()`).
  - However, `macro_pin_xs` (`L125–132`), `sram_cols` (`L148–160`), and `allocate_sram()` (`L365–383`, called at `L540`) all compute X coordinates *before* the orientation check at `L571`.
- **Fix (`odb_stripes_v02.py`):** Move orientation validation (`R0` / `MX`) to **Step 0** before reading any macro geometry.

#### Finding 5 — **MEDIUM**: Missing Fail-Fast Stacked-SRAM Corridor Alignment Check
- **Lines:** `odb_stripes.py:538–540`
- **What happens:** On SG13CMOS5L's single-layer Metal4 PDN, vertically stacked SRAMs MUST share aligned power columns (identical X for identical masters). `odb_stripes.py` never validates this upfront, allowing floorplan typos to propagate through P&R until KLayout DRC / LVS fails.
- **Fix (`odb_stripes_v02.py`):** `validate_corridor_alignment()` checks every vertical X-corridor at startup and raises a descriptive `ClickException` with exact µm delta `dx` if misaligned.

---

### B. `librelane_plugin_sram_pdn.py` (2 Findings)

- **Multi-SRAM Master Handling (`L102–105`):** Clean! Iterates `self.config["MACROS"].items()` by master cell name, so all 4 instances of `RM_IHPSG13_1P_512x16_c2_bm_bist` share one generated `RM_IHPSG13_1P_512x16_c2_bm_bist.check.lef`. Does NOT hardcode `"sram"`.
- **Finding 6 — MEDIUM (`L113` + `irdrop_db.tcl:3`):** Joins `CHECK_LEFS` with `" "` (`" ".join(...)`), which breaks Tcl list parsing if any PDK or workspace path contains spaces. Fixed in `librelane_plugin_sram_pdn_v02.py` + `irdrop_db_v02.tcl` using newline-delimited `CHECK_LEFS_LIST` (with backwards-compatible fallback).
- **Finding 7 — LOW (`L35–53`):** `ExtendPowerStripes` only exposes `EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER`, not `--sram-all-columns`. Added optional `EXTEND_STRIPES_SRAM_ALL_COLUMNS` (default `False`, mutually exclusive guard) in `librelane_plugin_sram_pdn_v02.py` in case 4-SRAM IR drop ever needs full-density array straps.

---

### C. `irdrop_lef.py` & `irdrop_db.tcl` (3 Findings)

- **Finding 8 — MEDIUM (`irdrop_lef.py:36`):** `if pins.is_empty() or not (pins - metal).is_empty(): raise ValueError(...)` crashes if a multi-macro config ever includes a non-SRAM macro without Metal4 pins. Fixed in `irdrop_lef_v02.py` to copy unmodified with a `[WARNING]` when `pins` is empty on `layer`, while keeping strict `(pins - metal).is_empty()` validation for SRAM macros.
- **Finding 9 — LOW (`irdrop_lef.py:47`):** `words[1] == layer` fails on compact LEF lines like `LAYER Metal4;` (no space before `;`). Fixed with `.rstrip(";")`.
- **Finding 10 — LOW (`irdrop_lef.py:62`):** Module-level `convert(...)` executes on import, preventing unit testing. Fixed with `if __name__ == "__main__":`.

---

### D. `src/pdn_cfg.tcl` & `src/config.json`

- **`src/pdn_cfg.tcl` (`L1–196`):** Fully multi-SRAM compatible as-is! `set_global_connections` (`L31`) iterates over all `PDN_MACRO_CONNECTIONS` entries, and omitting the per-macro PDN grid is required on SG13CMOS5L (`PDN_MULTILAYER = 0`) to avoid `PDN-0232`/`PDN-0233`. `v02/physical/pdn_cfg_v02.tcl` adds an explicit startup log enumerating all configured `PDN_MACRO_CONNECTIONS` so the PDN log confirms all 8 rules (4 SRAMs × 2 rails) are active.
- **`src/config.json` (`L74`, `L87–90`):** Hardcodes v0.1's single `"sram"` instance. Replaced in `v02/physical/config_4sram.json` and `v02/physical/config_3sram.json` with exact Yosys-flattened v0.2 hierarchical instance names (`u_core.u_code_sram_lo`, `u_core.u_code_sram_hi`, `u_be_sram`, `u_la_fuzz.u_la_sram`) and explicit escaped regex entries in `PDN_MACRO_CONNECTIONS`.

---

## 3. Unit Test Verification (`v02/physical/test_pdn_v02.py`)

Run from repository root:
```bash
python3 v02/physical/test_pdn_v02.py
```

All **5 / 5 unit tests PASS** (`0.09s`) using a mock OpenDB block modeling the exact `1724.16 × 710.64 µm` 8×4 die and `RM_IHPSG13_1P_512x16_c2_bm_bist` Metal4 column geometry:
1. `test_4sram_dual_corridor_no_clobber_no_duplicate_vias_no_inside_sram_vias`: Verified 4 SRAMs grouped into 2 X-corridors, 49 VPWR / 46 VGND clean full-height stripes, **0** vias inside any SRAM bbox, **0** duplicate vias.
2. `test_3sram_fallback_clean`: Verified 3 SRAMs across 2 corridors cleanly powered.
3. `test_misaligned_stacked_srams_fail_fast`: Verified `+0.96 µm` X-offset on a stacked SRAM immediately raises `StripeError("Stacked SRAM misalignment...")`.
4. `test_unsupported_orientation_fails_upfront`: Verified `R180` raises `StripeError` before geometry extraction.
5. `test_irdrop_lef_v02_compact_layer_and_obs_rewrite`: Verified `LAYER Metal4;` parsing and OBS rewriting.
