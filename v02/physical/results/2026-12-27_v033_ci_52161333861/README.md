# BRAAVOS v0.3.3 Official Cloud CI Physical Sign-Off (`5c15dbb`)

Official Tiny Tapeout `ttihp27a` (`sg13cmos5l`, 8×4 tiles, 4× 512×16 IHP SRAM macros, 60 MHz target) GitHub Actions build for frozen RTL commit `5c15dbbac3eb4dac4fa93b5b40cfa2bd39ba3514` (Workflow Run `52161333861`).

## Job Outcomes

| Job | Outcome | Duration | Notes |
|---|---|---|---|
| `gds` (LibreLane RTL-to-GDS) | **PASS** | 2h 20m 22s | Full synthesis, floorplan, PDN, place & route, STA, LVS, antenna |
| `precheck` (Tiny Tapeout Factory Precheck) | **PASS (10/10)** | 11m 31s | KLayout SG13CMOS5L DRC **0 violations**, pin/boundary/layer/cell/analog/Verilog checks all green |
| `gl_test` (Post-Layout Gate-Level Sim) | **PASS (8/8)** | 6m 00s | All 8 top-level pin-only cocotb tests pass on final routed netlist `tt_um_lucasew0_braavos_v02.v` |
| `viewer` (GitHub Pages deploy) | Pages 404 (non-silicon) | 18s | Optional GitHub Pages viewer skipped because Pages is not enabled on this fork |

## Key Sign-Off Metrics (`metrics.csv`)

| Metric | Value | Status |
|---|---|---|
| Worst Setup Slack (`nom_slow_1p08V_125C`, 60 MHz) | **+1.239 ns** (`WNS = 0.000 ns`, `TNS = 0.000 ns`) | **MET** |
| Typical Setup Slack (`nom_typ_1p20V_25C`, 60 MHz) | **+6.887 ns** (`WNS = 0.000 ns`, `TNS = 0.000 ns`) | **MET** |
| Fast Setup Slack (`nom_fast_1p32V_m40C`, 60 MHz) | **+9.676 ns** (`WNS = 0.000 ns`, `TNS = 0.000 ns`) | **MET** |
| Worst Hold Slack (`nom_fast_1p32V_m40C`) | **+0.116 ns** (`WNS = 0.000 ns`, `TNS = 0.000 ns`) | **MET** |
| Max Slew Violations (slow / typ / fast) | **48 / 9 / 1** | **Advisory** (down from 1,849 in Run 3; includes 5 slow / 4 typ / 1 fast SRAM input pin slews — worst `u_be_sram/A_DIN[10]` at `0.936 ns` slow — plus stdcell `_40275_/A2` at `1.582 ns` slow; see `README.md` & `docs/EVIDENCE_LEDGER.md` C4) |
| Max Fanout / Max Cap Violations | **0 / 0** | **CLEAN** |
| Routing DRC Errors | **0** | **CLEAN** |
| KLayout SG13CMOS5L DRC Violations | **0** | **CLEAN** |
| Antenna Violations (nets / pins) | **0 / 0** (75 diodes inserted) | **CLEAN** |
| LVS Errors (device / net / property / unmatched) | **0** | **CLEAN** |
| Die Utilization (total / stdcell) | **70.65% / 65.47%** (`45,854` stdcells + `4` SRAM macros) | Balanced |
| Total Power (`nom_typ_1p20V_25C`) | **22.44 mW** | Low power |
| Worst IR Drop (VPWR / VGND) | **0.345 mV / 0.444 mV** | Well within spec |

## Archived Files

- [`metrics.csv`](metrics.csv) — Raw LibreLane sign-off metrics table from `tt_submission/stats/metrics.csv`
- [`precheck_results.md`](precheck_results.md) — Official Tiny Tapeout 10/10 precheck summary
- [`gl_test_results.xml`](gl_test_results.xml) — Official post-layout gate-level cocotb JUnit XML (`8/8 PASS`)
