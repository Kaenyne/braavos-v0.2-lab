# Run 3: stock 4-SRAM sign-off, precheck and gate-level sim (2026-12-26)

**Status: FAIL. The stock flow completes all 72 steps but exits 1: setup is violated by 0.125 ns in the slow corner (1 endpoint).** Yosys checks are now clean, and full KLayout DRC passes. The Tiny Tapeout precheck passes 10 of 10 checks. Gate-level simulation is mostly inconclusive (1 of 8 tests can run to completion on the netlist).

## Setup
- Commit `364b473`, staged with `--mode 4sram`, no config overrides
- LibreLane 3.1.0 (Docker), `tt-support-tools` `main` at `18d8371`, IHP-Open-PDK `e73adb4045731ddec21634146d536380057f6a26` (the version the `ttihp27a` precheck action pins)
- Precheck: KLayout 0.30.8 and Magic 8.3.568, from the Tiny Tapeout pinned Nix environment
- Gate-level sim: Tiny Tapeout's iverilog 13.0 build, cocotb 2.1.0

## Compared with Run 2
Run 2 had `ERROR_ON_SYNTH_CHECKS: false`, older RTL and the old resizer settings.

| | Run 2 | Run 3 |
|---|---|---|
| Yosys check problems | 2 | **0** |
| Setup WNS slow / typ / fast | +0.639 / +6.616 / +9.985 ns | **-0.125** / +6.081 / +9.606 ns |
| Hold WNS slow / typ / fast | +0.805 / +0.404 / +0.158 ns | +0.812 / +0.388 / +0.157 ns |
| Max-slew violations, slow corner, at the run's own limit | 1,114 (1.0 ns limit) | 1,849 (0.55 ns limit) |
| ...of those, slew above 1.0 ns | 1,105 | **122** |
| ...of those, SRAM pins above the SRAM's 0.595 ns limit | 19 | **2** |
| Max fanout / max cap violations | 9 / 0 | 3 / 0 |
| Utilization total / standard cell | 67.5% / 61.8% | 69.9% / 64.6% |
| Synthesized cell area | 447,539 um^2 | 457,138 um^2 |
| Timing-repair buffer area | 166,170 um^2 | 182,686 um^2 |
| Hold / setup buffers | 8,019 / 189 | 8,244 / 0 |
| Router DRC / LVS / antenna | 0 / 0 / 0 | 0 / 0 / 0 |
| Magic illegal overlaps (non-fatal, not investigated) | 104 | 78 |
| IR drop VPWR / VGND (typ corner) | 0.35 / 0.29 mV | 0.30 / 0.34 mV |

The slew totals use different limits, so they are not directly comparable; the two rows below them are. The two SRAM pins still over the limit are `u_be_sram/A_ADDR[1]` (0.846 ns) and `u_be_sram/A_DIN[0]` (0.825 ns).

## Setup failure
| Slack (slow corner) | From | To |
|---|---|---|
| **-0.125 ns** | `h_req` | `rd_q1[3]` |
| +0.029 ns | `u_ext1.cfg_bypass[4]` | `u_ext2.u_dma1.dma_issue_rem[4]` |
| +0.212 ns | `u_ext1.cfg_bypass[4]` | `u_ext2.u_dma1.dma_issue_rem[3]` |

- After clock tree synthesis, setup repair with the 1.5 ns margin reported "No setup violations found" and added no setup buffers (`post_cts_timing_repair.log`). The path only fails with post-route parasitics.
- Run 2 used a 7.0 ns margin and did add setup buffers. The RTL and slew limit also changed, so the margin is a likely cause, not a proven one.

### Config settings that had no effect
| Setting | Why |
|---|---|
| `GRT_RESIZER_SETUP_SLACK_MARGIN` | Its step is off: `RUN_POST_GRT_RESIZER_TIMING` is `false` by default |
| `GRT_RESIZER_MAX_SLEW_MARGIN`, `GRT_RESIZER_MAX_CAP_MARGIN` | Not LibreLane 3.1.0 names (`GRT_DESIGN_REPAIR_MAX_SLEW_PCT` / `_CAP_PCT` are); that step is also off (`RUN_POST_GRT_DESIGN_REPAIR`) |
| `PL_RESIZER_MAX_SLEW_MARGIN`, `PL_RESIZER_MAX_CAP_MARGIN` | Deprecated names for `DESIGN_REPAIR_MAX_SLEW_PCT` / `_CAP_PCT`, which already default to 20 |

## SRAM power
`ExtendPowerStripes` grouped 4 SRAMs into 2 X-corridors with no alignment warnings. The final IR-drop step has 0 `PSM-0043` / `PSM-0069` and both nets are fully connected. The `PSM-0069` messages in `error.log` come from `GeneratePDN`, before the stripes are extended.

## Precheck
**Passed, 10 of 10 checks** (`precheck_results.md`, `precheck.log`). The SG13CMOS5L KLayout DRC, pin label and zero area decks all report 0 violations.

This is the second attempt. In the first, the other 9 checks passed but the Verilog syntax check could not start because `yowasp-yosys` was missing from `PATH` (a local setup mistake).

Run on the GDS from the failed-timing build. `tt_tool.py` has no `--run-precheck` option, so this used `tt/precheck/precheck.py`, as the `ttihp27a` precheck action does. `--create-tt-submission` needs files that a failed harden does not write, so GDS, LEF and netlist were copied by hand.

## Gate-level simulation: 1 pass, 7 cannot be evaluated
- `test_01_host_spi_sram_and_csrs` **passes** on the post-layout netlist (functional, no SDF timing).
- The other 7 stop with Python `AttributeError`: they read internal RTL signals (`t_running`, `uio_s2`, `u_la_fuzz`, `u_pin_fe`) that are not accessible under those names in the flattened netlist. They reported no wrong output, but they do not show that the netlist works either.
- The same 8 tests all pass on the staged RTL (`rtl_sim_summary.txt`).

Needed to get this far:
1. Run `make GATES=yes WAVES=0` from inside `test/`. `make -C test` breaks because the Makefile uses `$(PWD)`.
2. `stage_tapeout.py` does not stage `v02/spec/isa_spec.py`, which `v02_asm.py` imports. It was added through `PYTHONPATH`.
3. Use iverilog 13. With Ubuntu 24.04's iverilog 12 every flip-flop output is `X`, and all 8 tests fail.

## Suggested next steps (untested)
1. Close setup: turn on `RUN_POST_GRT_RESIZER_TIMING`, or raise `PL_RESIZER_SETUP_SLACK_MARGIN` from 1.5.
2. Try `RUN_POST_GRT_DESIGN_REPAIR` for the remaining slew violations.
3. Make tests 2-8 use only top-level pins and host CSR reads so they can run on the netlist.
4. Stage `isa_spec.py` and replace `$(PWD)` in the staged Makefile.

Reports are trimmed: 10 worst paths per corner, and repeated `PSM-0038` warnings removed from the warning log.
