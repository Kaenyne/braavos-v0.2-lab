# Run 4: stock 4-SRAM sign-off, precheck and gate-level sim (2026-12-26)

**Status: the stock flow passes (exit 0). Setup and hold are met in all 3 corners, no SRAM pin exceeds its slew limit, the Tiny Tapeout precheck passes 10 of 10, and all 8 gate-level tests pass.** Open items: 33 minor standard-cell slew violations, one OpenROAD antenna warning that IHP's own antenna deck does not confirm, and a staging bug that stops the gate-level tests compiling unless worked around.

## Setup
- Commit `9f7c47a`, staged with `--mode 4sram`, no config overrides. RTL is unchanged since Run 3.
- LibreLane 3.1.0 (Docker), `tt-support-tools` `main` at `18d8371`, IHP-Open-PDK `e73adb4045731ddec21634146d536380057f6a26`
- Precheck: KLayout 0.30.8 and Magic 8.3.568 (Tiny Tapeout's pinned Nix environment)
- Gate-level sim: Tiny Tapeout's iverilog 13.0 build, cocotb 2.1.0

## Compared with Run 3
| | Run 3 | Run 4 |
|---|---|---|
| `--harden` exit | 1 | **0** |
| Setup WNS slow / typ / fast | -0.125 / +6.081 / +9.606 ns | **+0.893** / +6.749 / +9.995 ns |
| Hold WNS slow / typ / fast | +0.812 / +0.388 / +0.157 ns | +0.444 / +0.181 / **+0.035** ns |
| **SRAM pins above 0.595 ns, slow corner** | 2 | **0** |
| Max-slew violations, slow corner, at the run's own limit | 1,849 (0.55 ns) | 33 (0.75 ns) |
| Slew above 0.75 ns / above 1.0 ns, slow corner | 409 / 122 | **33 / 6** |
| Max-slew violations, typ / fast | 270 / 22 | 0 / 0 |
| Max fanout / max cap violations | 3 / 0 | 1 / 0 |
| Utilization total / standard cell | 69.9% / 64.6% | 70.4% / 65.2% |
| Timing-repair buffer area | 182,686 um^2 | 189,251 um^2 |
| Router DRC / LVS | 0 / 0 | 0 / 0 |
| OpenROAD antenna violations | 0 | 1 |
| Magic illegal overlaps (non-fatal, not investigated) | 78 | 104 |
| IR drop VPWR / VGND (typ corner) | 0.30 / 0.34 mV | 0.28 / 0.24 mV |

No SRAM pin has a slew violation in any corner. The worst remaining slew is 1.155 ns on a standard cell pin (`_37431_/A1`).

The post-global-routing repair steps are what changed the result: timing repair found 26 endpoints with setup violations and fixed them (`post_grt_repair.log`). Hold is met everywhere, but the fast-corner margin is thin at 0.035 ns.

### Tightest setup paths (slow corner)
| Slack | From | To |
|---|---|---|
| +0.893 ns | `h_req` | `rd_q1[13]` |
| +1.163 ns | `u_ext1.cfg_bypass[0]` | `u_ext2.u_dma1.dma_issue_rem[4]` |
| +1.163 ns | `h_req` | `rd_q1[3]` |

## Why the parser says FAIL
`parser_summary.txt` is headed `[FAIL]`, although LibreLane exits 0. The remaining flagged items are the antenna violation, slew and fanout.

**Antenna:** OpenROAD reports net `_21476_`, pin `_38619_/A1`, at a Metal2 ratio of 209.87 against a limit of 200 (5% over; `antenna_summary.rpt`). IHP's own KLayout antenna deck (`run_drc.py --antenna_only`) reports **0 violations** on the final GDS (`antenna_ihp_deck.log`). The Tiny Tapeout precheck does not run that deck, so it was run separately.

## SRAM power
4 SRAMs grouped into 2 X-corridors. The final IR-drop step has 0 `PSM-0043` / `PSM-0069` and both nets are fully connected. The `PSM-0069` messages in `error.log` come from `GeneratePDN`, before the stripes are extended.

## Precheck: passed, 10 of 10
Run on the `--create-tt-submission` output, as the `ttihp27a` action does (`precheck_results.md`, `precheck.log`). `precheck.py` has no `--pdk-root` option; it reads `PDK_ROOT`.

## Gate-level simulation
Functional simulation, no SDF timing.

| Netlist | Power-up seed | How it was run | Result |
|---|---|---|---|
| `nl` | 1 | `COMPILE_ARGS` overridden to drop `-DUSE_POWER_PINS` | **8 / 8** |
| `nl` | 42 | same | **8 / 8** |
| `pnl` | 1 | patched simulation copies of the netlist and `tb.v` | **8 / 8** |
| `pnl` | 1, 42 | exactly as staged | **does not compile** |

### Staging bug to fix before submission
As staged, the gate-level tests compile with neither netlist:
- **`nl`:** the Makefile always sets `-DUSE_POWER_PINS`, so `tb.v` connects `VPWR`/`VGND` ports that this netlist does not have. The `ttihp27a` `gl_test` action uses this netlist for IHP and runs the project Makefile, so **the official gate-level check is likely to fail**. Confirmed locally on the Run 3 netlist, not in GitHub Actions.
- **`pnl`:** the SRAM simulation model has no `VDD!`, `VDDARRAY!` or `VSS!` ports, and `tb.v` ties the inout power pins to constants, which iverilog rejects.

Simplest fix: remove `-DUSE_POWER_PINS` from the staged Makefile and use the `nl` netlist.

## Suggested next steps
1. Fix the `USE_POWER_PINS` default in `stage_tapeout.py`.
2. Decide whether to accept or clean up the 33 slew violations and the antenna warning.
3. Consider more hold margin (`GRT_RESIZER_HOLD_SLACK_MARGIN` is 0.05).

Reports are trimmed: 10 worst paths per corner, repeated `PSM-0038` warnings removed. GDS, DEF and full logs are not included.
