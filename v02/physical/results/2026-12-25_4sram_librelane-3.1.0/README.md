# 4-SRAM local hardening results (2026-12-25)

**Status: the stock flow fails at a Yosys check. With that one check made non-fatal, the design routes and meets 60 MHz timing in all 3 corners. This is not a sign-off pass:** KLayout/Magic DRC and the Tiny Tapeout precheck were not run, and 1,114 max-slew violations remain.

| | Run 1: stock | Run 2: diagnostic |
|---|---|---|
| Config change | none | `"ERROR_ON_SYNTH_CHECKS": false` |
| Result | **Failed** at step 8, `Checker.YosysSynthChecks` | All 72 steps completed, exit 0 |
| Files | `run1_stock_failed/` | `run2_diagnostic/` |

RTL was not modified in either run.

## Setup
- RTL and physical config: commit `8048af1` (`v02/rtl` and `v02/physical` unchanged on `main` as of `a0ebacf`)
- LibreLane 3.1.0 (Docker), `tt-support-tools` `main` at `18d8371`
- PDK `ihp-sg13cmos5l`, IHP-Open-PDK `e73adb4045731ddec21634146d536380057f6a26`
- 8x4 tiles, 16.667 ns clock

## Blocker: shared loop variable
`v02/rtl/ext2_thread_xbar_dma.v:362` declares one `integer j`, used by the combinational block (loop at line 369) and the clocked block (loop at line 514). Yosys reports 2 "drivers conflicting with a constant" problems (`run1_stock_failed/pre_synth_chk.rpt`). The post-synthesis netlist check reports 0 problems, so it looks harmless in hardware, but it stops the flow at default settings. Likely fix (not applied or tested): a separate loop variable per block.

## Run 2 results
| Corner | Setup WNS | Hold WNS | Max-slew violations |
|---|---|---|---|
| slow 1.08 V 125C | +0.639 ns | +0.805 ns | 1,114 |
| typ 1.20 V 25C | +6.616 ns | +0.404 ns | 175 |
| fast 1.32 V -40C | +9.985 ns | +0.158 ns | 14 |

Setup and hold TNS are 0 in every corner.

| Check | Result |
|---|---|
| Utilization | 67.5% total, 61.8% standard cells |
| Router DRC / antenna / LVS | 0 / 0 / 0 |
| IR drop (typ corner, 21.3 mW estimated power) | VPWR 0.35 mV, VGND 0.29 mV |
| KLayout DRC, Magic DRC | **Not run** (disabled in config) |
| Magic illegal overlaps | 104 (non-fatal in config; not investigated) |
| Max fanout / max cap violations | 9 / 0 |
| Disconnected pins | 1, not critical |

### Worst setup paths (slow corner)
All five start at `h_req` (`_48695_`):

| Slack | Endpoint |
|---|---|
| +0.639 ns | `rd_q1[1]` |
| +0.757 ns | `rd_q1[4]` |
| +1.333 ns | `rd_q1[3]` |
| +1.578 ns | `rd_q1[7]` |
| +1.926 ns | `rd_q1[6]` |

The worst path passes through a hold-fix delay cell (0.68 ns) and several slow, weakly driven nets.

### SRAM power
- `ExtendPowerStripes` grouped 4 SRAMs into 2 X-corridors, with no alignment warnings (`extendpowerstripes.log`).
- The final IR-drop step has 0 `PSM-0043` and 0 `PSM-0069`; VPWR and VGND are fully connected.
- `PSM-0069` does appear once per net at step 21, `GeneratePDN`. That is before `ExtendPowerStripes` (step 22) connects the SRAMs. The 12,351 power grid violations in the metrics also come from that earlier check.

## To look at next
1. Fix the `j` loop variable and re-run the stock config.
2. Max slew. Some violations are on `u_be_sram/A_DIN[*]` (e.g. `A_DIN[12]`: 1.77 ns against a 0.595 ns limit, slow corner), so SRAM timing there may be less reliable.
3. Run KLayout DRC / the Tiny Tapeout precheck on the GDS.
4. Fix `parse_librelane_summary.py`: it prints `[PASS]` for run 1, which failed, because missing metrics count as passing. It also does not show slew violations or DRC that was skipped, and its top 5 can be all hold paths.

## Reproducing
The original steps needed these changes:
- `tt-support-tools` has no `ttihp27a` branch; use `main`.
- Clone it inside the staged folder as `tt/`.
- The staged folder must be a git repo with at least one commit.

Reports here are trimmed (10 worst paths per corner). GDS, ODB and full run folders are not included.
