# BRAAVOS v0.2 verification report

Status: RTL simulation, lint, formal SAT, differential fuzzing, wire-level VCD checks, and
mutation testing complete on the release-candidate RTL (`v02/rtl/`). Post-P&R gate-level
simulation and FPGA hardware-in-the-loop testing are still open (see Section 7).

Toolchain: Icarus Verilog 12.0, Verilator 5.020, cocotb 2.1.0, Yosys 0.33 (MiniSAT `sat -verify`
and `read_verilog -formal`), and the behavioral IHP `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM
model (`test/sram_model/`).

## 1. Summary scorecard

| Check | Command | Result | Artifact |
|---|---|---|---|
| Strict RTL lint | `verilator --lint-only -Wall -Wno-DECLFILENAME ...` and `iverilog -g2005 -Wall ...` | 0 warnings, 0 errors | `.github/workflows/v02_verify.yaml` |
| Core RTL suite | `make -C v02/test` | 7/7 pass | `v02/test/test_v02.py` |
| Core protocol suite (8 protocols + USB RX + RP2350 loader) | `make -C v02/test protocols` | 10/10 pass | `v02/test/test_v02_protocols.py` |
| Novel protocol & demo suite (4 protocols + 2 demos) | `make -C v02/test novel` | 6/6 pass | `v02/test/test_v02_novel.py` |
| Python SW, assembler, PDN & log-parser unit tests | `pytest -v v02/sw/ v02/physical/test_pdn_v02.py v02/physical/test_parse_librelane_summary.py` | 64/64 pass (40 + 16 + 5 + 3) | `v02/sw/`, `v02/physical/` |
| Formal SAT proofs | `python3 v02/verif/formal/run_formal_v02.py` | 5/5 syntax pass; 12/12 Q.E.D. | `v02/verif/formal_v02_results.json` |
| Multi-thread differential fuzzer | `python3 v02/verif/fuzz_v02_barrel.py` | 120/120 pass, 0 mismatches, 0 errata | `v02/verif/fuzz_v02_results.json` |
| Independent wire-level VCD checks | `python3 v02/verif/vcd_verify_v02.py` | 5/5 pass, 0 violations | `v02/verif/vcd_verify_v02_results.json` |
| Parallel RTL mutation testing | `python3 v02/verif/mutate_v02.py --workers 4` | 40/40 killed (100.0%), 0 errors | `v02/verif/mutation_v02_results.json` |
| Standalone extension unit tests | `make -C v02/extensions` | 4/4 pass (not wired into top) | `v02/extensions/test_extensions.py` |

## 2. RTL simulation suites (`v02/test/`)

All 23 cocotb RTL tests run against `tt_um_lucasew0_braavos_v02` and four instances of the
behavioral IHP `512x16` SRAM model at 60 MHz. Testbenches check three wire-safety invariants on
every clock cycle: zero power-on pin glitches on idle-high signals, zero open-drain
`uio_oe & uio_out` violations, and zero half-duplex bus contention cycles (`uio_oe & uio_ext_oe`).

- **Core suite (`test_v02.py`, 7/7):** Host SPI + all 4 SRAM macros and CSRs (`G_ID = 0xC402`),
  full-duplex 10BASE-T on `[0,1,2]` with hardware CRC-32, SWD half-duplex turnaround + Pin-CLC0
  2-cycle sustain trap, 6-rule TCAM 1-cycle overrides (I2C ACK and CAN arbitration kill), RLE
  logic analyzer capture (31.9x compression) + 1-cycle glitch injection, 60 MHz single-thread
  `RPT` mode + 4-thread concurrency, and steady-high Pin-CLC saturation regression (>400 cycles,
  sustain 4 and 127, 0 spurious re-triggers).
- **Core protocols (`test_v02_protocols.py`, 10/10):** Full-duplex UART (115.2 kbaud including
  +/-1.5% sender clock drift stress and 1.5 Mbps), SPI modes 0-3 (3.75 MHz, 0 power-on glitches),
  full I2C controller + re-entrant target with on-chip 7-bit address matching (single loaded
  image ACKs `0x50` + multi-byte data + 2.0 us clock stretch and NACKs `0x51`, with 1-cycle
  Pin-CLC STOP), CAN 2.0A (1.0 Mbps, uniform 60-cycle bit width across 5 stuff bits, byte-engine
  hardware CRC-15 `0x6A9F`, RX syndrome `0x0000`, 1-cycle TCAM arbitration kill), USB 1.1
  Low-Speed TX + turnaround ACK (1.5 Mbps NRZI + 6-ones stuffing + CRC-16 `0x9F3F` + 80-cycle
  SE0) plus standalone USB 1.1 LS RX (`test_05b`: on-chip NRZI decode + 6-ones destuffing +
  live hardware CRC-16 `0xB001` check and bad-CRC rejection across variable-length stuffed
  packets), full-duplex 10BASE-T across all 3 initial arrival phases (`phase_offset = 0, 1, 2`,
  10.0 Mbps, 384/384 active cycles with `l1 == ~l0`, dual hardware CRC-32), ARM SWD ADIv5 DPIDR
  read (`0x2BA01477`), 1-Wire at real 60 MHz timings (480 us reset, 6/60 us slots, 24-bit timer
  past 2.1 ms without wrap), and bit-exact RP2350 host loader verification against
  `braavos_host_spi.v`. All byte-engine programs assemble via `sw/braavos/byteasm.py`.
- **Additional protocols and demos (`test_v02_novel.py`, 6/6, zero RTL changes):** WS2812B
  800 kHz LED protocol (0.0 ns timing error on `[0,1,2]`), bidirectional open-drain PS/2
  (15 kHz, 0 OD violations across 252,825 cycles), 4-wire IEEE 1149.1 JTAG TAP controller
  (3.75 MHz, 12 TAP states, `IDCODE = 0x1BA00477`), 38 kHz NEC IR remote (`37.975 kHz` carrier,
  0 leaks), autonomous zero-host UART-to-SPI bridge (3 threads + byte-engine, 6/6 bytes
  streamed), and on-chip auto-baud measurement across 115.2 kbaud and 921.6 kbaud using Pin-CLC
  + 24-bit `TCAP` + RLE capture.

## 3. Formal SAT proofs (`v02/verif/formal/run_formal_v02.py`)

Five formal harnesses (`formal_v02_od_safety.v`, `formal_v02_diff_manchester.v`,
`formal_v02_reflex_latency.v`, `formal_v02_la_safety.v`, `formal_v02_tdm_3slot.v`) pass
`yosys -p "read_verilog -formal ...; prep"` (5/5) and 12 MiniSAT proofs (`sat -verify`)
finish Q.E.D. (5,932,515 total variables, 15,968,342 clauses, 0 counterexamples):

| Proof key | Scope | Method | Verdict |
|---|---|---|---|
| `proof1a_od_core_unbounded` | `od_mask==4'hF` implies `!(lane_oe_flat & lane_out_flat)` | Unbounded (all states), `barrel_core` | Q.E.D. |
| `proof1b_od_pinfe_tcam_unbounded` | OD-safe lanes and TCAM overrides imply `!(fe_uio_oe & fe_uio_out)` | Unbounded (all states), `pin_fe` | Q.E.D. |
| `proof1c_od_combined_bmc8` | Combined core + crossbar + TCAM OD safety under symbolic ops | BMC-8 | Q.E.D. |
| `proof2_diff_manchester_v02_bmc36` | 10BASE-T TX `oe==2'b11` and `l1==~l0` on both phases (all 65,536 payloads) | BMC-36 | Q.E.D. |
| `proof3_tcam_clc_1cycle_latency` | TCAM override/trap and Pin-CLC trap assert in 1 clock across symbolic wheels | BMC-18 | Q.E.D. |
| `proof4a_la_blackbox_bmc14` | `la_wptr <= 512` and clean halt under symbolic CSRs and pin streams | BMC-14 | Q.E.D. |
| `proof4b_la_rle_flush_8ch_unbounded` | 8-ch RLE flushes at `cur_cnt == 0x0FF` without wrap | Unbounded (all states) | Q.E.D. |
| `proof4c_la_rle_flush_4ch_unbounded` | 4-ch RLE flushes at `cur_cnt == 0xFFF` without wrap | Unbounded (all states) | Q.E.D. |
| `proof4d_la_sram511_stop_unbounded` | Writing address 511 in non-wrap mode asserts `la_full` and stops | Unbounded (all states) | Q.E.D. |
| `proof4e_la_no_write_after_full` | Once `la_full == 1`, `la_wr_en == 0` under all inputs and `stop_cmd` | Unbounded (all states) | Q.E.D. |
| `proof5_tdm_3slot_zero_hazard` | On `[0,1,2]`, `if_killed_by_ex == 0` for all unconstrained 32-bit VLIW ops | BMC-14 | Q.E.D. |
| `proof_clc_no_wrap` | Saturated `clc_scnt[0] == 7'h7F` stays `7'h7F` and never re-fires `clc_fire_r[0]` | Unbounded (all states, sustain 0..127) | Q.E.D. |

## 4. Constrained-random differential fuzzer (`v02/verif/fuzz_v02_barrel.py`)

An independent cycle-accurate Python golden model of `braavos_v02_barrel_core` and
`braavos_v02_pin_fe` is checked against `iverilog` + `cocotb` + behavioral IHP SRAM models
(`seed = 202602`):

- **120/120 programs passed** (20 programs each across 6 TDM wheels: `[0,1,2,3]`, `[0,1,2]`,
  `[0,1,0,2]`, `[0,0,0,0]`, `[0,1,2,3,0,1]`, and `[0,2,None,1,3]`).
- **14,640 active cycles** and **322,080 signal-cycle checks**, **2,894** committed VLIW
  instructions (149 `FLOW_RPT`), **91,744** open-drain lane-cycle checks (0 violations),
  **6,144** Pin-CLC fires, **4,825** TCAM fires (772 traps), **2,500** CSR audits, **173** RX
  FIFO words verified.
- **0 mismatches, 0 errata hits.** Earlier during development, this fuzzer found a 7-bit wrap
  in `braavos_v02_pin_fe.v` (`clc_scnt[i] + 7'd1` wrapping at 127 on steady-high inputs); the
  comparison was widened to 8 bits and closed with `test_07_pin_clc_steady_high_no_wrap` and
  `proof_clc_no_wrap`.

## 5. Independent wire-level VCD verification (`v02/verif/vcd_verify_v02.py`)

Full-chip `tt_um_lucasew0_braavos_v02` simulations dump IEEE 1364 `.vcd` traces checked solely
from external pins using the protocol checkers in `experiments/verif_factory/checkers/`. All
5/5 scenarios pass with 0 violations and export sigrok-compatible CSVs under
`v02/verif/sigrok_traces/`:

| Scenario | Checker | Post-reset cycles | Decoded result | Violations |
|---|---|---:|---|---:|
| 10BASE-T (10.0 Mbps on `[0,1,2]`) | `Eth10BaseTChecker` (`tol=0`, SFD + FCS) | 5,420 (498 active) | 1 frame (`[0x5A, 0xA5]`, FCS OK, clean Hi-Z EOF) | 0 |
| SPI mode 0 (full power-on) | `SpiChecker` (`mode=0`, 8-bit) | 6,733 | 3 transactions (`0x9F, 0x00, 0xA5`), 0 power-on glitches | 0 |
| I2C target + TCAM ACK + OD `I6` | `I2cChecker` + pad `!(oe & out)` | 4,406 | 1 write (`0x50 W`, `0x3C`, ACKed, STOP) | 0 |
| UART 8N1 TX | `UartChecker` (`max_edge_jitter=0`) | 10,162 | 4 bytes (`0x55, 0xA3, 0x00, 0xFF`) | 0 |
| ARM SWD turnaround | Half-duplex contention checker | 10,162 | `req=0xA5`, `resp=0x5A3C`, 0 contention cycles | 0 |

## 6. Parallel RTL mutation testing (`v02/verif/mutate_v02.py`)

40 targeted, non-equivalent Verilog mutants are injected in isolated temporary directories
across the three new v0.2 RTL modules (`--workers 4`, `WAVES=0`, 0 errors):

| RTL module | Mutants | Baseline (`test_v02.py`) | Combined stack |
|---|---:|---:|---:|
| `braavos_v02_barrel_core.v` | 16 | 6 / 16 (37.5%) | 16 / 16 (100.0%) |
| `braavos_v02_pin_fe.v` | 12 | 5 / 12 (41.7%) | 12 / 12 (100.0%) |
| `braavos_v02_la_fuzzer.v` | 12 | 3 / 12 (25.0%) | 12 / 12 (100.0%) |
| **Total** | **40** | **14 / 40 (35.0%)** | **40 / 40 (100.0%)** |

On the 26 baseline survivors: `v02/verif/test_v02_mutkill.py` kills 25/26,
`fuzz_v02_barrel.py` independently kills 13 (and is the sole detector for `CORE_JNZ_X_INV`),
and formal SAT proofs independently disprove 3/3 formally tagged survivors
(`CORE_OD_DRIVE_HIGH`, `LA_MODE4CH_MAX`, `LA_FULL_NO_STOP`). Full per-mutant kill attribution
is stored in `v02/verif/mutation_v02_results.json`.

## 7. Open verification items

The following verification steps are not yet complete and are required before tapeout sign-off:

1. **Post-P&R gate-level simulation (`GATES=yes`):** `v02/test/Makefile` and the staged
   `test/Makefile` support `GATES=yes` with `sg13cmos5l_stdcell` and the IHP SRAM model, but
   gate-level simulation has not been run yet because LibreLane place-and-route has not yet
   generated a post-layout netlist (`tt_um_lucasew0_braavos_v02.nl.v`).
2. **Post-layout static timing and power sign-off:** 3-corner OpenSTA (`nom_slow_1p08V_125C`,
   `nom_typ_1p20V_25C`, `nom_fast_1p32V_m40C`), KLayout DRC, LVS, antenna, and static IR drop
   await the first local LibreLane run.
3. **FPGA hardware-in-the-loop testing:** No FPGA prototype or physical bench test against
   external I2C, SPI, CAN, USB, or Ethernet hardware has been run yet.
