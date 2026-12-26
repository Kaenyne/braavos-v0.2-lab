# BRAAVOS v0.2 / v0.3 verification report

Status: RTL simulation (`69` CI cocotb tests including 10 HFT/non-list real protocols, 4-thread
concurrency, and 5 third-party MIT Verilog IP interop tests), strict lint, `27/27` formal SAT,
differential barrel fuzzing, compiler translation validation + targeted adversarial fuzzing,
`20/20` compiler mutation testing, blinded 7D random-protocol benchmarking (`300/300` + `504`
adversarial sweep + `28/28` exact `+/-1`-cycle boundary probes), DPLL Shmoo characterization,
adversarial chaos contention stress, wire-level VCD checks, full-chip `86/86` RTL mutation
testing, and post-synthesis gate-level randomized flop-init simulation (`4,309` FFs across 6
power-up modes) are complete on `v02/rtl/` and `v02/compiler/`. Post-P&R gate-level simulation
on the final routed LibreLane Run 3 PDK netlist and FPGA hardware-in-the-loop testing remain open
(see Section 10).

Toolchain: Icarus Verilog 12.0, Verilator 5.020, cocotb 2.1.0, Yosys 0.33 (MiniSAT `sat -verify`
and `read_verilog -formal`), and the behavioral IHP `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM
model (`test/sram_model/`).

## 1. Summary scorecard

| Check | Command | Result | Artifact |
|---|---|---|---|
| Strict RTL lint | `verilator --lint-only -Wall -Wno-DECLFILENAME ...` and `iverilog -g2005 -Wall ...` | 0 warnings, 0 errors | `.github/workflows/v02_verify.yaml` |
| Core RTL suite (incl. `FLOW_RPT` rollback) | `make -C v02/test WAVES=0` | 8/8 pass | `v02/test/test_v02.py` |
| Core protocol suite (8 protocols + USB RX + RP2350 loader) | `make -C v02/test protocols WAVES=0` | 10/10 pass | `v02/test/test_v02_protocols.py` |
| Novel protocol & demo suite (4 protocols + 2 demos) | `make -C v02/test novel WAVES=0` | 6/6 pass | `v02/test/test_v02_novel.py` |
| DPLL & integrated Extensions 1-3 suite | `make -C v02/test dpll_ext WAVES=0` | 5/5 pass | `v02/test/test_v02_dpll_ext.py` |
| Adversarial chaos contention storm | `make -C v02/test chaos WAVES=0` | 4/4 pass | `v02/test/test_v02_chaos.py` |
| Paired two-device comparator + drifting DPLL suite | `make -C v02/test paired_dpll WAVES=0` | 5/5 pass | `v02/test/test_v02_paired_dpll.py` |
| HFT adversarial, non-list real protocols & 4-thread concurrency | `make -C v02/test hft_real WAVES=0` | 11/11 pass | `v02/test/test_v02_hft_real_protos.py` |
| Third-party MIT Verilog IP interop (UART/I2C/SPI/Ethernet) | `make -C v02/test interop WAVES=0` | 5/5 pass | `v02/test/test_v02_interop.py` |
| Compiled `.bproto` v2 live RTL suite | `make -C v02/compiler WAVES=0` | 15/15 pass | `v02/compiler/test_compiler_rtl.py` |
| Python SW, assembler, compiler, PDN & log-parser unit tests | `pytest -v v02/sw/ v02/compiler/test_compiler_unit.py v02/physical/test_pdn_v02.py v02/physical/test_parse_librelane_summary.py` | 130/130 pass (40 + 16 + 63 + 5 + 6) | `v02/sw/`, `v02/compiler/`, `v02/physical/` |
| Formal SAT proofs (all 7 v0.2/v0.3 RTL blocks) | `python3 v02/verif/formal/run_formal_v02.py` | 9/9 syntax pass; 27/27 Q.E.D. | `v02/verif/formal_v02_results.json` |
| Extended barrel differential fuzzer | `python3 v02/verif/fuzz_v02_barrel.py` | 152/152 pass, 445,056 checks, 0 mismatches | `v02/verif/fuzz_v02_results.json` |
| Blinded 7D random-protocol benchmark (5 seeds) | `python3 v02/verif/proto_space_bench.py --multi-seed` | 300/300 interior + 25/25 pairs pass; 10/10 probes rejected (100% frontier) | `v02/verif/proto_space_results.json` |
| Expanded adversarial protocol-space sweep (9 fresh seeds) | `python3 v02/verif/proto_space_adversarial.py --workers 3` | 504/504 compiled (499/504 RTL, 99.01%); 53/54 tuples (16/16 3-way, 8/8 4-way); 28/28 exact `+/-1`-cyc probes | `v02/verif/proto_space_adversarial_results.json` |
| Compiler translation validation + adversarial fuzzing | `test_fuzz_compiler_rtl` & `v02/verif/fuzz_compiler_adversarial.py` | 145/145 + 140/140 valid RTL pass; 30/30 + 44/44 negative rejected; 15 bugs fixed total | `v02/verif/fuzz_adversarial_results.json` |
| Compiler mutation testing (5 compiler passes) | `python3 v02/verif/mutate_compiler.py` | 20/20 killed (100.0%), 0 survivors | `v02/verif/mutation_compiler_results.json` |
| DPLL Shmoo characterization | `python3 v02/verif/dpll_shmoo.py` | 255 live 32B runs; 248/255 (97.25%) analytical match | `v02/verif/dpll_shmoo_results.json` |
| Independent wire-level VCD checks | `python3 v02/verif/vcd_verify_v02.py` | 5/5 pass, 0 violations | `v02/verif/vcd_verify_v02_results.json` |
| Full-chip parallel RTL mutation testing (all 8 RTL modules) | `python3 v02/verif/mutate_v02.py --workers 4` | 86/86 killed (100.0%), 0 survivors, 0 errors | `v02/verif/mutation_v02_results.json` |
| Post-synthesis GL sim w/ randomized flop init (`4,309` FFs) | `python3 v02/verif/synth_gl_randinit.py --workers 3` | 18/18 pass across 6 power-up modes (4 seeds + ALL1 + ALL-X), 0 X-leakage | `v02/verif/synth_gl_randinit_results.json` |

## 2. RTL simulation suites (`v02/test/` and `v02/compiler/`)

All 45 cocotb RTL tests run against `tt_um_lucasew0_braavos_v02` and four instances of the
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
- **DPLL and integrated extensions (`test_v02_dpll_ext.py`, 5/5):** 64-byte (512-bit) drifting
  10BASE-T Ethernet (+/-1.5% and +500 ppm with arbitrary initial phase, HW CRC-32 `0x68E54A06`,
  0 bit slips), 32-byte stuffed USB 1.1 LS NRZI (+/-1.5% drift = 4.58 bit periods accumulated,
  17 stuff bits stripped, HW CRC-16 `0xB001`), Ext1 Majority-3 glitch rejection & 0-cycle bypass,
  Ext2 1-cycle 4x4 `FLOW_EVT` crossbar & dual-channel FIFO/SRAM burst DMA, and Ext3 TCAM-triggered
  delayed fault injection with simultaneous RLE LA capture.
- **Adversarial chaos contention storm (`test_v02_chaos.py`, 4/4):** Simultaneous 4-master
  single-port SRAM #3 storm (Host SPI bursts + Ext2 DMA CH0 + Ext2 DMA CH1 + live Byte-Engine
  executing checksums + concurrent T0/T1 wire stream, 0 lost bytes, 0 corrupted words), +/-1.5%
  drifting + +/-1-cycle jitter 32B USB frames under 308 1-to-2-cycle EMI spikes filtered by Ext1
  alongside concurrent DMA traffic, mid-packet TCAM->Ext3 fault injection with synced RLE capture
  and clean next-frame recovery, and 4-thread `FLOW_EVT` wake ring + Pin-CLC/TCAM + continuous
  Host SPI polling across 3 dirty-state hard resets (0 bus contention cycles).
- **Compiled `.bproto` live RTL suite (`v02/compiler/test_compiler_rtl.py`, 7/7):** End-to-end
  live RTL verification of `uart_fd` (115.2k and 1.5 Mbps), `spi_mode0`, `eth_10baset_fd`,
  `ws2812b`, `arm_swd`, and `i2c_tcam_clc`.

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
`braavos_v02_pin_fe` (including `FLOW_WAIT_DPLL = 0xE`, `FLOW_EVT = 0xF`, DPLL lane sources
`24..31`, and Ext2 crossbar wake/start/trap ports) is checked against `iverilog` + `cocotb` +
behavioral IHP SRAM models (`seed = 202602`):

- **140/140 programs passed** across 6 TDM wheels plus DPLL/event-focused stress cases.
- **17,080 active cycles**, **409,920 signal-cycle checks**, **3,422** committed VLIW
  instructions (`44` `FLOW_WAIT_DPLL`, `43` `FLOW_EVT` emits, `41` `FLOW_EVT` waits, `1,031`
  crossbar traps, `1,060` crossbar starts), and **110,044** open-drain lane-cycle checks (0
  violations).
- **0 mismatches, 0 errata hits.** Earlier during development, this fuzzer found a 7-bit wrap
  in `braavos_v02_pin_fe.v` (`clc_scnt[i] + 7'd1` wrapping at 127 on steady-high inputs); the
  comparison was widened to 8 bits and closed with `test_07_pin_clc_steady_high_no_wrap` and
  `proof_clc_no_wrap`.

## 5. Blinded 7D random-protocol space benchmark (`v02/verif/proto_space_bench.py`)

To test protocols the chip was not specifically designed for, `proto_space_bench.py` defines a
7-dimensional parametric protocol space `P` (line coding across NRZ async/sync, NRZI, IEEE and
Thomas Manchester, PWM, and differential; word widths 5..16 bits; MSB/LSB bit order; none,
parity, CRC-5/8/16, and random-polynomial 5..16b CRCs; push-pull, open-drain, and half-duplex
bus modes; 0..8 bit preambles and bit-stuffing run limits; bitrates from 122.2 kbps to 7.50 Mbps)
together with the closed-form Rate-Concurrency Schedulability Equation
`f_bit <= (f_clk * w_i / L) / B_bit` subject to hazard-free spacing `d_min >= 3`, `<= 128` words/
thread, and Tiny Tapeout's I/O pad ceiling:

- **Interior unseen protocols (`seed=20260601`):** 60/60 auto-emitted `.bproto` specs compiled
  with zero human edits and passed **60/60 (100.0%)** live on `iverilog` RTL against drifting
  wire-level peers (mean `18.87` VLIW words, max `57`, 0 open-drain violations, 0 contention).
- **Out-of-frontier boundary probes:** 10/10 cleanly rejected with exact diagnostic classes
  (`TimingError`, `ResourceError`, `PinSafetyError`), yielding **70/70 (100.0%)** analytical
  frontier prediction accuracy (`v02/verif/proto_space_frontier.svg`).
- **Concurrent multi-protocol pairs:** 5/5 random protocol pairs compiled and passed live
  simultaneously on separate barrel threads.
- **Documented limitations (`L1`..`L9` in `proto_space_results.json`):** Nine real compiler/
  architecture edge limitations discovered during blinded generation (such as host-side NRZI
  bit-stuffing partitioning, linear `at_rate` cycle summation over `if/else` diamonds, and
  single-pin Manchester Lane-1 reservation) are recorded explicitly in the benchmark artifact.

## 6. Compiler translation validation (`v02/compiler/fuzz_compiler.py`)

An independent sequential `.bproto` AST reference interpreter (`v02/compiler/ref_interp.py`,
with zero VLIW packing, DAG reordering, or TDM wheel compilation) was differentially tested
against the 5-pass VLIW compiler + live `iverilog` RTL across 145 randomly generated valid
`.bproto` programs spanning 7 stress families plus 30 malformed/infeasible negative programs:

- **145/145 valid programs passed live on RTL (100.0%)**, packing 1,902 micro-ops into 1,325
  VLIW words (`1.435x` overall packing ratio, up to `3.143x`, 99 `FLOW_RPT` loops, 7,156 DAG
  edges), and **30/30 negative programs** were rejected cleanly with structured `CompilerError`
  subclasses (0 uncaught tracebacks).
- **Six genuine VLIW compiler bugs found and root-cause fixed (`W6B-01`..`W6B-06`):**
  1. `W6B-01`: `_peephole_merge_adjacent` merged trailing branches/halts into the final bundle
     of an immediately preceding hardware `FLOW_RPT` body.
  2. `W6B-02`: `_can_merge_trailing_branch` merged `JF_TX_EMPTY` into `TX_PULL` without checking
     `RAW:TX_FIFO` hazards.
  3. `W6B-03`: `build_dep_graph` lacked same-lane `PIN_OUT` <-> `PIN_OE` edges, allowing
     `tristate` to hoist ahead of driven pulses.
  4. `W6B-04`: `arb_check <pin>` did not bind `<pin>` to hardware Lane 0 during lane allocation.
  5. `W6B-05`: Unabsorbed `dly` slot before a trailing loop-back `jflag` caused spurious
     `TimingError` inside `do { at_rate ... } while ...;` loops.
  6. `W6B-06`: `_get_last_bundle` allowed a subsequent `repeat`/`delay` to overwrite `FLOW`/`DLY`
     inside an immediately preceding `FLOW_RPT` body.
  All six fixes are locked with unit regression tests in `v02/compiler/test_compiler_unit.py`
  (37/37 pass).

## 7. Silicon-style DPLL Shmoo characterization (`v02/verif/dpll_shmoo.py`)

255 live 32-byte frame simulations directly on `braavos_v02_dpll.v` mapped empirical bit-error-free
lock envelopes against the closed-form 2nd-order PI tracking/jitter model (`dpll_shmoo_results.json`):

- **Grid 1 (1.5 Mbps NRZ, `R_max = 6b`, Drift `-5%..+5%` x Jitter `0..+/-4` clocks):** 72/85 pass;
  symmetric error-free envelope `+/-4.0%` at `0` and `+/-1` clk jitter and `+/-3.0%` at `+/-4`
  clocks (`+/-66.7 ns`); 81/85 (95.29%) analytical match.
- **Grid 2 (1.5 Mbps NRZ, `0` jitter, Drift `-5%..+5%` x `R_max in {2,4,6,8,12,16,24}`):** 96/119
  pass; symmetric drift envelope `+/-5.0%` (`R_max=2,4`), `+/-4.0%` (`6`), `+/-3.0%` (`8`),
  `+/-2.0%` (`12,16,24`); 116/119 (97.48%) analytical match.
- **Grid 3 (10 Mbps 10BASE-T Manchester, 6 clks/bit, Drift x Jitter `0..+/-2` clocks):** 17/51
  pass (`+/-5.0%` at `0` jitter, fails at `>= +/-1` clk because `+/-16.7 ns` exceeds the
  `+/-0.25 UI` mid-bit window); 51/51 (100.0%) analytical match.
- **Combined analytical-to-RTL agreement:** 248/255 (97.25%).

## 8. Independent wire-level VCD verification (`v02/verif/vcd_verify_v02.py`)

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

## 9. Full-chip parallel RTL mutation testing (`v02/verif/mutate_v02.py`)

76 targeted, non-equivalent Verilog mutants are injected in isolated temporary directories
across all seven new v0.2/v0.3 RTL modules (`--workers 4`, `WAVES=0`, 0 errors):

| RTL module | Mutants | Baseline (`test_v02.py`) | Combined stack |
|---|---:|---:|---:|
| `braavos_v02_barrel_core.v` | 16 | 6 / 16 (37.5%) | 16 / 16 (100.0%) |
| `braavos_v02_pin_fe.v` | 12 | 5 / 12 (41.7%) | 12 / 12 (100.0%) |
| `braavos_v02_la_fuzzer.v` | 12 | 3 / 12 (25.0%) | 12 / 12 (100.0%) |
| `braavos_v02_dpll.v` | 10 | 1 / 10 (10.0%) | 10 / 10 (100.0%) |
| `ext1_pin_glitch_filter.v` | 8 | 0 / 8 (0.0%) | 8 / 8 (100.0%) |
| `ext2_thread_xbar_dma.v` | 10 | 0 / 10 (0.0%) | 10 / 10 (100.0%) |
| `ext3_tcam_auto_fuzzer.v` | 8 | 0 / 8 (0.0%) | 8 / 8 (100.0%) |
| **Total (full chip)** | **76** | **15 / 76 (19.7%)** | **76 / 76 (100.0%)** |

Full per-mutant kill attribution (`test_v02_mutkill.py`, `fuzz_v02_barrel.py`, and formal SAT)
is stored in `v02/verif/mutation_v02_results.json`.

## 10. Open verification items

The following verification steps are not yet complete and are required before tapeout sign-off:

1. **Post-P&R gate-level simulation (`GATES=yes`):** Post-synthesis gate-level simulation with
   randomized flip-flop initialization across all 4,309 flip-flops (`6` power-up modes including
   `POWERUP_SEED` and `ALL-X`, `18/18` pass) is complete (`v02/verif/synth_gl_randinit.py`).
   True post-layout gate-level simulation against the final routed PDK netlist
   (`tt_um_lucasew0_braavos_v02.nl.v` with `sg13cmos5l_stdcell`) awaits LibreLane Run 3.
2. **Final post-layout physical sign-off (LibreLane Run 3):** Diagnostic Run 2 closed 60 MHz in
   all 3 corners (`+0.639 ns` slow setup, `+0.158 ns` fast hold, `0` route DRC/antenna/LVS,
   `0.35 mV` VPWR IR drop), and resizer/slew margins were tuned in `v02/physical/config_4sram.json`.
   Stock Run 3 with 0 synthesis check errors, clean slow-corner max-slew, KLayout DRC = 0, and
   Tiny Tapeout precheck pass is currently in progress.
3. **FPGA hardware-in-the-loop testing:** No physical FPGA/RP2350 bench test against external
   hardware transceivers has been run yet (simulated third-party Verilog IP interop against
   independent MIT UART, I2C, SPI, and Ethernet cores is complete in `test_v02_interop.py`).
