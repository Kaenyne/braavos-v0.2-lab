# Changelog

Notable milestones for BRAAVOS (Tiny Tapeout `ttihp27a`, IHP `sg13cmos5l`, 8x4 tiles, 60 MHz).

## Unreleased (post-v0.3.0-rc.1, 2026-12-26)

Zero RTL changes vs. `v0.3.0-beta.1` / `v0.3.0-rc.1`:

- **Stock 4-SRAM LibreLane 3.1.0 Run 4 GREEN sign-off (`v02/physical/results/2026-12-26_4sram_v03_run4/`, commit `9f7c47a`):**
  - Exited `0` cleanly (`0` `YosysSynthChecks`, `0` flow errors) at `70.4%` utilization (`65.2%`
    stdcells, `91,050` insts), closing **60 MHz in all 3 corners** (`+0.893 ns` slow setup,
    `+6.749 ns` typ setup, `+9.995 ns` fast setup, `+0.035 ns` fast hold, `0.000 ns` TNS).
  - **`0` SRAM pin slew violations in any corner** (`0/0` typ/fast slew, `0` max-cap, `33` slow
    stdcell slew vs `0.75 ns`, worst `1.155 ns`), **10/10 official Tiny Tapeout precheck PASS**,
    **`0` KLayout SG13CMOS5L DRC**, **`0` IHP KLayout antenna violations**, `0` router DRC/LVS,
    `0` PDN errors (`VPWR 0.28 mV`, `VGND 0.24 mV`), and **8/8 post-layout PDK `GATES=yes` PASS**
    (`4,211` real IHP PDK flops randomized across seeds 1 & 42 on `.nl.v` and seed 1 on `.pnl.v`).
  - Fixed `stage_tapeout.py` (`USE_POWER_PINS ?= 0` default for Tiny Tapeout's `.nl.v` `gl_test`,
    `COCOTB_PLUSARGS`, wire ties for `VPWR`/`VGND`) and `v02/test/tb_v02.v` / `v02/test/Makefile`.
- **Wave 9 deep verification expansion (4 parallel tracks, zero RTL changes):**
  - *Compiler v2 feature fuzzer & 5 bug fixes (`v02/verif/fuzz_compiler_v2.py`, `v02/compiler/scheduler.py`, `v02/verif/mutate_compiler.py`):*
    Differentially fuzzed Compiler v2 features (`counter`/`dec_nz`/dynamic `repeat <counter>`,
    `dpll`/`wait_dpll` auto-fusion, `event`/`dma`, `glitch_filter`/`pair_compare`/`auto_fuzzer`,
    branch-and-bound `L=5..8` asymmetric TDM wheels, and 4-stage peephole) across `120/120` valid
    and `40/40` negative live RTL programs. Uncovered and root-cause fixed 5 genuine Compiler v2
    bugs (`BUG-9A-01..05`, including two silent miscompiles on user-counter `X` clobber and
    `RX_PUSH`/`TX_PULL` packed into stalling `wait_event` bundles), locking 6 new unit
    regressions (`69/69` compiler pytest, `137/137` total pytest) and expanding compiler mutation
    testing from `20` to **30/30 (100.0%) killed**.
  - *Full-SoC Byte-Engine, Mailbox, CRC & 4-Master Arbiter differential fuzzer (`v02/verif/fuzz_v02_soc.py`):*
    Built an independent cycle-accurate Python golden model for `braavos_byte_engine`,
    `braavos_fifo` mailboxes, hardware `CRC0`/`CRC1`, and Ext2 DMA + Host SPI SRAM #3 arbitration;
    passed **125/125 randomized SoC programs (0 mismatches)** across `2,849,501` cycles, `34,007`
    Byte-Engine instructions, `8,163` SRAM words, `86` CRC checks, `209` simultaneous `push && pop`
    FIFO boundary cycles, and live 4-master contention (`471` Host-vs-BE preemptions, `182`
    Host/BE-vs-DMA stalls, `112` CH0-vs-CH1 collisions, `24` 3+ master storms).
  - *Formal SAT expansion (`37/37 Q.E.D.`) & Formal `RTL === Gate-Level` Equivalence (`13/13`):*
    Added `v02/verif/formal/formal_v02_v01blocks.v` proving all 3 reused v0.1 blocks
    (`braavos_fifo`, `braavos_byte_engine`, `braavos_crc`), expanding formal SAT to **37/37
    Q.E.D.** (`13/13` harnesses, `8.92M` vars, `24.04M` clauses). Added
    `v02/verif/formal/run_equiv_gl.py` (Yosys `equiv_make` + `equiv_induct`, CLI-ready for Run 4
    routed PDK netlists via `--gl-netlist`), mathematically proving **12/12 submodules + 1/1 full
    flattened `tt_um_lucasew0_braavos_v02` top-level (`9,405/9,405` `$equiv` cells, 0 unproven)**.
  - *Third-Party MIT Verilog IP Interop Gate-Level Proof (`v02/test/test_v02_interop.py`, `v02/test/Makefile.interop`):*
    Removed all 4 internal `t_running` probes (0 internal probes), added `GATES=yes` +
    `POWERUP_SEED` support, and verified **5/5 PASS on RTL AND 5/5 PASS directly on the flattened
    BRAAVOS v0.3 gate-level netlist (`28,559` flat cells, `4,309/4,309` flops randomized)** with
    cycle-exact 861-clock 3-core UART+I2C+SPI wire overlap (`v02/verif/interop_gl_results.json`).
- **Upgraded HFT & real-world protocol tests (`v02/test/test_v02_hft_real_protos.py`, `2aa76d7`, 11/11 PASS):**
  - *Test 6 (IEEE 1588v2 Layer-2 PTP):* Upgraded to full 14-byte Layer-2 Ethernet MAC header + all
    16 bits of EtherType `0x88F7` validated on-chip via Pin-CLC0..2 + Thread 0 + 6-rule TCAM,
    explicitly rejecting IPv4 (`0x0800`), 1-bit-off EtherType (`0x88E7`), and PTP `Follow_Up`
    (`0x8`) decoys with `0.00 ns` (0-cycle) delta jitter across 4 Sync frames.
  - *Test 7 (NASDAQ ITCH/OUCH two-tier hybrid risk engine):* Kept Tier-1 deterministic `50.00 ns`
    (3-cycle) TCAM Kill-Switch (`Shares >= 32,768`) and added Tier-2 all-4-thread `DATA[3:0]`
    capture + on-chip 16-bit Byte-Engine exact numeric risk limit (`Shares > 25,000`), passing
    `1,000` and `24,576`, rejecting `25,088` on-chip (`0xDEAD` Mailbox + `HOST_IRQ`), and killing
    `36,864` in `50.00 ns`.
  - *Test 9 (IRIG-B ternary 2:5:8 PWM):* Prepended an 11-symbol unaligned mid-frame prefix with
    an isolated decoy `'P'`; Thread 1 now hunts on-silicon for the double-marker `P0 -> Pr` frame
    boundary before decoding BCD `14:37:52` (600x sim time-scale).
  - *Test 10 (8b/10b + dual-polarity K28.5 comma):* Added Pin-CLC1 (`5 zeros`) alongside Pin-CLC0
    (`5 ones`) to lock on both `K28.5(RD-)` (3-bit off) and `K28.5(RD+)` (7-bit off), and moved
    5b/6b + 3b/4b LUT decode (`64w + 16w` in SRAM #3) and strict running-disparity checking onto
    the on-chip Byte-Engine at full `5.00 Mbps` wire speed (`~106 clks/symbol < 120`), catching
    an injected wrong-polarity RD violation (`0xEE03` + `HOST_IRQ`).
- **LibreLane Run 3 import & Run 4 sign-off prep (`9f7c47a`):**
  - Imported stock 4-SRAM Run 3 (`v02/physical/results/2026-12-26_4sram_v03_run3/`: `0` synth
    checks, **10/10 Tiny Tapeout precheck pass**, `0` KLayout DRC/route DRC/antenna/LVS/PDN
    errors, `-0.125 ns` slow setup on `h_req -> rd_q1[3]`).
  - Enabled LibreLane 3.1.0 post-GRT timing/design repair in `config_{4,3}sram.json`, converted
    `v02/test/test_v02.py` Tests 2-8 to 100% external pin/CSR-only checks (verified `8/8` pass on
    RTL, staged `4sram` build, and flattened 35,379-cell GL netlist), fixed `stage_tapeout.py`
    (`isa_spec.py` + `$(TEST_DIR)`), and deduplicated endpoints in `parse_librelane_summary.py`
    (`131/131` pytest pass).
- **Write-up-ready documentation sync (`README.md`, `v02/docs/verification.md`, `v02/docs/physical.md`):**
  Synced all verification methodologies, formal SAT tables (`27/27 Q.E.D.`), mutation tables
  (`86/86` RTL, `20/20` compiler), blinded protocol benchmarks (`300 + 504`), GL rand-init
  (`4,309` FFs), and Run 3/4 status.

## v0.3.0-rc.1 (2026-12-26)

Zero RTL changes vs. `v0.3.0-beta.1` (keeps physical LibreLane Run 3 GDS valid):

- **`.bproto` Compiler v2 & 6 adversarial bug fixes (`v02/compiler/`, `v02/sw/rp2350_loader.py`):**
  Added first-class `.bproto` syntax and ordered CSR backend lowering for all Wave 5 and Wave 7
  hardware blocks (`dpll`, `wait_dpll` auto-fused with `shift_in`, `glitch_filter`, `event`
  crossbar + `emit_event`/`wait_event`, autonomous dual-channel `dma`, `pair_compare`, and
  `auto_fuzzer`), exact cached branch-and-bound arbitrary asymmetric TDM wheel synthesis
  (`L <= 8`, e.g., `[0,1,0,2,0,1,0,3]` and `[0,1,2,0,1,0,2,1]`), user counters (`counter`,
  `dec_nz`/`dec_jz`, dynamic `repeat <counter>`), and a 4-stage cross-bundle VLIW peephole
  optimizer (`1.53x` packing on the 145-program fuzz suite, `1,325 -> 1,241` words, `-6.3%`).
  Root-cause fixed all 6 bugs surfaced by Track 8E adversarial fuzzing (`BUG-8E-01`..`BUG-8E-06`,
  including two silent RTL miscompiles on nested `repeat`/`break` and Hi-Z `enable_oe -> drive`).
  Verified `119/119` Python SW/compiler unit tests, `15/15` live RTL compiler tests (including 4
  new v0.3 `.bproto` examples), and `145/145` valid + `30/30` negative differential fuzzing.
- **HFT adversarial protocols, non-list real protocols & 4-thread concurrency (`v02/test/test_v02_hft_real_protos.py`):**
  Verified `11/11` live wire-level RTL tests on unmodified `v02/rtl/`: MIL-STD-1553 (1 Mbps
  Manchester + 90-cycle illegal `1.5T` command/data sync pulses), DMX512 (250 kbaud + real
  88-92 us BREAK / 8-12 us MAB + 25 slots), I2S digital audio (1.5 MHz BCLK, 0-cycle jitter),
  QSPI 4-bit parallel nibble mode (7.50 Mbps Quad, 16.7 ns Ext2 handoff, 0 contention), LIN 2.2A
  (open-drain TX + DPLL0 lock on `+1.69%` drifted master), IEEE 1588v2 PTP hardware timestamping
  (`16.67 ns` resolution, `0.00 ns` jitter), NASDAQ ITCH/OUCH wire-speed binary risk-filter with
  exact **50.00 ns (3-cycle)** hardware Kill-Switch reflex, IEEE 802.3 MDIO Clause 22 (2.50 MHz
  bidirectional tristate turnaround, 0 contention), IRIG-B 3-symbol 2:5:8 PWM, 8b/10b running
  disparity + K28.5 comma alignment (3-bit and 7-bit misalignment lock), and simultaneous
  4-thread concurrency (`1,103`-cycle 4-way overlap, `15.250 Mbps` aggregate throughput, 0
  crosstalk).
- **Third-party MIT Verilog IP interoperability suite (`v02/test/third_party/`, `v02/test/test_v02_interop.py`):**
  Eliminated self-grading bias by wiring BRAAVOS pins directly to 9 unmodified MIT-licensed
  upstream Verilog IP files (`alexforencich/verilog-uart`, `alexforencich/verilog-i2c`,
  `alexforencich/verilog-ethernet` `axis_gmii_rx`/`lfsr`, and `nandland/spi-master`). Verified
  `5/5` live `iverilog` interop tests: full-duplex UART at 115.2k/500k/1.5M baud, bidirectional
  open-drain I2C controller + target with 160-cycle SCL clock stretching and 0 OD violations,
  SPI modes 0-3, 76-byte 10BASE-T Ethernet FCS verification + 1-bit payload/FCS fault rejection,
  and 3-core simultaneous UART+I2C+SPI wire-level overlap (`861` clocks).
- **Expanded formal SAT (`27/27 Q.E.D.`), `86/86` RTL mutation, and post-synthesis randomized GL sim (`v02/verif/`):**
  Added 14 formal SAT proofs (`9/9` `read_verilog -formal` harnesses, `27/27 Q.E.D.`) covering
  `braavos_v02_dpll.v` (unbounded `[-512,+511]` trim clamp), `ext2_thread_xbar_dma.v` (address
  bounds, burst completion, arbiter mutex), `ext3_tcam_auto_fuzzer.v` (unbounded open-drain
  safety under active fault injection), and `braavos_pair.v` (monotonic saturating counter and
  frozen first-fault latch). Added 8 surgical `braavos_pair.v` mutants (`86/86 = 100.0%` full-chip
  RTL mutants killed). Built `synth_gl_randinit.py` synthesizing all 35,379 cells (`4,309` FFs)
  and passing `18/18` live tests across 6 power-up modes (`POWERUP_SEED=1,42,1337,2026`, `ALL1`,
  and `ALL-X`) with 0 `X`/`Z` output leakage; hardened `v02/test/Makefile` `GATES=yes` for final
  post-layout PDK sign-off.
- **Targeted adversarial compiler fuzzing, `20/20` compiler mutation & 504-protocol space stress (`v02/verif/`):**
  Cross-verified Compiler v2 with `140/140` adversarial nested-CFG/multi-thread differential RTL
  programs (`1.40x` packing, `0/6` `BUG-8E-01..06` remaining), `44/44` negative rejections,
  `20/20 (100.0%)` compiler mutants killed across all 5 passes, `504` unseen blinded synthetic
  protocols (`504/504` compiled, `499/504 = 99.01%` live RTL pass), `54` concurrent tuples
  (`16/16` 3-way, `8/8` 4-way), and `28/28 (100.0%)` exact `+/-1`-cycle `d_max`/`R_i` boundary
  probes. Wired `hft_real`, `interop`, `mutate_compiler.py`, and `27/27` formal SAT into
  `.github/workflows/v02_verify.yaml` (`69/69` CI cocotb RTL tests).

## v0.3.0-beta.1 (2026-12-26)

- **Architectural `FLOW_RPT` commit-rollback & strict Yosys loop-var hygiene (`v02/rtl/`):**
  Added committed architectural repeat state (`t_rpt_en_arch`, `t_rpt_cnt_arch`) in
  `braavos_v02_barrel_core.v` updated strictly on `ex_commit`, restoring speculative repeat
  counters on `ex_stall`/`ex_redirect`/`ex_dly_flush` and handling 1-instruction `FLOW_RPT`
  bodies on `[0,0,0,0]` (`ex_rpt_1inst_flush`) with 0 increase in max CMOS depth (`34` CMOS /
  `73` NAND, code-SRAM `A_MEN` = `4` CMOS). Split shared `integer j` in
  `ext2_thread_xbar_dma.v` into dedicated `j_comb` / `j_seq` for LibreLane strict synthesis.
  Verified with `test_08_rpt_wait_delay_single_inst_all_wheels` (all 4 wheels), 13/13 MiniSAT
  formal proofs (`proof6_rpt_stall_preserves_arch_cnt` Q.E.D.), 152/152 barrel differential
  fuzzer (`445,056` checks, 0 mismatches), and 78/78 (100.0%) full-chip mutants killed.
- **Dual-bound `d_max` schedulability theorem, compiler fixes (`L2/L6/L8/L9`), and 5-seed
  300-protocol benchmark (`v02/compiler/`, `v02/verif/proto_space_bench.py`):**
  Formalized both the Average Throughput Frontier (`w_i / L`) and the Hard Edge-Deadline /
  Jitter Frontier (`d_max(i)` worst circular wheel gap, `J_wheel = (d_max - d_min) / f_clk`),
  verifying `[0,1,2,3,0,1,2,3]` (`d_max=4`) passes while `[0,1,2,0,3,1,2,3]` (`d_max=5`) is
  rejected on a 4-clock deadline. Fixed compiler limitations `L2` (CFG per-path `if/else`
  timing inside `at_rate`), `L6` (`d<=2` branch-stall model), `L8` (per-thread `at_rate`
  oversampling), and `L9` (single-pin Manchester Lane-1 reservation), plus 3 stress-discovered
  edge fixes (`47/47` unit tests, `145/145` differential fuzz RTL pass). Multi-seed blinded
  benchmark across 5 independent seeds (`20260601, 777, 101, 202, 303`): **300/300 unseen
  protocols compiled and 300/300 live RTL PASS (100.0%)**, **25/25 concurrent pairs PASS**,
  and **10/10 boundary probes rejected (100.0% frontier accuracy)**.
- **Unified `braavos_pair` two-device comparator + drifting DPLL proof (`v02/rtl/braavos_pair.v`,
  `v02/test/test_v02_paired_dpll.py`):**
  Integrated `braavos_pair.v` (from upstream `codex/braavos-paired-vliw`) at collision-free
  CSRs `0x150..0x154` (keeping `ext1` at `0x110..0x117`; full chip `47,349` Yosys cells,
  `4,309` FFs, 0 latches, 0 Verilator/Icarus warnings, 30-file 4-SRAM `stage_tapeout.py` pass).
  Verified `5/5` live RTL tests including oppositely drifting 64-byte 10BASE-T Ethernet
  (`+1.0%` vs `-1.0%`) and 32-byte stuffed USB 1.1 LS (`+1.5%` vs `-1.5%` + 61 EMI spikes
  rejected by Ext1) lockstep comparisons and single-bit fault localization in a 12-byte SPI
  verdict burst. Wired `paired_dpll` into `.github/workflows/v02_verify.yaml` (`45/45` cocotb
  RTL tests passing).

## v0.3.0-alpha.2 (2026-12-26)

- **Blinded 7D random-protocol benchmark & schedulability frontier (`v02/verif/proto_space_bench.py`):**
  Defined a 7-dimensional parametric protocol space (line coding, 5-16b word width, bit order,
  parity/CRC width and random polynomials, push-pull/open-drain/half-duplex bus mode, preamble/
  stuffing, and arbitrary bitrates from 122 kbps to 7.50 Mbps). Sampled 60 unseen synthetic
  protocols (`seed=20260601`), auto-emitted `.bproto` with zero human edits, compiled through
  `v02/compiler/`, and verified 60/60 (100.0%) live on `iverilog` RTL (0 open-drain violations,
  0 bus contention cycles). Verified 10/10 out-of-frontier boundary probes cleanly rejected
  (100.0% 70/70 analytical schedulability frontier accuracy) and 5/5 random concurrent
  multi-protocol pairs live on RTL; plotted `v02/verif/proto_space_frontier.svg` and documented
  9 edge compiler/architecture limitations (`L1`..`L9`).
- **Compiler translation validation & 6 root-cause VLIW fixes (`v02/compiler/`):**
  Built an independent sequential `.bproto` AST reference interpreter (`ref_interp.py`) and
  seeded differential fuzzer (`fuzz_compiler.py`, `test_fuzz_compiler_rtl.py`). Uncovered and
  root-cause fixed 6 genuine VLIW compiler bugs (`W6B-01`..`W6B-06`: `FLOW_RPT` body merging,
  `TX_PULL`/`JF_TX_EMPTY` FIFO hazard merging, missing `PIN_OUT` <-> `PIN_OE` DAG edges,
  `arb_check` Lane-0 binding, trailing loop-back `dly` absorption, and back-to-back `FLOW_RPT`
  slot overwrite). Verified 145/145 random fuzzed programs live on RTL (1,902 -> 1,325 VLIW
  words = 1.435x packing), 30/30 malformed/infeasible specs cleanly rejected, and 37/37 unit
  tests passing.
- **DPLL Shmoo characterization, chaos contention storm, and 76-mutant full-chip score (`v02/verif/`, `v02/test/test_v02_chaos.py`):**
  Swept 255 live 32-byte RTL runs across Drift x Jitter x Run-Length on `braavos_v02_dpll.v`
  (`v02/verif/dpll_shmoo.py`: +/-4.0% symmetric lock at `R_max=6b` / 0-1 clk jitter, +/-3.0% at
  +/-66.7 ns jitter, 97.25% 248/255 agreement with closed-form tracking model); added 4-test
  adversarial chaos suite (`test_v02_chaos.py`: 4-master single-port SRAM #3 storm, 308 EMI
  spikes rejected per drifting USB frame, mid-packet TCAM/Ext3 fault injection + RLE LA capture,
  and 4-thread `FLOW_EVT` ring across dirty resets, 4/4 PASS, wired into CI); extended
  `fuzz_v02_barrel.py` with `FLOW_WAIT_DPLL`/`FLOW_EVT` (140/140 PASS, 409,920 signal checks,
  0 mismatches); expanded `mutate_v02.py` from 40 to 76 non-equivalent mutants across all 7
  v0.2/v0.3 RTL modules (**76/76 = 100.0% KILLED**).
- **Team update brief:** Added `docs/BRAAVOS_v0.3_Update_Brief.pdf`.

## v0.3.0-alpha.1 (2026-12-26)

- **Continuous hardware clock recovery (2x fractional phase-nudge DPLLs):** Added
  `v02/rtl/braavos_v02_dpll.v` (CSRs `0x140..0x14F`, `FLOW_WAIT_DPLL = 0xE`) with 16-bit
  fractional phase accumulator, signed 10-bit integral frequency trim, proportional phase nudge,
  NRZ/NRZI and Manchester windowing, and 4-bit sample queues mapped into `src_vec[31:24]`.
  Verified live on 64-byte (512-bit) drifting 10BASE-T Ethernet (+/-1.5% and +500 ppm w/ non-zero
  initial phase, HW CRC-32 `0x68E54A06`, 0 bit slips) and 32-byte stuffed USB 1.1 LS NRZI
  (+/-1.5% drift = 4.58 bit periods accumulated, 17 stuff bits stripped, HW CRC-16 `0xB001`).
- **Integrated silicon extensions in `braavos_v02_top.v`:** Wired `ext1_pin_glitch_filter.v`
  (13-pin Majority-3 voter + deglitcher, 0-cycle default bypass), `ext2_thread_xbar_dma.v`
  (1-cycle 4x4 thread event crossbar + dual-channel autonomous FIFO/SRAM burst DMA), and
  `ext3_tcam_auto_fuzzer.v` (TCAM/CLC-triggered delayed compliance fuzzer + simultaneous RLE LA
  trigger). Full-chip Yosys synthesis: `46,040` cells (0 latches, ~`66.9%` calibrated 8x4 die
  incl. 4x SRAMs), `34` CMOS / `72` NAND max depth (`-4` CMOS vs. v0.1), `4` CMOS code-SRAM
  `A_MEN`, 0 Verilator `-Wall` and 0 Icarus `-g2005 -Wall` warnings.
- **5-pass VLIW Protocol Compiler (`v02/compiler/`):** Built zero-dependency `.bproto` frontend,
  automatic TDM wheel/divider solver, dependence-DAG VLIW bundle packer, compile-time static
  timing and open-drain safety verifier, boolean Pin-CLC LUT4 + TCAM synthesizer, and unified
  `rp2350_loader.py` image backend. Cuts source size by 2.41x and packs 8.4% fewer VLIW words
  than hand-written assembly across 6 protocols (`31/31` unit & negative-check tests + `7/7`
  live closed-loop RTL simulations passing).

## v0.2.0-rc.2 (2026-12-25)

- **RTL lint and CI alignment:** Resolved all Verilator (`-Wall -Wno-DECLFILENAME`) and Icarus
  (`-g2005 -Wall`) warnings across `v02/rtl/` and `v02/extensions/` with zero `lint_off` pragmas;
  added `GATES=yes`, `FST`, `WAVES=0`, and `POWERUP_SEED` support to `v02/test/Makefile` and
  `tb_v02.v`; added `.github/workflows/v02_verify.yaml`. Full-chip Yosys `ltp -noff` depth
  measured at `30` CMOS / `63` NAND (`-8` CMOS / `-14` NAND relative to v0.1).
- **Text assembler, `byteasm.py` reuse, and real protocol upgrades:** Added plain-text VLIW
  assembly frontend `assemble(text)` to `v02/sw/v02_asm.py` (40/40 pytest cases); replaced all
  raw byte-engine hex encodings in `v02/examples/` with `sw/braavos/byteasm.py`; upgraded I2C
  target to single-load on-chip 7-bit address matching (`0x50` ACK / `0x51` NACK), added USB 1.1
  LS on-chip NRZI decode + 6-ones destuffing + hardware CRC-16 RX (`test_05b`), tested 10BASE-T
  RX across all 3 arrival phases, and added +/-1.5% UART clock-drift RX tests (10/10 protocol
  RTL tests passing).
- **Verification re-sync:** Updated shifted RTL anchors in `v02/verif/mutate_v02.py`, enabled
  `WAVES=0` for mutation runs, and re-ran all four `v02/verif/` suites on the lint-clean RTL:
  12/12 formal SAT Q.E.D., 120/120 differential fuzzer (0 mismatches, 0 errata), 5/5 VCD wire
  checks (0 violations), and 40/40 (100.0%) mutation score.
- **Documentation consolidation:** Replaced nine scattered markdown reports under `v02/` with
  four datasheet-style documents in `v02/docs/` (`architecture.md`, `verification.md`,
  `physical.md`, `info.md`) plus `v02/extensions/README.md`; updated `v02/physical/stage_tapeout.py`
  to copy `v02/docs/info.md`; replaced `docs/BRAAVOS_v0.2_Exploration_Brief.pdf` with
  `docs/BRAAVOS_v0.2_Brief.pdf`.
- **Branch model:** Consolidated active development onto `main`, keeping `v0.1-baseline`
  (unmodified upstream snapshot) and `v0.1-bugfixes` (fallback safety net) as the other two
  repository branches.

## v0.2.0-rc.1 (2026-12-25)

- **Pre-tapeout RTL fixes:**
  - Speculative code-SRAM read enable (`sram_{lo,hi}_men`) in `v02/rtl/braavos_v02_barrel_core.v`,
    reducing code-SRAM `A_MEN` logic depth from `28` to `4` CMOS gates (`53` to `8` NAND).
  - Registered `uo_obs_r` loopback in `v02/rtl/braavos_v02_pin_fe.v`, removing the combinational
    double-crossbar loopback path.
  - Widened Pin-CLC sustain counter compare from 7 bits to 8 bits in `braavos_v02_pin_fe.v`,
    closing the 128-cycle steady-high wrap erratum found by differential fuzzing; added
    `test_07_pin_clc_steady_high_no_wrap` and unbounded formal proof `proof_clc_no_wrap`.
- **Staging CLI:** Added `v02/physical/stage_tapeout.py` to build and compile-check a 25-file
  Tiny Tapeout `ttihp27a` directory in `4sram` or `3sram` mode.
- **Additional protocols and demos (`v02/examples/novel_protocols.py`, `v02/test/test_v02_novel.py`):**
  Added 4 protocols without RTL changes (WS2812B 800 kHz, bidirectional open-drain PS/2,
  4-wire IEEE 1149.1 JTAG TAP, and 38 kHz NEC IR) plus 2 multi-thread system tests (autonomous
  UART-to-SPI bridge and on-chip auto-baud measurement across 115.2 kbaud and 921.6 kbaud),
  all 6/6 passing.
- **Standalone extensions (`v02/extensions/`):** Prototyped and Yosys-benchmarked four isolated
  experimental modules (`ext1_pin_glitch_filter.v`, `ext2_thread_xbar_dma.v`,
  `ext3_tcam_auto_fuzzer.v`, `ext4_stream_codec_lut.v`), 4/4 cocotb unit tests passing, not
  wired into `braavos_v02_top.v`.

## v0.2.0-beta.1 (2026-12-25)

- **Core protocols and RP2350 loader (`v02/examples/protocols.py`, `v02/sw/rp2350_loader.py`):**
  Verified 8 protocols live in RTL (`9/9` cocotb tests + `16/16` pytest loader tests): UART
  full-duplex, SPI modes 0-3 (0 power-on glitches), I2C controller + target (TCAM ACK, clock
  stretch, Pin-CLC STOP), CAN 2.0A (1.0 Mbps, 5-bit stuffing, hardware CRC-15, TCAM arb kill),
  USB 1.1 Low-Speed (1.5 Mbps NRZI, 6-ones stuffing, CRC-16, SE0, turnaround ACK), full-duplex
  10BASE-T (10.0 Mbps on `[0,1,2]`, dual CRC-32), ARM SWD, and 1-Wire at 60 MHz.
- **Verification suite (`v02/verif/`):** Built formal SAT harness (`run_formal_v02.py`, 11/11
  then 12/12 Q.E.D.), multi-thread differential fuzzer (`fuzz_v02_barrel.py`, 120 programs),
  independent VCD wire checker (`vcd_verify_v02.py`, 5/5 pass + sigrok CSV export), and
  40-mutant parallel RTL mutation tester (`mutate_v02.py`, 100.0% combined kill score).
- **Physical readiness (`v02/physical/`):** Audited v0.1's PDN/IR-drop scripts for multi-SRAM
  use, fixed five stacked-SRAM defects in `odb_stripes_v02.py` (5/5 unit tests), created
  `0.000 um` grid/PDN-aligned `config_4sram.json` and `config_3sram.json` floorplans with SVG
  maps (9/9 validator checks), added Yosys `ltp` depth audit, and added the compact LibreLane
  log parser (`parse_librelane_summary.py`, 3/3 unit tests).

## v0.2.0-alpha.2 (2026-12-25)

- **BRAAVOS v0.2 initial RTL (`v02/`):** Created single-source-of-truth spec (`v02/spec/isa_spec.py`),
  assembler (`v02/sw/v02_asm.py`), 4-stage barrel-threaded 32-bit VLIW core (`512x32` dual SRAM),
  60 MHz pin front-end (4x Pin-CLC, 6-rule TCAM, 24-bit timer), and RLE logic analyzer + glitch
  fuzzer (SRAM #4), reusing v0.1's host SPI, byte-engine, CRC, and FIFO modules. Initial 6/6
  cocotb tests passing and latch-free Yosys synthesis.
- **v0.1 fallback fixes (`v0.1-bugfixes`):** Patched three v0.1 bit-engine bugs (differential
  Manchester phase-0 inversion, half-period DPLL/resync reload, inter-bit stuff-replay duration)
  with 8/8 baseline + 6/6 regression tests passing.
- **Verification factory (`experiments/verif_factory/`):** Built reusable wire checkers (SPI,
  I2C, UART, 10BASE-T, CAN, USB), v0.1 mutation runner, fuzzer, and formal proofs.

## v0.2.0-alpha.1 (2026-12-25)

- **v0.1 pain-test (`experiments/pain_test/`):** Reproduced three v0.1 bit-engine bugs and
  measured instruction-store overflows on 4 of 5 multi-feature protocols.
- **Stage 0 architecture bake-off (`experiments/arch_lab/`):** Benchmarked six cycle-accurate
  60 MHz Python simulators across eight protocols, selecting the barrel-threaded VLIW core
  paired with Pin-CLC, wildcard TCAM reflex, 24-bit timer, and RLE LA/fuzzer.

## v0.1-baseline (2026-12-24)

- Upstream snapshot of `lucasew0/ttihp-js-asic@v0.1-baseline`: dual-plane v0.1 RTL, 8/8
  baseline cocotb tests, hardened at 60 MHz (~53% die utilization, 1x IHP `512x16` SRAM).
