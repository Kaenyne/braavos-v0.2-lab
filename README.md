# BRAAVOS

Reprogrammable protocol emulator ASIC for Tiny Tapeout `ttihp27a` (IHP `sg13cmos5l`, 8x4 tiles,
60 MHz), targeting the
[Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/).
Branched from `lucasew0/ttihp-js-asic@v0.1-baseline`.

## Repository layout

| Path | Contents | Status |
|---|---|---|
| `src/`, `sw/`, `test/`, `docs/` | BRAAVOS v0.1 baseline (`tt_um_lucasew0_braavos`, `G_ID = 0xC401`, 1x SRAM) | Unmodified upstream baseline; hardened at 60 MHz (~53% die utilization) |
| `v02/` | BRAAVOS v0.2/v0.3 candidate (`tt_um_lucasew0_braavos_v02`, `G_ID = 0xC402`, 4x SRAM, 3-SRAM fallback, 2x fractional DPLL, integrated glitch filter / thread crossbar + DMA / TCAM auto-fuzzer / `braavos_pair` two-device comparator at CSR `0x150..0x154`) | **Stock 4-SRAM LibreLane Run 4 GREEN** (`+0.893 ns` slow setup, 0 SRAM slew, 10/10 TT precheck, 0 KLayout DRC/IHP antenna/LVS, **8/8 post-layout PDK GL**); 69/69 CI cocotb RTL, 37/37 formal SAT, 13/13 RTL===GL equiv, 152+125 fuzz, 300+504 protocol benchmarks, 86/86 RTL + 30/30 compiler mutation, 5/5 GL MIT IP interop |
| `v02/compiler/` | 5-pass VLIW protocol compiler v2 (`.bproto` DSL w/ first-class `dpll`, `glitch_filter`, `event`, `dma`, `pair_compare`, `auto_fuzzer`, user counters, cached branch-and-bound `L <= 8` asymmetric TDM solver, 4-stage peephole, Dual-Bound `d_max` timing verifier) + independent `ref_interp.py` validator | 69/69 compiler unit tests + 15/15 protocol RTL + 145+140+120 differential/adversarial/v2 fuzz RTL (20 bugs fixed) + 30/30 compiler mutation passing |
| `v02/docs/` | Datasheet-style v0.2/v0.3 specs: `architecture.md`, `verification.md`, `physical.md`, `info.md` | Current reference documentation |
| `v02/extensions/` | Standalone archive of experimental modules (`ext1`–`ext3` now integrated in `v02/rtl/`; `ext4` 4B/5B + LUT codec remains optional) | Unit-tested and Yosys-benchmarked |
| `experiments/` | Stage 0 architecture bake-off (`arch_lab/`), v0.1 pain-test suite (`pain_test/`), and wire checkers (`verif_factory/`) | Archived exploration and shared VCD protocol checkers |
| `docs/BRAAVOS_v0.3_Architecture_and_Verification_Dossier.pdf` | **8-page comprehensive v0.3 Architecture, Compiler v2, 7D Protocol-Space, HFT/MIT Interop, 10-Layer Verification & Run 4 Physical Sign-Off Dossier** (companion to earlier Wave 5/6 briefs in `docs/`) | Team sync & write-up dossier |

## Git branches

| Branch | Purpose |
|---|---|
| `main` | Integrated workspace containing unmodified v0.1 (`src/`), candidate v0.2/v0.3 (`v02/`), VLIW Compiler v2 (`v02/compiler/`), and archived exploration (`experiments/`) |
| `hardening-results` | Archived local LibreLane 3.1.0 physical hardening runs and Tiny Tapeout precheck artifacts |
| `v0.1-baseline` | Unmodified snapshot of `lucasew0/ttihp-js-asic@v0.1-baseline` for clean diffs |
| `v0.1-bugfixes` | Fallback safety-net branch fixing three v0.1 RTL bugs in `src/braavos_bit_engine.v` with no CSR or ISA changes |

## BRAAVOS v0.2 / v0.3 status summary

- **RTL and lint:** Zero warnings under `verilator --lint-only -Wall -Wno-DECLFILENAME` and
  `iverilog -g2005 -Wall` (checked in `.github/workflows/v02_verify.yaml`). Latch-free
  synchronous RTL (`28,559` post-ABC flattened Yosys cells / `4,309` FFs, 4x SRAMs; `34` CMOS /
  `73` NAND max combinational depth vs. `38` / `77` in v0.1; code-SRAM `A_MEN` at `4` CMOS).
  Includes architectural `FLOW_RPT` commit-rollback across all 4 wheels and clean
  combinational/sequential loop variables (`0` LibreLane `YosysSynthChecks` problems in Run 4).
- **Hardware clock recovery, `braavos_pair` comparator & integrated peripherals:** 2x 60 MHz
  fractional phase-nudge DPLLs characterized across a 255-point Drift x Jitter x Run-Length Shmoo
  sweep (`97.25%` analytical match) and integrated alongside `braavos_pair.v` (CSRs `0x150..0x154`,
  collision-free with `ext1` at `0x110..0x117`). Proven live on oppositely drifting 64-byte
  10BASE-T Ethernet (`+1.0%` vs `-1.0%`) and 32-byte stuffed USB 1.1 LS (`+1.5%` vs `-1.5%` +
  61 EMI spikes rejected by Ext1) lockstep comparisons, detecting single-bit faults in a 12-byte
  SPI verdict burst.
- **VLIW Protocol Compiler v2 (`v02/compiler/`):** Compiles concise `.bproto` specs with
  first-class syntax for all Wave 5/7 silicon (`dpll`/`wait_dpll`, `glitch_filter`, `event`,
  `dma`, `pair_compare`, `auto_fuzzer`), user counters, exact cached branch-and-bound `L <= 8`
  asymmetric TDM wheel synthesis, Dual-Bound `d_max` edge-deadline + average-throughput timing
  verification, and 4-stage cross-bundle peephole optimization (`1.53x` packing on the
  145-program fuzz suite, `1,241` words, `-6.3%`). Verified via `ref_interp.py` translation
  validation (`145/145` + `140/140` v1 adversarial + `120/120` v2 feature fuzz RTL pass,
  `30 + 44 + 40` negative rejections, **20 real compiler bugs found and fixed** across Waves 6-9),
  **30/30 (100.0%) compiler mutation kill score** across all 5 passes + v2 features, `69/69`
  compiler unit tests, and `15/15` live RTL protocol tests.
- **Verification & protocol breadth (`v02/docs/verification.md`):**
  - **69/69 CI cocotb RTL tests passing:** 8 core (100% pin/CSR-only, **8/8 PASS on post-layout
    PDK `GATES=yes`**), 10 core protocols (UART, SPI 0-3, I2C controller+target, CAN, USB TX+RX,
    10BASE-T, SWD, 1-Wire, RP2350 loader), 6 novel/demos (WS2812B, PS/2, JTAG, NEC IR, UART->SPI
    bridge, auto-baud), 5 DPLL/ext, 4 adversarial chaos storm, 5 paired DPLL comparator, **11
    HFT/non-list real protocols & 4-thread concurrency** (MIL-STD-1553, DMX512, I2S audio, QSPI
    4-bit nibbles, LIN 2.2A + DPLL, full 14-byte L2 Ethernet IEEE 1588v2 PTP `0.00 ns` jitter w/
    IPv4/`0x88E7`/Follow_Up rejection, two-tier NASDAQ ITCH/OUCH `50.00 ns` TCAM Kill-Switch +
    on-chip Byte-Engine exact `Shares > 25,000`, IEEE 802.3 Clause 22 MDIO, IRIG-B unaligned
    `P0->Pr` ternary PWM, 8b/10b dual-polarity `K28.5(RD-)`/`K28.5(RD+)` Pin-CLC0/1 lock +
    wire-speed on-chip Byte-Engine LUT decoder & RD violation detector, and `15.25 Mbps` 4-thread
    overlap), **5 third-party MIT Verilog IP interop tests** (`alexforencich/verilog-uart`,
    `verilog-i2c`, `verilog-ethernet`, `nandland/spi-master`, + 3-core overlap — **0 internal
    probes, proven 5/5 on RTL AND 5/5 directly on the flattened gate-level netlist with
    `4,309/4,309` flops randomized**), and 15 compiled `.bproto` v2 RTL tests.
  - **137/137 Python unit tests**, **37/37 Yosys MiniSAT formal proofs Q.E.D.** (`13/13`
    harnesses, `8.92M` vars, `24.04M` clauses across all 11 v0.2/v0.3 + v0.1 RTL blocks),
    **13/13 formal `RTL === Gate-Level` equivalence proofs** (`equiv_induct`: 12 submodules +
    full flattened top, **`9,405/9,405` `$equiv` cells proven**, 0 unproven), **152/152 barrel
    differential fuzzer programs** (`445,056` checks), **125/125 Full-SoC Byte-Engine, Mailbox,
    CRC0/CRC1 & 4-master SRAM #3 arbiter differential fuzzer programs** (`2.85M` cycles, `34,007`
    BE insns, `471` Host-vs-BE preemptions, `182` Host/BE-vs-DMA stalls, 0 mismatches),
    **300/300** 5-seed blinded random protocols + **504** 9-seed adversarial protocols (`499/504
    = 99.01%` RTL, `53/54` tuples, `28/28` exact `+/-1`-cycle boundary probes), 5/5 independent
    VCD wire checks, **86/86 (100.0%) full-chip parallel RTL mutation score**, and **18/18
    post-synthesis randomized flop-init GL tests (`4,309` FFs across 6 modes incl. `ALL1` and
    `ALL-X`, 0 X-leakage)**.
- **Physical hardening sign-off (`v02/docs/physical.md`):**
  - **Stock 4-SRAM LibreLane 3.1.0 Run 4 (`v02/physical/results/2026-12-26_4sram_v03_run4/`,
    commit `9f7c47a`) exited `0` cleanly** at `70.4%` utilization (`65.2%` stdcells, `91,050`
    insts), closing **60 MHz in all 3 corners** (`+0.893 ns` slow setup, `+6.749 ns` typ setup,
    `+9.995 ns` fast setup, `+0.035 ns` fast hold, `0.000 ns` setup/hold TNS), **`0` SRAM pin
    slew violations**, `0/0` typ/fast slew, `0` max-cap, **10/10 official Tiny Tapeout precheck
    PASS**, **`0` KLayout SG13CMOS5L DRC**, **`0` IHP KLayout antenna violations**, `0` router
    DRC/LVS, `0` PDN connectivity errors (`0.28 mV` VPWR / `0.24 mV` VGND), and **8/8
    post-layout PDK `GATES=yes` PASS** (`4,211` real IHP PDK flops randomized across seeds 1 &
    42 on `.nl.v` and seed 1 on `.pnl.v`). `stage_tapeout.py` updated to default
    `USE_POWER_PINS ?= 0` so Tiny Tapeout's official `.nl.v` `gl_test` compiles out-of-the-box.

## Common commands

```bash
# 1. Run all 9 v0.2/v0.3 RTL cocotb suites (69 CI tests total)
make -C v02/test WAVES=0
make -C v02/test protocols WAVES=0
make -C v02/test novel WAVES=0
make -C v02/test dpll_ext WAVES=0
make -C v02/test chaos WAVES=0
make -C v02/test paired_dpll WAVES=0
make -C v02/test hft_real WAVES=0
make -C v02/test interop WAVES=0
make -C v02/compiler WAVES=0

# 2. Run Python unit, compiler, PDN, log-parser, and floorplan geometry checks (137 pytest tests)
pytest -v v02/sw/ v02/compiler/test_compiler_unit.py v02/physical/test_pdn_v02.py v02/physical/test_parse_librelane_summary.py
python3 v02/physical/validate_floorplan.py v02/physical/config_4sram.json
python3 v02/physical/validate_floorplan.py v02/physical/config_3sram.json --allow-subset

# 3. Run formal SAT (37), RTL===GL equiv (13/13), barrel & Full-SoC fuzzers, protocol benchmarks, compiler fuzz/mut (30), Shmoo, VCD, 86-mutant RTL, and 4,309-FF GL rand-init
python3 v02/verif/formal/run_formal_v02.py
python3 v02/verif/formal/run_equiv_gl.py
python3 v02/verif/fuzz_v02_barrel.py
python3 v02/verif/fuzz_v02_soc.py
python3 v02/verif/proto_space_bench.py --multi-seed
python3 v02/verif/proto_space_adversarial.py --workers 3
make -C v02/compiler WAVES=0 COCOTB_TEST_MODULES=test_fuzz_compiler_rtl
python3 v02/verif/fuzz_compiler_adversarial.py
python3 v02/verif/fuzz_compiler_v2.py
python3 v02/verif/mutate_compiler.py
python3 v02/verif/dpll_shmoo.py
python3 v02/verif/vcd_verify_v02.py
python3 v02/verif/mutate_v02.py --workers 4
python3 v02/verif/synth_gl_randinit.py --workers 3

# 4. Stage a self-contained Tiny Tapeout ttihp27a hardening directory (4sram or 3sram)
python3 v02/physical/stage_tapeout.py --mode 4sram --out /tmp/tt_braavos_v02
```

For full version history see [`CHANGELOG.md`](CHANGELOG.md). For v0.1 architecture and build
notes see [`docs/architecture.md`](docs/architecture.md) and [`docs/info.md`](docs/info.md).
