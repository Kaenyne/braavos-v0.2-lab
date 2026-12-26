# BRAAVOS

Reprogrammable protocol emulator ASIC for Tiny Tapeout `ttihp27a` (IHP `sg13cmos5l`, 8x4 tiles,
60 MHz), targeting the
[Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/).
Branched from `lucasew0/ttihp-js-asic@v0.1-baseline`.

## Repository layout

| Path | Contents | Status |
|---|---|---|
| `src/`, `sw/`, `test/`, `docs/` | BRAAVOS v0.1 baseline (`tt_um_lucasew0_braavos`, `G_ID = 0xC401`, 1x SRAM) | Unmodified upstream baseline; hardened at 60 MHz (~53% die utilization) |
| `v02/` | BRAAVOS v0.2 candidate (`tt_um_lucasew0_braavos_v02`, `G_ID = 0xC402`, 4x SRAM, 3-SRAM fallback, 2x fractional DPLL, integrated glitch filter / thread crossbar + DMA / TCAM auto-fuzzer) | RTL, lint, simulation, formal SAT, fuzzing, VCD, Shmoo, chaos, and 76-mutant full-chip coverage complete; LibreLane P&R pending |
| `v02/compiler/` | 5-pass VLIW protocol compiler (`.bproto` DSL -> DAG bundle packer, TDM solver, LUT4/TCAM synthesizer, static timing verifier, unified image) + independent `ref_interp.py` translation validator | 37/37 unit tests + 7/7 protocol RTL + 145/145 differential fuzz RTL passing (30/30 negative rejections) |
| `v02/docs/` | Datasheet-style v0.2 specs: `architecture.md`, `verification.md`, `physical.md`, `info.md` | Current reference documentation |
| `v02/extensions/` | Standalone archive of experimental modules (`ext1`–`ext3` now integrated in `v02/rtl/`; `ext4` 4B/5B + LUT codec remains optional) | Unit-tested and Yosys-benchmarked |
| `experiments/` | Stage 0 architecture bake-off (`arch_lab/`), v0.1 pain-test suite (`pain_test/`), and wire checkers (`verif_factory/`) | Archived exploration and shared VCD protocol checkers |
| `docs/BRAAVOS_v0.3_Update_Brief.pdf` | 6-page team engineering update brief summarizing v0.3 silicon, VLIW compiler, Wave 6 validation, and LibreLane hardening plan | Current team update brief |

## Git branches

| Branch | Purpose |
|---|---|
| `main` | Integrated workspace containing unmodified v0.1 (`src/`), candidate v0.2/v0.3 (`v02/`), VLIW compiler (`v02/compiler/`), and archived exploration (`experiments/`) |
| `v0.1-baseline` | Unmodified snapshot of `lucasew0/ttihp-js-asic@v0.1-baseline` for clean diffs |
| `v0.1-bugfixes` | Fallback safety-net branch fixing three v0.1 RTL bugs in `src/braavos_bit_engine.v` with no CSR or ISA changes |

## BRAAVOS v0.2 / v0.3 status summary

- **RTL and lint:** Zero warnings under `verilator --lint-only -Wall -Wno-DECLFILENAME` and
  `iverilog -g2005 -Wall` (checked in `.github/workflows/v02_verify.yaml`). Latch-free
  synchronous RTL (`46,040` cells, ~`66.9%` calibrated 8x4 die incl. 4x SRAMs; `34` CMOS /
  `72` NAND max combinational depth vs. `38` / `77` in v0.1; code-SRAM `A_MEN` at `4` CMOS).
- **Hardware clock recovery & integrated peripherals:** 2x 60 MHz fractional phase-nudge DPLLs
  proven on long drifting frames (64-byte 10BASE-T Ethernet and 32-byte stuffed USB 1.1 LS at
  +/-1.5% continuous drift, 0 bit slips) and characterized across a 255-point Drift x Jitter x
  Run-Length Shmoo sweep (`97.25%` analytical agreement), plus integrated 13-pin Majority-3 EMI
  glitch filter, 1-cycle 4x4 thread crossbar + dual-channel FIFO/SRAM burst DMA, and
  TCAM-triggered autonomous compliance fuzzer.
- **VLIW Protocol Compiler (`v02/compiler/`):** Compiles concise `.bproto` specs (2.41x smaller
  source than hand-written assembly, 8.4% fewer VLIW words via DAG bundle packing) with compile-time
  static timing and open-drain safety checks. Translation-validated via differential fuzzing
  against an independent sequential AST interpreter (`ref_interp.py`): 6 compiler bugs found and
  fixed (`W6B-01`..`W6B-06`), 145/145 fuzzed programs passing live on RTL, 30/30 malformed specs
  cleanly rejected, 37/37 unit tests and 7/7 protocol live RTL tests passing.
- **Blinded protocol-space & adversarial verification:** 60/60 blinded random unseen synthetic
  protocols across a 7D parametric space + 5/5 random concurrent multi-protocol pairs compiled
  with zero human edits and passed live on RTL, with 10/10 out-of-frontier probes cleanly
  rejected (`100.0%` analytical schedulability frontier accuracy); 39/39 cocotb RTL tests passing
  (7 core + 10 protocols + 6 novel/demos + 5 DPLL/ext + 4 adversarial chaos storm + 7 compiler),
  101/101 Python unit tests, 12/12 Yosys MiniSAT formal proofs Q.E.D., 140/140 extended barrel
  differential fuzzer programs (409,920 signal checks, 0 mismatches), 5/5 independent VCD wire
  checks (0 violations), and **76/76 (100.0%) full-chip parallel RTL mutation score** across all
  7 v0.2/v0.3 RTL modules.
- **Open before tapeout:** Local LibreLane `ttihp27a` place-and-route is starting now on v0.2/v0.3.
  3-corner 60 MHz static timing, routing congestion around 4 SRAMs, LVS/DRC/IR drop, and
  post-P&R gate-level simulation (`GATES=yes`) remain to be closed. See
  [`v02/docs/physical.md`](v02/docs/physical.md) and
  [`v02/docs/verification.md`](v02/docs/verification.md).

## Common commands

```bash
# 1. Run v0.2 RTL cocotb suites (core, protocols, novel, DPLL+extensions, chaos storm, compiler)
make -C v02/test WAVES=0
make -C v02/test protocols WAVES=0
make -C v02/test novel WAVES=0
make -C v02/test dpll_ext WAVES=0
make -C v02/test chaos WAVES=0
make -C v02/compiler WAVES=0

# 2. Run Python unit, compiler, and floorplan geometry checks
pytest -v v02/sw/ v02/compiler/test_compiler_unit.py v02/physical/test_pdn_v02.py v02/physical/test_parse_librelane_summary.py
python3 v02/physical/validate_floorplan.py v02/physical/config_4sram.json
python3 v02/physical/validate_floorplan.py v02/physical/config_3sram.json --allow-subset

# 3. Run formal SAT, differential fuzzer, blinded 7D protocol benchmark, compiler fuzz, Shmoo, VCD, and 76-mutant suite
python3 v02/verif/formal/run_formal_v02.py
python3 v02/verif/fuzz_v02_barrel.py
python3 v02/verif/proto_space_bench.py
make -C v02/compiler WAVES=0 COCOTB_TEST_MODULES=test_fuzz_compiler_rtl
python3 v02/verif/dpll_shmoo.py
python3 v02/verif/vcd_verify_v02.py
python3 v02/verif/mutate_v02.py --workers 4

# 4. Stage a self-contained Tiny Tapeout ttihp27a hardening directory (4sram or 3sram)
python3 v02/physical/stage_tapeout.py --mode 4sram --out /tmp/tt_braavos_v02
```

For full version history see [`CHANGELOG.md`](CHANGELOG.md). For v0.1 architecture and build
notes see [`docs/architecture.md`](docs/architecture.md) and [`docs/info.md`](docs/info.md).
