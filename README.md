# BRAAVOS

Reprogrammable protocol emulator ASIC for Tiny Tapeout `ttihp27a` (IHP `sg13cmos5l`, 8x4 tiles,
60 MHz), targeting the
[Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/).
Branched from `lucasew0/ttihp-js-asic@v0.1-baseline`.

## Repository layout

| Path | Contents | Status |
|---|---|---|
| `src/`, `sw/`, `test/`, `docs/` | BRAAVOS v0.1 baseline (`tt_um_lucasew0_braavos`, `G_ID = 0xC401`, 1x SRAM) | Unmodified upstream baseline; hardened at 60 MHz (~53% die utilization) |
| `v02/` | BRAAVOS v0.2/v0.3 candidate (`tt_um_lucasew0_braavos_v02`, `G_ID = 0xC402`, 4x SRAM, 3-SRAM fallback, 2x fractional DPLL, integrated glitch filter / thread crossbar + DMA / TCAM auto-fuzzer / `braavos_pair` two-device comparator at CSR `0x150..0x154`) | RTL, lint, simulation, formal SAT (13/13), fuzzing (152/152), 300-protocol 5-seed benchmark, Shmoo, chaos, and 78-mutant full-chip coverage complete; LibreLane P&R running |
| `v02/compiler/` | 5-pass VLIW protocol compiler (`.bproto` DSL -> DAG bundle packer, dual-bound `d_max` TDM solver, LUT4/TCAM synthesizer, CFG static timing verifier, unified image) + independent `ref_interp.py` translation validator | 47/47 unit tests + 7/7 protocol RTL + 145/145 differential fuzz RTL passing (30/30 negative rejections) |
| `v02/docs/` | Datasheet-style v0.2/v0.3 specs: `architecture.md`, `verification.md`, `physical.md`, `info.md` | Current reference documentation |
| `v02/extensions/` | Standalone archive of experimental modules (`ext1`–`ext3` now integrated in `v02/rtl/`; `ext4` 4B/5B + LUT codec remains optional) | Unit-tested and Yosys-benchmarked |
| `experiments/` | Stage 0 architecture bake-off (`arch_lab/`), v0.1 pain-test suite (`pain_test/`), and wire checkers (`verif_factory/`) | Archived exploration and shared VCD protocol checkers |
| `docs/BRAAVOS_Wave6_Verification_and_Writeup_Brief.pdf` | 7-page verification methodology, write-up strategy, and roadmap brief (companion to `docs/BRAAVOS_v0.3_Update_Brief.pdf`) | Team technical briefs |

## Git branches

| Branch | Purpose |
|---|---|
| `main` | Integrated workspace containing unmodified v0.1 (`src/`), candidate v0.2/v0.3 (`v02/`), VLIW compiler (`v02/compiler/`), and archived exploration (`experiments/`) |
| `v0.1-baseline` | Unmodified snapshot of `lucasew0/ttihp-js-asic@v0.1-baseline` for clean diffs |
| `v0.1-bugfixes` | Fallback safety-net branch fixing three v0.1 RTL bugs in `src/braavos_bit_engine.v` with no CSR or ISA changes |

## BRAAVOS v0.2 / v0.3 status summary

- **RTL and lint:** Zero warnings under `verilator --lint-only -Wall -Wno-DECLFILENAME` and
  `iverilog -g2005 -Wall` (checked in `.github/workflows/v02_verify.yaml`). Latch-free
  synchronous RTL (`47,349` cells, `4,309` FFs, 4x SRAMs; `34` CMOS / `73` NAND max combinational
  depth vs. `38` / `77` in v0.1; code-SRAM `A_MEN` at `4` CMOS). Includes architectural `FLOW_RPT`
  commit-rollback (handling `FLOW_WAIT`, `dly > 0`, and 1-instruction `[0,0,0,0]` repeat bodies
  across all 4 wheels) and dedicated combinational/sequential loop variables in `ext2_thread_xbar_dma.v`.
- **Hardware clock recovery, `braavos_pair` comparator & integrated peripherals:** 2x 60 MHz
  fractional phase-nudge DPLLs characterized across a 255-point Drift x Jitter x Run-Length Shmoo
  sweep (`97.25%` analytical match) and integrated alongside `braavos_pair.v` (CSRs `0x150..0x154`,
  collision-free with `ext1` at `0x110..0x117`). Proven live on oppositely drifting 64-byte
  10BASE-T Ethernet (`+1.0%` vs `-1.0%`) and 32-byte stuffed USB 1.1 LS (`+1.5%` vs `-1.5%` +
  61 EMI spikes rejected by Ext1) lockstep comparisons, detecting single-bit faults in a 12-byte
  SPI verdict burst.
- **VLIW Protocol Compiler (`v02/compiler/`):** Compiles concise `.bproto` specs (2.41x smaller
  source than hand-written assembly, 8.4% fewer VLIW words) with a Dual-Bound Schedulability
  Theorem enforcing both average throughput (`w_i / L`) and worst-case circular wheel gap
  `d_max(i)` edge deadlines, CFG per-path `if/else` timing inside `at_rate`, `d<=2` branch-stall
  modeling, and single-pin Manchester Lane-1 reservation. Translation-validated via `ref_interp.py`:
  145/145 fuzzed programs passing live on RTL, 30/30 malformed specs rejected, 47/47 unit tests
  and 7/7 protocol live RTL tests passing.
- **Multi-seed blinded protocol-space & adversarial verification:** **300/300 blinded random
  unseen synthetic protocols across 5 independent seeds (`20260601, 777, 101, 202, 303`)** +
  **25/25 random concurrent multi-protocol pairs** compiled with zero human edits and passed
  live on RTL, with 10/10 out-of-frontier probes cleanly rejected (`100.0%` frontier accuracy);
  **45/45 cocotb RTL tests** passing (8 core + 10 protocols + 6 novel/demos + 5 DPLL/ext + 4
  adversarial chaos storm + 5 drifting paired-device comparator + 7 compiler), 111/111 Python
  unit tests, **13/13 Yosys MiniSAT formal proofs Q.E.D.** (including unbounded `FLOW_RPT`
  stall rollback), **152/152 extended barrel differential fuzzer programs** (445,056 signal
  checks, 0 mismatches), 5/5 independent VCD wire checks (0 violations), and **78/78 (100.0%)
  full-chip parallel RTL mutation score**.
- **Open before tapeout:** Local LibreLane `ttihp27a` place-and-route is in progress on v0.3.
  3-corner 60 MHz static timing, routing congestion around 4 SRAMs, LVS/DRC/IR drop, and
  post-P&R gate-level simulation (`GATES=yes`) remain to be closed. See
  [`v02/docs/physical.md`](v02/docs/physical.md) and
  [`v02/docs/verification.md`](v02/docs/verification.md).

## Common commands

```bash
# 1. Run all 7 v0.2/v0.3 RTL cocotb suites (45 tests total)
make -C v02/test WAVES=0
make -C v02/test protocols WAVES=0
make -C v02/test novel WAVES=0
make -C v02/test dpll_ext WAVES=0
make -C v02/test chaos WAVES=0
make -C v02/test paired_dpll WAVES=0
make -C v02/compiler WAVES=0

# 2. Run Python unit, compiler, and floorplan geometry checks (111 pytest tests)
pytest -v v02/sw/ v02/compiler/test_compiler_unit.py v02/physical/test_pdn_v02.py v02/physical/test_parse_librelane_summary.py
python3 v02/physical/validate_floorplan.py v02/physical/config_4sram.json
python3 v02/physical/validate_floorplan.py v02/physical/config_3sram.json --allow-subset

# 3. Run formal SAT (13), barrel fuzzer (152), 5-seed 300-protocol benchmark, compiler fuzz (145), Shmoo (255), VCD, and 78-mutant suite
python3 v02/verif/formal/run_formal_v02.py
python3 v02/verif/fuzz_v02_barrel.py
python3 v02/verif/proto_space_bench.py --multi-seed
make -C v02/compiler WAVES=0 COCOTB_TEST_MODULES=test_fuzz_compiler_rtl
python3 v02/verif/dpll_shmoo.py
python3 v02/verif/vcd_verify_v02.py
python3 v02/verif/mutate_v02.py --workers 4

# 4. Stage a self-contained Tiny Tapeout ttihp27a hardening directory (4sram or 3sram)
python3 v02/physical/stage_tapeout.py --mode 4sram --out /tmp/tt_braavos_v02
```

For full version history see [`CHANGELOG.md`](CHANGELOG.md). For v0.1 architecture and build
notes see [`docs/architecture.md`](docs/architecture.md) and [`docs/info.md`](docs/info.md).
