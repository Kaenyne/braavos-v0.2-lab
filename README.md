# BRAAVOS

Reprogrammable protocol emulator ASIC for Tiny Tapeout `ttihp27a` (IHP `sg13cmos5l`, 8x4 tiles,
60 MHz), targeting the
[Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/).
Branched from `lucasew0/ttihp-js-asic@v0.1-baseline`.

## Repository layout

| Path | Contents | Status |
|---|---|---|
| `src/`, `sw/`, `test/`, `docs/` | BRAAVOS v0.1 baseline (`tt_um_lucasew0_braavos`, `G_ID = 0xC401`, 1x SRAM) | Unmodified upstream baseline; hardened at 60 MHz (~53% die utilization) |
| `v02/` | BRAAVOS v0.2 candidate (`tt_um_lucasew0_braavos_v02`, `G_ID = 0xC402`, 4x SRAM, 3-SRAM fallback) | RTL, lint, simulation, formal SAT, fuzzing, VCD, and mutation complete; LibreLane P&R pending |
| `v02/docs/` | Datasheet-style v0.2 specs: `architecture.md`, `verification.md`, `physical.md`, `info.md` | Current reference documentation |
| `v02/extensions/` | 4 standalone experimental peripheral modules (`ext1`–`ext4`, not wired into top) | Unit-tested and Yosys-benchmarked; isolated until baseline v0.2 closes P&R |
| `experiments/` | Stage 0 architecture bake-off (`arch_lab/`), v0.1 pain-test suite (`pain_test/`), and wire checkers (`verif_factory/`) | Archived exploration and shared VCD protocol checkers |
| `docs/BRAAVOS_v0.2_Brief.pdf` | 6-page team technical brief summarizing v0.1 audit, v0.2 architecture, verification, and remaining P&R sign-off | Updated for current release candidate |

## Git branches

| Branch | Purpose |
|---|---|
| `main` | Integrated workspace containing unmodified v0.1 (`src/`), candidate v0.2 (`v02/`), and archived exploration (`experiments/`) |
| `v0.1-baseline` | Unmodified snapshot of `lucasew0/ttihp-js-asic@v0.1-baseline` for clean diffs |
| `v0.1-bugfixes` | Fallback safety-net branch fixing three v0.1 RTL bugs in `src/braavos_bit_engine.v` with no CSR or ISA changes |

## BRAAVOS v0.2 status summary

- **RTL and lint:** Zero warnings under `verilator --lint-only -Wall -Wno-DECLFILENAME` and
  `iverilog -g2005 -Wall` (checked in `.github/workflows/v02_verify.yaml`). Latch-free
  synchronous RTL (`30` CMOS / `63` NAND max combinational depth vs. `38` / `77` in v0.1;
  code-SRAM `A_MEN` at `4` CMOS).
- **Simulation:** 23/23 cocotb RTL tests passing against the behavioral IHP `512x16` SRAM
  model (7 core + 10 core protocols/USB RX/RP2350 loader + 6 additional protocols/autonomous
  demos, covering 12 protocols total) plus 64/64 Python unit tests for the plain-text VLIW
  assembler, RP2350 loader, PDN scripts, and LibreLane log parser.
- **Verification:** 12/12 Yosys MiniSAT formal proofs Q.E.D., 120/120 multi-thread
  differential fuzzer programs (322,080 signal checks, 0 mismatches, 0 errata), 5/5 independent
  VCD wire checks (0 violations), and 40/40 (100.0%) parallel RTL mutation score.
- **Open before tapeout:** Local LibreLane `ttihp27a` place-and-route has not been run yet on
  v0.2. 3-corner 60 MHz static timing, routing congestion around 4 SRAMs, LVS/DRC/IR drop, and
  post-P&R gate-level simulation (`GATES=yes`) remain to be closed. See
  [`v02/docs/physical.md`](v02/docs/physical.md) and
  [`v02/docs/verification.md`](v02/docs/verification.md).

## Common commands

```bash
# 1. Run v0.2 RTL cocotb suites (core, 8 protocols + USB RX + loader, 4 novel protocols + 2 demos)
make -C v02/test
make -C v02/test protocols
make -C v02/test novel

# 2. Run Python unit tests and floorplan geometry checks
pytest -v v02/sw/ v02/physical/test_pdn_v02.py v02/physical/test_parse_librelane_summary.py
python3 v02/physical/validate_floorplan.py v02/physical/config_4sram.json
python3 v02/physical/validate_floorplan.py v02/physical/config_3sram.json --allow-subset

# 3. Run formal SAT, differential fuzzer, VCD wire verifier, and 40-mutant suite
python3 v02/verif/formal/run_formal_v02.py
python3 v02/verif/fuzz_v02_barrel.py
python3 v02/verif/vcd_verify_v02.py
python3 v02/verif/mutate_v02.py --workers 4

# 4. Stage a self-contained Tiny Tapeout ttihp27a hardening directory (4sram or 3sram)
python3 v02/physical/stage_tapeout.py --mode 4sram --out /tmp/tt_braavos_v02
```

For full version history see [`CHANGELOG.md`](CHANGELOG.md). For v0.1 architecture and build
notes see [`docs/architecture.md`](docs/architecture.md) and [`docs/info.md`](docs/info.md).
