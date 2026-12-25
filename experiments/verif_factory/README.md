# BRAAVOS Independent Verification & RTL Mutation-Testing Factory

Architecture-independent verification suite built on Track 3 (`track3/verification-factory`). Runs directly against BRAAVOS v0.1 (`src/*.v`) and drops onto v0.2 via `--src-dir` / `--test-dir` flags with zero testbench coupling.

## Components

| Pillar | Entry Point | Purpose |
|---|---|---|
| **1. Wire-Level Waveform Verifier** | `vcd_verify.py` + `checkers/` | Passive cycle-level VCD/FST waveform decoder & protocol rule checker for **SPI**, **I2C** (imported from Pair 3 `upstream/codex/bus-protocol-checker`), **UART**, **CAN 2.0A**, **USB 1.1 LS**, and **10BASE-T Manchester**, plus CSV/sigrok export. |
| **2. Parallel RTL Mutation Runner** | `mutate_rtl.py` | Generates 36 targeted Verilog mutants across `braavos_bit_engine.v`, `braavos_crc.v`, `braavos_fifo.v`, and `braavos_byte_engine.v`, runs `iverilog` + `cocotb` in parallel isolated temp dirs, outputs `mutation_results.json` + `MUTATION_REPORT.md`. |
| **3. Constrained-Random Differential Fuzzer** | `fuzz_bit_engine.py` | Independent cycle-accurate Python Golden Model of `braavos_bit_engine` compared cycle-by-cycle against `iverilog` + `cocotb` RTL across seeded constrained-random programs (`fuzz_results.json`). |
| **4. Formal Verification Property Packs** | `formal/` (`*.v`, `*.sby`, `run_formal.py`) | SymbiYosys (`.sby`) configs + black-box formal Verilog harnesses + Yosys MiniSAT proof runner (`formal_results.json`) for open-drain electrical safety, FIFO integrity/ordering, and TX→RX line-coder bijection. |

## Quick Commands (v0.1 & v0.2)

```bash
# 1. Run all 219 unit tests for the 6 independent wire-level checkers
PYTHONPATH=experiments/verif_factory pytest experiments/verif_factory/checkers/tests/ -q

# 2. Verify a real VCD waveform (example: UART + sigrok CSV export)
python3 experiments/verif_factory/vcd_verify.py path/to/dump.vcd \
  --protocol uart --clock tb.clk --reset-signal tb.rst_n \
  --pin tx=tb.uo_out[0] --param bit_cycles=16 --export-csv uart.csv --sigrok

# 3. Run parallel RTL mutation testing (drop onto v0.2 with --src-dir / --test-dir)
python3 experiments/verif_factory/mutate_rtl.py --workers 4 --timeout 35

# 4. Run constrained-random differential fuzzing (100 programs x 200 cycles)
python3 experiments/verif_factory/fuzz_bit_engine.py --programs 100 --cycles 200 --seed 2026

# 5. Run Yosys formal syntax checks & MiniSAT mathematical proofs
python3 experiments/verif_factory/formal/run_formal.py
# Or with SymbiYosys installed:
# sby -f experiments/verif_factory/formal/formal_od_safety.sby
# sby -f experiments/verif_factory/formal/formal_fifo.sby
# sby -f experiments/verif_factory/formal/formal_coder_bijection.sby
```

See [RESULTS.md](RESULTS.md) for the complete empirical verification report on BRAAVOS v0.1 and [MUTATION_REPORT.md](MUTATION_REPORT.md) for the full 36-mutant matrix.
