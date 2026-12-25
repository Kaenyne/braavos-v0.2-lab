# BRAAVOS v0.2 Architecture & Verification Lab

Public exploration, RTL prototyping, and verification workspace for **BRAAVOS** (Tiny Tapeout `ttihp27a` · IHP SG13CMOS5L · 8×4 tiles · 60 MHz), built for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) and branched from [`lucasew0/ttihp-js-asic@v0.1-baseline`](https://github.com/lucasew0/ttihp-js-asic/tree/v0.1-baseline).

> **Start here (Team Brief PDF):** [`docs/BRAAVOS_v0.2_Exploration_Brief.pdf`](docs/BRAAVOS_v0.2_Exploration_Brief.pdf) — 6-page plain-English & technical summary of the v0.1 pain-test findings, 6-architecture bake-off, recommended **BRAAVOS v0.2 Hybrid** architecture, verification plan, and 24-day parallel roadmap.

---

## Wave 2 Parallel Engineering Branches (LIVE & VERIFIED)

| Branch | Scope | Headline Measured Results | Report |
|---|---|---|---|
| **[`track2/v0.2-hybrid`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/track2/v0.2-hybrid)** | **BRAAVOS v0.2 Hybrid RTL + Single-Source Spec + Yosys Gate** (`v02/`) | **6/6 live `iverilog`/`cocotb` PASS** (simultaneous full-duplex 10BASE-T TX+RX @ 10 Mbps on 3-slot wheel `[0,1,2]`, 60 Mbps NRZ turbo, dynamic `OE` SWD turnaround, 1-cycle Pin-CLC & TCAM reflex, 31.9× lossless 60 MHz RLE Logic Analyzer + 1-cycle Glitch Fuzzer). **Yosys:** **`-23.8%` std-cell gate equivalents (`-28.4%` cells, 0 latches)** vs. v0.1 → **~55% total 8×4 die util. incl. 4× IHP SRAMs!** | [`v02/RESULTS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/track2/v0.2-hybrid/v02/RESULTS.md) |
| **[`track1/v0.1-bugfixes`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/track1/v0.1-bugfixes)** | **v0.1 Safety-Net RTL Bugfixes** (`src/braavos_bit_engine.v`) | All **3 fatal v0.1 bugs fixed** with **0 CSR/ISA breaking changes**: **8/8 baseline + 6/6 new fix tests PASS** (exact 100%-width CAN/USB stuff bits, 16/16 diff-Manchester on both phases, ±6.25% drifted DPLL/Manchester RX). **Yosys:** only `+3.33%` cells, 0 warnings, 0 unintended latches. | [`experiments/pain_test/FIX_REPORT.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/track1/v0.1-bugfixes/experiments/pain_test/FIX_REPORT.md) |
| **[`track3/verification-factory`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/track3/verification-factory)** | **Independent Verification, Mutation Testing, Differential Fuzzing & SAT Formal Proofs** (`experiments/verif_factory/`) | **Mutation Score on v0.1 `test/test.py`: `55.56%` (`20/36` killed, 16 blind spots exposed)**; **Differential Fuzzer** verified **21,954 cycles / 9,052 instructions** & killed `5/5` raw-core survivors (`→ 69.44%`); **VCD Verifier** (`219/219` unit tests) caught a real SPI power-on glitch missed by `test.py`; **Yosys MiniSAT** proved Open-Drain safety (unbounded), FIFO ordering (BMC-12), NRZI bijection Q.E.D., and auto-found SAT counterexamples (`0x52`, `0xC1`) for v0.1's Manchester & stuffing bugs! | [`experiments/verif_factory/RESULTS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/track3/verification-factory/experiments/verif_factory/RESULTS.md) |

---

## Wave 1 Exploration Artifacts (On `main` / `explore/v0.2-lab`)

| Area | Location | Highlights |
|---|---|---|
| **Executive Brief (PDF)** | [`docs/BRAAVOS_v0.2_Exploration_Brief.pdf`](docs/BRAAVOS_v0.2_Exploration_Brief.pdf) | Downloadable 6-page team brief with block diagrams, TDM wheel diagram, and parallel Gantt plan. |
| **Live v0.1 Pain-Test** | [`experiments/pain_test/RESULTS.md`](experiments/pain_test/RESULTS.md) | Standalone `iverilog` + `cocotb` tests ([`test_pain.py`](experiments/pain_test/test_pain.py), [`audit_isa.py`](experiments/pain_test/audit_isa.py)) proving the 3 fatal v0.1 bugs + 4/5 protocol 32-word store overflows. |
| **Novel Arch Lab (Batch 1)** | [`experiments/arch_lab/batch1/RESULTS.md`](experiments/arch_lab/batch1/RESULTS.md) | 60 MHz simulators for **C1 (VLIW-DSP + Pin-CLC)**, **C2 (SRAM Non-CPU FSM)**, and **C3 (XMOS Timestamp + 2nd-SRAM RLE LA/Fuzzer)** across 8 protocols. |
| **Novel Arch Lab (Batch 2)** | [`experiments/arch_lab/batch2/RESULTS.md`](experiments/arch_lab/batch2/RESULTS.md) | 60 MHz simulators for **C4 (Barrel-Threaded 32-bit VLIW + TDM Wheel)**, **C5 (16-Tile Micro-CGRA)**, and **C6 (Unified Match-Action TCAM)** across 8 protocols. |
| **Unmodified v0.1 Baseline** | Branch [`v0.1-baseline`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/v0.1-baseline) | Clean snapshot of upstream `lucasew0/ttihp-js-asic@v0.1-baseline`. |

---

## Quick Repro Commands

```bash
# On main: run baseline tests, v0.1 pain tests, and 6-architecture Python benchmarks
cd test && make
cd ../experiments/pain_test && make && python3 audit_isa.py
cd ../.. && python3 experiments/arch_lab/batch1/run_batch1.py && python3 experiments/arch_lab/batch2/run_batch2.py

# On track2/v0.2-hybrid: run BRAAVOS v0.2 Hybrid RTL cocotb tests & Yosys synthesis gate
git checkout track2/v0.2-hybrid
cd v02/test && make
cd .. && yosys -s synth_check.ys

# On track3/verification-factory: run mutation testing, differential fuzzer & formal SAT proofs
git checkout track3/verification-factory
cd experiments/verif_factory
python3 mutate_rtl.py && python3 fuzz_bit_engine.py && python3 formal/run_formal.py
```
