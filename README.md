# BRAAVOS v0.2 Architecture & Verification Lab

Public exploration & verification workspace for **BRAAVOS** (Tiny Tapeout `ttihp27a` · IHP SG13CMOS5L · 8×4 tiles · 60 MHz), built for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) and branched from [`lucasew0/ttihp-js-asic@v0.1-baseline`](https://github.com/lucasew0/ttihp-js-asic/tree/v0.1-baseline).

> **Start here (Team Brief PDF):** [`docs/BRAAVOS_v0.2_Exploration_Brief.pdf`](docs/BRAAVOS_v0.2_Exploration_Brief.pdf) — 6-page plain-English & technical summary of the live v0.1 pain-test findings, the 6-architecture bake-off, the recommended **BRAAVOS v0.2 Hybrid** architecture, verification plan, and 24-day parallel roadmap.

---

## What's Inside

| Area | Location | Highlights |
|---|---|---|
| **Executive Brief (PDF)** | [`docs/BRAAVOS_v0.2_Exploration_Brief.pdf`](docs/BRAAVOS_v0.2_Exploration_Brief.pdf) | Downloadable team brief with block diagrams, TDM wheel diagram, and parallel Gantt plan. |
| **Track 1: Live v0.1 Pain-Test** | [`experiments/pain_test/RESULTS.md`](experiments/pain_test/RESULTS.md) | Standalone `iverilog` + `cocotb` tests ([`test_pain.py`](experiments/pain_test/test_pain.py), [`audit_isa.py`](experiments/pain_test/audit_isa.py)) reproducing **3 fatal hidden RTL bugs** (half-width bit-stuffing / silent RX corruption, missing diff-Manchester phase-0 inversion, DPLL tick starvation) + 32-word store overflows. |
| **Track 2A: Novel Arch Lab (Batch 1)** | [`experiments/arch_lab/batch1/RESULTS.md`](experiments/arch_lab/batch1/RESULTS.md) | Runnable 60 MHz simulators for **C1 (VLIW-DSP + Pin-CLC)**, **C2 (SRAM-Backed Non-CPU FSM)**, and **C3 (XMOS Timestamp + 2nd-SRAM RLE Logic Analyzer & Glitch Fuzzer)** across 8 protocols with independent decoders. |
| **Track 2B: Novel Arch Lab (Batch 2)** | [`experiments/arch_lab/batch2/RESULTS.md`](experiments/arch_lab/batch2/RESULTS.md) | Runnable 60 MHz simulators for **C4 (Barrel-Threaded 32-bit VLIW + TDM Wheel — Breakthrough Winner)**, **C5 (16-Tile Micro-CGRA Spatial Fabric)**, and **C6 (Unified Match-Action TCAM Reflex)** across 8 protocols. |
| **Unmodified v0.1 Baseline** | `src/`, `sw/`, `test/` (and branch `v0.1-baseline`) | Original BRAAVOS v0.1 RTL, assemblers, and 8/8 passing baseline cocotb suite kept intact for clean diffs. |

---

## Quick Repro Commands

```bash
# 1. Run unmodified v0.1 baseline tests (8/8 PASS)
cd test && make

# 2. Run live v0.1 pain-test reproducers (proves 3 RTL bugs + ISA walls)
cd experiments/pain_test && make && python3 audit_isa.py

# 3. Run all 6 novel v0.2 architecture benchmarks (8 protocols @ 60 MHz)
python3 experiments/arch_lab/batch1/run_batch1.py
python3 experiments/arch_lab/batch2/run_batch2.py
```

---

## Active Parallel Branches (Next Wave)

- `main` / `explore/v0.2-lab` — Exploration lab, PDF brief, and comparative benchmark results.
- `v0.1-baseline` — Clean snapshot of upstream `lucasew0/ttihp-js-asic@v0.1-baseline`.
- *(In progress)* `track1/v0.1-bugfixes` — Safety-net fixes for the 3 fatal v0.1 RTL bugs.
- *(In progress)* `track2/v0.2-hybrid` — Unified **BRAAVOS v0.2 Hybrid** spec, RTL prototype, and `yosys` synthesis gate.
- *(In progress)* `track3/verification-factory` — Independent protocol verification & RTL mutation-testing runner.
