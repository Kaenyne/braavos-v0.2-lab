# Changelog — BRAAVOS v0.2 Architecture & Verification Lab

All notable engineering milestones, empirical test results, and branches for the **BRAAVOS** Tiny Tapeout `ttihp27a` / Jane Street Protocol Emulator ASIC Competition project.

---

## [v0.2.0-beta.1] — In Progress (Wave 3: v0.2 Verification, Full 8-Protocol RTL & Physical Readiness)
- **Track 3A (`wave3/v02-full-protocols`):** Expanding `v02` live `iverilog`/`cocotb` RTL simulations to the full 8-protocol closed-loop suite (UART, SPI Modes 0–3, Full I2C, CAN 2.0A, USB 1.1 LS, 10BASE-T Ethernet FD, ARM SWD, 1-Wire) + RP2350 MicroPython host loader.
- **Track 3B (`wave3/v02-verif-and-formal`):** Pointing the Verification & Mutation-Testing Factory directly at `v02/rtl/` — formal Yosys MiniSAT proofs (turning v0.1 SAT counterexamples into Q.E.D. proofs), constrained-random multi-thread VLIW differential fuzzer, independent VCD wire verification, and >90% RTL Mutation Score target.
- **Track 3C (`wave3/v02-physical-sram`):** Multi-SRAM (4× & 3× IHP `512×16`) Tiny Tapeout 8×4 floorplans, PDN pitch alignment & `odb_stripes.py`/`irdrop_lef.py` multi-macro audit, Yosys combinational logic-depth comparison vs. v0.1 for 60 MHz closure, and LibreLane summary parser.

---

## [v0.2.0-alpha.2] — 2026-12-25 (Wave 2: v0.2 Hybrid RTL, v0.1 Safety-Net Fixes & Verification Factory)
### Added & Verified
- **`track2/v0.2-hybrid` (`9900261`):**
  - Single-source-of-truth ISA/CSR spec (`v02/spec/isa_spec.py` → auto-generated `braavos_v02_defs.vh` & `v02_defs.py`) + 32-bit VLIW Python assembler (`v02_asm.py`).
  - Synthesizable Verilog-2005 RTL (`v02/rtl/`): Barrel-Threaded 32-bit VLIW Core (`512×32` dual-SRAM), 60 MHz Pin Front-End (`4× Pin-CLC` + `6-rule Wildcard TCAM Reflex` + `24-bit Timestamps`), and Dedicated-SRAM 60 MHz RLE Logic Analyzer & Deterministic Glitch Fuzzer.
  - **Live RTL Simulation (`v02/test/`):** **6/6 PASS** (full-duplex 10BASE-T @ 10.00 Mbps w/ 192/192 valid diff-Manchester cycles + CRC-32; 60 Mbps NRZ turbo; dynamic-`OE` SWD turnaround w/ 0 contention; 1-cycle Pin-CLC & TCAM reactions; 31.92× lossless RLE capture + 1-cycle glitch injection).
  - **Yosys Area Gate (`v02/synth_check.ys`):** **`-23.8%` weighted gate equivalents (`-28.4%` cells, 0 latches)** vs. v0.1 → **~55.0% calibrated 8×4 die utilization** including 4× IHP SRAM macros.
- **`track1/v0.1-bugfixes` (`dcc7343`):**
  - Patched all 3 fatal v0.1 RTL bugs in `src/braavos_bit_engine.v` with zero CSR/ISA breaking changes: diff-Manchester Phase-0 inversion, half-period DPLL/`resync` reload, and automatic inter-bit stuff-replay duration.
  - Verified **8/8 baseline + 6/6 new bugfix tests PASS** (`+3.33%` Yosys cells, 0 warnings, 0 unintended latches).
- **`track3/verification-factory` (`744389a`):**
  - Integrated upstream SPI/I2C wire checkers + 4 new checkers (`vcd_verify.py`, 219/219 unit tests); caught a real SPI power-on glitch (`R2`/`R7`/`R10`) missed by `test/test.py`.
  - Parallel 36-mutant RTL mutation-testing runner (`mutate_rtl.py`): measured v0.1 baseline **Mutation Score = `55.56%`** (`20/36` killed, 16 blind spots documented).
  - Constrained-random differential fuzzer (`fuzz_bit_engine.py`): verified **21,954 cycles / 9,052 instructions** (`0` discrepancies) and killed `5/5` raw-core surviving mutants (`→ 69.44%`).
  - Yosys MiniSAT formal proofs (`formal/run_formal.py`): proved Open-Drain safety (unbounded), FIFO ordering (BMC-12), and 1-tick NRZI bijection **Q.E.D.**, and automatically discovered formal SAT counterexamples (`0x52`, `0xC1`) for v0.1's Manchester & stuffing bugs.

---

## [v0.2.0-alpha.1] — 2026-12-25 (Wave 1: Live v0.1 Pain-Test, 6-Architecture Bake-Off & Team Brief PDF)
### Added & Verified
- Created public lab repo `Kaenyne/braavos-v0.2-lab` preserving unmodified `v0.1-baseline`.
- **`experiments/pain_test/`:** Empirically reproduced 3 fatal v0.1 RTL bugs (half-width TX stuff bits + silent RX corruption, missing diff-Manchester Phase-0, DPLL tick starvation) + 10BASE-T EOF/duty wall + 4/5 realistic protocols overflowing the 32-word store.
- **`experiments/arch_lab/batch1/` & `batch2/`:** Built and benchmarked 6 cycle-accurate 60 MHz architecture simulators across 8 closed-loop protocols (`C1 VLIW+CLC`, `C2 SRAM-FSM`, `C3 XMOS Timestamp + RLE LA/Fuzzer`, `C4 Barrel-Threaded VLIW — Winner`, `C5 16-Tile Micro-CGRA`, `C6 Match-Action TCAM`).
- **`docs/BRAAVOS_v0.2_Exploration_Brief.pdf`:** Published 6-page formatted team brief with block diagrams, 3-slot TDM wheel diagram, and parallel roadmap.

---

## [v0.1-baseline] — 2026-12-24 (Upstream Snapshot)
- Upstream `lucasew0/ttihp-js-asic@v0.1-baseline` (`a477263`): BRAAVOS dual-plane v0.1 RTL, 8/8 passing baseline cocotb tests, hardened at 60 MHz (~53% die util., 1× IHP SRAM).
