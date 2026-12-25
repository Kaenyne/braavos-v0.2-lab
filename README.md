# BRAAVOS v0.2 Architecture & Verification Lab

Public exploration, RTL prototyping, formal verification, and physical-readiness workspace for **BRAAVOS** (Tiny Tapeout `ttihp27a` · IHP SG13CMOS5L · 8×4 tiles · 60 MHz), built for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) and branched from [`lucasew0/ttihp-js-asic@v0.1-baseline`](https://github.com/lucasew0/ttihp-js-asic/tree/v0.1-baseline).

> **Quick Navigation for the Team:**
> - **Latest Unified Release Branch (`v0.2.0-beta.1`):** [`v0.2-integrated`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/v0.2-integrated) — everything from Waves 1–3 combined cleanly in one checkout (`v02/` RTL, all 8 live RTL protocols, RP2350 loader, 100% mutation-score verification + 11 Q.E.D. SAT proofs, and validated 4-SRAM/3-SRAM physical floorplans & patched PDN plugins).
> - **Version History & Milestones:** [`CHANGELOG.md`](CHANGELOG.md) (tagged `v0.2.0-alpha.1` → `v0.2.0-alpha.2` → `v0.2.0-beta.1`).
> - **Executive Brief (6-Page PDF):** [`docs/BRAAVOS_v0.2_Exploration_Brief.pdf`](docs/BRAAVOS_v0.2_Exploration_Brief.pdf).

---

## Release Dashboard (All Waves Verified)

| Milestone / Branch | Scope | Headline Measured Results | Report |
|---|---|---|---|
| **[`v0.2-integrated`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/v0.2-integrated)** (`v0.2.0-beta.1`) | **Unified BRAAVOS v0.2 Hybrid Package** | Combines Wave 2 RTL + Wave 3A (`8/8` protocols + RP2350 loader) + Wave 3B (`100%` mutation score + `11/11` Q.E.D. SAT proofs) + Wave 3C (4-SRAM/3-SRAM floorplans + patched PDN plugins). | [`CHANGELOG.md`](CHANGELOG.md) |
| **[`wave3/v02-full-protocols`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/wave3/v02-full-protocols)** | **Wave 3A: All 8 Protocols Live in RTL + RP2350 Loader** | **9/9 protocol RTL + 6/6 core + 16/16 loader PASS** on real `v02/rtl/*.v` + behavioral IHP SRAM models (UART, SPI 0–3 w/ 0 power-on glitches, Full I2C + 1-cyc TCAM ACK & CLC STOP, CAN 2.0A @ 1 Mbps + HW CRC-15 + TCAM arb kill, USB 1.1 LS @ 1.5 Mbps + NRZI + 6-ones + SE0 + dyn-OE turnaround, 10BASE-T FD @ 10 Mbps w/ 384/384 valid diff-Manchester + dual CRC-32, ARM SWD `0x2BA01477`, 1-Wire real 60 MHz on 24-bit timer, RP2350 MicroPython loader w/ `47.3×` RLE capture). | [`v02/PROTOCOLS_RESULTS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/wave3/v02-full-protocols/v02/PROTOCOLS_RESULTS.md) |
| **[`wave3/v02-verif-and-formal`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/wave3/v02-verif-and-formal)** | **Wave 3B: v0.2 Formal SAT, Fuzzing, VCD & Mutation Testing** | **100.00% RTL Mutation Score (`40/40` killed, `0` survived, `+70 pp` lift)**; **11/11 Yosys MiniSAT proofs Q.E.D.** (`5.80M` vars / `15.60M` clauses — unbounded OD safety, 65,536-payload diff-Manchester, 1-cyc TCAM/CLC latency, RLE LA bounds, 3-slot zero-hazard); **Differential Fuzzer** (`120` progs / `322,080` checks) caught real 7-bit Pin-CLC sustain-counter wrap erratum (`pin_fe.v:305`); **5/5 independent VCD checks PASS (`0` violations)** + 4 sigrok CSVs. | [`v02/verif/RESULTS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/wave3/v02-verif-and-formal/v02/verif/RESULTS.md) |
| **[`wave3/v02-physical-sram`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/wave3/v02-physical-sram)** | **Wave 3C: Multi-SRAM Floorplans, PDN Audit & Timing Depth** | Found **5 critical/high multi-SRAM bugs** in upstream `odb_stripes.py` & delivered verified multi-SRAM drop-ins (`5/5` tests); **9/9 validated 4-SRAM & 3-SRAM 8×4 floorplans** (`0.000 µm` PDN error + SVGs); **Yosys `ltp` proves flattened v0.2 top is shallower than 60 MHz v0.1 (`35` vs `38` CMOS gates)** + caught 1-line P0 SRAM `A_MEN` setup fix (`28 → ~4` CMOS gates) + `≤25`-line LibreLane summary parser. | [`v02/physical/PHYSICAL_READINESS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/wave3/v02-physical-sram/v02/physical/PHYSICAL_READINESS.md) |
| **[`track2/v0.2-hybrid`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/track2/v02-hybrid)** | **Wave 2: BRAAVOS v0.2 Hybrid RTL & Yosys Area Gate** | Single-source spec (`isa_spec.py`) + Barrel-Threaded 32-bit VLIW + Pin-CLC/TCAM + RLE LA/Fuzzer across 4 SRAMs. **Yosys:** **`-23.8%` std-cell GE (`-28.4%` cells, 0 latches)** vs. v0.1 → **~55% calibrated 8×4 die util.** | [`v02/RESULTS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/track2/v0.2-hybrid/v02/RESULTS.md) |
| **[`track1/v0.1-bugfixes`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/track1/v0.1-bugfixes)** | **Wave 2: v0.1 Safety-Net RTL Bugfixes** | Fixed all **3 fatal v0.1 bugs** with 0 CSR/ISA breaks: **8/8 baseline + 6/6 fix tests PASS**, `+3.33%` Yosys cells, 0 warnings. | [`FIX_REPORT.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/track1/v0.1-bugfixes/experiments/pain_test/FIX_REPORT.md) |
| **[`track3/verification-factory`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/track3/verification-factory)** | **Wave 2: v0.1 Verification & Mutation Baseline** | Measured v0.1 baseline **Mutation Score = `55.56%`** (`→ 69.44%` w/ fuzzer), caught SPI power-on glitch, and generated SAT counterexamples (`0x52`, `0xC1`) for v0.1's Manchester & stuffing bugs. | [`RESULTS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/track3/verification-factory/experiments/verif_factory/RESULTS.md) |
| **[`v0.1-baseline`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/v0.1-baseline)** | **Upstream Snapshot** | Unmodified `lucasew0/ttihp-js-asic@v0.1-baseline` for clean diffs. | [`docs/architecture.md`](docs/architecture.md) |

---

## Quick Repro Commands (Single Checkout via `v0.2-integrated`)

```bash
git checkout v0.2-integrated

# 1. Core + Full 8-Protocol Live RTL Simulations (15 cocotb tests + 16 RP2350 loader unit tests)
cd v02/test && make && make protocols
cd ../.. && pytest -v v02/sw/test_rp2350_loader.py

# 2. Formal SAT Proofs (11/11 Q.E.D.), Differential Fuzzer, VCD Verifier & 100% Mutation Suite
python3 v02/verif/formal/run_formal_v02.py
python3 v02/verif/fuzz_v02_barrel.py
python3 v02/verif/vcd_verify_v02.py
python3 v02/verif/mutate_v02.py

# 3. Physical Floorplan Validator, Multi-SRAM PDN Unit Tests & Yosys Area/Timing Gate
python3 v02/physical/validate_floorplan.py
pytest -v v02/physical/test_pdn_v02.py v02/physical/test_parse_librelane_summary.py
yosys -s v02/synth_check.ys
```
