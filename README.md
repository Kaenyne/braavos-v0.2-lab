# BRAAVOS v0.2 Architecture & Verification Lab

Public exploration, RTL prototyping, formal verification, and physical-readiness workspace for **BRAAVOS** (Tiny Tapeout `ttihp27a` · IHP SG13CMOS5L · 8×4 tiles · 60 MHz), built for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) and branched from [`lucasew0/ttihp-js-asic@v0.1-baseline`](https://github.com/lucasew0/ttihp-js-asic/tree/v0.1-baseline).

> **Quick Navigation for the Team:**
> - **Latest Release Candidate (`v0.2.0-rc.1`):** [`v0.2-integrated`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/v0.2-integrated) — unified checkout with RC1-fixed `v02/` RTL (`31` CMOS max depth, `4` CMOS SRAM `A_MEN`), **12 live-verified protocols + 2 autonomous demos**, **100.00% Mutation Score**, **12/12 Q.E.D. Formal SAT proofs**, 1-command Tiny Tapeout staging CLI (`stage_tapeout.py`), and 4 next-gen silicon extensions (`v02/extensions/`).
> - **Version History & Tags:** [`CHANGELOG.md`](CHANGELOG.md) (`v0.2.0-alpha.1` → `v0.2.0-alpha.2` → `v0.2.0-beta.1` → **`v0.2.0-rc.1`**).
> - **Executive Brief (6-Page PDF):** [`docs/BRAAVOS_v0.2_Exploration_Brief.pdf`](docs/BRAAVOS_v0.2_Exploration_Brief.pdf).

---

## Release Dashboard (Waves 1–4 Complete & Verified)

| Milestone / Branch | Scope | Headline Measured Results | Report |
|---|---|---|---|
| **[`v0.2-integrated`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/v0.2-integrated)** (`v0.2.0-rc.1`) | **Unified BRAAVOS v0.2 Release Candidate** | Combines **Wave 4A** (all 3 RTL timing/erratum fixes + `stage_tapeout.py`) + **Wave 4B** (`12` live RTL protocols + `2` autonomous demos) + **Wave 4C** (`4` next-gen extensions) + **Wave 3** (`100%` mutation score, `12/12` Q.E.D. SAT, `4/3`-SRAM floorplans & patched PDN). | [`CHANGELOG.md`](CHANGELOG.md) |
| **[`wave4/v02-rc1-fixes`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/wave4/v02-rc1-fixes)** | **Wave 4A: Pre-Tapeout RTL Fixes, Full Re-Verif & Staging CLI** | SRAM `A_MEN` depth **`28 → 4` CMOS (`-85.7%`)**, full-chip depth **`35 → 31` CMOS** (`-7` shallower than proven 60 MHz `v0.1`), Pin-CLC 7-bit wrap fixed; **`7/7` core + `9/9` protocols + `24/24` pytest + `12/12` Q.E.D. SAT + `120/120` fuzzer (`0` errata) + `100.00%` Mutation Score** + `stage_tapeout.py` (`4sram`/`3sram`). | [`v02/RC1_RESULTS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/v0.2-integrated/v02/RC1_RESULTS.md) |
| **[`wave4/novel-protocols-and-bridge`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/wave4/novel-protocols-and-bridge)** | **Wave 4B: 4 Unanticipated Protocols + 2 Autonomous Demos** | **6/6 live RTL PASS (ZERO RTL changes)** → **12 total protocols**: WS2812B (`0.0 ns` error), bidirectional PS/2 (`0` OD violations), 4-wire JTAG TAP (`0x1BA00477`), 38 kHz NEC IR + **Zero-Host `UART↔SPI` Bridge (`0.33 µs`)** + **Hardware Auto-Baud RE Engine** (measured unknown 115.2k/921.6k baud to `-0.03%`/`+0.16%`, `755.4×` RLE capture). | [`v02/NOVEL_PROTOCOLS_RESULTS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/v0.2-integrated/v02/NOVEL_PROTOCOLS_RESULTS.md) |
| **[`wave4/novel-silicon-extensions`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/wave4/novel-silicon-extensions)** | **Wave 4C: 4 Next-Gen Silicon Extensions Lab** | **4/4 cocotb PASS, `+0` timing depth, `62.79%` total 8×4 die combined**: **PROMOTE** Ext 2 (1-cyc Thread Xbar + `1.0 w/clk` Burst DMA, `+1.49%`), Ext 3 (TCAM Autonomous Fuzzer, `~+0.90%` net), Ext 1 (Maj-3 Glitch Filter, `+2.05%`); **OPTIONAL** Ext 4 (4B/5B + 16×6 LUT + PRBS, `+2.90%`). | [`v02/extensions/EXTENSIONS_RESULTS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/v0.2-integrated/v02/extensions/EXTENSIONS_RESULTS.md) |
| **[`wave3/v02-full-protocols`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/wave3/v02-full-protocols)** | **Wave 3A: 8 Core Protocols Live in RTL + RP2350 Loader** | **9/9 protocol RTL + 16/16 RP2350 loader PASS**: UART, SPI 0–3, Full I2C, CAN 2.0A @ 1 Mbps, USB 1.1 LS @ 1.5 Mbps, 10BASE-T FD @ 10 Mbps, ARM SWD, 1-Wire real 60 MHz, RP2350 MicroPython loader (`47.3×` RLE capture). | [`v02/PROTOCOLS_RESULTS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/v0.2-integrated/v02/PROTOCOLS_RESULTS.md) |
| **[`wave3/v02-verif-and-formal`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/wave3/v02-verif-and-formal)** | **Wave 3B: v0.2 Formal SAT, Fuzzing, VCD & Mutation Suite** | **100.00% Mutation Score (`40/40` killed)**, **11→12 Q.E.D. SAT proofs**, `120` multi-thread fuzzing programs, **5/5 independent VCD checks (`0` violations)** + sigrok CSVs. | [`v02/verif/RESULTS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/v0.2-integrated/v02/verif/RESULTS.md) |
| **[`wave3/v02-physical-sram`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/wave3/v02-physical-sram)** | **Wave 3C: Multi-SRAM Floorplans, PDN Audit & Timing Depth** | Fixed **5 multi-SRAM bugs** in upstream `odb_stripes.py` (`5/5` tests), `9/9` validated 4-SRAM & 3-SRAM floorplans (`0.000 µm` PDN error + SVGs), Yosys `ltp` audit, `≤25`-line LibreLane summary parser. | [`v02/physical/PHYSICAL_READINESS.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/v0.2-integrated/v02/physical/PHYSICAL_READINESS.md) |
| **[`track1/v0.1-bugfixes`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/track1/v0.1-bugfixes)** | **Wave 2: v0.1 Safety-Net RTL Bugfixes** | Fixed all **3 fatal v0.1 bugs** w/ 0 CSR/ISA breaks (`8/8` baseline + `6/6` fix tests PASS, `+3.33%` cells). | [`FIX_REPORT.md`](https://github.com/Kaenyne/braavos-v0.2-lab/blob/track1/v0.1-bugfixes/experiments/pain_test/FIX_REPORT.md) |
| **[`v0.1-baseline`](https://github.com/Kaenyne/braavos-v0.2-lab/tree/v0.1-baseline)** | **Upstream Snapshot** | Unmodified `lucasew0/ttihp-js-asic@v0.1-baseline` for clean diffs. | [`docs/architecture.md`](docs/architecture.md) |

---

## Quick Repro & Hardening Commands (`v0.2-integrated` / `v0.2.0-rc.1`)

```bash
git checkout v0.2-integrated

# 1. Full 12-Protocol + 2-Demo Live RTL Suite (22 cocotb tests + 16 RP2350 loader tests)
cd v02/test && make && make protocols && make novel
cd ../.. && pytest -v v02/sw/test_rp2350_loader.py

# 2. Formal SAT (12/12 Q.E.D.), Differential Fuzzer (0 errata), VCD Verifier & 100% Mutation Suite
python3 v02/verif/formal/run_formal_v02.py
python3 v02/verif/fuzz_v02_barrel.py
python3 v02/verif/vcd_verify_v02.py
python3 v02/verif/mutate_v02.py --workers 4

# 3. Next-Gen Silicon Extensions (4/4 cocotb + Yosys area/depth gate)
cd v02/extensions && make && yosys -s synth_extensions.ys && cd ../..

# 4. Stage a 1-Command Tiny Tapeout ttihp27a Hardening Directory (4-SRAM or 3-SRAM)
python3 v02/physical/stage_tapeout.py --mode 4sram --out /tmp/braavos_v02_ttihp27a
```
