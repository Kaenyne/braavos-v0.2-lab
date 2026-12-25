# BRAAVOS Verification & RTL Mutation-Testing Factory — Executive Results (Track 3)

**Target Evaluated:** BRAAVOS v0.1 (`src/*.v`, `test/test.py` — 8/8 baseline tests passing)
**Toolchain:** Icarus Verilog 12.0 + cocotb 2.1.0 + Yosys 0.33 (MiniSAT) + pytest 9.2.0
**Location:** `experiments/verif_factory/` (architecture-independent; drops onto v0.2 via `--src-dir` / `--test-dir`)

---

## Executive Scorecard

| Verification Pillar | Empirical Result on BRAAVOS v0.1 | Key Finding / Artifact |
|---|---|---|
| **1. Independent Wire-Level VCD Verifier** (`vcd_verify.py` + 6 protocol checkers) | **219 / 219** checker unit tests PASS (`2.01s`). Verified real `iverilog` VCDs for **UART** (`ok=True`, 4 frames), **I2C + pad OD rule `I6`** (`ok=True`, 2 txns), and **SPI Mode 0** (`ok=True` post-init, 3 txns; **caught 3 real startup glitch violations** `R2`/`R7`/`R10` on full power-on VCD). | Exposed real power-on pin-mux glitch in `test_spi_controller_mode0` (`lane_val <= 4'hF` + `G_PINSEL` before `set l0=0 l3=1` produces a spurious CS/SCLK edge at cycle 5753 & 6253). (`vcd_verify_results.json`) |
| **2. Parallel RTL Mutation Testing** (`mutate_rtl.py`, 36 targeted mutants) | **Overall Mutation Score: `55.56%`** (**20 / 36 KILLED**, **16 / 36 SURVIVED**, **0 ERRORS**) in `120.41s` across 4 parallel workers (`18` assertion kills, `2` timeout kills). | Pinpointed **16 concrete verification blind spots**: `bit_stuffing_coder` (**0.0%**, 0/4), `braavos_byte_engine.v` (**25.0%**, 2/8), `braavos_fifo.v` overflow/underflow guards (**66.7%**, 4/6), `BE_COLL_DISABLE`, `BE_REFLEX_IGN_CNT`, `BE_SS_TOGGLE_NOP`, `CRC_TAP_INIT_OFF`. (`MUTATION_REPORT.md`, `mutation_results.json`) |
| **3. Constrained-Random Differential Fuzzer** (`fuzz_bit_engine.py`, independent Python Golden Model) | **100 programs × 200 cycles** (`seed=2026`): **`21,954` clock cycles**, **`9,052` issued instructions**, **`40,369` open-drain lane-cycle checks**, **`500` CSR audits**, **`70` RX FIFO words** — **`0` mismatches** in `4.54s`. | **Killed 5/5 (`100%`)** raw-core mutants that **SURVIVED** `test/test.py` (`BE_COLL_DISABLE`, `BE_REFLEX_IGN_CNT`, `BE_SS_TOGGLE_NOP`, `FIFO_NO_OVF_GUARD`, `FIFO_NO_UDF_GUARD`), lifting effective score from **55.56% → 69.44%** in <5s! (`fuzz_results.json`) |
| **4. Formal Verification Property Packs** (`formal/`, `.sby` + Yosys MiniSAT) | **4/4** `read_verilog -formal` syntax checks **PASS**. **4 REAL SAT PROOFS (Q.E.D.)** + **2 REAL SAT COUNTEREXAMPLES** proving exact v0.1 bugs vs v0.2 acceptance gates. | **Proven (Q.E.D.):** Unconditional all-$2^N$-states open-drain safety (`0.92s`), black-box OD BMC-10 (`2.60s`), FIFO integrity/ordering BMC-12 (`18.00s`), 1-tick NRZI bijection across all 256 bytes (`9.41s`). **Disproven (CEX):** Diff-Manchester Phase-0 common-mode (`0x52`, `a_out=4'b0011`) and 2-tick 5-bit stuffing half-width replay (`0xC1`). (`formal_results.json`) |

---

## 1. Independent Wire-Level Waveform Verifier (`vcd_verify.py` + `checkers/`)

- **Imported (attribution preserved):** Standalone Pair 3 **SPI** and **I2C** checkers from `upstream/codex/bus-protocol-checker` (`213` unit tests PASS).
- **Added 4 new independent passive checkers:**
  - `checkers/uart.py` (framing `U2`, parity `U3`, start glitch `U1`, edge jitter `U5`)
  - `checkers/can20a.py` (5-bit stuffing `C1`, pulse-width timing `C2` catching half-width stuff bits, CRC-15 `C3`, delimiters/EOF `C4`)
  - `checkers/usb_ls.py` (differential J/K/SE0/SE1 `B1`, 6-ones stuffing `B2`, NRZI pulse width `B3`, PID nibble `B4`, CRC-5/CRC-16 `B5`, EOP `B6`)
  - `checkers/eth10baset.py` (differential common-mode `E1`, Manchester transition `E2`, half-bit duty-cycle skew `E3`, SFD `E4`, CRC-32 FCS `E5`, TP_IDL `E6`)
- **All 6 checkers unit-tested:** `219 / 219` PASS (`2.01s`).
- **Real BRAAVOS v0.1 VCD verification (`vcd_verify_results.json`):**

| BRAAVOS Baseline Test VCD | Protocol | Post-Reset Cycles | Transactions Decoded | Violations | Notes |
|---|---|---:|---:|---:|---|
| `test_uart_loopback` (`1.15 MB` VCD) | UART (`16` clks/bit, jitter≤1) | 13,289 | **4** (`0x55, 0xA3, 0x00, 0xFF`) | **0** | Also exported sigrok-ready CSV (`13,291` rows) |
| `test_i2c_target_reflex_ack` (`984 KB` VCD) | I2C + pad `I6` OD check | 13,102 | **2** (`0x50` W ACK + `0x3C` ACK; `0x51` W NACK) | **0** | Pad open-drain rule `I6` (`!(oe & out)`) clean across all 13,102 cycles |
| `test_spi_controller_mode0` (full power-on, `818 KB` VCD) | SPI Mode 0 | 9,673 | 4 (1 glitch + 3 real) | **3** (`R2`, `R7`, `R10`) | **Real hardware bring-up glitch:** `lane_val <= 4'hF` + `G_PINSEL` emits spurious CS/SCLK edges at cycles 5753 & 6253 before `set l0=0 l3=1` |
| `test_spi_controller_mode0` (post-init `start_cycle=6300`) | SPI Mode 0 | 3,381 | **3** (`MOSI=[0x9F, 0x00, 0xA5]`, `MISO=[0x11, 0xC2, 0x7E]`) | **0** | All 3 full-duplex 8-bit transfers 100% spec-compliant |

---

## 2. Parallel RTL Mutation Testing (`mutate_rtl.py`)

Evaluated **36 realistic, non-equivalent Verilog mutants** across 4 RTL modules against the full `test/test.py` baseline suite (`8/8` tests) in isolated temp dirs (`4` workers, `120.41s` wall-clock, **0 errors**):

| RTL Module | Total | Killed | Survived | Mutation Score |
|---|---:|---:|---:|---:|
| `src/braavos_crc.v` | 6 | 5 | 1 | **83.3%** |
| `src/braavos_fifo.v` | 6 | 4 | 2 | **66.7%** |
| `src/braavos_bit_engine.v` | 16 | 9 | 7 | **56.2%** |
| `src/braavos_byte_engine.v` | 8 | 2 | 6 | **25.0%** |
| **OVERALL** | **36** | **20** | **16** | **55.56%** |

### All 16 Verification Blind Spots (SURVIVED Mutants)
1. **Line Coding / Bit-Stuffing / DPLL (0/4 killed = 0.0%):** `BE_TX_STUFF_OFF`, `BE_NRZI_TX_POL`, `BE_MAN_RX_ERR`, `BE_DPLL_DISABLE` — zero coverage in `test/test.py`.
2. **Bit-Engine Corner Features (3 survived):** `BE_REFLEX_IGN_CNT` (reflex bit-count qualifier untested for early false matches), `BE_COLL_DISABLE` (arbitration collision detection completely untested), `BE_SS_TOGGLE_NOP` (`side ~` toggle completely untested).
3. **CRC Hardware Init Strobe (1 survived):** `CRC_TAP_INIT_OFF` (`crcinit` bit-engine instruction never exercised in `test/test.py`).
4. **FIFO Protection Guards (2 survived):** `FIFO_NO_OVF_GUARD` and `FIFO_NO_UDF_GUARD` — baseline tests never attempt push-when-full or pop-when-empty.
5. **Byte-Engine ISA (6/8 survived = 25.0%):** `BYTE_SUB_TO_ADD`, `BYTE_BR_EQ_INV`, `BYTE_BR_CARRY_INV`, `BYTE_FLAG_Z_INV`, `BYTE_R0_NOT_ZERO`, `BYTE_HALT_DISABLE` — `test/test.py` only exercises `waitev`, `in`, `addi`, `out`, and unconditional `b`.

Full per-mutant kill details are in [MUTATION_REPORT.md](MUTATION_REPORT.md) and `mutation_results.json`.

---

## 3. Constrained-Random Differential Fuzzer (`fuzz_bit_engine.py`)

- **Run:** `100` seeded constrained-random programs (`seed=2026`, `200` cycles each) comparing independent cycle-accurate `BitEngineGoldenModel` vs `iverilog` + `cocotb` simulation of `src/braavos_bit_engine.v` + `src/braavos_fifo.v`:
  - **Total Cycles Verified Cycle-by-Cycle:** **`21,954`** (in `4.54s`)
  - **Total Instructions Issued:** **`9,052`** (`JMP`: 1,529; `WAIT`: 2,064; `OUT`: 1,089; `IN`: 1,058; `SET`: 799; `LD`: 713; `CTL`: 1,800)
  - **Open-Drain Lane-Cycle Safety Checks:** **`40,369`** (`0` violations)
  - **End-of-Program CSR Audits / RX FIFO Words Verified:** **`500`** CSR reads / **`70`** RX FIFO words
  - **Discrepancies Found:** **`0`** (exact cycle-for-cycle equivalence for all core ops!)
- **Empirical Blind-Spot Closure Validation:** Re-running `fuzz_bit_engine.py` (20 programs × 120 cycles, <2s/mutant) against the 5 raw-core mutants that SURVIVED `test/test.py` **KILLED 5/5 (100%)**:
  - `BE_COLL_DISABLE` (killed prog 5, `csr[11]` coll flag)
  - `BE_REFLEX_IGN_CNT` (killed prog 0 cyc 32, spurious `irq`)
  - `BE_SS_TOGGLE_NOP` (killed prog 0 cyc 3, `lane_oe`)
  - `FIFO_NO_OVF_GUARD` (killed prog 0 cyc 23, `tx_space`)
  - `FIFO_NO_UDF_GUARD` (killed prog 0 cyc 4, `rx_avail`)

---

## 4. Formal Verification Property Packs (`formal/`)

All 3 packs include ready-to-run SymbiYosys `.sby` files AND black-box Verilog harnesses syntax-verified with `yosys -p "read_verilog -formal ..."` (**4/4 PASS**), plus real mathematical SAT proofs executed via **Yosys 0.33 MiniSAT (`sat -verify`)**:

| Property Pack / Check | Solver Method & Problem Size | Result on v0.1 | v0.2 Gate |
|---|---|---|---|
| **Pack 1a:** `od_safety_unconditional_all_states` | Unconstrained-state SAT (`-seq 1`, all $2^N$ FF states) on `braavos_bit_engine` (`l_od=4'hF => lane_out=4'h0`) | **PROVEN (Q.E.D.)** in `0.92s` | Must remain **Q.E.D.** |
| **Pack 1b:** `od_safety_bmc10` (`formal_od_safety.v`) | Black-box CSR-shadow BMC depth=10 (`171,517` vars / `466,046` clauses) | **PROVEN (Q.E.D.)** in `2.60s` | Must remain **Q.E.D.** |
| **Pack 2:** `fifo_integrity_bmc12` (`formal_fifo.v`) | Sequential SAT BMC depth=12 (`78,407` vars / `209,572` clauses) over all symbolic `push`/`pop`/`wdata[15:0]` vs reference queue | **PROVEN (Q.E.D.)** in `18.00s` | Must remain **Q.E.D.** |
| **Pack 3a:** `coder_nrzi_1tick_bijection` (`formal_coder_bijection.v`) | Sequential SAT BMC depth=18 (`788,846` vars / `2,157,463` clauses) over all 256 symbolic TX bytes | **PROVEN (Q.E.D.)** in `9.41s` | Must remain **Q.E.D.** |
| **Pack 3b:** `coder_diff_manchester_safety` (`formal_coder_bijection.v`) | Sequential SAT BMC depth=18 (`788,856` vars / `2,157,463` clauses) | **COUNTEREXAMPLE FOUND (`FAIL`)** in `8.11s` — witness `latched_byte = 0x52`, cycle 16: **`a_out = 4'b0011`** (Phase-0 common-mode violation!) | **MUST PROVE (Q.E.D.)** |
| **Pack 3c:** `coder_2tick_stuff_uniform_width` (`formal_coder_bijection.v`) | Sequential SAT BMC depth=22 (`965,360` vars / `2,640,635` clauses) | **COUNTEREXAMPLE FOUND (`FAIL`)** in `10.62s` — witness `latched_byte = 0xC1` (5 consecutive `0`s), cycle 22: 1-tick half-width `OUT` replay! | **MUST PROVE (Q.E.D.)** |

---

## 5. Drop-In v0.2 Acceptance Gate

When v0.2 RTL lands, run the exact same four commands with `--src-dir` / `--test-dir` pointed at v0.2:
1. `vcd_verify.py` must pass **0 violations** across UART, I2C (including `I6`), SPI (including power-on `R2`/`R7`/`R10`), CAN 2.0A (`C1`–`C5`), USB 1.1 LS (`B1`–`B6`), and 10BASE-T (`E1`–`E6`).
2. `mutate_rtl.py` + `fuzz_bit_engine.py` should drive overall Mutation Score from **55.56% → ≥ 90%** (closing all 16 blind spots, especially byte-engine ALU/branch and line-coder paths).
3. `formal/run_formal.py` must turn **all 6/6** SAT properties **Q.E.D.** (converting Pack 3b & 3c from v0.1 counterexamples into formal proofs!).
