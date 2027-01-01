# BRAAVOS v0.4.1 Unaided Zero-Context External Programmer Blind Benchmark Report

## 1. Executive Summary

This benchmark measures how accurately an unaided, zero-context external programmer—given **only** `docs/architecture.md`, the `.bproto` parser grammar (`v02/compiler/frontend.py`), `python3 -m v02.compiler.cli --help`, and 18 brand-new unseen protocol specifications (`specs.json`)—can implement wire-accurate TX, RX, and stateful bidirectional request-reply protocols for live **BRAAVOS `v0.4.1`** RTL (`src/braavos_v02_*.v`, `CSR_HW_REV = 0x0401`, behavioral IHP `512x16` SRAM macros in `iverilog` + `cocotb`).

- **Frozen Specification Digest (`specs.json` SHA-256):** `217c6611ea764af0366ea0c7b1686753a28398afa09df6c306ab2058e143194c`
- **Isolation Setup:** 3 fresh zero-context programmer agents (6 specs each: TX-only, RX-only, Bidirectional). Explicitly forbidden from reading `v02/compiler/examples/`, `v02/verif/` (except `specs.json`), `v02/rtl/`, `src/`, `v02/sw/`, or compiler pass internals.
- **Attempt 1 (Strict Zero-Shot, Zero Compiler Runs):** **`5 / 18` (`27.8%`)** live RTL pass (`12 / 18` compiled, `6` static `TimingError` compiler refusals, `7` live RTL failures, `0` judge silent wrong accepts).
- **Attempt 2 / Final (Assisted Retry — Raw Compiler/Judge Diagnostics + `cli.py --report` on Own Drafts Only):** **`18 / 18` (`100.0%`)** live RTL pass (`18 / 18` compiled, `15 / 18` statically RTC-admitted under Host-SPI profile, **`0` silent wrong accepts**, **`0` open-drain violations**, **`0` bus contention cycles**).
- **Code Compactness (Final 18 Programs):** `505` total VLIW words (`9`–`48` words/protocol, mean `28.06` words, well within the `128`-word/thread SRAM budget).

### Category Breakdown (Attempt 1 vs. Final)

| Category | Specs | Attempt-1 Compile | Attempt-1 Compiler Refusals | Attempt-1 Live RTL Pass | Assisted Retries (Attempt 2) | Final Live RTL Pass | Final RTC Admitted | Final Silent Wrong Accepts | Avg VLIW Words |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **TX-Only** | 6 | 6/6 | 0 | **3/6** (50.0%) | 3 | **6/6** (100.0%) | 5/6 | **0** | 18.8 |
| **RX-Only** | 6 | 5/6 | 1 | **2/6** (33.3%) | 4 | **6/6** (100.0%) | 5/6 | **0** | 27.3 |
| **Stateful Bidirectional** | 6 | 1/6 | 5 | **0/6** (0.0%) | 6 | **6/6** (100.0%) | 5/6 | **0** | 38.0 |
| **TOTAL** | **18** | **12/18** | **6** | **5/18 (27.8%)** | **13** | **18/18 (100.0%)** | **15/18** | **0** | **28.1** |

> **Transparency Note on Silent Wrong Accepts:** On Attempt 1, buggy `RX01` pushed 2 malformed frames to RX FIFO; the strict judge immediately detected both leaks and **FAILED** `RX01` (`judge_silent_wrong_accepts = 0`). Across all 18 Final passing programs, **0** malformed, truncated, bad-parity, overlong, or glitch frames were accepted (`final_silent_wrong_accepts = 0`), **0** bidirectional states were corrupted by malformed requests, and **6/6** TX oracle negative mutation checks rejected truncated waveforms.

## 2. Complete 18-Protocol Results Table (Attempt 1 & Final)

| ID | Cat | Attempt-1 Status | Attempt-1 Failure / Refusal | Retries | Final RTL | VLIW Words | Wheel | Requested -> Achieved Rate (bps) | Rate Err | SWA | OD / Cont |
|---|---|---|---|---:|---|---:|---|---|---:|---:|---|
| `TX01_uart_7o2_500k` | TX | FAIL (RTL) | TX01 premature edge during 2-stop window at 18334.8 ns | 1 | **PASS** | 13 | `[0, 1, 2, 3]` | 500,000 -> 499,960 | 0.008% | 0 | 0/0 |
| `TX02_spi_mode3_burst` | TX | PASS | Passed zero-shot on Attempt 1 | 0 | **PASS** | 11 | `[0, 1, 2, 3]` | 1,500,000 -> 1,499,880 | 0.008% | 0 | 0/0 |
| `TX03_manch_ieee_1m` | TX | FAIL (RTL) | TX03 Manchester coding violation at bit#1: (1,1) | 1 | **PASS** | 9 | `[0, 1, 2]` | 1,000,000 -> 999,920 | 0.008% | 0 | 0/0 |
| `TX04_od_pwm_beacon` | TX | PASS | Passed zero-shot on Attempt 1 | 0 | **PASS** | 21 | `[0, 1, 2]` | 500,000 -> 487,766 | 2.508% | 0 | 0/0 |
| `TX05_sync_preamble_12b` | TX | FAIL (RTL) | TX05 rate error 7.557% > 2.5% (avg=924.43 ns) | 1 | **PASS** | 33 | `[0, 1, 2]` | 1,000,000 -> 999,920 | 0.008% | 0 | 0/0 |
| `TX06_nrzi_frame_750k` | TX | PASS | Passed zero-shot on Attempt 1 | 0 | **PASS** | 26 | `[0, 1, 2, 3]` | 750,000 -> 749,940 | 0.008% | 0 | 0/0 |
| `RX01_uart_8n1_stop_chk` | RX | FAIL (RTL) | RX01 accepted 2 malformed frames: [{'kind': 'valid', 'sent': '0x5a', 'got': | 1 | **PASS** | 15 | `[0, 1, 2]` | 1,000,000 -> 1,000,000 | 0.000% | 0 | 0/0 |
| `RX02_spi_cs_exact16_rx` | RX | PASS | Passed zero-shot on Attempt 1 | 0 | **PASS** | 22 | `[0, 1, 2, 3]` | 500,000 -> 500,000 | 0.000% | 0 | 0/0 |
| `RX03_diff_nrz_eof_rx` | RX | REFUSED (TimingError) | [timing] thread 'rx': at_rate bitrate budget is 60.00 cycles (1000.0 ns), but scheduled path requires 123 cycles (2050.0 ns) — overshoot of +63.00 cycles (+1050.0 ns, +105.0%) | 1 | **PASS** | 30 | `[0, 1, 2]` | 1,000,000 -> 1,000,000 | 0.000% | 0 | 0/0 |
| `RX04_sync_preamble_trailer_rx` | RX | FAIL (RTL) | RX04 capture mismatch: got ['0x0', '0xff'], expected ['0x3c','0x95','0xe1'] | 1 | **PASS** | 45 | `[0, 1, 2, 3]` | 750,000 -> 750,000 | 0.000% | 0 | 0/0 |
| `RX05_uart_8e1_parity_rx` | RX | FAIL (RTL) | RX05 valid#1 mismatch: got ['0x1ff', '0x0'], expected [0x47] | 1 | **PASS** | 15 | `[0, 1, 2]` | 1,000,000 -> 1,000,000 | 0.000% | 0 | 0/0 |
| `RX06_pulse_width_rx` | RX | PASS | Passed zero-shot on Attempt 1 | 0 | **PASS** | 37 | `[0, 1, 2]` | 500,000 -> 500,000 | 0.000% | 0 | 0/0 |
| `BI01_hd_uart_req_reply` | BI | REFUSED (TimingError) | [timing] thread 'trx': at_rate 1 Mbps budget is 60.00 cycles (1000.0 ns), but scheduled path requires 147 cycles (2450.0 ns) — overshoot of +87.00 cycles (+1450.0 ns, +145.0%) | 1 | **PASS** | 33 | `[0, 1, 2]` | 1,000,000 -> 999,920 | 0.008% | 0 | 0/0 |
| `BI02_fd_dual_uart_echo_acc` | BI | REFUSED (TimingError) | [timing] thread 'tx': at_rate 1 Mbps budget is 60.00 cycles (1000.0 ns), but scheduled path requires 267 cycles (4450.0 ns) — overshoot of +207.00 cycles (+3450.0 ns, +345.0%) | 1 | **PASS** | 38 | `[0, 1, 2]` | 1,000,000 -> 999,920 | 0.008% | 0 | 0/0 |
| `BI03_spi_slave_req_reply` | BI | FAIL (RTL) | BI03 reply#1 mismatch: got 0x00, expected 0x65 | 1 | **PASS** | 29 | `[0, 1, 2, 3]` | 500,000 -> 500,000 | 0.000% | 0 | 0/0 |
| `BI04_od_ack_command` | BI | REFUSED (TimingError) | [timing] thread 'trx': at_rate 500 kbps budget is 120.00 cycles (2000.0 ns), but scheduled path requires 147 cycles (2450.0 ns) — overshoot of +27.00 cycles (+450.0 ns, +22.5%) | 1 | **PASS** | 48 | `[0, 1, 2]` | 500,000 -> 499,960 | 0.008% | 0 | 0/0 |
| `BI05_diff_token_req_reply` | BI | REFUSED (TimingError) | [timing] thread 'rx': at_rate 1 Mbps budget is 60.00 cycles (1000.0 ns), but scheduled path requires 123 cycles (2050.0 ns) — overshoot of +63.00 cycles (+1050.0 ns, +105.0%) | 1 | **PASS** | 42 | `[0, 1, 2]` | 1,000,000 -> 999,920 | 0.008% | 0 | 0/0 |
| `BI06_2byte_framed_req_reply` | BI | REFUSED (TimingError) | [timing] thread 'tx': at_rate 1 Mbps budget is 60.00 cycles (1000.0 ns), but scheduled path requires 231 cycles (3850.0 ns) — overshoot of +171.00 cycles (+2850.0 ns, +285.0%) | 1 | **PASS** | 38 | `[0, 1, 2]` | 1,000,000 -> 999,920 | 0.008% | 0 | 0/0 |

> **Note on Clock Period Rounding:** The native Verilog testbench `tb_blind_stranger.v` generates `60 MHz` with `always #8.334 clk = ~clk;` (`16.668 ns`/clk vs `16.6667 ns`, a `-0.008%` testbench timescale quantization). Every `499,960/500,000`, `749,940/750,000`, `999,920/1,000,000`, and `1,499,880/1,500,000` measurement corresponds to **exact `0.000%` integer-cycle skew** on RTL.

## 3. Root-Cause Analysis of Attempt-1 Failures & Compiler Refusals

Every single one of the 13 Attempt-1 failures/refusals was diagnosed and fixed by the isolated external programmers in a single assisted retry (`Attempt 2`) using only raw `judge.py` failure strings and `python3 -m v02.compiler.cli --report` output on their own drafts. Grouping the 13 Attempt-1 failures exposes concrete usability insights for BRAAVOS `.bproto` documentation and compiler diagnostics:

1. **`at_rate` Block-Scope vs. Per-Iteration Ambiguity (`11 / 13` Attempt-1 failures — 6 static `TimingError` refusals + 5 live RTL timing failures):**
   - Affected: `TX01`, `TX05` (preamble), `RX01`, `RX03` (refused), `RX04`, `RX05`, `BI01` (refused), `BI02` (refused), `BI04` (refused), `BI05` (refused), `BI06` (refused).
   - Without examples, all three independent programmers naturally wrote `at_rate bitrate { repeat N { ... } }`, assuming `at_rate` paced each iteration of `repeat`. In `.bproto`, `at_rate R { body }` constrains the **entire** enclosed `body` to one period `1/R`.
   - When the enclosed `repeat` body exceeded 1 bit period in cycles (`RX03`, `BI01`, `BI02`, `BI04`, `BI05`, `BI06`), the unmodified compiler **statically refused** compilation with an exact `TimingError` budget report. When the inner `repeat` fit inside 1 bit period (`TX01`, `TX05`, `RX01`, `RX04`, `RX05`), all `N` bits executed back-to-back inside a single bit cell.
   - **Resolution:** Inverting to `repeat N { at_rate bitrate { ... } }` (or `do { at_rate bitrate { ... } } while tsr_has;`) achieved exact `+0.00 ns (+0.000%)` static timing skew across all affected protocols.
2. **VLIW Packer Stall-Bundling Hazard (`push; pull_wait;`) (`1 / 13` — `BI03`, also proactively avoided in `BI04`):**
   - Writing `push;` immediately before `pull_wait;` allowed the VLIW packer to merge both into a single bundle (`pull_wait rx=PUSH`). Because `FLOW_PULL_WAIT` stalls while TX FIFO is empty, `rx=PUSH` never committed, deadlocking the Host Responder.
   - **Resolution:** Inserting `delay 1 slot;` between `push;` and `pull_wait;` forced `rx=PUSH` to commit prior to stalling. (Actionable compiler improvement: `scheduler.py` should treat `RX_PUSH` + stalling `FLOW_PULL_WAIT` as a non-mergeable hazard.)
3. **`shift_out_manchester` Half-Bit Duty Symmetry (`1 / 13` — `TX03`):**
   - At `div=0` (`50 ns`/slot), `shift_out_manchester txd;` emitted `TX_DIFF_PEEK` for 1 slot (`50 ns`) and placed the remaining `950 ns` delay after `TX_DIFF_SHIFT`, producing a 50/950 ns asymmetric pulse.
   - **Resolution:** Declaring `step_rate=2 MHz` (`500 ns`/slot) yielded exact 50/50 `500.0 ns` half-bits in just **9 VLIW words**.
4. **`shift_in_diff` + `if eof` Same-Bundle Hazard (`RX03`, `BI05`):**
   - Inspecting `--report` disassembly during Attempt 2 revealed the packer fusing `rx=SAMP_DIFF` and `jflag EOF` into one bundle; adding `delay 1 slot;` between `shift_in_diff` and `if eof` guaranteed `jflag EOF` read the freshly updated `flag_eof` while maintaining exact `60`-cycle (`1000.0 ns`) bit periods.
5. **Conservative RTC Admission on Pin-Polled Protocols (`3 / 18` non-admitted in Final: `TX04`, `RX06`, `BI03`):**
   - All `15 / 18` `at_rate`-bounded protocols are statically RTC `[ADMITTED]` under the `v0.4` Host-SPI profile (`0.938 Mw/s`). The remaining 3 protocols (`TX04`, `RX06`, `BI03`) use pin-polled / pulse-delay loops without an outer `at_rate` bound, causing the static RTC worst-case arrival estimator to conservatively assume slot-rate FIFO traffic (`1.875`–`2.500 Mw/s`), even though live wire traffic is `500 kbps` (`0.0625 Mw/s`) and passes live RTL with `CSR_FIFO_DROP_STAT = 0x0000`.

## 4. Independent Judge Verification & Negative Controls

Every protocol is evaluated against live `v0.4.1` RTL (`iverilog` + `src/braavos_v02_*.v` + IHP `RM_IHPSG13_1P_512x16_c2_bm_bist` behavioral SRAM models) verifying `CSR_HW_REV == 0x0401`, `CSR_FIFO_DROP_STAT == 0x0000`, hardware every-cycle contention counter `contention_cnt == 0`, and hardware every-cycle open-drain push-pull HIGH counter `od_viol_cnt == 0`:

- **TX-Only (`TX01`–`TX06`):** Independent pin-level decoders verify exact payload count, byte order, odd parity (`TX01`), SPI Mode 3 CPOL/CPHA & CS setup/hold guards (`TX02`), IEEE 802.3 Manchester mid-bit transitions (`TX03`), open-drain PWM SOF & pulse widths with hard zero push-pull HIGH (`TX04`), 4-bit `1010` preamble + `fsync` framing (`TX05`), NRZI-Space transition decoding (`TX06`), bit-rate tolerance, quiet windows, plus a negative truncated-waveform mutation check confirming the decoder rejects incomplete frames.
- **RX-Only (`RX01`–`RX06`):** Independent senders interleave valid payloads with bad-stop & break frames (`RX01`), truncated 10-clock & overlong 24-clock extra-byte SPI frames (`RX02`), bad-sync, mid-frame `dp==dm` fault, and extra-trailing-bit differential frames (`RX03`), bad-sync, bad-trailer, and bad-stop framed packets (`RX04`), bad-stop framing error & flipped-parity 9-bit 8E1 frames (`RX05`), and short-SOF glitch & overlong 9-bit PWM frames (`RX06`).
- **Stateful Bidirectional (`BI01`–`BI06`):** Independent wire peers send seeded unpredictable valid request #1 -> verify exact data-dependent wire reply #1 (plus `2.0 us` hardware wire-ACK on `BI04` and OE turnaround on `BI01`/`BI04`), send corrupted request(s) (bad stop on `BI01`, bad request tag on `BI02`, truncated 5-clock Phase 1 on `BI03`, bad control bit on `BI04`, mid-frame SE0 fault & overlong extra bits on `BI05`, bad guard bit on `BI06`) -> verify **0 RX FIFO pushes**, **complete wire silence (0 ACK / 0 reply)**, and **0 state mutation**, then send valid request #2 -> verify exact stateful reply #2 proving zero desynchronization.

## 5. Cryptographic Provenance (SHA-256 Digests)

- `specs.json`: `217c6611ea764af0366ea0c7b1686753a28398afa09df6c306ab2058e143194c`

| Protocol ID | Attempt-1 `.bproto` SHA-256 | Final `.bproto` SHA-256 | Final Origin |
|---|---|---|---|
| `TX01_uart_7o2_500k` | `b114433a4de1cbcc689f3cc2a3c89b217e7c5c975698e977cfb3ed1122eac553` | `b2e26c7625baf4e989afeccc3550cc57c9fd9e3d0c12db51346c624dd0e48365` | `attempt2` |
| `TX02_spi_mode3_burst` | `c886d702e9ea73973b1221aed645f387fd2b59b5b1846dc1b7318a44c269487a` | `c886d702e9ea73973b1221aed645f387fd2b59b5b1846dc1b7318a44c269487a` | `attempt1` |
| `TX03_manch_ieee_1m` | `ce2db22f2cec8c9d4cf23332842e5a05a95a1158eb4f95de4dce8d76436ab670` | `68ad3bde32735c3cf183902209a8dc5ad6d58fcad89a5b84639ae4737f1e60f4` | `attempt2` |
| `TX04_od_pwm_beacon` | `b9c37f1e5708f18fac4395936cfbbf6dc22eebb6d2865eaab3d293bda4e0ee15` | `b9c37f1e5708f18fac4395936cfbbf6dc22eebb6d2865eaab3d293bda4e0ee15` | `attempt1` |
| `TX05_sync_preamble_12b` | `015593bfb0f94e9087ca53088969bd02a6c7c2e6b062ade1501791643a4c922f` | `05d4c46f12d68fb21bdebd6540bbae90534bbdeeb1f71ed91844a44a2ee6421a` | `attempt2` |
| `TX06_nrzi_frame_750k` | `e6c5ad3643acfe486e722014b36d4a2bb041cf871a6d058f35200a81d3db70fe` | `e6c5ad3643acfe486e722014b36d4a2bb041cf871a6d058f35200a81d3db70fe` | `attempt1` |
| `RX01_uart_8n1_stop_chk` | `72926b53a5231b1c81e07694180f29063812b2b00144847c1b3aa8f44b46fb2b` | `a757e76b3b00210bf7eff3301b9d78ebaa17ef36e62c664a02cc84fceafa60d2` | `attempt2` |
| `RX02_spi_cs_exact16_rx` | `b236165cd89ebe838477e1b98c0272ae4f7aeac8aeacd76af4e30e59024002b2` | `b236165cd89ebe838477e1b98c0272ae4f7aeac8aeacd76af4e30e59024002b2` | `attempt1` |
| `RX03_diff_nrz_eof_rx` | `42418b60af88ccbea81b528378c4e18adf5923e9f254ade549dae8ed7b2533e5` | `6b18d97c24c77c6bc72d8fc12b9fcfda48c14bcc06f69ea59313e07e61e50072` | `attempt2` |
| `RX04_sync_preamble_trailer_rx` | `9007cbf1a64f731284c2ce8503961b0472e2f42082795af2c783f5f38da0b176` | `f21ad1ef88522e787ff791aa0b8cbd5bbfc8a0016f1953ffa9302b7bac12a7c6` | `attempt2` |
| `RX05_uart_8e1_parity_rx` | `8476318834c4fd72cd9853c67687bc6e4daaeae092b6163811119c06a144808b` | `a0729bd0862b8d6d5d077ee79759092835dc84555294f1fc84cde8d4c12f32af` | `attempt2` |
| `RX06_pulse_width_rx` | `12e06f617aeeaa12b5440af779bc5fb42b8ee67077659949e3809dfd97c1f481` | `12e06f617aeeaa12b5440af779bc5fb42b8ee67077659949e3809dfd97c1f481` | `attempt1` |
| `BI01_hd_uart_req_reply` | `8339b80aa17f332abd41a2bf0e627b0a20a3687aa19e4305db4640def201b530` | `d05cc251a75eaa7ad655a0eba2fcd6505aa00c12e997f52eb11831386b43429c` | `attempt2` |
| `BI02_fd_dual_uart_echo_acc` | `efb3329377062e7b36919d3bb796b74a62280f0f5cb2ad4a0380473812da66a4` | `be81f06e38e62d23c1bad9b500cea34fc618062f49e57e1dd347ca2761a4de54` | `attempt2` |
| `BI03_spi_slave_req_reply` | `109279f4e46b1245557197c390f413d6d103b07157da45f9707267d51f51acb9` | `cbbaf392dd3d8d16228dd48a39b6bcc7121338871c4c01b80ff303d0841d34fe` | `attempt2` |
| `BI04_od_ack_command` | `74644bc35dbf2ce492937242a643858d588ce382e3126929c10ae9e99af557cc` | `72c4f04fcf8a99335cb71ce9a94906d0275aa7928bb2441ef0fa1f15741c7c7c` | `attempt2` |
| `BI05_diff_token_req_reply` | `a3f80fad58ec5e40d453395555efb6f549c3d2a56ae9fd40ad52eaaef0213af8` | `19e9a14cfe0f35905610cd11f182a589fd63cfeb8d21644053e936ce23160bcb` | `attempt2` |
| `BI06_2byte_framed_req_reply` | `c699912c955c4c853c965cd7a353aa25b4cc00ebc71cb6a318f945d252d66104` | `67ceb3aaa162bf057c9d0f25563f839785cea844ea6b479a26f6c2059abcf7d3` | `attempt2` |

## 6. Reproducibility

```bash
# Verify frozen specification digest
sha256sum -c v02/verif/blind_stranger_bench/specs.sha256

# Reproduce raw Attempt-1 (zero-shot) live v0.4.1 RTL results (5/18 PASS, 6 compiler refusals)
python3 v02/verif/blind_stranger_bench/judge.py --attempt-dir attempt1 --workers 6

# Reproduce Final (Attempt-1 winners + Attempt-2 fixes) live v0.4.1 RTL results (18/18 PASS, 0 SWA)
python3 v02/verif/blind_stranger_bench/judge.py --attempt-dir final --workers 6
```
