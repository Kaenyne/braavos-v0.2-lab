# BRAAVOS v0.2 Hybrid — Machine-Checked Formal, Fuzzing, VCD & RTL Mutation Verification Results (Wave 3B)

**Target Evaluated:** BRAAVOS v0.2 Hybrid RTL (`v02/rtl/braavos_v02_barrel_core.v`, `v02/rtl/braavos_v02_pin_fe.v`, `v02/rtl/braavos_v02_la_fuzzer.v`, `v02/rtl/braavos_v02_top.v` — unchanged)
**Toolchain:** Yosys 0.33 (MiniSAT `sat -verify` + `read_verilog -formal`) + Icarus Verilog 12.0 + cocotb 2.1.0 + real IHP `RM_IHPSG13_1P_512x16_c2_bm_bist` behavioral SRAM models
**Location:** `v02/verif/`

---

## Executive Scorecard (v0.1 → v0.2 Verification Leap)

| Verification Pillar | BRAAVOS v0.1 Baseline (`experiments/verif_factory/`) | BRAAVOS v0.2 Hybrid (`v02/verif/`) | Artifact |
|---|---|---|---|
| **1. Formal Mathematical SAT Proofs** (`Yosys 0.33 MiniSAT`) | 4/6 Q.E.D., **2 real SAT CEXs** (`0x52` Diff-Manchester Phase-0 short, `0xC1` half-width stuff bit) | **5/5** `read_verilog -formal` PASS; **11/11 SAT proofs Q.E.D.** across all 5 hardware properties (**5,797,906** vars / **15,603,372** clauses, **0 CEXs**) | [formal_v02_results.json](formal_v02_results.json) |
| **2. Constrained-Random Multi-Thread Differential Fuzzer** (Independent Python Golden Model vs `iverilog`+`cocotb`) | 100 single-thread programs, 21,954 cycles, 0 mismatches | **120 multi-thread programs × 120 cycles** across 6 TDM wheels (`[0,1,2,3]`, `[0,1,2]`, `[0,1,0,2]`, `[0,0,0,0]` Turbo, 6-slot, 5-slot): **14,640 cycles**, **322,080 signal checks**, **2,894 EX commits** (149 `RPT`), **91,744 OD lane-cycle checks (0 violations)**, **6,147 Pin-CLC fires**, **4,825 TCAM fires**, **2,500 CSR audits**, **173 RX FIFO words** — **0 unmodeled mismatches** + **1 genuine RTL corner-case erratum discovered**! | [fuzz_v02_results.json](fuzz_v02_results.json) |
| **3. Independent Wire-Level VCD Verification** (`experiments/verif_factory/checkers/` + sigrok CSVs) | 3/4 clean; **3 power-on SPI glitch violations** (`R2`/`R7`/`R10`) | **5/5 PASS — 0 protocol violations** across full IEEE 802.3 **10BASE-T** (SFD + CRC-32 FCS + TP_IDL, `timing_tol=0`), **SPI Mode 0** (0 power-on glitches!), **I2C + TCAM ACK + OD rule `I6`**, **UART 8N1** (`max_edge_jitter=0`), and **ARM SWD Half-Duplex Turnaround** (0 contention cycles) + 4 sigrok-compatible CSVs exported | [vcd_verify_v02_results.json](vcd_verify_v02_results.json) |
| **4. Parallel RTL Mutation Testing** (40 targeted hardware mutants, 4 workers) | 55.56% baseline → 69.44% w/ fuzzer (36 mutants) | **Baseline (`v02/test/test_v02.py` only):** `12/40` = **30.00%** → **Combined Wave 3B Stack (`test_v02` + `test_v02_mutkill` + `fuzz_v02_barrel` + `formal_sat`):** **`40/40` = 100.00%** (**+70.00 pp lift**, 0 errors, `96.16s`) | [MUTATION_V02_REPORT.md](MUTATION_V02_REPORT.md), [mutation_v02_results.json](mutation_v02_results.json) |

---

## 1. Formal Mathematical SAT Proofs (`v02/verif/formal/run_formal_v02.py`)

All 5 formal harnesses (`formal_v02_od_safety.v`, `formal_v02_diff_manchester.v`, `formal_v02_reflex_latency.v`, `formal_v02_la_safety.v`, `formal_v02_tdm_3slot.v`) include ready-to-run SymbiYosys `.sby` files, pass `yosys -p "read_verilog -formal ...; prep"` (**5/5 PASS**), and are mathematically proven **Q.E.D.** via **Yosys 0.33 MiniSAT (`sat -verify`)**:

| Proof | Sub-Proof Key | Scope & Property | SAT Size (Vars / Clauses) | Time | Verdict |
|---|---|---|---:|---:|---|
| **Proof 1** (Open-Drain Electrical Safety) | `proof1a_od_core_unbounded` | **Unbounded (all $2^N$ states)** on `braavos_v02_barrel_core`: `od_mask==4'hF` $\Rightarrow$ `lane_out_flat==16'h0000` $\Rightarrow$ `!(lane_oe_flat & lane_out_flat)` | 74,612 / 194,953 | 5.05s | **Q.E.D.** |
| **Proof 1** (Open-Drain Electrical Safety) | `proof1b_od_pinfe_tcam_unbounded` | **Unbounded (all $2^N$ states)** on `braavos_v02_pin_fe` (crossbar + TCAM pulse/hold muxes): OD-safe lanes & TCAM overrides $\Rightarrow$ `!(fe_uio_oe & fe_uio_out)` | 63,832 / 172,197 | 1.89s | **Q.E.D.** |
| **Proof 1** (Open-Drain Electrical Safety) | `proof1c_od_combined_bmc8` | Sequential BMC-8 on combined `barrel_core` + `pin_fe` + TCAM under arbitrary symbolic instructions, CSR writes & TCAM firings | 995,976 / 2,687,219 | 19.23s | **Q.E.D.** |
| **Proof 2** (Diff-Manchester Safety) | `proof2_diff_manchester_v02_bmc36` | Sequential BMC-36 on full 4-insn 10BASE-T TX program on `[0,1,2]` over **all 65,536 symbolic 16-bit payloads**: `oe==2'b11` & `l1==~l0` on **BOTH** Phase 1 (`TX_DIFF_PEEK`) & Phase 2 (`TX_DIFF_SHIFT`) — **eliminates v0.1's `0x52` SAT counterexample!** | 1,854,653 / 4,978,018 | 18.14s | **Q.E.D.** |
| **Proof 3** (1-Cycle TCAM & Pin-CLC Latency) | `proof3_tcam_clc_1cycle_latency` | Sequential BMC-18 over **symbolic TDM wheels**, symbolic TCAM wildcard rules, symbolic Pin-CLC LUT4s & symbolic `uio_s2`: TCAM pin override, TCAM trap, Pin-CLC fire, & Barrel Core trap redirect (`t_pc <= trap_pc`, `t_trap <= 1`) assert in **exact 1 clock cycle (16.7 ns)** regardless of active TDM wheel slot | 1,990,208 / 5,376,709 | 22.66s | **Q.E.D.** |
| **Proof 4** (RLE LA Safety) | `proof4a_la_blackbox_bmc14` | Black-box BMC-14 over arbitrary CSR writes & pin streams: `la_wptr <= 512` always, clean stop on `stop_cmd` / `la_full` | 126,114 / 344,079 | 1.23s | **Q.E.D.** |
| **Proof 4** (RLE LA Safety) | `proof4b_la_rle_flush_8ch_unbounded` | **Unbounded (all $2^N$ states):** 8-ch mode at `cur_cnt==0x0FF` ALWAYS flushes (`la_wr_en==1`) without overflowing RLE counter | 19,723 / 53,031 | 0.26s | **Q.E.D.** |
| **Proof 4** (RLE LA Safety) | `proof4c_la_rle_flush_4ch_unbounded` | **Unbounded (all $2^N$ states):** 4-ch mode at `cur_cnt==0xFFF` ALWAYS flushes (`la_wr_en==1`) without overflowing RLE counter | 19,725 / 53,037 | 0.26s | **Q.E.D.** |
| **Proof 4** (RLE LA Safety) | `proof4d_la_sram511_stop_unbounded` | **Unbounded (all $2^N$ states):** Writing address `511` in non-wrap mode asserts `la_full=1`, `la_done=1`, `la_running=0`, `has_cur=0`, `la_wptr=512` | 19,763 / 53,184 | 0.25s | **Q.E.D.** |
| **Proof 4** (RLE LA Safety) | `proof4e_la_no_write_after_full` | **Unbounded (all $2^N$ states):** Once `la_full==1` (`la_wptr==512`), `la_wr_en==0` ALWAYS (even on `stop_cmd` — never writes past address 511!) | 19,735 / 53,073 | 0.25s | **Q.E.D.** |
| **Proof 5** (3-Slot TDM Zero-Hazard) | `proof5_tdm_3slot_zero_hazard` | BMC-14 on `[0,1,2]` with **unconstrained $2^{32}$ symbolic VLIW instructions**: `u_core.if_killed_by_ex == 0` ALWAYS (zero stalls/bubbles; pairwise distinct `(if_tid, id_tid, ex_tid)` resolves `EX`→`IF` with 100% determinism) | 613,565 / 1,637,872 | 8.37s | **Q.E.D.** |

---

## 2. Constrained-Random Multi-Thread Differential Fuzzer (`v02/verif/fuzz_v02_barrel.py`)

Independent cycle-accurate Python Golden Model (`V02BarrelPinFeGoldenModel`) of `braavos_v02_barrel_core` + `braavos_v02_pin_fe` verified cycle-by-cycle against `iverilog` + `cocotb` + real IHP SRAM behavioral models (`seed=202602`, `9.18s`):

- **Programs / Wheels:** **120 / 120 PASS** — 20 programs each on `[0,1,2,3]`, `[0,1,2]`, `[0,1,0,2]`, `[0,0,0,0]` (60 MHz Turbo), `[0,1,2,3,0,1]`, and `[0,2,None,1,3]`
- **Cycles & Signal Checks:** **14,640** active cycles × 22 checked output vectors = **322,080 signal-cycle checks** (**0 unmodeled mismatches**)
- **Instruction & Feature Coverage:** **2,894** VLIW `EX` commits (**149** `FLOW_RPT` zero-overhead loops), **91,744** open-drain lane-cycle checks (**0 violations**), **6,147** Pin-CLC fires, **4,825** Wildcard TCAM fires (**772** hardware traps), **2,500** end-of-program CSR audits, **173** RX FIFO words verified

### Genuine Silicon Erratum Discovered by Differential Fuzzing!
> **Erratum `ERRATA_V02_PIN_FE_CLC_SCNT_WRAP`** (`v02/rtl/braavos_v02_pin_fe.v:305`, medium severity, hit **3 times** in 120 programs, first caught at Program 49 Cycle 100):
>
> In `braavos_v02_pin_fe.v:305`:
> ```verilog
> if ((clc_cfg[i][7:1] <= 7'd1) || (clc_scnt[i] + 7'd1 >= clc_cfg[i][7:1])) begin
> ```
> Because `clc_scnt[i]` (`reg [6:0]`), `7'd1`, and `clc_cfg[i][7:1]` are all 7-bit operands, `clc_scnt[i] + 7'd1` wraps from `7'h7F` (`127`) to `7'd0` once `clc_scnt[i]` saturates at `127`. For any `sustain >= 2`, `7'd0 >= sustain` evaluates to `FALSE`, dropping `clc_out_r[i]` low for `sustain` cycles and **spuriously re-firing `clc_fire_r[i]` every 128 cycles** on a steady-high input!
>
> **Recommended 1-line fix for tapeout:** widen the comparison to 8-bit `({1'b0, clc_scnt[i]} + 8'd1 >= {1'b0, clc_cfg[i][7:1]})` or add `(clc_scnt[i] == 7'h7F) ||`. (Per Wave 3B isolation rules, `v02/rtl/` was left untouched and the erratum is logged in `fuzz_v02_results.json`.)

---

## 3. Independent Wire-Level VCD Verification (`v02/verif/vcd_verify_v02.py`)

Full-chip `tt_um_lucasew0_braavos_v02` simulations dumping real IEEE 1364 `.vcd` traces, verified exclusively from external top-level pins using the independent checkers in `experiments/verif_factory/checkers/` (`4.56s`, **5/5 PASS, 0 violations**):

| Protocol Scenario | Independent Checker | Post-Reset Cycles | Transactions Decoded | Violations | Sigrok CSV Export |
|---|---|---:|---:|---:|---|
| **IEEE 802.3 10BASE-T** (10.00 Mbps on `[0,1,2]`) | `Eth10BaseTChecker` (`half_bit=3`, `tol=0`, `check_sfd=True`, `check_fcs=True`) | 5,420 (498 active) | **1** (`SFD=0xD5`, payload `[0x5A, 0xA5]`, `FCS=OK`, `TP_IDL` + clean EOF Hi-Z, `min=3, max=6`, `oe_unpaired=0`) | **0** | `v02/verif/sigrok_traces/v02_eth10baset_10mbps.csv` (498 rows) |
| **SPI Mode 0 Full-Duplex** (full power-on) | `SpiChecker` (`mode=0`, `8b`, MSB-first) | 6,733 | **3** (`MOSI=[0x9F, 0x00, 0xA5]`, `MISO=[0x11, 0xC2, 0x7E]`) — **0 power-on glitches** (`R1`..`R10` clean!) | **0** | `v02/verif/sigrok_traces/v02_spi_mode0.csv` (3,737 rows) |
| **I2C Target + 1-Cycle TCAM ACK + OD `I6`** | `I2cChecker` + pad `uio_out`/`uio_oe` rule `I6` | 4,406 | **1** (`0x50 W ACK` + `0x3C ACK` + `STOP`) — pad OD `!(oe & out)` clean on all 4,406 cycles | **0** | `v02/verif/sigrok_traces/v02_i2c_tcam_od.csv` (2,122 rows) |
| **UART 8N1 TX** (concurrent on T0) | `UartChecker` (`bit_cycles=16`, `max_edge_jitter=0`) | 10,162 | **4** (`0x55, 0xA3, 0x00, 0xFF`, 0-cycle jitter) | **0** | `v02/verif/sigrok_traces/v02_uart_and_swd.csv` (583 rows) |
| **ARM SWD Half-Duplex Turnaround** (concurrent on T1) | Independent VCD turnaround & contention checker | 10,162 | **1** (`req=0xA5`, `resp=0x5A3C`, `turnaround_oe_released=True`, **0 contention cycles**) | **0** | `v02/verif/sigrok_traces/v02_uart_and_swd.csv` (583 rows) |

---

## 4. Parallel RTL Mutation Testing (`v02/verif/mutate_v02.py` + `test_v02_mutkill.py`)

Evaluated **40 realistic, targeted, non-equivalent Verilog mutants** across all 3 new v0.2 RTL modules in isolated temporary directories across 4 parallel workers (`96.16s`, **0 errors**):

| RTL Module | Mutants | Baseline (`v02/test/test_v02.py`) | Combined Wave 3B Stack | Lift |
|---|---:|---:|---:|---:|
| `v02/rtl/braavos_v02_barrel_core.v` | 16 | 6 / 16 (**37.5%**) | **16 / 16 (100.0%)** | **+62.5 pp** |
| `v02/rtl/braavos_v02_pin_fe.v` | 12 | 3 / 12 (**25.0%**) | **12 / 12 (100.0%)** | **+75.0 pp** |
| `v02/rtl/braavos_v02_la_fuzzer.v` | 12 | 3 / 12 (**25.0%**) | **12 / 12 (100.0%)** | **+75.0 pp** |
| **OVERALL v0.2** | **40** | **12 / 40 (30.00%)** | **40 / 40 (100.00%)** | **+70.00 pp** |

### Multi-Layer Defense-in-Depth Attribution (on the 28 Baseline Survivors)
- **`v02/verif/test_v02_mutkill.py`** (3 targeted cocotb tests, `4.19s`): independently killed **27 / 28** baseline survivors.
- **`v02/verif/fuzz_v02_barrel.py`** (multi-thread differential fuzzer): independently killed **14 / 19** core + pin front-end baseline survivors (and was the **unique killer** for `CORE_JNZ_X_INV`!).
- **`v02/verif/formal/run_formal_v02.py`** (Yosys MiniSAT SAT proofs): independently disproved (SAT counterexample) **3 / 3** formally checked baseline survivors (`CORE_OD_DRIVE_HIGH` via `proof1a_od_core_unbounded`, `LA_MODE4CH_MAX` via `proof4c_la_rle_flush_4ch_unbounded`, `LA_FULL_NO_STOP` via `proof4d_la_sram511_stop_unbounded`).

Full per-mutant kill matrix is in [MUTATION_V02_REPORT.md](MUTATION_V02_REPORT.md) and [mutation_v02_results.json](mutation_v02_results.json).

---

## Reproducing All Wave 3B Results

```bash
# 1. Formal SAT Proofs (5/5 syntax PASS, 11/11 MiniSAT Q.E.D.)
python3 v02/verif/formal/run_formal_v02.py

# 2. Multi-Thread Differential Fuzzer (120 programs x 120 cycles, 322,080 signal checks)
python3 v02/verif/fuzz_v02_barrel.py --programs 120 --cycles 120 --seed 202602

# 3. Independent VCD Wire-Level Verification + Sigrok CSV Export (5/5 PASS, 0 violations)
python3 v02/verif/vcd_verify_v02.py

# 4. Parallel 40-Mutant RTL Mutation Testing (30.00% baseline -> 100.00% combined)
python3 v02/verif/mutate_v02.py --workers 4
```
