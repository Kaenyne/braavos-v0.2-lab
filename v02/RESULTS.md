# BRAAVOS v0.2 Hybrid — Synthesizable RTL, Cocotb Simulation & Yosys Area Gate Results

**Branch:** `track2/v0.2-hybrid`  
**Target Silicon:** Tiny Tapeout `ttihp27a` (IHP `sg13cmos5l`, 8×4 tiles ≈ 1.0 mm², 60 MHz clock, 24 digital pins, 4× `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM macros)  
**Top-Level Module:** `tt_um_lucasew0_braavos_v02` (`CHIP_ID = 0xC402`)

---

## 1. Executive Summary

We designed, generated, simulated, and synthesized **BRAAVOS v0.2 Hybrid** — combining the winning architectural mechanisms from Batch 1 and Batch 2 into a real, synthesizable Verilog-2005 ASIC design:

1. **4-Stage Pipelined Barrel-Threaded 32-bit VLIW Core** (`v02/rtl/braavos_v02_barrel_core.v`) backed by a shared **`512×32` dual-SRAM code store** (2× `RM_IHPSG13_1P_512x16_c2_bm_bist`, **128 × 32-bit instructions per thread = 8× v0.1's program capacity**), programmable **8-entry TDM schedule wheel** (`[0,1,2,3]` 15 MHz balanced, `[0,1,2]` 20 MHz full-duplex 10BASE-T, `[0,0,0,0]` 60 MHz Turbo), **zero-overhead hardware repeat (`RPT`) with EX-to-IF forwarding**, dynamic per-instruction pin `OE`, simultaneous `{TX, RX, OE, Side-Set, CRC, Flow, Delay}`, and hardware open-drain enforcement (`~(oe & out)`).
2. **60 MHz Pin Front-End** (`v02/rtl/braavos_v02_pin_fe.v`) combining the 14-output/24-input pin crossbar, **4× 4-input LUT Pin-CLCs** (1-cycle hardware traps with sustain counters for `USB_SE0`, `I2C_STOP`, etc.), **6-rule Wildcard TCAM Reflex Accelerator** (16-bit ternary match key `{clc[1:0], state[1:0], prev_uio[5:0], uio[5:0]}` firing **1-cycle / 16.7 ns** pin overrides & thread traps bypassing TDM slot latency), and **24-bit 60 MHz hardware timestamp capture**.
3. **60 MHz RLE Logic Analyzer & Deterministic Glitch Fuzzer** (`v02/rtl/braavos_v02_la_fuzzer.v`) backed by dedicated **`512×16` SRAM macro #4**, supporting both **8-ch/8-bit** and **4-ch/12-bit** lossless RLE capture plus exact **1..255 clock cycle deterministic fault injection** (`FORCE_0`, `FORCE_1`, `INVERT`, `FORCE_Z`).
4. **Full Mid-Plane Reuse** (`v02/rtl/braavos_v02_top.v`): Reuses v0.1's proven `braavos_host_spi.v`, `braavos_byte_engine.v` (+ SRAM #3), `2× braavos_crc.v`, and `braavos_fifo.v` without modifying any v0.1 file in `src/`, `sw/`, or `test/`.

### Headline Verification & Synthesis Results

- **Live RTL Simulation (`iverilog` + `cocotb 2.1.0` + real IHP behavioral SRAM models):** **6 / 6 PASS (0 FAIL, 0 SKIP)** in 5.97 s.
- **Yosys Apples-to-Apples Gate Count (`synth` + `abc -g NAND`):**
  - **Total standard cells (excl. SRAM macros):** **33,756** (v0.2) vs **47,133** (v0.1) → **-28.4% fewer cells!**
  - **Latches:** **0** (v0.2) vs **2,240** (v0.1) → **100% latch-free synchronous RTL!**
  - **Estimated 8×4 Die Utilization (calibrated against v0.1's known 53.0% P&R):** **~55.0%** (37.0% std-cell logic + 18.0% for 4× SRAM macros) — matching v0.1's die budget while adding 8× code memory, full-duplex 10BASE-T, 60 MHz Turbo, Pin-CLC, Wildcard TCAM, 24-bit timestamps, and an on-chip 60 MHz RLE Logic Analyzer + Glitch Fuzzer!

---

## 2. Single Source of Truth & File Inventory

All Verilog `localparam`s and Python constants are auto-generated from one declarative spec (`v02/spec/isa_spec.py`):

| Path | Role |
|---|---|
| `v02/spec/isa_spec.py` | Single Source of Truth: 32-bit VLIW fields, opcodes, CSR map, TDM wheel, Pin-CLC, TCAM, LA/Fuzzer |
| `v02/spec/gen_artifacts.py` | Code generator producing `braavos_v02_defs.vh` and `v02_defs.py` |
| `v02/rtl/braavos_v02_defs.vh` | Auto-generated Verilog-2005 definitions header (178 lines) |
| `v02/sw/v02_defs.py` | Auto-generated Python constants & CSR/TCAM/CLC/wheel pack helpers (260 lines) |
| `v02/sw/v02_asm.py` | Two-pass Python assembler for the 32-bit VLIW ISA with label resolution |
| `v02/rtl/braavos_v02_barrel_core.v` | 4-stage Barrel-Threaded 32-bit VLIW Core + 8-entry TDM wheel + SRAM #1 & #2 (`512×32`) |
| `v02/rtl/braavos_v02_pin_fe.v` | 60 MHz Pin Crossbar + 4× LUT4 Pin-CLC + 6-rule Wildcard TCAM Reflex + 24-bit Timestamp |
| `v02/rtl/braavos_v02_la_fuzzer.v` | 60 MHz RLE Logic Analyzer (8-ch/8-bit & 4-ch/12-bit) & Deterministic Glitch Fuzzer + SRAM #4 |
| `v02/rtl/braavos_v02_top.v` | Tiny Tapeout top-level `tt_um_lucasew0_braavos_v02` (+ Byte-Engine SRAM #3, 2× CRC, Host SPI, Mailbox) |
| `v02/test/Makefile`, `tb_v02.v`, `test_v02.py` | Live `iverilog` + `cocotb` testbench & 6-test verification suite |
| `v02/synth_check.ys` | Apples-to-apples Yosys synthesis comparison script (v0.1 vs v0.2) |

### 32-bit VLIW Instruction Packing (`isa_spec.py`)

```
 31..28 | 27..25 | 24..22 | 21..19 | 18..17 | 16..13  | 12..10 | 9..0
--------+--------+--------+--------+--------+---------+--------+------
 TX(4b) | RX(3b) | OE(3b) | SS(3b) | CRC(2b)| FLOW(4b)| DLY(3b)| IMM(10b)
```

### Shared 16-bit Bus Address Map (Uniform 2-Cycle Read Latency)

| Address Range | Target | Backing Hardware |
|---|---|---|
| `0x0000 .. 0x01FF` | Byte-Engine Code/Data | `RM_IHPSG13_1P_512x16_c2_bm_bist` **#3** |
| `0x4000 .. 0x43FF` | Barrel Core `512×32` Code Store (even=LO16, odd=HI16) | `RM_IHPSG13_1P_512x16_c2_bm_bist` **#1 & #2** |
| `0x6000 .. 0x61FF` | RLE Logic Analyzer Trace Buffer | `RM_IHPSG13_1P_512x16_c2_bm_bist` **#4** |
| `0x8000 .. 0x807F` | Thread 0..3 CSRs (`0x20` stride per thread) | Barrel Core Context Bank |
| `0x8080 .. 0x80BF` | Global, Crossbar, 2× CRC, Mailbox, TDM Wheel, 24-bit Timer & Capture | Top / Core / Pin-FE |
| `0x80C0 .. 0x80CF` | 4× Pin-CLC LUT4 Config & Status | Pin Front-End |
| `0x80D0 .. 0x80E9` | 6-Rule Wildcard TCAM Reflex Config & Status | Pin Front-End |
| `0x8100 .. 0x810A` | RLE Logic Analyzer & Deterministic Glitch Fuzzer CSRs | LA/Fuzzer |

---

## 3. Live RTL Simulation Results (`iverilog` + `cocotb 2.1.0`)

Reproduce from repository root:
```bash
python3 v02/spec/gen_artifacts.py
make -C v02/test
```

All **6 / 6 tests PASSED** against the real IHP behavioral SRAM models (`test/sram_model/RM_IHPSG13_1P_*.v`):

| # | Test Name | Status | Sim Time | Verified Behavior & Measured Results |
|---|---|---|---|---|
| 1 | `test_01_host_spi_sram_and_csrs` | **PASS** | 269.6 µs | Verified `CHIP_ID = 0xC402`, all 4 real IHP SRAM macros (`#1/#2` 512×32 code store across all 4 thread banks, `#3` BE SRAM, `#4` LA SRAM), TDM wheel, Pin-CLC, TCAM CSRs, and live 24-bit 60 MHz timer (`delta = 695` cycles). |
| 2 | `test_02_10baset_full_duplex_3slot` | **PASS** | 227.6 µs | **Simultaneous Full-Duplex 10BASE-T @ 10.00 Mbps** on 3-slot wheel `[0,1,2]` (4-insn TX + 4-insn RX): independent 60 MHz waveform decoder verified **192/192 active cycles with `l1 == ~l0` on BOTH half-bit phases** (0 violations), exact 3-clk (50 ns) half-bits, TX `['0xbeef', '0xdead']`, simultaneous RX `['0xcafe', '0x1234']`, hardware `CRC-32 = 0xE5A59FE0` (matches Python `zlib.crc32`), and clean EOF halt. |
| 3 | `test_03_half_duplex_turnaround_and_pin_clc_trap` | **PASS** | 228.8 µs | **ARM SWD-style half-duplex push-pull turnaround**: TX `0xA5` -> dynamic `OE_L0_HIZ` turnaround with **0 bus contention cycles** -> RX `0x5A3C`. Then **Pin-CLC0 (`USB_SE0`, 2-cycle sustain)** fired a **1-cycle hardware trap**, aborting Thread 0 to `trap_pc = 11` and capturing 24-bit timestamp `12051` (`src = 0xC1`). |
| 4 | `test_04_tcam_wildcard_1cycle_reflex` | **PASS** | 113.4 µs | **6-Rule Wildcard TCAM Reflex** on 4-slot wheel `[0,1,2,3]` (66.7 ns slot latency): Rule 0 fired **I2C ACK pull-down in 1 cycle (16.7 ns)** on wildcard SCL falling edge; Rule 1 fired **CAN Arbitration Kill (`uio_oe[0] <= 0`) + Thread 0 Trap in 1 cycle (16.7 ns)** on dominant bus collision — 4× faster than TDM slot latency. |
| 5 | `test_05_rle_la_capture_and_deterministic_glitch_fuzzer` | **PASS** | 327.3 µs | **Part A:** Captured **1,149 cycles @ 60 MHz** of a live burst into SRAM #4 in **36 RLE words (31.92× lossless compression)** with **100% bit-exact, cycle-exact reconstruction** via Host SPI. **Part B:** Injected an **exact 1-cycle (16.7 ns) deterministic glitch fault** at scheduled offset **cycle 20**, verified on live `uio_out[0]` AND captured in 4-ch/12-bit RLE SRAM #4 (3 words). |
| 6 | `test_06_turbo_60mhz_rpt_and_4thread_concurrency` | **PASS** | 401.8 µs | **Part A:** **60 MHz Turbo mode `[0,0,0,0]` (`d=1`)** streamed `0xA55A` at **60.0 Mbps NRZ (1 clock/bit, 0 bubbles)** via zero-overhead `RPT` with EX-to-IF forwarding. **Part B:** **4-Thread Simultaneous `[0,1,2,3]`** transmitted `['0xa5', '0x3c', '0x5a', '0xc3']` concurrently across `uio[0..3]` at 15 Mbps each with zero hazards. |

---

## 4. Yosys Synthesis Area Gate (`v02/synth_check.ys`)

Reproduce from repository root:
```bash
yosys -s v02/synth_check.ys
```

Both designs were synthesized with **Yosys 0.33** using the exact same generic ASIC script (`synth -top ... -flatten; abc -g NAND; opt_clean -purge; stat`) with `RM_IHPSG13_1P_512x16_c2_bm_bist` blackboxed.

### Side-by-Side Flattened Comparison (v0.1 Baseline vs v0.2 Hybrid)

| Metric | Baseline BRAAVOS v0.1 (`src/`) | BRAAVOS v0.2 Hybrid (`v02/rtl/`) | Delta (v0.2 vs v0.1) |
|---|---:|---:|---:|
| **Total Yosys Cells (excl. SRAMs)** | **47,133** | **33,756** | **-28.4% (-13,377 cells)** |
| `$_NAND_` Combinational Gates | 30,218 | 22,504 | -25.5% (-7,714) |
| `$_NOT_` Combinational Inverters | 11,802 | 7,825 | -33.7% (-3,977) |
| **Total Combinational Gates (`NAND + NOT`)** | **42,020** | **30,329** | **-27.8% (-11,691)** |
| Flip-Flops (`$_DFF*` + `$_SDFF*`) | 2,873 | 3,427 | +19.3% (+554) |
| Latches (`$_DLATCH_*`) | 2,240 *(2,048 store + 192)* | **0** | **-100% (latch-free!)** |
| **Total Sequential Elements (FF + Latch)** | **5,113** | **3,427** | **-33.0% (-1,686)** |
| **Weighted Gate Equivalents (GE)\*** | **56,654 GE** | **43,169 GE** | **-23.8% std-cell area** |
| `RM_IHPSG13_1P_512x16_c2_bm_bist` Macros | 1 (4.5% die) | 4 (18.0% die) | +3 macros (+13.5% die) |
| **Calibrated 8×4 Die Util. (vs v0.1 53.0% P&R)** | **53.0%** *(48.5% logic + 4.5% SRAM)* | **~55.0%** *(37.0% logic + 18.0% SRAM)* | **+2.0% die util.** |
| Program Memory per Thread / Engine | 32 × 16b (64 B) | **128 × 32b (512 B)** | **8.0× larger** |

*\*Standard ASIC gate-equivalent weighting: `NAND = 1.0`, `NOT = 0.67`, `DFF = 4.5`, `DLATCH = 2.5`. Calibrated linearly against BRAAVOS v0.1's known post-P&R 48.5% standard-cell utilization on `ttihp27a` 8×4 tiles.*

### Hierarchical Module Breakdown (BRAAVOS v0.2 Hybrid, pre-flatten)

| Module | Instances | Comb Gates (`NAND+NOT`) | Flip-Flops | SRAM Macros |
|---|---:|---:|---:|---:|
| `braavos_v02_barrel_core` (excl. 8× FIFO) | 1 | 9,871 | 1,060 | 2 |
| `braavos_v02_pin_fe` (Crossbar + 4× CLC + 6-rule TCAM + 24b Timer) | 1 | 8,577 | 798 | 0 |
| `braavos_v02_la_fuzzer` (60 MHz RLE LA + Glitch Fuzzer) | 1 | 1,885 | 181 | 1 |
| `braavos_byte_engine` (reused v0.1) | 1 | 3,126 | 207 | 0 |
| `braavos_crc` (reused v0.1) | 2 | 3,380 *(2×1,690)* | 244 *(2×122)* | 0 |
| `braavos_fifo` (8× thread TX/RX + 2× mailbox, reused v0.1) | 10 | 2,110 *(10×211)* | 710 *(10×71)* | 0 |
| `braavos_host_spi` (reused v0.1) | 1 | 754 | 114 | 0 |
| `tt_um_lucasew0_braavos_v02` (top glue, bus, sync) | 1 | 1,078 | 119 | 1 |
| **Hierarchical Total** | — | **30,781** | **3,433** | **4** |
| **Flattened + ABC Re-Optimized Total** | — | **30,329** | **3,427** | **4** |

---

## 5. Engineering Notes & Tapeout Readiness

1. **Zero-Latch Cleanliness:** Eliminating v0.1's 4× `32×16` latch arrays (`2,240` latches) in favor of two real `512×16` IHP SRAM macros removes latch-based STA/DFT friction and slashes standard-cell logic area by **~24–28%** despite adding the Pin-CLC, 6-rule TCAM, 24-bit Timestamp, and RLE LA/Fuzzer.
2. **60 MHz Timing Structure:** Every input pad is double-FF synchronized (`uio_s1 -> uio_s2`), all 4 SRAM macros are synchronously pipelined, the Barrel Core breaks SRAM fetch from VLIW execution via a 4-stage pipeline (`IF -> ID -> EX -> WB`), and TCAM/Fuzzer overrides are registered (zero combinational pad-to-pad paths).
3. **Turbo `d=1` Forwarding Discovery (Caught & Fixed in Live RTL Sim):** Adding Test 6 caught a genuine 1-cycle pipeline race when launching a 2-instruction `FLOW_RPT` loop in 60 MHz Turbo mode (`[0,0,0,0]`). Adding a lightweight EX-to-IF RPT forwarding mux resolved it cleanly, unlocking bubble-free **60.0 Mbps NRZ (1 clock/bit)** streaming.
4. **Next Steps for Physical Tapeout (`ttihp27a`):** Floorplan macro placement for 4× `RM_IHPSG13_1P_512x16_c2_bm_bist` along the perimeter of the 8×4 tile die with updated `pdn_cfg.tcl` power-grid straps, run LibreLane P&R + OpenSTA at 60 MHz across slow/fast corners, and re-run `v02/test/test_v02.py` in gate-level simulation (`GATES=yes`).
