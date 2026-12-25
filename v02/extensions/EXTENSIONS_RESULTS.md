# BRAAVOS v0.2 — Wave 4C Next-Gen Silicon Extensions Lab Results

**Worktree / Branch:** `wave4/novel-silicon-extensions`  
**Directory:** `v02/extensions/` *(100% isolated — zero modifications to `src/`, `sw/`, `test/`, or baseline `v02/rtl/`)*  
**Target Silicon:** Tiny Tapeout `ttihp27a` (IHP `sg13cmos5l`, 8×4 tiles, 60 MHz, 4× `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAMs)  
**Baseline Reference (`tt_um_lucasew0_braavos_v02`):** `33,823` std cells · `3,427` FFs · `0` latches · **`43,233.3` GE** · **`55.01%` calibrated 8×4 die** *(37.01% logic + 18.00% 4× SRAM)* · **`73` NAND / `35` CMOS** max depth

---

## 1. Executive Summary & Verdicts

We prototyped, cocotb-verified (against real IHP behavioral SRAM models, real `braavos_fifo`, and real `braavos_v02_la_fuzzer`), and Yosys-benchmarked **4 standalone, composable Verilog-2005 hardware extensions** designed to leverage BRAAVOS v0.2's ~15–20% safe silicon headroom:

- **Simulation (`iverilog -g2005` + `cocotb 2.1.0`):** **4 / 4 PASS (0 FAIL, 0 SKIP)** in 0.13 s.
- **Latch Cleanliness:** **0 latches** across every standalone extension and the combined top.
- **60 MHz Timing Depth Impact (`ltp -noff`):** **+0 CMOS / +0 NAND** on the full-chip critical path (`35` CMOS / `73` NAND combined vs `35` CMOS / `73` NAND baseline). Every individual extension sits at **14–19 CMOS** depth — roughly half of v0.2's ceiling!
- **Combined Die Budget:** Adding **all 4 extensions simultaneously** adds **`+9,088.3` GE (`+7.78%` die)**, bringing calibrated 8×4 utilization from **`55.01%` → `62.79%`** (still cleanly below the 70% LibreLane P&R ceiling!). Promoting the top 3 (**Ext 2 + Ext 3 + Ext 1**) adds only **`+5,700.9` GE (`+4.88%` gross / `~+4.4%` net)** → **`~59.5%` die utilization**.

### Ranked Decision Table (Value ÷ Silicon Cost & Timing Impact)

| Rank | Extension | Module (`v02/extensions/`) | Weighted GE | Δ % Die (8×4) | FFs | Depth (CMOS / NAND) | Value / Cost Score | Verdict |
|---:|---|---|---:|---:|---:|---:|---:|---|
| **1** | **Ext 2: 1-Cycle Thread Crossbar + Burst DMA** | `ext2_thread_xbar_dma.v` | **1,745.8** | **+1.49%** | 124 | 15 / 30 | **9.7 / 10** | **PROMOTE** |
| **2** | **Ext 3: TCAM-Triggered Auto-Fuzzer** | `ext3_tcam_auto_fuzzer.v` | **1,563.8** *(~1,050 net\*)* | **+1.34%** *(~+0.90% net\*)* | 114 | 19 / 39 | **9.5 / 10** | **PROMOTE** |
| **3** | **Ext 1: 60 MHz Pin Glitch Filter (13 pins)** | `ext1_pin_glitch_filter.v` | **2,391.3** | **+2.05%** | 185 | 17 / 33 | **8.4 / 10** | **PROMOTE** |
| **4** | **Ext 4: 0-Cycle Bit-Rev + 4B/5B + LUT + PRBS** | `ext4_stream_codec_lut.v` | **3,385.7** | **+2.90%** | 163 | 14 / 30 | **6.8 / 10** | **OPTIONAL** *(Lite: PROMOTE; Full 16×6 rev-CAM: KILL if die > 65%)* |

*\*Net cost for Ext 3 accounts for replacing (~500 GE) the baseline software-only fuzzer FSM inside `braavos_v02_la_fuzzer.v`.*

---

## 2. Exact Yosys Synthesis & Timing-Depth Benchmark (`synth_extensions.ys`)

Reproduce from repository root:
```bash
yosys -s v02/extensions/synth_extensions.ys
```

All designs were synthesized with **Yosys 0.33** using the exact same calibration and flow as `v02/synth_check.ys` and `v02/physical/audit_timing_depth.ys`:
- **Area weighting:** `$_NAND_ = 1.0`, `$_NOT_ = 0.67`, `$_DFF* / $_SDFF* = 4.5`, `$_DLATCH_* = 2.5`.
- **8×4 Die Calibration:** Linearly anchored to BRAAVOS v0.1's known post-P&R `48.5%` std-cell utilization (`56,653.84` GE → `1.00%` die = `1,168.12` GE) plus `18.00%` for 4× `RM_IHPSG13_1P_512x16_c2_bm_bist` macros.
- **Timing depth (`ltp -noff`):** Measured both after `abc -g NAND` (pure 2-input NAND/NOT) and after `abc -g AND,NAND,OR,NOR,XOR,XNOR,MUX,AOI3,OAI3,AOI4,OAI4` (SG13CMOS5L-representative CMOS), excluding FFs and SRAM blackboxes.

| Target | Total Cells (excl. SRAM) | `$_NAND_` | `$_NOT_` | Flip-Flops | Latches | Weighted GE | Calibrated % Logic | Total 8×4 Die (incl. 4 SRAM) | `ltp` NAND Depth | `ltp` CMOS Depth |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Baseline v0.2 (`tt_um_lucasew0_braavos_v02`)** | **33,823** | 22,565 | 7,831 | 3,427 | **0** | **43,233.3** | 37.01% | **55.01%** | **73** | **35** |
| **Ext 1** (`ext1_pin_glitch_filter`) | 1,954 | 1,132 | 637 | 185 | 0 | 2,391.3 | +2.05% | — | 33 | 17 |
| **Ext 2** (`ext2_thread_xbar_dma`) | 1,455 | 897 | 434 | 124 | 0 | 1,745.8 | +1.49% | — | 30 | 15 |
| **Ext 3** (`ext3_tcam_auto_fuzzer`) | 1,309 | 758 | 437 | 114 | 0 | 1,563.8 | +1.34% | — | 39 | 19 |
| **Ext 4** (`ext4_stream_codec_lut`) | 3,095 | 2,084 | 848 | 163 | 0 | 3,385.7 | +2.90% | — | 30 | 14 |
| *Sum of 4 Standalone Extensions* | *7,813* | *4,871* | *2,356* | *586* | *0* | *9,086.5* | *+7.78%* | — | *≤ 39* | *≤ 19* |
| **Combined Bundle (`braavos_v02_ext_bundle_top`)** | **41,647** | 27,396 | 10,236 | 4,015 | **0** | **52,321.6** | 44.79% | **62.79%** | **73** | **35** |
| **Combined Delta vs. Baseline v0.2** | **+7,824** | +4,831 | +2,405 | +588 | **0** | **+9,088.3** | **+7.78%** | **+7.78%** | **+0** | **+0** |

### Key Synthesis Takeaways
1. **Zero Dead-Logic Pruning Verified:** The combined flattened delta (`+9,088.3` GE, `+588` FFs) matches the exact sum of the 4 standalone extensions (`+9,086.5` GE, `+586` FFs + `2` reset-sync FFs in wrapper) within `0.02%`, proving 100% of extension logic survived full-chip synthesis.
2. **Datapath-Sharing Optimization Caught in Lab (Ext 4):** An initial prototype of `ext4_stream_codec_lut` duplicated the combinational 4B/5B + 5B/4B + 16×6 LUT + reverse-CAM evaluator across its Bit-Thread fast port and Byte-Engine CSR port (`4,899.4` GE / `+4.19%` die). Refactoring to a single `fast_sel`-muxed zero-cycle codec core cut Ext 4 by **`-1,513.7` GE (`-30.9%`)** down to `3,385.7` GE (`+2.90%` die) with zero loss of functionality and `14` CMOS depth.
3. **Timing Cleanliness:** Because `ext1` sits on input pins before `u_v02`'s 2-FF input synchronizers and `ext3` adds only a 1-stage registered-control mux on registered `fe_uio_out`/`fe_uio_oe`, the combined design preserves baseline v0.2's exact **`35` CMOS / `73` NAND** worst-case depth!

---

## 3. Live RTL Simulation Results (`iverilog -g2005` + `cocotb 2.1.0`)

Reproduce from repository root:
```bash
make -C v02/extensions
```

All **4 / 4 tests PASSED (0 FAIL, 0 SKIP)** against real `RM_IHPSG13_1P_512x16_c2_bm_bist` behavioral SRAM models, real `src/braavos_fifo.v`, and real `v02/rtl/braavos_v02_la_fuzzer.v`:

| # | Test Name | Status | Sim Time | Verified Hardware Behavior & Measured Metrics |
|---|---|---|---|---|
| 1 | `test_ext1_pin_glitch_filter` | **PASS** | 4,161 ns | Verified **0-cycle combinational bypass** on `uio[7]` (60 MHz Turbo) + simultaneous **100% rejection of 26 injected 1-cycle, 2-cycle, and 3-cycle EMI spikes** across live **UART (`0xA5`, Maj-3, exact 2-clk latency)**, **I2C (`0x5A` + ACK, Maj-3 + 3-clk deglitch, exact 4-clk symmetric latency)**, **Manchester (`0xC3`, 3-clk deglitch, exact 3-clk symmetric latency)**, and `ui[2]` (4-clk deglitch), plus saturating `glitch_cnt` and W1C `glitch_sticky`. |
| 2 | `test_ext2_thread_xbar_dma` | **PASS** | 6,080 ns | Proved **exact 1-cycle (16.7 ns) cross-thread routing** (`t_wake`, `t_start`, `t_trap`, and `ACT_WAKE_DMA` hardware kick) across 4 threads. Proved **autonomous 64-word SRAM → TX FIFO burst** (triggered directly by Thread 2 doorbell!) in **65 cycles** (`0.985` words/clk) and **64-word RX FIFO → SRAM burst** in exact **64 cycles (`1.000` word/clk = 960 Mbps internal @ 60 MHz)** against real `braavos_fifo` + real IHP SRAM, plus **100% lossless** 32-word backpressure stress under simultaneous FIFO-full and `sram_gnt` stalls. |
| 3 | `test_ext3_tcam_auto_fuzzer` | **PASS** | 2,994 ns | **Scenario A:** TCAM Rule 0 (CAN SOF) armed exact `28`-cycle delay → inverted CAN CRC bit N (`FMODE_BITFLIP`) for exact **4 cycles** while simultaneously triggering real v0.2 RLE Logic Analyzer (`u_real_la`, SRAM #4: **11 RLE words** capturing exact 4-cycle fault marker + victim CAN error flag). **Scenario B:** Pin-CLC 1 (I2C Addr ACK) + `stretch_sync=1` waited cleanly for SCL=0 before holding open-drain SCL LOW for exact **20 cycles** (`0` HIGH-clock glitches, captured in **5 RLE words**). **Scenario C:** Verified `FMODE_PULSE_SHORTEN` + 2-shot `auto_rearm` campaign. |
| 4 | `test_ext4_stream_codec_lut` | **PASS** | 3,153 ns | Verified **0-cycle** `rev16`, dual `rev8`, `nib_swap`, and `byte_swap` on both Bit-Thread fast port and Byte-Engine CSRs. Exhaustively proved **256 / 256 byte pairs** IEEE 802.3 4B/5B encode → 5B/4B decode round-trip + **all 8 special K-symbols (`J, K, T, R, I, H, Q, S`)** + dual-K `/J/K/` SSD + **all 8 invalid 5B error detections**. Verified user-loaded **16×6-bit DC-balanced 4B/6B LUT** (dual forward encode + 6-bit reverse decode). Proved **PRBS-15** 8-bit parallel ↔ 1-bit Bit-Thread round-trip and **self-synchronizing PRBS-7** auto-lock from mismatched RX seed. |

---

## 4. Detailed Extension Assessments & Tapeout Recommendations

### 1. Extension 2 — `ext2_thread_xbar_dma.v` → **PROMOTE (Priority #1)**
- **Cost:** `1,745.8` GE (`+1.49%` die), `124` FFs, `15` CMOS / `30` NAND depth.
- **Why Promote:** Unlocks two game-changing capabilities for less than 1.5% die area:
  1. **1-cycle hardware thread orchestration:** Eliminates 20–40 cycle Byte-Engine polling between Bit-Threads (`t_wake`, `t_start`, `t_trap`, `DMA kick`).
  2. **Zero-CPU packet streaming:** A single 512-word 1.00 word/clk burst DMA engine bridges the 4-word thread FIFOs to SRAM #3/#4, turning BRAAVOS v0.2 into a true full-frame Ethernet / CAN-FD / USB packet processor without adding any extra SRAM macros!
- **Integration Note:** Hook `sram_req/gnt` into `u_be_sram` (SRAM #3) and `u_la_sram` (SRAM #4) arbiters at lower priority than Host SPI and higher (or round-robin) priority than Byte-Engine; map CSRs at `0x8120..0x8127`.

### 2. Extension 3 — `ext3_tcam_auto_fuzzer.v` → **PROMOTE (Priority #2, In-Place Upgrade)**
- **Cost:** `1,563.8` GE (`+1.34%` die) standalone; **~`1,050` GE (`+0.90%` net)** when replacing the existing software-only glitch fuzzer inside `braavos_v02_la_fuzzer.v`. `114` FFs, `19` CMOS / `39` NAND depth.
- **Why Promote:** Lowest silicon cost of all four extensions and arguably the **single most unique, differentiated silicon capability** on BRAAVOS v0.2. Hardware-autonomous TCAM/CLC-triggered fault injection (multi-pin bit-flip, dominant/recessive stuck, SCL-synchronized open-drain clock stretching, pulse shortening, auto-rearm campaigns) coupled directly to the 60 MHz RLE Logic Analyzer turns a $2 Tiny Tapeout ASIC into an automated automotive/embedded compliance & fault-injection lab instrument.
- **Integration Note:** Expose `tcam_hit_vec[5:0]` from `braavos_v02_pin_fe.v` alongside `clc_fire[3:0]`, replace the baseline `fuzz_*` registers in `braavos_v02_la_fuzzer.v`, and OR `ext3.la_trig_o` into `la_trig_clc`.

### 3. Extension 1 — `ext1_pin_glitch_filter.v` → **PROMOTE (Priority #3, Real-Silicon Hardening)**
- **Cost:** `2,391.3` GE (`+2.05%` die), `185` FFs, `17` CMOS / `33` NAND depth.
- **Why Promote:** Real physical boards suffer from crosstalk, ringing, and slow open-drain rise times that never appear in clean RTL testbenches. Placing per-pin configurable Majority-3 + 2..7-cycle symmetric deglitchers with **zero-cycle bypass** (default on at reset for full backwards compatibility) protects all 13 protocol input pins without touching 60 MHz Turbo pins, while giving users live hardware EMI glitch counters (`glitch_cnt`, `glitch_sticky`).
- **Integration Note:** Place directly after `uio_s2` / `ui_s2[4:0]` double-FF synchronizers in `braavos_v02_top.v` so filtered signals feed both `u_pin_fe` (Crossbar + Pin-CLC + TCAM) and `u_la_fuzz`. CSRs at `0x8110..0x8117`.

### 4. Extension 4 — `ext4_stream_codec_lut.v` → **OPTIONAL (or Promote Trimmed "Lite" Variant)**
- **Cost:** `3,385.7` GE (`+2.90%` die), `163` FFs, `14` CMOS / `30` NAND depth.
- **Why Optional:** Even with all 4 extensions combined, calibrated die utilization is only **`62.79%`** (`+0` CMOS depth), so **all 4 fit comfortably on `ttihp27a` 8×4** if LibreLane P&R closes cleanly! However, Ext 4 costs **~2×** as much silicon as Ext 2 or Ext 3 because the 16×6-bit LUT register bank (`96` FFs) + dual 16:1×6 muxes + 16×6 reverse-CAM decoder + 8-bit unrolled PRBS-15 consume ~2,100 GE.
- **Actionable Recommendation:**
  - **If LibreLane P&R utilization ≤ 65% with clean routing:** Include full **Ext 4** (`62.79%` projected die) for native wire-speed 100BASE-TX / USB-PD / FDDI 4B/5B, custom 4B/6B tables, zero-cycle bit-reversal, and PRBS-7/15 scrambling.
  - **If P&R tightens near 68–70%:** **KILL** the 16×6 programmable reverse-CAM LUT (`~1,800` GE saved) and promote **"Ext 4-Lite"** (~`1,500` GE / `+1.3%` die: zero-cycle bit-reverser + IEEE 4B/5B↔5B/4B + PRBS-7/15).

---

## 5. Recommended Promotion Rollup Budget

| Configuration | Std-Cell GE | Calibrated 8×4 Die (incl. 4 SRAM) | Max Depth (CMOS / NAND) | Headroom to 70% P&R Ceiling |
|---|---:|---:|---:|---:|
| Baseline BRAAVOS v0.2 Hybrid | 43,233.3 | **55.01%** | 35 / 73 | 14.99% |
| **Recommended Core Promo (v0.2 + Ext 2 + Ext 3 + Ext 1)** | ~48,430 *(net)* | **~59.46%** | **35 / 73** | **~10.54%** |
| **Full Lab Bundle (v0.2 + All 4 Extensions)** | **52,321.6** | **62.79%** | **35 / 73** | **7.21%** |

---

## 6. File Inventory (`v02/extensions/`)

| File | Role |
|---|---|
| `v02/extensions/ext1_pin_glitch_filter.v` | Extension 1: 13-pin 60 MHz Majority-3 voter + 2..7-cycle symmetric deglitcher + bypass + EMI telemetry |
| `v02/extensions/ext2_thread_xbar_dma.v` | Extension 2: 4×4 1-cycle thread event/doorbell crossbar + 512-word 1.00 w/clk FIFO↔SRAM burst DMA |
| `v02/extensions/ext3_tcam_auto_fuzzer.v` | Extension 3: TCAM/CLC-triggered autonomous multi-pin compliance fuzzer + synchronized SCL stretch + LA trigger |
| `v02/extensions/ext4_stream_codec_lut.v` | Extension 4: Shared zero-cycle bit-reverser + IEEE 4B/5B↔5B/4B + 16×6 LUT (fwd+rev) + PRBS-7/15 scrambler |
| `v02/extensions/braavos_v02_ext_bundle_top.v` | Combined v0.2 + all 4 extensions synthesis wrapper for apples-to-apples Yosys area & `ltp` benchmarking |
| `v02/extensions/tb_extensions.v` | Cocotb harness wiring Ext 1–4 with real `braavos_fifo`, real IHP SRAM macro, and real `braavos_v02_la_fuzzer` |
| `v02/extensions/test_extensions.py` | 4-test cocotb verification suite (**4 / 4 PASS**) |
| `v02/extensions/Makefile` | `iverilog -g2005` + `cocotb` simulation Makefile |
| `v02/extensions/synth_extensions.ys` | Apples-to-apples Yosys `stat` + `ltp` (NAND & CMOS) benchmark script |
| `v02/extensions/EXTENSIONS_RESULTS.md` | This engineering report and promote/optional/kill decision matrix |
