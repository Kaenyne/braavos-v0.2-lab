# BRAAVOS v0.1 Safety-Net Bugfix Report (Track 1)

**Branch:** `track1/v0.1-bugfixes`
**Modified RTL:** [`src/braavos_bit_engine.v`](file:///home/antigravity/worktrees/track1-v01-bugfixes/src/braavos_bit_engine.v)
**Verification Suite:** [`experiments/pain_test/test_fixes.py`](file:///home/antigravity/worktrees/track1-v01-bugfixes/experiments/pain_test/test_fixes.py) (`make fixes`) + baseline [`test/test.py`](file:///home/antigravity/worktrees/track1-v01-bugfixes/test/test.py) (`make`)
**Software / CSR Compatibility:** 100% backward compatible (no CSR map or `sw/braavos/regs.py` breaking changes required)

---

## 1. Root Causes & Implemented Fixes

### Bug A — Bit-Stuffing TX & RX Replay Duration (`OP_OUT` / `OP_IN`)
- **Root Cause:** On `is_stuff`, `OP_OUT` and `OP_IN` held `pc_n = pc` with `dly_n = dly`, skipping all other instructions in multi-instruction bit loops (e.g., `jmp`, `in`+`jmp`) and truncating stuffed bits to 50% (2-tick loop) or 33.3% (3-tick CAN arb loop) width, causing permanent RX phase slip and silent frame corruption.
- **Fix:** Added lightweight automatic bit-period measurement per engine:
  - Widened `dly_cnt` from 3 bits to 4 bits (`reg [3:0]`, supporting up to 16 ticks/bit, covering `dly=7` + multi-instruction loops).
  - Added 4-bit saturating tick-gap counters (`tx_gap`, `rx_gap`), 4-bit latched stuff delays (`tx_sdly`, `rx_sdly`), and 1-bit tracking flags (`tx_seen`/`tx_has_dly`, `rx_seen`/`rx_has_dly`).
  - Between consecutive non-stalled `OP_OUT` (TSR) or `OP_IN` (decoded) bit completions, `tx_gap`/`rx_gap` measures the exact inter-bit tick gap (`dly + loop_overhead`). When `is_stuff` triggers, the replayed instruction sets `dly_n = tx_sdly_n` / `rx_sdly_n` so the stuffed bit occupies the **exact same full bit duration** as normal data bits automatically across 1-tick `.wrap`, 2-tick `out/in+jmp`, 3-tick `out+in+jmp`, and `[dly]` loops.
  - Non-loop stalls (`OP_WAIT`, `OP_CTL PULL/PUSH/CLR/MODE`, and `autopull` empty-FIFO stalls) clear `tx_seen`/`rx_seen` so idle waits never corrupt the measured loop period.

### Bug B — Differential Manchester Phase-0 Missing Complement Drive
- **Root Cause:** In `OP_OUT`, `if (cfg_ss[2]) lane_n[a_lane ^ 2'd1] = ~lane_n[a_lane];` was only present in the `phase == 1'b1` branch, leaving the paired lane stuck at the previous bit's value (`l0 == l1` common-mode violation on bit 0 and every repeated consecutive bit).
- **Fix:** Added `if (cfg_ss[2]) lane_n[a_lane ^ 2'd1] = ~lane_n[a_lane];` in the `tx_code == CODE_MAN && phase == 1'b0` branch immediately after assigning `lane_n[a_lane]`.

### Bug C — DPLL & `resync` Divider Reload
- **Root Cause:** On `resync || (dpll_en && edge)`, the divider reloaded the full `div_i` period instead of half a period (`div_i >> 1`). On 1-tick/bit loops this landed samples on the 100% bit boundary and completely starved ticks on fast clocks (-6.25%); on 2-tick/half-bit Manchester RX (`in l0 dec [1]`) the second tick sat on the bit boundary and starved `dly_cnt` on 1-clock-early half-bits.
- **Fix:** Computed `wire [15:0] div_half = (div_i[15:1] == 15'd0) ? 16'd1 : {1'b0, div_i[15:1]};` and reloaded `div_cnt <= div_half; frac_acc <= 8'd0;` on `resync` / `dpll_en` edges.
  - 1-tick/bit loops (`div=16`) now lock at exact mid-bit (`+8 clks = 50%`) and track ±6.25% drift with zero starvation.
  - 2-tick/bit loops (`div=8`) place Tick 1 (`IN`) at `+4 clks (25%)` and Tick 2 (`JMP`/`dly`) at `+12 clks (75%)`, giving symmetric 25% guard bands on both sides of wire edges — eliminating `dly_cnt` starvation at ±6.25% drift while keeping all 3 baseline UART tests passing.

---

## 2. Verification Results (Icarus Verilog 12.0 + cocotb 2.1.0)

### 2.1 Baseline Regression Suite (`test/make`) — **8 / 8 PASS**
- `test_id_and_stores`: **PASS**
- `test_uart_loopback`: **PASS**
- `test_crc_feed`: **PASS**
- `test_crc_tap`: **PASS**
- `test_i2c_target_reflex_ack`: **PASS**
- `test_spi_controller_mode0`: **PASS**
- `test_dual_plane_echo`: **PASS**
- `test_crc_read_after_last_bit`: **PASS**
- **Summary:** `TESTS=8 PASS=8 FAIL=0 SKIP=0` (1,489,719.18 ns sim time, 9.36 s wall time)

### 2.2 Bugfix Verification Suite (`experiments/pain_test/make fixes`) — **6 / 6 PASS**

| Test | Scenario | Before (v0.1 Buggy) | After (Patched RTL) | Status |
|---|---|---|---|---|
| **Fix A1** | CAN 5-bit TX (`0x03F2`, 2-tick `out+jmp`, 16 clks/bit) | Stuff bits = 8 clks (50.0%) | Stuff bits = **16 clks (100.0%)**, exact pulse match | **PASS** |
| **Fix A1** | CAN 5-bit TX (`0x03F2`, 3-tick arb `out+in+jmp`, 24 clks/bit) | Stuff bits = 8 clks (33.3%) | Stuff bits = **24 clks (100.0%)**, exact pulse match | **PASS** |
| **Fix A1** | CAN 5-bit TX (`0x03F2`, `out [1]+jmp`, 24 clks/bit) | Stuff bits = 16 clks (66.7%) | Stuff bits = **24 clks (100.0%)**, exact pulse match | **PASS** |
| **Fix A2** | USB NRZI 6-ones TX (`0x3F7E`, 2-tick `out+jmp`, 16 clks/bit) | Stuff pulses = 8 clks (50.0%) | Stuff pulses = **16 clks (100.0%)**, `[(0,112),(1,16),(0,112),(1,16),(0,16)]` | **PASS** |
| **Fix A3** | CAN RX destuff (`0x03F2`, 2-tick, `dpll=False` & `True`) | `0x03E9` corrupted (offsets `8->0->8`) | **`0x03F2`**, `err=False`, constant offsets `[4]*18` | **PASS** |
| **Fix A3** | USB NRZI RX destuff (`0x3F7E`, 2-tick, `dpll=False` & `True`) | `0x7F7E` corrupted (offsets `8->0->8`) | **`0x3F7E`**, `err=False`, constant offsets `[4]*18` | **PASS** |
| **Fix A4** | 1-tick `.wrap` CAN TX + live eng0→eng1 CAN loopback | N/A (loopback corrupted) | 1-tick pulses exact (`8 clks`); loopback **`0x03F2`**, `err=False` | **PASS** |
| **Fix B** | Differential Manchester TX (`[0x3C, 0xAA]`, IEEE 802.3 & Thomas) | Phase 0: 10/16 OK, **6/16 FAIL** | **Phase 0: 16/16 OK**, **Phase 1: 16/16 OK** (both polarities) | **PASS** |
| **Fix C1** | `resync` 1-tick/bit (`div=16`, `0x55`) | First sample at `+16` (100% edge) | First sample at **`+8` (50.0% mid-bit)**, offsets `[8]*8`, `got=0x55` | **PASS** |
| **Fix C2** | DPLL 1-tick/bit NRZ (`div=16`, 15 / 16 / 17 clks = ±6.25%) | `fast_15`: **0/8 starved!** | **8/8 samples** at `+8` clks, `got=0x55` across **15, 16, and 17 clks** | **PASS** |
| **Fix C3a** | DPLL 1-tick/half-bit Manchester RX (`div=16`, `0xA5`, 15/16/17 clks) | `nom_16`: `0xB5` (`err=True`), `fast_15`: starved | **`0xA5`**, `err=False`, `rxf=1` across **15, 16, and 17 clks** | **PASS** |
| **Fix C3b** | DPLL 2-tick/half-bit Manchester RX (`in l0 dec [1]`, `div=8`, `0xA5`, 15/16/17 clks) | `fast_15`: `err=True`, `rxf=0` (starved) | **`0xA5`**, `err=False`, `rxf=1` across **15, 16, and 17 clks** | **PASS** |

- **Summary:** `TESTS=6 PASS=6 FAIL=0 SKIP=0` (2,717,734.07 ns sim time, 22.84 s wall time)

---

## 3. Yosys Synthesis Impact (`synth -top tt_um_lucasew0_braavos`)

| Metric | Baseline (v0.1) | Patched (Track 1) | Delta |
|---|---:|---:|---:|
| Top-level cells (`tt_um_lucasew0_braavos`) | 29,631 | 30,619 | **+988 (+3.33%)** |
| Per-engine cells (`braavos_bit_engine` + 2× FIFO) | 3,740 | 3,987 | **+247 (+6.60%)** |
| Top-level flip-flops | 2,883 | 2,967 | **+84 (+21/engine)** |
| Latches (`$_DLATCH_N_` + `$_DLATCH_P_`) | 2,240 (192 + 2,048) | 2,240 (192 + 2,048) | **0 (zero unintended latches)** |
| SRAM macros (`RM_IHPSG13_1P_512x16_c2_bm_bist`) | 1 | 1 | 0 |
| Yosys warnings / errors | 0 | 0 | 0 |

All new logic consists of 4-bit counters/muxes and a 15-bit shift-right/zero-check off the 16-bit shift/reflex/CRC/SRAM critical paths, preserving 60 MHz timing friendliness.
