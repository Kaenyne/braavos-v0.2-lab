# BRAAVOS v0.1 Live Pain-Test Results (Track 1)

**Target:** `tt_um_lucasew0_braavos` (BRAAVOS v0.1 RTL in `src/*.v`)
**Toolchain:** Icarus Verilog 12.0 + cocotb 2.1.0 (`iverilog` + `vvp`)
**Suite:** `experiments/pain_test/` (`Makefile`, `test_pain.py`, `audit_isa.py`)

---

## 0. Baseline Regression Verification

Running `make` in `test/` passes all existing baseline tests (**8/8 PASS**, 9.35 s real time, 1,489,852.52 ns sim time):
- `test_id_and_stores`, `test_uart_loopback`, `test_crc_feed`, `test_crc_tap`, `test_i2c_target_reflex_ack`, `test_spi_controller_mode0`, `test_dual_plane_echo`, `test_crc_read_after_last_bit`.

Note: None of the 8 baseline tests exercise bit-stuffing, NRZI, Manchester coding, differential pair (`cfg_ss[2]`), DPLL (`dpll_en`), or `STORE_WORDS=32` limits.

---

## 1. Executive Summary of Confirmed RTL Bugs & ISA Walls

| Test | Protocol / Feature | Measured Empirical Outcome | Severity | RTL Root Cause |
|---|---|---|---|---|
| **A1** | CAN 5-bit TX stuffing | 2-tick loop (`div=8`, 16 clks/bit): stuff bits = **8 clks (50.0% width)**.<br>3-tick arb loop (`out+in+jmp`, 24 clks/bit): stuff bits = **8 clks (33.3% width)**. | **BUG (Fatal)** | `braavos_bit_engine.v:368-373`: on `is_stuff`, `pc_n` stays at `pc`, skipping `in`/`jmp` in the bit loop. |
| **A2** | USB NRZI 6-ones TX stuffing | 2-tick loop (`div=8`, 16 clks/bit): both stuff pulses = **8 clks (50.0% width)** vs 16-clk normal bits. | **BUG (Fatal)** | Same `OP_OUT` replay skip (`braavos_bit_engine.v:368-373`). |
| **A3** | CAN & USB RX destuffing (uniform 16-clk wire bits) | Sample point jumps **8 -> 0 clks** (-0.5 bit) on stuff #1 and **-1.0 bit** on stuff #2.<br>CAN: `0x03F2 -> 0x03E9` (`err=False`).<br>USB: `0x3F7E -> 0x7F7E` (`err=False`).<br>Identical silent corruption with `dpll=0` and `dpll=1`. | **BUG (Fatal)** | `braavos_bit_engine.v:413-435`: on `is_stuff`, `accept=0` replays `OP_IN` next tick, skipping `jmp` (-1 tick/stuff bit). |
| **B** | Differential Manchester (`cfg_ss[2]=1` + `CODE_MAN`) | `[0x3C, 0xAA]` (16 bits):<br>**Phase 0: 10/16 OK, 6/16 FAIL (`l0 == l1` common-mode!)**<br>**Phase 1: 16/16 OK, 0/16 FAIL** | **BUG (Fatal)** | `braavos_bit_engine.v:355-365`: `if (cfg_ss[2]) lane_n[a_lane ^ 1] = ~lane_n[a_lane]` is only in the `else` (phase 1) branch; missing in phase 0! |
| **C** | DPLL & `resync` divider reload | 1-tick/bit (`div=16`): `resync` lands first sample at **+16 clks (100% boundary)**, not +8 clks (50%).<br>With `dpll=1` on 15-clk bits (-6.25%): **0/8 bits sampled (complete tick starvation!)**.<br>2-tick/half Manchester RX (`in l0 dec [1]`, `div=8`, `dpll=1`): nominal 16 clks decodes `0xA5` (`err=0`), but 15-clk half-bits (-1 clk) trigger **`err=True`, `rxf_level=0`** (dly tick starved). | **BUG (Fatal)** | `braavos_bit_engine.v:537-538`: reloads `div_cnt <= div_i` (full period) instead of `div_i >> 1` (half period). Only accidentally works for 2-tick/bit loops. |
| **D** | 10BASE-T Ethernet (10 Mbps @ 60 MHz) | `.wrap` (`div=3`): **10.000 Mbps**, **50.0%/50.0% duty** (3/3 clks), **but stalls forever** when FIFO empties (`pc=0`, `run=1`, no TP_IDL/EOF).<br>`jmp x--` (`div=3`): **6.667 Mbps**, **33.3%/66.7% duty** (3/6 clks).<br>`jmp x--` (`div=2`): **10.000 Mbps**, **33.3%/66.7% duty** (2/4 clks).<br>`out [1] + jmp` (`div=1`): **12.000 Mbps**, **40.0%/60.0% duty** (2/3 clks). | **ARCH WALL** | `CODE_MAN` replays phase 0 for `1+dly` ticks, then phase 1 takes `1+dly` plus `jmp` (+1 tick). No `(div, dly)` yields 10 Mbps + 50% duty + frame termination. |
| **E** | Assembler & ISA wall audit (`STORE_WORDS=32`) | **4 of 5 protocols overflow 32 words:**<br>Full I2C Controller: **59/32** (+27)<br>CAN 2.0A TX: **43/32** (+11)<br>USB 1.1 LS Device: **34/32** (+2)<br>ARM SWD Host: **40/32** (+8)<br>1-Wire Controller: **29/32** (FITS, but no timeout/PW capture) | **ISA WALL** | 32-word per-engine store, no dynamic `oe` instruction, no `WAIT` timeout/multi-condition, no inter-engine trigger, no TSR bit dispatch. |

---

## 2. Detailed Empirical Evidence

### Test A — Bit-Stuffing TX & RX Timing Bug (`test_a1`, `test_a2`, `test_a3`)

**Mechanism (`src/braavos_bit_engine.v:368-373, 408-435`):**
Both `OP_OUT` (TX stuffing) and `OP_IN` (RX destuffing) handle stuff bits by holding `pc_n = pc` so the same instruction replays on the next tick. In any multi-instruction bit loop (such as `out l0 tsr` + `jmp x-- bit`, or CAN arbitration `out` + `in` + `jmp`), replaying the single `OUT`/`IN` instruction skips the other instructions in the loop, shortening the stuff bit from `N_loop * div` clocks to `1 * div` clocks!

- **Test A1 — CAN 5-bit TX stuffing (`word = 0x03F2` MSB-first = `00000 0 11111 1 0010`, `div = 8`):**
  - **2-tick/bit loop (`out` + `jmp`, nominal bit = 16 clks):**
    - Expected pulses `(level, clks)`: `[(0,80), (1,16), (0,16), (1,80), (0,16), (1,16), (0,32), (1,16), (0,16)]`
    - Measured pulses `(level, clks)`: `[(0,80), (1,8), (0,16), (1,80), (0,8), (1,16), (0,32), (1,16), (0,16)]`
    - Stuff bit #1 (`1`) = **8 clks (50.0%)**; Stuff bit #2 (`0`) = **8 clks (50.0%)**.
  - **3-tick/bit CAN arbitration loop (`out` + `in` + `jmp`, nominal bit = 24 clks):**
    - Measured pulses `(level, clks)`: `[(0,120), (1,8), (0,24), (1,120), (0,8), (1,24), (0,48), (1,24), (0,24)]`
    - Stuff bit #1 (`1`) = **8 clks (33.3%)**; Stuff bit #2 (`0`) = **8 clks (33.3%)**.

- **Test A2 — USB NRZI 6-ones TX stuffing (`word = 0x3F7E` LSB-first = `0, 111111, 0, 111111, 0, 0`, `div = 8`):**
  - 2-tick/bit loop (nominal bit = 16 clks):
    - Measured pulses `(level, clks)`: `[(0,112), (1,8), (0,112), (1,8), (0,16)]`
    - Both stuff `0` transitions produce **8-clock HIGH pulses (50.0%)** instead of 16 clocks.

- **Test A3 — CAN & USB RX destuffing on spec-compliant uniform 16-clk wire bitstreams (`div = 8`, 2-tick/bit loop):**
  - **CAN RX (`want = 0x03F2`):**
    - `dpll=False`: `got = 0x03E9` (**corrupted**, `err=False` — silent!), sample offsets in 16-clk bit:
      `[8, 8, 8, 8, 8, 8 (stuff#1), 0, 0, 0, 0, 0, 0, 0 (stuff#2), 8, 8, 8, 8, 8]`
      - Events 0..5 sample at center (`+8 clks`). After stuff#1 (`rel_clk=88`), next `IN` fires at `rel_clk=96` (`offset=0`, bit boundary!). After stuff#2 (`rel_clk=192`, wire bit 12), next `IN` fires at `rel_clk=200` (**double-sampling wire bit 12!**) — permanent 1-bit shift!
    - `dpll=True`: **identical failure** (`got = 0x03E9`, `err=False`, exact same offsets `[8×6, 0×7, 8×5]`) — DPLL cannot recover because `IN` locks onto the edge boundary (`offset=0`).
  - **USB NRZI RX (`want = 0x3F7E`, preceded by 16-clk SYNC fall):**
    - `dpll=False`: `got = 0x7F7E` (**corrupted**, `err=False`), sample offsets:
      `[8, 8, 8, 8, 8, 8, 8, 8 (stuff#1), 0, 0, 0, 0, 0, 0, 0, 0 (stuff#2), 8, 8]`
    - `dpll=True`: **identical failure** (`got = 0x7F7E`, `err=False`, exact same offsets `[8×8, 0×8, 8×2]`).

---

### Test B — Differential Manchester Phase-0 Bug (`test_b_diff_manchester_phase0_bug`)

**Mechanism (`src/braavos_bit_engine.v:355-366`):**
In `OP_OUT`, `if (cfg_ss[2]) lane_n[a_lane ^ 2'd1] = ~lane_n[a_lane];` appears **only** in the `else` branch (`phase == 1'b1`). On `phase == 1'b0`, `lane_n[a_lane]` updates to the first Manchester half-bit while `lane_n[a_lane ^ 1]` retains its previous value from the prior bit's phase 1 (or reset `1`).

**Measured on `[0x3C, 0xAA]` (`00111100 10101010`, IEEE 802.3, `div = 8`, `.wrap` tight loop, `uo[0]=l0`, `uo[1]=l1`):**
- **Phase 1:** **16 / 16 bits OK** (`l1 == ~l0` always holds).
- **Phase 0:** **10 / 16 OK, 6 / 16 FAIL (`l0 == l1` common-mode drive for the entire 50% first half-bit!)**:
  - Fails on bit 0 (`d=0`: `l0=1, l1=1` vs reset `l1=1`), and on **100% of repeated consecutive bits** (`b[i] == b[i-1]`):
    - Bit 0 (`0`): `ph0=(1,1)` **FAIL**, `ph1=(0,1)` OK
    - Bit 1 (`0`, repeat): `ph0=(1,1)` **FAIL**, `ph1=(0,1)` OK
    - Bit 2 (`1`, flip): `ph0=(0,1)` OK (incidental), `ph1=(1,0)` OK
    - Bit 3 (`1`, repeat): `ph0=(0,0)` **FAIL**, `ph1=(1,0)` OK
    - Bit 4 (`1`, repeat): `ph0=(0,0)` **FAIL**, `ph1=(1,0)` OK
    - Bit 5 (`1`, repeat): `ph0=(0,0)` **FAIL**, `ph1=(1,0)` OK
    - Bit 6 (`0`, flip): `ph0=(1,0)` OK (incidental), `ph1=(0,1)` OK
    - Bit 7 (`0`, repeat): `ph0=(1,1)` **FAIL**, `ph1=(0,1)` OK
    - Bits 8..15 (`0xAA = 10101010`, all alternating): `ph0` passes incidentally only because `~b[i-1] == ~(~b[i])` when `b[i] != b[i-1]`.

---

### Test C — DPLL / `resync` Divider Reload Behavior (`test_c_dpll_resync_behavior`)

**Mechanism (`src/braavos_bit_engine.v:537-538`):**
```verilog
else if (resync || (dpll_en && (lin[dpll_lane] != lane_d[dpll_lane]))) begin
  div_cnt <= div_i; frac_acc <= 8'd0;
end
```
Contrary to `docs/architecture.md` ("re-phases the divider so the next tick lands half a period later"), RTL reloads the **full** `div_i`, not `div_i >> 1`.

- **C1 — `resync` on 1-tick/bit RX loop (`div = 16`, bit = 16 clks, alternating `01010101`):**
  - First `IN` after falling edge lands at **+16 clks (100% of bit = exact bit boundary)** instead of +8 clks (50% mid-bit).
  - Measured `offsets_since_edge` for 8 bits: `[0, 0, 0, 0, 0, 0, 0, 16]`.
- **C2 — `dpll=True` on 1-tick/bit RX loop (`div = 16`, alternating `01010101`):**
  - Nominal 16-clk bits: 7/8 samples during active edges, all at `offset = 0 clks` (exact transition edge!).
  - Fast 15-clk bits (-6.25% period): **0 / 8 samples fired (`tick` completely starved!)** — every wire edge arrives 1 clock before `div_cnt` reaches 1 and resets `div_cnt <= 16`.
  - Slow 17-clk bits (+6.25% period): 7/8 samples at `offset = 16 clks` (94.1% into the 17-clk bit, only 1 clock before the next edge).
- **C3 — `dpll=True` on Manchester RX (`byte = 0xA5`, IEEE 802.3):**
  - **C3a — 1-tick/half-bit (`.wrap` `in l0 dec`, `div = 16`):**
    - Nominal 16-clk half-bits: samples at edge boundaries (`offsets = [0, 16, 0, 16, 0, 16, 0, 0]`), decodes wrong byte **`0xB5`** (want `0xA5`) with **`err=True`**.
    - Fast 15-clk half-bits: only 7 total half-bit samples across 16 half-bits (`rxf_level=0`, starved!).
  - **C3b — 2-tick/half-bit (`.wrap` `in l0 dec [1]`, `div = 8`, half-bit = 16 clks):**
    - Nominal 16-clk half-bits: samples at `[8, 8, 24, 8, 24, 8, 24, 8]` (exact 50% half-bit centers!), decodes **`0xA5`** cleanly (`err=False`).
    - **1-clock early half-bits (`15 clks`, +6.7% fast):** mid-bit edge resets `div_cnt <= 8` before the second tick clears `dly_cnt`, causing `dly_cnt` starvation -> sample offsets drift to `[8, 16, 8, 24, 16, 8, 8, 24]` -> **`err=True`, `rxf_level=0` (frame lost!)**.

---

### Test D — 10BASE-T Ethernet 10 Mbps @ 60 MHz (`test_d_10baset_ethernet_60mhz`)

At 60 MHz, 10BASE-T requires 100 ns/bit = **6 clocks/bit** = **3 clocks/half-bit (50%/50% duty)** plus clean differential output and TP_IDL frame termination.

| Configuration | `div` | Phase 0 (clks) | Phase 1 (clks) | Total (clks/bit) | Bitrate @ 60 MHz | Duty Cycle | Clean Frame Termination? |
|---|---:|---:|---:|---:|---:|---:|---|
| `.wrap` tight (`out l0 tsr crc`) | 3 | **3** | **3** | **6** | **10.000 Mbps** | **50.0% / 50.0%** | **NO** — stalls forever on empty FIFO (`pc=0`, `run=1`, 187-clk flat tail, no TP_IDL) |
| `jmp x--` (`out` + `jmp`) | 3 | 3 | 6 | 9 | **6.667 Mbps** | **33.3% / 66.7%** | Yes (`halt` + `set l0=1`) |
| `jmp x--` (`out` + `jmp`) | 2 | 2 | 4 | 6 | **10.000 Mbps** | **33.3% / 66.7%** | Yes (violates IEEE 802.3 ±5 ns / ±10% half-bit symmetry: 16.7 ns skew!) |
| `out [1]` + `jmp x--` | 1 | 2 | 3 | 5 | **12.000 Mbps** | **40.0% / 60.0%** | Yes |

Because `OP_OUT` applies `dly` identically to phase 0 and phase 1 (`braavos_bit_engine.v:360,367`) while `jmp x--` adds +1 tick exclusively after phase 1, phase 0 is always `1+dly` ticks and phase 1 is `2+dly` ticks — **mathematically impossible to get 50/50% duty with any `jmp` loop**, and impossible to terminate cleanly (or avoid the Test B differential phase-0 bug!) with `.wrap`.

---

### Test E — Assembler & ISA Wall Audit (`audit_isa.py` / `test_e_isa_wall_audit`)

All 5 realistic protocol programs were syntax-validated through `braavos.bitasm.assemble()` (validating every instruction encoding) and checked against `STORE_WORDS = 32`:

| Protocol | Instructions | vs 32-Word Store | `bitasm.assemble()` Result | Primary Concrete ISA / RTL Blockers |
|---|---:|---|---|---|
| **Full I2C Controller** (START/RepSTART/STOP/W/R/Stretch) | **59** | **OVERFLOW (+27)** | `AsmError` | 32-word store overflow; no `WAIT` timeout / multi-condition `WAIT` (cannot watch SCL + STOP/RepSTART simultaneously in target); no TSR bit inspection/dispatch; no inter-engine trigger. |
| **CAN 2.0A Transceiver** (Arb + Stuff + CRC-15 + ACK + EOF) | **43** | **OVERFLOW (+11)** | `AsmError` | 32-word overflow (TX-only!); Test A stuff-bit replay breaks 2-tick & 3-tick arb loops; static `tx_thr` CSR cannot switch 13b/6b/8b/15b field widths mid-frame; `out l0 0/1` bypasses stuff run tracker; no `coll`/`err` in `be_events`. |
| **USB 1.1 LS Device** (NRZI + 6-ones + SE0 + Turnaround) | **34** | **OVERFLOW (+2)** | `AsmError` | 32-word overflow; **no dynamic `oe` instruction** (`lane_oe` is static CSR `E_LANECFG` when `od=0`, blocking push-pull D+/D- turnaround); no multi-lane SE0 check (`l0==0 && l1==0`); Test A stuffing bug; Test C DPLL bug. |
| **ARM SWD Host** (Header + Trn + ACK + Trn + 32b R/W) | **40** | **OVERFLOW (+8)** | `AsmError` | 32-word overflow; **no dynamic `oe` instruction** (cannot release/re-drive push-pull SWDIO on 1-SWCLK `Trn` cycle); no `jmp` side-set/delay (asymmetric 33%/67% SWCLK); no TSR RnW bit branch. |
| **1-Wire Controller** (Reset + Presence + Write + Read) | **29** | **FITS (-3)** | `OK (29 words)` | Controller polling fits, but Target/Slave mode and robust bus-short/presence timing blocked: no `WAIT` timeout (hangs on absent bus), no pulse-width capture counter, `dly` max 7 ticks forces spin-loop for 480 µs reset. |

---

## 3. Reproducibility

```bash
cd /home/antigravity/ttihp-js-asic/experiments/pain_test
make audit   # Standalone Python ISA & store-limit audit
make         # Full cocotb + iverilog RTL pain-test suite (7/7 PASS, ~13 s)
```
Raw machine-readable measurements are written to `experiments/pain_test/pain_results.json`.
