# BRAAVOS v0.2 Novel Architecture Lab — Batch 1 (Track 2A) Results

**Target Silicon:** Tiny Tapeout `ttihp27a` (IHP SG13CMOS5L, 8×4 tiles ≈ 1.0 mm², ~32K std cells max, 60 MHz clock, 24 digital pins, 1–3× `RM_IHPSG13_1P_512x16` SRAM macros @ ~4.5% die area each).  
**Verification Method:** Cycle-accurate 60 MHz Python behavioral simulators verified strictly against **independent 60 MHz physical waveform decoders** (`wire_bus.py`) that inspect ONLY the simulated pin traces (`bus.trace`, `bus.oe_trace`) — never internal engine state. Formal open-drain (`!(oe & out)`) and half-duplex bus contention (`!(host_oe & peer_oe)`) assertions are checked on every clock cycle.

Reproduce all results:
```bash
cd /home/antigravity/ttihp-js-asic/experiments/arch_lab/batch1
python3 run_batch1.py
```

---

## 1. Executive Comparison Across All 3 Candidates

| Metric | C1: VLIW-DSP + Pin-CLC | C2: SRAM-FSM (Factored, lat=1 / lat=2) | C2 Raw Unfactored FSM | C3: XMOS Timestamp + 2nd-SRAM LA/Fuzzer |
|---|---|---|---|---|
| **Protocols Passed (of 8)** | **8 / 8** | **8 / 8** (lat=1 & lat=2) | **1 / 8** (7/8 explode 512 SRAM) | **8 / 8** |
| **Hardcoded Line Coding?** | Light `run_cnt`/NRZI (0 Manchester) | **ZERO** (100% SRAM table driven!) | ZERO | Light `run_cnt`/NRZI (0 Manchester) |
| **Peak NRZ Wire Rate @ 60 MHz** | **60.0 Mbps** (1 clk/bit) | **60.0 Mbps** (lat=1) / **30.0 Mbps** (lat=2) | N/A | **30.0 Mbps** (2 clks/bit loop) |
| **Peak Manchester Rate @ 60 MHz** | **30.0 Mbps** (1 clk/half-bit) | **30.0 Mbps** (lat=1) / **15.0 Mbps** (lat=2) | N/A | **15.0 Mbps** (2 clks/half-bit) |
| **Verified SPI Full-Duplex SCK** | **15.0 Mbps** (30 Mbps TX-only) | **15.0 Mbps** (lat=1 & lat=2) | 15.0 Mbps | **10.0 Mbps** (3 clks/half-bit) |
| **Avg Protocol Footprint** | **14.4 words** (460 bits) | **47.0 entries** (1,504 bits; 11.8 states) | >25,000 entries | **21.8 words** (522 bits) |
| **Total LOC (All 8 Protocols)** | **132 LOC** (most concise) | **171 LOC** (CAN/USB = 41–42 LOC each) | Unwritable | **182 LOC** (1-Wire cleanest!) |
| **SRAM Macros Used (512×16)** | 1 (Byte-Engine/Buffer = 4.5%) | 3 (2× FSM table + 1× BE = 13.5%) | >>100 macros | 2 (1× BE + 1× LA/Fuzzer = 9.0%) |
| **Est. 8×4 Silicon Area (Util)** | ~54% (2 eng) / ~67% (3 eng) | ~39% (1 eng) / ~43% (2 eng muxed) | Impossible | ~59% (2 eng) / ~71% (3 eng) |
| **Signature Superpower** | 1-tick VLIW + 1-cycle Pin-CLC traps | Pure Non-CPU P4/Mealy wire engine | — | Zero delay loops + 60 MHz LA & Fuzzer |

---

## 2. Per-Protocol Measured Results (All 8 Protocols @ 60 MHz)

All 8 protocols from the benchmark suite were executed end-to-end against independent cycle-accurate peers (SPI slave, I2C target with 25-cycle SCL clock stretch, CAN arbitration competitor + ACK node, USB LS device ACK responder, ARM SWD target returning `0x2BA01477`, 1-Wire DS18B20-timing slave) and checked by independent waveform decoders:

| Protocol | Test Verification Criteria | C1: VLIW + Pin-CLC | C2: SRAM-FSM (512×32) | C3: XMOS + 2nd-SRAM LA |
|---|---|---|---|---|
| **1. UART (8N1)** | TX `[0x55, 0xA3]` @ 1 Mbps + peak stress | **PASS** — 5w (160b), 7 LOC, peak 60 Mbps | **PASS** — 5st / 20w (640b), 8 LOC | **PASS** — 11w (264b), 13 LOC, LA=17w (75.6× RLE) |
| **2. SPI Full-Duplex** | Mode-0 simultaneous MOSI `[0xA5,0x3C]` + MISO `[0x5A,0xC3]` | **PASS** — 5w (160b), 7 LOC @ 15 Mbps | **PASS** — 4st / 16w (512b), 6 LOC | **PASS** — 12w (288b), 14 LOC @ 10 Mbps, LA=45w |
| **3. Full I2C (OD)** | START, `0x50`+W, ACK, **25-cyc SCL stretch**, `0x5A`, ACK, STOP, 0 OD violations | **PASS** — 16w (512b), 18 LOC, **CLC0 STOP @ cyc 742** | **PASS** — 12st / 48w (1536b), 17 LOC | **PASS** — 24w (576b), 26 LOC, LA=55w (16.8× RLE) |
| **4. CAN 2.0A** | ID `0x123`, data `[0x00,0xFF]` (5 stuff bits), CRC-15 `0x63E6`, ACK, **Arb Win + Arb Loss** | **PASS** — 13w (416b), 16 LOC | **PASS** — 19st / 76w (2432b), 41 LOC (**0 hardcoded stuffer!**) | **PASS** — 22w (528b), 25 LOC, LA=29w (137.5× RLE) |
| **5. USB 1.1 LS** | 1.5 Mbps (40 clk/b) NRZI + 6-ones stuff (`[0xFF,0x7F]`, 4 stuff bits) + CRC-16 + SE0 + **Turnaround + RX ACK `0xD2`** | **PASS** — 18w (576b), 20 LOC (**CLC2 SE0 1-cyc trap!**) | **PASS** — 19st / 76w (2432b), 42 LOC (**0 hardcoded NRZI/stuff!**) | **PASS** — 24w (576b), 26 LOC (**`SELECT_IN_AT`**), LA=38w (77.6×) |
| **6. 10BASE-T Ethernet** | 10 Mbps Manchester @ 60 MHz (**3 clks/half-bit**), Preamble+SFD+`DEADBEEF`+CRC-32 `0x7C9CA35A` | **PASS** — 12w (384b), 14 LOC (**0 hardcoded Manchester**, peak 30 Mbps!) | **PASS** — 8st / 32w (1024b), 20 LOC (lat=1 & lat=2 both pass!) | **PASS** — 19w (456b), 21 LOC (2-entry timed queue!), LA=119w (4.7×) |
| **7. ARM SWD** | 8b Req `0xA5` + **1-cyc Hi-Z Turnaround** (0 contention) + ACK `001` + 32b `0x2BA01477` + Parity | **PASS** — 19w (608b), 21 LOC | **PASS** — 14st / 56w (1792b), 18 LOC | **PASS** — 31w (744b), 33 LOC, LA=112w |
| **8. 1-Wire (60 MHz)** | Real 60 MHz timing: 480 µs Reset + 120 µs Presence + Write `0xCC` + Read `0x5A`, 0 OD violations | **PASS** — 27w (864b), 29 LOC (div=60 + RPT) | **PASS** — 13st / 52w (1664b), 19 LOC (4-preset timer chaining) | **PASS** — 22w (528b), 24 LOC (**0 delay loops**, LA=495w = **244.9× RLE!**) |

---

## 3. Deep-Dive Architectural Analysis & Brutally Honest Failure Modes

### Candidate 1: VLIW-DSP Bit-Engine + 4× Pin-CLC (`sim_c1_vliw_clc.py`)

**What Worked Exceptionally Well:**
- **True 1-tick parallelism:** Fusing `{tx_op, rx_op, oe_ctrl, sideset, crc_op, RPT/flow}` into a 32-bit VLIW word eliminated nearly all control-flow bubbles. 10BASE-T 10 Mbps Manchester runs at **3 clocks/half-bit (and up to 30 Mbps @ 1 clock/half-bit!)** in just **12 VLIW instructions** with **zero dedicated Manchester encoder hardware**, by tapping CRC-32 on the 1st half-bit (`TSR_PEEK`) and fusing `TSR_INV_SHIFT + LOAD_TSR + RPT(32)` into the final payload half-bit.
- **Zero-overhead `RPT` + multi-instruction stuff replay:** Adding a 1-bit `stuff_active` flag to the RPT engine lets a 2-instruction CAN ID loop (`drive bit` + `mid-bit SAMPLE_ARB`) check arbitration **even on dynamically inserted stuff bits** without breaking `rpt_cnt` or introducing phase slip.
- **Pin-CLC (~450 cells = 1.4% die) is pure gold:** CLC0 detected `I2C_STOP` in **1 clock cycle (16.7 ns)** at cycle 742, and CLC2 detected sustained `USB_SE0` to fire a **1-cycle hardware trap** cleanly aborting the RX NRZI loop on EOP.

**Honest Failure Modes & Risks:**
1. **32-bit latch/register-file area scales steeply:** A 64×32-bit latch store is 2,048 latches (~2.5K cells) *per engine*. Three engines cost ~7.5K cells in instruction storage alone; 4 engines would blow past safe 8×4 routing density (>80%). Sweet spot is **2–3 engines** (or backing a 32×32 zero-wait cache from an SRAM overlay).
2. **Round-trip pad latency at 60 MHz caps naive Mode-0 SPI RX:** During simulation we proved that at `div=1` (30 MHz SCK = 1 clock high / 1 clock low), standard Mode-0 rising-edge sampling misses the slave's MISO update by 1 cycle due to 1-clock I/O turn-around! Standard Mode-0 full-duplex tops out at **15 Mbps (`div=2`)** unless delayed-edge MISO sampling is used.
3. **VLIW timing alignment subtlety:** Standalone `RPT`/`CTL` setup instructions consume 1 tick; programmers must fuse phase transitions into active bit words (or use half-bit ticks) to avoid mid-frame phase slips on tight protocols like CAN/USB/10BASE-T.
4. **Still has light run-length/NRZI logic (~80 cells/engine):** Not 100% "zero line-coder" like Candidate 2, though Manchester is completely eliminated.

---

### Candidate 2: SRAM-Backed Programmable FSM / P4-Style Stream Engine (`sim_c2_sram_fsm.py`)

**Brutally Honest Verdict on State-Space Explosion:**

An **unfactored pure Mealy FSM** in a 512-entry SRAM **catastrophically FAILS 7 out of 8 protocols**:

| Protocol | Unfactored Pure-FSM Entries | vs. 512-Entry SRAM | Why It Explodes |
|---|---:|---|---|
| UART (8N1, 1 Mbps) | 1,200 | **2.3× OVER** | 60 clks/bit unrolls into 600 sequential states without a hold timer |
| SPI Full-Duplex (16b) | 512 | **Barely fits** | Only fixed 16-bit transfers at low divider; variable length explodes |
| Full I2C (2B + stretch) | 2,400 | **4.7× OVER** | Bit count × clock phase × period |
| CAN 2.0A (stuff + arb + CRC) | 2,560 *(153K w/o tmr)* | **5.0× OVER** | `frame_pos(64) × last_bit(2) × stuff_run(5) × inputs(4)` EVEN WITH timer |
| USB 1.1 LS (NRZI + stuff + RX) | 2,688 *(107K w/o tmr)* | **5.3× OVER** | `bit_pos(56) × NRZI(2) × ones_run(6) × inputs(4)` EVEN WITH timer |
| 10BASE-T Ethernet (4B frame) | 1,056 | **2.1× OVER** | Real 1500B MTU unrolls to >72,000 states without `cnt` |
| ARM SWD (45-clk txn) | 900 | **1.8× OVER** | Unrolls 45 clock phases without bit counter |
| 1-Wire (60 MHz timing) | **182,400** | **356× OVER!** | 480 µs reset pulse alone = 28,800 cycles @ 60 MHz |

**What Makes It Work — Orthogonal P4-Style Factoring:**
Adding four tiny protocol-agnostic datapath blocks (**zero hardcoded NRZI, zero hardcoded Manchester, zero hardcoded bit-stuffing!**) collapses every protocol well inside a single **512×32-bit SRAM** (2× IHP `512×16` macros = 9.0% area):
1. **Per-state 2-bit Event Mux (`next_mux`, 3 bits):** Only 2 condition bits index SRAM per state → 4 entries/state → **128 full Mealy states** in 512 entries.
2. **8-bit down-counter `cnt`** (4 presets `C0..C3`) → eliminates frame-position unrolling.
3. **4-bit generic auxiliary counter `run`** (`run_limit` comparator) → eliminates stuff-length unrolling while the SRAM table itself implements CAN 5-bit or USB 6-ones stuffing!
4. **16-bit hold timer `tmr`** (4 presets `T0..T3`) → gates SRAM stepping for exact cycle delays without burning states.

With this factoring, **all 8 protocols pass** using only **4 to 19 states (16 to 76 entries out of 512 = 3%–15% of SRAM!)**, even for full CAN 2.0A (5-bit stuffing + live arbitration + CRC-15) and USB 1.1 LS (NRZI + 6-ones stuffing + SE0 + turnaround + RX ACK)!

**Bonus Discovery — Time-Multiplexed 2-Engine `lat=2` Mode:**
Because `sram_latency = 2` (2 clocks/transition) **still passes 8/8 protocols** (including 10BASE-T TX at 3 clocks/half-bit = 2 clks SRAM + 1 clk timer hold!), **two independent Stream-FSM engines can ping-pong share a SINGLE 512×32 SRAM pair** (even/odd clocks, 30 Mtransitions/sec each), keeping total chip SRAM to 3 macros (13.5% area) and logic utilization under 45%!

**Honest Failure Modes & Risks (Even WITH Factoring):**
1. **State-duplication tax & painful hand-programming:** Because there is no dedicated `last_bit` or `NRZI` state flip-flop, every stuffed/NRZI phase duplicates into `L0/L1` or `J/K` state pairs. CAN 2.0A and USB 1.1 LS each blew up to **41–42 transition rules** (2.1–2.6× more code than VLIW) and are very error-prone to author by hand without a P4-to-SRAM compiler.
2. **2-bit event bottleneck forces multi-state splits:** Protocols needing 3–5 simultaneous flags (CAN arbitration needs `{run_hit, tx_bit, cnt_z, pin0}`) must split each bit into 2 sequential micro-states (`CK` + `NX`), halving max CAN/USB wire speed (30 Mbps @ `lat=1`, 15 Mbps @ `lat=2`) and blocking 10BASE-T *RX* at `lat=2` (cannot run 2 micro-states inside a 3-clock half-bit!).
3. **Rigid 4-preset timer friction on 1-Wire:** 1-Wire requires ~10 distinct pulse widths spanning 180–28,800 clocks (160:1 ratio), forcing awkward chaining of 4 presets (`8 × 60 µs = 480 µs`, `60 + 6 = 66 µs`).
4. **SRAM timing closure risk at `lat=1`:** Using `SRAM.Q` directly as the state register (`SRAM clk→Q + 8:1 mux + routing + SRAM addr setup ≈ 9–11 ns`) is tight at 60 MHz (16.67 ns period) under worst-case SG13CMOS5L corners; `lat=2` is much safer for signoff.
5. **Requires 2× SRAM macros for 32-bit width:** A single `512×16` macro cannot fit simultaneous `{next_state, next_mux, pin, clk, shift, cnt, run, tmr, crc}`; folding into 2×16-bit fetches doubles latency and breaks 10BASE-T.

---

### Candidate 3: XMOS-Style Timestamped Event Engine + 2nd-SRAM LA / Glitch Fuzzer (`sim_c3_xmos_la.py`)

**What Worked Exceptionally Well:**
- **Zero manual delay loops:** 1-Wire (`480 µs` reset, `70 µs` wait, `6 µs`/`60 µs` write, `3 µs`/`12 µs` read) reads like a hardware specification (`OUT_AT(0, step_t=480*us)`) with zero divider hacks and zero cumulative timing drift.
- **2-entry timed output compare buffer passes 10BASE-T @ 10 Mbps (and up to 15 Mbps!):** Even though the Manchester loop takes 3 instructions/bit (`OUT_PEEK_AT + OUT_INV_AT + JCOND`), the 2-entry hardware compare queue absorbs loop overhead and emits jitter-free 3-clock half-bits (3 clocks compute < 6 clocks wire time).
- **XMOS `SELECT_IN_AT` is super clean:** USB RX cleanly waits on `(SE0 → abort) OR (TIMER == T → sample NRZI)` in 1 instruction.
- **2nd-SRAM (`512×16`, 4.5% area) RLE Logic Analyzer + Deterministic Glitch Fuzzer is a standout winner:**
  - **Lossless 60 MHz RLE capture:** Verified **100% bit-for-bit cycle-exact reconstruction** across all 8 protocols! Compression ratios ranged from **4.72× (10BASE-T, 119w)** to **75.6× (UART, 17w)**, **77.6× (USB LS, 38w)**, **137.5× (CAN 2.0A, 29w)**, and **244.9× (1-Wire, 495w capturing 121,230 cycles = 2.02 ms @ 16.7 ns resolution!)**.
  - **Deterministic Glitch Fuzzer:** All 3 fault-injection campaigns passed:
    1. `CAN_CRC_flip`: injected 1-bit flip at cycle 2600 → independent decoder caught CRC-15 mismatch.
    2. `CAN_stuff_fault`: forced dominant low for 360 cycles → independent decoder caught CAN stuff violation.
    3. `I2C_stretch_inject`: injected 30-cycle SCL low glitch at cycle 120 → I2C controller recovered seamlessly with zero data corruption.

**Honest Failure Modes & Risks (Caught Live in Simulation!):**
1. **16-bit 60 MHz Timer Signed Wrap Trap (Real Bug Caught in Sim!):** At 60 MHz, a 16-bit signed wrap comparator has a maximum safe lookahead of **$2^{15} / 60\text{ MHz} = 546.1\ \mu\text{s}$**. On 1-Wire, queuing `Reset (480 µs)` + `Presence Wait (70 µs)` = **550 µs (33,000 clocks > 32,768)** triggered a false wrap-around on `IN_AT` (3.9 µs past the boundary!), requiring either an explicit `WAIT_DRAIN` barrier or widening the shared `TIMER` to **20–24 bits** (~150 extra cells → 17.5–280 ms range).
2. **Lower peak throughput:** Without VLIW zero-overhead `RPT`, feeding the timed queue takes 2–3 clocks/bit, capping peak rates to **30 Mbps NRZ / 15 Mbps Manchester / 10 Mbps full-duplex SPI** (half of Candidate 1).
3. **8-bit RLE run-length near-overflow on slow buses:** On 1-Wire (121K cycles), an 8-bit `run_len` (max 255 clocks/word) used **495 / 512 words** because the 480 µs Reset alone took 113 continuation words! Adding a **4-channel / 12-bit RLE mode** (`4095 clks/word`) shrinks 1-Wire capture from 495w down to ~50w (>2,400× compression).
4. **Higher per-port cell cost:** Each timed port requires 16–24-bit comparators and a 2-entry `{t, val, oe}` queue (~0.6–0.8K cells), making 3+ engines heavier than C1/C2.

---

## 4. Grounded 8×4 Silicon Area & SRAM Budget (`ttihp27a`, ~32K Cells Max)

Calibrated against BRAAVOS v0.1 post-P&R numbers (`docs/architecture.md`: 1.0 mm² die, `RM_IHPSG13_1P_512x16` = 45K µm² = 4.5% area, 2,048 latches ≈ 2.5K cells, v0.1 total = 53% util with 1 SRAM):

| Subsystem | C1: VLIW + Pin-CLC (3 eng) | C2: SRAM-FSM (2 eng muxed) | C3: XMOS + LA/Fuzzer (2 eng) | Recommended Hybrid (2× VLIW + CLC + LA/Fuzzer) |
|---|---:|---:|---:|---:|
| Host SPI, CSR, Crossbar, FIFOs, 2× CRC | 4.1K cells | 4.1K cells | 4.1K cells | 4.1K cells |
| Byte-Engine Core + 1× `512×16` SRAM | 2.5K + 4.5% | 2.5K + 4.5% | 2.5K + 4.5% | 2.5K + 4.5% |
| Wire Engines (logic + local stores) | 12.9K (3× 64×32b) | 2.8K + 9.0% (2 SRAM) | 8.4K (2× 64×24b + Timer) | 8.6K (2× 64×32b VLIW) |
| Pin-CLC (4× LUT4 + 1-cyc Trap) | 0.45K | — | — | **0.45K** |
| 2nd-SRAM RLE LA + Glitch Fuzzer | — | — | 0.9K + 4.5% (1 SRAM) | **0.9K + 4.5% (1 SRAM)** |
| **Total Std Cells / SRAM Macros** | **~20.0K / 1 SRAM** | **~9.4K / 3 SRAM** | **~15.9K / 2 SRAM** | **~16.6K / 2 SRAM** |
| **Est. 8×4 Die Utilization** | **~67%** | **~43%** | **~59%** | **~61%** (ideal P&R margin!) |

---

## 5. Key Recommendation for BRAAVOS v0.2

1. **Best Primary Engine — Candidate 1 (32-bit VLIW-DSP + 4× Pin-CLC):** Delivers the highest wire speed (**60 Mbps NRZ / 30 Mbps Manchester**), shortest protocol code (**5–27 words**, **132 LOC** across all 8 protocols), zero hardcoded Manchester, and **1-cycle Pin-CLC hardware traps** for just 450 cells (1.4% die).
2. **Must-Keep Killer Peripheral — Candidate 3's 2nd-SRAM RLE Logic Analyzer + Deterministic Glitch Fuzzer:** At only **+4.5% SRAM + ~900 cells**, it turns BRAAVOS into a self-observing, cycle-accurate 60 MHz protocol analyzer AND hardware fault-injection fuzzer (recommend adding selectable 4-ch/12-bit RLE mode for >2,000× compression on slow buses, and a 24-bit shared timestamp counter if XMOS-style `OUT_AT` / `WAIT_EDGE` timestamp capture is also folded in!).
3. **Candidate 2 (Factored Non-CPU SRAM-FSM) Lesson:** Proves that a pure Non-CPU SRAM-table wire engine **does** work for all 8 protocols (including CAN stuffing + USB NRZI + 10BASE-T) with **zero hardcoded line coders** once `cnt/run/tmr/mux_sel` are factored out — and uses the least standard-cell logic (~43% die for 2 time-multiplexed engines on 3 SRAMs) — making it an intriguing **novelty option** if paired with a high-level Python/P4-to-SRAM table compiler, though VLIW+CLC beats it decisively on programming ergonomics and peak wire speed.
