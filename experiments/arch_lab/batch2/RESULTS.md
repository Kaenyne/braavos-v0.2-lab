# Track 2B (Batch 2): High-Risk / Unconventional BRAAVOS v0.2 Architectures — Lab Results

**Target Silicon**: Tiny Tapeout `ttihp27a` (IHP `sg13cmos5l`, 8×4 tiles ≈ 1.0 mm², ~32K standard cells max, 60 MHz clock, 24 digital pins, 1.2V, 1–3× `RM_IHPSG13_1P_512x16` SRAM macros @ ~4.5% die area each).  
**Baseline Reference**: BRAAVOS v0.1 achieved 53% P&R utilization @ 60 MHz with 1× 512×16 SRAM (byte-engine) + 4× 32×16 latch bit-engine stores (~17–20K cells total).  
**Reproducibility**: Run `python3 /home/antigravity/ttihp-js-asic/experiments/arch_lab/batch2/run_batch2.py` (completes all 3 cycle-accurate simulators × 8 closed-loop protocols + stress probes in ~1.5s; raw data saved to `metrics.json`).

---

## 1. Executive Summary & Head-to-Head Matrix

All three unconventional candidates were modeled at **cycle-accurate 60 MHz granularity** and verified against **independent wire-level protocol decoders** (`protocols_and_decoders.py`) with live closed-loop bus responders (open-drain I2C target with 45-cycle clock stretching, CAN ACK peer + higher-priority arbitration contender, USB LS device ACK responder, ARM SWD target with Hi-Z turnaround contention checks, 1-Wire Overdrive slave, and 10BASE-T Manchester generator).

| Metric | **C4: Barrel-Threaded VLIW (TDM)** | **C5: Micro-CGRA 4×4 (16-Tile)** | **C6: Match-Action TCAM (16 / 32 Rules)** | *BRAAVOS v0.1 (Ref)* |
| :--- | :--- | :--- | :--- | :--- |
| **Protocols Passed (of 8)** | **8 / 8** (100%) | **3 / 8** standalone (**5 / 8** PHY-assisted) | **7 / 8** @ 16r (**8 / 8** @ 24–32r) | *Bit+Byte split* |
| **Max Wire Rate @ 60 MHz** | **30.0 Mbps** (Turbo `[0,0,0,0]`) | **30.0 Mbps** (UART/SPI/Manch) | **30.0 Mbps** (UART/SPI/Manch) | *~10–15 Mbps* |
| **10BASE-T 10 Mbps @ 60 MHz** | **PASS Full-Duplex** (`[0,1,2]` wheel, 0 flushes!) | **PASS Full-Duplex** (10/16 tiles, effortless!) | **PASS Half-Duplex** (5r TX + 4r RX; needs 2 banks for FD) | *Tight* |
| **Multi-Protocol Concurrency** | **Up to 4 concurrent** (programmable TDM) | **1 protocol** (16 tiles barely hold 1 PHY) | **1 protocol** per TCAM bank (single-winner) | *4 concurrent* |
| **Code / Config Footprint** | 9–94 × 32b insns (**36–376 B**/proto) | **604–914 bits** (76–114 B) for fitting PHYs | **660–2,244 bits** (5–17 rules @ 132b/rule) | *32×16b (64 B)/eng* |
| **SRAM Macros (512×16)** | **2×** (512×32 code = 9.0% area) | **0×** (shift-chain config) | **1×** (512×16 DMA buffer = 4.5% area) | *1× (4.5%)* |
| **Est. Logic Cells (8×4)** | **~11.0K cells** (~1,900 flops) | **~10.0K cells** (~1,680 flops/latches) | **~11.2K** (16r) / **~18.5K** (32r) | *~17–20K cells* |
| **Est. Total Die Util.** | **43–48%** (comfortable fit!) | **31–36%** (16t) / **>55%** (32t congested) | **40–45%** (16r) / **62–68%** (32r) | *53% P&R* |
| **60 MHz Timing Risk** | **Low** (4-stage pipeline, ~4–5 ns/stage) | **High** (bitstream-dependent comb LUT depth) | **Med (16r) / High (32r)** (1-cyc CAM+mux) | *Closed @ 60 MHz* |
| **Programming Ergonomics** | **Good** (familiar assembly + wheel config) | **Poor** (needs P&R/LUT synthesizer) | **Very Good** (declarative P4-style rules!) | *Good (PIO-like)* |
| **Overall Verdict** | **BREAKTHROUGH WINNER** | **PHY Accelerator Only (Fail Standalone)** | **Strong Reflex Engine / Weak Multi-Proto** | *Solid baseline* |

---

## 2. Per-Protocol Verification Breakdown (Measured @ 60 MHz)

| Protocol (Closed-Loop Wire Check) | **C4: Barrel-VLIW (TDM)** | **C5: Micro-CGRA (16-Tile)** | **C6: Match-Action TCAM (16r)** |
| :--- | :--- | :--- | :--- |
| **1. UART 8N1** (3 Mbps + 30 Mbps probe) | **PASS** — 19 insns (76B), `[0,1,2,3]`, 0 flushes; **30 Mbps** in `[0,0,0,0]` | **PASS** — 10/16 tiles (728b), 4/4 GBUS; **30 Mbps** in 8/16 tiles | **PASS** — 6/16 rules (792b); **30 Mbps** in 6 rules |
| **2. SPI Mode 0** (15 Mbps full-duplex) | **PASS** — 10 insns (40B), `[0,1,0,2]` (30 MHz T0), 2 flushes | **PASS** — 8/16 tiles (604b), 3/4 GBUS (scales to 30 Mbps) | **PASS** — 5/16 rules (660b) (scales to 30 Mbps) |
| **3. Full I2C** (1 Mbps OD + 45-cyc stretch + ACK) | **PASS** — 28 insns (112B), `[0,1,2,3]`, 0 OD violations | **FAIL** — Needs **20 tiles** (+4 overflow; verified on 5×4 grid, 1348b) | **PASS** — 11/16 rules (1452b); **1 wildcard rule** handles stretch! |
| **4. CAN 2.0A** (1 Mbps, ±5 stuff, CRC-15, live arb loss) | **PASS** — 74 insns (296B), `[0,1,2,3]`, 4 stuff bits, arb loss verified | **PHY\*** — 13/16 tiles (914b) PHY passes w/ host FSM; **standalone needs 22t** | **PASS** — 11/16 rules (1452b); **1 rule** stuffing + **1 rule** arb loss! |
| **5. USB 1.1 LS** (1.5 Mbps, NRZI, 6-1s stuff, CRC-16, SE0, turnaround ACK) | **PASS** — 94 insns (376B), `[0,1,2,3]`, 4 stuff bits, ACK `0xD2` RX | **PHY\*** — 10/16 tiles (728b) TX PHY passes; **standalone TX+RX needs 23t** | **32R\*** — **FAIL @ 16r (needs 17 rules, +1 overflow)**; PASS @ 32r (2244b) |
| **6. 10BASE-T** (10 Mbps Manchester TX & RX, 0 violations) | **PASS FD** — 9 insns (36B) TX + 7 insns RX in **`[0,1,2]`** (0 flushes!) | **PASS FD** — 10/16 tiles (728b), 3/4 GBUS, TX+RX simultaneously! | **PASS HD** — 9/16 rules (5 TX + 4 RX = 1188b), half-duplex only |
| **7. ARM SWD** (Req + Hi-Z TRN + ACK + 32b IDCODE + Par + TRN) | **PASS** — 22 insns (88B), `[0,1,2,3]`, 0 contention, `0x2BA01477` | **FAIL** — Needs **19 tiles** (+3 overflow; verified on 5×4 grid, 1286b) | **PASS** — **16/16 rules** (2112b, hits exact 16-rule ceiling!) |
| **8. 1-Wire Overdrive** (OD PWM: 54µs rst, 12µs pres, W `0x33`, R `0xA5`) | **PASS** — 45 insns (180B), `[0,1,2,3]`, exact µs widths | **FAIL** — Write-only PWM uses 11/16 tiles; **full protocol needs ~26t** | **PASS** — 14/16 rules (1848b) *(requires dynamic 12b `set_t0` action!)* |

---

## 3. Deep-Dive Architectural Findings & Honest Failure Modes

### Candidate 4: Barrel-Threaded VLIW Protocol Core (Programmable-Slot TDM)

**Core Thesis**: Replace 4 duplicated physical bit-engines + 4× 32×16 latch stores with **ONE deeply pipelined 4-stage 32-bit VLIW datapath** (`IF -> ID/RF -> EX/WIRE -> WB`) time-multiplexed across 4 lightweight thread contexts, backed by **ONE shared single-port 512×32 SRAM** (2× IHP 512×16 macros = 128×32b instructions/thread — **8× more code storage per engine than BRAAVOS v0.1** with zero multi-port bloat!).

**Breakthrough Discovery — The 3-Slot Wheel `[0, 1, 2]` Miracle**:
- In balanced 4-slot mode `[0, 1, 2, 3]`, each thread executes every `d = 4` cycles (15 MHz). Our simulation confirmed **zero pipeline hazards and zero branch flushes** across all 4 concurrent threads (`concurrent_4thread_flushes = 0`), **but `[0, 1, 2, 3]` CANNOT run 10BASE-T Ethernet** (verified `FAIL`: 4 cycles/slot > 3-cycle Manchester half-bit -> capped at 7.5 Mbps).
- In **3-slot mode `[0, 1, 2]`**, each thread runs every `d = 3` cycles (20 MHz) = **exact 3.00 cycles per 10BASE-T half-bit!** Crucially, in a 4-stage pipeline (`IF -> ID -> EX -> WB`), a branch resolved in `EX` is only 2 stages behind `IF` — so at `d = 3`, neither `ID` nor `IF` belongs to the same thread! Result: **simultaneous full-duplex 10BASE-T TX (`0xdeadbeef`) + RX (`0xcafe`) at 10 Mbps with ZERO Manchester violations and ZERO pipeline flushes**, while STILL leaving Thread 2 free at 20 MHz!
- In **Turbo mode `[0, 0, 0, 0]`** (`d = 1`, 60 MHz), Thread 0 achieves **30 Mbps UART** and **10 Mbps 10BASE-T** (with 2 spare cycles per half-bit), provided an IF-stage **Zero-Overhead Loop (`ZOL`)** eliminates inner-loop branch flushes (outer branches still pay a real 2-cycle flush penalty: `uart_turbo_flushes = 6` across 3 bytes).

**Honest Risks & Failure Modes**:
1. **Uneven Wheel Slot Jitter**: Programming an uneven wheel like `[0, 0, 1, 2]` (spacing `[1, 3]` for T0) produces deterministic **1-to-3 cycle pulse jitter** (`jitter_uneven_0012 = (1, 3)` cycles vs `(2, 2)` for even `[0, 1, 0, 2]`). The TDM scheduler MUST restrict active high-speed bit-banging threads to evenly spaced wheel patterns (`[0,1,2,3]`, `[0,1,2]`, `[0,1,0,2]`, `[0,0,0,0]`).
2. **Slot-Quantized Wire Timing & RX Edge Latency**: Even with a 60 MHz I/O edge-capture ring and 60 MHz hardware countdown timers, thread actions only commit on assigned TDM slots (`66.7 ns` quantization at `d=4`, `50 ns` at `d=3`). For 1-Wire Overdrive (`1.5 µs = 90 cycles`), 90 quantizes to 92 cycles (still comfortably within the 1–2.5 µs spec), and for asynchronous RX edges (`10BASE-T RX` at `d=3`), ±1.5 cycle phase uncertainty eats half the 3-cycle half-bit eye unless RX uses a 60 MHz timestamp offset or runs in `d=1` Turbo mode.
3. **Code Density vs NOP Padding**: Without a dedicated per-instruction delay field (`dly[2:0]`) like BRAAVOS v0.1, exact-cycle CAN/USB loops used 74–94 instructions when padded with NOPs; adding a compact `dly` field (or hardware fractional bit-pacer) shrinks CAN/USB from ~80 instructions to ~25 instructions while still easily fitting inside the generous 128-instruction/thread SRAM window.
4. **Turbo-Mode Forwarding Complexity**: Supporting `d = 1` (`[0,0,0,0]`) requires EX->EX / WB->EX register bypass muxes (not needed when `d >= 3`). Disallowing `d = 1` and capping at `d = 2` or `d = 3` saves forwarding area while still hitting 15 Mbps SPI and 10 Mbps Full-Duplex 10BASE-T!

**Silicon Budget (`ttihp27a` 8×4)**:
- 2× `512×16` SRAM macros (9.0% die area) + ~11.0K standard cells (~1,900 flops) ≈ **43–48% total utilization** — **smaller than BRAAVOS v0.1 (53%)** with **8× larger program memory per engine** and clean 60 MHz timing closure!

---

### Candidate 5: Micro-CGRA / Spatial Bit-Dataflow Fabric (4×4 = 16 Tiles)

**Core Thesis**: Ditch CPUs/instructions entirely; compile protocols as spatial digital circuits onto a 4×4 grid of 16 tiles (each: 4-LUT + FF + edge/toggle/4-bit counter + N/S/E/W mesh + 4 global buses) requiring **0 SRAM** and only **1,100 config bits (~138 bytes)** for the entire fabric.

**Where It Shines (Genuine Strengths)**:
- **10BASE-T Full-Duplex @ 60 MHz is Effortless**: Simultaneous 10 Mbps Manchester TX + RX compiles into **10 / 16 tiles** (`728 config bits = 91 bytes`, 3/4 GBUS, zero violations), and scales directly to **30 Mbps Manchester** (1 cycle/half-bit) with zero software loops!
- **Ultra-Tiny Footprint**: 8/16 tiles for 15 Mbps full-duplex SPI (`604 bits`), 8–10/16 tiles for 3–30 Mbps UART (`604–728 bits`), **~31–36% die area with 0 SRAM macros**.
- **Strong Spatial PHY Accelerator**: CAN 2.0A PHY (1 Mbps baud + ±5 bit-stuffer + open-drain arbitration collision latch + CRC-15 tap) fits in **13 / 16 tiles** (`914 bits`), and USB 1.1 LS TX PHY (1.5 Mbps + 6-ones stuffer + NRZI + differential J/K/SE0) fits in **10 / 16 tiles** (`728 bits`).

**Brutally Honest Walls & Failure Modes**:
1. **Severe Control-FSM Tile Explosion (`3/8` standalone PASS)**: Multi-phase stateful protocols shatter the 16-tile ceiling:
   - **ARM SWD** needs **19 tiles** (+3 overflow, even after exploiting the lucky `9 % 3 == 0` and `12 % 4 == 0` counter alignments!).
   - **Full I2C** (START/8b/ACK/clock-stretch/STOP) needs **20 tiles** (+4 overflow).
   - **Standalone CAN 2.0A** needs **22 tiles** (+6 overflow); **Standalone USB 1.1 LS (TX+RX)** needs **23 tiles** (+7 overflow).
2. **Multi-Threshold Pulse-Width Anti-Pattern (1-Wire)**: 1-Wire Overdrive requires 6 distinct pulse-width thresholds (`90, 150, 480, 540, 1080, 3240` cycles). Because each tile's 4-bit counter has a single fixed `cmp4`, just Write-0/Write-1 PWM alone burns **11 / 16 tiles**, and the full Reset+Presence+Write+Read protocol needs **~26 tiles (+10 overflow)**.
3. **Global Routing Saturation & 60 MHz Timing Risk**: Every non-trivial protocol saturated **3–4 of 4 global buses**. Worse, chaining combinational LUTs across tiles (e.g., I2C's 5-tile `scl_low -> scl_rel -> timer_en -> div3_tick -> hb_tick` chain) makes 60 MHz timing closure **bitstream-dependent**!
4. **Programming Ergonomics**: Hand-mapping protocols onto strict 2D N/S/E/W adjacency with 4 global buses is brutally error-prone (and during simulation, even subtle comb-vs-FF ordering bugs broke I2C and CAN!). Deploying this for a competition would require building a full **Verilog/FSM -> LUT4 -> 2D Place-and-Route compiler**.

**Verdict**: **Do NOT use as a standalone replacement for bit-engines.** Its only viable role is as an optional tiny **4-to-8 tile spatial line-coder / custom PHY block** fed by a sequential engine.

---

### Candidate 6: Unified Match-Action TCAM/Reflex Fabric + Micro-Action Sequencer

**Core Thesis**: Generalize BRAAVOS's 4-slot reflex table into a P4/switch-ASIC **16-rule single-cycle Priority TCAM** matching a 34-bit key `{state, pins, prev_pins, shift_lo, bit_cnt, timer_cmp[2:0], flags}` and firing a rich 64-bit parallel micro-action vector (pin drive/OE, shift, CRC, DMA to 1× 512×16 SRAM, timer, state update) in **1 cycle @ 60 MHz**.

**Where It Shines (Genuine P4 Elegance)**:
- **7/8 PASS at 16 rules, 8/8 PASS at 24–32 rules** — and the **cleanest, most declarative programming model** of all 3 candidates!
- **Wildcard Ternary Reflexes Collapse Complexity**:
  - **I2C Clock Stretching**: Encoding SCL-high states with `state[4]=1` lets **ONE single TCAM rule** (`state=0x10/0x10, pin_scl=0 -> timer HOLD`) handle clock stretching across ALL SCL-high states (`11 rules total`).
  - **CAN 2.0A Stuffing + Arbitration**: **ONE wildcard rule** handles 5-bit stuffing across Header/Data/CRC (`state & 0x10`), and **ONE sample-point reflex rule** handles live arbitration loss (`11 rules total`).
  - **High-Speed Serial**: SPI Mode 0 = **5 rules**, UART 3–30 Mbps = **6 rules**, 10BASE-T TX = **5 rules**, 10BASE-T RX = **4 rules**.

**Brutally Honest Walls & Failure Modes**:
1. **The 16-Rule Cliff**: Even for minimal single-transaction test vectors, **ARM SWD hits 16/16 rules (100% full)** and **USB 1.1 LS hits 17/16 rules (+1 overflow -> FAIL on strict 16-rule hardware!)**. Real-world multi-command protocols (e.g., I2C controller + target address match + read/write + repeated START, or USB SETUP/IN/OUT/NAK/STALL) easily require **24–40 rules**.
2. **Single-Winner Concurrency Bottleneck**: Because a priority TCAM only fires **one winning rule per clock cycle** on one shared state machine, Candidate 6 **cannot run multiple concurrent protocols** — and cannot even run **full-duplex 10BASE-T TX + RX simultaneously** without splitting into 2 independent TCAM banks!
3. **1-Wire Dynamic Timer Dependency**: 1-Wire only fits in 14 rules because we added a **12-bit dynamic `set_t0` field** to every rule's micro-action vector (costing `16 × 12 = 192` extra config bits). With only 3 static CSR timer comparators (`T0, T1, T2`), 1-Wire **cannot express** its 6–8 distinct microsecond pulse widths and FAILS.
4. **Area & 60 MHz Timing Scaling Wall**: A 16-rule TCAM fits comfortably (~11.2K cells + 1× SRAM ≈ 40–45% area), but expanding to **32 rules** (to fix USB LS and give protocol headroom) jumps to **~18.5K cells (~62–68% area)** and forces a `32 × 34b` ternary compare + `32:1 × 64b` priority action mux into a single 16.67 ns clock cycle — a serious 60 MHz timing-closure risk in IHP 130nm.

---

## 4. Strategic Recommendation for BRAAVOS v0.2

1. **Primary Architecture Winner from Batch 2 → Candidate 4 (Barrel-Threaded VLIW with Programmable TDM Wheel)**:
   - It is the **only Batch 2 candidate that passes 8/8 protocols AND runs up to 4 concurrent protocols** inside a smaller silicon footprint than BRAAVOS v0.1 (**~43–48% area**, 2× 512×16 SRAM, ~11K cells).
   - Its **8× larger program store per thread** (128×32b vs 32×16b) completely eliminates v0.1's painful 32-instruction ceiling for complex protocols (CAN, USB, 1-Wire), while its **Programmable TDM Wheel** (`[0,1,2,3]` balanced, `[0,1,2]` full-duplex 10BASE-T @ 0 flushes, `[0,1,0,2]` asymmetric 30/15/15 MHz) is an unmistakable, competition-winning architectural story for the Jane Street ASIC Competition!
2. **Best Hybrid Idea to Borrow from Candidate 6**:
   - Pair Candidate 4's Barrel-Threaded VLIW core with a **tiny shared 4-to-8-rule Wildcard TCAM Reflex Accelerator** (from Candidate 6) attached to the 60 MHz I/O ring! That gives Candidate 4 **1-cycle 60 MHz reflex responses** (eliminating TDM slot-quantization latency on urgent wire events like CAN arbitration abort, I2C ACK/stretch, and USB edge capture) for only **~2.5K extra cells** — keeping total utilization right around **~52–55%** while combining the best of both worlds!
3. **Reject Candidate 5 (16-tile Micro-CGRA) as Main Engine**:
   - The `3/8` standalone pass rate, severe 1-Wire/I2C/SWD tile explosion (19–26 tiles), 4-GBUS routing congestion, and P&R toolchain burden make a standalone mini-eFPGA too risky for `ttihp27a` tapeout.
