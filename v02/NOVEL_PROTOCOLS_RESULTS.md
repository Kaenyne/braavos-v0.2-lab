# BRAAVOS v0.2 Hybrid — Novel Unanticipated Protocols (#9–#12) & Autonomous Multi-Thread Demos

**Branch:** `wave4/novel-protocols-and-bridge`  
**RTL Under Test:** Unmodified `v02/rtl/*.v` (`tt_um_lucasew0_braavos_v02`, `CHIP_ID = 0xC402`) + behavioral IHP `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM models (4 macros) @ 60 MHz  
**RTL Modifications Required:** **0** (bringing BRAAVOS v0.2's live RTL-verified protocol portfolio from **8 → 12 distinct protocols + 2 autonomous on-chip hardware system demos** with zero hardware edits!)

---

## 1. Executive Summary

To directly answer Jane Street's #1 judging question — *"Can the chip be reprogrammed to support protocols it wasn't designed for? Show us anything else your architecture makes possible that we haven't thought of."* — we built and simulated **4 brand-new unanticipated protocols** (including two explicitly cited in Jane Street's blog: **PS/2** and **JTAG**) plus **2 autonomous multi-thread hardware demos** live against unmodified BRAAVOS v0.2 RTL (`iverilog 12.0` + `cocotb 2.1.0`):

- **Wave 4B Novel Suite (`make -C v02/test novel`):** **6 / 6 PASS (0 FAIL, 0 SKIP)** in **52.95 s** (`10.26 ms` total simulated 60 MHz silicon time).
- **Default Core Suite (`make -C v02/test`):** **6 / 6 PASS (0 FAIL, 0 SKIP)** in **4.90 s** (completely intact).
- **Combined BRAAVOS v0.2 Live RTL Protocol Portfolio:** **12 distinct protocols** (UART, SPI 0–3, I2C, CAN 2.0A, USB 1.1 LS, 10BASE-T Ethernet, ARM SWD, 1-Wire, **WS2812B NeoPixel**, **PS/2 Bidirectional**, **JTAG IEEE 1149.1**, **NEC 38 kHz IR**) **+ 2 autonomous hardware applications** (Zero-Host `UART ↔ SPI` Bridge, On-Chip Auto-Baud & Unknown-Protocol Reverse-Engineering Engine).
- **Formal Wire-Safety Invariants Verified on Every 60 MHz Clock:**
  - **0 power-on pin glitches** across WS2812B DIN, JTAG TCK, and Bridge `SPI_SCLK` / `SPI_CS_N` / `UART_TX`.
  - **0 open-drain `!(uio_oe & uio_out)` violations** across all 252,825 clocks of bidirectional PS/2 operation.
  - **0 bus contention cycles (`uio_contention == 0`)** across JTAG and the autonomous `UART ↔ SPI` bridge.
  - **0 Host SPI transactions** during active operation of both Killer Demo #1 and Killer Demo #2.

---

## 2. Deliverable Inventory

| File | Purpose |
|---|---|
| `v02/examples/novel_protocols.py` | Reusable `BeAsm` Byte-Engine symbolic assembler + assembled `ProtocolBundle` builders for Protocols #9–#12 and Killer Demos #1–#2 |
| `v02/test/test_v02_novel.py` | 6-test live RTL `cocotb` verification suite with independent 60 MHz waveform decoders, behavioral PS/2 keyboard, 16-state IEEE 1149.1 JTAG TAP slave, external SPI Mode-0 responder, and RLE Logic Analyzer reconstruction |
| `v02/test/Makefile` | Added `novel` target (`make -C v02/test novel`) while preserving `default` and `protocols` targets unchanged |
| `v02/NOVEL_PROTOCOLS_RESULTS.md` | This verification report with exact measured timings, latencies, and compression ratios |

Reproduce from repository root:
```bash
make -C v02/test novel
```

---

## 3. Live RTL Simulation Results Matrix

| # | Protocol / Demo | Test Name | Wheel | VLIW Insns (+BE) | Measured Timing / Bitrate | Status | Sim Time | Real Time | Key Verified Behavior |
|---|---|---|---|---|---|:---:|---:|---:|---|
| 9 | **WS2812B NeoPixel** | `test_01_ws2812b_neopixel_800khz` | `[0,1,2]` | **8** | **800.000 kHz** (`T0H=24c/T0L=51c`, `T1H=48c/T1L=27c`, **0.0 ns err**) | **PASS** | 247.69 µs | 1.41 s | 48-bit 2-LED GRB (`0x12,0x34,0x56` ×2) + **56.23 µs** (`3,374` clks > 50 µs) Reset latch; branchless 4-insn bit loop, **0.0 ns jitter** vs ±150 ns spec, 0 glitches |
| 10 | **PS/2 Keyboard** | `test_02_ps2_keyboard_bidirectional` | `[0,1,2,3]` | **27** | **15.0 kHz** device clock (1.00 µs/step; RTS inhibit **111.0 µs**) | **PASS** | 4,213.75 µs | 22.32 s | Device→Host `[0x1C, 0xF0, 0x1C]` (make/break 'A', odd parity OK); Host→Device RTS `0xED` (`111.0 µs >= 100 µs` inhibit, DATA low before CLK release, HW ACK=0, kbd `0xFA` reply); **0 OD violations** |
| 11 | **JTAG IEEE 1149.1** | `test_03_jtag_ieee1149_1_tap` | `[0,1,2,3]` | **80** | **3.75 MHz** shift TCK (74 TCK cycles, 1 thread / 4 wires) | **PASS** | 593.65 µs | 2.95 s | Full 12-state TAP traversal: 32b `IDCODE = 0x1BA00477` read (`0xCAFEBABE` shifted in), 4b `IR: 0x1→0x5`, 16b `USER_DR: 0x1337→0xA55A`, 0 glitches, 0 contention |
| 12 | **NEC IR Remote** | `test_04_nec_ir_38khz_pdm` | `[0,1,2,3]` | **27** | **37.975 kHz** carrier (32.9% duty, 0.07% err) + exact `16T:8T:1T:1T/3T` | **PASS** | 3,427.81 µs | 17.13 s | Simultaneous baseband (`uio[0]`) + 38 kHz modulated IR (`uio[1]`, 49 bursts, **0 carrier leaks**); 32b PDM decoded `addr=0x59 (~0xA6), cmd=0x1C (~0xE3)` |
| D1 | **Autonomous UART↔SPI Bridge** | `test_05_autonomous_uart_spi_bridge` | `[0,1,2,3]` | 9+6+5 = **20** (+9w BE) | **1.500 Mbps** UART ↔ **3.75 MHz** SPI0 (**0.33 µs** RX→CS, **3.42 µs** e2e) | **PASS** | 346.38 µs | 1.92 s | 3 concurrent threads + BE streamed **6/6 bytes** (`>4`-deep FIFO!) with **0 Host SPI ops**: `UART_IN ^ 0x55 → SPI_MOSI → SPI_MISO → UART_TX`, 0 glitches, 0 contention |
| D2 | **Auto-Baud & Unknown-Proto RE** | `test_06_autobaud_and_unknown_protocol_re` | `[0,1,2,3]` | **9** (+26w BE) | **115,200** (`521c`, -0.03%) & **921,600** (`65c`, +0.16%) — 8× span! | **PASS** | 1,426.80 µs | 7.21 s | Same unmodified binary auto-measured both unknown rates via Pin-CLC0/1 + 24b `TCAP`, wrote `T0_DIV` (`15` & `1`), started T0, decoded `b'BRV2'` & `b'JST!'`; RLE LA **755.4×** & **102.4×** compression |
| **Total** | **4 New Protocols + 2 Demos** | **6 / 6 PASS** | — | Max 80 / 128 per thread | 15.0 kHz – 3.75 MHz | **6/6 PASS** | **10,256.07 µs** | **52.95 s** | **0 FAIL, 0 SKIP, 0 RTL changes** |

---

## 4. Architectural Highlights & Engineering Insights

1. **Zero-Error Asymmetric PWM via Programmable 3-Slot Wheel (`WS2812B`):**  
   Because `GCD(24, 51, 48, 27, 75) = 3`, selecting the 3-slot TDM wheel `[0, 1, 2]` gives an exact `50.0 ns` (3-clock) slot quantum. Splitting each WS2812B bit into three fixed-length phases — 8 slots `TX_C1` (0.40 µs), 8 slots `TX_TSR` (0.40 µs), and 9 slots `TX_C0` (0.45 µs) — synthesizes both `0` (`0.40 / 0.85 µs`) and `1` (`0.80 / 0.45 µs`) with **0 branches, 0.0 ns timing error**, and only **8 VLIW instructions**.

2. **Hardware Open-Drain + Stall-Safe Control Flow (`PS/2`):**  
   Setting `od_mask = 0x3` in `T_LANECFG` enforces `!(uio_oe & uio_out)` in hardware on both `DATA` and `CLK` across every 60 MHz cycle (`0` violations across `252,825` clocks). Note that `FLOW_RPT` evaluates loop-back in the **IF** stage, so device-clocked `FLOW_WAIT` loops use EX-evaluated `FLOW_JNZ_Y` (`27` instructions total) to remain 100% stall-safe at arbitrary external clock speeds.

3. **4-Wire Full-Duplex JTAG on a Single Hardware Thread (`IEEE 1149.1`):**  
   All four JTAG signals map cleanly onto Thread 0's four lanes (`L0=TDI`, `L1=TCK` side-set, `L2=TDO` input via `RX_SAMP_L2`, `L3=TMS` side-set), shifting `TDI` and sampling `TDO` at **3.75 MHz** while traversing all 12 core TAP states with zero power-on TCK glitches.

4. **0-Cycle Internal Loopback for Simultaneous Dual-Lane IR Carrier Modulation (`NEC IR`):**  
   Thread 0 routes its own lane 0 (`TX_TSR`) through internal `uo[0]` (`fe_uo_proto[0]`) back into `lane_in[0]` with **0-cycle latency**, freeing lanes 1 and 2 to drive both the baseband NEC envelope (`uio[0]`) and a real **37.975 kHz (32.9% duty)** IR carrier (`uio[1]`) from a single 27-instruction thread with zero carrier leakage into spaces.

5. **True Zero-Host Multi-Protocol Bridging (`Killer Demo #1`):**  
   Three hardware threads (UART RX @ 1.500 Mbps, SPI Mode-0 @ 3.75 MHz, UART TX @ 1.500 Mbps) run concurrently on `[0, 1, 2, 3]` while the 60 MHz Byte-Engine handles event-driven `WAITEV` routing and payload transformation (`^ 0x55`) in **20 clocks (0.33 µs)** from UART stop bit to SPI `CS_N` assertion and **205 clocks (3.42 µs)** end-to-end — faster than a single 1.5 Mbps UART byte (`400` clocks), enabling indefinite streaming beyond the 4-deep FIFOs with **0 Host SPI operations**.

6. **Self-Configuring Silicon (`Killer Demo #2`):**  
   Combining 60 MHz Pin-CLC edge detectors (`CLC0` falling, `CLC1` rising), 24-bit hardware timestamp capture (`TCAP`), the 60 MHz RLE Logic Analyzer (SRAM #4), and the Byte-Engine's direct CSR write access (`OUT T0_DIV`, `OUT G_CTRL`) allows the chip to measure an unknown baud rate on-the-fly (`521` clks @ 115.2k, `65` clks @ 921.6k), compute its own divider (`15` vs `1`), start its own UART RX thread at the exact stop-bit boundary, decode the remaining unknown payload immediately, and archive a **102×–755× lossless RLE waveform** of the unknown bus — all with the **exact same unmodified binary** and zero host intervention.
