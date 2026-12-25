# BRAAVOS v0.2 Hybrid — Full 8-Protocol Closed-Loop RTL Suite & RP2350 Loader Results

**Branch:** `wave3/v02-full-protocols`  
**RTL Under Test:** `v02/rtl/*.v` (`tt_um_lucasew0_braavos_v02`, `CHIP_ID = 0xC402`) + real behavioral IHP `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM models (4 macros) @ 60 MHz  
**RTL Modifications Required:** **0** (all 8 closed-loop protocols + RP2350 host loader passed against unmodified `v02/rtl/*.v`; original 6/6 core suite also passes unchanged)

---

## 1. Executive Summary

All **8 target protocols** and the **RP2350 MicroPython Host SPI Loader** were implemented as clean, reusable builders and verified end-to-end against live Verilog RTL (`iverilog 12.0` + `cocotb 2.1.0` + real IHP SRAM models):

- **8-Protocol Closed-Loop RTL Suite (`make -C v02/test protocols`):** **9 / 9 PASS (0 FAIL, 0 SKIP)** in **29.79 s** (7.84 ms total simulated 60 MHz silicon time).
- **Original Core Verification Suite (`make -C v02/test`):** **6 / 6 PASS (0 FAIL, 0 SKIP)** in **4.53 s** (1.57 ms simulated time).
- **RP2350 Loader Unit Tests (`pytest -v v02/sw/test_rp2350_loader.py`):** **16 / 16 PASS** in **0.04 s** (plus live bit-for-bit RTL verification against `braavos_host_spi.v` in `test_09`).
- **Formal Wire-Safety Invariants Verified on Every 60 MHz Clock:**
  - **0 power-on CS_N / SCLK / UART TX glitches** (enforced by pre-loading `T_LANECFG` idle state before enabling `G_PINSEL`).
  - **0 open-drain `!(uio_oe & uio_out)` violations** across I2C, CAN 2.0A, and 1-Wire (hardware-enforced per lane in `braavos_v02_barrel_core.v`).
  - **0 half-duplex bus contention cycles** (`uio_contention == 0`) across SPI, USB 1.1 Low-Speed, and ARM SWD (both Host→Target and Target→Host turnarounds).

---

## 2. Deliverable Inventory

| File | Purpose |
|---|---|
| `v02/examples/__init__.py`, `v02/examples/protocols.py` | Clean, well-commented, assembled 32-bit VLIW protocol library + TDM wheel, Pin-CLC, TCAM, CRC, and Byte-Engine builders for all 8 protocols |
| `v02/test/test_v02_protocols.py` | 9-test closed-loop RTL simulation suite (all 8 protocols + RP2350 loader bit-exact RTL check) with independent 60 MHz waveform decoders & external peers |
| `v02/test/Makefile` | Added `protocols` target (`make -C v02/test protocols`) while preserving default `make -C v02/test` (6/6) |
| `v02/sw/rp2350_loader.py` | Standalone, dependency-free RP2350 MicroPython (`machine.SPI`/`Pin`) & CPython host SPI loader (`CHIP_ID`, `512×32` dual-SRAM, SRAM #3 BE, TDM/CLC/TCAM/CRC/Fuzzer, RLE LA → sigrok CSV) |
| `v02/sw/test_rp2350_loader.py` | 16-test `pytest` unit test suite verifying exact `0x02`/`0x03` SPI byte frames, glitch-free load ordering, single-word FIFO pops, RLE decode, and sigrok CSV export |

---

## 3. Protocol Library & Live RTL Simulation Matrix

Reproduce from repository root:
```bash
make -C v02/test protocols
make -C v02/test
pytest -v v02/sw/test_rp2350_loader.py
```

| # | Protocol | Test Name | Wheel | VLIW Insns (+BE) | Measured Bitrate / Timing | Status | Sim Time | Real Time | Key Verified Behavior |
|---|---|---|---|---|---|:---:|---:|---:|---|
| 1 | **UART (FD)** | `test_01_uart_full_duplex` | `[0,1,2,3]` | 5 TX + 9 RX = **14** | **115,384.6 baud** (+0.16%, 520 cyc/b) & **1.500 Mbps** (40 cyc/b) | **PASS** | 771.08 µs | 3.04 s | Full-duplex TX+RX at both 115200 (`0x55,0xA3,0xC9` / `0x3C,0xF0,0x17`) and 1.5 Mbps (`0xDE,0xAD,0xBE,0xEF` / `0xCA,0xFE,0x12,0x34`), 0 power-on glitches |
| 2 | **SPI Modes 0–3** | `test_02_spi_all_4_modes_zero_glitch` | `[0,1,2,3]` | **6** (each mode) | **3.75 MHz** SCLK (16 cyc/b) | **PASS** | 672.39 µs | 3.08 s | All 4 CPOL/CPHA modes full-duplex multi-byte (`0xA5,0x3C,0x96` ↔ `0x5A,0xC3,0x69`), **strictly 0 power-on CS_N / SCLK glitches**, 0 contention |
| 3 | **Full I2C** | `test_03_i2c_full_controller_target_tcam_clc_stretch` | `[0,1,2,3]` | 19 Ctrl + 11 Tgt = **30** | **375.0 kHz** Fast-Mode (160 cyc/b) | **PASS** | 873.70 µs | 3.13 s | On-chip Controller + Target on shared OD bus: **0 OD violations**, START, `[0x5A,0xA5,0x3C]`, **1-cyc (16.7 ns) TCAM ACK** on all 3 bytes (`[1,1,1]`), **120-cyc (2.0 µs) clock stretch**, NACK abort, **1-cyc Pin-CLC0 STOP trap** |
| 4 | **CAN 2.0A** | `test_04_can20a_stuffing_crc15_arb_and_tcam_kill` | `[0,1,2,3]` | 76 TX + 30 RX = **106** (+8w BE) | **1.000 Mbps** exact **60.0 cyc/b** (0 jitter) | **PASS** | 1,684.93 µs | 6.64 s | Uniform 60-cyc width across 47 stuffed bits (**5 stuff bits**, both `00000→1` & `11111→0`), **0 OD violations**, live BE HW **CRC-15 = `0x6A9F`**, simultaneous RX de-stuff + **CRC1 syndrome = `0x0000`**, peer ACK=0, **1-cyc (16.7 ns) TCAM Arb-Loss Kill + T0 Trap** |
| 5 | **USB 1.1 LS** | `test_05_usb11_ls_nrzi_stuff_crc16_se0_turnaround_ack` | `[0,1,2,3]` | 42 PHY + 23 Feed = **65** (+7w BE) | **1.500 Mbps** exact **40.0 cyc/b** | **PASS** | 632.82 µs | 2.40 s | NRZI + **3× 6-ones stuff bits** (`SYNC=0x80, PID=0xC3, DATA=0xFF7E`), live BE HW **CRC-16 = `0x9F3F`**, exact **80-cyc (2-bit) SE0**, **0-contention dynamic `OE_DIFF_HIZ` turnaround**, RX ACK (`0x1B2A`), **1-cyc Pin-CLC0 SE0 trap** |
| 6 | **10BASE-T FD** | `test_06_10baset_ethernet_full_duplex` | `[0,1,2]` | 4 TX + 4 RX = **8** | **10.000 Mbps** (3 cyc/half-bit) | **PASS** | 287.06 µs | 0.87 s | Simultaneous 64-bit TX & RX: **384/384 active cycles with `l1 == ~l0` on BOTH phases**, dual live HW **CRC-32** (`TX=0xFF9DD08B`, `RX=0x653B3110`, both match `zlib.crc32`), clean EOF |
| 7 | **ARM SWD** | `test_07_arm_swd_full_dpidr_read` | `[0,1,2,3]` | **27** | **7.5 / 5.0 MHz** SWCLK (TX / RX) | **PASS** | 269.39 µs | 0.78 s | Full ADIv5 DPIDR read: req `0xA5`, **0 contention on both turnarounds**, 3-bit `ACK=001` (OK), 32-bit `IDCODE=0x2BA01477`, even parity `0` |
| 8 | **1-Wire** | `test_08_onewire_real_60mhz_24bit_timer` | `[0,1,2,3]` | **24** | **1.000 µs/step** (**14.29 kbps**, 70 µs slot) | **PASS** | 2,355.72 µs | 9.01 s | Real 60 MHz pulse widths: **480.00 µs (28,800 cyc) Reset**, Presence OK, Write `0xCC` (**W0=60.0 µs / W1=6.0 µs**), Read `0x5A`, **0 OD violations**, 24-bit timer reached **126,160 cyc (2,102.7 µs, `TMR_HI=1`)** proving zero 546 µs / 1092 µs wrap |
| 9 | **RP2350 Loader** | `test_09_rp2350_loader_rtl_bit_exact` | `[0,1,2,3]` | 6 (SPI0) + 4w BE | Host SPI Mode 0 (`ui[7:5]`/`uo[7]`) | **PASS** | 289.11 µs | 0.84 s | Exact `rp2350_loader.py` byte frames verified against `braavos_host_spi.v`: `CHIP_ID=0xC402`, `512×32` + SRAM #3 readback, live RLE LA capture (1,089 cyc in 23 words = **47.3×**), sigrok CSV verified (8 SCLK edges) |
| **Total** | **8 Protocols + Loader** | **9 / 9 PASS** | — | Max 76 / 128 per thread | 14.3 kbps – 10.00 Mbps | **9/9 PASS** | **7,836.19 µs** | **29.79 s** | **0 FAIL, 0 SKIP, 0 RTL bugs** |

---

## 4. Engineering Insights from Closed-Loop Verification

1. **Zero Power-On Pin Glitches (`T_LANECFG` before `G_PINSEL`):** Because `braavos_v02_barrel_core.v` immediately latches `t_out`/`t_oe` on a `T_LANECFG` write while a thread is stopped, both `rp2350_loader.py` and the test harness write `T_LANECFG` strictly before enabling `G_PINSEL`. Verified with 0 glitch cycles across UART and all 4 SPI modes (0–3).
2. **Capacity Headroom Unlocked by `512×32` Dual-SRAM:** Branch-equalized 1.00 Mbps CAN 2.0A TX with uniform 60-cycle 5-bit stuffing + live Byte-Engine CRC-15 handoff uses **76 × 32-bit instructions** (59% of Thread 0's 128-instruction SRAM bank — impossible in v0.1's 32-instruction store), while USB 1.1 Low-Speed PHY uses **42 instructions** (33% of Thread 0).
3. **Byte-Engine Live Hardware CRC Injection:** Both CAN 2.0A (CRC-15, `0x6A9F`) and USB 1.1 LS (CRC-16, `0x9F3F`) compute CRCs live in `braavos_crc` on the unstuffed payload only (`CRC_NONE` on stuff bits), then wake the 60 MHz Byte-Engine via `FLOW_IRQ` to push the hardware CRC directly into the thread TX FIFO in ~30–36 cycles (< 1 bit period), eliminating host round-trip latency.
4. **TCAM One-Shot State Transitions & Transceiver Skew Rejection:** Qualifying CAN TCAM Rule 0 with `prev_CAN_TX == 1` rejects 1-cycle external transceiver loop skew on `0→1` transitions, while setting `upd_state=1, next_state=1` guarantees `tcam_trap_en` is a clean 1-cycle pulse so the trapped thread immediately executes its `arb_lost` `HALT` handler while `hold=1` keeps `CAN_TX` released.
5. **60 MHz Edge Latches vs. 1-Cycle CLC Pulses:** In I2C Target mode, `Pin-CLC0` (STOP) traps Thread 1 directly at 60 MHz (`clc_fire` bypasses TDM slot latency), while `FLOW_WAIT(WM_EDGE_FALL, 0)` uses the 60 MHz sticky edge latch for START so no TDM slot phase can miss a 1-cycle edge.
