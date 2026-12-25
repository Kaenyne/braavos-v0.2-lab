# BRAAVOS v0.2: barrel-threaded protocol emulator (architecture spec)

Status: release candidate (RTL and simulation complete; LibreLane place-and-route pending).
Target: Tiny Tapeout `ttihp27a`, IHP SG13CMOS5L, 8x4 tiles, 60 MHz, 4x `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM macros (with 3-SRAM fallback).
Top-level module: `tt_um_lucasew0_braavos_v02` (`G_ID = 0xC402`).

## 1. Idea in one paragraph

BRAAVOS v0.2 replaces v0.1's four independent latch-backed 16-bit bit-engines with a single
4-stage barrel-threaded 32-bit VLIW core sharing one `512x32` dual-SRAM code store (128 wide
instructions per thread) on a programmable 8-entry TDM schedule wheel. Every cycle the wheel
dispatches one thread context through the shared pipeline with zero-overhead hardware repeat
(`RPT`), dynamic per-instruction pin output-enable control, simultaneous TX/RX/side-set/CRC
fields, and hardware open-drain clamping. A dedicated 60 MHz pin front-end handles events that
cannot wait for a TDM slot: four 4-input LUT Pin-CLCs with saturating sustain filters, a
6-rule wildcard TCAM reflex unit for 1-cycle (16.7 ns) pin overrides and thread traps, and a
24-bit hardware timestamp counter. A fourth `512x16` SRAM backs a 60 MHz run-length-encoded
logic analyzer and a cycle-accurate glitch fuzzer. The mid-plane (host SPI port, 16-bit
byte-engine with SRAM #3, two CRC/LFSR units, FIFOs, and mailbox) is reused unmodified from
v0.1. Everything is loaded at run time over SPI.

```
 host SPI (RP2350) ──► host port ──► 16-bit bus / CSRs ◄──────── byte-engine (16-bit, SRAM #3 512x16)
                                           │                            ▲ IN/OUT ports
            ┌──────────────────────────────┼────────────────────────────┤
            ▼                              ▼                            ▼
  code store (SRAM #1/#2 512x32)   mid-plane: 8x thread FIFOs,    LA / fuzzer (SRAM #4 512x16)
            │                      2x CRC/LFSR, mailbox                 │
            ▼                              ▲ ▼                          │
   4-stage barrel VLIW core (4 threads, 8-entry TDM wheel)              │
            └──── 4 lanes x 4 threads ────► 60 MHz pin front-end ◄──────┘
                                           (crossbar, 4x Pin-CLC, 6-rule TCAM, 24b timer)
                                                    │
                                        ui[4:0], uo[5:0], uio[7:0]
```

## 2. Pins

The external pinout matches BRAAVOS v0.1.

| Pin | Use |
|---|---|
| `ui[7]` / `ui[6]` / `ui[5]` | host SPI SCK / CS_n / MOSI (mode 0, SCK <= clk/8) |
| `uo[7]` / `uo[6]` | host SPI MISO / host IRQ (set by byte-engine or thread `FLOW_IRQ`) |
| `ui[4:0]` | protocol inputs (sources 16..20) |
| `uo[5:0]` | protocol outputs (pins 8..13; registered loopback on sources 8..13) |
| `uio[7:0]` | protocol bidirectional pins, open-drain capable (pins 0..7, sources 0..7) |
| `clk`, `rst_n` | system clock (60 MHz target, RP2350 supplied), synchronous reset |

All external protocol inputs (`uio[7:0]` and `ui[4:0]`) pass through 2-FF input synchronizers
(`uio_s2`, `ui_s2`). Output-only pins `uo[5:0]` are registered (`uo_obs_r`) before feeding back
into the crossbar input mux, avoiding combinational pad-to-pad or crossbar-to-crossbar loops.

External hardware: none required for push-pull protocols (UART, SPI, ARM SWD, JTAG, WS2812B);
pull-up resistors for open-drain buses (I2C, 1-Wire, PS/2); external transceiver or magnetics
Pmod for physical CAN, USB, or 10BASE-T wire links.

## 3. Reset and volatility

`rst_n` (synchronized internally) clears all control registers, thread contexts, FIFOs,
Pin-CLC/TCAM state, LA/fuzzer state, and pin crossbar enables (all `uio` pins reset to inputs,
`uio_oe = 0`). The default TDM wheel resets to `[0, 1, 2, 3]` with `wheel_en = 1`.

The four IHP SRAM macros are not reset. Host firmware loads thread VLIW code (`0x4000-0x43FF`)
and byte-engine code (`0x0000-0x01FF`) after reset before enabling threads. To avoid power-on
glitches on idle-high lines (SPI `CS_N`, `SCLK` for CPOL=1, UART `TX`), write each thread's
`T_LANECFG` (`init_out`, `init_oe`, `od_mask`) while the thread is stopped before enabling
`G_PINSEL`.

## 4. Barrel-threaded 32-bit VLIW core (`braavos_v02_barrel_core.v`)

One 4-stage synchronous pipeline (`IF -> ID -> EX -> WB`) serves four hardware thread contexts
(`T0..T3`). Each thread owns a 128-word slice of the shared `512x32` code store (two
`RM_IHPSG13_1P_512x16_c2_bm_bist` macros: `u_code_sram_lo` and `u_code_sram_hi`), a 7-bit `PC`,
16-bit `X` and `Y` counters, 16-bit `TSR` and `RSR` shift registers with 5-bit bit counters,
a 16-bit slot divider, 4 logical lanes (`out`, `oe`, `od_mask`), hardware `RPT` loop state,
a 10-bit 60 MHz wait counter (`wait60`), sticky 60 MHz edge latches, and 4x16 TX/RX FIFOs.

Key pipeline details:

- **Speculative SRAM read:** `u_code_sram_{lo,hi}.A_MEN` is driven by the registered term
  `wheel_en && (|t_running) && !host_code_en` (`A_WEN = 0`), keeping SRAM setup logic shallow.
  Full per-thread gating (divider, delay slots, trap, branch squash) applies to `id_valid`.
- **Zero-overhead repeat (`FLOW_RPT`):** Loop bounds (`start = pc+1`, `end = pc+1+imm[9:7]`,
  count from `imm[6:0]` or `X[6:0]`) are checked in `IF`, with EX-to-IF forwarding so back-to-back
  2-instruction loops run with zero bubbles even in 60 MHz single-thread mode (`[0,0,0,0]`).
- **Hardware open-drain guard:** For any lane bit with `od_mask[k] == 1`, hardware clamps
  `lane_out[k] = 0` and drives `lane_oe[k] = t_oe[k] & ~t_out[k]`. Writing 1 releases the pin
  (`oe = 0`); writing 0 drives low (`oe = 1, out = 0`). Formally proven unbounded (`!(oe & out)`).
- **1-cycle hardware trap:** A Pin-CLC fire matching `trap_clc_mask` or a TCAM trap action
  redirects the target thread's `PC <= trap_pc`, clears `t_rpt_en` and `t_wait60`, and sets
  `t_trap` on the next 60 MHz clock regardless of the active TDM wheel slot.

### 4.1 32-bit VLIW instruction encoding (`v02/spec/isa_spec.py`)

All Verilog `localparam` constants (`v02/rtl/braavos_v02_defs.vh`) and Python constants
(`v02/sw/v02_defs.py`) are generated from `v02/spec/isa_spec.py` by `v02/spec/gen_artifacts.py`.

```
[31:28] TX (4b) | [27:25] RX (3b) | [24:22] OE (3b) | [21:19] SS (3b) |
[18:17] CRC (2b)| [16:13] FLOW(4b)| [12:10] DLY(3b) | [9:0]   IMM (10b)
```

`DLY` inserts `0..7` additional thread-slot ticks after the instruction commits.

| Field | Code | Name | Effect |
|---|---:|---|---|
| `TX` | 0x0 | `TX_NOP` | no TX change |
| `TX` | 0x1 | `TX_TSR` | `lane0 <= tsr_bit`, shift TSR (autopull if enabled) |
| `TX` | 0x2 | `TX_TSR_PEEK` | `lane0 <= tsr_bit` (no shift) |
| `TX` | 0x3 | `TX_TSR_INV` | `lane0 <= ~tsr_bit`, shift TSR |
| `TX` | 0x4 | `TX_DIFF_PEEK` | 10BASE-T phase 1: `l0 <= ~tsr_bit`, `l1 <= tsr_bit` (no shift) |
| `TX` | 0x5 | `TX_DIFF_SHIFT` | 10BASE-T phase 2: `l0 <= tsr_bit`, `l1 <= ~tsr_bit`, shift TSR |
| `TX` | 0x6 / 0x7 | `TX_C0` / `TX_C1` | `lane0 <= 0` / `lane0 <= 1` |
| `TX` | 0x8 | `TX_TOG` | `lane0 <= ~lane0` |
| `TX` | 0x9 | `TX_SE0` | `lane0 <= 0`, `lane1 <= 0` |
| `TX` | 0xA / 0xB | `TX_DIFF_J` / `TX_DIFF_K` | `(l0,l1) <= (1,0)` / `(0,1)` |
| `TX` | 0xC | `TX_PULL` | pull TX FIFO to TSR if non-empty |
| `TX` | 0xD / 0xE | `TX_L2_0` / `TX_L2_1` | `lane2 <= 0` / `lane2 <= 1` |
| `TX` | 0xF | `TX_IDLE_DIFF` | `l0 <= 0`, `l1 <= 0`, `oe[1:0] <= 2'b00` (10BASE-T EOF) |
| `RX` | 0x0 | `RX_NOP` | no RX change |
| `RX` | 0x1 / 0x2 | `RX_SAMP_L0` / `RX_SAMP_L2` | sample `lane_in[0]` or `lane_in[2]` into RSR (autopush if enabled) |
| `RX` | 0x3 | `RX_SAMP_DIFF` | if `l2 == l3` set `flag_eof = 1`; else shift `l2` into RSR, `flag_eof = 0` |
| `RX` | 0x4 | `RX_PUSH` | push RSR to RX FIFO and clear `rx_cnt` |
| `RX` | 0x5 | `RX_SAMP_L0_INV` | sample `~lane_in[0]` into RSR |
| `RX` | 0x6 | `RX_CLR` | clear RSR and `rx_cnt` |
| `RX` | 0x7 | `RX_ARB_CHK` | `flag_arb <= (lane_in[0] != lane_out[0])` |
| `OE` | 0x0 | `OE_KEEP` | keep current `lane_oe[3:0]` |
| `OE` | 0x1 / 0x2 | `OE_L0_DRV` / `OE_L0_HIZ` | `lane_oe[0] <= 1` / `0` |
| `OE` | 0x3 / 0x4 | `OE_DIFF_DRV` / `OE_DIFF_HIZ` | `lane_oe[1:0] <= 2'b11` / `2'b00` |
| `OE` | 0x5 / 0x6 | `OE_L1_DRV` / `OE_L1_HIZ` | `lane_oe[1] <= 1` / `0` |
| `OE` | 0x7 | `OE_ALL_HIZ` | `lane_oe[3:0] <= 4'b0000` |
| `SS` | 0x0 | `SS_NONE` | no side-set |
| `SS` | 0x1 / 0x2 / 0x3 | `SS_L1_0` / `SS_L1_1` / `SS_L1_TOG` | drive `lane1` to `0`, `1`, or `~lane1` (`oe1 <= 1`) |
| `SS` | 0x4 / 0x5 | `SS_L3_0` / `SS_L3_1` | drive `lane3` to `0` or `1` (`oe3 <= 1`) |
| `SS` | 0x6 / 0x7 | `SS_L1_HIZ` / `SS_L1_OD0` | `oe1 <= 0` / `lane1 <= 0, oe1 <= 1` |
| `CRC` | 0x0..0x3 | `CRC_NONE`, `CRC_TX`, `CRC_RX`, `CRC_INIT` | no-op, strobe TX bit, strobe RX bit, re-seed CRC units |
| `FLOW` | 0x0 / 0x1 | `FLOW_NEXT` / `FLOW_JMP` | `pc + 1` (or `RPT` loop) / `pc <= imm[6:0]` |
| `FLOW` | 0x2 / 0x3 | `FLOW_JNZ_X` / `FLOW_JNZ_Y` | if `X!=0` (`Y!=0`), decrement and jump to `imm[6:0]` |
| `FLOW` | 0x4 | `FLOW_JPIN` | if `lane_in[imm[8:7]] == imm[9]`, jump to `imm[6:0]` |
| `FLOW` | 0x5 | `FLOW_JFLAG` | if `JFLAG_COND(imm[9:7])`, jump to `imm[6:0]` |
| `FLOW` | 0x6 | `FLOW_RPT` | loop `[pc+1 .. pc+1+imm[9:7]]`, iterations from `imm[6:0]` (or `X[6:0]` if 0) |
| `FLOW` | 0x7 | `FLOW_WAIT` | stall until `WAIT_MODE(imm[9:7], imm[6:0])` is true |
| `FLOW` | 0x8 / 0x9 | `FLOW_SET_X` / `FLOW_SET_Y` | `X <= imm[9:0]` / `Y <= imm[9:0]` |
| `FLOW` | 0xA | `FLOW_IRQ` | set thread `irq_flag` (and host IRQ if `imm[0] == 1`) |
| `FLOW` | 0xB | `FLOW_PULL_WAIT` | stall until `!tx_empty`, then pull TSR |
| `FLOW` | 0xC | `FLOW_HALT` | stop thread (`running <= 0`, `halted <= 1`) |
| `FLOW` | 0xD | `FLOW_WAIT_60` | stall for `imm[9:0]` system clock cycles at 60 MHz |

`JFLAG_COND` (`imm[9:7]` for `FLOW_JFLAG`): `0` `JF_EOF`, `1` `JF_NOT_EOF`, `2` `JF_ARB`,
`3` `JF_TX_EMPTY`, `4` `JF_TX_NEMPTY`, `5` `JF_TSR_HAS`, `6` `JF_DIFF_IDLE`, `7` `JF_CLC_HIT`.

`WAIT_MODE` (`imm[9:7]` for `FLOW_WAIT`): `0` `WM_PIN_0`, `1` `WM_PIN_1`, `2` `WM_DIFF_ACT`
(`l2 != l3`), `3` `WM_TX_NEMPTY`, `4` `WM_CLC`, `5` `WM_EDGE_RISE` (60 MHz sticky latch),
`6` `WM_EDGE_FALL` (60 MHz sticky latch), `7` `WM_DIFF_IDLE` (`l2 == l3`).

## 5. Programmable 8-entry TDM schedule wheel

`TDM_CFG` sets wheel length `1..8` (`wheel_len_m1`) and enable (`wheel_en`). `TDM_WHEEL0` and
`TDM_WHEEL1` pack eight 4-bit entries `{1'b0, valid, tid[1:0]}`.

| Wheel configuration | Slot period per thread | Pipeline hazards | Typical use |
|---|---:|---|---|
| `[0, 1, 2, 3]` (default) | 4 clks (15.0 MHz) | 0 | 4 concurrent protocols (UART, SPI, I2C, CAN, USB, SWD, 1-Wire) |
| `[0, 1, 2]` | 3 clks (20.0 MHz) | 0 (formally proven) | Full-duplex 10BASE-T (50 ns half-bit) + 3rd thread, WS2812B 800 kHz |
| `[0, 1, 0, 2]` | 2 clks on T0, 4 clks on T1/T2 | EX-to-IF flush on T0 branches | Asymmetric high-rate T0 + two background threads |
| `[0, 0, 0, 0]` | 1 clk (60.0 MHz) | EX-to-IF flush on branches; 0 on `RPT` | 60 Mbps NRZ streaming via `RPT` forwarding |

## 6. 60 MHz pin front-end (`braavos_v02_pin_fe.v`)

- **Pin crossbar:** 14 output pins (`uio[7:0]`, `uo[5:0]`) each select `{en, tid[1:0], lane[1:0]}`
  via `PINSEL_BASE + pin`. Output-only pins `uo[5:0]` default high when enabled and released.
  Each thread's 4 input lanes select from 24 sources (`uio_s2[7:0]`, registered `uo_obs_r[5:0]`,
  `ui_s2[4:0]`, constants, and Pin-CLC outputs).
- **4x Pin-CLC:** Each cell evaluates a programmable 16-bit LUT4 over four selected inputs
  (`uio_s2[7:0]`, `prev_uio[5:0]`, `clc_out_r[0]` chaining, constant 1), followed by a 7-bit
  saturating sustain counter (`sustain_cycles` 0..127, 8-bit compare so steady-high inputs
  saturate at 127 without wrapping). A rising `clc_fire` triggers 1-cycle thread traps via
  `T_LANECFG.trap_clc_mask` and captures the 24-bit timestamp.
- **6-rule wildcard TCAM reflex:** Evaluates six rules in parallel every 60 MHz cycle against
  the 16-bit key `{clc_out_r[1:0], tcam_state[1:0], prev_uio[5:0], uio_s2[5:0]}` using
  `((key ^ val) & mask) == 0`. Rule 0 has highest priority. A winning rule can assert a
  registered 1-cycle pulse or latched hold pin override (respecting open-drain safety), clear
  hold overrides, update the 2-bit `tcam_state`, raise a 1-cycle trap on a selected thread,
  and capture the 24-bit timestamp — bypassing TDM slot latency.
- **24-bit timer and timestamp capture:** Free-running 60 MHz counter (~279.6 ms before wrap),
  resettable via `G_CTRL[11]`. Any Pin-CLC fire or TCAM hit latches `timer[23:0]` and an 8-bit
  source code into `TCAP_LO` / `TCAP_HI`.

## 7. 60 MHz RLE logic analyzer and glitch fuzzer (`braavos_v02_la_fuzzer.v`)

- **RLE logic analyzer:** Backed by dedicated `512x16` SRAM #4 (`u_la_sram`). Samples 8 pins
  (`uio_s2[7:0]` or `{2'b0, fe_uo_proto[5:0]}`) every 60 MHz cycle. Supports two lossless RLE
  packing modes:
  - 8-channel mode (`mode_4ch = 0`): `{count_m1[7:0], sample[7:0]}` (up to 256 cycles/word).
  - 4-channel mode (`mode_4ch = 1`): `{count_m1[11:0], sample[3:0]}` (up to 4,096 cycles/word).
  Triggers immediately, on pin mask/value match, or on a Pin-CLC/TCAM event. Stops cleanly at
  address 511 (`la_full = 1`, `la_wptr = 512`) or wraps continuously as a ring buffer
  (`la_wrap = 1`).
- **Deterministic glitch fuzzer:** Overrides any single `uio[7:0]` pin after a 24-bit cycle
  delay or exact 24-bit timer match (optionally armed by LA trigger) for `1..255` clock cycles
  with one of four operations: `FUZZ_FORCE_0`, `FUZZ_FORCE_1`, `FUZZ_INVERT`, or `FUZZ_FORCE_Z`.

## 8. Mid-plane and byte-engine

The mid-plane reuses four v0.1 RTL modules without modification (`src/braavos_host_spi.v`,
`src/braavos_byte_engine.v`, `src/braavos_crc.v`, `src/braavos_fifo.v`):

- 10x `4x16` FWFT FIFOs (4 thread TX, 4 thread RX, 2 host mailbox).
- 2x bit-serial CRC/LFSR units (up to 32-bit polynomial, configurable reflection, attachable to
  thread TX/RX taps or fed by the byte-engine).
- 16-bit load/store byte-engine backed by `512x16` SRAM #3 (`u_be_sram`), sharing the CSR bus
  and `WAITEV` wakeup events with the barrel core and host mailbox.

## 9. Host port and memory map

SPI mode 0 on `ui[7:5]` / `uo[7]`. Command `0x02 addrH addrL dH dL ...` writes 16-bit words
with auto-increment; `0x03 addrH addrL 0x00 ...` reads 16-bit words (only the first read of a
transaction pops FIFOs; read FIFOs one word per transaction). Host accesses win bus arbitration
with uniform 2-cycle read latency across SRAMs and CSRs.

| Address range | Target | Backing hardware |
|---|---|---|
| `0x0000-0x01FF` | Byte-engine code/data | `RM_IHPSG13_1P_512x16_c2_bm_bist` #3 (`u_be_sram`) |
| `0x4000-0x43FF` | Barrel core `512x32` code store (even=LO16, odd=HI16) | `RM_IHPSG13_1P_512x16_c2_bm_bist` #1 & #2 (`u_code_sram_{lo,hi}`) |
| `0x6000-0x61FF` | RLE logic analyzer trace buffer | `RM_IHPSG13_1P_512x16_c2_bm_bist` #4 (`u_la_sram`) |
| `0x8000-0x807F` | Thread 0..3 CSRs (`0x20` stride per thread) | Barrel core context bank |
| `0x8080-0x808F` | `G_CTRL`, `G_ID` (`0xC402`), `PINSEL[0..13]` | Top / pin front-end |
| `0x8090-0x80A7` | `CRC0` (`0x90..0x97`), `CRC1` (`0xA0..0xA7`) | Reused v0.1 CRC units |
| `0x80B0-0x80B6` | Mailbox (`0xB0..0xB3`), TDM wheel (`0xB4..0xB6`) | Top / barrel core |
| `0x80B8-0x80BC` | 24-bit timer (`0xB8..0xB9`), `TCAP` (`0xBA..0xBB`), `PIN_OBS` (`0xBC`) | Pin front-end |
| `0x80C0-0x80CF` | 4x Pin-CLC (`0xC0 + 4*c`), `CLC_STAT` (`0xCF`) | Pin front-end |
| `0x80D0-0x80E9` | 6-rule TCAM (`0xD0 + 4*r`), `TCAM_CTRL` (`0xE8`), `TCAM_STAT` (`0xE9`) | Pin front-end |
| `0x8100-0x810A` | RLE LA (`0x100..0x104`), glitch fuzzer (`0x108..0x10A`) | LA / fuzzer |

Per-thread CSR offsets (`0x8000 + 0x20 * tid`): `+0x00 T_CTRL`, `+0x01 T_PC_CFG`, `+0x02 T_DIV`,
`+0x03 T_SHIFT`, `+0x04 T_LANECFG`, `+0x05 T_LANEIN0`, `+0x06 T_LANEIN1`, `+0x07 T_TXDATA`,
`+0x08 T_RXDATA`, `+0x09 T_XREG`, `+0x0A T_YREG`, `+0x0B T_STATUS`. Full bit-field definitions
live in `v02/spec/isa_spec.py` and `v02/sw/v02_defs.py`.

## 10. Area and logic-depth estimate

Measured with Yosys 0.33 (`v02/synth_check.ys` and `v02/physical/audit_timing_depth.ys`,
`RM_IHPSG13_1P_512x16_c2_bm_bist` blackboxed). Area utilization is calibrated linearly against
v0.1's known post-P&R 48.5% standard-cell utilization on `ttihp27a` 8x4 tiles.

| Metric | BRAAVOS v0.1 (`src/`) | BRAAVOS v0.2 (`v02/rtl/`) |
|---|---:|---:|
| Total Yosys cells (excl. SRAMs) | 47,133 | 33,820 |
| Combinational gates (`NAND + NOT`) | 42,020 | 30,387 |
| Flip-flops | 2,873 | 3,433 |
| Latches | 2,240 | 0 |
| Weighted gate equivalents (GE) | 56,654 | 43,240 |
| `512x16` SRAM macros | 1 (4.5% die) | 4 (18.0% die) |
| Estimated 8x4 die utilization (pre-P&R) | 53.0% (measured P&R) | ~55.0% (est.) |
| Top max combinational depth (`ltp -noff`, CMOS / NAND) | 38 / 77 | 30 / 63 |
| Worst SRAM-input depth (CMOS / NAND) | 1 / — | 11 / 23 (`A_ADDR`) |
| Code-SRAM `A_MEN` depth (CMOS / NAND) | 1 / — | 4 / 8 |

Still to confirm in LibreLane place-and-route: actual post-P&R utilization, 3-corner static
timing at 60 MHz, routing congestion around the 4 SRAM macros, and static IR drop. See
`v02/docs/physical.md`.

## 11. Standalone extensions (`v02/extensions/`)

Four standalone experimental modules (`ext1_pin_glitch_filter.v`, `ext2_thread_xbar_dma.v`,
`ext3_tcam_auto_fuzzer.v`, `ext4_stream_codec_lut.v`) live in `v02/extensions/`. They are not
instantiated in `v02/rtl/braavos_v02_top.v` and remain isolated until baseline v0.2 closes
LibreLane timing and routing. See `v02/extensions/README.md`.
