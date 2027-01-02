# BRAAVOS v0.4.1: Reprogrammable 60 MHz Protocol Emulator ASIC (Architecture Spec)

- **Revision:** **BRAAVOS `v0.4.1`** (`tt_um_lucasew0_braavos_v02`, `G_ID = 0xC402`, `CSR_HW_REV = 0x0401`)
- **Target:** Tiny Tapeout `ttihp27a`, IHP `sg13cmos5l` (`130 nm`, 5-metal), 8×4 tiles (`1724.16 × 710.64 µm` = `1.225 mm²`), `60 MHz` (`16.667 ns`), `4× RM_IHPSG13_1P_512x16_c2_bm_bist` (`4 KiB`) hard SRAM macros.
- **Physical Status:** Authoritative **`v0.4.1`** frozen silicon (`v0.4.1-silicon` → `734b7c45bb6913c10018d6523ed5374cde5020d2`, original Cloud CI GDS Run `53101752250` **`53/53` strict sign-off PASS**; historical release tag `v0.4.1` at `95842ac` kept immutable; GDS reverification Run `53217822005` on `6b52869` green with `0` diff across all 12 frozen paths) closed 60 MHz 3-corner STA (`EXTRACTED (OpenSTA/RCX)`) at **`+1.167 ns` slow setup (`64.52 MHz` internal Fmax)**, **`+0.109 ns` fast hold**, **`0/0/0` SRAM `.lib` slew**, **`0/0/0` max-fanout**, **`0` max-cap / DRC / LVS / Antenna / latches / `negedge clk`**, **`0.272 mV` static IR drop**, `10/10` precheck, `8/8` hosted GL, **`93,446/93,446` (`100%`) 3-corner full-interconnect SDF**, **`4,433/4,433` routed PDK `RTL === GL` equivalence**, and **`16/16` routed 2-FF CDC** ([`RELEASE_MANIFEST.md`](RELEASE_MANIFEST.md)). Physical silicon measurements remain `UNMEASURED` until tapeout delivery; see [`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md) and [`HISTORY.md`](HISTORY.md).

---

## 1. Architecture Overview

BRAAVOS `v0.4.1` is a 100% single-edge, latch-free, runtime-reprogrammable `60 MHz` protocol
emulator ASIC combining five tightly coupled hardware planes:

1. **4-context 32-bit VLIW barrel core (`braavos_v02_barrel_core.v`):** Four isolated hardware
   thread contexts (`T0..T3`) share one `512×32` dual-SRAM code store (SRAM #1/#2, 128 VLIW bundles
   per thread) on a programmable `L ≤ 8` asymmetric TDM schedule wheel, with zero-overhead hardware
   repeat (`FLOW_RPT` with EX-to-IF forwarding), dynamic per-instruction pin output-enable control,
   simultaneous TX/RX/side-set/CRC fields, and 1-cycle hardware traps.
2. **60 MHz pin front-end & safety clamps (`braavos_v02_pin_fe.v`, `ext1`, `ext3`, `u_dpll`, `u_pair`):**
   Handles events that cannot wait for a TDM slot: a full pin crossbar, per-pin Majority-3/EMI
   glitch filter (`u_ext1`), four 4-input LUT Pin-CLCs with saturating sustain filters, a 6-rule
   wildcard TCAM reflex unit for 1-cycle (`16.67 ns`) pin overrides and thread traps, two `60 MHz`
   continuous fractional PI-DPLLs (`u_dpll`, `[-4.0%, +4.25%]` drift tracking), a dual-stream
   lockstep comparator (`u_pair`), an atomic read-latched 24-bit timestamp counter (`TMR_LO`/`TCAP_LO`),
   and a **hard post-mux hardware open-drain clamp (`CSR_PIN_OD_MASK = 0x80F9`)** enforced at the
   final `uio[7:0]` pads *after* crossbar, TCAM, LA fuzzer, and Ext3 overrides.
3. **Pipelined 2-cycle 16-bit Byte Engine (`braavos_byte_engine.v`):** Backed by `512×16` SRAM #3
   (`u_be_sram`), upgraded with speculative `pc+1` fetch-ahead (2-cycle ALU throughput) and a
   hardware DMA-aware prefetch throttle (`dma_sram3_holdoff` → `dma_busy_i`) plus hardware-safe
   `be_rst_req` read-pipe draining so in-flight SRAM/CSR reads never corrupt a freshly reset core.
4. **Dual-channel fair-RR transactional burst DMA & 1-cycle event crossbar (`ext2_thread_xbar_dma.v`):**
   A `4×4` 1-cycle thread event/doorbell crossbar paired with two autonomous burst DMA channels
   (`CH0`/`CH1`) bridging thread TX/RX FIFOs and SRAM #3/#4 with bank-ready fair round-robin
   arbitration, atomic transactional `TXN_HOLD`/`TXN_KEEP`/`TXN_UNDO`/`TXN_RESUME` checkpoints,
   1-FF/ch `addr_sat` saturation tracking, hardware `wrap=0` bounds clamping, and `pair_mode`/peer
   conflict rejection.
5. **60 MHz lossless RLE logic analyzer & deterministic glitch fuzzer (`braavos_v02_la_fuzzer.v`):**
   Backed by dedicated `512×16` SRAM #4 (`u_la_sram`), capturing 8-ch or 4-ch traces at `60 MHz`
   with a sticky `LA_STAT[15]` (`la_wrapped`) ring-buffer wrap indicator and cycle-accurate fault
   injection.

All SRAMs and CSRs are loaded at run time over the Host SPI Mode 0 port, enabling zero-host-SPI
autonomous protocol execution after startup.

```
 host SPI (RP2350) ──► host port ──► 16-bit bus / strict CSR decode ◄──► pipelined Byte Engine (SRAM #3 512x16)
                                            │                                 ▲ IN/OUT + DMA-aware prefetch
             ┌──────────────────────────────┼─────────────────────────────────┤
             ▼                              ▼                                 ▼
   code store (SRAM #1/#2 512x32)   mid-plane: 10x 4x16 FWFT FIFOs,   RLE LA / fuzzer (SRAM #4 512x16)
             │                      2x HW CRC-1..32, mailbox,                 │
             ▼                      Ext2 4x4 XBAR + Dual-Ch Txn DMA           │
    4-stage barrel VLIW core (4 threads, L<=8 TDM wheel)                      │
             └──── 4 lanes x 4 threads ────► 60 MHz pin front-end ◄───────────┘
                                            (Ext1 filter, crossbar, 4x Pin-CLC, 6-rule TCAM,
                                             2x PI-DPLL, lockstep pair, atomic 24b timer)
                                                     │
                                        u_la_fuzz → u_ext3 → CSR_PIN_OD_MASK hard OD clamp
                                                     │
                                         ui[4:0], uo[5:0], uio[7:0]
```

---

## 2. Pinout

| Pin | Direction | Function |
|---|---|---|
| `ui[7]` / `ui[6]` / `ui[5]` | Input | Host SPI `SCK` / `CS_n` / `MOSI` (Mode 0, `SCK ≤ clk/8` = `7.5 MHz`, `4–6 MHz` recommended) |
| `uo[7]` / `uo[6]` | Output | Host SPI `MISO` / `HOST_IRQ` (sticky `CSR_HOST_IRQ`, set by `FLOW_IRQ` or software) |
| `ui[4:0]` | Input | General protocol inputs (crossbar sources `16..20`, via 2-FF sync + optional Ext1 filter) |
| `uo[5:0]` | Output | General protocol outputs (pins `8..13`; registered loopback `uo_obs_r` on sources `8..13`) |
| `uio[7:0]` | Bidir | General bidirectional protocol pins (pins `0..7`, sources `0..7`; hardware open-drain clampable via `CSR_PIN_OD_MASK`) |
| `clk`, `rst_n` | Input | Single `60 MHz` system clock (RP2350 or external oscillator), active-low synchronous reset |

All 16 external inputs (`ui[7:0]` and `uio[7:0]`) pass through strict 2-FF input synchronizers
(`ui_s1/ui_s2`, `uio_s1/uio_s2`). Output-only pins `uo[5:0]` are registered (`uo_obs_r`) before
feeding back into the crossbar input mux, preventing combinational pad-to-pad loops.

External hardware: none required for push-pull 3.3V CMOS protocols (UART, SPI, ARM SWD, JTAG,
WS2812B, AETHER-16); pull-up resistors (`2.2–4.7 kΩ`) for open-drain buses (I2C, 1-Wire, PS/2);
external transceiver or magnetics Pmod for physical CAN, USB 1.1 LS, or 10BASE-T wire links
(see [`PHYSICAL_TIMING_AND_PMODS.md`](PHYSICAL_TIMING_AND_PMODS.md) and [`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md)).

---

## 3. Reset and Volatility

`rst_n` passes through a 2-FF synchronizer (`rst_a <= ~rst_n; rst <= rst_a`) and requires a
**minimum of `2` rising `clk` edges** low (recommend **`≥ 16` clocks** = `266.7 ns` low, then
`≥ 16` clocks high before the first Host SPI `CS_n` falling edge). Synchronous `rst` clears all
control registers, thread contexts, FIFOs, Pin-CLC/TCAM/Ext1/Ext2/Ext3/DPLL/Pair/LA/fuzzer state,
`CSR_FIFO_DROP_STAT`, `CSR_PIN_OD_MASK` (`0x00`), and pin crossbar enables (`uio_oe = 8'h00`, all
bidirectional pins safely Hi-Z). The default TDM wheel resets to `[0, 1, 2, 3]` with `wheel_en = 1`.

The four IHP SRAM macros (`RM_IHPSG13_1P_512x16_c2_bm_bist`) have no hardware reset and lose
contents when power-gated or deselected. Host firmware reloads VLIW code (`0x4000–0x43FF`) and
Byte-Engine code (`0x0000–0x01FF`) after reset before enabling threads. To prevent power-on
glitches on idle-high lines (`UART TX`, `SPI CS_N`, `SCLK` for `CPOL=1`), write each thread's
`T_LANECFG` (`init_out`, `init_oe`, `od_mask`) while stopped **before** enabling `PINSEL`.

---

## 4. Barrel-Threaded 32-bit VLIW Core (`braavos_v02_barrel_core.v`)

One 4-stage synchronous single-edge pipeline (`IF -> ID -> EX -> WB`) serves four hardware thread
contexts (`T0..T3`). Each thread owns a 128-word slice of the shared `512×32` code store (SRAM #1
`u_code_sram_lo` and SRAM #2 `u_code_sram_hi`), a 7-bit `PC`, 16-bit `X`/`Y` counters, 16-bit
`TSR`/`RSR` shift registers with 5-bit bit counters, a 16-bit slot divider, 4 logical lanes
(`out`, `oe`, per-lane `od_mask`), hardware `RPT` loop state (with committed architectural shadow
`t_rpt_en_arch`/`t_rpt_cnt_arch` for exact stall/flush recovery), a 10-bit `60 MHz` wait counter
(`wait60`), sticky `60 MHz` rising/falling edge latches, and `4×16` FWFT TX/RX FIFOs.

Key pipeline details:

- **Speculative Code-SRAM Read:** `if_can_fetch = wheel_en && (|t_running) && !host_code_en` keeps
  SRAM `A_MEN` setup logic shallow (`A_WEN = 0` never mutates SRAM). Full per-thread gating
  (slot valid, `t_running`, divider, delay slots, trap, `eff_start`, branch squash) gates `id_valid`.
- **Zero-Overhead Repeat (`FLOW_RPT`):** Loop bounds (`start = pc+1`, `end = pc+1+imm[9:7]`,
  iterations from `imm[6:0]` or `X[6:0]` if 0) are checked in `IF` with EX-to-IF forwarding so
  back-to-back loops run with zero bubbles even in `60 MHz` single-thread mode (`[0,0,0,0]`).
- **Dual-Layer Open-Drain Safety:** Per-thread `T_LANECFG[3:0]` enforces `lane_out = out & ~od_m`,
  `lane_oe = od_m ? (oe & ~out) : oe` inside the barrel core. In `v0.4.1`, `CSR_PIN_OD_MASK`
  (`0x80F9`) adds a **final post-mux hardware open-drain clamp** on `uio[7:0]` *after* `u_pin_fe`,
  `u_la_fuzz`, and `u_ext3`, making push-pull HIGH (`uio_out[i] && uio_oe[i]`) physically
  impossible on any masked pin regardless of TCAM/LA/Ext3 override activity.
- **1-Cycle Hardware Trap:** A Pin-CLC fire matching `T_LANECFG[15:12]`, a TCAM trap action, or
  an Ext2 crossbar trap (`xbar_trap[tid]`) redirects `PC <= t_trap_pc[tid]`, clears `RPT`/`dly`/`wait60`,
  and sets `t_trap[tid]` on the next `60 MHz` clock regardless of the active TDM wheel slot.
- **Consumer-Side `TXN_UNDO` Flush Priority (`v0.4.1`):** `eff_txf_empty = txf_empty | txf_flush_i`
  and `txf_pop[ex_tid] = do_tx_pop & ~txf_flush_i[ex_tid]` guarantee that a live VLIW `TX_PULL` or
  `FLOW_PULL_WAIT` colliding on the exact DMA `TXN_UNDO` cycle never latches or launches a stale
  head word onto the wire.

### 4.1 32-bit VLIW Instruction Encoding (`v02/spec/isa_spec.py`)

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
| `TX` | 0xC | `TX_PULL` | pull TX FIFO to TSR if `!eff_txf_empty` (suppressed on `txf_flush_i`) |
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
| `FLOW` | 0xA | `FLOW_IRQ` | set thread `irq_flag` (and pulse `core_host_irq_pulse` if `imm[0] == 1`) |
| `FLOW` | 0xB | `FLOW_PULL_WAIT` | stall until `!eff_txf_empty`, then pull TSR |
| `FLOW` | 0xC | `FLOW_HALT` | stop thread (`running <= 0`, `halted <= 1`) |
| `FLOW` | 0xD | `FLOW_WAIT_60` | stall for `imm[9:0]` system clock cycles at `60 MHz` |
| `FLOW` | 0xE | `FLOW_WAIT_DPLL` | stall until `DPLL[imm[0]]` has a recovered bit (or EOF if `imm[1] == 1`) |
| `FLOW` | 0xF | `FLOW_EVT` | `imm[9]==0`: pulse 1-cycle Ext2 crossbar event; `imm[9]==1`: wait for crossbar wake |

`JFLAG_COND` (`imm[9:7]` for `FLOW_JFLAG`): `0` `JF_EOF`, `1` `JF_NOT_EOF`, `2` `JF_ARB`,
`3` `JF_TX_EMPTY`, `4` `JF_TX_NEMPTY`, `5` `JF_TSR_HAS`, `6` `JF_DIFF_IDLE`, `7` `JF_CLC_HIT`.

`WAIT_MODE` (`imm[9:7]` for `FLOW_WAIT`): `0` `WM_PIN_0`, `1` `WM_PIN_1`, `2` `WM_DIFF_ACT`
(`l2 != l3`), `3` `WM_TX_NEMPTY`, `4` `WM_CLC`, `5` `WM_EDGE_RISE` (60 MHz sticky latch),
`6` `WM_EDGE_FALL` (60 MHz sticky latch), `7` `WM_DIFF_IDLE` (`l2 == l3`).

---

## 5. Programmable 8-Entry TDM Schedule Wheel

`TDM_CFG` (`0x80B4`) sets wheel length `1..8` (`wheel_len_m1 = [2:0]`) and enable
(`wheel_en = [3]`). `TDM_WHEEL0` (`0x80B5`) and `TDM_WHEEL1` (`0x80B6`) pack eight 4-bit entries
`{1'b0, valid, tid[1:0]}`.

| Wheel Configuration | Slot Period per Thread | Pipeline Hazards | Typical Use |
|---|---:|---|---|
| `[0, 1, 2, 3]` (default) | 4 clks (`15.0 MHz`) | 0 | 4 concurrent protocols (UART, SPI, I2C, CAN, USB, SWD, 1-Wire, AETHER-16) |
| `[0, 1, 2]` | 3 clks (`20.0 MHz`) | 0 (formally proven) | Full-duplex 10BASE-T (`50 ns` half-bit) + 3rd thread, WS2812B `800 kHz` |
| `[0, 1, 0, 2]` | 2 clks on T0, 4 clks on T1/T2 | EX-to-IF flush on T0 branches | Asymmetric high-rate T0 + two background threads |
| `[0, 0, 0, 0]` | 1 clk (`60.0 MHz`) | EX-to-IF flush on branches; 0 on `RPT` | `60 Mbps` NRZ streaming via `RPT` forwarding |

---

## 6. 60 MHz Pin Front-End (`braavos_v02_pin_fe.v`)

- **Pin Crossbar:** 14 output pins (`uio[7:0]` = `0..7`, `uo[5:0]` = `8..13`) each select
  `{en, tid[1:0], lane[1:0]}` via `PINSEL_BASE + pin` (`0x8082..0x808F`). Output-only pins
  `uo[5:0]` idle high when enabled and released. Each thread's 4 input lanes select from a 32-bit
  input vector (`uio_filt[7:0]` at `0..7`, registered `uo_obs_r[5:0]` at `8..13`, `ui_filt[4:0]`
  at `16..20`, and `dpll_pin_vec[7:0]` at `24..31`).
- **4× Pin-CLC:** Each cell evaluates a programmable 16-bit LUT4 over four selected inputs
  (`uio_filt[5:0]`, `prev_uio[5:0]`, `uio_filt[6:7]`, `clc_out_r[0]` chaining, constant `1`),
  followed by a 7-bit saturating sustain counter (`sustain_cycles` `0..127`, 8-bit compare so
  steady-high inputs saturate at 127 without wrapping). A rising `clc_fire` triggers 1-cycle thread
  traps via `T_LANECFG.trap_clc_mask` and captures the 24-bit timestamp. `CSR_CLC_STAT` (`0x80CF`)
  uses race-free W1C (`(clc_latched & ~csr_wdata[7:4]) | clc_fire_now`).
- **6-Rule Wildcard TCAM Reflex:** Evaluates six rules in parallel every `60 MHz` cycle against
  `{clc_out_r[1:0], tcam_state[1:0], prev_uio[5:0], uio_filt[5:0]}` using
  `((key ^ val) & mask) == 0`. Rule 0 has highest priority. A winning rule can assert a registered
  1-cycle pulse or latched hold pin override, clear hold overrides, update 2-bit `tcam_state`, raise
  a 1-cycle trap on a selected thread, and capture the 24-bit timestamp — bypassing TDM slot latency.
  All TCAM overrides are still subject to the final post-mux `CSR_PIN_OD_MASK` open-drain clamp.
- **24-bit Timer & Atomic Read-Latched Capture (`v0.4.1`):** Free-running `60 MHz` counter
  (`~279.6 ms` before wrap), resettable via `G_CTRL[11]`. Any Pin-CLC fire or TCAM hit with
  `act_cap_ts=1` latches `timer[23:0]` and an 8-bit source code into `TCAP_LO`/`TCAP_HI`.
  - **Atomic `TMR_LO`/`TMR_HI` snapshot:** Reading `TMR_LO` (`0x80B8`) atomically latches
    `timer[23:16]` into `tmr_hi_snap` (`tmr_snap_valid <= 1`). Reading `TMR_HI` (`0x80B9`) returns
    `{8'd0, tmr_hi_snap}` and clears `tmr_snap_valid <= 0`, preventing 16-bit rollover tearing across
    two Host SPI reads. Direct reads of `TMR_HI` when `tmr_snap_valid == 0` return live `timer[23:16]`.
    Writing `TMR_LO`/`TMR_HI` or asserting `G_CTRL[11]` invalidates `tmr_snap_valid`.
  - **Atomic `TCAP_LO`/`TCAP_HI` snapshot:** Reading `TCAP_LO` (`0x80BA`) atomically latches
    `{tcap_src, tcap[23:16]}` into `tcap_hi_snap` (`tcap_snap_valid <= 1`). Reading `TCAP_HI`
    (`0x80BB`) returns `tcap_hi_snap` and clears `tcap_snap_valid <= 0`, preventing tearing even if
    a new Pin-CLC or TCAM event fires between the two SPI reads.

---

## 7. 60 MHz RLE Logic Analyzer and Deterministic Glitch Fuzzer (`braavos_v02_la_fuzzer.v`)

- **RLE Logic Analyzer:** Backed by dedicated `512×16` SRAM #4 (`u_la_sram`, arbitration priority
  `LA write > Host/BE > Ext2 DMA`). Samples 8 pins (`uio_filt[7:0]` or `{uo_proto[3:0], uio_filt[3:0]}`
  when `LA_CTRL[5]=1`) every `60 MHz` cycle in two lossless RLE modes:
  - **8-channel mode (`mode_4ch = 0`):** `{run_len_m1[7:0], sample[7:0]}` (`1..256` clks/word; up to `131,072` clks = `2.18 ms`).
  - **4-channel mode (`mode_4ch = 1`):** `{run_len_m1[11:0], sample[3:0]}` (`1..4,096` clks/word; up to `2,097,152` clks = `34.95 ms`).
  - Triggers immediately, on pin mask/value match, or on Pin-CLC/TCAM/Ext3 events.
  - **Sticky Wrap Flag (`v0.4.1`, `LA_STAT[15]`):** `LA_STAT` (`0x8101`) reports
    `{la_wrapped, 1'b0, la_done, la_full, la_running, la_armed, la_wptr[9:0]}`. In stop-on-full mode
    (`la_wrap = 0`), capture halts cleanly at `la_wptr = 512`, `la_full = 1`, `la_done = 1`. In
    continuous ring-buffer mode (`la_wrap = 1`), wrapping past address `511` sets sticky
    `LA_STAT[15] = 1` (`la_wrapped`), allowing `rp2350_loader.py` to unambiguously distinguish an
    unwrapped buffer (`0..wptr-1`) from a wrapped 512-word ring buffer rotated at `wptr`
    (`wptr..511`, then `0..wptr-1`).
- **Deterministic Glitch Fuzzer:** Overrides any single `uio[7:0]` pin after a 24-bit cycle delay
  or exact 24-bit timer match (optionally armed by LA trigger) for `1..255` clock cycles with
  `FUZZ_FORCE_0`, `FUZZ_FORCE_1`, `FUZZ_INVERT`, or `FUZZ_FORCE_Z` (still clamped by `CSR_PIN_OD_MASK`
  if that pin is configured open-drain).

---

## 8. Mid-Plane, Pipelined Byte Engine, and Transactional Dual-Ch DMA

- **10× `4×16` FWFT FIFOs (`src/braavos_fifo.v`):** 4 thread TX, 4 thread RX, and 2 host mailbox
  (`u_h2b`, `u_b2h`), with 1-cycle synchronous `flush_i` support on thread FIFOs and race-free W1C
  overflow telemetry in `CSR_FIFO_DROP_STAT` (`0x80F8`).
- **2× Programmable CRC/LFSR Units (`src/braavos_crc.v`):** Up to 32-bit polynomial, configurable
  reflection/init/XOR, attachable to live thread TX/RX bit taps or fed byte-by-byte from the Byte Engine.
- **Pipelined 2-Cycle 16-bit Byte Engine (`src/braavos_byte_engine.v`):** Backed by `512×16` SRAM #3
  (`u_be_sram`), sharing the CSR bus and 8-bit `WAITEV` wakeup vector with the barrel core and host
  mailbox. In `v0.4+`:
  - **Speculative `pc+1` Fetch-Ahead:** Overlaps the 2-cycle SRAM fetch of `pc+1` with execution of
    `pc`, cutting straight-line ALU/register instructions from ~4–5 cycles down to 2 cycles.
  - **DMA-Aware Prefetch Throttle (`dma_sram3_holdoff`):** Any DMA SRAM #3 grant reloads a 4-bit
    `dma_sram3_holdoff` counter (`15` cycles) driving `u_be.dma_busy_i`, suppressing speculative
    `pc+1` prefetches while DMA is actively streaming SRAM #3 so DMA retains peak bandwidth.
  - **Hardware-Safe Soft Reset (`be_rst_req`):** Pulsing `G_CTRL[10]` gates `be_gnt` and flushes
    any BE-owned reads in the 2-cycle `rd1`/`rd2` bus pipeline (`rd_by_be1`/`rd_by_be2`) so stale
    SRAM/CSR read responses can never corrupt the freshly reset Byte Engine.
- **Ext2 4×4 Crossbar & Dual-Channel Fair-RR Transactional Burst DMA (`ext2_thread_xbar_dma.v`):**
  - Bank-ready fair round-robin arbitration (`rr_prio` on SRAM #3/#4, `tx_rr_last` on shared
    `tx_fifo_wdata`) eliminates static CH0 starvation.
  - **Transactional Checkpoints (`TXN_HOLD` `CTRL[8]`, `TXN_KEEP` `CTRL[9]`, `TXN_UNDO` `CTRL[10]`, `TXN_RESUME` `CTRL[11]`):**
    1-cycle atomic snapshot, commit, rollback (with 1-cycle `rxf_flush_o` / `txf_flush_o`), and resume.
  - **1-FF/ch `addr_sat` & Hardware `wrap=0` Clamp (`v0.4.1`):** In linear mode (`wrap = 0`), a
    fresh start whose `base + eff_len > 512` is clamped in hardware to `eff_len = 512 - base` and
    flags `dma_cfg_err` in `CSR_FIFO_DROP_STAT[11:10]`; reaching address `0x1FF` sets `addr_sat = 1`
    so TX-direction `TXN_HOLD` rewind arithmetic (`unsat_addr = addr_sat ? 512 : dma_cur_addr`)
    computes exact pointers without wraparound error.
  - **Hardware Conflict Rejection (`v0.4.1`):** Attempting to start RX DMA on `T0`/`T1` while
    `pair_mode == 1`, or starting/kicking a channel targeting the same `(tid, dir)` as an already
    active/armed peer channel, is rejected cleanly (`dma_busy <= 0`, `dma_armed_xbar <= 0`,
    `dma_cfg_err <= 1`).

### 8.1 Speculative-SRAM DMA Visibility Contract (`TXN_HOLD` ↔ `TXN_KEEP` / `TXN_UNDO`)

Because BRAAVOS maps SRAM #3 (`0x0000–0x01FF`) and SRAM #4 (`0x6000–0x61FF`) directly without a
shadow buffer, masters must observe the following exact visibility contract while `txn_held == 1`
(between `TXN_HOLD` and `TXN_KEEP` or `TXN_UNDO`):

| DMA Direction | Uncommitted / Speculative Region | Who May Inspect & What They See | What Is Already Committed | Rollback (`TXN_UNDO`) Effect |
|---|---|---|---|---|
| **RX → SRAM (`dir = 1`)** | SRAM words `[txn_chk_addr .. dma_cur_addr - 1]` (mod `512` if `wrap=1`; clamped at `0x1FF` with `addr_sat=1` if `wrap=0`) | **Host SPI** and **Byte Engine** reading that SRAM range **immediately see the speculative writes**. They may read these words to validate frame headers/CRCs before deciding `TXN_KEEP` vs. `TXN_UNDO`, but MUST NOT treat them as durable/committed data until `TXN_KEEP`. | Words prior to `txn_chk_addr` (`< txn_chk_wdone`) are committed; words still inside the thread RX FIFO are uncommitted. | Atomically restores `dma_cur_addr`, `dma_issue_rem`, `dma_words_done`, clears `addr_sat`, and pulses 1-cycle `rxf_flush_o[tid]`. **Does not zero-wipe SRAM** — subsequent DMA writes overwrite the speculative region cleanly. |
| **SRAM → TX (`dir = 0`)** | TX FIFO contents (`hold_eff_tx_q` words) + DMA read/skid pipe (`rd_in_flight + skid_valid`) captured in `hold_tx_rewind`, plus SRAM source window `[txn_chk_addr .. base + eff_len)` | **Host SPI** and **Byte Engine** may read SRAM freely, but MUST NOT mutate `[txn_chk_addr .. base + eff_len)` while `txn_held == 1` if rollback/replay may be issued. | **Any word already pulled by the VLIW thread into `TSR` and shifted onto the physical wire before `TXN_UNDO` is irreversibly committed on the wire** and cannot be retracted. | Atomically rewinds `dma_cur_addr`/`dma_issue_rem`/`dma_words_done` to the checkpoint, clears `addr_sat`/`rd_in_flight`/`skid_valid`, and pulses 1-cycle `txf_flush_o[tid]` (which also blocks same-cycle VLIW `TX_PULL`/`FLOW_PULL_WAIT` from consuming a stale head word). |

---

## 9. Host Port, Strict Bus-Window Decode, and Memory Map

SPI Mode 0 on `ui[7:5]` / `uo[7]`. Command `0x02 addrH addrL dH dL ...` writes 16-bit words with
auto-increment; `0x03 addrH addrL 0x00 ...` reads 16-bit words (only the first read of a
transaction clears `h_spec` and pops FIFOs / latches `TMR_LO`/`TCAP_LO`; read FIFOs and atomic
timestamp LO registers as single-word transactions). Host accesses win bus arbitration over the
Byte Engine with uniform 2-cycle read latency across all four mapped apertures.

### 9.1 Strict Bus-Window Address Decode (`v0.4.1`)

`braavos_v02_top.v` enforces exact aperture decoding with zero address aliasing:

| Window | Decode Predicate | Target | Backing Hardware |
|---|---|---|---|
| `0x0000–0x01FF` | `b_addr[15:9] == 7'b0000_000` | Byte-Engine code/data & DMA Bank 0 (`512×16`) | SRAM #3 (`u_be_sram`) |
| `0x4000–0x43FF` | `b_addr[15:10] == 6'b0100_00` | Barrel core `512×32` code store (even=LO16, odd=HI16) | SRAM #1 & #2 (`u_code_sram_{lo,hi}`) |
| `0x6000–0x61FF` | `b_addr[15:9] == 7'b0110_000` | RLE LA trace buffer & DMA Bank 1 (`512×16`) | SRAM #4 (`u_la_sram`) |
| `0x8000–0x81FF` | `b_addr[15:9] == 7'b1000_000` | CSR aperture (`512` offsets `0x000..0x1FF`) | CSR blocks below |
| *All other addresses* | *Unmapped* | **Unmapped** | **Reads return `0x0000`; writes are silently ignored (0 side effects).** |

Similarly, within `0x8000–0x81FF`, unmapped CSR offsets read `0x0000` and ignore writes.

### 9.2 CSR Map (`0x8000 + offset`)

| Address Range | Target | Backing Hardware |
|---|---|---|
| `0x8000–0x807F` | Thread `0..3` CSRs (`0x20` stride per thread) | Barrel core context bank |
| `0x8080–0x808F` | `G_CTRL` (`0x80`), `G_ID` (`0x81` = `0xC402`), `PINSEL[0..13]` (`0x82..0x8F`) | Top / pin front-end |
| `0x8090–0x80A7` | `CRC0` (`0x90..0x97`), `CRC1` (`0xA0..0xA7`) | Hardware CRC-1..32 units |
| `0x80B0–0x80B6` | Mailbox (`0xB0..0xB1`), `HOST_IRQ` (`0xB2`), `BE_STAT` (`0xB3`), TDM wheel (`0xB4..0xB6`) | Top / barrel core |
| `0x80B8–0x80BC` | Atomic 24-bit timer (`0xB8..0xB9`), atomic `TCAP` (`0xBA..0xBB`), `PIN_OBS` (`0xBC`) | Pin front-end |
| `0x80C0–0x80CF` | 4× Pin-CLC (`0xC0 + 4*c`), `CLC_STAT` (`0xCF`, race-free W1C) | Pin front-end |
| `0x80D0–0x80E9` | 6-rule TCAM (`0xD0 + 4*r`), `TCAM_CTRL` (`0xE8`), `TCAM_STAT` (`0xE9`) | Pin front-end |
| **`0x80F8`** | **`CSR_FIFO_DROP_STAT` (v0.4.1, RO/W1C)** | Top / barrel core / Ext2 |
| **`0x80F9`** | **`CSR_PIN_OD_MASK` (v0.4.1, RW, reset `0x00`)** | Top post-mux pad clamp |
| **`0x80FA`** | **`CSR_HW_REV` (v0.4.1, RO = `0x0401`)** | Top revision ID |
| `0x8100–0x810A` | RLE LA (`0x100..0x104`, `LA_STAT[15]`=`la_wrapped`), glitch fuzzer (`0x108..0x10A`) | LA / fuzzer |
| `0x8110–0x8117` | Ext1 pin glitch filter (`BYPASS`, `MAJ3_EN`, `DEGL_EN`, `THRESH0..2`, `GLITCH_CNT/FLG`) | `u_ext1` (`ext1_pin_glitch_filter.v`) |
| `0x8120–0x812C` | Ext2 `4×4` thread event crossbar (`0x120..0x122`) + Dual-Ch Txn DMA (`0x123..0x12C`) | `u_ext2` (`ext2_thread_xbar_dma.v`) |
| `0x8130–0x8136` | Ext3 TCAM/CLC-triggered autonomous compliance fuzzer | `u_ext3` (`ext3_tcam_auto_fuzzer.v`) |
| `0x8140–0x814E` | 2× `60 MHz` fractional PI-DPLLs (`DPLL0` `0x140..0x146`, `DPLL1` `0x148..0x14E`) | `u_dpll` (`braavos_v02_dpll.v`) |
| `0x8150–0x8154` | Two-device lockstep comparator (`PAIR_CTRL`, `STATUS`, `COUNT`, `FIRST`, `SECOND`) | `u_pair` (`braavos_pair.v`) |

### 9.3 New `v0.4.1` Hardware Safety & Revision CSRs (`0x80F8–0x80FA`)

| CSR | Address | Access / Reset | Bit Fields |
|---|---|---|---|
| `CSR_FIFO_DROP_STAT` | `0x80F8` | RO / W1C (`0x0000`) | `[3:0]` `tx_drop[3:0]` (TX FIFO push-while-full), `[7:4]` `rx_drop[3:0]` (RX FIFO push-while-full), `[8]` `h2b_drop` (Host→BE mailbox drop), `[9]` `b2h_drop` (BE→Host mailbox drop), `[11:10]` `dma_cfg_err[1:0]` (CH0/CH1 `wrap=0` bounds clamp, `pair_mode` RX-DMA rejection, or peer conflict rejection), `[15:12]` reserved (`0`). Race-free W1C: concurrent hardware drop/error beats clear. |
| `CSR_PIN_OD_MASK` | `0x80F9` | RW (`0x0000`) | `[7:0]` hard post-mux open-drain clamp mask for `uio[7:0]`, `[15:8]` reserved (`0`). When bit `i == 1`, `uio_out[i] = 0` and `uio_oe[i] = final_uio_oe[i] & ~final_uio_out[i]`, enforced *after* Pin Crossbar, TCAM, LA fuzzer, and Ext3. |
| `CSR_HW_REV` | `0x80FA` | RO (`0x0401`) | `[15:0]` hardware revision ID = `0x0401` (`v0.4.1`). Reads `0x0000` on pre-`v0.4.1` (`v0.3`/`v0.4.0`) hardware, allowing `rp2350_loader.py:verify_profile()` to prevent loading newer images onto older chips. |

Per-thread CSR offsets (`0x8000 + 0x20 * tid`): `+0x00 T_CTRL`, `+0x01 T_PC_CFG`, `+0x02 T_DIV`,
`+0x03 T_SHIFT`, `+0x04 T_LANECFG`, `+0x05 T_LANEIN0`, `+0x06 T_LANEIN1`, `+0x07 T_TXDATA`,
`+0x08 T_RXDATA`, `+0x09 T_XREG`, `+0x0A T_YREG`, `+0x0B T_STATUS`. Full bit-field definitions
live in `v02/spec/isa_spec.py` and `v02/sw/v02_defs.py`.

---

## 10. Control Precedence & Collision Table (`v0.4.1` RTL Contract)

Every same-cycle control collision in BRAAVOS `v0.4.1` has deterministic, verified single-edge RTL
precedence:

| # | Collision Scenario | Exact Hardware Precedence & Behavior | RTL Source |
|---:|---|---|---|
| **1** | **Simultaneous `START` / `STOP` / `TRAP` on a VLIW thread** | Direct `T_CTRL` CSR write executes last (`t_running <= wdata[0]`; W1C `t_irq`/`t_trap` preserves same-cycle `ex_set_irq` / `trap_req && !eff_start`). Between global/crossbar controls: **`eff_start` (`g_start \| xbar_start`) > `g_stop` & `trap_req` > normal `EX`/`IF`/`FLOW_HALT`**. When `eff_start[i]==1`, the thread starts cleanly at `t_start_pc`, clears `t_trap`/`t_irq`/`RPT`/RX FIFO, and squashes IF/ID/EX. When `eff_start[i]==0` and `g_stop[i] && trap_req[i]`, `t_running` drops to `0` while `trap_req` still redirects `t_pc <= t_trap_pc`, sets `t_trap <= 1`, and clears `RPT`/`dly`/`wait60`. | `braavos_v02_barrel_core.v:1079-1150` |
| **2** | **Simultaneous TCAM hit vs. sticky status clear** | **Hit wins over `TCAM_CTRL[5]` (`clr_stat`):** `tcam_hit_mask <= tcam_win_onehot` and `tcam_fire_cnt <= 8'd1` (never drops a same-cycle hit). For `TCAM_CTRL[4]` (`clr_ovr`), the CSR write clears `ovr_hold_en <= 0` and `ovr_pulse_en <= 0` after the TCAM action block (clear wins for pin overrides); `TCAM_CTRL[3]` (`set_state`) overrides `tcam_state`. | `braavos_v02_pin_fe.v:391-464` |
| **3** | **Simultaneous Pin-CLC fire vs. W1C clear / reconfiguration** | **W1C clear (`CSR_CLC_STAT`):** Same-cycle fire wins: `clc_latched <= (clc_latched & ~csr_wdata[7:4]) \| clc_fire_now`. **Reconfiguration (`CLC_CFG` write):** New `clc_cfg` write clears `clc_scnt <= 0` and `clc_out_r <= 0` (overriding evaluation state for next cycle); any rising `clc_fire_r`/`clc_latched`/`tcap` evaluated from the prior config on that cycle still latches cleanly. | `braavos_v02_pin_fe.v:286-288, 363-386, 436-448` |
| **4** | **Byte Engine `be_rst_req` (`G_CTRL[10]`) vs. in-flight SRAM/CSR read** | **Hardware drain + grant gate wins:** `be_gnt = be_req & ~h_req & ~be_rst_req` immediately blocks new BE grants. Both `be_rst_now` (write cycle) and `be_rst_req` (reset cycle) squash BE-owned stages in the 2-cycle read pipe (`rd1`, `rd2`, `rd_by_be1`, `rd_by_be2`), guaranteeing **zero stale `bus_rvalid`** reaches the reset Byte Engine while Host SPI reads (`rd_by_be1 == 0`) complete undisturbed. | `braavos_v02_top.v:78, 86, 539, 643-646` |
| **5** | **DMA `xbar_dma_kick_i` vs. CSR `START`/`ABORT`/`TXN_HOLD`/`TXN_KEEP`/`TXN_UNDO`/`TXN_RESUME`** | **CSR write strictly overrides same-cycle `xbar_dma_kick_i`.** Within a single `DMA_CTRL` write, priority is: **`ABORT` (`[1]`) > `start_reject` (pair/peer conflict → `dma_cfg_err`) > `START` (`[0]`, with optional `TXN_*` modifiers; active-channel resume without undo is ignored while honoring orthogonal `TXN_HOLD`) > `TXN_UNDO` (`[10]`, requires `txn_held`, optional `TXN_RESUME`/`TXN_HOLD`) > `TXN_KEEP` (`[9]`) > `TXN_HOLD` (`[8]`)**. | `ext2_thread_xbar_dma.v:362-480` |
| **6** | **Live VLIW `TX_PULL` / `FLOW_PULL_WAIT` vs. `txf_flush_i` (`TXN_UNDO`)** | **`txf_flush_i` wins at BOTH FIFO and VLIW consumer:** Inside `braavos_fifo`, `flush_i` resets `rp = wp = cnt = 0` regardless of `push`/`pop`. Inside `braavos_v02_barrel_core`, `eff_txf_empty = txf_empty \| txf_flush_i` and `txf_pop[ex_tid] = do_tx_pop & ~txf_flush_i[ex_tid]` prevent latching or transmitting any stale head word (`FLOW_PULL_WAIT` stalls; `TX_PULL` becomes a no-op). | `braavos_v02_barrel_core.v:364, 777`; `braavos_fifo.v:41-44` |
| **7** | **Post-mux hardware OD clamp (`CSR_PIN_OD_MASK`) vs. TCAM/LA/Ext3/crossbar overrides** | **Post-mux OD clamp strictly wins at the final pad.** Layering order: `Core lane od_mask → Crossbar → TCAM hold → TCAM pulse → LA Glitch Fuzzer → Ext3 Auto-Fuzzer → CSR_PIN_OD_MASK`. Whenever `pin_od_mask[i] == 1`, `uio_out[i] = 0` and `uio_oe[i] = final_uio_oe[i] & ~final_uio_out[i]`, making push-pull HIGH (`uio_out[i] && uio_oe[i]`) physically impossible. | `braavos_v02_top.v:435-441` |
| **8** | **FIFO `push && full && pop` policy** | **`full` is evaluated *before* `pop`:** `do_push = push && (cnt != 3'd4)`. On a full `4×16` FIFO (`cnt == 4`), simultaneous `push` + `pop` completes the `pop` (`cnt <= 3`), drops the `push`, and asserts the corresponding drop flag (`tx_drop`, `rx_drop`, `h2b_drop`, `b2h_drop`). Sticky `CSR_FIFO_DROP_STAT` (`0x80F8`) is race-free W1C: a same-cycle drop/error event beats a concurrent W1C clear. | `braavos_fifo.v:24-28`; `braavos_v02_barrel_core.v:239-240`; `braavos_v02_top.v:532-538, 554-557` |
| **9** | **Live Host IMEM read/write (`host_code_en`) vs. VLIW instruction fetch** | **Host IMEM wins the single-port dual-SRAM for 1 clock cycle:** `if_can_fetch` / `if_will_fetch` gate on `!host_code_en`, stealing 1 IF slot from the active wheel thread (`+k·L` cycle slip, zero instruction corruption). In host software, `rp2350_loader.py:load_vliw_program()` **refuses live IMEM writes whenever `G_CTRL[3:0] != 0`** unless `force_live_reload=True` is explicitly passed (emitting a warning). | `braavos_v02_barrel_core.v:288-294, 839-841, 934`; `rp2350_loader.py:877-910` |
| **10** | **`HOST_IRQ` (`CSR_HOST_IRQ`, `0x80B2`) clear vs. simultaneous hardware IRQ pulse** | **Hardware event wins over software clear:** writing `0` to `CSR_HOST_IRQ` executes `host_irq <= b_wdata[0] \| core_host_irq_pulse`, so a same-cycle `FLOW_IRQ` host interrupt pulse is never lost. | `braavos_v02_top.v:553, 567` |

---

## 11. Post-PnR Area, Timing, and Sign-Off Evolution

Official Tiny Tapeout `ttihp27a` Cloud CI hardening (`LibreLane 3.1.0`, `IHP-Open-PDK sg13cmos5l`,
8×4 tiles `1724.16 × 710.64 µm`, `16.667 ns` / `60 MHz` clock):

| Metric | `v0.3.3` (`5c15dbb`, CI `52182769925`) — **EXTRACTED** | `v0.4.0` (`bfd2169`, CI `52624177553`) — **EXTRACTED** | **`v0.4.1` (`734b7c4`, CI `53101752250`) — EXTRACTED (`53/53` PASS)** |
|---|---:|---:|---:|
| Standard-cell instances | `45,854` (`91,027` total) | `48,186` (`91,723` total) | **`46,294`** |
| Sequential cells (FFs) | `4,210` | `4,283` | **`4,334`** |
| Inferred latches / `negedge clk` | `0` / `0` | `0` / `0` | **`0` / `0`** |
| `512×16` IHP SRAM macros | `4` (`4 KiB`) | `4` (`4 KiB`) | **`4` (`4 KiB`)** |
| Total die utilization | `70.65%` (`65.47%` stdcell) | `72.81%` (`68.01%` stdcell) | **`69.92%`** |
| `60 MHz` STA setup WS (slow / typ / fast) | `+1.239 ns` (`64.82 MHz`) / `+6.887 ns` / `+9.676 ns` | `+1.615 ns` (`66.44 MHz`) / `+7.184 ns` / `+9.961 ns` | **`+1.167 ns` (`64.52 MHz`) / `+6.742 ns` / `+9.685 ns`** |
| `60 MHz` STA hold WS (fast / typ / slow) | `+0.116 ns` / `+0.334 ns` / `+0.727 ns` | `+0.109 ns` / `+0.303 ns` / `+0.656 ns` | **`+0.109 ns` / `+0.305 ns` / `+0.611 ns`** |
| Slow max-slew flags (total / SRAM `.lib` pins) | `48` / `5` SRAM | `61` / `2` SRAM (`0` fast SRAM) | **`49` (`0.75 ns` advisories) / `0` SRAM (`0/0/0` all corners)** |
| Max-fanout / Max-cap (all 3 corners) | `0` / `0` | `0` / `0` | **`0 / 0`** |
| DRC / LVS / Antenna / Precheck / GL | `0` / `0` / `0` / `10/10` / `8/8` | `0` / `0` / `0` / `10/10` / `8/8` + `42/42` 3-corner SDF | **`0` / `0` / `0` / `10/10` / `8/8` + `100%` (`93,446/93,446`) 3-corner SDF + `4,433/4,433` routed `RTL===GL`** |
| IR drop & typ power | `0.345 mV` / `0.444 mV`, `22.44 mW` | `0.318 mV` / `0.329 mV`, `22.75 mW` | **`0.272 mV` worst static (`100%` `VPWR`/`VGND`), `22.70 mW`** |

Full provenance, slew footnotes, limitations, and physical/board modeling budgets are documented in
[`EVIDENCE_LEDGER.md`](EVIDENCE_LEDGER.md), [`PHYSICAL_TIMING_AND_PMODS.md`](PHYSICAL_TIMING_AND_PMODS.md),
[`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md), and [`HISTORY.md`](HISTORY.md).

---

## 12. Integrated Hardware Extensions, Legacy `src/` Files, and Standalone Archive

In `v0.4.1`, the following hardware modules are **instantiated and active** inside
`v02/rtl/braavos_v02_top.v` (and mirrored byte-for-byte in `src/`):

- **`u_ext1` (`ext1_pin_glitch_filter.v`, CSRs `0x8110..0x8117`):** Per-pin `60 MHz` Majority-3
  voter and symmetric EMI deglitcher (defaults to 0-cycle bypass on reset).
- **`u_ext2` (`ext2_thread_xbar_dma.v`, CSRs `0x8120..0x812C`):** 1-cycle `4×4` thread event
  crossbar + dual-channel fair-RR transactional burst DMA (`TXN_HOLD`/`TXN_KEEP`/`TXN_UNDO`/`TXN_RESUME`,
  1-FF/ch `addr_sat`, hardware `wrap=0` clamp, and `pair_mode`/peer conflict guards).
- **`u_ext3` (`ext3_tcam_auto_fuzzer.v`, CSRs `0x8130..0x8136`):** TCAM/Pin-CLC-triggered
  autonomous compliance fuzzer with simultaneous RLE logic analyzer trigger (`ext3_la_trig`).
- **`u_dpll` (`braavos_v02_dpll.v`, CSRs `0x8140..0x814E`):** Dual `60 MHz` continuous fractional
  phase-nudge PI-DPLLs for hardware clock recovery (`[-4.0%, +4.25%]` tracking verified on 10BASE-T).
- **`u_pair` (`braavos_pair.v`, CSRs `0x8150..0x8154`):** Two-device lockstep stream comparator
  comparing Thread 0 and Thread 1 RX streams on-chip and returning a 12-byte SPI verdict burst.

> **Honest Note on Unused Diagnostic Wires & Inactive Legacy `v0.1` Files:**
> - Auxiliary top-level status wires `ext1_glitch_evt`, `ext3_fuzz_active`, `xbar_doorbell_pend`,
>   and internal CSR hit signals are explicitly tied to `_unused_top` in
>   `v02/rtl/braavos_v02_top.v:670-672` (alongside `ena`). All corresponding subsystems remain
>   fully observable via software CSRs (`CSR_EXT1_GLITCH_CNT` `0x8116`, `CSR_EXT1_GLITCH_FLG`
>   `0x8117`, `CSR_EXT2_XBAR_STAT` `0x8122`, and `CSR_EXT3_STAT` `0x8135`).
> - Three legacy `v0.1` Verilog files (`src/project.v`, `src/braavos_bit_engine.v`, and
>   `src/braavos_store.v`) are **inactive** and excluded by `info.yaml` `source_files`; they remain
>   untouched in `src/` solely to preserve the frozen `v0.4.1-silicon` tree.

`v02/extensions/` retains standalone reference copies of `ext1`–`ext3` plus the optional
`ext4_stream_codec_lut.v` (4B/5B + LUT codec), which is **not** instantiated in `braavos_v02_top.v`.
See [`v02/extensions/README.md`](../v02/extensions/README.md).
