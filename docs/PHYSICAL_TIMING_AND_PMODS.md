# Physical-Layer Timing Budgets, Board Bring-Up Limits, External Pmods, and Sign-Off Forensics

This engineering reference covers practical board bring-up, electrical limits, clock accuracy,
reset/deselection handling, embedded logic-analyzer observability, external Pmod BOMs, and
post-route EDA sign-off forensics for **BRAAVOS `v0.4.1` (`tt_um_lucasew0_braavos_v02`,
`G_ID = 0xC402`, `CSR_HW_REV = 0x0401`)** on Tiny Tapeout `ttihp27a` (IHP `sg13cmos5l`, 8×4 tiles,
`60 MHz`), together with extracted sign-off baselines from frozen `v0.4.0` (`bfd2169`, CI Run
`52624177553`) and archived `v0.3.3` (`5c15dbb`, CI Run `52182769925`).

> ### Provenance Classification Legend (Used Throughout This Document)
> Every physical quantity below is explicitly tagged by its evidence source (see also
> [`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md) and [`HISTORY.md`](HISTORY.md)):
> - **`EXTRACTED (OpenSTA/RCX)`** — Measured directly from post-route RC-extracted netlists,
>   3-corner OpenSTA/OpenROAD reports, KLayout DRC, Netgen LVS, and back-annotated SDF post-layout
>   simulation on routed layouts (`v0.4.1-silicon` frozen `734b7c4` original GDS CI `53101752250`
>   & GDS reverification CI `53217822005` on `6b52869`; historical baselines `v0.4.0` CI
>   `52624177553` and `v0.3.3` CI `52182769925`).
> - **`MODELED (board/pad budget)`** — Analytical or simulation-derived system budget for Tiny
>   Tapeout mux/pad round-trip delay, output jitter, PCB skew, pull-up RC rise time, external
>   transceiver loop delay, framed Host SPI service curves, and RP2350 crystal accuracy.
> - **`UNMEASURED (pending fabricated silicon)`** — True on-bench electrical measurements on
>   fabricated `ttihp27a` dies (real wafer PVT Fmax, pad drive/slew/jitter on PCB, quiescent/dynamic
>   supply current, ESD/EMI noise floor).

---

## 1. IHP SG13CMOS5L Pad, Mux, Synchronizer, and Observability Budgets

### 1.1 Pad, Mux & Clock-Domain Floor

| Physical Parameter | Value | Provenance | Engineering Implication |
|---|---|---|---|
| System clock period (`clk = 60 MHz`) | `16.667 ns` | `EXTRACTED (OpenSTA/RCX)` | `v0.4.0` (`bfd2169`) slow Fmax **`66.44 MHz`** (`+1.615 ns` setup WS, `+0.109 ns` fast hold WS); `v0.4.1` (`734b7c4`, CI `53101752250`) slow Fmax **`64.52 MHz`** (`+1.167 ns` setup WS, `+0.109 ns` fast hold WS, `0/0/0` SRAM `.lib` slew, `0/0/0` max-fanout, `0.272 mV` IR drop, `53/53` strict sign-off PASS). |
| TT mux + CMOS5L pad round-trip delay | `~10 ns` (`~5 ns` in + `~5 ns` out) | `MODELED (board/pad budget)` | Adds directly to Host SPI MISO setup and external SPI Target turnaround. |
| TT mux + pad maximum toggle rate | `~66 MHz` | `MODELED (board/pad budget)` | Comfortably above BRAAVOS's `30 MHz` max synchronous pin toggle (`20 MHz` for 10BASE-T). |
| TT mux + pad output jitter | `2–4 ns` pk-pk (`"a few ns"`) | `MODELED (board/pad budget)` | Must be budgeted on top of `±1` clk (`16.67 ns`) 2-FF input synchronizer quantization. |
| 2-FF input synchronizer latency (`ui[7:0]`, `uio[7:0]`) | `2–3` clks (`33.3–50.0 ns`) | `EXTRACTED (OpenSTA/RCX)` | Verified `16/16` routed 2-FF CDC clean on post-layout netlists (`v02/verif/results/cdc_audit_gl_v041.json`, `v02/verif/results/cdc_audit_v034.json`). |
| **Short-pulse observability floor (edge-latched)** | **`≥ 16.67 ns` (`1 clk`)** | `MODELED (board/pad budget)` | External pulses wider than `1 T_clk + t_su + t_h` (`> 16.67 ns`) are guaranteed to cross the 2-FF synchronizer and be captured by `60 MHz` edge latches (`WM_EDGE_RISE`/`WM_EDGE_FALL`), Pin-CLC, TCAM, or the `60 MHz` RLE LA. |
| **Short-pulse observability floor (unlatched TDM poll)** | **`≥ 16.67 × N ns` (`N` clks)** | `MODELED (board/pad budget)` | Unlatched level polling (`FLOW_JPIN`, `WM_PIN_0`/`WM_PIN_1`) samples only on the thread's TDM slot spacing `N = d_max` (e.g. `66.67 ns` at `N = 4` balanced wheel `[0,1,2,3]`, `50.0 ns` at `N = 3`). Use edge latches or Pin-CLC for narrower pulses. |
| **Host SPI conservative startup & framed rate (`H3`)** | **`5 MHz` default (`~99.3 kw/s`) / `≤ 7.5 MHz` max (`~148.5 kw/s`)** | `MODELED (board/pad budget)` | Hard 2-FF + pad ceiling is `≤ 7.5 MHz` (`clk/8`, `66.7 ns` half-SCK vs `43–60 ns` RT+sync). `5 MHz` (`100 ns` half-SCK) leaves `≥ 40 ns` setup margin. Modeling full CSR framing (1 cmd + 2 addr + 1 dummy + 2 CS SCK cycles + 4-clk contention = `604` clks/word @ `5 MHz`, `404` clks/word @ `7.5 MHz`) gives `99,338 w/s` (`5 MHz`) and `148,515 w/s` (`7.5 MHz`). |
| `rst_n` assert & release pulse width | **Min `≥ 2` clks (`33.4 ns`), Rec `≥ 16` clks (`266.7 ns`)** | `EXTRACTED (OpenSTA/RCX)` (RTL) / `MODELED (board/pad budget)` (board) | Synchronous 2-FF reset (`rst_a <= ~rst_n; rst <= rst_a`) requires `≥ 2` rising `clk` edges low and `≥ 2` high before `CS_n` falls; `≥ 16` clocks guarantees clean margin across RP2350 GPIO skew. |
| True wafer PVT Fmax, pad slew, pin jitter, and supply current | *Awaiting fabricated dies* | `UNMEASURED (pending fabricated silicon)` | Replace modeled budgets with oscilloscope/VNA bench measurements once `ttihp27a` chips return. |

### 1.2 Embedded RLE Logic Analyzer (`SRAM #4`) Capture Bandwidth & Wrap Behavior

| Parameter | Specification | Provenance | Notes |
|---|---|---|---|
| Sampling rate & buffer depth | `60 MHz` (`16.667 ns`/sample), `512 × 16-bit` words (`SRAM #4`) | `EXTRACTED (OpenSTA/RCX)` | Dedicated macro `u_la_fuzz.u_la_sram`; arbitration priority `LA write > Host/BE > Ext2 DMA`. |
| **8-channel mode (`mode_4ch = 0`)** | `{run_len_m1[7:0], sample[7:0]}` (`1–256` clks/word) | `EXTRACTED (OpenSTA/RCX)` | Captures `512` clks (`8.53 µs`, worst-case transition every clock) up to `131,072` clks (`2.18 ms`, idle/sparse transitions). |
| **4-channel mode (`mode_4ch = 1`)** | `{run_len_m1[11:0], sample[3:0]}` (`1–4,096` clks/word) | `EXTRACTED (OpenSTA/RCX)` | Captures `512` clks (`8.53 µs` worst-case) up to `2,097,152` clks (`34.95 ms` sparse transitions). |
| **Ring-buffer wrap indicator (`v0.4.1`)** | Sticky `LA_STAT[15]` (`la_wrapped`) + `LA_STAT[9:0]` (`la_wptr`) | `EXTRACTED (OpenSTA/RCX)` (RTL) | When `la_wrap = 1` and capture exceeds 512 words, `LA_STAT[15]` latches `1`. Host reads `[wptr..511]` followed by `[0..wptr-1]` for exact chronological reconstruction (handled automatically by `rp2350_loader.py:dump_la_rle()`). |
| Live capture bandwidth limit | Lossless at `1` word/clk (`60 Mwords/s`) | `EXTRACTED (OpenSTA/RCX)` | `LA write` has strict top priority on SRAM #4, so back-to-back single-cycle pin transitions never drop samples; Host/DMA reads of SRAM #4 should wait for `LA_STAT.done` (or stop LA first). |

---

## 2. Per-Protocol Board Bring-Up & Electrical Reference Table

All pin assignments below match the reference `.bproto` / `v02/examples/` / `v02/verif/` configurations
at `clk = 60 MHz` (`T_clk = 16.667 ns`). Physical timing margins are **`MODELED (board/pad budget)`**
backed by RTL/post-layout simulation; on-PCB electrical compliance is **`UNMEASURED (pending fabricated silicon)`**.

| Protocol | Default Pin Map & Directions | Electrical Mode & Pull-Ups | External PHY / Transceiver | Clock Accuracy Budget | Timing Margin / Practical Limit | First Expected Bring-Up Waveform |
|---|---|---|---|---|---|---|
| **UART** (`9.6k–1.5 Mbps`, 8N1) | `TX`: `uo[0]` (out) or `uio[0]` (out)<br>`RX`: `ui[0]` (in) or `uio[1]` (in) | Push-pull `3.3V` CMOS (idle HIGH; pre-load `T_LANECFG` before `PINSEL`) | None (direct `3.3V` UART or USB-UART adapter) | `≤ ±2%` (`±20,000 ppm`); RP2350 `+92 ppm` crystal has `> 200×` margin | `±1` clk (`16.67 ns` = `2.5%` @ 1.5M) + `2–4 ns` pad jitter (`<0.6%`) stays within `±4%` UART framing budget | Idle HIGH → `1`-bit LOW start → 8 LSB-first data bits → `1`-bit HIGH stop (e.g. `0x55` alternating square wave at exact bit period) |
| **SPI** (Host Port & Protocol Ctrl/Tgt) | **Host:** `ui[7]=SCK` (in), `ui[6]=CS_n` (in), `ui[5]=MOSI` (in), `uo[7]=MISO` (out)<br>**Proto:** `uio[0]=MOSI`, `uio[1]=SCLK`, `uio[2]=MISO`, `uio[3]=CS_n` | Push-pull `3.3V` CMOS (`CS_n` idle HIGH) | None (optional `22–33 Ω` series damping) | Synchronous (no ppm limit) | **Host:** `4–6 MHz` rec (`5 MHz` default; `≤ 7.5 MHz` / `clk/8`). **Ctrl:** `1.875–5 MHz` (`~43–60 ns` MISO RT+sync). **Tgt:** `≤ 3–5 MHz` (`~60–77 ns` SCK→MISO RT) | **Host:** `0x03 80 81 00` returns `0xC402` (`G_ID`); `0x03 80 FA 00` returns `0x0401` (`CSR_HW_REV`). **Proto:** `CS_n` falls, `SCLK` toggles 8× per byte with `MOSI` stable on rising edge |
| **I2C** (`100k` / `400k` / `1M` FM+) | `SDA`: `uio[0]` (bidir OD)<br>`SCL`: `uio[1]` (bidir OD) | **Open-drain** (`CSR_PIN_OD_MASK = 0x03` + `T_LANECFG.od_mask`); **`4.7 kΩ`** (`100 kHz`) or **`2.2 kΩ`** (`400 kHz` / `1 MHz`) pull-ups to `3.3V` | None (external pull-ups only) | Synchronous (pull-up RC sets rise time `t_r`) | `~10 ns` pad RT + `33.3–50 ns` sync + `16.7 ns` TCAM ACK (`~65–77 ns`) meets `t_VD;ACK` (`3.45 µs` / `900 ns` / `450 ns`). Post-mux `CSR_PIN_OD_MASK` proves `!(oe & out)` | Idle `SDA=1, SCL=1` → START (`SDA` falls while `SCL=1`) → 7-bit addr + R/W → 9th-clock LOW ACK → STOP (`SDA` rises while `SCL=1`) |
| **1-Wire** (Standard `15.4 kbps` / Overdrive) | `DQ`: `uio[0]` (bidir OD) | **Open-drain** (`CSR_PIN_OD_MASK = 0x01` + `T_LANECFG.od_mask`); **`4.7 kΩ`** pull-up to `3.3V` (`2.2 kΩ` for long cable) | None (external pull-up only) | `≤ ±5%`; RP2350 `+92 ppm` crystal ample | `1 µs` slot resolution (`60` clks) gives `< 0.2%` quantization error against `60 µs` slots and `480 µs` reset pulse | Reset pulse: `DQ` pulled LOW `480 µs`, released HIGH `15–60 µs`, slave pulls LOW `60–240 µs` presence pulse |
| **ARM SWD** (Serial Wire Debug, `1–3.75 MHz`) | `SWDIO`: `uio[0]` (bidir push-pull w/ turnaround Hi-Z)<br>`SWCLK`: `uio[1]` (out) | Push-pull `3.3V` CMOS with `10–47 kΩ` weak pull-up on `SWDIO` during 1-cycle turnaround Hi-Z | None (direct `3.3V` target SWD header) | Synchronous | `SWCLK` driven by BRAAVOS; `SWDIO` target response incurs `~43–60 ns` RT+sync → clean up to `3.75 MHz` (`133 ns` half-period) | `≥ 50` `SWCLK` cycles `SWDIO=1` line reset → `0xE79E` JTAG-to-SWD switch → `0xA5` DPIDR read request → `3`-bit `OK` (`0b001`) ACK + 32-bit DPIDR (e.g. `0x2BA01477`) + odd parity |
| **USB 1.1 Low-Speed** (`1.5 Mbps`, NRZI) | `D+`: `uio[0]` (bidir)<br>`D−`: `uio[1]` (bidir) | Push-pull differential (`J`/`K`/`SE0`) during TX, Hi-Z during RX; **`1.5 kΩ`** pull-up on `D−`→`3.3V` (device mode) + **`22 Ω`** series resistors on `D+`/`D−` | Passive resistor network + optional ESD array (`USBLC6-2SC6`); length-match `D+`/`D−` traces on adjacent `uio` pins | USB 1.1 LS spec `±1.5%` (`±15,000 ppm`); RP2350 `+92 ppm` crystal has `> 160×` margin | `666.7 ns` UI; `2–4 ns` pad jitter `<0.6%` UI (`±10 ns` budget); on-chip PI-DPLL tracks `±1.5%` drift + Ext1 filters EMI. Avoid `> 10 ns` `D+`/`D−` PCB skew (prevents false 1-clk `SE0`) | Idle `J` (`D−=1, D+=0`) → SYNC `KJKJKJKK` → PID byte (`SETUP`/`IN`/`OUT`/`ACK`) → payload + CRC5/16 → `EOP` (`2` bit times `SE0` `00` + `1` bit `J`) |
| **10BASE-T Ethernet** (`10 Mbps` Manchester) | `TX+`/`TX−`: `uio[0]`/`uio[1]` (out)<br>`RX+`/`RX−`: `uio[2]`/`uio[3]` (in) | Push-pull `3.3V` differential TX (`TX_DIFF_PEEK`/`SHIFT`, `TX_IDLE_DIFF` at EOF); `50.0 ns` half-bit (`20 MHz` max toggle) | Differential driver/receiver (`AM26LV31`/`AM26LV32` or `SN65LVDS31`/`32` or resistor driver + `TLV3502`) + **`1:1` Ethernet magnetics** (`H1102NL` / `HR911105A`) + `49.9 Ω` terminations | **TX:** **External `≤ ±50 ppm` `60.000 MHz` crystal/oscillator REQUIRED** for strict IEEE 802.3 `±100 ppm` TX compliance.<br>**RX:** On-chip PI-DPLL tracks **`[-4.0%, +4.25%]`** (`400×` IEEE spec; works on RP2350 `+92 ppm` clock) | `50.0 ns` half-bit; `2–4 ns` pad jitter (`4–8%`) fits inside IEEE `±11 ns` jitter budget. Do not stack `±1.5%` clock drift atop uncalibrated `16.67 ns` edge doubt (`5/5` pass at IEEE `±100 ppm`) | `100 ns` Normal Link Pulses (`NLP`) every `16 ms` (or immediate frame): `7`-byte `0x55` preamble + `0xD5` SFD (Manchester transitions every `50/100 ns`) → Ethernet header + FCS → `250 ns` TP_IDL |
| **CAN 2.0A** (`≤ 1 Mbps`) | `TXD`: `uio[0]` (out)<br>`RXD`: `uio[1]` (in) | Push-pull `3.3V` CMOS to external CAN transceiver (idle recessive HIGH) | **`3.3V` CAN transceiver** (`SN65HVD230` / `TCAN330`) + **`120 Ω`** differential bus terminator (`CANH`–`CANL`) + `100 nF` bypass cap | `≤ ±0.5%` (`±5,000 ppm`) at `1 Mbps`; RP2350 `+92 ppm` crystal has `> 50×` margin | `1,000 ns` bit @ `1 Mbps`; `~10 ns` TT pad + `~150–250 ns` transceiver loop fits within propagation segment (sample at `75–80%`). `Pin-CLC0` sustain (`sustain=4`) absorbs `±1` clk doubt | Idle HIGH (recessive) → `1`-bit LOW Start-of-Frame → 11-bit ID + RTR/IDE/DLC + data + CRC-15 → recessive CRC delimiter → dominant ACK slot → 7-bit EOF |
| **AETHER-16** (`1.500 Mbps` stateful FD + TCAM reflex) | `RX`: `ui[0]` (in)<br>`CTS_N`: `ui[1]` (in)<br>`TX`: `uo[0]` (out)<br>`FAULT_IN`: `uio[0]` (in)<br>`KILL_OUT`: `uio[1]` (out) | Push-pull `3.3V` CMOS (`RX`/`TX` idle HIGH; `CTS_N` active-high egress stall; `FAULT_IN`/`KILL_OUT` active-high) | None (direct `3.3V` CMOS loopback or peer MCU/FPGA) | `≤ ±2%` (`40` clks/bit @ `60 MHz`); RP2350 `+92 ppm` crystal ample | Full-duplex `1.500 Mbps` framed 6-byte request/reply (CRC-16/USB `0xA001` reflected) + concurrent `T2` SPI & `T3` UART. Hardware TCAM asserts `KILL_OUT` in **`3` clks (`50.0 ns`)** vs software polling | Send `[0xA5, (seq<<4)\|0x1, payL, payH, crcL, crcH]` on `ui[0]` → receive `[0x5A, (seq<<4)\|0x1, payL, payH, rcrcL, rcrcH]` on `uo[0]`; pulse `uio[0]=1` → `uio[1]` latches HIGH within `~60–67 ns` (incl. pad+sync) |

---

## 3. Clock Source & Frequency Accuracy (`60 MHz`)

| Clock Source | Accuracy | Provenance | Duty Cycle / Jitter | Suitability |
|---|---|---|---|---|
| **TT Demo Board RP2350 (`120 MHz / 2` integer PWM)** | **`+92 ppm`** typical crystal | `MODELED (board/pad budget)` (demo board crystal spec/bench) | Exact `50%` duty cycle, zero fractional-divider jitter | Suitable for **all general protocols** (UART, SPI, I2C, 1-Wire, ARM SWD, CAN, USB 1.1 LS `±15,000 ppm`, AETHER-16, WS2812B) and for **10BASE-T RX** (PI-DPLLs track `[-4.0%, +4.25%]`). Leaves only `~8 ppm` margin vs. IEEE 802.3 10BASE-T **`±100 ppm`** TX tolerance across temperature/aging. |
| **External `60.000 MHz` CMOS Oscillator (`≤ ±50 ppm` or `±25 ppm`)** | **`±25` to `±50 ppm`** | `MODELED (board/pad budget)` | Clean `50%` CMOS clock | **Required for strict IEEE 802.3 10BASE-T TX interoperability** with commercial Ethernet switches/PHYs requiring guaranteed `≤ ±100 ppm` transmit frequency tolerance. |

---

## 4. Reset (`rst_n`), Deselection Behavior, and Host Reload Protocol

### 4.1 Synchronous 2-FF `rst_n` Behavior
In `v02/rtl/braavos_v02_top.v:43-47`:
```verilog
reg rst_a, rst;
always @(posedge clk) begin
  rst_a <= ~rst_n;
  rst   <= rst_a;
end
```
- **Structural CDC audit (`EXTRACTED (OpenSTA/RCX)`):** `rst_n` passes with one explicit advisory
  (`PASS_WITH_ADVISORY` in `v02/verif/results/cdc_audit_v034.json`): the single-input unate
  inverter before `rst_a` is physically glitch-free with zero bypass fanout on both RTL and the
  routed post-layout netlist.
- **Minimum & recommended pulse width:** Because `rst` is synchronous, **`rst_n` MUST remain low
  across at least `2` rising `clk` edges** (`≥ 33.4 ns` at `60 MHz`; **recommend `≥ 16` clocks** =
  `266.7 ns`) for internal `rst` to assert, clear all CSRs/FIFOs/crossbar/Pin-CLC/TCAM/LA/DMA state,
  clear `CSR_PIN_OD_MASK = 0x00` and `CSR_FIFO_DROP_STAT = 0x0000`, and drive **`uio_oe = 8'h00`**
  (all bidirectional pins safely Hi-Z).
- **Release timing:** Hold `rst_n = 1` for at least `2` rising `clk` edges (**recommend `≥ 16`
  clocks**) before driving the first Host SPI `CS_n` falling edge.

### 4.2 Deselection & Volatility
- Tiny Tapeout project deselection disconnects/gates the tile design, and the four IHP
  `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM macros have **no hardware reset** and lose all contents
  when unpowered.
- Randomized flop power-up immunity (`4,309` FFs across `ALL-0`, `ALL-1`, `ALL-X`, and 4 random
  seeds) passed `18/18` (`0` X-leakage cycles) in post-synthesis GL simulation
  (`v02/verif/synth_gl_randinit_results.json`, **`EXTRACTED (OpenSTA/RCX)`** GL netlist), confirming
  clean startup whenever the reload sequence below is executed.
- **Mid-session deselection / SPI fault recovery:** Whenever the chip is deselected or a Host SPI
  fault occurs mid-session, re-pulse `rst_n` (`≥ 16` clks low, `≥ 16` clks high), call
  `loader.invalidate_cache()` (or `loader.new_session()`), re-verify `G_ID` (`0xC402`) and
  `CSR_HW_REV` (`0x0401`), and perform a full replacement `load_protocol(..., clean_state=True)`
  with VLIW readback verification (demonstrated end-to-end in
  [`v02/examples/rp2350_bringup_minimal.py`](../v02/examples/rp2350_bringup_minimal.py)).

### 4.3 RP2350 Host Reload Sequence (`v02/sw/rp2350_loader.py`)
1. On the Tiny Tapeout Demo Board v3 (`tt-demo-pcb` / RP2350), select the BRAAVOS slot and start
   the `60 MHz` PWM clock via `ttboard.demoboard.DemoBoard` (`RPMode.ASIC_RP_CONTROL`,
   `shuttle.tt_um_lucasew0_braavos_v02.enable()`, `clock_project_PWM(60000000)`), then hold
   `rst_n = 0` via `_tt.reset_project(True)` (`GPIO 14`) for **`≥ 16` clock cycles** (min `2`) and
   release `_tt.reset_project(False)` for **`≥ 16` clock cycles**. Never drive `GPIO 0/1/2`
   directly (those are the Tiny Tapeout shuttle project selector pins).
2. Initialize Host SPI Mode 0 (`ui[7]=SCK=GPIO 24`, `ui[6]=CS_n=GPIO 23`, `ui[5]=MOSI=GPIO 22`,
   `uo[7]=MISO=GPIO 40`) at **`5 MHz` default (`4–6 MHz` recommended; `≤ 7.5 MHz` max)** (`H3`).
   Accounting for Mode 0 CSR framing overhead (`1` cmd + `2` addr + `1` dummy + `2` CS framing
   SCK cycles + `4`-clk bus contention = `604` clks/word at `5 MHz`, `404` clks/word at
   `7.5 MHz`), sustained Host SPI FIFO service is **`~99.3 kw/s`** (`5 MHz`) / **`~148.5 kw/s`**
   (`7.5 MHz`). `rp2350_loader.py` rejects images whose recorded `host_service` assumptions exceed
   the loader's configured SPI rate unless `allow_host_spi_override=True` is explicitly passed.
   Because `GPIO 24` cannot be assigned to RP2350 hardware SPI SCK, default MicroPython drivers use
   `SoftSPI` (achieving a lower effective SCLK than the nominal `baudrate` argument; a PIO SPI
   program is required for full sustained `5 MHz` throughput).
3. Verify chip identity and revision:
   - Read `G_ID` (`0x8081`) → expect **`0xC402`**.
   - Read `CSR_HW_REV` (`0x80FA`) → expect **`0x0401`** (`0x0000` indicates pre-`v0.4.1` hardware;
     `loader.verify_profile(image)` rejects unknown versions and incompatible minimum revision
     codes before issuing any configuration writes).
4. Load a compiled `.bproto` JSON image using **single-buffer verified-byte bring-up (`M16`)**
   (`v02/examples/rp2350_bringup_minimal.py:load_verify_and_execute_image()` reads the file once
   into memory, verifies SHA-256 on that exact buffer, decodes `CompiledProtocol` from those same
   verified bytes, and pre-validates every register, PC/trap bound, and `launch_strategy` before
   emitting the first SPI transaction):
   - **Hot-reload open-drain clamp ordering (`M3`):** When `clean_state=True`, `load_protocol()`
     stops all threads and disconnects stale `PINSEL[0..13]` routes **while the existing
     `CSR_PIN_OD_MASK` clamp stays active**, clears stale thread/peripheral state, programs the
     replacement `CSR_PIN_OD_MASK` (`0x80F9`), preloads per-thread `T_LANECFG` (`init_out`,
     `init_oe`, `od_mask`), and only then connects the new `PINSEL` routes — preventing transient
     high drives across hot reloads even if an SPI transfer stalls mid-sequence.
   - Writes Byte-Engine SRAM #3 (`0x0000–0x01FF`) and 32-bit VLIW code SRAM #1/#2 (`0x4000–0x43FF`,
     even=LO16, odd=HI16) while all threads are stopped.
5. Read back every loaded VLIW word via `read_vliw_program()` (and Byte-Engine SRAM #3 if present)
   to confirm bit-exact SRAM integrity, clear `CSR_FIFO_DROP_STAT` (`0x80F8`), call
   `commit_staged_protocol()`, and monitor `CSR_FIFO_DROP_STAT` for zero FIFO drops or DMA
   configuration errors (`0x0000`). If a deferred commit fails mid-transfer, the loader enters a
   failed state and invalidates the pending queue (`L13`), requiring quiescence/recovery before
   retrying.

### 4.4 `v0.4.1` Hardware & Software Safety Contracts (Formal & Loader Scope)
1. **`TMR_LO` / `TMR_HI` (and `TCAP_LO` / `TCAP_HI`) Atomic Snapshot Rule** (`v02/rtl/braavos_v02_pin_fe.v`, `v02/rtl/braavos_v02_top.v`):
   - A non-speculative CSR read (`csr_re == 1`) of `TMR_LO` (`0x80B8`) snapshots `timer[23:16]`
     into `tmr_hi_snap` and sets `tmr_snap_valid <= 1`; a subsequent non-speculative read of
     `TMR_HI` (`0x80B9`) returns `tmr_hi_snap` and clears `tmr_snap_valid <= 0` (the same rule
     applies to `TCAP_LO` `0x80BA` / `TCAP_HI` `0x80BB`).
   - **Host SPI burst read-ahead caveat:** Because `csr_re = b_req & ~b_we & sel_csr & ~(h_req & h_spec)`,
     Host SPI speculative read-ahead words (`h_spec == 1`) do **not** assert `csr_re`. Therefore, a
     multi-word Host SPI burst starting at `TMR_LO` latches `tmr_hi_snap` on word 0 and returns it
     on word 1, **but does not clear `tmr_snap_valid`**.
   - **Required software discipline:** Always use `BraavosV02Loader.read_timer24()` (and
     `read_tcap24()`), which executes single-word High–Low–High (`TMR_HI` → `TMR_LO` → `TMR_HI`)
     reads with `csr_re == 1` on every word. If software ever reads `TMR_HI` standalone after a
     burst read of `TMR_LO` (or an unpaired `TMR_LO` read), **read `TMR_HI` twice** (the first
     single-word read clears `tmr_snap_valid`, and the second returns live `timer[23:16]`). Because
     there is a single shared snapshot register, only **one reader at a time** (either Host SPI or
     the on-chip Byte-Engine, never interleaved concurrently) may read `TMR_LO`/`TMR_HI`.
2. **Strict CSR Decode Window (`0x8000..0x81FF`)** (`v02/rtl/braavos_v02_top.v`):
   - `v0.4.1` strictly decodes `sel_csr = (b_addr[15:9] == 7'b1000_000)` (`0x8000..0x81FF`),
     alongside `BE_SRAM` (`0x0000..0x01FF`), `CODE_SRAM` (`0x4000..0x43FF`), and `LA_SRAM`
     (`0x6000..0x61FF`).
   - Former upper CSR mirrors in **`0x8200..0x8FFF`** (and all other unmapped regions) decode
     unmapped: reads deterministically return `0x0000` and writes are silently dropped with zero
     side effects. Both `rp2350_loader.py` and the assemblers (`v02/sw/v02_asm.py`,
     `sw/braavos/byteasm.py` with optional `strict_csr=True`) guard against `0x8200..0x8FFF`.
3. **Ext 2 DMA Ownership Through `HOLD` / `UNDO` / `RESUME` (`M17`)** (`v02/rtl/ext2_thread_xbar_dma.v`, `v02/sw/rp2350_loader.py`):
   - Hardware rejects a fresh DMA start (`fresh_start`) or XBAR trigger kick (`kick_reject`) when
     the peer channel is active or XBAR-armed (`ch_active = dma_busy || dma_armed_xbar`) on the
     same `(tid, dir)` pair, latching `CSR_FIFO_DROP_STAT[11:10]` (`dma_cfg_err`).
   - **Transactional checkpoint caveat & software ownership enforcement (`M17`):** A channel parked
     in a rolled-back checkpoint state (`txn_held == 1`, `dma_busy == 0`, `dma_armed_xbar == 0`)
     is neither active nor XBAR-armed in hardware, and `TXN_RESUME` bypasses `fresh_start`.
     `rp2350_loader.py` therefore tracks reserved `(tid, direction)` ownership across `HOLD` and
     `UNDO`, checks live peer and `pair_mode` state on `RESUME` and `UNDO|RESUME`, and blocks
     reassignment of a reserved `(tid, direction)` until the owning channel is released via
     `TXN_KEEP` or `ABORT`. Raw host code must never combine `HOLD → UNDO → arm/start peer on
     same (tid, dir) → RESUME`.
4. **Lockstep Twin Phase-Locked Launch (`H11`)** (`v02/sw/lockstep_twins.py`, `v02/sw/rp2350_loader.py`):
   - Serialized Lockstep Twin images encode **`metadata["launch_strategy"] = "lockstep_twins_phase_locked"`**.
   - During staging (`load_protocol()`), the loader keeps `TDM_CFG.wheel_en = 0`. On
     `commit_staged_protocol()`, it executes the exact phase-locked launch sequence: keep wheel
     disabled → simultaneously start both twin threads (`G_CTRL` start mask) → arm `Pin-CLC 0`
     XOR / `TCAM` Hi-Z release / `LA` trigger → enable the TDM wheel (`TDM_CFG.wheel_en = 1`,
     resetting `wheel_idx = 0` for exact 1-clock stagger and zero false alarms across every
     starting phase). Generic launch paths reject `lockstep_twins_phase_locked` images rather than
     starting twins out of phase.
5. **Formal Verification Scope Note (`v02/formal/ext2_dma_v033_props.sv`)**:
   - The `sby` BMC + `k`-induction proofs in `v02/formal/ext2_dma_v033_props.sv` (mutual exclusion,
     bounded-wait fairness, zero-HoL-blocking, and lossless burst conservation across `wrap=0/1`)
     explicitly constrain `csr_wdata[11:8] == 4'd0` (`HOLD = KEEP = UNDO = RESUME = 0`) so the
     burst-conservation ghost model tracks uninterrupted bursts.
   - Transactional rollback (`HOLD`/`KEEP`/`UNDO`/`RESUME`), checkpoint rewind arithmetic, FIFO
     flush handshakes, and same-`(tid, dir)` guard enforcement are verified by dedicated RTL/cocotb
     and hostile fuzzer suites (`v02/test/test_v041_rtl_safety.py`,
     `v02/test/test_v04_txn_packet_filter.py`, `v02/test/test_v04_bulletproof.py`,
     `v02/verif/test_v04_niche_edge_fuzzer.py`, `v02/verif/fuzz_v04_wholechip_hostile.py`, and
     `v02/sw/test_ecr_phase1_loader_twins.py`).

---

## 5. External Pmod / Board BOM (Per Protocol)

*(All component values and RC/termination choices below are **`MODELED (board/pad budget)`**; final
signal integrity on fabricated `ttihp27a` chips is **`UNMEASURED (pending fabricated silicon)`**.)*

| Protocol Class | External Components Required | Example Parts / Values | Notes |
|---|---|---|---|
| **UART, SPI, SWD, JTAG, WS2812B, I2S, QSPI, MDIO, AETHER-16** | None (direct `3.3V` CMOS I/O) | Optional `22–33 Ω` series damping resistors; `10–47 kΩ` weak pull-up on `SWDIO` | Push-pull CMOS levels directly from `uio[7:0]` / `uo[5:0]` / `ui[4:0]`. |
| **I2C, 1-Wire, PS/2** (Open-Drain) | External pull-up resistors to `3.3V` | **`4.7 kΩ`** (`100 kHz` I2C, 1-Wire, PS/2) or **`2.2 kΩ`** (`400 kHz` / `1 MHz` I2C) | Hardware `CSR_PIN_OD_MASK` (`0x80F9`) + `T_LANECFG.od_mask` guarantees `!(oe & out)` at the final pads. |
| **USB 1.1 Low-Speed** (`1.5 Mbps`) | `D−` speed-ID pull-up + series termination | **`1.5 kΩ`** pull-up (`D−` → `3.3V` for device mode); **`22 Ω`** (or `27 Ω`) series resistors on `D+` and `D−`; optional `15 kΩ` pull-downs for host mode | Route `D+`/`D−` on adjacent `uio` pins with matched trace lengths; optional ESD diode array (`USBLC6-2SC6`). |
| **CAN 2.0A** (`≤ 1 Mbps`) | `3.3V` CAN transceiver + bus termination | **TI `SN65HVD230`** (or `TCAN330`), **`120 Ω`** differential terminator (`CANH`–`CANL`), `100 nF` bypass cap | Connects directly to BRAAVOS `TXD`/`RXD` pins; `Pin-CLC` / hardware arbitration monitors `RXD`. |
| **10BASE-T Ethernet** (`10 Mbps`) | Differential driver/receiver + `1:1` Ethernet magnetics + `≤ ±50 ppm` clock | Driver/receiver: **`AM26LV31`/`AM26LV32`** (or `SN65LVDS31`/`32` or `3.3V` resistor driver + **`TLV3502`** comparator); Magnetics: **`1:1` 10BASE-T transformer / RJ45 magjack** (`H1102NL` / `HR911105A`); `49.9 Ω` termination resistors | Use external `≤ ±50 ppm` `60 MHz` oscillator for strict IEEE 802.3 TX compliance. |

---

## 6. Forensic Sign-Off Metric Footnotes (`EXTRACTED (OpenSTA/RCX)`)

Every non-zero EDA counter in official Cloud CI sign-off runs (`v0.4.1` Run `53101752250` on `734b7c4`,
plus historical baselines `v0.4.0` Run `52624177553` and `v0.3.3` Run `52182769925`) has been audited
directly against raw LibreLane/OpenROAD/Magic/OpenSTA logs
(`v02/verif/results/v041_release_signoff_audit.json`, `v02/verif/results/signoff_audit_v034.json`).

### 6.1 Step-21 Pre-Extension PDN Count vs. Step-60 100% Connectivity (`EXTRACTED (OpenSTA/RCX)`)
- **Raw metric (`v0.3.3`):** `design__power_grid_violation__count = 12,351` (`6,265` VPWR + `6,086` VGND)
  recorded at **Step 21 (`OpenROAD.GeneratePDN`)**, *before* **Step 22 (`Project.ExtendPowerStripes`)**
  routes Metal4 vertical power stripes across the two stacked SRAM corridors.
- **Final sign-off proof:** **Step 60 (`Project.IRDropReport`)** analyzes the final post-route
  database and reports `[INFO PSM-0040] All shapes on net VPWR/VGND are connected`:
  - `v0.3.3` (`5c15dbb`, CI `52182769925`): worst static IR drop **`0.345 mV` VPWR** / **`0.444 mV` VGND** at `22.44 mW` typ power.
  - `v0.4.0` (`bfd2169`, CI `52624177553`): worst static IR drop **`0.318 mV` VPWR** / **`0.329 mV` VGND** at `22.75 mW` typ power.
  - **`v0.4.1` (`734b7c4`, CI `53101752250`):** worst static IR drop **`0.272 mV`** (`VPWR`/`VGND` 100% connected) at `22.70 mW` typ power.

### 6.2 `104/104` Magic Illegal Overlaps (`EXTRACTED (OpenSTA/RCX)`)
- **Root cause:** Forensic parsing of `66-magic-spiceextraction/feedback.txt` proves **104 of 104**
  entries are identically `"Illegal overlap between obsm4 and metal4 (types do not connect)"`
  inside the 4 IHP SRAM macro corridors where `Project.ExtendPowerStripes` crosses the macro LEF
  `OBS LAYER Metal4` abstract obstruction boxes.
- **Final sign-off proof:** Actual merged-GDS **KLayout SG13CMOS5L DRC = `0`**, **KLayout pin-label
  DRC = `0`**, **KLayout zero-area DRC = `0`**, and **Netgen LVS = `0`** on `v0.3.3`, `v0.4.0`, and **`v0.4.1`**.

### 6.3 Resizer Timing-Repair Buffers (`EXTRACTED (OpenSTA/RCX)`)
- On `v0.3.3` (`5c15dbb`), `design__instance__count__class:timing_repair_buffer = 13,840` out of
  `45,854` stdcells (`70.65%` total / `65.47%` stdcell util); on `v0.4.0` (`bfd2169`), `48,186`
  stdcells (`72.81%` total / `68.01%` stdcell util); on **`v0.4.1` (`734b7c4`, CI `53101752250`)**,
  **`46,294` stdcells (`4,334` FFs, `69.92%` util)** closed `60 MHz` STA at **`+1.167 ns` slow setup
  (`64.52 MHz` internal Fmax)**, **`+0.109 ns` fast hold**, `0` max-cap, `0` max-fanout, `0` routing
  DRC, and `0` antenna violations across the `1718.40 × 703.08 µm` core (`1724.16 × 710.64 µm` die).

### 6.4 Max-Slew Progression (`v0.3.3` → `v0.4.0` → `v0.4.1`) (`EXTRACTED (OpenSTA/RCX)`)
`src/config.json` keeps unmodified official `base.sdc` for both PnR and sign-off, with
`MAX_TRANSITION_CONSTRAINT = 0.75 ns` (tighter than the `1.5 ns` stdcell table; IHP SRAM `.lib`
input limits are `0.5952 ns` slow / `0.4760 ns` typ / `0.3800 ns` fast):

| Revision & CI Run | Slow (`1.08V, 125°C`) Total / SRAM | Typ (`1.20V, 25°C`) Total / SRAM | Fast (`1.32V, -40°C`) Total / SRAM | Worst Slow SRAM Pin / Status |
|---|---:|---:|---:|---|
| **`v0.3.3` (`5c15dbb`, CI `52182769925`)** — `EXTRACTED` | `48` / **`5` SRAM** | `9` / **`4` SRAM** | `1` / **`1` SRAM** | `u_be_sram/A_DIN[10]`: `0.936 ns` (`-0.341 ns`) |
| **`v0.4.0` (`bfd2169`, CI `52624177553`)** — `EXTRACTED` | `61` / **`2` SRAM** | `3` / **`1` SRAM** | `2` / **`0` SRAM** | `u_be_sram/A_DIN[11]`: `0.789 ns` (`-0.193 ns`) |
| **`v0.4.1` (`734b7c4`, CI `53101752250`)** — `EXTRACTED` | `49` / **`0` SRAM** | `3` / **`0` SRAM** | `0` / **`0` SRAM** | **PASS (`0/0/0` SRAM `.lib` slew, `0/0/0` max-fanout, `buf_2` `HPWL >= 300 µm` surgical buffering)** |

Setup and hold close cleanly with `0` max-cap, `0` max-fanout, and `0/0/0` SRAM `.lib` slew
violations across all 3 corners on `v0.4.1` (`53/53` strict sign-off PASS), backed by `100%`
full-interconnect (`93,446/93,446`) + `64` per-bit SRAM 3-corner SDF simulation (`0/0/0` SDF/warn/VPI
errors, `125 MHz` overclock negative control PROVEN; `v02/verif/results/gl_sdf_full_interconnect_v041.json`).
