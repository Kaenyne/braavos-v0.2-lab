# Physical-Layer Timing Budgets, External Pmods, and Sign-Off Forensics

This engineering note addresses the practical hardware bring-up questions raised in the
Tiny Tapeout `ttihp27a` (IHP `sg13cmos5l`) and Jane Street competition FAQ for frozen
**BRAAVOS `v0.3.3` (`5c15dbb`)**: CMOS5L pad/mux round-trip timing, clock-source ppm accuracy,
`rst_n` / deselection behavior, external Pmod BOMs, and forensic explanations for every
non-zero EDA counter in CI Run `52182769925`.

---

## 1. IHP SG13CMOS5L Pad & Tiny Tapeout Mux Timing Budget

Per the Tiny Tapeout `ttihp27a` / competition FAQ physical guidance:
- **Estimated mux + pad round-trip delay:** `~10 ns` (`~5 ns` inbound pad+mux + `~5 ns` outbound mux+pad).
- **Maximum output toggle rate:** `~66 MHz` (matching BRAAVOS's `60 MHz` system clock / `30 MHz` max synchronous toggle).
- **Output jitter:** `"a few ns"` (modeled conservatively as `2–4 ns` pk-pk across mux/pad paths).
- **Internal synchronization latency:** All 16 external inputs (`ui_in[7:0]`, `uio_in[7:0]`) pass through
  strict 2-FF synchronizers (`2–3` clocks = `33.3–50.0 ns` inbound latency, verified structurally on
  both RTL and the 91k-inst routed GL netlist in [`v02/verif/results/cdc_audit_v034.json`](../v02/verif/results/cdc_audit_v034.json)).

### Per-Protocol Timing Margin Analysis (at `clk = 60 MHz`, `T_clk = 16.667 ns`)

| Protocol | Bit / Half-Bit Period | Pad Jitter (`2–4 ns`) Fraction | Round-Trip / Sync Budget & Practical Limit |
|---|---:|---:|---|
| **UART** (`9.6k–1.5 Mbps`) | `666.7 ns` (@ 1.5M) | `0.3–0.6%` | `±1` clk (`16.67 ns` = `2.5%` @ 1.5M) + pad jitter (`<0.6%`) stays well within `±4%` UART sampling tolerance (`5/5` pass under random 1-clk input doubt). |
| **SPI Host Port** (`ui[7:5]`/`uo[7]`) | `≥ 133.3 ns` (`≤ 7.5 MHz` SCK) | `3–6%` of half-SCK | `~10 ns` pad RT + `33.3–50.0 ns` 2-FF sync = `43–60 ns` vs `66.7 ns` half-SCK (`clk/8`). Recommended bring-up speed: `4–6 MHz` (`83–125 ns` half-SCK) for generous setup margin. |
| **SPI Controller** (Protocol) | `≥ 160–533 ns` (`1.875–6 MHz`) | `2–5%` of half-SCK | BRAAVOS drives `SCLK`/`MOSI` synchronously; `MISO` incurs `~10 ns` pad RT + `33.3–50.0 ns` 2-FF sync (`~43–60 ns`). At `1.875–3.75 MHz` (`133–267 ns` half-SCK), margin exceeds `73 ns`. Above `~5 MHz`, add 1-slot capture phase delay or lower `SCLK`. |
| **SPI Target** (Protocol) | `≥ 200–333 ns` (`3–5 MHz` max) | `2–4%` of half-SCK | **Round-trip bound:** External `SCLK` → `~5 ns` pad in → `33.3–50.0 ns` 2-FF sync → thread/TCAM response (`16.7 ns`) → `~5 ns` pad out = `~60–77 ns`. Caps reliable target `SCLK` at **`≤ 3–5 MHz`** (`100–167 ns` half-period) unless `MISO` bits are pre-staged on the prior edge. |
| **I2C** (`100k / 400k / 1M`) | `10k / 2.5k / 1k ns` | `<0.4%` | `~10 ns` pad RT + `33.3–50 ns` 2-FF sync + `16.7 ns` TCAM 1-cycle ACK override (`~65–77 ns` total) meets `t_VD;ACK` across Standard (`3.45 µs`), Fast (`900 ns`), and Fast-Mode+ (`450 ns`). Hardware open-drain clamp (`!(oe & out)`) prevents contention. |
| **CAN 2.0A** (`≤ 1 Mbps`) | `1,000 ns` | `0.2–0.4%` | `~10 ns` TT pad + `~150–250 ns` external transceiver loop delay fits comfortably within a 1 Mbps propagation segment (sample at 75–80% of bit time). `Pin-CLC0` sustain filter (`sustain=4`) absorbs `±1`-clk TX/RX edge doubt (`5/5` pass). |
| **USB 1.1 LS** (`1.5 Mbps`) | `666.7 ns` | `0.3–0.6%` | Pad jitter (`2–4 ns`) is `<0.6%` of UI, well inside USB 1.1 LS `±1.5%` (`±10 ns`/bit) and `±75 ns` paired-transition budgets; on-chip PI-DPLL tracks `±1.5%` drift + Ext1 rejects EMI spikes. **PCB note:** Length-match `D+`/`D-` on adjacent `uio` pins so skew never synthesizes a false 1-clk `SE0` (see `input_doubt_v03_results.json`). |
| **10BASE-T** (`10 Mbps` Manchester) | `50.0 ns` half-bit (`100 ns` bit) | `4–8%` of half-bit | Max toggle is `20 MHz` (well below `~66 MHz` pad limit). Pad jitter (`2–4 ns`) is well inside IEEE 802.3's `±11 ns` jitter budget and BRAAVOS's continuous PI-DPLL **`[-4.0%, +4.25%]`** tracking envelope (`400×` IEEE `±100 ppm`). **Caveat:** Do not stack extreme `±1.5%` drift on top of `16.67 ns` uncalibrated edge doubt (passes `5/5` at IEEE `±100 ppm`, fails `0/5` when both extremes stack). |

---

## 2. Clock Source & Frequency Accuracy (`60 MHz`)

| Clock Source | Accuracy | Duty Cycle / Jitter | Suitability |
|---|---|---|---|
| **TT Demo Board RP2350 (`120 MHz / 2` integer PWM)** | Measured **`+92 ppm`** crystal | Exact `50%` duty cycle, zero fractional-divider jitter | Suitable for **all general protocols** (UART, SPI, I2C, CAN, USB 1.1 LS `±15,000 ppm`, JTAG, SWD, 1-Wire, WS2812B, etc.) and for **10BASE-T RX** (BRAAVOS's DPLLs track `[-4.0%, +4.25%]`). Leaves only `~8 ppm` margin vs IEEE 802.3 10BASE-T **`±100 ppm`** TX tolerance across temperature/aging. |
| **External `60.000 MHz` CMOS Oscillator (`±50 ppm` or `±25 ppm`)** | `±25` to `±50 ppm` | Clean `50%` CMOS clock | **Recommended for strict IEEE 802.3 10BASE-T TX interoperability** with commercial Ethernet switches/PHYs requiring guaranteed `≤ ±100 ppm` transmit frequency tolerance. |

---

## 3. Reset (`rst_n`), Deselection Behavior, and Host Reload Protocol

### 3.1 Synchronous 2-FF `rst_n` Behavior
In `v02/rtl/braavos_v02_top.v:43-47`:
```verilog
reg rst_a, rst;
always @(posedge clk) begin
  rst_a <= ~rst_n;
  rst   <= rst_a;
end
```
- **Structural CDC audit (`v02/verif/results/cdc_audit_v034.json`):** `rst_n` passes with one
  explicit advisory (`PASS_WITH_ADVISORY`): the single-input unate inverter before `rst_a` is
  physically glitch-free with zero bypass fanout on both RTL and the 91k-inst routed GL netlist.
- **Minimum reset pulse width:** Because `rst` is synchronous (not asynchronous), **`rst_n` must
  remain low across at least `2` rising edges of `clk`** (`≥ 33.4 ns` at 60 MHz; recommend `≥ 10`
  clocks) for internal `rst` to assert, clear all CSRs/FIFOs/crossbar/Pin-CLC/TCAM/LA state, and
  drive **`uio_oe = 8'h00`** (all bidirectional pins safely Hi-Z).
- **Release timing:** Keep `rst_n = 1` for at least `2` rising `clk` edges (recommend `≥ 10`
  clocks) before driving the first host SPI `CS_n` falling edge.

### 3.2 Deselection & Volatility
- Tiny Tapeout project deselection disconnects/gates the tile design, and the four IHP
  `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM macros have **no hardware reset** and lose all contents
  when unpowered.
- Randomized flop power-up immunity (`4,309` FFs across `ALL-0`, `ALL-1`, `ALL-X`, and 4 random
  seeds) has been verified `18/18` PASS (`0` X-leakage cycles) in post-synthesis GL simulation
  (`v02/verif/synth_gl_randinit_results.json`), confirming clean startup as long as the reset and
  host reload sequence below is followed.

### 3.3 RP2350 Host Reload Sequence (`v02/sw/rp2350_loader.py`)
1. Select the BRAAVOS slot on the Tiny Tapeout mux, enable `60 MHz` `clk`, assert `rst_n = 0`
   for `≥ 10` clock cycles, then release `rst_n = 1` for `≥ 10` clock cycles.
2. Verify SPI Mode 0 link (`ui[7]=SCK`, `ui[6]=CS_n`, `ui[5]=MOSI`, `uo[7]=MISO`, `SCK ≤ 7.5 MHz`)
   by reading `G_ID` (`0x8081`) → expect **`0xC402`**.
3. Write Byte-Engine program/data to SRAM #3 (`0x0000–0x01FF`) and 32-bit VLIW thread bundles to
   SRAM #1/#2 (`0x4000–0x43FF`, even address = LO16, odd address = HI16).
4. Configure per-thread `T_LANECFG` (`init_out`, `init_oe`, `od_mask`) **while threads are
   stopped**, before writing `G_PINSEL` (`0x8082–0x808F`), to prevent power-on glitches on
   idle-high buses (`UART TX`, `SPI CS_N`, `SCLK` for `CPOL=1`).
5. Configure TDM wheel (`0x80B4–0x80B6`), Pin-CLC/TCAM/DPLL/Ext1–3 CSRs as needed, and start
   threads/Byte-Engine via `G_CTRL` (`0x8080`).

---

## 4. External Pmod / Board BOM (Per Protocol)

| Protocol Class | External Components Required | Example Parts / Values | Notes |
|---|---|---|---|
| **UART, SPI, SWD, JTAG, WS2812B, I2S, QSPI, MDIO** | None (direct 3.3V CMOS I/O) | Optional `22–33 Ω` series damping resistors | Push-pull CMOS levels directly from `uio[7:0]` / `uo[5:0]` / `ui[4:0]`. |
| **I2C, 1-Wire, PS/2** (Open-Drain) | External pull-up resistors to `3.3V` | **`4.7 kΩ`** (100 kHz I2C, 1-Wire, PS/2) or **`2.2 kΩ`** (400 kHz+ I2C) | Hardware `od_mask` guarantees open-drain safety (`!(oe & out)`). |
| **USB 1.1 Low-Speed** (`1.5 Mbps`) | `D−` speed-ID pull-up + series termination | **`1.5 kΩ`** pull-up (`D−` → `3.3V` for device mode); **`22 Ω`** (or `27 Ω`) series resistors on `D+` and `D−`; optional `15 kΩ` pull-downs for host mode | Route `D+`/`D−` on adjacent `uio` pins with matched trace lengths; optional ESD diode array (e.g., `USBLC6-2SC6`). |
| **CAN 2.0A** (`≤ 1 Mbps`) | 3.3V CAN transceiver + bus termination | **TI `SN65HVD230`** (or `TCAN330`), **`120 Ω`** differential terminator (`CANH`–`CANL`), `100 nF` bypass cap | Connects directly to BRAAVOS `TXD`/`RXD` pins; `Pin-CLC` / hardware arbitration monitors `RXD`. |
| **10BASE-T Ethernet** (`10 Mbps`) | Differential driver/receiver + `1:1` Ethernet magnetics | Driver/receiver: **`AM26LV31`/`AM26LV32`** (or `SN65LVDS31`/`32` or 3.3V resistor-network driver + **`TLV3502`** comparator); Magnetics: **`1:1` 10BASE-T transformer / RJ45 magjack** (e.g., Pulse `H1102NL` or HanRun `HR911105A`); `49.9 Ω` termination / pre-emphasis resistors | Use external `±50 ppm` `60 MHz` oscillator for strict IEEE 802.3 TX compliance. |

---

## 5. Forensic Sign-Off Metric Footnotes (`5c15dbb`, CI Run `52182769925`)

Every non-zero EDA counter in official Cloud CI Run `52182769925` (`v02/verif/results/signoff_audit_v034.json`)
has been audited directly against the raw LibreLane/OpenROAD/Magic/OpenSTA logs:

### 5.1 Step-21 `12,351` PDN Count vs Step-60 100% Connectivity
- **Raw metric:** `design__power_grid_violation__count = 12,351` (`6,265` VPWR + `6,086` VGND).
- **Root cause:** LibreLane records this metric at **Step 21 (`OpenROAD.GeneratePDN`)**, *before*
  **Step 22 (`Project.ExtendPowerStripes`)** routes Metal4 vertical power stripes across the two
  stacked SRAM corridors.
- **Final sign-off proof:** **Step 60 (`Project.IRDropReport`)** analyzes the final post-route
  database and reports `[INFO PSM-0040] All shapes on net VPWR/VGND are connected`, with worst-case
  static IR drop **`0.345 mV` VPWR (`0.03%`)** and **`0.444 mV` VGND (`0.04%`)** at `22.44 mW`
  typical power.

### 5.2 `104/104` Magic Illegal Overlaps
- **Raw metric:** `magic__illegal_overlap__count = 104`.
- **Root cause:** Forensic parsing of `66-magic-spiceextraction/feedback.txt` proves **104 of 104**
  entries are identically:
  `"Illegal overlap between obsm4 and metal4 (types do not connect)"`
  inside the 4 IHP SRAM macro corridors where `Project.ExtendPowerStripes` overlaps the macro LEF
  `OBS LAYER Metal4` abstract obstruction boxes.
- **Final sign-off proof:** Actual merged-GDS **KLayout SG13CMOS5L DRC = `0`** (`drc_sg13cmos5l.xml`),
  **KLayout pin-label DRC = `0`**, **KLayout zero-area DRC = `0`**, and **Netgen LVS = `0`**
  (device/net/property/unmatched all `0`).

### 5.3 `13,840` Resizer Timing-Repair Buffers
- **Raw metric:** `design__instance__count__class:timing_repair_buffer = 13,840` (`193,143 µm²`)
  out of `45,854` total stdcells (`799` clock buffers, `11` final post-GRT setup buffers, `9`
  final post-GRT hold buffers, `45,169` fill cells, `4` macros = `91,027` total instances).
- **Why this count is elevated:** `src/config.json` enforces an aggressive `0.75 ns`
  `MAX_TRANSITION_CONSTRAINT`, `3.0 ns` pre-placement / `0.5 ns` post-GRT setup margins, and
  `0.2 ns` / `0.15 ns` hold margins across a wide `1718.40 × 703.08 µm` core area
  (`1724.16 × 710.64 µm` 8×4 die bbox) spanning the two SRAM corridors. Even with these buffers, total utilization stays healthy at **`70.65%`**
  (`65.47%` stdcell) with **`0` routing DRC** and **`0` antenna violations**.

### 5.4 `48 / 9 / 1` Max-Slew Breakdown (Honest Advisory)
`src/config.json` sets `MAX_TRANSITION_CONSTRAINT = 0.75 ns` (tighter than the `1.5 ns` stdcell
table). Inspecting `59-openroad-stapostpnr/*/checks.rpt` from CI Run `52182769925` shows the exact
breakdown:

| Corner | Total Slew Flags | SRAM Input Pins (vs SRAM `.lib` limit) | Stdcell Pins (vs `0.75 ns` limit) | Worst Pin & Actual Slew |
|---|---:|---:|---:|---|
| **Slow (`1.08V, 125°C`)** | `48` | **`5`** (limit `0.5952 ns`) | `43` | SRAM: `u_be_sram/A_DIN[10]` **`0.936 ns`** (`-0.341 ns`)<br>Stdcell: `_40275_/A2` **`1.582 ns`** (`-0.832 ns`) |
| **Typ (`1.20V, 25°C`)** | `9` | **`4`** (limit `0.4760 ns`) | `5` | SRAM: `u_be_sram/A_DIN[10]` **`0.613 ns`** (`-0.137 ns`)<br>Stdcell: `_40275_/A2` **`1.057 ns`** (`-0.307 ns`) |
| **Fast (`1.32V, -40°C`)** | `1` | **`1`** (limit `0.3800 ns`) | `0` | SRAM: `u_be_sram/A_DIN[10]` **`0.405 ns`** (`-0.025 ns`) |

- **Complete slow-corner SRAM slew list (5 pins):**
  `u_be_sram/A_DIN[10]` (`0.936 ns`), `u_core.u_code_sram_lo/A_ADDR[5]` (`0.757 ns`),
  `u_core.u_code_sram_hi/A_ADDR[5]` (`0.757 ns`), `u_be_sram/A_DIN[8]` (`0.749 ns`), and
  `u_be_sram/A_DIN[5]` (`0.602 ns`).
- **Impact & honesty:** Setup (`+1.239 ns` slow, `+6.887 ns` typ, `+9.676 ns` fast) and hold
  (`+0.116 ns` fast) still close cleanly across all 3 corners with `0` max-cap and `0` max-fanout
  violations, and `8/8` post-layout GL tests pass. Nevertheless, these 5 SRAM pins and 1 slow
  stdcell net (`1.582 ns`) are **genuine post-PnR slew advisories** on frozen `5c15dbb` (if RTL or
  PnR config were ever unfrozen for a future spin, tightening post-GRT slew repair on
  `u_be_sram/A_DIN` and `_40275_` would clear them).
