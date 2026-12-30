# BRAAVOS FPGA Physical-Peer Bench Kit (`v02/fpga/`)

Turnkey, synthesizable FPGA bring-up kit for validating **unmodified `tt_um_lucasew0_braavos_v02` RTL** on a physical FPGA board paired with an **RP2350 / STM32 host + external protocol peers** on standard Pmod headers.

> **Strict Evidence Labeling Policy (`ENVIRONMENT = FPGA_BENCH`)**
> All waveform CSVs, JSON summaries, and bench logs produced by this kit are explicitly stamped **`ENVIRONMENT = FPGA_BENCH`**. Never conflate FPGA bench results with post-layout ASIC timing simulation or taped-out silicon measurements (see [Section 7](#7-evidence--environment-labeling-policy)).

---

## 1. Kit Contents

| File | Purpose |
|---|---|
| [`fpga_sram_512x16.v`](fpga_sram_512x16.v) | Synthesizable FPGA Block-RAM drop-in replacement for the IHP `RM_IHPSG13_1P_512x16_c2_bm_bist` 512×16 SRAM macro (exact 1-cycle synchronous read timing; infers `DP16KD` on ECP5, `SB_RAM40_4K` on iCE40, `RAMB18E1` on Xilinx; 0 latches). |
| [`top_fpga_bench.v`](top_fpga_bench.v) | Synthesizable top-level FPGA wrapper instantiating unmodified `tt_um_lucasew0_braavos_v02` with PLL-gated synchronized/debounced `rst_n` (`≥ 16` clocks), true tristate `inout [7:0] pmod_uio` pads, dedicated RP2350 Host SPI + `host_irq`, passive logic-analyzer tap header, and 4 status LEDs. |
| [`run_fpga_peer_bench.py`](run_fpga_peer_bench.py) | Turnkey Python host/bench runner supporting **both** `--sim` (live `iverilog -g2005 -Wall` + `cocotb` against `top_fpga_bench.v`) and `--port /dev/ttyACM0` (real RP2350 USB-CDC Host SPI hardware). Runs cold boot, identity/`CSR_HW_REV` check, bidirectional SPI Mode 0 + corrupted-CRC negative control, hot protocol reload (zero power-cycle / zero `rst_n`) to autonomous I2C stuck-SDA 9-clock recovery, and exports `ENVIRONMENT = FPGA_BENCH` CSV captures. |
| [`README.md`](README.md) | This bring-up guide (board selection, Pmod pinouts, clock-ppm rules, pull-up values, synthesis commands, and labeling policy). |

---

## 2. Quick Verification (No Hardware Required)

Run directly from the repository root:

```bash
# 1. Strict Verilog-2005 compile check (0 warnings, 0 errors)
iverilog -g2005 -Wall -Iv02/rtl -s top_fpga_bench -o /tmp/fpga_top.vvp \
  v02/fpga/fpga_sram_512x16.v \
  src/braavos_host_spi.v src/braavos_fifo.v src/braavos_crc.v src/braavos_byte_engine.v \
  v02/rtl/braavos_v02_barrel_core.v v02/rtl/braavos_v02_pin_fe.v v02/rtl/braavos_v02_la_fuzzer.v \
  v02/rtl/braavos_v02_dpll.v v02/rtl/ext1_pin_glitch_filter.v v02/rtl/ext2_thread_xbar_dma.v \
  v02/rtl/ext3_tcam_auto_fuzzer.v v02/rtl/braavos_pair.v v02/rtl/braavos_v02_top.v \
  v02/fpga/top_fpga_bench.v

# 2. Yosys ECP5 FPGA synthesis check (verifies 4x DP16KD BRAMs, 8x tristate IOs, 0 latches)
yosys -p "read_verilog -Iv02/rtl v02/fpga/fpga_sram_512x16.v \
  src/braavos_host_spi.v src/braavos_fifo.v src/braavos_crc.v src/braavos_byte_engine.v \
  v02/rtl/braavos_v02_barrel_core.v v02/rtl/braavos_v02_pin_fe.v v02/rtl/braavos_v02_la_fuzzer.v \
  v02/rtl/braavos_v02_dpll.v v02/rtl/ext1_pin_glitch_filter.v v02/rtl/ext2_thread_xbar_dma.v \
  v02/rtl/ext3_tcam_auto_fuzzer.v v02/rtl/braavos_pair.v v02/rtl/braavos_v02_top.v \
  v02/fpga/top_fpga_bench.v; synth_ecp5 -top top_fpga_bench; stat"

# 3. End-to-end live simulation of the turnkey physical-peer bench
python3 v02/fpga/run_fpga_peer_bench.py --sim
```

### Verified Yosys FPGA Synthesis Footprint

| Target Flow | Top Module | BRAM Primitives | Logic / FFs | Tristate Pads | Latches |
|---|---|---:|---|---:|---:|
| `synth_ecp5` (ULX3S ECP5-45F/85F) | `top_fpga_bench` (Full SoC) | **`4 × DP16KD`** | `15,116 LUT4`, `4,419 TRELLIS_FF`, `875 CCU2C` | `8 × $_TBUF_` | **`0`** |
| `synth_ecp5` | `RM_IHPSG13_1P_512x16_c2_bm_bist` | **`1 × DP16KD`** | `14 LUT4` | — | **`0`** |
| `synth_ice40` | `RM_IHPSG13_1P_512x16_c2_bm_bist` | **`2 × SB_RAM40_4K`** | `23 SB_LUT4`, `1 SB_DFFE` | — | **`0`** |
| `synth_xilinx` (Arty A7) | `RM_IHPSG13_1P_512x16_c2_bm_bist` | **`1 × RAMB18E1`** | `6 LUTs` | — | **`0`** |

> **Board Sizing Note:** The full 4-thread BRAAVOS SoC (`~15.1k LUT4s`, `4,419 FFs`, `4 BRAMs`) fits comfortably on **ULX3S (ECP5-45F / ECP5-85F)** and **Digilent Arty A7 (XC7A35T / XC7A100T)**. Because an iCE40UP5K provides 5,280 LUT4s, **iCEBreaker** cannot hold the entire 4-thread SoC at once; use ULX3S or Arty A7 for `top_fpga_bench`, and optionally use iCEBreaker as a physical hardware peer/target or standalone `fpga_sram_512x16` test fixture.

---

## 3. Board Pinouts (ULX3S ECP5, Arty A7, iCEBreaker)

Standard 12-pin Pmod numbering: **Top row** = Pins `1, 2, 3, 4` (`5=GND`, `6=3V3`); **Bottom row** = Pins `7, 8, 9, 10` (`11=GND`, `12=3V3`).

### 3.1 Logical Pmod Assignment (Common Across Boards)

| Header / Bank | Pin 1 / Bit 0 | Pin 2 / Bit 1 | Pin 3 / Bit 2 | Pin 4 / Bit 3 | Pin 7 / Bit 4 | Pin 8 / Bit 5 | Pin 9 / Bit 6 | Pin 10 / Bit 7 |
|---|---|---|---|---|---|---|---|---|
| **Pmod A (Bidirectional `pmod_uio[7:0]`)** | `pmod_uio[0]` (SPI MOSI / I2C SCL) | `pmod_uio[1]` (SPI SCLK / I2C SDA) | `pmod_uio[2]` (SPI MISO / I2C ARM) | `pmod_uio[3]` (SPI CS_N) | `pmod_uio[4]` | `pmod_uio[5]` | `pmod_uio[6]` | `pmod_uio[7]` |
| **Pmod B (RP2350 Host SPI + Control)** | `host_sck` (`ui[7]`) | `host_cs_n` (`ui[6]`) | `host_mosi` (`ui[5]`) | `host_miso` (`uo[7]`) | `host_irq` (`uo[6]`) | `ext_rst_n` (active-low) | `la_tap_ctrl[0]` (`dut_rst_n`) | `la_tap_ctrl[3]` (`host_irq` mirror) |
| **Pmod C (Logic-Analyzer Tap Header)** | `la_tap_uio[0]` | `la_tap_uio[1]` | `la_tap_uio[2]` | `la_tap_uio[3]` | `la_tap_uio[4]` | `la_tap_uio[5]` | `la_tap_uio[6]` | `la_tap_uio[7]` |
| **Pmod D (Extra Protocol I/O)** | `pmod_uo[0]` | `pmod_uo[1]` | `pmod_uo[2]` | `pmod_uo[3]` | `pmod_ui[0]` | `pmod_ui[1]` | `pmod_ui[2]` | `pmod_ui[3]` |

### 3.2 ULX3S (Lattice ECP5-45F / ECP5-85F, 3.3V LVCMOS33)

Clock source: on-board `25 MHz` (`G2`) -> `EHXPLLL` (`60.000 MHz`, `pll_locked` wired to `EHXPLLL.LOCK`), **or** external `60.000 MHz` `≤ ±50 ppm` oscillator fed into `gp[14]` (`U18`, with `pll_locked = 1'b1`).

| Signal Group | ULX3S Header / Pins (`LVCMOS33`) | Notes |
|---|---|---|
| `pmod_uio[7:0]` | `gp[0..3]` (`B11, A10, A9, B9`), `gn[0..3]` (`C11, A11, B10, C10`) | Set `PULLMODE=UP` on unused bits; add external `2.2k–4.7k` pull-ups on `gp[0..1]` for I2C. |
| `host_sck`, `host_cs_n`, `host_mosi`, `host_miso` | `gp[4..7]` (`A7, C8, B8, A8`) | Connect to RP2350 SPI0 (`GP2=SCK`, `GP5=CSN`, `GP3=MOSI`, `GP4=MISO`). |
| `host_irq`, `ext_rst_n` | `gn[4]` (`A8`/check board rev: `gn[4]=C7`), `gn[5]` (`B7`) (or `btn[0]` `R1` for manual reset) | Share GND between ULX3S and RP2350! |
| `la_tap_uio[7:0]` | `gp[8..11]` (`A6, B6, A5, C6`), `gn[8..11]` (`B5, A4, C5, B4`) | Direct 8-channel Saleae / DSLogic / sigrok header. |
| `led_status[3:0]` | `led[0..3]` (`B2, C2, C1, D2`) | `[0]` 60 MHz heartbeat, `[1]` `be_run` SPI shadow, `[2]` `host_irq`, `[3]` `dut_rst_n`. |

### 3.3 Digilent Arty A7-35T / A7-100T (Xilinx Artix-7, 3.3V LVCMOS33)

Clock source: on-board `100 MHz` (`E3`) -> `MMCME2_BASE` (`60.000 MHz`, `CLKFBOUT_MULT_F=9.0`, `DIVCLK_DIVIDE=1`, `CLKOUT0_DIVIDE_F=15.0`, `LOCKED -> pll_locked`), **or** external `60.000 MHz` `≤ ±50 ppm` oscillator on a clock-capable pin (`pll_locked = 1'b1`).

| Signal Group | Arty A7 Pmod / FPGA Pins (`LVCMOS33`) | Notes |
|---|---|---|
| `pmod_uio[7:0]` | **JA** Pins `1..4, 7..10` (`G13, B11, A11, D12, D13, B18, A18, K16`) | Standard unbuffered Pmod (no 200 Ω series resistors on JA/JD); add `PULLUP true` in `.xdc` + external `2.2k–4.7k` pull-ups on JA1/JA2 for I2C. |
| `host_sck`, `host_cs_n`, `host_mosi`, `host_miso` | **JB** Pins `1..4` (`E15, E16, D15, C15`) | High-speed Pmod JB -> RP2350 SPI0 + shared GND. |
| `host_irq`, `ext_rst_n` | **JB** Pins `7..8` (`J17, J18`) (or `CK_RST` `C2` for board pushbutton) | Wire `ext_rst_n` to RP2350 `GP6` for automated cold-boot tests. |
| `la_tap_uio[7:0]` | **JC** Pins `1..4, 7..10` (`U12, V12, V10, V11, U14, V14, T13, U13`) | High-speed logic-analyzer tap header. |
| `pmod_uo[3:0]`, `pmod_ui[3:0]` | **JD** Pins `1..4, 7..10` (`D4, D3, F4, F3, E2, D2, H2, G2`) | Additional unidirectional protocol pins (`pmod_uo[5:4]`, `pmod_ui[4]` on Shield header if needed). |
| `led_status[3:0]` | `LD4..LD7` (`H5, J5, T9, T10`) | `[0]` heartbeat, `[1]` `be_run`, `[2]` `host_irq`, `[3]` `dut_rst_n`. |

### 3.4 1BitSquared iCEBreaker (Lattice iCE40UP5K — External Peer / BRAM Test Fixture)

Use iCEBreaker as a deterministic hardware peer (e.g., SPI target or I2C target with injectable stuck-SDA fault) or for standalone `fpga_sram_512x16.v` testing (`2 × SB_RAM40_4K`).

| iCEBreaker Pmod | Pins `1..4` (Top) | Pins `7..10` (Bottom) | Suggested Peer Role |
|---|---|---|---|
| **PMOD1A** | `4, 2, 47, 45` | `3, 48, 46, 44` | Direct 1:1 ribbon cable to DUT **Pmod A (`pmod_uio[7:0]`)** |
| **PMOD1B** | `43, 38, 34, 31` | `42, 36, 32, 28` | External fault-injection control / logic-analyzer tap |
| **PMOD2** (Break-off) | `27, 25, 21, 19` | `26, 23, 20, 18` | User buttons & status LEDs |

---

## 4. Clock Accuracy, Host SPI Startup, and External Pull-Up Rules

Per [`docs/PHYSICAL_TIMING_AND_PMODS.md`](../../docs/PHYSICAL_TIMING_AND_PMODS.md):

1. **Clock Accuracy (`60.000 MHz`):**
   - **10BASE-T Ethernet TX (strict IEEE 802.3 compliance):** Use an external **`≤ ±50 ppm`** (or `±25 ppm`) `60.000 MHz` CMOS crystal oscillator so transmitted Manchester frames stay comfortably inside IEEE 802.3's `±100 ppm` tolerance across temperature and aging.
   - **All general protocols (UART, SPI, I2C, SWD, JTAG, 1-Wire, CAN, USB 1.1 LS `±15,000 ppm`, WS2812B, and 10BASE-T RX):** Standard **`±100 ppm`** board crystals (ULX3S 25 MHz -> PLL 60 MHz, Arty A7 100 MHz -> MMCM 60 MHz, or TT RP2350 `+92 ppm` clock) are completely sufficient. BRAAVOS's dual hardware PI-DPLLs track `[-4.0%, +4.25%]` on RX.
2. **Conservative Host SPI Bring-Up Speed (`4–6 MHz`):**
   - Start at **`5.0 MHz`** (recommended `4.0–6.0 MHz` window, SPI Mode 0: `CPOL=0, CPHA=0`).
   - Absolute upper limit is `≤ 7.5 MHz` (`clk_60m / 8`) due to the inbound 2-FF synchronizer + pad round-trip budget.
   - First bring-up checks:
     1. Assert `ext_rst_n = 0` for `≥ 10` cycles (stretched to `≥ RST_HOLD_CYCLES` in `top_fpga_bench.v`), release to `1`, wait `≥ 10` cycles.
     2. Read `G_ID` (`0x8081`) -> expect **`0xC402`**.
     3. Read `CSR_HW_REV` (`0x80FA`) -> expect **`0x0401`** on `v0.4.1+` RTL (or `0x0000` + live `EXT2_DMA_TXN_HOLD` `0x8123 -> 0x8126[12]` capability probe on frozen `v0.4.0`).
3. **External Pull-Up Resistor Values (Open-Drain Buses):**
   - **I2C 100 kHz Standard-Mode, 1-Wire, PS/2:** **`4.7 kΩ`** pull-ups to `3.3V` on `SCL` (`pmod_uio[0]`) and `SDA` (`pmod_uio[1]`).
   - **I2C 400 kHz Fast-Mode / 1 MHz Fast-Mode+:** **`2.2 kΩ`** pull-ups to `3.3V` on `SCL` and `SDA`.
   - **Unused `pmod_uio` pins:** Enable weak FPGA IOB pull-ups (`PULLMODE=UP` / `PULLUP true`) so undriven pins never float during 60 MHz RLE Logic Analyzer capture.
   - **USB 1.1 LS / CAN / 10BASE-T external BOMs:** See [`docs/PHYSICAL_TIMING_AND_PMODS.md`](../../docs/PHYSICAL_TIMING_AND_PMODS.md) Section 4 (`1.5 kΩ` D− pull-up + `22 Ω` series resistors for USB LS; `SN65HVD230` + `120 Ω` for CAN; `AM26LV31`/`32` + `1:1` magnetics for 10BASE-T).

---

## 5. Running the Turnkey Physical-Peer Bench (`run_fpga_peer_bench.py`)

### Simulation Mode (Live `iverilog` against `top_fpga_bench.v`)

```bash
python3 v02/fpga/run_fpga_peer_bench.py --sim --spi-hz 5000000 --out-dir /tmp/braavos_fpga_bench
```

### Real Hardware Mode (RP2350 USB-CDC Bridge + Physical FPGA Board)

```bash
python3 v02/fpga/run_fpga_peer_bench.py --port /dev/ttyACM0 --spi-hz 5000000 --out-dir /tmp/braavos_fpga_bench
```

What the bench executes automatically:
1. **Stage 0 (Cold Boot & Identity):** Pulses `ext_rst_n`, verifies `led_status[3]` (`rst_n`), checks `G_ID == 0xC402`, checks `CSR_HW_REV (0x80FA)` + v0.4 `EXT2_DMA_TXN_HOLD` capability probe at `5.0 MHz` Host SPI, and runs an SRAM #3 BRAM write/readback smoke test.
2. **Stage 1 (Bidirectional SPI Mode 0 + Corrupted-CRC Negative Control):** Loads SPI Mode 0 (`1.875 MHz` SCLK) with glitch-free `T_LANECFG`-before-`G_PINSEL` ordering, runs a 4-byte CRC-8 protected transfer against an external SPI target on `pmod_uio[3:0]`, verifies rejection of a 1-bit corrupted CRC negative control, and dumps SRAM #4 60 MHz RLE LA capture to `fpga_bench_spi_mode0.csv`.
3. **Stage 2 (Hot Reload without Power-Cycle -> Autonomous I2C Recovery):** Without asserting `ext_rst_n` or cycling power, reloads BRAAVOS to the open-drain I2C controller + Byte-Engine recovery firmware on `pmod_uio[1:0]`, triggers a **stuck-SDA bus hang** negative control, waits strictly on external `host_irq` (`uo[6]`) while BRAAVOS executes 9 autonomous NXP UM10204 recovery clocks + STOP + clean retry, and exports `fpga_bench_i2c_recovery.csv`.

---

## 6. Minimal RP2350 MicroPython USB-CDC Bridge Snippet (`--port` Mode)

Flash this minimal `main.py` onto a Raspberry Pi Pico 2 / RP2350 wired to **Pmod B** (`GP2=SCK`, `GP3=MOSI`, `GP4=MISO`, `GP5=CSN`, `GP6=EXT_RST_N`, `GP7=HOST_IRQ`):

```python
import sys, time
from machine import Pin, SPI

csn = Pin(5, Pin.OUT, value=1)
rst_n = Pin(6, Pin.OUT, value=1)
irq = Pin(7, Pin.IN)
spi = SPI(0, baudrate=5_000_000, polarity=0, phase=0, bits=8, sck=Pin(2), mosi=Pin(3), miso=Pin(4))

for raw in sys.stdin:
    parts = raw.strip().split()
    if not parts:
        continue
    cmd = parts[0].upper()
    if cmd == "CFG":
        hz = int(parts[1])
        spi.init(baudrate=hz, polarity=0, phase=0)
        print("OK", hz)
    elif cmd == "RST":
        rst_n.value(0)
        time.sleep_us(max(50, int(parts[1])))
        rst_n.value(1)
        time.sleep_us(100)
        print("OK")
    elif cmd == "IRQ":
        print("IRQ", irq.value())
    elif cmd == "SPI":
        tx = bytes.fromhex(parts[1])
        rx = bytearray(len(tx))
        csn.value(0)
        spi.write_readinto(tx, rx)
        csn.value(1)
        print("RX", rx.hex())
    elif cmd == "PEER":
        # Hook your on-RP2350 PIO/SPI/I2C target peer mode selector here
        print("OK", parts[1])
    else:
        print("ERR unknown_cmd")
```

---

## 7. Evidence & Environment Labeling Policy

Every artifact, CSV waveform, screenshot, and JSON report in this repository MUST clearly separate the three hardware verification environments:

| Label | Underlying Artifact | What It Proves | What It Does **NOT** Prove |
|---|---|---|---|
| **`ENVIRONMENT = FPGA_BENCH`** | `v02/fpga/top_fpga_bench.v` + `fpga_sram_512x16.v` + unmodified RTL on an FPGA (or `--sim`) | Live protocol interoperability with real external MCUs/peers, hot reload over Host SPI, open-drain electrical pull-up behavior, and real-time RLE LA capture. | IHP SG13CMOS5L ASIC timing closure, SRAM macro electrical margins, or post-route cell/wire delays. |
| **`ENVIRONMENT = ROUTED_ASIC_SDF`** | Post-PnR IHP SG13CMOS5L routed gate-level netlist + Min/Typ/Max SDF timing + IHP `RM_IHPSG13_1P_512x16_c2_bm_bist` macro models | ASIC setup/hold timing closure at 60 MHz across PVT corners, routed netlist equivalence, zero X-leakage, and DRC/LVS sign-off. | Post-fabrication silicon yield or external PCB analog parasitics. |
| **`ENVIRONMENT = MEASURED_SILICON`** | Packaged Tiny Tapeout `ttihp27a` IHP SG13CMOS5L silicon measured on physical lab hardware | End-to-end physical silicon performance on fabricated dice. | Not applicable until packaged silicon returns from the foundry. |

All CSV waveforms exported by `run_fpga_peer_bench.py` include `# ENVIRONMENT = FPGA_BENCH` and `# LABEL_POLICY = Distinct from ROUTED_ASIC_SDF and MEASURED_SILICON` in their headers.
