# 16-Protocol Named Real-World Bidirectional `.bproto` Showcase Pack

End-to-end compile, static Dual-Bound timing verification, Whole-Chip Real-Time Calculus (RTC) admission, and live full-chip RTL verification (`iverilog` + `cocotb`) of **16 genuinely distinct, named real-world hardware protocols** compiled with the unmodified `.bproto` VLIW compiler (`v02/compiler/`) and verified on frozen **BRAAVOS `v0.3.3`** RTL (`tt_um_lucasew0_braavos_v02` + real behavioral IHP SRAM macros).

- **Zero RTL changes** (`src/`, `v02/rtl/`, `info.yaml`, `src/config.json` untouched)
- **Zero compiler changes** (`v02/compiler/` untouched)
- **16/16 PASS** compile + Dual-Bound timing + RTC admission + live frozen `v0.3.3` RTL
- **10/16 TRUE BIDIRECTIONAL** (TX + RX or Controller + Target with live host RX FIFO / RX DMA readback)
- **0 open-drain `!(uio_oe & uio_out)` violations** and **0 bus contention cycles** across all 16 protocols
- **15/16 live RTL simulated at 100% unscaled real-time standard rates** (`nec_ir` compiled & verified at 1× real-time `T = 562.5 µs` / `9.0 ms` AGC / `4.5 ms` space, with the exact unmodified VLIW binary simulated at integer 75× prescaler `div = 149` vs `11249` so the entire 16-protocol live RTL suite finishes in **~26 seconds**)

---

## Verified Protocol Matrix (16/16 PASS)

| # | Protocol | Mode | `.bproto` Source | VLIW Words (Threads) | Wheel | Static Skew | RTC (`B_max`) | Wire Edge Error | Live RTL Oracle & Host RX Readback |
| -: | --- | --- | --- | ---: | --- | ---: | --- | ---: | --- |
| 1 | **SMBus 2.0 + PEC CRC-8** (`smbus_pec`) | **BIDIR** (OD) | [`smbus_pec.bproto`](programs/smbus_pec.bproto) | 31 (2T) | `[0,1,2]` | 0.0000% | ADMITTED (`4`) | 0.0080% | Controller ACKs `[0,0,0,0]`, Target RX DMA `['0x90','0x01','0xA5','0xCE']`, HW `CRC0=0x00`, `CRC1=0x00` |
| 2 | **Dallas/Maxim 1-Wire DS18B20** (`onewire_ds18b20`) | **BIDIR** (OD) | [`onewire_ds18b20.bproto`](programs/onewire_ds18b20.bproto) | 33 (1T) | `[0,1,2,3]` | 0.0000% | ADMITTED (`1`) | 0.0080% | 480 µs Reset + live Presence RX `0` + TX cmd `0xBE` + Host RX DMA scratchpad `0xA6` |
| 3 | **IBM PS/2 Keyboard** (`ps2_keyboard`) | **BIDIR** (OD) | [`ps2_keyboard.bproto`](programs/ps2_keyboard.bproto) | 23 (1T) | `[0,1,2,3]` | 0.0000% | ADMITTED (`2`) | 0.0080% | Device->Host 11b odd-parity scan code `0x1C` RX + 111 µs CLK inhibit RTS + `0xF2` TX + ACK `0` RX |
| 4 | **IEEE 1149.1 JTAG TAP** (`jtag_tap`) | **BIDIR** | [`jtag_tap.bproto`](programs/jtag_tap.bproto) | 34 (1T) | `[0,1,2,3]` | 0.0000% | ADMITTED (`2`) | 0.0080% | Full TAP FSM (`TLR->ShiftDR->UpdDR->RTI`), TDI `0xCAFEBABE`, Host RX `IDCODE = 0x1BA00477` |
| 5 | **ARM Serial Wire Debug** (`swd_dpidr`) | **BIDIR** | [`swd_dpidr.bproto`](programs/swd_dpidr.bproto) | 23 (1T) | `[0,1,2,3]` | 0.0000% | ADMITTED (`4`) | 0.0080% | Req `0xA5` TX + Hi-Z Trn (`OE=0`) + Host RX `ACK=0b001`, `DPIDR=0x2BA01477`, parity `0` |
| 6 | **Quad-SPI Flash Fast Read** (`qspi_flash_read`) | **BIDIR** | [`qspi_flash_read.bproto`](programs/qspi_flash_read.bproto) | 40 (4T) | `[0,1,2,3]` | 0.0000% | ADMITTED (`2`) | 0.0079% | 1-bit `0x6B` + `0x123456` TX + 8 dummy (`IO0 OE=0`) + 4-lane Quad RX `['0xA5','0x3C','0xF0','0x5A']` |
| 7 | **Philips I2S Stereo Audio** (`i2s_stereo`) | **BIDIR** | [`i2s_stereo.bproto`](programs/i2s_stereo.bproto) | 30 (2T) | `[0,1,2,3]` | 0.0000% | ADMITTED (`1`) | 0.0079% | 1.5 MHz BCLK, exact 1-BCLK MSB delay, RX DMA loopback `['0x5A3C','0xC3A5','0x1234','0xBEEF']` |
| 8 | **Modbus RTU** (`modbus_rtu`) | **BIDIR** | [`modbus_rtu.bproto`](programs/modbus_rtu.bproto) | 27 (2T) | `[0,1,2]` | 0.2240% | ADMITTED (`1`) | 0.2320% | 115.2 kbaud 8N1 + RS-485 DE + RX DMA `['0x01','0x03','0x02','0x12','0x34','0xB5','0x33']`, HW `CRC0/1=0x0000` |
| 9 | **MIL-STD-1553B Avionics** (`mil_std_1553b`) | TX | [`mil_std_1553b.bproto`](programs/mil_std_1553b.bproto) | 18 (1T) | `[0,1,2]` | 0.0000% | ADMITTED (`1`) | 0.6320% | 1 Mbps Diff Manchester II: Cmd Sync + `0x1821` (odd P) + Data Sync + `0xA5C3` (odd P) + 0V idle |
| 10 | **DMX512-A Stage Lighting** (`dmx512a`) | TX | [`dmx512a.bproto`](programs/dmx512a.bproto) | 12 (1T) | `[0,1,2,3]` | 0.0000% | ADMITTED (`1`) | 0.0080% | 250 kbaud 8N2: 92 µs BREAK (≥88 µs) + 12 µs MAB (≥8 µs) + Start `0x00` + `['0xFF','0x80','0x40','0x01']` |
| 11 | **WS2812B RGB LED** (`ws2812b_rgb`) | TX | [`ws2812b_rgb.bproto`](programs/ws2812b_rgb.bproto) | 9 (1T) | `[0,1,2]` | 0.0000% | ADMITTED (`1`) | 0.0080% | 800 kHz asymmetric `T0H=400ns`/`T1H=800ns`: 2×24-bit GRB `['0x55AA33','0xFF0081']` + 55.2 µs Reset |
| 12 | **MIDI 1.0** (`midi_31250`) | **BIDIR** | [`midi_31250.bproto`](programs/midi_31250.bproto) | 26 (2T) | `[0,1,2,3]` | 0.0000% | ADMITTED (`1`) | 0.0080% | Exact 31.25 kbaud 8N1 Note-On/Note-Off RX DMA loopback `['0x90','0x3C','0x64','0x80','0x3C','0x40']` |
| 13 | **ARINC 429 Avionics** (`arinc_429`) | TX | [`arinc_429.bproto`](programs/arinc_429.bproto) | 14 (2T) | `[0,1,2,3]` | 0.0000% | ADMITTED (`1`) | 0.1747% | 100 kbps Bipolar RZ `HI`/`LO` (0 mutual-exclusion violations): Label `0o204`, SDI `1`, Data `0x1A5B3`, SSM `3`, odd P |
| 14 | **SAE J2716 SENT** (`sent_j2716`) | TX | [`sent_j2716.bproto`](programs/sent_j2716.bproto) | 4 (1T) | `[0,1,2,3]` | 0.0000% | ADMITTED (`1`) | 0.0080% | 3.000 µs tick, 56-tick Cal + Status `0x3` + 6 nibbles `[A,5,C,3,9,6]` + SAE J2716 CRC-4 OK |
| 15 | **DHT22 / AM2302 Sensor** (`dht22_sensor`) | **BIDIR** (OD) | [`dht22_sensor.bproto`](programs/dht22_sensor.bproto) | 18 (1T) | `[0,1,2,3]` | 0.0000% | ADMITTED (`1`) | 0.0080% | 850 µs Host Start + 80/80 µs Slave Resp + 40-bit RX DMA: `55.2% RH`, `24.5 °C`, checksum `0x1F` OK |
| 16 | **NEC Infrared Remote** (`nec_ir`) | TX | [`nec_ir.bproto`](programs/nec_ir.bproto) | 4 (1T) | `[0,1,2]` | 0.0000% | ADMITTED (`1`) | 0.0080% | 1× real compile (`T=562.5 µs`, `9ms/4.5ms`); 75× integer prescaler RTL sim: `16T/8T`, `Addr=0x00/0xFF`, `Cmd=0x45/0xBA` |

---

## Reproducing All Results

Standalone execution (compiles frozen `v0.3.3` RTL, runs all 16 protocols in parallel, regenerates [`results.json`](results.json)):

```bash
python3 v02/verif/real_protocol_catalog/test_real_protocol_catalog.py
```

Or via `pytest`:

```bash
pytest -v v02/verif/real_protocol_catalog/test_real_protocol_catalog.py
```
