## How it works

BRAAVOS (`tt_um_lucasew0_braavos_v02`, `G_ID = 0xC402`, frozen `v0.3.3` silicon at commit `5c15dbb`
with `v0.3.6` compiler, verification, and host tooling) is a reprogrammable, latch-free 60 MHz
protocol emulator ASIC built around a 4-stage barrel-threaded 32-bit VLIW core, a 60 MHz pin
front-end, hardware clock recovery and DMA extensions, an on-chip RLE logic analyzer/glitch fuzzer,
and a 16-bit byte-engine mid-plane.

Four hardware threads share a `512x32` dual-SRAM code store (SRAM #1/#2, 128 VLIW bundles per
thread) on a programmable `L <= 8` asymmetric TDM schedule wheel (`[0,1,2,3]` balanced 15 MHz/thread,
`[0,1,2]` for full-duplex 10BASE-T, or `[0,0,0,0]` at 60 MHz single-thread). The 60 MHz pin front-end
combines a full pin crossbar, four 4-input LUT Pin-CLCs with saturating sustain filters, a 6-rule
wildcard TCAM reflex unit for 1-cycle (`16.7 ns`) pin overrides and thread traps, and a 24-bit
hardware timestamp counter. Silicon extensions add two 60 MHz fractional PI-DPLLs (`[-4.0%, +4.25%]`
drift tracking), a per-pin Majority-3/EMI glitch filter (Ext1), a 1-cycle 4x4 thread event crossbar
and dual-channel burst DMA (Ext2), a TCAM-triggered glitch injector (Ext3), and a dual-stream
lockstep comparator (`braavos_pair`). A dedicated `512x16` SRAM (#4) backs the 60 MHz lossless
run-length-encoded logic analyzer (8-channel or 4-channel) and glitch fuzzer. A 16-bit byte-engine
with its own `512x16` SRAM (#3), two programmable CRC-1..32 units, ten `4x16` FWFT FIFOs, and a host
mailbox enables 100% autonomous on-chip framing and protocol replies (including zero-host-SPI
10BASE-T ARP + ICMP Echo Reply). Everything is loaded at run time over the host SPI port. See
`v02/docs/architecture.md`, `docs/EVIDENCE_LEDGER.md`, and `docs/PHYSICAL_TIMING_AND_PMODS.md`.

## How to test

From the RP2350 (or `v02/sw/rp2350_loader.py`), hold `rst_n` low across at least 2 rising `60 MHz`
clock edges (recommend `>= 10`), release `rst_n`, and use SPI Mode 0 on `ui[7]` (SCK), `ui[6]`
(CS_n), `ui[5]` (MOSI), and `uo[7]` (MISO) at `4–6 MHz` (`5 MHz` default; `<= 7.5 MHz` / `clk/8`
CMOS5L pad + 2-FF synchronizer budget at `60 MHz`). Write `0x02 addrH addrL` followed by 16-bit
words; read with `0x03 addrH addrL 0x00` followed by 16-bit payload clocks. Reading `G_ID` at
`0x8081` returns `0xC402`. Load 32-bit VLIW thread programs at `0x4000–0x43FF` (even address = low
16 bits, odd address = high 16 bits), byte-engine code/data at `0x0000–0x01FF`, configure CSRs at
`0x8000–0x8154`, and start threads/byte-engine by writing `G_CTRL` (`0x8080`). Simulation, `.bproto`
compiler, and `v0.3.6` verification suites live in `v02/test/`, `v02/compiler/`, and `v02/verif/`
(e.g., `make -C v02/test WAVES=0`, `pytest -v v02/verif/test_eth10_onchip_responder.py`, and
`pytest -v v02/verif/real_protocol_catalog/test_real_protocol_catalog.py`).

## External hardware

None for push-pull 3.3V CMOS protocols (UART, SPI, ARM SWD, JTAG, QSPI, I2S, MDIO, WS2812B).
Open-drain buses (I2C, SMBus, 1-Wire, PS/2, DHT22) require external pull-up resistors (`2.2–4.7 kΩ`)
on the `uio` pins used. Physical USB 1.1 Low-Speed requires a `1.5 kΩ` `D-` pull-up and `22 Ω`
series resistors; CAN 2.0A requires a 3.3V CAN transceiver and `120 Ω` termination; 10BASE-T Ethernet
requires a differential driver/receiver, `1:1` magnetics, and an external `±50 ppm` `60 MHz`
oscillator for strict IEEE 802.3 TX frequency compliance (see `docs/PHYSICAL_TIMING_AND_PMODS.md`).
