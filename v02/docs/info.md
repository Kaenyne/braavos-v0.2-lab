## How it works

BRAAVOS v0.2 is a reprogrammable protocol emulator built around a 4-stage barrel-threaded
32-bit VLIW core, a 60 MHz pin front-end, an on-chip logic analyzer and glitch fuzzer, and a
reused 16-bit byte-engine mid-plane. Four hardware threads share one `512x32` dual-SRAM code
store (128 instructions per thread) on a programmable 8-entry TDM schedule wheel (`[0,1,2,3]`
balanced, `[0,1,2]` for full-duplex 10BASE-T, or `[0,0,0,0]` at 60 MHz). The 60 MHz pin
front-end combines the pin crossbar, four 4-input LUT Pin-CLCs with saturating sustain
counters, a 6-rule wildcard TCAM reflex unit for 1-cycle pin overrides and thread traps, and a
24-bit timestamp counter. A dedicated `512x16` SRAM backs a 60 MHz run-length-encoded logic
analyzer (8-channel or 4-channel) and a cycle-accurate glitch injector. A 16-bit byte-engine
with its own `512x16` SRAM, two CRC/LFSR units, FIFOs, and mailbox handles framing and host
communication. Everything is loaded at run time over the host SPI port. See
`v02/docs/architecture.md`.

## How to test

From the RP2350, use SPI mode 0 on `ui[7]` (SCK), `ui[6]` (CS_n), `ui[5]` (MOSI) and `uo[7]`
(MISO), with SCK at most `clk/8`. Write `0x02 addrH addrL` followed by 16-bit words; read with
`0x03 addrH addrL 0x00`. Reading `G_ID` at `0x8081` returns `0xC402`. Load 32-bit thread
programs at `0x4000-0x43FF` (even address = low 16 bits, odd address = high 16 bits),
byte-engine code at `0x0000-0x01FF`, configure CSRs at `0x8000-0x810A`, and start threads by
writing `G_CTRL` (`0x8080`). Simulation tests are in `v02/test/` (`make -C v02/test`).

## External hardware

None for push-pull protocols (UART, SPI, ARM SWD, JTAG, WS2812B). Open-drain buses (I2C,
1-Wire, PS/2) need external pull-up resistors on the `uio` pins used; physical CAN, USB, or
10BASE-T links need a transceiver or magnetics Pmod.
