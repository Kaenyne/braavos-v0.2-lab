## How it works

BRAAVOS (`tt_um_lucasew0_braavos_v02`, `G_ID = 0xC402`, `CSR_HW_REV = 0x0401`, **v0.4.1**) is a
reprogrammable, 100% single-edge, latch-free `60 MHz` protocol emulator ASIC built around a
4-context 32-bit VLIW barrel core, a `60 MHz` pin front-end with hardware clock recovery and
open-drain clamping, a pipelined 2-cycle 16-bit Byte Engine with DMA-aware prefetch throttling,
dual-channel fair round-robin transactional burst DMA, and an on-chip RLE logic analyzer/glitch
fuzzer backed by four `1 KiB` IHP SRAM macros.

Four hardware threads share a `512×32` dual-SRAM code store (SRAM #1/#2, 128 VLIW bundles per
thread) on a programmable `L ≤ 8` asymmetric TDM schedule wheel (`[0,1,2,3]` balanced `15 MHz`/thread,
`[0,1,2]` for full-duplex 10BASE-T, or `[0,0,0,0]` at `60 MHz` single-thread with zero-overhead
`FLOW_RPT` forwarding). The `60 MHz` pin front-end combines a full pin crossbar, four 4-input LUT
Pin-CLCs with saturating sustain filters, a 6-rule wildcard TCAM reflex unit for 1-cycle
(`16.67 ns`) pin overrides and thread traps, an atomic read-latched 24-bit hardware timestamp
counter (`TMR_LO`/`TCAP_LO`), and a post-mux hardware open-drain clamp (`CSR_PIN_OD_MASK = 0x80F9`)
enforced at the final `uio[7:0]` pads after crossbar, TCAM, LA fuzzer, and Ext3 overrides.
Integrated extensions add two `60 MHz` fractional PI-DPLLs (`[-4.0%, +4.25%]` drift tracking), a
per-pin Majority-3/EMI glitch filter (Ext1), a 1-cycle `4×4` thread event crossbar and dual-channel
fair-RR transactional burst DMA (`TXN_HOLD`/`TXN_KEEP`/`TXN_UNDO`/`TXN_RESUME`, 1-FF/ch `addr_sat`,
hardware `wrap=0` bounds clamping, and conflict guards in Ext2), a TCAM/CLC-triggered autonomous
glitch injector (Ext3), and a dual-stream lockstep comparator (`braavos_pair`). A dedicated
`512×16` SRAM (#4) backs the `60 MHz` lossless run-length-encoded logic analyzer (8-channel or
4-channel, with sticky `LA_STAT[15]` wrap flag) and deterministic glitch fuzzer. The pipelined
16-bit Byte Engine (`512×16` SRAM #3, 2-cycle ALU via speculative prefetch with DMA holdoff
throttle, two programmable CRC-1..32 units, ten `4×16` FWFT FIFOs with race-free W1C drop
diagnostics in `CSR_FIFO_DROP_STAT = 0x80F8`, and a host mailbox) enables 100% autonomous on-chip
framing and protocol replies (including zero-host-SPI 10BASE-T ARP + ICMP Echo Reply and stateful
AETHER-16). Everything is loaded at run time over the Host SPI port. See
`v02/docs/architecture.md`, `docs/EVIDENCE_LEDGER.md`, and `docs/PHYSICAL_TIMING_AND_PMODS.md`.

## How to test

From the RP2350 (or `v02/sw/rp2350_loader.py` / `v02/examples/rp2350_bringup_minimal.py`), hold
`rst_n` low across at least `2` rising `60 MHz` clock edges (recommend `≥ 16` clocks = `267 ns`),
release `rst_n` high for `≥ 16` clocks, and use SPI Mode 0 on `ui[7]` (`SCK`), `ui[6]` (`CS_n`),
`ui[5]` (`MOSI`), and `uo[7]` (`MISO`) at a conservative `4–6 MHz` (`5 MHz` default; `≤ 7.5 MHz` /
`clk/8` CMOS5L pad + 2-FF synchronizer budget at `60 MHz`). Write `0x02 addrH addrL` followed by
16-bit words; read with `0x03 addrH addrL 0x00` followed by 16-bit payload clocks. Reading `G_ID`
(`0x8081`) returns `0xC402` and `CSR_HW_REV` (`0x80FA`) returns `0x0401`. Bus decoding is strict
across four windows (`0x0000–0x01FF` Byte-Engine SRAM #3, `0x4000–0x43FF` 512×32 VLIW code store
even=LO16/odd=HI16, `0x6000–0x61FF` RLE LA SRAM #4, `0x8000–0x81FF` CSRs); unmapped reads return
`0x0000` and unmapped writes are ignored. Check `CSR_FIFO_DROP_STAT` (`0x80F8`) for zero drops or
DMA configuration errors, configure `CSR_PIN_OD_MASK` (`0x80F9`) for open-drain pins, and start
threads/Byte-Engine via `G_CTRL` (`0x8080`). For a fast end-to-end check, run
`python3 v02/examples/rp2350_bringup_minimal.py --mock`,
`bash v02/examples/quickstart_unfamiliar_proto.sh`, or `pytest -q v02/sw/ v02/verif/test_repo_hygiene_guard.py`.

## External hardware

None for push-pull 3.3V CMOS protocols (UART, SPI, ARM SWD, JTAG, QSPI, I2S, MDIO, WS2812B,
AETHER-16). Open-drain buses (I2C, SMBus, 1-Wire, PS/2, DHT22) require external pull-up resistors
(`2.2–4.7 kΩ`) on the `uio` pins used (with `CSR_PIN_OD_MASK` enforcing open-drain safety at the
pads). Physical USB 1.1 Low-Speed requires a `1.5 kΩ` `D−` pull-up and `22 Ω` series resistors;
CAN 2.0A requires a 3.3V CAN transceiver and `120 Ω` termination; 10BASE-T Ethernet requires a
differential driver/receiver, `1:1` magnetics, and an external `≤ ±50 ppm` `60 MHz` oscillator for
strict IEEE 802.3 TX frequency compliance (see `docs/PHYSICAL_TIMING_AND_PMODS.md`).
