## How it works

BRAAVOS is a reprogrammable protocol emulator split into two planes. Four bit-engines run
small cycle-exact programs that own the wires: they shift bits through hardware line
coders (NRZI, Manchester, bit stuffing), drive pins push-pull or open-drain with collision
detection, and use a 4-slot reflex table to answer within one tick (for example the I2C
ACK). A mid-plane of FIFOs and two CRC/LFSR units connects them to a 16-bit byte-engine
that runs from an IHP SRAM and handles framing, addressing and the host mailbox.
Everything is loaded at run time over the host SPI port. See `docs/architecture.md`.

## How to test

From the RP2350, use SPI mode 0 on ui[7] (SCK), ui[6] (CS_n), ui[5] (MOSI) and uo[7]
(MISO), with SCK at most clk/8. Write `0x02 addrH addrL` followed by 16-bit words; read
with `0x03 addrH addrL 0x00`. Reading address 0x8081 returns the chip ID 0xC401. Load
bit-engine programs at 0x4000, byte-engine code at 0x0000, configure the engines at
0x8000 and start them by writing GCTRL (0x8080). Example programs are in `test/test.py`.

## External hardware

None for push-pull protocols (UART, SPI). Open-drain buses (I2C, 1-Wire) need pull-up
resistors on the uio pins used; CAN and USB need a transceiver Pmod.
