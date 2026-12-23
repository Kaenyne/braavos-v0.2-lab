# CHRONOS: dual-plane protocol emulator (architecture spec, v0.1)

Status: draft for review. Target: Tiny Tapeout ttihp27a, IHP SG13CMOS5L, 8x4 tiles, 60 MHz.

## 1. Idea in one paragraph

A protocol is split where real communication silicon splits it. Four small **bit-engines**
own the wire: cycle-exact timing, line coding (NRZI, Manchester, bit stuffing), open-drain
bus behaviour, clock recovery and a 4-slot **reflex table** for half-bit turnarounds such as
the I2C ACK. A **mid-plane** of FIFOs and two bit-serial **CRC/LFSR units** moves words
between the planes and computes checksums as bits stream past, for free. One shared 16-bit
**byte-engine**, running from a single IHP SRAM macro, owns the frame: headers, addressing,
command parsing, CRC finalisation and the host mailbox. Everything (both program stores and
all configuration) is loaded at run time by the host over SPI, so the chip can run protocols
it was never designed for.

```
 host SPI (RP2350) ──► host port ──► CSR bus ◄──────────────── byte-engine (16-bit, SRAM 512x16)
                                       │                             ▲ IN/OUT ports
            ┌──────────────────────────┼─────────────────────────────┤
            ▼                          ▼                             │
   4 program stores (32x16 latch)   mid-plane: 4x TX FIFO, 4x RX FIFO, 2x CRC/LFSR, mailbox
            │ one per engine                    ▲ ▼
   ┌────────┴────────┬────────────────┬─────────┴───────┐
   BE0              BE1              BE2               BE3    (bit-engines: coder, OD, reflex, DPLL)
   └──── 4 lanes each ──── pin crossbar ──── ui[4:0], uo[5:0], uio[7:0]
```

## 2. Pins

| Pin | Use |
|---|---|
| ui[7] / ui[6] / ui[5] | host SPI SCK / CS_n / MOSI (mode 0, SCK <= clk/8) |
| uo[7] / uo[6] | host SPI MISO / host IRQ (set by the byte-engine) |
| ui[4:0] | protocol inputs (P16..P20) |
| uo[5:0] | protocol outputs (P8..P13) |
| uio[7:0] | protocol bidirectional pins, open-drain capable (P0..P7) |
| clk, rst_n | system clock (60 MHz target, RP2350 supplied), synchronous reset |

The 19 protocol pins are reached through a crossbar: each bit-engine has 4 logical lanes.
Every lane picks any input source (any uio, any ui[4:0], or the internal loopback of any
uo[5:0]), and every output pin picks which engine/lane drives it. Loopback lets one chip run
controller and target of a protocol against each other with no external wiring.

External Pmod: series resistors only for push-pull lines; pull-ups (and 3.3 V tolerant
level shifting) for open-drain buses (I2C, 1-Wire); a CAN transceiver for real CAN; a
USB LS transceiver or resistor network for USB.

## 3. Reset and volatility

`rst_n` (synchronised internally) clears every control flop: engines halted, FIFOs empty,
flags clear, pin crossbar disconnected (all uio as inputs). Program stores (bit-program
latches, SRAM) are not reset: they are always reloaded by the host after reset or after the
design is reselected. Nothing relies on power-up values.

## 4. Bit-engine (x4)

State per engine: PC (6 b, the low 5 address the engine's own 32-word store, with start/wrap registers), X and Y
(8 b counters), TSR and RSR (16 b shift registers with bit counters), a 16.8 fractional
clock divider producing a `tick`, 4 lanes, flags (reflex, collision, error, irq).

Every instruction takes exactly `1 + dly` ticks, so wire timing is exact and readable from
the listing. WAIT polls its condition every clock (not every tick), so edge latency is
2 clocks of input sync, independent of the divider.

### 4.1 Encoding (16 bits)

```
[15:13] op | [12:11] ss | [10:8] dly | [7:0] arg        (WAIT, OUT, IN, SET, CTL)
[15:13] op | [12:8] cond | [7:6] lane | [5:0] target    (JMP)
[15:13] op | [12] dst | [11:10] src | [9:8] 0 | [7:0] imm  (LD)
```
`ss` is side-set on the configured side-set lane: 00 none, 01 drive 0, 10 drive 1, 11 toggle.
`dly` adds 0..7 ticks.

| op | name | arg | meaning |
|---|---|---|---|
| 0 | JMP cond, lane, target | cond[4] invert, cond[3:0]: 0 always, 1 X!=0 (post-dec), 2 Y!=0 (post-dec), 3 lane pin high, 4 reflex hit, 5 collision, 6 TX data available, 7 RX FIFO not full, 8 error, 9 TSR empty, 10 doorbell (from byte-engine) | branch |
| 1 | WAIT | [7] pol, [6] resync, [5:4] lane, [3:0] src: 0 pin level, 1 pin edge (pol 1 rise, 0 fall), 2 TX data available, 3 doorbell, 4 reflex hit | stall until true; `resync` re-phases the divider so the next tick lands half a period later (bit-centre sampling) |
| 2 | OUT | [7:6] lane, [5:4] src: 0 TSR through TX coder, 1 const 0, 2 const 1, 3 reflex (hit ? value : release); [3] feed CRC | drive one bit time |
| 3 | IN | [7:6] lane, [5] through RX decoder, [4] feed CRC | sample one bit into RSR, evaluate reflex table |
| 4 | SET | [7:4] lane mask, [3:0] values | set several lanes at once (e.g. USB SE0) |
| 5 | LD | dst X/Y; src 0 imm, 1 RSR[7:0], 2 RX bit count | load a counter |
| 6 | CTL | [7:4] sub, [3:0] a | 0 PULL (a0 block), 1 PUSH (a0 block), 2 IRQ, 3 CLR flags (a: reflex, coll, err, rx count), 4 CRC init (a0 tx, a1 rx), 5 MODE (a0 tx stuff, a1 rx destuff), 6 HALT, 7 NOP |
| 7 | (reserved, NOP) | | |

### 4.2 Line coding (zero-cycle stream modifiers)

TX path: `TSR bit -> CRC tap -> stuffer -> NRZI / Manchester -> lane`.
RX path: `lane -> NRZI / Manchester decode -> destuffer -> CRC tap -> RSR`.
Modes per engine: RAW, NRZI (transition on 0, as USB), Manchester (selectable polarity),
bit stuffing after N = 1..8 equal bits, either "ones only" (USB) or "either polarity" (CAN).
A stuffed bit **replays the instruction**: the stuff bit occupies the bit time and the same
OUT/IN executes again, so loop counters count data bits, never wire bits. Stuff violations
and Manchester errors set the error flag. With `autopull`/`autopush` the TSR/RSR refill
from and spill to the mid-plane FIFOs at a programmable threshold (1..16 bits, MSB or LSB
first).

### 4.3 Open drain and collision

A lane in open-drain mode never drives 1: writing 1 releases the pin (oe = 0). When an IN
samples a lane that is driven or released high but reads 0, the collision flag is set in
that same cycle, at the sample point the program chose. This gives CAN/I2C arbitration loss and I2C clock stretching (WAIT on the SCL lane).
Formal property: an OD lane never has `oe & out`.

### 4.4 Reflex table (4 slots)

Slot: `en, count[4:0], mask[7:0], match[7:0], value, irq`. After every IN, a slot fires if
`rx_count == count && (rx_data[7:0] & mask) == match`; the lowest firing slot latches
`reflex_hit` and `reflex_value` (and optionally raises an IRQ to the byte-engine). The next
`OUT src=reflex` drives it, one tick later. The byte-engine writes the slots, for example
its own I2C address, so ACK/NACK needs no byte-engine round trip.

### 4.5 Clock recovery

Besides WAIT resync, an engine can enable a simple DPLL: any edge on the selected lane
re-phases the divider to mid-period. With UART, CAN or USB this tracks ppm drift and stuff
edges across a frame.

## 5. Mid-plane

- Per engine: TX FIFO and RX FIFO, 4 x 16 b each.
- Two CRC/LFSR units: polynomial up to 32 b, width 1..32, init, reflected or not.
  Each attaches to one engine's TX or RX tap and updates once per data bit (after
  destuffing, before stuffing). The tap is registered, so the value follows the engine by one
  clock. The byte-engine can also feed bytes (one bit per clock,
  8 clocks per byte) and read or seed the value. As an LFSR it serves PRBS and scramblers.
- Mailbox: host-to-byte-engine and byte-engine-to-host FIFOs (4 x 16 b) plus host IRQ.

## 6. Byte-engine

16-bit load/store machine, 8 registers (r0 reads 0), flags Z C N, multi-cycle (2 to 3
clocks per instruction, about 24 MIPS at 60 MHz). Code and data share one
`RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM. At 1 Mbit/s it has 480 clocks per byte.

| op[15:12] | name | fields |
|---|---|---|
| 0 | ALU rd, rs | [11:9] rd, [8:6] rs, [2:0] fn: add sub and or xor shl shr mov |
| 1 | ADDI rd, imm6 | signed |
| 2 | LDI rd, imm8 | rd = imm8 |
| 3 | LUI rd, imm8 | rd[15:8] = imm8 |
| 4 / 5 | LD / ST rd, [rs+imm6] | SRAM data |
| 6 / 7 | IN / OUT rd, port8 | CSR bus (FIFOs, CRC, engine config, mailbox, timer) |
| 8 | B cond, off8 | eq ne cs cc mi pl always |
| 9 | JAL rd, addr9 | |
| 10 | JR rs | |
| 11 | WAITEV mask8 | sleep until an event: RX data (per engine), TX space, mailbox, reflex IRQ, timer |
| 12 | CMPI rd, imm8 | flags only |
| 13 | ANDI rd, imm8 | |
| 14 | SHI rd, imm | shift by constant |
| 15 | HALT / NOP | |

## 7. Host port and memory map

SPI mode 0. `0x02 addrH addrL dH dL ...` writes 16-bit words with auto-increment;
`0x03 addrH addrL dummy` then reads. Only the first word of a read burst has side effects
(FIFO pops); later words are prefetched, so FIFOs are read one word per transaction.
Host accesses win arbitration; the byte-engine waits a cycle.

| Address | Contents |
|---|---|
| 0x0000-0x01FF | byte-engine SRAM |
| 0x4000-0x407F | bit-program stores, engine e at 0x4000 + e*0x20 (read back only while engine e is halted) |
| 0x8000-0x80FF | CSRs (the byte-engine sees the same 256 registers as ports 0x00-0xFF) |

CSR map: engine e at `e*0x20`: CTRL, START, WRAP, DIV_INT, DIV_FRAC, SHIFT, CODE,
LANECFG, LANEIN0/1, SSCFG, STATUS, TXFIFO, RXFIFO, FLAGS, reflex slots at +0x10.
Global at 0x80: GCTRL (start engines together, byte-engine run/reset), ID, output pin
select (0x82 + pin), CRC0 at 0x90, CRC1 at 0xA0, mailbox at 0xB0, timer at 0xB8.
Exact bit fields live in `src/chronos_pkg.vh` and the toolchain.

## 8. Area estimate

First Yosys + ABC mapping to the sg13cmos5l typical library (Dec 18): about 441K um2
including the 45K um2 SRAM, so about 44% of the ~1.0 mm2 die (CRC units 15K um2 each
after making the byte feed bit-serial). Bit-engines
40K um2 each, bit-program bank and top glue ~110K um2, byte-engine 27K um2. Still to
check in place and route: clock tree, buffering, routing congestion.

Dec 22, after place and route at 60 MHz with four 32x16 latch stores (2048 latches in place
of the 64x16 flop bank): 53% utilization including the SRAM.

Original estimate, with the 64x16 shared bank:

| Block | Flops | Cells (rough) |
|---|---|---|
| Bit-program bank 64x16 + 4 read ports | 1024 | 4.5K |
| 4 bit-engines | 4 x 300 | 6K |
| FIFOs, mailbox | 576 | 1.8K |
| 2 CRC units | 200 | 0.8K |
| Byte-engine core | 180 | 2.5K |
| Host port, CSR bus, crossbar | 200 | 1.5K |
| **Total** | **~3.4K** | **~17K of ~32K** |

The SRAM macro is 236.8 x 191.3 um (about 4.5 % of the area).

## 9. Verification

cocotb on Icarus (RTL and gate level), reusing the SPI and I2C wire checkers from the
`codex/bus-protocol-checker` branch as scoreboards; a Python golden model of both ISAs for
constrained-random differential testing; SymbiYosys properties (OD never drives 1, FIFOs
never overflow or reorder, reflex fires within one tick, stuff replay preserves data);
gate-level simulation with the IHP SRAM model.
