# BRAAVOS plan (Dec 18 2026 to Jan 18 2027)

Hard deadline: Jan 18 2027, 23:59 AoE. Internal freeze: Jan 15 (GDS + precheck green).

| Phase | Dates | Output | Exit check |
|---|---|---|---|
| 0. Skeleton | Dec 18-21 | top module, host SPI port, CSR bus, bit-program bank, SRAM integrated with `ExtendPowerStripes`, cocotb harness | host can write/read every store; CI test green |
| 1. Bit plane | Dec 21-28 | bit-engine (ISA, coder, OD/collision, reflex, DPLL), pin crossbar, FIFOs; bit assembler | UART TX/RX, SPI modes 0-3, I2C controller + target (ACK via reflex) pass against the wire checkers |
| 1b. Early hardening | Dec 26-28 | first full LibreLane run (local, custom GDS action if over 6 h) | area and 50 MHz timing known; SRAM powered (LVS, IR report) |
| 2. Byte plane | Dec 28-Jan 4 | byte-engine, CRC units, mailbox; byte assembler; single-file protocol DSL producing one load image | CAN 2.0A frame with stuffing + CRC-15, USB LS packet (NRZI, stuffing, CRC5/16), 1-Wire, Manchester |
| 3. Proof and closure | Jan 4-11 | SymbiYosys properties, constrained-random ISA tests vs Python model, gate-level sim, timing closure | GL sim passes the protocol suite; precheck green |
| 4. Ship | Jan 11-15 | RP2350 loader (MicroPython), example programs, `docs/info.md`, architecture + ISA docs, [Pmod & physical timing notes](PHYSICAL_TIMING_AND_PMODS.md), [AI usage disclosure](AI_USAGE.md), and [Evidence Ledger](EVIDENCE_LEDGER.md) | public repo ready |
| Buffer | Jan 15-18 | fixes only | submitted |

Stretch (only if phase 2 lands early): 10BASE-T TX (Manchester + NLP), JTAG/SWD examples,
128-word bit bank.

Main risks: SRAM power on CMOS5L (follow the TT example exactly, check LVS and IR early);
timing of the bit-bank read ports at 50 MHz (pipeline the fetch if needed); a 6 h CI limit
(run the flow locally).
