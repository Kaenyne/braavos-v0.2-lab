"""
BRAAVOS v0.2 Hybrid — Complete 8-Protocol Example Library.

Provides clean, well-commented, assembled 32-bit VLIW programs, Byte-Engine
helpers, TDM wheel configurations, Pin-CLC LUTs, Wildcard TCAM Reflex rules,
and CRC unit configurations for all 8 target protocols:

  1. UART             (full-duplex TX + RX at 115200 baud & 1.5 Mbps high-speed)
  2. SPI Modes 0..3   (all 4 CPOL/CPHA combinations, full-duplex, zero power-on glitch)
  3. Full I2C         (Controller + Target, START, 7b addr, 1-cyc TCAM ACK, clock
                       stretching, multi-byte data, 1-cyc Pin-CLC STOP trap)
  4. CAN 2.0A         (1.00 Mbps uniform-bit 5-bit stuffing TX & RX, live HW CRC-15
                       via Byte-Engine, arbitration win + 1-cyc TCAM arb-loss kill, ACK)
  5. USB 1.1 Low-Spd  (1.50 Mbps NRZI + 6-ones stuffing + live HW CRC-16 + SE0 EOP +
                       dynamic OE turnaround + RX ACK + 1-cyc Pin-CLC SE0 trap)
  6. 10BASE-T FD      (10.00 Mbps full-duplex TX + RX on 3-slot wheel [0,1,2],
                       100% valid diff-Manchester on both phases, live CRC-32, clean EOF)
  7. ARM SWD          (half-duplex push-pull turnaround with 0 contention cycles,
                       8b request, 3b ACK, 32b IDCODE, parity)
  8. 1-Wire           (real 60 MHz pulse-width 480 us Reset / Presence / Write-0 /
                       Write-1 / Read using 24-bit hardware timestamp timer)

All builders return a `ProtocolBundle` that can be loaded directly onto RTL via
`v02/test/test_v02_protocols.py` OR onto real hardware via `v02/sw/rp2350_loader.py`.
"""

from __future__ import annotations

import os
import sys

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_THIS_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
_V01_SW_DIR = os.path.join(os.path.dirname(_V02_DIR), "sw")
for _p in (_SW_DIR, _V01_SW_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from braavos.byteasm import assemble as byte_assemble  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm, assemble  # noqa: E402


# =============================================================================
# Reusable Data Structures (MicroPython-friendly: no dataclasses dependency)
# =============================================================================
class ThreadBundle:
    """Assembled 32-bit VLIW program + CSR configuration for one hardware thread."""

    def __init__(
        self,
        tid,
        role,
        asm,
        div=0,
        shift=0x077,
        lanecfg=0,
        lanein0=0,
        lanein1=0,
        start_pc=0,
        trap_label=None,
    ):
        self.tid = tid
        self.role = role
        self.asm = asm
        self.words32 = asm.assemble()
        self.words_u16 = asm.to_u16_words()
        self.labels = dict(asm.labels)
        self.div = div
        self.shift = shift
        self.lanecfg = lanecfg
        self.lanein0 = lanein0
        self.lanein1 = lanein1
        self.start_pc = start_pc
        self.trap_pc = self.labels[trap_label] if trap_label else 0

    @property
    def insn_count(self):
        return len(self.words32)


class ProtocolBundle:
    """Complete loadable hardware configuration for a BRAAVOS v0.2 protocol."""

    def __init__(
        self,
        name,
        description,
        wheel,
        threads,
        pinsel,
        clcs=None,
        tcam_rules=None,
        tcam_ctrl=None,
        crcs=None,
        be_words=None,
        metadata=None,
    ):
        self.name = name
        self.description = description
        self.wheel = list(wheel)
        self.threads = dict(threads)         # tid -> ThreadBundle
        self.pinsel = list(pinsel)           # [(pin_idx, en, tid, lane), ...]
        self.clcs = list(clcs or [])         # [(idx, lut, in_cfg, cfg), ...]
        self.tcam_rules = list(tcam_rules or [])  # [(rule, val, mask, act), ...]
        self.tcam_ctrl = tcam_ctrl           # optional uint16 write to TCAM_CTRL
        self.crcs = list(crcs or [])         # [(crc_idx, cfg, poly, init), ...]
        self.be_words = list(be_words or []) # optional Byte-Engine 16-bit words
        self.metadata = dict(metadata or {})

    @property
    def total_vliw_insns(self):
        return sum(t.insn_count for t in self.threads.values())

    @property
    def thread_mask(self):
        m = 0
        for tid in self.threads:
            m |= (1 << tid)
        return m


# =============================================================================
# Reference CRC & Frame Helpers
# =============================================================================
def can_crc15(bits):
    """ISO 11898-1 CAN 2.0A CRC-15 (non-reflected, poly 0x4599, init 0x0000)."""
    crc = 0
    for b in bits:
        fb = ((crc >> 14) & 1) ^ (b & 1)
        crc = ((crc << 1) & 0x7FFF) ^ (0x4599 if fb else 0)
    return crc


def pack_can20a_frame_words(can_id, data_byte):
    """Pack a CAN 2.0A 1-byte data frame (DLC=1, 27 unstuffed bits) into 3x 9-bit words.

    Bit order (MSB-first on wire):
      SOF(1)=0 | ID(11) | RTR(1)=0 | IDE(1)=0 | r0(1)=0 | DLC(4)=0001 | DATA(8)
    Returns (words_9bit, bit_list, expected_crc15).
    """
    bits = [0]  # SOF = dominant 0
    for i in range(10, -1, -1):
        bits.append((can_id >> i) & 1)
    bits += [0, 0, 0]          # RTR=0, IDE=0, r0=0
    bits += [0, 0, 0, 1]       # DLC = 1 byte
    for i in range(7, -1, -1):
        bits.append((data_byte >> i) & 1)
    assert len(bits) == 27
    words = []
    for k in range(0, 27, 9):
        w = 0
        for b in bits[k : k + 9]:
            w = (w << 1) | b
        words.append(w)
    return words, bits, can_crc15(bits)


def usb_crc16(data_bytes):
    """USB 1.1 CRC-16 (reflected poly 0xA001, init 0xFFFF, final XOR 0xFFFF)."""
    crc = 0xFFFF
    for byte in data_bytes:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return (crc ^ 0xFFFF) & 0xFFFF


# =============================================================================
# 1. UART (Full-Duplex 8N1 TX + RX, 115200 baud or high-speed up to 1.5 Mbps)
# =============================================================================
def build_uart(baud=115200, tx_pin=0, rx_pin=1):
    """Full-duplex 8N1 UART on 4-slot wheel [0,1,2,3] (15 MHz thread slot clock).

    Uses 10x oversampling on RX (`rx_div = round(1.5e6 / baud) - 1`) and exact
    matched bit period on TX (`tx_div = 10 * (rx_div + 1) - 1`):
      - baud=115200 -> rx_div=12 (52 cyc/tick), tx_div=129 (520 cyc/bit = 115,384.6 baud, +0.16%)
      - baud=1500000 -> rx_div=0 (4 cyc/tick), tx_div=9 (40 cyc/bit = 1.500 Mbps exact!)

    Pin mapping:
      - Thread 0 lane 0 -> uio[tx_pin] (TX, push-pull, pre-loaded idle HIGH = 0 glitch)
      - Thread 1 lane 0 <- uio[rx_pin] (RX, input)
    """
    rx_tick_slots = max(1, int(round(1_500_000.0 / baud)))
    rx_div = rx_tick_slots - 1
    tx_bit_slots = rx_tick_slots * 10
    tx_div = tx_bit_slots - 1
    actual_baud = 60_000_000.0 / (tx_bit_slots * 4)

    # Thread 0: 8N1 UART TX (5 instructions, back-to-back streaming via autopull!)
    # Every instruction takes exactly 1 bit period (tx_bit_slots * 4 clocks).
    tx_asm = V02Asm()
    tx_asm.label("wait_tx")
    tx_asm.insn(flow="PULL_WAIT")                                # Idle HIGH until byte ready, pull TSR
    tx_asm.label("start")
    tx_asm.rpt(body_len=1, count=8, tx="C0")                     # Start bit (0) for 1 bit + arm 8b RPT
    tx_asm.insn(tx="TSR")                                        # 8 data bits LSB-first (autopulls next!)
    tx_asm.jflag("TSR_HAS", "start", tx="C1")                    # Stop bit (1); back-to-back if next ready
    tx_asm.jmp("wait_tx")                                        # Return to idle wait

    # T0: 8b TX, LSB-first, autopull=1; pre-load idle HIGH (init_out=1, init_oe=1, push-pull)
    t0_shift = (7 << 0) | (7 << 4) | (1 << 8) | (1 << 9)
    t0_lanecfg = (0x1 << 8) | (0x1 << 4) | 0x0
    t0 = ThreadBundle(
        tid=0, role="UART TX", asm=tx_asm, div=tx_div, shift=t0_shift, lanecfg=t0_lanecfg
    )

    # Thread 1: 8N1 UART RX (9 instructions, 10x oversampling, samples dead center of every bit!)
    # Every instruction takes exactly 0.1 bit period (rx_tick_slots * 4 clocks).
    rx_asm = V02Asm()
    rx_asm.label("wait_start")
    rx_asm.wait("PIN_0", 0)                                      # Detect start bit falling to 0 (t=0..0.1)
    rx_asm.set_x(11)                                             # +1 tick (t=0.2)
    rx_asm.label("half_dly")
    rx_asm.jnz_x("half_dly")                                     # +12 ticks (t=1.4)
    rx_asm.set_y(7)                                              # +1 tick (t=1.5 = dead center of Bit 0!)
    rx_asm.label("bit_loop")
    rx_asm.set_x(7, rx="SAMP_L0")                                # Sample bit k at center (+1 tick, autopush!)
    rx_asm.label("bit_dly")
    rx_asm.jnz_x("bit_dly")                                      # +8 ticks
    rx_asm.jnz_y("bit_loop")                                     # +1 tick -> 10 ticks = exact 1.00 bit!
    rx_asm.wait("PIN_1", 0)                                      # Verify stop bit HIGH (at t=9.5 bits)
    rx_asm.jmp("wait_start")                                     # Back before t=10.0 for back-to-back RX

    # T1: 8b RX, LSB-first, autopush=1
    t1_shift = (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10)
    t1 = ThreadBundle(
        tid=1, role="UART RX", asm=rx_asm, div=rx_div, shift=t1_shift, lanecfg=0, lanein0=rx_pin
    )

    return ProtocolBundle(
        name=f"UART_{int(baud)}",
        description=f"Full-duplex 8N1 UART TX+RX @ {actual_baud:.1f} baud (target {baud})",
        wheel=[0, 1, 2, 3],
        threads={0: t0, 1: t1},
        pinsel=[(tx_pin, 1, 0, 0)],
        metadata={
            "target_baud": baud,
            "actual_baud": actual_baud,
            "clocks_per_bit": tx_bit_slots * 4,
            "tx_div": tx_div,
            "rx_div": rx_div,
        },
    )


# =============================================================================
# 2. SPI Modes 0, 1, 2, 3 (Full-Duplex, Strictly Zero Power-On CS/SCLK Glitch)
# =============================================================================
def build_spi(mode=0, bits=8, clk_div=1, mosi_pin=0, sclk_pin=1, miso_pin=2, cs_pin=3):
    """Full-duplex multi-byte SPI Master for any mode 0..3 (CPOL, CPHA).

    ZERO POWER-ON GLITCH GUARANTEE:
      `T_LANECFG` pre-loads `init_out = (1<<3) | (cpol<<1)` (CS_N=1, SCLK=CPOL)
      and `init_oe = 0b1011` BEFORE `G_PINSEL` enables the pads. Because
      `braavos_v02_barrel_core` immediately latches `t_out`/`t_oe` on `T_LANECFG`
      write while stopped, enabling `PINSEL` drives CS_N=1 and SCLK=CPOL on the
      very first cycle with strictly zero glitch!

    Pin mapping (Thread 0):
      - lane 0 -> uio[mosi_pin] (MOSI, push-pull)
      - lane 1 -> uio[sclk_pin] (SCLK, push-pull side-set)
      - lane 2 <- uio[miso_pin] (MISO, input)
      - lane 3 -> uio[cs_pin]   (CS_N, active-low push-pull side-set, idle HIGH)
    """
    assert mode in (0, 1, 2, 3), f"Invalid SPI mode: {mode}"
    cpol = (mode >> 1) & 1
    cpha = mode & 1
    clk_idle = "L1_0" if cpol == 0 else "L1_1"
    clk_act = "L1_1" if cpol == 0 else "L1_0"

    asm = V02Asm()
    asm.insn(ss="L3_0")                                          # Assert CS_N = 0 (SCLK stays CPOL!)
    asm.label("word_loop")
    asm.rpt(body_len=2, count=bits, tx="PULL")                   # Pull TX word & arm N-bit RPT loop
    if cpha == 0:
        # CPHA=0: drive MOSI while SCLK idle, sample MISO on leading edge (idle->act)
        asm.insn(tx="TSR", ss=clk_idle)                          # Trailing/setup edge: MOSI=bit, SCLK=idle
        asm.insn(rx="SAMP_L2", ss=clk_act)                       # Leading edge: SCLK=act, sample MISO
        asm.jflag("TX_NEMPTY", "word_loop", rx="PUSH", ss=clk_idle)  # Final trailing edge + push RX
    else:
        # CPHA=1: drive MOSI on leading edge (idle->act), sample MISO on trailing edge (act->idle)
        asm.insn(tx="TSR", ss=clk_act)                           # Leading edge: SCLK=act, MOSI=bit
        asm.insn(rx="SAMP_L2", ss=clk_idle)                      # Trailing edge: SCLK=idle, sample MISO
        asm.jflag("TX_NEMPTY", "word_loop", rx="PUSH")           # Push RX word (SCLK already idle!)
    asm.halt(ss="L3_1")                                          # Deassert CS_N = 1, halt

    # MSB-first (lsb=0), bits-1 for TX & RX
    t0_shift = ((bits - 1) << 0) | ((bits - 1) << 4) | (0 << 8)
    # Pre-load idle state: CS_N (lane 3) = 1, SCLK (lane 1) = CPOL, MOSI (lane 0) = 0
    init_out = (1 << 3) | (cpol << 1) | 0
    init_oe = (1 << 3) | (1 << 1) | (1 << 0)  # 0xB: CS_N, SCLK, MOSI driven; lane2 MISO input
    t0_lanecfg = (init_oe << 8) | (init_out << 4) | 0x0

    t0 = ThreadBundle(
        tid=0,
        role=f"SPI Mode {mode} Master",
        asm=asm,
        div=clk_div,
        shift=t0_shift,
        lanecfg=t0_lanecfg,
        lanein1=miso_pin,  # lane 2 = MISO
    )

    sclk_hz = 60_000_000.0 / (2 * 4 * (clk_div + 1))
    return ProtocolBundle(
        name=f"SPI_MODE{mode}",
        description=f"Full-duplex SPI Mode {mode} (CPOL={cpol}, CPHA={cpha}) @ {sclk_hz/1e6:.2f} MHz",
        wheel=[0, 1, 2, 3],
        threads={0: t0},
        pinsel=[
            (mosi_pin, 1, 0, 0),
            (sclk_pin, 1, 0, 1),
            (cs_pin, 1, 0, 3),
        ],
        metadata={
            "mode": mode,
            "cpol": cpol,
            "cpha": cpha,
            "bits": bits,
            "sclk_hz": sclk_hz,
            "clocks_per_bit": 2 * 4 * (clk_div + 1),
        },
    )


# =============================================================================
# 3. Full I2C (Controller + Target, Open-Drain, Clock Stretching,
#    1-Cycle TCAM ACK/NACK, 1-Cycle Pin-CLC START & STOP Detection)
# =============================================================================
def build_i2c_controller(div=9, sda_pin=0, scl_pin=1):
    """I2C Fast-Mode Controller with hardware open-drain & clock stretching.

    Hardware open-drain (`od_mask=0x3`) guarantees `!(oe & out)` on every clock.
    On every SCL release (`SS_L1_1`), `FLOW_WAIT(WM_PIN_1, 1)` stalls if the
    target stretches SCL low, resuming automatically when SCL rises.
    Pushes 0 (ACK) or 1 (NACK) to RX FIFO after each byte; aborts with STOP
    on NACK or after TX FIFO drains.

    At div=9 on [0,1,2,3]: 40 cycles/step -> 160 cycles/bit = 375 kHz Fast-Mode I2C.
    """
    asm = V02Asm()
    # START condition: SDA falls 1->0 while SCL=1, then SCL falls 1->0
    asm.insn(tx="C0")                                            # SDA=0 (SCL stays 1 -> START!)
    asm.insn(ss="L1_0")                                          # SCL=0
    # Multi-byte write loop
    asm.label("byte_loop")
    asm.rpt(body_len=4, count=8, tx="PULL")                      # Pull next byte (addr or data), arm 8b RPT
    asm.insn(tx="TSR", ss="L1_0")                                # Quarter 1: SCL=0, drive SDA=bit (OD!)
    asm.insn(ss="L1_1")                                          # Quarter 2: release SCL
    asm.wait("PIN_1", 1)                                         # Quarter 3: wait for SCL=1 (clock stretch!)
    asm.insn(ss="L1_0")                                          # Quarter 4: pull SCL=0
    # 9th bit: ACK/NACK sample (release SDA, release SCL, stretch-wait, sample SDA)
    asm.insn(tx="C1", ss="L1_0")                                 # Release SDA (OD Hi-Z), SCL=0
    asm.insn(ss="L1_1")                                          # Release SCL
    asm.wait("PIN_1", 1)                                         # Wait for SCL=1 (supports ACK stretch!)
    asm.jpin(0, 1, "nack_stop", rx="SAMP_L0")                    # Sample ACK(0)/NACK(1); branch if NACK!
    asm.jflag("TX_NEMPTY", "byte_loop", rx="PUSH", ss="L1_0")    # Push ACK(0), SCL=0; next byte if queued
    asm.jmp("do_stop")
    asm.label("nack_stop")
    asm.insn(rx="PUSH", ss="L1_0")                               # Push NACK(1), SCL=0
    # STOP condition: SDA=0 while SCL=0 -> SCL=1 -> wait SCL=1 -> SDA=1 (rising while SCL=1!)
    asm.label("do_stop")
    asm.insn(tx="C0", ss="L1_0")                                 # Ensure SDA=0, SCL=0
    asm.insn(ss="L1_1")                                          # Release SCL=1
    asm.wait("PIN_1", 1)                                         # Wait for SCL=1
    asm.insn(tx="C1")                                            # Release SDA=1 while SCL=1 -> STOP!
    asm.halt()

    # 8b TX, 1b RX (ACK/NACK bit), MSB-first
    t0_shift = (7 << 0) | (0 << 4) | (0 << 8)
    # Open-drain on lanes 0 & 1 (od_mask=0x3), init_out=0x3 (both released), init_oe=0x3
    t0_lanecfg = (0x3 << 8) | (0x3 << 4) | 0x3
    t0_lanein0 = (scl_pin << 8) | sda_pin

    t0 = ThreadBundle(
        tid=0,
        role="I2C Controller",
        asm=asm,
        div=div,
        shift=t0_shift,
        lanecfg=t0_lanecfg,
        lanein0=t0_lanein0,
    )
    scl_hz = 60_000_000.0 / (4 * 4 * (div + 1))
    return ProtocolBundle(
        name="I2C_CONTROLLER",
        description=f"I2C Fast-Mode Controller (open-drain, clock-stretching) @ {scl_hz/1e3:.1f} kHz",
        wheel=[0, 1, 2, 3],
        threads={0: t0},
        pinsel=[(sda_pin, 1, 0, 0), (scl_pin, 1, 0, 1)],
        metadata={"scl_hz": scl_hz, "clocks_per_bit": 16 * (div + 1)},
    )


def _build_i2c_be_addr_matcher(tid=1, target_addr=0x50):
    """Byte-Engine on-chip 7-bit I2C address matcher & transaction data forwarder.

    Wakes on Target thread RX FIFO autopush (address/data byte) OR 60 MHz hardware
    bus-event trap IRQ (Pin-CLC0 STOP or Pin-CLC1 START / Repeated-START Sr):
      - START / Sr / STOP trap IRQ -> clears T_CTRL IRQ (W1C), drains any stale
        RX FIFO word, and returns cleanly to `wait_addr` (zero firmware reload!).
      - Address match (`(addr >> 1) == target_addr`) -> writes TCAM_CTRL = 0x000B
        (state=1, arms 1-cycle TCAM ACK!), forwards matched address & all subsequent
        data bytes to MB_DATA until next Sr or STOP trap.
      - Address mismatch -> leaves TCAM state=0 (disarmed -> NACK!) and discards
        any subsequent ignored bytes until next Sr or STOP trap.
    """
    words, _ = byte_assemble(
        """
            ldi    r5, TCAM_ARM          ; 0x0B: en=1, set_state=1, state=1 (arm 1-cyc ACK)
            ldi    r6, T_IRQ_CLR         ; 0x41: keep Target running (bit0=1) + W1C irq (bit6=1)
        wait_addr:
            waitev DATA_STOP_EVT         ; Wait for 1st byte (RX_EVT) OR START/Sr/STOP trap IRQ (0x40)
            in     r3, T_CTRL
            mov    r4, r3
            andi   r4, 0x40              ; Bit 6: Target START/Sr/STOP trap IRQ?
            bne    got_bus_evt
            andi   r3, 0x10              ; Bit 4: Target RX FIFO empty? (guard spurious wake)
            bne    wait_addr
            in     r1, T_RXDATA          ; Pop received address byte
            mov    r2, r1
            shri   r2, 1                 ; r2 = 7-bit address (addr >> 1)
            cmpi   r2, TARGET_ADDR       ; On-chip 7-bit address comparison
            bne    nack_wait_evt         ; Mismatch -> leave TCAM disarmed (NACK) until Sr or STOP
            out    r5, TCAM_CTRL         ; MATCH -> arm TCAM state=1 before 8th SCL fall!
            out    r1, MB_DATA           ; Forward matched address byte to Host mailbox
        data_or_evt:
            waitev DATA_STOP_EVT         ; Wait for data byte (RX_EVT) OR Sr/STOP trap IRQ (0x40)
            in     r3, T_CTRL
            mov    r4, r3
            andi   r4, 0x40              ; Bit 6: Target Sr/STOP trap IRQ?
            bne    got_bus_evt
            andi   r3, 0x10              ; Bit 4: Target RX FIFO empty? (guard 1-cyc clc_fire)
            bne    data_or_evt
            in     r1, T_RXDATA          ; Pop received data byte
            out    r1, MB_DATA           ; Forward data byte to Host mailbox
            b      data_or_evt
        nack_wait_evt:
            waitev DATA_STOP_EVT         ; Wait for Sr/STOP trap IRQ (discarding ignored bytes)
            in     r3, T_CTRL
            mov    r4, r3
            andi   r4, 0x40              ; Bit 6: Target Sr/STOP trap IRQ?
            bne    got_bus_evt
            andi   r3, 0x10              ; Bit 4: RX FIFO empty?
            bne    nack_wait_evt
            in     r1, T_RXDATA          ; Discard ignored byte so RX FIFO never overflows
            b      nack_wait_evt
        got_bus_evt:
            out    r6, T_CTRL            ; Clear Target IRQ (W1C) while keeping Target running
        drain_rx:
            in     r3, T_CTRL
            andi   r3, 0x10              ; Target RX FIFO empty?
            bne    wait_addr             ; Cleanly ready for next I2C address byte!
            in     r1, T_RXDATA          ; Drain any pre-trap stale byte
            b      drain_rx
        """,
        consts={
            "TCAM_ARM": 0x0B,
            "T_IRQ_CLR": 0x41,
            "RX_EVT": 1 << tid,
            "DATA_STOP_EVT": 0x40 | (1 << tid),
            "T_CTRL": (tid << 5) | D.T_CTRL,
            "T_RXDATA": (tid << 5) | D.T_RXDATA,
            "TARGET_ADDR": target_addr & 0x7F,
            "TCAM_CTRL": D.TCAM_CTRL,
            "MB_DATA": D.MB_DATA,
        },
    )
    return words


def build_i2c_target(tid=1, sda_pin=0, scl_pin=1, arm_pin=2, target_addr=0x50):
    """I2C Target with real on-chip 7-bit address matching, 1-cycle TCAM ACK, and 1-cycle Pin-CLC START/Sr/STOP.

    - Pin-CLC0 = I2C STOP     (`SCL=1 & prev_SCL=1 & prev_SDA=0 & SDA=1`) -> 1-cycle hardware trap!
    - Pin-CLC1 = I2C START/Sr (`SCL=1 & prev_SCL=1 & prev_SDA=1 & SDA=0`) -> 1-cycle hardware trap!
    - Thread `tid` parks in `idle_wait` ignoring any clocks without a valid `SCL==1` START;
      `bus_trap` clears `arm_pin` & partial RSR, raises BE IRQ, and dispatches via `SDA`
      (`SDA==0` -> START/Repeated-START `rx_byte`; `SDA==1` -> STOP `idle_wait`).
    - Byte-Engine checks `(addr >> 1) == target_addr` on-chip after bit 7 is autopushed (~29 clks
      out of 80 clks SCL-high window!):
        * Match    -> writes TCAM state=1 -> Rule 0 pulls SDA LOW (ACK) in 1 cycle (16.7 ns)
                      on the 8th SCL fall, Rule 1 releases on 9th SCL fall (returning to state=1
                      for all subsequent data bytes in this transaction).
        * Mismatch -> leaves TCAM state=0 -> SDA stays released HIGH (NACK!).
    - Wildcard TCAM Rule 2 (STOP, `clc_out[0]==1`) & Rule 3 (START/Sr, `clc_out[1]==1`) clear
      hold and reset TCAM state=0 (disarmed) in 1 clock cycle, guaranteeing full NXP UM10204
      compliance across START, Repeated-START (Sr), and STOP with zero firmware reload!
    """
    prog = assemble("""
    idle_wait:
        jmp idle_wait                ; Park safely until 60 MHz Pin-CLC1 (SCL==1 START) traps us
    rx_byte:
        rpt 3, 8                     ; Receive 8 bits MSB-first (autopush=1 on 8th bit!)
        wait PIN_0 1                 ; Wait SCL == 0
        wait PIN_1 1                 ; Wait SCL == 1
        rx=SAMP_L0                   ; Sample SDA while SCL == 1 (autopushes byte to T_RXDATA)
        tx=L2_1                      ; Raise arm_pin (TCAM fires 1-cyc ACK iff BE armed state=1)
        wait PIN_0 1                 ; Wait 8th SCL fall (TCAM Rule 0 pulls SDA low if matched)
        wait PIN_1 1                 ; Wait 9th (ACK/NACK) clock SCL rise
        tx=L2_0                      ; Disarm arm_pin before 9th SCL fall (Rule 1 releases SDA)
        jmp rx_byte                  ; Continue receiving data bytes until CLC0 (STOP) or CLC1 (Sr) trap
    bus_trap:
        irq tx=L2_0 rx=CLR           ; Notify BE of STOP/START/Sr, clear arm_pin & partial RSR
        jpin 0 0 rx_byte             ; SDA == 0 -> START or Repeated-START (Sr): receive new addr byte
        jmp idle_wait                ; SDA == 1 -> STOP: park in IDLE until next valid START
    """)

    t_shift = (7 << 0) | (7 << 4) | (0 << 8) | (1 << 10)        # 8-bit MSB-first RX, autopush=1
    # Open-drain on lanes 0 & 1; push-pull output on lane 2 (arm_pin, init 0); trap on CLC0 (STOP) | CLC1 (START/Sr)
    t_lanecfg = (0x3 << 12) | (0x4 << 8) | (0x3 << 4) | 0x3
    t_lanein0 = (scl_pin << 8) | sda_pin

    t_tgt = ThreadBundle(
        tid=tid,
        role=f"I2C Target(0x{target_addr:02X})",
        asm=prog,
        div=0,
        shift=t_shift,
        lanecfg=t_lanecfg,
        lanein0=t_lanein0,
        trap_label="bus_trap",
    )

    # Pin-CLC0: I2C STOP = (SCL=1 & prev_SCL=1 & prev_SDA=0 & SDA=1)
    stop_lut = D.make_lut4(lambda sda, psda, scl, pscl: (scl == 1) and (pscl == 1) and (psda == 0) and (sda == 1))
    # Pin-CLC1: I2C START = (SCL=1 & prev_SCL=1 & prev_SDA=1 & SDA=0)
    start_lut = D.make_lut4(lambda sda, psda, scl, pscl: (scl == 1) and (pscl == 1) and (psda == 1) and (sda == 0))
    clc_in = (
        ((D.CLC_UIO0 + sda_pin) << 0)
        | ((D.CLC_PREV_UIO0 + sda_pin) << 4)
        | ((D.CLC_UIO0 + scl_pin) << 8)
        | ((D.CLC_PREV_UIO0 + scl_pin) << 12)
    )
    clcs = [
        (0, stop_lut, clc_in, 1 | (1 << 1)),   # CLC0: STOP, en=1, sustain=1
        (1, start_lut, clc_in, 1 | (1 << 1)),  # CLC1: START/Sr, en=1, sustain=1
    ]

    # Wildcard TCAM Rules for 1-cycle (16.7 ns) dynamic I2C ACK/NACK & STOP/Sr disarm
    # Key = {clc_out[1:0] (15:14), tcam_state[1:0] (13:12), prev_uio[5:0] (11:6), uio_s2[5:0] (5:0)}
    # State 0 = idle/unmatched (NACK), State 1 = address matched (ACK armed), State 2 = holding ACK low
    r0_val = (1 << 12) | (1 << (6 + scl_pin)) | (0 << scl_pin) | (1 << arm_pin)
    r0_mask = (3 << 12) | (1 << (6 + scl_pin)) | (1 << scl_pin) | (1 << arm_pin)
    r0_act = D.pack_tcam_act(
        pin=sda_pin, drv_en=1, out_val=0, oe_val=1, hold=1,
        next_state=2, upd_state=1, cap_ts=1, en=1,
    )

    r1_val = (2 << 12) | (1 << (6 + scl_pin)) | (0 << scl_pin)
    r1_mask = (3 << 12) | (1 << (6 + scl_pin)) | (1 << scl_pin)
    r1_act = D.pack_tcam_act(
        pin=sda_pin, drv_en=0, clr_hold=1,
        next_state=1, upd_state=1, cap_ts=0, en=1,
    )

    # Rule 2: 1-cycle STOP auto-disarm (clc_out[0]==1 -> release hold & reset state=0!)
    r2_val = 1 << 14
    r2_mask = 1 << 14
    r2_act = D.pack_tcam_act(
        pin=sda_pin, drv_en=0, clr_hold=1,
        next_state=0, upd_state=1, cap_ts=0, en=1,
    )

    # Rule 3: 1-cycle START / Repeated-START (Sr) auto-disarm (clc_out[1]==1 -> release hold & reset state=0!)
    r3_val = 1 << 15
    r3_mask = 1 << 15
    r3_act = D.pack_tcam_act(
        pin=sda_pin, drv_en=0, clr_hold=1,
        next_state=0, upd_state=1, cap_ts=0, en=1,
    )

    return ProtocolBundle(
        name="I2C_TARGET",
        description=f"I2C Target (on-chip addr 0x{target_addr:02X} match, 1-cyc TCAM ACK, 1-cyc Pin-CLC START/Sr/STOP)",
        wheel=[0, 1, 2, 3],
        threads={tid: t_tgt},
        pinsel=[(arm_pin, 1, tid, 2)],
        clcs=clcs,
        tcam_rules=[
            (0, r0_val, r0_mask, r0_act),
            (1, r1_val, r1_mask, r1_act),
            (2, r2_val, r2_mask, r2_act),
            (3, r3_val, r3_mask, r3_act),
        ],
        tcam_ctrl=0x0009,  # en=1, set_state=1, state=0 (disarmed until BE matches address!)
        be_words=_build_i2c_be_addr_matcher(tid=tid, target_addr=target_addr),
        metadata={"target_addr": target_addr},
    )


def build_i2c_full(div=9, sda_pin=0, scl_pin=1, arm_pin=2, target_addr=0x50):
    """Combined on-chip I2C Controller (T0) + Target (T1 + BE addr match + TCAM ACK + Pin-CLC STOP)."""
    ctrl = build_i2c_controller(div=div, sda_pin=sda_pin, scl_pin=scl_pin)
    tgt = build_i2c_target(tid=1, sda_pin=sda_pin, scl_pin=scl_pin, arm_pin=arm_pin, target_addr=target_addr)
    threads = {}
    threads.update(ctrl.threads)
    threads.update(tgt.threads)
    return ProtocolBundle(
        name="I2C_FULL",
        description=f"Full I2C Controller (T0) + Target (T1 + BE addr 0x{target_addr:02X} + TCAM ACK + CLC STOP)",
        wheel=[0, 1, 2, 3],
        threads=threads,
        pinsel=ctrl.pinsel + tgt.pinsel,
        clcs=tgt.clcs,
        tcam_rules=tgt.tcam_rules,
        tcam_ctrl=tgt.tcam_ctrl,
        be_words=tgt.be_words,
        metadata={**ctrl.metadata, "target_addr": target_addr},
    )


# =============================================================================
# 4. CAN 2.0A (1.00 Mbps Uniform-Bit 5-Bit Stuffing TX & RX, Live HW CRC-15
#    via Byte-Engine, Arbitration Win + 1-Cycle TCAM Arbitration-Loss Kill, ACK)
# =============================================================================
def _build_can_be_crc15_feeder():
    """Byte-Engine program: wakes on T0 IRQ (ignoring Pin-CLC0 settle pulses on event bit 6),
    reads live HW CRC0 (15b), and packs CRC[14:6] and {CRC[5:0], 3'b000} into T0_TXDATA
    in ~44 cycles (< 1 CAN bit!).
    """
    words, _ = byte_assemble(
        """
        wait_t0_irq:
            waitev 0x40             ; Wait for T0 IRQ after bit 27 (shared with clc_fire)
            in     r3, T0_CTRL
            andi   r3, 0x40         ; Confirm T0 IRQ bit 6 is actually set (ignore CLC0 fire)
            beq    wait_t0_irq
            in     r1, CRC0_VAL_LO  ; r1 = live 15-bit HW CRC-15
            mov    r2, r1
            shri   r2, 6            ; r2 = CRC[14:6] (9b)
            out    r2, T0_TXDATA
            shli   r1, 3            ; r1 = {CRC[5:0], 3'b000}
            out    r1, T0_TXDATA
            halt
        """,
        consts={
            "T0_CTRL": D.T_CTRL,
            "CRC0_VAL_LO": D.CRC0_BASE + 5,
            "T0_TXDATA": D.T_TXDATA,
        },
    )
    return words


def build_can20a(tx_pin=0, rx_pin=1, arb_win_pin=2):
    """CAN 2.0A 1.000 Mbps TX (T0) + RX (T1) + Live HW CRC-15 Byte-Engine + TCAM Arb Kill.

    Timing (4-slot wheel [0,1,2,3], div=0 -> 15 MHz thread clock):
      EXACT 15 thread slots = 60.00 clocks = 1.000 us per bit on EVERY SINGLE PATH
      (normal same-polarity bit, normal polarity-change bit, AND 5-bit stuff bit!).

    Pins:
      - uio[tx_pin]      = CAN_TX (T0 lane 0, hardware open-drain: 0=dominant, 1=recessive)
      - uio[rx_pin]      = CAN_RX (wired-AND bus = CAN_TX & peer_tx)
      - uio[arb_win_pin] = ARB_WINDOW (T0 lane 2, HIGH during SOF+ID+RTR arbitration!)

    Live Hardware CRC-15:
      - CRC0 taps T0 TX (`CRC_TX` on normal header+data bits ONLY; stuff bits use `CRC_NONE`).
      - After bit 27, T0 fires `FLOW_IRQ` -> Byte-Engine reads live `CRC0` and pushes the
        15-bit CRC into `T0_TXDATA` in 36 clocks (< 1 CAN bit!), seamlessly streamed with
        5-bit bit-stuffing and ZERO bit-width distortion!
      - CRC1 taps T1 RX (`CRC_RX` on all 42 unstuffed bits: 27 data + 15 CRC) -> residue 0x0000!

    1-Cycle TCAM Arbitration-Loss Kill:
      - TCAM Rule 0 matches `uio[arb_win_pin]==1 & uio[tx_pin]==1 & uio[rx_pin]==0`
        (we drove recessive 1 during arbitration while bus is dominant 0) ->
        kills `uio_oe[tx_pin]=0` AND traps Thread 0 to `arb_lost` in 1 clock cycle (16.7 ns)!
    """
    # --- Thread 0: CAN 2.0A TX (exact 15 slots/bit = 60.00 cycles = 1.000 Mbps) ---
    # Expects 3x 9-bit words in TX FIFO (27 unstuffed bits: SOF + 11b ID + RTR + IDE + r0 + 4b DLC + 8b DATA).
    # Byte-Engine pushes 2x 9-bit CRC words (15 CRC bits) live between bit 27 and bit 28!
    tx = V02Asm()
    tx.insn(tx="PULL", crc="INIT")
    tx.insn(tx="L2_1")
    tx.set_y(25)
    tx.set_x(4)
    tx.insn(tx="TSR", crc="TX", dly=7)
    tx.jmp("p1_s0_chk", dly=4)

    tx.label("p1_s0_chk")
    tx.jnz_x("p1_s0_norm")
    tx.set_x(4)
    tx.insn(tx="C1", crc="NONE", dly=7)
    tx.jmp("p1_s1_chk", dly=4)

    tx.label("p1_s0_norm")
    tx.jnz_y("p1_s0_emit")
    tx.insn(tx="TSR", crc="TX")
    tx.irq(host_irq=0, tx="L2_0")
    tx.set_y(15, dly=7)
    tx.insn()
    tx.jpin(0, 1, "p1_to_c1_rst")
    tx.jmp("c0_chk", tx="PULL")

    tx.label("p1_s0_emit")
    tx.insn(tx="TSR", crc="TX", dly=1)
    tx.jpin(0, 1, "p1_s0_to_s1")
    tx.insn(dly=7)
    tx.jmp("p1_s0_chk", dly=1)

    tx.label("p1_s0_to_s1")
    tx.set_x(4, dly=7)
    tx.jmp("p1_s1_chk", dly=1)

    tx.label("p1_s1_chk")
    tx.jnz_x("p1_s1_norm")
    tx.set_x(4)
    tx.insn(tx="C0", crc="NONE", dly=7)
    tx.jmp("p1_s0_chk", dly=4)

    tx.label("p1_s1_norm")
    tx.jnz_y("p1_s1_emit")
    tx.insn(tx="TSR", crc="TX")
    tx.irq(host_irq=0, tx="L2_0")
    tx.set_y(15, dly=7)
    tx.insn()
    tx.jpin(0, 0, "p1_to_c0_rst")
    tx.jmp("c1_chk", tx="PULL")

    tx.label("p1_s1_emit")
    tx.insn(tx="TSR", crc="TX", dly=1)
    tx.jpin(0, 0, "p1_s1_to_s0")
    tx.insn(dly=7)
    tx.jmp("p1_s1_chk", dly=1)

    tx.label("p1_s1_to_s0")
    tx.set_x(4, dly=7)
    tx.jmp("p1_s0_chk", dly=1)

    # Phase 2: CRC-15 bits (15 bits, stuffed, CRC_NONE)
    tx.label("p1_to_c0_rst")
    tx.set_x(4, tx="PULL")                                       # Slot 12 -> falls into c0_chk (Slot 13)

    tx.label("c0_chk")
    tx.jnz_x("c0_norm")
    tx.set_x(4)
    tx.insn(tx="C1", crc="NONE", dly=7)
    tx.jmp("c1_chk", dly=4)

    tx.label("c0_norm")
    tx.jnz_y("c0_emit")
    tx.jmp("can_tail_rest", tx="C1", dly=7)                      # Slot 0..7 (8): CRC Delimiter = '1' (EXACT Slot 0!)

    tx.label("c0_emit")
    tx.insn(tx="TSR", crc="NONE", dly=1)
    tx.jpin(0, 1, "c0_to_c1")
    tx.insn(dly=7)
    tx.jmp("c0_chk", dly=1)

    tx.label("c0_to_c1")
    tx.set_x(4, dly=7)
    tx.jmp("c1_chk", dly=1)

    tx.label("p1_to_c1_rst")
    tx.set_x(4, tx="PULL")                                       # Slot 12 -> falls into c1_chk (Slot 13)

    tx.label("c1_chk")
    tx.jnz_x("c1_norm")
    tx.set_x(4)
    tx.insn(tx="C0", crc="NONE", dly=7)
    tx.jmp("c0_chk", dly=4)

    tx.label("c1_norm")
    tx.jnz_y("c1_emit")
    tx.jmp("can_tail_rest", tx="C1", dly=7)                      # Slot 0..7 (8): CRC Delimiter = '1' (EXACT Slot 0!)

    tx.label("c1_emit")
    tx.insn(tx="TSR", crc="NONE", dly=1)
    tx.jpin(0, 0, "c1_to_c0")
    tx.insn(dly=7)
    tx.jmp("c1_chk", dly=1)

    tx.label("c1_to_c0")
    tx.set_x(4, dly=7)
    tx.jmp("c0_chk", dly=1)

    # ===== PHASE 3 (CRC Delim rest + ACK Slot w/ sample + ACK Delim + 7x EOF) =====
    tx.label("can_tail_rest")
    tx.insn(dly=6)                                               # Slot 8..14 (7) -> exact 15 slots CRC Delim!
    # ACK Slot (15 slots): release bus recessive '1', sample CAN_RX (lane 2? lane 1!) at slot 8 (53% of bit!)
    # Note: we route lane 1 = CAN_RX, wait: RX_SAMP_L2 samples lane 2! Let's route lane 2 = CAN_RX (`rx_pin`)!
    tx.insn(tx="C1", dly=7)                                      # ACK Slot 0..7 (8): recessive '1'
    tx.insn(rx="SAMP_L2", dly=6)                                 # ACK Slot 8..14 (7): sample ACK on lane 2!
    # ACK Delimiter (15 slots) + 7x EOF (7 * 15 = 105 slots) = 8 recessive bits!
    tx.rpt(body_len=2, count=8, rx="PUSH")                       # Push sampled ACK bit (0=ACK, 1=NACK)
    tx.insn(tx="C1", dly=7)                                      # 8 slots
    tx.insn(dly=6)                                               # 7 slots -> 15 slots/bit x 8 bits
    tx.halt(tx="C1")

    # 1-cycle TCAM Arbitration-Loss Trap Handler!
    tx.label("arb_lost")
    tx.halt(tx="L2_0", oe="L0_HIZ")                              # Immediately release bus, clear ARB_WINDOW, halt

    # T0 config: 9-bit TX (MSB-first, autopull=1), 1-bit RX (ACK slot); lane 0 OD (init recessive=1), lane 2 push-pull (init 0)
    t0_shift = (8 << 0) | (0 << 4) | (0 << 8) | (1 << 9)
    t0_lanecfg = (0x5 << 8) | (0x1 << 4) | 0x1                   # od_mask=0x1, init_out=0x1, init_oe=0x5 (lane0 OD, lane2 PP)
    t0_lanein0 = (rx_pin << 8) | tx_pin                          # lane0=tx_pin, lane1=rx_pin
    t0_lanein1 = rx_pin                                          # lane2=rx_pin (sampled in ACK slot via RX_SAMP_L2!)
    t0 = ThreadBundle(
        tid=0,
        role="CAN 2.0A TX",
        asm=tx,
        div=0,
        shift=t0_shift,
        lanecfg=t0_lanecfg,
        lanein0=t0_lanein0,
        lanein1=t0_lanein1,
        trap_label="arb_lost",
    )

    # --- Thread 1: CAN 2.0A RX (5-bit de-stuffing + live HW CRC-15 in CRC1!) ---
    # Samples CAN_RX (`rx_pin` on lane 0) at exact 15-slot (60-cycle) intervals starting at SOF center!
    # Receives 27 unstuffed header+data bits (3x 9-bit words autopushed to RX FIFO) + 15 unstuffed CRC bits
    # (all 42 unstuffed bits strobed into CRC1 -> exact 0x0000 syndrome on valid frame!).
    rx = V02Asm()
    rx.insn(crc="INIT")
    rx.wait("PIN_0", 0, dly=5)                                   # Detect SOF -> wait 6 slots (24 cyc)
    rx.set_y(41)                                                 # Slot +6 (total 28 cyc = ~47% of SOF)
    rx.set_x(4)                                                  # Slot +7 (total 32 cyc = ~53% of SOF -> sample!)
    # Sample SOF at Slot 0 of RX timeline (center of SOF):
    rx.insn(rx="SAMP_L0", crc="RX", dly=7)                       # Slot 0..7 (8)
    rx.jmp("rx_s0_chk", dly=4)                                   # Slot 8..12 (5) -> Slot 13!

    # RX State 0 (last bit = 0)
    rx.label("rx_s0_chk")                                        # Slot 13
    rx.jnz_x("rx_s0_norm")                                       # Slot 13
    rx.set_x(4)                                                  # Slot 14: expect stuff '1', skip sample & CRC!
    rx.insn(rx="NOP", crc="NONE", dly=7)                         # Slot 0..7 (8): skip stuff bit!
    rx.jmp("rx_s1_chk", dly=4)                                   # Slot 8..12 (5) -> Slot 13

    rx.label("rx_s0_norm")                                       # Slot 14
    rx.jnz_y("rx_s0_samp")                                       # Slot 14
    rx.halt()                                                    # All 42 unstuffed bits received & checked!

    rx.label("rx_s0_samp")                                       # Slot 0
    rx.insn(rx="SAMP_L0", crc="RX", dly=1)                       # Slot 0..1 (2): sample normal bit + CRC_RX!
    rx.jpin(0, 1, "rx_s0_to_s1")                                 # Slot 2 (1): if sampled '1', flip to s1
    rx.insn(dly=7)                                               # Slot 3..10 (8)
    rx.jmp("rx_s0_chk", dly=1)                                   # Slot 11..12 (2) -> Slot 13

    rx.label("rx_s0_to_s1")                                      # Slot 3
    rx.set_x(4, dly=7)                                           # Slot 3..10 (8)
    rx.jmp("rx_s1_chk", dly=1)                                   # Slot 11..12 (2) -> Slot 13

    # RX State 1 (last bit = 1)
    rx.label("rx_s1_chk")                                        # Slot 13
    rx.jnz_x("rx_s1_norm")                                       # Slot 13
    rx.set_x(4)                                                  # Slot 14: skip stuff '0'!
    rx.insn(rx="NOP", crc="NONE", dly=7)                         # Slot 0..7 (8)
    rx.jmp("rx_s0_chk", dly=4)                                   # Slot 8..12 (5) -> Slot 13

    rx.label("rx_s1_norm")                                       # Slot 14
    rx.jnz_y("rx_s1_samp")                                       # Slot 14
    rx.halt()                                                    # All 42 unstuffed bits received & checked!

    rx.label("rx_s1_samp")                                       # Slot 0
    rx.insn(rx="SAMP_L0", crc="RX", dly=1)                       # Slot 0..1 (2)
    rx.jpin(0, 0, "rx_s1_to_s0")                                 # Slot 2 (1): if sampled '0', flip to s0
    rx.insn(dly=7)                                               # Slot 3..10 (8)
    rx.jmp("rx_s1_chk", dly=1)                                   # Slot 11..12 (2) -> Slot 13

    rx.label("rx_s1_to_s0")                                      # Slot 3
    rx.set_x(4, dly=7)                                           # Slot 3..10 (8)
    rx.jmp("rx_s0_chk", dly=1)                                   # Slot 11..12 (2) -> Slot 13

    # T1 config: 9-bit RX (MSB-first, autopush=1 -> 3 header+data words + 1 partial CRC word)
    t1_shift = (8 << 0) | (8 << 4) | (0 << 8) | (1 << 10)
    t1 = ThreadBundle(
        tid=1, role="CAN 2.0A RX", asm=rx, div=0, shift=t1_shift, lanecfg=0, lanein0=rx_pin
    )

    # Hardware CRC0 (TX, T0) & CRC1 (RX, T1): CAN CRC-15 (width=15 -> wm1=14, reflect=0, poly=0x4599, init=0)
    crc0_cfg = 14 | (0 << 5) | (1 << 6) | (0 << 7) | (0 << 9)    # T0 TX tap
    crc1_cfg = 14 | (0 << 5) | (1 << 6) | (1 << 7) | (1 << 9)    # T1 RX tap

    # Pin-CLC0: CAN PROP_SEG Settling Guard (`ARB_WINDOW==1 & CAN_TX==1` sustained >= 4 clks = 66.7 ns).
    # Suppresses false arbitration-loss kills from 1-to-3 clock TX->RX transceiver / sampling-edge skew
    # on dominant->recessive transitions while keeping real mid-bit arbitration-loss kills at exact 1 cycle (16.7 ns)!
    arb_settle_lut = D.make_lut4(lambda tx_bit, arb_bit, _c2, _c3: (tx_bit == 1) and (arb_bit == 1))
    arb_clc_in = (
        ((D.CLC_UIO0 + tx_pin) << 0)
        | ((D.CLC_UIO0 + arb_win_pin) << 4)
        | (D.CLC_CONST1 << 8)
        | (D.CLC_CONST1 << 12)
    )
    clcs = [
        (0, arb_settle_lut, arb_clc_in, 1 | (4 << 1)),  # CLC0: en=1, sustain=4 clks (66.7 ns = 6.7% of 1 Mbps bit)
    ]

    # Wildcard TCAM Rule 0: 1-Cycle CAN Arbitration-Loss Kill (gated by Pin-CLC0 PROP_SEG settling guard)!
    # Matches clc_out[0]==1 & state==0 & ARB_WINDOW(uio[2])==1 & prev_CAN_TX==1 & CAN_TX==1 & CAN_RX==0
    # Transitions state 0->1 on fire so trap_en is a clean 1-cycle pulse while hold=1 keeps TX killed!
    r0_val = (1 << 14) | (0 << 12) | (1 << arb_win_pin) | (1 << (6 + tx_pin)) | (1 << tx_pin) | (0 << rx_pin)
    r0_mask = (1 << 14) | (3 << 12) | (1 << arb_win_pin) | (1 << (6 + tx_pin)) | (1 << tx_pin) | (1 << rx_pin)
    r0_act = D.pack_tcam_act(
        pin=tx_pin, drv_en=1, out_val=0, oe_val=0, hold=1,
        next_state=1, upd_state=1, trap_en=1, trap_tid=0, cap_ts=1, en=1,
    )

    return ProtocolBundle(
        name="CAN_20A",
        description="CAN 2.0A @ 1.00 Mbps: 5-bit stuffing TX+RX, live HW CRC-15, CLC0-guarded 1-cyc TCAM Arb Kill",
        wheel=[0, 1, 2, 3],
        threads={0: t0, 1: t1},
        pinsel=[(tx_pin, 1, 0, 0), (arb_win_pin, 1, 0, 2)],
        clcs=clcs,
        tcam_rules=[(0, r0_val, r0_mask, r0_act)],
        tcam_ctrl=0x0009,  # global TCAM enable, set_state=1, state=0
        crcs=[
            (0, crc0_cfg, 0x4599, 0x0000),
            (1, crc1_cfg, 0x4599, 0x0000),
        ],
        be_words=_build_can_be_crc15_feeder(),
        metadata={
            "bitrate_bps": 1_000_000,
            "clocks_per_bit": 60,
            "slots_per_bit": 15,
        },
    )


# =============================================================================
# 5. USB 1.1 Low-Speed (1.50 Mbps NRZI + 6-Ones Stuffing + Live HW CRC-16 +
#    SE0 EOP + Dynamic OE Turnaround + RX ACK + 1-Cycle Pin-CLC SE0 Trap)
# =============================================================================
def _build_usb_be_crc16_feeder():
    """7-word Byte-Engine program: wakes on T1 IRQ, reads live HW CRC0 (USB CRC-16),
    XORs with 0xFFFF, and pushes into T1_TXDATA (`0x27`) in ~30 cycles (< 1 USB bit!).
    """
    words, _ = byte_assemble(
        """
        waitev 0x40                 ; Wait for T1 IRQ after 16th DATA bit
        in     r1, CRC0_VAL_LO      ; r1 = live HW USB CRC-16
        li     r2, 0xFFFF           ; r2 = 0xFFFF (ldi + lui)
        xor    r1, r2               ; Final inversion per USB 1.1 spec
        out    r1, T1_TXDATA        ; Push CRC-16 word to Thread 1 TX FIFO
        halt
        """,
        consts={
            "CRC0_VAL_LO": D.CRC0_BASE + 5,
            "T1_TXDATA": (1 << 5) | D.T_TXDATA,
        },
    )
    return words


def build_usb11_ls(dm_pin=0, dp_pin=1):
    """USB 1.1 Low-Speed @ 1.500 Mbps (exact 40.00 cycles = 10 slots/bit on [0,1,2,3]).

    Architecture:
      - Thread 0 (USB PHY): Glitch-free NRZI + 6-ones bit stuffing on D-/D+ (`uio[0]/uio[1]`)
        using atomic `TX_DIFF_J`, `TX_DIFF_K`, `TX_SE0`, and dynamic `OE_DIFF_HIZ` turnaround.
        After transmitting SYNC(8b) + DATA0_PID(8b) + DATA(16b) + CRC16(16b) + SE0(2b) + J(1b),
        releases the bus (`OE_DIFF_HIZ`, 0 contention!) and receives the device's 1.5 Mbps
        USB ACK packet (SYNC + ACK_PID) until Pin-CLC0 (`USB_SE0`) traps Thread 0 in 1 cycle!
      - Thread 1 (Bit/CRC Feeder): Streams raw LSB-first bits onto internal zero-latency wire
        `uo[0]` (pin 8) on each `NEXT_BIT` (`uo[1]`, pin 9) pulse from Thread 0 (stalling
        automatically on 6-ones stuff bits!), strobing `CRC0` ONLY on the 16 DATA bits and
        signaling the Byte-Engine to append live hardware USB CRC-16!
      - Pin-CLC0: `USB_SE0 = (uio[0]==0 & uio[1]==0)` (sustain=4 cycles) -> 1-cycle trap!
    """
    # --- Thread 0: USB 1.1 LS PHY (10 slots/bit = 40.00 cycles = 1.500 Mbps exact!) ---
    # Sends 48 raw bits (8b SYNC + 8b PID + 16b DATA + 16b CRC16) with 6-ones stuffing,
    # then 2-bit SE0 + 1-bit J + dynamic OE_DIFF_HIZ turnaround + RX 16-bit ACK + Pin-CLC0 SE0 trap!
    phy = V02Asm()
    phy.set_x(6, tx="DIFF_J", oe="DIFF_DRV", dly=5)              # Drive J, X=6
    phy.set_y(47, dly=1)                                         # 48 unstuffed bits (Y=47..0 for post-bit JNZ_Y)
    phy.jmp("sJ_check")

    phy.label("sJ_check")                                        # Slot 8
    phy.jnz_x("sJ_norm")
    phy.set_x(6)                                                 # Slot 9: stuff '0'
    phy.insn(tx="DIFF_K", dly=6)                                 # Slot 0..6 (7)
    phy.jmp("sK_check")                                          # Slot 7 (1) -> Slot 8

    phy.label("sJ_norm")                                         # Slot 9
    phy.jpin(2, 0, "sJ_bit0")
    phy.insn(tx="DIFF_J", ss="L3_1", dly=1)                      # Slot 0..1 (2)
    phy.insn(ss="L3_0", dly=3)                                   # Slot 2..5 (4)
    phy.jnz_y("sJ_check", dly=1)                                 # Slot 6..7 (2)
    phy.jmp("do_eop")                                            # Slot 8 (1) -> Slot 9

    phy.label("sJ_bit0")                                         # Slot 0
    phy.set_x(6, tx="DIFF_K", ss="L3_1", dly=1)                  # Slot 0..1 (2)
    phy.insn(ss="L3_0", dly=3)                                   # Slot 2..5 (4)
    phy.jnz_y("sK_check", dly=1)                                 # Slot 6..7 (2)
    phy.jmp("do_eop")                                            # Slot 8 (1) -> Slot 9

    phy.label("sK_check")                                        # Slot 8
    phy.jnz_x("sK_norm")
    phy.set_x(6)                                                 # Slot 9: stuff '0'
    phy.insn(tx="DIFF_J", dly=6)                                 # Slot 0..6 (7)
    phy.jmp("sJ_check")                                          # Slot 7 (1) -> Slot 8

    phy.label("sK_norm")                                         # Slot 9
    phy.jpin(2, 0, "sK_bit0")
    phy.insn(tx="DIFF_K", ss="L3_1", dly=1)                      # Slot 0..1 (2)
    phy.insn(ss="L3_0", dly=3)                                   # Slot 2..5 (4)
    phy.jnz_y("sK_check", dly=1)                                 # Slot 6..7 (2)
    phy.jmp("do_eop")                                            # Slot 8 (1) -> Slot 9

    phy.label("sK_bit0")                                         # Slot 0
    phy.set_x(6, tx="DIFF_J", ss="L3_1", dly=1)                  # Slot 0..1 (2)
    phy.insn(ss="L3_0", dly=3)                                   # Slot 2..5 (4)
    phy.jnz_y("sJ_check", dly=1)                                 # Slot 6..7 (2)
    phy.jmp("do_eop")                                            # Slot 8 (1) -> Slot 9

    phy.label("do_eop")                                          # Slot 9 (all 4 paths!)
    phy.insn()                                                   # Slot 9 (1) -> finishes final bit at Slot 0!
    phy.insn(tx="SE0", dly=7)                                    # SE0 slots 0..7 (8)
    phy.insn(tx="SE0", dly=7)                                    # SE0 slots 8..15 (8)
    phy.insn(tx="SE0", dly=3)                                    # SE0 slots 16..19 (4) -> 20 slots = 80 cyc SE0!
    phy.insn(tx="DIFF_J", dly=7)                                 # J slots 0..7 (8)
    phy.insn(tx="DIFF_J", dly=1)                                 # J slots 8..9 (2) -> 10 slots = 40 cyc J!
    # Dynamic OE turnaround -> RX ACK + arm RX_ACTIVE (lane 2 = uio[2] = 1) for Pin-CLC0 SE0 trap!
    phy.insn(tx="L2_1", oe="DIFF_HIZ", rx="CLR")                 # Hi-Z D-/D+, RX_ACTIVE=1!
    phy.wait("PIN_0", 0, dly=3)                                  # Detect device ACK start (K: D-=0) + center offset
    phy.rpt(body_len=2, count=16)                                # Sample 16 NRZI D- levels (SYNC + ACK PID)
    phy.insn(rx="SAMP_L0", dly=7)                                # 8 slots
    phy.insn(dly=1)                                              # +2 slots = 10 slots/bit (1.50 Mbps)
    phy.label("wait_ack_se0")
    phy.jmp("wait_ack_se0")

    phy.label("se0_trap")
    phy.halt(tx="L2_0", oe="DIFF_HIZ")                           # 1-cycle Pin-CLC0 SE0 trap handler!

    # T0: 16-bit RX LSB-first, autopush=1; trap on CLC0; init lane0=1, lane1=0 (J), lane2=0, lane3=0; oe=0b1111
    t0_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10)
    t0_lanecfg = (0x1 << 12) | (0xF << 8) | (0x1 << 4) | 0x0
    t0_lanein0 = (dp_pin << 8) | dm_pin
    t0_lanein1 = 8                                               # lane 2 = uo[0] (src_vec[8], bit from T1!)
    t0 = ThreadBundle(
        tid=0,
        role="USB 1.1 LS PHY",
        asm=phy,
        div=0,
        shift=t0_shift,
        lanecfg=t0_lanecfg,
        lanein0=t0_lanein0,
        lanein1=t0_lanein1,
        trap_label="se0_trap",
    )

    # --- Thread 1: USB Bit & Live Hardware CRC-16 Feeder ---
    # TX FIFO pre-loaded with: Word 0 = (PID << 8) | SYNC (16b LSB-first), Word 1 = DATA (16b LSB-first).
    # Byte-Engine pushes Word 2 = CRC16 ^ 0xFFFF live when T1 fires IRQ after the 16th DATA bit!
    feed = V02Asm()
    feed.insn(tx="PULL", oe="L0_DRV")                            # Pull Word 0 (SYNC + PID)
    # Pre-stage Bit 0 (SYNC[0]) onto uo[0] BEFORE first NEXT_BIT!
    feed.insn(tx="TSR", crc="NONE")
    # Remaining 15 bits of SYNC+PID (CRC_NONE!)
    feed.rpt(body_len=3, count=15)
    feed.wait("PIN_1", 0)                                        # Wait NEXT_BIT (uo[1]) == 1
    feed.wait("PIN_0", 0)                                        # Wait NEXT_BIT == 0
    feed.insn(tx="TSR", crc="NONE")                              # Stage next SYNC/PID bit
    # Wait for last PID bit to be consumed, init CRC0, then stream 16 DATA bits with CRC_TX!
    feed.wait("PIN_1", 0, crc="INIT")                            # Init USB CRC-16 = 0xFFFF!
    feed.wait("PIN_0", 0)
    feed.insn(tx="TSR", crc="TX")                                # DATA bit 0 + CRC_TX (autopulled Word 1!)
    feed.rpt(body_len=3, count=15)                               # DATA bits 1..15 + CRC_TX!
    feed.wait("PIN_1", 0)
    feed.wait("PIN_0", 0)
    feed.insn(tx="TSR", crc="TX")
    # DATA bit 15 is now staged on uo[0] and CRC0 has finished all 16 DATA bits!
    # Fire IRQ so Byte-Engine computes CRC0 ^ 0xFFFF and pushes Word 2 to T1_TXDATA
    # while Thread 0 is still transmitting DATA bit 14 & 15 (~75 cycles margin)!
    feed.irq(host_irq=0)
    feed.wait("PIN_1", 0)                                        # Wait for DATA bit 15 consumed
    feed.wait("PIN_0", 0)
    feed.insn(flow="PULL_WAIT")                                  # Pull live CRC-16 word pushed by Byte-Engine!
    feed.insn(tx="TSR", crc="NONE")                              # Stage CRC-16 bit 0!
    feed.rpt(body_len=3, count=15)                               # CRC-16 bits 1..15 (CRC_NONE!)
    feed.wait("PIN_1", 0)
    feed.wait("PIN_0", 0)
    feed.insn(tx="TSR", crc="NONE")
    feed.halt()

    # T1: 16-bit TX LSB-first, autopull=1; lane0 -> uo[0] (pin 8); lane_in[0] <- uo[1] (src_vec[9])
    t1_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9)
    t1_lanecfg = (0x1 << 8) | (0x0 << 4) | 0x0
    t1 = ThreadBundle(
        tid=1, role="USB Bit/CRC16 Feeder", asm=feed, div=0, shift=t1_shift, lanecfg=t1_lanecfg, lanein0=9
    )

    # Pin-CLC0: RX USB_SE0 = (D- == 0) & (D+ == 0) & (RX_ACTIVE uio[2] == 1), sustain = 4 cycles
    rx_active_pin = 2
    se0_lut = D.make_lut4(lambda dm, dp, rx_act, _c: (dm == 0) and (dp == 0) and (rx_act == 1))
    clc0_in = (
        ((D.CLC_UIO0 + dm_pin) << 0)
        | ((D.CLC_UIO0 + dp_pin) << 4)
        | ((D.CLC_UIO0 + rx_active_pin) << 8)
        | (D.CLC_CONST1 << 12)
    )
    clcs = [(0, se0_lut, clc0_in, 1 | (4 << 1))]

    # Hardware CRC0: USB CRC-16 (width=16 -> wm1=15, reflect=1, poly=0xA001, init=0xFFFF) tapping T1 TX!
    crc0_cfg = 15 | (1 << 5) | (1 << 6) | (1 << 7) | (0 << 9)

    return ProtocolBundle(
        name="USB11_LS",
        description="USB 1.1 Low-Speed @ 1.50 Mbps: NRZI + 6-ones stuffing + live HW CRC-16 + SE0 + RX ACK",
        wheel=[0, 1, 2, 3],
        threads={0: t0, 1: t1},
        pinsel=[
            (dm_pin, 1, 0, 0),          # uio[0] = D-  (T0 lane 0)
            (dp_pin, 1, 0, 1),          # uio[1] = D+  (T0 lane 1)
            (rx_active_pin, 1, 0, 2),   # uio[2] = RX_ACTIVE (T0 lane 2)
            (8, 1, 1, 0),               # uo[0]  = internal raw bit (T1 lane 0 -> T0 lane_in[2])
            (9, 1, 0, 3),               # uo[1]  = internal NEXT_BIT (T0 lane 3 -> T1 lane_in[0])
        ],
        clcs=clcs,
        crcs=[(0, crc0_cfg, 0xA001, 0xFFFF)],
        be_words=_build_usb_be_crc16_feeder(),
        metadata={
            "bitrate_bps": 1_500_000,
            "clocks_per_bit": 40,
            "slots_per_bit": 10,
        },
    )


def _build_usb_be_rx_drain_and_crc16(rx_buf_base=0x0100):
    """Byte-Engine USB 1.1 LS RX packet drainer & on-chip CRC-16 residue verifier.

    Drains arbitrary-length unstuffed bytes from T0_RXDATA into SRAM #3 starting
    at `rx_buf_base`, checks live hardware CRC1 against the USB 1.1 magic residue
    `0xB001` upon SE0 EOP IRQ, reports `(crc_ok << 8) | byte_count` to `MB_DATA`,
    clears `T0_CTRL.irq` (keeping T0 running), and loops for the next packet!
    """
    words, _ = byte_assemble(
        """
        pkt_init:
            li     r5, BUF_BASE         ; SRAM #3 RX buffer write pointer
            ldi    r6, 0                ; Received unstuffed byte count
        rx_loop:
            waitev 0x41                 ; Wait for T0_RXDATA (0x01) OR T0_IRQ/SE0 (0x40)
        drain:
            in     r3, T0_CTRL          ; bit4=rx_empty, bit6=t_irq[0]
            mov    r4, r3
            andi   r4, 0x10             ; RX FIFO empty?
            bne    check_eop
            in     r1, T0_RXDATA        ; Pop unstuffed byte
            st     r1, [r5]             ; Store in SRAM #3 buffer
            addi   r5, r5, 1
            addi   r6, r6, 1
            b      drain                ; Drain any queued bytes before finalizing EOP
        check_eop:
            andi   r3, 0x40             ; T0 SE0 EOP trap IRQ set?
            beq    rx_loop              ; Not EOP yet (guard 1-cyc clc_fire)
            in     r1, CRC1_VAL_LO      ; Read live hardware USB CRC-16 residue
            li     r2, 0xB001           ; USB 1.1 CRC-16 valid residue (bit-rev 0x800D)
            xor    r1, r2
            bne    crc_bad
            ldi    r2, 1                ; CRC-16 valid
            b      crc_done
        crc_bad:
            ldi    r2, 0                ; CRC-16 mismatch
        crc_done:
            shli   r2, 8
            or     r2, r6               ; Pack {crc_ok[0] << 8, byte_count[7:0]}
            out    r2, MB_DATA          ; Report packet summary to Host mailbox
            ldi    r3, 0x41             ; Keep T0 running (bit0=1) + W1C clear irq (bit6=1)
            out    r3, T0_CTRL
            b      pkt_init             ; Ready for next variable-length packet
        """,
        consts={
            "BUF_BASE": rx_buf_base,
            "T0_CTRL": D.T_CTRL,
            "T0_RXDATA": D.T_RXDATA,
            "CRC1_VAL_LO": D.CRC1_BASE + 5,
            "MB_DATA": D.MB_DATA,
        },
    )
    return words


def build_usb11_ls_rx(dm_pin=0, dp_pin=1, rx_buf_base=0x0100):
    """Real On-Chip USB 1.1 Low-Speed RX (1.500 Mbps): NRZI Decode + 6-Ones
    Bit-Destuffing + Live Hardware CRC-16 Residue Check + 1-Cycle Pin-CLC SE0 EOP.

    Uses `RX_SAMP_L0` (in NRZI state J, D-=1) and `RX_SAMP_L0_INV` (in NRZI state K,
    D-=0) for single-instruction hardware NRZI decoding + live `CRC1` strobing:
      - Phase 1 (16 bits: SYNC + PID, `crc=NONE`): decodes NRZI, tracks consecutive
        ones in `X` across the PID->DATA boundary, autopushes SYNC & PID bytes, and
        issues `crc=INIT` right before DATA bit 0.
      - Phase 2 (variable-length DATA + CRC-16, `crc=RX`): decodes NRZI, strips
        every 6-ones stuff bit (skipping both RX shift and CRC strobe when `X==0`!),
        autopushes every 8 unstuffed bits to `T0_RXDATA`, and runs until Pin-CLC0
        (`D-==0 & D+==0`, sustain=4 clks) traps Thread 0 in 1 clock cycle!
      - Byte-Engine drains arbitrary-length packets into SRAM #3 (`rx_buf_base`),
        checks `CRC1 == 0xB001` on-chip, and posts `(crc_ok << 8) | byte_count` to
        `MB_DATA`, automatically re-arming for back-to-back variable-length packets!
    """
    rx_prog = assemble("""
    rx_wait:
        wait PIN_0 0 rx=CLR          ; Detect 1st K (D- == 0, start of SYNC) at t~4
        set_x 6                      ; X = ones remaining before 6-ones stuff bit
        set_y 15                     ; Y = 15 -> 16 unstuffed bits (SYNC + PID)

    ; === Phase 1: SYNC + PID (16 bits, exact 10 slots/bit = 40 clks, crc=NONE) ===
    p1_sJ_chk:                       ; Slot 9
        jnz_x p1_sJ_samp             ; X-- (always taken in valid SYNC+PID)
    p1_sJ_samp:                      ; Slot 0 (exact bit center!)
        rx=SAMP_L0                   ; In J: decoded bit = D-
        jpin 0 0 p1_sJ_to_sK         ; Slot 1: D- == 0 -> decoded '0', flip J -> K
        jnz_y p1_sJ_next dly=4       ; Slots 2..6 (5): stay J (bit '1')
        jmp p2_sJ_chk crc=INIT dly=1 ; Slots 7..8 (2): PID done -> init CRC1, enter Phase 2!
    p1_sJ_next:
        jmp p1_sJ_chk dly=1          ; Slots 7..8 (2) -> Slot 9

    p1_sJ_to_sK:                     ; Slot 2
        set_x 6 dly=3                ; Slots 2..5 (4): reset ones count
        jnz_y p1_sK_next             ; Slot 6 (1)
        jmp p2_sK_chk crc=INIT dly=1 ; Slots 7..8 (2): PID done -> init CRC1, enter Phase 2!
    p1_sK_next:
        jmp p1_sK_chk dly=1          ; Slots 7..8 (2) -> Slot 9

    p1_sK_chk:                       ; Slot 9
        jnz_x p1_sK_samp             ; X--
    p1_sK_samp:                      ; Slot 0 (exact bit center!)
        rx=SAMP_L0_INV               ; In K: decoded bit = ~D-
        jpin 0 1 p1_sK_to_sJ         ; Slot 1: D- == 1 -> decoded '0', flip K -> J
        jnz_y p1_sK_next dly=4       ; Slots 2..6 (5): stay K (bit '1')
        jmp p2_sK_chk crc=INIT dly=1 ; Slots 7..8 (2): PID done -> init CRC1, enter Phase 2!

    p1_sK_to_sJ:                     ; Slot 2
        set_x 6 dly=3                ; Slots 2..5 (4): reset ones count
        jnz_y p1_sJ_next             ; Slot 6 (1)
        jmp p2_sJ_chk crc=INIT dly=1 ; Slots 7..8 (2): PID done -> init CRC1, enter Phase 2!

    ; === Phase 2: Variable-Length DATA + CRC-16 (exact 10 slots/bit, 6-ones destuff, crc=RX) ===
    p2_sJ_chk:                       ; Slot 9
        jnz_x p2_sJ_samp             ; Normal bit if X != 0
        set_x 6 dly=7                ; X == 0 -> STUFF '0' bit! Skip RX & CRC (Slots 0..7)
        jmp p2_sK_chk                ; Slot 8 -> Slot 9 (flip J -> K)
    p2_sJ_samp:                      ; Slot 0 (exact bit center!)
        rx=SAMP_L0 crc=RX            ; In J: decoded bit = D- -> RSR (autopush!) & CRC1
        jpin 0 0 p2_sJ_to_sK         ; Slot 1: D- == 0 -> decoded '0', flip J -> K
        jmp p2_sJ_chk dly=6          ; Slots 2..8 (7) -> Slot 9
    p2_sJ_to_sK:                     ; Slot 2
        set_x 6 dly=5                ; Slots 2..7 (6): reset ones count
        jmp p2_sK_chk                ; Slot 8 -> Slot 9

    p2_sK_chk:                       ; Slot 9
        jnz_x p2_sK_samp             ; Normal bit if X != 0
        set_x 6 dly=7                ; X == 0 -> STUFF '0' bit! Skip RX & CRC (Slots 0..7)
        jmp p2_sJ_chk                ; Slot 8 -> Slot 9 (flip K -> J)
    p2_sK_samp:                      ; Slot 0 (exact bit center!)
        rx=SAMP_L0_INV crc=RX        ; In K: decoded bit = ~D- -> RSR (autopush!) & CRC1
        jpin 0 1 p2_sK_to_sJ         ; Slot 1: D- == 1 -> decoded '0', flip K -> J
        jmp p2_sK_chk dly=6          ; Slots 2..8 (7) -> Slot 9
    p2_sK_to_sJ:                     ; Slot 2
        set_x 6 dly=5                ; Slots 2..7 (6): reset ones count
        jmp p2_sJ_chk                ; Slot 8 -> Slot 9

    ; === 1-Cycle Pin-CLC0 SE0 EOP Trap Handler ===
    se0_trap:
        irq rx=CLR                   ; Notify Byte-Engine of EOP & clear partial RSR
        wait PIN_1 0                 ; Wait for trailing J (D- == 1) after SE0
        jmp rx_wait                  ; Immediately ready for next variable-length packet!
    """)

    # T0: 8-bit RX, LSB-first, autopush=1; trap on CLC0 (bit 0)
    t0_shift = (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10)
    t0_lanecfg = 0x1 << 12
    t0_lanein0 = (dp_pin << 8) | dm_pin
    t0 = ThreadBundle(
        tid=0,
        role="USB 1.1 LS NRZI/Destuff RX",
        asm=rx_prog,
        div=0,
        shift=t0_shift,
        lanecfg=t0_lanecfg,
        lanein0=t0_lanein0,
        trap_label="se0_trap",
    )

    # Pin-CLC0: USB_SE0 = (D- == 0) & (D+ == 0), sustain = 4 cycles (67 ns < 80-clk SE0!)
    se0_lut = D.make_lut4(lambda dm, dp, _c, _d: (dm == 0) and (dp == 0))
    clc0_in = (
        ((D.CLC_UIO0 + dm_pin) << 0)
        | ((D.CLC_UIO0 + dp_pin) << 4)
        | (D.CLC_CONST1 << 8)
        | (D.CLC_CONST1 << 12)
    )
    clcs = [(0, se0_lut, clc0_in, 1 | (4 << 1))]

    # Hardware CRC1: USB CRC-16 (width=16 -> wm1=15, reflect=1, poly=0xA001, init=0xFFFF) tapping T0 RX!
    crc1_cfg = 15 | (1 << 5) | (1 << 6) | (0 << 7) | (1 << 9)

    return ProtocolBundle(
        name="USB11_LS_RX",
        description="USB 1.1 LS RX @ 1.50 Mbps: On-Chip NRZI + 6-Ones Destuffing + Live HW CRC-16 + SE0 EOP",
        wheel=[0, 1, 2, 3],
        threads={0: t0},
        pinsel=[],
        clcs=clcs,
        crcs=[(1, crc1_cfg, 0xA001, 0xFFFF)],
        be_words=_build_usb_be_rx_drain_and_crc16(rx_buf_base=rx_buf_base),
        metadata={
            "bitrate_bps": 1_500_000,
            "clocks_per_bit": 40,
            "slots_per_bit": 10,
            "rx_buf_base": rx_buf_base,
            "crc16_residue": 0xB001,
        },
    )


# =============================================================================
# 6. 10BASE-T Ethernet Full-Duplex (10.00 Mbps TX + RX on 3-Slot Wheel [0,1,2])
# =============================================================================
def build_10baset_full_duplex(tdp_pin=0, tdn_pin=1, rdp_pin=4, rdn_pin=5):
    """10.00 Mbps Full-Duplex 10BASE-T Ethernet on 3-slot TDM wheel [0, 1, 2].

    Exact 3.00 clocks/half-bit (50 ns) -> 6.00 clocks/bit = 10.000 Mbps!
      - Thread 0 (4 insns): TX differential Manchester (`TX_DIFF_PEEK` + `TX_DIFF_SHIFT`
        guaranteeing `l1 == ~l0` on BOTH phases), live IEEE 802.3 CRC-32 via CRC0, clean EOF.
      - Thread 1 (4 insns): Simultaneous RX differential Manchester (`RX_SAMP_DIFF`),
        live IEEE 802.3 CRC-32 via CRC1, automatic EOF halt.
    """
    tx = V02Asm()
    tx.insn(tx="PULL", crc="INIT")
    tx.label("bit_loop")
    tx.insn(tx="DIFF_PEEK", oe="DIFF_DRV", crc="TX")             # Phase 1 (3 clks): l0=~b, l1=b
    tx.jflag("TSR_HAS", "bit_loop", tx="DIFF_SHIFT")             # Phase 2 (3 clks): l0=b, l1=~b, shift+autopull
    tx.halt(tx="IDLE_DIFF")                                      # Clean EOF: l0=0, l1=0, oe=00

    t0_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9)       # 16b LSB-first, autopull=1
    t0 = ThreadBundle(tid=0, role="10BASE-T TX", asm=tx, div=0, shift=t0_shift, lanecfg=0)

    rx = V02Asm()
    rx.wait("DIFF_ACT", crc="INIT")                              # Wake on 1st half-bit (RD+ != RD-) + init CRC1
    rx.label("samp")
    rx.jflag("EOF", "done", rx="SAMP_DIFF", crc="RX")            # 2nd half-bit: sample bit + CRC_RX (or EOF->done!)
    rx.jmp("samp")                                               # 1st half-bit -> loop (exact 6 clks/bit!)
    rx.label("done")
    rx.halt()

    t1_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10)      # 16b LSB-first, autopush=1
    t1 = ThreadBundle(
        tid=1,
        role="10BASE-T RX",
        asm=rx,
        div=0,
        shift=t1_shift,
        lanecfg=0,
        lanein1=(rdn_pin << 8) | rdp_pin,
    )

    # IEEE 802.3 CRC-32: width=32 (wm1=31), reflect=1, poly=0xEDB88320, init=0xFFFFFFFF
    crc0_cfg = 31 | (1 << 5) | (1 << 6) | (0 << 7) | (0 << 9)    # T0 TX tap
    crc1_cfg = 31 | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 9)    # T1 RX tap

    return ProtocolBundle(
        name="ETH_10BASET_FD",
        description="10.00 Mbps Full-Duplex 10BASE-T Ethernet on [0,1,2] wheel + dual CRC-32",
        wheel=[0, 1, 2],
        threads={0: t0, 1: t1},
        pinsel=[(tdp_pin, 1, 0, 0), (tdn_pin, 1, 0, 1)],
        crcs=[
            (0, crc0_cfg, 0xEDB88320, 0xFFFFFFFF),
            (1, crc1_cfg, 0xEDB88320, 0xFFFFFFFF),
        ],
        metadata={
            "bitrate_bps": 10_000_000,
            "clocks_per_bit": 6,
            "slots_per_bit": 2,
        },
    )


# =============================================================================
# 7. ARM SWD (Half-Duplex Push-Pull Turnaround, 0 Contention, 3b ACK, 32b IDCODE)
# =============================================================================
def build_arm_swd(div=0, swdio_pin=0, swclk_pin=1):
    """Complete ARM ADIv5 SWD DPIDR (IDCODE) Read transaction.

    Sequence:
      1. 8-bit Host Request (e.g. 0xA5 = Read DP Reg 0 / IDCODE) LSB-first, push-pull.
      2. 1-cycle Host->Target Turnaround (`OE_L0_HIZ`, 0 bus contention cycles!).
      3. 3-bit Target ACK (`0b001` = OK) LSB-first -> pushed to RX FIFO (bits [15:13]).
      4. 32-bit IDCODE (2x 16-bit words LSB-first, e.g. 0x2BA01477) -> pushed to RX FIFO.
      5. 1-bit Even Parity -> pushed to RX FIFO (bit [15]).
      6. 1-cycle Target->Host Turnaround (Hi-Z -> `OE_L0_DRV`, 0 contention!) + 2 idle clocks.
    """
    asm = V02Asm()
    # 1. Pull 8-bit request & drive SWDIO push-pull
    asm.insn(tx="PULL", oe="L0_DRV", ss="L1_0")
    asm.rpt(body_len=2, count=8)
    asm.insn(tx="TSR", ss="L1_0")                                # Drive request bit on SWCLK=0
    asm.insn(ss="L1_1")                                          # Target samples on SWCLK=1
    # 2. Host->Target Turnaround (1 clock Hi-Z -> 0 bus contention!)
    asm.insn(oe="L0_HIZ", ss="L1_0")
    asm.insn(ss="L1_1")
    # 3. Receive 3-bit ACK (LSB-first into 16b RSR -> bits [15:13])
    asm.rpt(body_len=2, count=3)
    asm.insn(ss="L1_0", dly=1)                                   # Target drives bit on SWCLK=0 (+1 slot 2-FF sync)
    asm.insn(rx="SAMP_L0", ss="L1_1")                            # Host samples on SWCLK=1
    asm.insn(rx="PUSH", ss="L1_0")                               # Push ACK word
    # 4. Receive 32-bit IDCODE (word 0 = bits[15:0], word 1 = bits[31:16])
    asm.rpt(body_len=2, count=16)
    asm.insn(ss="L1_0", dly=1)
    asm.insn(rx="SAMP_L0", ss="L1_1")
    asm.insn(rx="PUSH", ss="L1_0")                               # Push IDCODE[15:0]
    asm.rpt(body_len=2, count=16)
    asm.insn(ss="L1_0", dly=1)
    asm.insn(rx="SAMP_L0", ss="L1_1")
    asm.insn(rx="PUSH", ss="L1_0")                               # Push IDCODE[31:16]
    # 5. Receive 1-bit Parity (bit [15] of pushed word)
    asm.insn(ss="L1_0", dly=1)
    asm.insn(rx="SAMP_L0", ss="L1_1")
    asm.insn(rx="PUSH", ss="L1_0")                               # Push parity word
    # 6. Target->Host Turnaround (keep Hi-Z for 1 full clock while target releases, then drive idle 0)
    asm.insn(oe="L0_HIZ", ss="L1_0", dly=1)
    asm.insn(ss="L1_1")
    asm.rpt(body_len=2, count=2, tx="C0", oe="L0_DRV")           # 2 trailing idle clocks (SWDIO=0)
    asm.insn(ss="L1_0")
    asm.insn(ss="L1_1")
    asm.halt(ss="L1_0")

    # 8-bit TX, 16-bit RX, LSB-first, manual RX_PUSH
    t0_shift = (7 << 0) | (15 << 4) | (1 << 8)
    # Pre-load SWCLK=0 driven, SWDIO Hi-Z (zero glitch!)
    t0_lanecfg = (0x2 << 8) | (0x0 << 4) | 0x0
    t0 = ThreadBundle(
        tid=0, role="ARM SWD Host", asm=asm, div=div, shift=t0_shift, lanecfg=t0_lanecfg, lanein0=swdio_pin
    )

    swclk_tx_hz = 60_000_000.0 / (8 * (div + 1))
    swclk_rx_hz = 60_000_000.0 / (12 * (div + 1))
    return ProtocolBundle(
        name="ARM_SWD",
        description="ARM SWD DPIDR Read: 0-contention turnarounds, 3b ACK, 32b IDCODE, parity",
        wheel=[0, 1, 2, 3],
        threads={0: t0},
        pinsel=[(swdio_pin, 1, 0, 0), (swclk_pin, 1, 0, 1)],
        metadata={"swclk_tx_hz": swclk_tx_hz, "swclk_rx_hz": swclk_rx_hz},
    )


# =============================================================================
# 8. 1-Wire (Real 60 MHz Pulse-Width 480 us Reset / Presence / Write-0 /
#    Write-1 / Read using the 24-bit Hardware Timestamp Timer!)
# =============================================================================
def build_onewire(tx_bits=8, rx_bits=8, dq_pin=0):
    """Real 60 MHz 1-Wire Controller (Maxim/Dallas standard timing, 1.000 us/step).

    On 4-slot wheel [0,1,2,3] with `T_DIV = 14`:
      Each instruction takes 15 slots * 4 clocks = EXACTLY 60.00 clocks = 1.000 us!

    Real pulse widths generated (hardware open-drain `od_mask=0x1`, strict `!(oe & out)`):
      - Reset Low        : 480 us (28,800 clocks)
      - Presence Sample  : +70 us after release (pushes presence bit 0=detected to RX FIFO)
      - Presence Recovery: 410 us (total Reset+Presence = 960 us > 546 us 15-bit wrap!)
      - Write-0 slot     : 60 us low + 10 us recovery = 70 us
      - Write-1 slot     :  6 us low + 64 us recovery = 70 us
      - Read slot        :  6 us low + 9 us wait + sample @ 15 us + 55 us recovery = 70 us

    Pin-CLC0 & TCAM Rule 0 capture exact 24-bit 60 MHz timestamps (`TCAP_LO`/`TCAP_HI`)
    on bus edges, proving zero 546 us (15-bit) or 1092 us (16-bit) timer wrap!
    """
    asm = V02Asm()
    # --- 1. Reset Pulse: 480 us LOW (28,800 clocks @ 60 MHz) ---
    asm.set_x(478, tx="C0")                                      # 1 us LOW
    asm.label("rst_low")
    asm.jnz_x("rst_low")                                         # 479 us LOW -> exact 480.0 us!

    # --- 2. Release + Presence Detect @ +70 us + 410 us recovery (total 480 us) ---
    asm.set_x(68, tx="C1")                                       # 1 us HIGH (release bus!)
    asm.label("pres_wait")
    asm.jnz_x("pres_wait")                                       # 69 us -> exact +70.0 us!
    asm.set_x(407, rx="SAMP_L0")                                 # Sample presence pulse (0=present!), 1 us
    asm.insn(rx="PUSH")                                          # Push presence bit to RX FIFO, 1 us
    asm.label("pres_rec")
    asm.jnz_x("pres_rec")                                        # 408 us -> exact 480.0 us recovery!

    # --- 3. Write Byte (LSB-first: Write-0 = 60 us low, Write-1 = 6 us low; 70 us/slot) ---
    asm.set_y(tx_bits - 1, tx="PULL")                            # Pull TX byte, Y = tx_bits-1
    asm.label("wr_loop")
    asm.set_x(4, tx="C0")                                        # 1 us LOW
    asm.label("wr_a")
    asm.jnz_x("wr_a")                                            # 5 us LOW -> exact 6.0 us!
    asm.set_x(52, tx="TSR")                                      # Bit=0 stays LOW; Bit=1 releases HIGH! (1 us)
    asm.label("wr_b")
    asm.jnz_x("wr_b")                                            # 53 us -> Write-0=60 us low, Write-1=6 us low!
    asm.set_x(7, tx="C1")                                        # Release HIGH (1 us)
    asm.label("wr_c")
    asm.jnz_x("wr_c")                                            # 8 us HIGH
    asm.jnz_y("wr_loop")                                         # 1 us -> exact 70.0 us slot!

    # --- 4. Read Byte (LSB-first: 6 us low, sample @ 15 us, 70 us/slot) ---
    asm.set_y(rx_bits - 1, rx="CLR")                             # Clear RSR, Y = rx_bits-1
    asm.label("rd_loop")
    asm.set_x(4, tx="C0")                                        # 1 us LOW
    asm.label("rd_a")
    asm.jnz_x("rd_a")                                            # 5 us LOW -> exact 6.0 us!
    asm.set_x(7, tx="C1")                                        # Release HIGH (1 us)
    asm.label("rd_b")
    asm.jnz_x("rd_b")                                            # 8 us -> exact 15.0 us from slot start!
    asm.set_x(52, rx="SAMP_L0")                                  # Sample DQ at t=15.0 us! (1 us)
    asm.label("rd_c")
    asm.jnz_x("rd_c")                                            # 53 us recovery
    asm.jnz_y("rd_loop")                                         # 1 us -> exact 70.0 us slot!
    asm.halt(rx="PUSH", tx="C1")                                 # Push received byte, release bus, halt!

    # LSB-first, tx_bits / rx_bits, manual RX_PUSH
    t0_shift = ((tx_bits - 1) << 0) | ((rx_bits - 1) << 4) | (1 << 8)
    # Hardware open-drain on lane 0 (od_mask=0x1), init_out=1 (released), init_oe=1
    t0_lanecfg = (0x1 << 8) | (0x1 << 4) | 0x1
    t0 = ThreadBundle(
        tid=0, role="1-Wire Controller", asm=asm, div=14, shift=t0_shift, lanecfg=t0_lanecfg, lanein0=dq_pin
    )

    # Pin-CLC0: Rising edge on DQ -> automatically captures 24-bit timestamp into TCAP!
    rise_lut = D.make_lut4(lambda dq, pdq, _c, _d: (pdq == 0) and (dq == 1))
    clc0_in = (
        ((D.CLC_UIO0 + dq_pin) << 0)
        | ((D.CLC_PREV_UIO0 + dq_pin) << 4)
        | (D.CLC_CONST1 << 8)
        | (D.CLC_CONST1 << 12)
    )
    clcs = [(0, rise_lut, clc0_in, 1 | (1 << 1))]

    # TCAM Rule 0: Falling edge on DQ -> captures 24-bit timestamp into TCAP (no pin override)!
    r0_val = (1 << (6 + dq_pin)) | (0 << dq_pin)
    r0_mask = (1 << (6 + dq_pin)) | (1 << dq_pin)
    r0_act = D.pack_tcam_act(pin=dq_pin, drv_en=0, cap_ts=1, en=1)

    return ProtocolBundle(
        name="ONEWIRE",
        description="1-Wire @ real 60 MHz pulse widths (480 us Reset, Presence, Write-0/1, Read, 24b timer)",
        wheel=[0, 1, 2, 3],
        threads={0: t0},
        pinsel=[(dq_pin, 1, 0, 0)],
        clcs=clcs,
        tcam_rules=[(0, r0_val, r0_mask, r0_act)],
        tcam_ctrl=0x0001,
        metadata={
            "step_us": 1.0,
            "reset_us": 480.0,
            "slot_us": 70.0,
            "bitrate_bps": 1_000_000.0 / 70.0,
        },
    )


ALL_PROTOCOLS = {
    "uart_115200": lambda: build_uart(115200),
    "uart_1500k": lambda: build_uart(1_500_000),
    "spi_mode0": lambda: build_spi(mode=0),
    "spi_mode1": lambda: build_spi(mode=1),
    "spi_mode2": lambda: build_spi(mode=2),
    "spi_mode3": lambda: build_spi(mode=3),
    "i2c_full": lambda: build_i2c_full(),
    "can_20a": lambda: build_can20a(),
    "usb11_ls": lambda: build_usb11_ls(),
    "eth_10baset_fd": lambda: build_10baset_full_duplex(),
    "arm_swd": lambda: build_arm_swd(),
    "onewire": lambda: build_onewire(),
}


if __name__ == "__main__":
    print("BRAAVOS v0.2 Hybrid — 8-Protocol Library Summary")
    print("=" * 72)
    for key, fn in ALL_PROTOCOLS.items():
        b = fn()
        t_info = ", ".join(f"T{tid}:{t.role}({t.insn_count} insns)" for tid, t in sorted(b.threads.items()))
        be_info = f", BE({len(b.be_words)}w)" if b.be_words else ""
        print(f"  {key:16s} | wheel={str(b.wheel):12s} | {t_info}{be_info}")
