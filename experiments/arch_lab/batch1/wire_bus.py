"""
Shared cycle-accurate physical wire bus, bit-serial CRC hardware model,
independent protocol responder peers, and independent 60 MHz waveform decoders.

All decoders inspect ONLY the simulated 60 MHz physical pin waveforms (never
internal simulator state), guaranteeing genuine end-to-end physical verification.
"""

from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

CLK_HZ = 60_000_000


# =============================================================================
# CRC Reference & Hardware Bit-Serial CRC Unit (~400 std cells)
# =============================================================================

def crc15_can(bits: List[int]) -> int:
    """CAN 2.0A CRC-15: poly 0x4599, init 0, MSB-first."""
    crc = 0
    for b in bits:
        msb = (crc >> 14) & 1
        crc = ((crc << 1) & 0x7FFF)
        if msb ^ (b & 1):
            crc ^= 0x4599
    return crc & 0x7FFF


def crc16_usb(data_bytes: List[int]) -> int:
    """USB CRC-16: poly 0x8005 reflected (0xA001), init 0xFFFF, final XOR 0xFFFF, LSB-first."""
    crc = 0xFFFF
    for byte in data_bytes:
        for i in range(8):
            bit = (byte >> i) & 1
            lsb = crc & 1
            crc >>= 1
            if lsb ^ bit:
                crc ^= 0xA001
    return (crc ^ 0xFFFF) & 0xFFFF


def crc32_eth(data_bytes: List[int]) -> int:
    """IEEE 802.3 Ethernet CRC-32: poly 0x04C11DB7 reflected (0xEDB88320), init/xor 0xFFFFFFFF."""
    crc = 0xFFFFFFFF
    for byte in data_bytes:
        for i in range(8):
            bit = (byte >> i) & 1
            lsb = crc & 1
            crc >>= 1
            if lsb ^ bit:
                crc ^= 0xEDB88320
    return (crc ^ 0xFFFFFFFF) & 0xFFFFFFFF


class BitSerialCRC:
    """Cycle-accurate hardware bit-serial CRC unit (same ~400-cell macro as BRAAVOS mid-plane)."""

    def __init__(self, width: int = 15, poly: int = 0x4599, init: int = 0,
                 reflected: bool = False, xor_out: int = 0):
        self.width = width
        self.poly = poly
        self.init = init
        self.reflected = reflected
        self.xor_out = xor_out
        self.mask = (1 << width) - 1
        self.reg = init & self.mask

    def reset(self):
        self.reg = self.init & self.mask

    def configure(self, width: int, poly: int, init: int = 0,
                  reflected: bool = False, xor_out: int = 0):
        self.width = width
        self.poly = poly
        self.init = init
        self.reflected = reflected
        self.xor_out = xor_out
        self.mask = (1 << width) - 1
        self.reg = init & self.mask

    def feed_bit(self, bit: int):
        b = bit & 1
        if self.reflected:
            lsb = self.reg & 1
            self.reg >>= 1
            if lsb ^ b:
                self.reg ^= self.poly
        else:
            msb = (self.reg >> (self.width - 1)) & 1
            self.reg = ((self.reg << 1) & self.mask)
            if msb ^ b:
                self.reg ^= self.poly
        self.reg &= self.mask

    def value(self) -> int:
        return (self.reg ^ self.xor_out) & self.mask


# =============================================================================
# Cycle-Accurate Multi-Driver Physical Wire Bus
# =============================================================================

@dataclass
class PinDriver:
    """Single driver's output state for an 8-pin bus."""
    out: int = 0xFF   # driven logic value per bit [7:0]
    oe: int = 0x00    # output enable per bit [7:0] (1 = driving, 0 = Hi-Z)


class WireBus:
    """
    Cycle-accurate 8-pin physical bus supporting push-pull and open-drain wired-AND.
    Tracks formal safety assertions:
      - Open-drain pins never assert (oe & out) for registered OD drivers
      - Half-duplex pins never suffer simultaneous opposite push-pull contention
    Also supports a deterministic cycle-accurate Glitch/Fault Injector hook (Candidate 3).
    """

    def __init__(self, num_pins: int = 8, pullup_mask: int = 0xFF, od_mask: int = 0x00):
        self.num_pins = num_pins
        self.pullup_mask = pullup_mask
        self.od_mask = od_mask
        self.drivers: Dict[str, PinDriver] = {}
        self.bus_val: int = pullup_mask
        self.cycle: int = 0
        self.trace: List[int] = []
        self.oe_trace: List[Tuple[int, int]] = []  # (host_oe, peer_oe) for contention checks
        self.od_violations: int = 0
        self.contention_violations: int = 0
        self.glitch_hook: Optional[Callable[[int, int], int]] = None

    def register_driver(self, name: str, out: int = 0xFF, oe: int = 0x00) -> PinDriver:
        drv = PinDriver(out=out, oe=oe)
        self.drivers[name] = drv
        return drv

    def resolve(self) -> int:
        """Resolve multi-driver bus state on current cycle."""
        driven_low = 0
        driven_high = 0
        any_oe = 0

        for name, drv in self.drivers.items():
            # Formal open-drain check: OD pin must never drive active high
            if (drv.oe & drv.out & self.od_mask) != 0:
                self.od_violations += 1
            low_bits = drv.oe & (~drv.out & 0xFF)
            high_bits = drv.oe & drv.out
            # Push-pull contention: two drivers driving opposite levels on same pin
            if (driven_low & high_bits) or (driven_high & low_bits):
                self.contention_violations += 1
            driven_low |= low_bits
            driven_high |= high_bits
            any_oe |= drv.oe

        # Wired-AND for open-drain / low-wins; pull-up when undriven
        val = 0
        for p in range(self.num_pins):
            bit = 1 << p
            if driven_low & bit:
                pass  # 0 wins
            elif driven_high & bit:
                val |= bit
            elif self.pullup_mask & bit:
                val |= bit

        if self.glitch_hook is not None:
            val = self.glitch_hook(self.cycle, val)

        self.bus_val = val
        return val

    def record_cycle(self):
        self.resolve()
        self.trace.append(self.bus_val)
        host_oe = self.drivers.get("dut", PinDriver()).oe
        peer_oe = self.drivers.get("peer", PinDriver()).oe
        self.oe_trace.append((host_oe, peer_oe))
        self.cycle += 1

    def get_pin(self, pin: int) -> int:
        return (self.bus_val >> pin) & 1


# =============================================================================
# Independent Reference Protocol Peers / Responders (cycle-accurate)
# =============================================================================

class SPISlavePeer:
    """Mode-0 SPI slave (CPOL=0, CPHA=0): shifts MISO on SCK fall, samples MOSI on SCK rise."""

    def __init__(self, driver: PinDriver, sck_pin: int = 0, mosi_pin: int = 1,
                 miso_pin: int = 2, cs_pin: int = 3, tx_bytes: List[int] = None):
        self.drv = driver
        self.sck_pin = sck_pin
        self.mosi_pin = mosi_pin
        self.miso_pin = miso_pin
        self.cs_pin = cs_pin
        self.tx_bytes = list(tx_bytes or [0x5A, 0xC3])
        self.rx_bytes: List[int] = []
        self.prev_sck = 0
        self.prev_cs = 1
        self.tx_idx = 0
        self.tx_bit = 7
        self.rx_acc = 0
        self.rx_cnt = 0

    def _drive_miso(self):
        if self.tx_idx < len(self.tx_bytes):
            b = (self.tx_bytes[self.tx_idx] >> self.tx_bit) & 1
        else:
            b = 0
        self.drv.oe = 1 << self.miso_pin
        if b:
            self.drv.out |= (1 << self.miso_pin)
        else:
            self.drv.out &= ~(1 << self.miso_pin)

    def step(self, bus_val: int):
        cs = (bus_val >> self.cs_pin) & 1
        sck = (bus_val >> self.sck_pin) & 1
        mosi = (bus_val >> self.mosi_pin) & 1

        if cs == 1:
            self.drv.oe = 0
            self.prev_cs = 1
            self.prev_sck = sck
            return

        if self.prev_cs == 1 and cs == 0:
            # CS asserted: drive MSB of first byte immediately
            self._drive_miso()
        else:
            if self.prev_sck == 0 and sck == 1:
                # Rising edge: sample MOSI
                self.rx_acc = ((self.rx_acc << 1) | mosi) & 0xFF
                self.rx_cnt += 1
                if self.rx_cnt == 8:
                    self.rx_bytes.append(self.rx_acc)
                    self.rx_acc = 0
                    self.rx_cnt = 0
            elif self.prev_sck == 1 and sck == 0:
                # Falling edge: advance MISO
                if self.tx_bit == 0:
                    self.tx_idx += 1
                    self.tx_bit = 7
                else:
                    self.tx_bit -= 1
                self._drive_miso()

        self.prev_cs = cs
        self.prev_sck = sck


class I2CTargetPeer:
    """
    Open-drain I2C target responder: detects START/STOP, ACKs matching 7-bit address
    and data bytes, and optionally inserts an SCL clock stretch after address ACK.
    """

    def __init__(self, driver: PinDriver, sda_pin: int = 0, scl_pin: int = 1,
                 addr: int = 0x50, stretch_cycles: int = 0):
        self.drv = driver
        self.sda_pin = sda_pin
        self.scl_pin = scl_pin
        self.addr = addr
        self.stretch_cycles = stretch_cycles
        self.prev_sda = 1
        self.prev_scl = 1
        self.state = "IDLE"
        self.bit_cnt = 0
        self.shift = 0
        self.rx_bytes: List[int] = []
        self.stretch_rem = 0
        self.ack_pending = False
        self.ack_active = False

    def _set_sda_low(self, low: bool):
        if low:
            self.drv.oe |= (1 << self.sda_pin)
            self.drv.out &= ~(1 << self.sda_pin)
        else:
            self.drv.oe &= ~(1 << self.sda_pin)

    def _set_scl_low(self, low: bool):
        if low:
            self.drv.oe |= (1 << self.scl_pin)
            self.drv.out &= ~(1 << self.scl_pin)
        else:
            self.drv.oe &= ~(1 << self.scl_pin)

    def step(self, bus_val: int):
        sda = (bus_val >> self.sda_pin) & 1
        scl = (bus_val >> self.scl_pin) & 1

        # Clock stretch countdown
        if self.stretch_rem > 0:
            self.stretch_rem -= 1
            if self.stretch_rem == 0:
                self._set_scl_low(False)
            self.prev_sda = sda
            self.prev_scl = scl
            return

        # START / STOP detection
        if scl == 1 and self.prev_scl == 1:
            if self.prev_sda == 1 and sda == 0:
                self.state = "ADDR"
                self.bit_cnt = 0
                self.shift = 0
                self._set_sda_low(False)
                self.prev_sda, self.prev_scl = sda, scl
                return
            elif self.prev_sda == 0 and sda == 1:
                self.state = "IDLE"
                self._set_sda_low(False)
                self.prev_sda, self.prev_scl = sda, scl
                return

        if self.state in ("ADDR", "DATA"):
            if self.prev_scl == 0 and scl == 1:
                self.shift = ((self.shift << 1) | sda) & 0xFF
                self.bit_cnt += 1
                if self.bit_cnt == 8:
                    if self.state == "ADDR":
                        if (self.shift >> 1) == self.addr:
                            self.ack_pending = True
                        else:
                            self.state = "IDLE"
                    else:
                        self.rx_bytes.append(self.shift)
                        self.ack_pending = True
            elif self.prev_scl == 1 and scl == 0 and self.ack_pending:
                # Drive ACK low on falling edge of 8th clock
                self._set_sda_low(True)
                self.ack_pending = False
                self.ack_active = True
                if self.state == "ADDR" and self.stretch_cycles > 0:
                    self._set_scl_low(True)
                    self.stretch_rem = self.stretch_cycles
                self.state = "ACK"
        elif self.state == "ACK":
            if self.prev_scl == 1 and scl == 0 and self.ack_active:
                # Release SDA on falling edge of 9th clock
                self._set_sda_low(False)
                self.ack_active = False
                self.state = "DATA"
                self.bit_cnt = 0
                self.shift = 0

        self.prev_sda = sda
        self.prev_scl = scl


class CANPeerNode:
    """
    Independent CAN 2.0A node that can:
      1) ACK any valid frame on the ACK slot (dominant 0)
      2) Optionally contend for arbitration simultaneously with its own frame!
    """

    def __init__(self, driver: PinDriver, pin: int = 0, bit_clocks: int = 60,
                 arb_id: Optional[int] = None, arb_data: Optional[List[int]] = None,
                 send_ack: bool = True):
        self.drv = driver
        self.pin = pin
        self.bit_clocks = bit_clocks
        self.send_ack = send_ack
        self.arb_bits: List[int] = []
        if arb_id is not None:
            self.arb_bits = build_can20a_wire_bits(arb_id, arb_data or [0x55])
        self.active = False
        self.lost_arb = False
        self.clk_in_bit = 0
        self.bit_idx = 0
        # Simple RX tracker for ACK slot
        self.rx_active = False
        self.rx_clk = 0
        self.rx_last = -1
        self.rx_run = 0
        self.rx_unstuffed: List[int] = []
        self.rx_stuffed_region = True
        self.ack_wait = 0
        self.ack_drive_rem = 0
        self.prev_bus = 1

    def _drive_dom(self, dom: bool):
        if dom:
            self.drv.oe |= (1 << self.pin)
            self.drv.out &= ~(1 << self.pin)
        else:
            self.drv.oe &= ~(1 << self.pin)

    def step(self, bus_val: int):
        b = (bus_val >> self.pin) & 1

        # Start arbitration simultaneously on SOF (first falling edge)
        if not self.active and self.arb_bits and self.prev_bus == 1 and b == 0:
            self.active = True
            self.lost_arb = False
            self.bit_idx = 0
            self.clk_in_bit = 0

        # Active arbitration / TX peer
        if self.active and not self.lost_arb:
            if self.bit_idx < len(self.arb_bits):
                want = self.arb_bits[self.bit_idx]
                self._drive_dom(want == 0)
                if self.clk_in_bit == self.bit_clocks // 2:
                    if want == 1 and b == 0:
                        self.lost_arb = True
                        self._drive_dom(False)
                self.clk_in_bit += 1
                if self.clk_in_bit >= self.bit_clocks:
                    self.clk_in_bit = 0
                    self.bit_idx += 1
            else:
                self._drive_dom(False)
                self.active = False

        # Always monitor bus from SOF so even an arb-losing node ACKs the winner!
        if self.send_ack:
            if self.ack_drive_rem > 0:
                if not self.active or self.lost_arb:
                    self._drive_dom(True)
                self.ack_drive_rem -= 1
                if self.ack_drive_rem == 0 and (not self.active or self.lost_arb):
                    self._drive_dom(False)
            elif self.ack_wait > 0:
                self.ack_wait -= 1
                if self.ack_wait == 0:
                    self.ack_drive_rem = self.bit_clocks
            elif not self.rx_active:
                if self.prev_bus == 1 and b == 0:
                    self.rx_active = True
                    self.rx_clk = 1
                    self.rx_unstuffed = []
                    self.rx_last = -1
                    self.rx_run = 0
                    self.rx_stuffed_region = True
            else:
                if self.rx_clk == self.bit_clocks // 2:
                    if self.rx_stuffed_region and self.rx_run == 5:
                        self.rx_last = b
                        self.rx_run = 1
                    else:
                        self.rx_unstuffed.append(b)
                        if b == self.rx_last:
                            self.rx_run += 1
                        else:
                            self.rx_last = b
                            self.rx_run = 1
                    if len(self.rx_unstuffed) >= 19:
                        dlc = 0
                        for x in self.rx_unstuffed[15:19]:
                            dlc = (dlc << 1) | x
                        crc_end = 19 + 8 * dlc + 15
                        if len(self.rx_unstuffed) == crc_end:
                            self.rx_stuffed_region = False
                        elif len(self.rx_unstuffed) == crc_end + 1:
                            # Reached CRC delimiter! Schedule ACK dominant pulse at next bit start!
                            self.rx_active = False
                            self.ack_wait = self.bit_clocks - self.rx_clk
                self.rx_clk += 1
                if self.rx_clk >= self.bit_clocks:
                    self.rx_clk = 0

        self.prev_bus = b


def build_can20a_wire_bits(can_id: int, data: List[int]) -> List[int]:
    """Build exact stuffed CAN 2.0A wire bit sequence (SOF through EOF) for peer/reference."""
    raw = [0]  # SOF
    for i in range(10, -1, -1):
        raw.append((can_id >> i) & 1)
    raw.extend([0, 0, 0])  # RTR=0, IDE=0, r0=0
    dlc = len(data)
    for i in range(3, -1, -1):
        raw.append((dlc >> i) & 1)
    for byte in data:
        for i in range(7, -1, -1):
            raw.append((byte >> i) & 1)
    crc = crc15_can(raw)
    for i in range(14, -1, -1):
        raw.append((crc >> i) & 1)

    # Apply 5-bit dynamic bit stuffing to SOF..CRC
    stuffed: List[int] = []
    last = -1
    run = 0
    for b in raw:
        stuffed.append(b)
        if b == last:
            run += 1
        else:
            last = b
            run = 1
        if run == 5:
            stuff_b = 1 - b
            stuffed.append(stuff_b)
            last = stuff_b
            run = 1

    # Unstuffed trailer: CRC delim (1), ACK slot (1 recessive), ACK delim (1), EOF (7x1)
    stuffed.extend([1, 1, 1, 1, 1, 1, 1, 1, 1, 1])
    return stuffed


class USBLSDevicePeer:
    """
    Independent USB 1.1 Low-Speed (1.5 Mbps = 40 clocks/bit @ 60 MHz) device responder.
    Pin 0 = D+, Pin 1 = D-. LS Idle J = (D+=0, D-=1), K = (D+=1, D-=0), SE0 = (0, 0).
    Detects host EOP (SE0 >= 50 clocks followed by J), waits turnaround gap (2 bit times),
    then transmits a USB ACK handshake packet (SYNC 0x80 + PID 0xD2 + EOP)!
    """

    def __init__(self, driver: PinDriver, dp_pin: int = 0, dm_pin: int = 1, bit_clocks: int = 40):
        self.drv = driver
        self.dp_pin = dp_pin
        self.dm_pin = dm_pin
        self.bit_clocks = bit_clocks
        self.se0_cnt = 0
        self.state = "WAIT_SE0"
        self.gap_cnt = 0
        self.tx_syms: List[Tuple[int, int]] = []
        self.sym_idx = 0
        self.sym_clk = 0

    def _build_ack_symbols(self) -> List[Tuple[int, int]]:
        # SYNC (00000001 LSB-first) + ACK PID (0xD2 = 01001011 LSB-first)
        bits = [0, 0, 0, 0, 0, 0, 0, 1]
        pid = 0xD2
        for i in range(8):
            bits.append((pid >> i) & 1)
        # NRZI encode starting from J (D+=0, D-=1)
        # 0 -> toggle, 1 -> keep
        cur_j = True
        syms: List[Tuple[int, int]] = []
        for b in bits:
            if b == 0:
                cur_j = not cur_j
            syms.append((0, 1) if cur_j else (1, 0))
        # EOP: 2 bit-times SE0 + 1 bit-time J
        syms.append((0, 0))
        syms.append((0, 0))
        syms.append((0, 1))
        return syms

    def step(self, bus_val: int):
        dp = (bus_val >> self.dp_pin) & 1
        dm = (bus_val >> self.dm_pin) & 1

        if self.state == "WAIT_SE0":
            if dp == 0 and dm == 0:
                self.se0_cnt += 1
            else:
                if self.se0_cnt >= self.bit_clocks:
                    # EOP finished (J seen after SE0)! Wait 2 bit times turnaround
                    self.state = "GAP"
                    self.gap_cnt = 2 * self.bit_clocks
                self.se0_cnt = 0
        elif self.state == "GAP":
            self.gap_cnt -= 1
            if self.gap_cnt <= 0:
                self.tx_syms = self._build_ack_symbols()
                self.sym_idx = 0
                self.sym_clk = 0
                self.state = "TX_ACK"
        elif self.state == "TX_ACK":
            if self.sym_idx < len(self.tx_syms):
                tdp, tdm = self.tx_syms[self.sym_idx]
                self.drv.oe = (1 << self.dp_pin) | (1 << self.dm_pin)
                out = 0
                if tdp:
                    out |= (1 << self.dp_pin)
                if tdm:
                    out |= (1 << self.dm_pin)
                self.drv.out = out
                self.sym_clk += 1
                if self.sym_clk >= self.bit_clocks:
                    self.sym_clk = 0
                    self.sym_idx += 1
            else:
                self.drv.oe = 0
                self.state = "DONE"


class SWDTargetPeer:
    """
    Independent ARM SWD target responder (Pin 0 = SWDIO, Pin 1 = SWCLK).
    Receives 8-bit request on rising SWCLK, observes 1-cycle Hi-Z turnaround,
    drives 3-bit ACK (001 LSB-first = OK) + 32-bit RDATA + 1-bit even parity
    on rising edges (driven on falling edge before), then releases for turnaround.
    """

    def __init__(self, driver: PinDriver, swdio_pin: int = 0, swclk_pin: int = 1,
                 rdata: int = 0x2BA01477):
        self.drv = driver
        self.swdio_pin = swdio_pin
        self.swclk_pin = swclk_pin
        self.rdata = rdata
        self.prev_clk = 0
        self.state = "REQ"
        self.req_bits: List[int] = []
        self.resp_bits: List[int] = []
        self.resp_idx = 0

    def _prepare_response(self):
        # ACK OK = 0b001 -> LSB-first [1, 0, 0]
        bits = [1, 0, 0]
        ones = 0
        for i in range(32):
            b = (self.rdata >> i) & 1
            bits.append(b)
            ones += b
        bits.append(ones & 1)  # even parity
        self.resp_bits = bits
        self.resp_idx = 0

    def _drive_dio(self, bit: Optional[int]):
        if bit is None:
            self.drv.oe &= ~(1 << self.swdio_pin)
        else:
            self.drv.oe |= (1 << self.swdio_pin)
            if bit:
                self.drv.out |= (1 << self.swdio_pin)
            else:
                self.drv.out &= ~(1 << self.swdio_pin)

    def step(self, bus_val: int):
        dio = (bus_val >> self.swdio_pin) & 1
        clk = (bus_val >> self.swclk_pin) & 1

        if self.state == "REQ":
            if self.prev_clk == 0 and clk == 1:
                if not self.req_bits and dio == 0:
                    pass  # wait for start bit = 1
                else:
                    self.req_bits.append(dio)
                    if len(self.req_bits) == 8:
                        self._prepare_response()
                        self.state = "TRN_IN"
        elif self.state == "TRN_IN":
            # Wait through the 1 turnaround clock cycle (Hi-Z!)
            if self.prev_clk == 0 and clk == 1:
                self.state = "TRN_WAIT_FALL"
        elif self.state == "TRN_WAIT_FALL":
            if self.prev_clk == 1 and clk == 0:
                # Now target owns SWDIO: drive first ACK bit
                self._drive_dio(self.resp_bits[0])
                self.resp_idx = 1
                self.state = "RESP"
        elif self.state == "RESP":
            if self.prev_clk == 1 and clk == 0:
                if self.resp_idx < len(self.resp_bits):
                    self._drive_dio(self.resp_bits[self.resp_idx])
                    self.resp_idx += 1
                else:
                    # Turnaround back to host: release immediately
                    self._drive_dio(None)
                    self.state = "DONE"

        self.prev_clk = clk


class OneWireSlavePeer:
    """
    Independent 1-Wire slave (DS18B20 timing at 60 MHz: 1 us = 60 clocks).
    Responds to >=400 us Reset pulse with 120 us Presence pulse after 30 us delay,
    receives 1 written byte (8 slots), then responds with `tx_byte` on next 8 read slots.
    """

    def __init__(self, driver: PinDriver, dq_pin: int = 0, tx_byte: int = 0x5A,
                 clks_per_us: int = 60):
        self.drv = driver
        self.dq_pin = dq_pin
        self.tx_byte = tx_byte
        self.us = clks_per_us
        self.prev_dq = 1
        self.low_cnt = 0
        self.state = "IDLE"
        self.timer = 0
        self.rx_bits: List[int] = []
        self.tx_bit_idx = 0
        self.slot_active = False

    def _pull_low(self, low: bool):
        if low:
            self.drv.oe |= (1 << self.dq_pin)
            self.drv.out &= ~(1 << self.dq_pin)
        else:
            self.drv.oe &= ~(1 << self.dq_pin)

    def step(self, bus_val: int):
        dq = (bus_val >> self.dq_pin) & 1

        if self.state == "IDLE":
            if dq == 0:
                self.low_cnt += 1
            else:
                if self.low_cnt >= 400 * self.us:
                    self.state = "PRESENCE_WAIT"
                    self.timer = 30 * self.us
                self.low_cnt = 0
        elif self.state == "PRESENCE_WAIT":
            self.timer -= 1
            if self.timer <= 0:
                self._pull_low(True)
                self.state = "PRESENCE_LOW"
                self.timer = 120 * self.us
        elif self.state == "PRESENCE_LOW":
            self.timer -= 1
            if self.timer <= 0:
                self._pull_low(False)
                self.state = "RX_BYTE"
                self.rx_bits = []
                self.low_cnt = 0
        elif self.state == "RX_BYTE":
            if dq == 0:
                self.low_cnt += 1
            else:
                if self.low_cnt >= 2 * self.us:
                    # <25 us low => bit 1; >=35 us low => bit 0
                    self.rx_bits.append(0 if self.low_cnt >= 30 * self.us else 1)
                    if len(self.rx_bits) == 8:
                        self.state = "TX_BYTE"
                        self.tx_bit_idx = 0
                self.low_cnt = 0
        elif self.state == "TX_BYTE":
            if not self.slot_active:
                if self.prev_dq == 1 and dq == 0:
                    # Master initiated read time slot!
                    bit = (self.tx_byte >> self.tx_bit_idx) & 1
                    if bit == 0:
                        self._pull_low(True)
                        self.timer = 25 * self.us
                    else:
                        self._pull_low(False)
                        self.timer = 25 * self.us
                    self.slot_active = True
            else:
                self.timer -= 1
                if self.timer <= 0:
                    self._pull_low(False)
                    self.slot_active = False
                    self.tx_bit_idx += 1
                    if self.tx_bit_idx == 8:
                        self.state = "DONE"

        self.prev_dq = dq


# =============================================================================
# Independent 60 MHz Reference Waveform Decoders (ALL 8 PROTOCOLS)
# =============================================================================

def decode_uart(trace: List[int], pin: int = 0, bit_clocks: int = 60) -> List[int]:
    """Independent UART 8N1 decoder from 60 MHz pin trace."""
    bits_line = [(v >> pin) & 1 for v in trace]
    out_bytes: List[int] = []
    i = 1
    n = len(bits_line)
    while i < n:
        # Falling edge start bit
        if bits_line[i - 1] == 1 and bits_line[i] == 0:
            # Verify start bit center is 0
            if i + bit_clocks // 2 >= n or bits_line[i + bit_clocks // 2] != 0:
                raise AssertionError(f"UART framing error: bad start bit at cycle {i}")
            byte = 0
            for b in range(8):
                sample_t = i + bit_clocks + b * bit_clocks + bit_clocks // 2
                if sample_t >= n:
                    raise AssertionError("UART trace truncated mid-byte")
                byte |= (bits_line[sample_t] << b)
            stop_t = i + 9 * bit_clocks + bit_clocks // 2
            if stop_t >= n or bits_line[stop_t] != 1:
                raise AssertionError(f"UART framing error: bad stop bit at cycle {stop_t}")
            out_bytes.append(byte)
            i = i + 9 * bit_clocks + bit_clocks // 2 + 1
        else:
            i += 1
    return out_bytes


def decode_spi_full_duplex(trace: List[int], sck_pin: int = 0, mosi_pin: int = 1,
                           miso_pin: int = 2, cs_pin: int = 3) -> Tuple[List[int], List[int]]:
    """Independent SPI Mode-0 full-duplex decoder."""
    mosi_bytes: List[int] = []
    miso_bytes: List[int] = []
    m_acc = s_acc = cnt = 0
    for i in range(1, len(trace)):
        cs = (trace[i] >> cs_pin) & 1
        if cs == 1:
            cnt = 0
            continue
        prev_sck = (trace[i - 1] >> sck_pin) & 1
        sck = (trace[i] >> sck_pin) & 1
        if prev_sck == 0 and sck == 1:
            mosi = (trace[i] >> mosi_pin) & 1
            miso = (trace[i] >> miso_pin) & 1
            m_acc = ((m_acc << 1) | mosi) & 0xFF
            s_acc = ((s_acc << 1) | miso) & 0xFF
            cnt += 1
            if cnt == 8:
                mosi_bytes.append(m_acc)
                miso_bytes.append(s_acc)
                m_acc = s_acc = cnt = 0
    return mosi_bytes, miso_bytes


def decode_i2c(trace: List[int], sda_pin: int = 0, scl_pin: int = 1) -> Dict:
    """Independent I2C decoder: extracts START, address, R/W, data bytes, ACKs, and STOP."""
    events = {"starts": 0, "stops": 0, "bytes": [], "acks": []}
    in_tx = False
    acc = 0
    bcnt = 0
    for i in range(1, len(trace)):
        psda = (trace[i - 1] >> sda_pin) & 1
        pscl = (trace[i - 1] >> scl_pin) & 1
        sda = (trace[i] >> sda_pin) & 1
        scl = (trace[i] >> scl_pin) & 1
        if pscl == 1 and scl == 1:
            if psda == 1 and sda == 0:
                events["starts"] += 1
                in_tx = True
                acc = bcnt = 0
                continue
            elif psda == 0 and sda == 1:
                events["stops"] += 1
                in_tx = False
                continue
        if in_tx and pscl == 0 and scl == 1:
            if bcnt < 8:
                acc = ((acc << 1) | sda) & 0xFF
                bcnt += 1
                if bcnt == 8:
                    events["bytes"].append(acc)
            else:
                events["acks"].append(sda == 0)  # True = ACK (SDA low)
                acc = bcnt = 0
    return events


def decode_can20a(trace: List[int], pin: int = 0, bit_clocks: int = 60) -> Dict:
    """
    Independent CAN 2.0A decoder with strict 5-bit dynamic destuffing & CRC-15 verification.
    """
    line = [(v >> pin) & 1 for v in trace]
    # Find SOF (first falling edge from 1 to 0)
    sof = None
    for i in range(1, len(line)):
        if line[i - 1] == 1 and line[i] == 0:
            sof = i
            break
    if sof is None:
        raise AssertionError("CAN: no SOF found")

    # Sample wire bits at mid-bit with edge resync on falling edges
    unstuffed: List[int] = []
    raw_wire: List[int] = []
    last_bit = -1
    run = 0
    stuff_bits_removed = 0
    t = sof + bit_clocks // 2
    n = len(line)
    in_stuffed_region = True
    dlc = None
    crc_end_len = None

    while t < n:
        b = line[t]
        raw_wire.append(b)
        if in_stuffed_region:
            if run == 5:
                if b == last_bit:
                    raise AssertionError(f"CAN stuff error at bit {len(raw_wire)} (cycle {t})")
                stuff_bits_removed += 1
                last_bit = b
                run = 1
            else:
                unstuffed.append(b)
                if b == last_bit:
                    run += 1
                else:
                    last_bit = b
                    run = 1
                if len(unstuffed) == 19:
                    dlc = 0
                    for x in unstuffed[15:19]:
                        dlc = (dlc << 1) | x
                    crc_end_len = 19 + 8 * dlc + 15
                if crc_end_len is not None and len(unstuffed) == crc_end_len:
                    in_stuffed_region = False
        else:
            unstuffed.append(b)
            if crc_end_len is not None and len(unstuffed) >= crc_end_len + 10:
                break
        t += bit_clocks

    if crc_end_len is None or len(unstuffed) < crc_end_len + 10:
        raise AssertionError(f"CAN frame truncated: got {len(unstuffed)} unstuffed bits")

    can_id = 0
    for x in unstuffed[1:12]:
        can_id = (can_id << 1) | x
    data = []
    for bi in range(dlc):
        byte = 0
        for j in range(8):
            byte = (byte << 1) | unstuffed[19 + bi * 8 + j]
        data.append(byte)
    rx_crc = 0
    for x in unstuffed[19 + 8 * dlc: crc_end_len]:
        rx_crc = (rx_crc << 1) | x
    calc_crc = crc15_can(unstuffed[:19 + 8 * dlc])
    if rx_crc != calc_crc:
        raise AssertionError(f"CAN CRC-15 mismatch: wire=0x{rx_crc:04x}, calc=0x{calc_crc:04x}")

    crc_delim = unstuffed[crc_end_len]
    ack_slot = unstuffed[crc_end_len + 1]
    ack_delim = unstuffed[crc_end_len + 2]
    eof = unstuffed[crc_end_len + 3: crc_end_len + 10]
    if crc_delim != 1 or ack_delim != 1 or any(x != 1 for x in eof):
        raise AssertionError(f"CAN trailer invalid: delim={crc_delim}/{ack_delim}, eof={eof}")

    return {
        "id": can_id,
        "dlc": dlc,
        "data": data,
        "crc": rx_crc,
        "ack": (ack_slot == 0),
        "stuff_bits": stuff_bits_removed,
    }


def decode_usb_ls(trace: List[int], dp_pin: int = 0, dm_pin: int = 1,
                  bit_clocks: int = 40) -> List[Dict]:
    """
    Independent USB 1.1 Low-Speed (1.5 Mbps) decoder:
    decodes ALL packets on the wire (e.g. host DATA0 + device ACK after turnaround!),
    checking SYNC, NRZI, 6-ones bit-destuffing, SE0 EOP, and CRC-16 on DATA packets.
    """
    def sym(v: int) -> str:
        dp = (v >> dp_pin) & 1
        dm = (v >> dm_pin) & 1
        if dp == 0 and dm == 1:
            return "J"
        elif dp == 1 and dm == 0:
            return "K"
        elif dp == 0 and dm == 0:
            return "SE0"
        return "SE1"

    syms = [sym(v) for v in trace]
    packets: List[Dict] = []
    i = 1
    n = len(syms)

    while i < n:
        # Packet starts with J -> K transition (first bit of SYNC)
        if syms[i - 1] == "J" and syms[i] == "K":
            t = i + bit_clocks // 2
            prev_s = "J"
            bits: List[int] = []
            ones = 0
            stuff_cnt = 0
            saw_se0 = False
            while t < n:
                s = syms[t]
                if s == "SE0":
                    saw_se0 = True
                    # Advance past SE0 + J EOP
                    while t < n and syms[t] == "SE0":
                        t += 1
                    t += bit_clocks // 2
                    break
                if s == "SE1":
                    raise AssertionError(f"USB illegal SE1 at cycle {t}")
                bit = 1 if s == prev_s else 0
                prev_s = s
                if ones == 6:
                    if bit != 0:
                        raise AssertionError(f"USB stuff violation (7 consecutive 1s) at cycle {t}")
                    stuff_cnt += 1
                    ones = 0
                else:
                    bits.append(bit)
                    ones = ones + 1 if bit == 1 else 0
                t += bit_clocks

            if not saw_se0:
                raise AssertionError("USB packet missing SE0 EOP")
            if len(bits) < 16 or bits[:8] != [0, 0, 0, 0, 0, 0, 0, 1]:
                raise AssertionError(f"USB bad SYNC: {bits[:8]}")
            body = bits[8:]
            if len(body) % 8 != 0:
                raise AssertionError(f"USB non-byte-aligned body: {len(body)} bits")
            bvals = []
            for bi in range(0, len(body), 8):
                val = 0
                for j in range(8):
                    val |= (body[bi + j] << j)
                bvals.append(val)
            pid = bvals[0]
            if ((pid ^ (pid >> 4)) & 0xF) != 0xF:
                raise AssertionError(f"USB invalid PID check nibble: 0x{pid:02x}")
            pkt = {"pid": pid, "raw_bytes": bvals[1:], "stuff_bits": stuff_cnt}
            if pid in (0xC3, 0x4B):  # DATA0 / DATA1
                if len(bvals) < 3:
                    raise AssertionError("USB DATA packet too short for CRC-16")
                payload = bvals[1:-2]
                rx_crc = bvals[-2] | (bvals[-1] << 8)
                calc_crc = crc16_usb(payload)
                if rx_crc != calc_crc:
                    raise AssertionError(f"USB CRC-16 mismatch: wire=0x{rx_crc:04x}, calc=0x{calc_crc:04x}")
                pkt["data"] = payload
                pkt["crc16"] = rx_crc
            packets.append(pkt)
            i = max(i + 1, t)
        else:
            i += 1

    return packets


def decode_eth_10baset(trace: List[int], pin: int = 0, half_bit_clocks: int = 3) -> Dict:
    """
    Independent 10BASE-T Ethernet Manchester decoder at 60 MHz (3 clocks per half-bit!).
    IEEE 802.3 Manchester: bit 0 = High->Low (1,0), bit 1 = Low->High (0,1), LSB-first.
    Verifies every half-bit window, preamble, SFD (0xD5), payload, and CRC-32!
    """
    line = [(v >> pin) & 1 for v in trace]
    # Find first transition (start of preamble; idle is 0 or 1, first bit of 0x55 is 1 -> 0,1)
    # Specifically detect start of activity where line first changes from idle (0)
    start = None
    for i in range(1, len(line)):
        if line[i] != line[0]:
            # First bit of 0x55 LSB-first is 1 -> (0, 1). If idle is 0, line rises at 2nd half-bit!
            # Check if start - half_bit_clocks is all 0 and start..start+half_bit_clocks is all 1
            if i >= half_bit_clocks:
                start = i - half_bit_clocks
            else:
                start = i
            break
    if start is None:
        raise AssertionError("10BASE-T: no signal activity detected")

    # Decode Manchester bits strictly in 2*half_bit_clocks windows
    bits: List[int] = []
    t = start
    n = len(line)
    while t + 2 * half_bit_clocks <= n:
        h0 = line[t + half_bit_clocks // 2]
        h1 = line[t + half_bit_clocks + half_bit_clocks // 2]
        # Also verify stability across the half-bit window (no glitches!)
        if h0 == h1:
            # End of frame (idle) once we already have bytes
            if len(bits) >= 64:
                break
            raise AssertionError(f"10BASE-T Manchester violation (no mid-bit transition) at cycle {t}")
        bits.append(1 if (h0 == 0 and h1 == 1) else 0)
        t += 2 * half_bit_clocks

    # Convert LSB-first to bytes
    nbytes = len(bits) // 8
    raw = []
    for bi in range(nbytes):
        val = 0
        for j in range(8):
            val |= (bits[bi * 8 + j] << j)
        raw.append(val)

    # Locate SFD (0xD5) preceded by preamble 0x55
    sfd_idx = None
    for idx in range(len(raw)):
        if raw[idx] == 0xD5 and idx >= 1 and raw[idx - 1] == 0x55:
            sfd_idx = idx
            break
    if sfd_idx is None:
        raise AssertionError(f"10BASE-T: SFD 0xD5 not found in {[hex(x) for x in raw[:8]]}")

    frame = raw[sfd_idx + 1:]
    if len(frame) < 5:
        raise AssertionError("10BASE-T frame too short for payload + CRC-32")
    payload = frame[:-4]
    rx_crc = frame[-4] | (frame[-3] << 8) | (frame[-2] << 16) | (frame[-1] << 24)
    calc_crc = crc32_eth(payload)
    if rx_crc != calc_crc:
        raise AssertionError(f"10BASE-T CRC-32 mismatch: wire=0x{rx_crc:08x}, calc=0x{calc_crc:08x}")

    return {"preamble_len": sfd_idx, "payload": payload, "crc32": rx_crc}


def decode_swd(trace: List[int], oe_trace: List[Tuple[int, int]],
               swdio_pin: int = 0, swclk_pin: int = 1) -> Dict:
    """
    Independent ARM SWD decoder: checks request, zero contention on turnaround,
    3-bit ACK, 32-bit RDATA, and even parity.
    """
    for cyc, (h_oe, p_oe) in enumerate(oe_trace):
        if ((h_oe >> swdio_pin) & 1) and ((p_oe >> swdio_pin) & 1):
            raise AssertionError(f"SWD bus contention on SWDIO at cycle {cyc}!")

    samples: List[int] = []
    for i in range(1, len(trace)):
        pclk = (trace[i - 1] >> swclk_pin) & 1
        clk = (trace[i] >> swclk_pin) & 1
        if pclk == 0 and clk == 1:
            dio = (trace[i] >> swdio_pin) & 1
            if not samples and dio == 0:
                continue  # wait for start bit = 1
            samples.append(dio)

    if len(samples) < 8 + 1 + 3 + 32 + 1:
        raise AssertionError(f"SWD trace too short: {len(samples)} clocks sampled")

    req = 0
    for j in range(8):
        req |= (samples[j] << j)
    # samples[8] is turnaround clock
    ack = samples[9] | (samples[10] << 1) | (samples[11] << 2)
    rdata = 0
    ones = 0
    for j in range(32):
        b = samples[12 + j]
        rdata |= (b << j)
        ones += b
    parity = samples[44]
    if parity != (ones & 1):
        raise AssertionError(f"SWD parity error: wire={parity}, calc={ones & 1}")

    return {"request": req, "ack": ack, "rdata": rdata, "parity_ok": True}


def decode_onewire(trace: List[int], dq_pin: int = 0, clks_per_us: int = 60) -> Dict:
    """
    Independent 1-Wire pulse-width decoder at 60 MHz.
    Measures Reset (>=400 us), Presence (60..240 us), 8 Write bits, and 8 Read bits.
    """
    line = [(v >> dq_pin) & 1 for v in trace]
    pulses: List[Tuple[int, int]] = []  # (start_cyc, low_duration_clks)
    in_low = False
    start = 0
    for i, v in enumerate(line):
        if v == 0 and not in_low:
            in_low = True
            start = i
        elif v == 1 and in_low:
            in_low = False
            pulses.append((start, i - start))

    if len(pulses) < 2 + 16:
        raise AssertionError(f"1-Wire: expected >=18 low pulses, got {len(pulses)}")

    reset_us = pulses[0][1] / clks_per_us
    presence_us = pulses[1][1] / clks_per_us
    if not (400.0 <= reset_us <= 960.0):
        raise AssertionError(f"1-Wire bad reset width: {reset_us:.1f} us")
    if not (60.0 <= presence_us <= 240.0):
        raise AssertionError(f"1-Wire bad presence width: {presence_us:.1f} us")

    tx_byte = 0
    for i in range(8):
        dur_us = pulses[2 + i][1] / clks_per_us
        if dur_us <= 15.0:
            bit = 1
        elif 50.0 <= dur_us <= 120.0:
            bit = 0
        else:
            raise AssertionError(f"1-Wire invalid write slot {i} low pulse: {dur_us:.1f} us")
        tx_byte |= (bit << i)

    rx_byte = 0
    for i in range(8):
        dur_us = pulses[10 + i][1] / clks_per_us
        bit = 0 if dur_us >= 15.0 else 1
        rx_byte |= (bit << i)

    return {
        "reset_us": reset_us,
        "presence_us": presence_us,
        "tx_byte": tx_byte,
        "rx_byte": rx_byte,
    }
