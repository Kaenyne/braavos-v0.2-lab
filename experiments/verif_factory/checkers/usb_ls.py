"""Independent wire-level USB 1.1 Low-Speed protocol checker & decoder.

Watches differential D+/D- (Low-Speed: idle J = D- high / D+ low, K = D+ high / D- low,
SE0 = both low, SE1 = both high). Decodes SYNC (`00000001` NRZI -> KJKJKJKK), performs
NRZI decoding + 6-ones bit-destuffing, validates PID check nibble, verifies CRC-5 (tokens)
and CRC-16 (data packets), and checks EOP (2 bit-times SE0 followed by J).

Rule IDs:
  B0  D+ or D- undefined (X/Z).
  B1  Illegal SE1 bus state (D+=1, D-=1).
  B2  Bit-stuffing error: 7 consecutive 1s without stuffed 0.
  B3  NRZI pulse-width violation (not a valid multiple of `bit_cycles` within `timing_tol` —
      directly catches BRAAVOS v0.1's 50%-width stuff pulses).
  B4  Invalid PID check nibble (pid[7:4] != (~pid[3:0] & 0xF)).
  B5  CRC-5 (token) or CRC-16 (data) mismatch.
  B6  Malformed EOP or truncated packet.
"""

from dataclasses import dataclass, field
from typing import Any, List, Mapping, Optional, Tuple

from checkers.common import Checker, norm

USB_PID_NAMES = {
    0x1: "OUT", 0x9: "IN", 0x5: "SOF", 0xD: "SETUP",
    0x3: "DATA0", 0xB: "DATA1",
    0x2: "ACK", 0xA: "NAK", 0xE: "STALL",
}
TOKEN_PIDS = {0x1, 0x9, 0x5, 0xD}
DATA_PIDS = {0x3, 0xB}
HANDSHAKE_PIDS = {0x2, 0xA, 0xE}


def usb_crc5(bits_lsb: List[int]) -> int:
    """USB 1.1 CRC-5 over 11-bit token payload (LSB-first), poly 0x05 (reflected 0x14), init 0x1F, xorout 0x1F."""
    reg = 0x1F
    for b in bits_lsb:
        fb = (reg ^ b) & 1
        reg >>= 1
        if fb:
            reg ^= 0x14
    return (~reg) & 0x1F


def usb_crc16(bits_lsb: List[int]) -> int:
    """USB 1.1 CRC-16 over data payload (LSB-first), poly 0x8005 (reflected 0xA001), init 0xFFFF, xorout 0xFFFF."""
    reg = 0xFFFF
    for b in bits_lsb:
        fb = (reg ^ b) & 1
        reg >>= 1
        if fb:
            reg ^= 0xA001
    return (~reg) & 0xFFFF


def usb_ls_encode_packet(pid4: int, payload_bytes: bytes = b"") -> List[Tuple[int, int]]:
    """Encode a spec-compliant USB 1.1 LS packet into per-bit (dp, dm) pairs.

    In Low-Speed USB: J = (dp=0, dm=1), K = (dp=1, dm=0), SE0 = (0, 0).
    """
    pid_byte = (pid4 & 0xF) | (((~pid4) & 0xF) << 4)
    raw_bits = [0, 0, 0, 0, 0, 0, 0, 1]  # SYNC (LSB-first 0x80)
    raw_bits += [(pid_byte >> i) & 1 for i in range(8)]
    if pid4 in TOKEN_PIDS:
        # payload_bytes holds 11-bit (addr[6:0] | endp[3:0]<<7) packed into 2 little-endian bytes
        val11 = int.from_bytes(payload_bytes[:2], "little") & 0x7FF
        tbits = [(val11 >> i) & 1 for i in range(11)]
        crc = usb_crc5(tbits)
        raw_bits += tbits + [(crc >> i) & 1 for i in range(5)]
    elif pid4 in DATA_PIDS:
        dbits = [(byte >> i) & 1 for byte in payload_bytes for i in range(8)]
        crc = usb_crc16(dbits)
        raw_bits += dbits + [(crc >> i) & 1 for i in range(16)]

    # 6-ones bit stuffing (applies after SYNC)
    stuffed = raw_bits[:8]
    ones = 0
    for b in raw_bits[8:]:
        stuffed.append(b)
        if b == 1:
            ones += 1
            if ones == 6:
                stuffed.append(0)
                ones = 0
        else:
            ones = 0

    # NRZI encode starting from idle J: 0 -> toggle, 1 -> hold
    state = "J"
    syms: List[Tuple[int, int]] = []
    for b in stuffed:
        if b == 0:
            state = "K" if state == "J" else "J"
        syms.append((0, 1) if state == "J" else (1, 0))
    # EOP: 2 bit times SE0 + 1 bit time J
    syms += [(0, 0), (0, 0), (0, 1)]
    return syms


@dataclass
class UsbLsPins:
    dp: str = "dp"
    dm: str = "dm"


@dataclass
class UsbLsConfig:
    bit_cycles: int = 16
    timing_tol: int = 2
    low_speed: bool = True  # True: J=(0,1), K=(1,0); False (FS): J=(1,0), K=(0,1)


@dataclass
class UsbLsPacket:
    start_cycle: int
    end_cycle: int
    pid: int
    pid_name: str
    payload: List[int]
    crc_ok: bool
    eop_ok: bool
    stuff_bits: int = 0
    pulse_widths: List[int] = field(default_factory=list)


class UsbLsChecker(Checker):
    name = "usb_ls"

    def __init__(self, cfg: Optional[UsbLsConfig] = None,
                 pins: Optional[UsbLsPins] = None) -> None:
        super().__init__()
        self.cfg = cfg or UsbLsConfig()
        self.pins = pins or UsbLsPins()
        self._prev_sym: Optional[str] = None
        self._x_reported = False
        self._last_cycle = 0

        self._state = "IDLE"     # IDLE -> DATA -> EOP_SE0
        self._start_cycle = 0
        self._edge_start = 0
        self._next_sample = 0
        self._se0_start = 0
        self._nrzi_prev = "J"
        self._raw_bits: List[int] = []
        self._pulse_widths: List[int] = []

    def _classify(self, dp: int, dm: int) -> str:
        if dp == 0 and dm == 0:
            return "SE0"
        if dp == 1 and dm == 1:
            return "SE1"
        if self.cfg.low_speed:
            return "J" if (dp == 0 and dm == 1) else "K"
        return "J" if (dp == 1 and dm == 0) else "K"

    def _check_pulse(self, cycle: int, width: int) -> None:
        self._pulse_widths.append(width)
        bc = self.cfg.bit_cycles
        rem = width % bc
        dist = min(rem, bc - rem)
        if width < bc - self.cfg.timing_tol or dist > self.cfg.timing_tol:
            self.report(
                "B3", cycle,
                f"USB NRZI pulse width {width} cycles not a multiple of bit_cycles={bc} "
                f"(tol +/-{self.cfg.timing_tol})"
            )

    def _decode_packet(self, end_cycle: int, eop_ok: bool) -> None:
        bits = self._raw_bits
        # Find SYNC pattern (at least 3 alternating 0s ending with '1' = KJKJ..KK)
        sync_end = None
        for i in range(len(bits)):
            if bits[i] == 1:
                if i >= 3 and all(b == 0 for b in bits[:i]):
                    sync_end = i + 1
                break
        if sync_end is None:
            self.report("B6", end_cycle, f"USB missing/invalid SYNC in {bits[:12]}")
            return

        # Destuff 6-ones after SYNC
        body = bits[sync_end:]
        destuffed: List[int] = []
        ones = 0
        stuff_bits = 0
        expect_stuff = False
        for idx, b in enumerate(body):
            if expect_stuff:
                if b != 0:
                    self.report("B2", end_cycle, f"USB bit-stuffing error: 7 consecutive 1s at body bit {idx}")
                    return
                stuff_bits += 1
                ones = 0
                expect_stuff = False
                continue
            destuffed.append(b)
            if b == 1:
                ones += 1
                if ones == 6:
                    expect_stuff = True
            else:
                ones = 0

        if len(destuffed) < 8:
            self.report("B6", end_cycle, f"USB packet too short ({len(destuffed)} bits after SYNC)")
            return

        pid_byte = sum((destuffed[i] << i) for i in range(8))
        pid_lo = pid_byte & 0xF
        pid_hi = (pid_byte >> 4) & 0xF
        if pid_hi != ((~pid_lo) & 0xF):
            self.report("B4", end_cycle, f"USB invalid PID check nibble: byte {pid_byte:#04x}")

        rest = destuffed[8:]
        crc_ok = True
        payload: List[int] = []
        if pid_lo in TOKEN_PIDS:
            if len(rest) != 16:
                self.report("B6", end_cycle, f"USB token packet length {len(rest)} != 16 bits")
                crc_ok = False
            else:
                rx_crc = sum((rest[11 + i] << i) for i in range(5))
                calc = usb_crc5(rest[:11])
                crc_ok = (rx_crc == calc)
                if not crc_ok:
                    self.report("B5", end_cycle, f"USB CRC-5 mismatch: got {rx_crc:#04x}, expected {calc:#04x}")
                val11 = sum((rest[i] << i) for i in range(11))
                payload = [val11 & 0x7F, (val11 >> 7) & 0xF]  # [addr, endp]
        elif pid_lo in DATA_PIDS:
            if len(rest) < 16 or (len(rest) - 16) % 8 != 0:
                self.report("B6", end_cycle, f"USB data packet length {len(rest)} not 8*N+16")
                crc_ok = False
            else:
                dbits = rest[:-16]
                rx_crc = sum((rest[-16 + i] << i) for i in range(16))
                calc = usb_crc16(dbits)
                crc_ok = (rx_crc == calc)
                if not crc_ok:
                    self.report("B5", end_cycle, f"USB CRC-16 mismatch: got {rx_crc:#06x}, expected {calc:#06x}")
                for i in range(0, len(dbits), 8):
                    payload.append(sum((dbits[i + j] << j) for j in range(8)))
        elif pid_lo in HANDSHAKE_PIDS:
            if len(rest) != 0:
                self.report("B6", end_cycle, f"USB handshake packet has {len(rest)} trailing bits")

        self.transactions.append(UsbLsPacket(
            start_cycle=self._start_cycle,
            end_cycle=end_cycle,
            pid=pid_lo,
            pid_name=USB_PID_NAMES.get(pid_lo, f"PID_{pid_lo:#x}"),
            payload=payload,
            crc_ok=crc_ok,
            eop_ok=eop_ok,
            stuff_bits=stuff_bits,
            pulse_widths=list(self._pulse_widths),
        ))

    def feed(self, cycle: int, pins: Mapping[str, Any]) -> None:
        self._last_cycle = cycle
        raw_dp = pins.get(self.pins.dp)
        raw_dm = pins.get(self.pins.dm)
        dp, dm = norm(raw_dp), norm(raw_dm)
        if dp is None or dm is None:
            if not self._x_reported:
                self.report("B0", cycle, f"USB D+/D- undefined ({raw_dp!r}, {raw_dm!r})")
                self._x_reported = True
            self._prev_sym = None
            return
        self._x_reported = False

        sym = self._classify(dp, dm)
        if sym == "SE1":
            self.report("B1", cycle, "USB illegal SE1 state (D+=1, D-=1)")

        if self._state == "IDLE":
            if self._prev_sym == "J" and sym == "K":
                self._state = "DATA"
                self._start_cycle = cycle
                self._edge_start = cycle
                self._next_sample = cycle + self.cfg.bit_cycles // 2
                self._nrzi_prev = "J"
                self._raw_bits = []
                self._pulse_widths = []
        elif self._state == "DATA":
            if sym == "SE0":
                width = cycle - self._edge_start
                self._check_pulse(cycle, width)
                self._state = "EOP_SE0"
                self._se0_start = cycle
            else:
                if self._prev_sym is not None and sym != self._prev_sym:
                    width = cycle - self._edge_start
                    self._check_pulse(cycle, width)
                    self._edge_start = cycle
                    self._next_sample = cycle + self.cfg.bit_cycles // 2
                if cycle == self._next_sample:
                    bit = 1 if sym == self._nrzi_prev else 0
                    self._nrzi_prev = sym
                    self._raw_bits.append(bit)
                    self._next_sample = cycle + self.cfg.bit_cycles
        elif self._state == "EOP_SE0":
            if sym != "SE0":
                se0_dur = cycle - self._se0_start
                expected_se0 = 2 * self.cfg.bit_cycles
                eop_ok = (sym == "J") and (abs(se0_dur - expected_se0) <= self.cfg.timing_tol * 2)
                if not eop_ok:
                    self.report(
                        "B6", cycle,
                        f"USB malformed EOP: SE0 duration {se0_dur} clks (expected ~{expected_se0}), exit sym={sym}"
                    )
                self._decode_packet(cycle, eop_ok)
                self._state = "IDLE"

        self._prev_sym = sym

    def finish(self) -> None:
        if self._state != "IDLE":
            self.report("B6", self._last_cycle, f"USB trace ended mid-packet in state {self._state}")
