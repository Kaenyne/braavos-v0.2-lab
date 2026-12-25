"""Independent wire-level CAN 2.0A (Standard 11-bit) protocol checker & decoder.

Monitors a single dominant-0 / recessive-1 CAN bus wire (`can_tx` or resolved `can_bus`),
checks pulse widths (catching bit-stuffing timing bugs like BRAAVOS v0.1's 50%/33%
shortened stuff bits), performs dynamic 5-bit destuffing from SOF through CRC,
verifies CRC-15/CAN (poly 0x4599), fixed delimiters, ACK slot, and 7-bit EOF.

Rule IDs:
  C0  Bus line undefined (X/Z).
  C1  Bit-stuffing error: 6 consecutive identical bits in stuffed region (SOF..CRC).
  C2  Bit/pulse timing violation: run pulse width not a valid multiple of `bit_cycles`
      within `timing_tol` (directly detects shortened stuff bits!).
  C3  CRC-15/CAN mismatch (poly 0x4599, init 0, MSB-first).
  C4  Fixed-form delimiter violation (CRC delim, ACK delim, or 7-bit EOF != 1).
  C5  Invalid DLC (>8) or truncated frame at end of trace.
"""

from dataclasses import dataclass, field
from typing import Any, List, Mapping, Optional

from checkers.common import Checker, norm


def can_crc15(bits: List[int]) -> int:
    """ISO 11898-1 CRC-15/CAN (poly 0x4599, init 0, MSB-first)."""
    crc = 0
    for b in bits:
        nxt = ((crc >> 14) & 1) ^ (b & 1)
        crc = ((crc << 1) & 0x7FFF)
        if nxt:
            crc ^= 0x4599
    return crc


def can20a_encode_frame(arb_id: int, data: bytes, rtr: int = 0, ack: int = 0) -> List[int]:
    """Encode a spec-compliant CAN 2.0A bitstream (with 5-bit stuffing + delimiters + EOF)."""
    dlc = len(data)
    raw = [0]  # SOF (dominant)
    raw += [(arb_id >> i) & 1 for i in range(10, -1, -1)]
    raw += [rtr & 1, 0, 0]  # RTR, IDE=0, r0=0
    raw += [(dlc >> i) & 1 for i in range(3, -1, -1)]
    if not rtr:
        for byte in data:
            raw += [(byte >> i) & 1 for i in range(7, -1, -1)]
    crc = can_crc15(raw)
    raw += [(crc >> i) & 1 for i in range(14, -1, -1)]

    # Dynamic 5-bit stuffing across SOF..CRC
    stuffed: List[int] = []
    run_val = -1
    run_len = 0
    for b in raw:
        stuffed.append(b)
        if b == run_val:
            run_len += 1
        else:
            run_val = b
            run_len = 1
        if run_len == 5:
            sb = 1 - b
            stuffed.append(sb)
            run_val = sb
            run_len = 1

    # Fixed form (unstuffed): CRC delim (1), ACK slot, ACK delim (1), 7-bit EOF (1111111)
    stuffed += [1, ack & 1, 1] + [1] * 7
    return stuffed


@dataclass
class Can20aPins:
    bus: str = "can"


@dataclass
class Can20aConfig:
    bit_cycles: int = 16
    timing_tol: int = 2
    require_ack: bool = False


@dataclass
class Can20aFrame:
    start_cycle: int
    end_cycle: int
    arb_id: int
    rtr: int
    ide: int
    dlc: int
    data: List[int]
    crc_rx: int
    crc_calc: int
    crc_ok: bool
    ack: bool
    stuff_bits: int = 0
    pulse_widths: List[int] = field(default_factory=list)


class Can20aChecker(Checker):
    name = "can20a"

    def __init__(self, cfg: Optional[Can20aConfig] = None,
                 pins: Optional[Can20aPins] = None) -> None:
        super().__init__()
        self.cfg = cfg or Can20aConfig()
        self.pins = pins or Can20aPins()
        self._prev: Optional[int] = None
        self._x_reported = False
        self._last_cycle = 0

        # Active frame state
        self._active = False
        self._start_cycle = 0
        self._next_sample = 0
        self._edge_start = 0
        self._pulse_widths: List[int] = []

        # Bit-level destuff & parser state
        self._phase = "STUFFED"   # STUFFED -> DELIM -> EOF
        self._run_val = -1
        self._run_len = 0
        self._stuff_bits = 0
        self._unstuffed: List[int] = []
        self._expected_unstuffed: Optional[int] = None
        self._delim_bits: List[int] = []
        self._eof_bits: List[int] = []

    def _reset_frame(self) -> None:
        self._active = False
        self._phase = "STUFFED"
        self._run_val = -1
        self._run_len = 0
        self._stuff_bits = 0
        self._unstuffed = []
        self._expected_unstuffed = None
        self._delim_bits = []
        self._eof_bits = []
        self._pulse_widths = []

    def _check_pulse_width(self, cycle: int, width: int) -> None:
        self._pulse_widths.append(width)
        bc = self.cfg.bit_cycles
        rem = width % bc
        dist = min(rem, bc - rem)
        if width < bc - self.cfg.timing_tol or dist > self.cfg.timing_tol:
            self.report(
                "C2", cycle,
                f"CAN pulse width {width} cycles is not a multiple of bit_cycles={bc} "
                f"(tol +/-{self.cfg.timing_tol})"
            )

    def _bits_to_int(self, bits: List[int]) -> int:
        v = 0
        for b in bits:
            v = (v << 1) | b
        return v

    def _process_bit(self, cycle: int, lvl: int) -> None:
        if self._phase == "STUFFED":
            # Expect stuff bit if run_len == 5
            if self._run_len == 5:
                if lvl == self._run_val:
                    self.report("C1", cycle, f"CAN bit-stuffing error: 6 consecutive {lvl}s")
                    self._reset_frame()
                    return
                self._stuff_bits += 1
                self._run_val = lvl
                self._run_len = 1
                return

            # Normal bit in stuffed region
            if lvl == self._run_val:
                self._run_len += 1
            else:
                self._run_val = lvl
                self._run_len = 1
            self._unstuffed.append(lvl)

            # Once we have SOF(1)+ID(11)+RTR(1)+IDE(1)+r0(1)+DLC(4) = 19 bits, compute frame length
            if len(self._unstuffed) == 19:
                rtr = self._unstuffed[12]
                dlc = self._bits_to_int(self._unstuffed[15:19])
                if dlc > 8:
                    self.report("C5", cycle, f"CAN 2.0A invalid DLC={dlc} (>8)")
                    dlc = 8
                data_bits = 0 if rtr else (8 * dlc)
                self._expected_unstuffed = 19 + data_bits + 15  # through CRC-15

            if self._expected_unstuffed is not None and len(self._unstuffed) == self._expected_unstuffed:
                self._phase = "DELIM"

        elif self._phase == "DELIM":
            self._delim_bits.append(lvl)
            if len(self._delim_bits) == 3:
                crc_delim, ack_slot, ack_delim = self._delim_bits
                if crc_delim != 1:
                    self.report("C4", cycle, "CAN CRC delimiter is dominant (0), expected recessive (1)")
                if ack_delim != 1:
                    self.report("C4", cycle, "CAN ACK delimiter is dominant (0), expected recessive (1)")
                if self.cfg.require_ack and ack_slot != 0:
                    self.report("C4", cycle, "CAN ACK slot was not driven dominant (0)")
                self._phase = "EOF"

        elif self._phase == "EOF":
            self._eof_bits.append(lvl)
            if lvl != 1:
                self.report("C4", cycle, f"CAN EOF bit {len(self._eof_bits)-1} is dominant (0), expected 1")
            if len(self._eof_bits) == 7:
                # Complete frame!
                arb_id = self._bits_to_int(self._unstuffed[1:12])
                rtr = self._unstuffed[12]
                ide = self._unstuffed[13]
                dlc = self._bits_to_int(self._unstuffed[15:19])
                data_end = 19 + (0 if rtr else min(dlc, 8) * 8)
                data = [
                    self._bits_to_int(self._unstuffed[i:i + 8])
                    for i in range(19, data_end, 8)
                ]
                crc_rx = self._bits_to_int(self._unstuffed[data_end:data_end + 15])
                crc_calc = can_crc15(self._unstuffed[:data_end])
                crc_ok = (crc_rx == crc_calc)
                if not crc_ok:
                    self.report("C3", cycle, f"CAN CRC-15 mismatch: got {crc_rx:#06x}, expected {crc_calc:#06x}")
                self.transactions.append(Can20aFrame(
                    start_cycle=self._start_cycle,
                    end_cycle=cycle,
                    arb_id=arb_id,
                    rtr=rtr,
                    ide=ide,
                    dlc=dlc,
                    data=data,
                    crc_rx=crc_rx,
                    crc_calc=crc_calc,
                    crc_ok=crc_ok,
                    ack=(self._delim_bits[1] == 0),
                    stuff_bits=self._stuff_bits,
                    pulse_widths=list(self._pulse_widths),
                ))
                self._reset_frame()

    def feed(self, cycle: int, pins: Mapping[str, Any]) -> None:
        self._last_cycle = cycle
        raw = pins.get(self.pins.bus)
        lvl = norm(raw)
        if lvl is None:
            if not self._x_reported:
                self.report("C0", cycle, f"CAN bus {self.pins.bus!r} is undefined ({raw!r})")
                self._x_reported = True
            self._prev = None
            return
        self._x_reported = False

        if not self._active:
            if self._prev == 1 and lvl == 0:
                self._active = True
                self._start_cycle = cycle
                self._edge_start = cycle
                self._next_sample = cycle + self.cfg.bit_cycles // 2
                self._phase = "STUFFED"
                self._run_val = -1
                self._run_len = 0
                self._stuff_bits = 0
                self._unstuffed = []
                self._expected_unstuffed = None
                self._delim_bits = []
                self._eof_bits = []
                self._pulse_widths = []
        else:
            if self._prev is not None and lvl != self._prev:
                width = cycle - self._edge_start
                self._check_pulse_width(cycle, width)
                self._edge_start = cycle
                # Hard/soft resync to edge when in stuffed phase (standard CAN phase tracking)
                if self._phase == "STUFFED":
                    self._next_sample = cycle + self.cfg.bit_cycles // 2

            if cycle == self._next_sample:
                self._next_sample = cycle + self.cfg.bit_cycles
                self._process_bit(cycle, lvl)

        self._prev = lvl

    def finish(self) -> None:
        if self._active:
            self.report("C5", self._last_cycle, f"CAN frame truncated at end of trace (phase={self._phase}, bits={len(self._unstuffed)})")
