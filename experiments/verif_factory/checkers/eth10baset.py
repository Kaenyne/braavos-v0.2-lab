"""Independent wire-level 10BASE-T Ethernet Manchester checker & decoder.

Supports single-ended (`td_p`) or differential (`td_p` + `td_n`) waveforms.
IEEE 802.3 Manchester convention (default `thomas=False`):
  - bit 0: HIGH in first half, LOW in second half (falling mid-bit transition)
  - bit 1: LOW in first half, HIGH in second half (rising mid-bit transition)
Thomas Manchester (`thomas=True`): inverted polarity.

Rule IDs:
  E0  Signal undefined (X/Z).
  E1  Differential pair common-mode violation (`td_p == td_n` during active symbol —
      directly catches BRAAVOS v0.1's Phase-0 differential bug!).
  E2  Missing Manchester mid-bit transition (invalid `00` or `11` half-bit pair).
  E3  Half-bit timing / duty-cycle symmetry violation (pulse width outside
      `half_bit_cycles +/- timing_tol` or `2*half_bit_cycles +/- timing_tol` —
      directly catches BRAAVOS v0.1's 33%/67% duty skew!).
  E4  Missing or invalid preamble/SFD (`0xD5`) when `check_sfd=True`.
  E5  Ethernet CRC-32 FCS mismatch when `check_fcs=True`.
  E6  Missing TP_IDL / idle termination at end of trace.
"""

from dataclasses import dataclass, field
from typing import Any, List, Mapping, Optional, Tuple
import zlib

from checkers.common import Checker, norm


def eth10baset_encode(data_bytes: bytes, include_preamble: bool = True,
                      include_fcs: bool = True, thomas: bool = False) -> List[Tuple[int, int]]:
    """Encode an Ethernet frame into per-half-bit (td_p, td_n) pairs (LSB-first per byte)."""
    stream = bytearray()
    if include_preamble:
        stream.extend(b"\x55" * 7 + b"\xD5")
    stream.extend(data_bytes)
    if include_fcs:
        fcs = zlib.crc32(data_bytes) & 0xFFFFFFFF
        stream.extend(fcs.to_bytes(4, "little"))

    halves: List[Tuple[int, int]] = []
    for byte in stream:
        for i in range(8):
            b = (byte >> i) & 1
            first = b if thomas else (1 - b)
            second = 1 - first
            halves.append((first, 1 - first))
            halves.append((second, 1 - second))
    return halves


@dataclass
class Eth10BaseTPins:
    td_p: str = "td_p"
    td_n: Optional[str] = "td_n"   # None for single-ended checking


@dataclass
class Eth10BaseTConfig:
    half_bit_cycles: int = 3       # 3 clks @ 60 MHz = 50 ns half-bit = 10 Mbps
    timing_tol: int = 0            # allowed half-bit timing tolerance in cycles
    thomas: bool = False           # False = IEEE 802.3 (0=HL, 1=LH), True = Thomas
    idle_tp_idl_cycles: int = 12   # flat period declaring end-of-frame (TP_IDL)
    check_sfd: bool = False        # enforce 0x55..0xD5 SFD
    check_fcs: bool = False        # enforce trailing 32-bit Ethernet FCS
    require_idle_end: bool = True


@dataclass
class Eth10BaseTFrame:
    start_cycle: int
    end_cycle: int
    raw_bits: List[int]
    payload: List[int]
    sfd_found: bool
    fcs_ok: Optional[bool]
    min_pulse_cycles: int
    max_pulse_cycles: int
    diff_violations: int = 0
    pulse_widths: List[int] = field(default_factory=list)


class Eth10BaseTChecker(Checker):
    name = "eth10baset"

    def __init__(self, cfg: Optional[Eth10BaseTConfig] = None,
                 pins: Optional[Eth10BaseTPins] = None) -> None:
        super().__init__()
        self.cfg = cfg or Eth10BaseTConfig()
        self.pins = pins or Eth10BaseTPins()
        self._prev_p: Optional[int] = None
        self._x_reported = False
        self._last_cycle = 0

        self._active = False
        self._start_cycle = 0
        self._edge_cycle = 0
        self._next_sample = 0
        self._half_idx = 0
        self._s0 = 0
        self._half_samples: List[int] = []
        self._pulse_widths: List[int] = []
        self._diff_violations = 0

    def _decode_halves(self, end_cycle: int) -> List[int]:
        hs = self._half_samples
        if len(hs) < 2:
            return []
        # Find phase offset (0 or 1) that minimizes mid-bit violations; a real 2*hb pulse
        # uniquely pins the bit boundary (the two identical halves belong to adjacent bits).
        best_off = 0
        best_errs = None
        for off in (0, 1):
            errs = 0
            for i in range(off, len(hs) - 1, 2):
                if hs[i] == hs[i + 1]:
                    errs += 1
            if best_errs is None or errs < best_errs:
                best_errs = errs
                best_off = off
        bits: List[int] = []
        for i in range(best_off, len(hs) - 1, 2):
            s0, s1 = hs[i], hs[i + 1]
            if s0 == s1:
                self.report(
                    "E2", self._start_cycle + i * self.cfg.half_bit_cycles,
                    f"10BASE-T Manchester violation: no mid-bit transition ({s0}->{s1}) at half-bit {i}"
                )
            else:
                bits.append(s0 if self.cfg.thomas else s1)
        return bits

    def _finish_frame(self, end_cycle: int) -> None:
        if not self._active:
            return
        bits = self._decode_halves(end_cycle)
        sfd_found = False
        payload_bits = bits

        if self.cfg.check_sfd:
            # Look for 0xD5 (LSB-first: 10101011) after alternating preamble
            target = [1, 0, 1, 0, 1, 0, 1, 1]
            for i in range(0, len(bits) - 7):
                if bits[i:i + 8] == target and i >= 8:
                    sfd_found = True
                    payload_bits = bits[i + 8:]
                    break
            if not sfd_found:
                self.report("E4", end_cycle, "10BASE-T missing SFD (0xD5) in frame")

        nbytes = len(payload_bits) // 8
        all_bytes = [
            sum((payload_bits[8 * b + j] << j) for j in range(8))
            for b in range(nbytes)
        ]

        fcs_ok: Optional[bool] = None
        payload = all_bytes
        if self.cfg.check_fcs:
            if len(all_bytes) < 4:
                fcs_ok = False
                self.report("E5", end_cycle, f"10BASE-T frame too short for FCS ({len(all_bytes)} bytes)")
            else:
                body = bytes(all_bytes[:-4])
                rx_fcs = int.from_bytes(bytes(all_bytes[-4:]), "little")
                calc_fcs = zlib.crc32(body) & 0xFFFFFFFF
                fcs_ok = (rx_fcs == calc_fcs)
                payload = list(body)
                if not fcs_ok:
                    self.report("E5", end_cycle, f"10BASE-T CRC-32 FCS mismatch: got {rx_fcs:#010x}, expected {calc_fcs:#010x}")

        self.transactions.append(Eth10BaseTFrame(
            start_cycle=self._start_cycle,
            end_cycle=end_cycle,
            raw_bits=list(bits),
            payload=payload,
            sfd_found=sfd_found,
            fcs_ok=fcs_ok,
            min_pulse_cycles=min(self._pulse_widths) if self._pulse_widths else 0,
            max_pulse_cycles=max(self._pulse_widths) if self._pulse_widths else 0,
            diff_violations=self._diff_violations,
            pulse_widths=list(self._pulse_widths),
        ))
        self._active = False
        self._half_samples = []
        self._pulse_widths = []
        self._diff_violations = 0

    def feed(self, cycle: int, pins: Mapping[str, Any]) -> None:
        self._last_cycle = cycle
        raw_p = pins.get(self.pins.td_p)
        p = norm(raw_p)
        n: Optional[int] = None
        if self.pins.td_n is not None and self.pins.td_n in pins:
            raw_n = pins.get(self.pins.td_n)
            n = norm(raw_n)
            if n is None:
                if not self._x_reported:
                    self.report("E0", cycle, f"10BASE-T {self.pins.td_n!r} undefined ({raw_n!r})")
                    self._x_reported = True
                return
        if p is None:
            if not self._x_reported:
                self.report("E0", cycle, f"10BASE-T {self.pins.td_p!r} undefined ({raw_p!r})")
                self._x_reported = True
            self._prev_p = None
            return
        self._x_reported = False

        hb = self.cfg.half_bit_cycles
        tol = self.cfg.timing_tol

        if not self._active:
            if self._prev_p is not None and p != self._prev_p:
                self._active = True
                self._start_cycle = cycle
                self._edge_cycle = cycle
                self._next_sample = cycle + hb // 2
                self._half_samples = []
                self._pulse_widths = []
                self._diff_violations = 0
        else:
            # Check differential complement on every active cycle
            if n is not None and p == n:
                self._diff_violations += 1
                if self._diff_violations <= 8:
                    self.report("E1", cycle, f"10BASE-T differential violation: td_p==td_n=={p}")

            if self._prev_p is not None and p != self._prev_p:
                w = cycle - self._edge_cycle
                self._pulse_widths.append(w)
                self._edge_cycle = cycle
                ok_1h = abs(w - hb) <= tol
                ok_2h = abs(w - 2 * hb) <= tol
                if not (ok_1h or ok_2h):
                    self.report(
                        "E3", cycle,
                        f"10BASE-T half-bit timing/duty violation: pulse={w} clks "
                        f"(expected {hb} or {2*hb} +/-{tol})"
                    )
            elif (cycle - self._edge_cycle) >= self.cfg.idle_tp_idl_cycles:
                # Trim samples taken during the TP_IDL flat tail
                tail_halves = (cycle - self._edge_cycle) // hb
                if tail_halves > 1 and len(self._half_samples) > tail_halves - 1:
                    self._half_samples = self._half_samples[:-(tail_halves - 1)]
                self._finish_frame(self._edge_cycle)
                self._prev_p = p
                return

            if cycle == self._next_sample:
                self._half_samples.append(p)
                self._next_sample = cycle + hb

        self._prev_p = p

    def finish(self) -> None:
        if self._active:
            if self.cfg.require_idle_end:
                self.report("E6", self._last_cycle, "10BASE-T trace ended without TP_IDL idle termination")
            self._finish_frame(self._last_cycle)
