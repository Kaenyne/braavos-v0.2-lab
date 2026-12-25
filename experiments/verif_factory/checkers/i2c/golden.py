# Attribution: Imported from upstream/codex/bus-protocol-checker
# (test/protocol-checker/, Pair 3 standalone SPI & I2C bus protocol checkers).
# Package prefix adapted from `protocols.*` to `checkers.*` for verif_factory.
"""
Golden I2C wire traces, built from primitives.

`I2cWaveform` keeps the resolved SCL and SDA levels and appends one sample per
system-clock cycle. Every primitive leaves SCL high (or the bus idle), so the next one
starts with an SCL falling edge. Build a legal transaction with `write`/`read`, or
compose the primitives (`start`, `bit`, `byte`, `restart`, `stop`) to make a deliberately
malformed one. The timing parameters default to the minimum for the config's speed mode
times a margin, so the default waveform is legal; pass smaller values to break a rule.

Cycle layout of one bit:   SCL falls, SDA keeps its old value for `hold` cycles, SDA
changes, SCL stays low until `t_low` cycles after the fall, SCL rises and stays high for
`t_high` cycles. So the data setup before SCL rises is `t_low - hold` cycles.
"""
import math
from typing import Dict, List, Optional, Sequence

from checkers.i2c.checker import I2cConfig, I2cPins

Trace = List[Dict[str, Optional[int]]]

_FLOOR = dict(t_low=6, t_high=6, t_su_sta=4, t_hd_sta=4, t_su_sto=4, t_buf=6)


class I2cWaveform:
    def __init__(self, cfg: Optional[I2cConfig] = None, *, margin: float = 1.25, hold: int = 1,
                 **overrides: int) -> None:
        self.cfg = cfg or I2cConfig()
        self.pins = self.cfg.pins
        for name, floor in _FLOOR.items():
            default = max(floor, math.ceil(self.cfg.timing[name] * margin))
            setattr(self, name, overrides.pop(name, default))
        if overrides:
            raise TypeError(f"unknown timing override(s): {sorted(overrides)}")
        self.hold = hold
        self.scl, self.sda = 1, 1
        self.trace: Trace = []

    # ------------------------------------------------------------------ basics
    def emit(self, n: int) -> "I2cWaveform":
        for _ in range(n):
            self.trace.append({self.pins.scl: self.scl, self.pins.sda: self.sda})
        return self

    def idle(self, n: int) -> "I2cWaveform":
        self.scl, self.sda = 1, 1
        return self.emit(n)

    # -------------------------------------------------------------- primitives
    def start(self) -> "I2cWaveform":
        """START from an idle bus (SCL and SDA high)."""
        self.scl, self.sda = 1, 1
        self.sda = 0
        return self.emit(self.t_hd_sta)

    def restart(self) -> "I2cWaveform":
        """Repeated START, from the SCL-high state after a bit."""
        self.scl = 0
        self.emit(self.hold)
        self.sda = 1
        self.emit(self.t_low - self.hold)
        self.scl = 1
        self.emit(self.t_su_sta)
        self.sda = 0
        return self.emit(self.t_hd_sta)

    def bit(self, value: int, *, stretch: int = 0) -> "I2cWaveform":
        """One clock pulse carrying `value`. `stretch` adds low cycles (a clock stretch)."""
        self.scl = 0
        self.emit(self.hold)
        self.sda = value
        self.emit(self.t_low - self.hold + stretch)
        self.scl = 1
        return self.emit(self.t_high)

    def byte(self, value: int, ack: bool = True, **kw) -> "I2cWaveform":
        """Eight data bits, MSB first, then the ACK (SDA low) or NACK (SDA high) bit."""
        for ch in format(value, "08b"):
            self.bit(int(ch), **kw)
        return self.bit(0 if ack else 1, **kw)

    def stop(self) -> "I2cWaveform":
        """STOP, from the SCL-high state after a bit; then idle for t_buf cycles."""
        self.scl = 0
        self.emit(self.hold)
        self.sda = 0
        self.emit(self.t_low - self.hold)
        self.scl = 1
        self.emit(self.t_su_sto)
        self.sda = 1
        return self.emit(self.t_buf)

    # -------------------------------------------------------------- transactions
    def address_byte(self, address: int, read: bool, ack: bool = True) -> "I2cWaveform":
        return self.byte(address * 2 + (1 if read else 0), ack)

    def write(self, address: int, data: Sequence[int], *, acks: Optional[Sequence[bool]] = None,
              address_ack: bool = True, stop: bool = True) -> "I2cWaveform":
        acks = list(acks) if acks is not None else [True] * len(data)
        self.start()
        self.address_byte(address, False, address_ack)
        for value, ack in zip(data, acks):
            self.byte(value, ack)
        return self.stop() if stop else self

    def read(self, address: int, data: Sequence[int], *, acks: Optional[Sequence[bool]] = None,
             address_ack: bool = True, stop: bool = True) -> "I2cWaveform":
        """The controller ACKs every byte except the last, which it NACKs (the default)."""
        acks = list(acks) if acks is not None else [True] * (len(data) - 1) + [False]
        self.start()
        self.address_byte(address, True, address_ack)
        for value, ack in zip(data, acks):
            self.byte(value, ack)
        return self.stop() if stop else self


def with_pad_info(trace: Trace, pins: I2cPins) -> Trace:
    """Add the chip's own drive for a controller that pulls a line low whenever the wire is
    low and otherwise releases it (a legal open-drain driver)."""
    out = []
    for s in trace:
        row = dict(s)
        row[pins.dut_scl_oe], row[pins.dut_scl_out] = (1 if s[pins.scl] == 0 else 0), 0
        row[pins.dut_sda_oe], row[pins.dut_sda_out] = (1 if s[pins.sda] == 0 else 0), 0
        out.append(row)
    return out
