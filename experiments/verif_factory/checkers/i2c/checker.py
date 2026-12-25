# Attribution: Imported from upstream/codex/bus-protocol-checker
# (test/protocol-checker/, Pair 3 standalone SPI & I2C bus protocol checkers).
# Package prefix adapted from `protocols.*` to `checkers.*` for verif_factory.
"""
I2C bus checker (wire level, passive).

Watches the resolved SCL and SDA wires (the levels on the bus after the pull-ups and
every device's open-drain drive are combined) once per system-clock cycle. It works for
any role, because it looks at the wires, not at who drives them. Optionally it also
watches the chip's own SCL/SDA drive (output and output-enable) to check the open-drain
rule at the pad.

Bus conditions, as the checker defines them
  START  SDA falls while SCL is high (in both this and the previous cycle)
  STOP   SDA rises while SCL is high
  bit    a clock pulse: SCL rises, then falls again with no START or STOP in between. The
         bit is the SDA level on the cycle SCL rose. (The SCL rise just before a STOP or a
         repeated START is therefore not a bit.) 9 clocks per byte: 8 data bits, MSB first,
         then ACK = SDA low or NACK = SDA high
  the first byte after a START is the 7-bit address followed by the R/W bit

Rule IDs
  I0  SCL and SDA are never X/Z (the pull-ups are in place).
  I1  No clock without a START: SCL must not fall while the bus is idle.
  I2  Byte framing, 9 clocks per byte: a START or STOP may only come at a byte
      boundary (after the ACK bit, or before the first clock). An 8-clock or 10-clock
      byte shows up here. Switch off with `allow_misplaced_start_stop` (for deliberate
      error injection).
  I3  After a NACK the transfer ends: the next thing is a STOP or repeated START, not
      another clock pulse. Switch off with `strict_nack_end=False`.
  I4  Minimum times for the chosen speed mode (see timing.py): SCL low, SCL high,
      START setup (repeated) and hold, data setup, STOP setup, bus-free time.
  I5  SCL held low longer than `max_scl_low_cycles` (optional; a clock-stretch timeout).
  I6  Open drain at the pad: the chip never drives SDA or SCL high (output-enable on
      while the output is 1). Needs the chip's output/enable signals in the pins.
  I7  The trace ended inside a transaction (no STOP).
  I8  The bus state was never established: the trace began with SCL or SDA low and no
      START or STOP was ever seen, so nothing could be checked. (A trace that begins
      mid-transaction is fine as long as a STOP or START comes later.)

Not checked here (needs an expected value, so the scoreboard compares the decoded
transactions with what the firmware meant to send): the address, the data, and who ACKs.
Also not checked: rise and fall times (the wires are digital), data hold time (its
minimum is 0), and whether a controller waits for SCL to actually go high after releasing
it (a controller that does not wait shows up only if a stretch makes the wires
disagree with its drive).

Cycle conventions: a sample at cycle t shows the levels during cycle t. A line "changes
at cycle t" when its level differs from cycle t-1. A duration is a difference of cycles,
for example the SCL low period is (cycle SCL rises) - (cycle SCL fell).

Decoded output: `transactions` holds one `I2cTransaction` per START (a repeated START
begins a new one), with the address, R/W, the ACK/NACK of every byte, and how it ended.
"""
from dataclasses import dataclass, field
from typing import Dict, List, Mapping, Optional, Tuple

from checkers.common import Checker, norm
from checkers.i2c.timing import timing_cycles


@dataclass
class I2cPins:
    scl: str = "scl"
    sda: str = "sda"
    # Optional: the chip's own drive, for rule I6.
    dut_scl_oe: Optional[str] = None
    dut_scl_out: Optional[str] = None
    dut_sda_oe: Optional[str] = None
    dut_sda_out: Optional[str] = None


@dataclass
class I2cConfig:
    clk_hz: float = 60e6
    speed: str = "fast"                       # "standard", "fast", "fast_plus" or "none"
    strict_nack_end: bool = True
    allow_misplaced_start_stop: bool = False
    max_scl_low_cycles: Optional[int] = None
    min_cycles: Optional[Dict[str, int]] = None   # override any minimum, in cycles
    pins: I2cPins = field(default_factory=I2cPins)

    def __post_init__(self) -> None:
        self.timing = timing_cycles(self.speed, self.clk_hz)
        if self.min_cycles:
            for name, value in self.min_cycles.items():
                if name not in self.timing:
                    raise ValueError(f"unknown timing name {name!r}")
                self.timing[name] = value
        if self.max_scl_low_cycles is not None and self.max_scl_low_cycles < 1:
            raise ValueError("max_scl_low_cycles must be at least 1")


@dataclass
class I2cTransaction:
    start_cycle: int
    repeated_start: bool
    address: Optional[int] = None
    read: Optional[bool] = None
    address_acked: Optional[bool] = None
    data: List[Tuple[int, bool]] = field(default_factory=list)   # (byte, acked)
    partial_clocks: int = 0                  # clocks of an unfinished byte at the end
    end_cycle: Optional[int] = None
    ended_by: Optional[str] = None           # "STOP", "START", "X" or None (trace ended)


class I2cChecker(Checker):
    name = "i2c"

    def __init__(self, config: Optional[I2cConfig] = None) -> None:
        super().__init__()
        self.cfg = config or I2cConfig()
        self._bus = "init"                   # init, idle, busy, unknown
        self._ever_known = False             # has the bus state ever been established?
        self._xrun = False
        self._last_cycle = 0
        self._prev_scl: Optional[int] = None
        self._prev_sda: Optional[int] = None
        self._t_scl_rise: Optional[int] = None
        self._t_scl_fall: Optional[int] = None
        self._t_sda_change: Optional[int] = None
        self._t_start: Optional[int] = None
        self._t_stop: Optional[int] = None
        self._hd_sta_pending = False
        self._pulse_open = False            # SCL has risen and not yet fallen (bus busy)
        self._rise_sda = 0
        self._rise_setup: Optional[int] = None
        self._i1_reported = False
        self._stretch_reported = False
        self._pp_active = {"scl": False, "sda": False}
        self._txn: Optional[I2cTransaction] = None
        self._bits = 0
        self._byte_val = 0
        self._byte_no = 0
        self._expect_end = False

    # -------------------------------------------------------------------- feed
    def feed(self, cycle: int, pins: Mapping[str, object]) -> None:
        p = self.cfg.pins
        self._last_cycle = cycle
        self._check_pads(cycle, pins)
        scl, sda = norm(pins[p.scl]), norm(pins[p.sda])

        if scl is None or sda is None:
            if not self._xrun:
                which = "SCL" if scl is None else "SDA"
                self.report("I0", cycle, f"{which} is X/Z")
                self._close_transaction(cycle, "X")
                if self._bus == "busy":
                    self._bus = "unknown"
            self._xrun = True
            return
        self._xrun = False

        if self._prev_scl is None:           # first defined sample
            self._prev_scl, self._prev_sda = scl, sda
            self._bus = "idle" if (scl == 1 and sda == 1) else "unknown"
            self._ever_known = self._bus == "idle"
            return

        old_scl, old_sda = self._prev_scl, self._prev_sda
        sda_edge = sda != old_sda
        scl_rise = scl == 1 and old_scl == 0
        scl_fall = scl == 0 and old_scl == 1
        scl_stable_high = scl == 1 and old_scl == 1

        if sda_edge:
            if scl_stable_high:
                (self._on_start if sda == 0 else self._on_stop)(cycle)
            else:
                self._t_sda_change = cycle
        if scl_rise:
            self._on_scl_rise(cycle, sda)
        if scl_fall:
            self._on_scl_fall(cycle)
        self._check_stretch(cycle, scl)
        self._prev_scl, self._prev_sda = scl, sda

    def finish(self) -> None:
        if self._bus == "unknown" and not self._ever_known:
            self.report("I8", self._last_cycle, "the bus state was never established (the trace began "
                                                "with SCL or SDA low and no START or STOP followed)")
        if self._bus == "busy" and self._txn is not None:
            self.report("I7", self._last_cycle,
                        "trace ended inside a transaction (no STOP)")
            self._close_transaction(self._last_cycle, None)

    # ---------------------------------------------------------------- conditions
    def _on_start(self, cycle: int) -> None:
        t = self.cfg.timing
        repeated = self._bus == "busy"
        if repeated:
            if self._bits != 0:
                self._misplaced("START", cycle)
            if self._t_scl_rise is not None and cycle - self._t_scl_rise < t["t_su_sta"]:
                self.report("I4", cycle,
                            f"repeated START {cycle - self._t_scl_rise} cycle(s) after SCL rose; "
                            f"setup (tSU;STA) needs {t['t_su_sta']}")
            self._close_transaction(cycle, "START")
        elif self._bus == "idle" and self._t_stop is not None \
                and cycle - self._t_stop < t["t_buf"]:
            self.report("I4", cycle,
                        f"START {cycle - self._t_stop} cycle(s) after the STOP; bus free time "
                        f"(tBUF) needs {t['t_buf']}")
        self._bus = "busy"
        self._ever_known = True
        self._txn = I2cTransaction(start_cycle=cycle, repeated_start=repeated)
        self._bits = 0
        self._byte_val = 0
        self._byte_no = 0
        self._expect_end = False
        self._t_start = cycle
        self._hd_sta_pending = True
        self._pulse_open = False
        self._i1_reported = False

    def _on_stop(self, cycle: int) -> None:
        t = self.cfg.timing
        if self._bus == "busy":
            if self._bits != 0:
                self._misplaced("STOP", cycle)
            if self._t_scl_rise is not None and cycle - self._t_scl_rise < t["t_su_sto"]:
                self.report("I4", cycle,
                            f"STOP {cycle - self._t_scl_rise} cycle(s) after SCL rose; "
                            f"setup (tSU;STO) needs {t['t_su_sto']}")
            self._close_transaction(cycle, "STOP")
        self._bus = "idle"
        self._ever_known = True
        self._t_stop = cycle
        self._hd_sta_pending = False
        self._pulse_open = False

    def _misplaced(self, what: str, cycle: int) -> None:
        if self._txn is not None:
            self._txn.partial_clocks = self._bits
        if not self.cfg.allow_misplaced_start_stop:
            self.report("I2", cycle,
                        f"{what} after {self._bits} clock pulse(s) of a byte; a byte is 9 clocks "
                        f"(8 data bits and an ACK)")

    # --------------------------------------------------------------------- clock
    def _on_scl_rise(self, cycle: int, sda: int) -> None:
        t = self.cfg.timing
        if self._bus == "busy":
            if self._t_scl_fall is not None and cycle - self._t_scl_fall < t["t_low"]:
                self.report("I4", cycle, f"SCL low for {cycle - self._t_scl_fall} cycle(s); "
                                         f"tLOW needs {t['t_low']}")
            self._pulse_open = True
            self._rise_sda = sda
            changed = (self._t_sda_change is not None and self._t_scl_fall is not None
                       and self._t_sda_change >= self._t_scl_fall)
            self._rise_setup = cycle - self._t_sda_change if changed else None
        self._t_scl_rise = cycle

    def _on_scl_fall(self, cycle: int) -> None:
        t = self.cfg.timing
        if self._bus == "idle":
            if not self._i1_reported:
                self.report("I1", cycle, "SCL fell while the bus was idle (no START)")
                self._i1_reported = True
        elif self._bus == "busy":
            if self._pulse_open:                       # a complete clock pulse
                if self._t_scl_rise is not None and cycle - self._t_scl_rise < t["t_high"]:
                    self.report("I4", cycle, f"SCL high for {cycle - self._t_scl_rise} cycle(s); "
                                             f"tHIGH needs {t['t_high']}")
                if self._rise_setup is not None and self._rise_setup < t["t_su_dat"]:
                    self.report("I4", cycle, f"SDA changed {self._rise_setup} cycle(s) before SCL "
                                             f"rose; data setup (tSU;DAT) needs {t['t_su_dat']}")
                if self._expect_end and self.cfg.strict_nack_end:
                    self.report("I3", cycle, "clock pulse after a NACK; the transfer should "
                                             "end with a STOP or repeated START")
                    self._expect_end = False
                self._pulse_open = False
                self._take_bit(cycle, self._rise_sda)
            elif self._hd_sta_pending:                 # first fall after a START
                if self._t_start is not None and cycle - self._t_start < t["t_hd_sta"]:
                    self.report("I4", cycle, f"first clock {cycle - self._t_start} cycle(s) after "
                                             f"START; hold (tHD;STA) needs {t['t_hd_sta']}")
            self._hd_sta_pending = False
        self._t_scl_fall = cycle
        self._stretch_reported = False

    def _check_stretch(self, cycle: int, scl: int) -> None:
        limit = self.cfg.max_scl_low_cycles
        if limit is None or scl != 0 or self._bus != "busy" or self._stretch_reported:
            return
        if self._t_scl_fall is not None and cycle - self._t_scl_fall > limit:
            self.report("I5", cycle, f"SCL has been low for more than {limit} cycle(s)")
            self._stretch_reported = True

    # --------------------------------------------------------------------- bytes
    def _take_bit(self, cycle: int, sda: int) -> None:
        self._bits += 1
        if self._bits <= 8:
            self._byte_val = self._byte_val * 2 + sda
            return
        ack = sda == 0
        txn = self._txn
        if txn is not None:
            if self._byte_no == 0:
                txn.address, rw = divmod(self._byte_val, 2)
                txn.read = bool(rw)
                txn.address_acked = ack
            else:
                txn.data.append((self._byte_val, ack))
        self._byte_no += 1
        self._byte_val = 0
        self._bits = 0
        if not ack:
            self._expect_end = True

    def _close_transaction(self, cycle: int, how: Optional[str]) -> None:
        if self._txn is None:
            return
        self._txn.end_cycle = cycle
        self._txn.ended_by = how
        if self._txn.partial_clocks == 0:
            self._txn.partial_clocks = self._bits
        self.transactions.append(self._txn)
        self._txn = None

    # ---------------------------------------------------------------------- pads
    def _check_pads(self, cycle: int, pins: Mapping[str, object]) -> None:
        p = self.cfg.pins
        for line, oe_name, out_name in (("SCL", p.dut_scl_oe, p.dut_scl_out),
                                        ("SDA", p.dut_sda_oe, p.dut_sda_out)):
            if oe_name is None or out_name is None:
                continue
            key = line.lower()
            bad = norm(pins[oe_name]) == 1 and norm(pins[out_name]) == 1
            if bad and not self._pp_active[key]:
                self.report("I6", cycle, f"the chip drives {line} high (output enabled with "
                                         f"output = 1); open-drain lines may only be driven low")
            self._pp_active[key] = bad
