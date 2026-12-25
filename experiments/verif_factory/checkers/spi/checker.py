# Attribution: Imported from upstream/codex/bus-protocol-checker
# (test/protocol-checker/, Pair 3 standalone SPI & I2C bus protocol checkers).
# Package prefix adapted from `protocols.*` to `checkers.*` for verif_factory.
"""
SPI bus checker (wire level, passive).

Watches SCLK, CS, MOSI and MISO, once per system-clock cycle, and checks them
against the SPI definition (CPOL / CPHA). It works for any role: it looks at the
wires, not at who drives them.

Rule IDs (they match the SPI verification plan):

  R0   Lines are defined. SCLK and CS must never be X/Z; MOSI and MISO must not
       be X/Z at a sample edge.
  R1   The clock idles at CPOL whenever no transfer is in progress (checked at
       the start of the trace and when CS is asserted).
  R2   The number of clock edges per CS assertion is a multiple of 2N
       (N = word length). A single word is exactly 2N edges.
  R3   MOSI and MISO are stable at each sample edge: no change for
       `data_setup_cycles` cycles before it, nor for `data_hold_cycles` cycles
       starting at it.
  R4   Same as R3 but for the very first edge when CPHA = 0: the first bit must
       already be on the line before the first clock edge.
  R7   The clock is back at its idle level when CS is released.
  R9   Edge-to-edge spacing is within [min_half_period, max_half_period]
       (cycles). The defaults accept anything until real numbers are decided.
  R10  CS framing: no clock edges while CS is inactive; CS is asserted at least
       `cs_setup_cycles` before the first edge and released at least
       `cs_hold_cycles` after the last edge; CS is released before the trace ends.

Not checked here (they need an expected value, so the scoreboard does them by
comparing decoded words with the expected words):

  R5   bit order            R6   the data received equals the data sent
  R8   the value of the data lines after the final sample is a don't-care, so
       nothing looks at it.

Cycle conventions: a pin sample at cycle t shows the levels during cycle t. A
line "changes at cycle t" when its level differs from cycle t-1. Edges are
numbered per CS assertion; even-numbered edges are leading, odd are trailing.
For CPHA = 0 the leading edge samples and the trailing edge shifts; for CPHA = 1
it is the other way round.

Decoded output: `transactions` holds one `SpiTransfer` per CS assertion, with the
MOSI and MISO words (None for a word that contained an undefined bit).
"""
from dataclasses import dataclass, field
from typing import Dict, List, Mapping, Optional

from checkers.common import Checker, norm
from checkers.spi.spi_model import from_bits

_UNSET = object()


@dataclass
class SpiPins:
    """Names of the pins in the sample dictionaries."""
    sclk: str = "sclk"
    cs: str = "cs"
    mosi: str = "mosi"
    miso: str = "miso"


@dataclass
class SpiConfig:
    mode: int = 0
    nbits: int = 8
    msb_first: bool = True
    cs_active_low: bool = True
    cs_setup_cycles: int = 1          # CS asserted this many cycles before the first edge
    cs_hold_cycles: int = 1           # CS released this many cycles after the last edge
    data_setup_cycles: int = 1        # data stable this many cycles before a sample edge
    data_hold_cycles: int = 1         # data stable this many cycles from a sample edge on
    min_half_period: int = 1          # R9 (cycles between consecutive edges)
    max_half_period: Optional[int] = None
    pins: SpiPins = field(default_factory=SpiPins)

    def __post_init__(self) -> None:
        if self.mode not in (0, 1, 2, 3):
            raise ValueError("mode must be 0, 1, 2 or 3")
        if self.nbits < 1:
            raise ValueError("nbits must be at least 1")
        for name in ("cs_setup_cycles", "cs_hold_cycles", "min_half_period"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} cannot be negative")
        for name in ("data_setup_cycles", "data_hold_cycles"):
            if getattr(self, name) < 1:
                raise ValueError(f"{name} must be at least 1")

    @property
    def cpol(self) -> int:
        return 1 if self.mode in (2, 3) else 0

    @property
    def cpha(self) -> int:
        return 1 if self.mode in (1, 3) else 0


@dataclass
class SpiTransfer:
    """Everything seen during one CS assertion."""
    start_cycle: int
    end_cycle: int
    edge_count: int
    mosi_words: List[Optional[int]]
    miso_words: List[Optional[int]]
    complete: bool                    # False if the trace ended with CS still asserted


class SpiChecker(Checker):
    name = "spi"

    def __init__(self, config: Optional[SpiConfig] = None) -> None:
        super().__init__()
        self.cfg = config or SpiConfig()
        self._first = True
        self._ctrl_x = False                       # inside a run of X on SCLK/CS
        self._last_cycle = 0
        self._prev_sclk: Optional[int] = None
        self._prev_data: Dict[str, object] = {"mosi": _UNSET, "miso": _UNSET}
        self._last_change: Dict[str, Optional[int]] = {"mosi": None, "miso": None}
        self._hold_until: Dict[str, int] = {"mosi": -1, "miso": -1}
        self._hold_from: Dict[str, int] = {"mosi": -1, "miso": -1}
        self._in_transfer = False
        self._reset_transfer()

    # ----------------------------------------------------------------- helpers
    def _reset_transfer(self) -> None:
        self._start_cycle = 0
        self._assert_cycle: Optional[int] = None
        self._edge_count = 0
        self._last_edge: Optional[int] = None
        self._bits: Dict[str, List[Optional[int]]] = {"mosi": [], "miso": []}
        self._words: Dict[str, List[Optional[int]]] = {"mosi": [], "miso": []}

    def _cs_active(self, cs: int) -> bool:
        return cs == 0 if self.cfg.cs_active_low else cs == 1

    def _word(self, bits: List[Optional[int]]) -> Optional[int]:
        if any(b is None for b in bits):
            return None
        return from_bits(bits, self.cfg.msb_first)

    # -------------------------------------------------------------------- feed
    def feed(self, cycle: int, pins: Mapping[str, object]) -> None:
        c, p = self.cfg, self.cfg.pins
        self._last_cycle = cycle
        sclk, cs = norm(pins[p.sclk]), norm(pins[p.cs])
        data = {"mosi": norm(pins[p.mosi]), "miso": norm(pins[p.miso])}

        # Track data-line changes every cycle (also catches R3 hold violations).
        for name, value in data.items():
            prev = self._prev_data[name]
            if prev is not _UNSET and value != prev:
                self._last_change[name] = cycle
                if cycle <= self._hold_until[name]:
                    self.report("R3", cycle,
                                f"{name.upper()} changed {cycle - self._hold_from[name]} "
                                f"cycle(s) after a sample edge; it must stay stable for "
                                f"{c.data_hold_cycles}")
            self._prev_data[name] = value

        # R0: control lines must be defined.
        if sclk is None or cs is None:
            if not self._ctrl_x:
                which = "SCLK" if sclk is None else "CS"
                self.report("R0", cycle, f"{which} is X/Z")
            self._ctrl_x = True
            return
        self._ctrl_x = False

        if self._first:
            self._first = False
            self._prev_sclk = sclk
            if self._cs_active(cs):
                self._begin_transfer(cycle, sclk, setup_known=False)
            elif sclk != c.cpol:
                self.report("R1", cycle,
                            f"clock idles at {sclk} but mode {c.mode} idles at {c.cpol}")
            return

        clk_edge = sclk != self._prev_sclk
        active_now = self._cs_active(cs)

        # Order inside one cycle: assertion, then clock edge, then release.
        if active_now and not self._in_transfer:
            self._begin_transfer(cycle, self._prev_sclk, setup_known=True)
        if clk_edge:
            if self._in_transfer:
                self._on_edge(cycle, data)
            else:
                self.report("R10", cycle, "clock edge while CS is inactive")
        if self._in_transfer and not active_now:
            self._end_transfer(cycle, sclk)
        self._prev_sclk = sclk

    def finish(self) -> None:
        if self._in_transfer:
            self.report("R10", self._last_cycle, "trace ended while CS was still asserted")
            self._finalize(self._last_cycle, complete=False)

    # ------------------------------------------------------------- transfers
    def _begin_transfer(self, cycle: int, prev_sclk: Optional[int], setup_known: bool) -> None:
        self._reset_transfer()
        self._in_transfer = True
        self._start_cycle = cycle
        self._assert_cycle = cycle if setup_known else None
        if prev_sclk != self.cfg.cpol:
            self.report("R1", cycle,
                        f"clock is {prev_sclk} when CS is asserted; mode {self.cfg.mode} "
                        f"idles at {self.cfg.cpol}")

    def _on_edge(self, cycle: int, data: Dict[str, Optional[int]]) -> None:
        c = self.cfg
        k = self._edge_count
        leading = k % 2 == 0
        is_sample = leading == (c.cpha == 0)

        if k == 0 and self._assert_cycle is not None:
            gap = cycle - self._assert_cycle
            if gap < c.cs_setup_cycles:
                self.report("R10", cycle,
                            f"first clock edge {gap} cycle(s) after CS assertion; "
                            f"need at least {c.cs_setup_cycles}")
        if self._last_edge is not None:
            gap = cycle - self._last_edge
            if gap < c.min_half_period:
                self.report("R9", cycle, f"clock edges {gap} cycle(s) apart; "
                                         f"minimum is {c.min_half_period}")
            if c.max_half_period is not None and gap > c.max_half_period:
                self.report("R9", cycle, f"clock edges {gap} cycle(s) apart; "
                                         f"maximum is {c.max_half_period}")
        if is_sample:
            self._sample(cycle, k, data)
        self._edge_count += 1
        self._last_edge = cycle

    def _sample(self, cycle: int, k: int, data: Dict[str, Optional[int]]) -> None:
        c = self.cfg
        for name in ("mosi", "miso"):
            last = self._last_change[name]
            if last is not None and cycle - last < c.data_setup_cycles:
                rule = "R4" if (k == 0 and c.cpha == 0) else "R3"
                what = ("before the first clock edge (CPHA=0 needs the first bit already "
                        "on the line)" if rule == "R4" else "before a sample edge")
                self.report(rule, cycle,
                            f"{name.upper()} changed {cycle - last} cycle(s) {what}; "
                            f"it must be stable for {c.data_setup_cycles}")
            self._hold_until[name] = cycle + c.data_hold_cycles - 1
            self._hold_from[name] = cycle
            if data[name] is None:
                self.report("R0", cycle, f"{name.upper()} is X/Z at a sample edge")
            self._bits[name].append(data[name])
            if len(self._bits[name]) == c.nbits:
                self._words[name].append(self._word(self._bits[name]))
                self._bits[name] = []

    def _end_transfer(self, cycle: int, sclk: int) -> None:
        c = self.cfg
        if self._last_edge is not None and cycle - self._last_edge < c.cs_hold_cycles:
            self.report("R10", cycle,
                        f"CS released {cycle - self._last_edge} cycle(s) after the last clock "
                        f"edge; need at least {c.cs_hold_cycles}")
        if sclk != c.cpol:
            self.report("R7", cycle,
                        f"clock is {sclk} when CS is released; mode {c.mode} idles at {c.cpol}")
        if self._edge_count % (2 * c.nbits) != 0:
            self.report("R2", cycle,
                        f"{self._edge_count} clock edges in this transfer; expected a multiple "
                        f"of {2 * c.nbits} for {c.nbits}-bit words")
        self._finalize(cycle, complete=True)

    def _finalize(self, cycle: int, complete: bool) -> None:
        self.transactions.append(SpiTransfer(
            start_cycle=self._start_cycle, end_cycle=cycle, edge_count=self._edge_count,
            mosi_words=list(self._words["mosi"]), miso_words=list(self._words["miso"]),
            complete=complete))
        self._in_transfer = False
