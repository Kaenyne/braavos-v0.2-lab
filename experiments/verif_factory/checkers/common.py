# Attribution: Imported from upstream/codex/bus-protocol-checker
# (test/protocol-checker/, Pair 3 standalone SPI & I2C bus protocol checkers).
# Package prefix adapted from `protocols.*` to `checkers.*` for verif_factory.
"""
Shared pieces for the Pair 3 bus checkers (SPI, UART, I2C).

A checker is a passive monitor. It is fed the pin levels once per system-clock
cycle and does two things:

  1. reports every protocol-rule violation as a `Violation` (rule ID + cycle), and
  2. decodes what was sent into `transactions`, so a scoreboard can compare it
     with what the firmware was supposed to send.

Checkers only see pins and the clock, so they do not depend on the processor's
ISA. They are written from the protocol definitions, not from any RTL.

Streaming use (for example inside a cocotb monitor):

    chk = SpiChecker(SpiConfig(mode=0))
    for cycle, pins in enumerate(samples):      # pins: {"sclk": 0, "cs": 1, ...}
        chk.feed(cycle, pins)
    chk.finish()
    assert chk.ok, chk.violations

Offline use: `run_checker(chk, trace)` does the loop above for a list of samples.

Logic levels are 0 or 1. An undriven or unknown line (X or Z) is `None`; the
strings "x" and "z" are accepted and converted to `None`.
"""
import math
from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Mapping, Optional, Set

Level = Optional[int]            # 0, 1, or None for X/Z


def norm(value: Any) -> Level:
    """Convert a pin value to 0, 1 or None (X/Z)."""
    if value is None:
        return None
    if isinstance(value, str):
        text = value.strip().lower()
        if text in ("0", "1"):
            return int(text)
        if text in ("x", "z", "?", "u"):
            return None
        raise ValueError(f"not a logic level: {value!r}")
    if value in (0, 1):          # also accepts True / False
        return int(value)
    raise ValueError(f"not a logic level: {value!r}")


@dataclass(frozen=True)
class Violation:
    rule: str                    # rule ID, e.g. "R3"
    cycle: int                   # system-clock cycle where it was detected
    message: str

    def __str__(self) -> str:
        return f"[{self.rule}] cycle {self.cycle}: {self.message}"


class Checker:
    """Base class: collects violations and decoded transactions."""

    name = "checker"

    def __init__(self) -> None:
        self.violations: List[Violation] = []
        self.transactions: List[Any] = []

    def feed(self, cycle: int, pins: Mapping[str, Any]) -> None:
        raise NotImplementedError

    def finish(self) -> None:
        """Call once after the last sample."""

    def report(self, rule: str, cycle: int, message: str) -> None:
        self.violations.append(Violation(rule, cycle, message))

    @property
    def ok(self) -> bool:
        return not self.violations

    def rules_hit(self) -> Set[str]:
        return {v.rule for v in self.violations}


def run_checker(checker: Checker, trace: Iterable[Mapping[str, Any]],
                start_cycle: int = 0) -> Checker:
    """Feed a whole trace (one pin dict per clock cycle) and finish."""
    for cycle, pins in enumerate(trace, start=start_cycle):
        checker.feed(cycle, pins)
    checker.finish()
    return checker


# ------------------------------------------------------------ time conversion
def ns_to_cycles(ns: float, clk_hz: float, round_up: bool = True) -> int:
    """Nanoseconds to whole clock cycles. Minimum times should round up."""
    cycles = ns * 1e-9 * clk_hz
    return math.ceil(cycles - 1e-9) if round_up else math.floor(cycles + 1e-9)


def cycles_per_period(freq_hz: float, clk_hz: float) -> float:
    """System-clock cycles in one period of a signal at freq_hz."""
    return clk_hz / freq_hz
