"""Independent wire-level UART protocol checker & decoder (passive).

Watches a single serial line (`tx` / `rx`) once per system-clock cycle, detects
start bits on falling edges from idle high, samples at mid-bit centers, checks
framing/parity/timing rules, and emits decoded `UartFrame` transactions.

Rule IDs:
  U0  Line is defined (never X/Z).
  U1  Start bit valid (line remains low at mid-start-bit sample point).
  U2  Stop bit valid (line is high at each stop-bit sample point).
  U3  Parity bit matches configured parity ('none', 'even', 'odd').
  U4  Trace ended mid-frame (truncated frame).
  U5  Edge-to-bit-boundary timing drift exceeded tolerance.
"""

from dataclasses import dataclass
from typing import Any, List, Mapping, Optional

from checkers.common import Checker, norm


@dataclass
class UartPins:
    line: str = "tx"


@dataclass
class UartConfig:
    bit_cycles: int = 16
    data_bits: int = 8
    stop_bits: int = 1
    parity: str = "none"         # "none", "even", "odd"
    msb_first: bool = False
    idle_level: int = 1
    max_edge_jitter: Optional[int] = None  # cycles from expected bit boundary


@dataclass
class UartFrame:
    start_cycle: int
    end_cycle: int
    data: int
    parity_ok: bool = True
    stop_ok: bool = True
    sample_cycles: Optional[List[int]] = None


class UartChecker(Checker):
    name = "uart"

    def __init__(self, cfg: Optional[UartConfig] = None,
                 pins: Optional[UartPins] = None) -> None:
        super().__init__()
        self.cfg = cfg or UartConfig()
        self.pins = pins or UartPins()
        self._prev: Optional[int] = None
        self._state = "IDLE"
        self._start_cycle = 0
        self._next_sample = 0
        self._bit_idx = 0
        self._bits: List[int] = []
        self._sample_cycles: List[int] = []
        self._parity_ok = True
        self._stop_ok = True
        self._stop_seen = 0
        self._x_reported = False
        self._last_cycle = 0

    def _total_data_and_parity(self) -> int:
        return self.cfg.data_bits + (1 if self.cfg.parity != "none" else 0)

    def feed(self, cycle: int, pins: Mapping[str, Any]) -> None:
        self._last_cycle = cycle
        raw = pins.get(self.pins.line)
        lvl = norm(raw)
        if lvl is None:
            if not self._x_reported:
                self.report("U0", cycle, f"UART line {self.pins.line!r} is undefined ({raw!r})")
                self._x_reported = True
            self._prev = None
            return
        self._x_reported = False

        # Track edge alignment against bit boundaries while active
        if self._state != "IDLE" and self._prev is not None and lvl != self._prev:
            if self.cfg.max_edge_jitter is not None:
                offset = (cycle - self._start_cycle) % self.cfg.bit_cycles
                dist = min(offset, self.cfg.bit_cycles - offset)
                if dist > self.cfg.max_edge_jitter:
                    self.report(
                        "U5", cycle,
                        f"UART edge jitter {dist} cycles exceeds max {self.cfg.max_edge_jitter} "
                        f"(offset {offset}/{self.cfg.bit_cycles})"
                    )

        start_lvl = 1 - self.cfg.idle_level
        if self._state == "IDLE":
            if self._prev == self.cfg.idle_level and lvl == start_lvl:
                self._state = "START"
                self._start_cycle = cycle
                self._next_sample = cycle + self.cfg.bit_cycles // 2
                self._bit_idx = 0
                self._bits = []
                self._sample_cycles = []
                self._parity_ok = True
                self._stop_ok = True
                self._stop_seen = 0
        elif self._state == "START":
            if cycle == self._next_sample:
                if lvl != start_lvl:
                    self.report("U1", cycle, f"UART start bit glitch (sampled {lvl}, expected {start_lvl})")
                    self._state = "IDLE"
                else:
                    self._state = "DATA"
                    self._next_sample = cycle + self.cfg.bit_cycles
        elif self._state == "DATA":
            if cycle == self._next_sample:
                self._bits.append(lvl)
                self._sample_cycles.append(cycle)
                self._bit_idx += 1
                if self._bit_idx == self.cfg.data_bits:
                    if self.cfg.parity != "none":
                        self._state = "PARITY"
                    else:
                        self._state = "STOP"
                self._next_sample = cycle + self.cfg.bit_cycles
        elif self._state == "PARITY":
            if cycle == self._next_sample:
                ones = sum(self._bits)
                expected = (ones & 1) if self.cfg.parity == "even" else (1 - (ones & 1))
                if lvl != expected:
                    self._parity_ok = False
                    self.report("U3", cycle, f"UART {self.cfg.parity} parity error: got {lvl}, expected {expected}")
                self._state = "STOP"
                self._next_sample = cycle + self.cfg.bit_cycles
        elif self._state == "STOP":
            if cycle == self._next_sample:
                if lvl != self.cfg.idle_level:
                    self._stop_ok = False
                    self.report("U2", cycle, f"UART framing error: stop bit sampled {lvl}, expected {self.cfg.idle_level}")
                self._stop_seen += 1
                if self._stop_seen >= self.cfg.stop_bits:
                    val = 0
                    if self.cfg.msb_first:
                        for b in self._bits:
                            val = (val << 1) | b
                    else:
                        for i, b in enumerate(self._bits):
                            val |= (b << i)
                    self.transactions.append(UartFrame(
                        start_cycle=self._start_cycle,
                        end_cycle=cycle,
                        data=val,
                        parity_ok=self._parity_ok,
                        stop_ok=self._stop_ok,
                        sample_cycles=list(self._sample_cycles),
                    ))
                    self._state = "IDLE"
                else:
                    self._next_sample = cycle + self.cfg.bit_cycles

        self._prev = lvl

    def finish(self) -> None:
        if self._state != "IDLE":
            self.report("U4", self._last_cycle, f"UART trace ended mid-frame in state {self._state}")
