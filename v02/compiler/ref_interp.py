"""
BRAAVOS v0.2 `.bproto` Reference AST Interpreter (Translation Validation Oracle).

Executes parsed `.bproto` AST statements directly in sequential program order with:
  - ZERO VLIW bundle packing
  - ZERO dependence-DAG reordering
  - ZERO TDM wheel / divider compilation logic
  - ZERO Pin-CLC LUT4 or Wildcard TCAM bit-table synthesis

Used as the independent golden reference for differential compiler fuzzing against
live `iverilog` + `cocotb` BRAAVOS v0.2 RTL (`tt_um_lucasew0_braavos_v02`).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Deque, Dict, List, Optional, Sequence, Tuple, Union

from .frontend import (
    ArbCheckStmt,
    AtRateStmt,
    BinaryBool,
    BoolExpr,
    BoolLit,
    BreakStmt,
    CondExpr,
    CounterDeclStmt,
    CrcDecl,
    CrcInitStmt,
    DelayStmt,
    DoWhileStmt,
    DriveDiffStmt,
    DriveSe0Stmt,
    DriveStmt,
    EmitEventStmt,
    EnableOeStmt,
    HaltStmt,
    IdleDiffStmt,
    IfStmt,
    IrqStmt,
    LoopStmt,
    PinDecl,
    PinRef,
    ProtocolAST,
    PullStmt,
    PulseStmt,
    PushStmt,
    Quantity,
    ReflexDecl,
    ReleaseStmt,
    RepeatStmt,
    RestartStmt,
    RxClearStmt,
    SetCounterStmt,
    ShiftInDiffStmt,
    ShiftInStmt,
    ShiftOutManchesterStmt,
    ShiftOutStmt,
    Stmt,
    ThreadDecl,
    ToggleStmt,
    TriggerDecl,
    TristateStmt,
    UnaryNot,
    WaitDpllStmt,
    WaitEventStmt,
    WaitStmt,
    WhileStmt,
)


# =============================================================================
# Control-Flow Exceptions (Internal to Sequential AST Execution)
# =============================================================================
class _BreakSignal(Exception):
    pass


class _HaltSignal(Exception):
    pass


class _RestartSignal(Exception):
    pass


class _StepLimitSignal(Exception):
    pass


# =============================================================================
# Observable Trace Data Structures
# =============================================================================
@dataclass(frozen=True)
class PinEvent:
    """Single pin output/OE update recorded by the reference interpreter."""

    tick: int
    clk_cycle: float
    pin: str
    out: int
    oe: int
    state: str  # '0', '1', or 'Z'


@dataclass(frozen=True)
class TimedPulse:
    """Timed pulse or shift_out duration event in nanoseconds and 60 MHz cycles."""

    pin: str
    state: str  # '0', '1', or 'Z'
    duration_ns: float
    duration_clks: float


@dataclass
class ThreadRefResult:
    """Observable execution result of one `.bproto` thread."""

    thread_name: str
    tid: int
    halted: bool
    step_limit_hit: bool
    irq: bool
    host_irq: bool
    steps_executed: int
    total_ticks: int
    total_clks: float
    rx_fifo: List[int]
    tx_consumed: int
    tsr: int
    tx_cnt: int
    rsr: int
    rx_cnt: int
    flag_eof: bool
    flag_arb: bool
    driven_pins: List[str]
    pin_init_state: Dict[str, str]
    pin_final_state: Dict[str, str]
    pin_events: List[PinEvent]
    per_pin_transitions: Dict[str, List[str]]
    timed_pulses: List[TimedPulse]
    crc_values: Dict[str, int]
    od_violations: int = 0


@dataclass
class ProtocolRefResult:
    """Observable execution results across all threads in a `.bproto` protocol."""

    protocol_name: str
    threads: Dict[int, ThreadRefResult]
    threads_by_name: Dict[str, ThreadRefResult]


@dataclass
class FrontEndRefResult:
    """Direct AST boolean evaluation result for Pin-CLC triggers and TCAM reflexes."""

    clc_out_trace: List[int]        # per-cycle 4-bit mask of clc_out[3:0]
    clc_fire_trace: List[int]       # per-cycle 4-bit mask of clc_fire[3:0]
    clc_latched: int                # 4-bit latched hit mask across entire stimulus
    tcam_hit_mask: int              # 6-bit hit mask across entire stimulus
    tcam_fire_cnt: int
    tcam_final_state: int
    tcam_state_trace: List[int]
    ovr_out_trace: List[int]        # per-cycle 8-bit override out
    ovr_oe_trace: List[int]         # per-cycle 8-bit override oe
    ovr_en_trace: List[int]         # per-cycle 8-bit override active mask
    trap_events: List[Tuple[int, int]]  # (cycle, trap_tid)


# =============================================================================
# Pin Helpers & CRC Reference Model
# =============================================================================
def _obs_state(mode: str, out: int, oe: int) -> Tuple[int, int, str]:
    """Return effective (phys_out, phys_oe, tri_state) honoring open-drain enforcement."""
    if mode == "open_drain":
        eff_oe = 1 if (oe and not out) else 0
        eff_out = 0
        return eff_out, eff_oe, ("0" if eff_oe else "Z")
    eff_oe = 1 if oe else 0
    eff_out = 1 if out else 0
    if not eff_oe:
        return eff_out, 0, "Z"
    return eff_out, 1, ("1" if eff_out else "0")


def _init_pin_state(p: PinDecl) -> Tuple[int, int]:
    """Return initial internal (out, oe) for a declared pin."""
    if p.mode == "open_drain":
        init_val = 1 if p.init is None else (1 if p.init == "hiz" else int(p.init))
        return (init_val & 1, 1)
    if p.init == "hiz" or (p.init is None and p.mode == "bidir"):
        return (0, 0)
    init_val = 0 if p.init is None else int(p.init)
    return (init_val & 1, 1)


def _crc_step(val: int, poly: int, width: int, reflect: bool, bit: int) -> int:
    """Single-bit CRC update matching `src/braavos_crc.v`."""
    mask = 0xFFFFFFFF if width == 32 else ((1 << width) - 1)
    b = bit & 1
    if reflect:
        fb = (val & 1) ^ b
        return ((val >> 1) ^ (poly if fb else 0)) & mask
    fb = ((val >> (width - 1)) & 1) ^ b
    return (((val << 1) ^ (poly if fb else 0)) & mask)


def _collect_driven_pins(stmts: List[Stmt], out: List[str]) -> None:
    def _add(name: str) -> None:
        if name not in out:
            out.append(name)

    for s in stmts:
        if isinstance(s, (DriveStmt, ToggleStmt, ReleaseStmt, PulseStmt, ShiftOutStmt)):
            _add(s.pin)
        elif isinstance(s, (EnableOeStmt, TristateStmt, ShiftOutManchesterStmt, DriveDiffStmt, DriveSe0Stmt, IdleDiffStmt)):
            for pn in s.pins:
                _add(pn)
        elif isinstance(s, (RepeatStmt, LoopStmt, AtRateStmt, DoWhileStmt, WhileStmt)):
            _collect_driven_pins(s.body, out)
        elif isinstance(s, IfStmt):
            _collect_driven_pins(s.then_body, out)
            _collect_driven_pins(s.else_body, out)


# =============================================================================
# Sequential Thread AST Interpreter
# =============================================================================
PinStimulus = Union[
    Dict[str, int],
    Callable[[str, int, float], int],
    None,
]


class _ThreadRefInterpreter:
    """Direct, sequential AST interpreter for one `.bproto` thread."""

    def __init__(
        self,
        ast: ProtocolAST,
        td: ThreadDecl,
        tid: int,
        tx_words: Sequence[int],
        pin_stimulus: PinStimulus = None,
        sample_queues: Optional[Dict[str, Sequence[int]]] = None,
        step_clks: float = 4.0,
        wheel_d: float = 4.0,
        max_steps: int = 20000,
    ):
        self.ast = ast
        self.td = td
        self.tid = tid
        self.pins_by_name: Dict[str, PinDecl] = {p.name: p for p in ast.pins}
        self.tx_fifo: Deque[int] = deque(int(w) & 0xFFFF for w in tx_words)
        self.rx_fifo: List[int] = []
        self.tx_consumed: int = 0
        self.pin_stimulus = pin_stimulus
        self.sample_queues: Dict[str, Deque[int]] = {
            k: deque(int(v) & 1 for v in vs) for k, vs in (sample_queues or {}).items()
        }
        self.step_clks = float(step_clks)
        self.wheel_d = float(wheel_d)
        self.max_steps = max_steps

        self.tsr: int = 0
        self.tx_cnt: int = 0
        self.rsr: int = 0
        self.rx_cnt: int = 0
        self.flag_eof: bool = False
        self.flag_arb: bool = False
        self.halted: bool = False
        self.step_limit_hit: bool = False
        self.irq: bool = False
        self.host_irq: bool = False
        self.counters: Dict[str, int] = {}

        self.steps: int = 0
        self.tick: int = 0
        self.clk_cycle: float = 0.0

        # Track driven pins and their internal (out, oe) registers
        self.driven_pins: List[str] = []
        _collect_driven_pins(td.body, self.driven_pins)
        for tb in td.traps:
            _collect_driven_pins(tb.body, self.driven_pins)

        self.pin_out: Dict[str, int] = {}
        self.pin_oe: Dict[str, int] = {}
        self.pin_init_state: Dict[str, str] = {}
        self.per_pin_transitions: Dict[str, List[str]] = {}
        self.pin_events: List[PinEvent] = []
        self.timed_pulses: List[TimedPulse] = []
        self.od_violations: int = 0

        for pn in self.driven_pins:
            p = self.pins_by_name[pn]
            out_i, oe_i = _init_pin_state(p)
            self.pin_out[pn] = out_i
            self.pin_oe[pn] = oe_i
            _, _, st = _obs_state(p.mode, out_i, oe_i)
            self.pin_init_state[pn] = st
            self.per_pin_transitions[pn] = [st]

        # Differential TX/RX defaults (if omitted in statement)
        self._diff_tx_pins: Optional[Tuple[str, str]] = None
        self._diff_rx_pins: Optional[Tuple[str, str]] = None
        self._scan_diff_pairs(td.body)

        # CRC units attached to this thread
        self.crc_decls: List[CrcDecl] = [c for c in ast.crcs if c.tap_thread == td.name]
        self.crc_vals: Dict[str, int] = {
            c.name: (c.init & (0xFFFFFFFF if c.width == 32 else ((1 << c.width) - 1)))
            for c in self.crc_decls
        }

        # Track last-seen input pin levels for edge waits
        self._prev_in: Dict[str, int] = {}

    def _scan_diff_pairs(self, stmts: List[Stmt]) -> None:
        for s in stmts:
            if isinstance(s, (ShiftOutManchesterStmt, DriveDiffStmt, DriveSe0Stmt, IdleDiffStmt)):
                if len(s.pins) == 2 and self._diff_tx_pins is None:
                    self._diff_tx_pins = (s.pins[0], s.pins[1])
            elif isinstance(s, ShiftInDiffStmt):
                if len(s.pins) == 2 and self._diff_rx_pins is None:
                    self._diff_rx_pins = (s.pins[0], s.pins[1])
            elif isinstance(s, WaitStmt) and s.kind in ("diff_active", "diff_idle") and len(s.pins) == 2:
                if self._diff_rx_pins is None:
                    self._diff_rx_pins = (s.pins[0], s.pins[1])
            elif isinstance(s, (RepeatStmt, LoopStmt, AtRateStmt, DoWhileStmt, WhileStmt)):
                self._scan_diff_pairs(s.body)
            elif isinstance(s, IfStmt):
                self._scan_diff_pairs(s.then_body)
                self._scan_diff_pairs(s.else_body)

    def _charge_step(self, clks: Optional[float] = None) -> None:
        self.steps += 1
        if self.steps > self.max_steps:
            self.step_limit_hit = True
            raise _StepLimitSignal()
        self.tick += 1
        self.clk_cycle += self.step_clks if clks is None else float(clks)

    def _duration_to_clks(self, qty: Quantity) -> float:
        k = qty.kind
        if k == "time":
            return qty.to_ns() * self.ast.clock_hz / 1e9
        if k == "cycles":
            return float(qty.value)
        if k == "slots":
            return float(qty.value) * self.wheel_d
        if k == "ticks":
            return float(qty.value) * self.step_clks
        if k == "bits":
            if self.ast.bitrate_hz:
                return float(qty.value) * (self.ast.clock_hz / self.ast.bitrate_hz)
            return float(qty.value) * self.step_clks
        return self.step_clks

    def _duration_to_ns(self, qty: Quantity) -> float:
        return self._duration_to_clks(qty) * 1e9 / self.ast.clock_hz

    def _record_pin(self, pin_name: str, out: int, oe: int, duration: Optional[Quantity] = None) -> None:
        p = self.pins_by_name[pin_name]
        self.pin_out[pin_name] = out & 1
        self.pin_oe[pin_name] = oe & 1
        eff_out, eff_oe, st = _obs_state(p.mode, out, oe)
        if p.mode == "open_drain" and (eff_oe & eff_out):
            self.od_violations += 1
        self.pin_events.append(
            PinEvent(
                tick=self.tick,
                clk_cycle=self.clk_cycle,
                pin=pin_name,
                out=eff_out,
                oe=eff_oe,
                state=st,
            )
        )
        trans = self.per_pin_transitions[pin_name]
        if not trans or trans[-1] != st:
            trans.append(st)
        if duration is not None:
            d_clks = self._duration_to_clks(duration)
            d_ns = d_clks * 1e9 / self.ast.clock_hz
            self.timed_pulses.append(TimedPulse(pin=pin_name, state=st, duration_ns=d_ns, duration_clks=d_clks))

    def _read_pin(self, pin_name: str, consume_queue: bool = False) -> int:
        if consume_queue and pin_name in self.sample_queues and self.sample_queues[pin_name]:
            val = self.sample_queues[pin_name].popleft()
            self._prev_in[pin_name] = val
            return val
        if callable(self.pin_stimulus):
            val = int(self.pin_stimulus(pin_name, self.tick, self.clk_cycle)) & 1
            self._prev_in[pin_name] = val
            return val
        if isinstance(self.pin_stimulus, dict) and pin_name in self.pin_stimulus:
            val = int(self.pin_stimulus[pin_name]) & 1
            self._prev_in[pin_name] = val
            return val
        # If thread drives this pin (self-loopback on open-drain or push-pull), observe driven value
        if pin_name in self.pin_out:
            p = self.pins_by_name[pin_name]
            eff_out, eff_oe, _ = _obs_state(p.mode, self.pin_out[pin_name], self.pin_oe[pin_name])
            val = eff_out if eff_oe else 1  # pull-up default when Hi-Z
            self._prev_in[pin_name] = val
            return val
        return 1

    def _tsr_bit(self) -> int:
        if self.td.order == "lsb":
            return self.tsr & 1
        return (self.tsr >> (self.td.tx_bits - 1)) & 1

    def _shift_tsr(self) -> None:
        txc_dec = max(0, self.tx_cnt - 1)
        if txc_dec == 0 and self.td.autopull and self.tx_fifo:
            self.tsr = self.tx_fifo.popleft()
            self.tx_cnt = self.td.tx_bits
            self.tx_consumed += 1
        else:
            if self.td.order == "lsb":
                self.tsr = (self.tsr >> 1) & 0xFFFF
            else:
                self.tsr = (self.tsr << 1) & 0xFFFF
            self.tx_cnt = txc_dec

    def _shift_rsr(self, bit: int) -> None:
        b = bit & 1
        if self.td.order == "lsb":
            mask = 1 << (self.td.rx_bits - 1)
            self.rsr = ((self.rsr >> 1) & ~mask) | (mask if b else 0)
        else:
            self.rsr = ((self.rsr << 1) | b) & 0xFFFF
        if (self.rx_cnt + 1) >= self.td.rx_bits and self.td.autopush:
            self.rx_fifo.append(self.rsr & 0xFFFF)
            self.rsr = 0
            self.rx_cnt = 0
        else:
            self.rx_cnt += 1

    def _tap_crc(self, direction: str, bit: int) -> None:
        for c in self.crc_decls:
            if c.tap_dir == direction:
                self.crc_vals[c.name] = _crc_step(self.crc_vals[c.name], c.poly, c.width, c.reflect, bit)

    def _eval_cond(self, cond: CondExpr) -> bool:
        k = cond.kind
        if k == "eof":
            res = self.flag_eof
        elif k == "not_eof":
            res = not self.flag_eof
        elif k == "arb_lost":
            res = self.flag_arb
        elif k == "tx_empty":
            res = len(self.tx_fifo) == 0
        elif k == "tx_not_empty":
            res = len(self.tx_fifo) > 0
        elif k == "tsr_has":
            res = self.tx_cnt != 0
        elif k == "diff_idle":
            if self._diff_rx_pins is not None:
                v0 = self._read_pin(self._diff_rx_pins[0])
                v1 = self._read_pin(self._diff_rx_pins[1])
                res = (v0 == v1)
            else:
                res = True
        elif k == "pin_high":
            assert cond.arg is not None
            res = self._read_pin(cond.arg) == 1
        elif k == "pin_low":
            assert cond.arg is not None
            res = self._read_pin(cond.arg) == 0
        elif k == "clc_hit":
            res = False
        elif k in ("dec_nz", "dec_jz"):
            assert cond.arg is not None
            cur = self.counters.get(cond.arg, 0)
            if cur != 0:
                self.counters[cond.arg] = (cur - 1) & 0xFFFF
                res = (k == "dec_nz")
            else:
                res = (k == "dec_jz")
        else:
            raise ValueError(f"unsupported condition in ref_interp: {k!r}")
        return (not res) if cond.negated else res

    def _exec_stmts(self, stmts: List[Stmt]) -> None:
        for s in stmts:
            self._exec_stmt(s)

    def _exec_stmt(self, s: Stmt) -> None:
        if isinstance(s, DriveStmt):
            self._charge_step()
            # Keep existing OE for push_pull/bidir unless pin is open_drain (which keeps oe=1)
            cur_oe = self.pin_oe[s.pin]
            self._record_pin(s.pin, s.value, cur_oe)

        elif isinstance(s, ToggleStmt):
            self._charge_step()
            cur_out = self.pin_out[s.pin]
            cur_oe = self.pin_oe[s.pin]
            self._record_pin(s.pin, 1 ^ cur_out, cur_oe)

        elif isinstance(s, ReleaseStmt):
            self._charge_step()
            p = self.pins_by_name[s.pin]
            if p.mode == "open_drain":
                self._record_pin(s.pin, 1, self.pin_oe[s.pin])
            else:
                self._record_pin(s.pin, self.pin_out[s.pin], 0)

        elif isinstance(s, PulseStmt):
            d_clks = self._duration_to_clks(s.duration)
            self._charge_step(clks=d_clks)
            self._record_pin(s.pin, s.value, self.pin_oe[s.pin], duration=s.duration)

        elif isinstance(s, DelayStmt):
            d_clks = self._duration_to_clks(s.duration)
            self._charge_step(clks=d_clks)

        elif isinstance(s, EnableOeStmt):
            self._charge_step()
            for pn in s.pins:
                self._record_pin(pn, self.pin_out[pn], 1)

        elif isinstance(s, TristateStmt):
            self._charge_step()
            for pn in s.pins:
                self._record_pin(pn, self.pin_out[pn], 0)

        elif isinstance(s, DriveDiffStmt):
            self._charge_step()
            pair = tuple(s.pins) if len(s.pins) == 2 else self._diff_tx_pins
            if pair is not None:
                if s.val in ("1", "j"):
                    self._record_pin(pair[0], 1, self.pin_oe[pair[0]])
                    self._record_pin(pair[1], 0, self.pin_oe[pair[1]])
                else:
                    self._record_pin(pair[0], 0, self.pin_oe[pair[0]])
                    self._record_pin(pair[1], 1, self.pin_oe[pair[1]])

        elif isinstance(s, DriveSe0Stmt):
            self._charge_step()
            pair = tuple(s.pins) if len(s.pins) == 2 else self._diff_tx_pins
            if pair is not None:
                self._record_pin(pair[0], 0, self.pin_oe[pair[0]])
                self._record_pin(pair[1], 0, self.pin_oe[pair[1]])

        elif isinstance(s, IdleDiffStmt):
            self._charge_step()
            pair = tuple(s.pins) if len(s.pins) == 2 else self._diff_tx_pins
            if pair is not None:
                self._record_pin(pair[0], 0, 0)
                self._record_pin(pair[1], 0, 0)

        elif isinstance(s, ShiftOutStmt):
            d_clks = self._duration_to_clks(s.duration) if s.duration is not None else None
            self._charge_step(clks=d_clks)
            bit = self._tsr_bit()
            out_bit = (1 ^ bit) if s.inv else bit
            if s.crc:
                self._tap_crc("tx", bit)
            self._record_pin(s.pin, out_bit, self.pin_oe[s.pin], duration=s.duration)
            if not s.peek:
                self._shift_tsr()

        elif isinstance(s, ShiftOutManchesterStmt):
            pair = tuple(s.pins) if len(s.pins) == 2 else self._diff_tx_pins
            bit = self._tsr_bit()
            # Phase 1: (~bit, bit) + optional CRC tap
            self._charge_step()
            if s.crc:
                self._tap_crc("tx", bit)
            if pair is not None:
                self._record_pin(pair[0], 1 ^ bit, self.pin_oe[pair[0]])
                self._record_pin(pair[1], bit, self.pin_oe[pair[1]])
            # Phase 2: (bit, ~bit) + shift TSR
            self._charge_step()
            if pair is not None:
                self._record_pin(pair[0], bit, self.pin_oe[pair[0]])
                self._record_pin(pair[1], 1 ^ bit, self.pin_oe[pair[1]])
            self._shift_tsr()

        elif isinstance(s, ShiftInStmt):
            self._charge_step()
            raw = self._read_pin(s.pin, consume_queue=True)
            bit = (1 ^ raw) if s.inv else raw
            if s.crc:
                self._tap_crc("rx", bit)
            self._shift_rsr(bit)

        elif isinstance(s, ShiftInDiffStmt):
            self._charge_step()
            pair = tuple(s.pins) if len(s.pins) == 2 else self._diff_rx_pins
            assert pair is not None
            vp = self._read_pin(pair[0], consume_queue=True)
            vn = self._read_pin(pair[1], consume_queue=True)
            if vp == vn:
                self.flag_eof = True
            else:
                self.flag_eof = False
                if s.crc:
                    self._tap_crc("rx", vp)
                self._shift_rsr(vp)

        elif isinstance(s, RxClearStmt):
            self._charge_step()
            self.rsr = 0
            self.rx_cnt = 0

        elif isinstance(s, ArbCheckStmt):
            self._charge_step()
            pn = s.pin or (self.driven_pins[0] if self.driven_pins else None)
            if pn is not None:
                in_v = self._read_pin(pn, consume_queue=True)
                out_v = self.pin_out.get(pn, 0)
                self.flag_arb = (in_v != out_v)

        elif isinstance(s, PullStmt):
            self._charge_step()
            if self.tx_fifo:
                self.tsr = self.tx_fifo.popleft()
                self.tx_cnt = self.td.tx_bits
                self.tx_consumed += 1
            elif s.blocking:
                # Blocking pull with empty FIFO stalls indefinitely -> hit step limit cleanly
                self.step_limit_hit = True
                raise _StepLimitSignal()

        elif isinstance(s, PushStmt):
            self._charge_step()
            self.rx_fifo.append(self.rsr & 0xFFFF)
            self.rsr = 0
            self.rx_cnt = 0

        elif isinstance(s, CrcInitStmt):
            self._charge_step()
            for c in self.crc_decls:
                mask = 0xFFFFFFFF if c.width == 32 else ((1 << c.width) - 1)
                self.crc_vals[c.name] = c.init & mask

        elif isinstance(s, IrqStmt):
            self._charge_step()
            self.irq = True
            if s.host:
                self.host_irq = True

        elif isinstance(s, HaltStmt):
            self._charge_step()
            self.halted = True
            raise _HaltSignal()

        elif isinstance(s, RestartStmt):
            self._charge_step()
            raise _RestartSignal()

        elif isinstance(s, BreakStmt):
            self._charge_step()
            raise _BreakSignal()

        elif isinstance(s, WaitStmt):
            # Poll until condition holds (bounded by max_steps)
            if s.kind == "tx":
                while not self.tx_fifo:
                    self._charge_step()
                self._charge_step()
            elif s.kind in ("high", "low"):
                assert s.target is not None
                want = 1 if s.kind == "high" else 0
                while True:
                    self._charge_step()
                    if self._read_pin(s.target) == want:
                        break
            elif s.kind in ("rise", "fall"):
                assert s.target is not None
                prev = self._prev_in.get(s.target, self._read_pin(s.target))
                while True:
                    self._charge_step()
                    cur = self._read_pin(s.target)
                    if s.kind == "rise" and prev == 0 and cur == 1:
                        break
                    if s.kind == "fall" and prev == 1 and cur == 0:
                        break
                    prev = cur
            elif s.kind in ("diff_active", "diff_idle"):
                pair = tuple(s.pins) if len(s.pins) == 2 else self._diff_rx_pins
                assert pair is not None
                while True:
                    self._charge_step()
                    v0 = self._read_pin(pair[0])
                    v1 = self._read_pin(pair[1])
                    if s.kind == "diff_active" and v0 != v1:
                        break
                    if s.kind == "diff_idle" and v0 == v1:
                        break
            elif s.kind == "trigger":
                # Single-thread ref_interp assumes trigger fires when stimulus reaches it
                self._charge_step()

        elif isinstance(s, CounterDeclStmt):
            self._charge_step()
            self.counters[s.name] = 0 if s.init is None else int(s.init)

        elif isinstance(s, SetCounterStmt):
            self._charge_step()
            self.counters[s.name] = int(s.value)

        elif isinstance(s, (EmitEventStmt, WaitEventStmt, WaitDpllStmt)):
            self._charge_step()

        elif isinstance(s, RepeatStmt):
            cnt = self.counters.get(s.count, 0) if isinstance(s.count, str) else int(s.count)
            try:
                for _ in range(cnt):
                    self._exec_stmts(s.body)
            except _BreakSignal:
                pass

        elif isinstance(s, LoopStmt):
            try:
                while True:
                    self._exec_stmts(s.body)
            except _BreakSignal:
                pass

        elif isinstance(s, DoWhileStmt):
            try:
                while True:
                    self._exec_stmts(s.body)
                    if not self._eval_cond(s.cond):
                        break
            except _BreakSignal:
                pass

        elif isinstance(s, WhileStmt):
            try:
                while self._eval_cond(s.cond):
                    self._exec_stmts(s.body)
            except _BreakSignal:
                pass

        elif isinstance(s, IfStmt):
            if self._eval_cond(s.cond):
                self._exec_stmts(s.then_body)
            elif s.else_body:
                self._exec_stmts(s.else_body)

        elif isinstance(s, AtRateStmt):
            start_clk = self.clk_cycle
            self._exec_stmts(s.body)
            # Advance clock to the end of the target bit period if body was shorter
            if s.rate.kind in ("protocol_bitrate", "protocol_bit_time"):
                if self.ast.bitrate_hz:
                    target_clks = self.ast.clock_hz / self.ast.bitrate_hz
                    if self.clk_cycle - start_clk < target_clks:
                        self.clk_cycle = start_clk + target_clks
            else:
                target_clks = self.ast.clock_hz / s.rate.to_hz()
                if self.clk_cycle - start_clk < target_clks:
                    self.clk_cycle = start_clk + target_clks

        else:
            raise ValueError(f"unsupported statement in ref_interp: {type(s).__name__}")

    def run(self) -> ThreadRefResult:
        try:
            while True:
                try:
                    self._exec_stmts(self.td.body)
                    break
                except _RestartSignal:
                    continue
        except (_HaltSignal, _StepLimitSignal):
            pass

        pin_final: Dict[str, str] = {}
        for pn in self.driven_pins:
            p = self.pins_by_name[pn]
            _, _, st = _obs_state(p.mode, self.pin_out[pn], self.pin_oe[pn])
            pin_final[pn] = st

        return ThreadRefResult(
            thread_name=self.td.name,
            tid=self.tid,
            halted=self.halted,
            step_limit_hit=self.step_limit_hit,
            irq=self.irq,
            host_irq=self.host_irq,
            steps_executed=self.steps,
            total_ticks=self.tick,
            total_clks=self.clk_cycle,
            rx_fifo=list(self.rx_fifo),
            tx_consumed=self.tx_consumed,
            tsr=self.tsr,
            tx_cnt=self.tx_cnt,
            rsr=self.rsr,
            rx_cnt=self.rx_cnt,
            flag_eof=self.flag_eof,
            flag_arb=self.flag_arb,
            driven_pins=list(self.driven_pins),
            pin_init_state=dict(self.pin_init_state),
            pin_final_state=pin_final,
            pin_events=list(self.pin_events),
            per_pin_transitions={k: list(v) for k, v in self.per_pin_transitions.items()},
            timed_pulses=list(self.timed_pulses),
            crc_values=dict(self.crc_vals),
            od_violations=self.od_violations,
        )


def interpret_protocol(
    ast: ProtocolAST,
    tx_fifos: Optional[Dict[Union[str, int], Sequence[int]]] = None,
    pin_stimulus: PinStimulus = None,
    sample_queues: Optional[Dict[Union[str, int], Dict[str, Sequence[int]]]] = None,
    step_clks: Optional[Dict[Union[str, int], float]] = None,
    wheel_d: Optional[Dict[Union[str, int], float]] = None,
    max_steps: int = 20000,
) -> ProtocolRefResult:
    """Execute all threads in `ast` sequentially using the reference AST interpreter."""
    tx_map = tx_fifos or {}
    sq_map = sample_queues or {}
    sc_map = step_clks or {}
    wd_map = wheel_d or {}

    by_tid: Dict[int, ThreadRefResult] = {}
    by_name: Dict[str, ThreadRefResult] = {}

    for tid, td in enumerate(ast.threads):
        words = tx_map.get(td.name, tx_map.get(tid, ()))
        s_queues = sq_map.get(td.name, sq_map.get(tid, None))
        sc = float(sc_map.get(td.name, sc_map.get(tid, 4.0)))
        wd = float(wd_map.get(td.name, wd_map.get(tid, 4.0)))
        interp = _ThreadRefInterpreter(
            ast=ast,
            td=td,
            tid=tid,
            tx_words=words,
            pin_stimulus=pin_stimulus,
            sample_queues=s_queues,
            step_clks=sc,
            wheel_d=wd,
            max_steps=max_steps,
        )
        res = interp.run()
        by_tid[tid] = res
        by_name[td.name] = res

    return ProtocolRefResult(
        protocol_name=ast.name,
        threads=by_tid,
        threads_by_name=by_name,
    )


# =============================================================================
# Direct AST Boolean Evaluator for Pin-CLC Triggers & Wildcard TCAM Reflexes
# =============================================================================
def eval_bool_ast(
    expr: BoolExpr,
    cur_pins: Dict[str, int],
    prev_pins: Dict[str, int],
    clc_outs: Dict[str, int],
) -> int:
    """Directly evaluate a `TriggerDecl.expr` AST node without LUT4 synthesis."""
    if isinstance(expr, BoolLit):
        return expr.value & 1
    if isinstance(expr, PinRef):
        if not expr.prev and expr.name in clc_outs:
            return clc_outs[expr.name] & 1
        src = prev_pins if expr.prev else cur_pins
        return int(src.get(expr.name, 0)) & 1
    if isinstance(expr, UnaryNot):
        return 1 ^ eval_bool_ast(expr.operand, cur_pins, prev_pins, clc_outs)
    if isinstance(expr, BinaryBool):
        lv = eval_bool_ast(expr.left, cur_pins, prev_pins, clc_outs)
        rv = eval_bool_ast(expr.right, cur_pins, prev_pins, clc_outs)
        if expr.op == "&":
            return lv & rv
        if expr.op == "|":
            return lv | rv
        if expr.op == "^":
            return lv ^ rv
    raise ValueError(f"unsupported boolean AST node: {type(expr).__name__}")


def eval_triggers_and_reflexes(
    ast: ProtocolAST,
    uio_timeline: Sequence[int],
    init_prev_uio: int = 0,
) -> FrontEndRefResult:
    """Evaluate all `trigger` and `reflex` AST declarations directly on a 60 MHz `uio_s2` timeline.

    `uio_timeline[k]` is the 8-bit `uio_s2` pin vector observed at posedge `k`.
    Directly mirrors the AST semantics and 1-cycle sequential register updates of
    Pin-CLC sustain counters and TCAM state/overrides without calling `lut_synth.py`.
    """
    pins_by_name: Dict[str, PinDecl] = {p.name: p for p in ast.pins}
    thread_ids: Dict[str, int] = {td.name: idx for idx, td in enumerate(ast.threads)}
    trig_idx_by_name: Dict[str, int] = {tr.name: idx for idx, tr in enumerate(ast.triggers)}

    prev_uio = init_prev_uio & 0x3F
    n_clcs = len(ast.triggers)
    clc_scnt = [0] * n_clcs
    clc_out = [0] * n_clcs
    clc_latched = 0

    tcam_state = 0
    tcam_hit_mask = 0
    tcam_fire_cnt = 0
    ovr_hold_en = 0
    ovr_hold_out = 0
    ovr_hold_oe = 0
    ovr_pulse_en = 0
    ovr_pulse_out = 0
    ovr_pulse_oe = 0

    clc_out_trace: List[int] = []
    clc_fire_trace: List[int] = []
    tcam_state_trace: List[int] = []
    ovr_out_trace: List[int] = []
    ovr_oe_trace: List[int] = []
    ovr_en_trace: List[int] = []
    trap_events: List[Tuple[int, int]] = []

    for cyc, uio_cur in enumerate(uio_timeline):
        uio_cur &= 0xFF
        cur_map: Dict[str, int] = {}
        prev_map: Dict[str, int] = {}
        for p in ast.pins:
            if p.bank == "uio":
                cur_map[p.name] = (uio_cur >> p.index) & 1
                if p.index <= 5:
                    prev_map[p.name] = (prev_uio >> p.index) & 1

        # Current registered CLC outputs available for chaining (CLC0) and TCAM key (CLC0..1)
        clc_name_vals: Dict[str, int] = {
            tr.name: clc_out[i] for i, tr in enumerate(ast.triggers)
        }

        # 1. Evaluate all Pin-CLC trigger boolean ASTs combinationally -> register next state
        next_clc_out = list(clc_out)
        next_clc_scnt = list(clc_scnt)
        fire_mask = 0
        for i, tr in enumerate(ast.triggers):
            # Only trigger 0 can be chained in hardware; expose prior trigger 0 value
            chain_env = {ast.triggers[0].name: clc_out[0]} if (i > 0 and ast.triggers) else {}
            raw = eval_bool_ast(tr.expr, cur_map, prev_map, chain_env)
            if raw:
                if tr.sustain <= 1 or (clc_scnt[i] + 1 >= tr.sustain):
                    next_clc_out[i] = 1
                    if not clc_out[i]:
                        fire_mask |= 1 << i
                        clc_latched |= 1 << i
                    next_clc_scnt[i] = min(127, clc_scnt[i] + 1)
                else:
                    next_clc_scnt[i] = clc_scnt[i] + 1
                    next_clc_out[i] = 0
            else:
                next_clc_scnt[i] = 0
                next_clc_out[i] = 0

        # 2. Evaluate TCAM Reflex AST rules in priority order (0..5) against current state
        next_ovr_pulse_en = 0
        next_ovr_pulse_out = ovr_pulse_out
        next_ovr_pulse_oe = ovr_pulse_oe
        next_ovr_hold_en = ovr_hold_en
        next_ovr_hold_out = ovr_hold_out
        next_ovr_hold_oe = ovr_hold_oe
        next_tcam_state = tcam_state

        winner: Optional[Tuple[int, ReflexDecl]] = None
        for ridx, rdecl in enumerate(ast.reflexes):
            if rdecl.state is not None and rdecl.state != tcam_state:
                continue
            matched = True
            for cond in rdecl.conditions:
                if cond.kind == "pin":
                    if cur_map.get(cond.name, 0) != cond.value:
                        matched = False
                        break
                elif cond.kind == "prev_pin":
                    if prev_map.get(cond.name, 0) != cond.value:
                        matched = False
                        break
                elif cond.kind == "trigger":
                    cidx = trig_idx_by_name[cond.name]
                    if clc_out[cidx] != cond.value:
                        matched = False
                        break
            if matched:
                winner = (ridx, rdecl)
                break

        if winner is not None:
            ridx, rdecl = winner
            tcam_hit_mask |= 1 << ridx
            tcam_fire_cnt = min(255, tcam_fire_cnt + 1)
            act = rdecl.action
            if act.drive_pin is not None:
                pidx = pins_by_name[act.drive_pin].index
                bit = 1 << pidx
                oval = act.drive_val or 0
                oeval = act.drive_oe if act.drive_oe is not None else 1
                if act.hold:
                    next_ovr_hold_en |= bit
                    next_ovr_hold_out = (next_ovr_hold_out & ~bit) | (bit if oval else 0)
                    next_ovr_hold_oe = (next_ovr_hold_oe & ~bit) | (bit if oeval else 0)
                else:
                    next_ovr_pulse_en |= bit
                    next_ovr_pulse_out = (next_ovr_pulse_out & ~bit) | (bit if oval else 0)
                    next_ovr_pulse_oe = (next_ovr_pulse_oe & ~bit) | (bit if oeval else 0)
            if act.release_pin is not None:
                pidx = pins_by_name[act.release_pin].index
                next_ovr_hold_en &= ~(1 << pidx)
            if act.next_state is not None:
                next_tcam_state = act.next_state & 0x3
            if act.trap_thread is not None:
                trap_events.append((cyc, thread_ids[act.trap_thread]))

        # Commit sequential state for posedge `cyc`
        prev_uio = uio_cur & 0x3F
        clc_out = next_clc_out
        clc_scnt = next_clc_scnt
        tcam_state = next_tcam_state
        ovr_hold_en = next_ovr_hold_en
        ovr_hold_out = next_ovr_hold_out
        ovr_hold_oe = next_ovr_hold_oe
        ovr_pulse_en = next_ovr_pulse_en
        ovr_pulse_out = next_ovr_pulse_out
        ovr_pulse_oe = next_ovr_pulse_oe

        clc_mask = sum((clc_out[i] << i) for i in range(n_clcs))
        clc_out_trace.append(clc_mask)
        clc_fire_trace.append(fire_mask)
        tcam_state_trace.append(tcam_state)

        eff_en = ovr_pulse_en | ovr_hold_en
        eff_out = 0
        eff_oe = 0
        for b in range(8):
            if (ovr_pulse_en >> b) & 1:
                eff_out |= ((ovr_pulse_out >> b) & 1) << b
                eff_oe |= ((ovr_pulse_oe >> b) & 1) << b
            elif (ovr_hold_en >> b) & 1:
                eff_out |= ((ovr_hold_out >> b) & 1) << b
                eff_oe |= ((ovr_hold_oe >> b) & 1) << b
        ovr_en_trace.append(eff_en)
        ovr_out_trace.append(eff_out)
        ovr_oe_trace.append(eff_oe)

    return FrontEndRefResult(
        clc_out_trace=clc_out_trace,
        clc_fire_trace=clc_fire_trace,
        clc_latched=clc_latched,
        tcam_hit_mask=tcam_hit_mask,
        tcam_fire_cnt=tcam_fire_cnt,
        tcam_final_state=tcam_state,
        tcam_state_trace=tcam_state_trace,
        ovr_out_trace=ovr_out_trace,
        ovr_oe_trace=ovr_oe_trace,
        ovr_en_trace=ovr_en_trace,
        trap_events=trap_events,
    )
