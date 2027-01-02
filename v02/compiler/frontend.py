"""
BRAAVOS v0.2 VLIW Protocol Compiler — `.bproto` Language Frontend (Lexer, Parser, AST).

Zero external dependencies (Python stdlib only). Produces a typed AST with
1-indexed line/column `SourceLoc` annotations on every declaration and statement.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Tuple, Union

from .errors import ParseError, SourceLoc


# =============================================================================
# Parser Complexity & Numeric Sanity Bounds (L1 / L2)
# =============================================================================
MAX_NESTING_DEPTH: int = 64
MAX_STMT_COUNT: int = 8192
MIN_CLOCK_HZ: float = 1.0
MAX_CLOCK_HZ: float = 1e12
MAX_BIT_TIME_NS: float = 1e15
MAX_CYCLE_COUNT: float = 1e12


# =============================================================================
# Units & Physical Quantities
# =============================================================================
RATE_UNITS: Dict[str, float] = {
    "hz": 1.0,
    "khz": 1e3,
    "mhz": 1e6,
    "bps": 1.0,
    "kbps": 1e3,
    "mbps": 1e6,
}

TIME_UNITS_NS: Dict[str, float] = {
    "ns": 1.0,
    "us": 1e3,
    "ms": 1e6,
    "s": 1e9,
}

DISCRETE_UNITS: Dict[str, str] = {
    "cycle": "cycles",
    "cycles": "cycles",
    "clk": "cycles",
    "clks": "cycles",
    "slot": "slots",
    "slots": "slots",
    "tick": "ticks",
    "ticks": "ticks",
    "bit": "bits",
    "bits": "bits",
}


@dataclass(frozen=True)
class Quantity:
    """Typed frequency, duration, or discrete cycle/slot/tick/bit quantity."""

    value: float
    unit: str
    loc: Optional[SourceLoc] = None

    @property
    def kind(self) -> str:
        u = self.unit.lower()
        if u in RATE_UNITS:
            return "rate"
        if u in TIME_UNITS_NS:
            return "time"
        if u in DISCRETE_UNITS:
            return DISCRETE_UNITS[u]
        if u in ("protocol_bitrate", "protocol_bit_time"):
            return u
        return "unknown"

    def to_hz(self) -> float:
        u = self.unit.lower()
        if u in RATE_UNITS:
            hz = self.value * RATE_UNITS[u]
            if not math.isfinite(hz) or hz <= 0.0:
                raise ParseError(f"rate must be finite and > 0 (got {self})", self.loc)
            return hz
        if u in TIME_UNITS_NS:
            ns = self.value * TIME_UNITS_NS[u]
            if not math.isfinite(ns) or ns <= 0.0:
                raise ParseError(f"period must be finite and > 0 (got {self})", self.loc)
            hz = 1e9 / ns
            if not math.isfinite(hz) or hz <= 0.0:
                raise ParseError(f"rate out of finite positive range (got {self})", self.loc)
            return hz
        raise ParseError(f"cannot convert unit {self.unit!r} to frequency", self.loc)

    def to_ns(self) -> float:
        u = self.unit.lower()
        if u in TIME_UNITS_NS:
            ns = self.value * TIME_UNITS_NS[u]
            if not math.isfinite(ns) or ns <= 0.0:
                raise ParseError(f"period must be finite and > 0 (got {self})", self.loc)
            return ns
        if u in RATE_UNITS:
            hz = self.value * RATE_UNITS[u]
            if not math.isfinite(hz) or hz <= 0.0:
                raise ParseError(f"rate must be finite and > 0 (got {self})", self.loc)
            ns = 1e9 / hz
            if not math.isfinite(ns) or ns <= 0.0:
                raise ParseError(f"period out of finite positive range (got {self})", self.loc)
            return ns
        raise ParseError(f"cannot convert unit {self.unit!r} to time", self.loc)

    def __str__(self) -> str:
        if self.unit in ("protocol_bitrate", "protocol_bit_time"):
            return self.unit.replace("protocol_", "")
        if math.isfinite(self.value) and self.value == math.trunc(self.value) and abs(self.value) < 1e18:
            return f"{int(self.value)} {self.unit}"
        return f"{self.value:g} {self.unit}"


# =============================================================================
# Boolean Expression AST (for `trigger` Pin-CLC LUT4 synthesis)
# =============================================================================
class BoolExpr:
    loc: Optional[SourceLoc]


@dataclass(frozen=True)
class BoolLit(BoolExpr):
    value: int
    loc: Optional[SourceLoc] = None


@dataclass(frozen=True)
class PinRef(BoolExpr):
    name: str
    prev: bool = False
    loc: Optional[SourceLoc] = None


@dataclass(frozen=True)
class UnaryNot(BoolExpr):
    operand: BoolExpr
    loc: Optional[SourceLoc] = None


@dataclass(frozen=True)
class BinaryBool(BoolExpr):
    op: str  # "&", "|", "^"
    left: BoolExpr
    right: BoolExpr
    loc: Optional[SourceLoc] = None


# =============================================================================
# Declarations & Statements AST
# =============================================================================
@dataclass
class PinDecl:
    name: str
    bank: str           # "uio", "uo", "ui"
    index: int          # 0..7 for uio, 0..5 for uo, 0..4 for ui
    mode: str           # "push_pull", "open_drain", "input", "bidir"
    init: Optional[Union[int, str]] = None  # 0, 1, "hiz", or None
    loc: Optional[SourceLoc] = None


@dataclass
class CrcDecl:
    name: str
    width: int
    poly: int
    init: int
    reflect: bool
    tap_dir: str        # "tx" or "rx"
    tap_thread: str
    loc: Optional[SourceLoc] = None


@dataclass
class TriggerDecl:
    name: str
    expr: BoolExpr
    sustain: int = 1
    edge_only: bool = False
    loc: Optional[SourceLoc] = None


@dataclass
class ReflexCond:
    kind: str           # "pin", "prev_pin", "trigger"
    name: str
    value: int          # 0 or 1
    loc: Optional[SourceLoc] = None


@dataclass
class ReflexAction:
    drive_pin: Optional[str] = None
    drive_val: Optional[int] = None
    drive_oe: Optional[int] = None
    hold: bool = False
    release_pin: Optional[str] = None
    next_state: Optional[int] = None
    trap_thread: Optional[str] = None
    capture_ts: bool = False
    loc: Optional[SourceLoc] = None


@dataclass
class ReflexDecl:
    name: str
    conditions: List[ReflexCond]
    state: Optional[int]
    action: ReflexAction
    loc: Optional[SourceLoc] = None


@dataclass
class CondExpr:
    kind: str           # "eof", "not_eof", "arb_lost", "tx_empty", "tx_not_empty",
                        # "tsr_has", "diff_idle", "clc_hit", "pin_high", "pin_low"
    arg: Optional[str] = None
    negated: bool = False
    loc: Optional[SourceLoc] = None


class Stmt:
    loc: Optional[SourceLoc]


@dataclass
class DriveStmt(Stmt):
    pin: str
    value: int
    loc: Optional[SourceLoc] = None


@dataclass
class ToggleStmt(Stmt):
    pin: str
    loc: Optional[SourceLoc] = None


@dataclass
class ReleaseStmt(Stmt):
    pin: str
    loc: Optional[SourceLoc] = None


@dataclass
class DriveDiffStmt(Stmt):
    val: str            # "0", "1", "j", "k"
    pins: List[str] = field(default_factory=list)
    loc: Optional[SourceLoc] = None


@dataclass
class DriveSe0Stmt(Stmt):
    pins: List[str] = field(default_factory=list)
    loc: Optional[SourceLoc] = None


@dataclass
class IdleDiffStmt(Stmt):
    pins: List[str] = field(default_factory=list)
    loc: Optional[SourceLoc] = None


@dataclass
class TristateStmt(Stmt):
    pins: List[str]
    loc: Optional[SourceLoc] = None


@dataclass
class EnableOeStmt(Stmt):
    pins: List[str]
    loc: Optional[SourceLoc] = None


@dataclass
class ShiftOutStmt(Stmt):
    pin: str
    inv: bool = False
    peek: bool = False
    crc: bool = False
    duration: Optional[Quantity] = None
    loc: Optional[SourceLoc] = None


@dataclass
class ShiftOutManchesterStmt(Stmt):
    pins: List[str]
    crc: bool = False
    loc: Optional[SourceLoc] = None


@dataclass
class ShiftInStmt(Stmt):
    pin: str
    inv: bool = False
    crc: bool = False
    loc: Optional[SourceLoc] = None


@dataclass
class ShiftInDiffStmt(Stmt):
    pins: List[str] = field(default_factory=list)
    crc: bool = False
    loc: Optional[SourceLoc] = None


@dataclass
class RxClearStmt(Stmt):
    loc: Optional[SourceLoc] = None


@dataclass
class ArbCheckStmt(Stmt):
    pin: Optional[str] = None
    loc: Optional[SourceLoc] = None


@dataclass
class PullStmt(Stmt):
    blocking: bool = False
    loc: Optional[SourceLoc] = None


@dataclass
class PushStmt(Stmt):
    loc: Optional[SourceLoc] = None


@dataclass
class CrcInitStmt(Stmt):
    loc: Optional[SourceLoc] = None


@dataclass
class IrqStmt(Stmt):
    host: bool = False
    loc: Optional[SourceLoc] = None


@dataclass
class HaltStmt(Stmt):
    loc: Optional[SourceLoc] = None


@dataclass
class RestartStmt(Stmt):
    loc: Optional[SourceLoc] = None


@dataclass
class BreakStmt(Stmt):
    loc: Optional[SourceLoc] = None


@dataclass
class WaitStmt(Stmt):
    kind: str           # "high", "low", "rise", "fall", "diff_active", "diff_idle", "tx", "trigger"
    target: Optional[str] = None
    pins: List[str] = field(default_factory=list)
    loc: Optional[SourceLoc] = None


@dataclass
class PulseStmt(Stmt):
    pin: str
    value: int
    duration: Quantity
    loc: Optional[SourceLoc] = None


@dataclass
class DelayStmt(Stmt):
    duration: Quantity
    loc: Optional[SourceLoc] = None


@dataclass
class DpllDecl:
    name: str
    unit: Optional[int] = None
    pin_p: str = ""
    pin_n: Optional[str] = None
    rate: Optional[Quantity] = None
    step: Optional[int] = None
    manchester: bool = False
    diff: Optional[bool] = None
    start_mode: str = "free"       # "free", "any", "fall", "carrier"
    kp_shift: int = 0
    ki_en: bool = False
    ki_shift: int = 0
    invert: bool = False
    eof_thresh: int = 4
    win_cfg: int = 0
    phase: int = 0
    enable: bool = True
    loc: Optional[SourceLoc] = None


@dataclass
class EventDecl:
    src_thread: str
    dst_thread: str
    action: str = "wake"           # "wake", "start", "trap", "wake_dma"
    name: Optional[str] = None
    loc: Optional[SourceLoc] = None


@dataclass
class DmaDecl:
    name: str
    channel: Optional[int] = None
    thread: str = ""
    direction: str = "sram_to_tx"  # "sram_to_tx" or "rx_to_sram"
    base: int = 0
    length: int = 64
    sram: str = "be"               # "be" or "la"
    wrap: bool = False
    xbar_trigger: bool = False
    start: bool = True
    loc: Optional[SourceLoc] = None


@dataclass
class GlitchFilterEntry:
    pin: str
    bypass: bool = False
    maj3: bool = False
    deglitch: bool = False
    thresh: int = 2
    loc: Optional[SourceLoc] = None


@dataclass
class GlitchFilterDecl:
    entries: List[GlitchFilterEntry] = field(default_factory=list)
    loc: Optional[SourceLoc] = None


@dataclass
class PairCompareDecl:
    enable: bool = True
    window: Optional[int] = None
    window_qty: Optional[Quantity] = None
    threads: List[str] = field(default_factory=list)
    loc: Optional[SourceLoc] = None


@dataclass
class AutoFuzzerDecl:
    triggers: List[str] = field(default_factory=list)
    match_all: bool = False
    pins: List[str] = field(default_factory=list)
    fault_mode: str = "bitflip"    # bitflip, stuck0, stuck1, clk_stretch, pulse_shorten, force_z
    delay: Optional[int] = None
    delay_qty: Optional[Quantity] = None
    width: Optional[int] = None
    width_qty: Optional[Quantity] = None
    holdoff: Optional[int] = None
    holdoff_qty: Optional[Quantity] = None
    max_shots: int = 1
    auto_rearm: bool = False
    idle_pol: int = 0
    stretch_sync: bool = False
    la_trigger: str = "off"        # off, on_cond, on_fault, both
    arm: bool = True
    loc: Optional[SourceLoc] = None


@dataclass
class WaitDpllStmt(Stmt):
    channel: Union[int, str]
    eof: bool = False
    loc: Optional[SourceLoc] = None


@dataclass
class EmitEventStmt(Stmt):
    loc: Optional[SourceLoc] = None


@dataclass
class WaitEventStmt(Stmt):
    loc: Optional[SourceLoc] = None


@dataclass
class CounterDeclStmt(Stmt):
    name: str
    init: Optional[int] = None
    reg_hint: Optional[str] = None  # optional "X" or "Y"
    loc: Optional[SourceLoc] = None


@dataclass
class SetCounterStmt(Stmt):
    name: str
    value: int
    loc: Optional[SourceLoc] = None


@dataclass
class RepeatStmt(Stmt):
    count: Union[int, str]
    body: List[Stmt]
    loc: Optional[SourceLoc] = None


@dataclass
class LoopStmt(Stmt):
    body: List[Stmt]
    loc: Optional[SourceLoc] = None


@dataclass
class DoWhileStmt(Stmt):
    body: List[Stmt]
    cond: CondExpr
    loc: Optional[SourceLoc] = None


@dataclass
class WhileStmt(Stmt):
    cond: CondExpr
    body: List[Stmt]
    loc: Optional[SourceLoc] = None


@dataclass
class IfStmt(Stmt):
    cond: CondExpr
    then_body: List[Stmt]
    else_body: List[Stmt] = field(default_factory=list)
    loc: Optional[SourceLoc] = None


@dataclass
class AtRateStmt(Stmt):
    rate: Quantity
    body: List[Stmt]
    loc: Optional[SourceLoc] = None


@dataclass
class TrapBlock:
    label: str
    body: List[Stmt]
    loc: Optional[SourceLoc] = None


@dataclass
class ThreadDecl:
    name: str
    mode: str = "txrx"
    tx_bits: int = 8
    rx_bits: int = 8
    order: str = "msb"
    autopull: bool = False
    autopush: bool = False
    oversample: Optional[int] = None
    step_rate: Optional[Quantity] = None
    div: Optional[int] = None
    min_share: Optional[float] = None
    max_gap: Optional[int] = None
    on_trap_label: Optional[str] = None
    on_trap_triggers: List[str] = field(default_factory=list)
    body: List[Stmt] = field(default_factory=list)
    traps: List[TrapBlock] = field(default_factory=list)
    loc: Optional[SourceLoc] = None


@dataclass
class ProtocolAST:
    name: str
    clock_hz: float = 60_000_000.0
    bitrate_hz: Optional[float] = None
    bit_time_ns: Optional[float] = None
    wheel: Optional[List[int]] = None
    pins: List[PinDecl] = field(default_factory=list)
    crcs: List[CrcDecl] = field(default_factory=list)
    triggers: List[TriggerDecl] = field(default_factory=list)
    reflexes: List[ReflexDecl] = field(default_factory=list)
    dplls: List[DpllDecl] = field(default_factory=list)
    events: List[EventDecl] = field(default_factory=list)
    dmas: List[DmaDecl] = field(default_factory=list)
    glitch_filters: List[GlitchFilterDecl] = field(default_factory=list)
    pair_compare: Optional[PairCompareDecl] = None
    auto_fuzzer: Optional[AutoFuzzerDecl] = None
    threads: List[ThreadDecl] = field(default_factory=list)
    loc: Optional[SourceLoc] = None
    decl_locs: Dict[str, SourceLoc] = field(default_factory=dict)


# =============================================================================
# Lexer
# =============================================================================
@dataclass(frozen=True)
class Token:
    kind: str
    value: str
    loc: SourceLoc


_SINGLE_CHAR_TOKENS = {
    "{": "LBRACE",
    "}": "RBRACE",
    "(": "LPAREN",
    ")": "RPAREN",
    "[": "LBRACK",
    "]": "RBRACK",
    ";": "SEMI",
    ":": "COLON",
    ",": "COMMA",
    "=": "EQ",
    "!": "BANG",
    "~": "TILDE",
    "&": "AMP",
    "|": "PIPE",
    "^": "CARET",
    ".": "DOT",
    "%": "PERCENT",
    "/": "SLASH",
}


def tokenize(source: str, filename: str = "<input>") -> List[Token]:
    tokens: List[Token] = []
    i = 0
    n = len(source)
    line = 1
    col = 1

    while i < n:
        ch = source[i]
        if ch in " \t\r":
            i += 1
            col += 1
            continue
        if ch == "\n":
            i += 1
            line += 1
            col = 1
            continue
        # Line comments: // or #
        if ch == "#" or (ch == "/" and i + 1 < n and source[i + 1] == "/"):
            while i < n and source[i] != "\n":
                i += 1
                col += 1
            continue
        # Block comments: /* ... */
        if ch == "/" and i + 1 < n and source[i + 1] == "*":
            start_loc = SourceLoc(line, col, filename)
            i += 2
            col += 2
            closed = False
            while i + 1 < n:
                if source[i] == "*" and source[i + 1] == "/":
                    i += 2
                    col += 2
                    closed = True
                    break
                if source[i] == "\n":
                    line += 1
                    col = 1
                else:
                    col += 1
                i += 1
            if not closed:
                raise ParseError("unterminated block comment", start_loc, source)
            continue

        loc = SourceLoc(line, col, filename)

        # Two-character operators
        if ch == "-" and i + 1 < n and source[i + 1] == ">":
            tokens.append(Token("ARROW", "->", loc))
            i += 2
            col += 2
            continue
        if ch == "=" and i + 1 < n and source[i + 1] == "=":
            tokens.append(Token("EQEQ", "==", loc))
            i += 2
            col += 2
            continue
        if ch == "!" and i + 1 < n and source[i + 1] == "=":
            tokens.append(Token("NEQ", "!=", loc))
            i += 2
            col += 2
            continue
        if ch == "&" and i + 1 < n and source[i + 1] == "&":
            tokens.append(Token("AMP", "&&", loc))
            i += 2
            col += 2
            continue
        if ch == "|" and i + 1 < n and source[i + 1] == "|":
            tokens.append(Token("PIPE", "||", loc))
            i += 2
            col += 2
            continue

        if ch in _SINGLE_CHAR_TOKENS:
            tokens.append(Token(_SINGLE_CHAR_TOKENS[ch], ch, loc))
            i += 1
            col += 1
            continue

        # Number literal (hex, bin, int, float)
        if ch.isdigit():
            start = i
            if ch == "0" and i + 1 < n and source[i + 1] in "xXbBoO":
                i += 2
                col += 2
                while i < n and (source[i].isalnum() or source[i] == "_"):
                    i += 1
                    col += 1
                tokens.append(Token("INT", source[start:i], loc))
            else:
                is_float = False
                while i < n and (source[i].isdigit() or source[i] == "_"):
                    i += 1
                    col += 1
                if i < n and source[i] == "." and i + 1 < n and source[i + 1].isdigit():
                    is_float = True
                    i += 1
                    col += 1
                    while i < n and (source[i].isdigit() or source[i] == "_"):
                        i += 1
                        col += 1
                tokens.append(Token("FLOAT" if is_float else "INT", source[start:i], loc))
            continue

        # Identifier / keyword
        if ch.isalpha() or ch == "_":
            start = i
            while i < n and (source[i].isalnum() or source[i] == "_"):
                i += 1
                col += 1
            tokens.append(Token("IDENT", source[start:i], loc))
            continue

        raise ParseError(f"unexpected character {ch!r}", loc, source)

    tokens.append(Token("EOF", "", SourceLoc(line, col, filename)))
    return tokens


# =============================================================================
# Recursive-Descent Parser
# =============================================================================
_CRC_PRESETS: Dict[str, Tuple[int, int, int, bool]] = {
    "ieee802_3": (32, 0xEDB88320, 0xFFFFFFFF, True),
    "crc32": (32, 0xEDB88320, 0xFFFFFFFF, True),
    "crc16_usb": (16, 0xA001, 0xFFFF, True),
    "crc15_can": (15, 0x4599, 0x0000, False),
}


class Parser:
    def __init__(self, source: str, filename: str = "<input>"):
        self.source = source
        self.filename = filename
        self.tokens = tokenize(source, filename)
        self.pos = 0
        self._block_depth = 0
        self._expr_depth = 0
        self._stmt_count = 0

    def _cur(self) -> Token:
        return self.tokens[self.pos]

    def _peek(self, offset: int = 1) -> Token:
        idx = min(self.pos + offset, len(self.tokens) - 1)
        return self.tokens[idx]

    def _advance(self) -> Token:
        tok = self.tokens[self.pos]
        if tok.kind != "EOF":
            self.pos += 1
        return tok

    def _error(self, msg: str, loc: Optional[SourceLoc] = None) -> ParseError:
        return ParseError(msg, loc or self._cur().loc, self.source)

    def _expect(self, kind: str, value: Optional[str] = None) -> Token:
        tok = self._cur()
        if tok.kind != kind or (value is not None and tok.value != value):
            exp = f"{value!r}" if value is not None else kind
            raise self._error(f"expected {exp}, got {tok.value or tok.kind!r}", tok.loc)
        return self._advance()

    def _match(self, kind: str, value: Optional[str] = None) -> Optional[Token]:
        tok = self._cur()
        if tok.kind == kind and (value is None or tok.value == value):
            return self._advance()
        return None

    def _parse_int(self) -> int:
        tok = self._expect("INT")
        try:
            return int(tok.value.replace("_", ""), 0)
        except ValueError as exc:
            raise self._error(f"invalid integer literal {tok.value!r}", tok.loc) from exc

    def _parse_number(self) -> Tuple[float, SourceLoc]:
        tok = self._cur()
        if tok.kind == "INT":
            self._advance()
            try:
                val = float(int(tok.value.replace("_", ""), 0))
            except OverflowError as exc:
                raise self._error(f"numeric literal {tok.value!r} overflows finite float range", tok.loc) from exc
            if not math.isfinite(val):
                raise self._error(f"numeric literal {tok.value!r} is not finite", tok.loc)
            return val, tok.loc
        if tok.kind == "FLOAT":
            self._advance()
            val = float(tok.value.replace("_", ""))
            if not math.isfinite(val):
                raise self._error(f"numeric literal {tok.value!r} overflows finite float range", tok.loc)
            return val, tok.loc
        raise self._error(f"expected number, got {tok.value or tok.kind!r}", tok.loc)

    def _parse_quantity(self, allow_symbolic: bool = True) -> Quantity:
        tok = self._cur()
        if allow_symbolic and tok.kind == "IDENT" and tok.value in ("bitrate", "bit_time"):
            self._advance()
            return Quantity(0.0, f"protocol_{tok.value}", tok.loc)
        val, loc = self._parse_number()
        unit_tok = self._expect("IDENT")
        u_low = unit_tok.value.lower()
        if u_low not in RATE_UNITS and u_low not in TIME_UNITS_NS and u_low not in DISCRETE_UNITS:
            raise self._error(f"unknown unit {unit_tok.value!r}", unit_tok.loc)
        return Quantity(val, unit_tok.value, loc)

    def _parse_bool(self) -> bool:
        tok = self._cur()
        if tok.kind == "INT":
            v = self._parse_int()
            if v not in (0, 1):
                raise self._error(f"expected boolean 0/1/true/false, got {v}", tok.loc)
            return bool(v)
        vtok = self._expect("IDENT")
        low = vtok.value.lower()
        if low in ("true", "on", "yes", "enable", "enabled"):
            return True
        if low in ("false", "off", "no", "disable", "disabled"):
            return False
        raise self._error(f"expected boolean true/false, got {vtok.value!r}", vtok.loc)

    def _parse_share(self) -> float:
        val, loc = self._parse_number()
        if self._match("PERCENT"):
            share = val / 100.0
        elif self._match("SLASH"):
            den, dloc = self._parse_number()
            if den <= 0:
                raise self._error("share denominator must be > 0", dloc)
            share = val / den
        else:
            share = val
        if not (0.0 < share <= 1.0 + 1e-9):
            raise self._error(f"thread share {share:g} out of range (0, 1]", loc)
        return share

    def _parse_pin_name(self) -> str:
        base = self._expect("IDENT").value
        if self._match("DOT"):
            sub = self._expect("IDENT").value
            return f"{base}.{sub}"
        return base

    def _parse_int_or_qty(self) -> Tuple[Optional[int], Optional[Quantity]]:
        """Parse either a bare integer (cycles) or a Quantity (e.g. `16 cycles` or `200 ns`)."""
        if self._cur().kind in ("INT", "FLOAT") and self._peek().kind == "IDENT":
            return None, self._parse_quantity(allow_symbolic=False)
        return self._parse_int(), None

    def _record_singleton(
        self,
        seen: Dict[str, Tuple[str, SourceLoc]],
        key: str,
        label: str,
        loc: SourceLoc,
        context: str,
    ) -> None:
        if key in seen:
            prev_label, prev_loc = seen[key]
            if prev_label == label:
                raise self._error(
                    f"duplicate {label} declaration in {context} on line {loc.line} "
                    f"(first declared on line {prev_loc.line})",
                    loc,
                )
            raise self._error(
                f"conflicting {label} declaration in {context} on line {loc.line} "
                f"(already declared as {prev_label} on line {prev_loc.line})",
                loc,
            )
        seen[key] = (label, loc)

    # -------------------------------------------------------------------------
    # Top-level Protocol
    # -------------------------------------------------------------------------
    def parse_protocol(self) -> ProtocolAST:
        loc = self._expect("IDENT", "protocol").loc
        name = self._expect("IDENT").value
        self._expect("LBRACE")

        proto = ProtocolAST(name=name, loc=loc)
        seen_top: Dict[str, Tuple[str, SourceLoc]] = {}
        ctx = f"protocol '{name}'"
        while self._cur().kind != "RBRACE":
            if self._cur().kind == "EOF":
                raise self._error("unexpected end of file inside protocol block")
            kw = self._cur()
            if kw.kind != "IDENT":
                raise self._error(f"unexpected token {kw.value!r} at protocol level", kw.loc)
            if kw.value == "clock":
                self._record_singleton(seen_top, "clock", "clock", kw.loc, ctx)
                proto.decl_locs["clock"] = kw.loc
                self._advance()
                q = self._parse_quantity(allow_symbolic=False)
                self._expect("SEMI")
                clk = q.to_hz()
                if not (MIN_CLOCK_HZ <= clk <= MAX_CLOCK_HZ):
                    raise self._error(
                        f"system clock {clk:g} Hz out of supported range [{MIN_CLOCK_HZ:g}, {MAX_CLOCK_HZ:g}] Hz",
                        q.loc or kw.loc,
                    )
                proto.clock_hz = clk
            elif kw.value == "bitrate":
                self._record_singleton(seen_top, "rate", "bitrate", kw.loc, ctx)
                proto.decl_locs["bitrate"] = kw.loc
                self._advance()
                q = self._parse_quantity(allow_symbolic=False)
                self._expect("SEMI")
                br = q.to_hz()
                bt_ns = 1e9 / br
                if not math.isfinite(bt_ns) or bt_ns <= 0.0 or bt_ns > MAX_BIT_TIME_NS:
                    raise self._error(
                        f"bitrate {br:g} Hz yields out-of-range bit time ({bt_ns:g} ns)",
                        q.loc or kw.loc,
                    )
                proto.bitrate_hz = br
                proto.bit_time_ns = bt_ns
            elif kw.value == "bit_time":
                self._record_singleton(seen_top, "rate", "bit_time", kw.loc, ctx)
                proto.decl_locs["bit_time"] = kw.loc
                self._advance()
                q = self._parse_quantity(allow_symbolic=False)
                self._expect("SEMI")
                bt_ns = q.to_ns()
                if not math.isfinite(bt_ns) or bt_ns <= 0.0 or bt_ns > MAX_BIT_TIME_NS:
                    raise self._error(
                        f"bit_time {bt_ns:g} ns out of supported finite range (0, {MAX_BIT_TIME_NS:g}] ns",
                        q.loc or kw.loc,
                    )
                br = 1e9 / bt_ns
                if not math.isfinite(br) or br <= 0.0 or br > MAX_CLOCK_HZ:
                    raise self._error(
                        f"bit_time {bt_ns:g} ns yields out-of-range bitrate ({br:g} Hz)",
                        q.loc or kw.loc,
                    )
                proto.bit_time_ns = bt_ns
                proto.bitrate_hz = br
            elif kw.value == "wheel":
                self._record_singleton(seen_top, "wheel", "wheel", kw.loc, ctx)
                proto.decl_locs["wheel"] = kw.loc
                proto.wheel = self._parse_wheel_decl()
            elif kw.value == "pins":
                proto.pins.extend(self._parse_pins_block())
            elif kw.value == "crc":
                proto.crcs.append(self._parse_crc_decl())
            elif kw.value == "trigger":
                proto.triggers.append(self._parse_trigger_decl())
            elif kw.value == "reflex":
                proto.reflexes.append(self._parse_reflex_decl())
            elif kw.value == "dpll":
                proto.dplls.append(self._parse_dpll_decl())
            elif kw.value == "event":
                proto.events.extend(self._parse_event_decl())
            elif kw.value == "dma":
                proto.dmas.append(self._parse_dma_decl())
            elif kw.value == "glitch_filter":
                proto.glitch_filters.append(self._parse_glitch_filter_decl())
            elif kw.value == "pair_compare":
                self._record_singleton(seen_top, "pair_compare", "pair_compare", kw.loc, ctx)
                proto.decl_locs["pair_compare"] = kw.loc
                proto.pair_compare = self._parse_pair_compare_decl()
            elif kw.value == "auto_fuzzer":
                self._record_singleton(seen_top, "auto_fuzzer", "auto_fuzzer", kw.loc, ctx)
                proto.decl_locs["auto_fuzzer"] = kw.loc
                proto.auto_fuzzer = self._parse_auto_fuzzer_decl()
            elif kw.value == "thread":
                proto.threads.append(self._parse_thread_decl())
            else:
                raise self._error(f"unknown top-level declaration {kw.value!r}", kw.loc)

        self._expect("RBRACE")
        if self._cur().kind != "EOF":
            raise self._error(f"unexpected trailing token {self._cur().value!r}")
        return proto

    def _parse_wheel_decl(self) -> List[int]:
        loc = self._expect("IDENT", "wheel").loc
        self._match("EQ")
        self._expect("LBRACK")
        slots: List[int] = []
        while self._cur().kind != "RBRACK":
            slots.append(self._parse_int())
            self._match("COMMA")
        self._expect("RBRACK")
        self._expect("SEMI")
        if not (1 <= len(slots) <= 8):
            raise self._error(f"wheel length {len(slots)} out of hardware range [1, 8]", loc)
        for s in slots:
            if not (0 <= s <= 3):
                raise self._error(f"wheel slot thread id {s} out of range [0, 3]", loc)
        return slots

    # -------------------------------------------------------------------------
    # Wave 5 & Wave 7 Peripheral Declarations
    # -------------------------------------------------------------------------
    def _parse_dpll_decl(self) -> DpllDecl:
        loc = self._expect("IDENT", "dpll").loc
        name = self._expect("IDENT").value
        decl = DpllDecl(name=name, loc=loc)
        seen: Dict[str, Tuple[str, SourceLoc]] = {}
        ctx = f"dpll '{name}'"

        while self._match("LBRACK"):
            while self._cur().kind != "RBRACK":
                attr = self._expect("IDENT")
                if attr.value in ("unit", "ch", "channel"):
                    self._record_singleton(seen, "unit", attr.value, attr.loc, ctx)
                    self._expect("EQ")
                    decl.unit = self._parse_int()
                else:
                    raise self._error(f"unknown dpll attribute {attr.value!r}", attr.loc)
                self._match("COMMA")
            self._expect("RBRACK")

        self._expect("LBRACE")
        while self._cur().kind != "RBRACE":
            k = self._expect("IDENT")
            kv = k.value
            if kv in ("unit", "ch", "channel"):
                self._record_singleton(seen, "unit", kv, k.loc, ctx)
                self._expect("EQ")
                decl.unit = self._parse_int()
            elif kv in ("pin", "pin_p"):
                self._record_singleton(seen, "pin_p", kv, k.loc, ctx)
                self._expect("EQ")
                decl.pin_p = self._expect("IDENT").value
            elif kv == "pin_n":
                self._record_singleton(seen, "pin_n", kv, k.loc, ctx)
                self._expect("EQ")
                decl.pin_n = self._expect("IDENT").value
            elif kv in ("rate", "bitrate"):
                self._record_singleton(seen, "rate", kv, k.loc, ctx)
                self._expect("EQ")
                decl.rate = self._parse_quantity(allow_symbolic=True)
            elif kv == "step":
                self._record_singleton(seen, "step", kv, k.loc, ctx)
                self._expect("EQ")
                decl.step = self._parse_int()
            elif kv == "mode":
                self._record_singleton(seen, "mode", kv, k.loc, ctx)
                self._expect("EQ")
                m = self._expect("IDENT").value.lower()
                if m in ("nrz", "nrzi"):
                    decl.manchester = False
                elif m == "manchester":
                    decl.manchester = True
                else:
                    raise self._error(f"invalid dpll mode {m!r} (expected nrz, nrzi, or manchester)", k.loc)
            elif kv == "manchester":
                self._record_singleton(seen, "mode", kv, k.loc, ctx)
                decl.manchester = self._parse_bool() if self._match("EQ") else True
            elif kv in ("diff", "diff_en"):
                self._record_singleton(seen, "diff", kv, k.loc, ctx)
                decl.diff = self._parse_bool() if self._match("EQ") else True
            elif kv in ("start", "start_mode"):
                self._record_singleton(seen, "start_mode", kv, k.loc, ctx)
                self._expect("EQ")
                sm = self._expect("IDENT").value.lower()
                sm_norm = {
                    "free": "free",
                    "any": "any",
                    "edge_any": "any",
                    "fall": "fall",
                    "edge_fall": "fall",
                    "carrier": "carrier",
                }.get(sm)
                if sm_norm is None:
                    raise self._error(f"invalid dpll start mode {sm!r}", k.loc)
                decl.start_mode = sm_norm
            elif kv in ("kp", "kp_shift"):
                self._record_singleton(seen, "kp_shift", kv, k.loc, ctx)
                self._expect("EQ")
                decl.kp_shift = self._parse_int()
            elif kv == "ki":
                self._record_singleton(seen, "ki_en", kv, k.loc, ctx)
                self._record_singleton(seen, "ki_shift", kv, k.loc, ctx)
                self._expect("EQ")
                decl.ki_en = True
                decl.ki_shift = self._parse_int()
            elif kv == "ki_en":
                self._record_singleton(seen, "ki_en", kv, k.loc, ctx)
                decl.ki_en = self._parse_bool() if self._match("EQ") else True
            elif kv == "ki_shift":
                self._record_singleton(seen, "ki_shift", kv, k.loc, ctx)
                self._expect("EQ")
                decl.ki_shift = self._parse_int()
            elif kv in ("invert", "inv_in"):
                self._record_singleton(seen, "invert", kv, k.loc, ctx)
                decl.invert = self._parse_bool() if self._match("EQ") else True
            elif kv == "eof_thresh":
                self._record_singleton(seen, "eof_thresh", kv, k.loc, ctx)
                self._expect("EQ")
                decl.eof_thresh = self._parse_int()
            elif kv in ("window", "win_cfg"):
                self._record_singleton(seen, "win_cfg", kv, k.loc, ctx)
                self._expect("EQ")
                decl.win_cfg = self._parse_int()
            elif kv == "phase":
                self._record_singleton(seen, "phase", kv, k.loc, ctx)
                self._expect("EQ")
                decl.phase = self._parse_int()
            elif kv in ("enable", "en"):
                self._record_singleton(seen, "enable", kv, k.loc, ctx)
                decl.enable = self._parse_bool() if self._match("EQ") else True
            else:
                raise self._error(f"unknown dpll field {kv!r}", k.loc)
            self._expect("SEMI")
        self._expect("RBRACE")
        if not decl.pin_p:
            raise self._error(f"dpll '{name}' requires pin_p", loc)
        return decl

    def _parse_event_rule(self, loc: SourceLoc, name: Optional[str] = None) -> EventDecl:
        src = self._expect("IDENT").value
        self._expect("ARROW")
        dst = self._expect("IDENT").value
        action = "wake"
        if self._cur().kind != "SEMI":
            kw = self._expect("IDENT")
            if kw.value == "action":
                self._expect("EQ")
                act_tok = self._expect("IDENT")
                action = act_tok.value.lower()
            else:
                action = kw.value.lower()
            if action not in ("wake", "start", "trap", "wake_dma"):
                raise self._error(
                    f"invalid event action {action!r} (expected wake, start, trap, or wake_dma)",
                    kw.loc,
                )
        self._expect("SEMI")
        return EventDecl(src_thread=src, dst_thread=dst, action=action, name=name, loc=loc)

    def _parse_event_decl(self) -> List[EventDecl]:
        loc = self._expect("IDENT", "event").loc
        if self._match("LBRACE"):
            out: List[EventDecl] = []
            while self._cur().kind != "RBRACE":
                rloc = self._cur().loc
                out.append(self._parse_event_rule(rloc))
            self._expect("RBRACE")
            return out
        # Either `event <src> -> <dst> [action];` or `event <name> = <src> -> <dst> [action];`
        if self._peek().kind in ("EQ", "COLON"):
            name = self._expect("IDENT").value
            self._advance()
            return [self._parse_event_rule(loc, name=name)]
        return [self._parse_event_rule(loc)]

    def _parse_dma_decl(self) -> DmaDecl:
        loc = self._expect("IDENT", "dma").loc
        name = self._expect("IDENT").value
        decl = DmaDecl(name=name, loc=loc)
        seen: Dict[str, Tuple[str, SourceLoc]] = {}
        ctx = f"dma '{name}'"

        while self._match("LBRACK"):
            while self._cur().kind != "RBRACK":
                attr = self._expect("IDENT")
                if attr.value in ("ch", "channel"):
                    self._record_singleton(seen, "channel", attr.value, attr.loc, ctx)
                    self._expect("EQ")
                    decl.channel = self._parse_int()
                else:
                    raise self._error(f"unknown dma attribute {attr.value!r}", attr.loc)
                self._match("COMMA")
            self._expect("RBRACK")

        self._expect("LBRACE")
        has_dir = False
        has_len = False
        while self._cur().kind != "RBRACE":
            k = self._expect("IDENT")
            kv = k.value
            if kv in ("ch", "channel"):
                self._record_singleton(seen, "channel", kv, k.loc, ctx)
                self._expect("EQ")
                decl.channel = self._parse_int()
            elif kv == "thread":
                self._record_singleton(seen, "thread", kv, k.loc, ctx)
                self._expect("EQ")
                decl.thread = self._expect("IDENT").value
            elif kv in ("dir", "direction"):
                self._record_singleton(seen, "direction", kv, k.loc, ctx)
                self._expect("EQ")
                d = self._expect("IDENT").value.lower()
                if d in ("sram_to_tx", "tx", "mem_to_tx"):
                    decl.direction = "sram_to_tx"
                elif d in ("rx_to_sram", "rx", "rx_to_mem"):
                    decl.direction = "rx_to_sram"
                else:
                    raise self._error(f"invalid dma dir {d!r} (expected sram_to_tx or rx_to_sram)", k.loc)
                has_dir = True
            elif kv == "base":
                self._record_singleton(seen, "base", kv, k.loc, ctx)
                self._expect("EQ")
                decl.base = self._parse_int()
            elif kv in ("len", "length"):
                self._record_singleton(seen, "length", kv, k.loc, ctx)
                self._expect("EQ")
                decl.length = self._parse_int()
                has_len = True
            elif kv == "sram":
                self._record_singleton(seen, "sram", kv, k.loc, ctx)
                self._expect("EQ")
                sr = self._expect("IDENT").value.lower()
                if sr in ("be", "sram3"):
                    decl.sram = "be"
                elif sr in ("la", "sram4"):
                    decl.sram = "la"
                else:
                    raise self._error(f"invalid dma sram {sr!r} (expected be or la)", k.loc)
            elif kv == "wrap":
                self._record_singleton(seen, "wrap", kv, k.loc, ctx)
                decl.wrap = self._parse_bool() if self._match("EQ") else True
            elif kv in ("trigger", "xbar_trigger"):
                self._record_singleton(seen, "xbar_trigger", kv, k.loc, ctx)
                if self._match("EQ"):
                    if self._cur().kind == "IDENT" and self._cur().value.lower() in ("xbar", "event", "immediate", "now"):
                        tv = self._advance().value.lower()
                        decl.xbar_trigger = tv in ("xbar", "event")
                    else:
                        decl.xbar_trigger = self._parse_bool()
                else:
                    decl.xbar_trigger = True
            elif kv == "start":
                self._record_singleton(seen, "start", kv, k.loc, ctx)
                decl.start = self._parse_bool() if self._match("EQ") else True
            else:
                raise self._error(f"unknown dma field {kv!r}", k.loc)
            self._expect("SEMI")
        self._expect("RBRACE")
        if not decl.thread or not has_dir or not has_len:
            raise self._error(f"dma '{name}' requires thread, dir, and len", loc)
        return decl

    def _parse_glitch_filter_decl(self) -> GlitchFilterDecl:
        loc = self._expect("IDENT", "glitch_filter").loc
        self._expect("LBRACE")
        entries: List[GlitchFilterEntry] = []
        while self._cur().kind != "RBRACE":
            ptok = self._expect("IDENT")
            self._expect("COLON")
            entry = GlitchFilterEntry(pin=ptok.value, loc=ptok.loc)
            saw_stage = False
            while self._cur().kind != "SEMI":
                st = self._expect("IDENT")
                sv = st.value.lower()
                if sv == "bypass":
                    entry.bypass = True
                    saw_stage = True
                elif sv == "maj3":
                    entry.maj3 = True
                    saw_stage = True
                elif sv in ("deglitch", "degl"):
                    entry.deglitch = True
                    saw_stage = True
                    if self._match("LPAREN"):
                        entry.thresh = self._parse_int()
                        self._expect("RPAREN")
                    elif self._match("EQ"):
                        entry.thresh = self._parse_int()
                    elif self._cur().kind == "INT":
                        entry.thresh = self._parse_int()
                else:
                    raise self._error(
                        f"unknown glitch_filter mode {st.value!r} (expected bypass, maj3, or deglitch)",
                        st.loc,
                    )
                self._match("COMMA")
            self._expect("SEMI")
            if not saw_stage:
                raise self._error(f"glitch_filter entry for '{ptok.value}' requires at least one mode", ptok.loc)
            entries.append(entry)
        self._expect("RBRACE")
        return GlitchFilterDecl(entries=entries, loc=loc)

    def _parse_pair_compare_decl(self) -> PairCompareDecl:
        loc = self._expect("IDENT", "pair_compare").loc
        self._expect("LBRACE")
        decl = PairCompareDecl(loc=loc)
        seen: Dict[str, Tuple[str, SourceLoc]] = {}
        ctx = "pair_compare"
        while self._cur().kind != "RBRACE":
            k = self._expect("IDENT")
            kv = k.value
            if kv in ("enable", "en"):
                self._record_singleton(seen, "enable", kv, k.loc, ctx)
                decl.enable = self._parse_bool() if self._match("EQ") else True
            elif kv == "window":
                self._record_singleton(seen, "window", kv, k.loc, ctx)
                self._expect("EQ")
                decl.window, decl.window_qty = self._parse_int_or_qty()
            elif kv == "threads":
                self._record_singleton(seen, "threads", kv, k.loc, ctx)
                self._expect("EQ")
                if self._match("LPAREN") or self._match("LBRACK"):
                    decl.threads = self._parse_pin_list()
                    if not self._match("RPAREN"):
                        self._expect("RBRACK")
                else:
                    decl.threads = self._parse_pin_list()
            else:
                raise self._error(f"unknown pair_compare field {kv!r}", k.loc)
            self._expect("SEMI")
        self._expect("RBRACE")
        return decl

    def _parse_auto_fuzzer_decl(self) -> AutoFuzzerDecl:
        loc = self._expect("IDENT", "auto_fuzzer").loc
        self._expect("LBRACE")
        decl = AutoFuzzerDecl(loc=loc)
        seen: Dict[str, Tuple[str, SourceLoc]] = {}
        ctx = "auto_fuzzer"
        while self._cur().kind != "RBRACE":
            k = self._expect("IDENT")
            kv = k.value
            if kv in ("triggers", "trigger"):
                self._expect("EQ")
                decl.triggers.extend(self._parse_pin_list())
            elif kv == "match":
                self._record_singleton(seen, "match", kv, k.loc, ctx)
                self._expect("EQ")
                mv = self._expect("IDENT").value.lower()
                if mv in ("any", "or"):
                    decl.match_all = False
                elif mv in ("all", "and"):
                    decl.match_all = True
                else:
                    raise self._error(f"invalid auto_fuzzer match mode {mv!r} (expected any or all)", k.loc)
            elif kv in ("pins", "pin"):
                self._expect("EQ")
                decl.pins.extend(self._parse_pin_list())
            elif kv in ("mode", "fault_mode"):
                self._record_singleton(seen, "fault_mode", kv, k.loc, ctx)
                self._expect("EQ")
                fm = self._expect("IDENT").value.lower()
                if fm not in ("bitflip", "stuck0", "stuck1", "clk_stretch", "pulse_shorten", "force_z"):
                    raise self._error(f"invalid auto_fuzzer mode {fm!r}", k.loc)
                decl.fault_mode = fm
            elif kv == "delay":
                self._record_singleton(seen, "delay", kv, k.loc, ctx)
                self._expect("EQ")
                decl.delay, decl.delay_qty = self._parse_int_or_qty()
            elif kv == "width":
                self._record_singleton(seen, "width", kv, k.loc, ctx)
                self._expect("EQ")
                decl.width, decl.width_qty = self._parse_int_or_qty()
            elif kv == "holdoff":
                self._record_singleton(seen, "holdoff", kv, k.loc, ctx)
                self._expect("EQ")
                decl.holdoff, decl.holdoff_qty = self._parse_int_or_qty()
            elif kv == "max_shots":
                self._record_singleton(seen, "max_shots", kv, k.loc, ctx)
                self._expect("EQ")
                decl.max_shots = self._parse_int()
            elif kv == "auto_rearm":
                self._record_singleton(seen, "auto_rearm", kv, k.loc, ctx)
                decl.auto_rearm = self._parse_bool() if self._match("EQ") else True
            elif kv == "idle_pol":
                self._record_singleton(seen, "idle_pol", kv, k.loc, ctx)
                self._expect("EQ")
                v = self._parse_int()
                if v not in (0, 1):
                    raise self._error(f"idle_pol must be 0 or 1, got {v}", k.loc)
                decl.idle_pol = v
            elif kv == "stretch_sync":
                self._record_singleton(seen, "stretch_sync", kv, k.loc, ctx)
                decl.stretch_sync = self._parse_bool() if self._match("EQ") else True
            elif kv in ("la_trigger", "la_trig"):
                self._record_singleton(seen, "la_trigger", kv, k.loc, ctx)
                self._expect("EQ")
                lt = self._expect("IDENT").value.lower()
                if lt not in ("off", "on_cond", "on_fault", "both"):
                    raise self._error(f"invalid auto_fuzzer la_trigger {lt!r}", k.loc)
                decl.la_trigger = lt
            elif kv == "arm":
                self._record_singleton(seen, "arm", kv, k.loc, ctx)
                decl.arm = self._parse_bool() if self._match("EQ") else True
            else:
                raise self._error(f"unknown auto_fuzzer field {kv!r}", k.loc)
            self._expect("SEMI")
        self._expect("RBRACE")
        return decl

    # -------------------------------------------------------------------------
    # Pins Block
    # -------------------------------------------------------------------------
    def _parse_pins_block(self) -> List[PinDecl]:
        self._expect("IDENT", "pins")
        self._expect("LBRACE")
        pins: List[PinDecl] = []
        while self._cur().kind != "RBRACE":
            tok = self._expect("IDENT")
            pin_name = tok.value
            self._expect("COLON")
            bank_tok = self._expect("IDENT")
            bank = bank_tok.value
            if bank not in ("uio", "uo", "ui"):
                raise self._error(f"invalid pin bank {bank!r} (expected uio, uo, or ui)", bank_tok.loc)
            self._expect("LBRACK")
            idx = self._parse_int()
            self._expect("RBRACK")
            mode_tok = self._expect("IDENT")
            mode = mode_tok.value
            if mode not in ("push_pull", "open_drain", "input", "bidir"):
                raise self._error(
                    f"invalid pin mode {mode!r} (expected push_pull, open_drain, input, or bidir)",
                    mode_tok.loc,
                )
            init_val: Optional[Union[int, str]] = None
            seen_pin_opts: Dict[str, Tuple[str, SourceLoc]] = {}
            while self._cur().kind != "SEMI":
                opt = self._expect("IDENT")
                if opt.value == "init":
                    self._record_singleton(seen_pin_opts, "init", "init", opt.loc, f"pin '{pin_name}'")
                    self._expect("EQ")
                    if self._cur().kind == "INT":
                        v = self._parse_int()
                        if v not in (0, 1):
                            raise self._error(f"init value must be 0, 1, or hiz (got {v})", opt.loc)
                        init_val = v
                    else:
                        vtok = self._expect("IDENT")
                        if vtok.value.lower() not in ("hiz", "z", "high", "low"):
                            raise self._error(f"invalid init value {vtok.value!r}", vtok.loc)
                        if vtok.value.lower() in ("hiz", "z"):
                            init_val = "hiz"
                        elif vtok.value.lower() == "high":
                            init_val = 1
                        else:
                            init_val = 0
                else:
                    raise self._error(f"unknown pin attribute {opt.value!r}", opt.loc)
            self._expect("SEMI")
            pins.append(PinDecl(name=pin_name, bank=bank, index=idx, mode=mode, init=init_val, loc=tok.loc))
        self._expect("RBRACE")
        return pins

    # -------------------------------------------------------------------------
    # CRC Declaration
    # -------------------------------------------------------------------------
    def _parse_crc_decl(self) -> CrcDecl:
        loc = self._expect("IDENT", "crc").loc
        name = self._expect("IDENT").value
        if self._match("EQ"):
            preset_tok = self._expect("IDENT")
            key = preset_tok.value.lower()
            if key not in _CRC_PRESETS:
                raise self._error(f"unknown CRC preset {preset_tok.value!r}", preset_tok.loc)
            width, poly, init, reflect = _CRC_PRESETS[key]
            self._expect("IDENT", "on")
            tap_dir_tok = self._expect("IDENT")
            if tap_dir_tok.value not in ("tx", "rx"):
                raise self._error(f"CRC tap direction must be tx or rx, got {tap_dir_tok.value!r}", tap_dir_tok.loc)
            self._expect("LPAREN")
            tap_thread = self._expect("IDENT").value
            self._expect("RPAREN")
            self._expect("SEMI")
            return CrcDecl(name, width, poly, init, reflect, tap_dir_tok.value, tap_thread, loc)

        self._expect("LBRACE")
        width: Optional[int] = None
        poly: Optional[int] = None
        init: int = 0
        reflect: bool = False
        tap_dir: Optional[str] = None
        tap_thread: Optional[str] = None
        seen_crc: Dict[str, Tuple[str, SourceLoc]] = {}
        ctx = f"crc '{name}'"
        while self._cur().kind != "RBRACE":
            k = self._expect("IDENT")
            if k.value == "width":
                self._record_singleton(seen_crc, "width", "width", k.loc, ctx)
                self._expect("EQ")
                width = self._parse_int()
            elif k.value == "poly":
                self._record_singleton(seen_crc, "poly", "poly", k.loc, ctx)
                self._expect("EQ")
                poly = self._parse_int()
            elif k.value == "init":
                self._record_singleton(seen_crc, "init", "init", k.loc, ctx)
                self._expect("EQ")
                init = self._parse_int()
            elif k.value == "reflect":
                self._record_singleton(seen_crc, "reflect", "reflect", k.loc, ctx)
                if self._match("EQ"):
                    if self._cur().kind == "INT":
                        reflect = bool(self._parse_int())
                    else:
                        reflect = self._expect("IDENT").value.lower() == "true"
                else:
                    reflect = True
            elif k.value == "tap":
                self._record_singleton(seen_crc, "tap", "tap", k.loc, ctx)
                self._expect("EQ")
                d_tok = self._expect("IDENT")
                if d_tok.value not in ("tx", "rx"):
                    raise self._error(f"CRC tap must be tx(...) or rx(...), got {d_tok.value!r}", d_tok.loc)
                tap_dir = d_tok.value
                self._expect("LPAREN")
                tap_thread = self._expect("IDENT").value
                self._expect("RPAREN")
            else:
                raise self._error(f"unknown CRC field {k.value!r}", k.loc)
            self._expect("SEMI")
        self._expect("RBRACE")
        if width is None or poly is None or tap_dir is None or tap_thread is None:
            raise self._error(f"crc '{name}' requires width, poly, and tap", loc)
        return CrcDecl(name, width, poly, init, reflect, tap_dir, tap_thread, loc)

    # -------------------------------------------------------------------------
    # Trigger Declaration (Pin-CLC LUT4 Boolean Expr)
    # -------------------------------------------------------------------------
    def _parse_trigger_decl(self) -> TriggerDecl:
        loc = self._expect("IDENT", "trigger").loc
        name = self._expect("IDENT").value
        self._expect("EQ")
        expr = self._parse_bool_or()
        sustain = 1
        edge_only = False
        seen_trig: Dict[str, Tuple[str, SourceLoc]] = {}
        ctx = f"trigger '{name}'"
        while self._cur().kind != "SEMI":
            kw = self._expect("IDENT")
            if kw.value == "sustain":
                self._record_singleton(seen_trig, "sustain", "sustain", kw.loc, ctx)
                sustain = self._parse_int()
            elif kw.value == "edge":
                self._record_singleton(seen_trig, "edge", "edge", kw.loc, ctx)
                edge_only = True
            else:
                raise self._error(f"unexpected trigger modifier {kw.value!r}", kw.loc)
        self._expect("SEMI")
        return TriggerDecl(name=name, expr=expr, sustain=sustain, edge_only=edge_only, loc=loc)

    def _parse_bool_or(self) -> BoolExpr:
        left = self._parse_bool_xor()
        while self._cur().kind == "PIPE" or (self._cur().kind == "IDENT" and self._cur().value == "or"):
            op_tok = self._advance()
            right = self._parse_bool_xor()
            left = BinaryBool("|", left, right, op_tok.loc)
        return left

    def _parse_bool_xor(self) -> BoolExpr:
        left = self._parse_bool_and()
        while self._cur().kind == "CARET" or (self._cur().kind == "IDENT" and self._cur().value == "xor"):
            op_tok = self._advance()
            right = self._parse_bool_and()
            left = BinaryBool("^", left, right, op_tok.loc)
        return left

    def _parse_bool_and(self) -> BoolExpr:
        left = self._parse_bool_unary()
        while self._cur().kind == "AMP" or (self._cur().kind == "IDENT" and self._cur().value == "and"):
            op_tok = self._advance()
            right = self._parse_bool_unary()
            left = BinaryBool("&", left, right, op_tok.loc)
        return left

    def _parse_bool_unary(self) -> BoolExpr:
        if self._cur().kind in ("BANG", "TILDE") or (self._cur().kind == "IDENT" and self._cur().value == "not"):
            tok = self._advance()
            if self._expr_depth >= MAX_NESTING_DEPTH:
                raise self._error(
                    f"boolean expression nesting depth exceeds limit of {MAX_NESTING_DEPTH}",
                    tok.loc,
                )
            self._expr_depth += 1
            try:
                return UnaryNot(self._parse_bool_unary(), tok.loc)
            finally:
                self._expr_depth -= 1
        return self._parse_bool_atom()

    def _parse_bool_atom(self) -> BoolExpr:
        tok = self._cur()
        if tok.kind == "LPAREN":
            if self._expr_depth >= MAX_NESTING_DEPTH:
                raise self._error(
                    f"boolean expression nesting depth exceeds limit of {MAX_NESTING_DEPTH}",
                    tok.loc,
                )
            self._advance()
            self._expr_depth += 1
            try:
                e = self._parse_bool_or()
            finally:
                self._expr_depth -= 1
            self._expect("RPAREN")
            return e
        if tok.kind == "INT":
            v = self._parse_int()
            if v not in (0, 1):
                raise self._error(f"boolean literal must be 0 or 1, got {v}", tok.loc)
            return BoolLit(v, tok.loc)
        if tok.kind == "IDENT":
            self._advance()
            if tok.value == "true":
                return BoolLit(1, tok.loc)
            if tok.value == "false":
                return BoolLit(0, tok.loc)
            if tok.value == "prev":
                self._expect("LPAREN")
                p = self._expect("IDENT")
                self._expect("RPAREN")
                return PinRef(p.value, prev=True, loc=tok.loc)
            return PinRef(tok.value, prev=False, loc=tok.loc)
        raise self._error(f"expected boolean expression atom, got {tok.value or tok.kind!r}", tok.loc)

    # -------------------------------------------------------------------------
    # Reflex Declaration (Wildcard TCAM)
    # -------------------------------------------------------------------------
    def _parse_reflex_decl(self) -> ReflexDecl:
        loc = self._expect("IDENT", "reflex").loc
        name = self._expect("IDENT").value
        self._expect("IDENT", "on")

        conditions: List[ReflexCond] = []
        state: Optional[int] = None
        seen_cond: Dict[str, Tuple[str, SourceLoc]] = {}
        ctx = f"reflex '{name}'"

        if self._match("LPAREN"):
            while self._cur().kind != "RPAREN":
                if self._cur().kind == "IDENT" and self._cur().value == "state":
                    st_tok = self._advance()
                    self._record_singleton(seen_cond, "state", "state", st_tok.loc, ctx)
                    self._match("EQ")
                    state = self._parse_int()
                else:
                    conditions.append(self._parse_reflex_cond())
                if not self._match("COMMA"):
                    self._match("AMP")
            self._expect("RPAREN")
        else:
            conditions.append(self._parse_reflex_cond())
            while self._match("COMMA") or self._match("AMP"):
                if self._cur().kind == "IDENT" and self._cur().value == "state":
                    st_tok = self._advance()
                    self._record_singleton(seen_cond, "state", "state", st_tok.loc, ctx)
                    self._match("EQ")
                    state = self._parse_int()
                else:
                    conditions.append(self._parse_reflex_cond())

        if self._cur().kind == "IDENT" and self._cur().value == "state":
            st_tok = self._advance()
            self._record_singleton(seen_cond, "state", "state", st_tok.loc, ctx)
            self._match("EQ")
            state = self._parse_int()

        self._expect("ARROW")
        act = ReflexAction(loc=self._cur().loc)
        seen_act: Dict[str, Tuple[str, SourceLoc]] = {}

        while self._cur().kind != "SEMI":
            kw = self._expect("IDENT")
            if kw.value == "drive":
                self._record_singleton(seen_act, "drive", "drive", kw.loc, ctx)
                pin = self._expect("IDENT").value
                self._expect("EQ")
                val = self._parse_int()
                if val not in (0, 1):
                    raise self._error(f"reflex drive value must be 0 or 1, got {val}", kw.loc)
                act.drive_pin = pin
                act.drive_val = val
                act.drive_oe = 1
                if self._cur().kind == "IDENT" and self._cur().value == "hold":
                    self._advance()
                    act.hold = True
            elif kw.value == "tristate":
                self._record_singleton(seen_act, "drive", "tristate", kw.loc, ctx)
                pin = self._expect("IDENT").value
                act.drive_pin = pin
                act.drive_val = 0
                act.drive_oe = 0
                if self._cur().kind == "IDENT" and self._cur().value == "hold":
                    self._advance()
                    act.hold = True
            elif kw.value == "release":
                self._record_singleton(seen_act, "release", "release", kw.loc, ctx)
                if self._cur().kind == "IDENT" and self._cur().value not in ("next_state", "trap", "capture_ts", "hold"):
                    act.release_pin = self._expect("IDENT").value
                else:
                    # `drive pin=0 release` style: clear hold on drive_pin
                    act.release_pin = act.drive_pin
            elif kw.value == "hold":
                act.hold = True
            elif kw.value == "next_state":
                self._record_singleton(seen_act, "next_state", "next_state", kw.loc, ctx)
                self._match("EQ")
                act.next_state = self._parse_int()
            elif kw.value == "trap":
                self._record_singleton(seen_act, "trap", "trap", kw.loc, ctx)
                act.trap_thread = self._expect("IDENT").value
            elif kw.value == "capture_ts":
                self._record_singleton(seen_act, "capture_ts", "capture_ts", kw.loc, ctx)
                act.capture_ts = True
            else:
                raise self._error(f"unknown reflex action {kw.value!r}", kw.loc)
            self._match("COMMA")

        self._expect("SEMI")
        return ReflexDecl(name=name, conditions=conditions, state=state, action=act, loc=loc)

    def _parse_reflex_cond(self) -> ReflexCond:
        tok = self._expect("IDENT")
        if tok.value == "prev":
            self._expect("LPAREN")
            pin = self._expect("IDENT").value
            self._expect("RPAREN")
            self._expect("EQ")
            val = self._parse_int()
            if val not in (0, 1):
                raise self._error(f"expected 0 or 1, got {val}", tok.loc)
            return ReflexCond("prev_pin", pin, val, tok.loc)
        if tok.value == "trigger":
            self._expect("EQ")
            trig = self._expect("IDENT").value
            val = 1
            if self._match("EQ"):
                val = self._parse_int()
            return ReflexCond("trigger", trig, val, tok.loc)
        self._expect("EQ")
        val = self._parse_int()
        if val not in (0, 1):
            raise self._error(f"expected 0 or 1, got {val}", tok.loc)
        return ReflexCond("pin", tok.value, val, tok.loc)

    # -------------------------------------------------------------------------
    # Thread Declaration
    # -------------------------------------------------------------------------
    def _parse_thread_decl(self) -> ThreadDecl:
        loc = self._expect("IDENT", "thread").loc
        name = self._expect("IDENT").value
        td = ThreadDecl(name=name, loc=loc)
        seen_attrs: Dict[str, Tuple[str, SourceLoc]] = {}
        seen_trap_trigs: Dict[str, SourceLoc] = {}
        on_trap_label_loc: Optional[SourceLoc] = None
        ctx = f"thread '{name}'"

        # Parse zero or more [...] attribute groups
        while self._match("LBRACK"):
            while self._cur().kind != "RBRACK":
                attr = self._expect("IDENT")
                k = attr.value
                if k == "mode":
                    self._record_singleton(seen_attrs, "mode", "mode", attr.loc, ctx)
                    self._expect("EQ")
                    v = self._expect("IDENT").value
                    if v not in ("tx", "rx", "txrx"):
                        raise self._error(f"invalid thread mode {v!r}", attr.loc)
                    td.mode = v
                elif k == "bits":
                    self._record_singleton(seen_attrs, "tx_bits", "bits", attr.loc, ctx)
                    self._record_singleton(seen_attrs, "rx_bits", "bits", attr.loc, ctx)
                    self._expect("EQ")
                    b = self._parse_int()
                    td.tx_bits = b
                    td.rx_bits = b
                elif k == "tx_bits":
                    self._record_singleton(seen_attrs, "tx_bits", "tx_bits", attr.loc, ctx)
                    self._expect("EQ")
                    td.tx_bits = self._parse_int()
                elif k == "rx_bits":
                    self._record_singleton(seen_attrs, "rx_bits", "rx_bits", attr.loc, ctx)
                    self._expect("EQ")
                    td.rx_bits = self._parse_int()
                elif k == "order":
                    self._record_singleton(seen_attrs, "order", "order", attr.loc, ctx)
                    self._expect("EQ")
                    v = self._expect("IDENT").value
                    if v not in ("lsb", "msb"):
                        raise self._error(f"invalid bit order {v!r}", attr.loc)
                    td.order = v
                elif k == "autopull":
                    self._record_singleton(seen_attrs, "autopull", "autopull", attr.loc, ctx)
                    if self._match("EQ"):
                        td.autopull = self._expect("IDENT").value.lower() == "true"
                    else:
                        td.autopull = True
                elif k == "autopush":
                    self._record_singleton(seen_attrs, "autopush", "autopush", attr.loc, ctx)
                    if self._match("EQ"):
                        td.autopush = self._expect("IDENT").value.lower() == "true"
                    else:
                        td.autopush = True
                elif k == "oversample":
                    self._record_singleton(seen_attrs, "oversample", "oversample", attr.loc, ctx)
                    self._expect("EQ")
                    os_val = self._parse_int()
                    if os_val < 1:
                        raise self._error(f"oversample must be >= 1, got {os_val}", attr.loc)
                    td.oversample = os_val
                elif k == "step_rate":
                    self._record_singleton(seen_attrs, "step_rate", "step_rate", attr.loc, ctx)
                    self._expect("EQ")
                    sr_qty = self._parse_quantity(allow_symbolic=False)
                    sr_qty.to_hz()  # Validate finite and > 0
                    td.step_rate = sr_qty
                elif k == "div":
                    self._record_singleton(seen_attrs, "div", "div", attr.loc, ctx)
                    self._expect("EQ")
                    td.div = self._parse_int()
                elif k in ("min_share", "share"):
                    self._record_singleton(seen_attrs, "min_share", k, attr.loc, ctx)
                    self._expect("EQ")
                    td.min_share = self._parse_share()
                elif k in ("max_gap", "d_max"):
                    self._record_singleton(seen_attrs, "max_gap", k, attr.loc, ctx)
                    self._expect("EQ")
                    gap_v = self._parse_int()
                    if gap_v < 1 or gap_v > 8:
                        raise self._error(f"max_gap {gap_v} out of range [1, 8]", attr.loc)
                    td.max_gap = gap_v
                elif k == "on_trap":
                    self._match("EQ")
                    first = self._expect("IDENT").value
                    if self._match("ARROW"):
                        if first in seen_trap_trigs:
                            raise self._error(
                                f"duplicate on_trap trigger '{first}' in {ctx} on line {attr.loc.line} "
                                f"(first declared on line {seen_trap_trigs[first].line})",
                                attr.loc,
                            )
                        seen_trap_trigs[first] = attr.loc
                        td.on_trap_triggers.append(first)
                        new_label = self._expect("IDENT").value
                    else:
                        if on_trap_label_loc is not None and not td.on_trap_triggers:
                            raise self._error(
                                f"duplicate on_trap attribute in {ctx} on line {attr.loc.line} "
                                f"(first declared on line {on_trap_label_loc.line})",
                                attr.loc,
                            )
                        new_label = first
                    if td.on_trap_label is not None and td.on_trap_label != new_label:
                        prev_line = on_trap_label_loc.line if on_trap_label_loc is not None else loc.line
                        raise self._error(
                            f"conflicting on_trap label '{new_label}' in {ctx} on line {attr.loc.line} "
                            f"(first declared as '{td.on_trap_label}' on line {prev_line})",
                            attr.loc,
                        )
                    td.on_trap_label = new_label
                    if on_trap_label_loc is None:
                        on_trap_label_loc = attr.loc
                else:
                    raise self._error(f"unknown thread attribute {k!r}", attr.loc)
                self._match("COMMA")
            self._expect("RBRACK")

        self._expect("LBRACE")
        while self._cur().kind != "RBRACE":
            if self._cur().kind == "IDENT" and self._cur().value == "trap":
                td.traps.append(self._parse_trap_block())
            else:
                td.body.append(self._parse_stmt())
        self._expect("RBRACE")
        return td

    def _parse_trap_block(self) -> TrapBlock:
        loc = self._expect("IDENT", "trap").loc
        label = self._expect("IDENT").value
        body = self._parse_block()
        return TrapBlock(label=label, body=body, loc=loc)

    def _parse_block(self) -> List[Stmt]:
        lbrace = self._expect("LBRACE")
        if self._block_depth >= MAX_NESTING_DEPTH:
            raise self._error(
                f"block nesting depth exceeds limit of {MAX_NESTING_DEPTH}",
                lbrace.loc,
            )
        self._block_depth += 1
        try:
            stmts: List[Stmt] = []
            while self._cur().kind != "RBRACE":
                if self._cur().kind == "EOF":
                    raise self._error("unexpected end of file inside block")
                stmts.append(self._parse_stmt())
            self._expect("RBRACE")
            return stmts
        finally:
            self._block_depth -= 1

    # -------------------------------------------------------------------------
    # Statements
    # -------------------------------------------------------------------------
    def _parse_pin_list(self) -> List[str]:
        pins = [self._parse_pin_name()]
        while self._match("COMMA"):
            pins.append(self._parse_pin_name())
        return pins

    def _parse_cond(self) -> CondExpr:
        loc = self._cur().loc
        neg = False
        if self._match("BANG") or self._match("TILDE"):
            neg = True
        tok = self._expect("IDENT")
        k = tok.value
        if k in ("eof", "not_eof", "arb_lost", "arb", "tx_empty", "tx_not_empty", "tsr_has", "diff_idle", "clc_hit", "trigger_hit"):
            norm = {"arb": "arb_lost", "trigger_hit": "clc_hit"}.get(k, k)
            return CondExpr(kind=norm, negated=neg, loc=loc)
        if k in ("pin_high", "pin_low"):
            pin = self._parse_pin_name()
            return CondExpr(kind=k, arg=pin, negated=neg, loc=loc)
        if k in ("dec_nz", "dec_jz"):
            if self._match("LPAREN"):
                cname = self._expect("IDENT").value
                self._expect("RPAREN")
            else:
                cname = self._expect("IDENT").value
            return CondExpr(kind=k, arg=cname, negated=neg, loc=loc)
        # Allow `<pin> == 1` or `<pin> == 0` (including `<dpll>.<field> == 1`)
        pin_name = k
        if self._match("DOT"):
            pin_name = f"{k}.{self._expect('IDENT').value}"
        if self._match("EQEQ") or self._match("EQ"):
            v = self._parse_int()
            if v not in (0, 1):
                raise self._error(f"pin comparison must be 0 or 1, got {v}", tok.loc)
            return CondExpr(kind="pin_high" if v == 1 else "pin_low", arg=pin_name, negated=neg, loc=loc)
        raise self._error(f"unknown condition {k!r}", tok.loc)

    def _parse_stmt(self) -> Stmt:
        tok = self._cur()
        if tok.kind != "IDENT":
            raise self._error(f"expected statement, got {tok.value or tok.kind!r}", tok.loc)
        self._stmt_count += 1
        if self._stmt_count > MAX_STMT_COUNT:
            raise self._error(
                f"statement count exceeds parser complexity budget of {MAX_STMT_COUNT}",
                tok.loc,
            )
        kw = tok.value

        if kw == "drive":
            self._advance()
            pin = self._parse_pin_name()
            self._expect("EQ")
            val = self._parse_int()
            if val not in (0, 1):
                raise self._error(f"drive value must be 0 or 1, got {val}", tok.loc)
            self._expect("SEMI")
            return DriveStmt(pin, val, tok.loc)

        if kw == "toggle":
            self._advance()
            pin = self._parse_pin_name()
            self._expect("SEMI")
            return ToggleStmt(pin, tok.loc)

        if kw == "release":
            self._advance()
            pin = self._parse_pin_name()
            self._expect("SEMI")
            return ReleaseStmt(pin, tok.loc)

        if kw == "drive_diff":
            self._advance()
            vtok = self._cur()
            if vtok.kind == "INT":
                val = str(self._parse_int())
            else:
                val = self._expect("IDENT").value.lower()
            if val not in ("0", "1", "j", "k"):
                raise self._error(f"drive_diff expects 0, 1, j, or k; got {val!r}", vtok.loc)
            pins: List[str] = []
            if self._cur().kind == "IDENT":
                pins = self._parse_pin_list()
            self._expect("SEMI")
            return DriveDiffStmt(val, pins, tok.loc)

        if kw == "drive_se0":
            self._advance()
            pins = self._parse_pin_list() if self._cur().kind == "IDENT" else []
            self._expect("SEMI")
            return DriveSe0Stmt(pins, tok.loc)

        if kw == "idle_diff":
            self._advance()
            pins = self._parse_pin_list() if self._cur().kind == "IDENT" else []
            self._expect("SEMI")
            return IdleDiffStmt(pins, tok.loc)

        if kw == "tristate":
            self._advance()
            pins = self._parse_pin_list()
            self._expect("SEMI")
            return TristateStmt(pins, tok.loc)

        if kw == "enable_oe":
            self._advance()
            pins = self._parse_pin_list()
            self._expect("SEMI")
            return EnableOeStmt(pins, tok.loc)

        if kw == "shift_out":
            self._advance()
            pin = self._expect("IDENT").value
            inv = False
            peek = False
            crc = False
            dur: Optional[Quantity] = None
            while self._cur().kind != "SEMI":
                m = self._expect("IDENT")
                if m.value == "inv":
                    inv = True
                elif m.value == "peek":
                    peek = True
                elif m.value == "crc":
                    crc = True
                elif m.value == "for":
                    dur = self._parse_quantity(allow_symbolic=False)
                else:
                    raise self._error(f"unexpected shift_out modifier {m.value!r}", m.loc)
            self._expect("SEMI")
            return ShiftOutStmt(pin, inv=inv, peek=peek, crc=crc, duration=dur, loc=tok.loc)

        if kw == "shift_out_manchester":
            self._advance()
            pins: List[str] = [self._expect("IDENT").value]
            if self._match("COMMA"):
                pins.append(self._expect("IDENT").value)
            crc = False
            while self._cur().kind != "SEMI":
                m = self._expect("IDENT")
                if m.value == "crc":
                    crc = True
                else:
                    raise self._error(f"unexpected shift_out_manchester modifier {m.value!r}", m.loc)
            self._expect("SEMI")
            return ShiftOutManchesterStmt(pins=pins, crc=crc, loc=tok.loc)

        if kw == "shift_in":
            self._advance()
            pin = self._parse_pin_name()
            inv = False
            crc = False
            while self._cur().kind != "SEMI":
                m = self._expect("IDENT")
                if m.value == "inv":
                    inv = True
                elif m.value == "crc":
                    crc = True
                else:
                    raise self._error(f"unexpected shift_in modifier {m.value!r}", m.loc)
            self._expect("SEMI")
            return ShiftInStmt(pin, inv=inv, crc=crc, loc=tok.loc)

        if kw == "shift_in_diff":
            self._advance()
            pins = []
            crc = False
            while self._cur().kind != "SEMI":
                if self._cur().kind == "IDENT" and self._cur().value == "crc":
                    self._advance()
                    crc = True
                else:
                    pins.append(self._parse_pin_name())
                    self._match("COMMA")
            self._expect("SEMI")
            return ShiftInDiffStmt(pins=pins, crc=crc, loc=tok.loc)

        if kw == "rx_clear":
            self._advance()
            self._expect("SEMI")
            return RxClearStmt(tok.loc)

        if kw == "arb_check":
            self._advance()
            pin = self._expect("IDENT").value if self._cur().kind == "IDENT" else None
            self._expect("SEMI")
            return ArbCheckStmt(pin, tok.loc)

        if kw in ("pull", "pull_wait"):
            self._advance()
            self._expect("SEMI")
            return PullStmt(blocking=(kw == "pull_wait"), loc=tok.loc)

        if kw == "push":
            self._advance()
            self._expect("SEMI")
            return PushStmt(tok.loc)

        if kw == "crc_init":
            self._advance()
            self._expect("SEMI")
            return CrcInitStmt(tok.loc)

        if kw == "irq":
            self._advance()
            host = False
            if self._cur().kind == "IDENT" and self._cur().value == "host":
                self._advance()
                host = True
            self._expect("SEMI")
            return IrqStmt(host=host, loc=tok.loc)

        if kw == "halt":
            self._advance()
            self._expect("SEMI")
            return HaltStmt(tok.loc)

        if kw == "restart":
            self._advance()
            self._expect("SEMI")
            return RestartStmt(tok.loc)

        if kw == "break":
            self._advance()
            self._expect("SEMI")
            return BreakStmt(tok.loc)

        if kw in ("wait_high", "wait_low", "wait_rise", "wait_fall"):
            self._advance()
            pin = self._parse_pin_name()
            self._expect("SEMI")
            return WaitStmt(kind=kw[len("wait_"):], target=pin, loc=tok.loc)

        if kw in ("wait_diff_active", "wait_diff_idle"):
            self._advance()
            pins = self._parse_pin_list() if self._cur().kind == "IDENT" else []
            self._expect("SEMI")
            return WaitStmt(kind=kw[len("wait_"):], pins=pins, loc=tok.loc)

        if kw == "wait_tx":
            self._advance()
            self._expect("SEMI")
            return WaitStmt(kind="tx", loc=tok.loc)

        if kw == "wait_trigger":
            self._advance()
            trig = self._expect("IDENT").value
            self._expect("SEMI")
            return WaitStmt(kind="trigger", target=trig, loc=tok.loc)

        if kw == "wait_dpll":
            self._advance()
            ch_tok = self._cur()
            if ch_tok.kind == "INT":
                ch: Union[int, str] = self._parse_int()
            elif ch_tok.kind == "IDENT":
                ch = self._advance().value
            else:
                raise self._error("wait_dpll expects DPLL channel (0, 1, or declared dpll name)", ch_tok.loc)
            eof = False
            while self._cur().kind != "SEMI":
                m = self._expect("IDENT")
                if m.value == "eof":
                    eof = True
                else:
                    raise self._error(f"unexpected wait_dpll modifier {m.value!r}", m.loc)
            self._expect("SEMI")
            return WaitDpllStmt(channel=ch, eof=eof, loc=tok.loc)

        if kw in ("emit_event", "evt"):
            self._advance()
            self._expect("SEMI")
            return EmitEventStmt(tok.loc)

        if kw in ("wait_event", "wait_evt"):
            self._advance()
            self._expect("SEMI")
            return WaitEventStmt(tok.loc)

        if kw == "counter":
            self._advance()
            cname = self._expect("IDENT").value
            reg_hint: Optional[str] = None
            if self._match("LBRACK"):
                rtok = self._expect("IDENT")
                if rtok.value.upper() not in ("X", "Y"):
                    raise self._error(f"counter register hint must be X or Y, got {rtok.value!r}", rtok.loc)
                reg_hint = rtok.value.upper()
                self._expect("RBRACK")
            init_val: Optional[int] = None
            if self._match("EQ"):
                init_val = self._parse_int()
                if not (0 <= init_val <= 1023):
                    raise self._error(f"counter value {init_val} out of 10-bit range [0, 1023]", tok.loc)
            self._expect("SEMI")
            return CounterDeclStmt(name=cname, init=init_val, reg_hint=reg_hint, loc=tok.loc)

        if kw == "set":
            self._advance()
            cname = self._expect("IDENT").value
            self._expect("EQ")
            val = self._parse_int()
            if not (0 <= val <= 1023):
                raise self._error(f"counter value {val} out of 10-bit range [0, 1023]", tok.loc)
            self._expect("SEMI")
            return SetCounterStmt(name=cname, value=val, loc=tok.loc)

        if kw == "pulse":
            self._advance()
            pin = self._expect("IDENT").value
            self._expect("EQ")
            val = self._parse_int()
            if val not in (0, 1):
                raise self._error(f"pulse value must be 0 or 1, got {val}", tok.loc)
            self._expect("IDENT", "for")
            dur = self._parse_quantity(allow_symbolic=False)
            if not math.isfinite(dur.value) or dur.value <= 0.0:
                raise self._error(f"pulse duration must be finite and > 0 (got {dur})", dur.loc or tok.loc)
            self._expect("SEMI")
            return PulseStmt(pin, val, dur, tok.loc)

        if kw == "delay":
            self._advance()
            dur = self._parse_quantity(allow_symbolic=False)
            if not math.isfinite(dur.value) or dur.value < 0.0:
                raise self._error(f"delay duration must be finite and >= 0 (got {dur})", dur.loc or tok.loc)
            if dur.value == 0.0 and dur.kind != "slots":
                raise self._error(f"delay duration must be > 0 for unit {dur.unit!r} (got {dur})", dur.loc or tok.loc)
            self._expect("SEMI")
            return DelayStmt(dur, tok.loc)

        if kw == "repeat":
            self._advance()
            if self._cur().kind == "IDENT":
                cnt: Union[int, str] = self._advance().value
            else:
                cnt = self._parse_int()
                if cnt < 1:
                    raise self._error(f"repeat count must be >= 1, got {cnt}", tok.loc)
            body = self._parse_block()
            return RepeatStmt(cnt, body, tok.loc)

        if kw == "loop":
            self._advance()
            body = self._parse_block()
            return LoopStmt(body, tok.loc)

        if kw == "do":
            self._advance()
            body = self._parse_block()
            self._expect("IDENT", "while")
            cond = self._parse_cond()
            self._expect("SEMI")
            return DoWhileStmt(body, cond, tok.loc)

        if kw == "while":
            self._advance()
            cond = self._parse_cond()
            body = self._parse_block()
            return WhileStmt(cond, body, tok.loc)

        if kw == "if":
            self._advance()
            cond = self._parse_cond()
            then_body = self._parse_block()
            else_body: List[Stmt] = []
            if self._cur().kind == "IDENT" and self._cur().value == "else":
                else_tok = self._advance()
                if self._cur().kind == "IDENT" and self._cur().value == "if":
                    if self._block_depth >= MAX_NESTING_DEPTH:
                        raise self._error(
                            f"else-if nesting depth exceeds limit of {MAX_NESTING_DEPTH}",
                            else_tok.loc,
                        )
                    self._block_depth += 1
                    try:
                        else_body = [self._parse_stmt()]
                    finally:
                        self._block_depth -= 1
                else:
                    else_body = self._parse_block()
            return IfStmt(cond, then_body, else_body, tok.loc)

        if kw == "at_rate":
            self._advance()
            rate = self._parse_quantity(allow_symbolic=True)
            if rate.kind not in ("protocol_bitrate", "protocol_bit_time"):
                rate.to_hz()  # Validate finite and > 0
            body = self._parse_block()
            return AtRateStmt(rate, body, tok.loc)

        # Counter assignment shorthand: `<counter_name> = <int>;`
        if self._peek().kind == "EQ":
            self._advance()
            self._expect("EQ")
            val = self._parse_int()
            if not (0 <= val <= 1023):
                raise self._error(f"counter value {val} out of 10-bit range [0, 1023]", tok.loc)
            self._expect("SEMI")
            return SetCounterStmt(name=kw, value=val, loc=tok.loc)

        raise self._error(f"unknown statement {kw!r}", tok.loc)


def parse_bproto(source: str, filename: str = "<input>") -> ProtocolAST:
    """Parse `.bproto` source text into a `ProtocolAST`."""
    return Parser(source, filename=filename).parse_protocol()
