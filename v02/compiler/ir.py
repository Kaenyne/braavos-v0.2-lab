"""
BRAAVOS v0.2 VLIW Protocol Compiler — Pass 1: Pin-to-Lane Allocation & Micro-Op IR Lowering.

Transforms the `.bproto` AST into a structured Micro-Op Basic-Block IR:
  - Validates all pin/thread/CRC/trigger references and hardware limits (<=4 threads, <=4 lanes/thread)
  - Performs static open-drain & input-only pin safety checking
  - Automatically allocates thread lanes 0..3 to satisfy BRAAVOS v0.2 VLIW slot constraints
    (lane 0 = TX/RX primary, lane 1 = SS_L1/diff-N, lane 2 = RX_L2/TX_L2/diff-RX-P, lane 3 = SS_L3/diff-RX-N)
  - Lowers high-level structured control flow (`loop`, `do..while`, `while`, `if/else`, `break`,
    `repeat`, `at_rate`, `trap`) into explicit `MicroOp` sequences with exact read/write resource sets
    and causal I/O tags for Pass 3 DAG VLIW packing.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import os
import sys
from typing import Dict, FrozenSet, List, Optional, Set, Tuple, Union

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_SW_DIR = os.path.join(os.path.dirname(_COMPILER_DIR), "sw")
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402

from .errors import PinSafetyError, ResourceError, SemanticError, SourceLoc
from .frontend import (
    ArbCheckStmt,
    AtRateStmt,
    BreakStmt,
    CondExpr,
    CrcDecl,
    CrcInitStmt,
    DelayStmt,
    DoWhileStmt,
    DriveDiffStmt,
    DriveSe0Stmt,
    DriveStmt,
    EnableOeStmt,
    HaltStmt,
    IdleDiffStmt,
    IfStmt,
    IrqStmt,
    LoopStmt,
    PinDecl,
    ProtocolAST,
    PullStmt,
    PulseStmt,
    PushStmt,
    Quantity,
    ReleaseStmt,
    RepeatStmt,
    RestartStmt,
    RxClearStmt,
    ShiftInDiffStmt,
    ShiftInStmt,
    ShiftOutManchesterStmt,
    ShiftOutStmt,
    Stmt,
    ThreadDecl,
    ToggleStmt,
    TristateStmt,
    WaitStmt,
    WhileStmt,
)
from .lut_synth import FrontEndSynthesis


# =============================================================================
# Pin Helpers
# =============================================================================
def pin_input_sel(pin: PinDecl) -> int:
    """Return 5-bit input crossbar index for `T_LANEIN0`/`T_LANEIN1`."""
    if pin.bank == "uio":
        return pin.index
    if pin.bank == "uo":
        return 8 + pin.index
    if pin.bank == "ui":
        return 16 + pin.index
    raise SemanticError(f"unsupported pin bank {pin.bank!r}", pin.loc)


def pin_output_idx(pin: PinDecl) -> Optional[int]:
    """Return output crossbar PINSEL index (0..13), or None for input-only `ui`."""
    if pin.bank == "uio":
        return pin.index
    if pin.bank == "uo":
        return 8 + pin.index
    return None


# =============================================================================
# Micro-Op & Structured IR Data Structures
# =============================================================================
@dataclass
class MicroOp:
    """Single unbundled hardware micro-operation before Pass 3 VLIW packing."""

    uid: int
    slot: str  # "TX", "RX", "OE", "SS", "CRC", "FLOW", "DELAY"
    op: str    # e.g. "TX_TSR", "SS_L1_0", "RX_SAMP_L2", "FLOW_JFLAG", "DELAY"
    imm: Union[int, str] = 0
    imm_hi: int = 0
    reads: FrozenSet[str] = frozenset()
    writes: FrozenSet[str] = frozenset()
    is_pin_out: bool = False
    is_pin_in: bool = False
    is_branch: bool = False
    is_barrier: bool = False
    pin_same_cycle_with: Optional[int] = None   # Must schedule in the exact same bundle as uid
    allow_same_cycle_after: FrozenSet[int] = frozenset()  # Hardware comb-forwarded deps (lat=0)
    duration: Optional[Quantity] = None         # Non-None for `delay`, `pulse`, `shift_out ... for dur`
    pin_name: Optional[str] = None
    loc: Optional[SourceLoc] = None


@dataclass
class IRNode:
    """Base node in structured per-thread IR."""

    pass


@dataclass
class LabelNode(IRNode):
    name: str
    is_trap: bool = False


@dataclass
class OpBlockNode(IRNode):
    """Straight-line sequence of micro-ops (a basic block fragment)."""

    ops: List[MicroOp] = field(default_factory=list)


@dataclass
class RepeatNode(IRNode):
    """Structured `repeat N { ... }` region (resolved to RPT vs X/Y in Pass 3)."""

    count: int
    body: List[IRNode]
    rate_region_id: Optional[int] = None
    loc: Optional[SourceLoc] = None


@dataclass
class RateRegionInfo:
    """Metadata describing an `at_rate` timing-budget region."""

    region_id: int
    rate_qty: Quantity
    is_loop_body: bool
    loc: Optional[SourceLoc] = None


@dataclass
class RateMarkerNode(IRNode):
    """Marks start or end of an `at_rate` region in the IR stream."""

    region_id: int
    is_start: bool
    rate_qty: Quantity
    is_loop_body: bool = False
    loc: Optional[SourceLoc] = None


@dataclass
class ThreadLaneMap:
    """Allocated lane 0..3 bindings and CSR values for one hardware thread."""

    pin_to_lane: Dict[str, int]
    lane_to_pin: Dict[int, PinDecl]
    output_lanes: Set[int]
    input_lanes: Set[int]
    od_mask: int
    init_out: int
    init_oe: int
    lanecfg: int
    lanein0: int
    lanein1: int
    pinsel: List[Tuple[int, int, int, int]]


@dataclass
class ThreadIR:
    """Pass 1 lowered IR for a single hardware thread."""

    tid: int
    decl: ThreadDecl
    lanes: ThreadLaneMap
    shift: int
    nodes: List[IRNode]
    rate_regions: Dict[int, RateRegionInfo]
    trap_label: Optional[str]
    trap_clc_mask: int
    total_micro_ops: int


@dataclass
class CompiledCrc:
    """Compiled hardware CRC0 / CRC1 configuration."""

    crc_idx: int
    name: str
    cfg: int
    poly: int
    init: int
    width: int
    reflect: bool
    tap_dir: str
    tap_tid: int

    def as_tuple(self) -> Tuple[int, int, int, int]:
        return (self.crc_idx, self.cfg, self.poly, self.init)


@dataclass
class ProtocolIR:
    """Complete Pass 1 output for the entire protocol."""

    ast: ProtocolAST
    pins_by_name: Dict[str, PinDecl]
    frontend: FrontEndSynthesis
    crcs: List[CompiledCrc]
    threads: Dict[int, ThreadIR]
    thread_ids: Dict[str, int]
    source: Optional[str] = None


# =============================================================================
# Pin Validation & Automatic Lane Allocation
# =============================================================================
def validate_pins(ast: ProtocolAST, source: Optional[str]) -> Dict[str, PinDecl]:
    pins: Dict[str, PinDecl] = {}
    used_hw: Dict[Tuple[str, int], str] = {}
    limits = {"uio": 7, "uo": 5, "ui": 4}

    for p in ast.pins:
        if p.name in pins:
            raise SemanticError(f"duplicate pin declaration '{p.name}'", p.loc, source)
        if not (0 <= p.index <= limits[p.bank]):
            raise ResourceError(
                f"pin '{p.name}' index {p.bank}[{p.index}] out of range [0, {limits[p.bank]}]",
                p.loc,
                source,
            )
        if p.bank == "ui" and p.mode != "input":
            raise PinSafetyError(
                f"pin '{p.name}' on input-only bank ui[{p.index}] must have mode 'input'",
                p.loc,
                source,
            )
        if p.bank == "uo" and p.mode == "open_drain":
            raise PinSafetyError(
                f"pin '{p.name}' on output-only bank uo[{p.index}] does not support open_drain",
                p.loc,
                source,
            )
        hw_key = (p.bank, p.index)
        if hw_key in used_hw:
            raise ResourceError(
                f"hardware pin {p.bank}[{p.index}] bound twice ('{used_hw[hw_key]}' and '{p.name}')",
                p.loc,
                source,
            )
        used_hw[hw_key] = p.name
        pins[p.name] = p
    return pins


@dataclass
class _PinUsage:
    tx_shift: List[str] = field(default_factory=list)
    arb_pins: List[str] = field(default_factory=list)
    diff_tx: Optional[Tuple[str, str]] = None
    diff_rx: Optional[Tuple[str, str]] = None
    rx_shift: List[str] = field(default_factory=list)
    needs_oe_or_tog: Set[str] = field(default_factory=set)
    driven: List[str] = field(default_factory=list)
    read: List[str] = field(default_factory=list)
    manchester_clobbers_l1: bool = False

    def add_driven(self, name: str) -> None:
        if name not in self.driven:
            self.driven.append(name)

    def add_read(self, name: str) -> None:
        if name not in self.read:
            self.read.append(name)


def _scan_pin_usage(
    stmts: List[Stmt],
    pins: Dict[str, PinDecl],
    usage: _PinUsage,
    source: Optional[str],
) -> None:
    def _chk(name: str, loc: Optional[SourceLoc]) -> PinDecl:
        if name not in pins:
            raise SemanticError(f"undefined pin '{name}'", loc, source)
        return pins[name]

    def _chk_out(name: str, loc: Optional[SourceLoc], val: Optional[int] = None) -> PinDecl:
        p = _chk(name, loc)
        if p.mode == "input":
            raise PinSafetyError(f"cannot drive input-only pin '{name}'", loc, source)
        if p.mode == "open_drain" and val == 1:
            raise PinSafetyError(
                f"open-drain safety violation: cannot push-pull drive '{name}=1' on open_drain pin "
                f"(use 'release {name}' instead)",
                loc,
                source,
            )
        return p

    def _scan_cond(cond: CondExpr) -> None:
        if cond.kind in ("pin_high", "pin_low") and cond.arg:
            _chk(cond.arg, cond.loc)
            usage.add_read(cond.arg)

    for s in stmts:
        if isinstance(s, DriveStmt):
            _chk_out(s.pin, s.loc, val=s.value)
            usage.add_driven(s.pin)
        elif isinstance(s, ToggleStmt):
            p = _chk_out(s.pin, s.loc)
            if p.mode == "open_drain":
                raise PinSafetyError(
                    f"open-drain safety violation: cannot toggle open_drain pin '{s.pin}' push-pull",
                    s.loc,
                    source,
                )
            usage.add_driven(s.pin)
            usage.needs_oe_or_tog.add(s.pin)
        elif isinstance(s, ReleaseStmt):
            _chk_out(s.pin, s.loc, val=0)
            usage.add_driven(s.pin)
        elif isinstance(s, PulseStmt):
            _chk_out(s.pin, s.loc, val=s.value)
            usage.add_driven(s.pin)
        elif isinstance(s, (EnableOeStmt, TristateStmt)):
            for pn in s.pins:
                _chk_out(pn, s.loc)
                usage.add_driven(pn)
                usage.needs_oe_or_tog.add(pn)
            if len(s.pins) == 2 and usage.diff_tx is None:
                usage.diff_tx = (s.pins[0], s.pins[1])
        elif isinstance(s, ShiftOutStmt):
            _chk_out(s.pin, s.loc)
            if s.pin not in usage.tx_shift:
                usage.tx_shift.append(s.pin)
            usage.add_driven(s.pin)
        elif isinstance(s, ShiftOutManchesterStmt):
            if len(s.pins) == 2:
                _chk_out(s.pins[0], s.loc)
                _chk_out(s.pins[1], s.loc)
                usage.diff_tx = (s.pins[0], s.pins[1])
                usage.add_driven(s.pins[0])
                usage.add_driven(s.pins[1])
            elif len(s.pins) == 1:
                _chk_out(s.pins[0], s.loc)
                if s.pins[0] not in usage.tx_shift:
                    usage.tx_shift.append(s.pins[0])
                usage.add_driven(s.pins[0])
                # Hardware TX_DIFF_PEEK / TX_DIFF_SHIFT always writes both t_out[0] and t_out[1]
                usage.manchester_clobbers_l1 = True
            else:
                raise SemanticError("shift_out_manchester expects 1 or 2 pins", s.loc, source)
        elif isinstance(s, (DriveDiffStmt, DriveSe0Stmt, IdleDiffStmt)):
            if len(s.pins) == 2:
                _chk_out(s.pins[0], s.loc)
                _chk_out(s.pins[1], s.loc)
                usage.diff_tx = (s.pins[0], s.pins[1])
                usage.add_driven(s.pins[0])
                usage.add_driven(s.pins[1])
        elif isinstance(s, ShiftInStmt):
            _chk(s.pin, s.loc)
            if s.pin not in usage.rx_shift:
                usage.rx_shift.append(s.pin)
            usage.add_read(s.pin)
        elif isinstance(s, ShiftInDiffStmt):
            if len(s.pins) == 2:
                _chk(s.pins[0], s.loc)
                _chk(s.pins[1], s.loc)
                usage.diff_rx = (s.pins[0], s.pins[1])
                usage.add_read(s.pins[0])
                usage.add_read(s.pins[1])
        elif isinstance(s, ArbCheckStmt):
            if s.pin:
                _chk(s.pin, s.loc)
                if s.pin not in usage.arb_pins:
                    usage.arb_pins.append(s.pin)
                usage.add_read(s.pin)
        elif isinstance(s, WaitStmt):
            if s.kind in ("high", "low", "rise", "fall") and s.target:
                _chk(s.target, s.loc)
                usage.add_read(s.target)
            elif s.kind in ("diff_active", "diff_idle") and len(s.pins) == 2:
                _chk(s.pins[0], s.loc)
                _chk(s.pins[1], s.loc)
                usage.diff_rx = (s.pins[0], s.pins[1])
                usage.add_read(s.pins[0])
                usage.add_read(s.pins[1])
        elif isinstance(s, (RepeatStmt, LoopStmt, AtRateStmt)):
            _scan_pin_usage(s.body, pins, usage, source)
        elif isinstance(s, DoWhileStmt):
            _scan_pin_usage(s.body, pins, usage, source)
            _scan_cond(s.cond)
        elif isinstance(s, WhileStmt):
            _scan_cond(s.cond)
            _scan_pin_usage(s.body, pins, usage, source)
        elif isinstance(s, IfStmt):
            _scan_cond(s.cond)
            _scan_pin_usage(s.then_body, pins, usage, source)
            _scan_pin_usage(s.else_body, pins, usage, source)


def allocate_thread_lanes(
    tid: int,
    td: ThreadDecl,
    pins: Dict[str, PinDecl],
    pin_decl_order: List[str],
    trap_clc_mask: int,
    source: Optional[str],
) -> ThreadLaneMap:
    """Allocate hardware lanes 0..3 for thread `tid` based on VLIW slot constraints."""
    usage = _PinUsage()
    _scan_pin_usage(td.body, pins, usage, source)
    for tb in td.traps:
        _scan_pin_usage(tb.body, pins, usage, source)

    pin_to_lane: Dict[str, int] = {}
    lane_to_pin: Dict[int, PinDecl] = {}

    def assign(name: str, lane: int, reason: str) -> None:
        if name in pin_to_lane:
            if pin_to_lane[name] != lane:
                raise ResourceError(
                    f"thread '{td.name}': pin '{name}' required on lane {lane} ({reason}) "
                    f"but already bound to lane {pin_to_lane[name]}",
                    td.loc,
                    source,
                )
            return
        if lane in lane_to_pin:
            raise ResourceError(
                f"thread '{td.name}': lane {lane} ({reason}) already occupied by '{lane_to_pin[lane].name}', "
                f"cannot assign '{name}'",
                td.loc,
                source,
            )
        pin_to_lane[name] = lane
        lane_to_pin[lane] = pins[name]

    # 1. Fixed differential & primary TX shift lanes
    if usage.diff_tx is not None:
        assign(usage.diff_tx[0], 0, "differential TX+")
        assign(usage.diff_tx[1], 1, "differential TX-")
    if usage.tx_shift:
        if len(usage.tx_shift) > 1:
            raise ResourceError(
                f"thread '{td.name}': shift_out only supported on lane 0, "
                f"cannot shift_out multiple pins ({', '.join(usage.tx_shift)})",
                td.loc,
                source,
            )
        assign(usage.tx_shift[0], 0, "shift_out")
    if usage.arb_pins:
        if len(usage.arb_pins) > 1:
            raise ResourceError(
                f"thread '{td.name}': arb_check only supported on lane 0, "
                f"cannot arb_check multiple pins ({', '.join(usage.arb_pins)})",
                td.loc,
                source,
            )
        assign(usage.arb_pins[0], 0, "arb_check")

    # 2. Differential RX pair -> lanes 2 & 3
    if usage.diff_rx is not None:
        assign(usage.diff_rx[0], 2, "differential RX+")
        assign(usage.diff_rx[1], 3, "differential RX-")

    # 3. Single-ended RX shift pins -> lane 0 if free, else lane 2
    for pn in usage.rx_shift:
        if pn in pin_to_lane:
            if pin_to_lane[pn] not in (0, 2):
                raise ResourceError(
                    f"thread '{td.name}': shift_in pin '{pn}' bound to lane {pin_to_lane[pn]} "
                    f"(hardware RX_SAMP only supports lanes 0 and 2)",
                    td.loc,
                    source,
                )
            continue
        if 0 not in lane_to_pin:
            assign(pn, 0, "shift_in")
        elif 2 not in lane_to_pin:
            assign(pn, 2, "shift_in")
        else:
            raise ResourceError(
                f"thread '{td.name}': no RX-capable lane (0 or 2) available for shift_in '{pn}'",
                td.loc,
                source,
            )

    # 4. Remaining driven pins: prioritize pins needing OE/toggle/open_drain, then pin declaration order
    # Prefer lane 1 (SS_L1_*), then lane 3 (SS_L3_*), then lane 0 (TX_C0/1), then lane 2 (TX_L2_0/1).
    # If single-pin shift_out_manchester is used without an explicit differential TX pair, reserve
    # Lane 1 from output allocation because TX_DIFF_PEEK/TX_DIFF_SHIFT writes both t_out[0] and t_out[1].
    reserved_out_lanes: Set[int] = set()
    if usage.manchester_clobbers_l1 and usage.diff_tx is None:
        reserved_out_lanes.add(1)

    decl_rank = {name: i for i, name in enumerate(pin_decl_order)}
    rem_driven = [p for p in usage.driven if p not in pin_to_lane]
    rem_driven.sort(
        key=lambda p: (
            0 if (p in usage.needs_oe_or_tog or pins[p].mode == "open_drain") else 1,
            decl_rank.get(p, 999),
        )
    )
    for pn in rem_driven:
        needs_l01 = (pn in usage.needs_oe_or_tog) or (pins[pn].mode == "open_drain")
        pref = (1, 0) if needs_l01 else (1, 3, 2, 0)
        placed = False
        for lane in pref:
            if lane not in lane_to_pin and lane not in reserved_out_lanes:
                assign(pn, lane, "driven pin")
                placed = True
                break
        if not placed:
            if 1 in reserved_out_lanes and needs_l01:
                raise ResourceError(
                    f"thread '{td.name}': pin '{pn}' requires OE/toggle/open-drain lane (0 or 1), "
                    f"but lane 1 is reserved by single-pin shift_out_manchester (TX_DIFF writes t_out[1])",
                    td.loc,
                    source,
                )
            raise ResourceError(
                f"thread '{td.name}': exceeds 4 hardware lanes (or no OE/open-drain capable lane) for pin '{pn}'",
                td.loc,
                source,
            )

    # 5. Remaining read-only pins -> any free lane 0..3 (prefer non-reserved lanes first)
    for pn in usage.read:
        if pn in pin_to_lane:
            continue
        placed = False
        for lane in (0, 2, 3, 1):
            if lane not in lane_to_pin:
                assign(pn, lane, "input pin")
                placed = True
                break
        if not placed:
            raise ResourceError(
                f"thread '{td.name}': exceeds 4 hardware lanes for input pin '{pn}'",
                td.loc,
                source,
            )

    output_lanes = {pin_to_lane[p] for p in usage.driven if p in pin_to_lane}
    input_lanes = {pin_to_lane[p] for p in usage.read if p in pin_to_lane}

    # Build T_LANECFG, T_LANEIN0/1, and PINSEL entries
    od_mask = 0
    init_out = 0
    init_oe = 0
    lane_in_sels = [0, 0, 0, 0]
    pinsel: List[Tuple[int, int, int, int]] = []

    for lane, p in sorted(lane_to_pin.items()):
        if lane in input_lanes:
            lane_in_sels[lane] = pin_input_sel(p)
        if lane in output_lanes:
            if p.mode == "open_drain":
                od_mask |= 1 << lane
                # Open-drain idle released = out=1, oe=1 -> hardware enforces oe & ~out = 0 (Hi-Z!)
                init_val = 1 if p.init is None else (1 if p.init == "hiz" else int(p.init))
                init_out |= (init_val & 1) << lane
                init_oe |= 1 << lane
            else:
                if p.init == "hiz" or (p.init is None and p.mode == "bidir"):
                    init_out |= 0 << lane
                    init_oe |= 0 << lane
                else:
                    init_val = 0 if p.init is None else int(p.init)
                    init_out |= (init_val & 1) << lane
                    init_oe |= 1 << lane
            out_idx = pin_output_idx(p)
            if out_idx is not None:
                pinsel.append((out_idx, 1, tid, lane))

    lanecfg = ((trap_clc_mask & 0xF) << 12) | ((init_oe & 0xF) << 8) | ((init_out & 0xF) << 4) | (od_mask & 0xF)
    lanein0 = ((lane_in_sels[1] & 0x1F) << 8) | (lane_in_sels[0] & 0x1F)
    lanein1 = ((lane_in_sels[3] & 0x1F) << 8) | (lane_in_sels[2] & 0x1F)

    return ThreadLaneMap(
        pin_to_lane=pin_to_lane,
        lane_to_pin=lane_to_pin,
        output_lanes=output_lanes,
        input_lanes=input_lanes,
        od_mask=od_mask,
        init_out=init_out,
        init_oe=init_oe,
        lanecfg=lanecfg,
        lanein0=lanein0,
        lanein1=lanein1,
        pinsel=pinsel,
    )


# =============================================================================
# Structured Statement Lowering to Micro-Op IR
# =============================================================================
_COND_TO_JFLAG: Dict[str, Tuple[int, Optional[int]]] = {
    # kind -> (jflag_code, inverted_jflag_code_or_None)
    "eof": (D.JF_EOF, D.JF_NOT_EOF),
    "not_eof": (D.JF_NOT_EOF, D.JF_EOF),
    "arb_lost": (D.JF_ARB, None),
    "tx_empty": (D.JF_TX_EMPTY, D.JF_TX_NEMPTY),
    "tx_not_empty": (D.JF_TX_NEMPTY, D.JF_TX_EMPTY),
    "tsr_has": (D.JF_TSR_HAS, None),
    "diff_idle": (D.JF_DIFF_IDLE, None),
    "clc_hit": (D.JF_CLC_HIT, None),
}


class _ThreadLowerer:
    def __init__(
        self,
        tid: int,
        td: ThreadDecl,
        lanes: ThreadLaneMap,
        pins: Dict[str, PinDecl],
        frontend: FrontEndSynthesis,
        source: Optional[str],
    ):
        self.tid = tid
        self.td = td
        self.lanes = lanes
        self.pins = pins
        self.frontend = frontend
        self.source = source
        self._uid = 0
        self._lbl_cnt = 0
        self._rate_cnt = 0
        self.rate_regions: Dict[int, RateRegionInfo] = {}
        self.cold_blocks: List[IRNode] = []
        self._break_stack: List[str] = []
        self._start_label = f"__t{tid}_start"

    def _next_uid(self) -> int:
        u = self._uid
        self._uid += 1
        return u

    def _fresh_label(self, prefix: str) -> str:
        self._lbl_cnt += 1
        return f"__t{self.tid}_{prefix}_{self._lbl_cnt}"

    def _op(self, **kw) -> MicroOp:
        return MicroOp(uid=self._next_uid(), **kw)

    def _lane(self, pin_name: str, loc: Optional[SourceLoc]) -> int:
        if pin_name not in self.lanes.pin_to_lane:
            raise SemanticError(f"pin '{pin_name}' not bound in thread '{self.td.name}'", loc, self.source)
        return self.lanes.pin_to_lane[pin_name]

    def _emit_cond_jump(self, cond: CondExpr, target: str, invert: bool = False) -> Optional[MicroOp]:
        """Return a conditional branch MicroOp if hardware directly supports it (or None if not invertible)."""
        eff_neg = cond.negated ^ invert
        if cond.kind in ("pin_high", "pin_low"):
            assert cond.arg is not None
            lane = self._lane(cond.arg, cond.loc)
            level = 1 if cond.kind == "pin_high" else 0
            if eff_neg:
                level ^= 1
            imm_hi = ((level & 1) << 2) | (lane & 3)
            return self._op(
                slot="FLOW",
                op="FLOW_JPIN",
                imm=target,
                imm_hi=imm_hi,
                reads=frozenset({f"PIN_IN:{lane}"}),
                is_pin_in=True,
                is_branch=True,
                loc=cond.loc,
            )

        if cond.kind not in _COND_TO_JFLAG:
            raise SemanticError(f"unsupported condition {cond.kind!r}", cond.loc, self.source)
        jf, inv_jf = _COND_TO_JFLAG[cond.kind]
        code = inv_jf if eff_neg else jf
        if code is None:
            return None

        flag_reads: Set[str] = set()
        if code in (D.JF_EOF, D.JF_NOT_EOF):
            flag_reads.add("FLAG_EOF")
        elif code == D.JF_ARB:
            flag_reads.add("FLAG_ARB")
        elif code in (D.JF_TX_EMPTY, D.JF_TX_NEMPTY):
            flag_reads.add("TX_FIFO")
        elif code == D.JF_TSR_HAS:
            flag_reads.add("TSR_CNT")
        elif code == D.JF_DIFF_IDLE:
            flag_reads.update({"PIN_IN:2", "PIN_IN:3"})
        elif code == D.JF_CLC_HIT:
            flag_reads.add("CLC")

        return self._op(
            slot="FLOW",
            op="FLOW_JFLAG",
            imm=target,
            imm_hi=code,
            reads=frozenset(flag_reads),
            is_branch=True,
            loc=cond.loc,
        )

    def _emit_drive(self, pin_name: str, val: int, loc: Optional[SourceLoc], duration: Optional[Quantity] = None) -> MicroOp:
        lane = self._lane(pin_name, loc)
        if lane == 0:
            op_name = "TX_C1" if val else "TX_C0"
            return self._op(
                slot="TX", op=op_name,
                writes=frozenset({"PIN_OUT:0"}), is_pin_out=True,
                duration=duration, pin_name=pin_name, loc=loc,
            )
        if lane == 1:
            op_name = "SS_L1_1" if val else "SS_L1_0"
            return self._op(
                slot="SS", op=op_name,
                writes=frozenset({"PIN_OUT:1", "PIN_OE:1"}), is_pin_out=True,
                duration=duration, pin_name=pin_name, loc=loc,
            )
        if lane == 2:
            op_name = "TX_L2_1" if val else "TX_L2_0"
            return self._op(
                slot="TX", op=op_name,
                writes=frozenset({"PIN_OUT:2"}), is_pin_out=True,
                duration=duration, pin_name=pin_name, loc=loc,
            )
        if lane == 3:
            op_name = "SS_L3_1" if val else "SS_L3_0"
            return self._op(
                slot="SS", op=op_name,
                writes=frozenset({"PIN_OUT:3", "PIN_OE:3"}), is_pin_out=True,
                duration=duration, pin_name=pin_name, loc=loc,
            )
        raise ResourceError(f"invalid lane {lane}", loc, self.source)

    def _is_terminating(self, stmts: List[Stmt]) -> bool:
        return bool(stmts) and isinstance(stmts[-1], (HaltStmt, BreakStmt, RestartStmt))

    def lower_stmts(self, stmts: List[Stmt]) -> List[IRNode]:
        nodes: List[IRNode] = []
        cur_ops: List[MicroOp] = []

        def flush() -> None:
            nonlocal cur_ops
            if cur_ops:
                nodes.append(OpBlockNode(ops=cur_ops))
                cur_ops = []

        i = 0
        n = len(stmts)
        while i < n:
            s = stmts[i]

            # Peephole: `wait_tx; pull;` -> single atomic `FLOW_PULL_WAIT`!
            if (
                isinstance(s, WaitStmt)
                and s.kind == "tx"
                and i + 1 < n
                and isinstance(stmts[i + 1], PullStmt)
            ):
                cur_ops.append(
                    self._op(
                        slot="FLOW",
                        op="FLOW_PULL_WAIT",
                        reads=frozenset({"TX_FIFO"}),
                        writes=frozenset({"TSR", "TSR_CNT", "TX_FIFO"}),
                        is_barrier=True,
                        loc=s.loc,
                    )
                )
                i += 2
                continue

            if isinstance(s, DriveStmt):
                cur_ops.append(self._emit_drive(s.pin, s.value, s.loc))

            elif isinstance(s, ToggleStmt):
                lane = self._lane(s.pin, s.loc)
                if lane == 0:
                    cur_ops.append(
                        self._op(
                            slot="TX", op="TX_TOG",
                            reads=frozenset({"PIN_OUT:0"}), writes=frozenset({"PIN_OUT:0"}),
                            is_pin_out=True, pin_name=s.pin, loc=s.loc,
                        )
                    )
                elif lane == 1:
                    cur_ops.append(
                        self._op(
                            slot="SS", op="SS_L1_TOG",
                            reads=frozenset({"PIN_OUT:1"}), writes=frozenset({"PIN_OUT:1", "PIN_OE:1"}),
                            is_pin_out=True, pin_name=s.pin, loc=s.loc,
                        )
                    )
                else:
                    raise ResourceError(f"toggle only supported on lane 0 or 1, '{s.pin}' is on lane {lane}", s.loc, self.source)

            elif isinstance(s, ReleaseStmt):
                p = self.pins[s.pin]
                if p.mode == "open_drain":
                    # On open_drain lane (od_mask=1), driving out=1 releases the bus to Hi-Z safely!
                    cur_ops.append(self._emit_drive(s.pin, 1, s.loc))
                else:
                    lane = self._lane(s.pin, s.loc)
                    oe_op = {0: "OE_L0_HIZ", 1: "OE_L1_HIZ"}.get(lane)
                    if oe_op is None:
                        raise ResourceError(f"cannot tristate push_pull pin '{s.pin}' on lane {lane}", s.loc, self.source)
                    cur_ops.append(
                        self._op(
                            slot="OE", op=oe_op,
                            writes=frozenset({f"PIN_OE:{lane}"}), is_pin_out=True,
                            pin_name=s.pin, loc=s.loc,
                        )
                    )

            elif isinstance(s, PulseStmt):
                cur_ops.append(self._emit_drive(s.pin, s.value, s.loc, duration=s.duration))

            elif isinstance(s, DelayStmt):
                cur_ops.append(
                    self._op(
                        slot="DELAY",
                        op="DELAY",
                        duration=s.duration,
                        loc=s.loc,
                    )
                )

            elif isinstance(s, DriveDiffStmt):
                op_name = "TX_DIFF_J" if s.val in ("1", "j") else "TX_DIFF_K"
                cur_ops.append(
                    self._op(
                        slot="TX", op=op_name,
                        writes=frozenset({"PIN_OUT:0", "PIN_OUT:1"}),
                        is_pin_out=True, loc=s.loc,
                    )
                )

            elif isinstance(s, DriveSe0Stmt):
                cur_ops.append(
                    self._op(
                        slot="TX", op="TX_SE0",
                        writes=frozenset({"PIN_OUT:0", "PIN_OUT:1"}),
                        is_pin_out=True, loc=s.loc,
                    )
                )

            elif isinstance(s, IdleDiffStmt):
                cur_ops.append(
                    self._op(
                        slot="TX", op="TX_IDLE_DIFF",
                        writes=frozenset({"PIN_OUT:0", "PIN_OUT:1", "PIN_OE:0", "PIN_OE:1"}),
                        is_pin_out=True, loc=s.loc,
                    )
                )

            elif isinstance(s, EnableOeStmt):
                lanes_used = sorted(self._lane(pn, s.loc) for pn in s.pins)
                if lanes_used == [0]:
                    op_name, wr = "OE_L0_DRV", frozenset({"PIN_OE:0"})
                elif lanes_used == [1]:
                    op_name, wr = "OE_L1_DRV", frozenset({"PIN_OE:1"})
                elif lanes_used == [0, 1]:
                    op_name, wr = "OE_DIFF_DRV", frozenset({"PIN_OE:0", "PIN_OE:1"})
                else:
                    raise ResourceError(f"enable_oe unsupported for lane set {lanes_used}", s.loc, self.source)
                cur_ops.append(self._op(slot="OE", op=op_name, writes=wr, is_pin_out=True, loc=s.loc))

            elif isinstance(s, TristateStmt):
                lanes_used = sorted(self._lane(pn, s.loc) for pn in s.pins)
                if lanes_used == [0]:
                    op_name, wr = "OE_L0_HIZ", frozenset({"PIN_OE:0"})
                elif lanes_used == [1]:
                    op_name, wr = "OE_L1_HIZ", frozenset({"PIN_OE:1"})
                elif lanes_used == [0, 1]:
                    op_name, wr = "OE_DIFF_HIZ", frozenset({"PIN_OE:0", "PIN_OE:1"})
                else:
                    op_name, wr = "OE_ALL_HIZ", frozenset({"PIN_OE:0", "PIN_OE:1", "PIN_OE:2", "PIN_OE:3"})
                cur_ops.append(self._op(slot="OE", op=op_name, writes=wr, is_pin_out=True, loc=s.loc))

            elif isinstance(s, ShiftOutStmt):
                lane = self._lane(s.pin, s.loc)
                if lane != 0:
                    raise ResourceError(f"shift_out requires lane 0, '{s.pin}' is on lane {lane}", s.loc, self.source)
                if s.peek:
                    op_name = "TX_TSR_PEEK"
                    wr = frozenset({"PIN_OUT:0"})
                elif s.inv:
                    op_name = "TX_TSR_INV"
                    wr = frozenset({"PIN_OUT:0", "TSR", "TSR_CNT", "TX_FIFO"})
                else:
                    op_name = "TX_TSR"
                    wr = frozenset({"PIN_OUT:0", "TSR", "TSR_CNT", "TX_FIFO"})
                tx_op = self._op(
                    slot="TX", op=op_name,
                    reads=frozenset({"TSR", "TSR_CNT", "TX_FIFO"}),
                    writes=wr,
                    is_pin_out=True,
                    duration=s.duration,
                    pin_name=s.pin,
                    loc=s.loc,
                )
                cur_ops.append(tx_op)
                if s.crc:
                    cur_ops.append(
                        self._op(
                            slot="CRC", op="CRC_TX",
                            reads=frozenset({"TSR"}),
                            writes=frozenset({"CRC"}),
                            pin_same_cycle_with=tx_op.uid,
                            loc=s.loc,
                        )
                    )

            elif isinstance(s, ShiftOutManchesterStmt):
                # 2-phase IEEE 802.3 differential Manchester: Phase 1 DIFF_PEEK (+ optional CRC_TX), Phase 2 DIFF_SHIFT
                p1 = self._op(
                    slot="TX", op="TX_DIFF_PEEK",
                    reads=frozenset({"TSR"}),
                    writes=frozenset({"PIN_OUT:0", "PIN_OUT:1"}),
                    is_pin_out=True,
                    loc=s.loc,
                )
                cur_ops.append(p1)
                if s.crc:
                    cur_ops.append(
                        self._op(
                            slot="CRC", op="CRC_TX",
                            reads=frozenset({"TSR"}),
                            writes=frozenset({"CRC"}),
                            pin_same_cycle_with=p1.uid,
                            loc=s.loc,
                        )
                    )
                p2 = self._op(
                    slot="TX", op="TX_DIFF_SHIFT",
                    reads=frozenset({"TSR", "TSR_CNT", "TX_FIFO"}),
                    writes=frozenset({"PIN_OUT:0", "PIN_OUT:1", "TSR", "TSR_CNT", "TX_FIFO"}),
                    is_pin_out=True,
                    loc=s.loc,
                )
                cur_ops.append(p2)

            elif isinstance(s, ShiftInStmt):
                lane = self._lane(s.pin, s.loc)
                if lane == 0:
                    op_name = "RX_SAMP_L0_INV" if s.inv else "RX_SAMP_L0"
                elif lane == 2:
                    if s.inv:
                        raise ResourceError("shift_in inv only supported on lane 0", s.loc, self.source)
                    op_name = "RX_SAMP_L2"
                else:
                    raise ResourceError(f"shift_in unsupported on lane {lane}", s.loc, self.source)
                rx_op = self._op(
                    slot="RX", op=op_name,
                    reads=frozenset({f"PIN_IN:{lane}", "RSR"}),
                    writes=frozenset({"RSR", "RX_FIFO"}),
                    is_pin_in=True,
                    pin_name=s.pin,
                    loc=s.loc,
                )
                cur_ops.append(rx_op)
                if s.crc:
                    cur_ops.append(
                        self._op(
                            slot="CRC", op="CRC_RX",
                            reads=frozenset({"RSR"}),
                            writes=frozenset({"CRC"}),
                            pin_same_cycle_with=rx_op.uid,
                            loc=s.loc,
                        )
                    )

            elif isinstance(s, ShiftInDiffStmt):
                rx_op = self._op(
                    slot="RX", op="RX_SAMP_DIFF",
                    reads=frozenset({"PIN_IN:2", "PIN_IN:3", "RSR"}),
                    writes=frozenset({"RSR", "RX_FIFO", "FLAG_EOF"}),
                    is_pin_in=True,
                    loc=s.loc,
                )
                cur_ops.append(rx_op)
                if s.crc:
                    cur_ops.append(
                        self._op(
                            slot="CRC", op="CRC_RX",
                            reads=frozenset({"RSR"}),
                            writes=frozenset({"CRC"}),
                            pin_same_cycle_with=rx_op.uid,
                            loc=s.loc,
                        )
                    )

            elif isinstance(s, RxClearStmt):
                cur_ops.append(self._op(slot="RX", op="RX_CLR", writes=frozenset({"RSR"}), loc=s.loc))

            elif isinstance(s, ArbCheckStmt):
                if s.pin is not None:
                    lane = self._lane(s.pin, s.loc)
                    if lane != 0:
                        raise ResourceError(
                            f"arb_check requires lane 0, '{s.pin}' is on lane {lane}",
                            s.loc,
                            self.source,
                        )
                cur_ops.append(
                    self._op(
                        slot="RX", op="RX_ARB_CHK",
                        reads=frozenset({"PIN_IN:0", "PIN_OUT:0"}),
                        writes=frozenset({"FLAG_ARB"}),
                        is_pin_in=True,
                        loc=s.loc,
                    )
                )

            elif isinstance(s, PullStmt):
                if s.blocking:
                    cur_ops.append(
                        self._op(
                            slot="FLOW", op="FLOW_PULL_WAIT",
                            reads=frozenset({"TX_FIFO"}),
                            writes=frozenset({"TSR", "TSR_CNT", "TX_FIFO"}),
                            is_barrier=True,
                            loc=s.loc,
                        )
                    )
                else:
                    cur_ops.append(
                        self._op(
                            slot="TX", op="TX_PULL",
                            reads=frozenset({"TX_FIFO"}),
                            writes=frozenset({"TSR", "TSR_CNT", "TX_FIFO"}),
                            loc=s.loc,
                        )
                    )

            elif isinstance(s, PushStmt):
                cur_ops.append(
                    self._op(
                        slot="RX", op="RX_PUSH",
                        reads=frozenset({"RSR"}),
                        writes=frozenset({"RSR", "RX_FIFO"}),
                        loc=s.loc,
                    )
                )

            elif isinstance(s, CrcInitStmt):
                cur_ops.append(
                    self._op(slot="CRC", op="CRC_INIT", writes=frozenset({"CRC"}), loc=s.loc)
                )

            elif isinstance(s, IrqStmt):
                cur_ops.append(
                    self._op(
                        slot="FLOW", op="FLOW_IRQ", imm=1 if s.host else 0,
                        writes=frozenset({"IRQ"}), is_barrier=True, loc=s.loc,
                    )
                )

            elif isinstance(s, HaltStmt):
                cur_ops.append(
                    self._op(slot="FLOW", op="FLOW_HALT", is_branch=True, is_barrier=True, loc=s.loc)
                )
                flush()

            elif isinstance(s, RestartStmt):
                cur_ops.append(
                    self._op(slot="FLOW", op="FLOW_JMP", imm=self._start_label, is_branch=True, loc=s.loc)
                )
                flush()

            elif isinstance(s, BreakStmt):
                if not self._break_stack:
                    raise SemanticError("'break' used outside of a loop", s.loc, self.source)
                cur_ops.append(
                    self._op(slot="FLOW", op="FLOW_JMP", imm=self._break_stack[-1], is_branch=True, loc=s.loc)
                )
                flush()

            elif isinstance(s, WaitStmt):
                if s.kind == "high":
                    assert s.target is not None
                    lane = self._lane(s.target, s.loc)
                    cur_ops.append(
                        self._op(
                            slot="FLOW", op="FLOW_WAIT", imm=lane, imm_hi=D.WM_PIN_1,
                            reads=frozenset({f"PIN_IN:{lane}"}), is_pin_in=True, is_barrier=True, loc=s.loc,
                        )
                    )
                elif s.kind == "low":
                    assert s.target is not None
                    lane = self._lane(s.target, s.loc)
                    cur_ops.append(
                        self._op(
                            slot="FLOW", op="FLOW_WAIT", imm=lane, imm_hi=D.WM_PIN_0,
                            reads=frozenset({f"PIN_IN:{lane}"}), is_pin_in=True, is_barrier=True, loc=s.loc,
                        )
                    )
                elif s.kind == "rise":
                    assert s.target is not None
                    lane = self._lane(s.target, s.loc)
                    cur_ops.append(
                        self._op(
                            slot="FLOW", op="FLOW_WAIT", imm=lane, imm_hi=D.WM_EDGE_RISE,
                            reads=frozenset({f"PIN_IN:{lane}"}), is_pin_in=True, is_barrier=True, loc=s.loc,
                        )
                    )
                elif s.kind == "fall":
                    assert s.target is not None
                    lane = self._lane(s.target, s.loc)
                    cur_ops.append(
                        self._op(
                            slot="FLOW", op="FLOW_WAIT", imm=lane, imm_hi=D.WM_EDGE_FALL,
                            reads=frozenset({f"PIN_IN:{lane}"}), is_pin_in=True, is_barrier=True, loc=s.loc,
                        )
                    )
                elif s.kind == "diff_active":
                    cur_ops.append(
                        self._op(
                            slot="FLOW", op="FLOW_WAIT", imm=0, imm_hi=D.WM_DIFF_ACT,
                            reads=frozenset({"PIN_IN:2", "PIN_IN:3"}), is_pin_in=True, is_barrier=True, loc=s.loc,
                        )
                    )
                elif s.kind == "diff_idle":
                    cur_ops.append(
                        self._op(
                            slot="FLOW", op="FLOW_WAIT", imm=0, imm_hi=D.WM_DIFF_IDLE,
                            reads=frozenset({"PIN_IN:2", "PIN_IN:3"}), is_pin_in=True, is_barrier=True, loc=s.loc,
                        )
                    )
                elif s.kind == "tx":
                    cur_ops.append(
                        self._op(
                            slot="FLOW", op="FLOW_WAIT", imm=0, imm_hi=D.WM_TX_NEMPTY,
                            reads=frozenset({"TX_FIFO"}), is_barrier=True, loc=s.loc,
                        )
                    )
                elif s.kind == "trigger":
                    assert s.target is not None
                    if s.target not in self.frontend.clc_by_name:
                        raise SemanticError(f"undefined trigger '{s.target}' in wait_trigger", s.loc, self.source)
                    cidx = self.frontend.clc_by_name[s.target].idx
                    cur_ops.append(
                        self._op(
                            slot="FLOW", op="FLOW_WAIT", imm=(1 << cidx), imm_hi=D.WM_CLC,
                            reads=frozenset({"CLC"}), is_barrier=True, loc=s.loc,
                        )
                    )

            elif isinstance(s, RepeatStmt):
                flush()
                # Check if sole body statement is `at_rate` -> tag repeat with rate region!
                if len(s.body) == 1 and isinstance(s.body[0], AtRateStmt):
                    ar = s.body[0]
                    rid = self._alloc_rate_region(ar.rate, is_loop_body=True, loc=ar.loc)
                    inner = self.lower_stmts(ar.body)
                    wrapped = [
                        RateMarkerNode(rid, is_start=True, rate_qty=ar.rate, is_loop_body=True, loc=ar.loc),
                        *inner,
                        RateMarkerNode(rid, is_start=False, rate_qty=ar.rate, is_loop_body=True, loc=ar.loc),
                    ]
                    nodes.append(RepeatNode(count=s.count, body=wrapped, rate_region_id=rid, loc=s.loc))
                else:
                    inner = self.lower_stmts(s.body)
                    nodes.append(RepeatNode(count=s.count, body=inner, loc=s.loc))

            elif isinstance(s, LoopStmt):
                flush()
                top_lbl = self._fresh_label("loop")
                end_lbl = self._fresh_label("loop_end")
                self._break_stack.append(end_lbl)
                nodes.append(LabelNode(top_lbl))
                if len(s.body) == 1 and isinstance(s.body[0], AtRateStmt):
                    ar = s.body[0]
                    rid = self._alloc_rate_region(ar.rate, is_loop_body=True, loc=ar.loc)
                    nodes.append(RateMarkerNode(rid, is_start=True, rate_qty=ar.rate, is_loop_body=True, loc=ar.loc))
                    nodes.extend(self.lower_stmts(ar.body))
                    nodes.append(OpBlockNode(ops=[self._op(slot="FLOW", op="FLOW_JMP", imm=top_lbl, is_branch=True, loc=s.loc)]))
                    nodes.append(RateMarkerNode(rid, is_start=False, rate_qty=ar.rate, is_loop_body=True, loc=ar.loc))
                else:
                    nodes.extend(self.lower_stmts(s.body))
                    nodes.append(OpBlockNode(ops=[self._op(slot="FLOW", op="FLOW_JMP", imm=top_lbl, is_branch=True, loc=s.loc)]))
                self._break_stack.pop()
                nodes.append(LabelNode(end_lbl))

            elif isinstance(s, DoWhileStmt):
                flush()
                top_lbl = self._fresh_label("do")
                end_lbl = self._fresh_label("do_end")
                self._break_stack.append(end_lbl)
                nodes.append(LabelNode(top_lbl))
                is_sole_rate = len(s.body) == 1 and isinstance(s.body[0], AtRateStmt)
                rid: Optional[int] = None
                ar: Optional[AtRateStmt] = None
                if is_sole_rate:
                    ar = s.body[0]
                    assert isinstance(ar, AtRateStmt)
                    rid = self._alloc_rate_region(ar.rate, is_loop_body=True, loc=ar.loc)
                    nodes.append(RateMarkerNode(rid, is_start=True, rate_qty=ar.rate, is_loop_body=True, loc=ar.loc))
                    body_nodes = self.lower_stmts(ar.body)
                else:
                    body_nodes = self.lower_stmts(s.body)

                # Attach loop-back conditional jump to last OpBlockNode so DAG packer can pack it!
                j_op = self._emit_cond_jump(s.cond, top_lbl, invert=False)
                if j_op is not None:
                    if body_nodes and isinstance(body_nodes[-1], OpBlockNode):
                        body_nodes[-1].ops.append(j_op)
                    else:
                        body_nodes.append(OpBlockNode(ops=[j_op]))
                else:
                    # Condition not directly jumpable in positive form: jump over jmp on inverted
                    j_inv = self._emit_cond_jump(s.cond, end_lbl, invert=True)
                    assert j_inv is not None
                    body_nodes.append(OpBlockNode(ops=[j_inv]))
                    body_nodes.append(OpBlockNode(ops=[self._op(slot="FLOW", op="FLOW_JMP", imm=top_lbl, is_branch=True, loc=s.loc)]))

                nodes.extend(body_nodes)
                if is_sole_rate and rid is not None and ar is not None:
                    nodes.append(RateMarkerNode(rid, is_start=False, rate_qty=ar.rate, is_loop_body=True, loc=ar.loc))
                self._break_stack.pop()
                nodes.append(LabelNode(end_lbl))

            elif isinstance(s, WhileStmt):
                flush()
                top_lbl = self._fresh_label("while")
                body_lbl = self._fresh_label("while_body")
                end_lbl = self._fresh_label("while_end")
                self._break_stack.append(end_lbl)
                nodes.append(LabelNode(top_lbl))
                j_exit = self._emit_cond_jump(s.cond, end_lbl, invert=True)
                if j_exit is not None:
                    nodes.append(OpBlockNode(ops=[j_exit]))
                    nodes.extend(self.lower_stmts(s.body))
                    nodes.append(OpBlockNode(ops=[self._op(slot="FLOW", op="FLOW_JMP", imm=top_lbl, is_branch=True, loc=s.loc)]))
                else:
                    j_enter = self._emit_cond_jump(s.cond, body_lbl, invert=False)
                    assert j_enter is not None
                    nodes.append(OpBlockNode(ops=[j_enter]))
                    nodes.append(OpBlockNode(ops=[self._op(slot="FLOW", op="FLOW_JMP", imm=end_lbl, is_branch=True, loc=s.loc)]))
                    nodes.append(LabelNode(body_lbl))
                    nodes.extend(self.lower_stmts(s.body))
                    nodes.append(OpBlockNode(ops=[self._op(slot="FLOW", op="FLOW_JMP", imm=top_lbl, is_branch=True, loc=s.loc)]))
                self._break_stack.pop()
                nodes.append(LabelNode(end_lbl))

            elif isinstance(s, IfStmt):
                # Hot-path optimization: `if <cond> { ... halt/break/restart; }` with no else!
                # Places the cold terminating block out-of-line so the branch packs with preceding ops
                # (e.g. `shift_in_diff crc; if eof { halt; }` -> 1 VLIW bundle `jflag EOF, cold rx=SAMP_DIFF crc=RX`!).
                if not s.else_body and self._is_terminating(s.then_body):
                    cold_lbl = self._fresh_label("cold_then")
                    j_then = self._emit_cond_jump(s.cond, cold_lbl, invert=False)
                    if j_then is not None:
                        cur_ops.append(j_then)
                        flush()
                        cold_nodes = [LabelNode(cold_lbl)] + self.lower_stmts(s.then_body)
                        self.cold_blocks.extend(cold_nodes)
                        i += 1
                        continue

                # General if / else
                else_lbl = self._fresh_label("else")
                end_lbl = self._fresh_label("endif")
                then_lbl = self._fresh_label("then")
                j_inv = self._emit_cond_jump(s.cond, else_lbl if s.else_body else end_lbl, invert=True)
                if j_inv is not None:
                    cur_ops.append(j_inv)
                    flush()
                    nodes.extend(self.lower_stmts(s.then_body))
                    if s.else_body:
                        if not self._is_terminating(s.then_body):
                            nodes.append(OpBlockNode(ops=[self._op(slot="FLOW", op="FLOW_JMP", imm=end_lbl, is_branch=True, loc=s.loc)]))
                        nodes.append(LabelNode(else_lbl))
                        nodes.extend(self.lower_stmts(s.else_body))
                    nodes.append(LabelNode(end_lbl))
                else:
                    j_pos = self._emit_cond_jump(s.cond, then_lbl, invert=False)
                    assert j_pos is not None
                    cur_ops.append(j_pos)
                    flush()
                    if s.else_body:
                        nodes.extend(self.lower_stmts(s.else_body))
                    nodes.append(OpBlockNode(ops=[self._op(slot="FLOW", op="FLOW_JMP", imm=end_lbl, is_branch=True, loc=s.loc)]))
                    nodes.append(LabelNode(then_lbl))
                    nodes.extend(self.lower_stmts(s.then_body))
                    nodes.append(LabelNode(end_lbl))

            elif isinstance(s, AtRateStmt):
                flush()
                rid = self._alloc_rate_region(s.rate, is_loop_body=False, loc=s.loc)
                nodes.append(RateMarkerNode(rid, is_start=True, rate_qty=s.rate, is_loop_body=False, loc=s.loc))
                nodes.extend(self.lower_stmts(s.body))
                nodes.append(RateMarkerNode(rid, is_start=False, rate_qty=s.rate, is_loop_body=False, loc=s.loc))

            else:
                raise SemanticError(f"unsupported statement {type(s).__name__}", getattr(s, "loc", None), self.source)

            i += 1

        flush()
        return nodes

    def _alloc_rate_region(self, rate_qty: Quantity, is_loop_body: bool, loc: Optional[SourceLoc]) -> int:
        rid = self._rate_cnt
        self._rate_cnt += 1
        self.rate_regions[rid] = RateRegionInfo(rid, rate_qty, is_loop_body, loc)
        return rid


def _count_micro_ops(nodes: List[IRNode]) -> int:
    total = 0
    for nd in nodes:
        if isinstance(nd, OpBlockNode):
            total += len(nd.ops)
        elif isinstance(nd, RepeatNode):
            total += _count_micro_ops(nd.body)
    return total


# =============================================================================
# Pass 1 Entry Point
# =============================================================================
def lower_protocol(
    ast: ProtocolAST,
    frontend: FrontEndSynthesis,
    pins: Dict[str, PinDecl],
    thread_ids: Dict[str, int],
    source: Optional[str] = None,
) -> ProtocolIR:
    """Lower parsed `ProtocolAST` into Pass 1 `ProtocolIR`."""
    if not ast.threads:
        raise SemanticError(f"protocol '{ast.name}' must declare at least one thread", ast.loc, source)
    if len(ast.threads) > D.NUM_THREADS:
        raise ResourceError(
            f"protocol '{ast.name}' declares {len(ast.threads)} threads, "
            f"exceeding hardware limit of {D.NUM_THREADS} threads",
            ast.threads[D.NUM_THREADS].loc,
            source,
        )

    pin_decl_order = [p.name for p in ast.pins]

    # Compile CRC declarations (max 2 hardware CRC units: CRC0, CRC1)
    if len(ast.crcs) > 2:
        raise ResourceError(
            f"protocol '{ast.name}' declares {len(ast.crcs)} CRC units, exceeding hardware limit of 2",
            ast.crcs[2].loc,
            source,
        )
    compiled_crcs: List[CompiledCrc] = []
    for cidx, cd in enumerate(ast.crcs):
        if cd.tap_thread not in thread_ids:
            raise SemanticError(f"CRC '{cd.name}' references undefined thread '{cd.tap_thread}'", cd.loc, source)
        if not (1 <= cd.width <= 32):
            raise ResourceError(f"CRC '{cd.name}' width {cd.width} out of range [1, 32]", cd.loc, source)
        tap_tid = thread_ids[cd.tap_thread]
        dir_rx = 1 if cd.tap_dir == "rx" else 0
        cfg = (
            ((cd.width - 1) & 0x1F)
            | ((1 if cd.reflect else 0) << 5)
            | (1 << 6)  # tap_en=1
            | ((tap_tid & 0x3) << 7)
            | (dir_rx << 9)
        )
        compiled_crcs.append(
            CompiledCrc(
                crc_idx=cidx,
                name=cd.name,
                cfg=cfg,
                poly=cd.poly & 0xFFFFFFFF,
                init=cd.init & 0xFFFFFFFF,
                width=cd.width,
                reflect=cd.reflect,
                tap_dir=cd.tap_dir,
                tap_tid=tap_tid,
            )
        )

    threads_ir: Dict[int, ThreadIR] = {}
    used_output_pins: Dict[int, str] = {}

    for td in ast.threads:
        tid = thread_ids[td.name]
        if not (1 <= td.tx_bits <= 16):
            raise ResourceError(f"thread '{td.name}' tx_bits {td.tx_bits} out of range [1, 16]", td.loc, source)
        if not (1 <= td.rx_bits <= 16):
            raise ResourceError(f"thread '{td.name}' rx_bits {td.rx_bits} out of range [1, 16]", td.loc, source)

        # Resolve trap_clc_mask from `on_trap`
        trap_clc_mask = 0
        for trig_name in td.on_trap_triggers:
            if trig_name not in frontend.clc_by_name:
                raise SemanticError(
                    f"thread '{td.name}' on_trap references undefined trigger '{trig_name}'",
                    td.loc,
                    source,
                )
            trap_clc_mask |= 1 << frontend.clc_by_name[trig_name].idx

        lanes = allocate_thread_lanes(tid, td, pins, pin_decl_order, trap_clc_mask, source)

        # Check for crossbar output pin conflicts across threads
        for pin_idx, _en, _t, _l in lanes.pinsel:
            if pin_idx in used_output_pins:
                raise ResourceError(
                    f"output crossbar conflict on pin index {pin_idx}: "
                    f"driven by both '{used_output_pins[pin_idx]}' and '{td.name}'",
                    td.loc,
                    source,
                )
            used_output_pins[pin_idx] = td.name

        shift = (
            ((td.tx_bits - 1) & 0xF)
            | (((td.rx_bits - 1) & 0xF) << 4)
            | ((1 if td.order == "lsb" else 0) << 8)
            | ((1 if td.autopull else 0) << 9)
            | ((1 if td.autopush else 0) << 10)
        )

        lowerer = _ThreadLowerer(tid, td, lanes, pins, frontend, source)
        nodes: List[IRNode] = [LabelNode(lowerer._start_label)]
        nodes.extend(lowerer.lower_stmts(td.body))
        nodes.extend(lowerer.cold_blocks)

        trap_labels_defined: Set[str] = set()
        for tb in td.traps:
            if tb.label in trap_labels_defined:
                raise SemanticError(f"duplicate trap label '{tb.label}' in thread '{td.name}'", tb.loc, source)
            trap_labels_defined.add(tb.label)
            nodes.append(LabelNode(tb.label, is_trap=True))
            nodes.extend(lowerer.lower_stmts(tb.body))

        if td.on_trap_label is not None and td.on_trap_label not in trap_labels_defined:
            raise SemanticError(
                f"thread '{td.name}' on_trap target '{td.on_trap_label}' has no matching 'trap {td.on_trap_label} {{ ... }}' block",
                td.loc,
                source,
            )

        threads_ir[tid] = ThreadIR(
            tid=tid,
            decl=td,
            lanes=lanes,
            shift=shift,
            nodes=nodes,
            rate_regions=lowerer.rate_regions,
            trap_label=td.on_trap_label,
            trap_clc_mask=trap_clc_mask,
            total_micro_ops=_count_micro_ops(nodes),
        )

    return ProtocolIR(
        ast=ast,
        pins_by_name=pins,
        frontend=frontend,
        crcs=compiled_crcs,
        threads=threads_ir,
        thread_ids=thread_ids,
        source=source,
    )
