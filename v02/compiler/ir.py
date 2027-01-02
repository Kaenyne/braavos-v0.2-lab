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
import hashlib
import json
import os
import sys
from typing import Any, Dict, FrozenSet, List, Optional, Sequence, Set, Tuple, Union

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_SW_DIR = os.path.join(os.path.dirname(_COMPILER_DIR), "sw")
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402

from .errors import PinSafetyError, ResourceError, SemanticError, SourceLoc
from .hardware_contract import (
    FIFO_DROP_STAT,
    HW_REV,
    KNOWN_HW_REV_CODES,
    PIN_OD_MASK,
)

# v0.4.1 CSR offsets sourced via canonical hardware_contract (from v02_defs)
CSR_FIFO_DROP_STAT: int = FIFO_DROP_STAT
CSR_PIN_OD_MASK: int = PIN_OD_MASK
CSR_HW_REV: int = HW_REV
from .frontend import (
    ArbCheckStmt,
    AtRateStmt,
    AutoFuzzerDecl,
    BreakStmt,
    CondExpr,
    CounterDeclStmt,
    CrcDecl,
    CrcInitStmt,
    DelayStmt,
    DmaDecl,
    DoWhileStmt,
    DpllDecl,
    DriveDiffStmt,
    DriveSe0Stmt,
    DriveStmt,
    EmitEventStmt,
    EnableOeStmt,
    EventDecl,
    GlitchFilterDecl,
    HaltStmt,
    IdleDiffStmt,
    IfStmt,
    IrqStmt,
    LoopStmt,
    PairCompareDecl,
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
    SetCounterStmt,
    ShiftInDiffStmt,
    ShiftInStmt,
    ShiftOutManchesterStmt,
    ShiftOutStmt,
    Stmt,
    ThreadDecl,
    ToggleStmt,
    TristateStmt,
    WaitDpllStmt,
    WaitEventStmt,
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
    if pin.bank == "dpll":
        return pin.index
    raise SemanticError(f"unsupported pin bank {pin.bank!r}", pin.loc)


def pin_output_idx(pin: PinDecl) -> Optional[int]:
    """Return output crossbar PINSEL index (0..13), or None for input-only `ui` / `dpll`."""
    if pin.bank == "uio":
        return pin.index
    if pin.bank == "uo":
        return 8 + pin.index
    return None


def pin_13_idx(pin: PinDecl, context: str, source: Optional[str]) -> int:
    """Return 13-pin protocol input bus index (`uio[0..7]` -> 0..7, `ui[0..4]` -> 8..12)."""
    if pin.bank == "uio" and 0 <= pin.index <= 7:
        return pin.index
    if pin.bank == "ui" and 0 <= pin.index <= 4:
        return 8 + pin.index
    raise ResourceError(
        f"{context} only supports uio[0..7] and ui[0..4] input pins; '{pin.name}' is {pin.bank}[{pin.index}]",
        pin.loc,
        source,
    )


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
    """Structured `repeat N { ... }` or dynamic `repeat <counter> { ... }` region."""

    count: int
    body: List[IRNode]
    rate_region_id: Optional[int] = None
    dynamic_counter: Optional[str] = None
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
    user_counter_regs: FrozenSet[str] = frozenset()
    counter_map: Dict[str, str] = field(default_factory=dict)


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
class CompiledDpll:
    """Compiled hardware Clock Recovery DPLL channel (unit 0 @ 0x140, unit 1 @ 0x148)."""

    unit: int
    name: str
    ctrl: int
    step: int
    pins: int
    phase: int
    summary: str

    def csr_writes(self) -> List[Tuple[int, int]]:
        base = D.DPLL_BASE + self.unit * D.DPLL_STRIDE
        writes = [
            (base + 1, self.step & 0xFFFF),
            (base + 2, self.pins & 0xFFFF),
        ]
        if self.phase != 0:
            writes.append((base + 3, self.phase & 0xFFFF))
        writes.append((base + 0, self.ctrl & 0xFFFF))
        return writes

    def to_dict(self) -> Dict[str, object]:
        return {
            "unit": self.unit,
            "name": self.name,
            "ctrl": f"0x{self.ctrl:04X}",
            "step": f"0x{self.step:04X}",
            "pins": f"0x{self.pins:04X}",
            "phase": f"0x{self.phase:04X}",
            "summary": self.summary,
        }


@dataclass
class CompiledEventXbar:
    """Compiled Ext 2 4x4 Thread-to-Thread Event Crossbar (CSRs 0x120..0x121)."""

    route: int
    ctrl: int
    rules_summary: List[str]

    def csr_writes(self) -> List[Tuple[int, int]]:
        return [
            (D.EXT2_XBAR_ROUTE, self.route & 0xFFFF),
            (D.EXT2_XBAR_CTRL, self.ctrl & 0xFFFF),
        ]


@dataclass
class CompiledDma:
    """Compiled Ext 2 Autonomous Burst DMA channel (CH0 @ 0x123..0x125, CH1 @ 0x128..0x12A)."""

    channel: int
    name: str
    ctrl: int
    base: int
    length: int
    summary: str

    @property
    def direction(self) -> int:
        """DMA direction bit from `ctrl[2]`: 0 = SRAM->TX, 1 = RX->SRAM."""
        return (int(self.ctrl) >> 2) & 1

    @property
    def tid(self) -> int:
        """Target hardware thread ID from `ctrl[4:3]` (0..3)."""
        return (int(self.ctrl) >> 3) & 0x3

    @property
    def sram_sel(self) -> int:
        """Target SRAM bank from `ctrl[5]`: 0 = SRAM #3 (BE), 1 = SRAM #4 (LA)."""
        return (int(self.ctrl) >> 5) & 1

    @property
    def wrap(self) -> int:
        """Address wrap mode from `ctrl[6]`: 0 = non-wrapping, 1 = circular wrap."""
        return (int(self.ctrl) >> 6) & 1

    @property
    def effective_length(self) -> int:
        """Effective hardware burst length in words (`length == 0` encodes 512)."""
        return 512 if self.length == 0 else int(self.length)

    def validate(self, pair_mode: bool = False) -> None:
        """Validate static hardware invariants for this DMA channel descriptor.

        Enforces:
          1. `channel` in {0, 1}, `base` in [0, 511], `length` in [0, 512] (`0` -> 512 words).
          2. Non-wrapping (`wrap == 0`) address bounds: `base + eff_len <= 512`.
             Overshooting `0x1FF` with `wrap == 0` clamps repeated words onto `0x1FF`
             and breaks `TXN_HOLD` exact address rewind.
          3. `pair_mode` exclusivity: RX DMA (`direction == 1`) targeting `tid in (0, 1)`
             is rejected when `pair_mode` is enabled because the lockstep comparator owns
             Thread 0/1 RX FIFOs (`ext2_rx_empty[1:0] = 2'b11`) and masks `core_dma_rx_flush[1:0]`.
        """
        if isinstance(self.channel, bool) or not isinstance(self.channel, int) or self.channel not in (0, 1):
            raise ValueError(f"DMA '{self.name}': channel {self.channel!r} out of hardware range [0, 1]")
        if isinstance(self.base, bool) or not isinstance(self.base, int) or not (0 <= self.base <= 511):
            raise ValueError(f"DMA '{self.name}': base {self.base!r} out of 9-bit SRAM range [0, 511]")
        if isinstance(self.length, bool) or not isinstance(self.length, int) or not (0 <= self.length <= 512):
            raise ValueError(
                f"DMA '{self.name}': length {self.length!r} out of range [0, 512] (0 encodes 512)"
            )
        eff_len = self.effective_length
        if self.wrap == 0 and (self.base + eff_len) > 512:
            raise ValueError(
                f"DMA '{self.name}' (ch={self.channel}): non-wrapping (wrap=0) burst "
                f"base=0x{self.base:03X} + eff_len={eff_len} (= {self.base + eff_len}) > 512; "
                f"overshooting 0x1FF clamps repeated words onto 0x1FF and breaks TXN_HOLD exact address rewind "
                f"(reduce base/len or enable wrap=1)"
            )
        if pair_mode and self.direction == 1 and self.tid in (0, 1):
            raise ValueError(
                f"DMA '{self.name}' (ch={self.channel}): RX DMA on T{self.tid} is illegal when "
                f"pair_mode is enabled — braavos_pair lockstep comparator owns Thread 0/1 RX FIFOs "
                f"and masks core_dma_rx_flush[1:0]"
            )

    def csr_writes(self) -> List[Tuple[int, int]]:
        if self.channel == 0:
            return [
                (D.EXT2_DMA_BASE, self.base & 0x1FF),
                (D.EXT2_DMA_LEN, self.length & 0x3FF),
                (D.EXT2_DMA_CTRL, self.ctrl & 0xFFFF),
            ]
        if self.channel == 1:
            return [
                (D.EXT2_DMA1_BASE, self.base & 0x1FF),
                (D.EXT2_DMA1_LEN, self.length & 0x3FF),
                (D.EXT2_DMA1_CTRL, self.ctrl & 0xFFFF),
            ]
        raise ValueError(f"DMA '{self.name}': channel {self.channel!r} out of hardware range [0, 1]")

    def ctrl_reg(self) -> int:
        if self.channel == 0:
            return D.EXT2_DMA_CTRL
        if self.channel == 1:
            return D.EXT2_DMA1_CTRL
        raise ValueError(f"DMA '{self.name}': channel {self.channel!r} out of hardware range [0, 1]")

    def txn_hold_write(self) -> Tuple[int, int]:
        """1-cycle standalone transactional checkpoint snapshot (v0.4 TXN_HOLD)."""
        return (self.ctrl_reg(), D.EXT2_DMA_TXN_HOLD)

    def txn_keep_write(self) -> Tuple[int, int]:
        """1-cycle transactional commit releasing checkpoint (v0.4 TXN_KEEP)."""
        return (self.ctrl_reg(), D.EXT2_DMA_TXN_KEEP)

    def txn_undo_write(self) -> Tuple[int, int]:
        """1-cycle atomic rollback + stale FIFO flush to saved checkpoint (v0.4 TXN_UNDO)."""
        return (self.ctrl_reg(), D.EXT2_DMA_TXN_UNDO)

    def txn_resume_write(self) -> Tuple[int, int]:
        """Mid-stream resume from rolled-back cur_addr/issue_rem/words_done (v0.4 start | TXN_RESUME)."""
        return (self.ctrl_reg(), 1 | D.EXT2_DMA_TXN_RESUME)

    def txn_undo_resume_write(self) -> Tuple[int, int]:
        """1-cycle atomic rollback + stale FIFO flush + immediate resume (v0.4 TXN_UNDO | TXN_RESUME)."""
        return (self.ctrl_reg(), D.EXT2_DMA_TXN_UNDO | D.EXT2_DMA_TXN_RESUME)

    def to_dict(self) -> Dict[str, object]:
        return {
            "channel": self.channel,
            "name": self.name,
            "ctrl": f"0x{self.ctrl:04X}",
            "base": self.base,
            "length": self.length,
            "summary": self.summary,
        }


# Ergonomic alias for v0.4 DMA descriptor specifications
DmaSpec = CompiledDma


def validate_dma_specs(
    dmas: Sequence[CompiledDma],
    *,
    pair_mode: bool = False,
) -> None:
    """Validate a collection of up to 2 DMA channel descriptors jointly.

    Checks every per-channel invariant via `CompiledDma.validate(pair_mode=pair_mode)`
    and rejects duplicate channels or dual-channel same-`(tid, direction)` sharing
    (preventing cross-channel FIFO push/pop and `TXN_UNDO` flush clobber).
    """
    if len(dmas) > 2:
        raise ValueError(f"configured {len(dmas)} DMA channels, exceeding hardware limit of 2")
    used_channels: Set[int] = set()
    fifo_owners: Dict[Tuple[int, int], Tuple[int, str]] = {}
    for dm in dmas:
        dm.validate(pair_mode=pair_mode)
        if dm.channel in used_channels:
            raise ValueError(f"DMA channel {dm.channel} assigned more than once")
        used_channels.add(dm.channel)
        key = (dm.tid, dm.direction)
        if key in fifo_owners:
            prev_ch, prev_name = fifo_owners[key]
            dir_str = "RX" if dm.direction == 1 else "TX"
            raise ValueError(
                f"DMA '{dm.name}' (ch={dm.channel}) conflicts with DMA '{prev_name}' (ch={prev_ch}) on "
                f"T{dm.tid} {dir_str} FIFO — dual-channel same-(tid, direction) sharing causes "
                f"cross-channel FIFO push/pop & TXN_UNDO flush clobber"
            )
        fifo_owners[key] = (dm.channel, dm.name)


@dataclass
class CompiledGlitchFilter:
    """Compiled Ext 1 60 MHz Pin Glitch Filter (CSRs 0x110..0x117)."""

    bypass: int
    maj3_en: int
    degl_en: int
    thresh0: int
    thresh1: int
    thresh2: int
    summary: str

    def csr_writes(self) -> List[Tuple[int, int]]:
        return [
            (D.EXT1_THRESH0, self.thresh0 & 0x7FFF),
            (D.EXT1_THRESH1, self.thresh1 & 0x7FFF),
            (D.EXT1_THRESH2, self.thresh2 & 0x01FF),
            (D.EXT1_MAJ3_EN, self.maj3_en & 0x1FFF),
            (D.EXT1_DEGL_EN, self.degl_en & 0x1FFF),
            (D.EXT1_BYPASS, self.bypass & 0x1FFF),
            (D.EXT1_GLITCH_CNT, 0),
            (D.EXT1_GLITCH_FLG, 0x1FFF),
        ]

    def to_dict(self) -> Dict[str, object]:
        return {
            "bypass": f"0x{self.bypass:04X}",
            "maj3_en": f"0x{self.maj3_en:04X}",
            "degl_en": f"0x{self.degl_en:04X}",
            "thresh0": f"0x{self.thresh0:04X}",
            "thresh1": f"0x{self.thresh1:04X}",
            "thresh2": f"0x{self.thresh2:04X}",
            "summary": self.summary,
        }


@dataclass
class CompiledPairCompare:
    """Compiled Paired VLIW Lockstep Comparator (`braavos_pair`, CSR 0x150)."""

    ctrl: int
    enable: bool
    window: int
    summary: str

    def csr_writes(self) -> List[Tuple[int, int]]:
        return [(D.PAIR_CTRL, self.ctrl & 0xFFFF)]


@dataclass
class CompiledAutoFuzzer:
    """Compiled Ext 3 TCAM/CLC Autonomous Fuzzer (CSRs 0x130..0x134)."""

    ctrl: int
    trig_mask: int
    pin_mask: int
    delay: int
    width: int
    summary: str

    def csr_writes(self) -> List[Tuple[int, int]]:
        return [
            (D.EXT3_TRIG_MASK, self.trig_mask & 0x03FF),
            (D.EXT3_PIN_MASK, self.pin_mask & 0xFFFF),
            (D.EXT3_DELAY, self.delay & 0xFFFF),
            (D.EXT3_WIDTH, self.width & 0xFFFF),
            (D.EXT3_CTRL, self.ctrl & 0xFFFF),
        ]

    def to_dict(self) -> Dict[str, object]:
        return {
            "ctrl": f"0x{self.ctrl:04X}",
            "trig_mask": f"0x{self.trig_mask:04X}",
            "pin_mask": f"0x{self.pin_mask:04X}",
            "delay": self.delay,
            "width": f"0x{self.width:04X}",
            "summary": self.summary,
        }


@dataclass
class ProtocolIR:
    """Complete Pass 1 output for the entire protocol."""

    ast: ProtocolAST
    pins_by_name: Dict[str, PinDecl]
    frontend: FrontEndSynthesis
    crcs: List[CompiledCrc]
    threads: Dict[int, ThreadIR]
    thread_ids: Dict[str, int]
    dplls: List[CompiledDpll] = field(default_factory=list)
    event_xbar: Optional[CompiledEventXbar] = None
    dmas: List[CompiledDma] = field(default_factory=list)
    glitch_filter: Optional[CompiledGlitchFilter] = None
    pair_compare: Optional[CompiledPairCompare] = None
    auto_fuzzer: Optional[CompiledAutoFuzzer] = None
    ext_csr_writes: List[Tuple[int, int]] = field(default_factory=list)
    hw_od_mask: int = 0
    unchecked_wait_delay_loops: int = 0
    source: Optional[str] = None

    def validate_dmas(self, *, pair_mode: Optional[bool] = None) -> None:
        """Validate all compiled DMA descriptors jointly against protocol hardware invariants."""
        eff_pair = (
            bool(pair_mode)
            if pair_mode is not None
            else bool(self.pair_compare is not None and self.pair_compare.enable)
        )
        validate_dma_specs(self.dmas, pair_mode=eff_pair)


# =============================================================================
# v0.4.1 Hardware Open-Drain Clamp & Checked-Properties Manifest Helpers
# =============================================================================
def compute_hw_od_mask_from_pins(pins: Dict[str, PinDecl]) -> int:
    """Compute 8-bit `CSR_PIN_OD_MASK` bitmask for all `uio[0..7]` open-drain pins."""
    mask = 0
    for p in pins.values():
        if p.bank == "uio" and p.mode == "open_drain" and 0 <= p.index <= 7:
            mask |= 1 << p.index
    return mask & 0xFF


def compute_hw_od_mask_from_csr_writes(csr_writes: Sequence[Tuple[int, int]]) -> int:
    """Extract configured `CSR_PIN_OD_MASK` (0x0F9) value from a CSR write list, or 0."""
    mask = 0
    for off, val in csr_writes:
        if int(off) == CSR_PIN_OD_MASK:
            mask = int(val) & 0xFF
    return mask


def _stmts_contain_direct_bare_wait_or_delay(stmts: Sequence[Stmt]) -> bool:
    """Return True if `stmts` contains a WaitStmt or DelayStmt outside nested `at_rate`/loops."""
    for s in stmts:
        if isinstance(s, (WaitStmt, DelayStmt)):
            return True
        if isinstance(s, IfStmt):
            if _stmts_contain_direct_bare_wait_or_delay(s.then_body) or _stmts_contain_direct_bare_wait_or_delay(
                s.else_body
            ):
                return True
        # Nested AtRateStmt is rate-checked; nested loops are counted separately.
    return False


def _count_unchecked_loops_in_stmts(stmts: Sequence[Stmt], *, in_at_rate: bool = False) -> int:
    """Recursively count loops outside `at_rate` containing bare `wait`/`delay` statements."""
    total = 0
    for s in stmts:
        if isinstance(s, AtRateStmt):
            total += _count_unchecked_loops_in_stmts(s.body, in_at_rate=True)
        elif isinstance(s, (LoopStmt, WhileStmt, DoWhileStmt, RepeatStmt)):
            if not in_at_rate and _stmts_contain_direct_bare_wait_or_delay(s.body):
                total += 1
            total += _count_unchecked_loops_in_stmts(s.body, in_at_rate=in_at_rate)
        elif isinstance(s, IfStmt):
            total += _count_unchecked_loops_in_stmts(s.then_body, in_at_rate=in_at_rate)
            total += _count_unchecked_loops_in_stmts(s.else_body, in_at_rate=in_at_rate)
    return total


def count_unchecked_wait_delay_loops(ast: ProtocolAST) -> int:
    """Count loop constructs containing bare `wait`/`delay` outside any `at_rate` region."""
    total = 0
    for td in ast.threads:
        total += _count_unchecked_loops_in_stmts(td.body, in_at_rate=False)
        for tb in td.traps:
            total += _count_unchecked_loops_in_stmts(tb.body, in_at_rate=False)
    return total


def _normalize_hw_int(v: Any, default: int = 0) -> int:
    if v is None:
        return default
    if isinstance(v, bool):
        return int(v)
    if isinstance(v, int):
        return v
    if isinstance(v, str):
        return int(v, 0)
    return int(v)


def compute_execution_image_digest(compiled: Any) -> str:
    """Compute a deterministic SHA-256 hex digest over all executable hardware fields of an image.

    Any modification to instructions, wheel, dividers, thread CSRs, pin muxing,
    CLC/TCAM/CRC/BE data, peripherals, or CSR write tables changes this digest.
    """
    threads_raw = getattr(compiled, "threads", {}) or {}
    threads_canon: Dict[str, Dict[str, Any]] = {}
    for tid in sorted(threads_raw.keys(), key=lambda x: int(x)):
        tb = threads_raw[tid]
        threads_canon[str(int(tid))] = {
            "tid": int(getattr(tb, "tid", tid)),
            "words32": [int(w) & 0xFFFFFFFF for w in (getattr(tb, "words32", ()) or ())],
            "div": int(getattr(tb, "div", 0)) & 0xFFFF,
            "shift": int(getattr(tb, "shift", 0)) & 0xFFFF,
            "lanecfg": int(getattr(tb, "lanecfg", 0)) & 0xFFFF,
            "lanein0": int(getattr(tb, "lanein0", 0)) & 0xFFFF,
            "lanein1": int(getattr(tb, "lanein1", 0)) & 0xFFFF,
            "start_pc": int(getattr(tb, "start_pc", 0)),
            "trap_pc": int(getattr(tb, "trap_pc", 0)),
        }

    dplls_canon = []
    for dp in (getattr(compiled, "dplls", ()) or ()):
        if isinstance(dp, dict):
            dplls_canon.append(
                {
                    "unit": _normalize_hw_int(dp.get("unit", 0)),
                    "ctrl": _normalize_hw_int(dp.get("ctrl", 0)) & 0xFFFF,
                    "step": _normalize_hw_int(dp.get("step", 0)) & 0xFFFF,
                    "pins": _normalize_hw_int(dp.get("pins", 0)) & 0xFFFF,
                    "phase": _normalize_hw_int(dp.get("phase", 0)) & 0xFFFF,
                }
            )

    dmas_canon = []
    for dm in (getattr(compiled, "dmas", ()) or ()):
        if isinstance(dm, dict):
            dmas_canon.append(
                {
                    "channel": _normalize_hw_int(dm.get("channel", 0)),
                    "ctrl": _normalize_hw_int(dm.get("ctrl", 0)) & 0xFFFF,
                    "base": _normalize_hw_int(dm.get("base", 0)) & 0x1FF,
                    "length": _normalize_hw_int(dm.get("length", 0)) & 0x3FF,
                }
            )

    gf = getattr(compiled, "glitch_filter", None)
    gf_canon = (
        {
            "bypass": _normalize_hw_int(gf.get("bypass", 0)) & 0x1FFF,
            "maj3_en": _normalize_hw_int(gf.get("maj3_en", 0)) & 0x1FFF,
            "degl_en": _normalize_hw_int(gf.get("degl_en", 0)) & 0x1FFF,
            "thresh0": _normalize_hw_int(gf.get("thresh0", 0)) & 0x7FFF,
            "thresh1": _normalize_hw_int(gf.get("thresh1", 0)) & 0x7FFF,
            "thresh2": _normalize_hw_int(gf.get("thresh2", 0)) & 0x01FF,
        }
        if isinstance(gf, dict)
        else None
    )

    af = getattr(compiled, "auto_fuzzer", None)
    af_canon = (
        {
            "ctrl": _normalize_hw_int(af.get("ctrl", 0)) & 0xFFFF,
            "trig_mask": _normalize_hw_int(af.get("trig_mask", 0)) & 0x03FF,
            "pin_mask": _normalize_hw_int(af.get("pin_mask", 0)) & 0xFFFF,
            "delay": _normalize_hw_int(af.get("delay", 0)) & 0xFFFF,
            "width": _normalize_hw_int(af.get("width", 0)) & 0xFFFF,
        }
        if isinstance(af, dict)
        else None
    )

    xbar = getattr(compiled, "xbar_events", None)
    xbar_canon = [int(xbar[0]) & 0xFFFF, int(xbar[1]) & 0xFFFF] if xbar is not None else None
    pair_cmp = getattr(compiled, "pair_compare", None)
    pair_canon = (int(pair_cmp) & 0xFFFF) if pair_cmp is not None else None
    tcam_ctrl = getattr(compiled, "tcam_ctrl", None)
    tcam_ctrl_canon = (int(tcam_ctrl) & 0xFFFF) if tcam_ctrl is not None else None

    ext_writes = [[int(o), int(v) & 0xFFFF] for o, v in (getattr(compiled, "ext_csr_writes", ()) or ())]
    csr_writes = [[int(o), int(v) & 0xFFFF] for o, v in (getattr(compiled, "csr_writes", ()) or ())]
    pin_od_mask = int(getattr(compiled, "pin_od_mask", 0)) & 0xFF
    if pin_od_mask == 0:
        pin_od_mask = compute_hw_od_mask_from_csr_writes(getattr(compiled, "ext_csr_writes", ()) or ())

    payload = {
        "clock_hz": float(getattr(compiled, "clock_hz", 60_000_000.0)),
        "wheel": [int(s) for s in (getattr(compiled, "wheel", ()) or ())],
        "threads": threads_canon,
        "pinsel": [[int(x) for x in row] for row in (getattr(compiled, "pinsel", ()) or ())],
        "clcs": [[int(x) for x in row] for row in (getattr(compiled, "clcs", ()) or ())],
        "tcam_rules": [[int(x) for x in row] for row in (getattr(compiled, "tcam_rules", ()) or ())],
        "tcam_ctrl": tcam_ctrl_canon,
        "crcs": [[int(x) for x in row] for row in (getattr(compiled, "crcs", ()) or ())],
        "be_words": [int(w) & 0xFFFF for w in (getattr(compiled, "be_words", ()) or ())],
        "dplls": dplls_canon,
        "xbar_events": xbar_canon,
        "dmas": dmas_canon,
        "glitch_filter": gf_canon,
        "pair_compare": pair_canon,
        "auto_fuzzer": af_canon,
        "pin_od_mask": pin_od_mask,
        "ext_csr_writes": ext_writes,
        "csr_writes": csr_writes,
    }
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def derive_lane_od_uio_mask(compiled: Any) -> int:
    """Compute the 8-bit `uio[0..7]` open-drain mask enforced by per-thread `T_LANECFG.od_mask`."""
    threads = getattr(compiled, "threads", {}) or {}
    pinsel = getattr(compiled, "pinsel", ()) or ()
    mask = 0
    for row in pinsel:
        pin_idx, en, tid, lane = int(row[0]), int(row[1]), int(row[2]), int(row[3])
        if en == 1 and 0 <= pin_idx <= 7 and tid in threads:
            lanecfg = int(getattr(threads[tid], "lanecfg", 0))
            if (lanecfg >> lane) & 1:
                mask |= 1 << pin_idx
    return mask & 0xFF


def can_omit_global_od_clamp_for_v03(
    compiled: Any,
    *,
    od_mask: Optional[int] = None,
) -> Tuple[bool, str]:
    """Check whether per-lane `T_LANECFG.od_mask` provides equivalent v0.3 open-drain safety.

    On v0.3 silicon (which lacks the global `PIN_OD_MASK` CSR `0x0F9`), omitting `0x0F9`
    is semantically equivalent ONLY when every open-drain `uio[0..7]` pin is protected by
    its driving thread's `T_LANECFG.od_mask` AND has no TCAM reflex drive override or
    Ext3 auto-fuzzer override targeting that pin.
    """
    eff_mask = (
        int(od_mask) & 0xFF
        if od_mask is not None
        else compute_hw_od_mask_from_csr_writes(getattr(compiled, "ext_csr_writes", ()) or ())
    )
    if eff_mask == 0:
        return True, "no open-drain uio[0..7] pins require global PIN_OD_MASK"

    lane_od_mask = derive_lane_od_uio_mask(compiled)
    uncovered = eff_mask & ~lane_od_mask
    if uncovered:
        pins_str = ", ".join(f"uio[{p}]" for p in range(8) if (uncovered >> p) & 1)
        return (
            False,
            f"open-drain pin(s) {pins_str} are not protected by per-lane T_LANECFG.od_mask",
        )

    # Check TCAM reflex drive overrides on any open-drain pin
    tcam_rules = getattr(compiled, "tcam_rules", ()) or ()
    tcam_override_pins: List[int] = []
    for row in tcam_rules:
        act = int(row[3])
        en = (act >> 15) & 1
        drv_en = (act >> 3) & 1
        pin = act & 0x7
        if en and drv_en and ((eff_mask >> pin) & 1):
            if pin not in tcam_override_pins:
                tcam_override_pins.append(pin)
    if tcam_override_pins:
        pins_str = ", ".join(f"uio[{p}]" for p in sorted(tcam_override_pins))
        return (
            False,
            f"TCAM reflex drive override targets open-drain pin(s) {pins_str}; "
            f"per-lane T_LANECFG.od_mask cannot clamp TCAM overrides on v0.3 silicon (requires v0.4.1 PIN_OD_MASK 0x0F9)",
        )

    # Check Ext3 auto-fuzzer pin overrides on any open-drain pin
    af = getattr(compiled, "auto_fuzzer", None)
    if isinstance(af, dict):
        af_ctrl = _normalize_hw_int(af.get("ctrl", 0))
        af_pmask = _normalize_hw_int(af.get("pin_mask", 0))
        if (af_ctrl & 1) and (af_pmask & eff_mask):
            hit = af_pmask & eff_mask
            pins_str = ", ".join(f"uio[{p}]" for p in range(8) if (hit >> p) & 1)
            return (
                False,
                f"Ext3 auto-fuzzer targets open-drain pin(s) {pins_str}; "
                f"requires v0.4.1 PIN_OD_MASK 0x0F9",
            )

    return True, "per-lane T_LANECFG.od_mask provides equivalent open-drain protection with no TCAM/fuzzer overrides"


def validate_compiled_pin_safety(
    compiled: Any,
    *,
    hw_rev: str = "v0.4",
) -> Tuple[bool, List[str]]:
    """Run static electrical pin-safety and output-mux validation on a finalized `CompiledProtocol`."""
    reasons: List[str] = []
    threads = getattr(compiled, "threads", {}) or {}
    pinsel = getattr(compiled, "pinsel", ()) or ()
    tcam_rules = getattr(compiled, "tcam_rules", ()) or ()
    ext_writes = getattr(compiled, "ext_csr_writes", ()) or ()
    csr_writes = getattr(compiled, "csr_writes", ()) or ()

    # 1. Validate PINSEL crossbar uniqueness and bounds
    claimed_pins: Dict[int, Tuple[int, int]] = {}
    for idx, row in enumerate(pinsel):
        if len(row) != 4:
            reasons.append(f"pinsel[{idx}] has invalid arity {len(row)}")
            continue
        pin_idx, en, tid, lane = int(row[0]), int(row[1]), int(row[2]), int(row[3])
        if not (0 <= pin_idx < D.NUM_OUT_PINS):
            reasons.append(f"pinsel[{idx}] pin_idx={pin_idx} out of range [0, {D.NUM_OUT_PINS - 1}]")
        if en not in (0, 1):
            reasons.append(f"pinsel[{idx}] enable={en} not in {{0, 1}}")
        if not (0 <= lane <= 3):
            reasons.append(f"pinsel[{idx}] lane={lane} out of range [0, 3]")
        if en == 1:
            if tid not in threads:
                reasons.append(f"pinsel[{idx}] routes pin {pin_idx} from undefined thread T{tid}")
            if pin_idx in claimed_pins:
                prev_tid, prev_lane = claimed_pins[pin_idx]
                reasons.append(
                    f"output crossbar contention on pin {pin_idx}: claimed by both "
                    f"T{prev_tid}.L{prev_lane} and T{tid}.L{lane}"
                )
            else:
                claimed_pins[pin_idx] = (tid, lane)

    # 2. Validate open-drain clamp & TCAM drive electrical safety
    raw_od_vals = [int(v) for off, v in list(ext_writes) + list(csr_writes) if int(off) == PIN_OD_MASK]
    for v in raw_od_vals:
        if v & ~0xFF:
            reasons.append(f"PIN_OD_MASK value 0x{v:04X} sets illegal bits above bit 7")
    eff_od_mask = compute_hw_od_mask_from_csr_writes(list(csr_writes) + list(ext_writes))
    lane_od_mask = derive_lane_od_uio_mask(compiled)
    all_od_pins = eff_od_mask | lane_od_mask

    for row in tcam_rules:
        if len(row) != 4:
            continue
        rule_idx, _val, _mask, act = int(row[0]), int(row[1]), int(row[2]), int(row[3])
        en = (act >> 15) & 1
        drv_en = (act >> 3) & 1
        out_val = (act >> 4) & 1
        oe_val = (act >> 5) & 1
        pin = act & 0x7
        if en and drv_en and oe_val == 1 and out_val == 1 and ((all_od_pins >> pin) & 1):
            reasons.append(
                f"TCAM rule {rule_idx} drives push-pull high (out=1, oe=1) on open-drain pin uio[{pin}]"
            )

    if lane_od_mask != 0 and (eff_od_mask & lane_od_mask) != lane_od_mask:
        missing = lane_od_mask & ~eff_od_mask
        if hw_rev == "v0.3":
            ok_v03, v03_reason = can_omit_global_od_clamp_for_v03(compiled, od_mask=missing)
            if not ok_v03:
                reasons.append(f"missing global PIN_OD_MASK protection on v0.3: {v03_reason}")
        else:
            pins_str = ", ".join(f"uio[{p}]" for p in range(8) if (missing >> p) & 1)
            reasons.append(
                f"open-drain pin(s) {pins_str} missing from v0.4.1 PIN_OD_MASK (0x{eff_od_mask:02X})"
            )

    # 3. Validate initialized entry / trap PCs for all threads
    for tid, tb in sorted(threads.items()):
        words32 = getattr(tb, "words32", ()) or ()
        start_pc = int(getattr(tb, "start_pc", 0))
        trap_pc = int(getattr(tb, "trap_pc", 0))
        lanecfg = int(getattr(tb, "lanecfg", 0))
        if len(words32) > 0:
            if not (0 <= start_pc < len(words32)):
                reasons.append(f"T{tid} start_pc={start_pc} outside initialized program [0, {len(words32)})")
            if (trap_pc != 0 or ((lanecfg >> 12) & 0xF) != 0) and not (0 <= trap_pc < len(words32)):
                reasons.append(f"T{tid} trap_pc={trap_pc} outside initialized program [0, {len(words32)})")
        elif start_pc != 0 or trap_pc != 0:
            reasons.append(f"T{tid} has non-zero PC (start_pc={start_pc}, trap_pc={trap_pc}) with empty program")

    return (len(reasons) == 0), reasons


def build_release_profile(
    compiled: Any,
    *,
    hw_rev: str = "v0.4",
    hw_od_mask: Optional[int] = None,
) -> Dict[str, Any]:
    """Build explicit structured `release_profile` manifest for a compiled protocol image.

    Computes `min_hw_rev_code` strictly from the lowered features actually emitted in
    the final image: never claims `min_hw_rev_code == 0x0000` when any v0.4.1-only CSR
    (`PIN_OD_MASK = 0x0F9`, `FIFO_DROP_STAT = 0x0F8`, `HW_REV = 0x0FA`) or v0.4
    transactional DMA flag (`ctrl & 0x0F00`) is present.
    """
    csr_writes = getattr(compiled, "csr_writes", ()) or ()
    ext_writes = getattr(compiled, "ext_csr_writes", ()) or ()
    dmas = getattr(compiled, "dmas", ()) or ()
    all_writes = list(csr_writes) + list(ext_writes)
    eff_od_mask = (
        int(hw_od_mask) & 0xFF
        if hw_od_mask is not None
        else compute_hw_od_mask_from_csr_writes(all_writes)
    )
    uses_v041_csr = any(
        int(off) in (FIFO_DROP_STAT, PIN_OD_MASK, HW_REV)
        for off, _ in all_writes
    )
    uses_v04_dma_txn = False
    for dm in dmas:
        ctrl_raw = dm.get("ctrl", 0) if isinstance(dm, dict) else getattr(dm, "ctrl", 0)
        ctrl_val = int(ctrl_raw, 0) if isinstance(ctrl_raw, str) else int(ctrl_raw)
        if ctrl_val & 0x0F00:
            uses_v04_dma_txn = True
            break

    # Hardware compatibility is dictated by emitted features, never overridden downward by modeled hw_rev
    if eff_od_mask != 0 or uses_v041_csr or uses_v04_dma_txn:
        min_hw_rev_code = KNOWN_HW_REV_CODES["v0.4.1"]
    elif hw_rev == "v0.3":
        min_hw_rev_code = KNOWN_HW_REV_CODES["v0.3"]
    else:
        min_hw_rev_code = KNOWN_HW_REV_CODES["v0.4.1"] if bool(dmas) else KNOWN_HW_REV_CODES["v0.4"]

    return {
        "hw_rev": str(hw_rev),
        "min_hw_rev_code": min_hw_rev_code,
        "chip_id": int(D.CHIP_ID),
        "sys_clk_hz": int(round(float(getattr(compiled, "clock_hz", 60_000_000.0)))),
    }


def build_checked_properties(
    compiled: Any,
    *,
    hw_rev: str = "v0.4",
    unchecked_wait_delay_loops: int = 0,
    edge_mode: Optional[str] = None,
    rtc_admitted: Optional[bool] = None,
    rtc_report: Optional[Any] = None,
    hw_od_mask: Optional[int] = None,
) -> Dict[str, Any]:
    """Build explicit structured `checked_properties` manifest for a finalized protocol image.

    Runs live pin-safety validation, inspects actual timing/edge/RTC verification results,
    checks hardware-revision compatibility against `hw_rev`, and binds all proof receipts
    to the SHA-256 digest of the final execution image.
    """
    csr_writes = getattr(compiled, "csr_writes", ()) or ()
    ext_writes = getattr(compiled, "ext_csr_writes", ()) or ()
    meta = getattr(compiled, "metadata", {}) or {}
    eff_od_mask = (
        int(hw_od_mask) & 0xFF
        if hw_od_mask is not None
        else compute_hw_od_mask_from_csr_writes(list(csr_writes) + list(ext_writes))
    )
    if edge_mode is None:
        if isinstance(meta.get("superopt"), dict):
            edge_mode = "superopt"
        else:
            edge_mode = "rate_tol"

    timing_reports = list(getattr(compiled, "timing_reports", ()) or ())
    checked_region_ids = [
        {
            "tid": int(r.tid),
            "thread": str(r.thread_name),
            "region_id": int(r.region_id),
            "status": str(r.status),
        }
        for r in timing_reports
    ]

    # 1. Static rate timing status
    if not timing_reports:
        rate_status = "inapplicable"
        rate_reason = "protocol declares no at_rate timing regions"
    elif all(r.status == "PASS" for r in timing_reports):
        rate_status = "passed"
        rate_reason = f"all {len(timing_reports)} at_rate region(s) passed static timing verification"
    else:
        failed_ids = [r.region_id for r in timing_reports if r.status != "PASS"]
        rate_status = "failed"
        rate_reason = f"at_rate region(s) {failed_ids} failed static timing verification"

    # 2. Edge-window check status (never claim True if no regions exist or validator didn't pass)
    so_meta = meta.get("superopt") if isinstance(meta.get("superopt"), dict) else None
    twin_meta = meta.get("lockstep_twins") if isinstance(meta.get("lockstep_twins"), dict) else None
    if not timing_reports:
        edge_status = "inapplicable"
        edge_windows_checked = False
        edge_reason = "no at_rate timing regions present for edge-window verification"
    elif edge_mode in ("abs_edge", "uart_abs_edge", "superopt"):
        if twin_meta and twin_meta.get("enabled") and not twin_meta.get("edge_windows_reverified"):
            edge_status = "skipped"
            edge_windows_checked = False
            edge_reason = "lockstep twin transform applied after superopt; rate timing verified on twin wheel"
        elif so_meta is not None:
            verified_cnt = int(so_meta.get("candidates_verified", 0))
            if rate_status == "passed" and (verified_cnt > 0 or not so_meta.get("improved", False)):
                edge_status = "passed"
                edge_windows_checked = True
                if so_meta.get("improved"):
                    edge_reason = f"superoptimizer verified {verified_cnt} candidate(s) in {edge_mode} mode"
                else:
                    edge_reason = f"superoptimizer evaluated {edge_mode} mode and retained verified baseline"
            else:
                edge_status = "failed"
                edge_windows_checked = False
                edge_reason = f"edge-window verification did not pass in {edge_mode} mode"
        elif rate_status == "passed":
            edge_status = "passed"
            edge_windows_checked = True
            edge_reason = f"all timing regions verified in {edge_mode} mode"
        else:
            edge_status = "failed"
            edge_windows_checked = False
            edge_reason = f"timing verification failed in {edge_mode} mode"
    else:
        edge_status = "skipped"
        edge_windows_checked = False
        edge_reason = f"edge-window optimization not requested (edge_mode={edge_mode})"

    # 3. Actual pin electrical safety validation on the finalized image
    pin_safety_ok, pin_reasons = validate_compiled_pin_safety(compiled, hw_rev=hw_rev)
    pin_status = "passed" if pin_safety_ok else "failed"

    # 4. RTC admission status
    rtc_violation_codes: List[str] = []
    if rtc_report is not None:
        rtc_violation_codes = list(getattr(rtc_report, "violation_codes", ()) or ())
        if rtc_admitted is None:
            rtc_admitted = bool(getattr(rtc_report, "admitted", False))
    elif isinstance(meta.get("rtc_admission"), dict):
        rtc_violation_codes = list(meta["rtc_admission"].get("violation_codes", []) or [])

    if rtc_admitted is True:
        rtc_status = "passed"
        rtc_reason = f"whole-chip RTC admission passed for {hw_rev}"
    elif rtc_admitted is False:
        rtc_status = "failed"
        rtc_reason = (
            f"whole-chip RTC admission rejected for {hw_rev}: {', '.join(rtc_violation_codes)}"
            if rtc_violation_codes
            else f"whole-chip RTC admission rejected for {hw_rev}"
        )
    else:
        rtc_status = "skipped"
        rtc_reason = "RTC admission skipped (--no-rtc or not invoked)"

    # 5. Hardware revision compatibility check using hw_rev
    rel_prof = build_release_profile(compiled, hw_rev=hw_rev, hw_od_mask=eff_od_mask)
    min_rev = int(rel_prof["min_hw_rev_code"])
    hw_rev_max_code = KNOWN_HW_REV_CODES["v0.3"] if hw_rev == "v0.3" else KNOWN_HW_REV_CODES["v0.4.1"]
    if min_rev <= hw_rev_max_code:
        hw_compat_status = "passed"
        hw_compat_reason = (
            f"emitted features require min_hw_rev_code=0x{min_rev:04X}, compatible with target {hw_rev}"
        )
    else:
        hw_compat_status = "failed"
        hw_compat_reason = (
            f"emitted features require min_hw_rev_code=0x{min_rev:04X}, incompatible with target {hw_rev}"
        )

    digest = compute_execution_image_digest(compiled)
    assumptions: Dict[str, Any] = {
        "hw_rev": str(hw_rev),
        "clock_hz": float(getattr(compiled, "clock_hz", 60_000_000.0)),
        "wheel": list(getattr(compiled, "wheel", [])),
        "edge_mode": str(edge_mode),
        "rtc_enabled": rtc_admitted is not None,
    }
    if isinstance(meta.get("host_service"), dict):
        assumptions["host_service"] = dict(meta["host_service"])
    if twin_meta is not None:
        assumptions["lockstep_twins"] = {
            "enabled": bool(twin_meta.get("enabled", True)),
            "pin_pairs": twin_meta.get("pin_pairs"),
        }

    overall_valid = (
        pin_safety_ok
        and rate_status != "failed"
        and edge_status != "failed"
        and rtc_status != "failed"
        and hw_compat_status == "passed"
    )

    return {
        "hw_rev": str(hw_rev),
        "execution_image_sha256": digest,
        "valid": bool(overall_valid),
        "rate_checked_regions": len(timing_reports),
        "checked_region_ids": checked_region_ids,
        "unchecked_wait_delay_loops": int(unchecked_wait_delay_loops),
        "edge_windows_checked": bool(edge_windows_checked),
        "edge_mode": str(edge_mode),
        "rtc_admitted": rtc_admitted,
        "pin_safety_checked": bool(pin_safety_ok),
        "hw_od_mask": eff_od_mask,
        "assumptions": assumptions,
        "checks": {
            "rate_timing": {
                "status": rate_status,
                "region_ids": [int(r.region_id) for r in timing_reports],
                "reason": rate_reason,
            },
            "edge_windows": {
                "status": edge_status,
                "mode": str(edge_mode),
                "reason": edge_reason,
            },
            "pin_safety": {
                "status": pin_status,
                "hw_od_mask": eff_od_mask,
                "reasons": pin_reasons,
            },
            "rtc_admission": {
                "status": rtc_status,
                "hw_rev": str(hw_rev),
                "reason": rtc_reason,
                "violation_codes": rtc_violation_codes,
            },
            "hw_rev_compatibility": {
                "status": hw_compat_status,
                "hw_rev": str(hw_rev),
                "min_hw_rev_code": min_rev,
                "reason": hw_compat_reason,
            },
        },
    }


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
        if p.bank == "uo" and p.mode != "push_pull":
            raise PinSafetyError(
                f"pin '{p.name}' on output-only bank uo[{p.index}] must have mode 'push_pull' (got '{p.mode}')",
                p.loc,
                source,
            )
        if p.mode == "open_drain" and p.init == 1:
            raise PinSafetyError(
                f"open-drain safety violation: pin '{p.name}' cannot specify init=1 "
                f"(omit init or use init=hiz for released idle, or init=0 to pull low)",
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
                p = _chk_out(pn, s.loc)
                if p.mode == "open_drain":
                    kw = "enable_oe" if isinstance(s, EnableOeStmt) else "tristate"
                    raise PinSafetyError(
                        f"open-drain safety violation: cannot use raw '{kw}' on open_drain pin '{pn}' "
                        f"(use 'drive {pn}=0' and 'release {pn}' instead)",
                        s.loc,
                        source,
                    )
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
                p0 = _chk_out(s.pins[0], s.loc)
                p1 = _chk_out(s.pins[1], s.loc)
                if p0.mode == "open_drain" or p1.mode == "open_drain":
                    raise PinSafetyError(
                        f"open-drain safety violation: differential shift_out_manchester ({s.pins[0]}, {s.pins[1]}) "
                        f"cannot drive open_drain pins",
                        s.loc,
                        source,
                    )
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
                p0 = _chk_out(s.pins[0], s.loc)
                p1 = _chk_out(s.pins[1], s.loc)
                if isinstance(s, DriveDiffStmt) and (p0.mode == "open_drain" or p1.mode == "open_drain"):
                    raise PinSafetyError(
                        f"open-drain safety violation: drive_diff ({s.pins[0]}, {s.pins[1]}) "
                        f"cannot push-pull drive open_drain pins",
                        s.loc,
                        source,
                    )
                usage.diff_tx = (s.pins[0], s.pins[1])
                usage.add_driven(s.pins[0])
                usage.add_driven(s.pins[1])
        elif isinstance(s, ShiftInStmt):
            p = _chk(s.pin, s.loc)
            if p.bank == "uo":
                raise PinSafetyError(
                    f"cannot shift_in from output-only pin '{s.pin}' ({p.bank}[{p.index}])",
                    s.loc,
                    source,
                )
            if s.pin not in usage.rx_shift:
                usage.rx_shift.append(s.pin)
            usage.add_read(s.pin)
        elif isinstance(s, ShiftInDiffStmt):
            if len(s.pins) == 2:
                p0 = _chk(s.pins[0], s.loc)
                p1 = _chk(s.pins[1], s.loc)
                if p0.bank == "uo" or p1.bank == "uo":
                    raise PinSafetyError(
                        f"cannot shift_in_diff from output-only pin ({s.pins[0]}, {s.pins[1]})",
                        s.loc,
                        source,
                    )
                usage.diff_rx = (s.pins[0], s.pins[1])
                usage.add_read(s.pins[0])
                usage.add_read(s.pins[1])
        elif isinstance(s, ArbCheckStmt):
            if s.pin:
                p = _chk(s.pin, s.loc)
                if p.bank == "uo":
                    raise PinSafetyError(
                        f"cannot arb_check output-only pin '{s.pin}' ({p.bank}[{p.index}])",
                        s.loc,
                        source,
                    )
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

    # Compute reserved output lanes early so Step 3 (rx_shift) can account for Lane 0/1 pressure
    reserved_out_lanes: Set[int] = set()
    if usage.manchester_clobbers_l1 and usage.diff_tx is None:
        reserved_out_lanes.add(1)

    # 3. Single-ended RX shift pins -> lane 0 if free (and needed by pn or not needed by other pending OE/toggle/OD pins), else lane 2 (BUG-8E-05 / BUG-P2A-02)
    rx_shift_ordered = sorted(
        usage.rx_shift,
        key=lambda pn: 0 if ((pn in usage.needs_oe_or_tog) or (pins[pn].mode == "open_drain")) else 1,
    )
    for pn in rx_shift_ordered:
        if pn in pin_to_lane:
            if pin_to_lane[pn] not in (0, 2):
                raise ResourceError(
                    f"thread '{td.name}': shift_in pin '{pn}' bound to lane {pin_to_lane[pn]} "
                    f"(hardware RX_SAMP only supports lanes 0 and 2)",
                    td.loc,
                    source,
                )
            continue
        pn_needs_l01 = (pn in usage.needs_oe_or_tog) or (pins[pn].mode == "open_drain")
        other_unassigned_l01 = sum(
            1
            for p in usage.driven
            if p != pn and p not in pin_to_lane and ((p in usage.needs_oe_or_tog) or (pins[p].mode == "open_drain"))
        )
        free_l01 = sum(1 for l in (0, 1) if l not in lane_to_pin and l not in reserved_out_lanes)
        if 0 not in lane_to_pin and (pn_needs_l01 or (free_l01 - 1 >= other_unassigned_l01)):
            assign(pn, 0, "shift_in")
        elif 2 not in lane_to_pin:
            assign(pn, 2, "shift_in")
        elif 0 not in lane_to_pin:
            assign(pn, 0, "shift_in")
        else:
            raise ResourceError(
                f"thread '{td.name}': no RX-capable lane (0 or 2) available for shift_in '{pn}'",
                td.loc,
                source,
            )

    # 4. Remaining driven pins: prioritize pins needing OE/toggle/open_drain, then pin declaration order
    # If single-pin shift_out_manchester is used without an explicit differential TX pair, Lane 1
    # stays reserved because TX_DIFF_PEEK/TX_DIFF_SHIFT writes both t_out[0] and t_out[1].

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
        if needs_l01:
            # Prefer Lane 0 over Lane 1 (BUG-W14D-02): TX_C0/TX_C1 on Lane 0 preserves next_oe[0],
            # whereas SS_L1_0/SS_L1_1 on Lane 1 unconditionally forces next_oe[1]=1 even while Hi-Z!
            pref: Tuple[int, ...] = (0, 1)
        else:
            tx_load = sum(
                1 for l in (0, 2) if l in lane_to_pin and lane_to_pin[l].name in usage.driven
            )
            ss_load = sum(
                1 for l in (1, 3) if l in lane_to_pin and lane_to_pin[l].name in usage.driven
            )
            pref = (0, 2, 1, 3) if tx_load < ss_load else (1, 3, 2, 0)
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
        dpll_name_to_unit: Optional[Dict[str, int]] = None,
        counter_map: Optional[Dict[str, str]] = None,
    ):
        self.tid = tid
        self.td = td
        self.lanes = lanes
        self.pins = pins
        self.frontend = frontend
        self.source = source
        self.dpll_name_to_unit = dict(dpll_name_to_unit or {})
        self.counter_map = dict(counter_map or {})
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

    def _resolve_dpll_unit(self, ch: Union[int, str], loc: Optional[SourceLoc]) -> int:
        if isinstance(ch, int):
            if ch not in (0, 1):
                raise ResourceError(f"DPLL channel {ch} out of range [0, 1]", loc, self.source)
            return ch
        if ch in self.dpll_name_to_unit:
            return self.dpll_name_to_unit[ch]
        if ch in ("dpll0", "DPLL0"):
            return 0
        if ch in ("dpll1", "DPLL1"):
            return 1
        raise SemanticError(f"undefined DPLL channel '{ch}'", loc, self.source)

    def _counter_reg(self, name: str, loc: Optional[SourceLoc]) -> str:
        if name not in self.counter_map:
            raise SemanticError(
                f"undefined counter '{name}' in thread '{self.td.name}' (declare with 'counter {name};')",
                loc,
                self.source,
            )
        return self.counter_map[name]

    def _emit_cond_jump(self, cond: CondExpr, target: str, invert: bool = False) -> Optional[MicroOp]:
        """Return a conditional branch MicroOp if hardware directly supports it (or None if not invertible)."""
        eff_neg = cond.negated ^ invert
        if cond.kind in ("dec_nz", "dec_jz"):
            assert cond.arg is not None
            reg = self._counter_reg(cond.arg, cond.loc)
            # Hardware FLOW_JNZ_X / FLOW_JNZ_Y jumps iff reg != 0 (and decrements reg).
            # dec_nz jumps on non-zero (eff_neg == False); dec_jz jumps on zero, so its
            # inverse (eff_neg == True) is directly FLOW_JNZ_X / FLOW_JNZ_Y!
            want_jnz = (cond.kind == "dec_nz" and not eff_neg) or (cond.kind == "dec_jz" and eff_neg)
            if not want_jnz:
                return None
            jnz_op = "FLOW_JNZ_X" if reg == "X" else "FLOW_JNZ_Y"
            rname = f"REG_{reg}"
            return self._op(
                slot="FLOW",
                op=jnz_op,
                imm=target,
                reads=frozenset({rname}),
                writes=frozenset({rname}),
                is_branch=True,
                loc=cond.loc,
            )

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

            # Peephole: `wait_dpll <ch> [eof]; shift_in <ch>.bit [inv] [crc];` ->
            # single atomic VLIW bundle (`FLOW_WAIT_DPLL` + `RX_SAMP` + optional `CRC_RX`)!
            # Hardware pops DPLL queue on commit AND suppresses RX shift when ex_dpll_is_eof.
            if (
                isinstance(s, WaitDpllStmt)
                and i + 1 < n
                and isinstance(stmts[i + 1], ShiftInStmt)
            ):
                unit = self._resolve_dpll_unit(s.channel, s.loc)
                si = stmts[i + 1]
                assert isinstance(si, ShiftInStmt)
                si_pin = self.pins.get(si.pin)
                expected_bit_sel = D.LANE_DPLL0_BIT if unit == 0 else D.LANE_DPLL1_BIT
                if si_pin is not None and si_pin.bank == "dpll" and si_pin.index == expected_bit_sel:
                    lane = self._lane(si.pin, si.loc)
                    if lane == 0:
                        rx_name = "RX_SAMP_L0_INV" if si.inv else "RX_SAMP_L0"
                    elif lane == 2:
                        if si.inv:
                            raise ResourceError("shift_in inv only supported on lane 0", si.loc, self.source)
                        rx_name = "RX_SAMP_L2"
                    else:
                        raise ResourceError(f"shift_in unsupported on lane {lane}", si.loc, self.source)
                    rx_writes = frozenset({"RSR", "RX_FIFO", "FLAG_EOF"}) if s.eof else frozenset({"RSR", "RX_FIFO"})
                    rx_op = self._op(
                        slot="RX",
                        op=rx_name,
                        reads=frozenset({f"PIN_IN:{lane}", "RSR", f"DPLL:{unit}"}),
                        writes=rx_writes,
                        is_pin_in=True,
                        is_barrier=True,
                        pin_name=si.pin,
                        loc=si.loc,
                    )
                    cur_ops.append(rx_op)
                    if si.crc:
                        cur_ops.append(
                            self._op(
                                slot="CRC",
                                op="CRC_RX",
                                reads=frozenset({"RSR"}),
                                writes=frozenset({"CRC"}),
                                pin_same_cycle_with=rx_op.uid,
                                loc=si.loc,
                            )
                        )
                    dpll_imm = ((1 if s.eof else 0) << 1) | (unit & 1)
                    cur_ops.append(
                        self._op(
                            slot="FLOW",
                            op="FLOW_WAIT_DPLL",
                            imm=dpll_imm,
                            reads=frozenset({f"DPLL:{unit}"}),
                            writes=frozenset({f"DPLL:{unit}", "FLAG_EOF"}),
                            is_barrier=True,
                            pin_same_cycle_with=rx_op.uid,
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
                lanes_used = sorted(set(self._lane(pn, s.loc) for pn in s.pins))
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
                lanes_used = sorted(set(self._lane(pn, s.loc) for pn in s.pins))
                if lanes_used == [0]:
                    op_name, wr = "OE_L0_HIZ", frozenset({"PIN_OE:0"})
                elif lanes_used == [1]:
                    op_name, wr = "OE_L1_HIZ", frozenset({"PIN_OE:1"})
                elif lanes_used == [0, 1]:
                    op_name, wr = "OE_DIFF_HIZ", frozenset({"PIN_OE:0", "PIN_OE:1"})
                elif self.lanes.output_lanes.issubset(lanes_used):
                    op_name, wr = "OE_ALL_HIZ", frozenset({"PIN_OE:0", "PIN_OE:1", "PIN_OE:2", "PIN_OE:3"})
                else:
                    raise ResourceError(
                        f"tristate unsupported for lane set {lanes_used}: hardware OE_ALL_HIZ would "
                        f"collateral-tristate active driven lanes {sorted(self.lanes.output_lanes - set(lanes_used))}",
                        s.loc,
                        self.source,
                    )
                cur_ops.append(self._op(slot="OE", op=op_name, writes=wr, is_pin_out=True, loc=s.loc))

            elif isinstance(s, ShiftOutStmt):
                lane = self._lane(s.pin, s.loc)
                if lane != 0:
                    raise ResourceError(f"shift_out requires lane 0, '{s.pin}' is on lane {lane}", s.loc, self.source)
                if s.peek and s.inv:
                    raise ResourceError(
                        "shift_out does not support combined 'inv' and 'peek' in one instruction; use 'shift_out <pin> peek' followed by 'shift_out <pin> inv'",
                        s.loc,
                        self.source,
                    )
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

            elif isinstance(s, WaitDpllStmt):
                unit = self._resolve_dpll_unit(s.channel, s.loc)
                dpll_imm = ((1 if s.eof else 0) << 1) | (unit & 1)
                cur_ops.append(
                    self._op(
                        slot="FLOW",
                        op="FLOW_WAIT_DPLL",
                        imm=dpll_imm,
                        reads=frozenset({f"DPLL:{unit}"}),
                        writes=frozenset({f"DPLL:{unit}", "FLAG_EOF"}),
                        is_barrier=True,
                        loc=s.loc,
                    )
                )

            elif isinstance(s, EmitEventStmt):
                cur_ops.append(
                    self._op(
                        slot="FLOW",
                        op="FLOW_EVT",
                        imm=0,
                        writes=frozenset({"XBAR_EVT"}),
                        is_barrier=True,
                        loc=s.loc,
                    )
                )

            elif isinstance(s, WaitEventStmt):
                cur_ops.append(
                    self._op(
                        slot="FLOW",
                        op="FLOW_EVT",
                        imm=(1 << 9),
                        reads=frozenset({"XBAR_EVT"}),
                        writes=frozenset({"XBAR_EVT"}),
                        is_barrier=True,
                        loc=s.loc,
                    )
                )

            elif isinstance(s, CounterDeclStmt):
                reg = self._counter_reg(s.name, s.loc)
                if s.init is not None:
                    set_op = "FLOW_SET_X" if reg == "X" else "FLOW_SET_Y"
                    cur_ops.append(
                        self._op(
                            slot="FLOW",
                            op=set_op,
                            imm=s.init,
                            writes=frozenset({f"REG_{reg}"}),
                            loc=s.loc,
                        )
                    )

            elif isinstance(s, SetCounterStmt):
                reg = self._counter_reg(s.name, s.loc)
                set_op = "FLOW_SET_X" if reg == "X" else "FLOW_SET_Y"
                cur_ops.append(
                    self._op(
                        slot="FLOW",
                        op=set_op,
                        imm=s.value,
                        writes=frozenset({f"REG_{reg}"}),
                        loc=s.loc,
                    )
                )

            elif isinstance(s, RepeatStmt):
                flush()
                dyn_reg: Optional[str] = None
                if isinstance(s.count, str):
                    dyn_reg = self._counter_reg(s.count, s.loc)
                    if dyn_reg != "X":
                        raise ResourceError(
                            f"dynamic repeat '{s.count}' requires hardware register X (allocated to {dyn_reg})",
                            s.loc,
                            self.source,
                        )
                    cnt_val = 0
                else:
                    cnt_val = s.count
                end_lbl = self._fresh_label("rpt_end")
                self._break_stack.append(end_lbl)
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
                    nodes.append(
                        RepeatNode(
                            count=cnt_val,
                            body=wrapped,
                            rate_region_id=rid,
                            dynamic_counter=dyn_reg,
                            loc=s.loc,
                        )
                    )
                else:
                    inner = self.lower_stmts(s.body)
                    nodes.append(RepeatNode(count=cnt_val, body=inner, dynamic_counter=dyn_reg, loc=s.loc))
                self._break_stack.pop()
                nodes.append(LabelNode(end_lbl))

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


def _resolve_cycles_param(
    raw_int: Optional[int],
    raw_qty: Optional[Quantity],
    default: int,
    lo: int,
    hi: int,
    clock_hz: float,
    name: str,
    loc: Optional[SourceLoc],
    source: Optional[str],
) -> int:
    if raw_qty is not None:
        if raw_qty.kind == "cycles":
            val = int(round(raw_qty.value))
        elif raw_qty.kind == "time":
            val = int(round(raw_qty.to_ns() * clock_hz / 1e9))
        else:
            raise SemanticError(f"{name} expects cycles or time duration, got {raw_qty.unit!r}", raw_qty.loc, source)
    elif raw_int is not None:
        val = int(raw_int)
    else:
        val = default
    if not (lo <= val <= hi):
        raise ResourceError(f"{name} value {val} out of hardware range [{lo}, {hi}]", loc, source)
    return val


def _compile_dplls(
    ast: ProtocolAST,
    pins: Dict[str, PinDecl],
    source: Optional[str],
) -> Tuple[List[CompiledDpll], Dict[str, int]]:
    if len(ast.dplls) > 2:
        raise ResourceError(
            f"protocol '{ast.name}' declares {len(ast.dplls)} DPLLs, exceeding hardware limit of 2",
            ast.dplls[2].loc,
            source,
        )
    used_units: Set[int] = set()
    used_names: Set[str] = set()
    # Reserve explicitly specified units first
    for dd in ast.dplls:
        if dd.name in used_names:
            raise SemanticError(f"duplicate dpll name '{dd.name}'", dd.loc, source)
        used_names.add(dd.name)
        if dd.unit is not None:
            if dd.unit not in (0, 1):
                raise ResourceError(f"dpll '{dd.name}' unit {dd.unit} out of range [0, 1]", dd.loc, source)
            if dd.unit in used_units:
                raise ResourceError(f"dpll unit {dd.unit} assigned more than once", dd.loc, source)
            used_units.add(dd.unit)

    start_codes = {
        "free": D.DPLL_START_FREE,
        "any": D.DPLL_START_ANY,
        "fall": D.DPLL_START_FALL,
        "carrier": D.DPLL_START_CARRIER,
    }

    compiled: List[CompiledDpll] = []
    name_to_unit: Dict[str, int] = {}
    for dd in ast.dplls:
        if dd.unit is not None:
            unit = dd.unit
        else:
            unit = 0 if 0 not in used_units else 1
            used_units.add(unit)

        if dd.pin_p not in pins:
            raise SemanticError(f"dpll '{dd.name}' references undefined pin_p '{dd.pin_p}'", dd.loc, source)
        pin_p_idx = pin_13_idx(pins[dd.pin_p], f"dpll '{dd.name}' pin_p", source)

        if dd.pin_n is not None:
            if dd.pin_n not in pins:
                raise SemanticError(f"dpll '{dd.name}' references undefined pin_n '{dd.pin_n}'", dd.loc, source)
            pin_n_idx = pin_13_idx(pins[dd.pin_n], f"dpll '{dd.name}' pin_n", source)
        else:
            pin_n_idx = 1

        diff_en = dd.diff if dd.diff is not None else (dd.pin_n is not None)

        if dd.step is not None:
            step = dd.step
        elif dd.rate is not None:
            if dd.rate.kind in ("protocol_bitrate", "protocol_bit_time"):
                if ast.bitrate_hz is None:
                    raise SemanticError(
                        f"dpll '{dd.name}' references protocol bitrate, but none was declared",
                        dd.rate.loc,
                        source,
                    )
                rate_hz = ast.bitrate_hz
            else:
                rate_hz = dd.rate.to_hz()
            step = int(round(65536.0 * rate_hz / ast.clock_hz))
        elif ast.bitrate_hz is not None:
            step = int(round(65536.0 * ast.bitrate_hz / ast.clock_hz))
        else:
            raise SemanticError(f"dpll '{dd.name}' requires rate or step", dd.loc, source)

        if not (1 <= step <= 0xFFFF):
            raise ResourceError(f"dpll '{dd.name}' step {step} out of 16-bit range [1, 65535]", dd.loc, source)
        if not (0 <= dd.kp_shift <= 3):
            raise ResourceError(f"dpll '{dd.name}' kp_shift {dd.kp_shift} out of range [0, 3]", dd.loc, source)
        if not (0 <= dd.ki_shift <= 3):
            raise ResourceError(f"dpll '{dd.name}' ki_shift {dd.ki_shift} out of range [0, 3]", dd.loc, source)
        if not (1 <= dd.eof_thresh <= 15):
            raise ResourceError(f"dpll '{dd.name}' eof_thresh {dd.eof_thresh} out of range [1, 15]", dd.loc, source)
        if not (0 <= dd.win_cfg <= 3):
            raise ResourceError(f"dpll '{dd.name}' window {dd.win_cfg} out of range [0, 3]", dd.loc, source)
        if not (0 <= dd.phase <= 0xFFFF):
            raise ResourceError(f"dpll '{dd.name}' phase {dd.phase} out of range [0, 65535]", dd.loc, source)

        sm = start_codes[dd.start_mode]
        ctrl = (
            (1 if dd.enable else 0)
            | ((1 if dd.manchester else 0) << 1)
            | ((1 if diff_en else 0) << 2)
            | ((sm & 0x3) << 3)
            | ((dd.kp_shift & 0x3) << 5)
            | ((1 if dd.ki_en else 0) << 7)
            | ((dd.ki_shift & 0x3) << 8)
            | ((1 if dd.invert else 0) << 10)
            | ((1 if dd.enable else 0) << 11)
        )
        pins_word = (
            (pin_p_idx & 0xF)
            | ((pin_n_idx & 0xF) << 4)
            | ((dd.eof_thresh & 0xF) << 8)
            | ((dd.win_cfg & 0x3) << 12)
        )
        mode_str = "manchester" if dd.manchester else "nrz"
        summary = (
            f"DPLL{unit} ({dd.name}): mode={mode_str} diff={int(diff_en)} start={dd.start_mode} "
            f"step=0x{step:04X} pins=({dd.pin_p},{dd.pin_n or '-'}) kp={dd.kp_shift} "
            f"ki={dd.ki_shift if dd.ki_en else 'off'}"
        )
        compiled.append(
            CompiledDpll(
                unit=unit,
                name=dd.name,
                ctrl=ctrl,
                step=step,
                pins=pins_word,
                phase=dd.phase,
                summary=summary,
            )
        )
        name_to_unit[dd.name] = unit

    compiled.sort(key=lambda d: d.unit)
    return compiled, name_to_unit


def _compile_events(
    ast: ProtocolAST,
    thread_ids: Dict[str, int],
    source: Optional[str],
) -> Optional[CompiledEventXbar]:
    if not ast.events:
        return None
    action_codes = {
        "wake": D.EXT2_ACT_WAKE,
        "start": D.EXT2_ACT_START,
        "trap": D.EXT2_ACT_TRAP,
        "wake_dma": D.EXT2_ACT_WAKE_DMA,
    }
    route = 0
    dst_actions: Dict[int, str] = {}
    summaries: List[str] = []
    for ev in ast.events:
        if ev.src_thread not in thread_ids:
            raise SemanticError(f"event references undefined source thread '{ev.src_thread}'", ev.loc, source)
        if ev.dst_thread not in thread_ids:
            raise SemanticError(f"event references undefined destination thread '{ev.dst_thread}'", ev.loc, source)
        src_tid = thread_ids[ev.src_thread]
        dst_tid = thread_ids[ev.dst_thread]
        if dst_tid in dst_actions and dst_actions[dst_tid] != ev.action:
            raise SemanticError(
                f"conflicting Ext2 event actions for destination thread '{ev.dst_thread}': "
                f"'{dst_actions[dst_tid]}' vs '{ev.action}'",
                ev.loc,
                source,
            )
        dst_actions[dst_tid] = ev.action
        route |= 1 << (dst_tid * 4 + src_tid)
        summaries.append(f"T{src_tid}({ev.src_thread}) -> T{dst_tid}({ev.dst_thread}) [{ev.action}]")

    action_byte = 0
    for dst_tid, act in dst_actions.items():
        action_byte |= (action_codes[act] & 0x3) << (dst_tid * 2)
    ctrl = (action_byte & 0xFF) << 4
    return CompiledEventXbar(route=route, ctrl=ctrl, rules_summary=summaries)


def _compile_dmas(
    ast: ProtocolAST,
    thread_ids: Dict[str, int],
    source: Optional[str],
) -> List[CompiledDma]:
    if len(ast.dmas) > 2:
        raise ResourceError(
            f"protocol '{ast.name}' declares {len(ast.dmas)} DMA channels, exceeding hardware limit of 2",
            ast.dmas[2].loc,
            source,
        )
    used_chs: Set[int] = set()
    seen_names: Set[str] = set()
    for dd in ast.dmas:
        if dd.name in seen_names:
            raise SemanticError(f"duplicate dma declaration '{dd.name}'", dd.loc, source)
        seen_names.add(dd.name)
        if dd.channel is not None:
            if dd.channel not in (0, 1):
                raise ResourceError(f"dma '{dd.name}' channel {dd.channel} out of range [0, 1]", dd.loc, source)
            if dd.channel in used_chs:
                raise ResourceError(f"dma channel {dd.channel} assigned more than once", dd.loc, source)
            used_chs.add(dd.channel)

    compiled: List[CompiledDma] = []
    fifo_owners: Dict[Tuple[int, str], Tuple[int, str]] = {}
    for dd in ast.dmas:
        if dd.channel is not None:
            ch = dd.channel
        else:
            ch = 0 if 0 not in used_chs else 1
            used_chs.add(ch)
        if dd.thread not in thread_ids:
            raise SemanticError(f"dma '{dd.name}' references undefined thread '{dd.thread}'", dd.loc, source)
        if not (0 <= dd.base <= 511):
            raise ResourceError(f"dma '{dd.name}' base {dd.base} out of 9-bit SRAM range [0, 511]", dd.loc, source)
        if not (1 <= dd.length <= 512):
            raise ResourceError(f"dma '{dd.name}' len {dd.length} out of range [1, 512]", dd.loc, source)
        if (not dd.wrap) and (dd.base + dd.length > 512):
            raise ResourceError(
                f"dma '{dd.name}' (ch={ch}): non-wrapping (wrap=0) burst "
                f"base=0x{dd.base:03X} + len={dd.length} (= {dd.base + dd.length}) > 512; "
                f"overshooting 0x1FF clamps repeated words onto 0x1FF and breaks TXN_HOLD exact address rewind "
                f"(reduce base/len or enable wrap=true)",
                dd.loc,
                source,
            )
        tid = thread_ids[dd.thread]
        dir_key = "tx" if dd.direction == "sram_to_tx" else "rx"
        if (tid, dir_key) in fifo_owners:
            prev_ch, prev_name = fifo_owners[(tid, dir_key)]
            raise ResourceError(
                f"dma '{dd.name}' (ch={ch}) conflicts with dma '{prev_name}' (ch={prev_ch}) on "
                f"T{tid}({dd.thread}) {dir_key.upper()} FIFO — hardware requires exclusive FIFO ownership "
                f"(dual-channel same-(tid, direction) sharing causes cross-channel FIFO push/pop & TXN_UNDO flush clobber)",
                dd.loc,
                source,
            )
        fifo_owners[(tid, dir_key)] = (ch, dd.name)
        dir_bit = 0 if dd.direction == "sram_to_tx" else 1
        sram_bit = 0 if dd.sram == "be" else 1
        ctrl = (
            (1 if dd.start else 0)
            | (dir_bit << 2)
            | ((tid & 0x3) << 3)
            | (sram_bit << 5)
            | ((1 if dd.wrap else 0) << 6)
            | ((1 if dd.xbar_trigger else 0) << 7)
        )
        summary = (
            f"DMA{ch} ({dd.name}): T{tid}({dd.thread}) {dd.direction} "
            f"sram={dd.sram} base=0x{dd.base:03X} len={dd.length} "
            f"trig={'xbar' if dd.xbar_trigger else 'imm'} wrap={int(dd.wrap)}"
        )
        compiled.append(
            CompiledDma(
                channel=ch,
                name=dd.name,
                ctrl=ctrl,
                base=dd.base,
                length=dd.length,
                summary=summary,
            )
        )
    compiled.sort(key=lambda d: d.channel)
    return compiled


def _compile_glitch_filter(
    ast: ProtocolAST,
    pins: Dict[str, PinDecl],
    source: Optional[str],
) -> Optional[CompiledGlitchFilter]:
    if not ast.glitch_filters:
        return None
    bypass = 0x1FFF
    maj3_en = 0
    degl_en = 0
    thresh = [2] * 13
    parts: List[str] = []

    seen_pins: Dict[int, str] = {}
    for gf in ast.glitch_filters:
        for ent in gf.entries:
            if ent.pin not in pins:
                raise SemanticError(f"glitch_filter references undefined pin '{ent.pin}'", ent.loc, source)
            idx = pin_13_idx(pins[ent.pin], "glitch_filter", source)
            if idx in seen_pins:
                raise SemanticError(
                    f"duplicate glitch_filter configuration for pin '{ent.pin}' "
                    f"(conflicts with earlier entry for '{seen_pins[idx]}')",
                    ent.loc,
                    source,
                )
            seen_pins[idx] = ent.pin
            if ent.bypass and (ent.maj3 or ent.deglitch):
                raise SemanticError(
                    f"glitch_filter pin '{ent.pin}' cannot combine bypass with maj3/deglitch",
                    ent.loc,
                    source,
                )
            if ent.bypass:
                bypass |= 1 << idx
                maj3_en &= ~(1 << idx)
                degl_en &= ~(1 << idx)
                parts.append(f"{ent.pin}=bypass")
            else:
                if ent.deglitch and not (2 <= ent.thresh <= 7):
                    raise ResourceError(
                        f"glitch_filter deglitch threshold {ent.thresh} for '{ent.pin}' out of range [2, 7]",
                        ent.loc,
                        source,
                    )
                bypass &= ~(1 << idx)
                if ent.maj3:
                    maj3_en |= 1 << idx
                else:
                    maj3_en &= ~(1 << idx)
                if ent.deglitch:
                    degl_en |= 1 << idx
                    thresh[idx] = ent.thresh
                else:
                    degl_en &= ~(1 << idx)
                stages = []
                if ent.maj3:
                    stages.append("maj3")
                if ent.deglitch:
                    stages.append(f"deglitch({ent.thresh})")
                parts.append(f"{ent.pin}={'+'.join(stages)}")

    thresh0 = sum((thresh[i] & 0x7) << (3 * i) for i in range(5))
    thresh1 = sum((thresh[5 + i] & 0x7) << (3 * i) for i in range(5))
    thresh2 = sum((thresh[10 + i] & 0x7) << (3 * i) for i in range(3))
    return CompiledGlitchFilter(
        bypass=bypass,
        maj3_en=maj3_en,
        degl_en=degl_en,
        thresh0=thresh0,
        thresh1=thresh1,
        thresh2=thresh2,
        summary=", ".join(parts),
    )


def _compile_pair_compare(
    ast: ProtocolAST,
    thread_ids: Dict[str, int],
    source: Optional[str],
) -> Optional[CompiledPairCompare]:
    pc = ast.pair_compare
    if pc is None:
        return None
    if pc.enable and len(ast.threads) < 2:
        raise ResourceError(
            "pair_compare requires at least 2 threads (hardware compares T0 and T1 RX PUSH events)",
            pc.loc,
            source,
        )
    if pc.threads:
        if len(pc.threads) != 2:
            raise SemanticError("pair_compare threads must list exactly 2 threads (T0 and T1)", pc.loc, source)
        tids = set()
        for tn in pc.threads:
            if tn not in thread_ids:
                raise SemanticError(f"pair_compare references undefined thread '{tn}'", pc.loc, source)
            tids.add(thread_ids[tn])
        if tids != {0, 1}:
            raise ResourceError(
                f"braavos_pair hardware compares thread 0 and thread 1 only (got thread IDs {sorted(tids)})",
                pc.loc,
                source,
            )
    window = _resolve_cycles_param(
        pc.window, pc.window_qty, 16, 0, 255, ast.clock_hz, "pair_compare window", pc.loc, source
    )
    ctrl = ((window & 0xFF) << 8) | (1 if pc.enable else 0)
    summary = f"PAIR_CTRL=0x{ctrl:04X} (enable={int(pc.enable)}, window={window} clks -> max skew {window + 1} clks)"
    return CompiledPairCompare(ctrl=ctrl, enable=pc.enable, window=window, summary=summary)


def _compile_auto_fuzzer(
    ast: ProtocolAST,
    frontend: FrontEndSynthesis,
    pins: Dict[str, PinDecl],
    source: Optional[str],
) -> Optional[CompiledAutoFuzzer]:
    af = ast.auto_fuzzer
    if af is None:
        return None
    tcam_by_name = {r.name: r.rule for r in frontend.tcam_rules}
    trig_mask = 0
    for tn in af.triggers:
        if tn in tcam_by_name:
            trig_mask |= 1 << tcam_by_name[tn]
        elif tn in frontend.clc_by_name:
            trig_mask |= 1 << (6 + frontend.clc_by_name[tn].idx)
        else:
            raise SemanticError(
                f"auto_fuzzer references undefined trigger or reflex '{tn}'",
                af.loc,
                source,
            )

    pin_mask = 0
    for pn in af.pins:
        if pn not in pins:
            raise SemanticError(f"auto_fuzzer references undefined pin '{pn}'", af.loc, source)
        p = pins[pn]
        if p.bank != "uio" or not (0 <= p.index <= 7):
            raise ResourceError(
                f"auto_fuzzer only supports uio[0..7] fault injection; '{pn}' is {p.bank}[{p.index}]",
                af.loc,
                source,
            )
        pin_mask |= 1 << p.index

    delay = _resolve_cycles_param(af.delay, af.delay_qty, 0, 0, 65535, ast.clock_hz, "auto_fuzzer delay", af.loc, source)
    width = _resolve_cycles_param(af.width, af.width_qty, 1, 1, 255, ast.clock_hz, "auto_fuzzer width", af.loc, source)
    holdoff = _resolve_cycles_param(af.holdoff, af.holdoff_qty, 0, 0, 255, ast.clock_hz, "auto_fuzzer holdoff", af.loc, source)
    if not (0 <= af.max_shots <= 255):
        raise ResourceError(f"auto_fuzzer max_shots {af.max_shots} out of range [0, 255]", af.loc, source)

    fmode_map = {
        "bitflip": D.EXT3_FMODE_BITFLIP,
        "stuck0": D.EXT3_FMODE_STUCK0,
        "stuck1": D.EXT3_FMODE_STUCK1,
        "clk_stretch": D.EXT3_FMODE_CLK_STRETCH,
        "pulse_shorten": D.EXT3_FMODE_PULSE_SHORTEN,
        "force_z": D.EXT3_FMODE_FORCE_Z,
    }
    latrig_map = {
        "off": D.EXT3_LATRIG_OFF,
        "on_cond": D.EXT3_LATRIG_ON_COND,
        "on_fault": D.EXT3_LATRIG_ON_FAULT,
        "both": D.EXT3_LATRIG_BOTH,
    }
    ctrl = (
        (1 if af.arm else 0)
        | ((1 if af.auto_rearm else 0) << 2)
        | ((af.idle_pol & 1) << 3)
        | ((fmode_map[af.fault_mode] & 0x7) << 4)
        | ((latrig_map[af.la_trigger] & 0x3) << 7)
        | ((1 if af.match_all else 0) << 10)
        | ((1 if af.stretch_sync else 0) << 11)
    )
    pin_mask_word = ((af.max_shots & 0xFF) << 8) | (pin_mask & 0xFF)
    width_word = ((holdoff & 0xFF) << 8) | (width & 0xFF)
    summary = (
        f"EXT3: mode={af.fault_mode} trig_mask=0x{trig_mask:03X} pin_mask=0x{pin_mask:02X} "
        f"delay={delay} width={width} max_shots={af.max_shots} arm={int(af.arm)}"
    )
    return CompiledAutoFuzzer(
        ctrl=ctrl,
        trig_mask=trig_mask,
        pin_mask=pin_mask_word,
        delay=delay,
        width=width_word,
        summary=summary,
    )


def _allocate_thread_counters(
    td: ThreadDecl,
    source: Optional[str],
) -> Dict[str, str]:
    """Scan a thread for user `counter` declarations and allocate hardware registers X / Y."""
    decls: List[CounterDeclStmt] = []
    dyn_rpt_names: Set[str] = set()

    def _scan(stmts: List[Stmt]) -> None:
        for s in stmts:
            if isinstance(s, CounterDeclStmt):
                decls.append(s)
            elif isinstance(s, RepeatStmt):
                if isinstance(s.count, str):
                    dyn_rpt_names.add(s.count)
                _scan(s.body)
            elif isinstance(s, (LoopStmt, AtRateStmt, DoWhileStmt, WhileStmt)):
                _scan(s.body)
            elif isinstance(s, IfStmt):
                _scan(s.then_body)
                _scan(s.else_body)

    _scan(td.body)
    for tb in td.traps:
        _scan(tb.body)

    if not decls:
        return {}

    cmap: Dict[str, str] = {}
    used_regs: Set[str] = set()
    # Validate duplicates and count limit
    seen_names: Set[str] = set()
    for d in decls:
        if d.name in seen_names:
            raise SemanticError(f"duplicate counter '{d.name}' in thread '{td.name}'", d.loc, source)
        seen_names.add(d.name)
    if len(decls) > 2:
        raise ResourceError(
            f"thread '{td.name}' declares {len(decls)} counters, exceeding 2 hardware counter registers (X and Y)",
            decls[2].loc,
            source,
        )

    # 1. Assign counters pinned by `repeat <counter>` or explicit register hint first
    for d in decls:
        req_reg = d.reg_hint
        if d.name in dyn_rpt_names:
            if req_reg is not None and req_reg != "X":
                raise ResourceError(
                    f"counter '{d.name}' used in dynamic repeat requires register X, not {req_reg}",
                    d.loc,
                    source,
                )
            req_reg = "X"
        if req_reg is not None:
            if req_reg in used_regs:
                raise ResourceError(
                    f"thread '{td.name}': hardware counter register {req_reg} assigned to multiple counters",
                    d.loc,
                    source,
                )
            cmap[d.name] = req_reg
            used_regs.add(req_reg)

    # 2. Assign remaining counters to free register (prefer X first so Y stays free for outer `repeat` loops)
    for d in decls:
        if d.name in cmap:
            continue
        for reg in ("X", "Y"):
            if reg not in used_regs:
                cmap[d.name] = reg
                used_regs.add(reg)
                break

    return cmap


# =============================================================================
# CFG OE-State Dataflow Analysis & Side-Set Staged-Hi-Z Safety Pass
# =============================================================================
# Hardware SS_OP encodings that unconditionally force next_oe[lane] = 1
# (v02/rtl/braavos_v02_barrel_core.v:520-529).
_SS_FORCES_OE_LANE: Dict[str, int] = {
    "SS_L1_0": 1,
    "SS_L1_1": 1,
    "SS_L1_TOG": 1,
    "SS_L1_OD0": 1,
    "SS_L3_0": 3,
    "SS_L3_1": 3,
}

# Bitmask lattice for reachable semantic t_oe[lane] register state:
#   0 = UNREACHABLE        (bottom)
#   1 = DEFINITELY_ENABLED (t_oe[lane] == 1 on every reachable path)
#   2 = DEFINITELY_HIZ     (t_oe[lane] == 0 on every reachable path)
#   3 = MAYBE_HIZ          (t_oe[lane] may be 0 or 1; 1 | 2 == 3)
_OE_UNREACHABLE = 0
_OE_ENABLED = 1
_OE_HIZ = 2
_OE_MAYBE_HIZ = 3


def _semantic_oe_effects(op: MicroOp) -> Tuple[Tuple[int, ...], Tuple[int, ...]]:
    """Return `(enables_lanes, disables_lanes)` for explicit semantic OE operations.

    Intentionally excludes `SS_L1_0`/`SS_L1_1`/`SS_L1_TOG`/`SS_L1_OD0`/`SS_L3_0`/`SS_L3_1`
    because in `.bproto` source semantics `drive`/`toggle` must not mutate OE; the
    dataflow pass uses this to detect when a hardware side-set op would fire while a
    lane is semantically Hi-Z or may be Hi-Z.
    """
    name = op.op
    if name == "OE_L0_DRV":
        return ((0,), ())
    if name == "OE_L0_HIZ":
        return ((), (0,))
    if name == "OE_L1_DRV":
        return ((1,), ())
    if name == "OE_L1_HIZ":
        return ((), (1,))
    if name == "OE_DIFF_DRV":
        return ((0, 1), ())
    if name == "OE_DIFF_HIZ":
        return ((), (0, 1))
    if name == "OE_ALL_HIZ":
        return ((), (0, 1, 2, 3))
    if name == "TX_IDLE_DIFF":
        return ((), (0, 1))
    if name == "SS_L1_HIZ":
        return ((), (1,))
    return ((), ())


def _resolve_staged_sideset_oe(tir: ThreadIR, source: Optional[str]) -> None:
    """Enforce exact OE safety for OE-forcing side-set opcodes (`SS_L1_*`, `SS_L3_*`).

    In `v02/rtl/braavos_v02_barrel_core.v:520-529`, `SS_L1_0`, `SS_L1_1`, `SS_L1_TOG`,
    `SS_L1_OD0`, `SS_L3_0`, and `SS_L3_1` unconditionally force `next_oe[lane] = 1`
    after the `OE_OP` stage. Running exact CFG forward dataflow analysis of reachable
    per-lane OE state (`DEFINITELY_ENABLED`, `DEFINITELY_HIZ`, `MAYBE_HIZ`):

      - If `oe_state == DEFINITELY_ENABLED`: keep as-is (OE is already 1).
      - Case A (Safe Pure-Staging Deferral): if Lane 1 is `DEFINITELY_HIZ`, `duration`
        is None, no trap observes Lane 1, every path from the staged op reaches an
        `enable_oe` (`OE_L1_DRV` / `OE_DIFF_DRV`) without cycles or intervening Lane-1
        reads/writes, the staged op strictly dominates every target `enable_oe`, and
        target `enable_oe` nodes are mutually independent modulo the staged op, defer
        and fuse `SS_L1_*` directly into the `enable_oe` site (`SS_L1_*` replaces
        `OE_L1_DRV`, or splits `OE_DIFF_DRV` into `OE_L0_DRV` + same-cycle pinned
        `SS_L1_*`).
      - Case B (Fail-Closed Rejection): otherwise (`MAYBE_HIZ`, Lane 3 Hi-Z, timed
        `pulse` while Hi-Z, or non-deferrable control flow), raise `PinSafetyError`.
    """
    node_kind: List[str] = []
    node_block: List[Optional[OpBlockNode]] = []
    node_op_idx: List[int] = []
    node_op: List[Optional[MicroOp]] = []
    node_in_trap: List[bool] = []
    succs: List[List[int]] = []
    label_to_nid: Dict[str, int] = {}
    pending_branches: List[Tuple[int, str]] = []
    max_uid = -1

    def _new_node(
        kind: str,
        *,
        block: Optional[OpBlockNode] = None,
        op_idx: int = -1,
        op: Optional[MicroOp] = None,
        in_trap: bool = False,
    ) -> int:
        nonlocal max_uid
        nid = len(node_kind)
        node_kind.append(kind)
        node_block.append(block)
        node_op_idx.append(op_idx)
        node_op.append(op)
        node_in_trap.append(in_trap)
        succs.append([])
        if op is not None and op.uid > max_uid:
            max_uid = op.uid
        return nid

    def _build_seq(node_list: List[IRNode], fallthrough_nid: int, in_trap: bool) -> int:
        cur_next = fallthrough_nid
        for nd in reversed(node_list):
            if isinstance(nd, LabelNode):
                nid = _new_node("nop", in_trap=in_trap)
                label_to_nid[nd.name] = nid
                succs[nid].append(cur_next)
                cur_next = nid
            elif isinstance(nd, RateMarkerNode):
                continue
            elif isinstance(nd, OpBlockNode):
                for op_idx in range(len(nd.ops) - 1, -1, -1):
                    op = nd.ops[op_idx]
                    nid = _new_node("op", block=nd, op_idx=op_idx, op=op, in_trap=in_trap)
                    if op.op == "FLOW_HALT":
                        pass
                    elif op.op == "FLOW_JMP":
                        if isinstance(op.imm, str):
                            pending_branches.append((nid, op.imm))
                    elif op.is_branch:
                        succs[nid].append(cur_next)
                        if isinstance(op.imm, str):
                            pending_branches.append((nid, op.imm))
                    else:
                        succs[nid].append(cur_next)
                    cur_next = nid
            elif isinstance(nd, RepeatNode):
                rpt_entry = _new_node("nop", in_trap=in_trap)
                rpt_exit = _new_node("nop", in_trap=in_trap)
                succs[rpt_exit].append(cur_next)
                body_entry = _build_seq(nd.body, rpt_exit, in_trap=in_trap)
                succs[rpt_entry].append(body_entry)
                if nd.dynamic_counter is not None or nd.count > 1:
                    succs[rpt_exit].append(body_entry)
                cur_next = rpt_entry
        return cur_next

    # Split top-level nodes into main thread body and trap handler sections
    main_nodes: List[IRNode] = []
    trap_sections: List[List[IRNode]] = []
    cur_trap_sec: Optional[List[IRNode]] = None
    for nd in tir.nodes:
        if isinstance(nd, LabelNode) and nd.is_trap:
            cur_trap_sec = [nd]
            trap_sections.append(cur_trap_sec)
        elif cur_trap_sec is not None:
            cur_trap_sec.append(nd)
        else:
            main_nodes.append(nd)

    exit_nid = _new_node("nop", in_trap=False)
    entry_nid = _build_seq(main_nodes, exit_nid, in_trap=False)
    trap_entry_nids: List[int] = []
    for tsec in trap_sections:
        t_exit = _new_node("nop", in_trap=True)
        t_entry = _build_seq(tsec, t_exit, in_trap=True)
        trap_entry_nids.append(t_entry)

    for bnid, lbl in pending_branches:
        if lbl in label_to_nid:
            succs[bnid].append(label_to_nid[lbl])

    # Exact CFG forward dataflow analysis of per-lane reachable semantic OE state
    num_nodes = len(node_kind)
    oe_in: List[List[int]] = [
        [_OE_UNREACHABLE, _OE_UNREACHABLE, _OE_UNREACHABLE, _OE_UNREACHABLE]
        for _ in range(num_nodes)
    ]
    entry_state = [
        _OE_ENABLED
        if (lane in tir.lanes.output_lanes and ((tir.lanes.init_oe >> lane) & 1) != 0)
        else _OE_HIZ
        for lane in range(4)
    ]

    worklist: List[int] = []
    in_wl: Set[int] = set()

    def _join_into(nid: int, st: List[int]) -> None:
        cur = oe_in[nid]
        changed = False
        for lane in range(4):
            nv = cur[lane] | st[lane]
            if nv != cur[lane]:
                cur[lane] = nv
                changed = True
        if changed and nid not in in_wl:
            in_wl.add(nid)
            worklist.append(nid)

    _join_into(entry_nid, entry_state)

    while worklist:
        u = worklist.pop()
        in_wl.discard(u)
        st = oe_in[u]
        if not node_in_trap[u] and trap_entry_nids:
            for tnid in trap_entry_nids:
                _join_into(tnid, st)
        out_st = list(st)
        op_u = node_op[u]
        if op_u is not None:
            en_l, dis_l = _semantic_oe_effects(op_u)
            for l in dis_l:
                out_st[l] = _OE_HIZ
            for l in en_l:
                out_st[l] = _OE_ENABLED
        for v in succs[u]:
            _join_into(v, out_st)

    # Check if any reachable trap node can observe Lane 1's staged output value
    trap_observes_l1 = any(
        node_in_trap[u]
        and oe_in[u][1] != _OE_UNREACHABLE
        and node_op[u] is not None
        and node_op[u].op in ("OE_L1_DRV", "OE_DIFF_DRV", "SS_L1_TOG")
        for u in range(num_nodes)
    )

    def _reachable(starts: List[int], blocked: int) -> Set[int]:
        seen: Set[int] = set()
        stack = [s for s in starts if s != blocked]
        while stack:
            cur = stack.pop()
            if cur in seen or cur == blocked:
                continue
            seen.add(cur)
            for nxt in succs[cur]:
                if nxt not in seen and nxt != blocked:
                    stack.append(nxt)
        return seen

    ops_to_remove: Set[Tuple[int, int]] = set()
    target_fusions: Dict[Tuple[int, int], MicroOp] = {}
    claimed_targets: Set[int] = set()
    touched_blocks: Dict[int, OpBlockNode] = {}
    all_roots = [entry_nid] + trap_entry_nids

    for d in range(num_nodes):
        op_d = node_op[d]
        if op_d is None or op_d.op not in _SS_FORCES_OE_LANE:
            continue
        lane = _SS_FORCES_OE_LANE[op_d.op]
        st_d = oe_in[d][lane]
        if st_d == _OE_UNREACHABLE or st_d == _OE_ENABLED:
            continue

        pin_desc = op_d.pin_name or (
            tir.lanes.lane_to_pin[lane].name if lane in tir.lanes.lane_to_pin else f"lane {lane}"
        )

        # Case B: MAYBE_HIZ, Lane 3 (no hardware enable_oe), timed pulse, or trap conflict
        if st_d == _OE_MAYBE_HIZ:
            raise PinSafetyError(
                f"thread '{tir.decl.name}': cannot execute '{op_d.op}' on pin '{pin_desc}' (lane {lane}) "
                f"while pin may be Hi-Z on a reachable control-flow path "
                f"(hardware side-set unconditionally forces OE=1); ensure '{pin_desc}' is definitely enabled "
                f"via 'enable_oe' on all incoming paths",
                op_d.loc,
                source,
            )

        if lane != 1:
            raise PinSafetyError(
                f"thread '{tir.decl.name}': cannot execute '{op_d.op}' on pin '{pin_desc}' (lane {lane}) "
                f"while Hi-Z (hardware side-set unconditionally forces OE=1 and lane {lane} has no enable_oe)",
                op_d.loc,
                source,
            )

        if op_d.duration is not None:
            raise PinSafetyError(
                f"thread '{tir.decl.name}': cannot execute timed '{op_d.op}' on pin '{pin_desc}' (lane 1) "
                f"while Hi-Z (hardware side-set unconditionally forces OE=1)",
                op_d.loc,
                source,
            )

        if not node_in_trap[d] and trap_observes_l1:
            raise PinSafetyError(
                f"thread '{tir.decl.name}': cannot defer staged '{op_d.op}' on pin '{pin_desc}' (lane 1) "
                f"while Hi-Z because a hardware trap handler observes lane 1 "
                f"(hardware side-set unconditionally forces OE=1)",
                op_d.loc,
                source,
            )

        # Case A: Check whether every forward path from `d` cleanly reaches `enable_oe` on Lane 1
        targets: Set[int] = set()
        on_stack: Set[int] = set()
        visited_ok: Set[int] = set()
        fail_reason: Optional[str] = None

        def _dfs_to_enable(u: int) -> bool:
            nonlocal fail_reason
            if u in on_stack:
                fail_reason = "loop backedge before enable_oe"
                return False
            if u in visited_ok:
                return True
            uop = node_op[u]
            if uop is not None:
                if uop.op in ("OE_L1_DRV", "OE_DIFF_DRV"):
                    if oe_in[u][1] != _OE_HIZ:
                        fail_reason = "target enable_oe is not definitely Hi-Z"
                        return False
                    targets.add(u)
                    visited_ok.add(u)
                    return True
                if "PIN_OUT:1" in uop.writes or "PIN_OUT:1" in uop.reads:
                    fail_reason = f"intervening lane-1 operation '{uop.op}' before enable_oe"
                    return False
            if not succs[u]:
                fail_reason = "path exits or halts without reaching enable_oe"
                return False
            on_stack.add(u)
            for v in succs[u]:
                if not _dfs_to_enable(v):
                    on_stack.remove(u)
                    return False
            on_stack.remove(u)
            visited_ok.add(u)
            return True

        can_defer = bool(succs[d]) and all(_dfs_to_enable(s) for s in succs[d]) and bool(targets)

        if can_defer:
            # Strict dominance: every path from entry/trap to each target enable_oe must pass through `d`
            reach_no_d = _reachable(all_roots, blocked=d)
            if any(e in reach_no_d for e in targets):
                can_defer = False
                fail_reason = "target enable_oe is reachable along a path that bypasses this staged drive"

        if can_defer:
            # Target independence: no target enable_oe may reach another target without re-passing `d`
            post_starts = [v for e in targets for v in succs[e]]
            reach_post_no_d = _reachable(post_starts, blocked=d)
            if any(e in reach_post_no_d for e in targets):
                can_defer = False
                fail_reason = "multiple enable_oe sites along the same path without re-staging"

        if can_defer and any(e in claimed_targets for e in targets):
            can_defer = False
            fail_reason = "conflicting staged drives targeting the same enable_oe"

        if not can_defer:
            detail = f" ({fail_reason})" if fail_reason else ""
            raise PinSafetyError(
                f"thread '{tir.decl.name}': cannot stage '{op_d.op}' on pin '{pin_desc}' (lane 1) "
                f"while Hi-Z without forcing OE=1 early{detail}; move drive to/after 'enable_oe {pin_desc}' "
                f"or keep linear staging directly into 'enable_oe {pin_desc}'",
                op_d.loc,
                source,
            )

        # Record Case A deferral plan
        blk_d = node_block[d]
        assert blk_d is not None
        ops_to_remove.add((id(blk_d), node_op_idx[d]))
        touched_blocks[id(blk_d)] = blk_d
        for e in targets:
            claimed_targets.add(e)
            blk_e = node_block[e]
            assert blk_e is not None
            target_fusions[(id(blk_e), node_op_idx[e])] = op_d
            touched_blocks[id(blk_e)] = blk_e

    if not touched_blocks:
        return

    next_uid = max_uid + 1
    for blk_id, blk in touched_blocks.items():
        new_ops: List[MicroOp] = []
        for idx, op in enumerate(blk.ops):
            key = (blk_id, idx)
            if key in ops_to_remove:
                continue
            if key in target_fusions:
                staged = target_fusions[key]
                if op.op == "OE_L1_DRV":
                    new_ops.append(
                        MicroOp(
                            uid=next_uid,
                            slot="SS",
                            op=staged.op,
                            reads=staged.reads,
                            writes=staged.writes,
                            is_pin_out=True,
                            pin_name=staged.pin_name,
                            loc=op.loc,
                        )
                    )
                    next_uid += 1
                elif op.op == "OE_DIFF_DRV":
                    oe_l0 = MicroOp(
                        uid=op.uid,
                        slot="OE",
                        op="OE_L0_DRV",
                        writes=frozenset({"PIN_OE:0"}),
                        is_pin_out=True,
                        loc=op.loc,
                    )
                    new_ops.append(oe_l0)
                    new_ops.append(
                        MicroOp(
                            uid=next_uid,
                            slot="SS",
                            op=staged.op,
                            reads=staged.reads,
                            writes=staged.writes,
                            is_pin_out=True,
                            pin_same_cycle_with=oe_l0.uid,
                            pin_name=staged.pin_name,
                            loc=op.loc,
                        )
                    )
                    next_uid += 1
                else:
                    new_ops.append(op)
            else:
                new_ops.append(op)
        blk.ops = new_ops

    tir.total_micro_ops = _count_micro_ops(tir.nodes)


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

    # Compile Wave 5 & Wave 7 peripherals (DPLL, Ext1 glitch filter, Ext2 xbar & DMA, Ext3 fuzzer, Pair)
    compiled_dplls, dpll_name_to_unit = _compile_dplls(ast, pins, source)
    compiled_events = _compile_events(ast, thread_ids, source)
    compiled_dmas = _compile_dmas(ast, thread_ids, source)
    compiled_gf = _compile_glitch_filter(ast, pins, source)
    compiled_pair = _compile_pair_compare(ast, thread_ids, source)
    compiled_fuzzer = _compile_auto_fuzzer(ast, frontend, pins, source)

    # Register virtual read-only DPLL pins (`<name>.bit`, `.last`, `.eof`, `.locked` + `dpll0/1.*`)
    all_pins: Dict[str, PinDecl] = dict(pins)
    dpll_fields = (
        ("bit", 0),
        ("last", 1),
        ("eof", 2),
        ("locked", 3),
    )
    for unit in (0, 1):
        base_sel = D.LANE_DPLL0_BIT if unit == 0 else D.LANE_DPLL1_BIT
        for fname, off in dpll_fields:
            vname = f"dpll{unit}.{fname}"
            all_pins.setdefault(vname, PinDecl(name=vname, bank="dpll", index=base_sel + off, mode="input"))
    for cd in compiled_dplls:
        base_sel = D.LANE_DPLL0_BIT if cd.unit == 0 else D.LANE_DPLL1_BIT
        for fname, off in dpll_fields:
            vname = f"{cd.name}.{fname}"
            all_pins[vname] = PinDecl(name=vname, bank="dpll", index=base_sel + off, mode="input")

    # Ordered hardware-safe extension CSR writes:
    # HW open-drain clamp (v0.4.1 CSR_PIN_OD_MASK) -> Ext1 glitch filter -> Ext2 crossbar ->
    # Ext2 DMA -> Ext3 auto fuzzer -> DPLL -> braavos_pair
    hw_od_mask = compute_hw_od_mask_from_pins(pins)
    ext_csr_writes: List[Tuple[int, int]] = []
    if hw_od_mask != 0:
        ext_csr_writes.append((CSR_PIN_OD_MASK, hw_od_mask & 0xFF))
    if compiled_gf is not None:
        ext_csr_writes.extend(compiled_gf.csr_writes())
    if compiled_events is not None:
        ext_csr_writes.extend(compiled_events.csr_writes())
    for dm in compiled_dmas:
        ext_csr_writes.extend(dm.csr_writes())
    if compiled_fuzzer is not None:
        ext_csr_writes.extend(compiled_fuzzer.csr_writes())
    for dp in compiled_dplls:
        ext_csr_writes.extend(dp.csr_writes())
    if compiled_pair is not None:
        ext_csr_writes.extend(compiled_pair.csr_writes())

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

        lanes = allocate_thread_lanes(tid, td, all_pins, pin_decl_order, trap_clc_mask, source)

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

        counter_map = _allocate_thread_counters(td, source)
        lowerer = _ThreadLowerer(
            tid,
            td,
            lanes,
            all_pins,
            frontend,
            source,
            dpll_name_to_unit=dpll_name_to_unit,
            counter_map=counter_map,
        )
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

        tir = ThreadIR(
            tid=tid,
            decl=td,
            lanes=lanes,
            shift=shift,
            nodes=nodes,
            rate_regions=lowerer.rate_regions,
            trap_label=td.on_trap_label,
            trap_clc_mask=trap_clc_mask,
            total_micro_ops=_count_micro_ops(nodes),
            user_counter_regs=frozenset(counter_map.values()),
            counter_map=counter_map,
        )
        _resolve_staged_sideset_oe(tir, source)
        threads_ir[tid] = tir

    # Output-only uo[0..5] has no external input pad; internal loopback uo_obs_r is only valid
    # when the uo pin is actively driven by a thread in the protocol.
    for tir in threads_ir.values():
        for lane in tir.lanes.input_lanes:
            p = tir.lanes.lane_to_pin[lane]
            if p.bank == "uo" and (8 + p.index) not in used_output_pins:
                raise PinSafetyError(
                    f"thread '{tir.decl.name}': cannot read undriven output-only pin '{p.name}' "
                    f"(uo[{p.index}] has no external input pad)",
                    tir.decl.loc,
                    source,
                )

    unchecked_wait_delay_loops = count_unchecked_wait_delay_loops(ast)

    return ProtocolIR(
        ast=ast,
        pins_by_name=all_pins,
        frontend=frontend,
        crcs=compiled_crcs,
        threads=threads_ir,
        thread_ids=thread_ids,
        dplls=compiled_dplls,
        event_xbar=compiled_events,
        dmas=compiled_dmas,
        glitch_filter=compiled_gf,
        pair_compare=compiled_pair,
        auto_fuzzer=compiled_fuzzer,
        ext_csr_writes=ext_csr_writes,
        hw_od_mask=hw_od_mask,
        unchecked_wait_delay_loops=unchecked_wait_delay_loops,
        source=source,
    )
