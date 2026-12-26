"""
BRAAVOS v0.2 VLIW Protocol Compiler — Pass 2 (TDM Wheel Solver) & Pass 3 (DAG VLIW Bundle Packer).

Pass 2 — Automatic TDM Wheel & Per-Thread Divider Solver:
  Evaluates candidate TDM schedule wheels (`[0,1,2,3]`, `[0,1,2]`, `[0,0,0,0]`, `[0,1,0,2]`)
  against all threads' `at_rate`, `pulse`, `delay`, `oversample`, and `step_rate` timing
  constraints, solving for the `(wheel, per-thread div)` that minimizes timing error and
  satisfies all hard real-time budgets (e.g., auto-selecting `[0,1,2]` for 10BASE-T 10 Mbps
  and WS2812B 800 kHz, and `[0,1,2,3]` for UART/SPI/SWD/I2C).

Pass 3 — Dependence-Graph (DAG) VLIW Bundle Packer:
  Builds explicit per-basic-block dependence DAGs across all 7 hardware VLIW resource slots
  (`TX`, `RX`, `OE`, `SS`, `CRC`, `FLOW`, `DLY`), architectural data hazards (RAW/WAW/WAR),
  hardware combinational forwarding paths, and external-bus causal pin I/O order, then
  greedily packs independent micro-ops into minimal conflict-free 32-bit VLIW bundles.
  Also performs automatic `repeat` lowering (zero-overhead hardware `FLOW_RPT` when
  eligible vs `Y`/`X` register countdown loops when nested, branching, or >8 bundles).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, FrozenSet, List, Optional, Sequence, Set, Tuple, Union

from .errors import ResourceError, SourceLoc
from .frontend import Quantity
from .ir import (
    IRNode,
    LabelNode,
    MicroOp,
    OpBlockNode,
    ProtocolIR,
    RateMarkerNode,
    RepeatNode,
    ThreadIR,
)


# =============================================================================
# VLIW Bundle Representation
# =============================================================================
@dataclass
class VliwBundle:
    """One scheduled 32-bit VLIW instruction bundle across all 7 slots."""

    tx: str = "TX_NOP"
    rx: str = "RX_NOP"
    oe: str = "OE_KEEP"
    ss: str = "SS_NONE"
    crc: str = "CRC_NONE"
    flow: str = "FLOW_NEXT"
    dly: int = 0
    imm: Union[int, str] = 0
    imm_hi: int = 0
    # Compiler metadata
    ops: List[MicroOp] = field(default_factory=list)
    duration: Optional[Quantity] = None          # Pending duration to expand in Pass 4
    is_pure_delay: bool = False                  # True if bundle came from `delay <dur>`
    rate_regions: Tuple[int, ...] = ()           # Active enclosing `at_rate` region IDs
    in_rpt_body: bool = False                    # True if bundle belongs to a hardware FLOW_RPT body
    loc: Optional[SourceLoc] = None

    def is_slot_free(self, slot: str) -> bool:
        if slot == "TX":
            return self.tx == "TX_NOP"
        if slot == "RX":
            return self.rx == "RX_NOP"
        if slot == "OE":
            return self.oe == "OE_KEEP"
        if slot == "SS":
            return self.ss == "SS_NONE"
        if slot == "CRC":
            return self.crc == "CRC_NONE"
        if slot == "FLOW":
            return self.flow == "FLOW_NEXT"
        return False

    def apply_op(self, op: MicroOp) -> None:
        if op.slot == "TX":
            self.tx = op.op
        elif op.slot == "RX":
            self.rx = op.op
        elif op.slot == "OE":
            self.oe = op.op
        elif op.slot == "SS":
            self.ss = op.op
        elif op.slot == "CRC":
            self.crc = op.op
        elif op.slot == "FLOW":
            self.flow = op.op
            self.imm = op.imm
            self.imm_hi = op.imm_hi
        elif op.slot == "DELAY":
            self.is_pure_delay = True
        if op.duration is not None:
            self.duration = op.duration
        if self.loc is None:
            self.loc = op.loc
        self.ops.append(op)

    def active_slot_count(self) -> int:
        c = 0
        if self.tx != "TX_NOP":
            c += 1
        if self.rx != "RX_NOP":
            c += 1
        if self.oe != "OE_KEEP":
            c += 1
        if self.ss != "SS_NONE":
            c += 1
        if self.crc != "CRC_NONE":
            c += 1
        if self.flow != "FLOW_NEXT":
            c += 1
        if self.dly != 0:
            c += 1
        return c

    def is_branch(self) -> bool:
        return self.flow in (
            "FLOW_JMP",
            "FLOW_JNZ_X",
            "FLOW_JNZ_Y",
            "FLOW_JPIN",
            "FLOW_JFLAG",
            "FLOW_HALT",
        )

    def is_wait(self) -> bool:
        return self.flow in ("FLOW_WAIT", "FLOW_PULL_WAIT", "FLOW_WAIT_60")


@dataclass
class ScheduledItem:
    """Flat scheduled item: either a Label, RateMarker, or a VliwBundle."""

    kind: str  # "label", "bundle", "rate_start", "rate_end"
    label: Optional[str] = None
    is_trap: bool = False
    bundle: Optional[VliwBundle] = None
    rate_region_id: Optional[int] = None


# =============================================================================
# Dependence Graph (DAG) Construction & List Scheduling (Pass 3 Core)
# =============================================================================
@dataclass(frozen=True)
class DepEdge:
    src: int
    dst: int
    latency: int  # 0 = same-cycle or later, 1 = strictly later cycle
    reason: str


@dataclass
class DepGraph:
    ops: List[MicroOp]
    edges: List[DepEdge]
    pinned_groups: Dict[int, int]  # op_idx -> leader_idx (must occupy same cycle)


_OE_DISABLE_OPS = frozenset({"OE_L0_HIZ", "OE_L1_HIZ", "OE_DIFF_HIZ", "OE_ALL_HIZ", "TX_IDLE_DIFF"})


def _pin_lanes_in(res_set: FrozenSet[str], prefix: str) -> Set[int]:
    return {int(r[len(prefix):]) for r in res_set if r.startswith(prefix)}


def _is_comb_forwarded(u: MicroOp, v: MicroOp) -> bool:
    """Return True if BRAAVOS v0.2 EX stage forwards `u` to `v` combinationally in 1 cycle."""
    # OE_OP executes before TX_OP and SS_OP in the same EX cycle (rtl lines 394-489)
    if u.slot == "OE" and v.slot in ("TX", "SS"):
        if not (u.writes & v.writes):  # No WAW conflict on PIN_OE
            return True
    # CRC_TX reads pre-shift ex_tsr_bit in same EX cycle as TX_TSR / TX_DIFF_PEEK / TX_DIFF_SHIFT
    if u.slot == "TX" and v.op == "CRC_TX":
        return True
    # CRC_RX taps rx_samp_bit in same EX cycle as RX_SAMP_*
    if u.slot == "RX" and v.op == "CRC_RX":
        return True
    # JFLAG EOF / NOT_EOF evaluates next_eof from RX_SAMP_DIFF combinationally
    if u.op == "RX_SAMP_DIFF" and v.op == "FLOW_JFLAG" and v.imm_hi in (0, 1):
        return True
    # JFLAG ARB evaluates next_arb from RX_ARB_CHK combinationally
    if u.op == "RX_ARB_CHK" and v.op == "FLOW_JFLAG" and v.imm_hi == 2:
        return True
    # JFLAG TSR_HAS evaluates post-shift/autopull/pull next_txc combinationally
    if u.op in ("TX_TSR", "TX_TSR_INV", "TX_DIFF_SHIFT", "TX_PULL") and v.op == "FLOW_JFLAG" and v.imm_hi == 5:
        return True
    return False


def build_dep_graph(ops: List[MicroOp]) -> DepGraph:
    """Construct the exact hardware dependence DAG for a straight-line MicroOp block."""
    n = len(ops)
    uid_to_idx = {op.uid: i for i, op in enumerate(ops)}
    edges: List[DepEdge] = []
    pinned: Dict[int, int] = {}

    for j, vj in enumerate(ops):
        if vj.pin_same_cycle_with is not None and vj.pin_same_cycle_with in uid_to_idx:
            pinned[j] = uid_to_idx[vj.pin_same_cycle_with]

    for i in range(n):
        ui = ops[i]
        for j in range(i + 1, n):
            vj = ops[j]

            # 1. Pinned same-cycle group (e.g. CRC_TX with TX_DIFF_PEEK, CRC_RX with RX_SAMP_*)
            if pinned.get(j) == i:
                edges.append(DepEdge(i, j, 0, "pinned_same_cycle"))
                continue

            # 2. Pure DELAY or explicit duration anchors maintain strict temporal separation
            if ui.slot == "DELAY" or vj.slot == "DELAY":
                edges.append(DepEdge(i, j, 1, "delay_anchor"))
                continue
            if ui.duration is not None or vj.duration is not None:
                edges.append(DepEdge(i, j, 1, "timed_duration"))
                continue

            # 3. Hardware slot conflict (cannot occupy same VLIW slot)
            if ui.slot == vj.slot:
                edges.append(DepEdge(i, j, 1, f"slot_conflict:{ui.slot}"))
                continue

            # 4. Barrier / Wait / Branch ordering
            # Nothing may hoist across an earlier barrier (WAIT / PULL_WAIT / IRQ / HALT)
            if ui.is_barrier or ui.is_branch:
                edges.append(DepEdge(i, j, 1, "after_barrier"))
                continue

            # RTL line 375: FLOW_WAIT suppresses ex_commit while stalled, so pin I/O ops
            # BEFORE a FLOW_WAIT must commit on an earlier cycle (avoid deadlock!).
            if vj.op == "FLOW_WAIT" and (ui.is_pin_out or ui.is_pin_in):
                edges.append(DepEdge(i, j, 1, "io_before_wait"))
                continue

            # 5. Architectural data hazards (RAW / WAW / WAR)
            raw = ui.writes & vj.reads
            waw = ui.writes & vj.writes
            war = ui.reads & vj.writes
            if raw or waw or war:
                if _is_comb_forwarded(ui, vj):
                    edges.append(DepEdge(i, j, 0, "comb_forward"))
                else:
                    kind = "RAW" if raw else ("WAW" if waw else "WAR")
                    res = sorted(raw or waw or war)[0]
                    edges.append(DepEdge(i, j, 1, f"{kind}:{res}"))
                continue

            # 5b. Same-lane pin output (PIN_OUT:k) <-> output-enable (PIN_OE:k) ordering
            ui_out_lanes = _pin_lanes_in(ui.writes, "PIN_OUT:")
            ui_oe_lanes = _pin_lanes_in(ui.writes, "PIN_OE:")
            vj_out_lanes = _pin_lanes_in(vj.writes, "PIN_OUT:")
            vj_oe_lanes = _pin_lanes_in(vj.writes, "PIN_OE:")

            if ui_out_lanes & vj_oe_lanes:
                # Drive/shift on lane k followed by OE change on lane k:
                # - Disabling OE (tristate/release) must wait 1 cycle so driven level appears on the wire.
                # - Enabling OE cannot hoist before earlier drives, but may pack with the immediate drive.
                lat = 1 if vj.op in _OE_DISABLE_OPS else 0
                reason = "pin_out_before_hiz" if lat == 1 else "pin_out_before_oe_drv"
                edges.append(DepEdge(i, j, lat, reason))
                continue
            if ui_oe_lanes & vj_out_lanes:
                # OE change on lane k followed by drive/shift on lane k:
                # - Disabling OE followed by drive must wait 1 cycle so Hi-Z takes effect first.
                # - Enabling OE followed by drive uses hardware OE->TX comb forwarding (lat=0).
                lat = 1 if ui.op in _OE_DISABLE_OPS else 0
                reason = "hiz_before_pin_out" if lat == 1 else "oe_drv_before_pin_out"
                edges.append(DepEdge(i, j, lat, reason))
                continue

            # 6. External-bus causal pin I/O ordering
            if ui.is_pin_out and vj.is_pin_in:
                # Input sample cannot hoist before preceding output edge, CAN pack on that edge
                edges.append(DepEdge(i, j, 0, "io_out_to_in"))
                continue
            if ui.is_pin_in and vj.is_pin_out:
                # Subsequent output edge cannot move into or before earlier sample cycle
                edges.append(DepEdge(i, j, 1, "io_in_to_out"))
                continue

            # 7. Branch / barrier at end of block stays at or after all preceding ops
            if vj.is_branch or vj.is_barrier:
                edges.append(DepEdge(i, j, 0, "end_of_block"))

    return DepGraph(ops=ops, edges=edges, pinned_groups=pinned)


def pack_block_dag(ops: List[MicroOp]) -> Tuple[List[VliwBundle], DepGraph]:
    """Pack a straight-line list of `MicroOp`s into minimal conflict-free `VliwBundle`s using its DAG."""
    if not ops:
        return [], DepGraph(ops=[], edges=[], pinned_groups={})

    dag = build_dep_graph(ops)
    n = len(ops)
    preds: List[List[Tuple[int, int]]] = [[] for _ in range(n)]
    for e in dag.edges:
        preds[e.dst].append((e.src, e.latency))

    cycle_of: List[int] = [0] * n
    bundles: List[VliwBundle] = []

    for j in range(n):
        vj = ops[j]
        # If pinned to an earlier op, schedule in that exact cycle
        if j in dag.pinned_groups:
            leader = dag.pinned_groups[j]
            c = cycle_of[leader]
            if not bundles[c].is_slot_free(vj.slot):
                raise ResourceError(
                    f"unresolvable VLIW slot conflict on {vj.slot} for pinned op {vj.op}",
                    vj.loc,
                )
            cycle_of[j] = c
            bundles[c].apply_op(vj)
            continue

        # Earliest feasible cycle respecting all DAG predecessor edges
        min_c = 0
        for p_idx, lat in preds[j]:
            cand = cycle_of[p_idx] + lat
            if cand > min_c:
                min_c = cand

        # If this op is a pure DELAY or timed op, place in its own fresh cycle
        if vj.slot == "DELAY" or vj.duration is not None:
            c = max(min_c, len(bundles))
            while len(bundles) <= c:
                bundles.append(VliwBundle())
            cycle_of[j] = c
            bundles[c].apply_op(vj)
            continue

        # Greedily find earliest cycle >= min_c with free slot (and not a pure delay/timed bundle)
        c = min_c
        while True:
            while len(bundles) <= c:
                bundles.append(VliwBundle())
            b = bundles[c]
            if not b.is_pure_delay and b.duration is None and b.is_slot_free(vj.slot):
                # Do not pack a non-branch op into a bundle that already has a branch/wait
                if not b.is_branch() and not b.is_wait():
                    break
                if vj.is_branch or vj.is_barrier:
                    break
            c += 1

        cycle_of[j] = c
        bundles[c].apply_op(vj)

    return bundles, dag


# =============================================================================
# Pass 2: Automatic TDM Wheel & Per-Thread Divider Solver
# =============================================================================
@dataclass
class WheelSolution:
    """Solved TDM wheel, per-thread dividers, and thread slot periods."""

    wheel: List[int]
    thread_wheel_period: Dict[int, int]     # tid -> average 60 MHz clocks between consecutive slots (div=0)
    thread_div: Dict[int, int]              # tid -> T_DIV register value
    thread_step_clks: Dict[int, int]        # tid -> nominal 60 MHz clocks per dly=0 instruction
    score_error_ns: float
    rationale: str
    thread_d_min: Dict[int, int] = field(default_factory=dict)
    thread_d_max: Dict[int, int] = field(default_factory=dict)
    thread_wheel_gaps: Dict[int, List[int]] = field(default_factory=dict)


def wheel_gap_stats(wheel: Sequence[int], tid: int) -> Tuple[int, int, List[int]]:
    """Return circular wheel-gap statistics `(d_min, d_max, gaps)` for thread `tid`.

    Given a repeating TDM wheel of length `L` where thread `tid` occurs at sorted slot
    indices `p_0 < p_1 < ... < p_{w-1}`, the circular gaps (including wrap-around from
    the last occurrence back to the first) are:
        g_k = p_{k+1} - p_k          for 0 <= k < w - 1
        g_{w-1} = L - p_{w-1} + p_0  (wrap-around gap)

    `d_min = min(gaps)` governs pipeline branch-flush hazard freedom (`d_min >= 3`),
    while `d_max = max(gaps)` governs worst-case single-step edge latency
    `t_edge_max = d_max * (1 + div) / f_clk` and wheel jitter `(d_max - d_min) / f_clk`.
    """
    wlen = len(wheel)
    if wlen == 0:
        raise ValueError("wheel must be non-empty")
    positions = [i for i, s in enumerate(wheel) if s == tid]
    if not positions:
        raise ValueError(f"thread {tid} does not appear in wheel {list(wheel)}")
    if len(positions) == 1:
        gaps = [wlen]
    else:
        gaps = [
            ((positions[(k + 1) % len(positions)] - positions[k]) % wlen) or wlen
            for k in range(len(positions))
        ]
    return min(gaps), max(gaps), gaps


def _wheel_period_for_tid(wheel: Sequence[int], tid: int) -> Optional[int]:
    """Return nominal integer clock spacing for `tid` in `wheel`, or None if absent."""
    if tid not in wheel:
        return None
    d_min, d_max, gaps = wheel_gap_stats(wheel, tid)
    if d_min == d_max:
        return d_min
    return len(wheel) // len(gaps)


def _thread_oversample_target_hz(
    tir: ThreadIR,
    proto_bitrate_hz: Optional[float],
) -> Optional[float]:
    """Resolve the bit rate target (Hz) for an oversampled thread (L8).

    Prefers explicit per-thread `at_rate` declarations (choosing the tightest / highest
    rate if multiple exist) and falls back to protocol-level `bitrate` when absent or
    when `at_rate` references `bitrate` / `bit_time`.
    """
    explicit_hz: List[float] = []
    for info in tir.rate_regions.values():
        if info.rate_qty.kind not in ("protocol_bitrate", "protocol_bit_time"):
            explicit_hz.append(info.rate_qty.to_hz())
    if explicit_hz:
        return max(explicit_hz)
    return proto_bitrate_hz


def _estimate_cfg_max_bundles(items: List[ScheduledItem]) -> int:
    """Compute worst-case per-path step/bundle count across forward `if/else` diamonds (Pass 2)."""
    merged = _peephole_merge_adjacent(items, div=1, wheel_d=4)
    n = len(merged)
    if n == 0:
        return 0
    lbl_pos: Dict[str, int] = {}
    for idx, it in enumerate(merged):
        if it.kind == "label" and it.label is not None:
            lbl_pos[it.label] = idx

    dp = [0] * (n + 1)
    for i in range(n - 1, -1, -1):
        it = merged[i]
        if it.kind != "bundle" or it.bundle is None:
            dp[i] = dp[i + 1]
            continue
        b = it.bundle
        if b.is_pure_delay and b.duration is not None and b.duration.kind in ("ticks", "slots"):
            w = max(1, int(round(b.duration.value)))
        else:
            w = 1
        if b.flow == "FLOW_JMP":
            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                dp[i] = w + dp[lbl_pos[b.imm]]
            else:
                dp[i] = w
        elif b.flow == "FLOW_HALT":
            dp[i] = w
        elif b.flow in ("FLOW_JPIN", "FLOW_JFLAG", "FLOW_JNZ_X", "FLOW_JNZ_Y"):
            fall = w + dp[i + 1]
            if isinstance(b.imm, str) and b.imm in lbl_pos and lbl_pos[b.imm] > i:
                taken = w + dp[lbl_pos[b.imm]]
                dp[i] = max(fall, taken)
            else:
                dp[i] = max(fall, w)
        else:
            dp[i] = w + dp[i + 1]
    return dp[0]


def _collect_rate_and_duration_constraints(
    tir: ThreadIR,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
) -> Tuple[List[Tuple[float, int, bool]], List[float]]:
    """Estimate (target_period_clks, min_bundles, has_sub_durations) for `at_rate` regions and explicit ns durations."""
    rate_reqs: List[Tuple[float, int, bool]] = []
    explicit_dur_ns: List[float] = []

    def _scan_nodes(
        nodes: List[IRNode],
        active_rate: Optional[int],
        rate_items: Dict[int, List[ScheduledItem]],
        rate_has_dur: Dict[int, bool],
    ) -> None:
        cur_r = active_rate
        for nd in nodes:
            if isinstance(nd, RateMarkerNode):
                if nd.is_start:
                    cur_r = nd.region_id
                    rate_items.setdefault(cur_r, [])
                    rate_has_dur.setdefault(cur_r, False)
                else:
                    cur_r = None
            elif isinstance(nd, LabelNode):
                if cur_r is not None:
                    rate_items[cur_r].append(ScheduledItem("label", label=nd.name, is_trap=nd.is_trap))
            elif isinstance(nd, OpBlockNode):
                packed, _ = pack_block_dag(nd.ops)
                for op in nd.ops:
                    if op.duration is not None and op.duration.kind == "time":
                        explicit_dur_ns.append(op.duration.to_ns())
                        if cur_r is not None:
                            rate_has_dur[cur_r] = True
                if cur_r is not None:
                    for b in packed:
                        rate_items[cur_r].append(ScheduledItem("bundle", bundle=b))
            elif isinstance(nd, RepeatNode):
                _scan_nodes(nd.body, cur_r, rate_items, rate_has_dur)

    ri: Dict[int, List[ScheduledItem]] = {}
    rhd: Dict[int, bool] = {}
    _scan_nodes(tir.nodes, None, ri, rhd)

    for rid, info in tir.rate_regions.items():
        if info.rate_qty.kind == "protocol_bitrate":
            if proto_bitrate_hz is None:
                continue
            target_hz = proto_bitrate_hz
        elif info.rate_qty.kind == "protocol_bit_time":
            if proto_bitrate_hz is None:
                continue
            target_hz = proto_bitrate_hz
        else:
            target_hz = info.rate_qty.to_hz()
        target_clks = clock_hz / target_hz
        min_b = max(1, _estimate_cfg_max_bundles(ri.get(rid, [])))
        rate_reqs.append((target_clks, min_b, rhd.get(rid, False)))

    return rate_reqs, explicit_dur_ns


def solve_tdm_wheel(
    pir: ProtocolIR,
    wheel_override: Optional[List[int]] = None,
) -> WheelSolution:
    """Automatically solve for optimal TDM schedule wheel and per-thread `T_DIV`."""
    clock_hz = pir.ast.clock_hz
    proto_bitrate = pir.ast.bitrate_hz
    active_tids = sorted(pir.threads.keys())
    n_threads = len(active_tids)

    if wheel_override is not None:
        candidates: List[Tuple[List[int], int]] = [(list(wheel_override), 0)]
    else:
        # Candidate zero-bubble wheels (d >= 3) + 60 MHz Turbo [0,0,0,0] if single-thread needs it
        candidates = []  # (wheel, preference_penalty)
        candidates.append(([0, 1, 2, 3], 0))          # Standard 4-slot wheel (d=4, 15 MHz/thread)
        if n_threads <= 3:
            candidates.append(([0, 1, 2], 1))         # 3-slot wheel (d=3, 20 MHz/thread -> 10BASE-T, WS2812B)
        if n_threads <= 3:
            candidates.append(([0, 1, 0, 2], 2))      # Asymmetric 30/15/15 MHz wheel
        if n_threads == 1:
            candidates.append(([0, 0, 0, 0], 5))      # Single-thread 60 MHz Turbo (only if d=3/4 infeasible)

    # Pre-collect timing requirements per thread
    t_reqs: Dict[int, Tuple[List[Tuple[float, int, bool]], List[float]]] = {}
    for tid, tir in pir.threads.items():
        t_reqs[tid] = _collect_rate_and_duration_constraints(tir, clock_hz, proto_bitrate)

    best: Optional[Tuple[Tuple[int, float, int], WheelSolution]] = None

    for wheel, pref_pen in candidates:
        periods: Dict[int, int] = {}
        d_mins: Dict[int, int] = {}
        d_maxs: Dict[int, int] = {}
        wheel_gaps: Dict[int, List[int]] = {}
        valid_wheel = True
        for tid in active_tids:
            if tid not in wheel:
                valid_wheel = False
                break
            d_min, d_max, gaps = wheel_gap_stats(wheel, tid)
            d_mins[tid] = d_min
            d_maxs[tid] = d_max
            wheel_gaps[tid] = gaps
            periods[tid] = d_min if d_min == d_max else max(1, len(wheel) // len(gaps))
        if not valid_wheel:
            continue

        divs: Dict[int, int] = {}
        step_clks: Dict[int, int] = {}
        infeasible = 0
        total_err_ns = 0.0

        # Pass A: solve oversampled and explicit step_rate threads first (L8: per-thread at_rate target)
        matched_bit_clks_by_hz: List[Tuple[float, int]] = []
        for tid in active_tids:
            tir = pir.threads[tid]
            d = periods[tid]
            d_min = d_mins[tid]
            if tir.decl.div is not None:
                divs[tid] = tir.decl.div
            elif tir.decl.step_rate is not None:
                target_step = clock_hz / tir.decl.step_rate.to_hz()
                divs[tid] = max(0, int(round(target_step / d)) - 1)
            elif tir.decl.oversample is not None:
                os_hz = _thread_oversample_target_hz(tir, proto_bitrate)
                if os_hz is not None:
                    M = tir.decl.oversample
                    # On d_min < 3 with div > 0, oversampled repeat pad+loop has (M - 2) taken branches/bit (L6)
                    os_branch_extra = (M - 2) * d if (d_min < 3 and M >= 4) else 0
                    target_step = max(float(d), (clock_hz / os_hz - os_branch_extra) / M)
                    divs[tid] = max(0, int(round(target_step / d)) - 1)
                    if divs[tid] == 0 and d_min < 3:
                        # Recompute without div>0 stall if div==0
                        target_step0 = clock_hz / (os_hz * M)
                        divs[tid] = max(0, int(round(target_step0 / d)) - 1)
                    eff_bit_clks = d * (divs[tid] + 1) * M + (os_branch_extra if divs[tid] > 0 else 0)
                    matched_bit_clks_by_hz.append((os_hz, eff_bit_clks))

        # Pass B: solve remaining threads from `at_rate` / explicit durations
        for tid in active_tids:
            tir = pir.threads[tid]
            d = periods[tid]
            d_min = d_mins[tid]
            d_max = d_maxs[tid]
            rate_reqs, exp_durs = t_reqs[tid]

            if tid not in divs:
                if exp_durs:
                    # Explicit sub-bit pulse durations in ns (e.g. WS2812B 400/400/450 ns):
                    # Choose div=0 so hardware dly has finest slot resolution (d clocks)
                    divs[tid] = 0
                elif rate_reqs:
                    # Pick tightest `at_rate` requirement
                    target_clks, min_b, _ = min(rate_reqs, key=lambda x: x[0] / max(1, x[1]))
                    # Match an oversampled peer thread sharing the same bit rate when possible
                    matched_div: Optional[int] = None
                    if min_b == 1:
                        for os_hz, mbc in matched_bit_clks_by_hz:
                            if abs(target_clks - (clock_hz / os_hz)) < 1e-3 and mbc % d == 0:
                                matched_div = max(0, (mbc // d) - 1)
                                break
                    if matched_div is not None:
                        divs[tid] = matched_div
                    else:
                        per_bundle = target_clks / max(1, min_b)
                        divs[tid] = max(0, int(round(per_bundle / d)) - 1)
                else:
                    divs[tid] = 0

            sc = d * (divs[tid] + 1)
            step_clks[tid] = sc

            # Score explicit step_rate accuracy (ensures 20 MHz step_rate prefers d=3 over d=4)
            if tir.decl.step_rate is not None:
                target_step = clock_hz / tir.decl.step_rate.to_hz()
                if sc > target_step * 1.05 + 1e-6:
                    infeasible += 1
                total_err_ns += abs(sc - target_step) * (1e9 / clock_hz)

            # Score timing accuracy & feasibility on this wheel (including d_min flush and d_max edge bound)
            for target_clks, min_b, has_sub_dur in rate_reqs:
                edge_max_clks = d_max * (divs[tid] + 1)
                if divs[tid] == 0 and edge_max_clks > target_clks + 1e-6:
                    infeasible += 1
                elif divs[tid] > 0 and edge_max_clks > target_clks * 1.02 + 1e-6:
                    infeasible += 1

                if has_sub_dur and divs[tid] == 0:
                    # Bit period quantized to wheel slots `d`; fast wheels (d_min < 3) flush on every dly!=0
                    if d_min < 3:
                        infeasible += 1
                    q_clks = round(target_clks / d) * d
                    err_clks = abs(q_clks - target_clks)
                    if min_b * d > target_clks + 1e-6 or q_clks > target_clks + 1e-6:
                        infeasible += 1
                    total_err_ns += err_clks * (1e9 / clock_hz)
                elif tir.decl.oversample is not None:
                    M = tir.decl.oversample
                    os_branch_extra = (M - 2) * d if (d_min < 3 and divs[tid] > 0 and M >= 4) else 0
                    actual_bit_clks = sc * M + os_branch_extra
                    err_clks = abs(actual_bit_clks - target_clks)
                    if (
                        min_b * sc > actual_bit_clks + 1e-6
                        or (divs[tid] == 0 and actual_bit_clks > target_clks + 1e-6)
                        or (actual_bit_clks > target_clks * 1.02 + 1e-6)
                    ):
                        infeasible += 1
                    total_err_ns += err_clks * (1e9 / clock_hz)
                else:
                    if d_min < 3:
                        if divs[tid] == 0:
                            branch_pen = (((3 - d_min) + d_min - 1) // d_min) * d
                        else:
                            branch_pen = d
                    else:
                        branch_pen = 0
                    actual_clks = min_b * sc + branch_pen
                    # Allow small baud rounding (<= 2%) on div>0, reject hard budget overshoot
                    if (divs[tid] == 0 and actual_clks > target_clks + 1e-6) or (
                        actual_clks > target_clks * 1.02 + 1e-6
                    ):
                        infeasible += 1
                    err_clks = abs(actual_clks - target_clks)
                    total_err_ns += err_clks * (1e9 / clock_hz)

            for dur_ns in exp_durs:
                dur_clks = dur_ns * clock_hz / 1e9
                slot_q = d if divs[tid] == 0 else sc
                q_clks = max(slot_q, round(dur_clks / slot_q) * slot_q)
                total_err_ns += abs(q_clks - dur_clks) * (1e9 / clock_hz)

        # Quantize error to 1e-6 ns so floating-point noise doesn't break tie-breakers
        key = (infeasible, round(total_err_ns, 6), pref_pen)
        rationale = (
            f"wheel={wheel} selected (infeasible={infeasible}, "
            f"total_timing_err={total_err_ns:.2f} ns, divs={divs}, "
            f"d_min={d_mins}, d_max={d_maxs})"
        )
        sol = WheelSolution(
            wheel=wheel,
            thread_wheel_period=periods,
            thread_div=divs,
            thread_step_clks=step_clks,
            score_error_ns=total_err_ns,
            rationale=rationale,
            thread_d_min=d_mins,
            thread_d_max=d_maxs,
            thread_wheel_gaps=wheel_gaps,
        )
        if best is None or key < best[0]:
            best = (key, sol)

    if best is None:
        raise ResourceError(
            f"wheel override {wheel_override} does not schedule all active threads {active_tids}",
            pir.ast.loc,
            pir.source,
        )
    return best[1]


# =============================================================================
# Duration & Delay Lowering Helper (Exact Hardware Slot/Loop Math)
# =============================================================================
def _resolve_duration_clks(
    qty: Quantity,
    clock_hz: float,
    wheel_d: int,
    step_clks: int,
    bit_clks: Optional[float],
) -> float:
    k = qty.kind
    if k == "time":
        return qty.to_ns() * clock_hz / 1e9
    if k == "cycles":
        return qty.value
    if k == "slots":
        return qty.value * wheel_d
    if k == "ticks":
        return qty.value * step_clks
    if k == "bits":
        if bit_clks is None:
            raise ResourceError("cannot resolve 'bits' duration without protocol bitrate", qty.loc)
        return qty.value * bit_clks
    raise ResourceError(f"unsupported duration unit {qty.unit!r}", qty.loc)


def _make_counter_delay(
    total_steps: int,
    reg: str,
    lbl_gen,
    hold_tx: str = "TX_NOP",
    hold_ss: str = "SS_NONE",
    dly_per_iter: int = 0,
    loc: Optional[SourceLoc] = None,
) -> List[ScheduledItem]:
    """Emit an exact `total_steps` countdown loop using register X or Y (`set_reg`, `L: jnz_reg L`)."""
    assert total_steps >= 2
    set_op = "FLOW_SET_X" if reg == "X" else "FLOW_SET_Y"
    jnz_op = "FLOW_JNZ_X" if reg == "X" else "FLOW_JNZ_Y"
    items: List[ScheduledItem] = []

    rem = total_steps
    while rem > 0:
        if rem == 1:
            items.append(ScheduledItem("bundle", bundle=VliwBundle(tx=hold_tx, ss=hold_ss, dly=dly_per_iter, loc=loc)))
            rem = 0
        else:
            chunk = min(rem, 1025)  # imm 0..1023 -> 2..1025 steps!
            lbl = lbl_gen("dly")
            items.append(
                ScheduledItem(
                    "bundle",
                    bundle=VliwBundle(tx=hold_tx, ss=hold_ss, flow=set_op, imm=chunk - 2, dly=dly_per_iter, loc=loc),
                )
            )
            items.append(ScheduledItem("label", label=lbl))
            items.append(
                ScheduledItem(
                    "bundle",
                    bundle=VliwBundle(tx=hold_tx, ss=hold_ss, flow=jnz_op, imm=lbl, dly=dly_per_iter, loc=loc),
                )
            )
            rem -= chunk
    return items


def _expand_timed_bundle(
    b: VliwBundle,
    prev_bundle: Optional[VliwBundle],
    clock_hz: float,
    wheel_d: int,
    div: int,
    bit_clks: Optional[float],
    free_regs: List[str],
    lbl_gen,
) -> Tuple[List[ScheduledItem], bool]:
    """Expand a `DELAY` or timed `pulse`/`shift_out ... for dur` bundle into exact hardware bundles.

    Returns `(emitted_items, folded_into_prev)`.
    """
    assert b.duration is not None
    step_clks = wheel_d * (1 + div)
    target_clks = _resolve_duration_clks(b.duration, clock_hz, wheel_d, step_clks, bit_clks)

    # Pure `delay <dur>`
    if b.is_pure_delay:
        if div == 0:
            slots = max(0, int(round(target_clks / wheel_d)))
            if slots == 0:
                return [], False
            # Fold into preceding bundle's `dly` field if 1..7 slots and safe!
            if (
                prev_bundle is not None
                and prev_bundle.dly + slots <= 7
                and not prev_bundle.is_branch()
                and not prev_bundle.is_wait()
            ):
                prev_bundle.dly += slots
                return [], True
            if slots <= 24:
                out: List[ScheduledItem] = []
                rem = slots
                while rem > 0:
                    take = min(rem, 8)
                    out.append(
                        ScheduledItem("bundle", bundle=VliwBundle(dly=take - 1, is_pure_delay=True, loc=b.loc))
                    )
                    rem -= take
                return out, False
            # Large delay on div=0: 8-slot (`dly=7`) countdown loop + remainder
            reg = free_regs[0] if free_regs else "X"
            iters = slots // 8
            rem = slots % 8
            out = _make_counter_delay(iters, reg, lbl_gen, dly_per_iter=7, loc=b.loc)
            if rem > 0:
                out.append(
                    ScheduledItem("bundle", bundle=VliwBundle(dly=rem - 1, is_pure_delay=True, loc=b.loc))
                )
            return out, False
        else:
            steps = max(0, int(round(target_clks / step_clks)))
            if steps == 0:
                return [], False
            if steps <= 2:
                return [
                    ScheduledItem("bundle", bundle=VliwBundle(is_pure_delay=True, loc=b.loc))
                    for _ in range(steps)
                ], False
            if not free_regs:
                raise ResourceError("no free counter register (X/Y) available for long delay", b.loc)
            return _make_counter_delay(steps, free_regs[0], lbl_gen, dly_per_iter=0, loc=b.loc), False

    # Timed `pulse <pin>=<val> for <dur>` or `shift_out <pin> for <dur>`
    is_shift = b.tx in ("TX_TSR", "TX_TSR_INV", "TX_DIFF_SHIFT")
    hold_tx = "TX_NOP" if is_shift else b.tx
    hold_ss = b.ss

    if div == 0:
        slots = max(1, int(round(target_clks / wheel_d)))
        if slots <= 8:
            nb = VliwBundle(
                tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc,
                flow=b.flow, dly=slots - 1, imm=b.imm, imm_hi=b.imm_hi,
                ops=list(b.ops), loc=b.loc,
            )
            return [ScheduledItem("bundle", bundle=nb)], False
        if slots <= 24:
            out = [
                ScheduledItem(
                    "bundle",
                    bundle=VliwBundle(
                        tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc,
                        flow=b.flow, dly=7, imm=b.imm, imm_hi=b.imm_hi,
                        ops=list(b.ops), loc=b.loc,
                    ),
                )
            ]
            rem = slots - 8
            while rem > 0:
                take = min(rem, 8)
                out.append(ScheduledItem("bundle", bundle=VliwBundle(tx=hold_tx, ss=hold_ss, dly=take - 1, loc=b.loc)))
                rem -= take
            return out, False
        # Large timed pulse (> 24 slots, e.g. WS2812B 55.2 us reset): 8-slot loop!
        if not free_regs:
            raise ResourceError("no free counter register (X/Y) available for long pulse", b.loc)
        reg = free_regs[0]
        if is_shift:
            # Shift once (8 slots), then hold remainder
            out = [ScheduledItem("bundle", bundle=VliwBundle(tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc, dly=7, ops=list(b.ops), loc=b.loc))]
            rem_slots = slots - 8
            iters = rem_slots // 8
            rem = rem_slots % 8
            if iters >= 2:
                out.extend(_make_counter_delay(iters, reg, lbl_gen, dly_per_iter=7, loc=b.loc))
            elif iters == 1:
                out.append(ScheduledItem("bundle", bundle=VliwBundle(dly=7, loc=b.loc)))
            if rem > 0:
                out.append(ScheduledItem("bundle", bundle=VliwBundle(dly=rem - 1, loc=b.loc)))
            return out, False
        iters = slots // 8
        rem = slots % 8
        out = _make_counter_delay(iters, reg, lbl_gen, hold_tx=hold_tx, hold_ss=hold_ss, dly_per_iter=7, loc=b.loc)
        if rem > 0:
            out.append(ScheduledItem("bundle", bundle=VliwBundle(tx=hold_tx, ss=hold_ss, dly=rem - 1, loc=b.loc)))
        return out, False
    else:
        steps = max(1, int(round(target_clks / step_clks)))
        if steps == 1:
            nb = VliwBundle(
                tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc,
                flow=b.flow, dly=0, imm=b.imm, imm_hi=b.imm_hi,
                ops=list(b.ops), loc=b.loc,
            )
            return [ScheduledItem("bundle", bundle=nb)], False
        if not free_regs:
            raise ResourceError("no free counter register (X/Y) available for long pulse", b.loc)
        reg = free_regs[0]
        if is_shift:
            out = [ScheduledItem("bundle", bundle=VliwBundle(tx=b.tx, rx=b.rx, oe=b.oe, ss=b.ss, crc=b.crc, ops=list(b.ops), loc=b.loc))]
            if steps - 1 >= 2:
                out.extend(_make_counter_delay(steps - 1, reg, lbl_gen, loc=b.loc))
            elif steps - 1 == 1:
                out.append(ScheduledItem("bundle", bundle=VliwBundle(loc=b.loc)))
            return out, False
        return _make_counter_delay(steps, reg, lbl_gen, hold_tx=hold_tx, hold_ss=hold_ss, loc=b.loc), False


# =============================================================================
# Pass 3: Full Thread Scheduler (DAG Packing + Repeat Lowering + Peephole Merge)
# =============================================================================
@dataclass
class ScheduledThread:
    """Result of Pass 3 scheduling for one hardware thread."""

    tid: int
    items: List[ScheduledItem]
    div: int
    wheel_period: int
    step_clks: int
    micro_ops_in: int
    bundles_before_peephole: int
    bundles_out: int
    rpt_loops_used: int
    reg_loops_used: int
    dag_edges_total: int
    wheel: List[int] = field(default_factory=list)
    d_min: int = 0
    d_max: int = 0
    wheel_gaps: List[int] = field(default_factory=list)

    def __post_init__(self) -> None:
        if self.wheel and self.tid in self.wheel:
            dm, dx, gaps = wheel_gap_stats(self.wheel, self.tid)
            if self.d_min <= 0:
                self.d_min = dm
            if self.d_max <= 0:
                self.d_max = dx
            if not self.wheel_gaps:
                self.wheel_gaps = gaps
        else:
            if self.d_min <= 0:
                self.d_min = self.wheel_period
            if self.d_max <= 0:
                self.d_max = self.wheel_period
            if not self.wheel_gaps:
                self.wheel_gaps = [self.wheel_period]


def _items_have_branch_or_rpt(items: List[ScheduledItem]) -> bool:
    for it in items:
        if it.kind == "bundle" and it.bundle is not None:
            if it.bundle.is_branch() or it.bundle.flow == "FLOW_RPT":
                return True
    return False


def _items_bundle_count(items: List[ScheduledItem]) -> int:
    return sum(1 for it in items if it.kind == "bundle")


def _is_pure_trailing_branch(branch_b: VliwBundle) -> bool:
    """Return True if `branch_b` is a single-slot pure-flow branch/halt with no other active slots."""
    if branch_b.dly != 0:
        return False
    if (
        branch_b.tx != "TX_NOP"
        or branch_b.rx != "RX_NOP"
        or branch_b.oe != "OE_KEEP"
        or branch_b.ss != "SS_NONE"
        or branch_b.crc != "CRC_NONE"
    ):
        return False
    return branch_b.flow in ("FLOW_JFLAG", "FLOW_JMP", "FLOW_JNZ_X", "FLOW_JNZ_Y", "FLOW_HALT")


def _has_merge_hazard(prev_b: VliwBundle, branch_b: VliwBundle) -> bool:
    """Return True if packing `branch_b` into `prev_b` would violate a non-forwarded data or barrier hazard."""
    # Explicit hardware check for JF_TX_EMPTY(3) / JF_TX_NEMPTY(4): reads pre-pop ex_txf_emp!
    if branch_b.flow == "FLOW_JFLAG" and branch_b.imm_hi in (3, 4):
        if prev_b.tx in ("TX_PULL", "TX_TSR", "TX_TSR_INV", "TX_DIFF_SHIFT"):
            return True
    for u in prev_b.ops:
        if u.is_barrier or u.is_branch:
            return True
        for v in branch_b.ops:
            if v.op == "FLOW_WAIT" and (u.is_pin_out or u.is_pin_in):
                return True
            raw = u.writes & v.reads
            waw = u.writes & v.writes
            war = u.reads & v.writes
            if (raw or waw or war) and not _is_comb_forwarded(u, v):
                return True
    return False


def _can_merge_trailing_branch(prev_b: VliwBundle, branch_b: VliwBundle) -> bool:
    """Check if a 1-slot trailing bundle (`tx=C0 dly=0`) can pack safely with an adjacent branch."""
    if prev_b.in_rpt_body or branch_b.in_rpt_body:
        return False
    if prev_b.dly != 0 or branch_b.dly != 0:
        return False
    if prev_b.flow != "FLOW_NEXT":
        return False
    if not _is_pure_trailing_branch(branch_b):
        return False
    if _has_merge_hazard(prev_b, branch_b):
        return False
    return True


def _peephole_merge_adjacent(
    items: List[ScheduledItem],
    div: int = 0,
    wheel_d: int = 4,
) -> List[ScheduledItem]:
    """Merge safe adjacent bundles created across duration/repeat boundaries (e.g. `tx=C0` + `jflag TSR_HAS`).

    Never mutates or merges bundles belonging to a hardware `FLOW_RPT` body (which would
    corrupt `t_rpt_end` or inject post-loop control flow inside the loop body).
    """
    out: List[ScheduledItem] = []
    i = 0
    n = len(items)
    rpt_remaining = 0

    while i < n:
        cur = items[i]
        if cur.kind == "bundle" and cur.bundle is not None:
            inside_rpt = (rpt_remaining > 0) or cur.bundle.in_rpt_body
            if rpt_remaining > 0:
                rpt_remaining -= 1
            if cur.bundle.flow == "FLOW_RPT" and isinstance(cur.bundle.imm, int):
                rpt_remaining = ((cur.bundle.imm >> 7) & 0x7) + 1

            if not inside_rpt and i + 1 < n:
                nxt = items[i + 1]
                if nxt.kind == "bundle" and nxt.bundle is not None and not nxt.bundle.in_rpt_body:
                    if _can_merge_trailing_branch(cur.bundle, nxt.bundle):
                        cur.bundle.flow = nxt.bundle.flow
                        cur.bundle.imm = nxt.bundle.imm
                        cur.bundle.imm_hi = nxt.bundle.imm_hi
                        cur.bundle.ops.extend(nxt.bundle.ops)
                        out.append(cur)
                        i += 2
                        continue
                    # On zero-bubble div==0 wheels, a trailing pure-flow branch immediately
                    # after a held timed-pulse `dly>=1` bundle can execute during the final held slot,
                    # preserving exact pulse/bit timing without stealing ticks from explicit `delay` ops.
                    is_timed_pulse = (
                        not cur.bundle.is_pure_delay
                        and any(op.duration is not None for op in cur.bundle.ops)
                    )
                    if (
                        div == 0
                        and wheel_d >= 3
                        and cur.bundle.flow == "FLOW_NEXT"
                        and cur.bundle.dly >= 1
                        and is_timed_pulse
                        and _is_pure_trailing_branch(nxt.bundle)
                    ):
                        cur.bundle.dly -= 1
                        out.append(cur)
                        out.append(nxt)
                        i += 2
                        continue
        out.append(cur)
        i += 1
    return out


def schedule_thread(
    tir: ThreadIR,
    wheel_sol: WheelSolution,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
) -> ScheduledThread:
    """Run Pass 3 (DAG VLIW packing + duration expansion + automatic `RPT` vs `X`/`Y` repeat lowering)."""
    tid = tir.tid
    wheel_d = wheel_sol.thread_wheel_period[tid]
    d_min = wheel_sol.thread_d_min.get(tid, wheel_d)
    d_max = wheel_sol.thread_d_max.get(tid, wheel_d)
    wheel_gaps = list(wheel_sol.thread_wheel_gaps.get(tid, [wheel_d]))
    div = wheel_sol.thread_div[tid]
    step_clks = wheel_sol.thread_step_clks[tid]

    # Exact bit period in clocks (matched to oversample if present, L8 per-thread at_rate aware)
    os_target_hz: Optional[float] = None
    bit_clks: Optional[float] = None
    if tir.decl.oversample is not None:
        os_target_hz = _thread_oversample_target_hz(tir, proto_bitrate_hz)
        bit_clks = float(step_clks * tir.decl.oversample)
    elif proto_bitrate_hz is not None:
        bit_clks = clock_hz / proto_bitrate_hz

    def _rate_target_clks(rqty: Quantity) -> float:
        if rqty.kind in ("protocol_bitrate", "protocol_bit_time") and bit_clks is not None:
            return bit_clks
        hz = rqty.to_hz()
        if (
            tir.decl.oversample is not None
            and bit_clks is not None
            and os_target_hz is not None
            and abs(hz - os_target_hz) / max(1.0, os_target_hz) < 1e-6
        ):
            return bit_clks
        return clock_hz / hz

    lbl_counter = [0]

    def lbl_gen(prefix: str) -> str:
        lbl_counter[0] += 1
        return f"__t{tid}_{prefix}_{lbl_counter[0]}"

    stats = {"rpt": 0, "reg": 0, "edges": 0}

    def _get_last_bundle(items: List[ScheduledItem]) -> Optional[VliwBundle]:
        for it in reversed(items):
            if it.kind == "bundle":
                if it.bundle is not None and it.bundle.in_rpt_body:
                    return None
                return it.bundle
            if it.kind == "label":
                return None
        return None

    def _schedule_nodes(nodes: List[IRNode], live_regs: Set[str], in_rpt_ancestor: bool) -> List[ScheduledItem]:
        out: List[ScheduledItem] = []

        for nd in nodes:
            if isinstance(nd, LabelNode):
                out.append(ScheduledItem("label", label=nd.name, is_trap=nd.is_trap))

            elif isinstance(nd, RateMarkerNode):
                out.append(
                    ScheduledItem(
                        "rate_start" if nd.is_start else "rate_end",
                        rate_region_id=nd.region_id,
                    )
                )

            elif isinstance(nd, OpBlockNode):
                packed, dag = pack_block_dag(nd.ops)
                stats["edges"] += len(dag.edges)
                free_regs = [r for r in ("X", "Y") if r not in live_regs]

                for b in packed:
                    if b.duration is not None:
                        prev_b = _get_last_bundle(out)
                        expanded, folded = _expand_timed_bundle(
                            b, prev_b, clock_hz, wheel_d, div, bit_clks, free_regs, lbl_gen
                        )
                        if not folded:
                            out.extend(expanded)
                    else:
                        out.append(ScheduledItem("bundle", bundle=b))

            elif isinstance(nd, RepeatNode):
                # Check if inner body requires a rate-padding loop (e.g. uart_rx `at_rate` with div > 0)
                needs_rate_pad_loop = False
                rate_pad_steps = 0
                if nd.rate_region_id is not None:
                    rinfo = tir.rate_regions[nd.rate_region_id]
                    target_clks = _rate_target_clks(rinfo.rate_qty)
                    # Check dry-run body size (without polluting stats)
                    saved_stats = dict(stats)
                    dry_body = _schedule_nodes(nd.body, live_regs | {"Y"}, in_rpt_ancestor=False)
                    stats.update(saved_stats)
                    dry_b = _items_bundle_count(dry_body)
                    if div > 0 and target_clks > dry_b * step_clks + 0.5 * step_clks:
                        target_steps = int(round(target_clks / step_clks))
                        if target_steps - dry_b >= 3:
                            needs_rate_pad_loop = True
                            rate_pad_steps = target_steps

                # Try scheduling body as zero-overhead RPT first if eligible
                can_try_rpt = (
                    (not in_rpt_ancestor)
                    and (not needs_rate_pad_loop)
                    and (1 <= nd.count <= 127)
                )

                body_items: List[ScheduledItem] = []
                use_rpt = False
                if can_try_rpt:
                    saved_stats = dict(stats)
                    cand_body = _schedule_nodes(nd.body, live_regs, in_rpt_ancestor=True)
                    cand_body = _peephole_merge_adjacent(cand_body, div=div, wheel_d=wheel_d)
                    b_cnt = _items_bundle_count(cand_body)
                    if 1 <= b_cnt <= 8 and not _items_have_branch_or_rpt(cand_body):
                        # Also check if div == 0 rate padding fits inside <=8 branch-free bundles
                        rpt_pad_fits = True
                        if nd.rate_region_id is not None and div == 0:
                            rinfo = tir.rate_regions[nd.rate_region_id]
                            t_clks = _rate_target_clks(rinfo.rate_qty)
                            cur_slots = sum(1 + it.bundle.dly for it in cand_body if it.kind == "bundle" and it.bundle)
                            tgt_slots = int(math.floor(t_clks / wheel_d + 1e-9))
                            rem_slots = tgt_slots - cur_slots
                            if rem_slots > 0:
                                # Try absorbing into `dly` + up to (8 - b_cnt) nop bundles
                                last_b = _get_last_bundle(cand_body)
                                if last_b is not None and not last_b.is_branch() and not last_b.is_wait():
                                    add = min(rem_slots, 7 - last_b.dly)
                                    last_b.dly += add
                                    rem_slots -= add
                                extra_nops = (rem_slots + 7) // 8 if rem_slots > 0 else 0
                                if b_cnt + extra_nops <= 8:
                                    # Insert nops BEFORE rate_end marker
                                    insert_pos = len(cand_body)
                                    for k in range(len(cand_body) - 1, -1, -1):
                                        if cand_body[k].kind == "rate_end":
                                            insert_pos = k
                                            break
                                    while rem_slots > 0:
                                        take = min(rem_slots, 8)
                                        cand_body.insert(insert_pos, ScheduledItem("bundle", bundle=VliwBundle(dly=take - 1, loc=nd.loc)))
                                        insert_pos += 1
                                        rem_slots -= take
                                    b_cnt = _items_bundle_count(cand_body)
                                else:
                                    # Padding does not fit in 8-word FLOW_RPT body: fall back to X/Y counter loop
                                    rpt_pad_fits = False
                        if rpt_pad_fits and 1 <= b_cnt <= 8 and not _items_have_branch_or_rpt(cand_body):
                            use_rpt = True
                            body_items = cand_body
                    if not use_rpt:
                        stats.update(saved_stats)

                if use_rpt:
                    b_cnt = _items_bundle_count(body_items)
                    for bit in body_items:
                        if bit.kind == "bundle" and bit.bundle is not None:
                            bit.bundle.in_rpt_body = True
                    rpt_imm = (((b_cnt - 1) & 0x7) << 7) | (nd.count & 0x7F)
                    # Pack FLOW_RPT into preceding bundle if its FLOW slot is free & dly == 0
                    prev_b = _get_last_bundle(out)
                    if prev_b is not None and prev_b.flow == "FLOW_NEXT" and prev_b.dly == 0 and not prev_b.is_pure_delay:
                        prev_b.flow = "FLOW_RPT"
                        prev_b.imm = rpt_imm
                        prev_b.imm_hi = 0
                    else:
                        out.append(ScheduledItem("bundle", bundle=VliwBundle(flow="FLOW_RPT", imm=rpt_imm, loc=nd.loc)))
                    out.extend(body_items)
                    stats["rpt"] += 1
                else:
                    # Allocate Y (preferred for outer loops) or X (inner)
                    free_for_loop = [r for r in ("Y", "X") if r not in live_regs]
                    if not free_for_loop:
                        raise ResourceError(
                            f"thread '{tir.decl.name}': nested loops exhausted both hardware counter registers (X and Y)",
                            nd.loc,
                        )
                    reg = free_for_loop[0]
                    if nd.count > 1024:
                        raise ResourceError(
                            f"repeat count {nd.count} exceeds 10-bit loop counter limit (1024)",
                            nd.loc,
                        )
                    set_op = "FLOW_SET_Y" if reg == "Y" else "FLOW_SET_X"
                    jnz_op = "FLOW_JNZ_Y" if reg == "Y" else "FLOW_JNZ_X"

                    loop_lbl = lbl_gen("rpt")
                    body_items = _schedule_nodes(nd.body, live_regs | {reg}, in_rpt_ancestor=False)
                    body_items = _peephole_merge_adjacent(body_items, div=div, wheel_d=wheel_d)

                    # If this repeat wraps an `at_rate` needing step padding (e.g. uart_rx at 115200 baud):
                    if needs_rate_pad_loop:
                        other_regs = [r for r in ("X", "Y") if r not in (live_regs | {reg})]
                        if not other_regs:
                            raise ResourceError(
                                f"thread '{tir.decl.name}': no free register for at_rate padding inside repeat loop",
                                nd.loc,
                            )
                        pad_reg = other_regs[0]
                        pad_set = "FLOW_SET_X" if pad_reg == "X" else "FLOW_SET_Y"
                        pad_jnz = "FLOW_JNZ_X" if pad_reg == "X" else "FLOW_JNZ_Y"
                        b_cnt = _items_bundle_count(body_items)
                        # Reserve 1 step for the enclosing `jnz_y` back-edge
                        pad_needed = rate_pad_steps - b_cnt - 1
                        if pad_needed >= 2:
                            # Find insertion point before rate_end
                            insert_pos = len(body_items)
                            for k in range(len(body_items) - 1, -1, -1):
                                if body_items[k].kind == "rate_end":
                                    insert_pos = k
                                    break
                            last_b = _get_last_bundle(body_items[:insert_pos])
                            pad_lbl = lbl_gen("rpad")
                            if last_b is not None and last_b.flow == "FLOW_NEXT" and last_b.dly == 0:
                                # Pack `set_x (pad_needed - 1)` directly into the preceding bundle
                                last_b.flow = pad_set
                                last_b.imm = pad_needed - 1
                                body_items.insert(insert_pos, ScheduledItem("label", label=pad_lbl))
                                body_items.insert(insert_pos + 1, ScheduledItem("bundle", bundle=VliwBundle(flow=pad_jnz, imm=pad_lbl, loc=nd.loc)))
                            else:
                                pad_seq = _make_counter_delay(pad_needed, pad_reg, lbl_gen, loc=nd.loc)
                                for offset, pit in enumerate(pad_seq):
                                    body_items.insert(insert_pos + offset, pit)

                    # Emit `set_reg (count - 1)` — pack into preceding bundle if FLOW free & not a delay/branch
                    prev_b = _get_last_bundle(out)
                    if prev_b is not None and prev_b.flow == "FLOW_NEXT" and prev_b.dly == 0 and not prev_b.is_pure_delay:
                        prev_b.flow = set_op
                        prev_b.imm = nd.count - 1
                    else:
                        out.append(ScheduledItem("bundle", bundle=VliwBundle(flow=set_op, imm=nd.count - 1, loc=nd.loc)))

                    out.append(ScheduledItem("label", label=loop_lbl))
                    # Place `jnz_reg` BEFORE trailing `rate_end` marker so Pass 4 accounts for it
                    if nd.rate_region_id is not None:
                        insert_pos = len(body_items)
                        for k in range(len(body_items) - 1, -1, -1):
                            if body_items[k].kind == "rate_end":
                                insert_pos = k
                                break
                        body_items.insert(insert_pos, ScheduledItem("bundle", bundle=VliwBundle(flow=jnz_op, imm=loop_lbl, loc=nd.loc)))
                        out.extend(body_items)
                    else:
                        out.extend(body_items)
                        out.append(ScheduledItem("bundle", bundle=VliwBundle(flow=jnz_op, imm=loop_lbl, loc=nd.loc)))
                    stats["reg"] += 1

        return out

    raw_items = _schedule_nodes(tir.nodes, live_regs=set(), in_rpt_ancestor=False)
    before_cnt = _items_bundle_count(raw_items)
    merged_items = _peephole_merge_adjacent(raw_items, div=div, wheel_d=wheel_d)
    after_cnt = _items_bundle_count(merged_items)

    return ScheduledThread(
        tid=tid,
        items=merged_items,
        div=div,
        wheel_period=wheel_d,
        step_clks=step_clks,
        micro_ops_in=tir.total_micro_ops,
        bundles_before_peephole=before_cnt,
        bundles_out=after_cnt,
        rpt_loops_used=stats["rpt"],
        reg_loops_used=stats["reg"],
        dag_edges_total=stats["edges"],
        wheel=list(wheel_sol.wheel),
        d_min=d_min,
        d_max=d_max,
        wheel_gaps=wheel_gaps,
    )
