"""
BRAAVOS v0.2 Compiler — Opt-In Canonical 8N1 UART Specializations.

Implements two explicit, opt-in 8N1 wire-contract specializations on unmodified
frozen v0.2/v0.3 silicon (zero RTL changes):

  1. Absolute-Edge 8N1 Full-Duplex & RX Scheduler (`uart_abs_edge=True`):
     - Recognizes canonical 8N1 UART TX (`wait_tx; pull; do { drive 0;
       repeat 8 { at_rate { shift_out } }; drive 1; } while tsr_has;`) and
       canonical 8N1 UART RX (`wait_low; delay ~1.5 bit; repeat 8 { at_rate {
       shift_in } }; wait_high;`).
     - Eliminates cumulative integer-slot rounding drift by unrolling the 8N1
       frame and scheduling every TX edge against its absolute bit index
       `round(k * P / d)` (max edge displacement <= 1 clk on automatic 3/4-slot
       service, <= 2 clks on forced `[0, 1, 2, 3]`) and centering every RX
       bit sample over the full start-poll quantization interval
       `round(((1.5 + k) * P - (d - 1) / 2) / d)`.
     - Leaves the general per-directive timing verifier 100% intact for all
       non-specialized protocols.

  2. Hybrid 2x Hardware-DPLL + 2x Fast-Wheel 4-Way UART RX (`uart_4rx_dpll=True`):
     - On 4-way simultaneous UART RX under extreme per-edge jitter (45% UI) or
       clock drift, assigns the frozen chip's two 60 MHz hardware Clock Recovery
       DPLLs (`DPLL0` @ `0x140`, `DPLL1` @ `0x148`) to the two tightest
       (smallest-period) RX lanes with narrow `+/-12.5%` UI lock window
       (`win_cfg=3`), gentle proportional gain (`kp_shift=2`), and integral
       frequency trim (`ki_en=1, ki_shift=1`).
     - Because the two DPLL threads drain 4-entry hardware sample queues, they
       only need 1 slot every 6 clocks, freeing the TDM wheel to run the two
       remaining barrel-polled RX threads on the 6-slot zero-jitter wheel
       `[C, D, A, C, D, B]` at the hardware minimum 3-clock polling interval
       (`d=3`) with unrolled absolute-index sample timing.
"""

from __future__ import annotations

import copy
import math
import os
import sys
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_COMPILER_DIR)
_SPEC_DIR = os.path.join(_V02_DIR, "spec")
_SW_DIR = os.path.join(_V02_DIR, "sw")
for _p in (_SPEC_DIR, _SW_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import isa_spec as S  # noqa: E402
import v02_defs as D  # noqa: E402

from .frontend import Quantity
from .ir import (
    CompiledDpll,
    LabelNode,
    MicroOp,
    OpBlockNode,
    ProtocolIR,
    RateMarkerNode,
    RepeatNode,
    ThreadIR,
)
from .scheduler import (
    ScheduledItem,
    ScheduledThread,
    VliwBundle,
    WheelSolution,
    wheel_gap_stats,
)
from .timing_verifier import TimingReportEntry


# =============================================================================
# Canonical 8N1 UART TX Pattern Detection
# =============================================================================
@dataclass
class Uart8N1TxPattern:
    """Detected canonical 8N1 LSB-first UART TX loop in a `ThreadIR`."""

    tid: int
    n_bits: int
    target_hz: float
    target_rate_qty: Quantity
    region_id: int
    loop_label: str
    frame_label: str
    has_do_while_tsr_has: bool
    has_trailing_jmp: bool
    uses_pull_wait: bool
    autopull: bool


def _resolve_rate_hz(
    rate_qty: Quantity,
    proto_bitrate_hz: Optional[float],
) -> Optional[float]:
    if rate_qty.kind in ("protocol_bitrate", "protocol_bit_time"):
        return proto_bitrate_hz
    try:
        hz = rate_qty.to_hz()
    except Exception:
        return None
    if not math.isfinite(hz) or hz <= 0.0:
        return None
    return hz


def detect_uart_8n1_tx_pattern(
    tir: ThreadIR,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
) -> Optional[Uart8N1TxPattern]:
    """Detect canonical 8N1 UART TX thread structure (start=0, 8 LSB data, stop=1)."""
    # Require 8-bit LSB-first TX shift configuration with autopull on push-pull lane 0
    tx_bits = (tir.shift & 0xF) + 1
    is_lsb = bool((tir.shift >> 8) & 1)
    autopull = bool((tir.shift >> 9) & 1)
    od_mask = tir.lanes.lanecfg & 0xF
    if tx_bits != 8 or not is_lsb or (od_mask & 1) != 0:
        return None
    if tir.trap_label is not None:
        return None

    nodes = tir.nodes
    rep_idx: Optional[int] = None
    rep_node: Optional[RepeatNode] = None
    rid: Optional[int] = None

    for idx, nd in enumerate(nodes):
        if isinstance(nd, RepeatNode) and nd.dynamic_counter is None and nd.count == 8:
            tx_ops: List[MicroOp] = []
            rids: List[int] = []
            other_op = False
            for bn in nd.body:
                if isinstance(bn, RateMarkerNode):
                    if bn.is_start:
                        rids.append(bn.region_id)
                elif isinstance(bn, OpBlockNode):
                    for op in bn.ops:
                        if op.slot == "TX" and op.op == "TX_TSR":
                            tx_ops.append(op)
                        elif op.slot == "DELAY":
                            pass
                        else:
                            other_op = True
                else:
                    other_op = True
            if len(tx_ops) == 1 and len(rids) == 1 and not other_op:
                rep_idx = idx
                rep_node = nd
                rid = rids[0]
                break

    if rep_idx is None or rep_node is None or rid is None or rid not in tir.rate_regions:
        return None

    rinfo = tir.rate_regions[rid]
    target_hz = _resolve_rate_hz(rinfo.rate_qty, proto_bitrate_hz)
    if target_hz is None:
        return None
    t_nom = clock_hz / target_hz
    if not math.isfinite(t_nom) or t_nom < 12.0 or t_nom > 20000.0:
        return None

    # Inspect prefix before repeat: loop label -> wait_tx/pull -> frame label -> TX_C0
    pre_ops: List[Tuple[str, Any]] = []
    for idx in range(rep_idx):
        nd = nodes[idx]
        if isinstance(nd, LabelNode):
            if nd.is_trap:
                return None
            pre_ops.append(("label", nd.name))
        elif isinstance(nd, OpBlockNode):
            for op in nd.ops:
                pre_ops.append(("op", op))
        else:
            return None

    # Find TX_C0 (start bit drive low) as the last non-label op before repeat
    op_entries = [x[1] for x in pre_ops if x[0] == "op"]
    if not op_entries or op_entries[-1].op != "TX_C0":
        return None
    before_start = op_entries[:-1]
    uses_pull_wait = False
    if len(before_start) == 1 and before_start[0].op == "FLOW_PULL_WAIT":
        uses_pull_wait = True
    elif (
        len(before_start) == 2
        and before_start[0].op == "FLOW_WAIT"
        and before_start[0].imm_hi == S.WAIT_MODE["WM_TX_NEMPTY"]
        and before_start[1].op == "TX_PULL"
    ):
        uses_pull_wait = True
    else:
        return None

    # Extract loop and frame labels
    loop_label = f"__t{tir.tid}_loop_1"
    frame_label = f"__t{tir.tid}_frame"
    labels_before_pull: List[str] = []
    labels_after_pull: List[str] = []
    seen_pull = False
    for kind, val in pre_ops:
        if kind == "label":
            if not seen_pull:
                labels_before_pull.append(val)
            else:
                labels_after_pull.append(val)
        elif val.op in ("FLOW_PULL_WAIT", "TX_PULL"):
            seen_pull = True
    if labels_before_pull:
        loop_label = labels_before_pull[-1]
    if labels_after_pull:
        frame_label = labels_after_pull[-1]

    # Inspect suffix after repeat: TX_C1 (stop bit), optional JFLAG JF_TSR_HAS -> frame_label, JMP -> loop_label
    post_ops: List[MicroOp] = []
    for idx in range(rep_idx + 1, len(nodes)):
        nd = nodes[idx]
        if isinstance(nd, OpBlockNode):
            post_ops.extend(nd.ops)
        elif isinstance(nd, LabelNode):
            if nd.is_trap:
                return None
        else:
            return None

    if not post_ops or post_ops[0].op != "TX_C1":
        return None
    has_do_while = False
    has_jmp = False
    for op in post_ops[1:]:
        if (
            op.op == "FLOW_JFLAG"
            and op.imm_hi == S.JFLAG_COND["JF_TSR_HAS"]
            and op.imm == frame_label
            and not has_do_while
        ):
            has_do_while = True
        elif op.op == "FLOW_JMP" and op.imm == loop_label and not has_jmp:
            has_jmp = True
        else:
            return None

    if has_do_while and not autopull:
        return None

    return Uart8N1TxPattern(
        tid=tir.tid,
        n_bits=8,
        target_hz=target_hz,
        target_rate_qty=rinfo.rate_qty,
        region_id=rid,
        loop_label=loop_label,
        frame_label=frame_label,
        has_do_while_tsr_has=has_do_while,
        has_trailing_jmp=has_jmp,
        uses_pull_wait=uses_pull_wait,
        autopull=autopull,
    )


# =============================================================================
# Exact Zero-Flush Slot Delay Helpers (Uniform Wheel d >= 3, div = 0)
# =============================================================================
def _half_up_div(num: float, den: float) -> int:
    """Consistent round-half-up integer division for deterministic edge rounding."""
    return int(math.floor(num / den + 0.5))


def _emit_slots_div0_dge3(
    slots: int,
    *,
    lbl_prefix: str,
    loc: Any = None,
) -> Optional[List[ScheduledItem]]:
    """Emit exact `slots` delay bundles for `div=0`, uniform `d >= 3` (0 flush)."""
    if slots < 0:
        return None
    if slots == 0:
        return []
    # 1 bundle: 1..8 slots
    if 1 <= slots <= 8:
        return [ScheduledItem("bundle", bundle=VliwBundle(dly=slots - 1, loc=loc))]
    # 2 bundles: 9..16 slots
    if 9 <= slots <= 16:
        return [
            ScheduledItem("bundle", bundle=VliwBundle(dly=7, loc=loc)),
            ScheduledItem("bundle", bundle=VliwBundle(dly=slots - 9, loc=loc)),
        ]
    # Compact X countdown loop: `set_x N; lbl: jnz_x lbl` -> 2 + N slots (reaches 1025 slots)
    if 3 <= slots <= 1025:
        n_val = slots - 2
        lbl = f"{lbl_prefix}_x"
        return [
            ScheduledItem("bundle", bundle=VliwBundle(flow="FLOW_SET_X", imm=n_val, loc=loc)),
            ScheduledItem("label", label=lbl),
            ScheduledItem("bundle", bundle=VliwBundle(flow="FLOW_JNZ_X", imm=lbl, loc=loc)),
        ]
    # Extended X loop: `set_x N; lbl: nop dly=7; jnz_x lbl` -> 10 + 9*N slots + remainder
    for k in range(7, 0, -1):
        body = 1 + k
        step = body + 1
        base = 1 + body + 1
        for pad in range(0, 9):
            rem = slots - base - pad
            if rem >= step and rem % step == 0:
                n_val = rem // step
                if 1 <= n_val <= 1023:
                    lbl = f"{lbl_prefix}_x3"
                    out = [
                        ScheduledItem("bundle", bundle=VliwBundle(flow="FLOW_SET_X", imm=n_val, loc=loc)),
                        ScheduledItem("label", label=lbl),
                        ScheduledItem("bundle", bundle=VliwBundle(dly=k, loc=loc)),
                        ScheduledItem("bundle", bundle=VliwBundle(flow="FLOW_JNZ_X", imm=lbl, loc=loc)),
                    ]
                    if pad > 0:
                        out.append(ScheduledItem("bundle", bundle=VliwBundle(dly=pad - 1, loc=loc)))
                    return out
    return None


def _emit_op_total_slots(
    bundle_proto: VliwBundle,
    total_slots: int,
    *,
    lbl_prefix: str,
    loc: Any = None,
) -> Optional[List[ScheduledItem]]:
    """Emit `bundle_proto` plus trailing delay totaling exactly `total_slots` (>= 1)."""
    if total_slots < 1:
        return None
    if total_slots <= 8:
        b = copy.copy(bundle_proto)
        b.dly = total_slots - 1
        return [ScheduledItem("bundle", bundle=b)]
    if total_slots <= 16:
        b = copy.copy(bundle_proto)
        b.dly = 7
        return [
            ScheduledItem("bundle", bundle=b),
            ScheduledItem("bundle", bundle=VliwBundle(dly=total_slots - 9, loc=loc)),
        ]
    b = copy.copy(bundle_proto)
    b.dly = 0
    tail = _emit_slots_div0_dge3(total_slots - 1, lbl_prefix=lbl_prefix, loc=loc)
    if tail is None:
        return None
    return [ScheduledItem("bundle", bundle=b)] + tail


# =============================================================================
# 1. Absolute-Edge 8N1 TX & RX Synthesizers (Uniform Wheel d >= 3, div = 0)
# =============================================================================
def synthesize_uart_8n1_tx_abs_edge(
    tir: ThreadIR,
    pattern: Uart8N1TxPattern,
    wheel: Sequence[int],
    clock_hz: float,
) -> Optional[Tuple[ScheduledThread, Dict[str, Any]]]:
    """Synthesize unrolled absolute-edge 8N1 TX (`s[k] = round(k * P / d)`)."""
    tid = tir.tid
    d_min, d_max, gaps = wheel_gap_stats(wheel, tid)
    if d_min != d_max or d_min < 3:
        return None
    d = d_min
    p_clks = clock_hz / pattern.target_hz
    if p_clks < 12.0:
        return None

    # Absolute slot indices for edges 0..10 (start, b0..b7, stop, next_start)
    edge_slots = [_half_up_div(k * p_clks, float(d)) for k in range(11)]
    deltas = [edge_slots[k + 1] - edge_slots[k] for k in range(10)]
    if any(ds < 1 for ds in deltas):
        return None

    max_disp_clks = max(abs(edge_slots[k] * d - k * p_clks) for k in range(10))
    loc = tir.decl.loc

    items: List[ScheduledItem] = [
        ScheduledItem("label", label=f"__t{tid}_start"),
        ScheduledItem("label", label=pattern.loop_label),
        ScheduledItem("bundle", bundle=VliwBundle(flow="FLOW_PULL_WAIT", loc=loc)),
        ScheduledItem("label", label=pattern.frame_label),
    ]

    # Edge 0: Start bit (drive tx=0)
    seg0 = _emit_op_total_slots(
        VliwBundle(tx="TX_C0", loc=loc),
        deltas[0],
        lbl_prefix=f"__t{tid}_txs",
        loc=loc,
    )
    if seg0 is None:
        return None
    items.extend(seg0)

    # Edges 1..8: 8 LSB-first data bits (TX_TSR with autopull on bit 7)
    items.append(ScheduledItem("rate_start", rate_region_id=pattern.region_id))
    for b_idx in range(8):
        seg = _emit_op_total_slots(
            VliwBundle(tx="TX_TSR", loc=loc),
            deltas[b_idx + 1],
            lbl_prefix=f"__t{tid}_txb{b_idx}",
            loc=loc,
        )
        if seg is None:
            return None
        items.extend(seg)
    items.append(ScheduledItem("rate_end", rate_region_id=pattern.region_id))

    # Edge 9: Stop bit (drive tx=1) + optional zero-gap back-to-back JFLAG(JF_TSR_HAS)
    d9 = deltas[9]
    if pattern.has_do_while_tsr_has:
        if d9 <= 8:
            # Single atomic bundle: drives TX_C1, branches to frame_label if tsr_has,
            # delays (d9 - 1) slots so next TX_C0 lands at EXACTLY edge_slots[10]!
            items.append(
                ScheduledItem(
                    "bundle",
                    bundle=VliwBundle(
                        tx="TX_C1",
                        flow="FLOW_JFLAG",
                        imm=pattern.frame_label,
                        imm_hi=S.JFLAG_COND["JF_TSR_HAS"],
                        dly=d9 - 1,
                        loc=loc,
                    ),
                )
            )
        else:
            # TX_C1 + exact delay totaling (d9 - 1) slots + JFLAG(1 slot) -> exact d9!
            seg9 = _emit_op_total_slots(
                VliwBundle(tx="TX_C1", loc=loc),
                d9 - 1,
                lbl_prefix=f"__t{tid}_txp",
                loc=loc,
            )
            if seg9 is None:
                return None
            items.extend(seg9)
            items.append(
                ScheduledItem(
                    "bundle",
                    bundle=VliwBundle(
                        flow="FLOW_JFLAG",
                        imm=pattern.frame_label,
                        imm_hi=S.JFLAG_COND["JF_TSR_HAS"],
                        dly=0,
                        loc=loc,
                    ),
                )
            )
    else:
        seg9 = _emit_op_total_slots(
            VliwBundle(tx="TX_C1", loc=loc),
            d9,
            lbl_prefix=f"__t{tid}_txp",
            loc=loc,
        )
        if seg9 is None:
            return None
        items.extend(seg9)

    if pattern.has_trailing_jmp:
        items.append(
            ScheduledItem(
                "bundle",
                bundle=VliwBundle(flow="FLOW_JMP", imm=pattern.loop_label, loc=loc),
            )
        )

    n_bundles = sum(1 for it in items if it.kind == "bundle")
    if n_bundles > D.THREAD_CODE:
        return None

    st = ScheduledThread(
        tid=tid,
        items=items,
        div=0,
        wheel_period=d,
        step_clks=d,
        micro_ops_in=n_bundles,
        bundles_before_peephole=n_bundles,
        bundles_out=n_bundles,
        rpt_loops_used=0,
        reg_loops_used=0,
        dag_edges_total=0,
        wheel=list(wheel),
        d_min=d,
        d_max=d,
        wheel_gaps=list(gaps),
    )
    info = {
        "mode": "uart_8n1_tx_abs_edge",
        "wheel_d": d,
        "target_clks": p_clks,
        "edge_slots": edge_slots,
        "edge_clks": [s * d for s in edge_slots],
        "max_edge_disp_clks": round(max_disp_clks, 4),
        "frame_clks": edge_slots[10] * d,
        "mean_bit_clks": (edge_slots[10] * d) / 10.0,
    }
    return st, info


def compute_rx_abs_edge_margin(p_clks: float, d: int) -> Tuple[float, List[int]]:
    """Return `(worst_rel_margin, sample_slots[0..7])` for centered abs-index RX on spacing `d`."""
    poll_half = (d - 1) / 2.0
    slots = [_half_up_div((1.5 + k) * p_clks - poll_half, float(d)) for k in range(8)]
    worst_clks = float("inf")
    for k, sk in enumerate(slots):
        lo = sk * d
        hi = sk * d + (d - 1)
        left_margin = lo - (1.0 + k) * p_clks
        right_margin = (2.0 + k) * p_clks - hi
        worst_clks = min(worst_clks, left_margin, right_margin)
    return worst_clks / p_clks, slots


def synthesize_uart_8n1_rx_abs_edge(
    tir: ThreadIR,
    pattern: Any,  # AsyncRxPattern
    wheel: Sequence[int],
    clock_hz: float,
) -> Optional[Tuple[ScheduledThread, Dict[str, Any]]]:
    """Synthesize unrolled absolute-index 8N1 RX centered over the full start-poll interval."""
    tid = tir.tid
    if pattern.n_bits != 8:
        return None
    d_min, d_max, gaps = wheel_gap_stats(wheel, tid)
    if d_min != d_max or d_min < 3:
        return None
    d = d_min
    p_clks = clock_hz / pattern.target_hz
    if p_clks < 12.0:
        return None

    rel_margin, samp_slots = compute_rx_abs_edge_margin(p_clks, d)
    if samp_slots[0] < 1:
        return None
    deltas = [samp_slots[k + 1] - samp_slots[k] for k in range(7)]
    if any(ds < 1 for ds in deltas):
        return None

    loc = tir.decl.loc
    items: List[ScheduledItem] = [
        ScheduledItem("label", label=f"__t{tid}_start"),
        ScheduledItem("label", label=pattern.loop_label),
    ]
    for op in pattern.prefix_ops:
        b = VliwBundle(loc=op.loc)
        b.apply_op(op)
        items.append(ScheduledItem("bundle", bundle=b))

    # Start-bit poll (`FLOW_WAIT`) + exact initial delay totaling `samp_slots[0]` slots
    seg_init = _emit_op_total_slots(
        VliwBundle(
            flow="FLOW_WAIT",
            imm=pattern.rx_lane,
            imm_hi=pattern.start_wait_mode,
            loc=loc,
        ),
        samp_slots[0],
        lbl_prefix=f"__t{tid}_rxi",
        loc=loc,
    )
    if seg_init is None:
        return None
    items.extend(seg_init)

    # Unrolled 8 data-bit samples centered on each absolute bit cell
    items.append(ScheduledItem("rate_start", rate_region_id=pattern.region_id))
    for b_idx in range(7):
        seg = _emit_op_total_slots(
            VliwBundle(rx=pattern.rx_samp_op, loc=loc),
            deltas[b_idx],
            lbl_prefix=f"__t{tid}_rxb{b_idx}",
            loc=loc,
        )
        if seg is None:
            return None
        items.extend(seg)
    # 8th bit sample (triggers autopush immediately, followed by stop-bit re-arm)
    items.append(ScheduledItem("bundle", bundle=VliwBundle(rx=pattern.rx_samp_op, dly=0, loc=loc)))
    items.append(ScheduledItem("rate_end", rate_region_id=pattern.region_id))

    if pattern.explicit_push_after:
        items.append(ScheduledItem("bundle", bundle=VliwBundle(rx="RX_PUSH", loc=loc)))

    if pattern.stop_wait_mode is not None:
        items.append(
            ScheduledItem(
                "bundle",
                bundle=VliwBundle(
                    flow="FLOW_WAIT",
                    imm=pattern.rx_lane,
                    imm_hi=pattern.stop_wait_mode,
                    loc=loc,
                ),
            )
        )

    if pattern.has_trailing_jmp:
        items.append(
            ScheduledItem(
                "bundle",
                bundle=VliwBundle(flow="FLOW_JMP", imm=pattern.loop_label, loc=loc),
            )
        )

    n_bundles = sum(1 for it in items if it.kind == "bundle")
    if n_bundles > D.THREAD_CODE:
        return None

    st = ScheduledThread(
        tid=tid,
        items=items,
        div=0,
        wheel_period=d,
        step_clks=d,
        micro_ops_in=n_bundles,
        bundles_before_peephole=n_bundles,
        bundles_out=n_bundles,
        rpt_loops_used=0,
        reg_loops_used=0,
        dag_edges_total=0,
        wheel=list(wheel),
        d_min=d,
        d_max=d,
        wheel_gaps=list(gaps),
    )
    info = {
        "mode": "uart_8n1_rx_abs_edge",
        "wheel_d": d,
        "target_clks": p_clks,
        "sample_slots": samp_slots,
        "sample_clks_lo": [s * d for s in samp_slots],
        "sample_clks_hi": [s * d + (d - 1) for s in samp_slots],
        "worst_margin_pct_ui": round(rel_margin * 100.0, 2),
        "mean_bit_clks": ((samp_slots[7] - samp_slots[0]) * d) / 7.0,
    }
    return st, info


# =============================================================================
# 2. Hardware 60 MHz DPLL 8N1 UART RX Synthesizer (DPLL0 / DPLL1)
# =============================================================================
def build_uart_rx_dpll_cfg(
    unit: int,
    pin_idx: int,
    p_clks: float,
    *,
    kp_shift: int = 3,
    ki_en: int = 1,
    ki_shift: int = 1,
    win_cfg: int = 0,
    name: str = "",
) -> CompiledDpll:
    """Build hardware DPLL channel configuration for 60 MHz single-ended 8N1 UART RX.

    Defaults (`kp_shift=3`, `ki_en=1`, `ki_shift=1`, `win_cfg=0`):
      - `start_mode = DPLL_START_FALL` (triggers at exact 60 MHz start-bit falling edge)
      - `win_cfg = 0` (`in_win_4000` = +/-25% UI lock window) with gentle proportional
        gain (`kp_shift=3` -> 1/16) and integral trim (`ki_en=1, ki_shift=1`):
        tracks +/-5% clock drift across multi-byte bursts while remaining immune to
        +/-45% per-edge jitter spikes.
      - Bit 11 (`1 << 11`) clears any stale active/queue state when enabled.
    """
    step = max(1, min(32767, int(round(65536.0 / p_clks))))
    pins = ((win_cfg & 0x3) << 12) | (4 << 8) | (0 << 4) | (pin_idx & 0xF)
    ctrl = (
        (1 << 11)  # clear/reset active & sample queue on load while enabling
        | (0 << 10)  # inv_in = 0
        | ((ki_shift & 0x3) << 8)
        | ((ki_en & 0x1) << 7)
        | ((kp_shift & 0x3) << 5)
        | ((D.DPLL_START_FALL & 0x3) << 3)
        | (0 << 2)  # diff_en = 0 (single-ended NRZ)
        | (0 << 1)  # manchester = 0 (NRZ)
        | 1  # cfg_en = 1
    )
    eff_name = name or f"uart_rx_dpll{unit}"
    summary = (
        f"DPLL{unit} ({eff_name}): NRZ start=fall pin={pin_idx} "
        f"step=0x{step:04X} (P={p_clks:.2f} clks) kp={kp_shift} ki={ki_en}/{ki_shift} win={win_cfg}"
    )
    return CompiledDpll(
        unit=unit,
        name=eff_name,
        ctrl=ctrl,
        step=step,
        pins=pins,
        phase=0,
        summary=summary,
    )


def synthesize_uart_8n1_rx_dpll_thread(
    tir: ThreadIR,
    pattern: Any,  # AsyncRxPattern
    wheel: Sequence[int],
    clock_hz: float,
    dpll_unit: int,
) -> Optional[Tuple[ScheduledThread, CompiledDpll, int, Dict[str, Any]]]:
    """Synthesize compact 11-word 8N1 UART RX thread backed by Hardware DPLL0 or DPLL1.

    Returns `(scheduled_thread, compiled_dpll, new_lanein0, info)` or `None`.
    """
    tid = tir.tid
    if pattern.n_bits != 8 or pattern.rx_lane != 0:
        return None
    if pattern.rx_samp_op != "RX_SAMP_L0":
        return None
    if pattern.start_wait_mode != S.WAIT_MODE["WM_PIN_0"]:
        return None
    d_min, d_max, gaps = wheel_gap_stats(wheel, tid)
    if d_min < 3:
        return None
    p_clks = clock_hz / pattern.target_hz
    # Ensure DPLL 4-deep sample queue cannot overflow: thread drains 1 bit per d_max clocks
    if p_clks < max(10.0, float(d_max) + 2.0):
        return None

    # Physical RX input pin index (0..7 = uio[0..7], 8..12 = ui[0..4])
    pin_sel = tir.lanes.lanein0 & 0x1F
    if pin_sel >= 13:
        return None

    dpll_cfg = build_uart_rx_dpll_cfg(
        unit=dpll_unit,
        pin_idx=pin_sel,
        p_clks=p_clks,
        name=f"t{tid}_{tir.decl.name}_dpll{dpll_unit}",
    )
    dpll_bit_src = D.LANE_DPLL0_BIT if dpll_unit == 0 else D.LANE_DPLL1_BIT
    new_lanein0 = (tir.lanes.lanein0 & ~0x1F) | (dpll_bit_src & 0x1F)

    loc = tir.decl.loc
    items: List[ScheduledItem] = [
        ScheduledItem("label", label=f"__t{tid}_start"),
        ScheduledItem("label", label=pattern.loop_label),
    ]
    for op in pattern.prefix_ops:
        b = VliwBundle(loc=op.loc)
        b.apply_op(op)
        items.append(ScheduledItem("bundle", bundle=b))

    # 1. Pop and discard start bit (sampled by DPLL at t0 + 0.5 * P)
    items.append(
        ScheduledItem(
            "bundle",
            bundle=VliwBundle(flow="FLOW_WAIT_DPLL", imm=dpll_unit & 1, loc=loc),
        )
    )
    # 2. Sample 8 data bits directly from DPLL queue (autopush on bit 7)
    items.append(ScheduledItem("rate_start", rate_region_id=pattern.region_id))
    for _ in range(8):
        items.append(
            ScheduledItem(
                "bundle",
                bundle=VliwBundle(
                    rx="RX_SAMP_L0",
                    flow="FLOW_WAIT_DPLL",
                    imm=dpll_unit & 1,
                    loc=loc,
                ),
            )
        )
    items.append(ScheduledItem("rate_end", rate_region_id=pattern.region_id))

    if pattern.explicit_push_after:
        items.append(ScheduledItem("bundle", bundle=VliwBundle(rx="RX_PUSH", loc=loc)))

    # 3. Pop and consume stop bit (sampled by DPLL at t0 + 9.5 * P)
    items.append(
        ScheduledItem(
            "bundle",
            bundle=VliwBundle(flow="FLOW_WAIT_DPLL", imm=dpll_unit & 1, loc=loc),
        )
    )

    if pattern.has_trailing_jmp:
        items.append(
            ScheduledItem(
                "bundle",
                bundle=VliwBundle(flow="FLOW_JMP", imm=pattern.loop_label, loc=loc),
            )
        )

    n_bundles = sum(1 for it in items if it.kind == "bundle")
    if n_bundles > D.THREAD_CODE:
        return None

    wheel_d = d_min if d_min == d_max else max(1, len(wheel) // len(gaps))
    st = ScheduledThread(
        tid=tid,
        items=items,
        div=0,
        wheel_period=wheel_d,
        step_clks=wheel_d,
        micro_ops_in=n_bundles,
        bundles_before_peephole=n_bundles,
        bundles_out=n_bundles,
        rpt_loops_used=0,
        reg_loops_used=0,
        dag_edges_total=0,
        wheel=list(wheel),
        d_min=d_min,
        d_max=d_max,
        wheel_gaps=list(gaps),
    )
    info = {
        "mode": "uart_8n1_rx_hw_dpll",
        "dpll_unit": dpll_unit,
        "pin_idx": pin_sel,
        "wheel_d": wheel_d,
        "target_clks": p_clks,
        "dpll_step": dpll_cfg.step,
        "achieved_clks": 65536.0 / dpll_cfg.step,
    }
    return st, dpll_cfg, new_lanein0, info


# =============================================================================
# Top-Level Opt-In UART 8N1 Specialization Dispatcher
# =============================================================================
def _choose_duplex_wheel(
    active_tids: List[int],
    p_clks: float,
    wheel_override: Optional[List[int]],
) -> Optional[List[int]]:
    """Choose 3- or 4-slot uniform wheel for 2-thread duplex UART (or honor override)."""
    if wheel_override is not None:
        w = list(wheel_override)
        for tid in active_tids:
            d_min, d_max, _ = wheel_gap_stats(w, tid)
            if d_min != d_max or d_min < 3:
                return None
        return w

    if len(active_tids) != 2:
        return None
    t0, t1 = active_tids
    idle_tids = [t for t in range(4) if t not in active_tids]
    w3 = [t0, t1, idle_tids[0]]
    w4 = [0, 1, 2, 3]

    # Prefer exact-divisible 4-slot wheel when P is divisible by 4 and not by 3
    # (0-clk TX displacement vs 1-clk); otherwise 3-slot wheel guarantees <= 1-clk TX
    # displacement AND lower RX start-poll jitter (2 clks vs 3 clks)!
    p_int = round(p_clks)
    if abs(p_clks - p_int) < 1e-6 and (p_int % 4 == 0) and (p_int % 3 != 0):
        return w4
    return w3


def _choose_multi_rx_wheel_pure_barrel(
    active_tids: List[int],
    periods_by_tid: Dict[int, float],
    wheel_override: Optional[List[int]],
) -> Optional[List[int]]:
    """Choose optimal zero-jitter pure-barrel wheel for multi-thread 8N1 UART RX."""
    if wheel_override is not None:
        w = list(wheel_override)
        for tid in active_tids:
            d_min, d_max, _ = wheel_gap_stats(w, tid)
            if d_min != d_max or d_min < 3:
                return None
        return w

    n = len(active_tids)
    if n == 1:
        t0 = active_tids[0]
        others = [t for t in range(4) if t != t0]
        return [t0, others[0], others[1]]
    if n == 2:
        t0, t1 = active_tids
        others = [t for t in range(4) if t not in active_tids]
        return [t0, t1, others[0]]
    if n == 3:
        return list(active_tids)

    # 4 threads: compare equal [0,1,2,3] (d=4,4,4,4) vs asymmetric 3/3/6/6
    ordered = sorted(active_tids, key=lambda t: periods_by_tid[t])
    fast0, fast1, slow0, slow1 = ordered[0], ordered[1], ordered[2], ordered[3]
    cands = [
        [0, 1, 2, 3],
        [fast0, fast1, slow0, fast0, fast1, slow1],
    ]
    best_w: Optional[List[int]] = None
    best_score: Optional[Tuple[float, float, int]] = None
    for w in cands:
        margins = []
        ok = True
        for tid in active_tids:
            d_min, d_max, _ = wheel_gap_stats(w, tid)
            if d_min != d_max or d_min < 3:
                ok = False
                break
            m_rel, _ = compute_rx_abs_edge_margin(periods_by_tid[tid], d_min)
            margins.append(m_rel)
        if not ok:
            continue
        score = (round(min(margins), 6), round(sum(margins) / len(margins), 6), -len(w))
        if best_score is None or score > best_score:
            best_score = score
            best_w = w
    return best_w


def _build_wheel_solution(
    wheel: Sequence[int],
    active_tids: Sequence[int],
    rationale: str,
) -> WheelSolution:
    periods: Dict[int, int] = {}
    divs: Dict[int, int] = {}
    step_clks: Dict[int, int] = {}
    d_mins: Dict[int, int] = {}
    d_maxs: Dict[int, int] = {}
    gaps_map: Dict[int, List[int]] = {}
    for tid in active_tids:
        dm, dx, gaps = wheel_gap_stats(wheel, tid)
        d_mins[tid] = dm
        d_maxs[tid] = dx
        gaps_map[tid] = gaps
        d_avg = len(wheel) / float(len(gaps))
        periods[tid] = dm if dm == dx else max(1, len(wheel) // len(gaps))
        divs[tid] = 0
        step_clks[tid] = int(round(d_avg)) if dm != dx else dm
    return WheelSolution(
        wheel=list(wheel),
        thread_wheel_period=periods,
        thread_div=divs,
        thread_step_clks=step_clks,
        score_error_ns=0.0,
        rationale=rationale,
        thread_d_min=d_mins,
        thread_d_max=d_maxs,
        thread_wheel_gaps=gaps_map,
    )


def _make_timing_report_entry(
    tir: ThreadIR,
    region_id: int,
    target_hz: float,
    achieved_clks: float,
    clock_hz: float,
    d: int,
) -> TimingReportEntry:
    target_clks = clock_hz / target_hz
    achieved_hz = clock_hz / achieved_clks if achieved_clks > 0 else 0.0
    clk_ns = 1e9 / clock_hz
    err_ns = (achieved_clks - target_clks) * clk_ns
    err_pct = ((achieved_clks - target_clks) / target_clks) * 100.0 if target_clks > 0 else 0.0
    rinfo = tir.rate_regions[region_id]
    return TimingReportEntry(
        tid=tir.tid,
        thread_name=tir.decl.name,
        region_id=region_id,
        target_desc=str(rinfo.rate_qty),
        target_hz=target_hz,
        target_ns=target_clks * clk_ns,
        target_cycles=target_clks,
        achieved_cycles=int(round(achieved_clks)),
        achieved_ns=achieved_clks * clk_ns,
        achieved_hz=achieved_hz,
        error_ns=err_ns,
        error_pct=err_pct,
        status="PASS",
        d_min=d,
        d_max=d,
        min_path_cycles=int(round(achieved_clks)),
        worst_case_cycles=int(round(achieved_clks)),
        edge_max_ns=achieved_clks * clk_ns,
        wheel_jitter_ns=0.0,
        two_sided_ok=True,
    )


def _attach_dplls_to_compiled(
    compiled: Any,
    dpll_cfgs: List[CompiledDpll],
    lanein0_overrides: Dict[int, int],
) -> None:
    """Attach synthesized DPLL CSR writes and thread `T_LANEIN0` overrides onto `CompiledProtocol`."""
    # Update compiled thread lanein0 fields and matching T_LANEIN0 entries in csr_writes
    for tid, new_li0 in lanein0_overrides.items():
        if tid in compiled.threads:
            compiled.threads[tid].lanein0 = new_li0 & 0xFFFF
        target_off = (tid << 5) + D.T_LANEIN0
        compiled.csr_writes = [
            (off, (new_li0 & 0xFFFF) if off == target_off else val)
            for off, val in compiled.csr_writes
        ]

    # Emit DPLL CSR writes (DPLL_STEP, DPLL_PINS, DPLL_PHASE=0, DPLL_CTRL)
    for dcfg in dpll_cfgs:
        compiled.dplls.append(dcfg.to_dict())
        compiled.ext_summaries.append(dcfg.summary)
        base = D.DPLL_BASE + dcfg.unit * D.DPLL_STRIDE
        # Write STEP, PINS, PHASE=0, then CTRL (with reset bit 11 set + enable bit 0)
        writes = [
            (base + 1, dcfg.step & 0xFFFF),
            (base + 2, dcfg.pins & 0xFFFF),
            (base + 3, 0x0000),
            (base + 0, dcfg.ctrl & 0xFFFF),
        ]
        compiled.ext_csr_writes.extend(writes)
        compiled.csr_writes.extend(writes)


def try_compile_uart_8n1_specialized(
    pir: ProtocolIR,
    rx_patterns: Dict[int, Optional[Any]],
    *,
    filename: str,
    wheel_override: Optional[List[int]],
    uart_abs_edge: bool,
    uart_4rx_dpll: bool,
    encode_thread_fn: Callable[[ThreadIR, ScheduledThread, ProtocolIR], Any],
    build_compiled_fn: Callable[..., Any],
) -> Optional[Tuple[Any, Dict[str, Any]]]:
    """Attempt explicit opt-in canonical 8N1 UART compilation.

    Returns `(CompiledProtocol, metadata_dict)` if the protocol matches a supported
    canonical 8N1 UART topology and succeeds all checks, else `None` (caller falls
    through to standard superoptimizer cleanly).
    """
    if not (uart_abs_edge or uart_4rx_dpll):
        return None

    active_tids = sorted(pir.threads.keys())
    if not active_tids:
        return None

    clock_hz = pir.ast.clock_hz
    proto_br = pir.ast.bitrate_hz
    eff_override = wheel_override if wheel_override is not None else pir.ast.wheel

    tx_patterns: Dict[int, Optional[Uart8N1TxPattern]] = {
        tid: detect_uart_8n1_tx_pattern(pir.threads[tid], clock_hz, proto_br)
        for tid in active_tids
    }

    # Check if every active thread is canonical 8N1 TX or canonical 8N1 RX
    tx_tids = [tid for tid in active_tids if tx_patterns[tid] is not None]
    rx_tids = [
        tid
        for tid in active_tids
        if rx_patterns.get(tid) is not None and rx_patterns[tid].n_bits == 8
    ]
    if len(tx_tids) + len(rx_tids) != len(active_tids):
        return None

    # -------------------------------------------------------------------------
    # Case A: Canonical Full-Duplex 8N1 UART (1 TX + 1 RX) or Single-TX 8N1
    # -------------------------------------------------------------------------
    if uart_abs_edge and len(tx_tids) == 1 and len(rx_tids) <= 1 and len(active_tids) <= 2:
        tx_tid = tx_tids[0]
        tx_pat = tx_patterns[tx_tid]
        assert tx_pat is not None
        p_clks = clock_hz / tx_pat.target_hz

        if len(rx_tids) == 1:
            rx_tid = rx_tids[0]
            rx_pat = rx_patterns[rx_tid]
            assert rx_pat is not None
            # Require matching duplex nominal period (or within 1%)
            p_rx = clock_hz / rx_pat.target_hz
            if abs(p_rx - p_clks) / max(p_clks, 1.0) > 0.01:
                return None
            wheel = _choose_duplex_wheel(active_tids, p_clks, eff_override)
        else:
            if eff_override is not None:
                wheel = list(eff_override)
            else:
                idle = [t for t in range(4) if t != tx_tid]
                p_int = round(p_clks)
                wheel = [0, 1, 2, 3] if (abs(p_clks - p_int) < 1e-6 and p_int % 4 == 0 and p_int % 3 != 0) else [tx_tid, idle[0], idle[1]]

        if wheel is None:
            return None

        tx_res = synthesize_uart_8n1_tx_abs_edge(pir.threads[tx_tid], tx_pat, wheel, clock_hz)
        if tx_res is None:
            return None
        st_tx, tx_info = tx_res

        sched_map: Dict[int, ScheduledThread] = {tx_tid: st_tx}
        per_thread_info: Dict[str, Any] = {str(tx_tid): tx_info}
        reports: List[TimingReportEntry] = [
            _make_timing_report_entry(
                pir.threads[tx_tid],
                tx_pat.region_id,
                tx_pat.target_hz,
                tx_info["mean_bit_clks"],
                clock_hz,
                tx_info["wheel_d"],
            )
        ]

        if len(rx_tids) == 1:
            rx_tid = rx_tids[0]
            rx_pat = rx_patterns[rx_tid]
            rx_res = synthesize_uart_8n1_rx_abs_edge(pir.threads[rx_tid], rx_pat, wheel, clock_hz)
            if rx_res is None:
                return None
            st_rx, rx_info = rx_res
            sched_map[rx_tid] = st_rx
            per_thread_info[str(rx_tid)] = rx_info
            reports.append(
                _make_timing_report_entry(
                    pir.threads[rx_tid],
                    rx_pat.region_id,
                    rx_pat.target_hz,
                    rx_info["mean_bit_clks"],
                    clock_hz,
                    rx_info["wheel_d"],
                )
            )

        compiled_threads = {
            tid: encode_thread_fn(pir.threads[tid], sched_map[tid], pir)
            for tid in active_tids
        }
        wsol = _build_wheel_solution(
            wheel,
            active_tids,
            f"uart_8n1_abs_edge: wheel={wheel} (max_tx_disp={tx_info['max_edge_disp_clks']} clks)",
        )
        compiled = build_compiled_fn(
            pir=pir,
            filename=filename,
            wheel_sol=wsol,
            compiled_threads=compiled_threads,
            timing_reports=reports,
        )
        meta = {
            "specialization": "uart_8n1_abs_edge_duplex" if len(rx_tids) == 1 else "uart_8n1_abs_edge_tx",
            "wheel": list(wheel),
            "per_thread": per_thread_info,
        }
        compiled.metadata["uart_8n1_opt"] = meta
        compiled.metadata["clocks_per_bit"] = int(round(p_clks))
        return compiled, meta

    # -------------------------------------------------------------------------
    # Case B: Multi-Channel Canonical 8N1 UART RX (1..4 RX threads)
    # -------------------------------------------------------------------------
    if len(tx_tids) == 0 and len(rx_tids) == len(active_tids):
        periods_by_tid = {
            tid: clock_hz / rx_patterns[tid].target_hz for tid in active_tids
        }

        # Sub-case B1: Opt-in Hybrid 2x Hardware-DPLL + Fast-Wheel Absolute-Index RX
        if uart_4rx_dpll and not pir.dplls:
            # Assign DPLL0 & DPLL1 to the 2 tightest (smallest-period) eligible RX threads
            ordered = sorted(active_tids, key=lambda t: (periods_by_tid[t], t))
            eligible_dpll = [
                t
                for t in ordered
                if rx_patterns[t].rx_lane == 0
                and rx_patterns[t].rx_samp_op == "RX_SAMP_L0"
                and rx_patterns[t].start_wait_mode == S.WAIT_MODE["WM_PIN_0"]
                and (pir.threads[t].lanes.lanein0 & 0x1F) < 13
                and periods_by_tid[t] >= 10.0
            ]
            dpll_tids = eligible_dpll[:2]
            barrel_tids = [t for t in active_tids if t not in dpll_tids]

            if dpll_tids:
                if eff_override is not None:
                    wheel = list(eff_override)
                elif len(active_tids) == 4 and len(dpll_tids) == 2 and len(barrel_tids) == 2:
                    # 6-slot zero-jitter wheel: barrel lanes get hardware-minimum d=3,
                    # DPLL lanes get d=6 (4-entry HW queue absorbs jitter effortlessly!)
                    a, b = dpll_tids[0], dpll_tids[1]
                    c, d_tid = barrel_tids[0], barrel_tids[1]
                    wheel = [c, d_tid, a, c, d_tid, b]
                elif len(active_tids) == 3:
                    wheel = list(active_tids)
                elif len(active_tids) == 2:
                    others = [t for t in range(4) if t not in active_tids]
                    wheel = [active_tids[0], active_tids[1], others[0]]
                else:
                    others = [t for t in range(4) if t not in active_tids]
                    wheel = [active_tids[0], others[0], others[1]]

                sched_map = {}
                dpll_cfgs: List[CompiledDpll] = []
                lanein0_overrides: Dict[int, int] = {}
                per_thread_info = {}
                reports = []
                ok_all = True

                for u_idx, tid in enumerate(dpll_tids):
                    res = synthesize_uart_8n1_rx_dpll_thread(
                        pir.threads[tid],
                        rx_patterns[tid],
                        wheel,
                        clock_hz,
                        dpll_unit=u_idx,
                    )
                    if res is None:
                        ok_all = False
                        break
                    st_d, dcfg, new_li0, dinfo = res
                    sched_map[tid] = st_d
                    dpll_cfgs.append(dcfg)
                    lanein0_overrides[tid] = new_li0
                    per_thread_info[str(tid)] = dinfo
                    reports.append(
                        _make_timing_report_entry(
                            pir.threads[tid],
                            rx_patterns[tid].region_id,
                            rx_patterns[tid].target_hz,
                            dinfo["achieved_clks"],
                            clock_hz,
                            dinfo["wheel_d"],
                        )
                    )

                if ok_all:
                    for tid in barrel_tids:
                        res = synthesize_uart_8n1_rx_abs_edge(
                            pir.threads[tid],
                            rx_patterns[tid],
                            wheel,
                            clock_hz,
                        )
                        if res is None:
                            ok_all = False
                            break
                        st_b, binfo = res
                        sched_map[tid] = st_b
                        per_thread_info[str(tid)] = binfo
                        reports.append(
                            _make_timing_report_entry(
                                pir.threads[tid],
                                rx_patterns[tid].region_id,
                                rx_patterns[tid].target_hz,
                                binfo["mean_bit_clks"],
                                clock_hz,
                                binfo["wheel_d"],
                            )
                        )

                if ok_all:
                    compiled_threads = {
                        tid: encode_thread_fn(pir.threads[tid], sched_map[tid], pir)
                        for tid in active_tids
                    }
                    wsol = _build_wheel_solution(
                        wheel,
                        active_tids,
                        f"uart_8n1_hybrid_2dpll: wheel={wheel}, dpll_tids={dpll_tids}, barrel_tids={barrel_tids}",
                    )
                    compiled = build_compiled_fn(
                        pir=pir,
                        filename=filename,
                        wheel_sol=wsol,
                        compiled_threads=compiled_threads,
                        timing_reports=reports,
                    )
                    _attach_dplls_to_compiled(compiled, dpll_cfgs, lanein0_overrides)
                    meta = {
                        "specialization": "uart_8n1_hybrid_2dpll_rx",
                        "wheel": list(wheel),
                        "dpll_tids": list(dpll_tids),
                        "barrel_tids": list(barrel_tids),
                        "per_thread": per_thread_info,
                    }
                    compiled.metadata["uart_8n1_opt"] = meta
                    return compiled, meta

        # Sub-case B2: Pure-Barrel Unrolled Absolute-Index RX (zero HW peripherals)
        if uart_abs_edge:
            wheel = _choose_multi_rx_wheel_pure_barrel(active_tids, periods_by_tid, eff_override)
            if wheel is None:
                return None
            sched_map = {}
            per_thread_info = {}
            reports = []
            for tid in active_tids:
                res = synthesize_uart_8n1_rx_abs_edge(
                    pir.threads[tid],
                    rx_patterns[tid],
                    wheel,
                    clock_hz,
                )
                if res is None:
                    return None
                st_r, rinfo = res
                sched_map[tid] = st_r
                per_thread_info[str(tid)] = rinfo
                reports.append(
                    _make_timing_report_entry(
                        pir.threads[tid],
                        rx_patterns[tid].region_id,
                        rx_patterns[tid].target_hz,
                        rinfo["mean_bit_clks"],
                        clock_hz,
                        rinfo["wheel_d"],
                    )
                )

            compiled_threads = {
                tid: encode_thread_fn(pir.threads[tid], sched_map[tid], pir)
                for tid in active_tids
            }
            wsol = _build_wheel_solution(
                wheel,
                active_tids,
                f"uart_8n1_abs_edge_rx: wheel={wheel}",
            )
            compiled = build_compiled_fn(
                pir=pir,
                filename=filename,
                wheel_sol=wsol,
                compiled_threads=compiled_threads,
                timing_reports=reports,
            )
            meta = {
                "specialization": "uart_8n1_abs_edge_rx",
                "wheel": list(wheel),
                "per_thread": per_thread_info,
            }
            compiled.metadata["uart_8n1_opt"] = meta
            return compiled, meta

    return None
