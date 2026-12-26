"""
BRAAVOS v0.2 VLIW Protocol Compiler — Pass 4: Delay-Slot Scheduler & Static Timing/Safety Verifier.

Computes exact cycle counts of every path inside `at_rate` regions using the
exact BRAAVOS v0.2 hardware pipeline timing law:
    cycles(bundle) = wheel_period * (1 + div + bundle.dly)

Statically pads under-budget paths (inserting exact `dly` fields or `nop`s), and
statically rejects programs that:
  - Exceed any `at_rate` cycle budget (reporting exact overshoot in cycles and ns),
  - Exceed the 128-word per-thread code SRAM limit,
  - Exceed 4 Pin-CLC / 6 TCAM / 4 thread hardware limits,
  - Violate open-drain pin electrical safety.
"""

from __future__ import annotations

from dataclasses import dataclass
import os
import sys
from typing import Dict, List, Optional, Tuple

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_SW_DIR = os.path.join(os.path.dirname(_COMPILER_DIR), "sw")
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402

from .errors import PinSafetyError, ResourceError, TimingError
from .ir import ProtocolIR, RateRegionInfo, ThreadIR
from .scheduler import ScheduledItem, ScheduledThread, VliwBundle


@dataclass(frozen=True)
class TimingReportEntry:
    """Static timing verification result for one `at_rate` region."""

    tid: int
    thread_name: str
    region_id: int
    target_desc: str
    target_hz: float
    target_ns: float
    target_cycles: float
    achieved_cycles: int
    achieved_ns: float
    achieved_hz: float
    error_ns: float
    error_pct: float
    status: str = "PASS"


def _bundle_cycles(b: VliwBundle, wheel_d: int, div: int) -> int:
    """Exact BRAAVOS v0.2 RTL execution cycles for one VLIW bundle (including d<=2 pipeline flush)."""
    base = wheel_d * (1 + div + b.dly)
    fetch_gap = wheel_d * (1 + div)
    # In fast wheels where next same-thread fetch occurs before EX completes (fetch_gap < 3),
    # taken branches or non-zero dly flush younger in-flight fetches (RTL lines 660-671).
    if fetch_gap < 3 and (b.is_branch() or b.dly != 0):
        # Next fetch happens on first thread slot at or after clk 3
        flush_slots = ((3 - fetch_gap) + wheel_d - 1) // wheel_d
        base += flush_slots * wheel_d
    return base


def _compute_region_cycles(
    sub_items: List[ScheduledItem],
    wheel_d: int,
    div: int,
) -> int:
    """Compute exact nominal hot-path cycle count of a scheduled `at_rate` span.

    Handles:
      - Straight-line bundles (`d * (1 + div + dly)`)
      - Zero-overhead hardware `FLOW_RPT(body_len, count)` loops
      - Internal countdown delay loops (`FLOW_SET_X/Y N` followed by `L: FLOW_JNZ_X/Y L`)
    """
    # Map label -> index in sub_items for detecting self-loops (`L: jnz_x L`)
    lbl_pos: Dict[str, int] = {}
    for idx, it in enumerate(sub_items):
        if it.kind == "label" and it.label is not None:
            lbl_pos[it.label] = idx

    # Collect bundles with their index in sub_items
    total = 0
    reg_val: Dict[str, int] = {}
    i = 0
    n = len(sub_items)

    while i < n:
        it = sub_items[i]
        if it.kind != "bundle" or it.bundle is None:
            i += 1
            continue
        b = it.bundle
        c = _bundle_cycles(b, wheel_d, div)

        if b.flow == "FLOW_SET_X" and isinstance(b.imm, int):
            reg_val["X"] = b.imm
            total += c
            i += 1
        elif b.flow == "FLOW_SET_Y" and isinstance(b.imm, int):
            reg_val["Y"] = b.imm
            total += c
            i += 1
        elif b.flow in ("FLOW_JNZ_X", "FLOW_JNZ_Y") and isinstance(b.imm, str) and b.imm in lbl_pos:
            # Self-loop delay inside region (e.g. `L: jnz_x L`)!
            reg = "X" if b.flow == "FLOW_JNZ_X" else "Y"
            target_idx = lbl_pos[b.imm]
            if target_idx <= i and reg in reg_val:
                # Only count iterations if this is a tight 1-bundle delay loop (`L: jnz L`)
                loop_bundles = [
                    x.bundle for x in sub_items[target_idx : i + 1]
                    if x.kind == "bundle" and x.bundle is not None
                ]
                if len(loop_bundles) == 1:
                    iters = reg_val[reg] + 1
                    total += iters * c
                    del reg_val[reg]
                    i += 1
                    continue
            total += c
            i += 1
        elif b.flow == "FLOW_RPT" and isinstance(b.imm, int):
            total += c
            body_len = ((b.imm >> 7) & 0x7) + 1
            count = b.imm & 0x7F
            # Sum the next `body_len` bundles and multiply by `count`
            body_clks = 0
            found = 0
            j = i + 1
            while j < n and found < body_len:
                if sub_items[j].kind == "bundle" and sub_items[j].bundle is not None:
                    body_clks += _bundle_cycles(sub_items[j].bundle, wheel_d, div)
                    found += 1
                j += 1
            total += count * body_clks
            i = j
        else:
            total += c
            i += 1

    return total


def _resolve_target_rate(
    rinfo: RateRegionInfo,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
) -> Tuple[float, float, float]:
    """Return `(target_hz, target_ns, target_cycles)` for a `RateRegionInfo`."""
    q = rinfo.rate_qty
    if q.kind in ("protocol_bitrate", "protocol_bit_time"):
        if proto_bitrate_hz is None:
            raise TimingError(
                "at_rate references protocol 'bitrate'/'bit_time', but none was declared",
                rinfo.loc,
            )
        hz = proto_bitrate_hz
    else:
        hz = q.to_hz()
    ns = 1e9 / hz
    cycles = clock_hz / hz
    return hz, ns, cycles


def verify_and_finalize_thread(
    tir: ThreadIR,
    st: ScheduledThread,
    pir: ProtocolIR,
) -> List[TimingReportEntry]:
    """Run Pass 4 on one scheduled thread: pad/verify all `at_rate` regions & check hardware limits."""
    clock_hz = pir.ast.clock_hz
    clk_ns = 1e9 / clock_hz
    wheel_d = st.wheel_period
    div = st.div
    reports: List[TimingReportEntry] = []

    # 1. Verify and optionally pad each `at_rate` region
    # Scan for matching (rate_start, rate_end) pairs
    idx = 0
    while idx < len(st.items):
        it = st.items[idx]
        if it.kind == "rate_start" and it.rate_region_id is not None:
            rid = it.rate_region_id
            rinfo = tir.rate_regions[rid]
            # Find matching rate_end
            end_idx = None
            for k in range(idx + 1, len(st.items)):
                if st.items[k].kind == "rate_end" and st.items[k].rate_region_id == rid:
                    end_idx = k
                    break
            if end_idx is None:
                idx += 1
                continue

            target_hz, target_ns, target_cycles = _resolve_target_rate(
                rinfo, clock_hz, pir.ast.bitrate_hz
            )
            sub = st.items[idx + 1 : end_idx]
            actual_cycles = _compute_region_cycles(sub, wheel_d, div)

            # Pad under-budget straight-line regions when div == 0 (using `dly` / `nop`)
            if div == 0 and actual_cycles < target_cycles - 0.5 * wheel_d:
                desired_slots = int(round(target_cycles / wheel_d))
                actual_slots = actual_cycles // wheel_d
                rem_slots = desired_slots - actual_slots
                if rem_slots > 0:
                    # Try absorbing into last non-branch/non-wait bundle's `dly`
                    for k in range(end_idx - 1, idx, -1):
                        if st.items[k].kind == "bundle" and st.items[k].bundle is not None:
                            lb = st.items[k].bundle
                            if not lb.is_branch() and not lb.is_wait() and lb.dly < 7:
                                add = min(rem_slots, 7 - lb.dly)
                                lb.dly += add
                                rem_slots -= add
                            break
                    # Emit any remaining delay slots as `nop dly=...` before rate_end
                    while rem_slots > 0:
                        take = min(rem_slots, 8)
                        st.items.insert(
                            end_idx,
                            ScheduledItem("bundle", bundle=VliwBundle(dly=take - 1, loc=rinfo.loc)),
                        )
                        end_idx += 1
                        rem_slots -= take
                    sub = st.items[idx + 1 : end_idx]
                    actual_cycles = _compute_region_cycles(sub, wheel_d, div)

            # Static timing budget check!
            # Reject if actual cycles exceed budget by more than integer baud-divider quantization (<=2%)
            # or by >= 1 wheel slot when div == 0!
            overshoot_clks = actual_cycles - target_cycles
            overshoot_pct = (overshoot_clks / target_cycles) * 100.0 if target_cycles > 0 else 0.0
            budget_exceeded = (
                (div == 0 and overshoot_clks > 1e-6)
                or (overshoot_clks > 1e-6 and overshoot_pct > 2.0)
            )
            if budget_exceeded:
                overshoot_ns = overshoot_clks * clk_ns
                actual_ns = actual_cycles * clk_ns
                raise TimingError(
                    f"thread '{tir.decl.name}': at_rate {rinfo.rate_qty} budget is "
                    f"{target_cycles:.2f} cycles ({target_ns:.1f} ns), but scheduled path requires "
                    f"{actual_cycles} cycles ({actual_ns:.1f} ns) — overshoot of "
                    f"+{overshoot_clks:.2f} cycles (+{overshoot_ns:.1f} ns, +{overshoot_pct:.1f}%)",
                    rinfo.loc,
                    pir.source,
                )

            achieved_ns = actual_cycles * clk_ns
            achieved_hz = clock_hz / actual_cycles if actual_cycles > 0 else 0.0
            err_ns = achieved_ns - target_ns
            err_pct = (err_ns / target_ns) * 100.0 if target_ns > 0 else 0.0

            reports.append(
                TimingReportEntry(
                    tid=tir.tid,
                    thread_name=tir.decl.name,
                    region_id=rid,
                    target_desc=str(rinfo.rate_qty),
                    target_hz=target_hz,
                    target_ns=target_ns,
                    target_cycles=target_cycles,
                    achieved_cycles=actual_cycles,
                    achieved_ns=achieved_ns,
                    achieved_hz=achieved_hz,
                    error_ns=err_ns,
                    error_pct=err_pct,
                    status="PASS",
                )
            )
            idx = end_idx + 1
            continue
        idx += 1

    # 2. Recount final bundles & enforce 128-word per-thread code SRAM limit
    bundles = [it.bundle for it in st.items if it.kind == "bundle" and it.bundle is not None]
    st.bundles_out = len(bundles)

    if len(bundles) == 0:
        raise ResourceError(
            f"thread '{tir.decl.name}' produced 0 instructions",
            tir.decl.loc,
            pir.source,
        )
    if len(bundles) > D.THREAD_CODE:
        raise ResourceError(
            f"thread '{tir.decl.name}' requires {len(bundles)} VLIW words, "
            f"exceeding {D.THREAD_CODE}-word per-thread code SRAM limit "
            f"(overflow by +{len(bundles) - D.THREAD_CODE} words)",
            tir.decl.loc,
            pir.source,
        )

    # 3. Validate hardware field ranges & double-check open-drain invariants on emitted bundles
    if not (0 <= st.div <= 0xFFFF):
        raise ResourceError(
            f"thread '{tir.decl.name}' divider {st.div} out of 16-bit T_DIV range [0, 65535]",
            tir.decl.loc,
            pir.source,
        )

    for lane, p in tir.lanes.lane_to_pin.items():
        if lane in tir.lanes.output_lanes and p.mode == "open_drain":
            if not ((tir.lanes.od_mask >> lane) & 1):
                raise PinSafetyError(
                    f"internal open-drain invariant failed: lane {lane} ('{p.name}') missing od_mask bit",
                    p.loc,
                    pir.source,
                )

    for b in bundles:
        if not (0 <= b.dly <= 7):
            raise ResourceError(f"bundle delay {b.dly} out of 3-bit range [0, 7]", b.loc, pir.source)
        if isinstance(b.imm, int) and not (0 <= b.imm <= 0x3FF):
            raise ResourceError(f"bundle immediate {b.imm} out of 10-bit range [0, 1023]", b.loc, pir.source)

    return reports


def verify_protocol(
    pir: ProtocolIR,
    scheduled: Dict[int, ScheduledThread],
) -> List[TimingReportEntry]:
    """Run Pass 4 verification across all threads and global hardware limits."""
    if len(scheduled) > D.NUM_THREADS:
        raise ResourceError(
            f"protocol uses {len(scheduled)} threads, exceeding hardware limit of {D.NUM_THREADS}",
            pir.ast.loc,
            pir.source,
        )
    if len(pir.frontend.clcs) > D.NUM_CLCS:
        raise ResourceError(
            f"protocol uses {len(pir.frontend.clcs)} Pin-CLCs, exceeding hardware limit of {D.NUM_CLCS}",
            pir.ast.loc,
            pir.source,
        )
    if len(pir.frontend.tcam_rules) > D.NUM_TCAM_RULES:
        raise ResourceError(
            f"protocol uses {len(pir.frontend.tcam_rules)} TCAM rules, exceeding hardware limit of {D.NUM_TCAM_RULES}",
            pir.ast.loc,
            pir.source,
        )

    all_reports: List[TimingReportEntry] = []
    for tid in sorted(scheduled.keys()):
        all_reports.extend(verify_and_finalize_thread(pir.threads[tid], scheduled[tid], pir))
    return all_reports
