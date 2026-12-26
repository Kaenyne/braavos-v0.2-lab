#!/usr/bin/env python3
"""BRAAVOS v0.2 Track 8E — Expanded Adversarial Protocol-Space Stress Benchmark.

Builds on `v02/verif/proto_space_bench.py` (importing its primitives read-only
without modifying it) to execute three high-scale mathematical & live-RTL stress
suites:

  1. 504 Unseen Blinded Synthetic Protocols (9 fresh seeds x 56 protocols/seed,
     stratified across all 7 line codings, completely disjoint from Wave 7B seeds
     [20260601, 777, 101, 202, 303]), verified live on `tt_um_lucasew0_braavos_v02`
     via parallel `iverilog` + `cocotb` workers.
  2. 54 Random Concurrent Multi-Protocol Tuples verified live on RTL:
       - 30 x 2-way simultaneous pairs
       - 16 x 3-way simultaneous triples (3 or 4 threads across disjoint uio pins)
       -  8 x 4-way simultaneous quadruples (all 4 barrel threads T0..T3 active)
  3. 28 Razor-Sharp Adversarial Boundary Probes (14 paired exact-limit PASS vs
     limit-tighter-by-1-cycle REJECT `TimingError` pairs) proving 100% 1-cycle
     mathematical tightness of the Dual-Bound Schedulability Theorem across:
       - Average Throughput Frontier (`R_i`) on d=1, d=2, d=3, d=4
       - Hard Edge-Deadline Frontier (`d_max(i)`) on non-uniform 8-slot wheels
       - Circular Worst-Case Slot Span (`worst_slots_cycles`) on asymmetric wheels
       - `d <= 2` speculative branch-flush penalties
       - Oversampling (`M=10`) ceiling and unequal CFG `if/else` max-path bounds.

Writes structured results to `v02/verif/proto_space_adversarial_results.json`.
"""

from __future__ import annotations

import argparse
import concurrent.futures
from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"
for _p in (str(_THIS_DIR), str(_REPO_ROOT), str(_SW_DIR), str(_SPEC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    compile_protocol,
    wheel_gap_stats,
    worst_slots_cycles,
)
from v02.compiler.errors import CompilerError, TimingError  # noqa: E402
from proto_space_bench import (  # noqa: E402
    CLK_PERIOD_NS,
    F_CLK_HZ,
    ConcurrentPairSpec,
    FramingSpec,
    ProtocolSpec,
    SchedulabilityResult,
    ThreadDemand,
    _emit_protocol_sections,
    check_pair_schedulable,
    check_schedulable,
    check_schedulable_demands,
    emit_bproto,
    emit_pair_bproto,
    estimate_thread_demands,
    sample_protocol_space,
)

# 9 completely fresh seeds disjoint from Wave 7B [20260601, 777, 101, 202, 303]
FRESH_SEEDS: Tuple[int, ...] = (8101, 8102, 8103, 8104, 8105, 8106, 8107, 8108, 8109)


# =============================================================================
# Pin-Footprint & N-Way Tuple Composition Helpers (2-way, 3-way, 4-way)
# =============================================================================
def _spec_uses_uo(spec: ProtocolSpec) -> bool:
    """Return True if `_emit_protocol_sections` binds any `uo[...]` pin."""
    if spec.line_coding == "nrzi":
        return True
    if spec.line_coding == "differential" and spec.framing.diff_coding != "manchester":
        return True
    if spec.line_coding in ("manchester_ieee", "manchester_thomas", "pwm") and spec.bus_mode == "half_duplex":
        return True
    return False


def _spec_uio_width(spec: ProtocolSpec) -> int:
    """Exact number of contiguous `uio[p + 0 .. p + w - 1]` pins used by `spec`."""
    lc = spec.line_coding
    bm = spec.bus_mode
    if lc == "nrz_async":
        return 2 if bm in ("push_pull", "open_drain") else 1
    if lc == "nrz_sync":
        return 4 if bm == "push_pull" else 2
    if lc in ("manchester_ieee", "manchester_thomas", "pwm", "nrzi"):
        return 1
    if lc == "differential":
        return 4
    return 4


def _clone_spec_with_offset(spec: ProtocolSpec, pin_offset: int, proto_id: Optional[str] = None) -> ProtocolSpec:
    d = asdict(spec)
    d["framing"] = FramingSpec(**d["framing"])
    d["pin_offset"] = pin_offset
    if proto_id is not None:
        d["proto_id"] = proto_id
    return ProtocolSpec(**d)


def check_tuple_schedulable(specs: List[ProtocolSpec]) -> SchedulabilityResult:
    """Evaluate closed-form Dual-Bound Schedulability for an arbitrary N-way concurrent tuple."""
    all_demands: List[ThreadDemand] = []
    total_crcs = 0
    for idx, sp in enumerate(specs):
        demands, n_crc, err = estimate_thread_demands(sp)
        if err is not None:
            return check_schedulable_demands([], 0, elec_err=f"M{idx}: {err}")
        for d in demands:
            all_demands.append(ThreadDemand(**{**asdict(d), "name": f"M{idx}_{d.name}"}))
        total_crcs += n_crc
    return check_schedulable_demands(all_demands, total_crcs)


def emit_tuple_bproto(tuple_id: str, specs: List[ProtocolSpec]) -> str:
    """Auto-emit a unified multi-thread `.bproto` combining N simultaneous protocols."""
    sched = check_tuple_schedulable(specs)
    force_d = sched.min_spacing_d if sched.schedulable else 4
    all_pins: List[str] = []
    all_crcs: List[str] = []
    all_thrs: List[str] = []
    for k, sp in enumerate(specs):
        p_lines, c_lines, t_lines = _emit_protocol_sections(sp, prefix=f"m{k}_", force_wheel_d=force_d)
        all_pins.extend(p_lines)
        all_crcs.extend(c_lines)
        all_thrs.extend(t_lines)
        all_thrs.append("")
    lines: List[str] = [
        f"protocol {tuple_id} {{",
        "    clock 60 MHz;",
        "",
        "    pins {",
        *all_pins,
        "    }",
    ]
    if all_crcs:
        lines.append("")
        lines.extend(all_crcs)
    lines.append("")
    lines.extend(all_thrs)
    lines.append("}")
    return "\n".join(lines) + "\n"


def sample_concurrent_tuples(
    pool: List[ProtocolSpec],
    n_pairs: int = 30,
    n_triples: int = 16,
    n_quads: int = 8,
    seed: int = 20268801,
) -> List[Dict[str, Any]]:
    """Sample 54 random jointly-schedulable 2-way, 3-way, and 4-way concurrent tuples."""
    rng = random.Random(seed)
    tuples_out: List[Dict[str, Any]] = []

    # --- 1. 30 x 2-way concurrent pairs (reusing emit_pair_bproto on banks 0 & 4) ---
    used_pairs = set()
    idxs = list(range(len(pool)))
    for attempt in range(4000):
        if sum(1 for t in tuples_out if t["arity"] == 2) >= n_pairs:
            break
        ia, ib = rng.sample(idxs, 2)
        key = (min(ia, ib), max(ia, ib))
        if key in used_pairs:
            continue
        sa, sb = pool[ia], pool[ib]
        if sa.line_coding == sb.line_coding:
            continue
        ca = _clone_spec_with_offset(sa, 0)
        cb = _clone_spec_with_offset(sb, 4)
        sched = check_pair_schedulable(ca, cb)
        if not sched.schedulable:
            continue
        cnt2 = sum(1 for t in tuples_out if t["arity"] == 2) + 1
        tid_str = f"TUP2_{cnt2:02d}_{ca.line_coding[:4]}_{cb.line_coding[:4]}"
        pair_spec = ConcurrentPairSpec(pair_id=tid_str, proto_a=ca, proto_b=cb)
        src = emit_pair_bproto(pair_spec)
        try:
            comp = compile_protocol(src, filename=f"{tid_str}.bproto")
        except CompilerError:
            continue
        used_pairs.add(key)
        tids_a = [tid for tid, tb in sorted(comp.threads.items()) if tb.role.startswith("a_")]
        tids_b = [tid for tid, tb in sorted(comp.threads.items()) if tb.role.startswith("b_")]
        tuples_out.append({
            "tuple_id": tid_str,
            "arity": 2,
            "specs": [ca, cb],
            "tids_per_member": [tids_a, tids_b],
            "schedulability": sched,
            "compiled": comp,
        })

    # Candidate pool for 3-way and 4-way tuples: zero-uo protocols with <= 4 uio pins
    zero_uo_pool = [sp for sp in pool if not _spec_uses_uo(sp)]
    one_thr_zero_uo = [
        sp for sp in zero_uo_pool
        if len(estimate_thread_demands(sp)[0]) == 1 and _spec_uio_width(sp) <= 2
    ]

    # --- 2. 16 x 3-way concurrent triples (3 or 4 threads across disjoint uio[0..7]) ---
    used_triples = set()
    for attempt in range(6000):
        if sum(1 for t in tuples_out if t["arity"] == 3) >= n_triples:
            break
        # Pick 2 one-thread members + 1 arbitrary zero-uo member (can be 1-thr or 2-thr!)
        s0, s1 = rng.sample(one_thr_zero_uo, 2)
        s2 = rng.choice(zero_uo_pool)
        if len({s0.proto_id, s1.proto_id, s2.proto_id}) < 3:
            continue
        # Encourage coding diversity (>= 2 distinct codings)
        if len({s0.line_coding, s1.line_coding, s2.line_coding}) < 2:
            continue
        w0, w1, w2 = _spec_uio_width(s0), _spec_uio_width(s1), _spec_uio_width(s2)
        if w0 + w1 + w2 > 8:
            continue
        tkey = tuple(sorted([s0.proto_id, s1.proto_id, s2.proto_id]))
        if tkey in used_triples:
            continue
        c0 = _clone_spec_with_offset(s0, 0)
        c1 = _clone_spec_with_offset(s1, w0)
        c2 = _clone_spec_with_offset(s2, w0 + w1)
        specs = [c0, c1, c2]
        sched = check_tuple_schedulable(specs)
        if not sched.schedulable:
            continue
        cnt3 = sum(1 for t in tuples_out if t["arity"] == 3) + 1
        tid_str = f"TUP3_{cnt3:02d}_{c0.line_coding[:3]}_{c1.line_coding[:3]}_{c2.line_coding[:3]}"
        src = emit_tuple_bproto(tid_str, specs)
        try:
            comp = compile_protocol(src, filename=f"{tid_str}.bproto")
        except CompilerError:
            continue
        used_triples.add(tkey)
        tids_list = [
            [tid for tid, tb in sorted(comp.threads.items()) if tb.role.startswith(f"m{k}_")]
            for k in range(3)
        ]
        tuples_out.append({
            "tuple_id": tid_str,
            "arity": 3,
            "specs": specs,
            "tids_per_member": tids_list,
            "schedulability": sched,
            "compiled": comp,
        })

    # --- 3. 8 x 4-way concurrent quadruples (all 4 barrel threads T0..T3 active simultaneously!) ---
    used_quads = set()
    for attempt in range(6000):
        if sum(1 for t in tuples_out if t["arity"] == 4) >= n_quads:
            break
        chosen = rng.sample(one_thr_zero_uo, 4)
        if len({s.line_coding for s in chosen}) < 3:
            continue
        widths = [_spec_uio_width(s) for s in chosen]
        if sum(widths) > 8:
            continue
        qkey = tuple(sorted(s.proto_id for s in chosen))
        if qkey in used_quads:
            continue
        specs = []
        off = 0
        for s, w in zip(chosen, widths):
            specs.append(_clone_spec_with_offset(s, off))
            off += w
        sched = check_tuple_schedulable(specs)
        if not sched.schedulable:
            continue
        cnt4 = sum(1 for t in tuples_out if t["arity"] == 4) + 1
        tid_str = f"TUP4_{cnt4:02d}_{'_'.join(s.line_coding[:2] for s in specs)}"
        src = emit_tuple_bproto(tid_str, specs)
        try:
            comp = compile_protocol(src, filename=f"{tid_str}.bproto")
        except CompilerError:
            continue
        used_quads.add(qkey)
        tids_list = [
            [tid for tid, tb in sorted(comp.threads.items()) if tb.role.startswith(f"m{k}_")]
            for k in range(4)
        ]
        tuples_out.append({
            "tuple_id": tid_str,
            "arity": 4,
            "specs": specs,
            "tids_per_member": tids_list,
            "schedulability": sched,
            "compiled": comp,
        })

    return tuples_out


# =============================================================================
# 28 Razor-Sharp Adversarial Boundary Probes (14 Paired Exact-Pass vs +1 Reject)
# =============================================================================
@dataclass(frozen=True)
class SharpBoundaryProbe:
    """One razor-sharp boundary probe testing exact limit (PASS) vs 1-cycle tighter (TimingError)."""

    probe_id: str
    pair_group: str
    bound_type: str       # "throughput_Ri", "edge_dmax", "circular_span", "d2_branch_stall", "oversample", "cfg_max_path"
    expect_pass: bool
    wheel: List[int]
    exact_cycles: int
    budget_cycles: float
    description: str
    bproto_source: str
    analytic_demands: Optional[List[ThreadDemand]] = None


def _make_n_bundle_rpt_bproto(
    name: str,
    n_bundles: int,
    budget_cycles: float,
    n_threads: int,
    *,
    use_do_while: bool = False,
) -> str:
    """Build a crisp `.bproto` whose `at_rate` body executes exact `n_bundles` bundles."""
    rate_ns = budget_cycles * CLK_PERIOD_NS + (0.001 if budget_cycles == int(budget_cycles) else 0.0)
    extra_pins = "\n".join(f"        b{k}: uio[{k}] push_pull init=0;" for k in range(1, n_threads))
    extra_thrs = "\n".join(f"    thread t{k} {{ loop {{ drive b{k}=1; drive b{k}=0; }} }}" for k in range(1, n_threads))
    if n_bundles == 1:
        body = "shift_out tx;"
    elif n_bundles == 2:
        body = "drive tx=1; shift_out tx;"
    else:
        body = " ".join(["drive tx=1;", "drive tx=0;"] * ((n_bundles - 1) // 2))
        if (n_bundles - 1) % 2 == 1:
            body += " drive tx=1;"
        body += " shift_out tx;"

    if use_do_while:
        loop_src = (
            f"        do {{\n"
            f"            at_rate {rate_ns:.4f} ns {{ {body} }}\n"
            f"        }} while tsr_has;\n"
        )
    else:
        loop_src = (
            f"        repeat 8 {{\n"
            f"            at_rate {rate_ns:.4f} ns {{ {body} }}\n"
            f"        }}\n"
        )
    return (
        f"protocol {name} {{\n"
        f"    clock 60 MHz;\n"
        f"    pins {{\n"
        f"        tx: uio[0] push_pull init=0;\n"
        f"{extra_pins}\n"
        f"    }}\n"
        f"    thread t0 [mode=tx, bits=8, order=msb, div=0] {{\n"
        f"        pull;\n"
        f"{loop_src}"
        f"        halt;\n"
        f"    }}\n"
        f"{extra_thrs}\n"
        f"}}\n"
    )


def build_sharp_boundary_probes() -> List[SharpBoundaryProbe]:
    """Construct 28 razor-sharp adversarial boundary probes (14 PASS vs 14 +1-cycle REJECT pairs)."""
    probes: List[SharpBoundaryProbe] = []

    def add_pair(
        group: str,
        bound_type: str,
        wheel: List[int],
        exact_clks: int,
        n_bundles: int,
        n_threads: int,
        desc_base: str,
        *,
        use_do_while: bool = False,
        custom_pass_src: Optional[str] = None,
        custom_fail_src: Optional[str] = None,
        oversample: Optional[int] = None,
    ) -> None:
        fail_clks = exact_clks - 1
        src_pass = custom_pass_src or _make_n_bundle_rpt_bproto(
            f"{group}_PASS", n_bundles, float(exact_clks), n_threads, use_do_while=use_do_while
        )
        src_fail = custom_fail_src or _make_n_bundle_rpt_bproto(
            f"{group}_FAIL", n_bundles, float(fail_clks), n_threads, use_do_while=use_do_while
        )

        # Build matching analytical ThreadDemand list when applicable
        def _dem(clks: float) -> Optional[List[ThreadDemand]]:
            if bound_type == "cfg_max_path":
                return None  # CFG diamond bound is compiler-only static DP
            tname = "sync_fd" if not use_do_while else "t0_br"
            dems = [
                ThreadDemand(
                    name=tname,
                    bundles_per_bit=n_bundles,
                    oversample=oversample,
                    bitrate_bps=F_CLK_HZ / clks,
                    lanes_used=1,
                )
            ]
            for k in range(1, n_threads):
                dems.append(ThreadDemand(name=f"t{k}", bundles_per_bit=1, oversample=None, bitrate_bps=1_000_000.0, lanes_used=1))
            return dems

        probes.append(SharpBoundaryProbe(
            probe_id=f"{group}_PASS",
            pair_group=group,
            bound_type=bound_type,
            expect_pass=True,
            wheel=wheel,
            exact_cycles=exact_clks,
            budget_cycles=float(exact_clks),
            description=f"{desc_base} — EXACT limit ({exact_clks} clks -> PASS)",
            bproto_source=src_pass,
            analytic_demands=_dem(float(exact_clks)),
        ))
        probes.append(SharpBoundaryProbe(
            probe_id=f"{group}_FAIL",
            pair_group=group,
            bound_type=bound_type,
            expect_pass=False,
            wheel=wheel,
            exact_cycles=exact_clks,
            budget_cycles=float(fail_clks),
            description=f"{desc_base} — 1 cycle tighter ({fail_clks} clks < {exact_clks} clks -> TimingError)",
            bproto_source=src_fail,
            analytic_demands=_dem(float(fail_clks)),
        ))

    # --- Average Throughput Bound (R_i) Pairs (Pairs 1..5) ---
    add_pair("PB01_R_d3_1b", "throughput_Ri", [0, 1, 2], 3, 1, 3, "d=3 uniform 1-bundle RPT (20.0 MHz)")
    add_pair("PB02_R_d3_2b", "throughput_Ri", [0, 1, 2], 6, 2, 3, "d=3 uniform 2-bundle RPT (10.0 MHz 10BASE-T ceiling)")
    add_pair("PB03_R_d4_1b", "throughput_Ri", [0, 1, 2, 3], 4, 1, 4, "d=4 uniform 1-bundle RPT (15.0 MHz)")
    add_pair("PB04_R_d4_2b", "throughput_Ri", [0, 1, 2, 3], 8, 2, 4, "d=4 uniform 2-bundle RPT (7.5 MHz)")
    add_pair("PB05_R_d4_3b", "throughput_Ri", [0, 1, 2, 3], 12, 3, 4, "d=4 uniform 3-bundle RPT (5.0 MHz)")

    # --- Fast-Wheel d <= 2 Branch-Stall Pairs (Pairs 6..7) ---
    # On d=1 [0,0,0,0]: 2 bundles + do..while taken branch (+2 flush clks) = 4 clks exact vs 3 clks FAIL
    add_pair("PB06_STALL_d1_2b", "d2_branch_stall", [0, 0, 0, 0], 4, 2, 1, "d=1 Turbo 2-bundle do..while (+2 clk flush = 4 clks)", use_do_while=True)
    # On d=2 [0,1,0,2]: 2 bundles (4 clks) + do..while taken branch (+2 flush clks) = 6 clks exact vs 5 clks FAIL
    add_pair("PB07_STALL_d2_2b", "d2_branch_stall", [0, 1, 0, 2], 6, 2, 3, "d=2 [0,1,0,2] 2-bundle do..while (+2 clk flush = 6 clks)", use_do_while=True)

    # --- Hard Edge-Deadline (d_max(i)) & Circular Worst-Span Pairs (Pairs 8..12) ---
    # Pair 8: [0,1,2,0,3,1,2,3] has share 2/8 (avg L/w=4) but gaps=[3,5] -> d_max=5! 5 clks PASS vs 4 clks FAIL!
    add_pair("PB08_DMAX_5v4", "edge_dmax", [0, 1, 2, 0, 3, 1, 2, 3], 5, 1, 4, "Non-uniform [0,1,2,0,3,1,2,3] share=2/8 (avg=4, d_max=5)")
    # Pair 9: [0,1,2,3,0,1,2] (L=7) has share 2/7 (avg L/w=3.5) but gaps=[4,3] -> d_max=4! 4 clks PASS vs 3 clks FAIL!
    add_pair("PB09_DMAX_4v3p5", "edge_dmax", [0, 1, 2, 3, 0, 1, 2], 4, 1, 4, "Non-uniform L=7 [0,1,2,3,0,1,2] share=2/7 (avg=3.5, d_max=4)")
    # Pair 10: 3-slot circular worst span on [0,1,2,0,3,1,2,3] (gaps=[3,5]): worst_slots_cycles([3,5],3)=13 vs avg 12!
    add_pair("PB10_SPAN_13v12", "circular_span", [0, 1, 2, 0, 3, 1, 2, 3], 13, 3, 4, "Circular 3-slot span on gaps=[3,5] (avg=12, worst_span=13)")
    # Pair 11: 5-slot circular worst span on [0,1,2,0,3,1,2,3] (gaps=[3,5]): worst_slots_cycles([3,5],5)=21 vs avg 20!
    add_pair("PB11_SPAN_21v20", "circular_span", [0, 1, 2, 0, 3, 1, 2, 3], 21, 5, 4, "Circular 5-slot span on gaps=[3,5] (avg=20, worst_span=21)")
    # Pair 12: 3-slot circular worst span on [0,1,2,3,0,1,2] (gaps=[4,3]): worst_slots_cycles([4,3],3)=11 vs avg 10.5!
    add_pair("PB12_SPAN_11v10", "circular_span", [0, 1, 2, 3, 0, 1, 2], 11, 3, 4, "Circular 3-slot span on L=7 gaps=[4,3] (avg=10.5, worst_span=11)")

    # --- Oversampling Exact Bound Pair (Pair 13) ---
    # M=10 on d=3 [0,1,2] -> 30 clks (2.0 MHz exact) PASS vs 29 clks (2.069 MHz) FAIL!
    def _os_src(name: str, clks: int) -> str:
        ns = clks * CLK_PERIOD_NS + 0.001
        return (
            f"protocol {name} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{ rx: uio[0] input; b1: uio[1] push_pull; b2: uio[2] push_pull; }}\n"
            f"    thread t0 [mode=rx, bits=8, oversample=10, div=0] {{\n"
            f"        repeat 8 {{ at_rate {ns:.4f} ns {{ shift_in rx; }} }}\n"
            f"        halt;\n"
            f"    }}\n"
            f"    thread t1 {{ loop {{ drive b1=1; }} }}\n"
            f"    thread t2 {{ loop {{ drive b2=1; }} }}\n"
            f"}}\n"
        )
    add_pair(
        "PB13_OS10_d3", "oversample", [0, 1, 2], 30, 1, 3,
        "Oversample M=10 on d=3 (30 clks = 2.0 MHz exact vs 29 clks)",
        custom_pass_src=_os_src("PB13_OS10_d3_PASS", 30),
        custom_fail_src=_os_src("PB13_OS10_d3_FAIL", 29),
        oversample=10,
    )

    # --- Unequal CFG if/else Max-Path Exact Bound Pair (Pair 14) ---
    # Long arm: jpin(1) + drive p=1 (1) + drive p=0 (1) + (drive p=1 + jmp)(1) = 4 bundles = 16 clks on d=4!
    # Short arm: jpin(1) + drive p=0 (1) = 2 bundles = 8 clks. Exact limit = 16 clks PASS vs 15 clks FAIL!
    def _cfg_src(name: str, clks: int) -> str:
        ns = clks * CLK_PERIOD_NS + 0.001
        return (
            f"protocol {name} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{ p: uio[0] push_pull; s: uio[1] input; }}\n"
            f"    thread t0 [div=0] {{\n"
            f"        at_rate {ns:.4f} ns {{\n"
            f"            if pin_high s {{ drive p=1; drive p=0; drive p=1; }} else {{ drive p=0; }}\n"
            f"        }}\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
    add_pair(
        "PB14_CFG_MAX16", "cfg_max_path", [0, 1, 2, 3], 16, 4, 1,
        "Unequal CFG if/else on d=4 (short=8 clks, long=16 clks exact vs 15 clks)",
        custom_pass_src=_cfg_src("PB14_CFG_MAX16_PASS", 16),
        custom_fail_src=_cfg_src("PB14_CFG_MAX16_FAIL", 15),
    )

    return probes


def _eval_dual_bound_div0(pr: SharpBoundaryProbe) -> Tuple[bool, str]:
    """Closed-form Dual-Bound Schedulability check at explicit `div=0` for sharp boundary probes."""
    d_min, d_max, gaps = wheel_gap_stats(pr.wheel, 0)
    d_avg = d_min if d_min == d_max else max(1, len(pr.wheel) // len(gaps))
    target = pr.budget_cycles
    if pr.analytic_demands is None:
        # CFG max-path bound: exact_cycles <= budget_cycles
        ok = pr.exact_cycles <= target + 1e-6
        return ok, f"cfg_max_path={pr.exact_cycles} {'<=' if ok else '>'} {target:g} clks"

    td = pr.analytic_demands[0]
    if td.oversample is not None:
        need = d_max * td.oversample
        ok = need <= target + 1e-6
        return ok, f"oversample={td.oversample}*d_max({d_max})={need} {'<=' if ok else '>'} {target:g} clks"

    is_rpt = (td.name == "sync_fd")
    flush_slots = 0 if (d_min >= 3 or is_rpt) else (((3 - d_min) + d_min - 1) // d_min)
    total_slots = td.bundles_per_bit + flush_slots
    avg_clks = total_slots * d_avg
    edge_clks = d_max
    span_clks = max(avg_clks, worst_slots_cycles(gaps, total_slots))
    ok = (avg_clks <= target + 1e-6) and (edge_clks <= target + 1e-6) and (span_clks <= target + 1e-6)
    return ok, f"avg={avg_clks}, d_max={edge_clks}, worst_span={span_clks} vs budget={target:g} clks"


def evaluate_sharp_boundary_probes() -> List[Dict[str, Any]]:
    """Run all 28 sharp boundary probes against both analytical Dual-Bound theorem and compiler."""
    results: List[Dict[str, Any]] = []
    for pr in build_sharp_boundary_probes():
        d_min, d_max, gaps = wheel_gap_stats(pr.wheel, 0)
        analytic_ok, analytic_reason = _eval_dual_bound_div0(pr)

        comp_ok = False
        err_cls: Optional[str] = None
        err_msg: Optional[str] = None
        try:
            compile_protocol(pr.bproto_source, filename=f"{pr.probe_id}.bproto", wheel_override=pr.wheel)
            comp_ok = True
        except CompilerError as exc:
            err_cls = type(exc).__name__
            err_msg = str(exc).splitlines()[0]

        if pr.expect_pass:
            compiler_match = comp_ok
        else:
            compiler_match = (not comp_ok) and (err_cls == "TimingError")
        analytic_match = (analytic_ok == pr.expect_pass)

        results.append({
            "probe_id": pr.probe_id,
            "pair_group": pr.pair_group,
            "bound_type": pr.bound_type,
            "expect_pass": pr.expect_pass,
            "wheel": pr.wheel,
            "d_min": d_min,
            "d_max": d_max,
            "gaps": gaps,
            "exact_cycles": pr.exact_cycles,
            "budget_cycles": pr.budget_cycles,
            "description": pr.description,
            "analytic_schedulable": analytic_ok,
            "analytic_reason": analytic_reason,
            "analytic_match": analytic_match,
            "compile_ok": comp_ok,
            "error_class": err_cls,
            "error_message": err_msg,
            "compiler_match": compiler_match,
            "passed": compiler_match and analytic_match,
        })
    return results


# =============================================================================
# Parallel `iverilog` + `vvp` RTL Execution Engine (4 Workers)
# =============================================================================
def _compile_shared_vvp(tmp_root: Path) -> Path:
    vvp_path = tmp_root / "braavos_v02_w8e.vvp"
    v01_src = _REPO_ROOT / "src"
    v02_rtl = _V02_DIR / "rtl"
    v02_test = _V02_DIR / "test"
    sram_dir = _REPO_ROOT / "test" / "sram_model"
    sources = [
        sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        v01_src / "braavos_host_spi.v",
        v01_src / "braavos_fifo.v",
        v01_src / "braavos_crc.v",
        v01_src / "braavos_byte_engine.v",
        v01_src / "sram_bb.v",
        v02_rtl / "braavos_v02_barrel_core.v",
        v02_rtl / "braavos_v02_pin_fe.v",
        v02_rtl / "braavos_v02_la_fuzzer.v",
        v02_rtl / "braavos_v02_dpll.v",
        v02_rtl / "ext1_pin_glitch_filter.v",
        v02_rtl / "ext2_thread_xbar_dma.v",
        v02_rtl / "ext3_tcam_auto_fuzzer.v",
        v02_rtl / "braavos_pair.v",
        v02_rtl / "braavos_v02_top.v",
        v02_test / "tb_v02.v",
    ]
    subprocess.run(
        [
            "iverilog",
            "-g2005",
            "-DFUNCTIONAL",
            "-DSIM",
            f"-I{v02_rtl}",
            "-s",
            "tb_v02",
            "-o",
            str(vvp_path),
            *(str(s) for s in sources),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    return vvp_path


def _ccfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _run_rtl_shard(
    shard_id: int,
    manifest_dict: Dict[str, Any],
    vvp_path_str: str,
    vpi_entry: str,
    pygpi_bin: str,
    gpi_users: str,
) -> Dict[str, Any]:
    """Execute one shard of protocols + concurrent tuples in its own isolated temp directory."""
    shard_dir = Path(tempfile.mkdtemp(prefix=f"braavos_w8e_shard{shard_id}_"))
    try:
        mpath = shard_dir / "manifest.json"
        opath = shard_dir / "out.json"
        mpath.write_text(json.dumps(manifest_dict), encoding="utf-8")

        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = pygpi_bin
        env["GPI_USERS"] = gpi_users
        env["COCOTB_TEST_MODULES"] = "test_proto_space_adversarial_rtl"
        env["COCOTB_TOPLEVEL"] = "tb_v02"
        env["COCOTB_RESULTS_FILE"] = str(shard_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "WARNING"
        env["W8E_MANIFEST_JSON"] = str(mpath)
        env["W8E_RTL_OUT_JSON"] = str(opath)
        env["PYTHONPATH"] = f"{_THIS_DIR}:{_REPO_ROOT}:{_SW_DIR}:{_SPEC_DIR}:{env.get('PYTHONPATH', '')}"

        proc = subprocess.run(
            ["vvp", "-m", vpi_entry, vvp_path_str],
            cwd=shard_dir,
            env=env,
            capture_output=True,
            text=True,
            timeout=600,
        )
        if not opath.exists():
            raise RuntimeError(
                f"Shard {shard_id} failed without output (rc={proc.returncode}):\n"
                f"STDOUT:\n{proc.stdout[-2000:]}\nSTDERR:\n{proc.stderr[-2000:]}"
            )
        return json.loads(opath.read_text(encoding="utf-8"))
    finally:
        shutil.rmtree(shard_dir, ignore_errors=True)


# =============================================================================
# Top-Level Orchestrator
# =============================================================================
def run_adversarial_proto_space(
    seeds: Tuple[int, ...] = FRESH_SEEDS,
    per_seed: int = 56,
    n_pairs: int = 30,
    n_triples: int = 16,
    n_quads: int = 8,
    workers: int = 4,
    skip_rtl: bool = False,
    json_out: Path = _THIS_DIR / "proto_space_adversarial_results.json",
) -> Dict[str, Any]:
    t0 = time.monotonic()

    # 1. Sample & compile 504 unseen blinded synthetic protocols across 9 fresh seeds
    all_specs: List[ProtocolSpec] = []
    interior_records: List[Dict[str, Any]] = []
    compiled_interior_payload: List[Dict[str, Any]] = []

    for sd in seeds:
        specs_s, _, _ = sample_protocol_space(seed=sd, n_interior=per_seed, n_pairs=0)
        for sp in specs_s:
            # Make proto_id globally unique across seeds
            sp.proto_id = f"S{sd}_{sp.proto_id}"
            all_specs.append(sp)
            sched = check_schedulable(sp)
            src = emit_bproto(sp)
            comp_ok = False
            err_cls: Optional[str] = None
            err_msg: Optional[str] = None
            comp: Optional[CompiledProtocol] = None
            try:
                comp = compile_protocol(src, filename=f"{sp.proto_id}.bproto")
                comp_ok = True
            except CompilerError as exc:
                err_cls = type(exc).__name__
                err_msg = str(exc)

            interior_records.append({
                "proto_id": sp.proto_id,
                "seed": sd,
                "spec": sp.to_summary_dict(),
                "schedulable_predicted": sched.schedulable,
                "compile_ok": comp_ok,
                "compile_error_class": err_cls,
                "compile_error": err_msg,
                "vliw_words_total": comp.total_vliw_insns if comp else 0,
                "packing_ratio": round(comp.packing_ratio, 3) if comp else 0.0,
                "wheel": comp.wheel if comp else None,
                "rtl_executed": False,
                "rtl_pass": False,
                "rtl_error": None,
            })
            if comp is not None:
                compiled_interior_payload.append({
                    "proto_id": sp.proto_id,
                    "spec": asdict(sp),
                    "compiled": comp.to_dict(),
                    "step_clks": {str(tid): tb.step_clks for tid, tb in sorted(comp.threads.items())},
                    "timing_cycles": [r.achieved_cycles for r in comp.timing_reports],
                })

    # 2. Sample & compile 54 random concurrent multi-protocol tuples (30x2-way, 16x3-way, 8x4-way)
    sampled_tuples = sample_concurrent_tuples(
        all_specs, n_pairs=n_pairs, n_triples=n_triples, n_quads=n_quads
    )
    tuple_records: List[Dict[str, Any]] = []
    compiled_tuples_payload: List[Dict[str, Any]] = []
    for t in sampled_tuples:
        comp: CompiledProtocol = t["compiled"]
        sched: SchedulabilityResult = t["schedulability"]
        specs: List[ProtocolSpec] = t["specs"]
        tids_list: List[List[int]] = t["tids_per_member"]
        tuple_records.append({
            "tuple_id": t["tuple_id"],
            "arity": t["arity"],
            "codings": [s.line_coding for s in specs],
            "bus_modes": [s.bus_mode for s in specs],
            "bitrates_bps": [s.bitrate_bps for s in specs],
            "pin_offsets": [s.pin_offset for s in specs],
            "num_threads": len(comp.threads),
            "vliw_words_total": comp.total_vliw_insns,
            "wheel": comp.wheel,
            "schedulable_predicted": sched.schedulable,
            "compile_ok": True,
            "rtl_executed": False,
            "rtl_pass": False,
            "rtl_error": None,
        })
        compiled_tuples_payload.append({
            "tuple_id": t["tuple_id"],
            "arity": t["arity"],
            "compiled": comp.to_dict(),
            "step_clks": {str(tid): tb.step_clks for tid, tb in sorted(comp.threads.items())},
            "timing_by_tid": {str(r.tid): r.achieved_cycles for r in comp.timing_reports},
            "members": [
                {"spec": asdict(sp), "tids": tids_m}
                for sp, tids_m in zip(specs, tids_list)
            ],
        })

    # 3. Evaluate 28 razor-sharp adversarial boundary probes
    boundary_records = evaluate_sharp_boundary_probes()
    t_compile = time.monotonic() - t0

    # 4. Run ALL 504 protocols + 54 concurrent tuples live on RTL in parallel shards!
    rtl_elapsed_s = 0.0
    if not skip_rtl:
        t_rtl0 = time.monotonic()
        shared_tmp = Path(tempfile.mkdtemp(prefix="braavos_w8e_vvp_"))
        try:
            vvp_path = _compile_shared_vvp(shared_tmp)
            vpi_entry = _ccfg("--lib-entry", "vpi", "icarus")
            pygpi_bin = _ccfg("--python-bin")
            gpi_users = f"{_ccfg('--libpython')};{_ccfg('--pygpi-entry-point')}"

            n_shards = max(1, min(workers, len(compiled_interior_payload)))
            shards: List[Dict[str, Any]] = [{"interior": [], "tuples": []} for _ in range(n_shards)]
            for idx, item in enumerate(compiled_interior_payload):
                shards[idx % n_shards]["interior"].append(item)
            for idx, item in enumerate(compiled_tuples_payload):
                shards[idx % n_shards]["tuples"].append(item)

            int_rtl_map: Dict[str, Dict[str, Any]] = {}
            tup_rtl_map: Dict[str, Dict[str, Any]] = {}
            with concurrent.futures.ProcessPoolExecutor(max_workers=n_shards) as ex:
                futs = [
                    ex.submit(
                        _run_rtl_shard,
                        sid,
                        shards[sid],
                        str(vvp_path),
                        vpi_entry,
                        pygpi_bin,
                        gpi_users,
                    )
                    for sid in range(n_shards)
                ]
                for fut in futs:
                    sres = fut.result()
                    for r in sres.get("interior", []):
                        int_rtl_map[r["proto_id"]] = r
                    for r in sres.get("tuples", []):
                        tup_rtl_map[r["tuple_id"]] = r

            for rec in interior_records:
                rr = int_rtl_map.get(rec["proto_id"])
                if rr is not None:
                    rec["rtl_executed"] = True
                    rec["rtl_pass"] = bool(rr["passed"])
                    rec["rtl_error"] = rr.get("error")

            for rec in tuple_records:
                rr = tup_rtl_map.get(rec["tuple_id"])
                if rr is not None:
                    rec["rtl_executed"] = True
                    rec["rtl_pass"] = bool(rr["passed"])
                    rec["rtl_error"] = rr.get("error")
        finally:
            shutil.rmtree(shared_tmp, ignore_errors=True)
        rtl_elapsed_s = time.monotonic() - t_rtl0

    total_elapsed = time.monotonic() - t0

    # Aggregate statistics
    int_comp_pass = sum(1 for r in interior_records if r["compile_ok"])
    int_rtl_pass = sum(1 for r in interior_records if r["rtl_pass"])
    tup_rtl_pass = sum(1 for r in tuple_records if r["rtl_pass"])
    bnd_pass = sum(1 for r in boundary_records if r["passed"])
    bnd_exact_pass = sum(1 for r in boundary_records if r["expect_pass"] and r["passed"])
    bnd_exact_total = sum(1 for r in boundary_records if r["expect_pass"])
    bnd_rej_pass = sum(1 for r in boundary_records if (not r["expect_pass"]) and r["passed"])
    bnd_rej_total = sum(1 for r in boundary_records if not r["expect_pass"])

    by_coding: Dict[str, Dict[str, int]] = {}
    by_seed: Dict[str, Dict[str, int]] = {}
    for r in interior_records:
        for bucket, key in [(by_coding, r["spec"]["line_coding"]), (by_seed, str(r["seed"]))]:
            st = bucket.setdefault(key, {"total": 0, "compile_pass": 0, "rtl_pass": 0})
            st["total"] += 1
            if r["compile_ok"]:
                st["compile_pass"] += 1
            if r["rtl_pass"]:
                st["rtl_pass"] += 1

    by_arity: Dict[str, Dict[str, int]] = {}
    for r in tuple_records:
        key = f"{r['arity']}-way"
        st = by_arity.setdefault(key, {"total": 0, "compile_pass": 0, "rtl_pass": 0})
        st["total"] += 1
        if r["compile_ok"]:
            st["compile_pass"] += 1
        if r["rtl_pass"]:
            st["rtl_pass"] += 1

    by_bound_type: Dict[str, Dict[str, int]] = {}
    for r in boundary_records:
        st = by_bound_type.setdefault(r["bound_type"], {"total": 0, "passed": 0})
        st["total"] += 1
        if r["passed"]:
            st["passed"] += 1

    int_failures = [r for r in interior_records if (not r["compile_ok"]) or (not skip_rtl and not r["rtl_pass"])]
    tup_failures = [r for r in tuple_records if (not r["compile_ok"]) or (not skip_rtl and not r["rtl_pass"])]
    bnd_failures = [r for r in boundary_records if not r["passed"]]

    doc = {
        "benchmark": "wave8e_expanded_adversarial_protocol_space_stress",
        "target_rtl": "tt_um_lucasew0_braavos_v02",
        "clock_hz": F_CLK_HZ,
        "fresh_seeds": list(seeds),
        "workers": workers,
        "summary": {
            "unseen_protocols_total": len(interior_records),
            "unseen_protocols_compile_pass": int_comp_pass,
            "unseen_protocols_rtl_pass": int_rtl_pass,
            "unseen_protocols_rtl_pass_pct": round(100.0 * int_rtl_pass / max(1, len(interior_records)), 2),
            "concurrent_tuples_total": len(tuple_records),
            "concurrent_tuples_compile_pass": len(tuple_records),
            "concurrent_tuples_rtl_pass": tup_rtl_pass,
            "concurrent_tuples_rtl_pass_pct": round(100.0 * tup_rtl_pass / max(1, len(tuple_records)), 2),
            "sharp_boundary_probes_total": len(boundary_records),
            "sharp_boundary_probes_passed": bnd_pass,
            "sharp_boundary_exact_limit_pass": f"{bnd_exact_pass}/{bnd_exact_total}",
            "sharp_boundary_plus1_reject_pass": f"{bnd_rej_pass}/{bnd_rej_total}",
            "sharp_boundary_tightness_pct": round(100.0 * bnd_pass / max(1, len(boundary_records)), 2),
            "compile_elapsed_s": round(t_compile, 2),
            "rtl_elapsed_s": round(rtl_elapsed_s, 2),
            "total_elapsed_s": round(total_elapsed, 2),
            "avg_vliw_words": round(
                sum(r["vliw_words_total"] for r in interior_records if r["compile_ok"]) / max(1, int_comp_pass),
                2,
            ),
            "max_vliw_words": max((r["vliw_words_total"] for r in interior_records), default=0),
        },
        "by_line_coding": by_coding,
        "by_seed": by_seed,
        "concurrent_tuples_by_arity": by_arity,
        "sharp_boundary_by_type": by_bound_type,
        "sharp_boundary_probes": boundary_records,
        "concurrent_tuples": tuple_records,
        "unseen_protocols_failures": int_failures,
        "concurrent_tuples_failures": tup_failures,
        "sharp_boundary_failures": bnd_failures,
    }
    json_out.parent.mkdir(parents=True, exist_ok=True)
    json_out.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    return doc


def main() -> int:
    ap = argparse.ArgumentParser(description="BRAAVOS v0.2 Track 8E Expanded Adversarial Protocol-Space Stress")
    ap.add_argument("--per-seed", type=int, default=56)
    ap.add_argument("--n-pairs", type=int, default=30)
    ap.add_argument("--n-triples", type=int, default=16)
    ap.add_argument("--n-quads", type=int, default=8)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--skip-rtl", action="store_true")
    ap.add_argument("--json-out", type=Path, default=_THIS_DIR / "proto_space_adversarial_results.json")
    args = ap.parse_args()

    doc = run_adversarial_proto_space(
        per_seed=args.per_seed,
        n_pairs=args.n_pairs,
        n_triples=args.n_triples,
        n_quads=args.n_quads,
        workers=args.workers,
        skip_rtl=args.skip_rtl,
        json_out=args.json_out,
    )
    s = doc["summary"]
    print(
        f"Track 8E Expanded Adversarial Protocol-Space Summary:\n"
        f"  Unseen protocols   : {s['unseen_protocols_compile_pass']}/{s['unseen_protocols_total']} compiled, "
        f"{s['unseen_protocols_rtl_pass']}/{s['unseen_protocols_total']} live RTL PASS ({s['unseen_protocols_rtl_pass_pct']}%)\n"
        f"  Concurrent tuples  : {s['concurrent_tuples_rtl_pass']}/{s['concurrent_tuples_total']} live RTL PASS "
        f"({doc['concurrent_tuples_by_arity']})\n"
        f"  Sharp boundary     : {s['sharp_boundary_probes_passed']}/{s['sharp_boundary_probes_total']} "
        f"(exact-limit PASS={s['sharp_boundary_exact_limit_pass']}, +1-cycle REJECT={s['sharp_boundary_plus1_reject_pass']}, "
        f"tightness={s['sharp_boundary_tightness_pct']}%)\n"
        f"  Runtime            : compile={s['compile_elapsed_s']}s, rtl={s['rtl_elapsed_s']}s, total={s['total_elapsed_s']}s\n"
        f"  JSON report        : {args.json_out}"
    )
    if doc["sharp_boundary_failures"]:
        print("  BOUNDARY FAILURES:")
        for b in doc["sharp_boundary_failures"]:
            print(f"    - {b['probe_id']}: expect_pass={b['expect_pass']} comp_ok={b['compile_ok']} analytic={b['analytic_schedulable']} err={b['error_class']}: {b['error_message']}")
    if doc["unseen_protocols_failures"]:
        print(f"  PROTOCOL FAILURES ({len(doc['unseen_protocols_failures'])}):")
        for r in doc["unseen_protocols_failures"][:10]:
            print(f"    - {r['proto_id']}: comp={r['compile_ok']} rtl={r['rtl_pass']} err={r['compile_error'] or r['rtl_error']}")
    if doc["concurrent_tuples_failures"]:
        print(f"  TUPLE FAILURES ({len(doc['concurrent_tuples_failures'])}):")
        for r in doc["concurrent_tuples_failures"][:10]:
            print(f"    - {r['tuple_id']} ({r['arity']}-way): err={r['rtl_error']}")

    ok = (
        len(doc["sharp_boundary_failures"]) == 0
        and len(doc["unseen_protocols_failures"]) == 0
        and len(doc["concurrent_tuples_failures"]) == 0
    )
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
