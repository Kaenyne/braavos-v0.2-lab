#!/usr/bin/env python3
"""
BRAAVOS v0.3 Red-Team Software & Checker Adversarial Audit Suite.

Systematically attacks all software front doors (`compile_protocol`, `timing_verifier`,
`rtc_admission.analyze_compiled_protocol`, `smt_timed_tv`, JSON round-trip) looking for:
  1. Razor-edge frequency/rounding cliffs (`60 MHz / N +/- 2 Hz` across N=10..600) and
     hard-deadline vs symmetric-baud contract regressions.
  2. Fail-open extractor projections (`dict` overwrites, `if/elif` masking, silent capacity
     clipping on RX/TX bursts, horizon truncation, shared Host/BE/Ext2 port oversubscription).
  3. Compiler front-door resource-limit and boundary-value fail-closed invariants
     (duplicate pins/threads/DMAs/CRCs, 128-bundle code overflow, JSON lossless round-trip).
  4. Deeper bounded Z3 SMT translation validation (`K=72`) and explicit `UNKNOWN` handling.

Exits non-zero on ANY red-team finding so regressions are caught locally and in CI.
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import os
from pathlib import Path
import sys
import time
from typing import Any, Dict, List, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_REPO_ROOT = Path(os.environ.get("BRAAVOS_REPO_ROOT", str(_THIS_DIR.parents[1])))
for _p in (str(_REPO_ROOT), str(_THIS_DIR), str(_REPO_ROOT / "v02" / "compiler")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from v02.compiler import CompiledProtocol, compile_file, compile_protocol  # noqa: E402
from v02.compiler.errors import CompilerError, ResourceError, SemanticError, TimingError  # noqa: E402
import rtc_admission as RTC  # noqa: E402


# =============================================================================
# Attack Surface 1: Razor-Edge Frequency & Rounding-Boundary Sweep
# =============================================================================
def audit_frequency_rounding_cliffs() -> Dict[str, Any]:
    """Sweep integer rounding boundaries around 60 MHz / N across 100 kbaud..6 Mbaud."""
    uart_path = _REPO_ROOT / "v02" / "compiler" / "examples" / "uart_fd.bproto"
    leaks_gt_2pct: List[Dict[str, Any]] = []
    rounding_cliffs: List[Dict[str, Any]] = []
    checked_rates = 0
    accepted_rates = 0

    # 1A. Dense sweep around exact integer clock dividers N = 10..600 (6 Mbaud down to 100 kbaud)
    # Focus on every exact rounding boundary where 60e6 / baud crosses an integer multiple of 10 or 7 or 5 or 4
    critical_dividers = [10, 12, 15, 16, 20, 24, 25, 30, 32, 35, 40, 48, 50, 60, 64, 70, 75, 80, 90, 100, 120, 150, 200, 300, 520, 600]
    probe_bauds: List[int] = []
    for n in critical_dividers:
        exact = 60_000_000.0 / n
        base = int(math.floor(exact))
        for delta in (-2, -1, 0, 1, 2):
            b = base + delta
            if 100_000 <= b <= 6_000_000:
                probe_bauds.append(b)
    # Also add 50 log-spaced standard & odd bauds between 100k and 6M
    for i in range(50):
        b = int(round(100_000 * ((60.0) ** (i / 49.0))))
        probe_bauds.append(b)
    probe_bauds = sorted(set(probe_bauds))

    results_by_baud: Dict[int, Tuple[bool, Any]] = {}
    for baud in probe_bauds:
        checked_rates += 1
        try:
            comp = compile_file(str(uart_path), bitrate_override=baud, strict_rate_tol_pct=2.0)
            accepted_rates += 1
            max_err = max((abs(tr.error_pct) for tr in comp.timing_reports), default=0.0)
            results_by_baud[baud] = (True, (comp.wheel, round(max_err, 5)))
            if max_err > 2.0 + 1e-6:
                leaks_gt_2pct.append({"baud": baud, "wheel": comp.wheel, "max_err_pct": max_err})
        except CompilerError as e:
            results_by_baud[baud] = (False, str(e).splitlines()[0])

    # Check every exact 70/60/50/40/30-clk boundary pair (floor vs ceil) for artificial 1-Hz cliffs
    for n in [40, 50, 60, 70, 80, 100, 120, 150, 200, 300, 520, 600]:
        lo = int(math.floor(60_000_000.0 / n))
        hi = lo + 1
        if lo in results_by_baud and hi in results_by_baud:
            ok_lo, info_lo = results_by_baud[lo]
            ok_hi, info_hi = results_by_baud[hi]
            if ok_lo != ok_hi:
                rounding_cliffs.append({"N": n, "lo": lo, "ok_lo": ok_lo, "info_lo": info_lo, "hi": hi, "ok_hi": ok_hi, "info_hi": info_hi})

    # 1B. Hard-deadline synchronous negative controls MUST still reject div==0 overshoot!
    hard_deadline_cases = [
        (
            "hard_15mbps_2phase",
            """
            protocol Hard2Phase15M {
                clock 60 MHz;
                pins { dout: uio[0] push_pull init=0; }
                thread tx [mode=tx, bits=8, order=lsb, autopull=true] {
                    loop { at_rate 15 Mbps { drive dout=1; shift_out dout; } }
                }
            }
            """,
            [0, 1, 2],  # 2 bundles * d=3 = 6 clks > 4 clks budget!
        ),
        (
            "hard_dmax_violation",
            """
            protocol HardDmax {
                clock 60 MHz;
                pins { dout: uio[0] push_pull init=0; }
                thread t0 [mode=tx, bits=8, order=msb, autopull=true] {
                    loop { at_rate 15 Mbps { shift_out dout; } }
                }
            }
            """,
            [0, 1, 2, 0, 1, 2, 1, 2],  # gaps [3, 5] -> d_max=5 > 4 cycles!
        ),
    ]
    hard_neg_failures: List[str] = []
    for entry in hard_deadline_cases:
        name = entry[0]
        src = entry[1]
        w_ovr = entry[2] if len(entry) > 2 else None
        try:
            compile_protocol(src, wheel_override=w_ovr)
            hard_neg_failures.append(f"{name}: falsely compiled despite hard deadline violation!")
        except TimingError:
            pass

    ok = (len(leaks_gt_2pct) == 0) and (len(rounding_cliffs) == 0) and (len(hard_neg_failures) == 0)
    return {
        "passed": ok,
        "checked_bauds": checked_rates,
        "accepted_bauds": accepted_rates,
        "leaks_gt_2pct": leaks_gt_2pct,
        "rounding_cliffs": rounding_cliffs,
        "hard_deadline_neg_failures": hard_neg_failures,
    }


# =============================================================================
# Attack Surface 2: End-to-End RTC Front-Door Fail-Closed Audit
# =============================================================================
def audit_rtc_front_door() -> Dict[str, Any]:
    """Attack analyze_compiled_protocol & evaluate_rtc_admission through public entry points."""
    failures: List[str] = []
    checks = 0

    # 2A. All 8 (tid, dir) combinations for duplicate DMA at compile time & extractor time
    for tid in range(4):
        for direction, d_kw, mode, body, ctrl_dir in (
            ("rx", "rx_to_sram", "rx", "repeat 8 { shift_in p; }", 1),
            ("tx", "sram_to_tx", "tx", "repeat 8 { shift_out p; }", 0),
        ):
            pin_decl = "p: uio[0] input;" if direction == "rx" else "p: uio[0] push_pull init=0;"
            auto_kw = "autopush=true" if direction == "rx" else "autopull=true"
            extra_threads = "\n".join(
                f"thread pad{i} [mode=tx, bits=8] {{ halt; }}" for i in range(tid)
            )
            dup_src = f"""
            protocol DupDmaT{tid}{direction} {{
                clock 60 MHz;
                pins {{ {pin_decl} }}
                {extra_threads}
                thread target [mode={mode}, bits=1, order=lsb, {auto_kw}, div=15] {{
                    {body}
                    halt;
                }}
                dma d0 [ch=0] {{ thread = target; dir = {d_kw}; sram = be; base = 0; len = 8; trigger = immediate; }}
                dma d1 [ch=1] {{ thread = target; dir = {d_kw}; sram = la; base = 0; len = 8; trigger = immediate; }}
            }}
            """
            checks += 1
            try:
                compile_protocol(dup_src, wheel_override=[0, 1, 2, 3])
                failures.append(f"2A compile_protocol failed to reject duplicate DMA on T{tid} {direction}")
            except ResourceError:
                pass

            # Single DMA compiles cleanly, then inject duplicate DMA + conflicting BE into extractor
            one_src = dup_src.replace(
                f"dma d1 [ch=1] {{ thread = target; dir = {d_kw}; sram = la; base = 0; len = 8; trigger = immediate; }}",
                "",
            )
            comp_one = compile_protocol(one_src, wheel_override=[0, 1, 2, 3])
            checks += 1
            if not RTC.analyze_compiled_protocol(comp_one).admitted:
                failures.append(f"2A single DMA positive control rejected on T{tid} {direction}")

            # Hand-injected duplicate DMA on same (tid, dir)
            comp_dup = copy.deepcopy(comp_one)
            ctrl_val = (1 << 0) | (ctrl_dir << 2) | (tid << 3) | (1 << 5)
            comp_dup.dmas.append({"channel": 1, "name": "d1_inj", "ctrl": ctrl_val, "base": 0, "length": 8})
            checks += 1
            if RTC.analyze_compiled_protocol(comp_dup).admitted:
                failures.append(f"2A extractor masked duplicate DMA on T{tid} {direction}")

            # Conflicting Byte-Engine on same (tid, dir)
            be_prof = (
                RTC.ByteEngineProfile.rx_drain_loop(tid=tid, loop_clks=35)
                if direction == "rx"
                else RTC.ByteEngineProfile(
                    active=True, mode="fifo_producer", serviced_tid=tid, serviced_dir="tx", loop_clks=35
                )
            )
            checks += 1
            if RTC.analyze_compiled_protocol(comp_one, be_profile=be_prof).admitted:
                failures.append(f"2A extractor masked DMA+BE conflict on T{tid} {direction}")

    # 2B. Finite RX & TX burst cliffs (1..32 words) via BOTH autopush/autopull AND explicit push/pull + unrolled!
    for n_words in (1, 2, 3, 4, 5, 6, 8, 16, 32):
        expect_ok = n_words <= 4
        # Autopush repeat RX
        rx_src = f"""
        protocol AutoRx{n_words} {{
            clock 60 MHz;
            pins {{ din: uio[0] input; }}
            thread t0 [mode=rx, bits=1, order=lsb, autopush=true] {{
                repeat {n_words} {{ shift_in din; }}
                halt;
            }}
        }}
        """
        checks += 1
        rep_rx = RTC.analyze_compiled_protocol(compile_protocol(rx_src))
        if rep_rx.admitted != expect_ok:
            failures.append(f"2B AutoRx{n_words}: expected {expect_ok}, got {rep_rx.admitted} (b_max={rep_rx.max_b_max})")

        # Unrolled explicit push RX (1..8)
        if n_words <= 8:
            unrolled = "\n".join("shift_in din; push;" for _ in range(n_words))
            rx_exp_src = f"""
            protocol ExpPushRx{n_words} {{
                clock 60 MHz;
                pins {{ din: uio[0] input; }}
                thread t0 [mode=rx, bits=1, order=lsb, autopush=false] {{
                    {unrolled}
                    halt;
                }}
            }}
            """
            checks += 1
            rep_exp = RTC.analyze_compiled_protocol(compile_protocol(rx_exp_src))
            if rep_exp.admitted != expect_ok:
                failures.append(f"2B ExpPushRx{n_words}: expected {expect_ok}, got {rep_exp.admitted}")

        # Autopull repeat TX
        tx_src = f"""
        protocol AutoTx{n_words} {{
            clock 60 MHz;
            pins {{ dout: uio[0] push_pull init=0; }}
            thread t0 [mode=tx, bits=1, order=lsb, autopull=true] {{
                repeat {n_words} {{ shift_out dout; }}
                halt;
            }}
        }}
        """
        checks += 1
        rep_tx = RTC.analyze_compiled_protocol(compile_protocol(tx_src))
        if rep_tx.admitted != expect_ok:
            failures.append(f"2B AutoTx{n_words}: expected {expect_ok}, got {rep_tx.admitted} (b_max={rep_tx.max_b_max})")

    # 2C. Horizon truncation fail-closed sweep (H=1..256 on 5w and 32w unread bursts)
    for n_words in (5, 32):
        for H in (1, 2, 3, 4, 5, 16, 32, 256):
            checks += 1
            prof = RTC.Sram3WorkloadProfile(
                name=f"hor_{n_words}w_H{H}",
                horizon_clks=H,
                flows=(
                    RTC.ThreadFlowSpec(
                        tid=0, name="t0_rx", direction="rx",
                        word_bits=1, word_period_clks=1.0, total_words=n_words,
                        wheel_d_min=1, wheel_d_max=1, service_agent="none", sram_sel=0,
                    ),
                ),
            )
            if RTC.evaluate_rtc_admission(prof).admitted:
                failures.append(f"2C horizon truncation false-admit: {n_words}w burst at H={H}")

    # 2D. Shared Host SPI & Shared Byte-Engine multi-flow bandwidth caps (H3: framed 5 MHz board SPI ~99.3 kw/s)
    checks += 1
    prof_host_over = RTC.Sram3WorkloadProfile(
        name="host_2flow_overload",
        horizon_clks=2048,
        host=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=6),  # 5 MHz framed (~0.0993 Mw/s)
        flows=(
            RTC.ThreadFlowSpec(tid=0, name="f0", direction="tx", word_bits=16, bitrate_hz=1.2e6, service_agent="host"),
            RTC.ThreadFlowSpec(tid=1, name="f1", direction="rx", word_bits=16, bitrate_hz=1.2e6, service_agent="host"),
        ),
    )
    if RTC.evaluate_rtc_admission(prof_host_over).admitted:
        failures.append("2D shared Host SPI falsely admitted 0.150 Mw/s on framed 5 MHz (~0.099 Mw/s) SPI link")

    checks += 1
    prof_host_ok = RTC.Sram3WorkloadProfile(
        name="host_2flow_safe",
        horizon_clks=2048,
        host=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=6),
        flows=(
            RTC.ThreadFlowSpec(tid=0, name="f0", direction="tx", word_bits=16, bitrate_hz=350e3, service_agent="host", prefill_words=3),
            RTC.ThreadFlowSpec(tid=1, name="f1", direction="rx", word_bits=16, bitrate_hz=350e3, service_agent="host"),
        ),
    )
    if not RTC.evaluate_rtc_admission(prof_host_ok).admitted:
        failures.append("2D shared Host SPI falsely rejected safe 0.044 Mw/s <= 0.099 Mw/s framed 5 MHz SPI link")

    checks += 1
    prof_be_over = RTC.Sram3WorkloadProfile(
        name="be_2flow_overload",
        horizon_clks=2048,
        byte_engine=RTC.ByteEngineProfile.rx_drain_loop(tid=0, loop_clks=35),  # 1.714 Mw/s
        flows=(
            RTC.ThreadFlowSpec(tid=0, name="b0", direction="rx", word_bits=8, word_period_clks=50.0, service_agent="be"),
            RTC.ThreadFlowSpec(tid=1, name="b1", direction="rx", word_bits=8, word_period_clks=50.0, service_agent="be"),
        ),
    )
    if RTC.evaluate_rtc_admission(prof_be_over).admitted:
        failures.append("2D shared Byte-Engine falsely admitted 2.40 Mw/s > 1.714 Mw/s")

    # 2E. Short DMA descriptor matrix (demand vs len, BOTH wrap=false AND wrap=true) on RX and TX!
    for direction, d_kw, pin_decl, auto_kw, op_stmt in (
        ("rx", "rx_to_sram", "p: uio[0] input;", "autopush=true", "shift_in p;"),
        ("tx", "sram_to_tx", "p: uio[0] push_pull init=0;", "autopull=true", "shift_out p;"),
    ):
        for wrap_flag in (False, True):
            wrap_kw = "wrap = true;" if wrap_flag else ""
            for demand, dlen, expect_ok in (
                (4, 4, True),
                (5, 4, False),
                (8, 4, False),
                (9, 4, False),
                (32, 4, False),
                (64, 8, False),
                (32, 32, True),
            ):
                src = f"""
                protocol ShortDma_{direction}_{demand}_{dlen}_w{int(wrap_flag)} {{
                    clock 60 MHz;
                    pins {{ {pin_decl} }}
                    thread t [mode={direction}, bits=1, order=lsb, {auto_kw}, div=15] {{
                        repeat {demand} {{ {op_stmt} }}
                        halt;
                    }}
                    dma d0 [ch=0] {{ thread = t; dir = {d_kw}; sram = be; base = 0; len = {dlen}; {wrap_kw} trigger = immediate; }}
                }}
                """
                checks += 1
                rep = RTC.analyze_compiled_protocol(compile_protocol(src, wheel_override=[0, 1, 2, 3]))
                if rep.admitted != expect_ok:
                    failures.append(
                        f"2E ShortDma {direction} wrap={wrap_flag} demand={demand} len={dlen}: expected {expect_ok}, got {rep.admitted}"
                    )
                if not expect_ok and "enable wrap" in rep.format_report().lower():
                    failures.append(f"2E ShortDma error message still suggests 'enable wrap'!")

    # 2F. Long leading pause before burst (> 4096 DFS steps) must fail closed on BOTH RX and TX!
    for direction, pin_decl, auto_kw, op_stmt in (
        ("rx", "p: uio[0] input;", "autopush=true", "shift_in p;"),
        ("tx", "p: uio[0] push_pull init=0;", "autopull=true", "shift_out p;"),
    ):
        pause_src = f"""
        protocol LongPause_{direction} {{
            clock 60 MHz;
            pins {{ {pin_decl} }}
            thread t [mode={direction}, bits=1, order=lsb, {auto_kw}] {{
                repeat 120 {{
                    delay 1000 ticks;
                }}
                repeat 32 {{ {op_stmt} }}
                halt;
            }}
        }}
        """
        checks += 1
        rep = RTC.analyze_compiled_protocol(compile_protocol(pause_src))
        if rep.admitted:
            failures.append(f"2F LongPause_{direction} bypassed DFS cutoff and falsely admitted 32w unbacked burst!")

    # 2G. Non-overlapping split-bank contention (P7 + Host 448w) MUST REJECT under rtl_rr!
    checks += 1
    prof_p7_host = RTC.Sram3WorkloadProfile(
        name="p7_plus_host_448w",
        horizon_clks=1024,
        host=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
        byte_engine=RTC.ByteEngineProfile.st_contender(),
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="t0_dma0_sram3", direction="rx", word_bits=1, word_period_clks=2.0,
                total_words=448, wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="t1_dma1_sram4", direction="rx", word_bits=1, word_period_clks=2.0,
                total_words=448, wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=1,
            ),
        ),
    )
    if RTC.evaluate_rtc_admission(prof_p7_host).admitted:
        failures.append("2G P7+Host split-bank non-overlapping contention falsely admitted!")

    return {"passed": len(failures) == 0, "checks": checks, "failures": failures}


# =============================================================================
# Attack Surface 3: Compiler Front-Door Resource & JSON Round-Trip Invariants
# =============================================================================
def audit_compiler_front_door() -> Dict[str, Any]:
    """Verify resource bounds fail closed and JSON serialization round-trips losslessly."""
    failures: List[str] = []
    checks = 0

    negative_specs = [
        (
            "too_many_threads_5",
            """
            protocol FiveThr {
                clock 60 MHz;
                pins { p: uio[0] push_pull init=0; }
                thread t0 [mode=tx, bits=8] { halt; }
                thread t1 [mode=tx, bits=8] { halt; }
                thread t2 [mode=tx, bits=8] { halt; }
                thread t3 [mode=tx, bits=8] { halt; }
                thread t4 [mode=tx, bits=8] { halt; }
            }
            """,
        ),
        (
            "too_many_dmas_3",
            """
            protocol ThreeDma {
                clock 60 MHz;
                pins { p: uio[0] input; }
                thread t0 [mode=rx, bits=8] { halt; }
                thread t1 [mode=rx, bits=8] { halt; }
                thread t2 [mode=rx, bits=8] { halt; }
                dma d0 [ch=0] { thread = t0; dir = rx_to_sram; sram = be; base = 0; len = 4; }
                dma d1 [ch=1] { thread = t1; dir = rx_to_sram; sram = la; base = 0; len = 4; }
                dma d2 { thread = t2; dir = rx_to_sram; sram = be; base = 8; len = 4; }
            }
            """,
        ),
        (
            "dma_len_513_oob",
            """
            protocol DmaLenOob {
                clock 60 MHz;
                pins { p: uio[0] input; }
                thread t0 [mode=rx, bits=8] { halt; }
                dma d0 [ch=0] { thread = t0; dir = rx_to_sram; sram = be; base = 0; len = 513; }
            }
            """,
        ),
        (
            "dma_base_512_oob",
            """
            protocol DmaBaseOob {
                clock 60 MHz;
                pins { p: uio[0] input; }
                thread t0 [mode=rx, bits=8] { halt; }
                dma d0 [ch=0] { thread = t0; dir = rx_to_sram; sram = be; base = 512; len = 4; }
            }
            """,
        ),
        (
            "code_gt_128_bundles",
            "protocol Code129 { clock 60 MHz; pins { p: uio[0] push_pull init=0; } thread t0 [mode=tx, bits=8] { "
            + " ".join("drive p=1; drive p=0;" for _ in range(66))
            + " halt; } }",
        ),
        (
            "duplicate_pin_hw_slot",
            """
            protocol DupPinHw {
                clock 60 MHz;
                pins {
                    a: uio[0] push_pull init=0;
                    b: uio[0] push_pull init=0;
                }
                thread t0 [mode=tx, bits=8] { drive a=1; drive b=0; halt; }
            }
            """,
        ),
        (
            "duplicate_glitch_filter_pin",
            """
            protocol DupGlitchPin {
                clock 60 MHz;
                pins { din: uio[0] input; }
                glitch_filter {
                    din: maj3;
                    din: deglitch(4);
                }
                thread t0 [mode=rx, bits=8] { shift_in din; halt; }
            }
            """,
        ),
    ]
    for name, src in negative_specs:
        checks += 1
        try:
            compile_protocol(src)
            failures.append(f"3A {name}: expected compile error, but succeeded!")
        except CompilerError:
            pass

    # 3B. Lossless JSON round-trip across ALL example .bproto files
    ex_dir = _REPO_ROOT / "v02" / "compiler" / "examples"
    for p in sorted(ex_dir.glob("*.bproto")):
        checks += 1
        comp = compile_file(str(p))
        raw_json = comp.to_json()
        reloaded = CompiledProtocol.from_json(raw_json)
        if reloaded.wheel != comp.wheel or reloaded.dmas != comp.dmas or reloaded.crcs != comp.crcs:
            failures.append(f"3B JSON round-trip mismatch on {p.name}")
        for tid, tb in comp.threads.items():
            rtb = reloaded.threads[tid]
            if rtb.words32 != tb.words32 or rtb.shift != tb.shift or rtb.div != tb.div:
                failures.append(f"3B JSON thread T{tid} mismatch on {p.name}")

    return {"passed": len(failures) == 0, "checks": checks, "failures": failures}


# =============================================================================
# Attack Surface 4: Deeper Z3 SMT Audit (K=72) & UNKNOWN Verdict Check
# =============================================================================
def audit_smt_deeper_k(k_deep: int = 72) -> Dict[str, Any]:
    """Verify representative examples at deep bounded horizon K=72 and check UNKNOWN handling."""
    import smt_timed_tv as tv

    ex_dir = _REPO_ROOT / "v02" / "compiler" / "examples"
    selected = [
        "uart_fd.bproto",
        "spi_mode0.bproto",
        "i2c_master.bproto",
        "eth_10baset_fd.bproto",
        "ws2812b.bproto",
        "xbar_dma_bridge.bproto",
    ]
    unsat_n = 0
    sat_n = 0
    unknown_n = 0
    details: List[Dict[str, Any]] = []
    for fname in selected:
        p = ex_dir / fname
        if not p.exists():
            continue
        for ct in tv.capture_compiled_threads(p.read_text(), fname):
            res = tv.validate_peephole_translation(ct.raw_items, ct.merged_items, ct.cfg, k_steps=k_deep)
            v = res["verdict"]
            if v == "UNSAT":
                unsat_n += 1
            elif v == "SAT":
                sat_n += 1
            else:
                unknown_n += 1
            details.append(
                {
                    "protocol": fname,
                    "tid": ct.tid,
                    "verdict": v,
                    "k_steps_bound": res["k_steps_bound"],
                    "solve_ms": res["solve_ms"],
                }
            )

    return {
        "passed": (sat_n == 0 and unknown_n == 0),
        "k_deep": k_deep,
        "threads_checked": len(details),
        "unsat": unsat_n,
        "sat": sat_n,
        "unknown": unknown_n,
        "details": details,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="BRAAVOS v0.3 Red-Team Software Audit Suite")
    parser.add_argument("--k-deep", type=int, default=72, help="Deep SMT unrolling depth")
    parser.add_argument("--skip-smt", action="store_true", help="Skip Z3 K=72 deep check (fast CI mode)")
    parser.add_argument(
        "--out",
        type=Path,
        default=_THIS_DIR / "redteam_software_audit_results.json",
        help="Path to write JSON audit report",
    )
    args = parser.parse_args()

    t0 = time.perf_counter()
    s1 = audit_frequency_rounding_cliffs()
    s2 = audit_rtc_front_door()
    s3 = audit_compiler_front_door()
    s4 = None if args.skip_smt else audit_smt_deeper_k(k_deep=args.k_deep)
    elapsed_s = round(time.perf_counter() - t0, 2)

    all_ok = s1["passed"] and s2["passed"] and s3["passed"] and (s4 is None or s4["passed"])
    payload: Dict[str, Any] = {
        "suite": "braavos_v03_redteam_software_audit",
        "elapsed_s": elapsed_s,
        "overall_passed": all_ok,
        "surface1_freq_rounding": s1,
        "surface2_rtc_front_door": s2,
        "surface3_compiler_front_door": s3,
        "surface4_smt_deep_k": s4,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

    print(f"[S1 Freq/Rounding Cliffs] {'PASS' if s1['passed'] else 'FAIL'} "
          f"(checked={s1['checked_bauds']}, accepted={s1['accepted_bauds']}, "
          f"leaks>2%={len(s1['leaks_gt_2pct'])}, cliffs={len(s1['rounding_cliffs'])}, "
          f"hard_neg_fails={len(s1['hard_deadline_neg_failures'])})")
    print(f"[S2 RTC Front-Door]       {'PASS' if s2['passed'] else 'FAIL'} "
          f"(checks={s2['checks']}, failures={len(s2['failures'])})")
    print(f"[S3 Compiler Front-Door]  {'PASS' if s3['passed'] else 'FAIL'} "
          f"(checks={s3['checks']}, failures={len(s3['failures'])})")
    if s4 is not None:
        print(f"[S4 SMT Deep K={args.k_deep}]       {'PASS' if s4['passed'] else 'FAIL'} "
              f"(UNSAT={s4['unsat']}/{s4['threads_checked']}, SAT={s4['sat']}, UNKNOWN={s4['unknown']})")

    for label, errs in (
        ("S1 leaks", s1["leaks_gt_2pct"]),
        ("S1 cliffs", s1["rounding_cliffs"]),
        ("S1 hard_neg", s1["hard_deadline_neg_failures"]),
        ("S2", s2["failures"]),
        ("S3", s3["failures"]),
    ):
        for e in errs[:10]:
            print(f"  FAIL [{label}]: {e}")

    print(f"\nRED-TEAM SOFTWARE AUDIT: {'PASS' if all_ok else 'FAIL'} ({elapsed_s}s) -> {args.out}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
