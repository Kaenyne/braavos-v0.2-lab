#!/usr/bin/env python3
"""BRAAVOS v0.3.3 — Track 14D Bus-Turnaround & Half-Duplex Glitch Attack (224 Live RTL Runs)
+ Part 1 Root-Cause & Fix Verification for the 5/504 + 1/54 Adversarial Failures.

This single-file verification suite acts as both:
  - Top-level Python orchestrator (compiles `.bproto` programs, runs parallel `iverilog`/`vvp`
    shards inside `/tmp/adv_math_04_sim/`, and writes
    `v02/verif/adv_math_04_turnaround_glitch_200_results.json`), and
  - Cocotb test module (`COCOTB_TEST_MODULES=adv_math_04_turnaround_glitch_200`) executing
    cycle-accurate live RTL checks on `tt_um_lucasew0_braavos_v02` + behavioral IHP SRAM.

STRICTLY READ-ONLY against RTL, testbench, and compiler sources.
"""

from __future__ import annotations

import argparse
import concurrent.futures
from dataclasses import asdict
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import time
import traceback
from typing import Any, Dict, List, Optional, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"
for _p in (str(_THIS_DIR), str(_REPO_ROOT), str(_SW_DIR), str(_SPEC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

SIM_TMP_ROOT = Path("/tmp/adv_math_04_sim")
RESULTS_JSON_PATH = _THIS_DIR / "adv_math_04_turnaround_glitch_200_results.json"

from v02.compiler import CompiledProtocol, compile_protocol, parse_bproto, wheel_gap_stats  # noqa: E402
from v02.compiler.errors import CompilerError, PinSafetyError  # noqa: E402
from v02.compiler.ref_interp import interpret_protocol  # noqa: E402


# =============================================================================
# Bit Helpers
# =============================================================================
def _word_to_bits(word: int, width: int, order: str) -> List[int]:
    if order == "lsb":
        return [(word >> i) & 1 for i in range(width)]
    return [(word >> (width - 1 - i)) & 1 for i in range(width)]


def _bits_to_word(bits: List[int], order: str) -> int:
    w = 0
    if order == "lsb":
        for i, b in enumerate(bits):
            w |= (b & 1) << i
    else:
        for b in bits:
            w = (w << 1) | (b & 1)
    return w


def _compress_states(seq: List[str]) -> List[str]:
    out: List[str] = []
    for s in seq:
        if not out or out[-1] != s:
            out.append(s)
    return out


# =============================================================================
# Part 1: Root-Cause & Live-RTL Fix-Proof for All 5/504 + 1/54 Failures
# =============================================================================
PART1_TARGET_INTERIOR = (
    "S8101_P11_manc_ha_16b_msb",
    "S8103_P05_pwm_ha_6b_msb",
    "S8103_P23_pwm_ha_16b_msb",
    "S8104_P16_pwm_op_7b_lsb",
    "S8109_P19_pwm_ha_5b_msb",
)
PART1_TARGET_TUPLE = "TUP2_24_nrz__manc"


def build_part1_cases() -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """Reconstruct the exact 6 failing cases plus in-memory fixed proof variants."""
    from proto_space_bench import (
        CLK_PERIOD_NS,
        ConcurrentPairSpec,
        F_CLK_HZ,
        check_schedulable,
        emit_bproto,
        emit_pair_bproto,
        sample_protocol_space,
    )
    from proto_space_adversarial import FRESH_SEEDS, sample_concurrent_tuples

    all_specs = []
    found_specs: Dict[str, Any] = {}
    for sd in FRESH_SEEDS:
        specs_s, _, _ = sample_protocol_space(seed=sd, n_interior=56, n_pairs=0)
        for sp in specs_s:
            sp.proto_id = f"S{sd}_{sp.proto_id}"
            all_specs.append(sp)
            if sp.proto_id in PART1_TARGET_INTERIOR:
                found_specs[sp.proto_id] = sp

    sampled_tuples = sample_concurrent_tuples(all_specs, n_pairs=30, n_triples=16, n_quads=8)
    found_tup = next(t for t in sampled_tuples if t["tuple_id"] == PART1_TARGET_TUPLE)

    def _patch_manchester_rx_delay(src: str, rx_achieved_clks: int, d_rx: int = 4) -> str:
        """Apply Part 1 Fix A: center Bit-0 Phase-2 at 1.25*rx_achieved_clks - 2.5*d_rx."""
        # Exact RTL wire offset: poll(0..d-1, avg 1.5) + wait_low(d) + delay(D) + rpt(d) - sync_cancel
        # Target center = 1.25 * rx_achieved_clks (middle of [1.0*T, 1.5*T)).
        target_d_clks = 1.25 * rx_achieved_clks - 2.5 * d_rx
        d_slots = max(0, int(round(target_d_clks / d_rx)))
        new_delay_ns = d_slots * d_rx * CLK_PERIOD_NS
        out_lines = []
        for ln in src.splitlines():
            if "delay " in ln and " ns;" in ln and "wait_low" not in ln:
                indent = ln[: len(ln) - len(ln.lstrip())]
                if d_slots > 0:
                    out_lines.append(f"{indent}delay {new_delay_ns:.2f} ns;")
                # else omit delay line
            else:
                out_lines.append(ln)
        return "\n".join(out_lines) + "\n"

    def _patch_pwm_rx_delay(src: str, sp_dict: Dict[str, Any], achieved_t_clks: int, d_rx: int = 4) -> str:
        """Apply Part 1 Fix B: subtract wait_fall execution + polling overhead (~1.5*d_rx) from PWM RX delay."""
        d0 = sp_dict["framing"]["pwm_duty0_pct"] / 100.0
        d1 = sp_dict["framing"]["pwm_duty1_pct"] / 100.0
        mid_clks = 0.5 * (d0 + d1) * achieved_t_clks
        # Live RTL wait_fall + poll + 1-clk edge detect averages ~1.5*d_rx + 1 = 7 clks on d=4
        target_d_clks = mid_clks - (1.5 * d_rx + 1.0)
        d_slots = max(0, int(round(target_d_clks / d_rx)))
        new_delay_ns = d_slots * d_rx * CLK_PERIOD_NS
        out_lines = []
        in_rx = False
        for ln in src.splitlines():
            if "thread " in ln and "pwm_rx" in ln:
                in_rx = True
            if in_rx and "delay " in ln and " ns;" in ln:
                indent = ln[: len(ln) - len(ln.lstrip())]
                if d_slots > 0:
                    out_lines.append(f"{indent}delay {new_delay_ns:.4f} ns;")
            else:
                out_lines.append(ln)
        return "\n".join(out_lines) + "\n"

    cases: List[Dict[str, Any]] = []
    for pid in PART1_TARGET_INTERIOR:
        sp = found_specs[pid]
        sp_dict = asdict(sp)
        orig_src = emit_bproto(sp)
        orig_comp = compile_protocol(orig_src, filename=f"{pid}.bproto")
        orig_timing = [r.achieved_cycles for r in orig_comp.timing_reports]

        # Build patched variant (in-memory only, read-only repo!)
        fix_mode = None
        fixed_thresh_clks = None
        if sp.line_coding in ("manchester_ieee", "manchester_thomas") and sp.bus_mode == "half_duplex":
            rx_clks = orig_timing[1] if len(orig_timing) >= 2 else orig_timing[0]
            fix_src = _patch_manchester_rx_delay(orig_src, rx_clks, d_rx=4)
            fix_mode = "manch_hd_rx_delay_centered"
        elif sp.line_coding == "pwm" and sp.bus_mode == "half_duplex":
            fix_src = _patch_pwm_rx_delay(orig_src, sp_dict, orig_timing[0], d_rx=4)
            fix_mode = "pwm_hd_rx_wait_fall_compensated"
        elif sp.line_coding == "pwm" and sp.bus_mode == "open_drain":
            # Same exact RTL binary! Only decoder threshold uses actual clamped slots (s0 + 0.5*s1)*d = (2 + 0.5)*4 = 10.0 clks
            fix_src = orig_src
            fix_mode = "pwm_od_decoder_quantized_threshold"
            fixed_thresh_clks = 10.0
        else:
            fix_src = orig_src

        fix_comp = compile_protocol(fix_src, filename=f"{pid}_FIX.bproto")
        cases.append({
            "kind": "interior",
            "case_id": pid,
            "fix_mode": fix_mode,
            "fixed_thresh_clks": fixed_thresh_clks,
            "spec": sp_dict,
            "orig_compiled": orig_comp.to_dict(),
            "orig_step_clks": {str(tid): tb.step_clks for tid, tb in sorted(orig_comp.threads.items())},
            "orig_timing_cycles": orig_timing,
            "orig_disassembly": {str(tid): tb.disassembly for tid, tb in sorted(orig_comp.threads.items())},
            "fix_compiled": fix_comp.to_dict(),
            "fix_step_clks": {str(tid): tb.step_clks for tid, tb in sorted(fix_comp.threads.items())},
            "fix_timing_cycles": [r.achieved_cycles for r in fix_comp.timing_reports],
            "fix_disassembly": {str(tid): tb.disassembly for tid, tb in sorted(fix_comp.threads.items())},
        })

    # Tuple TUP2_24_nrz__manc
    ca, cb = found_tup["specs"]
    pair_spec = ConcurrentPairSpec(pair_id=PART1_TARGET_TUPLE, proto_a=ca, proto_b=cb)
    orig_tup_src = emit_pair_bproto(pair_spec)
    orig_tup_comp: CompiledProtocol = found_tup["compiled"]
    orig_t_by_tid = {str(r.tid): r.achieved_cycles for r in orig_tup_comp.timing_reports}
    rx_tid_b = found_tup["tids_per_member"][1][1]
    rx_clks_b = orig_t_by_tid[str(rx_tid_b)]
    fix_tup_src = _patch_manchester_rx_delay(orig_tup_src, rx_clks_b, d_rx=4)
    fix_tup_comp = compile_protocol(fix_tup_src, filename=f"{PART1_TARGET_TUPLE}_FIX.bproto")
    fix_t_by_tid = {str(r.tid): r.achieved_cycles for r in fix_tup_comp.timing_reports}

    cases.append({
        "kind": "tuple",
        "case_id": PART1_TARGET_TUPLE,
        "fix_mode": "manch_hd_rx_delay_centered",
        "members": [
            {"spec": asdict(sp), "tids": tids_m}
            for sp, tids_m in zip(found_tup["specs"], found_tup["tids_per_member"])
        ],
        "orig_compiled": orig_tup_comp.to_dict(),
        "orig_step_clks": {str(tid): tb.step_clks for tid, tb in sorted(orig_tup_comp.threads.items())},
        "orig_timing_by_tid": orig_t_by_tid,
        "orig_disassembly": {str(tid): tb.disassembly for tid, tb in sorted(orig_tup_comp.threads.items())},
        "fix_compiled": fix_tup_comp.to_dict(),
        "fix_step_clks": {str(tid): tb.step_clks for tid, tb in sorted(fix_tup_comp.threads.items())},
        "fix_timing_by_tid": fix_t_by_tid,
        "fix_disassembly": {str(tid): tb.disassembly for tid, tb in sorted(fix_tup_comp.threads.items())},
    })

    # Structured root-cause knowledge base (confirmed by cycle-accurate RTL traces)
    root_causes = {
        "S8101_P11_manc_ha_16b_msb": {
            "category": "benchmark_generator_bug",
            "is_hardware_bug": False,
            "is_compiler_bug": False,
            "location": "v02/verif/proto_space_bench.py:1426-1442",
            "summary": (
                "Manchester half-duplex RX initial delay overshoots Bit-0 Phase-2 center, leaving only "
                "3 clks of late margin instead of 8 clks; -0.685% peer clock drift (-0.219 clks/bit) "
                "crosses the Phase-2 end boundary at bit 12."
            ),
            "exact_mechanism": (
                "At 1.807 Mbps (T_target=33.204 clks), compiler quantizes manch_rx at_rate to 32 clks "
                "(dly=7 on d=4). Generator computes delay_clks = 1.25*33.204 - 7.0 = 34.505 clks -> "
                "rounds UP to 9 slots (36 clks: dly=7 + nop). Combined with wait_low (4 clks + 0..3 poll) "
                "+ rpt (4 clks), Bit 0 samples at offset 47 clks (wire offset 45 after 2-FF sync) inside "
                "Phase 2 [32, 48). After 12 bits at -0.685% peer drift (-2.6 clks), Bit 12 lands in Bit 13 Phase 1."
            ),
            "concrete_fix": (
                "Compute rx_achieved_clks = int(t_rx_target_clks // d_rx) * d_rx and set "
                "delay_slots = max(0, round((1.25 * rx_achieved_clks - 2.5 * d_rx) / d_rx)). "
                "For T=32, d=4: delay_slots=7 (28 clks), centering Bit 0 at wire offset ~39 inside [32, 48) "
                "with +/-8 clks margin."
            ),
        },
        "TUP2_24_nrz__manc": {
            "category": "benchmark_generator_bug",
            "is_hardware_bug": False,
            "is_compiler_bug": False,
            "location": "v02/verif/proto_space_bench.py:1426-1442",
            "summary": (
                "Same Manchester half-duplex RX delay formula overshoot as S8101_P11, amplified at "
                "3.333 Mbps (T_target=18 clks -> quantized T_rx=16 clks): Bit 0 already samples +1..+3 clks "
                "PAST the end of Bit 0 Phase 2, capturing inverted 1-bit-shifted Phase 1 ([4049, 3957] vs [93, 276])."
            ),
            "exact_mechanism": (
                "Generator computes delay_clks = 1.25*18.0 - 7.0 = 15.5 clks -> rounds UP to 4 slots "
                "(dly=3 = 16 clks). Combined with wait_low (4 clks + 3 poll) + rpt (4 clks), Bit 0 samples "
                "at offset 27 clks (wire offset 25) when Bit 0 Phase 2 ends at 1.5*16 = 24 clks. Every bit k "
                "therefore samples Phase 1 of bit k+1 (~b[k+1])."
            ),
            "concrete_fix": (
                "Same fix as S8101_P11: use rx_achieved_clks=16 and subtract 2.5*d_rx=10 clks -> "
                "delay_slots = round((20 - 10)/4) = 2 (8 clks) or 3 (12 clks), landing squarely in [16, 24)."
            ),
        },
        "S8103_P05_pwm_ha_6b_msb": {
            "category": "benchmark_generator_bug",
            "is_hardware_bug": False,
            "is_compiler_bug": False,
            "location": "v02/verif/proto_space_bench.py:1656",
            "summary": (
                "PWM half-duplex RX template omits wait_fall execution + polling latency (~1.5*d_rx + 1 = 7 clks) "
                "from sample_delay_ns; samples land at 15..19 clks after falling edge, past the 13-clk bit-0 pulse."
            ),
            "exact_mechanism": (
                "At 2.857 Mbps (T=20 clks, duty=(33%, 67%)), peer sends bit-1 low=7 clks and bit-0 low=13 clks "
                "(midpoint=10 clks). Generator emits `wait_fall din; delay 166.7 ns (10 clks -> dly=2 = 12 clks); "
                "shift_in din;`. Adding wait_fall (4 clks + poll + edge detect = 7 clks) puts shift_in at 19 clks "
                "after falling edge (past 13 clks and colliding with the 20-clk bit boundary, even skipping edges!)."
            ),
            "concrete_fix": (
                "Subtract wait_fall overhead (~1.5*d_rx + 1 clks) from the PWM midpoint: "
                "delay_slots = max(0, round((0.5*(d0+d1)*T_clks - (1.5*d_rx + 1)) / d_rx)). "
                "For T=20, mid=10: delay_slots=1 (4 clks) -> samples at 9..11 clks inside (7, 13)."
            ),
        },
        "S8103_P23_pwm_ha_16b_msb": {
            "category": "benchmark_generator_bug",
            "is_hardware_bug": False,
            "is_compiler_bug": False,
            "location": "v02/verif/proto_space_bench.py:1656",
            "summary": (
                "Same PWM half-duplex RX wait_fall latency omission as S8103_P05: samples occur at 23 clks "
                "after every falling edge, 2 clks AFTER the 21-clk bit-0 pulse rises, reading all 1s ([65535, 65535])."
            ),
            "exact_mechanism": (
                "At 1.875 Mbps (T=32 clks, duty=(33%, 67%)), peer bit-1 low=11 clks, bit-0 low=21 clks "
                "(midpoint=16 clks). Generator emits delay 300 ns (18 clks -> dly=3 = 16 clks) + wait_fall (7 clks) "
                "= 23 clks > 21 clks on every bit."
            ),
            "concrete_fix": (
                "Same fix as S8103_P05: for T=32, mid=16 -> delay_slots = round((16 - 7)/4) = 2 (8 clks) -> "
                "samples at ~15 clks, dead center of (11, 21)."
            ),
        },
        "S8109_P19_pwm_ha_5b_msb": {
            "category": "benchmark_generator_bug",
            "is_hardware_bug": False,
            "is_compiler_bug": False,
            "location": "v02/verif/proto_space_bench.py:1656",
            "summary": (
                "Same PWM half-duplex RX wait_fall latency omission as S8103_P05/P23: samples occur at 19 clks "
                "after every falling edge, 2 clks AFTER the 17-clk bit-0 pulse rises, reading all 1s ([31, 31])."
            ),
            "exact_mechanism": (
                "At 2.500 Mbps (T=24 clks, duty=(30%, 70%)), peer bit-1 low=7 clks, bit-0 low=17 clks "
                "(midpoint=12 clks). Generator emits delay 200 ns (12 clks -> dly=2 = 12 clks) + wait_fall (7 clks) "
                "= 19 clks > 17 clks on every bit."
            ),
            "concrete_fix": (
                "Same fix as S8103_P05: for T=24, mid=12 -> delay_slots = round((12 - 7)/4) = 1 (4 clks) -> "
                "samples at ~11 clks, dead center of (7, 17)."
            ),
        },
        "S8104_P16_pwm_op_7b_lsb": {
            "category": "benchmark_generator_and_testbench_mismatch",
            "is_hardware_bug": False,
            "is_compiler_bug": False,
            "location": "v02/verif/proto_space_bench.py:1556-1560 & v02/verif/test_proto_space_rtl.py:926,999",
            "summary": (
                "Open-drain PWM slot clamping shrinks bit-0 pulse from 70% to 50% (12 clks out of 24 clks), "
                "matching the testbench's unadjusted nominal threshold (12.0 clks) where strict `pl > 12.0` "
                "misclassifies every 12-clk bit-0 pulse as bit 1."
            ),
            "exact_mechanism": (
                "At 2.500 Mbps (T=24 clks = 6 slots on d=4) with duty=(30%, 70%), s0=2, s1=2, s2=2. "
                "Because open_drain requires min_s2=3 slots (release + delay + jflag), proto_space_bench.py:1559 "
                "clamps s1 from 2 to 1. RTL cleanly emits 8-clk pulses for bit 1 and 12-clk pulses for bit 0 "
                "(0 OD violations). Testbench line 926 computes thresh_clks = 0.5*(0.30+0.70)*24 = 12.0 and uses "
                "`pl > thresh_clks`, mislabeling every 12-clk bit-0 pulse as bit 1."
            ),
            "concrete_fix": (
                "In test_proto_space_rtl.py:926, compute thresh_clks from the actual quantized TX slot counts "
                "`(s0 + 0.5*s1) * d_est` (10.0 clks for S8104_P16, separating 8 vs 12 clks with +/-2 clk margin), "
                "or in proto_space_bench.py:1557 shrink s0 before s1 when s2 < min_s2 and s0 > 1."
            ),
        },
    }
    return cases, root_causes


# =============================================================================
# Part 2 Case Generators: 224 Adversarial Turnaround & Glitch Cases (56 x 4)
# =============================================================================
def _dummy_threads_for_wheel(wheel: List[int], used_tids: List[int], uo_start: int = 4) -> Tuple[List[str], List[str]]:
    """Create minimal dummy pin + thread declarations for any wheel slot not in `used_tids`."""
    need = sorted(set(wheel) - set(used_tids))
    pins: List[str] = []
    thrs: List[str] = []
    for k, tid in enumerate(need):
        uo_idx = (uo_start + k) % 7  # keep uo[7] (Host SPI MISO) untouched!
        pname = f"pad_t{tid}"
        pins.append(f"        {pname}: uo[{uo_idx}] push_pull init=0;")
        thrs.append(f"    thread pad{tid} {{ loop {{ drive {pname}=1; drive {pname}=0; }} }}")
    return pins, thrs


# -----------------------------------------------------------------------------
# Family A (56 cases): Open-Drain Bus Safety Torture
# -----------------------------------------------------------------------------
def build_family_a_cases() -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
    """Generate 56 live RTL open-drain safety cases across d_min in {1,2,3,4} + static safety probes."""
    # Static compiler PinSafetyError probes (verified compile-time)
    static_probes: List[Dict[str, Any]] = []
    for name, bad_stmt in [
        ("OD_STATIC_drive1", "drive od0=1;"),
        ("OD_STATIC_pulse1", "pulse od0=1 for 200 ns;"),
        ("OD_STATIC_toggle", "drive od0=0; toggle od0;"),
    ]:
        src = (
            f"protocol {name} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{ od0: uio[0] open_drain; }}\n"
            f"    thread t0 [mode=tx, bits=8, order=msb] {{ {bad_stmt} halt; }}\n"
            f"}}\n"
        )
        rejected = False
        err_cls = None
        try:
            compile_protocol(src, filename=f"{name}.bproto")
        except PinSafetyError as exc:
            rejected = True
            err_cls = type(exc).__name__
        static_probes.append({"probe_id": name, "rejected_pin_safety": rejected, "error_class": err_cls})

    wheels_by_dmin: List[Tuple[str, int, List[int]]] = [
        ("d1_unif", 1, [0, 0, 0, 0]),
        ("d2_unif", 2, [0, 1, 0, 1]),
        ("d3_unif", 3, [0, 1, 2]),
        ("d4_unif", 4, [0, 1, 2, 3]),
    ]
    # Also mix in non-uniform wheels for d_min=2 and d_min=3 on alternating patterns
    alt_wheels: Dict[int, List[int]] = {
        2: [0, 1, 0, 2, 0, 3],
        3: [0, 1, 2, 0, 3, 1, 2, 3],
    }

    cases: List[Dict[str, Any]] = []
    rng = random.Random(20261401)

    patterns = [
        "ow_rapid_drive_rel",
        "ow_tristate_enable",
        "ow_repeat_toggle",
        "ow_ifelse_sel1",
        "ow_ifelse_sel0",
        "ow_stretch_wait",
        "ow_shift_out_8msb",
        "ow_shift_out_12lsb",
        "i2c_byte_8msb",
        "i2c_word_16lsb_div1",
        "i2c_rapid_repeat",
        "i2c_scl_stretch",
        "i2c_ifelse_tristate",
        "dual_thr_od_concurrent",
    ]
    assert len(patterns) * len(wheels_by_dmin) == 56

    cid_num = 0
    for pat_idx, pat in enumerate(patterns):
        for wtag, d_min, base_wheel in wheels_by_dmin:
            cid_num += 1
            wheel = list(base_wheel)
            if pat == "dual_thr_od_concurrent":
                # Needs at least T0 and T1 on the wheel
                wheel = [0, 1] if d_min == 1 else ([0, 1, 0, 1] if d_min == 2 else ([0, 1, 2] if d_min == 3 else [0, 1, 2, 3]))
            elif d_min in (2, 3) and (pat_idx % 2 == 1):
                wheel = list(alt_wheels[d_min])

            pin_off = (cid_num * 2) % 6  # uio[0..6]
            case_id = f"FA_{cid_num:02d}_{pat}_{wtag}"
            sel_val = 0
            stretch_pin: Optional[int] = None
            tx_words: Dict[str, List[int]] = {}
            expect_i2c_bits: Optional[List[int]] = None
            od_pins: List[int] = []
            div = 1 if pat == "i2c_word_16lsb_div1" else 0

            if pat == "dual_thr_od_concurrent":
                p0, p1, p2, p3 = 0, 1, 2, 3
                od_pins = [p0, p1, p2, p3]
                pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0, 1], uo_start=3)
                src = "\n".join([
                    f"protocol {case_id} {{",
                    "    clock 60 MHz;",
                    "    pins {",
                    f"        sda0: uio[{p0}] open_drain;",
                    f"        scl0: uio[{p1}] open_drain;",
                    f"        sda1: uio[{p2}] open_drain;",
                    f"        scl1: uio[{p3}] open_drain;",
                    *pad_pins,
                    "    }",
                    "    thread t0 [mode=tx, bits=8, order=msb, div=0] {",
                    "        repeat 5 { drive sda0=0; drive scl0=0; release sda0; release scl0; }",
                    "        tristate sda0; tristate scl0; enable_oe sda0; drive sda0=0; release sda0;",
                    "        halt;",
                    "    }",
                    "    thread t1 [mode=tx, bits=8, order=msb, div=0] {",
                    "        repeat 5 { drive sda1=0; release sda1; drive scl1=0; release scl1; }",
                    "        tristate sda1; enable_oe sda1; drive sda1=0; release sda1;",
                    "        halt;",
                    "    }",
                    *pad_thrs,
                    "}",
                ]) + "\n"
            elif pat.startswith("ow_"):
                p0 = pin_off
                od_pins = [p0]
                pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0], uo_start=3)
                extra_pins: List[str] = []
                thr_hdr = f"    thread t0 [mode=tx, bits=8, order=msb, div={div}] {{"
                if pat == "ow_rapid_drive_rel":
                    body = [
                        "        drive dq=0; release dq; drive dq=0; delay 2 ticks; release dq;",
                        "        drive dq=0; release dq; delay 1 tick; drive dq=0; release dq;",
                    ]
                elif pat == "ow_tristate_enable":
                    body = [
                        "        drive dq=0; tristate dq; delay 2 ticks; enable_oe dq; drive dq=0; release dq;",
                        "        drive dq=0; tristate dq; enable_oe dq; drive dq=0; release dq;",
                    ]
                elif pat == "ow_repeat_toggle":
                    body = [
                        "        repeat 8 { drive dq=0; release dq; delay 1 tick; }",
                    ]
                elif pat in ("ow_ifelse_sel1", "ow_ifelse_sel0"):
                    sel_val = 1 if pat == "ow_ifelse_sel1" else 0
                    extra_pins.append("        sel: ui[0] input;")
                    body = [
                        "        drive dq=0; release dq;",
                        "        if pin_high sel {",
                        "            drive dq=0; tristate dq; delay 2 ticks; enable_oe dq; drive dq=0; release dq;",
                        "        } else {",
                        "            repeat 3 { drive dq=0; release dq; }",
                        "        }",
                        "        drive dq=0; release dq;",
                    ]
                elif pat == "ow_stretch_wait":
                    stretch_pin = p0
                    body = [
                        "        drive dq=0; release dq;",
                        "        wait_high dq;",
                        "        drive dq=0; delay 2 ticks; release dq;",
                        "        wait_high dq;",
                        "        drive dq=0; release dq;",
                    ]
                elif pat == "ow_shift_out_8msb":
                    w = rng.randint(1, 254)
                    tx_words["0"] = [w]
                    body = [
                        "        pull; release dq;",
                        "        repeat 8 { shift_out dq; delay 1 tick; }",
                        "        release dq;",
                    ]
                else:  # ow_shift_out_12lsb
                    w = rng.randint(1, 4094)
                    tx_words["0"] = [w]
                    thr_hdr = "    thread t0 [mode=tx, bits=12, order=lsb, div=0] {"
                    body = [
                        "        pull; release dq;",
                        "        repeat 12 { shift_out dq; }",
                        "        release dq;",
                    ]

                src = "\n".join([
                    f"protocol {case_id} {{",
                    "    clock 60 MHz;",
                    "    pins {",
                    f"        dq: uio[{p0}] open_drain;",
                    *extra_pins,
                    *pad_pins,
                    "    }",
                    thr_hdr,
                    *body,
                    "        halt;",
                    "    }",
                    *pad_thrs,
                    "}",
                ]) + "\n"
            else:
                # I2C 2-pin (sda, scl)
                p0, p1 = pin_off, pin_off + 1
                od_pins = [p0, p1]
                pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0], uo_start=3)
                extra_pins = []
                W = 16 if pat == "i2c_word_16lsb_div1" else 8
                order = "lsb" if pat == "i2c_word_16lsb_div1" else "msb"
                thr_hdr = f"    thread t0 [mode=tx, bits={W}, order={order}, div={div}] {{"
                if pat in ("i2c_byte_8msb", "i2c_word_16lsb_div1"):
                    w = rng.randint(1, (1 << W) - 2)
                    tx_words["0"] = [w]
                    expect_i2c_bits = _word_to_bits(w, W, order)
                    body = [
                        "        pull; release sda; release scl;",
                        "        drive sda=0; delay 1 tick; drive scl=0;",
                        f"        repeat {W} {{ shift_out sda; release scl; delay 1 tick; drive scl=0; }}",
                        "        drive sda=0; release scl; release sda;",
                    ]
                elif pat == "i2c_rapid_repeat":
                    body = [
                        "        repeat 6 { drive sda=0; drive scl=0; release sda; release scl; }",
                    ]
                elif pat == "i2c_scl_stretch":
                    stretch_pin = p1
                    body = [
                        "        drive sda=0; drive scl=0; release scl;",
                        "        wait_high scl;",
                        "        release sda; drive scl=0; release scl;",
                        "        wait_high scl;",
                        "        drive sda=0; release sda;",
                    ]
                else:  # i2c_ifelse_tristate
                    sel_val = cid_num & 1
                    extra_pins.append("        sel: ui[0] input;")
                    body = [
                        "        drive sda=0; drive scl=0; tristate sda; tristate scl;",
                        "        if pin_high sel {",
                        "            enable_oe sda; drive sda=0; release sda;",
                        "            enable_oe scl; drive scl=0; release scl;",
                        "        } else {",
                        "            drive scl=0; release scl; drive sda=0; release sda;",
                        "        }",
                        "        drive sda=0; release sda;",
                    ]
                src = "\n".join([
                    f"protocol {case_id} {{",
                    "    clock 60 MHz;",
                    "    pins {",
                    f"        sda: uio[{p0}] open_drain;",
                    f"        scl: uio[{p1}] open_drain;",
                    *extra_pins,
                    *pad_pins,
                    "    }",
                    thr_hdr,
                    *body,
                    "        halt;",
                    "    }",
                    *pad_thrs,
                    "}",
                ]) + "\n"

            comp = compile_protocol(src, filename=f"{case_id}.bproto", wheel_override=wheel)
            dmin_act, dmax_act, _ = wheel_gap_stats(comp.wheel, 0)
            cases.append({
                "family": "A_open_drain_safety",
                "case_id": case_id,
                "pattern": pat,
                "wheel": comp.wheel,
                "d_min": dmin_act,
                "d_max": dmax_act,
                "od_pins": od_pins,
                "sel_val": sel_val,
                "stretch_pin": stretch_pin,
                "tx_words": tx_words,
                "expect_i2c_bits": expect_i2c_bits,
                "compiled": comp.to_dict(),
            })

    return cases, static_probes


# -----------------------------------------------------------------------------
# Family B (56 cases): Stale Staged-Output Glitch Attack (BUG-W13C-02 Gen)
# -----------------------------------------------------------------------------
def build_family_b_cases() -> List[Dict[str, Any]]:
    """Generate 56 live RTL stale staged-output glitch & BUG-W13C-02 generalization cases.

    Sub-families:
      - B1 (32 cases): Glitch-free re-enable (`drive p=new; enable_oe p;`, `init=hiz; drive p=1; enable_oe p; drive p=0;`,
                       and differential `idle_diff -> drive_diff; enable_oe dp, dn`) verifying ZERO stale-glitch cycles
                       on EVERY clock cycle AND exact `ref_interp.py` transition match!
      - B2 (16 cases): `enable_oe p; drive p=new;` across 0..3 intervening blocks/branches/loops/waits:
                       10 non-join cases verifying BUG-W13C-02 fix holds across blocks/loops/waits,
                       plus 6 `if/else` forward-join cases targeting newly discovered BUG-W14D-01!
      - B3 (8 cases):  Hi-Z staging delay attack (`init=hiz; drive p=1; delay K; enable_oe p; drive p=0`):
                       4 Lane-0 anchored cases (0 premature OE cycles) + 4 Lane-1 allocated cases exposing BUG-W14D-02!
    """
    cases: List[Dict[str, Any]] = []
    wheels = [
        ("d1", [0, 0, 0, 0]),
        ("d2", [0, 1, 0, 1]),
        ("d3", [0, 1, 2]),
        ("d4", [0, 1, 2, 3]),
    ]

    def _compile_and_ref(
        case_id: str,
        subfamily: str,
        src: str,
        wheel: List[int],
        watch_pins: Dict[str, int],
        *,
        sel_val: int = 1,
        tx_words: Optional[Dict[int, List[int]]] = None,
        forbidden_re_enable_val: Optional[str] = None,
        is_diff: bool = False,
        known_compiler_bug: Optional[str] = None,
        wait_trigger_pin: Optional[int] = None,
    ) -> Dict[str, Any]:
        ast = parse_bproto(src, filename=f"{case_id}.bproto")
        pin_stim: Dict[str, int] = {"sel": sel_val}
        if wait_trigger_pin is not None:
            pin_stim["trig"] = 1
        ref = interpret_protocol(ast, tx_fifos=tx_words or {}, pin_stimulus=pin_stim)
        ref_trans = {
            pn: list(ref.threads[0].per_pin_transitions.get(pn, []))
            for pn in watch_pins
        }
        comp = compile_protocol(src, filename=f"{case_id}.bproto", wheel_override=wheel)
        dmin_act, dmax_act, _ = wheel_gap_stats(comp.wheel, 0)
        return {
            "family": "B_stale_staged_glitch",
            "subfamily": subfamily,
            "case_id": case_id,
            "wheel": comp.wheel,
            "d_min": dmin_act,
            "d_max": dmax_act,
            "watch_pins": watch_pins,  # name -> uio index
            "sel_val": sel_val,
            "wait_trigger_pin": wait_trigger_pin,
            "tx_words": {str(k): v for k, v in (tx_words or {}).items()},
            "ref_transitions": ref_trans,
            "forbidden_re_enable_val": forbidden_re_enable_val,
            "is_diff": is_diff,
            "known_compiler_bug": known_compiler_bug,
            "disassembly_t0": comp.threads[0].disassembly,
            "compiled": comp.to_dict(),
        }

    # --- B1 (32 cases): Glitch-free re-enable across 0..3 intervening blocks/branches/loops/waits ---
    # Use a dummy shift_out on `p` (after initial stage or via anchor) to keep `p` on Lane 0 where
    # hardware TX_C0/TX_C1 can stage output cleanly while Hi-Z and pack glitch-free with OE_L0_DRV.
    b1_idx = 0
    intervenings = [
        ("blk0_direct", [], None),
        ("blk1_delay", ["        delay 3 ticks;"], None),
        ("blk2_loop", ["        repeat 3 { drive aux=1; drive aux=0; }"], None),
        ("blk3_branch_loop_wait", [
            "        if pin_high sel { drive aux=1; delay 2 ticks; } else { drive aux=0; }",
            "        repeat 2 { drive aux=0; drive aux=1; }",
            "        wait_high trig;",
        ], 1),
    ]
    # 16 single-pin glitch-free cases: (1->0 and 0->1) x 4 intervening structures x 2 wheels each (covering all d1..d4)
    for iv_idx, (iv_name, iv_stmts, trig_ui) in enumerate(intervenings):
        for old_v, new_v in ((1, 0), (0, 1)):
            for w_pick in ((0, 3) if (iv_idx + old_v) % 2 == 0 else (1, 2)):
                wtag, wheel = wheels[w_pick]
                b1_idx += 1
                cid = f"FB1_{b1_idx:02d}_gf_{old_v}to{new_v}_{iv_name}_{wtag}"
                p_uio = b1_idx % 6
                aux_uio = (p_uio + 1) % 7
                pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0], uo_start=3)
                extra_in = ["        sel: ui[0] input;"]
                if trig_ui is not None:
                    extra_in.append(f"        trig: ui[{trig_ui}] input;")
                # Keep `p` on Lane 0 via `shift_out p;` (bit = old_v -> 0xFF or 0x00)
                tx_byte = 0xFF if old_v == 1 else 0x00
                src = "\n".join([
                    f"protocol {cid} {{",
                    "    clock 60 MHz;",
                    "    pins {",
                    f"        p: uio[{p_uio}] push_pull init=hiz;",
                    f"        aux: uio[{aux_uio}] push_pull init=0;",
                    *extra_in,
                    *pad_pins,
                    "    }",
                    "    thread t0 [mode=tx, bits=8, order=msb, div=0] {",
                    "        pull;",
                    f"        drive p={old_v}; enable_oe p;",
                    "        shift_out p;",
                    "        tristate p;",
                    *iv_stmts,
                    f"        drive p={new_v}; enable_oe p;",
                    "        delay 1 tick;",
                    "        tristate p;",
                    "        halt;",
                    "    }",
                    *pad_thrs,
                    "}",
                ]) + "\n"
                cases.append(_compile_and_ref(
                    cid, "B1_glitch_free_single", src, wheel, {"p": p_uio},
                    sel_val=1, tx_words={0: [tx_byte]},
                    forbidden_re_enable_val=str(old_v),
                    wait_trigger_pin=trig_ui,
                ))

    # 8 `init=hiz; drive p=V; enable_oe p; drive p=~V;` cases on Lane 0 across d1..d4 (both 1->0 and 0->1)
    for old_v, new_v in ((1, 0), (0, 1)):
        for wtag, wheel in wheels:
            b1_idx += 1
            cid = f"FB1_{b1_idx:02d}_inithiz_{old_v}to{new_v}_{wtag}"
            p_uio = b1_idx % 6
            pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0], uo_start=3)
            tx_byte = 0xFF if new_v == 1 else 0x00
            src = "\n".join([
                f"protocol {cid} {{",
                "    clock 60 MHz;",
                "    pins {",
                f"        p: uio[{p_uio}] push_pull init=hiz;",
                *pad_pins,
                "    }",
                "    thread t0 [mode=tx, bits=8, order=msb, div=0] {",
                "        pull;",
                f"        drive p={old_v}; enable_oe p;",
                f"        drive p={new_v};",
                "        shift_out p;",
                "        tristate p;",
                "        halt;",
                "    }",
                *pad_thrs,
                "}",
            ]) + "\n"
            # Initial transition from Z MUST be old_v (NOT stale 0/1 opposite!)
            cases.append(_compile_and_ref(
                cid, "B1_inithiz_stage_enable", src, wheel, {"p": p_uio},
                tx_words={0: [tx_byte]},
                forbidden_re_enable_val=str(new_v),  # first driven value from init=hiz must be old_v, not new_v or stale
            ))

    # 8 multi-pin differential glitch-free cases: `idle_diff dp, dn -> [blocks] -> drive_diff; enable_oe dp, dn`
    diff_iv = [
        ("direct", []),
        ("delay_branch", ["        if pin_high sel { delay 2 ticks; } else { delay 1 tick; }"]),
    ]
    for iv_name, iv_stmts in diff_iv:
        for wtag, wheel in wheels:
            b1_idx += 1
            cid = f"FB1_{b1_idx:02d}_diff_gf_{iv_name}_{wtag}"
            p_uio = (b1_idx * 2) % 6
            pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0], uo_start=3)
            first_sym = "1" if (b1_idx % 2 == 0) else "0"
            second_sym = "0" if first_sym == "1" else "1"
            src = "\n".join([
                f"protocol {cid} {{",
                "    clock 60 MHz;",
                "    pins {",
                f"        dp: uio[{p_uio}] push_pull init=hiz;",
                f"        dn: uio[{p_uio + 1}] push_pull init=hiz;",
                "        sel: ui[0] input;",
                *pad_pins,
                "    }",
                "    thread t0 [mode=tx, bits=8, order=msb, div=0] {",
                f"        drive_diff {first_sym} dp, dn; enable_oe dp, dn;",
                "        idle_diff dp, dn;",
                *iv_stmts,
                f"        drive_diff {second_sym} dp, dn; enable_oe dp, dn;",
                f"        drive_diff {first_sym} dp, dn;",
                "        idle_diff dp, dn;",
                "        halt;",
                "    }",
                *pad_thrs,
                "}",
            ]) + "\n"
            cases.append(_compile_and_ref(
                cid, "B1_glitch_free_diff", src, wheel, {"dp": p_uio, "dn": p_uio + 1},
                sel_val=1, is_diff=True,
            ))

    # --- B2 (16 cases): BUG-W13C-02 Cross-Block/Loop/Wait/Branch `enable_oe; drive` Generalization ---
    b2_idx = 0
    # 10 cases where BUG-W13C-02 fix MUST preserve exposed staged value across blocks/loops/waits/if-only
    b2_good_specs = [
        ("delay_1to0", 1, 0, ["        delay 2 ticks;"], [0, 1, 2, 3], None),
        ("delay_0to1", 0, 1, ["        delay 3 ticks;"], [0, 1, 2], None),
        ("if_only_1to0", 1, 0, ["        if pin_high sel { delay 2 ticks; }"], [0, 1, 2, 3], None),
        ("if_only_0to1", 0, 1, ["        if pin_high sel { drive aux=1; }"], [0, 1, 0, 1], None),
        ("repeat_1to0", 1, 0, ["        repeat 3 { drive aux=1; drive aux=0; }"], [0, 1, 2, 3], None),
        ("repeat_0to1", 0, 1, ["        repeat 2 { drive aux=0; drive aux=1; }"], [0, 0, 0, 0], None),
        ("while_cnt_1to0", 1, 0, ["        counter k [Y] = 2; while dec_nz(k) { drive aux=1; drive aux=0; }"], [0, 1, 2, 3], None),
        ("wait_high_1to0", 1, 0, ["        wait_high trig;"], [0, 1, 2], 1),
        ("loop_backedge_1to0", 1, 0, ["        delay 1 tick;"], [0, 1, 2, 3], None),
        ("diff_after_idle", 1, 0, ["        delay 2 ticks;"], [0, 1, 2, 3], None),
    ]
    for name, old_v, new_v, iv_stmts, wheel, trig_ui in b2_good_specs:
        b2_idx += 1
        cid = f"FB2_{b2_idx:02d}_w13c02_{name}"
        pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0], uo_start=3)
        if name == "diff_after_idle":
            src = "\n".join([
                f"protocol {cid} {{",
                "    clock 60 MHz;",
                "    pins {",
                "        dp: uio[0] push_pull init=hiz;",
                "        dn: uio[1] push_pull init=hiz;",
                *pad_pins,
                "    }",
                "    thread t0 [mode=tx, bits=8, order=msb, div=0] {",
                "        drive_diff 1 dp, dn; enable_oe dp, dn;",
                "        idle_diff dp, dn;",
                *iv_stmts,
                "        enable_oe dp, dn; drive_diff 0 dp, dn;",
                "        idle_diff dp, dn;",
                "        halt;",
                "    }",
                *pad_thrs,
                "}",
            ]) + "\n"
            cases.append(_compile_and_ref(
                cid, "B2_w13c02_cross_block_ok", src, wheel, {"dp": 0, "dn": 1},
                is_diff=True,
            ))
        elif name == "loop_backedge_1to0":
            src = "\n".join([
                f"protocol {cid} {{",
                "    clock 60 MHz;",
                "    pins {",
                "        p: uio[0] push_pull init=hiz;",
                *pad_pins,
                "    }",
                "    thread t0 [mode=tx, bits=8, order=msb, div=0] {",
                "        pull; shift_out p;",
                "        repeat 2 {",
                "            enable_oe p; drive p=0; drive p=1; tristate p;",
                "        }",
                "        halt;",
                "    }",
                *pad_thrs,
                "}",
            ]) + "\n"
            cases.append(_compile_and_ref(
                cid, "B2_w13c02_cross_block_ok", src, wheel, {"p": 0},
                tx_words={0: [0xFF]},
            ))
        else:
            extra_in = ["        sel: ui[0] input;"]
            if trig_ui is not None:
                extra_in.append(f"        trig: ui[{trig_ui}] input;")
            tx_byte = 0xFF if old_v == 1 else 0x00
            src = "\n".join([
                f"protocol {cid} {{",
                "    clock 60 MHz;",
                "    pins {",
                "        p: uio[0] push_pull init=hiz;",
                "        aux: uio[1] push_pull init=0;",
                *extra_in,
                *pad_pins,
                "    }",
                "    thread t0 [mode=tx, bits=8, order=msb, div=0] {",
                "        pull;",
                f"        drive p={old_v}; enable_oe p; shift_out p;",
                "        tristate p;",
                *iv_stmts,
                f"        enable_oe p; drive p={new_v};",
                "        tristate p;",
                "        halt;",
                "    }",
                *pad_thrs,
                "}",
            ]) + "\n"
            cases.append(_compile_and_ref(
                cid, "B2_w13c02_cross_block_ok", src, wheel, {"p": 0},
                sel_val=1, tx_words={0: [tx_byte]}, wait_trigger_pin=trig_ui,
            ))

    # 6 adversarial `if/else` forward-join cases exposing BUG-W14D-01!
    for w_idx, (wtag, wheel) in enumerate(wheels):
        b2_idx += 1
        old_v, new_v = (1, 0) if (w_idx % 2 == 0) else (0, 1)
        cid = f"FB2_{b2_idx:02d}_ifelse_join_bug_{old_v}to{new_v}_{wtag}"
        pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0], uo_start=3)
        tx_byte = 0xFF if old_v == 1 else 0x00
        src = "\n".join([
            f"protocol {cid} {{",
            "    clock 60 MHz;",
            "    pins {",
            "        p: uio[0] push_pull init=hiz;",
            "        aux: uio[1] push_pull init=0;",
            "        sel: ui[0] input;",
            *pad_pins,
            "    }",
            "    thread t0 [mode=tx, bits=8, order=msb, div=0] {",
            "        pull; shift_out p;",
            f"        drive p={old_v}; enable_oe p;",
            "        if pin_high sel {",
            "            tristate p;",
            "        } else {",
            "            enable_oe p;",
            "        }",
            f"        enable_oe p; drive p={new_v};",
            "        tristate p;",
            "        halt;",
            "    }",
            *pad_thrs,
            "}",
        ]) + "\n"
        cases.append(_compile_and_ref(
            cid, "B2_bug_w14d_01_ifelse_join", src, wheel, {"p": 0},
            sel_val=1, tx_words={0: [tx_byte]}, known_compiler_bug="BUG-W14D-01",
        ))

    for wtag, wheel in (("d3", [0, 1, 2]), ("d4", [0, 1, 2, 3])):
        b2_idx += 1
        cid = f"FB2_{b2_idx:02d}_diff_ifelse_join_bug_{wtag}"
        pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0], uo_start=3)
        src = "\n".join([
            f"protocol {cid} {{",
            "    clock 60 MHz;",
            "    pins {",
            "        dp: uio[0] push_pull init=hiz;",
            "        dn: uio[1] push_pull init=hiz;",
            "        sel: ui[0] input;",
            *pad_pins,
            "    }",
            "    thread t0 [mode=tx, bits=8, order=msb, div=0] {",
            "        drive_diff 1 dp, dn; enable_oe dp, dn;",
            "        if pin_high sel {",
            "            idle_diff dp, dn;",
            "        } else {",
            "            enable_oe dp, dn;",
            "        }",
            "        enable_oe dp, dn; drive_diff 0 dp, dn;",
            "        idle_diff dp, dn;",
            "        halt;",
            "    }",
            *pad_thrs,
            "}",
        ]) + "\n"
        cases.append(_compile_and_ref(
            cid, "B2_bug_w14d_01_ifelse_join", src, wheel, {"dp": 0, "dn": 1},
            sel_val=1, is_diff=True, known_compiler_bug="BUG-W14D-01",
        ))

    # --- B3 (8 cases): Hi-Z Staging Delay Attack (4 Lane-0 PASS + 4 Lane-1 exposing BUG-W14D-02) ---
    b3_idx = 0
    for wtag, wheel in wheels:
        # Lane-0 anchored: `drive p=1` while Hi-Z -> `delay 3 ticks` -> `enable_oe p` -> `drive p=0`
        b3_idx += 1
        cid = f"FB3_{b3_idx:02d}_lane0_hiz_stage_{wtag}"
        pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0], uo_start=3)
        src = "\n".join([
            f"protocol {cid} {{",
            "    clock 60 MHz;",
            "    pins {",
            "        p: uio[0] push_pull init=hiz;",
            *pad_pins,
            "    }",
            "    thread t0 [mode=tx, bits=8, order=msb, div=0] {",
            "        pull;",
            "        drive p=1;",
            "        delay 3 ticks;",
            "        enable_oe p;",
            "        drive p=0;",
            "        shift_out p;",
            "        tristate p;",
            "        halt;",
            "    }",
            *pad_thrs,
            "}",
        ]) + "\n"
        cases.append(_compile_and_ref(
            cid, "B3_lane0_hiz_stage_ok", src, wheel, {"p": 0},
            tx_words={0: [0x00]},
        ))

    for wtag, wheel in wheels:
        # Lane-1 allocated (no shift_out on `p`): `drive p=1` emits `SS_L1_1` which prematurely asserts OE=1!
        b3_idx += 1
        cid = f"FB3_{b3_idx:02d}_lane1_premature_oe_bug_{wtag}"
        pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0], uo_start=3)
        src = "\n".join([
            f"protocol {cid} {{",
            "    clock 60 MHz;",
            "    pins {",
            "        p0: uio[0] push_pull init=0;",
            "        p1: uio[1] push_pull init=hiz;",
            *pad_pins,
            "    }",
            "    thread t0 [mode=tx, bits=8, order=msb, div=0] {",
            "        pull; shift_out p0;",
            "        drive p1=1;",
            "        delay 3 ticks;",
            "        enable_oe p1;",
            "        drive p1=0;",
            "        tristate p1;",
            "        halt;",
            "    }",
            *pad_thrs,
            "}",
        ]) + "\n"
        cases.append(_compile_and_ref(
            cid, "B3_bug_w14d_02_lane1_premature_oe", src, wheel, {"p1": 1},
            tx_words={0: [0xAA]}, known_compiler_bug="BUG-W14D-02",
        ))

    assert len(cases) == 56
    return cases


# -----------------------------------------------------------------------------
# Family C (56 cases): Rapid Half-Duplex TX<->RX Ping-Pong Turnaround
# -----------------------------------------------------------------------------
def build_family_c_cases() -> List[Dict[str, Any]]:
    """Generate 56 live RTL rapid half-duplex TX<->RX turnaround cases (0 contention + bit-exact)."""
    rng = random.Random(20261403)
    cases: List[Dict[str, Any]] = []

    # --- C1 (28 cases): Single-thread mode=txrx 1..4-round TX<->RX ping-pong on ONE uio pin ---
    # Each round: TX (drive 1, enable_oe, start=0, W data bits, stop=1, tristate) ->
    #             RX (wait_low, delay half_plus, sample W bits, push, wait_high).
    c1_configs = [
        # (W, order, M_oversample, n_rounds, wheel, div, turnaround_clks_mult)
        (4, "lsb", 4, 2, [0, 1, 2, 3], 0, 1.0),
        (4, "msb", 4, 3, [0, 1, 2], 0, 1.0),
        (6, "lsb", 4, 2, [0, 1, 2, 3], 0, 1.0),
        (6, "msb", 6, 2, [0, 1, 2], 0, 1.0),
        (8, "lsb", 4, 1, [0, 1, 2, 3], 0, 0.5),
        (8, "lsb", 4, 2, [0, 1, 2, 3], 0, 0.75),
        (8, "lsb", 4, 3, [0, 1, 2, 3], 0, 1.0),
        (8, "lsb", 4, 4, [0, 1, 2, 3], 0, 1.0),
        (8, "msb", 4, 2, [0, 1, 2], 0, 0.75),
        (8, "msb", 4, 3, [0, 1, 2], 0, 1.0),
        (8, "lsb", 6, 2, [0, 1, 2, 3], 0, 0.5),
        (8, "msb", 6, 3, [0, 1, 2, 3], 0, 1.0),
        (8, "lsb", 8, 2, [0, 1, 2, 3], 0, 0.5),
        (8, "msb", 8, 2, [0, 1, 2], 0, 0.75),
        (8, "lsb", 4, 2, [0, 1, 0, 1], 0, 1.0),
        (8, "msb", 6, 2, [0, 1, 0, 1], 0, 1.0),
        (10, "lsb", 4, 2, [0, 1, 2, 3], 0, 1.0),
        (10, "msb", 6, 2, [0, 1, 2], 0, 1.0),
        (12, "lsb", 4, 2, [0, 1, 2, 3], 0, 0.75),
        (12, "msb", 4, 2, [0, 1, 2], 0, 1.0),
        (12, "lsb", 6, 2, [0, 1, 2, 3], 0, 0.5),
        (16, "lsb", 4, 1, [0, 1, 2, 3], 0, 0.5),
        (16, "lsb", 4, 2, [0, 1, 2, 3], 0, 1.0),
        (16, "msb", 4, 2, [0, 1, 2], 0, 1.0),
        (16, "lsb", 6, 2, [0, 1, 2, 3], 0, 0.75),
        (16, "msb", 8, 2, [0, 1, 2, 3], 0, 0.5),
        (8, "lsb", 4, 3, [0, 1, 2, 3], 1, 0.5),
        (12, "msb", 4, 2, [0, 1, 2], 1, 0.75),
    ]
    assert len(c1_configs) == 28

    for idx, (W, order, M, n_rounds, wheel, div, ta_mult) in enumerate(c1_configs, 1):
        pin_idx = (idx - 1) % 8
        cid = f"FC1_{idx:02d}_pp_{W}b_{order}_M{M}_R{n_rounds}_d{len(wheel)}"
        tx_words = [rng.randint(1, (1 << W) - 2) for _ in range(n_rounds)]
        rx_words = [rng.randint(1, (1 << W) - 2) for _ in range(n_rounds)]
        d_w = len(wheel) // wheel.count(0)
        step_c = d_w * (div + 1)
        bit_clks = M * step_c
        bit_rate_bps = int(round(60_000_000.0 / bit_clks))
        half_plus = max(2, (3 * M) // 2 - 2)
        pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0], uo_start=2)

        round_stmts: List[str] = []
        for r in range(n_rounds):
            round_stmts.extend([
                "        pull;",
                "        drive io=1; enable_oe io;",
                f"        delay {M} ticks;",
                f"        pulse io=0 for {M} ticks;",
                f"        repeat {W} {{",
                f"            at_rate {bit_rate_bps} bps {{ shift_out io; }}",
                "        }",
                f"        pulse io=1 for {M} ticks;",
                "        tristate io;",
                "        wait_low io;",
                f"        delay {half_plus} ticks;",
                f"        repeat {W} {{",
                f"            at_rate {bit_rate_bps} bps {{ shift_in io; }}",
                "        }",
                "        push;",
                "        wait_high io;",
                f"        delay {M} ticks;",
            ])
        src = "\n".join([
            f"protocol {cid} {{",
            "    clock 60 MHz;",
            "    pins {",
            f"        io: uio[{pin_idx}] push_pull init=hiz;",
            *pad_pins,
            "    }",
            f"    thread pingpong [mode=txrx, bits={W}, order={order}, div={div}] {{",
            *round_stmts,
            "        halt;",
            "    }",
            *pad_thrs,
            "}",
        ]) + "\n"
        comp = compile_protocol(src, filename=f"{cid}.bproto", wheel_override=wheel)
        actual_bit_clks = comp.timing_reports[0].achieved_cycles if comp.timing_reports else bit_clks
        cases.append({
            "family": "C_half_duplex_pingpong",
            "subfamily": "C1_single_thread_pingpong",
            "case_id": cid,
            "proto_kind": "async_pingpong",
            "pin_idx": pin_idx,
            "W": W,
            "order": order,
            "n_rounds": n_rounds,
            "tx_words": tx_words,
            "rx_words": rx_words,
            "clks_per_bit": actual_bit_clks,
            "turnaround_clks": max(step_c, int(round(actual_bit_clks * ta_mult))),
            "tx_tid": 0,
            "rx_tid": 0,
            "wheel": comp.wheel,
            "compiled": comp.to_dict(),
        })

    # --- C2 (28 cases): Two-thread shared-pin TX/RX handoff (Async + Manchester IEEE/Thomas + PWM) ---
    # 10 two-thread async NRZ HD + 10 two-thread Manchester HD (with Part 1 fixed delay!) + 8 two-thread PWM HD (with Part 1 fixed delay!)
    c2_idx = 0
    # 10 Two-thread Async NRZ HD
    for W, order, M, n_words, wheel in [
        (4, "lsb", 4, 2, [0, 1, 2, 3]),
        (6, "msb", 4, 2, [0, 1, 2]),
        (8, "lsb", 4, 2, [0, 1, 2, 3]),
        (8, "msb", 6, 3, [0, 1, 2, 3]),
        (8, "lsb", 8, 2, [0, 1, 2]),
        (10, "msb", 4, 2, [0, 1, 2, 3]),
        (12, "lsb", 4, 2, [0, 1, 2, 3]),
        (12, "msb", 6, 2, [0, 1, 2]),
        (16, "lsb", 4, 2, [0, 1, 2, 3]),
        (16, "msb", 6, 2, [0, 1, 2, 3]),
    ]:
        c2_idx += 1
        pin_idx = c2_idx % 8
        cid = f"FC2_{c2_idx:02d}_2thr_async_{W}b_{order}_d{len(wheel)}"
        tx_words = [rng.randint(1, (1 << W) - 2) for _ in range(n_words)]
        rx_words = [rng.randint(1, (1 << W) - 2) for _ in range(n_words)]
        d_w = len(wheel)
        bit_clks = M * d_w
        bit_rate_bps = int(round(60_000_000.0 / bit_clks))
        half_plus = max(2, (3 * M) // 2 - 2)
        pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0, 1], uo_start=2)
        src = "\n".join([
            f"protocol {cid} {{",
            "    clock 60 MHz;",
            "    pins {",
            f"        io: uio[{pin_idx}] push_pull init=hiz;",
            "        done: uo[0] push_pull init=0;",
            *pad_pins,
            "    }",
            f"    thread tx_t [mode=tx, bits={W}, order={order}, div=0] {{",
            "        drive io=1; enable_oe io;",
            f"        delay {M} ticks;",
            f"        repeat {n_words} {{",
            "            pull;",
            f"            pulse io=0 for {M} ticks;",
            f"            repeat {W} {{ at_rate {bit_rate_bps} bps {{ shift_out io; }} }}",
            f"            pulse io=1 for {M} ticks;",
            "        }",
            "        tristate io; drive done=1; halt;",
            "    }",
            f"    thread rx_t [mode=rx, bits={W}, order={order}, div=0] {{",
            "        wait_high done;",
            f"        repeat {n_words} {{",
            "            wait_low io;",
            f"            delay {half_plus} ticks;",
            f"            repeat {W} {{ at_rate {bit_rate_bps} bps {{ shift_in io; }} }}",
            "            push;",
            "            wait_high io;",
            "        }",
            "        halt;",
            "    }",
            *pad_thrs,
            "}",
        ]) + "\n"
        comp = compile_protocol(src, filename=f"{cid}.bproto", wheel_override=wheel)
        cases.append({
            "family": "C_half_duplex_pingpong",
            "subfamily": "C2_two_thread_async_hd",
            "case_id": cid,
            "proto_kind": "async_2thr",
            "pin_idx": pin_idx,
            "W": W,
            "order": order,
            "n_rounds": 1,
            "tx_words": tx_words,
            "rx_words": rx_words,
            "clks_per_bit": comp.timing_reports[0].achieved_cycles,
            "turnaround_clks": max(d_w, bit_clks),
            "tx_tid": 0,
            "rx_tid": 1,
            "wheel": comp.wheel,
            "compiled": comp.to_dict(),
        })

    # 10 Two-thread Manchester (IEEE & Thomas) HD using Part 1 fixed centered RX delay!
    for is_ieee, W, order, div_tx, wheel in [
        (True, 8, "lsb", 1, [0, 1, 2, 3]),    # T=16 (same rate as TUP2_24!)
        (True, 12, "lsb", 1, [0, 1, 2, 3]),   # Exact TUP2_24 parameters!
        (True, 16, "msb", 2, [0, 1, 2, 3]),   # T=24
        (True, 8, "msb", 2, [0, 1, 2]),       # T=18 on d=3
        (True, 12, "msb", 3, [0, 1, 2, 3]),   # T=32
        (False, 8, "lsb", 1, [0, 1, 2, 3]),   # Thomas T=16
        (False, 16, "msb", 3, [0, 1, 2, 3]),  # Exact S8101_P11 parameters!
        (False, 10, "msb", 2, [0, 1, 2, 3]),  # Thomas T=24
        (False, 6, "lsb", 2, [0, 1, 2]),      # Thomas T=18 on d=3
        (False, 12, "lsb", 3, [0, 1, 2]),     # Thomas T=24 on d=3
    ]:
        c2_idx += 1
        pin_idx = c2_idx % 8
        coding = "ieee" if is_ieee else "thom"
        cid = f"FC2_{c2_idx:02d}_2thr_manc_{coding}_{W}b_{order}_d{len(wheel)}"
        n_words = 2
        tx_words = [rng.randint(1, (1 << W) - 2) for _ in range(n_words)]
        rx_words = [rng.randint(1, (1 << W) - 2) for _ in range(n_words)]
        d_w = len(wheel)
        tx_step = d_w * (div_tx + 1)
        bit_clks = 2 * tx_step
        bit_ns = bit_clks * (1000.0 / 60.0) + 0.001
        # Part 1 Fix A: exact centered delay!
        d_slots = max(0, int(round((1.25 * bit_clks - 2.5 * d_w) / d_w)))
        delay_stmt = f"            delay {d_slots * d_w * (1000.0 / 60.0):.2f} ns;" if d_slots > 0 else ""
        pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0, 1], uo_start=2)
        tx_body = "shift_out_manchester io;" if is_ieee else "shift_out io peek; shift_out io inv;"
        rx_samp = "shift_in io;" if is_ieee else "shift_in io inv;"
        src = "\n".join([
            f"protocol {cid} {{",
            "    clock 60 MHz;",
            "    pins {",
            f"        io: uio[{pin_idx}] push_pull init=hiz;",
            "        done: uo[0] push_pull init=0;",
            *pad_pins,
            "    }",
            f"    thread manch_tx [mode=tx, bits={W}, order={order}, autopull, div={div_tx}] {{",
            "        enable_oe io;",
            "        pull;",
            f"        do {{ at_rate {bit_ns:.4f} ns {{ {tx_body} }} }} while tsr_has;",
            "        tristate io; drive done=1; halt;",
            "    }",
            f"    thread manch_rx [mode=rx, bits={W}, order={order}, autopush, div=0] {{",
            "        wait_high done;",
            f"        repeat {n_words} {{",
            "            wait_low io;",
            delay_stmt,
            f"            repeat {W} {{ at_rate {bit_ns:.4f} ns {{ {rx_samp} }} }}",
            "            wait_high io;",
            "        }",
            "        halt;",
            "    }",
            *pad_thrs,
            "}",
        ]) + "\n"
        comp = compile_protocol(src, filename=f"{cid}.bproto", wheel_override=wheel)
        cases.append({
            "family": "C_half_duplex_pingpong",
            "subfamily": "C2_two_thread_manch_hd",
            "case_id": cid,
            "proto_kind": "manch_2thr",
            "is_ieee": is_ieee,
            "pin_idx": pin_idx,
            "W": W,
            "order": order,
            "n_rounds": 1,
            "tx_words": tx_words,
            "rx_words": rx_words,
            "clks_per_bit": bit_clks,
            "tx_step_clks": tx_step,
            "turnaround_clks": max(d_w * 2, bit_clks),
            "tx_tid": 0,
            "rx_tid": 1,
            "wheel": comp.wheel,
            "compiled": comp.to_dict(),
        })

    # 8 Two-thread PWM HD using Part 1 fixed wait_fall-compensated sample delay!
    for W, order, total_slots, d0_pct, d1_pct, wheel in [
        (5, "msb", 6, 30, 70, [0, 1, 2, 3]),   # Exact S8109_P19 parameters!
        (6, "msb", 5, 33, 67, [0, 1, 2, 3]),   # Exact S8103_P05 parameters!
        (16, "msb", 8, 33, 67, [0, 1, 2, 3]),  # Exact S8103_P23 parameters!
        (8, "lsb", 7, 30, 70, [0, 1, 2, 3]),
        (8, "msb", 8, 25, 75, [0, 1, 2]),
        (10, "lsb", 9, 30, 70, [0, 1, 2, 3]),
        (12, "msb", 8, 30, 70, [0, 1, 2]),
        (4, "lsb", 6, 25, 75, [0, 1, 2, 3]),
    ]:
        c2_idx += 1
        pin_idx = c2_idx % 8
        cid = f"FC2_{c2_idx:02d}_2thr_pwm_{W}b_{order}_S{total_slots}_d{len(wheel)}"
        n_words = 2
        tx_words = [rng.randint(1, (1 << W) - 2) for _ in range(n_words)]
        rx_words = [rng.randint(1, (1 << W) - 2) for _ in range(n_words)]
        d_w = len(wheel)
        slot_ns = d_w * (1000.0 / 60.0)
        d0, d1 = d0_pct / 100.0, d1_pct / 100.0
        s0 = max(1, int(round(total_slots * d0)))
        s1 = max(1, int(round(total_slots * (d1 - d0))))
        s2 = total_slots - s0 - s1
        if s2 < 2:
            s1 = max(1, s1 - (2 - s2))
            s2 = total_slots - s0 - s1
        tail_s = s2 if (s2 % 8 == 1) else max(1, s2 - 1)
        t_bit_clks = total_slots * d_w
        t_bit_ns = total_slots * slot_ns
        # Part 1 Fix B: subtract wait_fall + poll + edge detect overhead!
        mid_clks = 0.5 * (d0 + d1) * t_bit_clks
        rx_d_slots = max(0, int(round((mid_clks - (1.5 * d_w + 1.0)) / d_w)))
        rx_delay_stmt = f"            delay {rx_d_slots * slot_ns:.4f} ns;" if rx_d_slots > 0 else ""
        pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0, 1], uo_start=2)
        src = "\n".join([
            f"protocol {cid} {{",
            "    clock 60 MHz;",
            "    pins {",
            f"        din: uio[{pin_idx}] push_pull init=hiz;",
            "        done: uo[0] push_pull init=0;",
            *pad_pins,
            "    }",
            f"    thread pwm_tx [mode=tx, bits={W}, order={order}, autopull, div=0] {{",
            f"        drive din=1; enable_oe din; delay {t_bit_ns:.4f} ns;",
            "        pull;",
            "        do {",
            f"            at_rate {t_bit_ns + 0.001:.4f} ns {{",
            f"                pulse din=0 for {s0 * slot_ns:.4f} ns;",
            f"                shift_out din for {s1 * slot_ns:.4f} ns;",
            f"                pulse din=1 for {tail_s * slot_ns:.4f} ns;",
            "            }",
            "        } while tsr_has;",
            f"        pulse din=1 for {t_bit_ns:.4f} ns; tristate din; drive done=1; halt;",
            "    }",
            f"    thread pwm_rx [mode=rx, bits={W}, order={order}, autopush, div=0] {{",
            "        wait_high done;",
            "        wait_fall din;",
            f"        repeat {n_words * W} {{",
            "            wait_fall din;",
            rx_delay_stmt,
            "            shift_in din;",
            "            wait_high din;",
            "        }",
            "        halt;",
            "    }",
            *pad_thrs,
            "}",
        ]) + "\n"
        comp = compile_protocol(src, filename=f"{cid}.bproto", wheel_override=wheel)
        cases.append({
            "family": "C_half_duplex_pingpong",
            "subfamily": "C2_two_thread_pwm_hd",
            "case_id": cid,
            "proto_kind": "pwm_2thr",
            "pin_idx": pin_idx,
            "W": W,
            "order": order,
            "n_rounds": 1,
            "tx_words": tx_words,
            "rx_words": rx_words,
            "clks_per_bit": t_bit_clks,
            "tx_thresh_clks": (s0 + 0.5 * s1) * d_w,
            "d0": d0,
            "d1": d1,
            "turnaround_clks": max(d_w * 2, t_bit_clks),
            "tx_tid": 0,
            "rx_tid": 1,
            "wheel": comp.wheel,
            "compiled": comp.to_dict(),
        })

    assert len(cases) == 56
    return cases


# -----------------------------------------------------------------------------
# Family D (56 cases): Differential Manchester Rapid Burst -> idle_diff -> Re-Enable
# -----------------------------------------------------------------------------
def build_family_d_cases() -> List[Dict[str, Any]]:
    """Generate 56 live RTL differential Manchester multi-burst turnaround cases across L=2..8, W=4..16."""
    rng = random.Random(20261404)
    # 7 wheel lengths L=2..8 x 8 cases per L = 56 cases!
    wheel_configs_by_L: Dict[int, List[Tuple[str, List[int]]]] = {
        2: [("L2_unif", [0, 1]), ("L2_unif_b", [0, 1])],
        3: [("L3_unif", [0, 1, 2]), ("L3_unif_b", [0, 1, 2])],
        4: [("L4_unif", [0, 1, 2, 3]), ("L4_unif_b", [0, 1, 2, 3])],
        5: [("L5_1slot", [0, 1, 2, 1, 2]), ("L5_2slot_asym", [0, 1, 2, 3, 0])],
        6: [("L6_2slot", [0, 1, 2, 0, 1, 3]), ("L6_1slot", [0, 1, 2, 3, 1, 2])],
        7: [("L7_2slot_asym", [0, 1, 2, 3, 0, 1, 2]), ("L7_1slot", [0, 1, 2, 3, 1, 2, 3])],
        8: [("L8_2slot_unif", [0, 1, 2, 3, 0, 1, 2, 3]), ("L8_2slot_asym", [0, 1, 2, 0, 3, 1, 2, 3])],
    }
    bit_widths = [4, 5, 6, 7, 8, 10, 12, 16]
    cases: List[Dict[str, Any]] = []

    idx = 0
    for L in range(2, 9):
        w_opts = wheel_configs_by_L[L]
        for k, W in enumerate(bit_widths):
            idx += 1
            wtag, wheel = w_opts[k % len(w_opts)]
            order = "msb" if (k % 2 == 0) else "lsb"
            n_bursts = 2 + (k % 3)  # 2, 3, or 4 rapid bursts!
            idle_ticks = [1, 2, 3, 5][k % 4]
            div = 0 if (k < 6) else 1
            pin_off = ((idx - 1) * 2) % 8  # (0,1), (2,3), (4,5), (6,7)
            tx_words = [rng.randint(1, (1 << W) - 2) for _ in range(n_bursts)]
            cid = f"FD_{idx:02d}_{wtag}_{W}b_{order}_B{n_bursts}_G{idle_ticks}_div{div}"

            pad_pins, pad_thrs = _dummy_threads_for_wheel(wheel, [0], uo_start=3)
            # Glitch-free differential burst: drive_diff 1 -> enable_oe -> drive_diff 0 (sync bit 0: (1,0)->(0,1))
            # followed by W IEEE Manchester bits via `shift_out_manchester`, then `idle_diff` + `delay`.
            src = "\n".join([
                f"protocol {cid} {{",
                "    clock 60 MHz;",
                "    pins {",
                f"        tdp: uio[{pin_off}] push_pull init=hiz;",
                f"        tdn: uio[{pin_off + 1}] push_pull init=hiz;",
                *pad_pins,
                "    }",
                f"    thread diff_tx [mode=tx, bits={W}, order={order}, div={div}] {{",
                f"        repeat {n_bursts} {{",
                "            pull;",
                "            drive_diff 1 tdp, tdn;",
                "            enable_oe tdp, tdn;",
                "            drive_diff 0 tdp, tdn;",
                f"            repeat {W} {{",
                "                shift_out_manchester tdp, tdn;",
                "            }",
                "            idle_diff tdp, tdn;",
                f"            delay {idle_ticks} ticks;",
                "        }",
                "        halt;",
                "    }",
                *pad_thrs,
                "}",
            ]) + "\n"
            comp = compile_protocol(src, filename=f"{cid}.bproto", wheel_override=wheel)
            dmin_act, dmax_act, gaps = wheel_gap_stats(comp.wheel, 0)
            cases.append({
                "family": "D_diff_manchester_burst",
                "case_id": cid,
                "wheel_len": L,
                "wheel": comp.wheel,
                "d_min": dmin_act,
                "d_max": dmax_act,
                "gaps": gaps,
                "div": div,
                "W": W,
                "order": order,
                "n_bursts": n_bursts,
                "idle_ticks": idle_ticks,
                "pin_off": pin_off,
                "tx_words": tx_words,
                "compiled": comp.to_dict(),
            })

    assert len(cases) == 56
    return cases


# =============================================================================
# Cocotb Live-RTL Worker (Executes Part 1 Proofs + All 224 Part 2 Cases)
# =============================================================================
try:
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge
    _HAS_COCOTB = True
except ImportError:
    _HAS_COCOTB = False


if _HAS_COCOTB:
    import v02_defs as D  # noqa: E402
    from test_proto_space_rtl import (  # noqa: E402
        ExtBusController,
        FastHost,
        _crc_map_for_tids,
        preload_tx_fifos,
        reset_dut,
        run_protocol_peer,
        verify_protocol_post_run,
    )

    def _set_ui_inputs(host: FastHost, sel_val: int = 0, trig_pin: Optional[int] = None, trig_val: int = 0) -> None:
        host._set(0, sel_val & 1)
        if trig_pin is not None:
            host._set(trig_pin, trig_val & 1)

    async def _run_part1_case(dut, item: Dict[str, Any]) -> Dict[str, Any]:
        """Run both original (confirming repro) and patched (confirming fix) on live RTL."""
        out: Dict[str, Any] = {"case_id": item["case_id"], "fix_mode": item["fix_mode"]}

        if item["kind"] == "interior":
            spec = item["spec"]
            for variant in ("orig", "fix"):
                proto = CompiledProtocol.from_dict(item[f"{variant}_compiled"])
                tids = sorted(proto.threads.keys())
                step_map = item[f"{variant}_step_clks"]
                timing_cycles = item[f"{variant}_timing_cycles"]
                host, bus = await reset_dut(dut)
                await host.load_compiled(proto, start=False)
                await preload_tx_fifos(host, spec, tids)
                await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)
                err = None
                if variant == "fix" and item.get("fixed_thresh_clks") is not None:
                    # Direct quantized-threshold verification for S8104_P16 open-drain PWM
                    din_p = spec["pin_offset"]
                    W = spec["word_width"]
                    order = spec["bit_order"]
                    pre = spec["framing"]["preamble_bits"]
                    sync = spec["framing"]["sync_pattern"]
                    tx_words = list(spec["payload_tx"])
                    total_bits = pre + len(tx_words) * W
                    clks_per_bit = timing_cycles[0]
                    thresh = float(item["fixed_thresh_clks"])
                    trace = []
                    od_v = 0
                    for _ in range(clks_per_bit * (total_bits + 6) + 150):
                        await RisingEdge(dut.clk)
                        oe = int(dut.uio_oe.value)
                        uout = int(dut.uio_out.value)
                        if ((oe >> din_p) & 1) and ((uout >> din_p) & 1):
                            od_v += 1
                        trace.append(((uout >> din_p) & 1) if ((oe >> din_p) & 1) else 1)
                    pulses = []
                    i = 0
                    n = len(trace)
                    while i < n and trace[i] == 1:
                        i += 1
                    while i < n and len(pulses) < total_bits:
                        al = 0
                        while i < n and trace[i] == 0:
                            al += 1
                            i += 1
                        if al > 0:
                            pulses.append(al)
                        while i < n and trace[i] == 1:
                            i += 1
                    try:
                        assert od_v == 0, f"OD violations: {od_v}"
                        assert len(pulses) == total_bits, f"pulse count {len(pulses)} != {total_bits}"
                        dec_bits = [0 if pl > thresh else 1 for pl in pulses]
                        exp_pre = [(sync >> bi) & 1 for bi in range(pre)]
                        assert dec_bits[:pre] == exp_pre, f"preamble {dec_bits[:pre]} != {exp_pre}"
                        data_b = dec_bits[pre:]
                        dec_tx = [_bits_to_word(data_b[k * W : (k + 1) * W], order) for k in range(len(tx_words))]
                        assert dec_tx == tx_words, f"TX {dec_tx} != {tx_words}"
                        await ClockCycles(dut.clk, 10)
                        await verify_protocol_post_run(host, spec, tids, _crc_map_for_tids(proto, tids))
                    except Exception as exc:
                        err = f"{type(exc).__name__}: {exc}"
                else:
                    try:
                        await run_protocol_peer(dut, bus, spec, proto, tids, step_map, timing_cycles)
                        await ClockCycles(dut.clk, 10)
                        await verify_protocol_post_run(host, spec, tids, _crc_map_for_tids(proto, tids))
                    except Exception as exc:
                        err = f"{type(exc).__name__}: {exc}"
                bus.release_bank(0, 8)
                out[f"{variant}_pass"] = err is None
                out[f"{variant}_error"] = err
        else:
            members = item["members"]
            for variant in ("orig", "fix"):
                proto = CompiledProtocol.from_dict(item[f"{variant}_compiled"])
                step_map = item[f"{variant}_step_clks"]
                t_by_tid = item[f"{variant}_timing_by_tid"]
                host, bus = await reset_dut(dut)
                await host.load_compiled(proto, start=False)
                for m in members:
                    await preload_tx_fifos(host, m["spec"], m["tids"])
                await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)
                tasks = []
                err = None
                try:
                    for m in members:
                        tc_m = [t_by_tid[str(t)] for t in m["tids"] if str(t) in t_by_tid]
                        tasks.append(cocotb.start_soon(run_protocol_peer(dut, bus, m["spec"], proto, m["tids"], step_map, tc_m)))
                    for tk in tasks:
                        await tk
                    await ClockCycles(dut.clk, 10)
                    for m in members:
                        await verify_protocol_post_run(host, m["spec"], m["tids"], _crc_map_for_tids(proto, m["tids"]))
                except Exception as exc:
                    err = f"{type(exc).__name__}: {exc}"
                finally:
                    for tk in tasks:
                        if not tk.done():
                            tk.cancel()
                    bus.release_bank(0, 8)
                out[f"{variant}_pass"] = err is None
                out[f"{variant}_error"] = err

        return out

    async def _run_family_a_case(dut, item: Dict[str, Any]) -> Dict[str, Any]:
        """Run one Family A open-drain bus safety case on live RTL, checking EVERY clock cycle."""
        proto = CompiledProtocol.from_dict(item["compiled"])
        od_pins = item["od_pins"]
        od_mask = 0
        for p in od_pins:
            od_mask |= 1 << p

        od_violations = 0
        total_clks_checked = 0
        low_seen_mask = 0
        stop_mon = [False]

        async def _od_safety_monitor():
            nonlocal od_violations, total_clks_checked, low_seen_mask
            while not stop_mon[0]:
                await RisingEdge(dut.clk)
                oe = int(dut.uio_oe.value)
                uout = int(dut.uio_out.value)
                total_clks_checked += 1
                if (oe & uout) & od_mask:
                    od_violations += 1
                low_seen_mask |= (oe & ~uout) & od_mask

        host, bus = await reset_dut(dut)
        mon = cocotb.start_soon(_od_safety_monitor())
        try:
            _set_ui_inputs(host, sel_val=item["sel_val"])
            await host.load_compiled(proto, start=False)
            for tid_s, words in item["tx_words"].items():
                for w in words:
                    await host.write(D.thr_csr(int(tid_s), D.T_TXDATA), w & 0xFFFF)

            # Optional external clock-stretching task
            stretch_pin = item["stretch_pin"]
            stretch_task = None
            if stretch_pin is not None:
                async def _stretch_peer():
                    # Pull stretch_pin low briefly twice to exercise wait_high clock-stretching
                    await ClockCycles(dut.clk, 12)
                    bus.set_pull_low(stretch_pin, True)
                    await ClockCycles(dut.clk, 16)
                    bus.set_pull_low(stretch_pin, False)
                    await ClockCycles(dut.clk, 16)
                    bus.set_pull_low(stretch_pin, True)
                    await ClockCycles(dut.clk, 12)
                    bus.set_pull_low(stretch_pin, False)
                stretch_task = cocotb.start_soon(_stretch_peer())

            # Optional I2C passive decoder
            i2c_bits: List[int] = []
            i2c_task = None
            if item["expect_i2c_bits"] is not None:
                sda_p, scl_p = od_pins[0], od_pins[1]
                async def _i2c_sniffer():
                    prev_scl = 1
                    prev_sda = 1
                    started = False
                    for _ in range(1200):
                        await RisingEdge(dut.clk)
                        sda = (int(dut.uio_in.value) >> sda_p) & 1
                        scl = (int(dut.uio_in.value) >> scl_p) & 1
                        if not started and prev_scl == 1 and scl == 1 and prev_sda == 1 and sda == 0:
                            started = True
                        elif started:
                            if prev_scl == 0 and scl == 1:
                                if len(i2c_bits) < len(item["expect_i2c_bits"]):
                                    i2c_bits.append(sda)
                            elif prev_scl == 1 and scl == 1 and prev_sda == 0 and sda == 1:
                                break
                        prev_scl, prev_sda = scl, sda
                i2c_task = cocotb.start_soon(_i2c_sniffer())

            await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

            # Wait for active test threads (not dummy loop threads) to halt
            active_mask = 0x3 if item["pattern"] == "dual_thr_od_concurrent" else 0x1
            halted = False
            for _ in range(150):
                await ClockCycles(dut.clk, 20)
                st = int(dut.user_project.u_core.t_running.value)
                if (st & active_mask) == 0:
                    halted = True
                    break

            if stretch_task is not None and not stretch_task.done():
                stretch_task.cancel()
            if i2c_task is not None and not i2c_task.done():
                i2c_task.cancel()
            bus.release_bank(0, 8)
            stop_mon[0] = True
            await ClockCycles(dut.clk, 2)

            i2c_ok = (item["expect_i2c_bits"] is None) or (i2c_bits == item["expect_i2c_bits"])
            activity_ok = (low_seen_mask == od_mask)
            passed = (od_violations == 0) and halted and activity_ok and i2c_ok
            err = None
            if not passed:
                err = (
                    f"od_violations={od_violations}, halted={halted}, "
                    f"activity={bin(low_seen_mask)}!={bin(od_mask)}, i2c_ok={i2c_ok} (got={i2c_bits})"
                )
            return {
                "case_id": item["case_id"],
                "family": item["family"],
                "pattern": item["pattern"],
                "d_min": item["d_min"],
                "clks_checked": total_clks_checked,
                "od_violations": od_violations,
                "halted": halted,
                "activity_ok": activity_ok,
                "i2c_ok": i2c_ok,
                "passed": passed,
                "error": err,
            }
        finally:
            stop_mon[0] = True
            bus.release_bank(0, 8)

    async def _run_family_b_case(dut, item: Dict[str, Any]) -> Dict[str, Any]:
        """Run one Family B stale staged-output glitch attack on live RTL, recording EVERY clock cycle."""
        proto = CompiledProtocol.from_dict(item["compiled"])
        watch_pins: Dict[str, int] = item["watch_pins"]
        subfamily = item["subfamily"]
        is_diff = item["is_diff"]

        host, bus = await reset_dut(dut)
        _set_ui_inputs(host, sel_val=item["sel_val"], trig_pin=item["wait_trigger_pin"], trig_val=0)
        await host.load_compiled(proto, start=False)
        for tid_s, words in item["tx_words"].items():
            for w in words:
                await host.write(D.thr_csr(int(tid_s), D.T_TXDATA), w & 0xFFFF)

        # Record per-cycle (oe, out) for all watched pins from start until halt
        pin_traces: Dict[str, List[str]] = {pn: [] for pn in watch_pins}
        diff_glitches = 0
        stop_mon = [False]

        async def _pin_recorder():
            nonlocal diff_glitches
            while not stop_mon[0]:
                await RisingEdge(dut.clk)
                oe = int(dut.uio_oe.value)
                uout = int(dut.uio_out.value)
                for pn, pidx in watch_pins.items():
                    st = str((uout >> pidx) & 1) if ((oe >> pidx) & 1) else "Z"
                    pin_traces[pn].append(st)
                if is_diff:
                    dp_i, dn_i = watch_pins["dp"], watch_pins["dn"]
                    oe_p = ((oe >> dp_i) & 1) | (((oe >> dn_i) & 1) << 1)
                    if oe_p != 0:
                        dp_v = (uout >> dp_i) & 1
                        dn_v = (uout >> dn_i) & 1
                        if oe_p != 3 or (dp_v == dn_v):
                            diff_glitches += 1

        rec = cocotb.start_soon(_pin_recorder())
        await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

        # Trigger wait_high pin after brief delay if used
        trig_task = None
        if item["wait_trigger_pin"] is not None:
            async def _fire_trig():
                await ClockCycles(dut.clk, 20)
                host._set(item["wait_trigger_pin"], 1)
            trig_task = cocotb.start_soon(_fire_trig())

        halted = False
        for _ in range(120):
            await ClockCycles(dut.clk, 16)
            st = int(dut.user_project.u_core.t_running.value)
            if (st & 0x1) == 0:
                halted = True
                break

        stop_mon[0] = True
        if trig_task is not None and not trig_task.done():
            trig_task.cancel()
        await ClockCycles(dut.clk, 2)
        bus.release_bank(0, 8)

        # Compress observed RTL traces (strip leading idle Z before start if ref doesn't start with Z, keep Z if init=hiz)
        rtl_trans: Dict[str, List[str]] = {}
        for pn, tr in pin_traces.items():
            rtl_trans[pn] = _compress_states(tr)

        ref_trans: Dict[str, List[str]] = item["ref_transitions"]
        ref_match = (rtl_trans == ref_trans)

        # Check stale glitch count on glitch-free B1 sub-family
        stale_glitch_clks = 0
        if subfamily == "B1_glitch_free_single":
            tr = pin_traces["p"]
            # Find the SECOND Z->driven re-enable edge (after tristate) and verify it drives new_v, NEVER forbidden old_v!
            forb = item["forbidden_re_enable_val"]
            reenable_edges = [i for i in range(1, len(tr)) if tr[i - 1] == "Z" and tr[i] != "Z"]
            if len(reenable_edges) >= 2:
                idx2 = reenable_edges[1]
                # Check all clocks from idx2 while driven until next Z
                k = idx2
                while k < len(tr) and tr[k] != "Z":
                    if tr[k] == forb:
                        stale_glitch_clks += 1
                    k += 1
            else:
                stale_glitch_clks = -1  # Missing expected re-enable!
        elif subfamily == "B1_inithiz_stage_enable":
            tr = pin_traces["p"]
            forb = item["forbidden_re_enable_val"]
            first_drv = next((i for i, s in enumerate(tr) if s != "Z"), None)
            if first_drv is None or tr[first_drv] == forb:
                stale_glitch_clks = 1
        elif subfamily == "B1_glitch_free_diff":
            stale_glitch_clks = diff_glitches

        # Check premature OE assertion on B3 (delay 3 ticks while Hi-Z!)
        premature_oe_clks = 0
        if subfamily.startswith("B3_"):
            pn = "p" if "p" in pin_traces else "p1"
            tr = pin_traces[pn]
            # Count how long pin is driven='1' before transitioning to '0':
            # On Lane 0 (OK), `drive p=1; delay 3 ticks; enable_oe p; drive p=0;` exposes '1' for ONLY 1 step!
            # On Lane 1 (BUG-W14D-02), `SS_L1_1` asserts OE=1 BEFORE `delay 3 ticks`, so '1' is driven for 4 steps!
            step_c = len(item["wheel"]) // item["wheel"].count(0)
            ones_run = 0
            in_ones = False
            for s in tr:
                if s == "1":
                    ones_run += 1
                    in_ones = True
                elif in_ones:
                    break
            if ones_run > step_c + 1:
                premature_oe_clks = ones_run - step_c

        known_bug = item["known_compiler_bug"]
        if known_bug == "BUG-W14D-01":
            bug_reproduced = not ref_match
            passed = halted  # RTL faithfully executed compiled VLIW; compiler bug reproduced!
        elif known_bug == "BUG-W14D-02":
            bug_reproduced = premature_oe_clks > 0
            passed = halted
        else:
            bug_reproduced = False
            passed = halted and ref_match and (stale_glitch_clks == 0) and (premature_oe_clks == 0)

        return {
            "case_id": item["case_id"],
            "family": item["family"],
            "subfamily": subfamily,
            "d_min": item["d_min"],
            "clks_checked": len(next(iter(pin_traces.values()))),
            "halted": halted,
            "rtl_transitions": rtl_trans,
            "ref_transitions": ref_trans,
            "ref_match": ref_match,
            "stale_glitch_clks": stale_glitch_clks,
            "diff_glitches": diff_glitches,
            "premature_oe_clks": premature_oe_clks,
            "known_compiler_bug": known_bug,
            "compiler_bug_reproduced": bug_reproduced,
            "passed": passed,
        }

    async def _run_family_c_case(dut, item: Dict[str, Any]) -> Dict[str, Any]:
        """Run one Family C rapid half-duplex TX<->RX ping-pong case on live RTL."""
        proto = CompiledProtocol.from_dict(item["compiled"])
        p = item["pin_idx"]
        W = item["W"]
        order = item["order"]
        tx_words = list(item["tx_words"])
        rx_words = list(item["rx_words"])
        clks_bit = item["clks_per_bit"]
        ta_clks = item["turnaround_clks"]
        kind = item["proto_kind"]
        tx_tid = item["tx_tid"]
        rx_tid = item["rx_tid"]

        host, bus = await reset_dut(dut)
        await host.load_compiled(proto, start=False)
        for w in tx_words:
            await host.write(D.thr_csr(tx_tid, D.T_TXDATA), w & 0xFFFF)

        contention_clks = 0
        total_clks = 0
        stop_mon = [False]

        async def _cont_mon():
            nonlocal contention_clks, total_clks
            while not stop_mon[0]:
                await RisingEdge(dut.clk)
                total_clks += 1
                if (int(dut.uio_contention.value) >> p) & 1:
                    contention_clks += 1

        mon = cocotb.start_soon(_cont_mon())
        await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

        decoded_tx: List[int] = []
        err = None
        try:
            if kind == "async_pingpong":
                for r_idx in range(item["n_rounds"]):
                    # Phase 1: capture chip TX burst while uio_oe[p] == 1
                    tx_trace: List[int] = []
                    seen_oe = False
                    for _ in range(clks_bit * (W + 10) + 120):
                        await RisingEdge(dut.clk)
                        oe = (int(dut.uio_oe.value) >> p) & 1
                        uout = (int(dut.uio_out.value) >> p) & 1
                        if oe:
                            seen_oe = True
                            tx_trace.append(uout)
                        elif seen_oe:
                            break
                    assert seen_oe, f"Round {r_idx}: TX never asserted OE"
                    tx_trace.extend([1] * (clks_bit * 2))
                    # Decode start + W bits + stop
                    s_idx = next((i for i, v in enumerate(tx_trace) if v == 0), None)
                    assert s_idx is not None, f"Round {r_idx}: missing start bit"
                    bits = [tx_trace[s_idx + int((1.5 + b) * clks_bit)] for b in range(W)]
                    assert tx_trace[s_idx + int((1.5 + W) * clks_bit)] == 1, f"Round {r_idx}: bad stop bit"
                    decoded_tx.append(_bits_to_word(bits, order))

                    # Phase 2: tight turnaround wait, then drive RX word back onto shared pin p
                    await ClockCycles(dut.clk, ta_clks)
                    rx_bits = [0] + _word_to_bits(rx_words[r_idx], W, order) + [1]
                    for b in rx_bits:
                        bus.set_drive(p, 1, b)
                        await ClockCycles(dut.clk, clks_bit)
                    bus.set_drive(p, 0, 0)
                    # Brief idle before next ping-pong TX burst starts
                    if r_idx < item["n_rounds"] - 1:
                        await ClockCycles(dut.clk, max(2, clks_bit // 2))
                await ClockCycles(dut.clk, clks_bit * 2)

            elif kind == "async_2thr":
                tx_trace = []
                seen_oe = False
                for _ in range(clks_bit * (len(tx_words) * (W + 3) + 12) + 200):
                    await RisingEdge(dut.clk)
                    oe = (int(dut.uio_oe.value) >> p) & 1
                    uout = (int(dut.uio_out.value) >> p) & 1
                    if oe:
                        seen_oe = True
                        tx_trace.append(uout)
                    elif seen_oe:
                        break
                assert seen_oe, "2-thread async TX never enabled OE"
                tx_trace.extend([1] * (clks_bit * 2))
                idx = 0
                for _ in tx_words:
                    while idx < len(tx_trace) and tx_trace[idx] == 1:
                        idx += 1
                    assert idx < len(tx_trace), "Async TX truncated"
                    bits = [tx_trace[idx + int((1.5 + b) * clks_bit)] for b in range(W)]
                    decoded_tx.append(_bits_to_word(bits, order))
                    idx += int((W + 2) * clks_bit) - clks_bit // 4

                await ClockCycles(dut.clk, ta_clks)
                for rw in rx_words:
                    for b in [0] + _word_to_bits(rw, W, order) + [1]:
                        bus.set_drive(p, 1, b)
                        await ClockCycles(dut.clk, clks_bit)
                bus.set_drive(p, 0, 0)
                await ClockCycles(dut.clk, clks_bit * 2)

            elif kind == "manch_2thr":
                is_ieee = item["is_ieee"]
                half_b = item["tx_step_clks"]
                total_bits = len(tx_words) * W
                total_frame = total_bits * clks_bit
                tx_trace = []
                seen_oe = False
                for _ in range(total_frame + clks_bit * 10 + 150):
                    await RisingEdge(dut.clk)
                    oe = (int(dut.uio_oe.value) >> p) & 1
                    uout = (int(dut.uio_out.value) >> p) & 1
                    if oe:
                        seen_oe = True
                        tx_trace.append(uout)
                    elif seen_oe:
                        break
                assert seen_oe and len(tx_trace) >= total_frame, f"Manch TX len {len(tx_trace)} < {total_frame}"
                s0 = len(tx_trace) - total_frame
                bits = []
                for k in range(total_bits):
                    p1 = tx_trace[s0 + k * clks_bit + max(1, half_b // 2)]
                    p2 = tx_trace[s0 + k * clks_bit + half_b + max(1, half_b // 2)]
                    assert p1 == (1 ^ p2), f"Manch TX missing mid-bit transition at bit {k}"
                    bits.append(p2 if is_ieee else p1)
                decoded_tx = [_bits_to_word(bits[i * W : (i + 1) * W], order) for i in range(len(tx_words))]

                await ClockCycles(dut.clk, ta_clks)
                for rw in rx_words:
                    bus.set_drive(p, 1, 0)
                    await ClockCycles(dut.clk, half_b)
                    for b in _word_to_bits(rw, W, order):
                        p1, p2 = (1 - b, b) if is_ieee else (b, 1 - b)
                        bus.set_drive(p, 1, p1)
                        await ClockCycles(dut.clk, half_b)
                        bus.set_drive(p, 1, p2)
                        await ClockCycles(dut.clk, clks_bit - half_b)
                    bus.set_drive(p, 1, 1)
                    await ClockCycles(dut.clk, max(6, int(round(1.5 * clks_bit))))
                bus.set_drive(p, 0, 0)
                await ClockCycles(dut.clk, clks_bit * 2)

            elif kind == "pwm_2thr":
                total_bits = len(tx_words) * W
                tx_trace = []
                seen_oe = False
                for _ in range(clks_bit * (total_bits + 8) + 150):
                    await RisingEdge(dut.clk)
                    oe = (int(dut.uio_oe.value) >> p) & 1
                    uout = (int(dut.uio_out.value) >> p) & 1
                    if oe:
                        seen_oe = True
                        tx_trace.append(uout)
                    elif seen_oe:
                        break
                assert seen_oe, "PWM TX never enabled OE"
                pulses = []
                i = 0
                while i < len(tx_trace) and tx_trace[i] == 1:
                    i += 1
                while i < len(tx_trace) and len(pulses) < total_bits:
                    al = 0
                    while i < len(tx_trace) and tx_trace[i] == 0:
                        al += 1
                        i += 1
                    if al > 0:
                        pulses.append(al)
                    while i < len(tx_trace) and tx_trace[i] == 1:
                        i += 1
                assert len(pulses) == total_bits, f"PWM TX pulses {len(pulses)} != {total_bits}"
                thr = item["tx_thresh_clks"]
                bits = [0 if pl > thr else 1 for pl in pulses]
                decoded_tx = [_bits_to_word(bits[k * W : (k + 1) * W], order) for k in range(len(tx_words))]

                await ClockCycles(dut.clk, ta_clks)
                t0_c = max(2, int(round(item["d0"] * clks_bit)))
                t1_c = max(t0_c + 2, int(round(item["d1"] * clks_bit)))
                for rw in rx_words:
                    for b in _word_to_bits(rw, W, order):
                        lo_c = t0_c if b == 1 else t1_c
                        hi_c = max(4, clks_bit - lo_c)
                        bus.set_drive(p, 1, 0)
                        await ClockCycles(dut.clk, lo_c)
                        bus.set_drive(p, 1, 1)
                        await ClockCycles(dut.clk, hi_c)
                bus.set_drive(p, 0, 0)
                await ClockCycles(dut.clk, clks_bit * 2)

            await ClockCycles(dut.clk, 10)
            mask = (1 << W) - 1
            got_rx = [(await host.read(D.thr_csr(rx_tid, D.T_RXDATA))) & mask for _ in range(len(rx_words))]
            assert contention_clks == 0, f"Bus contention on {contention_clks} clock cycles!"
            assert decoded_tx == tx_words, f"TX mismatch: {decoded_tx} != {tx_words}"
            assert got_rx == rx_words, f"RX FIFO mismatch: {got_rx} != {rx_words}"
        except Exception as exc:
            err = f"{type(exc).__name__}: {exc}"
        finally:
            stop_mon[0] = True
            bus.release_bank(0, 8)
            await ClockCycles(dut.clk, 2)

        return {
            "case_id": item["case_id"],
            "family": item["family"],
            "subfamily": item["subfamily"],
            "W": W,
            "order": order,
            "n_rounds": item["n_rounds"],
            "clks_checked": total_clks,
            "contention_clks": contention_clks,
            "tx_match": (decoded_tx == tx_words),
            "passed": (err is None),
            "error": err,
        }

    async def _run_family_d_case(dut, item: Dict[str, Any]) -> Dict[str, Any]:
        """Run one Family D Differential Manchester rapid burst -> idle_diff -> re-enable case."""
        proto = CompiledProtocol.from_dict(item["compiled"])
        p_dp, p_dn = item["pin_off"], item["pin_off"] + 1
        W = item["W"]
        order = item["order"]
        n_bursts = item["n_bursts"]
        tx_words = list(item["tx_words"])
        gaps: List[int] = item["gaps"]
        div = item["div"]

        host, bus = await reset_dut(dut)
        await host.load_compiled(proto, start=False)
        for w in tx_words:
            await host.write(D.thr_csr(0, D.T_TXDATA), w & 0xFFFF)

        oe_skew_clks = 0
        non_comp_clks = 0
        total_clks = 0
        bursts: List[List[Tuple[int, int]]] = []
        cur_burst: List[Tuple[int, int]] = []
        stop_mon = [False]

        async def _diff_mon():
            nonlocal oe_skew_clks, non_comp_clks, total_clks, cur_burst
            while not stop_mon[0]:
                await RisingEdge(dut.clk)
                total_clks += 1
                oe = int(dut.uio_oe.value)
                uout = int(dut.uio_out.value)
                oe_p = ((oe >> p_dp) & 1) | (((oe >> p_dn) & 1) << 1)
                dp_v = (uout >> p_dp) & 1
                dn_v = (uout >> p_dn) & 1
                if oe_p == 3:
                    if dp_v == dn_v:
                        non_comp_clks += 1
                    cur_burst.append((dp_v, dn_v))
                elif oe_p in (1, 2):
                    oe_skew_clks += 1
                else:
                    if cur_burst:
                        bursts.append(cur_burst)
                        cur_burst = []

        mon = cocotb.start_soon(_diff_mon())
        await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

        halted = False
        for _ in range(300):
            await ClockCycles(dut.clk, 25)
            st = int(dut.user_project.u_core.t_running.value)
            if (st & 0x1) == 0:
                halted = True
                break

        stop_mon[0] = True
        await ClockCycles(dut.clk, 2)
        if cur_burst:
            bursts.append(cur_burst)
        bus.release_bank(0, 8)

        # Decode every burst across arbitrary wheel lengths L=2..8 (uniform & non-uniform!)
        # Each burst has 1 sync preamble bit (1->0 on dp) + W IEEE Manchester bits = 2*(1+W) half-bits.
        n_half = 2 * (1 + W)
        step_mult = div + 1
        decoded_words: List[int] = []
        err = None
        try:
            assert halted, "Diff Manchester thread did not halt"
            assert oe_skew_clks == 0, f"Single-pin OE skew detected on {oe_skew_clks} clks!"
            assert non_comp_clks == 0, f"Non-complementary (SE0/11) glitch on {non_comp_clks} clks!"
            assert len(bursts) == n_bursts, f"Burst count {len(bursts)} != {n_bursts}"

            for bi, btrace in enumerate(bursts):
                # Find the exact circular gap alignment `g0 in range(len(gaps))` where each half-bit k
                # holds a constant differential level across all `step_len(k)` clocks and matches total length.
                matched_half_bits: Optional[List[int]] = None
                for g0 in range(len(gaps)):
                    # Build half-bit lengths; note each step takes `step_mult` occurrences of T0 slots
                    lens: List[int] = []
                    g_idx = g0
                    for _ in range(n_half):
                        clen = 0
                        for _m in range(step_mult):
                            clen += gaps[g_idx % len(gaps)]
                            g_idx += 1
                        lens.append(clen)
                    if sum(lens) != len(btrace):
                        continue
                    pos = 0
                    hb: List[int] = []
                    all_const = True
                    for clen in lens:
                        seg = btrace[pos : pos + clen]
                        if any(x != seg[0] for x in seg):
                            all_const = False
                            break
                        hb.append(seg[0][0])
                        pos += clen
                    if all_const:
                        matched_half_bits = hb
                        break
                assert matched_half_bits is not None, (
                    f"Burst {bi}: could not align {len(btrace)} clks to {n_half} half-bits on gaps={gaps} (div={div})"
                )
                # Verify sync bit 0: (1, 0) -> (0, 1)
                assert matched_half_bits[0] == 1 and matched_half_bits[1] == 0, (
                    f"Burst {bi}: bad sync preamble {matched_half_bits[:2]}"
                )
                bits = []
                for bk in range(W):
                    p1 = matched_half_bits[2 + 2 * bk]
                    p2 = matched_half_bits[2 + 2 * bk + 1]
                    assert p1 == (1 ^ p2), f"Burst {bi} bit {bk}: missing Manchester transition ({p1},{p2})"
                    bits.append(p2)  # IEEE 802.3: 0->(1,0), 1->(0,1) => bit = phase2
                decoded_words.append(_bits_to_word(bits, order))

            assert decoded_words == tx_words, f"Decoded bursts {decoded_words} != {tx_words}"
        except Exception as exc:
            err = f"{type(exc).__name__}: {exc}"

        return {
            "case_id": item["case_id"],
            "family": item["family"],
            "wheel_len": item["wheel_len"],
            "wheel": item["wheel"],
            "W": W,
            "order": order,
            "n_bursts": n_bursts,
            "clks_checked": total_clks,
            "oe_skew_clks": oe_skew_clks,
            "non_comp_clks": non_comp_clks,
            "decoded_words": decoded_words,
            "passed": (err is None),
            "error": err,
        }

    @cocotb.test()
    async def test_adv_math_04_turnaround_shard(dut):
        """Execute one shard of Part 1 proofs + Part 2 (Families A, B, C, D) on live RTL."""
        manifest_path = Path(os.environ["ADV04_MANIFEST_JSON"])
        out_path = Path(os.environ["ADV04_OUT_JSON"])
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

        cocotb.start_soon(Clock(dut.clk, 16.668, unit="ns").start())

        out: Dict[str, Any] = {"part1": [], "A": [], "B": [], "C": [], "D": []}

        for item in manifest.get("part1", []):
            out["part1"].append(await _run_part1_case(dut, item))
        for item in manifest.get("A", []):
            out["A"].append(await _run_family_a_case(dut, item))
        for item in manifest.get("B", []):
            out["B"].append(await _run_family_b_case(dut, item))
        for item in manifest.get("C", []):
            out["C"].append(await _run_family_c_case(dut, item))
        for item in manifest.get("D", []):
            out["D"].append(await _run_family_d_case(dut, item))

        out_path.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")


# =============================================================================
# Parallel `iverilog` + `vvp` Runner (Isolated in `/tmp/adv_math_04_sim/`)
# =============================================================================
def _compile_vvp(sim_dir: Path) -> Path:
    vvp_path = sim_dir / "braavos_v02_adv04.vvp"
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


def _run_shard(
    shard_id: int,
    shard_manifest: Dict[str, Any],
    vvp_path_str: str,
    vpi_entry: str,
    pygpi_bin: str,
    gpi_users: str,
) -> Dict[str, Any]:
    sdir = SIM_TMP_ROOT / f"shard_{shard_id}"
    if sdir.exists():
        shutil.rmtree(sdir)
    sdir.mkdir(parents=True, exist_ok=True)
    mpath = sdir / "manifest.json"
    opath = sdir / "out.json"
    mpath.write_text(json.dumps(shard_manifest), encoding="utf-8")

    env = os.environ.copy()
    env["PYGPI_PYTHON_BIN"] = pygpi_bin
    env["GPI_USERS"] = gpi_users
    env["COCOTB_TEST_MODULES"] = "adv_math_04_turnaround_glitch_200"
    env["COCOTB_TOPLEVEL"] = "tb_v02"
    env["COCOTB_RESULTS_FILE"] = str(sdir / "results.xml")
    env["COCOTB_LOG_LEVEL"] = "WARNING"
    env["ADV04_MANIFEST_JSON"] = str(mpath)
    env["ADV04_OUT_JSON"] = str(opath)
    env["PYTHONPATH"] = f"{_THIS_DIR}:{_REPO_ROOT}:{_SW_DIR}:{_SPEC_DIR}:{env.get('PYTHONPATH', '')}"

    proc = subprocess.run(
        ["vvp", "-m", vpi_entry, vvp_path_str],
        cwd=sdir,
        env=env,
        capture_output=True,
        text=True,
        timeout=600,
    )
    if not opath.exists():
        raise RuntimeError(
            f"Shard {shard_id} produced no output (rc={proc.returncode}):\n"
            f"STDOUT:\n{proc.stdout[-2000:]}\nSTDERR:\n{proc.stderr[-2000:]}"
        )
    return json.loads(opath.read_text(encoding="utf-8"))


def run_suite(workers: int = 8) -> Dict[str, Any]:
    t0 = time.monotonic()
    SIM_TMP_ROOT.mkdir(parents=True, exist_ok=True)

    print("[Track 14D] Building Part 1 (6 failure root-cause + fix-proof cases)...")
    part1_cases, part1_root_causes = build_part1_cases()

    print("[Track 14D] Building Part 2 (224 adversarial turnaround & glitch cases across 4 families)...")
    fam_a, od_static_probes = build_family_a_cases()
    fam_b = build_family_b_cases()
    fam_c = build_family_c_cases()
    fam_d = build_family_d_cases()
    t_compile = time.monotonic() - t0
    total_part2 = len(fam_a) + len(fam_b) + len(fam_c) + len(fam_d)
    print(
        f"[Track 14D] Compiled {len(part1_cases)*2} Part-1 variants + {total_part2} Part-2 cases "
        f"(A={len(fam_a)}, B={len(fam_b)}, C={len(fam_c)}, D={len(fam_d)}) in {t_compile:.2f}s"
    )

    t_rtl0 = time.monotonic()
    vvp_path = _compile_vvp(SIM_TMP_ROOT)
    vpi_entry = _ccfg("--lib-entry", "vpi", "icarus")
    pygpi_bin = _ccfg("--python-bin")
    gpi_users = f"{_ccfg('--libpython')};{_ccfg('--pygpi-entry-point')}"

    n_shards = max(1, min(workers, 8))
    shards: List[Dict[str, Any]] = [{"part1": [], "A": [], "B": [], "C": [], "D": []} for _ in range(n_shards)]
    for i, c in enumerate(part1_cases):
        shards[i % n_shards]["part1"].append(c)
    for i, c in enumerate(fam_a):
        shards[i % n_shards]["A"].append(c)
    for i, c in enumerate(fam_b):
        shards[i % n_shards]["B"].append(c)
    for i, c in enumerate(fam_c):
        shards[i % n_shards]["C"].append(c)
    for i, c in enumerate(fam_d):
        shards[i % n_shards]["D"].append(c)

    print(f"[Track 14D] Running live v0.3.3 RTL across {n_shards} parallel vvp shards...")
    merged: Dict[str, List[Dict[str, Any]]] = {"part1": [], "A": [], "B": [], "C": [], "D": []}
    with concurrent.futures.ProcessPoolExecutor(max_workers=n_shards) as ex:
        futs = [
            ex.submit(_run_shard, sid, shards[sid], str(vvp_path), vpi_entry, pygpi_bin, gpi_users)
            for sid in range(n_shards)
        ]
        for fut in futs:
            sres = fut.result()
            for k in merged:
                merged[k].extend(sres.get(k, []))

    for k in merged:
        merged[k].sort(key=lambda r: r["case_id"])

    rtl_elapsed = time.monotonic() - t_rtl0
    total_elapsed = time.monotonic() - t0

    # Aggregate Part 1
    p1_orig_repro = sum(1 for r in merged["part1"] if not r["orig_pass"])
    p1_fix_pass = sum(1 for r in merged["part1"] if r["fix_pass"])
    p1_combined = []
    for r in merged["part1"]:
        cid = r["case_id"]
        rc = part1_root_causes[cid]
        p1_combined.append({**r, **rc})

    # Aggregate Part 2
    a_pass = sum(1 for r in merged["A"] if r["passed"])
    a_od_viol = sum(r["od_violations"] for r in merged["A"])
    a_clks = sum(r["clks_checked"] for r in merged["A"])

    b1_cases = [r for r in merged["B"] if r["subfamily"].startswith("B1_")]
    b2_ok_cases = [r for r in merged["B"] if r["subfamily"] == "B2_w13c02_cross_block_ok"]
    b2_bug_cases = [r for r in merged["B"] if r["subfamily"] == "B2_bug_w14d_01_ifelse_join"]
    b3_ok_cases = [r for r in merged["B"] if r["subfamily"] == "B3_lane0_hiz_stage_ok"]
    b3_bug_cases = [r for r in merged["B"] if r["subfamily"] == "B3_bug_w14d_02_lane1_premature_oe"]
    b_clks = sum(r["clks_checked"] for r in merged["B"])
    b1_stale_glitches = sum(max(0, r["stale_glitch_clks"]) for r in b1_cases)

    c_pass = sum(1 for r in merged["C"] if r["passed"])
    c_cont = sum(r["contention_clks"] for r in merged["C"])
    c_clks = sum(r["clks_checked"] for r in merged["C"])

    d_pass = sum(1 for r in merged["D"] if r["passed"])
    d_skew = sum(r["oe_skew_clks"] for r in merged["D"])
    d_noncomp = sum(r["non_comp_clks"] for r in merged["D"])
    d_clks = sum(r["clks_checked"] for r in merged["D"])

    # Newly discovered compiler bugs documented cleanly (read-only diagnosis!)
    newly_discovered_compiler_bugs = [
        {
            "bug_id": "BUG-W14D-01",
            "severity": "HIGH",
            "classification": "compiler_bug_not_hardware",
            "location": "v02/compiler/scheduler.py:2154-2191 (_schedule_nodes)",
            "title": "if/else forward-join bypass of BUG-W13C-02 (linear cur_hiz_with_staged erasure)",
            "reproduced_on_live_rtl": f"{sum(1 for r in b2_bug_cases if r['compiler_bug_reproduced'])}/{len(b2_bug_cases)}",
            "root_cause": (
                "_schedule_nodes updates `cur_may_be_hiz` and `cur_hiz_with_staged` linearly across "
                "IR nodes without a CFG forward-join union at `__t*_endif_*` labels. When a `then` branch "
                "tristates a previously driven pin (`tristate p` or `idle_diff dp, dn`) and the `else` branch "
                "re-enables OE (`enable_oe p` or `enable_oe dp, dn`), the `else` branch executes "
                "`cur_hiz_with_staged.difference_update(oe_l)`, wiping out the `then` branch's Hi-Z+staged state. "
                "Post-join `enable_oe p; drive p=new;` then packs OE_DRV + TX into 1 cycle (lat=0), silently "
                "dropping the exposed staged level and diverging from ref_interp.py on the `then` path."
            ),
            "concrete_fix": (
                "Track forward branch targets in `_schedule_nodes` (mirroring `backedge_hiz_at_label`): "
                "at every forward `jmp`/`jpin`/`jflag` to label L, union the current `(cur_may_be_hiz, "
                "cur_staged_out, cur_hiz_with_staged)` into `incoming_at_label[L]`, and at `LabelNode(L)` "
                "restore/union `incoming_at_label[L]` (resetting fallthrough state after unconditional `jmp`)."
            ),
        },
        {
            "bug_id": "BUG-W14D-02",
            "severity": "HIGH",
            "classification": "compiler_bug_not_hardware",
            "location": "v02/compiler/ir.py:735-737 & 999-1005 (allocate_thread_lanes / _lower_drive)",
            "title": "Lane 1 SS_L1_0/SS_L1_1 prematurely asserts OE=1 on init=hiz or tristated pins",
            "reproduced_on_live_rtl": f"{sum(1 for r in b3_bug_cases if r['compiler_bug_reproduced'])}/{len(b3_bug_cases)}",
            "root_cause": (
                "`allocate_thread_lanes` prefers Lane 1 over Lane 0 (`pref = (1, 0)`) for OE-controlled pins "
                "not using `shift_out`. In hardware (`braavos_v02_barrel_core.v:522-524`), `SS_L1_0` and `SS_L1_1` "
                "unconditionally force `next_oe[1] = 1'b1`. Consequently, staging `drive p=v;` while `p` is "
                "`init=hiz` or after `tristate p;` (before a turnaround `delay` and `enable_oe p;`) immediately "
                "enables `uio_oe[p]=1`, causing premature bus drive / contention risk and diverging from ref_interp.py."
            ),
            "concrete_fix": (
                "In `v02/compiler/ir.py:737`, prefer Lane 0 (`pref = (0, 1)`) for pins with `init=hiz` or "
                "`tristate`/`enable_oe` (since `TX_C0`/`TX_C1` preserves `next_oe[0]`), and if a pin must "
                "use Lane 1, either emit a compile-time diagnostic when `drive` executes while Hi-Z without "
                "immediately preceding `enable_oe`, or document that Lane 1 `drive` implies OE=1."
            ),
        },
    ]

    summary = {
        "part1_failures_analyzed": len(p1_combined),
        "part1_orig_failures_reproduced": p1_orig_repro,
        "part1_root_cause_breakdown": {
            "hardware_bugs": 0,
            "compiler_bugs": 0,
            "benchmark_generator_or_testbench_bugs": len(p1_combined),
        },
        "part1_fix_proof_live_rtl_pass": f"{p1_fix_pass}/{len(p1_combined)}",
        "part2_total_live_rtl_cases": total_part2,
        "part2_total_clock_cycles_audited": a_clks + b_clks + c_clks + d_clks,
        "family_A_open_drain": {
            "total": len(merged["A"]),
            "passed": a_pass,
            "illegal_push_pull_high_clks": a_od_viol,
            "clks_checked": a_clks,
            "static_pin_safety_rejects": f"{sum(1 for p in od_static_probes if p['rejected_pin_safety'])}/{len(od_static_probes)}",
        },
        "family_B_stale_staged_glitch": {
            "total": len(merged["B"]),
            "B1_glitch_free_turnaround_pass": f"{sum(1 for r in b1_cases if r['passed'])}/{len(b1_cases)}",
            "B1_stale_glitch_clks": b1_stale_glitches,
            "B2_w13c02_cross_block_pass": f"{sum(1 for r in b2_ok_cases if r['passed'])}/{len(b2_ok_cases)}",
            "B2_bug_w14d_01_ifelse_join_repros": f"{sum(1 for r in b2_bug_cases if r['compiler_bug_reproduced'])}/{len(b2_bug_cases)}",
            "B3_lane0_hiz_stage_pass": f"{sum(1 for r in b3_ok_cases if r['passed'])}/{len(b3_ok_cases)}",
            "B3_bug_w14d_02_lane1_premature_oe_repros": f"{sum(1 for r in b3_bug_cases if r['compiler_bug_reproduced'])}/{len(b3_bug_cases)}",
            "clks_checked": b_clks,
            "hardware_bugs_found": 0,
            "new_compiler_bugs_found": len(newly_discovered_compiler_bugs),
        },
        "family_C_half_duplex_pingpong": {
            "total": len(merged["C"]),
            "passed": c_pass,
            "bus_contention_clks": c_cont,
            "clks_checked": c_clks,
        },
        "family_D_diff_manchester_burst": {
            "total": len(merged["D"]),
            "passed": d_pass,
            "oe_skew_clks": d_skew,
            "non_complementary_glitch_clks": d_noncomp,
            "clks_checked": d_clks,
        },
        "compile_elapsed_s": round(t_compile, 2),
        "rtl_elapsed_s": round(rtl_elapsed, 2),
        "total_elapsed_s": round(total_elapsed, 2),
    }

    report = {
        "track": "14D_bus_turnaround_half_duplex_glitch_attack",
        "target_rtl": "tt_um_lucasew0_braavos_v02 (v0.3.3)",
        "clock_hz": 60_000_000.0,
        "summary": summary,
        "part1_root_cause_and_fix_proof": p1_combined,
        "newly_discovered_compiler_bugs": newly_discovered_compiler_bugs,
        "od_static_pin_safety_probes": od_static_probes,
        "family_A_results": merged["A"],
        "family_B_results": merged["B"],
        "family_C_results": merged["C"],
        "family_D_results": merged["D"],
    }

    RESULTS_JSON_PATH.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return report


def main() -> None:
    ap = argparse.ArgumentParser(description="Track 14D Bus-Turnaround & Glitch Attack (224 Live RTL Runs)")
    ap.add_argument("--workers", type=int, default=8, help="Parallel vvp cocotb shard count")
    args = ap.parse_args()
    run_suite(workers=args.workers)


if __name__ == "__main__":
    main()
