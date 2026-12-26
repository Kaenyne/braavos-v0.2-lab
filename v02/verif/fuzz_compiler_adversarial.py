#!/usr/bin/env python3
"""BRAAVOS v0.2 Track 8E — Targeted Adversarial Compiler Fuzzer.

Generates 140 targeted adversarial valid `.bproto` programs across 4 brutal
weak-spot families plus 44 adversarial infeasible/malformed negative cases:

  Family A (35): Deeply Nested Unequal Control Flow
                 (`if/else` with unequal branch lengths nested inside `repeat`
                  inside `while`/`do..while` inside `at_rate`, plus `d_max` and
                  `d<=2` branch-stall wheels).
  Family B (35): `FLOW_RPT` + `FLOW_WAIT` + `dly > 0` + `crc` + `push`/`pull`
                 Boundary Torture (single-instruction RPT bodies, `FLOW_WAIT`
                 and `dly > 0` inside RPT, back-to-back repeats, loop entry/exit
                 boundaries hammering Wave 7A rollback & peephole rules).
  Family C (35): 3-Thread & 4-Thread Concurrent `.bproto` Contention
                 (3 and 4 simultaneous threads sharing Pin-CLC LUT4s, TCAM FSM
                  rules/traps, shared input pins, and uneven wheels `[0,1,2]`,
                  `[0,1,0,2]`, `[0,1,2,3]`, `[0,1,2,0,3,1,2,3]`).
  Family D (35): Worst-Case DAG Dependency & Register-Pressure Chains
                 (dense RAW/WAR/WAW chains mixing `pin_out`, `pin_oe`,
                  `shift_out`, `shift_in`, `crc`, `tx_pull`, `rx_push`,
                  `arb_check`, differential TX/RX, and nested X/Y/RPT pressure).
  Negative (44): Infeasible dual-bound timing (`d_max`, `d<=2` stall, CFG max
                 path, oversampling off-by-one), register/SRAM/lane/CRC/CLC/TCAM
                 exhaustion, open-drain safety, and semantic/parse errors.

Can run standalone (`python3 v02/verif/fuzz_compiler_adversarial.py`) to execute
both compile/ref_interp validation and full live `iverilog` + `cocotb` RTL
differential simulation (writing `v02/verif/fuzz_adversarial_results.json`).
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple, Type

_VERIF_DIR = Path(__file__).resolve().parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"
for _p in (str(_REPO_ROOT), str(_SW_DIR), str(_SPEC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from v02.compiler.backend import CompiledProtocol, compile_protocol  # noqa: E402
from v02.compiler.errors import (  # noqa: E402
    CompilerError,
    ParseError,
    PinSafetyError,
    ResourceError,
    SemanticError,
    TimingError,
)
from v02.compiler.frontend import ProtocolAST, parse_bproto  # noqa: E402
from v02.compiler.ref_interp import (  # noqa: E402
    ProtocolRefResult,
    interpret_protocol,
)


@dataclass
class AdversarialFuzzCase:
    """One deterministic targeted adversarial differential fuzz test case."""

    case_id: str
    family: str
    seed: int
    source: str
    wheel_override: Optional[List[int]] = None
    tx_fifos: Dict[int, List[int]] = field(default_factory=dict)
    static_uio_in: Dict[int, int] = field(default_factory=dict)
    static_ui_in: Dict[int, int] = field(default_factory=dict)
    clocked_peer: Optional[Tuple[int, int, List[int]]] = None
    timed_uio_stim: Optional[List[Tuple[int, int, int]]] = None
    frontend_uio_timeline: Optional[List[int]] = None
    # For hybrid concurrent thread + Pin-CLC/TCAM cases (Family C)
    hybrid_frontend: bool = False
    trap_tid: Optional[int] = None
    trap_flag_uio: Optional[int] = None
    check_pins: Optional[List[str]] = None
    pulse_tol_clks: Optional[int] = None
    expect_halt: bool = True
    max_sim_clks: int = 2400
    check_crc: bool = False
    od_uio_indices: List[int] = field(default_factory=list)
    notes: str = ""


@dataclass
class AdversarialNegativeCase:
    """One adversarial negative case expected to raise a specific CompilerError."""

    case_id: str
    category: str
    expected_error: Type[CompilerError]
    source: str
    wheel_override: Optional[List[int]] = None
    notes: str = ""


# =============================================================================
# Family A: Deeply Nested Unequal Control Flow (35 programs)
# =============================================================================
def _gen_family_a_nested_cfg(base_seed: int, count: int = 35) -> List[AdversarialFuzzCase]:
    cases: List[AdversarialFuzzCase] = []
    for i in range(count):
        seed = base_seed + i
        rng = random.Random(seed)
        variant = i % 5

        if variant == 0:
            # Unequal if/else nested inside repeat inside while inside/around at_rate
            in0_v = (i // 5) & 1  # Deterministically hit both short and long arms across seeds
            in1_v = rng.randint(0, 1)
            n_words = rng.choice([1, 2])
            tx_words = [rng.randint(1, 0xFF) for _ in range(n_words)]
            rep_n = rng.choice([2, 3, 4])
            # Explicit div=0 avoids BUG-8E-04 (Pass 2 auto-div underestimate on branching repeat+at_rate)
            # while stressing Pass 4 CFG min/max path verification & div=0 padding across unequal arms!
            rate_khz = rng.choice([1000, 1200, 1500])
            src = (
                f"protocol ADV_A_UNEQUAL_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        tx:   uio[0] push_pull init=0;\n"
                f"        aux:  uio[1] push_pull init=0;\n"
                f"        in0:  uio[2] input;\n"
                f"        in1:  uio[3] input;\n"
                f"    }}\n"
                f"    thread t0 [mode=tx, bits=8, order=msb, div=0] {{\n"
                f"        while tx_not_empty {{\n"
                f"            pull;\n"
                f"            repeat {rep_n} {{\n"
                f"                at_rate {rate_khz} kHz {{\n"
                f"                    if pin_high in0 {{\n"
                f"                        drive aux=1;\n"
                f"                        shift_out tx;\n"
                f"                        drive aux=0;\n"
                f"                        if pin_high in1 {{ drive aux=1; shift_out tx; }} else {{ drive aux=0; }}\n"
                f"                        drive aux=0;\n"
                f"                    }} else {{\n"
                f"                        shift_out tx;\n"
                f"                    }}\n"
                f"                }}\n"
                f"            }}\n"
                f"        }}\n"
                f"        drive aux=1;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_a_{i:02d}",
                family="family_a_nested_cfg",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                static_uio_in={2: in0_v, 3: in1_v},
                max_sim_clks=3200,
                notes=f"unequal nested if/else inside repeat({rep_n}) inside while inside at_rate {rate_khz}kHz (in0={in0_v},in1={in1_v})",
            ))

        elif variant == 1:
            # 3-level nested unequal if/else diamonds inside repeat inside while + RX shift_in + push
            in0_v = (i // 5) & 1
            in1_v = ((i // 5) >> 1) & 1
            in2_v = rng.randint(0, 1)
            n_words = rng.choice([1, 2])
            tx_words = [rng.randint(1, 0xFF) for _ in range(n_words)]
            src = (
                f"protocol ADV_A_DEEP3_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        tx:  uio[0] push_pull init=0;\n"
                f"        mk:  uio[1] push_pull init=0;\n"
                f"        in0: uio[2] input;\n"
                f"        in1: ui[0] input;\n"
                f"    }}\n"
                f"    thread t0 [mode=txrx, bits=8, order=lsb] {{\n"
                f"        while tx_not_empty {{\n"
                f"            pull;\n"
                f"            repeat 2 {{\n"
                f"                if pin_high in0 {{\n"
                f"                    drive mk=1;\n"
                f"                    if pin_high in1 {{\n"
                f"                        shift_out tx;\n"
                f"                        drive mk=0;\n"
                f"                        shift_in in0;\n"
                f"                        drive mk=1;\n"
                f"                        shift_out tx;\n"
                f"                    }} else {{\n"
                f"                        shift_out tx;\n"
                f"                        shift_in in0;\n"
                f"                    }}\n"
                f"                    drive mk=0;\n"
                f"                }} else {{\n"
                f"                    if pin_low in1 {{\n"
                f"                        shift_out tx;\n"
                f"                        drive mk=1;\n"
                f"                        drive mk=0;\n"
                f"                        drive mk=1;\n"
                f"                        shift_in in0;\n"
                f"                    }} else {{\n"
                f"                        shift_out tx;\n"
                f"                    }}\n"
                f"                    drive mk=0;\n"
                f"                }}\n"
                f"            }}\n"
                f"            push;\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_a_{i:02d}",
                family="family_a_nested_cfg",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                static_uio_in={2: in0_v},
                static_ui_in={0: in1_v},
                max_sim_clks=2800,
                notes=f"3-level unequal if/else inside repeat inside while (in0={in0_v},in1={in1_v},in2={in2_v})",
            ))

        elif variant == 2:
            # Unequal if/else where one arm has a FLOW_RPT repeat loop and the other arm is 1 op, inside at_rate!
            in0_v = (i // 5) & 1
            rep_k = rng.choice([2, 3, 4])
            src = (
                f"protocol ADV_A_RPT_IN_IF_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        p0:  uio[0] push_pull init=0;\n"
                f"        p1:  uio[1] push_pull init=0;\n"
                f"        sel: uio[2] input;\n"
                f"    }}\n"
                f"    thread t0 [div=0] {{\n"
                f"        repeat 2 {{\n"
                f"            at_rate 1000 kHz {{\n"
                f"                if pin_high sel {{\n"
                f"                    repeat {rep_k} {{\n"
                f"                        drive p0=1;\n"
                f"                        drive p0=0;\n"
                f"                    }}\n"
                f"                    drive p1=1;\n"
                f"                }} else {{\n"
                f"                    drive p1=0;\n"
                f"                }}\n"
                f"            }}\n"
                f"        }}\n"
                f"        drive p1=0;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_a_{i:02d}",
                family="family_a_nested_cfg",
                seed=seed,
                source=src,
                static_uio_in={2: in0_v},
                max_sim_clks=2200,
                notes=f"repeat({rep_k}) in then-arm vs 1-op else-arm inside at_rate (sel={in0_v})",
            ))

        elif variant == 3:
            # Non-uniform wheel (d_max=5 vs L/w=4) and fast wheels (d=2 on [0,1,0,2], d=1 on [0,0,0,0])
            # with unequal if/else + do..while inside at_rate right at the exact branch-stall budget!
            sub_v = (i // 5) % 3
            in0_v = rng.randint(0, 1)
            tx_w = rng.randint(1, 0xFF)
            if sub_v == 0:
                # Non-uniform [0,1,2,0,3,1,2,3]: T0 gaps=[3,5], d_min=3, d_max=5
                wheel = [0, 1, 2, 0, 3, 1, 2, 3]
                rate_str = "2000 kHz"
                extra_threads = (
                    "    thread t1 { repeat 4 { drive b1=1; drive b1=0; } halt; }\n"
                    "    thread t2 { repeat 4 { drive b2=1; drive b2=0; } halt; }\n"
                    "    thread t3 { repeat 4 { drive b3=1; drive b3=0; } halt; }\n"
                )
                extra_pins = (
                    "        b1: uio[4] push_pull init=0;\n"
                    "        b2: uio[5] push_pull init=0;\n"
                    "        b3: uio[6] push_pull init=0;\n"
                )
            elif sub_v == 1:
                # Fast wheel [0,1,0,2]: T0 d_min=d_max=2 -> exact 14-clk branch-stall path (233.4 ns = 14.004 clks)
                wheel = [0, 1, 0, 2]
                rate_str = "234 ns"  # 14.04 clks: exact match to 14-clk worst path (no dly!=0 pad needed -> avoids BUG-8E-03)
                extra_threads = (
                    "    thread t1 { repeat 4 { drive b1=1; drive b1=0; } halt; }\n"
                    "    thread t2 { repeat 4 { drive b2=1; drive b2=0; } halt; }\n"
                )
                extra_pins = (
                    "        b1: uio[4] push_pull init=0;\n"
                    "        b2: uio[5] push_pull init=0;\n"
                )
            else:
                # Single-thread d=1 Turbo [0,0,0,0]: d=1 exact 9-clk branch-stall path (150 ns = 9.0 clks)
                wheel = [0, 0, 0, 0]
                rate_str = "150 ns"  # 9.0 clks: 5 bundles + 2*2 clks taken-branch flush = 9 clks exact!
                extra_threads = ""
                extra_pins = ""

            src = (
                f"protocol ADV_A_WHEEL_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        tx:  uio[0] push_pull init=0;\n"
                f"        ck:  uio[1] push_pull init=0;\n"
                f"        sel: uio[2] input;\n"
                f"{extra_pins}"
                f"    }}\n"
                f"    thread t0 [mode=tx, bits=8, order=msb, div=0] {{\n"
                f"        pull;\n"
                f"        do {{\n"
                f"            at_rate {rate_str} {{\n"
                f"                if pin_high sel {{\n"
                f"                    drive ck=0;\n"
                f"                    shift_out tx;\n"
                f"                    drive ck=1;\n"
                f"                    drive ck=0;\n"
                f"                }} else {{\n"
                f"                    shift_out tx;\n"
                f"                }}\n"
                f"            }}\n"
                f"        }} while tsr_has;\n"
                f"        drive ck=0;\n"
                f"        halt;\n"
                f"    }}\n"
                f"{extra_threads}"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_a_{i:02d}",
                family="family_a_nested_cfg",
                seed=seed,
                source=src,
                wheel_override=wheel,
                tx_fifos={0: [tx_w]},
                static_uio_in={2: in0_v},
                max_sim_clks=2400,
                notes=f"unequal if/else in do..while at_rate {rate_str} on wheel={wheel} (sel={in0_v})",
            ))

        else:
            # Nested break (inside inner do..while inside outer while) + cold-terminating if inside repeat
            in0_v = (i // 5) & 1
            in1_v = rng.randint(0, 1)
            n_words = rng.choice([2, 3])
            tx_words = [rng.randint(1, 0xFF) for _ in range(n_words)]
            src = (
                f"protocol ADV_A_BREAK_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        tx:  uio[0] push_pull init=0;\n"
                f"        tag: uio[1] push_pull init=0;\n"
                f"        in0: uio[2] input;\n"
                f"        fin: uio[3] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [mode=tx, bits=8, order=msb] {{\n"
                f"        while tx_not_empty {{\n"
                f"            pull;\n"
                f"            do {{\n"
                f"                shift_out tx;\n"
                f"                if pin_high in0 {{\n"
                f"                    drive tag=1;\n"
                f"                    break;\n"
                f"                }} else {{\n"
                f"                    drive tag=0;\n"
                f"                    shift_out tx;\n"
                f"                }}\n"
                f"            }} while tsr_has;\n"
                f"            if tx_empty {{ drive fin=1; break; }}\n"
                f"            drive tag=0;\n"
                f"        }}\n"
                f"        drive fin=1;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_a_{i:02d}",
                family="family_a_nested_cfg",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                static_uio_in={2: in0_v},
                max_sim_clks=2400,
                notes=f"nested break in do..while inside while + cold exit (in0={in0_v},in1={in1_v})",
            ))
    return cases


# =============================================================================
# Family B: FLOW_RPT + FLOW_WAIT + dly > 0 + crc + push/pull Boundary Torture (35)
# =============================================================================
def _gen_family_b_rpt_wait_boundary(base_seed: int, count: int = 35) -> List[AdversarialFuzzCase]:
    cases: List[AdversarialFuzzCase] = []
    for i in range(count):
        seed = base_seed + i
        rng = random.Random(seed)
        variant = i % 5

        if variant == 0:
            # Single-instruction FLOW_RPT bodies on d=1 Turbo [0,0,0,0], d=3 [0,1,2], d=4 [0,1,2,3]
            wheel = [[0, 0, 0, 0], [0, 1, 2], [0, 1, 2, 3]][(i // 5) % 3]
            bits = rng.choice([6, 8, 10])
            mask = (1 << bits) - 1
            tx_w = rng.randint(1, mask)
            n_tog = rng.randint(3, 9)
            src = (
                f"protocol ADV_B_1INST_RPT_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        tx: uio[0] push_pull init=0;\n"
                f"        mk: uio[1] push_pull init=0;\n"
                f"    }}\n"
                f"    crc c0 = crc16_usb on tx(t0);\n"
                f"    thread t0 [mode=tx, bits={bits}, order=lsb, div=0] {{\n"
                f"        crc_init;\n"
                f"        pull;\n"
                f"        repeat {bits} {{ shift_out tx crc; }}\n"
                f"        repeat {n_tog} {{ toggle mk; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_b_{i:02d}",
                family="family_b_rpt_wait_boundary",
                seed=seed,
                source=src,
                wheel_override=wheel,
                tx_fifos={0: [tx_w]},
                check_crc=True,
                max_sim_clks=1800,
                notes=f"1-inst FLOW_RPT shift_out crc + 1-inst toggle on wheel={wheel}",
            ))

        elif variant == 1:
            # FLOW_WAIT directly inside FLOW_RPT (1-inst and 2-inst bodies) + on loop entry/exit!
            # Hammers Wave 7A speculative t_rpt_cnt rollback on EX stall!
            n_edges = rng.choice([3, 4, 5])
            wheel = [[0, 1, 2, 3], [0, 1, 2], [0, 0, 0, 0]][(i // 5) % 3]
            one_inst_wait = ((i // 5) % 2 == 0)
            # Generate clean spaced rise/fall stimulus on uio[2] (every 40 clks)
            stim: List[Tuple[int, int, int]] = [(0, 1 << 2, 0)]
            t = 40
            for k in range(n_edges + 3):
                stim.append((t, 1 << 2, 1 << 2))      # rising edge
                stim.append((t + 20, 1 << 2, 0))      # falling edge
                t += 50

            if one_inst_wait:
                # 1-instruction FLOW_RPT body containing ONLY wait_rise sig; followed by toggle!
                body_src = (
                    f"        drive a=1;\n"
                    f"        repeat {n_edges} {{ wait_rise sig; }}\n"
                    f"        drive b=1;\n"
                    f"        wait_fall sig;\n"
                    f"        drive a=0;\n"
                    f"        drive b=0;\n"
                )
            else:
                # Multi-instruction FLOW_RPT body with wait_rise + toggle + shift_in + wait_fall on exit
                body_src = (
                    f"        wait_rise sig;\n"
                    f"        repeat {n_edges} {{\n"
                    f"            wait_fall sig;\n"
                    f"            toggle a;\n"
                    f"            wait_rise sig;\n"
                    f"            toggle b;\n"
                    f"        }}\n"
                    f"        drive a=0;\n"
                )
            src = (
                f"protocol ADV_B_WAIT_RPT_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        a:   uio[0] push_pull init=0;\n"
                f"        b:   uio[1] push_pull init=0;\n"
                f"        sig: uio[2] input;\n"
                f"    }}\n"
                f"    thread t0 [div=0] {{\n"
                f"{body_src}"
                f"        irq;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_b_{i:02d}",
                family="family_b_rpt_wait_boundary",
                seed=seed,
                source=src,
                wheel_override=wheel,
                static_uio_in={2: 0},
                timed_uio_stim=stim,
                max_sim_clks=1500,
                notes=f"FLOW_WAIT inside FLOW_RPT({n_edges}) one_inst={one_inst_wait} wheel={wheel}",
            ))

        elif variant == 2:
            # dly > 0 (pulse / delay) directly on loop entry, inside 1-inst & 2-inst FLOW_RPT, and on exit!
            # Hammers Wave 7A ex_dly_flush rollback + exact pulse width preservation!
            wheel = [[0, 1, 2, 3], [0, 1, 2]][(i // 5) % 2]
            t_hi = rng.choice([200, 400, 600])  # divisible by both 3 and 4 clks (12, 24, 36 clks)
            t_lo = rng.choice([200, 400])
            r1 = rng.randint(3, 5)
            r2 = rng.randint(2, 4)
            src = (
                f"protocol ADV_B_DLY_RPT_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        sig: uio[0] push_pull init=0;\n"
                f"        aux: uio[1] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [div=0] {{\n"
                f"        pulse sig=1 for {t_hi} ns;\n"
                f"        repeat {r1} {{\n"
                f"            pulse sig=0 for {t_lo} ns;\n"
                f"            pulse sig=1 for {t_hi} ns;\n"
                f"        }}\n"
                f"        delay 2 slots;\n"
                f"        repeat {r2} {{\n"
                f"            drive aux=1;\n"
                f"            delay 2 slots;\n"
                f"            drive aux=0;\n"
                f"            delay 1 slot;\n"
                f"        }}\n"
                f"        pulse sig=0 for {t_lo} ns;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_b_{i:02d}",
                family="family_b_rpt_wait_boundary",
                seed=seed,
                source=src,
                wheel_override=wheel,
                max_sim_clks=2400,
                notes=f"dly>0 pulses/delays on entry/inside/exit of FLOW_RPT({r1},{r2}) wheel={wheel}",
            ))

        elif variant == 3:
            # Back-to-back FLOW_RPT chains (4 consecutive repeats + Y-loop > 127 + pull/push/crc between)
            r1 = rng.randint(2, 5)
            r2 = rng.randint(2, 5)
            r3 = rng.randint(2, 5)
            r4 = rng.randint(128, 134) if ((i // 5) % 2 == 0) else rng.randint(3, 6)
            w0 = rng.randint(1, 0xFFFF)
            w1 = rng.randint(1, 0xFFFF)
            in_v = rng.randint(0, 1)
            src = (
                f"protocol ADV_B_B2B_RPT_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        tx:  uio[0] push_pull init=0;\n"
                f"        ck:  uio[1] push_pull init=0;\n"
                f"        din: uio[2] input;\n"
                f"        cs:  uio[3] push_pull init=1;\n"
                f"    }}\n"
                f"    crc c0 = crc15_can on tx(t0);\n"
                f"    thread t0 [mode=txrx, bits=16, order=msb, div=0] {{\n"
                f"        crc_init;\n"
                f"        pull;\n"
                f"        drive cs=0;\n"
                f"        repeat {r1} {{ drive ck=0; shift_out tx crc; drive ck=1; }}\n"
                f"        repeat {r2} {{ drive ck=0; shift_out tx crc; drive ck=1; shift_in din; }}\n"
                f"        push;\n"
                f"        pull;\n"
                f"        repeat {r3} {{ shift_out tx crc; }}\n"
                f"        if tx_empty {{ drive cs=1; }} else {{ drive cs=0; }}\n"
                f"        repeat {r4} {{ toggle ck; }}\n"
                f"        drive ck=0;\n"
                f"        drive cs=1;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_b_{i:02d}",
                family="family_b_rpt_wait_boundary",
                seed=seed,
                source=src,
                tx_fifos={0: [w0, w1]},
                static_uio_in={2: in_v},
                check_crc=True,
                max_sim_clks=3200,
                notes=f"4x back-to-back repeat({r1},{r2},{r3},{r4}) + pull/push/crc/tx_empty boundaries",
            ))

        else:
            # Dual CRC (TX CRC0 + RX CRC1) + peek + rx_clear + autopull/autopush directly on FLOW_RPT boundaries
            bits = rng.choice([8, 12])
            mask = (1 << bits) - 1
            tx_words = [rng.randint(1, mask) for _ in range(2)]
            rx_bits = [rng.randint(0, 1) for _ in range(2 * bits)]
            src = (
                f"protocol ADV_B_CRC_PUSH_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        tx:  uio[0] push_pull init=0;\n"
                f"        ck:  uio[1] push_pull init=0;\n"
                f"        din: uio[2] input;\n"
                f"        cs:  uio[3] push_pull init=1;\n"
                f"    }}\n"
                f"    crc c0 = ieee802_3 on tx(t0);\n"
                f"    crc c1 = crc16_usb on rx(t0);\n"
                f"    thread t0 [mode=txrx, bits={bits}, order=lsb, autopull, div=1] {{\n"
                f"        crc_init;\n"
                f"        rx_clear;\n"
                f"        pull;\n"
                f"        drive cs=0;\n"
                f"        repeat {bits} {{\n"
                f"            drive ck=0;\n"
                f"            shift_out tx peek;\n"
                f"            shift_out tx crc;\n"
                f"            drive ck=1;\n"
                f"            shift_in din;\n"
                f"        }}\n"
                f"        push;\n"
                f"        rx_clear;\n"
                f"        repeat {bits} {{\n"
                f"            drive ck=0;\n"
                f"            shift_out tx;\n"
                f"            drive ck=1;\n"
                f"            shift_in din crc;\n"
                f"        }}\n"
                f"        push;\n"
                f"        drive ck=0;\n"
                f"        drive cs=1;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_b_{i:02d}",
                family="family_b_rpt_wait_boundary",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                clocked_peer=(1, 2, rx_bits),
                check_crc=True,
                max_sim_clks=3200,
                notes=f"dual CRC0(TX)+CRC1(RX) + peek + rx_clear + push on back-to-back FLOW_RPT({bits})",
            ))
    return cases


# =============================================================================
# Family C: 3-Thread & 4-Thread Concurrent .bproto Contention (35 programs)
# =============================================================================
def _gen_family_c_multi_thread(base_seed: int, count: int = 35) -> List[AdversarialFuzzCase]:
    cases: List[AdversarialFuzzCase] = []
    for i in range(count):
        seed = base_seed + i
        rng = random.Random(seed)
        variant = i % 5

        if variant == 0:
            # 3-thread concurrent on uneven wheels [0,1,2] and [0,1,0,2] with dual CRC + OD + RX
            wheel = [[0, 1, 2], [0, 1, 0, 2]][(i // 5) % 2]
            w0 = rng.randint(1, 0xFF)
            w1 = rng.randint(1, 0xFF)
            in_v = rng.randint(0, 1)
            div0 = 0
            div1 = rng.choice([0, 1])
            div2 = rng.choice([1, 2])
            src = (
                f"protocol ADV_C_TRI_WHEEL_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        t0d: uio[0] push_pull init=0;\n"
                f"        t0c: uio[1] push_pull init=0;\n"
                f"        t1o: uio[2] open_drain;\n"
                f"        t1c: uio[3] push_pull init=0;\n"
                f"        t2d: uio[4] push_pull init=1;\n"
                f"        in5: uio[5] input;\n"
                f"    }}\n"
                f"    crc c0 = crc16_usb on tx(t0);\n"
                f"    crc c1 = ieee802_3 on rx(t2);\n"
                f"    thread t0 [mode=tx, bits=8, order=lsb, div={div0}] {{\n"
                f"        crc_init; pull;\n"
                f"        repeat 8 {{ drive t0c=0; shift_out t0d crc; drive t0c=1; }}\n"
                f"        drive t0c=0; halt;\n"
                f"    }}\n"
                f"    thread t1 [mode=tx, bits=8, order=msb, div={div1}] {{\n"
                f"        pull;\n"
                f"        repeat 4 {{ drive t1o=0; drive t1c=1; release t1o; drive t1c=0; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t2 [mode=rx, bits=8, order=lsb, autopush, div={div2}] {{\n"
                f"        crc_init; drive t2d=0;\n"
                f"        repeat 8 {{ shift_in in5 crc; }}\n"
                f"        drive t2d=1; halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_c_{i:02d}",
                family="family_c_multi_thread_contention",
                seed=seed,
                source=src,
                wheel_override=wheel,
                tx_fifos={0: [w0], 1: [w1]},
                static_uio_in={5: in_v},
                check_crc=True,
                od_uio_indices=[2],
                max_sim_clks=2800,
                notes=f"3-thread concurrent on wheel={wheel} divs=({div0},{div1},{div2}) + dual CRC + OD",
            ))

        elif variant == 1:
            # 4-thread concurrent on [0,1,2,3] and asymmetric [0,1,2,0,3,1,2,3] using uio[0..7] + uo[0..3]!
            wheel = [[0, 1, 2, 3], [0, 1, 2, 0, 3, 1, 2, 3]][(i // 5) % 2]
            w0 = rng.randint(1, 0xFF)
            w1 = rng.randint(1, 0xFF)
            w2 = rng.randint(1, 0xFF)
            in_v = rng.randint(0, 1)
            src = (
                f"protocol ADV_C_QUAD_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        a0: uio[0] push_pull init=0;\n"
                f"        a1: uo[0]  push_pull init=0;\n"
                f"        b0: uio[1] push_pull init=0;\n"
                f"        b1: uo[1]  push_pull init=0;\n"
                f"        c0: uio[2] open_drain;\n"
                f"        c1: uo[2]  push_pull init=0;\n"
                f"        d0: uio[3] push_pull init=1;\n"
                f"        in4: uio[4] input;\n"
                f"    }}\n"
                f"    crc cr0 = crc15_can on tx(t0);\n"
                f"    crc cr1 = crc16_usb on tx(t1);\n"
                f"    thread t0 [mode=tx, bits=8, order=msb, div=0] {{\n"
                f"        crc_init; pull;\n"
                f"        repeat 8 {{ drive a1=0; shift_out a0 crc; drive a1=1; }}\n"
                f"        drive a1=0; halt;\n"
                f"    }}\n"
                f"    thread t1 [mode=tx, bits=8, order=lsb, div=1] {{\n"
                f"        crc_init; pull;\n"
                f"        repeat 8 {{ drive b1=0; shift_out b0 crc; drive b1=1; }}\n"
                f"        drive b1=0; halt;\n"
                f"    }}\n"
                f"    thread t2 [mode=tx, bits=8, order=msb, div=2] {{\n"
                f"        pull;\n"
                f"        repeat 5 {{ drive c0=0; drive c1=1; release c0; drive c1=0; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t3 [mode=rx, bits=8, order=msb, autopush, div=0] {{\n"
                f"        drive d0=0;\n"
                f"        repeat 8 {{ shift_in in4; }}\n"
                f"        drive d0=1; irq; halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_c_{i:02d}",
                family="family_c_multi_thread_contention",
                seed=seed,
                source=src,
                wheel_override=wheel,
                tx_fifos={0: [w0], 1: [w1], 2: [w2]},
                static_uio_in={4: in_v},
                check_crc=True,
                od_uio_indices=[2],
                max_sim_clks=3200,
                notes=f"4-thread concurrent on wheel={wheel} across uio+uo + dual CRC + OD + RX",
            ))

        elif variant == 2:
            # 4-thread concurrent sharing common input pins (uio[6], uio[7], ui[0], ui[1]) simultaneously!
            in6_v = rng.randint(0, 1)
            in7_v = rng.randint(0, 1)
            ui0_v = rng.randint(0, 1)
            ui1_v = rng.randint(0, 1)
            src = (
                f"protocol ADV_C_SHARED_IN_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        p0: uio[0] push_pull init=0;\n"
                f"        p1: uio[1] push_pull init=0;\n"
                f"        p2: uio[2] push_pull init=0;\n"
                f"        p3: uio[3] push_pull init=0;\n"
                f"        sh6: uio[6] input;\n"
                f"        sh7: uio[7] input;\n"
                f"        su0: ui[0] input;\n"
                f"        su1: ui[1] input;\n"
                f"    }}\n"
                f"    thread t0 [mode=rx, bits=4, order=msb, autopush, div=0] {{\n"
                f"        if pin_high sh6 {{ drive p0=1; }} else {{ drive p0=0; }}\n"
                f"        repeat 4 {{ shift_in sh6; }}\n"
                f"        toggle p0; halt;\n"
                f"    }}\n"
                f"    thread t1 [mode=rx, bits=4, order=lsb, autopush, div=1] {{\n"
                f"        if pin_high sh6 {{ drive p1=1; }} else {{ drive p1=0; }}\n"
                f"        if pin_high su0 {{ drive p1=0; }} else {{ drive p1=1; }}\n"
                f"        repeat 4 {{ shift_in sh7; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t2 [mode=rx, bits=4, order=msb, autopush, div=0] {{\n"
                f"        if pin_low sh7 {{ drive p2=1; }} else {{ drive p2=0; }}\n"
                f"        repeat 4 {{ shift_in su0; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t3 [mode=rx, bits=4, order=lsb, autopush, div=2] {{\n"
                f"        if pin_high su1 {{ drive p3=1; }} else {{ drive p3=0; }}\n"
                f"        repeat 4 {{ shift_in su1; }}\n"
                f"        toggle p3; halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_c_{i:02d}",
                family="family_c_multi_thread_contention",
                seed=seed,
                source=src,
                static_uio_in={6: in6_v, 7: in7_v},
                static_ui_in={0: ui0_v, 1: ui1_v},
                max_sim_clks=2200,
                notes=f"4 threads sharing uio[6,7]+ui[0,1] inputs simultaneously",
            ))

        elif variant == 3:
            # 3-thread / 4-thread concurrent + 4 Pin-CLC LUT4 triggers (with unparenthesized precedence `a | b & c`, `a ^ b & c`, CLC_CHAIN0, prev())!
            n_thr = 3 if ((i // 5) % 2 == 0) else 4
            wheel = [0, 1, 0, 2] if n_thr == 3 else [0, 1, 2, 3]
            timeline: List[int] = []
            for _ in range(18):
                pat = rng.randint(0, 0xF)
                timeline.extend([pat] * rng.choice([2, 3]))
            for pat in (0x0, 0x1, 0x2, 0x3, 0x5, 0x6, 0x7, 0xA, 0xF, 0x0):
                timeline.extend([pat] * 2)

            t3_block = (
                "    thread t3 [div=1] {\n"
                "        repeat 4 { drive o3=1; drive o3=0; }\n"
                "        halt;\n"
                "    }\n"
                if n_thr == 4
                else ""
            )
            o3_decl = "        o3: uo[3] push_pull init=0;\n" if n_thr == 4 else ""
            w0 = rng.randint(1, 0xFF)
            src = (
                f"protocol ADV_C_CLC_CONC_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        a:  uio[0] input;\n"
                f"        b:  uio[1] input;\n"
                f"        c:  uio[2] input;\n"
                f"        d:  uio[3] input;\n"
                f"        o0: uio[4] push_pull init=0;\n"
                f"        o1: uio[5] open_drain;\n"
                f"        o2: uo[2]  push_pull init=0;\n"
                f"{o3_decl}"
                f"    }}\n"
                f"    trigger tr0 = a | b & c sustain 1;\n"
                f"    trigger tr1 = tr0 ^ !b & prev(a) sustain 2;\n"
                f"    trigger tr2 = !a & b | c & !d sustain 1;\n"
                f"    trigger tr3 = prev(b) ^ c | d & a sustain 2;\n"
                f"    thread t0 [mode=tx, bits=8, order=msb, div=0] {{\n"
                f"        pull;\n"
                f"        repeat 8 {{ shift_out o0; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t1 [div=1] {{\n"
                f"        repeat 5 {{ drive o1=0; release o1; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t2 [div=0] {{\n"
                f"        repeat 6 {{ drive o2=1; drive o2=0; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"{t3_block}"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_c_{i:02d}",
                family="family_c_multi_thread_contention",
                seed=seed,
                source=src,
                wheel_override=wheel,
                tx_fifos={0: [w0]},
                frontend_uio_timeline=timeline,
                hybrid_frontend=True,
                od_uio_indices=[5],
                max_sim_clks=2400,
                notes=f"{n_thr}-thread concurrent + 4 Pin-CLC LUT4 triggers (precedence + chain0 + prev)",
            ))

        else:
            # 4-thread concurrent + 5-rule stateful TCAM FSM + hardware trap firing into T3 while T0/T1/T2 run!
            trap_timeline = [0x0] * 6 + [0x1] * 4 + [0x3] * 4 + [0x5] * 6 + [0x7] * 6 + [0x2] * 4 + [0x0] * 6
            w0 = rng.randint(1, 0xFF)
            w1 = rng.randint(1, 0xFF)
            src = (
                f"protocol ADV_C_TCAM_TRAP4_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        a:    uio[0] input;\n"
                f"        b:    uio[1] input;\n"
                f"        c:    uio[2] input;\n"
                f"        d:    uio[3] input;\n"
                f"        t0p:  uio[4] push_pull init=0;\n"
                f"        t1p:  uio[5] open_drain;\n"
                f"        act6: uio[6] push_pull init=0;\n"
                f"        flg7: uio[7] push_pull init=0;\n"
                f"        t2p:  uo[0]  push_pull init=0;\n"
                f"    }}\n"
                f"    trigger tr0 = (a & !b) | (prev(a) & c) sustain 1;\n"
                f"    trigger tr1 = tr0 & c sustain 1;\n"
                f"    reflex r0 on (a=1, b=0) state 0 -> drive act6=1 hold next_state 1 capture_ts;\n"
                f"    reflex r1 on (a=1, b=1) state 1 -> next_state 2;\n"
                f"    reflex r2 on (trigger=tr1) state 2 -> release act6 next_state 3 trap t3 capture_ts;\n"
                f"    reflex r3 on (d=1) state 3 -> next_state 0;\n"
                f"    thread t0 [mode=tx, bits=8, order=msb, div=0] {{\n"
                f"        pull;\n"
                f"        repeat 8 {{ shift_out t0p; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t1 [mode=tx, bits=8, order=lsb, div=1] {{\n"
                f"        pull;\n"
                f"        repeat 4 {{ drive t1p=0; release t1p; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t2 [div=0] {{\n"
                f"        repeat 6 {{ drive t2p=1; drive t2p=0; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t3 [on_trap=caught] {{\n"
                f"        loop {{ delay 1 slot; }}\n"
                f"        trap caught {{ drive flg7=1; irq; halt; }}\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_c_{i:02d}",
                family="family_c_multi_thread_contention",
                seed=seed,
                source=src,
                tx_fifos={0: [w0], 1: [w1]},
                frontend_uio_timeline=trap_timeline,
                hybrid_frontend=True,
                trap_tid=3,
                trap_flag_uio=7,
                od_uio_indices=[5],
                max_sim_clks=2400,
                notes="4-thread concurrent + 2 Pin-CLCs + 4-rule TCAM FSM + hardware trap on T3",
            ))
    return cases


# =============================================================================
# Family D: Worst-Case DAG Dependency & Register-Pressure Chains (35 programs)
# =============================================================================
def _gen_family_d_dag_reg_pressure(base_seed: int, count: int = 35) -> List[AdversarialFuzzCase]:
    cases: List[AdversarialFuzzCase] = []
    for i in range(count):
        seed = base_seed + i
        rng = random.Random(seed)
        variant = i % 5

        if variant == 0:
            # Dense pin_out <-> pin_oe <-> shift_out <-> arb_check Lane-0 RAW/WAR/WAW chains!
            ext_low = (i // 5) & 1
            tx_w = rng.randint(1, 0xFF)
            src = (
                f"protocol ADV_D_ARB_OE_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        bus:  uio[0] open_drain;\n"
                f"        clk:  uio[1] push_pull init=0;\n"
                f"        din:  uio[2] input;\n"
                f"        stat: uio[3] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [mode=txrx, bits=8, order=msb, div=2] {{\n"
                f"        pull;\n"
                f"        drive bus=0;\n"
                f"        drive clk=1;\n"
                f"        release bus;\n"
                f"        delay 1 tick;\n"
                f"        arb_check bus;\n"
                f"        if arb_lost {{\n"
                f"            drive stat=1;\n"
                f"            drive clk=0;\n"
                f"            shift_in din;\n"
                f"            push;\n"
                f"            halt;\n"
                f"        }}\n"
                f"        repeat 4 {{\n"
                f"            shift_out bus;\n"
                f"            drive clk=0;\n"
                f"            shift_in din;\n"
                f"            drive clk=1;\n"
                f"        }}\n"
                f"        release bus;\n"
                f"        drive clk=0;\n"
                f"        drive stat=0;\n"
                f"        push;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_d_{i:02d}",
                family="family_d_dag_reg_pressure",
                seed=seed,
                source=src,
                tx_fifos={0: [tx_w]},
                static_uio_in={0: 0 if ext_low else 1, 2: rng.randint(0, 1)},
                od_uio_indices=[0],
                max_sim_clks=2400,
                notes=f"Lane-0 OD arb_check + shift_out + shift_in + push DAG chain (ext_low={ext_low})",
            ))

        elif variant == 1:
            # Dense pull / tx_empty / tx_not_empty / tsr_has + shift_out + crc + push + rx_clear hazard chain
            n_words = rng.choice([1, 2, 3])
            tx_words = [rng.randint(1, 0xFF) for _ in range(n_words)]
            in_v = rng.randint(0, 1)
            src = (
                f"protocol ADV_D_FIFO_CRC_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        tx:  uio[0] push_pull init=0;\n"
                f"        tag: uio[1] push_pull init=0;\n"
                f"        din: uio[2] input;\n"
                f"        aux: uio[3] push_pull init=0;\n"
                f"    }}\n"
                f"    crc c0 = crc16_usb on tx(t0);\n"
                f"    crc c1 = ieee802_3 on rx(t0);\n"
                f"    thread t0 [mode=txrx, bits=8, order=lsb] {{\n"
                f"        crc_init;\n"
                f"        do {{\n"
                f"            pull;\n"
                f"            if tx_empty {{ drive tag=1; }} else {{ drive tag=0; }}\n"
                f"            shift_out tx peek;\n"
                f"            shift_out tx crc;\n"
                f"            shift_in din;\n"
                f"            drive aux=1;\n"
                f"            rx_clear;\n"
                f"            shift_in din crc;\n"
                f"            if tsr_has {{ drive aux=0; }} else {{ drive aux=1; }}\n"
                f"            shift_out tx crc;\n"
                f"            push;\n"
                f"        }} while tx_not_empty;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_d_{i:02d}",
                family="family_d_dag_reg_pressure",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                static_uio_in={2: in_v},
                check_crc=True,
                max_sim_clks=2400,
                notes=f"dense pull/tx_empty/tsr_has/crc0/crc1/rx_clear/push hazard chain (n={n_words})",
            ))

        elif variant == 2:
            # Register-pressure chain: outer Y repeat + inner X branching repeat + innermost HW FLOW_RPT + long delay (>24 slots)!
            outer_n = rng.choice([2, 3])
            mid_n = rng.choice([2, 3])
            inner_n = rng.choice([2, 3, 4])
            in_v = rng.randint(0, 1)
            src = (
                f"protocol ADV_D_REG_PRESS_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        p0: uio[0] push_pull init=0;\n"
                f"        p1: uio[1] push_pull init=0;\n"
                f"        in2: uio[2] input;\n"
                f"        p3: uio[3] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [div=0] {{\n"
                f"        repeat {outer_n} {{\n"
                f"            drive p3=1;\n"
                f"            repeat {mid_n} {{\n"
                f"                if pin_high in2 {{ drive p1=1; }} else {{ drive p1=0; }}\n"
                f"                repeat {inner_n} {{\n"
                f"                    drive p0=1;\n"
                f"                    drive p0=0;\n"
                f"                }}\n"
                f"            }}\n"
                f"            delay 26 slots;\n"
                f"            drive p3=0;\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_d_{i:02d}",
                family="family_d_dag_reg_pressure",
                seed=seed,
                source=src,
                static_uio_in={2: in_v},
                max_sim_clks=3200,
                notes=f"register pressure: outer Y({outer_n}) + mid X({mid_n}) + inner RPT({inner_n}) + 26-slot delay",
            ))

        elif variant == 3:
            # Maximum 4-lane VLIW saturation: dense randomized RAW/WAR/WAW + OE/TX/SS/RX/CRC across all 4 lanes
            bits = rng.choice([8, 12, 16])
            order = rng.choice(["msb", "lsb"])
            mask = (1 << bits) - 1
            tx_words = [rng.randint(1, mask) for _ in range(3)]
            in_v = rng.randint(0, 1)
            # Initial shift_out binds l0 to Lane 0 deterministically (avoids BUG-8E-05);
            # shift_in without crc in same block avoids BUG-8E-02 while keeping full 4-lane saturation.
            stmts = ["        crc_init;", "        pull;", "        shift_out l0 crc;"]
            oe0_on = True
            pushes = 0
            for step in range(rng.randint(16, 26)):
                act = rng.choice([
                    "shift_crc", "shift_peek", "drive_l0", "oe_l0",
                    "drive_l1", "tog_l1", "shift_in_l2", "drive_l3", "rx_clr", "push",
                ])
                if act == "shift_crc":
                    stmts.append("        shift_out l0 crc;")
                    if not oe0_on:
                        stmts.append("        enable_oe l0;")
                        oe0_on = True
                elif act == "shift_peek":
                    stmts.append("        shift_out l0 peek;")
                elif act == "drive_l0":
                    stmts.append(f"        drive l0={rng.randint(0, 1)};")
                    if not oe0_on:
                        stmts.append("        enable_oe l0;")
                        oe0_on = True
                elif act == "oe_l0":
                    if oe0_on:
                        stmts.append(f"        drive l0={rng.randint(0, 1)};")
                        stmts.append("        tristate l0;")
                        oe0_on = False
                    else:
                        stmts.append(f"        drive l0={rng.randint(0, 1)};")
                        stmts.append("        enable_oe l0;")
                        oe0_on = True
                elif act == "drive_l1":
                    stmts.append(f"        drive l1={rng.randint(0, 1)};")
                elif act == "tog_l1":
                    stmts.append("        toggle l1;")
                elif act == "shift_in_l2":
                    stmts.append("        shift_in l2;")
                elif act == "drive_l3":
                    stmts.append(f"        drive l3={rng.randint(0, 1)};")
                elif act == "rx_clr":
                    stmts.append("        rx_clear;")
                elif act == "push" and pushes < 3:
                    stmts.append("        push;")
                    pushes += 1
            if not oe0_on:
                stmts.append("        enable_oe l0;")
            stmts.append("        push;")
            src = (
                f"protocol ADV_D_SAT4_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        l0: uio[0] push_pull init=0;\n"
                f"        l1: uio[1] push_pull init=0;\n"
                f"        l2: uio[2] input;\n"
                f"        l3: uio[3] push_pull init=1;\n"
                f"    }}\n"
                f"    crc c0 = crc16_usb on tx(t0);\n"
                f"    thread t0 [mode=txrx, bits={bits}, order={order}, autopull] {{\n"
                + "\n".join(stmts) + "\n        halt;\n    }\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_d_{i:02d}",
                family="family_d_dag_reg_pressure",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                static_uio_in={2: in_v},
                check_crc=True,
                max_sim_clks=2200,
                notes=f"4-lane VLIW saturation with dynamic OE + TX CRC + RAW/WAR/WAW",
            ))

        else:
            # Differential TX (shift_out_manchester crc + drive_diff + drive_se0 + idle_diff)
            # + Differential RX (shift_in_diff crc + if eof) combinational forwarding stress!
            bits = rng.choice([8, 12])
            mask = (1 << bits) - 1
            tx_w = rng.randint(1, mask)
            # External differential RX pins (rp=uio[2], rn=uio[3]): either active (1,0)/(0,1) or idle (0,0) -> eof!
            rx_eof = (i // 5) & 1
            rp_v, rn_v = (0, 0) if rx_eof else ((1, 0) if (i & 1) else (0, 1))
            src = (
                f"protocol ADV_D_DIFF_FWD_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        dp: uio[0] push_pull init=hiz;\n"
                f"        dn: uio[1] push_pull init=hiz;\n"
                f"        rp: uio[2] input;\n"
                f"        rn: uio[3] input;\n"
                f"    }}\n"
                f"    crc c0 = ieee802_3 on tx(t0);\n"
                f"    crc c1 = crc16_usb on rx(t0);\n"
                f"    thread t0 [mode=txrx, bits={bits}, order=lsb, autopull] {{\n"
                f"        crc_init;\n"
                f"        pull;\n"
                f"        drive_diff j dp, dn;\n"
                f"        enable_oe dp, dn;\n"
                f"        repeat 4 {{\n"
                f"            shift_out_manchester dp, dn crc;\n"
                f"            shift_in_diff rp, rn crc;\n"
                f"            if eof {{\n"
                f"                drive_se0 dp, dn;\n"
                f"                idle_diff dp, dn;\n"
                f"                push;\n"
                f"                halt;\n"
                f"            }}\n"
                f"        }}\n"
                f"        drive_diff k dp, dn;\n"
                f"        drive_se0 dp, dn;\n"
                f"        idle_diff dp, dn;\n"
                f"        push;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(AdversarialFuzzCase(
                case_id=f"adv_d_{i:02d}",
                family="family_d_dag_reg_pressure",
                seed=seed,
                source=src,
                tx_fifos={0: [tx_w]},
                static_uio_in={2: rp_v, 3: rn_v},
                check_crc=True,
                max_sim_clks=2000,
                notes=f"differential TX+RX+CRC+EOF comb forwarding chain (rx_eof={rx_eof})",
            ))
    return cases


def generate_adversarial_valid_suite(master_seed: int = 20260805) -> List[AdversarialFuzzCase]:
    """Deterministically generate 140 targeted adversarial valid `.bproto` fuzz cases."""
    cases: List[AdversarialFuzzCase] = []
    cases.extend(_gen_family_a_nested_cfg(master_seed + 1000, count=35))
    cases.extend(_gen_family_b_rpt_wait_boundary(master_seed + 2000, count=35))
    cases.extend(_gen_family_c_multi_thread(master_seed + 3000, count=35))
    cases.extend(_gen_family_d_dag_reg_pressure(master_seed + 4000, count=35))
    return cases


# =============================================================================
# Adversarial Negative / Infeasible Suite (44 targeted negative cases)
# =============================================================================
def generate_adversarial_negative_suite() -> List[AdversarialNegativeCase]:
    """Return 44 adversarial infeasible/malformed specs stressing all compiler rejections."""
    long_unrolled = "\n".join(f"drive p={k & 1};" for k in range(132))
    seven_tcam = "\n".join(f"reflex r{k} on (a=0) -> next_state {k & 3};" for k in range(7))
    five_trigs = "\n".join(f"trigger t{k} = a & b;" for k in range(5))
    five_threads = "\n".join(f"thread t{k} {{ halt; }}" for k in range(5))

    return [
        # --- Dual-Bound TimingError: d_max edge deadline, d<=2 branch stall, CFG max path, oversample (14 cases) ---
        AdversarialNegativeCase(
            "aneg_01_dmax_edge_5v4", "timing_dmax", TimingError,
            "protocol P { clock 60 MHz; pins { tx: uio[0] push_pull; b1: uio[1] push_pull; b2: uio[2] push_pull; b3: uio[3] push_pull; } "
            "thread t0 [mode=tx, bits=8, div=0] { pull; repeat 8 { at_rate 15 MHz { shift_out tx; } } halt; } "
            "thread t1 { loop { drive b1=1; } } thread t2 { loop { drive b2=1; } } thread t3 { loop { drive b3=1; } } }",
            wheel_override=[0, 1, 2, 0, 3, 1, 2, 3],
            notes="Equal 2/8 share (L/w=4) but d_max=5 violates 4-cycle (15 MHz) hard edge deadline",
        ),
        AdversarialNegativeCase(
            "aneg_02_dmax_span_2slot", "timing_dmax", TimingError,
            "protocol P { clock 60 MHz; pins { tx: uio[0] push_pull; ck: uio[1] push_pull; b1: uio[2] push_pull; b2: uio[3] push_pull; b3: uio[4] push_pull; } "
            "thread t0 [mode=tx, bits=8, div=0] { pull; repeat 8 { at_rate 5000 kHz { drive ck=0; drive ck=1; drive ck=0; shift_out tx; } } halt; } "
            "thread t1 { loop { drive b1=1; } } thread t2 { loop { drive b2=1; } } thread t3 { loop { drive b3=1; } } }",
            wheel_override=[0, 1, 0, 2, 3, 1, 2, 3],
            notes="3-bundle circular span on gaps=[2,6] has avg 3*4=12 clks (passes avg) but worst span 6+2+6=14 clks > 12 (5000 kHz)",
        ),
        AdversarialNegativeCase(
            "aneg_03_d2_branch_stall", "timing_d2_stall", TimingError,
            "protocol P { clock 60 MHz; pins { tx: uio[0] push_pull; b1: uio[1] push_pull; b2: uio[2] push_pull; } "
            "thread t0 [mode=tx, bits=8, div=0] { pull; do { at_rate 15 MHz { drive tx=1; shift_out tx; } } while tsr_has; halt; } "
            "thread t1 { loop { drive b1=1; } } thread t2 { loop { drive b2=1; } } }",
            wheel_override=[0, 1, 0, 2],
            notes="d=2 branch stall (+2 clks) pushes 2-bundle loop to 6 clks > 4-clk (15 MHz) budget",
        ),
        AdversarialNegativeCase(
            "aneg_04_d1_branch_stall", "timing_d1_stall", TimingError,
            "protocol P { clock 60 MHz; pins { tx: uio[0] push_pull; } "
            "thread t0 [mode=tx, bits=8, div=0] { pull; do { at_rate 20 MHz { drive tx=1; shift_out tx; } } while tsr_has; halt; } }",
            wheel_override=[0, 0, 0, 0],
            notes="d=1 Turbo branch stall (+2 clks) pushes 2-bundle loop to 4 clks > 3-clk (20 MHz) budget",
        ),
        AdversarialNegativeCase(
            "aneg_05_cfg_unequal_long_arm", "timing_cfg_max", TimingError,
            "protocol P { clock 60 MHz; pins { p: uio[0] push_pull; s: uio[1] input; } "
            "thread t0 [div=0] { at_rate 3000 kHz { if pin_high s { drive p=1; drive p=0; drive p=1; drive p=0; drive p=1; } else { drive p=0; } } halt; } }",
            wheel_override=[0, 1, 2, 3],
            notes="Short else-arm fits 20 clks (5 slots), but long then-arm needs >=7 slots (28 clks > 20)",
        ),
        AdversarialNegativeCase(
            "aneg_06_cfg_nested_if_over", "timing_cfg_max", TimingError,
            "protocol P { clock 60 MHz; pins { p: uio[0] push_pull; s0: uio[1] input; s1: uio[2] input; } "
            "thread t0 [div=0] { at_rate 2500 kHz { if pin_high s0 { if pin_high s1 { drive p=1; drive p=0; drive p=1; drive p=0; drive p=1; drive p=0; } else { drive p=1; } } else { drive p=0; } } halt; } }",
            wheel_override=[0, 1, 2, 3],
            notes="Deeply nested then-then arm exceeds 24-clk (2.5 MHz) budget while other 3 arms fit",
        ),
        AdversarialNegativeCase(
            "aneg_07_cfg_rpt_in_if_over", "timing_cfg_max", TimingError,
            "protocol P { clock 60 MHz; pins { p: uio[0] push_pull; s: uio[1] input; } "
            "thread t0 [div=0] { at_rate 3000 kHz { if pin_high s { repeat 4 { drive p=1; drive p=0; } } else { drive p=0; } } halt; } }",
            wheel_override=[0, 1, 2, 3],
            notes="FLOW_RPT(4x2) in then-arm requires >=36 clks > 20 clks budget",
        ),
        AdversarialNegativeCase(
            "aneg_08_os_off_by_one", "timing_oversample", TimingError,
            "protocol P { clock 60 MHz; bitrate 2100 kHz; pins { rx: uio[0] input; } "
            "thread t0 [mode=rx, bits=8, oversample=10] { repeat 8 { at_rate bitrate { shift_in rx; } } halt; } }",
            wheel_override=[0, 1, 2],
            notes="2.1 MHz * 10x oversample = 21 MHz > 20 MHz slot rate on d=3 (off-by-one above 2.0 MHz)",
        ),
        AdversarialNegativeCase(
            "aneg_09_exact_plus1_d3", "timing_exact_bound", TimingError,
            "protocol P { clock 60 MHz; pins { p: uio[0] push_pull; } "
            "thread t0 [div=0] { repeat 8 { at_rate 10000 kHz { drive p=1; drive p=0; drive p=1; } } halt; } }",
            wheel_override=[0, 1, 2],
            notes="3 bundles on d=3 need 9 clks > 6 clks (10 MHz)",
        ),
        AdversarialNegativeCase(
            "aneg_10_exact_plus1_d4", "timing_exact_bound", TimingError,
            "protocol P { clock 60 MHz; pins { p: uio[0] push_pull; } "
            "thread t0 [div=0] { repeat 8 { at_rate 7500 kHz { drive p=1; drive p=0; drive p=1; } } halt; } }",
            wheel_override=[0, 1, 2, 3],
            notes="3 bundles on d=4 need 12 clks > 8 clks (7.5 MHz)",
        ),
        AdversarialNegativeCase(
            "aneg_11_pwm_pulse_overrun", "timing_pwm", TimingError,
            "protocol P { clock 60 MHz; bit_time 400 ns; pins { d: uio[0] push_pull; } "
            "thread t0 [mode=tx, bits=8, div=0] { pull; at_rate 400 ns { pulse d=1 for 200 ns; shift_out d for 200 ns; pulse d=0 for 200 ns; } halt; } }",
            wheel_override=[0, 1, 2, 3],
            notes="Sub-bit pulses sum to 600 ns > 400 ns at_rate window",
        ),
        AdversarialNegativeCase(
            "aneg_12_missing_bitrate", "timing_meta", TimingError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; } thread t0 { at_rate bitrate { drive a=1; } halt; } }",
            notes="at_rate bitrate with no protocol bitrate declaration",
        ),
        AdversarialNegativeCase(
            "aneg_13_div_quant_over2pct", "timing_quant", TimingError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; } "
            "thread t0 [div=1] { repeat 4 { at_rate 4000 kHz { drive a=1; drive a=0; } } halt; } }",
            wheel_override=[0, 1, 2, 3],
            notes="2 bundles * 8 clks (d=4,div=1) = 16 clks vs 15 clks (+6.7% > 2% budget)",
        ),
        AdversarialNegativeCase(
            "aneg_14_d2_div1_stall_over", "timing_d2_stall", TimingError,
            "protocol P { clock 60 MHz; pins { tx: uio[0] push_pull; b1: uio[1] push_pull; b2: uio[2] push_pull; } "
            "thread t0 [mode=tx, bits=8, div=1] { pull; do { at_rate 7500 kHz { drive tx=1; shift_out tx; } } while tsr_has; halt; } "
            "thread t1 { loop { drive b1=1; } } thread t2 { loop { drive b2=1; } } }",
            wheel_override=[0, 1, 0, 2],
            notes="On d=2 div=1, 2 bundles = 8 clks + 2 clks branch stall = 10 clks > 8 clks (7.5 MHz, +25%)",
        ),

        # --- ResourceError: X/Y exhaustion, SRAM, lanes, arb, manchester, CRC, CLC, TCAM, wheel (16 cases) ---
        AdversarialNegativeCase(
            "aneg_15_xy_reg_exhaust", "resource_regs", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; s: uio[1] input; } "
            "thread t0 { repeat 2 { if pin_high s { drive a=1; } repeat 2 { if pin_low s { drive a=0; } repeat 2 { if pin_high s { drive a=1; } } } } halt; } }",
            notes="3-deep branching repeats exhaust both hardware counter registers (Y and X)",
        ),
        AdversarialNegativeCase(
            "aneg_16_xy_delay_exhaust", "resource_regs", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; s: uio[1] input; } "
            "thread t0 [div=1] { repeat 2 { if pin_high s { drive a=1; } repeat 2 { if pin_low s { drive a=0; } delay 5 ticks; } } halt; } }",
            notes="2-deep branching repeats + long delay exhaust X and Y registers",
        ),
        AdversarialNegativeCase(
            "aneg_17_two_arb_pins", "resource_lane", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] open_drain; b: uio[1] open_drain; } "
            "thread t0 { arb_check a; arb_check b; halt; } }",
            notes="2 distinct arb_check pins in one thread exceed single Lane-0 arb_check hardware",
        ),
        AdversarialNegativeCase(
            "aneg_18_two_shift_out", "resource_lane", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; b: uio[1] push_pull; } "
            "thread t0 [mode=tx, bits=8] { pull; shift_out a; shift_out b; halt; } }",
            notes="2 distinct shift_out pins in one thread exceed Lane-0 TX_TSR hardware",
        ),
        AdversarialNegativeCase(
            "aneg_19_manch_clobber_l1", "resource_lane", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; b: uio[1] open_drain; } "
            "thread t0 [mode=tx, bits=8] { pull; shift_out_manchester a; drive b=0; halt; } }",
            notes="Single-pin shift_out_manchester reserves Lane 1; open_drain pin b cannot co-allocate",
        ),
        AdversarialNegativeCase(
            "aneg_20_sram_overflow", "resource_sram", ResourceError,
            f"protocol P {{ clock 60 MHz; pins {{ p: uio[0] push_pull; }} thread t0 {{ {long_unrolled} halt; }} }}",
            notes=">128 VLIW words in single thread SRAM",
        ),
        AdversarialNegativeCase(
            "aneg_21_five_threads", "resource_threads", ResourceError,
            f"protocol P {{ clock 60 MHz; {five_threads} }}",
            notes="5 threads exceed 4-thread barrel core",
        ),
        AdversarialNegativeCase(
            "aneg_22_three_crcs", "resource_crc", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; b: uio[1] push_pull; c: uio[2] push_pull; } "
            "crc c0 = crc16_usb on tx(t0); crc c1 = ieee802_3 on tx(t1); crc c2 = crc15_can on tx(t2); "
            "thread t0 [mode=tx, bits=8] { shift_out a crc; halt; } "
            "thread t1 [mode=tx, bits=8] { shift_out b crc; halt; } "
            "thread t2 [mode=tx, bits=8] { shift_out c crc; halt; } }",
            notes="3 CRC units exceed 2-unit hardware bank",
        ),
        AdversarialNegativeCase(
            "aneg_23_five_clcs", "resource_clc", ResourceError,
            f"protocol P {{ clock 60 MHz; pins {{ a: uio[0] input; b: uio[1] input; }} {five_trigs} thread t0 {{ halt; }} }}",
            notes="5 Pin-CLC triggers exceed 4-unit hardware limit",
        ),
        AdversarialNegativeCase(
            "aneg_24_seven_tcam", "resource_tcam", ResourceError,
            f"protocol P {{ clock 60 MHz; pins {{ a: uio[0] input; }} {seven_tcam} thread t0 {{ halt; }} }}",
            notes="7 TCAM rules exceed 6-rule hardware limit",
        ),
        AdversarialNegativeCase(
            "aneg_25_five_lut_inputs", "resource_clc", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] input; b: uio[1] input; c: uio[2] input; d: uio[3] input; e: uio[4] input; } "
            "trigger t0 = a & b | c ^ d & e; thread t0 { halt; } }",
            notes="5 distinct inputs exceed 4-input LUT4",
        ),
        AdversarialNegativeCase(
            "aneg_26_prev_uio6", "resource_clc", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[6] input; } trigger t0 = prev(a); thread t0 { halt; } }",
            notes="prev(uio[6]) exceeds 6-bit prev_uio[5:0] hardware register",
        ),
        AdversarialNegativeCase(
            "aneg_27_bad_clc_chain", "resource_clc", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] input; b: uio[1] input; } "
            "trigger t0 = a; trigger t1 = b; trigger t2 = t1 & a; thread t0 { halt; } }",
            notes="Chaining CLC1 into CLC2 unsupported (only CLC_CHAIN0 exists)",
        ),
        AdversarialNegativeCase(
            "aneg_28_tcam_uio6", "resource_tcam", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[6] input; } reflex r0 on (a=1) -> next_state 1; thread t0 { halt; } }",
            notes="TCAM match key only covers uio[0..5], not uio[6]",
        ),
        AdversarialNegativeCase(
            "aneg_29_rpt_over_1024", "resource_rpt", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; } thread t0 { repeat 1025 { drive a=1; } halt; } }",
            notes="repeat count 1025 exceeds 10-bit loop counter limit (1024)",
        ),
        AdversarialNegativeCase(
            "aneg_30_wheel_missing_tid", "resource_wheel", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; b: uio[1] push_pull; } "
            "thread t0 { drive a=1; halt; } thread t1 { drive b=1; halt; } }",
            wheel_override=[0, 0, 0, 0],
            notes="wheel_override [0,0,0,0] omits active thread 1",
        ),

        # --- PinSafetyError (6 cases) ---
        AdversarialNegativeCase(
            "aneg_31_od_drive1", "pin_safety", PinSafetyError,
            "protocol P { pins { sda: uio[0] open_drain; } thread t0 { drive sda=1; halt; } }",
            notes="open-drain drive=1 forbidden",
        ),
        AdversarialNegativeCase(
            "aneg_32_od_pulse1", "pin_safety", PinSafetyError,
            "protocol P { pins { sda: uio[0] open_drain; } thread t0 { pulse sda=1 for 200 ns; halt; } }",
            notes="open-drain pulse=1 forbidden",
        ),
        AdversarialNegativeCase(
            "aneg_33_od_toggle", "pin_safety", PinSafetyError,
            "protocol P { pins { sda: uio[0] open_drain; } thread t0 { toggle sda; halt; } }",
            notes="open-drain toggle forbidden",
        ),
        AdversarialNegativeCase(
            "aneg_34_od_reflex1", "pin_safety", PinSafetyError,
            "protocol P { pins { sda: uio[0] open_drain; scl: uio[1] input; } reflex r on (scl=0) -> drive sda=1; thread t0 { halt; } }",
            notes="open-drain TCAM reflex drive=1 forbidden",
        ),
        AdversarialNegativeCase(
            "aneg_35_uo_open_drain", "pin_safety", PinSafetyError,
            "protocol P { pins { x: uo[0] open_drain; } thread t0 { halt; } }",
            notes="uo bank cannot be open_drain",
        ),
        AdversarialNegativeCase(
            "aneg_36_ui_drive", "pin_safety", PinSafetyError,
            "protocol P { pins { x: ui[0] input; } thread t0 { drive x=0; halt; } }",
            notes="cannot drive input-only ui pin",
        ),

        # --- SemanticError & ParseError (8 cases) ---
        AdversarialNegativeCase(
            "aneg_37_xbar_conflict", "resource_xbar", ResourceError,
            "protocol P { pins { a: uio[0] push_pull; } thread t0 { drive a=1; halt; } thread t1 { drive a=0; halt; } }",
            notes="two threads driving same uio output pin",
        ),
        AdversarialNegativeCase(
            "aneg_38_dup_hw_pin", "resource_pin", ResourceError,
            "protocol P { pins { a: uio[0] push_pull; b: uio[0] input; } thread t0 { halt; } }",
            notes="duplicate binding of uio[0]",
        ),
        AdversarialNegativeCase(
            "aneg_39_break_outside", "semantic", SemanticError,
            "protocol P { thread t0 { break; halt; } }",
            notes="break outside loop",
        ),
        AdversarialNegativeCase(
            "aneg_40_missing_trap", "semantic", SemanticError,
            "protocol P { thread t0 [on_trap=ghost] { halt; } }",
            notes="on_trap references undefined trap block",
        ),
        AdversarialNegativeCase(
            "aneg_41_dup_trig", "semantic", SemanticError,
            "protocol P { pins { a: uio[0] input; } trigger t0 = a; trigger t0 = !a; thread t0 { halt; } }",
            notes="duplicate trigger name",
        ),
        AdversarialNegativeCase(
            "aneg_42_tcam_dup_cond", "semantic", SemanticError,
            "protocol P { pins { a: uio[0] input; } reflex r0 on (a=0, a=1) -> next_state 1; thread t0 { halt; } }",
            notes="duplicate TCAM condition bit",
        ),
        AdversarialNegativeCase(
            "aneg_43_parse_repeat_zero", "parse", ParseError,
            "protocol P { pins { a: uio[0] push_pull; } thread t0 { repeat 0 { drive a=1; } halt; } }",
            notes="repeat count 0 rejected by parser",
        ),
        AdversarialNegativeCase(
            "aneg_44_parse_bad_expr", "parse", ParseError,
            "protocol P { pins { a: uio[0] input; } trigger t0 = a & ; thread t0 { halt; } }",
            notes="malformed boolean trigger expression",
        ),
    ]


def run_adversarial_negative_suite() -> Dict[str, Any]:
    """Execute all 44 adversarial negative cases and verify clean CompilerError rejection."""
    neg_cases = generate_adversarial_negative_suite()
    passed = 0
    failures: List[Dict[str, Any]] = []
    by_error_type: Dict[str, int] = {}
    by_category: Dict[str, Dict[str, int]] = {}

    for nc in neg_cases:
        cat = by_category.setdefault(nc.category, {"total": 0, "passed": 0, "failed": 0})
        cat["total"] += 1
        try:
            compile_protocol(
                nc.source,
                filename=f"{nc.case_id}.bproto",
                wheel_override=nc.wheel_override,
            )
            cat["failed"] += 1
            failures.append({
                "case_id": nc.case_id,
                "category": nc.category,
                "reason": f"compiled without error (expected {nc.expected_error.__name__})",
                "notes": nc.notes,
            })
        except CompilerError as exc:
            et = type(exc).__name__
            by_error_type[et] = by_error_type.get(et, 0) + 1
            if isinstance(exc, nc.expected_error):
                passed += 1
                cat["passed"] += 1
            else:
                cat["failed"] += 1
                failures.append({
                    "case_id": nc.case_id,
                    "category": nc.category,
                    "reason": f"got {et}, expected {nc.expected_error.__name__}: {exc}",
                    "notes": nc.notes,
                })
        except Exception as exc:
            cat["failed"] += 1
            failures.append({
                "case_id": nc.case_id,
                "category": nc.category,
                "reason": f"UNCAUGHT non-CompilerError {type(exc).__name__}: {exc}",
                "notes": nc.notes,
            })

    return {
        "total": len(neg_cases),
        "passed": passed,
        "failed": len(failures),
        "pass_rate_pct": round(100.0 * passed / max(1, len(neg_cases)), 2),
        "by_error_type": by_error_type,
        "by_category": by_category,
        "failures": failures,
    }


def get_discovered_compiler_bugs() -> List[Dict[str, Any]]:
    """Minimal reproducers for 5 real compiler bugs uncovered by Track 8E adversarial fuzzing.

    Tracked in `v02/verif/` without modifying `v02/compiler/` so Track 8A / coordinator
    can land clean root-cause fixes without merge conflicts.
    """
    return [
        {
            "bug_id": "BUG-8E-01",
            "severity": "critical_silent_miscompile",
            "file": "v02/compiler/ir.py",
            "function": "_ThreadLowerer.lower_stmts (RepeatStmt)",
            "lines": "1170-1186",
            "repro_stage": "live_rtl_diff",
            "wheel_override": None,
            "tx_fifos": {0: [0x08, 0xF9]},
            "static_uio_in": {1: 1},
            "minimal_reproducer": (
                "protocol BUG_8E_01 {\n"
                "    clock 60 MHz;\n"
                "    pins { tx: uio[0] push_pull init=0; in0: uio[1] input; }\n"
                "    thread t0 [mode=tx, bits=8, order=msb] {\n"
                "        while tx_not_empty {\n"
                "            pull;\n"
                "            repeat 4 { shift_out tx; if pin_high in0 { break; } }\n"
                "        }\n"
                "        halt;\n"
                "    }\n"
                "}\n"
            ),
            "root_cause": (
                "RepeatStmt does not push an end label onto self._break_stack (unlike LoopStmt, "
                "DoWhileStmt, and WhileStmt). A `break;` inside a `repeat` nested inside an outer "
                "`while`/`loop`/`do..while` silently jumps to the OUTER loop's end label instead of "
                "exiting the `repeat` loop (and a standalone `repeat { break; }` falsely raises SemanticError)."
            ),
            "recommended_fix": (
                "Allocate an `end_lbl = self._fresh_label('rpt_end')`, push it onto `self._break_stack` "
                "before lowering `RepeatStmt.body`, pop it after, and append `LabelNode(end_lbl)` after "
                "the `RepeatNode` (automatically preventing FLOW_RPT lowering when `break` is present)."
            ),
        },
        {
            "bug_id": "BUG-8E-02",
            "severity": "high_packer_crash",
            "file": "v02/compiler/scheduler.py",
            "function": "pack_block_dag",
            "lines": "307-354",
            "repro_stage": "compile",
            "wheel_override": None,
            "minimal_reproducer": (
                "protocol BUG_8E_02 {\n"
                "    clock 60 MHz;\n"
                "    pins { tx: uio[0] push_pull init=0; ck: uio[1] push_pull init=0; din: uio[2] input; }\n"
                "    crc c0 = ieee802_3 on tx(t0);\n"
                "    crc c1 = crc16_usb on rx(t0);\n"
                "    thread t0 [mode=txrx, bits=8, order=lsb] {\n"
                "        crc_init; pull;\n"
                "        drive ck=0; shift_out tx crc; drive ck=1; shift_in din crc;\n"
                "        push; halt;\n"
                "    }\n"
                "}\n"
            ),
            "root_cause": (
                "pack_block_dag schedules a leader op (RX_SAMP_L2) into the earliest cycle `c` where its "
                "own slot (RX) is free without checking slot availability and predecessor latencies for "
                "companion ops pinned to it via `pin_same_cycle_with` (CRC_RX). Because TX_TSR+CRC_TX "
                "occupy (TX, CRC) at cycle 0 and `io_out_to_in` has latency 0, RX_SAMP_L2 packs into cycle 0 "
                "and CRC_RX crashes with `ResourceError: unresolvable VLIW slot conflict on CRC for pinned op CRC_RX`."
            ),
            "recommended_fix": (
                "When finding earliest cycle `c` for leader op `j` in pack_block_dag, compute `min_c` and "
                "check `bundles[c].is_slot_free(...)` across the entire pinned group `{j} U {k : pinned[k] == j}`."
            ),
        },
        {
            "bug_id": "BUG-8E-03",
            "severity": "high_false_timing_reject",
            "file": "v02/compiler/timing_verifier.py",
            "function": "verify_and_finalize_thread",
            "lines": "372-435",
            "repro_stage": "compile",
            "wheel_override": [0, 1, 0, 2],
            "minimal_reproducer": (
                "protocol BUG_8E_03 {\n"
                "    clock 60 MHz;\n"
                "    pins { tx: uio[0] push_pull init=0; ck: uio[1] push_pull init=0; sel: uio[2] input; b1: uio[4] push_pull; b2: uio[5] push_pull; }\n"
                "    thread t0 [mode=tx, bits=8, order=msb, div=0] {\n"
                "        pull;\n"
                "        do {\n"
                "            at_rate 2500 kHz {\n"
                "                if pin_high sel { drive ck=0; shift_out tx; drive ck=1; drive ck=0; } else { shift_out tx; }\n"
                "            }\n"
                "        } while tsr_has;\n"
                "        halt;\n"
                "    }\n"
                "    thread t1 { loop { drive b1=1; } }\n"
                "    thread t2 { loop { drive b2=1; } }\n"
                "}\n"
            ),
            "root_cause": (
                "Pass 4 div==0 padding computes `rem_slots = desired_slots - actual_slots` and inserts "
                "`nop dly=(take - 1)` without accounting for the `d_min < 3` `ex_dly_flush` penalty "
                "(`_bundle_slots` adds +1 slot on d=2 and +2 slots on d=1 whenever `b.dly != 0`). "
                "Pass 4 thus over-pads a 14-cycle path to 26 cycles for a 24-cycle budget and rejects its own padding."
            ),
            "recommended_fix": (
                "When `d_min < 3` in Pass 4 padding, account for the `dly!=0` flush penalty per padded bundle "
                "(or emit `dly=0` nops when `rem_slots` is small) so padding never exceeds `desired_slots`."
            ),
        },
        {
            "bug_id": "BUG-8E-04",
            "severity": "medium_false_timing_reject",
            "file": "v02/compiler/scheduler.py",
            "function": "_collect_rate_and_duration_constraints / solve_tdm_wheel",
            "lines": "475-535",
            "repro_stage": "compile",
            "wheel_override": None,
            "minimal_reproducer": (
                "protocol BUG_8E_04 {\n"
                "    clock 60 MHz;\n"
                "    pins { tx: uio[0] push_pull init=0; aux: uio[1] push_pull init=0; in0: uio[2] input; in1: uio[3] input; }\n"
                "    thread t0 [mode=tx, bits=8, order=msb] {\n"
                "        pull;\n"
                "        repeat 2 {\n"
                "            at_rate 1000 kHz {\n"
                "                if pin_high in0 {\n"
                "                    drive aux=1; shift_out tx; drive aux=0;\n"
                "                    if pin_high in1 { drive aux=1; shift_out tx; } else { drive aux=0; }\n"
                "                    drive aux=0;\n"
                "                } else {\n"
                "                    shift_out tx;\n"
                "                }\n"
                "            }\n"
                "        }\n"
                "        halt;\n"
                "    }\n"
                "}\n"
            ),
            "root_cause": (
                "When a `RepeatNode` wraps an `at_rate` region whose body contains a branch (`if/else`), "
                "Pass 3 cannot use zero-overhead FLOW_RPT and inserts a `FLOW_JNZ_Y` back-edge bundle inside "
                "`rate_start..rate_end`. Pass 2 omits this +1 bundle when computing `min_b` (5 instead of 6), "
                "choosing `div=2` (`60/5 = 12 clks/step`), which causes Pass 4 to see `6 * 12 = 72 > 60` clks "
                "and reject a program that is trivially feasible at `div=0` or `div=1`."
            ),
            "recommended_fix": (
                "In `_collect_rate_and_duration_constraints`, when scanning a `RepeatNode` with "
                "`rate_region_id is not None` whose body cannot lower to FLOW_RPT (contains branches/nested repeats "
                "or >8 bundles), add +1 to the region's `min_b` for the `FLOW_JNZ_Y/X` back-edge."
            ),
        },
        {
            "bug_id": "BUG-8E-05",
            "severity": "medium_lane_alloc_reject",
            "file": "v02/compiler/ir.py",
            "function": "allocate_thread_lanes",
            "lines": "486-506",
            "repro_stage": "compile",
            "wheel_override": None,
            "minimal_reproducer": (
                "protocol BUG_8E_05 {\n"
                "    clock 60 MHz;\n"
                "    pins { l0: uio[0] push_pull; l1: uio[1] push_pull; l2: uio[2] input; l3: uio[3] push_pull; }\n"
                "    thread t0 [mode=txrx, bits=8] {\n"
                "        drive l0=0; tristate l0; enable_oe l0;\n"
                "        toggle l1;\n"
                "        shift_in l2;\n"
                "        drive l3=1;\n"
                "        push; halt;\n"
                "    }\n"
                "}\n"
            ),
            "root_cause": (
                "Step 3 of `allocate_thread_lanes` greedily binds non-inverted `shift_in` pins to Lane 0 "
                "before Step 4 binds OE/toggle/open-drain pins (which strictly require Lanes 0 or 1). "
                "With two OE/toggle pins (`l0`, `l1`), one `shift_in` pin (`l2`), and one plain output (`l3`), "
                "Step 3 steals Lane 0 for `l2`, causing Step 4 to falsely raise ResourceError even though "
                "`{l0->L0, l1->L1, l2->L2, l3->L3}` is valid."
            ),
            "recommended_fix": (
                "In `allocate_thread_lanes`, prefer Lane 2 over Lane 0 for non-inverted `shift_in` pins "
                "(or allocate OE/toggle/open-drain pins on Lanes 0/1 before non-inverted `shift_in` pins)."
            ),
        },
        {
            "bug_id": "BUG-8E-06",
            "severity": "critical_silent_miscompile",
            "file": "v02/compiler/scheduler.py",
            "function": "build_dep_graph",
            "lines": "267-274",
            "repro_stage": "live_rtl_diff",
            "wheel_override": None,
            "tx_fifos": {0: [0x00]},
            "static_uio_in": {1: 1},
            "minimal_reproducer": (
                "protocol BUG_8E_06 {\n"
                "    clock 60 MHz;\n"
                "    pins { l0: uio[0] push_pull init=0; in1: uio[1] input; }\n"
                "    thread t0 [mode=txrx, bits=8, order=msb] {\n"
                "        pull;\n"
                "        tristate l0;\n"
                "        drive l0=1;\n"
                "        shift_in in1;\n"
                "        enable_oe l0;\n"
                "        shift_out l0;\n"
                "        push; halt;\n"
                "    }\n"
                "}\n"
            ),
            "root_cause": (
                "build_dep_graph assigns latency 0 to `enable_oe` (OE_L0_DRV) -> `shift_out`/`drive` "
                "(TX_TSR/TX_C0). When `drive l0=1` is staged while Hi-Z and separated from `enable_oe l0` "
                "by an intervening input sample (`shift_in`), `enable_oe l0` cannot pack backward with "
                "`drive l0=1` and instead packs forward with `shift_out l0` (bit=0), overwriting `t_out[0]` "
                "on the exact cycle OE asserts and silently erasing the staged `'1'` pulse on the wire "
                "(RTL sees `['0','Z','0']` instead of `['0','Z','1','0']`)."
            ),
            "recommended_fix": (
                "In `build_dep_graph`, only allow latency-0 `oe_drv_before_pin_out` packing when no earlier "
                "unobserved `PIN_OUT:k` write preceded `enable_oe` while Hi-Z (or enforce latency 1 between "
                "`OE_L*_DRV` and a subsequent `PIN_OUT:k` write when an earlier `PIN_OUT:k` write is live)."
            ),
        },
    ]


def build_ref_result(
    fc: AdversarialFuzzCase,
    ast: ProtocolAST,
    compiled: CompiledProtocol,
) -> ProtocolRefResult:
    """Run independent AST `ref_interp` on one adversarial fuzz case."""
    pin_by_hw: Dict[Tuple[str, int], str] = {(p.bank, p.index): p.name for p in ast.pins}
    static_stim: Dict[str, int] = {}
    for idx, val in fc.static_uio_in.items():
        pn = pin_by_hw.get(("uio", idx))
        if pn is not None:
            static_stim[pn] = val
    for idx, val in fc.static_ui_in.items():
        pn = pin_by_hw.get(("ui", idx))
        if pn is not None:
            static_stim[pn] = val

    sample_queues: Dict[int, Dict[str, List[int]]] = {}
    if fc.clocked_peer is not None:
        _clk_idx, din_idx, bits = fc.clocked_peer
        din_name = pin_by_hw.get(("uio", din_idx))
        if din_name is not None:
            sample_queues[0] = {din_name: list(bits)}

    pin_stim_arg: Any = static_stim
    if fc.timed_uio_stim is not None:
        stim_events = list(fc.timed_uio_stim)

        def _timed_fn(pin_name: str, tick: int, clk_cycle: float, _ev=stim_events, _pbh=pin_by_hw) -> int:
            p_idx = None
            for (bk, idx), nm in _pbh.items():
                if bk == "uio" and nm == pin_name:
                    p_idx = idx
                    break
            if p_idx is None:
                return 1
            sim_t = tick * 10
            val = 1
            for t_start, oe_m, val_m in _ev:
                if sim_t >= t_start and ((oe_m >> p_idx) & 1):
                    val = (val_m >> p_idx) & 1
            return val

        pin_stim_arg = _timed_fn

    step_clks = {tid: float(tb.step_clks) for tid, tb in compiled.threads.items()}
    wheel_d = {tid: float(tb.wheel_period) for tid, tb in compiled.threads.items()}
    return interpret_protocol(
        ast,
        tx_fifos=fc.tx_fifos,
        pin_stimulus=pin_stim_arg,
        sample_queues=sample_queues,
        step_clks=step_clks,
        wheel_d=wheel_d,
        max_steps=8000,
    )


def run_compile_and_ref_only(
    cases: Optional[Sequence[AdversarialFuzzCase]] = None,
) -> Tuple[List[Tuple[AdversarialFuzzCase, ProtocolAST, CompiledProtocol, ProtocolRefResult]], List[Dict[str, Any]]]:
    """Compile and reference-interpret all valid adversarial cases, returning (ok_list, compile_errors)."""
    if cases is None:
        cases = generate_adversarial_valid_suite()
    ok: List[Tuple[AdversarialFuzzCase, ProtocolAST, CompiledProtocol, ProtocolRefResult]] = []
    errors: List[Dict[str, Any]] = []
    for fc in cases:
        try:
            ast = parse_bproto(fc.source, filename=f"{fc.case_id}.bproto")
            compiled = compile_protocol(
                fc.source,
                filename=f"{fc.case_id}.bproto",
                wheel_override=fc.wheel_override,
            )
            ref = build_ref_result(fc, ast, compiled)
            ok.append((fc, ast, compiled, ref))
        except Exception as exc:
            errors.append({
                "case_id": fc.case_id,
                "family": fc.family,
                "seed": fc.seed,
                "stage": "compile",
                "error": f"{type(exc).__name__}: {exc}",
                "notes": fc.notes,
                "source": fc.source,
            })
    return ok, errors


def run_live_rtl_suite(
    json_out: Path = _VERIF_DIR / "fuzz_adversarial_results.json",
    case_filter: Optional[str] = None,
) -> Dict[str, Any]:
    """Compile BRAAVOS v0.2 RTL in /tmp and execute all 140 adversarial fuzz cases live via cocotb."""
    tmp_dir = Path(tempfile.mkdtemp(prefix="braavos_adv_fuzz_"))
    try:
        vvp_path = tmp_dir / "braavos_v02_adv_fuzz.vvp"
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

        def ccfg(*a: str) -> str:
            return subprocess.check_output(
                ["python3", "-m", "cocotb_tools.config", *a], text=True
            ).strip()

        json_out = Path(json_out).resolve()
        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = ccfg("--python-bin")
        env["GPI_USERS"] = f"{ccfg('--libpython')};{ccfg('--pygpi-entry-point')}"
        env["COCOTB_TEST_MODULES"] = "test_fuzz_adversarial_rtl"
        env["COCOTB_TOPLEVEL"] = "tb_v02"
        env["COCOTB_RESULTS_FILE"] = str(tmp_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "INFO"
        env["ADV_FUZZ_OUT_JSON"] = str(json_out)
        if case_filter:
            env["ADV_FUZZ_FILTER"] = case_filter
        env["PYTHONPATH"] = f"{_VERIF_DIR}:{_REPO_ROOT}:{_SW_DIR}:{_SPEC_DIR}:{env.get('PYTHONPATH', '')}"

        proc = subprocess.run(
            ["vvp", "-m", ccfg("--lib-entry", "vpi", "icarus"), str(vvp_path)],
            cwd=tmp_dir,
            env=env,
            capture_output=True,
            text=True,
            timeout=600,
        )
        if not json_out.exists():
            raise RuntimeError(
                f"Adversarial RTL fuzz failed without JSON output (rc={proc.returncode}):\n"
                f"STDOUT:\n{proc.stdout[-2500:]}\nSTDERR:\n{proc.stderr[-2500:]}"
            )
        return json.loads(json_out.read_text(encoding="utf-8"))
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


def main() -> int:
    ap = argparse.ArgumentParser(description="BRAAVOS v0.2 Targeted Adversarial Compiler Fuzzer")
    ap.add_argument("--compile-only", action="store_true", help="Run compile + ref_interp + negative checks without RTL")
    ap.add_argument("--filter", type=str, default=None, help="Optional case_id/family substring filter")
    ap.add_argument("--json-out", type=Path, default=_VERIF_DIR / "fuzz_adversarial_results.json")
    args = ap.parse_args()

    if args.compile_only:
        t0 = time.monotonic()
        valid = generate_adversarial_valid_suite()
        if args.filter:
            valid = [c for c in valid if args.filter in c.case_id or args.filter in c.family]
        ok, errs = run_compile_and_ref_only(valid)
        neg = run_adversarial_negative_suite()
        tot_uops = sum(c.total_micro_ops for _, _, c, _ in ok)
        tot_vliw = sum(c.total_vliw_insns for _, _, c, _ in ok)
        print(
            f"[compile-only] valid={len(ok)}/{len(valid)} (compile_errs={len(errs)}), "
            f"negative={neg['passed']}/{neg['total']}, "
            f"packing={tot_uops}->{tot_vliw} ({tot_uops / max(1, tot_vliw):.2f}x), "
            f"elapsed={time.monotonic() - t0:.2f}s"
        )
        for e in errs[:10]:
            print(f"  COMPILE ERR {e['case_id']}: {e['error']}")
        for f in neg["failures"][:10]:
            print(f"  NEG FAIL {f['case_id']}: {f['reason']}")
        return 0 if (not errs and neg["failed"] == 0) else 1

    res = run_live_rtl_suite(json_out=args.json_out, case_filter=args.filter)
    vp = res["valid_programs"]
    np = res["negative_programs"]
    ps = res["vliw_packing_stats"]
    bugs = res.get("discovered_compiler_bugs", [])
    repro_cnt = sum(1 for b in bugs if b.get("reproduced"))
    print(
        f"Adversarial Differential Fuzz (Live RTL):\n"
        f"  Valid programs   : {vp['passed']}/{vp['total']} passed ({vp['pass_rate_pct']}%, failed={vp['failed']})\n"
        f"  Negative cases   : {np['passed']}/{np['total']} passed ({np['pass_rate_pct']}%, failed={np['failed']})\n"
        f"  Discovered bugs  : {repro_cnt}/{len(bugs)} minimal reproducers verified live\n"
        f"  VLIW compression : {ps['total_micro_ops']} -> {ps['total_vliw_insns']} ({ps['overall_packing_ratio']:.2f}x)\n"
        f"  Elapsed          : {res['wall_time_s']}s\n"
        f"  JSON report      : {args.json_out}"
    )
    for b in bugs:
        print(f"    - {b['bug_id']} [{b['severity']}] ({b['file']}:{b['lines']}) reproduced={b.get('reproduced')} -> {str(b.get('observed_evidence', ''))[:110]}")
    if res["failures"]:
        print(f"  FAILURES ({len(res['failures'])}):")
        for f in res["failures"][:15]:
            print(f"    - {f['case_id']} [{f['stage']}]: {f['error']}")
    return 0 if (vp["failed"] == 0 and np["failed"] == 0) else 1


if __name__ == "__main__":
    raise SystemExit(main())
