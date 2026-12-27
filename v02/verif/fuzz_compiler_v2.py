#!/usr/bin/env python3
"""BRAAVOS v0.2 Wave 9 Track A — Compiler v2 Targeted Differential Fuzzer.

Stresses EVERY brand-new Compiler v2 feature against live `iverilog` + `cocotb` RTL
(`tt_um_lucasew0_braavos_v02` + real behavioral IHP SRAM macros) and independent oracles
(`ref_interp.py`, brute-force circular TDM wheel optimality oracle, exact CSR bitfield &
ordering checkers):

  Family V2-A (36 valid): User counters (`counter`, `set`, `dec_nz`, `dec_jz`, dynamic
                          `repeat <counter>`) combined with nested `repeat`, `if/else`,
                          `while`, `break`, long `delay`, and the 4-stage cross-bundle
                          VLIW peephole optimizer -> live RTL vs `ref_interp.py`.
  Family V2-B (20 valid): `dpll` / `wait_dpll` auto-fusion with `shift_in` across varying
                          bit widths (8/12/16), orders (lsb/msb), modes (manchester/nrz),
                          units (0/1/dual), rates (1.5..10 Mbps + drift), `inv`, `crc` ->
                          live RTL RX FIFO + CRC + disassembly fusion + CSR order checks.
  Family V2-C (20 valid): `event` crossbar (`emit_event`/`wait_event`, wake/start/trap/
                          wake_dma, 2/3/4-thread chains & fan-out) + `dma` lowering (CH0/
                          CH1, be/la SRAM, immediate/xbar trigger) + `push; wait_event;`
                          -> live RTL SRAM + DMA/XBAR status + thread state verification.
  Family V2-D (20 valid): `glitch_filter` (Ext1 maj3/deglitch/bypass on uio/ui),
                          `pair_compare` (braavos_pair equal pass & single-bit fault),
                          `auto_fuzzer` (Ext3 all 6 modes, CLC+TCAM triggers) -> exact CSR
                          lowering/ordering checks + live RTL execution.
  Family V2-E (24 valid): Cached branch-and-bound arbitrary `L <= 8` asymmetric TDM wheel
                          synthesis (`L = 5, 6, 7, 8`) with random multi-thread share +
                          `d_max` + `at_rate` constraints (including Pareto `d_max`
                          tradeoffs) -> brute-force optimality oracle + live RTL waveform.
  Negative    (40 cases): Infeasible TDM wheels, counter/reg-alloc exhaustion, invalid
                          DPLL/Ext1/Ext2/Ext3/Pair configs -> structured CompilerError.

Usage:
  python3 v02/verif/fuzz_compiler_v2.py
  python3 v02/verif/fuzz_compiler_v2.py --filter v2_a_
  python3 v02/verif/fuzz_compiler_v2.py --static-only
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import itertools
import json
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple
import zlib

_VERIF_DIR = Path(__file__).resolve().parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"

_CMUT_SB = os.environ.get("CMUT_SANDBOX", "").strip()
if _CMUT_SB:
    for _p in (_CMUT_SB, str(Path(_CMUT_SB) / "v02" / "verif"), str(_SW_DIR), str(_SPEC_DIR)):
        if _p not in sys.path:
            sys.path.insert(0, _p)
else:
    for _p in (str(_REPO_ROOT), str(_VERIF_DIR), str(_SW_DIR), str(_SPEC_DIR)):
        if _p not in sys.path:
            sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    CompilerError,
    PinSafetyError,
    ResourceError,
    SemanticError,
    ParseError,
    TimingError,
    compile_protocol,
    parse_bproto,
    synthesize_tdm_wheel,
    wheel_gap_stats,
)
from v02.compiler.ref_interp import interpret_protocol  # noqa: E402


# =============================================================================
# Case Schema
# =============================================================================
@dataclass
class V2FuzzCase:
    case_id: str
    family: str  # V2-A, V2-B, V2-C, V2-D, V2-E
    description: str
    source: str
    kind: str  # "ref_diff", "dpll_rtl", "xbar_dma_rtl", "glitch_rtl", "pair_rtl", "fuzzer_rtl", "wheel_rtl"
    tx_fifos: Dict[int, List[int]] = field(default_factory=dict)
    static_uio: Dict[int, int] = field(default_factory=dict)
    static_ui: Dict[int, int] = field(default_factory=dict)
    params: Dict[str, Any] = field(default_factory=dict)


@dataclass
class V2NegativeCase:
    case_id: str
    category: str
    description: str
    source: str
    expected_errors: Tuple[type, ...]
    expected_substr: Optional[str] = None
    wheel_override: Optional[List[int]] = None


# =============================================================================
# Helpers: CRC & Manchester/NRZ Waveform Builders
# =============================================================================
def _crc_compute(bits: Sequence[int], poly: int, width: int, init: int, reflect: bool) -> int:
    mask = (1 << width) - 1
    val = init & mask
    for b in bits:
        b &= 1
        if reflect:
            fb = (val ^ b) & 1
            val = (val >> 1) ^ (poly if fb else 0)
        else:
            fb = ((val >> (width - 1)) ^ b) & 1
            val = ((val << 1) & mask) ^ (poly if fb else 0)
    return val & mask


def _words_to_bits(words: Sequence[int], width: int, order: str) -> List[int]:
    bits: List[int] = []
    for w in words:
        if order == "lsb":
            for i in range(width):
                bits.append((w >> i) & 1)
        else:
            for i in range(width - 1, -1, -1):
                bits.append((w >> i) & 1)
    return bits


def _build_manchester_wire(
    words: Sequence[int],
    width: int,
    order: str,
    nominal_clks_per_bit: float,
    drift: float = 0.0,
) -> List[Tuple[int, int]]:
    bit_clks = nominal_clks_per_bit / (1.0 + drift)
    bits = _words_to_bits(words, width, order)
    samples: List[Tuple[int, int]] = []
    t = 0.0
    for b in bits:
        t_mid = t + bit_clks * 0.5
        t_end = t + bit_clks
        while len(samples) < int(round(t_mid)):
            samples.append((1 ^ b, b))
        while len(samples) < int(round(t_end)):
            samples.append((b, 1 ^ b))
        t = t_end
    return samples


def _build_nrz_wire(
    words: Sequence[int],
    width: int,
    order: str,
    nominal_clks_per_bit: float,
    drift: float = 0.0,
    preamble_bits: Sequence[int] = (),
) -> List[int]:
    bit_clks = nominal_clks_per_bit / (1.0 + drift)
    bits = list(preamble_bits) + _words_to_bits(words, width, order)
    samples: List[int] = []
    t = 0.0
    for b in bits:
        t_end = t + bit_clks
        while len(samples) < int(round(t_end)):
            samples.append(b & 1)
        t = t_end
    return samples


def _brute_force_tdm_wheel(
    active_tids: Sequence[int],
    min_shares: Optional[Dict[int, float]] = None,
    max_d_max: Optional[Dict[int, int]] = None,
    max_len: int = 8,
) -> Optional[Tuple[int, int, int, Tuple[int, ...]]]:
    """Independent brute-force oracle for exact circular TDM wheel optimality (L <= 8)."""
    tids = tuple(sorted(set(active_tids)))
    shares = {t: float((min_shares or {}).get(t, 0.0)) for t in tids}
    dmax_req = dict(max_d_max or {})
    best_obj: Optional[Tuple[int, int, int, Tuple[int, ...]]] = None

    for L in range(len(tids), max_len + 1):
        # Anchor slot 0 to tids[0] (circular symmetry)
        for rest in itertools.product(tids, repeat=L - 1):
            w = (tids[0],) + rest
            ok = True
            sum_dx = 0
            sum_jit = 0
            for t in tids:
                cnt = w.count(t)
                if cnt == 0 or (cnt / L) + 1e-9 < shares[t]:
                    ok = False
                    break
                dm, dx, _ = wheel_gap_stats(w, t)
                if t in dmax_req and dx > dmax_req[t]:
                    ok = False
                    break
                sum_dx += dx
                sum_jit += dx - dm
            if not ok:
                continue
            obj = (sum_dx, sum_jit, L, w)
            if best_obj is None or obj < best_obj:
                best_obj = obj
    return best_obj


# =============================================================================
# Family V2-A: User Counters + Nested Control Flow + 4-Stage Peephole (36 cases)
# =============================================================================
def _gen_family_v2_a(rng: random.Random) -> List[V2FuzzCase]:
    cases: List[V2FuzzCase] = []

    # 1..8: Randomized single-counter dec_nz / dec_jz in do-while, while, if/else, with TX/RX/CRC
    for idx in range(8):
        n_init = rng.randint(1, 5)
        n_reset = rng.randint(1, 4)
        in0_v = rng.randint(0, 1)
        order = rng.choice(["msb", "lsb"])
        tx_w = rng.randint(1, 254)
        cond_style = idx % 4
        if cond_style == 0:
            loop_code = (
                f"        counter cnt = {n_init};\n"
                f"        pull;\n"
                f"        do {{\n"
                f"            shift_out tx crc;\n"
                f"            drive ck=1;\n"
                f"            drive ck=0;\n"
                f"        }} while dec_nz(cnt);\n"
            )
        elif cond_style == 1:
            loop_code = (
                f"        counter cnt = {n_init};\n"
                f"        pull;\n"
                f"        while dec_nz(cnt) {{\n"
                f"            shift_out tx crc;\n"
                f"            if pin_high in0 {{ drive ck=1; }} else {{ drive ck=0; }}\n"
                f"            drive ck=0;\n"
                f"        }}\n"
            )
        elif cond_style == 2:
            loop_code = (
                f"        counter cnt = {n_init};\n"
                f"        pull;\n"
                f"        repeat 6 {{\n"
                f"            if dec_jz(cnt) {{\n"
                f"                drive ck=1;\n"
                f"                set cnt = {n_reset};\n"
                f"            }} else {{\n"
                f"                shift_out tx crc;\n"
                f"                drive ck=0;\n"
                f"            }}\n"
                f"        }}\n"
            )
        else:
            loop_code = (
                f"        counter cnt = {n_init};\n"
                f"        pull;\n"
                f"        loop {{\n"
                f"            shift_out tx crc;\n"
                f"            drive ck=1;\n"
                f"            drive ck=0;\n"
                f"            if dec_jz(cnt) {{ break; }}\n"
                f"        }}\n"
            )
        src = (
            f"protocol V2A_CNT_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        tx:  uio[0] push_pull init=0;\n"
            f"        ck:  uio[1] push_pull init=0;\n"
            f"        in0: uio[2] input;\n"
            f"    }}\n"
            f"    crc c0 = crc16_usb on tx(t0);\n"
            f"    thread t0 [mode=tx, bits=8, order={order}, div=0] {{\n"
            f"        crc_init;\n"
            f"{loop_code}"
            f"        drive ck=0;\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_a_{len(cases):02d}",
                family="V2-A",
                description=f"User counter style={cond_style} init={n_init} order={order} + CRC",
                source=src,
                kind="ref_diff",
                tx_fifos={0: [tx_w]},
                static_uio={2: in0_v},
            )
        )

    # 9..16: Dynamic `repeat <counter>` standalone, mutated, in while/if, back-to-back, and nested in static repeat!
    for idx in range(8):
        n1 = rng.randint(1, 5)
        n2 = rng.randint(1, 4)
        k_outer = rng.randint(2, 3)
        in0_v = rng.randint(0, 1)
        tx_w = rng.randint(1, 254)
        if idx in (0, 1):
            # Nested static repeat wrapping dynamic `repeat <counter>` (directly stresses BUG-9A-02!)
            body = (
                f"        counter n = {n1};\n"
                f"        repeat {k_outer} {{\n"
                f"            repeat n {{\n"
                f"                drive a=1;\n"
                f"                drive a=0;\n"
                f"            }}\n"
                f"            drive b=1;\n"
                f"            drive b=0;\n"
                f"        }}\n"
            )
            desc = f"Static repeat {k_outer} wrapping dynamic repeat n={n1}"
        elif idx in (2, 3):
            # Dynamic repeat with runtime modification via if/else + back-to-back static FLOW_RPT
            body = (
                f"        counter n = {n1};\n"
                f"        if pin_high in0 {{ n = {n2}; }}\n"
                f"        repeat n {{\n"
                f"            drive a=1;\n"
                f"            drive a=0;\n"
                f"        }}\n"
                f"        repeat {k_outer} {{\n"
                f"            drive b=1;\n"
                f"            drive b=0;\n"
                f"        }}\n"
            )
            desc = f"Dynamic repeat n={n1}/{n2} + back-to-back static repeat {k_outer}"
        elif idx in (4, 5):
            # Dynamic repeat with shift_out + CRC inside while dec_nz(outer_y)
            body = (
                f"        counter n [X] = {n1};\n"
                f"        counter outer [Y] = {k_outer};\n"
                f"        pull;\n"
                f"        do {{\n"
                f"            repeat n {{\n"
                f"                drive b=1;\n"
                f"                shift_out a;\n"
                f"                drive b=0;\n"
                f"            }}\n"
                f"        }} while dec_nz(outer);\n"
            )
            desc = f"Dual counters [X]/[Y]: dynamic repeat X={n1} inside do-while dec_nz(Y={k_outer})"
        else:
            # Dynamic repeat after dec_nz decrements X, then re-set X
            n_start = n1 + 2
            body = (
                f"        counter n = {n_start};\n"
                f"        if dec_nz(n) {{ drive b=1; }}\n"
                f"        repeat n {{\n"
                f"            drive a=1;\n"
                f"            drive a=0;\n"
                f"        }}\n"
                f"        set n = {n2};\n"
                f"        repeat n {{\n"
                f"            drive b=0;\n"
                f"            drive b=1;\n"
                f"        }}\n"
            )
            desc = f"Dynamic repeat after dec_nz (n={n_start}->dec->{n_start-1}) then set n={n2}"

        src = (
            f"protocol V2A_DYNRPT_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        a:   uio[0] push_pull init=0;\n"
            f"        b:   uio[1] push_pull init=0;\n"
            f"        in0: uio[2] input;\n"
            f"    }}\n"
            f"    thread t0 [mode=tx, bits=8, order=msb, autopull, div=0] {{\n"
            f"{body}"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_a_{len(cases):02d}",
                family="V2-A",
                description=desc,
                source=src,
                kind="ref_diff",
                tx_fifos={0: [tx_w, (tx_w ^ 0xA5) & 0xFF]},
                static_uio={2: in0_v},
            )
        )

    # 17..24: Dual user counters (X and Y) with nested dec_nz/dec_jz + break + FLOW_RPT + RX shift_in
    for idx in range(8):
        x0 = rng.randint(1, 3)
        y0 = rng.randint(1, 3)
        in0_v = rng.randint(0, 1)
        in1_v = rng.randint(0, 1)
        hint_x = "[X]" if idx % 2 == 0 else ""
        hint_y = "[Y]" if idx % 2 == 0 else ""
        if idx % 2 == 0:
            body = (
                f"        counter cx {hint_x} = {x0};\n"
                f"        counter cy {hint_y} = {y0};\n"
                f"        do {{\n"
                f"            set cy = {y0};\n"
                f"            do {{\n"
                f"                drive p0=1;\n"
                f"                shift_in in0;\n"
                f"                drive p0=0;\n"
                f"                if pin_high in1 {{ break; }}\n"
                f"            }} while dec_nz(cy);\n"
                f"            drive p1=1;\n"
                f"            drive p1=0;\n"
                f"        }} while dec_nz(cx);\n"
                f"        push;\n"
            )
        else:
            body = (
                f"        counter cx = {x0};\n"
                f"        counter cy = {y0};\n"
                f"        while dec_nz(cx) {{\n"
                f"            repeat 2 {{\n"
                f"                drive p0=1;\n"
                f"                drive p0=0;\n"
                f"            }}\n"
                f"            if dec_jz(cy) {{\n"
                f"                drive p1=1;\n"
                f"                set cy = {y0};\n"
                f"            }} else {{\n"
                f"                shift_in in0;\n"
                f"            }}\n"
                f"        }}\n"
                f"        push;\n"
            )
        src = (
            f"protocol V2A_DUAL_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        p0:  uio[0] push_pull init=0;\n"
            f"        p1:  uio[1] push_pull init=0;\n"
            f"        in0: uio[2] input;\n"
            f"        in1: uio[3] input;\n"
            f"    }}\n"
            f"    thread t0 [mode=txrx, bits=8, order=msb, div=0] {{\n"
            f"{body}"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_a_{len(cases):02d}",
                family="V2-A",
                description=f"Dual counters cx={x0}, cy={y0} nested loops + break/FLOW_RPT",
                source=src,
                kind="ref_diff",
                static_uio={2: in0_v, 3: in1_v},
            )
        )

    # 25..32: 4-Stage Cross-Bundle VLIW Peephole Stress (trampolines, DCE incl. dead repeat, slot-balanced merge, long delay w/ 1 counter)
    for idx in range(8):
        in0_v = rng.randint(0, 1)
        in1_v = rng.randint(0, 1)
        n_init = rng.randint(1, 4)
        if idx in (0, 1):
            # Dead code after halt/break including a dead FLOW_RPT block + trampoline chain
            body = (
                f"        counter k = {n_init};\n"
                f"        while dec_nz(k) {{\n"
                f"            if pin_high in0 {{\n"
                f"                drive a=1;\n"
                f"                if pin_high in1 {{\n"
                f"                    drive b=1;\n"
                f"                    break;\n"
                f"                    repeat 3 {{ drive a=0; drive b=0; }}\n"
                f"                }} else {{\n"
                f"                    drive b=0;\n"
                f"                }}\n"
                f"            }} else {{\n"
                f"                drive a=0;\n"
                f"            }}\n"
                f"            drive a=1;\n"
                f"            drive b=1;\n"
                f"        }}\n"
                f"        drive a=0;\n"
                f"        drive b=0;\n"
                f"        halt;\n"
                f"        repeat 4 {{ drive a=1; drive b=1; }}\n"
            )
            desc = f"Peephole DCE (dead FLOW_RPT after break/halt) + trampoline chain k={n_init}"
        elif idx in (2, 3):
            # Long div=0 delay (>24 slots) alongside 1 user counter -> MUST use Y and NOT clobber X!
            d_slots = rng.choice([26, 30, 35])
            body = (
                f"        counter keep_x = {n_init};\n"
                f"        drive a=1;\n"
                f"        delay {d_slots} slots;\n"
                f"        do {{\n"
                f"            drive b=1;\n"
                f"            drive b=0;\n"
                f"        }} while dec_nz(keep_x);\n"
                f"        drive a=0;\n"
                f"        halt;\n"
            )
            desc = f"Long div=0 delay ({d_slots} slots) preserves user counter X={n_init} by using Y"
        elif idx in (4, 5):
            # Cross-bundle multi-slot merging across pruned labels + open-drain safety (4 lanes: a, b, c, in0)
            body = (
                f"        counter m = {n_init};\n"
                f"        if pin_high in0 {{ drive a=1; }}\n"
                f"        drive b=1;\n"
                f"        if pin_low in0 {{ release c; }} else {{ drive c=0; }}\n"
                f"        do {{\n"
                f"            drive a=0;\n"
                f"            drive b=0;\n"
                f"            drive a=1;\n"
                f"            drive b=1;\n"
                f"        }} while dec_nz(m);\n"
                f"        release c;\n"
                f"        halt;\n"
            )
            desc = f"Cross-bundle TX+SS+OD peephole merge across pruned labels m={n_init}"
        else:
            # 2-thread concurrent counters + TX/RX + peephole optimization
            src_2t = (
                f"protocol V2A_PEEP_2T_{idx:02d} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        a: uio[0] push_pull init=0;\n"
                f"        b: uio[1] push_pull init=0;\n"
                f"        c: uio[2] push_pull init=0;\n"
                f"        d: uio[3] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [div=0] {{\n"
                f"        counter n0 = {n_init};\n"
                f"        repeat n0 {{ drive a=1; drive b=1; drive a=0; drive b=0; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t1 [div=0] {{\n"
                f"        counter n1 = {n_init + 1};\n"
                f"        do {{ drive c=1; drive d=1; drive c=0; drive d=0; }} while dec_nz(n1);\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(
                V2FuzzCase(
                    case_id=f"v2_a_{len(cases):02d}",
                    family="V2-A",
                    description=f"2-thread concurrent dynamic repeat + dec_nz + slot-balanced peephole",
                    source=src_2t,
                    kind="ref_diff",
                )
            )
            continue

        src = (
            f"protocol V2A_PEEP_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        a:   uio[0] push_pull init=0;\n"
            f"        b:   uio[1] push_pull init=0;\n"
            f"        c:   uio[2] open_drain init=1;\n"
            f"        in0: uio[3] input;\n"
            f"        in1: uio[4] input;\n"
            f"    }}\n"
            f"    thread t0 [div=0] {{\n"
            f"{body}"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_a_{len(cases):02d}",
                family="V2-A",
                description=desc,
                source=src,
                kind="ref_diff",
                static_uio={3: in0_v, 4: in1_v},
            )
        )

    # 33..36: Randomized random-walk ASTs mixing counters, dynamic repeat, if/else, while, break, shift_out/in
    for idx in range(4):
        n_a = rng.randint(1, 4)
        n_b = rng.randint(1, 3)
        din_v = rng.randint(0, 1)
        tx_vals = [rng.randint(1, 254), rng.randint(1, 254)]
        stmts = [
            f"        counter x_cnt = {n_a};",
            f"        pull;",
            f"        while dec_nz(x_cnt) {{",
            f"            shift_out tx;",
            f"            drive ck=1;",
            f"            shift_in din;",
            f"            drive ck=0;",
            f"            if pin_high din {{ drive aux=1; }} else {{ drive aux=0; }}",
            f"        }}",
            f"        x_cnt = {n_b};",
            f"        repeat x_cnt {{",
            f"            shift_out tx;",
            f"            drive ck=1;",
            f"            drive ck=0;",
            f"        }}",
            f"        push;",
            f"        halt;",
        ]
        src = (
            f"protocol V2A_MIX_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        tx:  uio[0] push_pull init=0;\n"
            f"        ck:  uio[1] push_pull init=0;\n"
            f"        din: uio[2] input;\n"
            f"        aux: uio[3] push_pull init=0;\n"
            f"    }}\n"
            f"    thread t0 [mode=txrx, bits=8, order={'lsb' if idx % 2 else 'msb'}, autopull, div=0] {{\n"
            + "\n".join(stmts)
            + "\n    }\n}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_a_{len(cases):02d}",
                family="V2-A",
                description=f"Mixed counter while dec_nz + set + dynamic repeat + shift_out/in",
                source=src,
                kind="ref_diff",
                tx_fifos={0: tx_vals},
                static_uio={2: din_v},
            )
        )

    assert len(cases) == 36
    return cases


# =============================================================================
# Family V2-B: DPLL / wait_dpll Auto-Fusion with shift_in (20 cases)
# =============================================================================
def _gen_family_v2_b(rng: random.Random) -> List[V2FuzzCase]:
    cases: List[V2FuzzCase] = []
    # Configurations covering Manchester & NRZ, unit=0/1/auto/dual, bits=8/12/16, lsb/msb, inv, crc, glitch_filter
    configs = [
        # (unit_spec, mode, rate_str, nom_clks, bits, order, inv, crc_kind, use_gf, drift)
        ("0",    "manchester", "10 Mbps",  6.0,  16, "lsb", False, "ieee802_3", False, +0.012),
        ("1",    "manchester", "10 Mbps",  6.0,  16, "lsb", False, "ieee802_3", True,  -0.012),
        ("auto", "manchester", "10 Mbps",  6.0,  8,  "msb", False, "crc16_usb", False, +0.010),
        ("0",    "manchester", "10 Mbps",  6.0,  12, "lsb", False, None,        False, -0.010),
        ("1",    "manchester", "5 Mbps",   12.0, 16, "msb", False, "ieee802_3", True,  +0.015),
        ("0",    "manchester", "5 Mbps",   12.0, 8,  "lsb", True,  "crc16_usb", False, -0.008),
        ("1",    "manchester", "5 Mbps",   12.0, 12, "msb", False, None,        False, +0.005),
        ("0",    "manchester", "2.5 Mbps", 24.0, 8,  "lsb", False, "crc16_usb", True,  +0.010),
        ("1",    "manchester", "2.5 Mbps", 24.0, 16, "msb", True,  "ieee802_3", False, -0.010),
        ("auto", "manchester", "10 Mbps",  6.0,  8,  "lsb", True,  None,        False,  0.000),
        ("0",    "manchester", "5 Mbps",   12.0, 16, "lsb", False, "crc16_usb", False, +0.010),
        ("1",    "manchester", "10 Mbps",  6.0,  8,  "msb", True,  "ieee802_3", True,  -0.010),
        ("0",    "nrz",        "2.5 Mbps", 24.0, 8,  "lsb", False, "crc16_usb", False, +0.005),
        ("1",    "nrz",        "2.5 Mbps", 24.0, 8,  "msb", False, None,        False, -0.005),
        ("0",    "nrz",        "1.5 Mbps", 40.0, 8,  "lsb", True,  "crc16_usb", False,  0.000),
        ("1",    "nrz",        "1.5 Mbps", 40.0, 12, "msb", False, None,        False, +0.005),
        ("0",    "nrz",        "2.5 Mbps", 24.0, 16, "lsb", False, "ieee802_3", False,  0.000),
        ("auto", "nrz",        "2.5 Mbps", 24.0, 8,  "lsb", False, None,        True,  -0.005),
    ]

    for idx, (unit_spec, mode, rate_str, nom_clks, bits, order, inv, crc_kind, use_gf, drift) in enumerate(configs):
        n_words = 3 if bits <= 12 else 3
        mask = (1 << bits) - 1
        # Ensure high edge density for NRZ (alternating bits / non-all-zero words)
        words = []
        for wi in range(n_words):
            if mode == "nrz":
                # Mix alternating bits (0x55/0xAA base) with random variation so NRZ DPLL sees edges & no premature EOF
                base = 0xA55A if (wi % 2 == 0) else 0x5AA5
                flip = rng.randint(0, 3) << (wi % 4)
                w = (base ^ flip) & mask
                # Ensure LSB/MSB starts with 1 after start bit or edge
                w |= 1
            else:
                w = rng.randint(1, mask)
                if wi == 0:
                    w |= 0x55 & mask
            words.append(w)

        unit_clause = "" if unit_spec == "auto" else f" [unit={unit_spec}]"
        exp_unit = 0 if unit_spec in ("0", "auto") else 1
        p_idx = 0 if exp_unit == 0 else 2
        n_idx = p_idx + 1

        gf_block = ""
        if use_gf:
            if mode == "manchester":
                gf_block = "    glitch_filter {\n        rx_p: maj3;\n        rx_n: maj3;\n    }\n"
            else:
                gf_block = "    glitch_filter {\n        rx_p: maj3;\n    }\n"

        crc_block = ""
        crc_kw = ""
        if crc_kind is not None:
            crc_block = f"    crc rx_crc = {crc_kind} on rx(rx_thr);\n"
            crc_kw = " crc"

        inv_kw = " inv" if inv else ""
        if mode == "manchester":
            dpll_block = (
                f"    dpll d_rx{unit_clause} {{\n"
                f"        pin_p = rx_p;\n"
                f"        pin_n = rx_n;\n"
                f"        rate = {rate_str};\n"
                f"        mode = manchester;\n"
                f"        diff = true;\n"
                f"        start = carrier;\n"
                f"        kp = 1;\n"
                f"        ki = 1;\n"
                f"        eof_thresh = 4;\n"
                f"    }}\n"
            )
            pins_block = f"        rx_p: uio[{p_idx}] input;\n        rx_n: uio[{n_idx}] input;\n"
            thr_body = (
                ("        crc_init;\n" if crc_kind else "")
                + f"        do {{\n"
                + f"            repeat {bits} {{\n"
                + f"                wait_dpll d_rx eof;\n"
                + f"                shift_in d_rx.bit{inv_kw}{crc_kw};\n"
                + f"            }}\n"
                + f"        }} while not_eof;\n"
                + f"        halt;\n"
            )
        else:
            # Single-ended NRZ with start=fall (idle HIGH -> falling start bit 0 -> exact N_words*bits data bits)
            dpll_block = (
                f"    dpll d_rx{unit_clause} {{\n"
                f"        pin_p = rx_p;\n"
                f"        rate = {rate_str};\n"
                f"        mode = nrz;\n"
                f"        diff = false;\n"
                f"        start = fall;\n"
                f"        kp = 1;\n"
                f"        ki = 0;\n"
                f"        eof_thresh = 10;\n"
                f"    }}\n"
            )
            pins_block = f"        rx_p: uio[{p_idx}] input;\n"
            # Consume 1 start bit (0), then exact n_words * bits data bits!
            thr_body = (
                ("        crc_init;\n" if crc_kind else "")
                + f"        wait_dpll d_rx;\n"
                + f"        repeat {n_words} {{\n"
                + f"            repeat {bits} {{\n"
                + f"                wait_dpll d_rx;\n"
                + f"                shift_in d_rx.bit{inv_kw}{crc_kw};\n"
                + f"            }}\n"
                + f"        }}\n"
                + f"        halt;\n"
            )

        src = (
            f"protocol V2B_DPLL_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"{pins_block}"
            f"    }}\n"
            f"{gf_block}"
            f"{dpll_block}"
            f"{crc_block}"
            f"    thread rx_thr [mode=rx, bits={bits}, order={order}, autopush, step_rate=20 MHz] {{\n"
            f"{thr_body}"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_b_{len(cases):02d}",
                family="V2-B",
                description=(
                    f"DPLL{exp_unit} {mode} {rate_str} {bits}b {order} inv={int(inv)} "
                    f"crc={crc_kind or 'none'} gf={int(use_gf)} drift={drift:+.1%}"
                ),
                source=src,
                kind="dpll_rtl",
                params={
                    "dual": False,
                    "unit": exp_unit,
                    "mode": mode,
                    "p_idx": p_idx,
                    "n_idx": n_idx,
                    "nom_clks": nom_clks,
                    "bits": bits,
                    "order": order,
                    "inv": inv,
                    "crc_kind": crc_kind,
                    "use_gf": use_gf,
                    "drift": drift,
                    "words": words,
                },
            )
        )

    # 19..20: Dual simultaneous DPLL0 + DPLL1 with different bit widths & rates!
    for idx in range(2):
        bits0 = 8 if idx == 0 else 16
        bits1 = 16 if idx == 0 else 8
        words0 = [rng.randint(1, (1 << bits0) - 1) | 0x15 for _ in range(3)]
        words1 = [rng.randint(1, (1 << bits1) - 1) | 0x2A for _ in range(3)]
        src = (
            f"protocol V2B_DUAL_DPLL_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        ap: uio[0] input; an: uio[1] input;\n"
            f"        bp: uio[2] input; bn: uio[3] input;\n"
            f"    }}\n"
            f"    dpll d0 [unit=0] {{\n"
            f"        pin_p = ap; pin_n = an; rate = 10 Mbps;\n"
            f"        mode = manchester; diff = true; start = carrier; kp = 1; ki = 1; eof_thresh = 4;\n"
            f"    }}\n"
            f"    dpll d1 [unit=1] {{\n"
            f"        pin_p = bp; pin_n = bn; rate = 5 Mbps;\n"
            f"        mode = manchester; diff = true; start = carrier; kp = 1; ki = 1; eof_thresh = 4;\n"
            f"    }}\n"
            f"    thread r0 [mode=rx, bits={bits0}, order=lsb, autopush, step_rate=20 MHz] {{\n"
            f"        do {{\n"
            f"            repeat {bits0} {{ wait_dpll d0 eof; shift_in d0.bit; }}\n"
            f"        }} while not_eof;\n"
            f"        halt;\n"
            f"    }}\n"
            f"    thread r1 [mode=rx, bits={bits1}, order=msb, autopush, step_rate=20 MHz] {{\n"
            f"        do {{\n"
            f"            repeat {bits1} {{ wait_dpll d1 eof; shift_in d1.bit; }}\n"
            f"        }} while not_eof;\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_b_{len(cases):02d}",
                family="V2-B",
                description=f"Dual simultaneous DPLL0(10Mbps,{bits0}b,lsb) + DPLL1(5Mbps,{bits1}b,msb)",
                source=src,
                kind="dpll_rtl",
                params={
                    "dual": True,
                    "bits0": bits0,
                    "bits1": bits1,
                    "order0": "lsb",
                    "order1": "msb",
                    "nom_clks0": 6.0,
                    "nom_clks1": 12.0,
                    "words0": words0,
                    "words1": words1,
                },
            )
        )

    assert len(cases) == 20
    return cases


# =============================================================================
# Family V2-C: Event Crossbar & Dual-Channel DMA (20 cases)
# =============================================================================
def _gen_family_v2_c(rng: random.Random) -> List[V2FuzzCase]:
    cases: List[V2FuzzCase] = []

    # 1..8: Dual-channel DMA bridges (BE & LA SRAM, immediate & xbar trigger, varying base/len/order/bits)
    for idx in range(8):
        sram_kind = "be" if idx % 2 == 0 else "la"
        trig_mode = "immediate" if idx < 4 else "xbar"
        length = rng.choice([2, 3, 4])
        base_tx = rng.choice([0x010, 0x040, 0x0A0, 0x100])
        base_rx = base_tx + 0x040
        bits = rng.choice([8, 16])
        order = rng.choice(["msb", "lsb"])
        mask = (1 << bits) - 1
        words = [rng.randint(1, mask) for _ in range(length)]

        act = "wake" if trig_mode == "immediate" else "wake_dma"
        src = (
            f"protocol V2C_DMA_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        tx_data: uio[0] push_pull init=0;\n"
            f"        tx_clk:  uio[1] push_pull init=0;\n"
            f"    }}\n"
            f"    event producer -> consumer action={act};\n"
            f"    dma tx_dma [ch=0] {{\n"
            f"        thread = producer; dir = sram_to_tx; sram = {sram_kind};\n"
            f"        base = 0x{base_tx:03X}; len = {length}; trigger = immediate;\n"
            f"    }}\n"
            f"    dma rx_dma [ch=1] {{\n"
            f"        thread = consumer; dir = rx_to_sram; sram = {sram_kind};\n"
            f"        base = 0x{base_rx:03X}; len = {length}; trigger = {trig_mode};\n"
            f"    }}\n"
            f"    thread producer [mode=tx, bits={bits}, order={order}, div=3] {{\n"
            f"        counter frames = {length - 1};\n"
            f"        emit_event;\n"
            f"        do {{\n"
            f"            pull_wait;\n"
            f"            repeat {bits} {{\n"
            f"                drive tx_clk=0;\n"
            f"                shift_out tx_data;\n"
            f"                drive tx_clk=1;\n"
            f"            }}\n"
            f"            drive tx_clk=0;\n"
            f"        }} while dec_nz(frames);\n"
            f"        halt;\n"
            f"    }}\n"
            f"    thread consumer [mode=rx, bits={bits}, order={order}, autopush, div=0] {{\n"
            f"        counter frames = {length - 1};\n"
            f"        wait_event;\n"
            f"        do {{\n"
            f"            repeat {bits} {{\n"
            f"                wait_rise tx_clk;\n"
            f"                shift_in tx_data;\n"
            f"            }}\n"
            f"        }} while dec_nz(frames);\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_c_{len(cases):02d}",
                family="V2-C",
                description=f"Dual DMA sram={sram_kind} trig={trig_mode} {length}x{bits}b {order}",
                source=src,
                kind="xbar_dma_rtl",
                params={
                    "subkind": "dma_bridge",
                    "sram": sram_kind,
                    "base_tx": base_tx,
                    "base_rx": base_rx,
                    "words": words,
                    "bits": bits,
                    "order": order,
                },
            )
        )

    # 9..12: Multi-thread wake chains (3-thread & 4-thread relay) + 1-to-2 fanout!
    for idx in range(4):
        n_thr = 3 if idx < 2 else 4
        if idx % 2 == 0:
            # Linear relay: T0 -> T1 -> T2 (-> T3), each pulses its own pin after waking!
            ev_lines = [f"    event t{i} -> t{i+1} action=wake;" for i in range(n_thr - 1)]
            pin_lines = [f"        p{i}: uio[{i}] push_pull init=0;" for i in range(n_thr)]
            thr_blocks = []
            for i in range(n_thr):
                wait_s = "        wait_event;\n" if i > 0 else ""
                emit_s = "        emit_event;\n" if i < n_thr - 1 else ""
                thr_blocks.append(
                    f"    thread t{i} [div=1] {{\n"
                    f"{wait_s}"
                    f"        drive p{i}=1;\n"
                    f"        delay 2 slots;\n"
                    f"{emit_s}"
                    f"        halt;\n"
                    f"    }}"
                )
            desc = f"{n_thr}-thread linear Ext2 wake relay T0->..->T{n_thr-1}"
        else:
            # Fan-out: T0 wakes ALL other threads simultaneously!
            ev_lines = [f"    event t0 -> t{i} action=wake;" for i in range(1, n_thr)]
            pin_lines = [f"        p{i}: uio[{i}] push_pull init=0;" for i in range(n_thr)]
            thr_blocks = [
                f"    thread t0 [div=1] {{\n"
                f"        drive p0=1;\n"
                f"        emit_event;\n"
                f"        halt;\n"
                f"    }}"
            ]
            for i in range(1, n_thr):
                thr_blocks.append(
                    f"    thread t{i} [div=1] {{\n"
                    f"        wait_event;\n"
                    f"        drive p{i}=1;\n"
                    f"        halt;\n"
                    f"    }}"
                )
            desc = f"{n_thr}-thread Ext2 wake fan-out T0 -> T1..T{n_thr-1}"

        src = (
            f"protocol V2C_RELAY_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n" + "\n".join(pin_lines) + "\n    }\n"
            + "\n".join(ev_lines) + "\n"
            + "\n".join(thr_blocks) + "\n}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_c_{len(cases):02d}",
                family="V2-C",
                description=desc,
                source=src,
                kind="xbar_dma_rtl",
                params={"subkind": "wake_relay", "n_threads": n_thr, "start_mask": (1 << n_thr) - 1},
            )
        )

    # 13..16: Ext2 action=start (T0 hardware-starts stopped T1) & action=trap (T0 traps running T1)
    for idx in range(2):
        src_start = (
            f"protocol V2C_START_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{ p0: uio[0] push_pull init=0; p1: uio[1] push_pull init=0; }}\n"
            f"    event t0 -> t1 action=start;\n"
            f"    thread t0 [div=1] {{\n"
            f"        drive p0=1;\n"
            f"        delay {idx + 2} slots;\n"
            f"        emit_event;\n"
            f"        halt;\n"
            f"    }}\n"
            f"    thread t1 [div=1] {{\n"
            f"        drive p1=1;\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_c_{len(cases):02d}",
                family="V2-C",
                description=f"Ext2 action=start: T0 starts stopped T1 via hardware crossbar",
                source=src_start,
                kind="xbar_dma_rtl",
                params={"subkind": "action_start", "start_mask": 0x1},
            )
        )

    for idx in range(2):
        # Ext2 action=trap: T1 runs in loop, T0 emits event -> T1 jumps to trap_pc and drives p1=1 + halt!
        src_trap = (
            f"protocol V2C_TRAP_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{ p0: uio[0] push_pull init=0; p1: uio[1] push_pull init=0; dummy: uio[2] input; }}\n"
            f"    trigger unused_t = dummy sustain 1;\n"
            f"    event t0 -> t1 action=trap;\n"
            f"    thread t0 [div=2] {{\n"
            f"        drive p0=1;\n"
            f"        delay {idx + 3} slots;\n"
            f"        emit_event;\n"
            f"        halt;\n"
            f"    }}\n"
            f"    thread t1 [div=1, on_trap=unused_t -> on_evt] {{\n"
            f"        loop {{\n"
            f"            drive p1=0;\n"
            f"        }}\n"
            f"        trap on_evt {{\n"
            f"            drive p1=1;\n"
            f"            irq;\n"
            f"            halt;\n"
            f"        }}\n"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_c_{len(cases):02d}",
                family="V2-C",
                description=f"Ext2 action=trap: T0 traps T1 into trap handler via crossbar",
                source=src_trap,
                kind="xbar_dma_rtl",
                params={"subkind": "action_trap", "start_mask": 0x3},
            )
        )

    # 17..20: `push; wait_event;` handshake sequencing (directly stresses BUG-9A-04!)
    for idx in range(4):
        bit_val = idx & 1
        exp_word = 0xFF if bit_val else 0x00
        # T0 shifts 8 bits, executes `push;` then `wait_event;`.
        # T1 delays, then drives ack / emits event — and host/DMA expects T0's pushed word BEFORE T0 un-stalls!
        # Even sharper: T0 does `push; wait_event;` with NO T1 emit_event until host checks RX FIFO!
        # Wait: let's test BOTH: T0 pushes word, waits for T1 event (T1 doesn't emit until after delay), AND
        # we check `rx=PUSH` is NOT packed into `wait_evt` AND RX FIFO receives the word BEFORE T1 wakes T0!
        src_pw = (
            f"protocol V2C_PUSH_WAITEVT_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{ din: uio[0] input; done: uio[1] push_pull init=0; }}\n"
            f"    event t1 -> t0 action=wake;\n"
            f"    thread t0 [mode=rx, bits=8, order=msb, div=0] {{\n"
            f"        repeat 8 {{ shift_in din; }}\n"
            f"        push;\n"
            f"        wait_event;\n"
            f"        drive done=1;\n"
            f"        halt;\n"
            f"    }}\n"
            f"    thread t1 [div=2] {{\n"
            f"        delay 10 slots;\n"
            f"        emit_event;\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_c_{len(cases):02d}",
                family="V2-C",
                description=f"push; wait_event; commit ordering check (din={bit_val}, exp=0x{exp_word:02X})",
                source=src_pw,
                kind="xbar_dma_rtl",
                static_uio={0: bit_val},
                params={"subkind": "push_wait_event", "exp_word": exp_word, "start_mask": 0x1},
            )
        )

    assert len(cases) == 20
    return cases


# =============================================================================
# Family V2-D: Glitch Filter, Pair Compare, Auto-Fuzzer (20 cases)
# =============================================================================
def _gen_family_v2_d(rng: random.Random) -> List[V2FuzzCase]:
    cases: List[V2FuzzCase] = []

    # 1..7: Ext1 Glitch Filter (randomized maj3, deglitch(2..7), bypass on uio[0..7] & ui[0..4])
    gf_specs = [
        ("uio", 0, "maj3",                 False, True,  False, 2, 1),
        ("uio", 1, "deglitch(2)",          False, False, True,  2, 1),
        ("uio", 2, "deglitch(3)",          False, False, True,  3, 2),
        ("uio", 3, "maj3, deglitch(4)",    False, True,  True,  4, 2),
        ("uio", 5, "deglitch(5)",          False, False, True,  5, 3),
        ("uio", 7, "maj3, deglitch(7)",    False, True,  True,  7, 3),
        ("ui",  2, "maj3, deglitch(3)",    False, True,  True,  3, 1),
    ]
    for idx, (bank, pin_idx, mode_str, is_byp, is_maj3, is_degl, thresh, spike_w) in enumerate(gf_specs):
        other_pin_idx = (pin_idx + 1) % 5 if bank == "ui" else (pin_idx + 1) % 8
        src = (
            f"protocol V2D_GF_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        sig: {bank}[{pin_idx}] input;\n"
            f"        raw: {bank}[{other_pin_idx}] input;\n"
            f"    }}\n"
            f"    glitch_filter {{\n"
            f"        sig: {mode_str};\n"
            f"        raw: bypass;\n"
            f"    }}\n"
            f"    thread rx [mode=rx, bits=8, order=msb, div=1] {{\n"
            f"        repeat 8 {{ shift_in sig; delay 2 slots; }}\n"
            f"        push;\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        abs_idx = pin_idx if bank == "uio" else (8 + pin_idx)
        cases.append(
            V2FuzzCase(
                case_id=f"v2_d_{len(cases):02d}",
                family="V2-D",
                description=f"Ext1 glitch_filter {bank}[{pin_idx}]: {mode_str} rejects {spike_w}-clk spikes",
                source=src,
                kind="glitch_rtl",
                params={
                    "bank": bank,
                    "pin_idx": pin_idx,
                    "abs_idx": abs_idx,
                    "is_maj3": is_maj3,
                    "is_degl": is_degl,
                    "thresh": thresh,
                    "spike_w": spike_w,
                },
            )
        )

    # 8..13: braavos_pair Lockstep Comparator (equal pass & single-bit fault across windows/units)
    pair_specs = [
        (48,  "cycles", 6.0, +0.010, -0.010, False),
        (96,  "cycles", 6.0, +0.010, -0.010, True),
        (120, "cycles", 12.0, +0.008, -0.008, False),
        (120, "cycles", 12.0, +0.008, -0.008, True),
        (1600, "ns",    6.0, +0.005, -0.005, False),
        (2000, "ns",    6.0, +0.005, -0.005, True),
    ]
    for idx, (win_val, win_unit, nom_clks, dr_a, dr_b, inject_err) in enumerate(pair_specs):
        words_a = [rng.randint(0x1000, 0xFFFE) for _ in range(4)]
        words_b = list(words_a)
        err_pos = rng.randint(1, 3)
        if inject_err:
            words_b[err_pos] ^= (1 << rng.randint(0, 15))
        rate_str = "10 Mbps" if nom_clks == 6.0 else "5 Mbps"
        exp_win = win_val if win_unit == "cycles" else int(round(win_val * 60.0 / 1000.0))
        src = (
            f"protocol V2D_PAIR_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        ap: uio[0] input; an: uio[1] input;\n"
            f"        bp: uio[2] input; bn: uio[3] input;\n"
            f"    }}\n"
            f"    dpll da [unit=0] {{\n"
            f"        pin_p = ap; pin_n = an; rate = {rate_str};\n"
            f"        mode = manchester; diff = true; start = carrier; kp = 1; ki = 1; eof_thresh = 4;\n"
            f"    }}\n"
            f"    dpll db [unit=1] {{\n"
            f"        pin_p = bp; pin_n = bn; rate = {rate_str};\n"
            f"        mode = manchester; diff = true; start = carrier; kp = 1; ki = 1; eof_thresh = 4;\n"
            f"    }}\n"
            f"    pair_compare {{\n"
            f"        enable = true;\n"
            f"        window = {win_val} {win_unit};\n"
            f"        threads = (ra, rb);\n"
            f"    }}\n"
            f"    thread ra [mode=rx, bits=16, order=lsb, autopush, step_rate=20 MHz] {{\n"
            f"        do {{ repeat 16 {{ wait_dpll da eof; shift_in da.bit; }} }} while not_eof;\n"
            f"        halt;\n"
            f"    }}\n"
            f"    thread rb [mode=rx, bits=16, order=lsb, autopush, step_rate=20 MHz] {{\n"
            f"        do {{ repeat 16 {{ wait_dpll db eof; shift_in db.bit; }} }} while not_eof;\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_d_{len(cases):02d}",
                family="V2-D",
                description=f"braavos_pair win={win_val}{win_unit} {rate_str} {'MISMATCH' if inject_err else 'EQUAL'}",
                source=src,
                kind="pair_rtl",
                params={
                    "exp_win": exp_win,
                    "nom_clks": nom_clks,
                    "dr_a": dr_a,
                    "dr_b": dr_b,
                    "words_a": words_a,
                    "words_b": words_b,
                    "inject_err": inject_err,
                    "err_pos": err_pos,
                },
            )
        )

    # 14..20: Ext3 Auto-Fuzzer across all 6 modes + CLC/TCAM triggers + exact CSR ordering + live RTL!
    fuzz_specs = [
        # (mode, holder_val, delay_clks, width_clks, holdoff, max_shots, use_tcam, match_all)
        ("bitflip",       0, 4,  6, 0, 1, False, False),
        ("stuck1",        0, 2,  8, 0, 1, False, False),
        ("stuck0",        1, 3,  5, 0, 1, False, False),
        ("force_z",       1, 2,  7, 0, 1, False, False),
        ("clk_stretch",   0, 2,  6, 2, 1, True,  False),
        ("pulse_shorten", 1, 2,  5, 3, 1, True,  True),
        ("bitflip",       1, 5,  4, 2, 1, True,  False),
    ]
    for idx, (fmode, hval, dly_c, wid_c, hold_c, shots, use_tcam, match_all) in enumerate(fuzz_specs):
        tcam_decl = "    reflex r_go on (trig=1) state 0 -> next_state 1;\n" if use_tcam else ""
        trig_list = "rise_go, r_go" if use_tcam else "rise_go"
        match_kw = "all" if match_all else "any"
        src = (
            f"protocol V2D_FUZZ_{idx:02d} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        victim: uio[0] push_pull init={hval};\n"
            f"        trig:   uio[1] input;\n"
            f"    }}\n"
            f"    trigger rise_go = trig & !prev(trig) sustain 1;\n"
            f"{tcam_decl}"
            f"    auto_fuzzer {{\n"
            f"        triggers = {trig_list};\n"
            f"        match = {match_kw};\n"
            f"        pins = victim;\n"
            f"        mode = {fmode};\n"
            f"        delay = {dly_c} cycles;\n"
            f"        width = {wid_c} cycles;\n"
            f"        holdoff = {hold_c} cycles;\n"
            f"        max_shots = {shots};\n"
            f"        la_trigger = on_fault;\n"
            f"        arm = true;\n"
            f"    }}\n"
            f"    thread holder {{\n"
            f"        loop {{\n"
            f"            drive victim={hval};\n"
            f"        }}\n"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_d_{len(cases):02d}",
                family="V2-D",
                description=f"Ext3 auto_fuzzer mode={fmode} dly={dly_c} wid={wid_c} tcam={int(use_tcam)} match={match_kw}",
                source=src,
                kind="fuzzer_rtl",
                params={
                    "mode": fmode,
                    "holder_val": hval,
                    "delay": dly_c,
                    "width": wid_c,
                    "holdoff": hold_c,
                    "max_shots": shots,
                    "use_tcam": use_tcam,
                    "match_all": match_all,
                },
            )
        )

    assert len(cases) == 20
    return cases


# =============================================================================
# Family V2-E: Branch-and-Bound Arbitrary L<=8 Asymmetric TDM Wheels (24 cases)
# =============================================================================
def _gen_family_v2_e(rng: random.Random) -> List[V2FuzzCase]:
    cases: List[V2FuzzCase] = []
    # Curated + randomized multi-thread feasible profiles hitting L=5, 6, 7, 8 including Pareto tradeoffs!
    profiles: List[Tuple[str, int, List[Tuple[Optional[str], Optional[int], Optional[str]]], Optional[int]]] = [
        # (label, expected_L_min, [(min_share_str, max_gap, at_rate_str), ...], exact_L_or_None)
        ("L5_40_40_20",          5, [("2/5", 3, None), ("2/5", 3, None), ("1/5", 5, None)], 5),
        ("L5_60_40_turbo",       5, [("60%", 2, None), ("40%", 3, None)], 5),
        ("L5_40_20_20_20",       5, [("2/5", 3, None), ("1/5", 5, None), ("1/5", 5, None), ("1/5", 5, None)], 5),
        ("L5_20_40_40",          5, [("20%", 5, None), ("40%", 3, None), ("40%", 3, None)], 5),
        ("L6_pareto_3_2_1_g2",   6, [("3/6", 2, None), ("2/6", 4, None), ("1/6", 6, None)], 6),
        ("L6_pareto_3_2_1_g33",  6, [("3/6", 3, None), ("2/6", 3, None), ("1/6", 6, None)], 6),
        ("L6_pareto_1_2_3_g2",   6, [("1/6", 6, None), ("2/6", 4, None), ("3/6", 2, None)], 6),
        ("L6_33_33_17_17",       6, [("2/6", 3, None), ("2/6", 3, None), ("1/6", 6, None), ("1/6", 6, None)], 6),
        ("L6_50_17_17_17",       6, [("3/6", 2, None), ("1/6", 6, None), ("1/6", 6, None), ("1/6", 6, None)], 6),
        ("L6_rate_10M_10M_5M",   6, [("2/6", 3, "15 MHz"), ("2/6", 3, "15 MHz"), ("1/6", 6, "5 MHz"), ("1/6", 6, "5 MHz")], 6),
        ("L7_3_2_2",             7, [("3/7", 3, None), ("2/7", 4, None), ("2/7", 4, None)], 7),
        ("L7_3_2_1_1",           7, [("3/7", 3, None), ("2/7", 4, None), ("1/7", 7, None), ("1/7", 7, None)], 7),
        ("L7_2_2_2_1",           7, [("2/7", 4, None), ("2/7", 4, None), ("2/7", 4, None), ("1/7", 7, None)], 7),
        ("L7_4_2_1_turbo",       7, [("4/7", 2, None), ("2/7", 4, None), ("1/7", 7, None)], 7),
        ("L7_5_2_turbo",         7, [("5/7", 2, None), ("2/7", 4, None)], 7),
        ("L8_50_25_125_125",     8, [("50%", 2, "30 MHz"), ("25%", 4, "15 MHz"), ("12.5%", 8, "7.5 MHz"), ("12.5%", 8, "7.5 MHz")], 8),
        ("L8_375_375_25",        8, [("3/8", 3, None), ("3/8", 3, None), ("2/8", 4, None)], 8),
        ("L8_pareto_3_2_2_1_g3", 8, [("3/8", 3, None), ("2/8", 5, None), ("2/8", 5, None), ("1/8", 8, None)], 8),
        ("L8_pareto_1_2_2_3_g3", 8, [("1/8", 8, None), ("2/8", 5, None), ("2/8", 5, None), ("3/8", 3, None)], 8),
        ("L8_pareto_4_3_1_g2",   8, [("4/8", 2, None), ("3/8", 4, None), ("1/8", 8, None)], 8),
        ("L8_pareto_4_3_1_g33",  8, [("4/8", 3, None), ("3/8", 3, None), ("1/8", 8, None)], 8),
        ("L8_5_2_1_turbo",       8, [("5/8", 2, None), ("2/8", 4, None), ("1/8", 8, None)], 8),
        ("L8_5_1_1_1_turbo",     8, [("5/8", 2, None), ("1/8", 8, None), ("1/8", 8, None), ("1/8", 8, None)], 8),
        ("L8_rate_only_4thr",    8, [(None, None, "30 MHz"), (None, None, "15 MHz"), (None, None, "7.5 MHz"), (None, None, "7.5 MHz")], 8),
    ]

    for idx, (label, min_L, thr_specs, exact_L) in enumerate(profiles):
        n_thr = len(thr_specs)
        # Distinct 8-bit patterns with MSB=1 so first rising edge aligns cleanly on every thread!
        patterns = [0x80 | rng.randint(1, 0x7E) | 0x01 for _ in range(n_thr)]
        pin_lines = [f"        p{i}: uio[{i}] push_pull init=0;" for i in range(n_thr)]
        thr_blocks = []
        min_shares_map: Dict[int, float] = {}
        max_gaps_map: Dict[int, int] = {}

        for tid, (mshare, mgap, rate_s) in enumerate(thr_specs):
            opts = ["mode=tx", "bits=8", "order=msb"]
            if rate_s is None:
                opts.append("div=0")
            if mshare is not None:
                opts.append(f"min_share={mshare}")
                if mshare.endswith("%"):
                    min_shares_map[tid] = float(mshare[:-1]) / 100.0
                elif "/" in mshare:
                    a, b = mshare.split("/")
                    min_shares_map[tid] = float(a) / float(b)
            if mgap is not None:
                opts.append(f"max_gap={mgap}")
                max_gaps_map[tid] = mgap

            if rate_s is not None:
                inner = f"            at_rate {rate_s} {{ shift_out p{tid}; }}\n"
            else:
                inner = f"            shift_out p{tid};\n"

            thr_blocks.append(
                f"    thread t{tid} [{', '.join(opts)}] {{\n"
                f"        pull;\n"
                f"        repeat 8 {{\n"
                f"{inner}"
                f"        }}\n"
                f"        drive p{tid}=0;\n"
                f"        halt;\n"
                f"    }}"
            )

        src = (
            f"protocol V2E_WHEEL_{idx:02d}_{label} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n" + "\n".join(pin_lines) + "\n    }\n"
            + "\n".join(thr_blocks) + "\n}\n"
        )
        cases.append(
            V2FuzzCase(
                case_id=f"v2_e_{len(cases):02d}",
                family="V2-E",
                description=f"Asymmetric TDM wheel {label} ({n_thr} threads, L={exact_L})",
                source=src,
                kind="wheel_rtl",
                tx_fifos={tid: [patterns[tid]] for tid in range(n_thr)},
                params={
                    "label": label,
                    "n_threads": n_thr,
                    "patterns": patterns,
                    "min_shares": min_shares_map,
                    "max_gaps": max_gaps_map,
                    "exact_L": exact_L,
                },
            )
        )

    assert len(cases) == 24
    return cases


def generate_v2_valid_suite(seed: int = 20260901) -> List[V2FuzzCase]:
    rng = random.Random(seed)
    suite: List[V2FuzzCase] = []
    suite.extend(_gen_family_v2_a(rng))
    suite.extend(_gen_family_v2_b(rng))
    suite.extend(_gen_family_v2_c(rng))
    suite.extend(_gen_family_v2_d(rng))
    suite.extend(_gen_family_v2_e(rng))
    return suite


# =============================================================================
# Negative Compiler v2 Suite (40 targeted negative cases)
# =============================================================================
def generate_v2_negative_suite() -> List[V2NegativeCase]:
    neg: List[V2NegativeCase] = []

    def add(cid: str, cat: str, desc: str, src: str, errs: Tuple[type, ...], substr: Optional[str] = None, wov: Optional[List[int]] = None):
        neg.append(V2NegativeCase(cid, cat, desc, src, errs, substr, wov))

    # --- 1. Infeasible TDM wheels (14 cases) ---
    add("v2_neg_00", "tdm_wheel", "sum(min_share) = 1.1 > 1.0",
        "protocol N00 { clock 60 MHz; thread t0 [min_share=50%] { halt; } thread t1 [min_share=40%] { halt; } thread t2 [min_share=20%] { halt; } }",
        (TimingError,), "sum of minimum slot shares")
    add("v2_neg_01", "tdm_wheel", "sum(1/d_max) = 4/3 > 1.0 on 4 threads",
        "protocol N01 { clock 60 MHz; thread t0 [max_gap=3] { halt; } thread t1 [max_gap=3] { halt; } thread t2 [max_gap=3] { halt; } thread t3 [max_gap=3] { halt; } }",
        (TimingError,), "sum(1/d_max)")
    add("v2_neg_02", "tdm_wheel", "sum(1/d_max) = 1/2 + 1/3 + 1/4 + 1/4 = 1.33 > 1.0",
        "protocol N02 { clock 60 MHz; thread t0 [max_gap=2] { halt; } thread t1 [max_gap=3] { halt; } thread t2 [max_gap=4] { halt; } thread t3 [max_gap=4] { halt; } }",
        (TimingError,), "sum(1/d_max)")
    add("v2_neg_03", "tdm_wheel", "L<=8 combinatorially impossible (3/7 + 3/7 + 1/5 = 1.057 > 1)",
        "protocol N03 { clock 60 MHz; thread t0 [min_share=3/7] { halt; } thread t1 [min_share=3/7] { halt; } thread t2 [min_share=1/5] { halt; } }",
        (TimingError,))
    add("v2_neg_04", "tdm_wheel", "L<=8 impossible with sum(1/d_max) <= 1: max_gap=(2,3,7,7) needs L>8",
        "protocol N04 { clock 60 MHz; thread t0 [max_gap=2] { halt; } thread t1 [max_gap=3] { halt; } thread t2 [max_gap=7] { halt; } thread t3 [max_gap=7] { halt; } }",
        (TimingError,))
    add("v2_neg_05", "tdm_wheel", "L<=8 impossible shares: (0.45, 0.45, 0.10) needs L>=10",
        "protocol N05 { clock 60 MHz; thread t0 [min_share=45%] { halt; } thread t1 [min_share=45%] { halt; } thread t2 [min_share=10%] { halt; } }",
        (TimingError,))
    add("v2_neg_06", "tdm_wheel", "L<=8 impossible max_gap=1 alongside 2nd thread",
        "protocol N06 { clock 60 MHz; thread t0 [max_gap=1] { halt; } thread t1 [max_gap=8] { halt; } }",
        (TimingError,))
    add("v2_neg_07", "tdm_wheel", "max_gap=0 invalid",
        "protocol N07 { clock 60 MHz; thread t0 [max_gap=0] { halt; } }",
        (TimingError, ResourceError, SemanticError, ParseError))
    add("v2_neg_08", "tdm_wheel", "wheel override length 9 > 8",
        "protocol N08 { clock 60 MHz; wheel = [0,1,0,1,0,1,0,1,0]; thread t0 { halt; } thread t1 { halt; } }",
        (ParseError, ResourceError))
    add("v2_neg_09", "tdm_wheel", "wheel override violates explicit min_share",
        "protocol N09 { clock 60 MHz; wheel = [0,1,2,3]; thread t0 [min_share=50%] { halt; } thread t1 { halt; } thread t2 { halt; } thread t3 { halt; } }",
        (TimingError,), "min_share")
    add("v2_neg_10", "tdm_wheel", "wheel override violates explicit max_gap",
        "protocol N10 { clock 60 MHz; wheel = [0,1,2,3]; thread t0 [max_gap=2] { halt; } thread t1 { halt; } thread t2 { halt; } thread t3 { halt; } }",
        (TimingError,), "max_gap")
    add("v2_neg_11", "tdm_wheel", "wheel override omits active thread 2",
        "protocol N11 { clock 60 MHz; wheel = [0,1,0,1]; thread t0 { halt; } thread t1 { halt; } thread t2 { halt; } }",
        (ResourceError,))
    add("v2_neg_12", "tdm_wheel", "L=6 Pareto conflict: (3/6, 2/6, 1/6) cannot satisfy max_gap=(2, 3, 6) simultaneously",
        "protocol N12 { clock 60 MHz; thread t0 [min_share=3/6, max_gap=2] { halt; } thread t1 [min_share=2/6, max_gap=3] { halt; } thread t2 [min_share=1/6] { halt; } }",
        (TimingError,))
    add("v2_neg_13", "tdm_wheel", "at_rate 25 MHz infeasible on L=5 wheel [0,1,0,1,2] (d_max=3 -> 20 MHz)",
        "protocol N13 { clock 60 MHz; pins { a: uio[0] push_pull; b: uio[1] push_pull; c: uio[2] push_pull; } "
        "thread t0 [div=0] { at_rate 25 MHz { drive a=1; } halt; } thread t1 { halt; } thread t2 { halt; } }",
        (TimingError,), wov=[0, 1, 0, 1, 2])

    # --- 2. User Counters & Dynamic Repeat Errors (10 cases) ---
    add("v2_neg_14", "counter", "3 counters in one thread exceeds X/Y limit",
        "protocol N14 { clock 60 MHz; thread t0 { counter a=1; counter b=2; counter c=3; halt; } }",
        (ResourceError,), "2 hardware counter")
    add("v2_neg_15", "counter", "duplicate counter name in thread",
        "protocol N15 { clock 60 MHz; thread t0 { counter a=1; counter a=2; halt; } }",
        (SemanticError,), "duplicate counter")
    add("v2_neg_16", "counter", "undefined counter in set",
        "protocol N16 { clock 60 MHz; thread t0 { set ghost = 5; halt; } }",
        (SemanticError,), "undefined counter")
    add("v2_neg_17", "counter", "undefined counter in dec_nz",
        "protocol N17 { clock 60 MHz; pins { a: uio[0] push_pull; } thread t0 { do { drive a=1; } while dec_nz(ghost); halt; } }",
        (SemanticError,), "undefined counter")
    add("v2_neg_18", "counter", "dynamic repeat on counter pinned to [Y]",
        "protocol N18 { clock 60 MHz; pins { a: uio[0] push_pull; } thread t0 { counter n [Y] = 3; repeat n { drive a=1; } halt; } }",
        (ResourceError,), "register X")
    add("v2_neg_19", "counter", "two counters both pinned to [X]",
        "protocol N19 { clock 60 MHz; thread t0 { counter a [X] = 1; counter b [X] = 2; halt; } }",
        (ResourceError,), "assigned to multiple")
    add("v2_neg_20", "counter", "dynamic repeat with branch inside body (>branch-free FLOW_RPT limit)",
        "protocol N20 { clock 60 MHz; pins { a: uio[0] push_pull; i0: uio[1] input; } "
        "thread t0 { counter n = 3; repeat n { if pin_high i0 { drive a=1; } else { drive a=0; } } halt; } }",
        (ResourceError,), "branch-free")
    add("v2_neg_21", "counter", "dynamic repeat with >8 bundles",
        "protocol N21 { clock 60 MHz; pins { a: uio[0] push_pull; } "
        "thread t0 { counter n = 2; repeat n { drive a=1; drive a=0; drive a=1; drive a=0; drive a=1; drive a=0; drive a=1; drive a=0; drive a=1; } halt; } }",
        (ResourceError,), "1..8")
    add("v2_neg_22", "counter", "2 user counters + repeat 200 exhausts X/Y",
        "protocol N22 { clock 60 MHz; pins { a: uio[0] push_pull; } "
        "thread t0 { counter a = 3; counter b = 2; repeat 200 { drive a=1; drive a=0; } halt; } }",
        (ResourceError,), "counter registers")
    add("v2_neg_23", "counter", "2 user counters + long div=0 delay (>24 slots) must raise ResourceError (BUG-9A-03!)",
        "protocol N23 { clock 60 MHz; pins { p: uio[0] push_pull; } "
        "thread t0 [div=0] { counter a = 3; counter b = 2; delay 30 slots; do { drive p=1; } while dec_nz(a); do { drive p=0; } while dec_nz(b); halt; } }",
        (ResourceError,))

    # --- 3. DPLL / Ext1 / Ext2 / Ext3 / Pair Negative Cases (16 cases) ---
    add("v2_neg_24", "dpll", ">2 DPLLs exceeds hardware limit",
        "protocol N24 { clock 60 MHz; pins { a: uio[0] input; } dpll d0 { pin_p = a; rate = 1 Mbps; } dpll d1 { pin_p = a; rate = 1 Mbps; } dpll d2 { pin_p = a; rate = 1 Mbps; } thread t0 { halt; } }",
        (ResourceError,), "limit of 2")
    add("v2_neg_25", "dpll", "duplicate DPLL unit=0",
        "protocol N25 { clock 60 MHz; pins { a: uio[0] input; } dpll d0 [unit=0] { pin_p = a; rate = 1 Mbps; } dpll d1 [unit=0] { pin_p = a; rate = 1 Mbps; } thread t0 { halt; } }",
        (ResourceError,), "assigned more than once")
    add("v2_neg_26", "dpll", "DPLL missing rate and step without protocol bitrate",
        "protocol N26 { clock 60 MHz; pins { a: uio[0] input; } dpll d0 { pin_p = a; } thread t0 { halt; } }",
        (SemanticError,), "requires rate or step")
    add("v2_neg_27", "dpll", "DPLL step=0 out of [1, 65535]",
        "protocol N27 { clock 60 MHz; pins { a: uio[0] input; } dpll d0 { pin_p = a; step = 0; } thread t0 { halt; } }",
        (ResourceError,), "step")
    add("v2_neg_28", "dpll", "driving virtual DPLL pin -> PinSafetyError",
        "protocol N28 { clock 60 MHz; pins { a: uio[0] input; } dpll d0 { pin_p = a; rate = 1 Mbps; } thread t0 { drive d0.bit=1; halt; } }",
        (PinSafetyError,))
    add("v2_neg_29", "dpll", "wait_dpll referencing undefined DPLL channel",
        "protocol N29 { clock 60 MHz; thread t0 { wait_dpll ghost; halt; } }",
        (SemanticError,), "undefined DPLL")
    add("v2_neg_30", "glitch_filter", "glitch_filter on uo output pin",
        "protocol N30 { clock 60 MHz; pins { o: uo[0] push_pull; } glitch_filter { o: maj3; } thread t0 { halt; } }",
        (ResourceError,))
    add("v2_neg_31", "glitch_filter", "glitch_filter combining bypass and maj3",
        "protocol N31 { clock 60 MHz; pins { a: uio[0] input; } glitch_filter { a: bypass, maj3; } thread t0 { halt; } }",
        (SemanticError,), "bypass")
    add("v2_neg_32", "glitch_filter", "glitch_filter deglitch(8) out of [2, 7]",
        "protocol N32 { clock 60 MHz; pins { a: uio[0] input; } glitch_filter { a: deglitch(8); } thread t0 { halt; } }",
        (ResourceError,), "out of range")
    add("v2_neg_33", "xbar_dma", "conflicting Ext2 event actions for same destination thread",
        "protocol N33 { clock 60 MHz; event t0 -> t2 action=wake; event t1 -> t2 action=trap; thread t0 { emit_event; halt; } thread t1 { emit_event; halt; } thread t2 { wait_event; halt; } }",
        (SemanticError,), "conflicting")
    add("v2_neg_34", "xbar_dma", ">2 DMA channels exceeds hardware limit",
        "protocol N34 { clock 60 MHz; dma d0 { thread = t0; dir = sram_to_tx; base = 0; len = 4; } dma d1 { thread = t0; dir = rx_to_sram; base = 8; len = 4; } dma d2 { thread = t0; dir = rx_to_sram; base = 16; len = 4; } thread t0 { halt; } }",
        (ResourceError,), "limit of 2")
    add("v2_neg_35", "xbar_dma", "DMA base=512 out of 9-bit SRAM range",
        "protocol N35 { clock 60 MHz; dma d0 { thread = t0; dir = sram_to_tx; base = 512; len = 4; } thread t0 { halt; } }",
        (ResourceError,), "base")
    add("v2_neg_36", "xbar_dma", "DMA len=0 out of [1, 512]",
        "protocol N36 { clock 60 MHz; dma d0 { thread = t0; dir = sram_to_tx; base = 0; len = 0; } thread t0 { halt; } }",
        (ResourceError,), "len")
    add("v2_neg_37", "pair_compare", "pair_compare threads=(t1, t2) not T0/T1",
        "protocol N37 { clock 60 MHz; pair_compare { enable = true; window = 16; threads = (t1, t2); } thread t0 { halt; } thread t1 { halt; } thread t2 { halt; } }",
        (ResourceError,), "thread 0 and thread 1")
    add("v2_neg_38", "auto_fuzzer", "auto_fuzzer pin on ui[0] (must be uio[0..7])",
        "protocol N38 { clock 60 MHz; pins { a: ui[0] input; t: uio[1] input; } trigger tr = t sustain 1; "
        "auto_fuzzer { triggers = tr; pins = a; mode = bitflip; } thread t0 { halt; } }",
        (ResourceError,), "uio[0..7]")
    add("v2_neg_39", "auto_fuzzer", "auto_fuzzer width=0 out of [1, 255]",
        "protocol N39 { clock 60 MHz; pins { v: uio[0] push_pull; t: uio[1] input; } trigger tr = t sustain 1; "
        "auto_fuzzer { triggers = tr; pins = v; mode = bitflip; width = 0 cycles; } thread t0 { halt; } }",
        (ResourceError,), "width")

    assert len(neg) == 40
    return neg


def run_v2_negative_suite() -> Dict[str, Any]:
    cases = generate_v2_negative_suite()
    passed = 0
    failures: List[Dict[str, Any]] = []
    for nc in cases:
        try:
            compile_protocol(nc.source, filename=f"{nc.case_id}.bproto", wheel_override=nc.wheel_override)
            failures.append({
                "case_id": nc.case_id,
                "category": nc.category,
                "description": nc.description,
                "reason": f"unexpectedly compiled cleanly (expected {[e.__name__ for e in nc.expected_errors]})",
            })
        except nc.expected_errors as exc:
            if nc.expected_substr and nc.expected_substr not in str(exc):
                failures.append({
                    "case_id": nc.case_id,
                    "category": nc.category,
                    "description": nc.description,
                    "reason": f"raised {type(exc).__name__} but missing {nc.expected_substr!r}: {exc}",
                })
            else:
                passed += 1
        except Exception as exc:
            failures.append({
                "case_id": nc.case_id,
                "category": nc.category,
                "description": nc.description,
                "reason": f"unexpected {type(exc).__name__}: {exc}",
            })
    return {
        "total": len(cases),
        "passed": passed,
        "failed": len(failures),
        "failures": failures,
    }


# =============================================================================
# Static Oracle Checks (CSR Ordering, Fusion, TDM Wheel Optimality)
# =============================================================================
def verify_static_v2_invariants(fc: V2FuzzCase, cp: CompiledProtocol) -> None:
    """Verify Compiler v2 structural, CSR ordering, DPLL fusion, DCE, and TDM wheel invariants."""
    ext_order = [off for off, _ in cp.ext_csr_writes]
    ext_map = dict(cp.ext_csr_writes)

    if fc.case_id in ("v2_a_24", "v2_a_25"):
        # BUG-9A-05: Stage 3 DCE must delete unreachable dead FLOW_RPT header AND body after final halt!
        dis = cp.threads[0].disassembly
        assert "halt" in dis[-1], f"Leaked dead code after final halt (BUG-9A-05): {dis}"

    if fc.kind == "dpll_rtl":
        assert len(cp.dplls) >= 1, "missing compiled DPLL"
        for dp in cp.dplls:
            base = D.DPLL_BASE + dp["unit"] * D.DPLL_STRIDE
            assert ext_order.index(base + 1) < ext_order.index(base + 0), "DPLL STEP must precede CTRL"
            assert ext_order.index(base + 2) < ext_order.index(base + 0), "DPLL PINS must precede CTRL"
        # Verify wait_dpll + shift_in auto-fusion in disassembly!
        for tid, tb in cp.threads.items():
            assert any("wait_dpll" in ln and "rx=SAMP_L0" in ln for ln in tb.disassembly), (
                f"T{tid}: wait_dpll + shift_in did NOT auto-fuse: {tb.disassembly}"
            )

    elif fc.kind == "xbar_dma_rtl":
        assert cp.xbar_events is not None, "missing Ext2 event crossbar"
        assert ext_order.index(D.EXT2_XBAR_ROUTE) < ext_order.index(D.EXT2_XBAR_CTRL)
        for dm in cp.dmas:
            if dm["channel"] == 0:
                assert ext_order.index(D.EXT2_DMA_BASE) < ext_order.index(D.EXT2_DMA_CTRL)
                assert ext_order.index(D.EXT2_DMA_LEN) < ext_order.index(D.EXT2_DMA_CTRL)
            else:
                assert ext_order.index(D.EXT2_DMA1_BASE) < ext_order.index(D.EXT2_DMA1_CTRL)
                assert ext_order.index(D.EXT2_DMA1_LEN) < ext_order.index(D.EXT2_DMA1_CTRL)
        if fc.params.get("subkind") == "push_wait_event":
            # RX_PUSH MUST NOT be packed into the same bundle as stalling wait_evt!
            t0_dis = cp.threads[0].disassembly
            for ln in t0_dis:
                if "wait_evt" in ln and "rx=PUSH" in ln:
                    raise AssertionError(
                        f"RX_PUSH illegally packed into stalling wait_evt (BUG-9A-04): {t0_dis}"
                    )

    elif fc.kind == "glitch_rtl":
        assert cp.glitch_filter is not None
        assert ext_order.index(D.EXT1_THRESH0) < ext_order.index(D.EXT1_BYPASS)
        assert ext_order.index(D.EXT1_MAJ3_EN) < ext_order.index(D.EXT1_BYPASS)
        assert ext_order.index(D.EXT1_DEGL_EN) < ext_order.index(D.EXT1_BYPASS)
        abs_idx = fc.params["abs_idx"]
        assert ((ext_map[D.EXT1_BYPASS] >> abs_idx) & 1) == 0, "filtered pin still bypassed"
        assert ((ext_map[D.EXT1_MAJ3_EN] >> abs_idx) & 1) == (1 if fc.params["is_maj3"] else 0)
        assert ((ext_map[D.EXT1_DEGL_EN] >> abs_idx) & 1) == (1 if fc.params["is_degl"] else 0)

    elif fc.kind == "pair_rtl":
        assert cp.pair_compare is not None
        exp_ctrl = ((fc.params["exp_win"] & 0xFF) << 8) | 1
        assert cp.pair_compare == exp_ctrl, f"PAIR_CTRL 0x{cp.pair_compare:04X} != 0x{exp_ctrl:04X}"
        assert D.PAIR_CTRL in ext_map

    elif fc.kind == "fuzzer_rtl":
        assert cp.auto_fuzzer is not None
        for pre in (D.EXT3_TRIG_MASK, D.EXT3_PIN_MASK, D.EXT3_DELAY, D.EXT3_WIDTH):
            assert ext_order.index(pre) < ext_order.index(D.EXT3_CTRL), f"0x{pre:03X} must precede EXT3_CTRL"
        assert ext_map[D.EXT3_DELAY] == fc.params["delay"]
        assert (ext_map[D.EXT3_WIDTH] & 0xFF) == fc.params["width"]
        assert ((ext_map[D.EXT3_WIDTH] >> 8) & 0xFF) == fc.params["holdoff"]

    elif fc.kind == "wheel_rtl":
        w = cp.wheel
        assert 1 <= len(w) <= 8, f"invalid wheel length {len(w)}"
        min_shares = fc.params["min_shares"]
        max_gaps = fc.params["max_gaps"]
        n_thr = fc.params["n_threads"]
        for tid in range(n_thr):
            assert tid in w, f"T{tid} missing from wheel {w}"
            dm, dx, gaps = wheel_gap_stats(w, tid)
            if tid in min_shares:
                assert (len(gaps) / len(w)) + 1e-9 >= min_shares[tid], (
                    f"T{tid} share {len(gaps)}/{len(w)} < {min_shares[tid]}"
                )
            if tid in max_gaps:
                assert dx <= max_gaps[tid], f"T{tid} d_max={dx} > max_gap={max_gaps[tid]} in {w}"
        # Cross-check synthesize_tdm_wheel against independent brute-force oracle!
        if min_shares or max_gaps:
            syn_w = synthesize_tdm_wheel(
                list(range(n_thr)),
                min_shares=min_shares or None,
                max_d_max=max_gaps or None,
                max_len=8,
            )
            bf = _brute_force_tdm_wheel(
                list(range(n_thr)),
                min_shares=min_shares or None,
                max_d_max=max_gaps or None,
                max_len=8,
            )
            assert bf is not None
            syn_obj = (
                sum(wheel_gap_stats(syn_w, t)[1] for t in range(n_thr)),
                sum(wheel_gap_stats(syn_w, t)[1] - wheel_gap_stats(syn_w, t)[0] for t in range(n_thr)),
                len(syn_w),
            )
            bf_obj = bf[:3]
            assert syn_obj == bf_obj, f"synthesize_tdm_wheel {syn_w} {syn_obj} != brute-force {bf[3]} {bf_obj}"


# =============================================================================
# Cocotb Live RTL Harness (loaded when executed under vvp/cocotb)
# =============================================================================
if os.environ.get("COCOTB_TOPLEVEL"):
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    SCK, CSN, MOSI = 7, 6, 5
    MISO = 7

    class FastV02Host:
        def __init__(self, dut, half: int = 4):
            self.dut = dut
            self.half = half
            self.ui = 1 << CSN
            dut.ui_in.value = self.ui

        def set_ui_proto_pins(self, static_ui: Dict[int, int]) -> None:
            self.ui &= 0xE0
            for idx, val in static_ui.items():
                if 0 <= idx <= 4 and (val & 1):
                    self.ui |= 1 << idx
            self.dut.ui_in.value = self.ui

        def _set(self, bit: int, val: int) -> None:
            if val:
                self.ui |= 1 << bit
            else:
                self.ui &= ~(1 << bit)
            self.dut.ui_in.value = self.ui

        async def xfer(self, data: bytes) -> List[int]:
            clk = self.dut.clk
            out: List[int] = []
            self._set(CSN, 0)
            await ClockCycles(clk, self.half)
            for byte in data:
                rx = 0
                for i in range(7, -1, -1):
                    self._set(MOSI, (byte >> i) & 1)
                    await ClockCycles(clk, self.half)
                    rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                    self._set(SCK, 1)
                    await ClockCycles(clk, self.half)
                    self._set(SCK, 0)
                out.append(rx)
            await ClockCycles(clk, self.half)
            self._set(CSN, 1)
            await ClockCycles(clk, self.half)
            return out

        async def write(self, addr: int, words) -> None:
            await self.xfer(L.encode_write_frame(addr, words))

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n))
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

        async def load_compiled(self, proto: CompiledProtocol, start: bool = False, start_mask: Optional[int] = None) -> None:
            await self.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9))
            await self.write(D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5))

            tdm_cfg, w0, w1 = D.pack_wheel(proto.wheel)
            await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
            await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

            for tid, tb in sorted(proto.threads.items()):
                await self.write(D.code_addr_lo(tid, 0), tb.words_u16)
                pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
                await self.write(
                    D.thr_csr(tid, D.T_PC_CFG),
                    [pc_cfg, tb.div, tb.shift, tb.lanecfg, tb.lanein0, tb.lanein1],
                )

            for pin_idx, en, tid, lane in proto.pinsel:
                await self.write(D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane))

            for crc_idx, cfg, poly, init in proto.crcs:
                base = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
                await self.write(
                    D.csr_addr(base),
                    [
                        cfg & 0xFFFF,
                        poly & 0xFFFF,
                        (poly >> 16) & 0xFFFF,
                        init & 0xFFFF,
                        (init >> 16) & 0xFFFF,
                        init & 0xFFFF,
                        (init >> 16) & 0xFFFF,
                    ],
                )

            for idx, lut, in_cfg, cfg in proto.clcs:
                await self.write(D.clc_csr(idx, 0), [lut, in_cfg, cfg])

            for rule, val, mask, act in proto.tcam_rules:
                await self.write(D.tcam_csr(rule, 0), [val, mask, act])

            if proto.tcam_ctrl is not None:
                await self.write(D.csr_addr(D.TCAM_CTRL), proto.tcam_ctrl)

            for csr_off, csr_val in proto.ext_csr_writes:
                await self.write(D.csr_addr(csr_off), csr_val & 0xFFFF)

            if start:
                mask = proto.thread_mask if start_mask is None else start_mask
                await self.write(D.csr_addr(D.G_CTRL), mask)

    async def hard_reset(dut, host: FastV02Host) -> None:
        dut.ena.value = 1
        host.ui = 1 << CSN
        dut.ui_in.value = host.ui
        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 6)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 4)

    def _compress_trans(samples: List[str]) -> List[str]:
        if not samples:
            return []
        out = [samples[0]]
        for s in samples[1:]:
            if s != out[-1]:
                out.append(s)
        return out

    async def _run_ref_diff(dut, host: FastV02Host, fc: V2FuzzCase, ast, cp: CompiledProtocol) -> None:
        pin_stim: Dict[str, int] = {}
        for p in ast.pins:
            if p.bank == "uio" and p.index in fc.static_uio:
                pin_stim[p.name] = fc.static_uio[p.index]
            elif p.bank == "ui" and p.index in fc.static_ui:
                pin_stim[p.name] = fc.static_ui[p.index]
        ref = interpret_protocol(ast, tx_fifos=fc.tx_fifos, pin_stimulus=pin_stim)

        ext_oe = 0
        ext_val = 0
        for idx, v in fc.static_uio.items():
            ext_oe |= 1 << idx
            if v:
                ext_val |= 1 << idx
        dut.uio_ext_oe.value = ext_oe
        dut.uio_ext_val.value = ext_val
        host.set_ui_proto_pins(fc.static_ui)
        await ClockCycles(dut.clk, 4)

        await host.load_compiled(cp, start=False)
        for tid, words in fc.tx_fifos.items():
            for w in words:
                await host.write(D.thr_csr(tid, D.T_TXDATA), w & 0xFFFF)

        driven_pins = []
        od_mask = 0
        for p in ast.pins:
            if p.bank == "uio" and p.mode in ("push_pull", "open_drain", "bidir"):
                driven_pins.append(p)
                if p.mode == "open_drain":
                    od_mask |= 1 << p.index

        traces: Dict[str, List[str]] = {p.name: [] for p in driven_pins}
        od_viols = 0
        cont_viols = 0
        capturing = [True]

        async def cap():
            nonlocal od_viols, cont_viols
            while capturing[0]:
                await RisingEdge(dut.clk)
                u_out = int(dut.uio_out.value)
                u_oe = int(dut.uio_oe.value)
                if (u_oe & u_out & od_mask) != 0:
                    od_viols += 1
                if int(dut.uio_contention.value) != 0:
                    cont_viols += 1
                for p in driven_pins:
                    oe = (u_oe >> p.index) & 1
                    ov = (u_out >> p.index) & 1
                    traces[p.name].append("Z" if not oe else ("1" if ov else "0"))

        cap_t = cocotb.start_soon(cap())
        await host.write(D.csr_addr(D.G_CTRL), cp.thread_mask)
        # Poll until all threads halt (up to 600 clks)
        for _ in range(40):
            await ClockCycles(dut.clk, 20)
            all_halted = True
            for tid in cp.threads:
                ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
                if (ctrl & 0x2) == 0:
                    all_halted = False
                    break
            if all_halted:
                break
        capturing[0] = False
        await cap_t

        assert od_viols == 0, f"open-drain violation ({od_viols} cycles)"
        assert cont_viols == 0, f"bus contention ({cont_viols} cycles)"

        for tid, tr in ref.threads.items():
            ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
            assert bool(ctrl & 0x2) == tr.halted, f"T{tid} halt mismatch (RTL={bool(ctrl&2)}, ref={tr.halted})"
            for pn in tr.driven_pins:
                if pn in traces:
                    got_tr = _compress_trans(traces[pn])
                    exp_tr = tr.per_pin_transitions[pn]
                    assert got_tr == exp_tr, f"T{tid} pin '{pn}' transitions RTL {got_tr} != ref {exp_tr}"
            if tr.rx_fifo:
                got_rx = [await host.read(D.thr_csr(tid, D.T_RXDATA)) for _ in tr.rx_fifo]
                assert got_rx == tr.rx_fifo, f"T{tid} RX FIFO RTL {got_rx} != ref {tr.rx_fifo}"
            for c_idx, _cfg, _poly, _init in cp.crcs:
                cbase = D.CRC0_BASE if c_idx == 0 else D.CRC1_BASE
                lo, hi = await host.read(D.csr_addr(cbase + 5), 2)
                c_decl = ast.crcs[c_idx]
                if c_decl.tap_thread == ast.threads[tid].name:
                    got_c = ((hi << 16) | lo) & ((1 << c_decl.width) - 1)
                    exp_c = tr.crc_values[c_decl.name]
                    assert got_c == exp_c, f"CRC{c_idx} RTL 0x{got_c:X} != ref 0x{exp_c:X}"

    async def _run_dpll_rtl(dut, host: FastV02Host, fc: V2FuzzCase, ast, cp: CompiledProtocol) -> None:
        p = fc.params
        if p["dual"]:
            dut.uio_ext_oe.value = 0x0F
            dut.uio_ext_val.value = 0x00
            await ClockCycles(dut.clk, 8)
            await host.load_compiled(cp, start=True)
            await ClockCycles(dut.clk, 12)
            w0 = _build_manchester_wire(p["words0"], p["bits0"], p["order0"], p["nom_clks0"], +0.008)
            w1 = _build_manchester_wire(p["words1"], p["bits1"], p["order1"], p["nom_clks1"], -0.008)
            total = max(len(w0), len(w1))
            for cyc in range(total):
                pa, na = w0[cyc] if cyc < len(w0) else (0, 0)
                pb, nb = w1[cyc] if cyc < len(w1) else (0, 0)
                dut.uio_ext_val.value = (pa << 0) | (na << 1) | (pb << 2) | (nb << 3)
                await ClockCycles(dut.clk, 1)
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 120)
            for tid, exp_words, bits in ((0, p["words0"], p["bits0"]), (1, p["words1"], p["bits1"])):
                ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
                assert (ctrl & 0x2) != 0, f"Dual DPLL T{tid} did not halt"
                mask = (1 << bits) - 1
                got = [(await host.read(D.thr_csr(tid, D.T_RXDATA))) & mask for _ in exp_words]
                assert got == exp_words, f"Dual DPLL T{tid} mismatch: {got} != {exp_words}"
            return

        p_idx, n_idx = p["p_idx"], p["n_idx"]
        mode = p["mode"]
        bits = p["bits"]
        order = p["order"]
        inv = p["inv"]
        words = p["words"]
        mask = (1 << bits) - 1

        if mode == "manchester":
            dut.uio_ext_oe.value = (1 << p_idx) | (1 << n_idx)
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 8)
            await host.load_compiled(cp, start=True)
            await ClockCycles(dut.clk, 12)
            wire = _build_manchester_wire(words, bits, order, p["nom_clks"], p["drift"])
            spikes = {22, 68} if p["use_gf"] else set()
            for cyc, (vp, vn) in enumerate(wire):
                if cyc in spikes:
                    vp ^= 1
                    vn ^= 1
                dut.uio_ext_val.value = ((vp & 1) << p_idx) | ((vn & 1) << n_idx)
                await ClockCycles(dut.clk, 1)
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, int(p["nom_clks"] * 10) + 40)
        else:
            # Single-ended NRZ: idle HIGH, then start bit 0, then payload bits
            dut.uio_ext_oe.value = 1 << p_idx
            dut.uio_ext_val.value = 1 << p_idx
            await ClockCycles(dut.clk, 10)
            await host.load_compiled(cp, start=True)
            await ClockCycles(dut.clk, 12)
            wire_nrz = _build_nrz_wire(words, bits, order, p["nom_clks"], p["drift"], preamble_bits=[0])
            spikes = {int(p["nom_clks"] * 2.5)} if p["use_gf"] else set()
            for cyc, bv in enumerate(wire_nrz):
                if cyc in spikes:
                    bv ^= 1
                dut.uio_ext_val.value = (bv & 1) << p_idx
                await ClockCycles(dut.clk, 1)
            dut.uio_ext_val.value = 1 << p_idx
            await ClockCycles(dut.clk, int(p["nom_clks"] * 4) + 30)

        ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
        assert (ctrl & 0x2) != 0, f"DPLL RX thread did not halt (T_CTRL=0x{ctrl:04X})"

        exp_words = [((w ^ mask) if inv else w) & mask for w in words]
        got_words = [(await host.read(D.thr_csr(0, D.T_RXDATA))) & mask for _ in words]
        assert got_words == exp_words, f"DPLL RX words {got_words} != {exp_words}"

        if p["use_gf"]:
            gcnt = await host.read(D.csr_addr(D.EXT1_GLITCH_CNT))
            assert gcnt >= 1, f"Expected Ext1 glitch_cnt >= 1, got {gcnt}"

        if p["crc_kind"] is not None:
            raw_bits = _words_to_bits(exp_words, bits, order)
            c_decl = ast.crcs[0]
            exp_crc = _crc_compute(raw_bits, c_decl.poly, c_decl.width, c_decl.init, c_decl.reflect)
            lo, hi = await host.read(D.csr_addr(D.CRC0_BASE + 5), 2)
            got_crc = ((hi << 16) | lo) & ((1 << c_decl.width) - 1)
            assert got_crc == exp_crc, f"DPLL CRC mismatch: 0x{got_crc:X} != 0x{exp_crc:X}"

    async def _run_xbar_dma_rtl(dut, host: FastV02Host, fc: V2FuzzCase, ast, cp: CompiledProtocol) -> None:
        p = fc.params
        sub = p["subkind"]
        if sub == "dma_bridge":
            sram_base = D.BE_SRAM_BASE if p["sram"] == "be" else D.LA_SRAM_BASE
            words = p["words"]
            await host.write(sram_base + p["base_tx"], words)
            await host.write(sram_base + p["base_rx"], [0] * len(words))
            await host.load_compiled(cp, start=True)
            for _ in range(250):
                await ClockCycles(dut.clk, 20)
                st0 = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
                st1 = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
                if (st0 & 0x4000) and (st1 & 0x4000):
                    break
            st0 = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
            st1 = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
            assert (st0 & 0x4000) and (st0 & 0x3FF) == len(words), f"DMA0 incomplete: 0x{st0:04X}"
            assert (st1 & 0x4000) and (st1 & 0x3FF) == len(words), f"DMA1 incomplete: 0x{st1:04X}"
            got = await host.read(sram_base + p["base_rx"], len(words))
            if isinstance(got, int):
                got = [got]
            mask = (1 << p["bits"]) - 1
            got_m = [g & mask for g in got]
            assert got_m == words, f"DMA SRAM mismatch: {got_m} != {words}"
            xst = await host.read(D.csr_addr(D.EXT2_XBAR_STAT))
            assert xst != 0, "Ext2 XBAR_STAT remained 0"

        elif sub == "wake_relay":
            await host.load_compiled(cp, start=True, start_mask=p["start_mask"])
            await ClockCycles(dut.clk, 200)
            out = int(dut.uio_out.value)
            for tid in range(p["n_threads"]):
                ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
                assert (ctrl & 0x2) != 0, f"Wake relay T{tid} did not halt (0x{ctrl:04X})"
                assert ((out >> tid) & 1) == 1, f"Wake relay T{tid} pin p{tid} not driven HIGH"

        elif sub == "action_start":
            # Start ONLY T0; T1 must be hardware-started by T0's emit_event!
            await host.load_compiled(cp, start=True, start_mask=0x1)
            await ClockCycles(dut.clk, 150)
            for tid in (0, 1):
                ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
                assert (ctrl & 0x2) != 0, f"action=start T{tid} did not halt (0x{ctrl:04X})"
            out = int(dut.uio_out.value)
            assert (out & 0x3) == 0x3, f"Expected p0=1,p1=1 after action=start, got 0x{out:02X}"

        elif sub == "action_trap":
            await host.load_compiled(cp, start=True, start_mask=0x3)
            await ClockCycles(dut.clk, 200)
            c0 = await host.read(D.thr_csr(0, D.T_CTRL))
            c1 = await host.read(D.thr_csr(1, D.T_CTRL))
            assert (c0 & 0x2) != 0, "action=trap T0 did not halt"
            assert (c1 & 0x2) != 0, f"action=trap T1 did not trap & halt (0x{c1:04X})"
            assert (c1 & (1 << 6)) != 0, f"action=trap T1 IRQ not set (0x{c1:04X})"
            assert ((int(dut.uio_out.value) >> 1) & 1) == 1, "action=trap T1 did not drive p1=1"

        elif sub == "push_wait_event":
            bit_v = fc.static_uio[0]
            dut.uio_ext_oe.value = 1 << 0
            dut.uio_ext_val.value = (bit_v & 1) << 0
            await ClockCycles(dut.clk, 4)
            # Start ONLY T0 first! T0 MUST execute `push;` BEFORE stalling on `wait_event;`!
            await host.load_compiled(cp, start=True, start_mask=0x1)
            await ClockCycles(dut.clk, 120)
            # T0 should still be stalled at wait_event (not halted), YET its RX FIFO MUST ALREADY HAVE THE WORD!
            c0 = await host.read(D.thr_csr(0, D.T_CTRL))
            assert (c0 & 0x2) == 0, "T0 halted prematurely before T1 emitted event"
            rxf_empty = (c0 >> 4) & 1
            assert rxf_empty == 0, f"RX_PUSH stalled inside wait_event! RX FIFO empty while stalled (T0_CTRL=0x{c0:04X})"
            got_w = (await host.read(D.thr_csr(0, D.T_RXDATA))) & 0xFF
            assert got_w == p["exp_word"], f"push_wait_event word 0x{got_w:02X} != 0x{p['exp_word']:02X}"
            # Now start T1 -> wakes T0 -> T0 drives done=1 and halts!
            await host.write(D.csr_addr(D.G_CTRL), 0x2)
            await ClockCycles(dut.clk, 200)
            c0_end = await host.read(D.thr_csr(0, D.T_CTRL))
            assert (c0_end & 0x2) != 0, f"T0 did not wake and halt after T1 emit_event (0x{c0_end:04X})"
            assert ((int(dut.uio_out.value) >> 1) & 1) == 1, "T0 did not drive done=1 after wake"

    async def _run_glitch_rtl(dut, host: FastV02Host, fc: V2FuzzCase, ast, cp: CompiledProtocol) -> None:
        p = fc.params
        bank, pidx, spike_w = p["bank"], p["pin_idx"], p["spike_w"]
        # Hold filtered input steady HIGH (=1), inject brief LOW spikes of width `spike_w`, verify RX reads 0xFF!
        if bank == "uio":
            dut.uio_ext_oe.value = 1 << pidx
            dut.uio_ext_val.value = 1 << pidx
        else:
            host.set_ui_proto_pins({pidx: 1})
        await ClockCycles(dut.clk, 12)
        await host.load_compiled(cp, start=True)

        # Inject 3 narrow LOW EMI glitches spaced apart while RX thread samples
        for burst in range(3):
            await ClockCycles(dut.clk, 20)
            if bank == "uio":
                dut.uio_ext_val.value = 0
            else:
                host.set_ui_proto_pins({pidx: 0})
            await ClockCycles(dut.clk, spike_w)
            if bank == "uio":
                dut.uio_ext_val.value = 1 << pidx
            else:
                host.set_ui_proto_pins({pidx: 1})

        await ClockCycles(dut.clk, 160)
        ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
        assert (ctrl & 0x2) != 0, f"Glitch filter RX thread did not halt (0x{ctrl:04X})"
        got_byte = (await host.read(D.thr_csr(0, D.T_RXDATA))) & 0xFF
        assert got_byte == 0xFF, f"Glitch leaked into RX data: got 0x{got_byte:02X} != 0xFF"
        gcnt = await host.read(D.csr_addr(D.EXT1_GLITCH_CNT))
        assert gcnt >= 3, f"Expected EXT1_GLITCH_CNT >= 3, got {gcnt}"

    async def _run_pair_rtl(dut, host: FastV02Host, fc: V2FuzzCase, ast, cp: CompiledProtocol) -> None:
        p = fc.params
        dut.uio_ext_oe.value = 0x0F
        dut.uio_ext_val.value = 0x00
        await ClockCycles(dut.clk, 8)
        await host.load_compiled(cp, start=True)
        await ClockCycles(dut.clk, 12)

        wa = _build_manchester_wire(p["words_a"], 16, "lsb", p["nom_clks"], p["dr_a"])
        wb = _build_manchester_wire(p["words_b"], 16, "lsb", p["nom_clks"], p["dr_b"])
        total = max(len(wa), len(wb))
        for cyc in range(total):
            pa, na = wa[cyc] if cyc < len(wa) else (0, 0)
            pb, nb = wb[cyc] if cyc < len(wb) else (0, 0)
            dut.uio_ext_val.value = (pa << 0) | (na << 1) | (pb << 2) | (nb << 3)
            await ClockCycles(dut.clk, 1)
        dut.uio_ext_val.value = 0
        await ClockCycles(dut.clk, int(p["nom_clks"] * 10) + 60)

        st, cnt, w1, w2 = await host.read(D.csr_addr(D.PAIR_STATUS), 4)
        fault = st & 0x3
        enabled = (st >> 2) & 1
        assert enabled == 1, f"braavos_pair not enabled (st=0x{st:04X})"
        if p["inject_err"]:
            assert fault == 1, f"Expected Fault 1 mismatch, got fault={fault} (st=0x{st:04X})"
            assert cnt == p["err_pos"], f"Expected count={p['err_pos']}, got {cnt}"
            assert {w1, w2} == {p["words_a"][p["err_pos"]], p["words_b"][p["err_pos"]]}, (
                f"Evidence mismatch: {{0x{w1:04X}, 0x{w2:04X}}}"
            )
        else:
            assert fault == 0, f"Unexpected pair fault={fault} (st=0x{st:04X})"
            assert cnt == len(p["words_a"]), f"Expected count={len(p['words_a'])}, got {cnt}"

    async def _run_fuzzer_rtl(dut, host: FastV02Host, fc: V2FuzzCase, ast, cp: CompiledProtocol) -> None:
        p = fc.params
        dut.uio_ext_oe.value = 1 << 1
        dut.uio_ext_val.value = 0
        await ClockCycles(dut.clk, 8)
        await host.load_compiled(cp, start=True)
        await ClockCycles(dut.clk, 12)

        # Fire rising edge on trig (uio[1]) and capture uio_out[0] & uio_oe[0]
        outs: List[int] = []
        oes: List[int] = []
        dut.uio_ext_val.value = 1 << 1
        for cyc in range(40):
            await RisingEdge(dut.clk)
            outs.append(int(dut.uio_out.value) & 1)
            oes.append(int(dut.uio_oe.value) & 1)
            if cyc == 4:
                dut.uio_ext_val.value = 0

        ext3_stat = await host.read(D.csr_addr(D.EXT3_STAT))
        fuzz_done = (ext3_stat >> 12) & 1
        shots = ext3_stat & 0xFF
        assert fuzz_done == 1 and shots == p["max_shots"], (
            f"Ext3 mode={p['mode']}: expected fuzz_done=1 shots={p['max_shots']}, got stat=0x{ext3_stat:04X}"
        )

        # Verify exact fault waveform width on modes with deterministic pin effect!
        mode = p["mode"]
        wid = p["width"]
        if mode == "bitflip":
            flipped = sum(1 for v in outs if v != p["holder_val"])
            assert flipped == wid, f"bitflip flipped {flipped} clks != {wid}"
        elif mode == "stuck1":
            hi = sum(outs)
            assert hi == wid, f"stuck1 high {hi} clks != {wid}"
        elif mode == "stuck0":
            lo = sum(1 for v in outs if v == 0)
            assert lo == wid, f"stuck0 low {lo} clks != {wid}"
        elif mode == "force_z":
            z_clks = sum(1 for oe in oes if oe == 0)
            assert z_clks == wid, f"force_z hi-z {z_clks} clks != {wid}"

    async def _run_wheel_rtl(dut, host: FastV02Host, fc: V2FuzzCase, ast, cp: CompiledProtocol) -> None:
        p = fc.params
        n_thr = p["n_threads"]
        patterns = p["patterns"]
        wheel = cp.wheel
        L_len = len(wheel)

        await host.load_compiled(cp, start=False)
        for tid in range(n_thr):
            await host.write(D.thr_csr(tid, D.T_TXDATA), patterns[tid])

        traces: List[List[int]] = [[] for _ in range(n_thr)]
        capturing = [True]

        async def cap():
            while capturing[0]:
                await RisingEdge(dut.clk)
                out = int(dut.uio_out.value)
                for tid in range(n_thr):
                    traces[tid].append((out >> tid) & 1)

        cap_t = cocotb.start_soon(cap())
        await host.write(D.csr_addr(D.G_CTRL), cp.thread_mask)
        # Enough cycles for slowest thread (max 8 clks/slot * (div+1) * 12 slots)
        max_div = max(tb.div for tb in cp.threads.values())
        sim_clks = max(160, L_len * (max_div + 1) * 14 + 40)
        await ClockCycles(dut.clk, sim_clks)
        capturing[0] = False
        await cap_t

        for tid in range(n_thr):
            ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
            assert (ctrl & 0x2) != 0, f"Wheel {p['label']} T{tid} did not halt (0x{ctrl:04X})"

            # Decode exact 8-bit stream on the thread's actual circular wheel slot gaps!
            tr = traces[tid]
            first_hi = next((i for i, v in enumerate(tr) if v == 1), None)
            assert first_hi is not None, f"Wheel {p['label']} T{tid} never drove HIGH"

            div = cp.threads[tid].div
            # Compute slot positions in circular wheel for tid, and find which slot phase aligns with first_hi!
            slot_pos = [i for i, w_tid in enumerate(wheel) if w_tid == tid]
            gaps = [
                (slot_pos[(k + 1) % len(slot_pos)] - slot_pos[k]) % L_len or L_len
                for k in range(len(slot_pos))
            ]
            # Try each possible starting slot phase in `gaps` (handles SPI G_CTRL phase relative to wheel pointer)
            matched = False
            for start_phase in range(len(gaps)):
                # Advance bit-by-bit along exact (div+1) gaps per bit (accounting for any dly on shift_out)
                # Extract actual step_slots per bit from timing_report if present, else (div+1)
                bit_slots = div + 1
                if cp.timing_reports:
                    for rep in cp.timing_reports:
                        if rep.tid == tid:
                            bit_slots = max(1, int(round(rep.achieved_cycles / cp.threads[tid].wheel_period)))
                got_byte = 0
                cur_t = first_hi
                phase_k = start_phase
                ok_bounds = True
                for bi in range(8):
                    # Compute clock duration of this bit across `bit_slots` slots starting at `phase_k`
                    dur = 0
                    for _ in range(bit_slots):
                        dur += gaps[phase_k % len(gaps)]
                        phase_k += 1
                    sample_idx = cur_t + (dur // 2)
                    if sample_idx >= len(tr):
                        ok_bounds = False
                        break
                    got_byte = (got_byte << 1) | tr[sample_idx]
                    cur_t += dur
                if ok_bounds and got_byte == patterns[tid]:
                    matched = True
                    break
            assert matched, (
                f"Wheel {p['label']} ({wheel}) T{tid} div={div} failed to decode 0x{patterns[tid]:02X} "
                f"from trace starting at {first_hi}: {tr[first_hi:first_hi+64]}"
            )

    @cocotb.test()
    async def test_fuzz_compiler_v2_rtl(dut):
        """Execute all 120 Compiler v2 differential fuzz cases live on BRAAVOS v0.2 RTL."""
        t0 = time.monotonic()
        cocotb.start_soon(Clock(dut.clk, 16.668, unit="ns").start())
        host = FastV02Host(dut, half=4)

        flt = os.environ.get("V2_FUZZ_FILTER", "").strip()
        out_json = Path(
            os.environ.get("V2_FUZZ_OUT_JSON", str(_VERIF_DIR / "fuzz_compiler_v2_results.json"))
        )

        valid_cases = generate_v2_valid_suite()
        if flt:
            valid_cases = [c for c in valid_cases if flt in c.case_id or flt in c.family]

        neg_res = run_v2_negative_suite()

        by_family: Dict[str, Dict[str, int]] = {}
        failures: List[Dict[str, Any]] = []
        passed = 0
        total_vliw = 0
        total_mops = 0

        for fc in valid_cases:
            fam = by_family.setdefault(fc.family, {"total": 0, "passed": 0, "failed": 0})
            fam["total"] += 1
            try:
                ast = parse_bproto(fc.source, filename=f"{fc.case_id}.bproto")
                cp = compile_protocol(fc.source, filename=f"{fc.case_id}.bproto")
                verify_static_v2_invariants(fc, cp)
                total_vliw += cp.total_vliw_insns
                total_mops += cp.total_micro_ops

                await hard_reset(dut, host)
                if fc.kind == "ref_diff":
                    await _run_ref_diff(dut, host, fc, ast, cp)
                elif fc.kind == "dpll_rtl":
                    await _run_dpll_rtl(dut, host, fc, ast, cp)
                elif fc.kind == "xbar_dma_rtl":
                    await _run_xbar_dma_rtl(dut, host, fc, ast, cp)
                elif fc.kind == "glitch_rtl":
                    await _run_glitch_rtl(dut, host, fc, ast, cp)
                elif fc.kind == "pair_rtl":
                    await _run_pair_rtl(dut, host, fc, ast, cp)
                elif fc.kind == "fuzzer_rtl":
                    await _run_fuzzer_rtl(dut, host, fc, ast, cp)
                elif fc.kind == "wheel_rtl":
                    await _run_wheel_rtl(dut, host, fc, ast, cp)
                else:
                    raise ValueError(f"unknown kind {fc.kind}")

                passed += 1
                fam["passed"] += 1
            except Exception as exc:
                fam["failed"] += 1
                failures.append({
                    "case_id": fc.case_id,
                    "family": fc.family,
                    "description": fc.description,
                    "error": f"{type(exc).__name__}: {exc}",
                })
                dut._log.error(f"FAIL {fc.case_id} ({fc.family}): {type(exc).__name__}: {exc}")

        doc = {
            "suite": "BRAAVOS v0.2 Wave 9 Track A — Compiler v2 Differential Fuzzer (Live RTL)",
            "valid_total": len(valid_cases),
            "valid_passed": passed,
            "valid_failed": len(failures),
            "negative_programs": neg_res,
            "by_family": by_family,
            "total_micro_ops": total_mops,
            "total_vliw_words": total_vliw,
            "avg_packing_ratio": round(total_mops / max(1, total_vliw), 3),
            "wall_time_s": round(time.monotonic() - t0, 2),
            "bugs_discovered_and_fixed": [
                {
                    "id": "BUG-9A-01",
                    "file": "v02/compiler/scheduler.py",
                    "summary": "solve_tdm_wheel failed on feasible Pareto-tradeoff asymmetric TDM wheels (L=6,8) because _generate_synthesized_wheel_candidates ignored explicit max_d_max constraints",
                    "triggers": ["v2_e_04", "v2_e_06", "v2_e_17", "v2_e_18", "v2_e_20"],
                },
                {
                    "id": "BUG-9A-02",
                    "file": "v02/compiler/scheduler.py",
                    "summary": "Static repeat wrapping dynamic `repeat <counter>` crashed with ResourceError during speculative FLOW_RPT dry-run instead of falling back to Y register loop",
                    "triggers": ["v2_a_08", "v2_a_09"],
                },
                {
                    "id": "BUG-9A-03",
                    "file": "v02/compiler/scheduler.py",
                    "summary": "Long div=0 delay (>24 slots) silently fell back to register X and clobbered live user counter when both X and Y were reserved instead of raising ResourceError",
                    "triggers": ["v2_neg_23"],
                },
                {
                    "id": "BUG-9A-04",
                    "file": "v02/compiler/scheduler.py",
                    "summary": "Externally observable FIFO ops (RX_PUSH, TX_PULL) were packed into stalling wait bundles (e.g., push; wait_event;), suppressing commit until un-stall",
                    "triggers": ["v2_c_16", "v2_c_17", "v2_c_18", "v2_c_19"],
                },
                {
                    "id": "BUG-9A-05",
                    "file": "v02/compiler/scheduler.py",
                    "summary": "Stage-3 peephole DCE deleted unreachable dead FLOW_RPT headers after break/halt while leaking their orphaned dead FLOW_RPT body bundles into IMEM",
                    "triggers": ["v2_a_24", "v2_a_25"],
                },
            ],
            "failures": failures,
        }
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")

        dut._log.info(
            f"Compiler v2 Fuzzer: valid={passed}/{len(valid_cases)}, "
            f"negative={neg_res['passed']}/{neg_res['total']}, "
            f"wall={doc['wall_time_s']}s"
        )
        assert len(failures) == 0, f"{len(failures)} valid v2 cases failed (first: {failures[0]})"
        assert neg_res["failed"] == 0, f"{neg_res['failed']} negative v2 cases failed (first: {neg_res['failures'][0]})"


# =============================================================================
# Standalone CLI Launcher (compiles RTL in isolated temp dir, runs cocotb/vvp)
# =============================================================================
def _build_vvp(build_dir: Path) -> Path:
    vvp_path = build_dir / "braavos_v02_fuzz_v2.vvp"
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


def run_static_only(flt: str = "") -> int:
    cases = generate_v2_valid_suite()
    if flt:
        cases = [c for c in cases if flt in c.case_id or flt in c.family]
    neg = run_v2_negative_suite()
    v_fail = []
    for fc in cases:
        try:
            cp = compile_protocol(fc.source, filename=f"{fc.case_id}.bproto")
            verify_static_v2_invariants(fc, cp)
        except Exception as exc:
            v_fail.append((fc.case_id, fc.family, f"{type(exc).__name__}: {exc}"))
    print(f"Static Valid: {len(cases) - len(v_fail)}/{len(cases)} passed")
    for cid, fam, err in v_fail:
        print(f"  [FAIL] {cid} ({fam}): {err}")
    print(f"Negative    : {neg['passed']}/{neg['total']} passed")
    for nf in neg["failures"]:
        print(f"  [FAIL] {nf['case_id']} ({nf['category']}): {nf['reason']}")
    return 0 if (not v_fail and neg["failed"] == 0) else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="BRAAVOS v0.2 Compiler v2 Targeted Differential Fuzzer")
    ap.add_argument("--filter", default="", help="Substring filter on case_id or family")
    ap.add_argument("--static-only", action="store_true", help="Run compile + static invariants + negative suite only")
    ap.add_argument("--json-out", type=Path, default=_VERIF_DIR / "fuzz_compiler_v2_results.json")
    args = ap.parse_args()

    if args.static_only:
        return run_static_only(args.filter)

    build_dir = Path(tempfile.mkdtemp(prefix="fuzz_comp_v2_"))
    try:
        vvp_path = _build_vvp(build_dir)
        vpi_entry = _ccfg("--lib-entry", "vpi", "icarus")
        pygpi_bin = _ccfg("--python-bin")
        gpi_users = f"{_ccfg('--libpython')};{_ccfg('--pygpi-entry-point')}"

        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = pygpi_bin
        env["GPI_USERS"] = gpi_users
        env["COCOTB_TEST_MODULES"] = "fuzz_compiler_v2"
        env["COCOTB_TOPLEVEL"] = "tb_v02"
        env["COCOTB_RESULTS_FILE"] = str(build_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "INFO"
        env["V2_FUZZ_OUT_JSON"] = str(args.json_out.resolve())
        if args.filter:
            env["V2_FUZZ_FILTER"] = args.filter
        env["PYTHONPATH"] = f"{_REPO_ROOT}:{_VERIF_DIR}:{_SW_DIR}:{_SPEC_DIR}"
        env["PYTHONDONTWRITEBYTECODE"] = "1"

        p = subprocess.run(["vvp", "-m", vpi_entry, str(vvp_path)], cwd=build_dir, env=env)
        rc = p.returncode
        if args.json_out.exists():
            doc = json.loads(args.json_out.read_text(encoding="utf-8"))
            print(
                f"\n=== Compiler v2 Differential Fuzzer Summary ===\n"
                f"  Valid (Live RTL): {doc['valid_passed']}/{doc['valid_total']} PASS "
                f"({doc['valid_failed']} FAIL)\n"
                f"  Negative Suite  : {doc['negative_programs']['passed']}/{doc['negative_programs']['total']} PASS "
                f"({doc['negative_programs']['failed']} FAIL)\n"
                f"  By Family       : {doc['by_family']}\n"
                f"  Wall Time       : {doc['wall_time_s']}s"
            )
            if doc["failures"]:
                print("  Valid Failures:")
                for f in doc["failures"]:
                    print(f"    - {f['case_id']} ({f['family']}): {f['error']}")
            if doc["negative_programs"]["failures"]:
                print("  Negative Failures:")
                for nf in doc["negative_programs"]["failures"]:
                    print(f"    - {nf['case_id']} ({nf['category']}): {nf['reason']}")
            if doc["valid_failed"] > 0 or doc["negative_programs"]["failed"] > 0:
                rc = 1
        else:
            rc = 1
        return rc
    finally:
        shutil.rmtree(build_dir, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
