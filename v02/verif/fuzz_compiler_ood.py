#!/usr/bin/env python3
"""Track 11C Part 2: Compiler v2 Out-of-Distribution (OOD) Differential Fuzzer.

Generates 150 brand-new, complex, never-seen-before .bproto programs (fresh seeds
90001..90150) across 5 OOD cross-feature families:
  - OOD-1 (90001..90030, 30): Explicit step_rate + delay N ticks inside nested if/else &
                              repeat loops + user counters (Track E preserve_cycle_timing stress!)
  - OOD-2 (90031..90060, 30): at_rate mixed with delay N ticks (dly=0..7) + nested if/else +
                              repeat + user counters X/Y + hardware CRC
  - OOD-3 (90061..90090, 30): wait_dpll fusion (manchester/nrz, drift, inv, crc) + user counters +
                              emit_event/wait_event 2-thread handshake + delay/if/else
  - OOD-4 (90091..90120, 30): Multi-thread emit_event/wait_event (wake/start/ping-pong) +
                              step_rate + delay N ticks + if/else + counters + push/pull
  - OOD-5 (90121..90150, 30): Constrained L=5..8 asymmetric TDM wheels (min_share + max_gap) +
                              at_rate + step_rate + delay N ticks + nested if/else + counters + events

Differentially verifies EVERY compiled program against BOTH:
  1. v02/compiler/ref_interp.py (independent AST golden oracle)
  2. Live unmodified iverilog + cocotb RTL (tt_um_lucasew0_braavos_v02 + IHP SRAMs)

Saves structured JSON report to /tmp/wave11_chaos_ood/fuzz_compiler_ood_results.json.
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
from typing import Any, Dict, List, Optional, Sequence, Tuple

REPO_ROOT = Path(__file__).resolve().parents[2]
V02_DIR = REPO_ROOT / "v02"
V02_RTL = V02_DIR / "rtl"
V01_SRC = REPO_ROOT / "src"
SRAM_DIR = REPO_ROOT / "test" / "sram_model"
SW_DIR = V02_DIR / "sw"
SPEC_DIR = V02_DIR / "spec"
VERIF_DIR = V02_DIR / "verif"
TB_V = V02_DIR / "test" / "tb_v02.v"

for _p in (str(REPO_ROOT), str(SW_DIR), str(SPEC_DIR), str(VERIF_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    compile_protocol,
    parse_bproto,
    wheel_gap_stats,
)
from v02.compiler.ref_interp import interpret_protocol  # noqa: E402


@dataclass
class OodCase:
    case_id: str
    seed: int
    family: str
    kind: str  # "ref_diff" | "dpll_xbar_diff" | "xbar_order_diff" | "asym_wheel_diff"
    description: str
    source: str
    tx_fifos: Dict[int, List[int]] = field(default_factory=dict)
    static_uio: Dict[int, int] = field(default_factory=dict)
    static_ui: Dict[int, int] = field(default_factory=dict)
    params: Dict[str, Any] = field(default_factory=dict)


# =============================================================================
# Helpers: CRC & Waveform Builders for OOD-3 (DPLL + Crossbar)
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
            v = 1 - b
            samples.append((v, 1 - v))
        while len(samples) < int(round(t_end)):
            v = b
            samples.append((v, 1 - v))
        t = t_end
    return samples


def _build_nrz_wire(
    words: Sequence[int],
    width: int,
    order: str,
    nominal_clks_per_bit: float,
    drift: float = 0.0,
    preamble_bits: Sequence[int] = (0,),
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


# =============================================================================
# OOD-1 (90001..90030): step_rate + delay N ticks in nested if/else + repeat + counters
# =============================================================================
def _gen_ood1(seed: int) -> OodCase:
    rng = random.Random(seed)
    idx = seed - 90001
    step_rates = ["15 MHz", "10 MHz", "7.5 MHz", "5 MHz", "3 MHz", "2 MHz", "1.5 MHz"]
    sr = rng.choice(step_rates)
    sr_hz = {
        "15 MHz": 15e6, "10 MHz": 10e6, "7.5 MHz": 7.5e6,
        "5 MHz": 5e6, "3 MHz": 3e6, "2 MHz": 2e6, "1.5 MHz": 1.5e6,
    }[sr]
    step_clks = int(round(60e6 / sr_hz))

    cond_a = rng.randint(0, 1)
    cond_b = rng.randint(0, 1)
    d1 = rng.randint(1, 5)
    d2 = rng.randint(1, 6)
    # Inside inner repeat with div>0 and outer counter Y live, delay <= 2 ticks stays branch-free (FLOW_RPT eligible!)
    d3 = rng.randint(1, 4) if sr == "15 MHz" else rng.randint(1, 2)
    d4 = rng.randint(1, 6)
    rep_outer = rng.randint(2, 3)
    rep_inner = rng.randint(2, 3)
    use_od = (idx % 3 == 0)
    use_counter = (idx % 2 == 0)
    use_shift = (idx % 3 != 2)
    bits = rng.choice([8, 12])
    order = rng.choice(["msb", "lsb"])
    tx_word = rng.randint(1, (1 << bits) - 2)

    p1_mode = "open_drain" if use_od else "push_pull"
    p1_init = "hiz" if use_od else "0"
    p1_hi = "release p_aux;" if use_od else "drive p_aux=1;"

    lines = [
        f"protocol Ood1_{seed} {{",
        "    clock 60 MHz;",
        "    pins {",
        "        p_out: uio[0] push_pull init=0;",
        f"        p_aux: uio[1] {p1_mode} init={p1_init};",
        "        sel_a: ui[0] input;",
        "        sel_b: ui[1] input;",
        "    }",
        f"    thread t0 [mode=txrx, bits={bits}, order={order}, autopush, step_rate={sr}] {{",
    ]
    if use_shift:
        lines.append("        pull;")
    if use_counter:
        lines.append(f"        counter outer [Y] = {rep_outer};")
        lines.append("        while dec_nz(outer) {")
    else:
        lines.append(f"        repeat {rep_outer} {{")

    lines.append("            drive p_out=1;")
    lines.append(f"            delay {d1} ticks;")
    lines.append("            if pin_high sel_a {")
    lines.append("                drive p_aux=0;")
    lines.append(f"                delay {d2} ticks;")
    lines.append("                if pin_high sel_b {")
    lines.append(f"                    repeat {rep_inner} {{")
    lines.append("                        toggle p_out;")
    lines.append(f"                        delay {d3} ticks;")
    lines.append("                    }")
    lines.append("                } else {")
    lines.append(f"                    {p1_hi}")
    lines.append(f"                    delay {d4} ticks;")
    lines.append("                    drive p_out=0;")
    lines.append("                }")
    lines.append("            } else {")
    lines.append(f"                {p1_hi}")
    lines.append(f"                delay {d4} ticks;")
    lines.append("                if pin_low sel_b {")
    lines.append(f"                    repeat {rep_inner} {{")
    lines.append("                        drive p_out=0;")
    lines.append(f"                        delay {d3} ticks;")
    lines.append("                        drive p_out=1;")
    lines.append("                    }")
    lines.append("                } else {")
    lines.append("                    drive p_aux=0;")
    lines.append(f"                    delay {d2} ticks;")
    lines.append("                }")
    lines.append("            }")
    if use_shift:
        lines.append("            shift_out p_out;")
        lines.append("            delay 1 ticks;")
        lines.append("            shift_in sel_b;")
    lines.append("            drive p_out=0;")
    lines.append(f"            {p1_hi}")
    lines.append("        }")
    if use_shift:
        lines.append("        push;")
    lines.append("        halt;")
    lines.append("    }")
    lines.append("}")

    if cond_a == 1:
        branch_ticks = d1 + d2 + (rep_inner * d3 if cond_b == 1 else d4)
    else:
        branch_ticks = d1 + d4 + (rep_inner * d3 if cond_b == 0 else d2)
    min_delay_clks = rep_outer * branch_ticks * step_clks

    return OodCase(
        case_id=f"ood1_{seed}",
        seed=seed,
        family="OOD-1_step_rate_delay_nested",
        kind="ref_diff",
        description=f"step_rate={sr}, nested if/else+repeat+delay({d1},{d2},{d3},{d4}), od={use_od}, cnt={use_counter}",
        source="\n".join(lines) + "\n",
        tx_fifos={0: [tx_word]} if use_shift else {},
        static_ui={0: cond_a, 1: cond_b},
        params={"min_delay_clks": min_delay_clks, "step_clks": step_clks},
    )


# =============================================================================
# OOD-2 (90031..90060): at_rate + delay N ticks (dly=0..7) + counters X/Y + CRC
# =============================================================================
def _gen_ood2(seed: int) -> OodCase:
    rng = random.Random(seed)
    idx = seed - 90031
    at_rates = ["5 Mbps", "3.75 Mbps", "3 Mbps", "2.5 Mbps", "1.5 Mbps", "1 Mbps", "500 kbps"]
    ar = rng.choice(at_rates)
    use_two_cnt = (idx % 3 == 0)
    # When both X and Y are user-allocated and div>0, keep delay <= 2 ticks (NOP bundles, no 3rd reg needed!)
    if use_two_cnt:
        d_in = rng.randint(0, 2)
        d_out = rng.randint(1, 2)
    else:
        d_in = rng.randint(0, 5)
        d_out = rng.randint(1, 7)
    bits = rng.choice([8, 12, 16])
    order = rng.choice(["msb", "lsb"])
    n_words = rng.randint(1, 2)
    tx_words = [rng.randint(1, (1 << bits) - 1) for _ in range(n_words)]
    use_crc = (idx % 2 == 0)
    crc_type = rng.choice(["crc16_usb", "crc15_can", "ieee802_3"])
    rx_val = rng.randint(0, 1)

    lines = [
        f"protocol Ood2_{seed} {{",
        "    clock 60 MHz;",
        "    pins {",
        "        txd: uio[0] push_pull init=0;",
        "        clk_o: uio[1] push_pull init=0;",
        "        aux_o: uio[2] push_pull init=0;",
        "        rxd: ui[0] input;",
        "    }",
    ]
    if use_crc:
        lines.append(f"    crc c0 = {crc_type} on tx(t0);")

    lines.append(f"    thread t0 [mode=txrx, bits={bits}, order={order}, autopush] {{")
    if use_crc:
        lines.append("        crc_init;")
    if use_two_cnt:
        lines.append(f"        counter outer [X] = {n_words};")
        lines.append("        counter bonus [Y] = 2;")
        lines.append("        while dec_nz(outer) {")
    else:
        lines.append(f"        counter outer [X] = {n_words};")
        lines.append("        while dec_nz(outer) {")

    lines.append("            pull;")
    lines.append(f"            repeat {bits} {{")
    lines.append(f"                at_rate {ar} {{")
    lines.append("                    drive clk_o=0;")
    lines.append("                    shift_out txd" + (" crc;" if use_crc else ";"))
    lines.append("                    drive clk_o=1;")
    lines.append("                    shift_in rxd;")
    lines.append("                }")
    lines.append("            }")
    lines.append("            if pin_high rxd {")
    lines.append("                drive aux_o=1;")
    if d_in > 0:
        lines.append(f"                delay {d_in} ticks;")
    lines.append("                drive aux_o=0;")
    lines.append("            } else {")
    lines.append("                toggle aux_o;")
    lines.append(f"                delay {d_out} ticks;")
    lines.append("                toggle aux_o;")
    lines.append("            }")
    lines.append("        }")
    if use_two_cnt:
        lines.append("        while dec_nz(bonus) {")
        lines.append("            toggle aux_o;")
        lines.append(f"            delay {d_out} ticks;")
        lines.append("        }")
    lines.append("        drive clk_o=0;")
    lines.append("        halt;")
    lines.append("    }")
    lines.append("}")

    return OodCase(
        case_id=f"ood2_{seed}",
        seed=seed,
        family="OOD-2_at_rate_dly_counters_crc",
        kind="ref_diff",
        description=f"at_rate={ar}, dly=({d_in},{d_out}), bits={bits}/{order}, 2cnt={use_two_cnt}, crc={crc_type if use_crc else 'none'}",
        source="\n".join(lines) + "\n",
        tx_fifos={0: tx_words},
        static_ui={0: rx_val},
        params={"has_crc": use_crc},
    )


# =============================================================================
# OOD-3 (90061..90090): wait_dpll fusion + counters + emit_event/wait_event 2-thr + delay/if/else
# =============================================================================
def _gen_ood3(seed: int) -> OodCase:
    rng = random.Random(seed)
    idx = seed - 90061
    mode = "manchester" if (idx % 2 == 0) else "nrz"
    unit = rng.choice([0, 1])
    bits = rng.choice([8, 12, 16])
    order = rng.choice(["lsb", "msb"])
    n_words = rng.randint(2, 3)
    inv = rng.choice([False, True])
    use_crc = (idx % 3 == 0)
    crc_type = rng.choice(["crc16_usb", "crc15_can"])
    rate_mbps = rng.choice([2.5, 4.0, 5.0, 6.0, 7.5, 10.0]) if mode == "manchester" else rng.choice([2.0, 3.0, 5.0, 6.0])
    drift = rng.choice([-0.010, -0.006, 0.0, 0.006, 0.010])
    nom_clks = 60.0 / rate_mbps
    words = [rng.randint(1, (1 << bits) - 2) for _ in range(n_words)]
    if mode == "nrz":
        words = [(w | 0x05) & ((1 << bits) - 1) for w in words]

    sel_val = rng.randint(0, 1)
    d_w = rng.randint(1, 5)
    rep_w = rng.randint(2, 3)
    use_cnt_dpll = (idx % 2 == 1)

    lines = [
        f"protocol Ood3_{seed} {{",
        "    clock 60 MHz;",
        "    pins {",
        "        rx_p: uio[0] input;",
        "        rx_n: uio[1] input;",
        "        t1_out: uio[2] push_pull init=0;",
        "        t1_aux: uio[3] push_pull init=0;",
        "        sel: ui[0] input;",
        "    }",
        f"    dpll d_rx [unit={unit}] {{",
        "        pin_p = rx_p;",
    ]
    if mode == "manchester":
        lines.append("        pin_n = rx_n;")
        lines.append("        mode = manchester;")
        lines.append("        diff = true;")
        lines.append("        start = carrier;")
    else:
        lines.append("        mode = nrz;")
        lines.append("        diff = false;")
        lines.append("        start = fall;")
    lines.extend([
        f"        rate = {rate_mbps} Mbps;",
        "        kp = 2;",
        "        ki = 1;",
        "        eof_thresh = 4;",
        "    }",
        "    event rx_thr -> worker action=wake;",
    ])
    if use_crc:
        lines.append(f"    crc c_rx = {crc_type} on rx(rx_thr);")

    shift_mod = (" inv" if inv else "") + (" crc" if use_crc else "")
    lines.append(f"    thread rx_thr [mode=rx, bits={bits}, order={order}, autopush, step_rate=20 MHz] {{")
    if use_crc:
        lines.append("        crc_init;")
    if mode == "manchester":
        if use_cnt_dpll:
            lines.append(f"        counter nbits [X] = {bits};")
            lines.append("        do {")
            lines.append(f"            repeat nbits {{ wait_dpll d_rx eof; shift_in d_rx.bit{shift_mod}; }}")
            lines.append("        } while not_eof;")
        else:
            lines.append("        do {")
            lines.append(f"            repeat {bits} {{ wait_dpll d_rx eof; shift_in d_rx.bit{shift_mod}; }}")
            lines.append("        } while not_eof;")
    else:
        lines.append("        wait_dpll d_rx;")
        if use_cnt_dpll:
            lines.append(f"        counter wcnt [Y] = {n_words};")
            lines.append("        while dec_nz(wcnt) {")
            lines.append(f"            repeat {bits} {{ wait_dpll d_rx; shift_in d_rx.bit{shift_mod}; }}")
            lines.append("        }")
        else:
            lines.append(f"        repeat {n_words} {{")
            lines.append(f"            repeat {bits} {{ wait_dpll d_rx; shift_in d_rx.bit{shift_mod}; }}")
            lines.append("        }")
    lines.append("        emit_event;")
    lines.append("        halt;")
    lines.append("    }")

    lines.extend([
        "    thread worker [mode=tx, bits=8, step_rate=10 MHz] {",
        "        wait_event;",
        f"        counter k [Y] = {rep_w};",
        "        if pin_high sel {",
        "            while dec_nz(k) {",
        "                drive t1_out=1;",
        f"                delay {d_w} ticks;",
        "                drive t1_out=0;",
        "            }",
        "        } else {",
        "            drive t1_aux=1;",
        f"            delay {d_w} ticks;",
        "            while dec_nz(k) {",
        "                toggle t1_out;",
        "                delay 1 ticks;",
        "            }",
        "            drive t1_aux=0;",
        "        }",
        "        halt;",
        "    }",
        "}",
    ])

    return OodCase(
        case_id=f"ood3_{seed}",
        seed=seed,
        family="OOD-3_dpll_fusion_xbar_counters",
        kind="dpll_xbar_diff",
        description=f"DPLL({mode},u={unit},{rate_mbps}M,drift={drift*100:+.1f}%,{bits}b/{order},inv={inv},crc={use_crc})->xbar->worker",
        source="\n".join(lines) + "\n",
        static_ui={0: sel_val},
        params={
            "mode": mode,
            "unit": unit,
            "bits": bits,
            "order": order,
            "inv": inv,
            "use_crc": use_crc,
            "rate_mbps": rate_mbps,
            "nom_clks": nom_clks,
            "drift": drift,
            "words": words,
        },
    )


# =============================================================================
# OOD-4 (90091..90120): 2-thread emit_event/wait_event handshakes + step_rate + delay + if/else + push/pull
# =============================================================================
def _gen_ood4(seed: int) -> OodCase:
    rng = random.Random(seed)
    idx = seed - 90091
    ping_pong = (idx % 3 == 0)
    action = "wake" if ping_pong else rng.choice(["wake", "start"])
    d0 = rng.randint(1, 5)
    d1 = rng.randint(1, 5)
    bits = rng.choice([8, 12])
    order = rng.choice(["msb", "lsb"])
    sel_a = rng.randint(0, 1)
    sel_b = rng.randint(0, 1)
    rx_pin_val = rng.randint(0, 1)
    tx_w = rng.randint(1, (1 << bits) - 1)
    rep0 = rng.randint(2, 3)
    rep1 = rng.randint(2, 3)

    lines = [
        f"protocol Ood4_{seed} {{",
        "    clock 60 MHz;",
        "    pins {",
        "        p0: uio[0] push_pull init=0;",
        "        p1: uio[1] push_pull init=0;",
        "        p2: uio[2] open_drain init=hiz;",
        "        sel_a: ui[0] input;",
        "        sel_b: ui[1] input;",
        "        rx_bit: ui[2] input;",
        "    }",
        f"    event producer -> consumer action={action};",
    ]
    if ping_pong:
        lines.append("    event consumer -> producer action=wake;")

    lines.extend([
        f"    thread producer [mode=txrx, bits={bits}, order={order}, step_rate=10 MHz] {{",
        "        pull;",
        f"        counter c0 [X] = {rep0};",
        "        drive p0=1;",
        f"        delay {d0} ticks;",
        "        if pin_high sel_a {",
        f"            repeat {bits} {{ shift_out p0; shift_in rx_bit; }}",
        "        } else {",
        "            repeat c0 { toggle p0; delay 1 ticks; }",
        f"            repeat {bits} {{ shift_in rx_bit; }}",
        "        }",
        "        push;",
        "        emit_event;",
    ])
    if ping_pong:
        lines.extend([
            "        wait_event;",
            "        drive p0=1;",
            f"        delay {d0} ticks;",
            "        drive p0=0;",
        ])
    else:
        lines.append("        drive p0=0;")
    lines.extend([
        "        halt;",
        "    }",
        f"    thread consumer [mode=tx, bits=8, step_rate=7.5 MHz] {{",
    ])
    if action == "wake":
        lines.append("        wait_event;")
    lines.extend([
        f"        counter c1 [X] = {rep1};",
        "        drive p1=1;",
        f"        delay {d1} ticks;",
        "        if pin_high sel_b {",
        "            drive p2=0;",
        f"            delay {d1} ticks;",
        "            release p2;",
        "            repeat c1 { toggle p1; delay 1 ticks; }",
        "        } else {",
        "            at_rate 3 Mbps {",
        "                drive p1=0;",
        "                drive p2=0;",
        "            }",
        "            release p2;",
        "        }",
    ])
    if ping_pong:
        lines.append("        emit_event;")
    lines.extend([
        "        drive p1=0;",
        "        halt;",
        "    }",
        "}",
    ])

    return OodCase(
        case_id=f"ood4_{seed}",
        seed=seed,
        family="OOD-4_xbar_handshake_delay_if",
        kind="xbar_order_diff",
        description=f"2-thr xbar action={action}, ping_pong={ping_pong}, push+emit, dly=({d0},{d1}), bits={bits}",
        source="\n".join(lines) + "\n",
        tx_fifos={0: [tx_w]},
        static_ui={0: sel_a, 1: sel_b, 2: rx_pin_val},
        params={"action": action, "ping_pong": ping_pong},
    )


# =============================================================================
# OOD-5 (90121..90150): Constrained L=5..8 asymmetric wheels (min_share + max_gap) + mixed features
# =============================================================================
_ASYM_TEMPLATES = [
    ("L5_32",   5, [("3/5", 2, 0.6), ("2/5", 3, 0.4)]),
    ("L5_221",  5, [("2/5", 3, 0.4), ("2/5", 3, 0.4), ("1/5", 5, 0.2)]),
    ("L6_321",  6, [("3/6", 2, 0.5), ("2/6", 4, 2/6), ("1/6", 6, 1/6)]),
    ("L6_2211", 6, [("2/6", 3, 2/6), ("2/6", 3, 2/6), ("1/6", 6, 1/6), ("1/6", 6, 1/6)]),
    ("L7_421",  7, [("4/7", 2, 4/7), ("2/7", 4, 2/7), ("1/7", 7, 1/7)]),
    ("L7_322",  7, [("3/7", 3, 3/7), ("2/7", 4, 2/7), ("2/7", 4, 2/7)]),
    ("L7_3211", 7, [("3/7", 3, 3/7), ("2/7", 4, 2/7), ("1/7", 7, 1/7), ("1/7", 7, 1/7)]),
    ("L8_4211", 8, [("4/8", 2, 0.5), ("2/8", 4, 0.25), ("1/8", 8, 0.125), ("1/8", 8, 0.125)]),
    ("L8_332",  8, [("3/8", 3, 0.375), ("3/8", 3, 0.375), ("2/8", 4, 0.25)]),
    ("L8_521",  8, [("5/8", 2, 0.625), ("2/8", 5, 0.25), ("1/8", 8, 0.125)]),
]


def _gen_ood5(seed: int) -> OodCase:
    rng = random.Random(seed)
    idx = seed - 90121
    tname, l_min, spec = _ASYM_TEMPLATES[idx % len(_ASYM_TEMPLATES)]
    n_thr = len(spec)
    sel_a = rng.randint(0, 1)
    sel_b = rng.randint(0, 1)
    use_xbar = (idx % 2 == 0)

    lines = [
        f"protocol Ood5_{seed} {{",
        "    clock 60 MHz;",
        "    pins {",
    ]
    for tid in range(n_thr):
        mode = "open_drain" if (tid == n_thr - 1 and idx % 3 == 0) else "push_pull"
        init = "hiz" if mode == "open_drain" else "0"
        lines.append(f"        p{tid}: uio[{tid}] {mode} init={init};")
    lines.append("        sel_a: ui[0] input;")
    lines.append("        sel_b: ui[1] input;")
    lines.append("    }")
    if use_xbar:
        lines.append("    event t0 -> t1 action=wake;")

    min_shares_map: Dict[int, float] = {}
    max_gaps_map: Dict[int, int] = {}

    for tid, (ms_str, mg, ms_f) in enumerate(spec):
        min_shares_map[tid] = ms_f
        if mg is not None:
            max_gaps_map[tid] = mg
        opts = [f"min_share={ms_str}"]
        if mg is not None:
            opts.append(f"max_gap={mg}")
        is_od = (tid == n_thr - 1 and idx % 3 == 0)
        d_k = rng.randint(1, 4)
        rep_k = rng.randint(2, 3)

        lines.append(f"    thread t{tid} [{', '.join(opts)}] {{")
        if use_xbar and tid == 1:
            lines.append("        wait_event;")
        lines.append(f"        counter c [Y] = {rep_k};")
        if is_od:
            lines.append("        if pin_high sel_a {")
            lines.append(f"            while dec_nz(c) {{ drive p{tid}=0; delay {d_k} ticks; release p{tid}; }}")
            lines.append("        } else {")
            lines.append(f"            drive p{tid}=0; delay {d_k + 1} ticks; release p{tid};")
            lines.append("        }")
        else:
            if tid == 0:
                lines.append("        if pin_high sel_a {")
                lines.append("            while dec_nz(c) {")
                lines.append("                at_rate 3 Mbps {")
                lines.append(f"                    drive p{tid}=1;")
                lines.append(f"                    drive p{tid}=0;")
                lines.append("                }")
                lines.append("            }")
                lines.append("        } else {")
                lines.append(f"            while dec_nz(c) {{ toggle p{tid}; delay {d_k} ticks; }}")
                lines.append(f"            drive p{tid}=0;")
                lines.append("        }")
            else:
                lines.append("        if pin_high sel_b {")
                lines.append(f"            drive p{tid}=1; delay {d_k} ticks; drive p{tid}=0;")
                lines.append("        } else {")
                lines.append(f"            while dec_nz(c) {{ drive p{tid}=1; delay 1 ticks; drive p{tid}=0; }}")
                lines.append("        }")
        if use_xbar and tid == 0:
            lines.append("        emit_event;")
        lines.append("        halt;")
        lines.append("    }")

    lines.append("}")

    return OodCase(
        case_id=f"ood5_{seed}",
        seed=seed,
        family="OOD-5_asym_wheel_L5_8_mixed",
        kind="asym_wheel_diff",
        description=f"Asym wheel {tname} (L>={l_min}, {n_thr} thr), xbar={use_xbar}, at_rate+delay+if+counters",
        source="\n".join(lines) + "\n",
        static_ui={0: sel_a, 1: sel_b},
        params={
            "l_min": l_min,
            "min_shares": min_shares_map,
            "max_gaps": max_gaps_map,
            "use_xbar": use_xbar,
        },
    )


def generate_ood_suite() -> List[OodCase]:
    cases: List[OodCase] = []
    for s in range(90001, 90031):
        cases.append(_gen_ood1(s))
    for s in range(90031, 90061):
        cases.append(_gen_ood2(s))
    for s in range(90061, 90091):
        cases.append(_gen_ood3(s))
    for s in range(90091, 90121):
        cases.append(_gen_ood4(s))
    for s in range(90121, 90151):
        cases.append(_gen_ood5(s))
    assert len(cases) == 150
    return cases


def verify_static_ood(oc: OodCase, cp: CompiledProtocol) -> None:
    # 1. Check SRAM & wheel length bounds
    assert 1 <= len(cp.wheel) <= 8, f"Invalid wheel length: {cp.wheel}"
    for tid, tb in cp.threads.items():
        assert len(tb.words32) <= 128, f"T{tid} exceeds 128 IMEM words: {len(tb.words32)}"

    # 2. Check wait_dpll + shift_in fusion on OOD-3!
    if oc.kind == "dpll_xbar_diff":
        tb0 = cp.threads[0]
        fused_hits = 0
        for w in tb0.words32:
            flow = (w >> 13) & 0xF
            rx = (w >> 25) & 0x7
            if flow == D.FLOW_WAIT_DPLL and rx in (D.RX_SAMP_L0, D.RX_SAMP_L0_INV, D.RX_SAMP_L2):
                fused_hits += 1
        assert fused_hits >= 1, f"Expected fused FLOW_WAIT_DPLL + RX_SAMP bundle in T0, got 0!"

    # 3. Check asymmetric wheel L=5..8 + min_share + max_gap on OOD-5!
    if oc.kind == "asym_wheel_diff":
        w = list(cp.wheel)
        l_min = oc.params["l_min"]
        assert l_min <= len(w) <= 8, f"Expected wheel L in [{l_min}, 8], got L={len(w)} ({w})"
        min_shares = oc.params["min_shares"]
        max_gaps = oc.params["max_gaps"]
        for tid in cp.threads:
            d_min, d_max, gaps = wheel_gap_stats(w, tid)
            if tid in min_shares:
                assert (len(gaps) / len(w)) + 1e-9 >= min_shares[tid], (
                    f"T{tid} share {len(gaps)}/{len(w)} < {min_shares[tid]} in {w}"
                )
            if tid in max_gaps:
                assert d_max <= max_gaps[tid], f"T{tid} d_max={d_max} > max_gap={max_gaps[tid]} in {w}"


# =============================================================================
# Cocotb Live RTL Execution
# =============================================================================
if os.environ.get("OOD_FUZZ_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    SCK, CSN, MOSI = 7, 6, 5
    MISO = 7

    class FastOodHost:
        def __init__(self, dut, half: int = 4):
            self.dut = dut
            self.half = half
            self.ui = 1 << CSN
            dut.ui_in.value = self.ui

        def set_ui_proto(self, static_ui: Dict[int, int]) -> None:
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

    async def hard_reset(dut, host: FastOodHost) -> None:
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

    async def _run_standard_diff(dut, host: FastOodHost, oc: OodCase, ast, cp: CompiledProtocol) -> None:
        pin_stim: Dict[str, int] = {}
        for p in ast.pins:
            if p.bank == "uio" and p.index in oc.static_uio:
                pin_stim[p.name] = oc.static_uio[p.index]
            elif p.bank == "ui" and p.index in oc.static_ui:
                pin_stim[p.name] = oc.static_ui[p.index]
        ref = interpret_protocol(ast, tx_fifos=oc.tx_fifos, pin_stimulus=pin_stim)

        ext_oe = 0
        ext_val = 0
        for idx, v in oc.static_uio.items():
            ext_oe |= 1 << idx
            if v:
                ext_val |= 1 << idx
        dut.uio_ext_oe.value = ext_oe
        dut.uio_ext_val.value = ext_val
        host.set_ui_proto(oc.static_ui)
        await ClockCycles(dut.clk, 4)

        await host.load_compiled(cp, start=False)
        for tid, words in oc.tx_fifos.items():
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
        # For action=start in OOD-4, only start T0 via G_CTRL; T1 is started by T0's emit_event!
        start_mask = 0x01 if (oc.kind == "xbar_order_diff" and oc.params.get("action") == "start") else cp.thread_mask
        await host.write(D.csr_addr(D.G_CTRL), start_mask)

        # Poll until all threads halt (up to ~6000 clks for slower step_rate/at_rate programs)
        for _ in range(150):
            await ClockCycles(dut.clk, 40)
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

        # Verify ref_interp vs live RTL for every thread!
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

        # Extra OOD-1 Track E cycle-timing check: ensure delay N ticks actually took >= min_delay_clks!
        if oc.family == "OOD-1_step_rate_delay_nested" and "p_out" in traces:
            tr_p = traces["p_out"]
            first_chg = next((i for i, v in enumerate(tr_p) if v != tr_p[0]), None)
            last_chg = next((i for i in range(len(tr_p) - 1, -1, -1) if tr_p[i] != tr_p[0]), None)
            if first_chg is not None and last_chg is not None:
                active_span = last_chg - first_chg
                min_exp = oc.params["min_delay_clks"]
                # Allow 1 step slack since final drive p_out=0 could be last transition
                assert active_span + oc.params["step_clks"] >= min_exp, (
                    f"Track E cycle-timing violation! Active span {active_span} clks < min_delay_clks {min_exp}"
                )

        # Extra OOD-4 handshake ordering check: consumer's first p1=1 transition MUST happen after producer's p0=1!
        if oc.kind == "xbar_order_diff" and "p0" in traces and "p1" in traces:
            t_p0 = next((i for i, v in enumerate(traces["p0"]) if v == "1"), None)
            t_p1 = next((i for i, v in enumerate(traces["p1"]) if v == "1"), None)
            assert t_p0 is not None and t_p1 is not None, f"Missing p0/p1 transitions: t_p0={t_p0}, t_p1={t_p1}"
            assert t_p1 > t_p0, f"Crossbar ordering violated: consumer p1 rose at {t_p1} <= producer p0 at {t_p0}"

    async def _run_dpll_xbar_diff(dut, host: FastOodHost, oc: OodCase, ast, cp: CompiledProtocol) -> None:
        # 1. Run ref_interp on AST to validate worker thread's expected transitions!
        pin_stim: Dict[str, int] = {}
        for p in ast.pins:
            if p.bank == "ui" and p.index in oc.static_ui:
                pin_stim[p.name] = oc.static_ui[p.index]
        ref = interpret_protocol(ast, tx_fifos={}, pin_stimulus=pin_stim)

        p = oc.params
        mode = p["mode"]
        bits = p["bits"]
        order = p["order"]
        inv = p["inv"]
        words = p["words"]
        mask = (1 << bits) - 1

        host.set_ui_proto(oc.static_ui)
        if mode == "manchester":
            dut.uio_ext_oe.value = 0x03  # uio[0], uio[1]
            dut.uio_ext_val.value = 0x00
        else:
            dut.uio_ext_oe.value = 0x01  # uio[0] idle HIGH
            dut.uio_ext_val.value = 0x01
        await ClockCycles(dut.clk, 8)

        # Monitor worker pins uio[2] (t1_out) and uio[3] (t1_aux) throughout execution!
        traces: Dict[str, List[str]] = {"t1_out": [], "t1_aux": []}
        capturing = [True]

        async def cap():
            while capturing[0]:
                await RisingEdge(dut.clk)
                u_out = int(dut.uio_out.value)
                u_oe = int(dut.uio_oe.value)
                for pn, pidx in (("t1_out", 2), ("t1_aux", 3)):
                    oe = (u_oe >> pidx) & 1
                    ov = (u_out >> pidx) & 1
                    traces[pn].append("Z" if not oe else ("1" if ov else "0"))

        await host.load_compiled(cp, start=False)
        cap_t = cocotb.start_soon(cap())
        await host.write(D.csr_addr(D.G_CTRL), cp.thread_mask)
        await ClockCycles(dut.clk, 12)

        if mode == "manchester":
            wire = _build_manchester_wire(words, bits, order, p["nom_clks"], p["drift"])
            for vp, vn in wire:
                dut.uio_ext_val.value = (vp & 1) | ((vn & 1) << 1)
                await ClockCycles(dut.clk, 1)
            dut.uio_ext_val.value = 0x00
            await ClockCycles(dut.clk, int(p["nom_clks"] * 10) + 120)
        else:
            wire_nrz = _build_nrz_wire(words, bits, order, p["nom_clks"], p["drift"], preamble_bits=[0])
            for bv in wire_nrz:
                dut.uio_ext_val.value = bv & 1
                await ClockCycles(dut.clk, 1)
            dut.uio_ext_val.value = 0x01
            await ClockCycles(dut.clk, int(p["nom_clks"] * 6) + 120)

        for _ in range(40):
            c0 = await host.read(D.thr_csr(0, D.T_CTRL))
            c1 = await host.read(D.thr_csr(1, D.T_CTRL))
            if (c0 & 0x2) and (c1 & 0x2):
                break
            await ClockCycles(dut.clk, 20)

        capturing[0] = False
        await cap_t

        c0 = await host.read(D.thr_csr(0, D.T_CTRL))
        c1 = await host.read(D.thr_csr(1, D.T_CTRL))
        assert (c0 & 0x2) != 0, f"DPLL rx_thr did not halt (T0_CTRL=0x{c0:04X})"
        assert (c1 & 0x2) != 0, f"Worker thread did not wake/halt after emit_event (T1_CTRL=0x{c1:04X})"

        exp_words = [((w ^ mask) if inv else w) & mask for w in words]
        got_words = [(await host.read(D.thr_csr(0, D.T_RXDATA))) & mask for _ in words]
        assert got_words == exp_words, f"DPLL RX words {got_words} != {exp_words}"

        if p["use_crc"]:
            raw_bits = _words_to_bits(exp_words, bits, order)
            c_decl = ast.crcs[0]
            exp_crc = _crc_compute(raw_bits, c_decl.poly, c_decl.width, c_decl.init, c_decl.reflect)
            lo, hi = await host.read(D.csr_addr(D.CRC0_BASE + 5), 2)
            got_crc = ((hi << 16) | lo) & ((1 << c_decl.width) - 1)
            assert got_crc == exp_crc, f"DPLL CRC mismatch: 0x{got_crc:X} != 0x{exp_crc:X}"

        # Compare worker thread's pin transitions against ref_interp!
        tr1 = ref.threads[1]
        for pn in tr1.driven_pins:
            if pn in traces:
                got_tr = _compress_trans(traces[pn])
                exp_tr = tr1.per_pin_transitions[pn]
                assert got_tr == exp_tr, f"Worker pin '{pn}' RTL {got_tr} != ref {exp_tr}"

    @cocotb.test()
    async def test_compiler_ood_suite(dut):
        t0 = time.monotonic()
        cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
        host = FastOodHost(dut, half=4)

        cases = generate_ood_suite()
        flt = os.environ.get("OOD_FUZZ_FILTER", "").strip()
        if flt:
            cases = [c for c in cases if flt in c.case_id or flt in c.family]

        out_path = Path(os.environ["OOD_OUT_JSON"])
        by_family: Dict[str, Dict[str, int]] = {}
        failures: List[Dict[str, Any]] = []
        passed = 0

        for idx, oc in enumerate(cases, 1):
            fam = by_family.setdefault(oc.family, {"passed": 0, "failed": 0, "total": 0})
            fam["total"] += 1
            try:
                ast = parse_bproto(oc.source, filename=f"{oc.case_id}.bproto")
                cp = compile_protocol(oc.source, filename=f"{oc.case_id}.bproto")
                verify_static_ood(oc, cp)
                await hard_reset(dut, host)
                if oc.kind == "dpll_xbar_diff":
                    await _run_dpll_xbar_diff(dut, host, oc, ast, cp)
                else:
                    await _run_standard_diff(dut, host, oc, ast, cp)
                passed += 1
                fam["passed"] += 1
            except Exception as exc:
                fam["failed"] += 1
                failures.append({
                    "case_id": oc.case_id,
                    "seed": oc.seed,
                    "family": oc.family,
                    "description": oc.description,
                    "error": f"{type(exc).__name__}: {exc}",
                })
                dut._log.error(f"[FAIL {idx}/{len(cases)}] {oc.case_id}: {type(exc).__name__}: {exc}")

            if idx % 25 == 0 or idx == len(cases):
                dut._log.info(f"[OOD Progress] {idx}/{len(cases)} ({passed} pass, {len(failures)} fail)")

        doc = {
            "target": "BRAAVOS v0.3.1 (6a3d276) Compiler v2 OOD Differential Fuzzer (seeds 90001..90150)",
            "wall_time_s": round(time.monotonic() - t0, 2),
            "summary": {
                "total": len(cases),
                "passed": passed,
                "failed": len(failures),
            },
            "by_family": by_family,
            "failures": failures,
        }
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")


# =============================================================================
# Standalone CLI Launcher
# =============================================================================
def _ccfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def run_static_only(flt: str = "") -> int:
    cases = generate_ood_suite()
    if flt:
        cases = [c for c in cases if flt in c.case_id or flt in c.family]
    fails = []
    for oc in cases:
        try:
            ast = parse_bproto(oc.source, filename=f"{oc.case_id}.bproto")
            cp = compile_protocol(oc.source, filename=f"{oc.case_id}.bproto")
            verify_static_ood(oc, cp)
            pin_stim: Dict[str, int] = {}
            for p in ast.pins:
                if p.bank == "uio" and p.index in oc.static_uio:
                    pin_stim[p.name] = oc.static_uio[p.index]
                elif p.bank == "ui" and p.index in oc.static_ui:
                    pin_stim[p.name] = oc.static_ui[p.index]
            interpret_protocol(ast, tx_fifos=oc.tx_fifos, pin_stimulus=pin_stim)
        except Exception as exc:
            fails.append((oc.case_id, oc.family, f"{type(exc).__name__}: {exc}"))
    print(f"Static + ref_interp: {len(cases) - len(fails)}/{len(cases)} PASS")
    for cid, fam, err in fails[:15]:
        print(f"  [FAIL] {cid} ({fam}): {err}")
    return 0 if not fails else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="BRAAVOS v0.3.1 Compiler v2 OOD Differential Fuzzer")
    ap.add_argument("--filter", default="")
    ap.add_argument("--static-only", action="store_true")
    ap.add_argument(
        "--json-out",
        type=Path,
        default=Path("/tmp/wave11_chaos_ood/fuzz_compiler_ood_results.json"),
    )
    args = ap.parse_args()

    if args.static_only:
        return run_static_only(args.filter)

    build_dir = Path(tempfile.mkdtemp(prefix="ood_comp_v2_"))
    try:
        vvp_path = build_dir / "sim_ood.vvp"
        sources = [
            SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            V01_SRC / "braavos_host_spi.v",
            V01_SRC / "braavos_fifo.v",
            V01_SRC / "braavos_crc.v",
            V01_SRC / "braavos_byte_engine.v",
            V01_SRC / "sram_bb.v",
            V02_RTL / "braavos_v02_barrel_core.v",
            V02_RTL / "braavos_v02_pin_fe.v",
            V02_RTL / "braavos_v02_la_fuzzer.v",
            V02_RTL / "braavos_v02_dpll.v",
            V02_RTL / "ext1_pin_glitch_filter.v",
            V02_RTL / "ext2_thread_xbar_dma.v",
            V02_RTL / "ext3_tcam_auto_fuzzer.v",
            V02_RTL / "braavos_pair.v",
            V02_RTL / "braavos_v02_top.v",
            TB_V,
        ]
        subprocess.run(
            [
                "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
                f"-I{V02_RTL}", "-s", "tb_v02",
                "-o", str(vvp_path),
                *(str(s) for s in sources),
            ],
            check=True,
            capture_output=True,
            text=True,
        )

        vpi_entry = _ccfg("--lib-entry", "vpi", "icarus")
        pygpi_bin = _ccfg("--python-bin")
        gpi_users = f"{_ccfg('--libpython')};{_ccfg('--pygpi-entry-point')}"

        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = pygpi_bin
        env["GPI_USERS"] = gpi_users
        env["OOD_FUZZ_COCOTB"] = "1"
        env["OOD_OUT_JSON"] = str(args.json_out.resolve())
        if args.filter:
            env["OOD_FUZZ_FILTER"] = args.filter
        env["COCOTB_TEST_MODULES"] = "fuzz_compiler_ood"
        env["COCOTB_TOPLEVEL"] = "tb_v02"
        env["COCOTB_RESULTS_FILE"] = str(build_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "INFO"
        env["PYTHONDONTWRITEBYTECODE"] = "1"
        env["PYTHONPATH"] = f"{Path(__file__).resolve().parent}:{REPO_ROOT}:{SW_DIR}:{SPEC_DIR}:{VERIF_DIR}"

        rp = subprocess.run(["vvp", "-m", vpi_entry, str(vvp_path)], cwd=build_dir, env=env)
        if not args.json_out.exists():
            print("ERROR: OOD fuzzer did not produce JSON report!")
            return 1

        doc = json.loads(args.json_out.read_text(encoding="utf-8"))
        s = doc["summary"]
        print(f"\n=== BRAAVOS v0.3.1 Compiler v2 OOD Fuzzer Summary ({doc['wall_time_s']}s) ===")
        print(f"  TOTAL: {s['passed']}/{s['total']} PASS ({s['failed']} FAIL)")
        for fname, fd in doc["by_family"].items():
            print(f"  {fname:<34s}: {fd['passed']}/{fd['total']} PASS ({fd['failed']} FAIL)")
        for f in doc["failures"][:20]:
            print(f"    [FAIL] {f['case_id']} ({f['family']}): {f['error']}")
        return 0 if (rp.returncode == 0 and s["failed"] == 0) else 1
    finally:
        shutil.rmtree(build_dir, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
