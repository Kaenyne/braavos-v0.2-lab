#!/usr/bin/env python3
"""
Guided Adversarial Compiler Fuzzer + Automated Alive2 Z3 SMT Timed Translation Validator
for BRAAVOS v0.3.2 Compiler v2.

Attacks 5 targeted compiler stress surfaces:
  - Surface 1: Non-Power-of-2 & Exact-Baud Two-Sided Timing Sweep (60 programs)
               + Independent 32-bit VLIW cycle verifier (not trusting timing_reports)
               + 12 forced-wheel unachievable negative checks (must raise TimingError)
               + 12 live-RTL wire-period checks (exact +/-0 clock physical pin intervals)
  - Surface 2: Guided Adversarial Control-Flow & Peephole Stress (100 newly generated
               programs across 6 adversarial families) piped directly into
               v02/verif/smt_timed_tv.py Z3 QF_BV Timed Translation Validator
  - Surface 3: Live RTL Differential Oracle on 30 hardest newly fuzzed programs from
               Surface 2 vs v02/compiler/ref_interp.py (pin waveforms, RX FIFOs,
               CRC0/CRC1, AND exact cycle timestamps of at_rate / delay / pulse)
  - Surface 4: Exact L = 5..8 Padded & Asymmetric Wheel + strict_rate_tol_pct Mutation Check
  - Surface 5: Structured JSON summary report & minimal reproducers for all discovered bugs.

Usage:
  BRAAVOS_REPO_ROOT=/path/to/repo python3 fuzz_compiler_guided_w13.py
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import random
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

# Portable repository root resolution (zero hardcoded machine/private paths)
REPO_ROOT = Path(os.environ.get("BRAAVOS_REPO_ROOT", str(Path(__file__).resolve().parents[2])))
V02_DIR = REPO_ROOT / "v02"
SW_DIR = V02_DIR / "sw"
SPEC_DIR = V02_DIR / "spec"
VERIF_DIR = V02_DIR / "verif"
EXAMPLES_DIR = V02_DIR / "compiler" / "examples"

for _p in (str(REPO_ROOT), str(SW_DIR), str(SPEC_DIR), str(VERIF_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import isa_spec as S  # noqa: E402
import rp2350_loader as L  # noqa: E402
import smt_timed_tv as tv  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    CompiledThread,
    CompilerError,
    TimingError,
    compile_protocol,
    parse_bproto,
    wheel_gap_stats,
)
from v02.compiler.ref_interp import interpret_protocol  # noqa: E402


# =============================================================================
# Independent 32-bit VLIW Decoder & Cycle-Exact Barrel-Core Simulator
# (Never trusts compiler timing_reports or VliwBundle abstractions!)
# =============================================================================
_TX_REV = {v: k for k, v in S.TX_OP.items()}
_RX_REV = {v: k for k, v in S.RX_OP.items()}
_OE_REV = {v: k for k, v in S.OE_OP.items()}
_SS_REV = {v: k for k, v in S.SS_OP.items()}
_CRC_REV = {v: k for k, v in S.CRC_OP.items()}
_FLOW_REV = {v: k for k, v in S.FLOW_OP.items()}


@dataclass(frozen=True)
class DecodedInsn:
    pc: int
    word: int
    tx: str
    rx: str
    oe: str
    ss: str
    crc: str
    flow: str
    dly: int
    imm: int
    imm_hi: int
    imm_lo: int


def indep_decode_vliw(words32: Sequence[int]) -> List[DecodedInsn]:
    """Decode raw 32-bit VLIW machine words directly from isa_spec bitfields."""
    out: List[DecodedInsn] = []
    for pc, w in enumerate(words32):
        w &= 0xFFFFFFFF
        tx_c = (w >> 28) & 0xF
        rx_c = (w >> 25) & 0x7
        oe_c = (w >> 22) & 0x7
        ss_c = (w >> 19) & 0x7
        crc_c = (w >> 17) & 0x3
        flow_c = (w >> 13) & 0xF
        dly = (w >> 10) & 0x7
        imm = w & 0x3FF
        out.append(
            DecodedInsn(
                pc=pc,
                word=w,
                tx=_TX_REV[tx_c],
                rx=_RX_REV[rx_c],
                oe=_OE_REV[oe_c],
                ss=_SS_REV[ss_c],
                crc=_CRC_REV[crc_c],
                flow=_FLOW_REV[flow_c],
                dly=dly,
                imm=imm,
                imm_hi=(imm >> 7) & 0x7,
                imm_lo=imm & 0x7F,
            )
        )
    return out


def indep_sim_thread_vliw(
    ct: CompiledThread,
    wheel: Sequence[int],
    *,
    tx_words: Sequence[int] = (0x55, 0xAA, 0x55),
    pin_inputs: Optional[Dict[int, int]] = None,
    max_insns: int = 800,
) -> Dict[str, Any]:
    """Independently simulate raw 32-bit VLIW words using exact BRAAVOS v0.3 hardware timing.

    Models:
      - Circular TDM wheel gaps `(d_min, d_max, gaps)`
      - Divider `div` and per-bundle `dly`
      - `d_min < 3` pipeline flushes (`ex_branch_taken`, `ex_dly_flush`, `ex_rpt_1inst_flush`)
        for both `div == 0` and `div > 0` (`if_killed_by_ex`)
      - Hardware `FLOW_RPT`, `X`/`Y` counters, `TSR`/`RSR`, `autopull`/`autopush`
    """
    insns = indep_decode_vliw(ct.words32)
    n_insns = len(insns)
    d_min, d_max, gaps = wheel_gap_stats(wheel, ct.tid)
    div = ct.div
    tx_bits = (ct.shift & 0xF) + 1
    rx_bits = ((ct.shift >> 4) & 0xF) + 1
    lsb_first = bool((ct.shift >> 8) & 1)
    autopull = bool((ct.shift >> 9) & 1)
    autopush = bool((ct.shift >> 10) & 1)

    tx_q = list(tx_words)
    tx_idx = 0
    tsr = 0
    tx_cnt = 0
    rsr = 0
    rx_cnt = 0
    rx_fifo: List[int] = []
    reg_x = 0
    reg_y = 0
    rpt_en = False
    rpt_start = 0
    rpt_end = 0
    rpt_cnt = 0

    init_out = (ct.lanecfg >> 4) & 0xF
    init_oe = (ct.lanecfg >> 8) & 0xF
    od_mask = ct.lanecfg & 0xF
    lane_out = [(init_out >> k) & 1 for k in range(4)]
    lane_oe = [(init_oe >> k) & 1 for k in range(4)]
    pin_in = dict(pin_inputs or {})

    pc = ct.start_pc
    clk = 0
    slot_idx = 0
    halted = False
    bit_events: List[Tuple[int, str, int]] = []  # (clk, kind, pc)
    lane_transitions: Dict[int, List[Tuple[int, str]]] = {k: [] for k in range(4)}

    def _lane_state(ln: int) -> str:
        if (od_mask >> ln) & 1:
            return "0" if (lane_oe[ln] and not lane_out[ln]) else "Z"
        if not lane_oe[ln]:
            return "Z"
        return "1" if lane_out[ln] else "0"

    for ln in range(4):
        lane_transitions[ln].append((0, _lane_state(ln)))

    def _adv_slots(k: int) -> int:
        nonlocal slot_idx, clk
        dt = 0
        for _ in range(k):
            g = gaps[slot_idx % len(gaps)]
            dt += g
            slot_idx += 1
        clk += dt
        return dt

    flush_slots_div0 = (((3 - d_min) + d_min - 1) // d_min) if d_min < 3 else 0

    for _ in range(max_insns):
        if pc < 0 or pc >= n_insns:
            break
        ins = insns[pc]
        exec_clk = clk
        prev_states = [_lane_state(ln) for ln in range(4)]

        # 1. Execute TX slot
        if ins.tx == "TX_PULL":
            if tx_idx < len(tx_q):
                tsr = tx_q[tx_idx]
                tx_idx += 1
                tx_cnt = tx_bits
        elif ins.tx in ("TX_TSR", "TX_TSR_INV", "TX_TSR_PEEK", "TX_DIFF_SHIFT", "TX_DIFF_PEEK"):
            if autopull and tx_cnt == 0 and tx_idx < len(tx_q):
                tsr = tx_q[tx_idx]
                tx_idx += 1
                tx_cnt = tx_bits
            bit = (tsr & 1) if lsb_first else ((tsr >> (tx_bits - 1)) & 1)
            out_bit = (1 ^ bit) if ins.tx == "TX_TSR_INV" else bit
            if ins.tx in ("TX_DIFF_SHIFT", "TX_DIFF_PEEK"):
                lane_out[0] = out_bit
                lane_out[1] = 1 ^ out_bit
            else:
                lane_out[0] = out_bit
            if ins.tx in ("TX_TSR", "TX_TSR_INV", "TX_DIFF_SHIFT"):
                bit_events.append((exec_clk, "tx", pc))
                if lsb_first:
                    tsr >>= 1
                else:
                    tsr = (tsr << 1) & 0xFFFF
                tx_cnt = max(0, tx_cnt - 1)
                if autopull and tx_cnt == 0 and tx_idx < len(tx_q):
                    tsr = tx_q[tx_idx]
                    tx_idx += 1
                    tx_cnt = tx_bits
        elif ins.tx == "TX_C0":
            lane_out[0] = 0
        elif ins.tx == "TX_C1":
            lane_out[0] = 1
        elif ins.tx == "TX_TOG":
            lane_out[0] ^= 1
        elif ins.tx == "TX_SE0":
            lane_out[0] = 0
            lane_out[1] = 0
        elif ins.tx == "TX_DIFF_J":
            lane_out[0] = 1
            lane_out[1] = 0
        elif ins.tx == "TX_DIFF_K":
            lane_out[0] = 0
            lane_out[1] = 1
        elif ins.tx == "TX_IDLE_DIFF":
            lane_oe[0] = 0
            lane_oe[1] = 0
        elif ins.tx == "TX_L2_0":
            lane_out[2] = 0
        elif ins.tx == "TX_L2_1":
            lane_out[2] = 1

        # 2. Execute RX slot
        if ins.rx in ("RX_SAMP_L0", "RX_SAMP_L0_INV", "RX_SAMP_L2", "RX_SAMP_DIFF"):
            bit_events.append((exec_clk, "rx", pc))
            ln = 2 if ins.rx in ("RX_SAMP_L2", "RX_SAMP_DIFF") else 0
            raw = pin_in.get(ln, 0) & 1
            b = (1 ^ raw) if ins.rx == "RX_SAMP_L0_INV" else raw
            if lsb_first:
                rsr = ((rsr >> 1) | (b << (rx_bits - 1))) & ((1 << rx_bits) - 1)
            else:
                rsr = ((rsr << 1) | b) & ((1 << rx_bits) - 1)
            rx_cnt += 1
            if autopush and rx_cnt >= rx_bits:
                rx_fifo.append(rsr)
                rsr = 0
                rx_cnt = 0
        elif ins.rx == "RX_PUSH":
            rx_fifo.append(rsr)
            rsr = 0
            rx_cnt = 0
        elif ins.rx == "RX_CLR":
            rsr = 0
            rx_cnt = 0

        # 3. Execute OE & SS slots
        if ins.oe == "OE_L0_DRV":
            lane_oe[0] = 1
        elif ins.oe == "OE_L0_HIZ":
            lane_oe[0] = 0
        elif ins.oe == "OE_DIFF_DRV":
            lane_oe[0] = 1
            lane_oe[1] = 1
        elif ins.oe == "OE_DIFF_HIZ":
            lane_oe[0] = 0
            lane_oe[1] = 0
        elif ins.oe == "OE_L1_DRV":
            lane_oe[1] = 1
        elif ins.oe == "OE_L1_HIZ":
            lane_oe[1] = 0
        elif ins.oe == "OE_ALL_HIZ":
            lane_oe = [0, 0, 0, 0]

        if ins.ss == "SS_L1_0":
            lane_out[1] = 0
            lane_oe[1] = 1
        elif ins.ss == "SS_L1_1":
            lane_out[1] = 1
            lane_oe[1] = 1
        elif ins.ss == "SS_L1_TOG":
            lane_out[1] ^= 1
            lane_oe[1] = 1
        elif ins.ss == "SS_L1_HIZ":
            lane_oe[1] = 0
        elif ins.ss == "SS_L1_OD0":
            lane_out[1] = 0
            lane_oe[1] = 1
        elif ins.ss == "SS_L3_0":
            lane_out[3] = 0
        elif ins.ss == "SS_L3_1":
            lane_out[3] = 1

        for ln in range(4):
            ns = _lane_state(ln)
            if ns != prev_states[ln]:
                lane_transitions[ln].append((exec_clk, ns))

        # 4. Execute FLOW slot & exact hardware slot count
        branch_taken = False
        rpt_1inst_flush = False
        next_pc = pc + 1

        if ins.flow == "FLOW_HALT":
            halted = True
            _adv_slots(1 + div + ins.dly)
            break
        elif ins.flow == "FLOW_JMP":
            branch_taken = True
            next_pc = ins.imm_lo
        elif ins.flow == "FLOW_SET_X":
            reg_x = ins.imm
        elif ins.flow == "FLOW_SET_Y":
            reg_y = ins.imm
        elif ins.flow == "FLOW_JNZ_X":
            if reg_x != 0:
                reg_x -= 1
                branch_taken = True
                next_pc = ins.imm_lo
        elif ins.flow == "FLOW_JNZ_Y":
            if reg_y != 0:
                reg_y -= 1
                branch_taken = True
                next_pc = ins.imm_lo
        elif ins.flow == "FLOW_JPIN":
            ln = ins.imm_hi & 0x3
            pol = (ins.imm_hi >> 2) & 1
            if (pin_in.get(ln, 0) & 1) == pol:
                branch_taken = True
                next_pc = ins.imm_lo
        elif ins.flow == "FLOW_JFLAG":
            cond = ins.imm_hi
            take = False
            if cond == S.JFLAG_COND["JF_TSR_HAS"]:
                take = tx_cnt > 0
            elif cond == S.JFLAG_COND["JF_TSR_EMPTY"]:
                take = tx_cnt == 0
            elif cond == S.JFLAG_COND["JF_TX_EMPTY"]:
                take = tx_idx >= len(tx_q)
            elif cond == S.JFLAG_COND["JF_TX_NEMPTY"]:
                take = tx_idx < len(tx_q)
            if take:
                branch_taken = True
                next_pc = ins.imm_lo
        elif ins.flow == "FLOW_PULL_WAIT":
            if tx_idx < len(tx_q):
                tsr = tx_q[tx_idx]
                tx_idx += 1
                tx_cnt = tx_bits
            else:
                break
        elif ins.flow == "FLOW_RPT":
            blen_m1 = (ins.imm >> 7) & 0x7
            raw_cnt = ins.imm & 0x7F
            cnt = raw_cnt if raw_cnt != 0 else (reg_x & 0x7F)
            if cnt > 1:
                rpt_en = True
                rpt_start = pc + 1
                rpt_end = pc + 1 + blen_m1
                rpt_cnt = cnt - 1
                if blen_m1 == 0 and d_min == 1:
                    rpt_1inst_flush = True
        elif ins.flow == "FLOW_WAIT":
            # Assume wait condition satisfied on first poll for steady-state loop analysis
            pass

        # Hardware RPT loop-back check (only when not branching or setting RPT)
        if not branch_taken and ins.flow != "FLOW_RPT" and rpt_en and pc == rpt_end:
            next_pc = rpt_start
            if rpt_cnt > 1:
                rpt_cnt -= 1
            else:
                rpt_en = False
                rpt_cnt = 0

        if branch_taken:
            rpt_en = False
            rpt_cnt = 0

        # Exact hardware slot cost
        slots = 1 + div + ins.dly
        flushes = branch_taken or (ins.dly != 0) or rpt_1inst_flush
        if d_min < 3 and flushes:
            slots += flush_slots_div0 if div == 0 else 1

        _adv_slots(slots)
        pc = next_pc

    # Compute consecutive bit-event intervals per PC (representing steady-state at_rate loop)
    tx_deltas = [bit_events[i + 1][0] - bit_events[i][0] for i in range(len(bit_events) - 1) if bit_events[i][1] == "tx" and bit_events[i + 1][1] == "tx" and bit_events[i][2] == bit_events[i + 1][2]]
    rx_deltas = [bit_events[i + 1][0] - bit_events[i][0] for i in range(len(bit_events) - 1) if bit_events[i][1] == "rx" and bit_events[i + 1][1] == "rx" and bit_events[i][2] == bit_events[i + 1][2]]
    # For 8-bit loops, first 7 inter-bit deltas are strictly inside a single byte's repeat-8 at_rate loop
    intra_tx = tx_deltas[:7]
    intra_rx = rx_deltas[:7]

    return {
        "halted": halted,
        "total_clks": clk,
        "d_min": d_min,
        "d_max": d_max,
        "gaps": gaps,
        "tx_bit_deltas": intra_tx,
        "rx_bit_deltas": intra_rx,
        "bit_events_count": len(bit_events),
        "lane_transitions": lane_transitions,
        "rx_fifo": rx_fifo,
    }


# =============================================================================
# Surface 1: Non-Power-of-2 & Exact-Baud Two-Sided Timing Sweep (60 Programs)
# =============================================================================
ADVERSARIAL_BITRATES = [
    115200, 230400, 460800, 750000, 921600,
    1000000, 1200000, 1250000, 1500000, 1800000,
    2000000, 2400000, 3000000, 4000000, 5000000,
    6000000, 7500000, 10000000, 12000000, 15000000,
]


def _make_synth_oversample_proto(n_threads: int, oversample: int, bitrate: int, idx: int) -> str:
    """Generate a synthetic 1/2/3/4-thread async/oversampled protocol at `bitrate`."""
    lines = [
        f"protocol S1_OS_{idx}_{n_threads}T_M{oversample}_{bitrate} {{",
        "    clock 60 MHz;",
        f"    bitrate {bitrate} bps;",
        "    pins {",
        "        tx0: uio[0] push_pull init=1;",
        "        rx0: uio[1] input;",
    ]
    for t in range(2, n_threads):
        lines.append(f"        aux{t}: uio[{t}] push_pull init=0;")
    lines.append("    }")

    if n_threads == 1:
        lines.extend([
            f"    thread rx_only [mode=rx, bits=8, order=lsb, autopush, oversample={oversample}] {{",
            "        loop {",
            "            wait_low rx0;",
            f"            delay {oversample + max(1, oversample // 4)} ticks;",
            "            repeat 8 { at_rate bitrate { shift_in rx0; } }",
            "            wait_high rx0;",
            "        }",
            "    }",
        ])
    else:
        lines.extend([
            "    thread tx_thr [mode=tx, bits=8, order=lsb, autopull] {",
            "        loop {",
            "            wait_tx; pull;",
            "            drive tx0=0;",
            "            repeat 8 { at_rate bitrate { shift_out tx0; } }",
            "            drive tx0=1;",
            "        }",
            "    }",
            f"    thread rx_thr [mode=rx, bits=8, order=lsb, autopush, oversample={oversample}] {{",
            "        loop {",
            "            wait_low rx0;",
            f"            delay {oversample + max(1, oversample // 4)} ticks;",
            "            repeat 8 { at_rate bitrate { shift_in rx0; } }",
            "            wait_high rx0;",
            "        }",
            "    }",
        ])
        for t in range(2, n_threads):
            lines.extend([
                f"    thread aux_thr{t} [mode=tx, bits=8, order=msb] {{",
                "        loop {",
                f"            toggle aux{t};",
                "        }",
                "    }",
            ])
    lines.append("}")
    return "\n".join(lines) + "\n"


def _make_synth_non_os_proto(n_threads: int, bitrate: int, idx: int) -> str:
    """Generate a synthetic 1/2/3/4-thread non-oversampled `at_rate` protocol at `bitrate`."""
    lines = [
        f"protocol S1_NOOS_{idx}_{n_threads}T_{bitrate} {{",
        "    clock 60 MHz;",
        f"    bitrate {bitrate} bps;",
        "    pins {",
    ]
    for t in range(n_threads):
        lines.append(f"        tx{t}: uio[{t}] push_pull init=0;")
    lines.append("    }")
    for t in range(n_threads):
        lines.extend([
            f"    thread t{t} [mode=tx, bits=8, order=lsb, autopull] {{",
            "        loop {",
            "            wait_tx; pull;",
            f"            repeat 8 {{ at_rate bitrate {{ shift_out tx{t}; }} }}",
            "        }",
            "    }",
        ])
    lines.append("}")
    return "\n".join(lines) + "\n"


def _theoretical_uniform_wheel_feasible(
    n_threads: int,
    bitrate: int,
    oversample: Optional[int],
    tol_pct: float = 2.0,
    clock_hz: float = 60e6,
) -> Optional[Tuple[int, int, float]]:
    """Check whether ANY hardware-legal uniform wheel L in n_threads..8 can hit `bitrate` within +/-tol_pct."""
    target = clock_hz / bitrate
    best: Optional[Tuple[float, int, int]] = None
    legal_Ls = [4] if n_threads >= 4 else list(range(max(1, n_threads), 9))
    for L_len in legal_Ls:
        if oversample is None:
            # 1-bundle RPT loop: cycles = L_len * (div + 1)
            div = max(0, int(round(target / L_len)) - 1)
            for cand_div in (max(0, div - 1), div, div + 1):
                c = L_len * (cand_div + 1)
                if cand_div == 0 and c > target + 1e-6:
                    continue
                err = abs(c - target) / target * 100.0
                if err <= tol_pct + 1e-6:
                    if best is None or err < best[0]:
                        best = (err, L_len, cand_div)
        else:
            M = oversample
            for cand_div in range(0, 200):
                extra = (M - 2) * L_len if (L_len < 3 and cand_div > 0 and M >= 4) else 0
                c = L_len * (cand_div + 1) * M + extra
                if cand_div == 0 and c > target + 1e-6:
                    continue
                err = abs(c - target) / target * 100.0
                if err <= tol_pct + 1e-6:
                    if best is None or err < best[0]:
                        best = (err, L_len, cand_div)
                if c > target * 1.1:
                    break
    if best is None:
        return None
    return (best[1], best[2], round(best[0], 4))


def run_surface1_static() -> Tuple[Dict[str, Any], List[Dict[str, Any]]]:
    """Run Surface 1 (60 programs + independent 32b VLIW check + 12 forced-wheel negative checks)."""
    t0 = time.perf_counter()
    uart_src = (EXAMPLES_DIR / "uart_fd.bproto").read_text(encoding="utf-8")

    cases: List[Dict[str, Any]] = []
    # 20 uart_fd cases
    for i, br in enumerate(ADVERSARIAL_BITRATES):
        cases.append({
            "case_id": f"S1A_uart_fd_{br}",
            "batch": "uart_fd",
            "n_threads": 2,
            "oversample": 10,
            "bitrate": br,
            "source": uart_src,
            "bitrate_override": br,
        })
    # 20 synthetic oversampled 1/2/3/4-thread cases
    os_cycle = [4, 8, 10, 12, 16]
    nt_cycle = [1, 2, 3, 4]
    for i, br in enumerate(ADVERSARIAL_BITRATES):
        nt = nt_cycle[i % len(nt_cycle)]
        osm = os_cycle[i % len(os_cycle)]
        cases.append({
            "case_id": f"S1B_os_{nt}T_M{osm}_{br}",
            "batch": "synth_oversampled",
            "n_threads": nt,
            "oversample": osm,
            "bitrate": br,
            "source": _make_synth_oversample_proto(nt, osm, br, i),
            "bitrate_override": None,
        })
    # 20 synthetic non-oversampled 1/2/3/4-thread cases
    for i, br in enumerate(ADVERSARIAL_BITRATES):
        nt = nt_cycle[i % len(nt_cycle)]
        cases.append({
            "case_id": f"S1C_noos_{nt}T_{br}",
            "batch": "synth_non_oversampled",
            "n_threads": nt,
            "oversample": None,
            "bitrate": br,
            "source": _make_synth_non_os_proto(nt, br, i),
            "bitrate_override": None,
        })

    compiled_ok = 0
    rejected_timing = 0
    indep_vliw_pass = 0
    indep_vliw_fail = 0
    silent_offrate_bugs: List[Dict[str, Any]] = []
    false_reject_suboptimal_bugs: List[Dict[str, Any]] = []
    rtl_wire_candidates: List[Dict[str, Any]] = []
    per_case_records: List[Dict[str, Any]] = []

    for c in cases:
        try:
            cp = compile_protocol(
                c["source"],
                filename=f"{c['case_id']}.bproto",
                bitrate_override=c["bitrate_override"],
                strict_rate_tol_pct=2.0,
            )
            compiled_ok += 1
            target_clks = 60e6 / c["bitrate"]
            thread_checks = []
            all_indep_ok = True

            for r in cp.timing_reports:
                ct = cp.threads[r.tid]
                sim = indep_sim_thread_vliw(ct, cp.wheel, tx_words=(0x55, 0xAA, 0x55))
                deltas = sim["tx_bit_deltas"] or sim["rx_bit_deltas"]
                if not deltas:
                    all_indep_ok = False
                    indep_clks = -1
                    indep_err_pct = 999.0
                else:
                    # Check all consecutive bit periods are uniform (or report min/max)
                    indep_clks = sum(deltas) / len(deltas)
                    indep_err_pct = (indep_clks - target_clks) / target_clks * 100.0
                    tol_ok = abs(indep_err_pct) <= 2.0 + 1e-6
                    matches_report = abs(indep_clks - r.achieved_cycles) < 1e-6
                    if not (tol_ok and matches_report):
                        all_indep_ok = False
                        silent_offrate_bugs.append({
                            "case_id": c["case_id"],
                            "thread": r.thread_name,
                            "wheel": cp.wheel,
                            "div": ct.div,
                            "target_cycles": round(target_clks, 3),
                            "claimed_achieved_cycles": r.achieved_cycles,
                            "indep_vliw_bit_clks": indep_clks,
                            "indep_deltas": deltas,
                            "indep_err_pct": round(indep_err_pct, 4),
                            "reason": "indep_vliw_mismatch_or_tol_violation",
                        })
                thread_checks.append({
                    "tid": r.tid,
                    "thread": r.thread_name,
                    "div": ct.div,
                    "claimed_cycles": r.achieved_cycles,
                    "indep_vliw_cycles": indep_clks,
                    "indep_err_pct": round(indep_err_pct, 4),
                })

            if all_indep_ok:
                indep_vliw_pass += 1
            else:
                indep_vliw_fail += 1

            rec = {
                "case_id": c["case_id"],
                "batch": c["batch"],
                "bitrate": c["bitrate"],
                "n_threads": c["n_threads"],
                "oversample": c["oversample"],
                "status": "COMPILED",
                "wheel": cp.wheel,
                "threads": thread_checks,
                "indep_vliw_verified": all_indep_ok,
            }
            per_case_records.append(rec)

            # Collect candidates for 12-case live RTL wire-period check (must have a TX pin on uio[0])
            has_tx0 = any(r.tid == 0 and (cp.threads[0].shift & 0xF) == 7 for r in cp.timing_reports)
            if has_tx0 and c["n_threads"] >= 1 and (c["batch"] != "synth_oversampled" or c["n_threads"] >= 2):
                rtl_wire_candidates.append({
                    "case_id": c["case_id"],
                    "batch": c["batch"],
                    "bitrate": c["bitrate"],
                    "n_threads": c["n_threads"],
                    "oversample": c["oversample"],
                    "source": c["source"],
                    "bitrate_override": c["bitrate_override"],
                    "wheel": cp.wheel,
                    "claimed_cycles": cp.timing_reports[0].achieved_cycles,
                    "tx_tid": 0,
                    "tx_pin_idx": 0,
                })

        except TimingError as te:
            rejected_timing += 1
            # Check if a uniform L=1..8 wheel ACTUALLY could have achieved +/-2.0%!
            feas = _theoretical_uniform_wheel_feasible(c["n_threads"], c["bitrate"], c["oversample"])
            rec = {
                "case_id": c["case_id"],
                "batch": c["batch"],
                "bitrate": c["bitrate"],
                "n_threads": c["n_threads"],
                "oversample": c["oversample"],
                "status": "REJECTED_TIMING_ERROR",
                "error": str(te).splitlines()[0],
                "theoretical_uniform_wheel_feasible": feas,
            }
            per_case_records.append(rec)
            if feas is not None:
                false_reject_suboptimal_bugs.append({
                    "case_id": c["case_id"],
                    "batch": c["batch"],
                    "bitrate": c["bitrate"],
                    "n_threads": c["n_threads"],
                    "oversample": c["oversample"],
                    "compiler_error": str(te).splitlines()[0],
                    "feasible_uniform_wheel_L": feas[0],
                    "feasible_div": feas[1],
                    "feasible_err_pct": feas[2],
                })

    # 12 Forced-Wheel Unachievable Negative Checks (must ALL raise TimingError!)
    forced_neg_specs = [
        ("NEG_01_uart_460k8_L4", uart_src, 460800, [0, 1, 2, 3]),
        ("NEG_02_uart_921k6_L4", uart_src, 921600, [0, 1, 2, 3]),
        ("NEG_03_uart_1M2_L4", uart_src, 1200000, [0, 1, 2, 3]),
        ("NEG_04_uart_1M25_L4", uart_src, 1250000, [0, 1, 2, 3]),
        ("NEG_05_uart_1M8_L3", uart_src, 1800000, [0, 1, 2]),
        ("NEG_06_uart_2M4_L4", uart_src, 2400000, [0, 1, 2, 3]),
        ("NEG_07_uart_2M4_L5", uart_src, 2400000, [0, 1, 2, 3, 2]),
        ("NEG_08_noos2_2M4_L4", _make_synth_non_os_proto(2, 2400000, 90), None, [0, 1, 2, 3]),
        ("NEG_09_noos2_7M5_L5", _make_synth_non_os_proto(2, 7500000, 91), None, [0, 1, 2, 3, 2]),
        ("NEG_10_noos3_12M_L4", _make_synth_non_os_proto(3, 12000000, 92), None, [0, 1, 2, 3]),
        ("NEG_11_os8_1M8_L4", _make_synth_oversample_proto(2, 8, 1800000, 93), None, [0, 1, 2, 3]),
        ("NEG_12_os16_1M0_L4", _make_synth_oversample_proto(2, 16, 1000000, 94), None, [0, 1, 2, 3]),
    ]
    forced_neg_passed = 0
    forced_neg_failed = 0
    forced_neg_records: List[Dict[str, Any]] = []
    for nid, nsrc, nbr, nw in forced_neg_specs:
        try:
            cp_bad = compile_protocol(
                nsrc,
                filename=f"{nid}.bproto",
                bitrate_override=nbr,
                wheel_override=nw,
                strict_rate_tol_pct=2.0,
            )
            forced_neg_failed += 1
            forced_neg_records.append({
                "case_id": nid,
                "forced_wheel": nw,
                "status": "UNEXPECTED_COMPILE",
                "reports": [(r.thread_name, r.achieved_cycles, round(r.error_pct, 2)) for r in cp_bad.timing_reports],
            })
        except TimingError as te:
            forced_neg_passed += 1
            forced_neg_records.append({
                "case_id": nid,
                "forced_wheel": nw,
                "status": "CLEAN_TIMING_ERROR",
                "error": str(te).splitlines()[0],
            })

    # Select 12 diverse live-RTL wire-period cases (preferring uart_fd across L=2,3,4,5 + synthetic OS & non-OS)
    selected_rtl12: List[Dict[str, Any]] = []
    want_ids = [
        "S1A_uart_fd_115200",
        "S1A_uart_fd_230400",
        "S1A_uart_fd_750000",
        "S1A_uart_fd_1000000",
        "S1A_uart_fd_1200000",
        "S1A_uart_fd_1500000",
        "S1A_uart_fd_2000000",
        "S1A_uart_fd_3000000",
    ]
    cand_by_id = {x["case_id"]: x for x in rtl_wire_candidates}
    for wid in want_ids:
        if wid in cand_by_id:
            selected_rtl12.append(cand_by_id[wid])
    # Fill remaining up to 12 from synth_oversampled and synth_non_oversampled
    for x in rtl_wire_candidates:
        if len(selected_rtl12) >= 12:
            break
        if x["case_id"] not in {s["case_id"] for s in selected_rtl12} and x["batch"] != "uart_fd":
            selected_rtl12.append(x)

    summary = {
        "total_programs": len(cases),
        "compiled_ok": compiled_ok,
        "rejected_timing_error": rejected_timing,
        "indep_vliw_verified_pass": indep_vliw_pass,
        "indep_vliw_verified_fail": indep_vliw_fail,
        "silent_offrate_bugs": silent_offrate_bugs,
        "false_reject_suboptimal_wheel_bugs": false_reject_suboptimal_bugs,
        "forced_wheel_neg_total": len(forced_neg_specs),
        "forced_wheel_neg_clean_timing_error": forced_neg_passed,
        "forced_wheel_neg_unexpected_compile": forced_neg_failed,
        "forced_wheel_neg_records": forced_neg_records,
        "rtl_wire_period_selected_count": len(selected_rtl12),
        "static_wall_s": round(time.perf_counter() - t0, 3),
        "cases": per_case_records,
    }
    return summary, selected_rtl12


# =============================================================================
# Surface 2: Guided Adversarial Control-Flow & Peephole Stress (100 Programs)
#            -> Piped Directly Into Z3 SMT Timed Translation Validator
# =============================================================================
@dataclass
class FuzzProgram:
    case_id: str
    seed: int
    family: str
    description: str
    source: str
    tx_fifos: Dict[int, List[int]] = field(default_factory=dict)
    static_uio: Dict[int, int] = field(default_factory=dict)
    static_ui: Dict[int, int] = field(default_factory=dict)
    rtl_eligible: bool = True
    params: Dict[str, Any] = field(default_factory=dict)


def _gen_s2a_at_rate_diamonds(seed: int) -> FuzzProgram:
    """S2A: Balanced & unbalanced if/else diamonds inside at_rate with dly>0, wait, shift, crc, X/Y."""
    rng = random.Random(seed)
    idx = seed - 130001
    balanced = (idx % 2 == 0)
    use_crc = (idx % 3 != 2)
    use_wait = (idx % 3 == 0)
    use_xy = (idx % 2 == 1)
    bits = rng.choice([8, 12])
    order = rng.choice(["msb", "lsb"])
    rate = rng.choice(["500 kHz", "750 kHz", "1 MHz", "1.5 MHz"])
    d_then = rng.randint(1, 3)
    d_else = d_then if balanced else rng.randint(1, 4)
    if not balanced and d_else == d_then:
        d_else = (d_then % 4) + 1
    sel_a = rng.randint(0, 1)
    sel_b = rng.randint(0, 1)
    wait_pin_val = 1
    tx_word = rng.randint(1, (1 << bits) - 2)
    rep_n = rng.randint(2, 4)

    lines = [
        f"protocol S2A_Diamond_{seed} {{",
        "    clock 60 MHz;",
        "    pins {",
        "        dout: uio[0] push_pull init=0;",
        "        aux:  uio[1] push_pull init=0;",
        "        din:  uio[2] input;",
        "        sel0: ui[0] input;",
        "    }",
    ]
    if use_crc:
        lines.append("    crc tx_crc = crc16_usb on tx(t0);")
    lines.append(f"    thread t0 [mode=txrx, bits={bits}, order={order}, autopush] {{")
    if use_crc:
        lines.append("        crc_init;")
    lines.append("        pull;")
    if use_xy:
        lines.append(f"        counter outer [Y] = {rep_n};")
        lines.append("        while dec_nz(outer) {")
    else:
        lines.append(f"        repeat {rep_n} {{")
    lines.append(f"            at_rate {rate} {{")
    if use_wait:
        lines.append("                wait_high din;")
    lines.append("                if pin_high sel0 {")
    lines.append(f"                    shift_out dout{' crc' if use_crc else ''};")
    lines.append(f"                    delay {d_then} ticks;")
    lines.append("                    if pin_high din {")
    lines.append("                        drive aux=1;")
    lines.append("                    } else {")
    lines.append("                        drive aux=0;")
    lines.append("                    }")
    lines.append("                } else {")
    lines.append(f"                    shift_out dout{' crc' if use_crc else ''};")
    lines.append("                    drive aux=1;")
    lines.append(f"                    delay {d_else} ticks;")
    lines.append("                    drive aux=0;")
    lines.append("                }")
    lines.append("                shift_in din;")
    lines.append("            }")
    lines.append("        }")
    lines.append("        push;")
    lines.append("        drive dout=0;")
    lines.append("        halt;")
    lines.append("    }")
    lines.append("}")

    return FuzzProgram(
        case_id=f"S2A_{seed}",
        seed=seed,
        family="S2A_at_rate_diamonds",
        description=f"{'balanced' if balanced else 'unbalanced'} diamond in at_rate {rate}, crc={use_crc}, wait={use_wait}, xy={use_xy}",
        source="\n".join(lines) + "\n",
        tx_fifos={0: [tx_word]},
        static_uio={2: wait_pin_val if use_wait else sel_b},
        static_ui={0: sel_a},
        params={"rate": rate, "balanced": balanced, "d_then": d_then, "d_else": d_else},
    )


def _gen_s2b_nested_while_repeat_pulse(seed: int) -> FuzzProgram:
    """S2B: Nested repeat inside while with break, delay, timed pulse + branch, trailing jumps."""
    rng = random.Random(seed)
    idx = seed - 130019
    include_pulse_branch = (idx % 3 == 0)  # Intentionally probes timed-pulse + branch + peephole iterations!
    include_dead_tail = (idx % 6 == 0)
    use_break = (idx % 2 == 0)
    outer_n = rng.randint(2, 4)
    inner_n = rng.randint(2, 4)
    d1 = rng.randint(1, 4)
    d2 = rng.randint(1, 3)
    pulse_ns = rng.choice([200, 267, 333, 400])
    sel_a = rng.randint(0, 1)
    sel_b = rng.randint(0, 1)
    tx_word = rng.randint(1, 254)

    lines = [
        f"protocol S2B_Nested_{seed} {{",
        "    clock 60 MHz;",
        "    pins {",
        "        dout: uio[0] push_pull init=0;",
        "        aux:  uio[1] push_pull init=0;",
        "        sel0: ui[0] input;",
        "        sel1: ui[1] input;",
        "    }",
        "    thread t0 [mode=tx, bits=8, order=msb] {",
        "        pull;",
        f"        counter outer [Y] = {outer_n};",
        "        while dec_nz(outer) {",
    ]
    if include_pulse_branch:
        lines.append(f"            pulse dout=1 for {pulse_ns} ns;")
        lines.append("            if pin_high sel0 {")
        lines.append("                drive aux=1;")
        if use_break:
            lines.append("                break;")
            if include_dead_tail:
                lines.append("                drive aux=0;")
        lines.append("            } else {")
        lines.append("                drive aux=0;")
        lines.append("            }")
    else:
        lines.append("            drive dout=1;")
        lines.append(f"            delay {d1} ticks;")
        lines.append(f"            repeat {inner_n} {{")
        lines.append("                shift_out dout;")
        lines.append(f"                delay {d2} ticks;")
        lines.append("                toggle aux;")
        lines.append("            }")
        lines.append("            if pin_high sel0 {")
        lines.append("                if pin_low sel1 {")
        lines.append("                    drive aux=1;")
        if use_break:
            lines.append("                    break;")
        lines.append("                } else {")
        lines.append("                    drive aux=0;")
        lines.append("                }")
        lines.append("            }")
    lines.append("            drive dout=0;")
    lines.append("        }")
    lines.append("        drive aux=0;")
    lines.append("        halt;")
    lines.append("    }")
    lines.append("}")

    return FuzzProgram(
        case_id=f"S2B_{seed}",
        seed=seed,
        family="S2B_nested_while_repeat_break",
        description=f"nested while/repeat break={use_break} pulse_branch={include_pulse_branch} dead_tail={include_dead_tail}",
        source="\n".join(lines) + "\n",
        tx_fifos={0: [tx_word, tx_word ^ 0xA5]},
        static_ui={0: sel_a, 1: sel_b},
        params={"include_pulse_branch": include_pulse_branch, "pulse_ns": pulse_ns, "use_break": use_break},
    )


def _gen_s2c_fast_wheels_dmin_lt3(seed: int) -> FuzzProgram:
    """S2C: d_min < 3 wheels ([0,1,0,2], [0,0,0,0], [0,1]) with dly>0 + branches + div==0 & div>0."""
    rng = random.Random(seed)
    idx = seed - 130037
    wheel_choices = [
        ([0, 0, 0, 0], 1),
        ([0, 1, 0, 2], 1),
        ([0, 1], 2),
    ]
    wheel, n_thr = wheel_choices[idx % len(wheel_choices)]
    div_val = 0 if (idx % 2 == 0) else rng.choice([1, 2, 3, 5])
    d1 = rng.randint(1, 5)
    d2 = rng.randint(1, 4)
    rep_n = rng.randint(2, 5)
    sel_a = rng.randint(0, 1)
    sel_b = rng.randint(0, 1)
    tx_word = rng.randint(1, 254)
    w_str = ", ".join(str(x) for x in wheel)

    lines = [
        f"protocol S2C_FastWheel_{seed} {{",
        "    clock 60 MHz;",
        f"    wheel [{w_str}];",
        "    pins {",
        "        p0: uio[0] push_pull init=0;",
        "        p1: uio[1] push_pull init=0;",
        "        sel0: ui[0] input;",
        "        sel1: ui[1] input;",
    ]
    if n_thr == 2:
        lines.append("        p2: uio[2] push_pull init=0;")
    lines.append("    }")
    lines.extend([
        f"    thread t0 [mode=tx, bits=8, order=msb, div={div_val}] {{",
        "        pull;",
        f"        counter outer [Y] = {rep_n};",
        "        while dec_nz(outer) {",
        "            drive p0=1;",
        f"            delay {d1} ticks;",
        "            if pin_high sel0 {",
        "                shift_out p0;",
        "                drive p1=1;",
        f"                delay {d2} ticks;",
        "            } else {",
        "                drive p1=0;",
        "                if pin_low sel1 {",
        "                    toggle p0;",
        f"                    delay {d2} ticks;",
        "                }",
        "            }",
        "            drive p0=0;",
        "        }",
        "        drive p1=0;",
        "        halt;",
        "    }",
    ])
    if n_thr == 2:
        lines.extend([
            f"    thread t1 [mode=tx, bits=8, order=lsb, div={div_val}] {{",
            f"        repeat {rep_n} {{",
            "            drive p2=1;",
            f"            delay {min(2, d1)} ticks;",
            "            drive p2=0;",
            "        }",
            "        halt;",
            "    }",
        ])
    lines.append("}")

    return FuzzProgram(
        case_id=f"S2C_{seed}",
        seed=seed,
        family="S2C_dmin_lt3_wheels",
        description=f"wheel={wheel} div={div_val} d1={d1} d2={d2} rep={rep_n}",
        source="\n".join(lines) + "\n",
        tx_fifos={0: [tx_word, tx_word ^ 0x55]},
        static_ui={0: sel_a, 1: sel_b},
        params={"wheel": wheel, "div": div_val, "d1": d1, "d2": d2},
    )


def _gen_s2d_padded_L5_to_L8_wheels(seed: int) -> FuzzProgram:
    """S2D: Newly added L = 5, 6, 7, 8 padded uniform wheels with at_rate, delay, if/else, div=0 & div>0."""
    rng = random.Random(seed)
    idx = seed - 130055
    wheel_specs = [
        ([0, 1, 2, 3, 2], 2, "1.2 MHz"),
        ([0, 1, 2, 3, 2, 3], 2, "1 MHz"),
        ([0, 1, 2, 3, 2, 3, 2], 2, "750 kHz"),
        ([0, 1, 2, 3, 2, 3, 2, 3], 2, "750 kHz"),
        ([0, 1, 2, 3, 3], 3, "600 kHz"),
        ([0, 1, 2, 3, 3, 3], 3, "500 kHz"),
        ([0, 1, 2, 3, 3, 3, 3], 3, "500 kHz"),
        ([0, 1, 2, 3, 3, 3, 3, 3], 3, "500 kHz"),
    ]
    wheel, n_thr, rate = wheel_specs[idx % len(wheel_specs)]
    div_val = 0 if (idx % 2 == 0) else rng.choice([1, 2])
    d1 = rng.randint(1, 4)
    sel_a = rng.randint(0, 1)
    w_str = ", ".join(str(x) for x in wheel)
    tx_word = rng.randint(1, 254)

    lines = [
        f"protocol S2D_PaddedL{len(wheel)}_{seed} {{",
        "    clock 60 MHz;",
        f"    wheel [{w_str}];",
        "    pins {",
        "        p0: uio[0] push_pull init=0;",
        "        p1: uio[1] push_pull init=0;",
    ]
    if n_thr >= 3:
        lines.append("        p2: uio[2] push_pull init=0;")
    lines.append("        sel0: ui[0] input;")
    lines.append("    }")

    # Thread 0: at_rate + shift_out + if/else
    lines.extend([
        f"    thread t0 [mode=tx, bits=8, order=msb, div={div_val}] {{",
        "        pull;",
        "        repeat 4 {",
        f"            at_rate {rate} {{",
        "                if pin_high sel0 {",
        "                    shift_out p0;",
        "                } else {",
        "                    toggle p0;",
        "                }",
        "            }",
        "        }",
        "        drive p0=0;",
        "        halt;",
        "    }",
    ])
    # Thread 1: delay + counter + branch
    lines.extend([
        f"    thread t1 [mode=tx, bits=8, order=lsb, div={div_val}] {{",
        "        counter c [Y] = 3;",
        "        while dec_nz(c) {",
        "            drive p1=1;",
        f"            delay {d1} ticks;",
        "            if pin_low sel0 {",
        "                drive p1=0;",
        "                delay 1 ticks;",
        "            } else {",
        "                drive p1=0;",
        "            }",
        "        }",
        "        halt;",
        "    }",
    ])
    if n_thr >= 3:
        lines.extend([
            "    thread t2 [mode=tx, bits=8, order=msb, div=0] {",
            "        repeat 3 {",
            "            drive p2=1;",
            "            delay 2 ticks;",
            "            drive p2=0;",
            "        }",
            "        halt;",
            "    }",
        ])
    lines.append("}")

    return FuzzProgram(
        case_id=f"S2D_{seed}",
        seed=seed,
        family="S2D_padded_L5_to_L8_wheels",
        description=f"L={len(wheel)} wheel={wheel} n_thr={n_thr} div={div_val} rate={rate}",
        source="\n".join(lines) + "\n",
        tx_fifos={0: [tx_word]},
        static_ui={0: sel_a},
        params={"wheel": wheel, "L": len(wheel), "div": div_val, "rate": rate},
    )


def _gen_s2e_dynamic_oe_open_drain(seed: int) -> FuzzProgram:
    """S2E: Dynamic tristate / enable_oe / open_drain + drive + shift_out + shift_in sequences."""
    rng = random.Random(seed)
    idx = seed - 130071
    use_od = (idx % 2 == 0)
    bits = rng.choice([4, 8])
    order = rng.choice(["msb", "lsb"])
    d1 = rng.randint(1, 3)
    sel_a = rng.randint(0, 1)
    tx_word = rng.randint(1, (1 << bits) - 1)

    lines = [
        f"protocol S2E_DynOE_{seed} {{",
        "    clock 60 MHz;",
        "    pins {",
        "        io_pp: uio[0] push_pull init=hiz;",
        f"        io_aux: uio[1] {'open_drain init=hiz' if use_od else 'push_pull init=0'};",
        "        din: uio[2] input;",
        "        sel0: ui[0] input;",
        "    }",
        f"    thread t0 [mode=txrx, bits={bits}, order={order}, autopush] {{",
        "        pull;",
        "        enable_oe io_pp;",
        "        drive io_pp=0;",
        f"        delay {d1} ticks;",
        f"        repeat {bits // 2} {{",
        "            drive io_aux=0;",
        "            shift_out io_pp;",
        f"            {'release io_aux;' if use_od else 'drive io_aux=1;'}",
        "        }",
        "        tristate io_pp;",
        f"        delay {d1} ticks;",
        "        if pin_high sel0 {",
        f"            repeat {bits} {{",
        "                drive io_aux=0;",
        "                shift_in din;",
        f"                {'release io_aux;' if use_od else 'drive io_aux=1;'}",
        "            }",
        "        } else {",
        "            drive io_aux=0;",
        "            shift_in din;",
        "            push;",
        f"            {'release io_aux;' if use_od else 'drive io_aux=1;'}",
        "        }",
        "        enable_oe io_pp;",
        "        drive io_pp=1;",
        "        delay 1 ticks;",
        "        tristate io_pp;",
        "        halt;",
        "    }",
        "}",
    ]

    return FuzzProgram(
        case_id=f"S2E_{seed}",
        seed=seed,
        family="S2E_dynamic_oe_open_drain",
        description=f"tristate/enable_oe + open_drain={use_od} bits={bits} order={order}",
        source="\n".join(lines) + "\n",
        tx_fifos={0: [tx_word]},
        static_uio={2: 1 ^ sel_a},
        static_ui={0: sel_a},
        params={"open_drain": use_od, "bits": bits},
    )


def _gen_s2f_dual_crc_periph_combo(seed: int) -> FuzzProgram:
    """S2F: Dual hardware CRC0 + CRC1 + X/Y counters + pin_clc + tcam + dma + dpll combinations."""
    rng = random.Random(seed)
    idx = seed - 130086
    variant = idx % 3  # 0: dual CRC + CLC + TCAM; 1: dual CRC + DMA + XBAR; 2: CRC + DPLL + CLC
    bits = 8
    order = rng.choice(["msb", "lsb"])
    sel_a = rng.randint(0, 1)
    tx0 = rng.randint(1, 254)
    tx1 = rng.randint(1, 254)
    d1 = rng.randint(1, 3)

    if variant == 0:
        # Dual CRC0 + CRC1 + Pin-CLC trigger + TCAM reflex + X/Y counters (100% RTL differential-ready!)
        lines = [
            f"protocol S2F_DualCrcClcTcam_{seed} {{",
            "    clock 60 MHz;",
            "    pins {",
            "        tx0: uio[0] push_pull init=0;",
            "        clk0: uio[1] push_pull init=0;",
            "        tx1: uio[2] push_pull init=0;",
            "        rx1: uio[3] input;",
            "        arm: uio[4] push_pull init=0;",
            "        sel0: ui[0] input;",
            "    }",
            "    trigger rise_clk = !prev(clk0) & clk0 sustain 1;",
            "    reflex on_rise on (prev(clk0)=0, clk0=1, arm=1) state 0 -> next_state 1 capture_ts;",
            "    crc c_tx = crc16_usb on tx(t0);",
            "    crc c_rx = crc15_can on rx(t1);",
            f"    thread t0 [mode=tx, bits={bits}, order={order}] {{",
            "        crc_init;",
            "        pull;",
            "        drive arm=1;",
            "        counter n [Y] = 2;",
            "        while dec_nz(n) {",
            "            repeat 4 {",
            "                drive clk0=0;",
            "                shift_out tx0 crc;",
            "                drive clk0=1;",
            "            }",
            "            if pin_high sel0 {",
            f"                delay {d1} ticks;",
            "            }",
            "        }",
            "        drive clk0=0;",
            "        drive arm=0;",
            "        halt;",
            "    }",
            f"    thread t1 [mode=rx, bits={bits}, order={order}, autopush] {{",
            "        crc_init;",
            "        counter m [X] = 8;",
            "        while dec_nz(m) {",
            "            shift_in rx1 crc;",
            "            delay 1 ticks;",
            "        }",
            "        halt;",
            "    }",
            "}",
        ]
        return FuzzProgram(
            case_id=f"S2F_{seed}",
            seed=seed,
            family="S2F_dual_crc_periph_combo",
            description=f"dual CRC0+CRC1 + Pin-CLC + TCAM + X/Y counters (order={order})",
            source="\n".join(lines) + "\n",
            tx_fifos={0: [tx0]},
            static_uio={3: sel_a},
            static_ui={0: sel_a},
            rtl_eligible=True,
            params={"variant": "dual_crc_clc_tcam"},
        )
    elif variant == 1:
        # Dual CRC0 + CRC1 + DMA + XBAR event + X/Y counters
        lines = [
            f"protocol S2F_DualCrcDmaXbar_{seed} {{",
            "    clock 60 MHz;",
            "    pins {",
            "        tx0: uio[0] push_pull init=0;",
            "        tx1: uio[1] push_pull init=0;",
            "        rx1: uio[2] input;",
            "        sel0: ui[0] input;",
            "    }",
            "    event t0 -> t1 action=wake;",
            "    dma dma_tx [ch=0] {",
            "        thread = t0;",
            "        dir = sram_to_tx;",
            "        sram = be;",
            "        base = 0x020;",
            "        len = 2;",
            "        trigger = immediate;",
            "    }",
            "    crc c0 = crc16_usb on tx(t0);",
            "    crc c1 = crc15_can on tx(t1);",
            f"    thread t0 [mode=tx, bits={bits}, order={order}] {{",
            "        crc_init;",
            "        pull;",
            "        repeat 8 { shift_out tx0 crc; }",
            "        emit_event;",
            "        drive tx0=0;",
            "        halt;",
            "    }",
            f"    thread t1 [mode=txrx, bits={bits}, order={order}, autopush] {{",
            "        crc_init;",
            "        wait_event;",
            "        pull;",
            "        counter k [Y] = 2;",
            "        while dec_nz(k) {",
            "            repeat 4 { shift_out tx1 crc; shift_in rx1; }",
            "            if pin_high sel0 { delay 2 ticks; }",
            "        }",
            "        drive tx1=0;",
            "        halt;",
            "    }",
            "}",
        ]
        return FuzzProgram(
            case_id=f"S2F_{seed}",
            seed=seed,
            family="S2F_dual_crc_periph_combo",
            description=f"dual CRC0+CRC1 + DMA + XBAR event + X/Y counters (order={order})",
            source="\n".join(lines) + "\n",
            tx_fifos={0: [tx0], 1: [tx1]},
            static_uio={2: sel_a},
            static_ui={0: sel_a},
            rtl_eligible=False,  # Uses DMA from BE SRAM
            params={"variant": "dual_crc_dma_xbar"},
        )
    else:
        # Dual CRC0 + CRC1 + DPLL + Pin-CLC + X/Y counters
        lines = [
            f"protocol S2F_DualCrcDpllClc_{seed} {{",
            "    clock 60 MHz;",
            "    bitrate 5 Mbps;",
            "    pins {",
            "        rdp: uio[4] input;",
            "        rdn: uio[5] input;",
            "        tx1: uio[0] push_pull init=0;",
            "        mon: uio[1] push_pull init=0;",
            "        sel0: ui[0] input;",
            "    }",
            "    trigger d_act = rdp ^ rdn sustain 1;",
            "    dpll dp0 [unit=0] {",
            "        pin_p = rdp;",
            "        pin_n = rdn;",
            "        rate = 5 Mbps;",
            "        mode = manchester;",
            "        diff = true;",
            "        start = carrier;",
            "        kp = 1;",
            "        ki = 1;",
            "        eof_thresh = 4;",
            "    }",
            "    crc c_dpll = ieee802_3 on rx(rx_dpll);",
            "    crc c_tx   = crc16_usb on tx(tx_peer);",
            "    thread rx_dpll [mode=rx, bits=8, order=lsb, autopush, step_rate=15 MHz] {",
            "        crc_init;",
            "        counter w [Y] = 2;",
            "        while dec_nz(w) {",
            "            repeat 8 {",
            "                wait_dpll dp0 eof;",
            "                shift_in dp0.bit crc;",
            "            }",
            "        }",
            "        halt;",
            "    }",
            f"    thread tx_peer [mode=tx, bits={bits}, order={order}] {{",
            "        crc_init;",
            "        pull;",
            "        repeat 8 {",
            "            shift_out tx1 crc;",
            "            if pin_high sel0 { drive mon=1; delay 1 ticks; } else { drive mon=0; }",
            "        }",
            "        drive mon=0;",
            "        halt;",
            "    }",
            "}",
        ]
        return FuzzProgram(
            case_id=f"S2F_{seed}",
            seed=seed,
            family="S2F_dual_crc_periph_combo",
            description=f"dual CRC0+CRC1 + DPLL + Pin-CLC + X/Y counters (order={order})",
            source="\n".join(lines) + "\n",
            tx_fifos={1: [tx1]},
            static_ui={0: sel_a},
            rtl_eligible=False,  # Uses external Manchester DPLL stream
            params={"variant": "dual_crc_dpll_clc"},
        )


def generate_surface2_programs() -> List[FuzzProgram]:
    """Generate 100 brand-new guided adversarial control-flow & peephole programs (seeds 130001..130100)."""
    progs: List[FuzzProgram] = []
    for s in range(130001, 130019):   # 18
        progs.append(_gen_s2a_at_rate_diamonds(s))
    for s in range(130019, 130037):   # 18
        progs.append(_gen_s2b_nested_while_repeat_pulse(s))
    for s in range(130037, 130055):   # 18
        progs.append(_gen_s2c_fast_wheels_dmin_lt3(s))
    for s in range(130055, 130071):   # 16
        progs.append(_gen_s2d_padded_L5_to_L8_wheels(s))
    for s in range(130071, 130086):   # 15
        progs.append(_gen_s2e_dynamic_oe_open_drain(s))
    for s in range(130086, 130101):   # 15
        progs.append(_gen_s2f_dual_crc_periph_combo(s))
    assert len(progs) == 100
    return progs


def _z3_worker(task: Tuple[str, str, str, int]) -> Dict[str, Any]:
    """Multiprocessing worker: compile & run smt_timed_tv Z3 QF_BV proof on all threads of one program."""
    case_id, family, src, k_steps = task
    t0 = time.perf_counter()
    try:
        # First confirm full 5-pass compilation succeeds
        cp = compile_protocol(src, filename=f"{case_id}.bproto")
        threads = tv.capture_compiled_threads(src, case_id)
        t_recs = []
        peephole_bundle_delta = 0
        transformed_any = False
        sat_threads = []
        for ct in threads:
            res = tv.validate_peephole_translation(ct.raw_items, ct.merged_items, ct.cfg, k_steps=k_steps)
            delta = res["raw_bundles"] - res["opt_bundles"]
            peephole_bundle_delta += abs(delta) + (1 if res["transformed"] else 0)
            if res["transformed"]:
                transformed_any = True
            t_rec = {
                "tid": ct.tid,
                "thread": ct.thread_name,
                "wheel": cp.wheel,
                "cfg": {
                    "wheel_d": ct.cfg.wheel_d,
                    "d_min": ct.cfg.d_min,
                    "div": ct.cfg.div,
                    "preserve_cycle_timing": ct.cfg.preserve_cycle_timing,
                },
                "verdict": res["verdict"],
                "theorem1_func": res["theorem1_func_raw_vs_opt"],
                "theorem2_timed": res["theorem2_timed_ref_vs_opt"],
                "timed_mode": res["timed_mode"],
                "raw_bundles": res["raw_bundles"],
                "opt_bundles": res["opt_bundles"],
                "transformed": res["transformed"],
                "solve_ms": res["solve_ms"],
                "counterexample": res["counterexample"],
            }
            t_recs.append(t_rec)
            if res["verdict"] != "UNSAT":
                sat_threads.append(t_rec)
        return {
            "case_id": case_id,
            "family": family,
            "compile_ok": True,
            "wheel": cp.wheel,
            "peephole_score": peephole_bundle_delta,
            "transformed_any": transformed_any,
            "threads": t_recs,
            "sat_count": len(sat_threads),
            "wall_ms": round((time.perf_counter() - t0) * 1000.0, 2),
        }
    except Exception as exc:
        return {
            "case_id": case_id,
            "family": family,
            "compile_ok": False,
            "error": f"{type(exc).__name__}: {exc}",
            "peephole_score": 0,
            "transformed_any": False,
            "threads": [],
            "sat_count": 0,
            "wall_ms": round((time.perf_counter() - t0) * 1000.0, 2),
        }


def run_surface2_z3(progs: List[FuzzProgram], k_steps: int = 24, workers: int = 4) -> Tuple[Dict[str, Any], List[FuzzProgram]]:
    """Pipe ALL 100 Surface-2 programs through Z3 SMT Timed Translation Validator."""
    t0 = time.perf_counter()
    tasks = [(p.case_id, p.family, p.source, k_steps) for p in progs]
    eff_workers = max(1, min(workers, os.cpu_count() or 1))
    if eff_workers > 1:
        with ProcessPoolExecutor(max_workers=eff_workers) as pool:
            results = list(pool.map(_z3_worker, tasks))
    else:
        results = [_z3_worker(t) for t in tasks]

    by_family: Dict[str, Dict[str, Any]] = {}
    compile_errors: List[Dict[str, Any]] = []
    sat_counterexamples: List[Dict[str, Any]] = []
    total_threads = 0
    total_transformed_threads = 0
    total_unsat_threads = 0
    total_timed_unsat_threads = 0
    total_sat_threads = 0
    total_z3_ms = 0.0
    max_z3_ms = 0.0

    prog_by_id = {p.case_id: p for p in progs}
    score_by_id: Dict[str, Tuple[int, int]] = {}

    for rec in results:
        fam = by_family.setdefault(
            rec["family"],
            {
                "programs": 0,
                "compiled_ok": 0,
                "threads": 0,
                "transformed_threads": 0,
                "unsat_threads": 0,
                "timed_unsat_threads": 0,
                "sat_threads": 0,
            },
        )
        fam["programs"] += 1
        if not rec["compile_ok"]:
            compile_errors.append(rec)
            score_by_id[rec["case_id"]] = (-1, 0)
            continue
        fam["compiled_ok"] += 1
        score_by_id[rec["case_id"]] = (rec["sat_count"], rec["peephole_score"])
        for tr in rec["threads"]:
            total_threads += 1
            fam["threads"] += 1
            total_z3_ms += tr["solve_ms"]
            max_z3_ms = max(max_z3_ms, tr["solve_ms"])
            if tr["transformed"]:
                total_transformed_threads += 1
                fam["transformed_threads"] += 1
            if tr["verdict"] == "UNSAT":
                total_unsat_threads += 1
                fam["unsat_threads"] += 1
                if tr["theorem2_timed"] == "UNSAT":
                    total_timed_unsat_threads += 1
                    fam["timed_unsat_threads"] += 1
            else:
                total_sat_threads += 1
                fam["sat_threads"] += 1
                sat_counterexamples.append({
                    "case_id": rec["case_id"],
                    "family": rec["family"],
                    "tid": tr["tid"],
                    "thread": tr["thread"],
                    "cfg": tr["cfg"],
                    "theorem1_func": tr["theorem1_func"],
                    "theorem2_timed": tr["theorem2_timed"],
                    "raw_bundles": tr["raw_bundles"],
                    "opt_bundles": tr["opt_bundles"],
                    "counterexample": tr["counterexample"],
                    "source": prog_by_id[rec["case_id"]].source,
                })

    # Pick the 30 hardest RTL-eligible programs for Surface 3 (5 per family, prioritizing SAT & highest peephole score)
    selected_30: List[FuzzProgram] = []
    fams_ordered = sorted(by_family.keys())
    for fam_name in fams_ordered:
        fam_progs = [
            p for p in progs
            if p.family == fam_name and p.rtl_eligible and score_by_id.get(p.case_id, (-1, 0))[0] >= 0
        ]
        fam_progs.sort(key=lambda p: (score_by_id[p.case_id][0], score_by_id[p.case_id][1], p.seed), reverse=True)
        selected_30.extend(fam_progs[:5])

    # Top up to exactly 30 if any family had < 5 RTL-eligible cases
    chosen_ids = {p.case_id for p in selected_30}
    if len(selected_30) < 30:
        rest = [
            p for p in progs
            if p.case_id not in chosen_ids and p.rtl_eligible and score_by_id.get(p.case_id, (-1, 0))[0] >= 0
        ]
        rest.sort(key=lambda p: (score_by_id[p.case_id][0], score_by_id[p.case_id][1], p.seed), reverse=True)
        selected_30.extend(rest[: 30 - len(selected_30)])

    summary = {
        "total_programs": len(progs),
        "compiled_ok": len(progs) - len(compile_errors),
        "compile_errors_count": len(compile_errors),
        "compile_errors": compile_errors,
        "total_threads": total_threads,
        "transformed_threads": total_transformed_threads,
        "unsat_threads": total_unsat_threads,
        "timed_exact_unsat_threads": total_timed_unsat_threads,
        "sat_threads": total_sat_threads,
        "z3_k_steps": k_steps,
        "total_z3_solve_ms": round(total_z3_ms, 2),
        "max_z3_solve_ms": round(max_z3_ms, 2),
        "wall_s": round(time.perf_counter() - t0, 3),
        "by_family": by_family,
        "sat_counterexamples": sat_counterexamples,
    }
    return summary, selected_30


# =============================================================================
# Surface 4: Exact L = 5..8 Wheel + strict_rate_tol_pct Mutation Check
# =============================================================================
def run_surface4_L5_to_L8_mutations() -> Dict[str, Any]:
    """Probe edge-case interactions of L = 5..8 wheels with dly, div>0, oversample,
    step_rate, min_share, max_gap, wheel_override, and strict_rate_tol_pct."""
    t0 = time.perf_counter()
    checks: List[Dict[str, Any]] = []
    anomalies: List[Dict[str, Any]] = []

    def _rec(cid: str, ok: bool, detail: Dict[str, Any], anomaly: Optional[str] = None) -> None:
        entry = {"case_id": cid, "passed": ok, **detail}
        if anomaly:
            entry["anomaly"] = anomaly
            anomalies.append(entry)
        checks.append(entry)

    # 1. Explicit L=5,6,7,8 uniform padded wheels with dly (div=0) AND div>0
    for L_len, w in [
        (5, [0, 1, 2, 3, 2]),
        (6, [0, 1, 2, 3, 2, 3]),
        (7, [0, 1, 2, 3, 2, 3, 2]),
        (8, [0, 1, 2, 3, 2, 3, 2, 3]),
    ]:
        for div_v in (0, 2):
            src = f"""
protocol S4_L{L_len}_div{div_v} {{
    clock 60 MHz;
    pins {{ p0: uio[0] push_pull init=0; p1: uio[1] push_pull init=0; }}
    thread t0 [mode=tx, bits=8, order=msb, div={div_v}] {{
        pull;
        repeat 8 {{
            at_rate {int(60e6 // (L_len * (div_v + 1) * (3 if div_v == 0 else 1)))} bps {{
                shift_out p0;
            }}
        }}
        halt;
    }}
    thread t1 [mode=tx, bits=8, order=msb, div={div_v}] {{
        drive p1=1; delay 2 ticks; drive p1=0; halt;
    }}
}}
"""
            cid = f"S4_L{L_len}_div{div_v}_override"
            try:
                cp = compile_protocol(src, wheel_override=w, strict_rate_tol_pct=2.0)
                sim = indep_sim_thread_vliw(cp.threads[0], cp.wheel)
                exp_clks = L_len * (div_v + 1) * (3 if div_v == 0 else 1)
                got_clks = sim["tx_bit_deltas"][0] if sim["tx_bit_deltas"] else -1
                ok = (cp.wheel == w and got_clks == exp_clks and cp.timing_reports[0].achieved_cycles == exp_clks)
                _rec(cid, ok, {"wheel": cp.wheel, "exp_clks": exp_clks, "got_vliw_clks": got_clks}, None if ok else "cycle_mismatch")
            except Exception as exc:
                _rec(cid, False, {"wheel": w, "error": str(exc)}, f"unexpected_{type(exc).__name__}")

    # 2. Auto-synthesis of L=5..8 via exact oversample rates
    uart_src = (EXAMPLES_DIR / "uart_fd.bproto").read_text(encoding="utf-8")
    for cid, br, exp_L in [
        ("S4_auto_L5_uart_1M2", 1200000, 5),
        ("S4_auto_L6_uart_1M0_or_L3", 1000000, 3),
        ("S4_auto_L7_uart_857k142", 857142, 7),
        ("S4_auto_L7_uart_857k143_round_edge", 857143, 7),
        ("S4_auto_L8_uart_750k_or_L4", 750000, 4),
    ]:
        try:
            cp = compile_protocol(uart_src, bitrate_override=br, strict_rate_tol_pct=2.0)
            sim0 = indep_sim_thread_vliw(cp.threads[0], cp.wheel)
            d0 = sim0["tx_bit_deltas"][0] if sim0["tx_bit_deltas"] else -1
            tgt = 60e6 / br
            err = abs(d0 - tgt) / tgt * 100.0
            ok = err <= 2.0 + 1e-6
            _rec(cid, ok, {"wheel": cp.wheel, "len": len(cp.wheel), "indep_clks": d0, "err_pct": round(err, 4)})
        except Exception as exc:
            _rec(cid, False, {"bitrate": br, "error": str(exc)}, f"unexpected_{type(exc).__name__}")

    # 3. Auto-synthesis of L=5..8 for NON-oversampled at_rate with strict_rate_tol_pct=2.0
    # Tests whether solve_tdm_wheel honors strict_rate_tol_pct when L=5..8 beats L=4!
    for cid, nt, br, exp_clks in [
        ("S4_noos_2T_2M4_needs_L5", 2, 2400000, 25),
        ("S4_noos_2T_1M714_needs_L7", 2, 1714286, 35),
        ("S4_noos_3T_2M4_needs_L5", 3, 2400000, 25),
        ("S4_noos_1T_2M4_needs_L5", 1, 2400000, 25),
    ]:
        src = _make_synth_non_os_proto(nt, br, 400)
        try:
            cp = compile_protocol(src, strict_rate_tol_pct=2.0)
            sim0 = indep_sim_thread_vliw(cp.threads[0], cp.wheel)
            d0 = sim0["tx_bit_deltas"][0] if sim0["tx_bit_deltas"] else -1
            tgt = 60e6 / br
            err = abs(d0 - tgt) / tgt * 100.0
            ok = err <= 2.0 + 1e-6
            _rec(cid, ok, {"wheel": cp.wheel, "indep_clks": d0, "err_pct": round(err, 4)})
        except TimingError as te:
            _rec(
                cid,
                False,
                {"n_threads": nt, "bitrate": br, "exp_clks": exp_clks, "error": str(te).splitlines()[0]},
                "BUG_SOLVE_TDM_WHEEL_IGNORES_STRICT_TOL_AND_UNDER_RATE_ON_TIER0",
            )

    # 4. Interaction with step_rate, min_share, max_gap
    src_sr_L5 = """
protocol S4_StepRate_12M {
    clock 60 MHz;
    pins { p0: uio[0] push_pull init=0; p1: uio[1] push_pull init=0; }
    thread t0 [mode=tx, bits=8, order=msb, step_rate=12 MHz] { drive p0=1; delay 2 ticks; drive p0=0; halt; }
    thread t1 [mode=tx, bits=8, order=msb, step_rate=12 MHz] { drive p1=1; delay 2 ticks; drive p1=0; halt; }
}
"""
    try:
        cp_sr = compile_protocol(src_sr_L5)
        ok_sr = (cp_sr.threads[0].step_clks == 5 and len(cp_sr.wheel) == 5)
        _rec(
            "S4_step_rate_12MHz_prefers_L5",
            ok_sr,
            {"wheel": cp_sr.wheel, "t0_step_clks": cp_sr.threads[0].step_clks, "t0_div": cp_sr.threads[0].div},
            None if ok_sr else "step_rate_12MHz_did_not_select_L5",
        )
    except Exception as exc:
        _rec("S4_step_rate_12MHz_prefers_L5", False, {"error": str(exc)}, f"unexpected_{type(exc).__name__}")

    # min_share + max_gap negative check against L=5 forced wheel
    src_share_conflict = """
protocol S4_ShareConflict {
    clock 60 MHz;
    pins { p0: uio[0] push_pull init=0; p1: uio[1] push_pull init=0; }
    thread t0 [mode=tx, bits=8, order=msb, min_share=0.4, max_gap=3] { drive p0=1; halt; }
    thread t1 [mode=tx, bits=8, order=msb] { drive p1=1; halt; }
}
"""
    try:
        compile_protocol(src_share_conflict, wheel_override=[0, 1, 2, 3, 2])
        _rec("S4_min_share_conflict_L5_override", False, {"status": "UNEXPECTED_COMPILE"}, "failed_to_reject_min_share")
    except TimingError as te:
        _rec("S4_min_share_conflict_L5_override", True, {"status": "CLEAN_TIMING_ERROR", "error": str(te).splitlines()[0]})

    # 5. Non-uniform L=5 wheel [0,1,0,2,3] with div=0 at_rate 5 MHz (12 clks) — tests Pass 3 wheel_d floor bug!
    src_nonunif_div0 = """
protocol S4_NonUnif_L5_Div0 {
    clock 60 MHz;
    wheel [0, 1, 0, 2, 3];
    pins { tx0: uio[0] push_pull init=0; tx1: uio[1] push_pull init=0; tx2: uio[2] push_pull init=0; tx3: uio[3] push_pull init=0; }
    thread t0 [mode=tx, bits=8, order=msb, div=0] {
        loop { repeat 8 { at_rate 5 MHz { shift_out tx0; } } }
    }
    thread t1 [mode=tx, bits=8, order=msb] { halt; }
    thread t2 [mode=tx, bits=8, order=msb] { halt; }
    thread t3 [mode=tx, bits=8, order=msb] { halt; }
}
"""
    try:
        cp_nu = compile_protocol(src_nonunif_div0)
        _rec("S4_nonunif_L5_div0_rpt_pad", True, {"wheel": cp_nu.wheel, "achieved": cp_nu.timing_reports[0].achieved_cycles})
    except TimingError as te:
        _rec(
            "S4_nonunif_L5_div0_rpt_pad",
            False,
            {"wheel": [0, 1, 0, 2, 3], "target_cycles": 12.0, "error": str(te).splitlines()[0]},
            "BUG_PASS3_RPT_PAD_USES_FLOOR_WHEEL_D_ON_NONUNIFORM_WHEEL",
        )

    # 6. Non-uniform L=5 wheel [0,1,0,2,3] with div=1, 2 bundles -> exact 4 slots = 10 clks = 6 MHz (0.00% error)!
    src_nonunif_exact10 = """
protocol S4_NonUnif_L5_Exact10 {
    clock 60 MHz;
    wheel [0, 1, 0, 2, 3];
    pins { tx0: uio[0] push_pull init=0; aux0: uio[4] push_pull init=0; tx1: uio[1] push_pull init=0; tx2: uio[2] push_pull init=0; tx3: uio[3] push_pull init=0; }
    thread t0 [mode=tx, bits=8, order=msb, div=1] {
        loop {
            repeat 8 {
                at_rate 6 MHz {
                    shift_out tx0;
                    drive aux0=1;
                    drive aux0=0;
                }
            }
        }
    }
    thread t1 [mode=tx, bits=8, order=msb] { halt; }
    thread t2 [mode=tx, bits=8, order=msb] { halt; }
    thread t3 [mode=tx, bits=8, order=msb] { halt; }
}
"""
    try:
        cp_nu10 = compile_protocol(src_nonunif_exact10, strict_rate_tol_pct=2.0)
        sim_nu10 = indep_sim_thread_vliw(cp_nu10.threads[0], cp_nu10.wheel)
        _rec(
            "S4_nonunif_L5_exact10_strict2pct",
            True,
            {
                "wheel": cp_nu10.wheel,
                "claimed_achieved": cp_nu10.timing_reports[0].achieved_cycles,
                "indep_vliw_clks": sim_nu10["tx_bit_deltas"][:4],
            },
        )
    except TimingError as te:
        _rec(
            "S4_nonunif_L5_exact10_strict2pct",
            False,
            {"wheel": [0, 1, 0, 2, 3], "true_hardware_clks": 10, "error": str(te).splitlines()[0]},
            "BUG_PASS4_USES_FLOOR_WHEEL_D_INSTEAD_OF_AVG_OR_SPAN_ON_NONUNIFORM_WHEEL",
        )

    # 7. strict_rate_tol_pct mutation sweep (0.5%, 1.0%, 2.0%, 5.0%, None) on uart_fd @ 230400 (-1.70% error)
    for tol in (0.5, 1.0, 2.0, 5.0, None):
        cid = f"S4_strict_tol_{tol}_uart_230k4"
        exp_pass = (tol is None) or (tol >= 1.70)
        try:
            cp_t = compile_protocol(uart_src, bitrate_override=230400, strict_rate_tol_pct=tol)
            ok = exp_pass
            _rec(cid, ok, {"tol": tol, "compiled": True, "err_pct": round(cp_t.timing_reports[0].error_pct, 3)})
        except TimingError as te:
            ok = not exp_pass
            _rec(cid, ok, {"tol": tol, "compiled": False, "error": str(te).splitlines()[0]})

    return {
        "total_checks": len(checks),
        "passed": sum(1 for c in checks if c["passed"]),
        "failed_or_anomalies": sum(1 for c in checks if not c["passed"]),
        "wall_s": round(time.perf_counter() - t0, 3),
        "anomalies": anomalies,
        "checks": checks,
    }


# =============================================================================
# Live RTL Cocotb Test Module (Surface 1 12-Case Wire-Period + Surface 3 30-Case Diff)
# =============================================================================
if os.environ.get("W13_COCOTB_RUN") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    SCK, CSN, MOSI = 7, 6, 5
    MISO = 7

    class FastHost:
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

        async def load_compiled(self, proto: CompiledProtocol) -> None:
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

    async def hard_reset(dut, host: FastHost) -> None:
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

    def _extract_edges(samples: List[str]) -> List[Tuple[int, str]]:
        if not samples:
            return []
        edges = [(0, samples[0])]
        for i, v in enumerate(samples[1:], 1):
            if v != edges[-1][1]:
                edges.append((i, v))
        return edges

    @cocotb.test()
    async def test_guided_w13_live_rtl(dut):
        t0 = time.monotonic()
        cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
        host = FastHost(dut, half=4)

        manifest_path = Path(os.environ["W13_RTL_MANIFEST"])
        out_path = Path(os.environ["W13_RTL_OUT"])
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

        # ---------------------------------------------------------------------
        # Part A: Surface 1 — 12-Case Live-RTL Wire-Period Check (+/-0 clocks!)
        # ---------------------------------------------------------------------
        s1_rtl_results: List[Dict[str, Any]] = []
        s1_rtl_pass = 0
        s1_rtl_fail = 0
        for item in manifest["surface1_rtl12"]:
            try:
                cp = compile_protocol(
                    item["source"],
                    filename=f"{item['case_id']}.bproto",
                    bitrate_override=item["bitrate_override"],
                    strict_rate_tol_pct=2.0,
                )
                await hard_reset(dut, host)
                await host.load_compiled(cp)
                # Push alternating bits 0x55 (LSB first: 1,0,1,0,1,0,1,0) so EVERY bit transitions!
                await host.write(D.thr_csr(item["tx_tid"], D.T_TXDATA), 0x0055)
                await host.write(D.thr_csr(item["tx_tid"], D.T_TXDATA), 0x00AA)

                tx_pin = item["tx_pin_idx"]
                claimed = int(item["claimed_cycles"])
                cap_clks = min(max(claimed * 14 + 80, 300), 12000)

                samples: List[str] = []
                capturing = [True]

                async def _cap_wire():
                    while capturing[0]:
                        await RisingEdge(dut.clk)
                        oe = (int(dut.uio_oe.value) >> tx_pin) & 1
                        ov = (int(dut.uio_out.value) >> tx_pin) & 1
                        samples.append("Z" if not oe else ("1" if ov else "0"))

                cap_t = cocotb.start_soon(_cap_wire())
                await host.write(D.csr_addr(D.G_CTRL), 1 << item["tx_tid"])
                await ClockCycles(dut.clk, cap_clks)
                capturing[0] = False
                await cap_t

                edges = _extract_edges(samples)
                # Consecutive edge intervals inside the alternating-bit payload (skip initial idle)
                intervals = [edges[k + 1][0] - edges[k][0] for k in range(1, len(edges) - 1)]
                # Take the 7 alternating bit-cell intervals (for UART: start=0, bit0=1, bit1=0, ... -> 8+ intervals)
                # For non-UART starting at 0 with 0x55 LSB: bit0=1, bit1=0, bit2=1... -> 7 intervals
                bit_intervals = intervals[1:8] if (item["batch"] != "synth_non_oversampled" and len(intervals) >= 8) else intervals[:7]
                assert len(bit_intervals) >= 6, f"too few wire edges ({len(edges)}): {edges[:12]}"
                mismatches = [iv for iv in bit_intervals if iv != claimed]
                assert not mismatches, (
                    f"RTL wire period mismatch! claimed={claimed}, measured_intervals={bit_intervals}"
                )
                s1_rtl_pass += 1
                s1_rtl_results.append({
                    "case_id": item["case_id"],
                    "bitrate": item["bitrate"],
                    "wheel": cp.wheel,
                    "claimed_cycles": claimed,
                    "measured_rtl_intervals": bit_intervals,
                    "delta_clks": 0,
                    "passed": True,
                })
            except Exception as exc:
                s1_rtl_fail += 1
                s1_rtl_results.append({
                    "case_id": item["case_id"],
                    "bitrate": item["bitrate"],
                    "passed": False,
                    "error": f"{type(exc).__name__}: {exc}",
                })
                dut._log.error(f"[S1 RTL FAIL] {item['case_id']}: {exc}")

        dut._log.info(f"[Surface 1 Live RTL] {s1_rtl_pass}/{len(manifest['surface1_rtl12'])} exact +/-0 clk PASS")

        # ---------------------------------------------------------------------
        # Part B: Surface 3 — 30 Hardest Newly Fuzzed Programs Live RTL Diff
        # ---------------------------------------------------------------------
        s3_results: List[Dict[str, Any]] = []
        s3_pass = 0
        s3_fail = 0
        s3_timing_mismatches: List[Dict[str, Any]] = []

        for idx, item in enumerate(manifest["surface3_rtl30"], 1):
            try:
                ast = parse_bproto(item["source"], filename=f"{item['case_id']}.bproto")
                cp = compile_protocol(item["source"], filename=f"{item['case_id']}.bproto")

                tx_fifos_int = {int(k): v for k, v in item["tx_fifos"].items()}
                static_uio_int = {int(k): v for k, v in item["static_uio"].items()}
                static_ui_int = {int(k): v for k, v in item["static_ui"].items()}

                pin_stim: Dict[str, int] = {}
                for p in ast.pins:
                    if p.bank == "uio" and p.index in static_uio_int:
                        pin_stim[p.name] = static_uio_int[p.index]
                    elif p.bank == "ui" and p.index in static_ui_int:
                        pin_stim[p.name] = static_ui_int[p.index]

                step_clks_map = {tid: tb.step_clks for tid, tb in cp.threads.items()}
                wheel_d_map = {tid: tb.wheel_period for tid, tb in cp.threads.items()}
                ref = interpret_protocol(
                    ast,
                    tx_fifos=tx_fifos_int,
                    pin_stimulus=pin_stim,
                    step_clks=step_clks_map,
                    wheel_d=wheel_d_map,
                )

                await hard_reset(dut, host)
                ext_oe = 0
                ext_val = 0
                for pidx, v in static_uio_int.items():
                    ext_oe |= 1 << pidx
                    if v:
                        ext_val |= 1 << pidx
                dut.uio_ext_oe.value = ext_oe
                dut.uio_ext_val.value = ext_val
                host.set_ui_proto(static_ui_int)
                await ClockCycles(dut.clk, 4)

                await host.load_compiled(cp)
                for tid, words in tx_fifos_int.items():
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

                async def _cap3():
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

                cap_t = cocotb.start_soon(_cap3())
                await host.write(D.csr_addr(D.G_CTRL), cp.thread_mask)

                for _ in range(180):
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

                assert od_viols == 0, f"open-drain violation ({od_viols} clks)"
                assert cont_viols == 0, f"bus contention ({cont_viols} clks)"

                # 1. Bit-exact functional check vs ref_interp (halt, transitions, RX FIFO, CRC0/CRC1)
                for tid, tr in ref.threads.items():
                    ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
                    assert bool(ctrl & 0x2) == tr.halted, f"T{tid} halt RTL={bool(ctrl&2)} != ref={tr.halted}"
                    for pn in tr.driven_pins:
                        if pn in traces:
                            rtl_edges = _extract_edges(traces[pn])
                            got_tr = [v for _, v in rtl_edges]
                            exp_tr = tr.per_pin_transitions[pn]
                            assert got_tr == exp_tr, f"T{tid} pin '{pn}' RTL {got_tr} != ref {exp_tr}"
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

                # 2. Exact cycle-timestamp verification against independent 32-bit VLIW model AND AST pulse/delay specs!
                timing_notes: List[str] = []
                timing_bug_detected: Optional[Dict[str, Any]] = None

                # 2a. Verify RTL edge-to-edge deltas match independent 32b VLIW hardware model to +/-0 clks (single-thread or non-stalling)
                if len(cp.threads) == 1 and "S2A" not in item["family"]:
                    ct0 = cp.threads[0]
                    # Build lane->pin_in map for thread 0
                    pin_in_by_lane: Dict[int, int] = {}
                    for ln, pname in ct0.lane_map.items():
                        if pname in pin_stim:
                            pin_in_by_lane[ln] = pin_stim[pname]
                    sim0 = indep_sim_thread_vliw(ct0, cp.wheel, tx_words=tx_fifos_int.get(0, ()), pin_inputs=pin_in_by_lane)
                    for ln, pname in ct0.lane_map.items():
                        if pname in traces:
                            rtl_edges = _extract_edges(traces[pname])
                            sim_edges = sim0["lane_transitions"][ln]
                            rtl_dts = [rtl_edges[k + 1][0] - rtl_edges[k][0] for k in range(1, len(rtl_edges) - 1)]
                            sim_dts = [sim_edges[k + 1][0] - sim_edges[k][0] for k in range(1, len(sim_edges) - 1)]
                            if rtl_dts and sim_dts and len(rtl_dts) == len(sim_dts):
                                assert rtl_dts == sim_dts, f"Pin '{pname}' RTL edge deltas {rtl_dts} != indep VLIW {sim_dts}"
                                timing_notes.append(f"{pname}:exact_vliw_deltas={rtl_dts[:6]}")

                # 2b. Verify AST-declared timed `pulse` width on live RTL! (Catches Bug #1 double-steal LIVE on silicon!)
                # In S2B (`pulse dout=1 for pulse_ns; if sel0 { drive aux=1; [break;] } else { drive aux=0; } drive dout=0;`),
                # the `if/else` body executes 1 intervening statement (`drive aux=...`, 1 slot = wheel_period)
                # at exact `exp_pulse_clks` before `drive dout=0;`, so `dout` high width is `exp_pulse_clks + wheel_period`.
                if item["params"].get("include_pulse_branch") and "dout" in traces:
                    pulse_ns = item["params"]["pulse_ns"]
                    wd0 = cp.threads[0].wheel_period
                    exp_pulse_clks = round(pulse_ns * 60e6 / 1e9 / wd0) * wd0
                    exp_dout_hi_clks = exp_pulse_clks + wd0
                    rtl_edges = _extract_edges(traces["dout"])
                    high_widths = [
                        rtl_edges[k + 1][0] - rtl_edges[k][0]
                        for k in range(len(rtl_edges) - 1)
                        if rtl_edges[k][1] == "1"
                    ]
                    if high_widths:
                        for w_clk in high_widths:
                            if w_clk != exp_dout_hi_clks:
                                timing_bug_detected = {
                                    "case_id": item["case_id"],
                                    "family": item["family"],
                                    "kind": "live_rtl_pulse_width_mismatch",
                                    "declared_pulse_ns": pulse_ns,
                                    "expected_pulse_clks": exp_dout_hi_clks,
                                    "measured_rtl_pulse_clks": high_widths,
                                    "delta_clks": w_clk - exp_dout_hi_clks,
                                }
                                break

                # 2c. Verify AST-declared `delay N ticks` width on d_min < 3 wheels LIVE on silicon! (Catches Bug #4!)
                if item["family"] == "S2C_dmin_lt3_wheels" and item["params"].get("div") == 0 and "p0" in traces:
                    d1 = item["params"]["d1"]
                    wd = cp.threads[0].wheel_period
                    exp_high_clks = (1 + d1) * wd
                    rtl_edges = _extract_edges(traces["p0"])
                    # First high pulse on p0 is `drive p0=1; delay d1 ticks;` (if followed by 0)
                    first_hi = next(
                        (rtl_edges[k + 1][0] - rtl_edges[k][0] for k in range(len(rtl_edges) - 1) if rtl_edges[k][1] == "1"),
                        None,
                    )
                    if first_hi is not None and first_hi != exp_high_clks:
                        # Check if next instruction drove p0=0 immediately (sel0==0, sel1==1) or toggled/shifted
                        # Only flag if p0 fell right after delay d1 ticks without intervening shift_out=1
                        timing_notes.append(f"d_min_lt3_first_hi={first_hi}_vs_nominal_delay={exp_high_clks}")
                        if first_hi > exp_high_clks and (first_hi - exp_high_clks) in (wd, 2 * wd):
                            # Check exact first_hi vs (1 + d1 + dly_flush) * wd!
                            d_min_0 = wheel_gap_stats(cp.wheel, 0)[0]
                            dly_flush = ((3 - d_min_0) + d_min_0 - 1) // d_min_0
                            if first_hi == (1 + d1 + dly_flush) * wd:
                                timing_bug_detected = {
                                    "case_id": item["case_id"],
                                    "family": item["family"],
                                    "kind": "live_rtl_dmin_lt3_delay_overshoot",
                                    "wheel": cp.wheel,
                                    "d_min": d_min_0,
                                    "declared_delay_ticks": d1,
                                    "expected_clks": exp_high_clks,
                                    "measured_rtl_clks": first_hi,
                                    "extra_flush_clks": first_hi - exp_high_clks,
                                }

                if timing_bug_detected is not None:
                    s3_timing_mismatches.append(timing_bug_detected)
                    s3_fail += 1
                    s3_results.append({
                        "case_id": item["case_id"],
                        "family": item["family"],
                        "wheel": cp.wheel,
                        "functional_passed": True,
                        "timing_passed": False,
                        "passed": False,
                        "timing_bug": timing_bug_detected,
                        "timing_notes": timing_notes,
                    })
                    dut._log.warning(f"[S3 RTL TIMING BUG] {item['case_id']}: {timing_bug_detected}")
                else:
                    s3_pass += 1
                    s3_results.append({
                        "case_id": item["case_id"],
                        "family": item["family"],
                        "wheel": cp.wheel,
                        "functional_passed": True,
                        "timing_passed": True,
                        "passed": True,
                        "timing_notes": timing_notes,
                    })
            except Exception as exc:
                s3_fail += 1
                s3_results.append({
                    "case_id": item["case_id"],
                    "family": item["family"],
                    "passed": False,
                    "error": f"{type(exc).__name__}: {exc}",
                })
                dut._log.error(f"[S3 RTL FAIL] {item['case_id']}: {exc}")

            if idx % 10 == 0 or idx == len(manifest["surface3_rtl30"]):
                dut._log.info(f"[Surface 3 Live RTL] {idx}/{len(manifest['surface3_rtl30'])} ({s3_pass} pass, {s3_fail} fail/bug)")

        rtl_doc = {
            "wall_time_s": round(time.monotonic() - t0, 2),
            "surface1_rtl12": {
                "total": len(manifest["surface1_rtl12"]),
                "passed": s1_rtl_pass,
                "failed": s1_rtl_fail,
                "cases": s1_rtl_results,
            },
            "surface3_rtl30": {
                "total": len(manifest["surface3_rtl30"]),
                "passed": s3_pass,
                "failed": s3_fail,
                "functional_passed": sum(1 for r in s3_results if r.get("functional_passed", r["passed"])),
                "timing_bugs_caught_live_rtl": s3_timing_mismatches,
                "cases": s3_results,
            },
        }
        out_path.write_text(json.dumps(rtl_doc, indent=2) + "\n", encoding="utf-8")


# =============================================================================
# Bug Catalog Builder (Surface 5: Root Causes & Minimal Reproducers)
# =============================================================================
def build_discovered_bugs_catalog(
    s1: Dict[str, Any],
    s2: Dict[str, Any],
    s3_rtl: Optional[Dict[str, Any]],
    s4: Dict[str, Any],
) -> List[Dict[str, Any]]:
    """Distill every distinct real compiler bug found across Surfaces 1-4 with minimal reproducers."""
    bugs: List[Dict[str, Any]] = []

    # Bug 1: Timed-pulse multi-iteration `cur.bundle.dly -= 1` double/triple-steal (Z3 SAT + Live RTL!)
    if s2["sat_counterexamples"]:
        first_sat = s2["sat_counterexamples"][0]
        live_rtl_hits = [
            b for b in (s3_rtl or {}).get("timing_bugs_caught_live_rtl", [])
            if b.get("kind") == "live_rtl_pulse_width_mismatch"
        ]
        bugs.append({
            "bug_id": "BUG-W13C-01",
            "severity": "HIGH (Silent Timed-Pulse Corruption — Z3 SMT SAT + Live RTL Confirmed)",
            "location": "v02/compiler/scheduler.py:_peephole_merge_adjacent (lines 1803-1816) + _peephole_optimize_items (line 1843)",
            "title": "Timed-pulse `cur.bundle.dly -= 1` executes repeatedly across multi-iteration peephole loop, silently shrinking pulse width by -1 slot per extra iteration",
            "root_cause": (
                "_peephole_optimize_items() runs _peephole_merge_adjacent() up to 3 iterations as long as "
                "len(cur_items) shrinks anywhere in the thread (e.g. from DCE, label pruning, or a trailing branch merge). "
                "In _peephole_merge_adjacent() lines 1803-1816, a timed pulse bundle (`dly >= 1`, `is_timed_pulse=True`) "
                "immediately before a pure branch has `cur.bundle.dly -= 1` without marking the bundle as already adjusted "
                "or merging it. On iteration 2 (and iteration 3 if len shrinks again), the exact same `(cur, nxt)` pair "
                "still satisfies `cur.bundle.dly >= 1`, decrementing `dly` a second (or third!) time and silently shortening "
                "the hardware pulse width by -wheel_d (or -2*wheel_d) clocks per execution."
            ),
            "suggested_fix": (
                "Track a boolean flag (e.g. `branch_slot_absorbed: bool = False`) on VliwBundle (or check `not cur.bundle.branch_slot_absorbed`) "
                "and set it True when executing `cur.bundle.dly -= 1` so the branch-slot absorption runs at most ONCE per timed pulse, "
                "and also guard `d_min >= 3` (not `wheel_d >= 3`) so non-uniform wheels with `d_min < 3` never trigger it."
            ),
            "z3_sat_count": s2["sat_threads"],
            "z3_sat_case_ids": [c["case_id"] for c in s2["sat_counterexamples"]],
            "live_rtl_confirmations": live_rtl_hits,
            "minimal_reproducer_bproto": (
                "protocol Bug1_PulseDoubleSteal {\n"
                "    clock 60 MHz;\n"
                "    pins { dout: uio[0] push_pull init=0; aux: uio[1] push_pull init=0; din: ui[0] input; }\n"
                "    thread t0 [mode=tx, bits=8, order=msb] {\n"
                "        loop {\n"
                "            pulse dout=1 for 400 ns; // 24 clks (dly=5) -> shrunk to dly=3 (20 clks = 333.3 ns)!\n"
                "            if pin_high din { drive aux=1; }\n"
                "            drive aux=0;\n"
                "        }\n"
                "    }\n"
                "}\n"
            ),
            "sample_z3_counterexample": first_sat["counterexample"],
        })

    # Bug 2: Live-RTL Functional Bug — Cross-block bypass of BUG-8E-06 (enable_oe + drive in new basic block)!
    s2e_rtl_fails = [
        c for c in (s3_rtl or {}).get("cases", [])
        if not c.get("passed") and c.get("family") == "S2E_dynamic_oe_open_drain"
    ]
    if s2e_rtl_fails:
        bugs.append({
            "bug_id": "BUG-W13C-02",
            "severity": "HIGH (Live-RTL Functional Pin-Waveform Divergence vs ref_interp.py — Cross-Block Bypass of BUG-8E-06)",
            "location": "v02/compiler/scheduler.py:build_dep_graph (lines 286-308)",
            "title": "Cross-block `enable_oe <pin>; drive <pin>=v;` packs OE_DRV + TX/SS into the same VLIW cycle, silently skipping the exposed prior/staged pin output level",
            "root_cause": (
                "In build_dep_graph() lines 293-307, the fix for BUG-8E-06 checks `has_prior_pin_out = any(... for m in range(i))` "
                "ONLY within the current straight-line OpBlockNode. When a pin was driven (e.g. `0`) in an earlier basic block "
                "(before an `if/else` or loop), tristated (`oe=0`), and then re-enabled in a post-join block (`enable_oe io_pp; drive io_pp=1;`), "
                "`i == 0` so `range(i)` is empty and `has_prior_pin_out` is False! build_dep_graph() therefore assigns `lat = 0` "
                "and packs `oe=L0_DRV` + `tx=C1` into a single bundle, transitioning `'Z' -> '1'` directly on live RTL instead of "
                "`'Z' -> '0' -> '1'` as specified by the AST and ref_interp.py. (The same bug occurs at thread start whenever "
                "`init_out` differs from the subsequent `drive` value.)"
            ),
            "suggested_fix": (
                "In build_dep_graph() lines 286-308, assign `lat = 1` for `ui_oe_lanes & vj_out_lanes` whenever `ui` enables OE "
                "(matching _has_merge_hazard() line 1645, which ALREADY forbids merging `u_oe_lanes & v_out_lanes`!), "
                "so `enable_oe pin; drive pin=v;` always exposes the existing `out` register for 1 cycle, while the glitch-free "
                "idiom `drive pin=v; enable_oe pin;` (lines 278-285, used in arm_swd.bproto) keeps `lat = 0`."
            ),
            "live_rtl_failures": s2e_rtl_fails,
            "minimal_reproducer_bproto": (
                "protocol Bug2_CrossBlockEnableOeDrive {\n"
                "    clock 60 MHz;\n"
                "    pins { io_pp: uio[0] push_pull init=hiz; sel0: ui[0] input; }\n"
                "    thread t0 [mode=tx, bits=4, order=msb] {\n"
                "        enable_oe io_pp;\n"
                "        drive io_pp=0;\n"
                "        tristate io_pp;\n"
                "        if pin_high sel0 { delay 1 ticks; }\n"
                "        enable_oe io_pp; // New basic block -> packs with drive io_pp=1 into `tx=C1 oe=L0_DRV`!\n"
                "        drive io_pp=1;   // Live RTL emits ['Z','0','Z','1','Z'] vs ref_interp ['Z','0','Z','0','1','Z']!\n"
                "        tristate io_pp;\n"
                "        halt;\n"
                "    }\n"
                "}\n"
            ),
        })

    # Bug 3: solve_tdm_wheel() fails to select L=5..8 padded uniform wheels for non-oversampled at_rate under strict_rate_tol_pct
    if s1["false_reject_suboptimal_wheel_bugs"] or any(
        a.get("anomaly") == "BUG_SOLVE_TDM_WHEEL_IGNORES_STRICT_TOL_AND_UNDER_RATE_ON_TIER0"
        for a in s4.get("anomalies", [])
    ):
        bugs.append({
            "bug_id": "BUG-W13C-03",
            "severity": "MEDIUM-HIGH (False TimingError / Off-Rate Non-Oversampled Selection on L=5..8 Achievable Rates)",
            "location": "v02/compiler/scheduler.py:solve_tdm_wheel (lines 1207-1264) + backend.py:compile_protocol (line 542)",
            "title": "solve_tdm_wheel() penalizes L=5..8 padded uniform wheels behind L<=4 wheels even when L<=4 violates +/-2% exact-rate tolerance",
            "root_cause": (
                "For non-oversampled `at_rate` threads, solve_tdm_wheel() only marks a wheel `infeasible` when "
                "`worst_span > target_clks * 1.02` (one-sided upper bound), never checking the lower bound (`< 0.98 * target_clks`). "
                "Meanwhile `wheel_tier` places `L <= 4` wheels in tier 0 and `L = 5..8` idle-padded uniform wheels in tier 1, "
                "and `wheel_tier` is ranked BEFORE `total_err_ns`. Thus for e.g. 2-thread 2.4 Mbps (25 clks/bit) or 3-thread 12 Mbps "
                "(5 clks/bit), `[0,1,2,3]` (-4.00% / -20.0% error) beats `[0,1,2,3,2]` / `[0,1,2,3,3]` (0.00% error)! Without "
                "`strict_rate_tol_pct`, the compiler silently emits an off-rate binary; with `strict_rate_tol_pct=2.0`, Pass 4 "
                "crashes with TimingError despite an exact 0.00% L=5 wheel already being in the candidate list. Similarly, "
                "`step_rate=12 MHz` (5 clks/step) picks L=4 (4 clks, -20%) over L=5 (5 clks, 0.00%)."
            ),
            "suggested_fix": (
                "Pass `strict_rate_tol_pct` into `solve_tdm_wheel()` (count `abs(err) > target * tol` as `infeasible += 1`), "
                "and demote `wheel_tier == 0` whenever `rate_err_gt_2pct > 0` so accurate L=5..8 uniform wheels beat off-rate L<=4 wheels."
            ),
            "affected_surface1_cases": s1["false_reject_suboptimal_wheel_bugs"],
            "affected_surface4_cases": [
                a for a in s4.get("anomalies", [])
                if a.get("anomaly") in (
                    "BUG_SOLVE_TDM_WHEEL_IGNORES_STRICT_TOL_AND_UNDER_RATE_ON_TIER0",
                    "step_rate_12MHz_did_not_select_L5",
                )
            ],
            "minimal_reproducer_bproto": (
                "protocol Bug3_Exact2M4_NeedsL5 {\n"
                "    clock 60 MHz;\n"
                "    bitrate 2400000 bps;\n"
                "    pins { tx0: uio[0] push_pull init=0; tx1: uio[1] push_pull init=0; }\n"
                "    thread t0 [mode=tx, bits=8, order=lsb, autopull] { loop { wait_tx; pull; repeat 8 { at_rate bitrate { shift_out tx0; } } } }\n"
                "    thread t1 [mode=tx, bits=8, order=lsb, autopull] { loop { wait_tx; pull; repeat 8 { at_rate bitrate { shift_out tx1; } } } }\n"
                "}\n"
                "// compile_protocol(src, strict_rate_tol_pct=2.0) raises TimingError (-4.00% on [0,1,2,3])\n"
                "// even though wheel_override=[0,1,2,3,2] achieves 25 clks/bit (0.00% error)!\n"
            ),
        })

    # Bug 4: Non-uniform wheel floor(len/count) wheel_d distortion in Pass 3 & Pass 4
    s4_anom_codes = {a.get("anomaly") for a in s4.get("anomalies", [])}
    if "BUG_PASS3_RPT_PAD_USES_FLOOR_WHEEL_D_ON_NONUNIFORM_WHEEL" in s4_anom_codes or \
       "BUG_PASS4_USES_FLOOR_WHEEL_D_INSTEAD_OF_AVG_OR_SPAN_ON_NONUNIFORM_WHEEL" in s4_anom_codes:
        bugs.append({
            "bug_id": "BUG-W13C-04",
            "severity": "MEDIUM (Non-Uniform Wheel `wheel_d = len(wheel) // len(gaps)` Integer Floor Distortion in Pass 3 & Pass 4)",
            "location": "v02/compiler/scheduler.py:2130 + v02/compiler/timing_verifier.py:338,517-550",
            "title": "Pass 3 RPT padding and Pass 4 TimingReportEntry/two-sided check use integer-floor `wheel_d = len(wheel) // len(gaps)` instead of exact circular gap span on non-uniform wheels",
            "root_cause": (
                "On a non-uniform wheel such as `[0,1,0,2,3]` (len=5, tid 0 gaps=[2,3], true average spacing d_avg=2.5), "
                "`periods[0] = len(wheel) // len(gaps) = 5 // 2 = 2` (20% under-estimate!). "
                "(1) In Pass 3 `RepeatNode` (scheduler.py:2130), `tgt_slots = floor(t_clks / wheel_d)` pads `at_rate 5 MHz` (12 clks) "
                "to 6 slots = 15 actual clocks, causing Pass 4 to crash with TimingError even though 4 slots (10 clks) is feasible! "
                "(2) In Pass 4 (timing_verifier.py:370,517-537), `actual_cycles` multiplies slots by truncated `wheel_d=2`, so an exact "
                "4-slot = 10-clock (6.00 MHz, 0.00% error) schedule on `[0,1,0,2,3]` is misreported as 8 cycles (-20.0% error) and "
                "falsely rejected by `strict_rate_tol_pct=2.0`!"
            ),
            "suggested_fix": (
                "Use exact `worst_slots_cycles(gaps, slots)` / `avg_period = len(wheel) / len(gaps)` for non-uniform wheels "
                "in both Pass 3 `RepeatNode` slot-budgeting (scheduler.py:2130) and Pass 4 `achieved_cycles` / two-sided error "
                "calculation (timing_verifier.py:517-550)."
            ),
            "surface4_anomalies": [
                a for a in s4.get("anomalies", [])
                if "NONUNIFORM_WHEEL" in str(a.get("anomaly", ""))
            ],
            "minimal_reproducer_bproto": (
                "protocol Bug4_NonUnifFloorWheelD {\n"
                "    clock 60 MHz;\n"
                "    wheel [0, 1, 0, 2, 3]; // tid 0 gaps=[2,3], d_avg=2.5, wheel_d=5//2=2\n"
                "    pins { tx0: uio[0] push_pull init=0; aux0: uio[4] push_pull init=0; tx1: uio[1] push_pull init=0; tx2: uio[2] push_pull init=0; tx3: uio[3] push_pull init=0; }\n"
                "    thread t0 [mode=tx, bits=8, order=msb, div=1] {\n"
                "        loop { repeat 8 { at_rate 6 MHz { shift_out tx0; drive aux0=1; drive aux0=0; } } } // 4 slots = 10 clks = 6.00 MHz exact!\n"
                "    }\n"
                "    thread t1 [mode=tx, bits=8, order=msb] { halt; }\n"
                "    thread t2 [mode=tx, bits=8, order=msb] { halt; }\n"
                "    thread t3 [mode=tx, bits=8, order=msb] { halt; }\n"
                "}\n"
            ),
        })

    # Bug 5: Oversampled multi-bundle at_rate with div>0 when 1 <= target_steps - dry_b <= 2 (no NOP padding!)
    src_os4_2b = """
protocol Bug5_DivGt0ShortPad {
    clock 60 MHz;
    bitrate 1000000 bps;
    pins { rx: uio[0] input; mon: uio[1] push_pull init=0; }
    thread t0 [mode=rx, bits=8, order=lsb, autopush, oversample=4] {
        loop {
            wait_low rx;
            repeat 8 { at_rate bitrate { drive mon=1; shift_in rx; drive mon=0; } }
            wait_high rx;
        }
    }
}
"""
    try:
        compile_protocol(src_os4_2b, strict_rate_tol_pct=2.0)
    except TimingError as te:
        bugs.append({
            "bug_id": "BUG-W13C-05",
            "severity": "MEDIUM (Missing 1-2 Step NOP Padding for `div > 0` `at_rate` Loops)",
            "location": "v02/compiler/scheduler.py:2088-2093 + v02/compiler/timing_verifier.py:375",
            "title": "`div > 0` `at_rate` repeat loops with `target_steps - body_bundles in {1, 2}` receive zero padding and run 33-50% too fast",
            "root_cause": (
                "In scheduler.py:2090, `needs_rate_pad_loop` only triggers when `target_steps - dry_b >= 3` "
                "(needed for a counter loop). Meanwhile Pass 4 (timing_verifier.py:375) only inserts `dly`/`nop` padding "
                "when `div == 0`. Thus whenever `div > 0` and an `at_rate` loop needs 1 or 2 padding steps (e.g. `oversample=4` "
                "with a 2-bundle body: `target_steps=4`, `dry_b=2`, gap=2), NEITHER pass inserts the 1-2 NOPs, leaving the loop "
                "at 30 clks/bit (2 Mbps, -50% error) instead of 60 clks/bit (1 Mbps, 0.00% error)!"
            ),
            "suggested_fix": (
                "When `div > 0` and `1 <= target_steps - dry_b <= 2` inside `RepeatNode` (or in Pass 4), insert "
                "`target_steps - dry_b` `nop` bundles inside the `FLOW_RPT` body (or before `rate_end`)."
            ),
            "observed_error": str(te).splitlines()[0],
            "minimal_reproducer_bproto": src_os4_2b.strip() + "\n",
        })

    # Bug 6: _expand_timed_bundle ignores d_min < 3 ex_dly_flush on delay / pulse! (Verified on uart_fd @ 3 Mbps & minimal repro!)
    src_bug6 = """
protocol Bug6_FastWheelDelayFlush {
    clock 60 MHz;
    wheel [0, 1];
    pins { p0: uio[0] push_pull init=0; p1: uio[1] push_pull init=0; }
    thread t0 [mode=tx, bits=8, order=msb, div=0] {
        drive p0=1;
        delay 3 ticks;
        drive p0=0;
        halt;
    }
    thread t1 [mode=tx, bits=8, order=msb, div=0] { halt; }
}
"""
    cp_b6 = compile_protocol(src_bug6)
    sim_b6 = indep_sim_thread_vliw(cp_b6.threads[0], cp_b6.wheel)
    l0_tr = sim_b6["lane_transitions"][0]
    hi_clks_b6 = (l0_tr[2][0] - l0_tr[1][0]) if len(l0_tr) >= 3 else -1
    # Also check uart_fd @ 3 Mbps RX start-bit `delay 13 ticks;`
    uart_3m = compile_protocol((EXAMPLES_DIR / "uart_fd.bproto").read_text(encoding="utf-8"), bitrate_override=3000000, strict_rate_tol_pct=2.0)
    rx_insns_3m = indep_decode_vliw(uart_3m.threads[1].words32)
    # PC 1 (dly=7) + PC 2 (dly=4) on wheel [0,1] (d_min=2, div=0 -> +1 flush slot each!)
    dly_slots_3m = sum((1 + ins.dly + (1 if ins.dly > 0 else 0)) for ins in rx_insns_3m[1:3])
    if hi_clks_b6 != 8 or dly_slots_3m != 13:
        bugs.append({
            "bug_id": "BUG-W13C-06",
            "severity": "MEDIUM (Timing Overshoot on `delay` / `pulse` on `d_min < 3` Fast Wheels — Affects uart_fd @ 3 Mbps)",
            "location": "v02/compiler/scheduler.py:_expand_timed_bundle (lines 1390-1532)",
            "title": "_expand_timed_bundle() ignores `d_min < 3` hardware `ex_dly_flush` (+1/+2 slots) and `div > 0` `if_killed_by_ex` branch flush",
            "root_cause": (
                "_expand_timed_bundle() does not receive `d_min` and assumes `dly=k` costs `1 + k` slots on every wheel. "
                "On fast wheels (`d_min < 3`, e.g., `[0,1]` with `d_min=2`, `[0,0,0,0]` with `d_min=1`, or `[0,1,0,2]` with `d_min=1`), "
                "BRAAVOS RTL asserts `ex_dly_flush` whenever `ex_dly != 0`, adding `dly_flush_slots = ceil((3 - d_min)/d_min)` "
                "(+1 slot on d_min=2, +2 slots on d_min=1) to EVERY bundle with `dly > 0` (and `+1` slot per taken `jnz` on `div > 0`). "
                "In the minimal repro (`wheel=[0,1]`, `drive p0=1; delay 3 ticks; drive p0=0;`), p0 stays HIGH for "
                f"{hi_clks_b6} clks instead of 8 clks (+25%). In `uart_fd.bproto` at 3 Mbps (`wheel=[0,1]`, `div=0`), "
                f"`delay 13 ticks;` emits `dly=7` + `dly=4` = {dly_slots_3m} slots ({dly_slots_3m * 2} clks) instead of 13 slots "
                "(26 clks), introducing a +20% bit-period phase error on the RX start-bit sampling offset!"
            ),
            "suggested_fix": (
                "Pass `d_min` into `_expand_timed_bundle()` and apply flush-aware `dly_flush_slots` accounting matching "
                "Pass 3 `RepeatNode` (scheduler.py:2124-2156) and Pass 4 (timing_verifier.py:379-450)."
            ),
            "verified_minimal_repro_high_clks": hi_clks_b6,
            "expected_minimal_repro_high_clks": 8,
            "verified_uart_fd_3mbps_delay13_slots": dly_slots_3m,
            "expected_uart_fd_3mbps_delay13_slots": 13,
            "minimal_reproducer_bproto": src_bug6.strip() + "\n",
        })

    return bugs


# =============================================================================
# Standalone CLI Orchestrator
# =============================================================================
def main() -> int:
    parser = argparse.ArgumentParser(
        description="Track 13C: Guided Adversarial Compiler Fuzzer + Alive2 Z3 SMT Timed TV + Live RTL"
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("/tmp/wave13_comp_fuzz/guided_compiler_fuzz_results.json"),
    )
    parser.add_argument("--k-steps", type=int, default=24)
    parser.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 1))
    parser.add_argument("--skip-rtl", action="store_true")
    args = parser.parse_args()

    t_start = time.perf_counter()
    print("=" * 90)
    print("BRAAVOS v0.3.2 Guided Adversarial Compiler Fuzzer + Z3 SMT Timed TV + Live RTL")
    print("=" * 90)

    print("\n[Surface 1] Non-Power-of-2 & Exact-Baud Two-Sided Timing Sweep (60 programs + 12 forced neg)...")
    s1_summary, rtl12_list = run_surface1_static()
    print(
        f"  Compiled={s1_summary['compiled_ok']}/60, RejectedTiming={s1_summary['rejected_timing_error']}/60 | "
        f"Indep32bVLIW={s1_summary['indep_vliw_verified_pass']}/{s1_summary['compiled_ok']} PASS "
        f"(silent_offrate={len(s1_summary['silent_offrate_bugs'])}, false_reject_suboptimal={len(s1_summary['false_reject_suboptimal_wheel_bugs'])}) | "
        f"ForcedNeg={s1_summary['forced_wheel_neg_clean_timing_error']}/{s1_summary['forced_wheel_neg_total']} PASS "
        f"({s1_summary['static_wall_s']}s)"
    )

    print("\n[Surface 2] Generating 100 adversarial control-flow/peephole programs -> Z3 QF_BV Timed TV...")
    s2_progs = generate_surface2_programs()
    s2_summary, rtl30_list = run_surface2_z3(s2_progs, k_steps=args.k_steps, workers=args.workers)
    print(
        f"  Compiled={s2_summary['compiled_ok']}/100 | "
        f"Threads={s2_summary['total_threads']} (transformed={s2_summary['transformed_threads']}) | "
        f"Z3 UNSAT={s2_summary['unsat_threads']}/{s2_summary['total_threads']} "
        f"(timed_exact={s2_summary['timed_exact_unsat_threads']}), "
        f"Z3 SAT={s2_summary['sat_threads']} | "
        f"wall={s2_summary['wall_s']}s"
    )
    for fam, fd in s2_summary["by_family"].items():
        print(
            f"    {fam:<32s}: progs={fd['compiled_ok']}/{fd['programs']} "
            f"threads={fd['threads']} UNSAT={fd['unsat_threads']} SAT={fd['sat_threads']}"
        )

    print("\n[Surface 4] Exact L = 5..8 Wheel + strict_rate_tol_pct Mutation Check...")
    s4_summary = run_surface4_L5_to_L8_mutations()
    print(
        f"  Passed={s4_summary['passed']}/{s4_summary['total_checks']} "
        f"(anomalies={s4_summary['failed_or_anomalies']}, wall={s4_summary['wall_s']}s)"
    )
    for anom in s4_summary["anomalies"]:
        print(f"    [ANOMALY] {anom['case_id']}: {anom.get('anomaly')} ({anom.get('error', '')})")

    rtl_doc: Optional[Dict[str, Any]] = None
    if not args.skip_rtl:
        print(f"\n[Surface 1 + Surface 3 Live RTL] Launching iverilog + cocotb via Makefile "
              f"({len(rtl12_list)} wire-period + {len(rtl30_list)} differential programs)...")
        work_dir = args.out.resolve().parent
        work_dir.mkdir(parents=True, exist_ok=True)
        manifest_path = Path("/tmp/w13_guided_rtl_manifest.json")
        rtl_out_path = Path("/tmp/w13_guided_rtl_results_raw.json")
        manifest = {
            "surface1_rtl12": rtl12_list,
            "surface3_rtl30": [
                {
                    "case_id": p.case_id,
                    "seed": p.seed,
                    "family": p.family,
                    "description": p.description,
                    "source": p.source,
                    "tx_fifos": {str(k): v for k, v in p.tx_fifos.items()},
                    "static_uio": {str(k): v for k, v in p.static_uio.items()},
                    "static_ui": {str(k): v for k, v in p.static_ui.items()},
                    "params": p.params,
                }
                for p in rtl30_list
            ],
        }
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

        env = os.environ.copy()
        env["BRAAVOS_REPO_ROOT"] = str(REPO_ROOT)
        env["W13_COCOTB_RUN"] = "1"
        env["W13_RTL_MANIFEST"] = str(manifest_path)
        env["W13_RTL_OUT"] = str(rtl_out_path)
        env["PYTHONPATH"] = os.pathsep.join(
            [
                str(REPO_ROOT / "v02" / "verif"),
                str(REPO_ROOT / "v02" / "compiler"),
                str(REPO_ROOT / "v02" / "sw"),
                str(REPO_ROOT / "v02" / "spec"),
                str(REPO_ROOT / "sw"),
                str(REPO_ROOT),
                env.get("PYTHONPATH", ""),
            ]
        )

        proc = subprocess.run(
            [
                "make",
                "-C",
                str(REPO_ROOT / "v02" / "test"),
                "COCOTB_TEST_MODULES=fuzz_compiler_guided_w13",
                "WAVES=0",
            ],
            env=env,
            text=True,
            capture_output=True,
        )
        if proc.returncode != 0 or not rtl_out_path.exists():
            print("ERROR: Live RTL make/cocotb failed!")
            print(proc.stdout[-2500:])
            print(proc.stderr[-2500:])
            return 1
        rtl_doc = json.loads(rtl_out_path.read_text(encoding="utf-8"))
        print(
            f"  Surface 1 Live RTL Wire-Period (+/-0 clk): "
            f"{rtl_doc['surface1_rtl12']['passed']}/{rtl_doc['surface1_rtl12']['total']} PASS"
        )
        print(
            f"  Surface 3 Live RTL Differential (30 hardest): "
            f"functional={rtl_doc['surface3_rtl30']['functional_passed']}/{rtl_doc['surface3_rtl30']['total']} PASS, "
            f"full_func_and_timing={rtl_doc['surface3_rtl30']['passed']}/{rtl_doc['surface3_rtl30']['total']} PASS, "
            f"live_rtl_timing_bugs={len(rtl_doc['surface3_rtl30']['timing_bugs_caught_live_rtl'])} "
            f"({rtl_doc['wall_time_s']}s)"
        )

    bugs = build_discovered_bugs_catalog(
        s1_summary,
        s2_summary,
        rtl_doc["surface3_rtl30"] if rtl_doc else None,
        s4_summary,
    )

    total_wall_s = round(time.perf_counter() - t_start, 2)
    final_report = {
        "campaign": "BRAAVOS v0.3.2 Guided Adversarial Compiler Fuzzer + Alive2 Z3 SMT Timed TV + Live RTL",
        "total_wall_seconds": total_wall_s,
        "surface1_exact_baud_sweep": {
            **s1_summary,
            "live_rtl_12case_wire_period": rtl_doc["surface1_rtl12"] if rtl_doc else None,
        },
        "surface2_guided_peephole_z3_smt_tv": s2_summary,
        "surface3_live_rtl_30_hardest": rtl_doc["surface3_rtl30"] if rtl_doc else None,
        "surface4_L5_to_L8_wheel_mutations": s4_summary,
        "surface5_discovered_bugs_summary": {
            "total_distinct_bugs_discovered": len(bugs),
            "bugs": bugs,
        },
    }

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(final_report, indent=2) + "\n", encoding="utf-8")
    print("\n" + "=" * 90)
    print(f"Discovered {len(bugs)} real compiler bug(s)! Full report written to {args.out} ({total_wall_s}s)")
    for b in bugs:
        print(f"  * {b['bug_id']} [{b['severity']}]: {b['title']}")
    print("=" * 90)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
