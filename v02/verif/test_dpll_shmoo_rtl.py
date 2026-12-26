"""
Cocotb RTL Shmoo Characterization Harness for `v02/rtl/braavos_v02_dpll.v`.

Runs inside `vvp` against `tb_dpll_shmoo` (instantiating live `braavos_v02_dpll`)
to sweep three real characterization grids in a single batched simulation:
  - Grid 1: Frequency Drift x Random Cycle Jitter at R_max = 6 bits (1.5 Mbps NRZ)
  - Grid 2: Frequency Drift x Max Transition-Free Run Length R_max (1.5 Mbps NRZ, 0 jitter)
  - Grid 3: Frequency Drift x Random Cycle Jitter (10 Mbps IEEE 802.3 Manchester)

Writes raw empirical results to the JSON path specified by `DPLL_SHMOO_OUT_JSON`.
"""

from __future__ import annotations

import json
import os
import random
from pathlib import Path
from typing import Dict, List, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge

DRIFT_PCTS: List[float] = [
    -5.0, -4.0, -3.0, -2.0, -1.5, -1.0, -0.5, -0.25,
    0.0,
    +0.25, +0.5, +1.0, +1.5, +2.0, +3.0, +4.0, +5.0,
]

GRID1_JITTERS: List[int] = [0, 1, 2, 3, 4]
GRID2_RMAXS: List[int] = [2, 4, 6, 8, 12, 16, 24]
GRID3_JITTERS: List[int] = [0, 1, 2]

PREAMBLE_BITS: List[int] = [0, 1, 0, 1, 0, 1, 0, 1]  # 8-bit 0x55 sync (8 edges from idle=1)
FRAME_PAYLOAD_BITS: int = 256  # 32 bytes


def _s16(val: int) -> int:
    return val - 0x10000 if (val & 0x8000) else val


def generate_nrz_frame(r_max: int, seed: int) -> List[int]:
    """Generate 256-bit (32-byte) payload with max run length <= r_max and
    repeated worst-case runs of exact length r_max throughout the frame."""
    rng = random.Random(seed)
    bits: List[int] = []
    cur = 1  # Preamble ends on 1; first payload transition flips to 0 for an immediate R_max run
    # Alternate worst-case R_max runs with pseudo-random runs of length 1..r_max
    while len(bits) < FRAME_PAYLOAD_BITS:
        cur = 1 - cur
        rem = FRAME_PAYLOAD_BITS - len(bits)
        # Inject exact R_max run at start and every ~2nd run to stress worst-case drift
        if len(bits) == 0 or rng.random() < 0.45:
            run_len = min(r_max, rem)
        else:
            run_len = min(rng.randint(1, r_max), rem)
        bits.extend([cur] * run_len)
    return bits[:FRAME_PAYLOAD_BITS]


def generate_manchester_frame(seed: int) -> List[int]:
    """Generate 256-bit (32-byte) pseudo-random frame for 10BASE-T Manchester."""
    rng = random.Random(seed)
    return [rng.randint(0, 1) for _ in range(FRAME_PAYLOAD_BITS)]


def build_nrz_events(
    bits: List[int],
    nom_bit_clks: float,
    drift_pct: float,
    jitter_clks: int,
    seed: int,
) -> Tuple[List[Tuple[int, int]], int]:
    """Convert bit sequence to (cycle, pin_bus_val) transition schedule.

    Idle state before cycle 0 is D-=1, D+=0 (pin_bus = 0x001).
    Each transition edge k at ideal time t_k = b_k * T_bit is perturbed by
    random integer jitter in [-jitter_clks, +jitter_clks].
    Returns (events_list, eof_cycle).
    """
    rng = random.Random(seed)
    t_bit = nom_bit_clks / (1.0 + drift_pct / 100.0)
    events: List[Tuple[int, int]] = []
    prev_bit = 1  # idle D-=1
    prev_cyc = -1

    for b_idx, b in enumerate(bits):
        if b != prev_bit:
            ideal_cyc = int(round(b_idx * t_bit))
            if jitter_clks > 0:
                jit = rng.randint(-jitter_clks, jitter_clks)
            else:
                jit = 0
            cyc = max(prev_cyc + 1, ideal_cyc + jit)
            pin_val = (b << 0) | ((1 - b) << 1)
            events.append((cyc, pin_val))
            prev_cyc = cyc
            prev_bit = b

    end_cyc = max(prev_cyc + 1, int(round(len(bits) * t_bit)))
    return events, end_cyc


def build_manchester_events(
    bits: List[int],
    nom_bit_clks: float,
    drift_pct: float,
    jitter_clks: int,
    seed: int,
) -> Tuple[List[Tuple[int, int]], int]:
    """Convert bit sequence to IEEE 802.3 Manchester transition schedule.

    Each bit b has first half-bit (1-b) and second half-bit (b).
    Idle before cycle 0 is differential idle (pin_p=0, pin_n=0 -> pin_bus=0x000).
    """
    rng = random.Random(seed)
    t_half = (nom_bit_clks / (1.0 + drift_pct / 100.0)) / 2.0
    events: List[Tuple[int, int]] = []
    prev_p = -1
    prev_cyc = -1

    for b_idx, b in enumerate(bits):
        for half in (0, 1):
            p = (1 - b) if half == 0 else b
            if p != prev_p:
                h_idx = b_idx * 2 + half
                ideal_cyc = int(round(h_idx * t_half))
                # Apply jitter on edges after carrier start (h_idx > 0)
                if jitter_clks > 0 and h_idx > 0:
                    jit = rng.randint(-jitter_clks, jitter_clks)
                else:
                    jit = 0
                cyc = max(prev_cyc + 1, ideal_cyc + jit)
                pin_val = (p << 0) | ((1 - p) << 1)
                events.append((cyc, pin_val))
                prev_cyc = cyc
                prev_p = p

    end_cyc = max(prev_cyc + 1, int(round(len(bits) * 2 * t_half)))
    return events, end_cyc


@cocotb.test()
async def test_dpll_shmoo_sweep(dut):
    """Run all three DPLL Shmoo characterization grids on live braavos_v02_dpll RTL."""
    out_json = Path(os.environ["DPLL_SHMOO_OUT_JSON"])
    cocotb.start_soon(Clock(dut.clk, 10, unit="step").start())

    async def csr_write(off: int, val: int):
        dut.csr_we.value = 1
        dut.ca.value = 0x140 + off
        dut.csr_wdata.value = val & 0xFFFF
        await RisingEdge(dut.clk)
        dut.csr_we.value = 0

    async def csr_read(off: int) -> int:
        dut.csr_we.value = 0
        dut.ca.value = 0x140 + off
        await ReadOnly()
        val = int(dut.csr_rdata.value)
        await RisingEdge(dut.clk)
        return val

    async def reset_dpll(idle_pin: int):
        dut.rst.value = 1
        dut.cap_clr.value = 1
        dut.csr_we.value = 0
        dut.ca.value = 0x140
        dut.csr_wdata.value = 0
        dut.pin_bus.value = idle_pin
        await ClockCycles(dut.clk, 3)
        dut.rst.value = 0
        dut.cap_clr.value = 0
        await ClockCycles(dut.clk, 2)

    async def run_point_nrz(
        drift_pct: float,
        jitter_clks: int,
        r_max: int,
        seed: int,
        cfg_step: int = 1638,
        kp_shift: int = 0,
        ki_shift: int = 1,
        win_cfg: int = 1,
    ) -> Dict[str, object]:
        payload = generate_nrz_frame(r_max=r_max, seed=seed)
        full_bits = PREAMBLE_BITS + payload
        events, end_cyc = build_nrz_events(
            bits=full_bits,
            nom_bit_clks=40.0,
            drift_pct=drift_pct,
            jitter_clks=jitter_clks,
            seed=seed + 1000,
        )

        # Idle J: pin_p=1 (bit 0), pin_n=0 (bit 1) -> pin_bus = 0x001
        await reset_dpll(idle_pin=0x001)
        await csr_write(1, cfg_step)
        await csr_write(2, (0 << 0) | (1 << 4) | (4 << 8) | (win_cfg << 12))
        ctrl = (
            (1 << 0)           # en
            | (0 << 1)         # manchester=0 (NRZ)
            | (1 << 2)         # diff_en=1
            | (2 << 3)         # start_mode=DPLL_START_FALL
            | (kp_shift << 5)
            | (1 << 7)         # ki_en=1
            | (ki_shift << 8)
        )
        await csr_write(0, ctrl)
        await ClockCycles(dut.clk, 2)

        # Play transition schedule using ClockCycles between edges
        cur_cyc = 0
        for ev_cyc, pin_val in events:
            dt = ev_cyc - cur_cyc
            if dt > 0:
                await ClockCycles(dut.clk, dt)
                cur_cyc = ev_cyc
            dut.pin_bus.value = pin_val
        rem = end_cyc - cur_cyc
        if rem > 0:
            await ClockCycles(dut.clk, rem)

        # Drive SE0 EOF (pin_p=0, pin_n=0) for 20 cycles
        dut.pin_bus.value = 0x000
        await ClockCycles(dut.clk, 20)

        cap_cnt = int(dut.cap_cnt.value)
        cap_bits_int = int(dut.cap_bits.value)
        stat = await csr_read(4)
        trim = _s16(await csr_read(5))
        nudge_cnt = await csr_read(6)
        early_cnt = nudge_cnt & 0xFF
        late_cnt = (nudge_cnt >> 8) & 0xFF

        locked = (stat >> 1) & 1
        eof = (stat >> 2) & 1
        ovf = (stat >> 3) & 1
        edge_cnt = (stat >> 8) & 0xFF

        exp_len = len(full_bits)
        got_bits = [(cap_bits_int >> i) & 1 for i in range(min(cap_cnt, 512))]

        # Count payload bit errors (aligned after 8-bit preamble)
        bit_slip = cap_cnt - exp_len
        payload_got = got_bits[len(PREAMBLE_BITS):len(PREAMBLE_BITS) + FRAME_PAYLOAD_BITS]
        if len(payload_got) < FRAME_PAYLOAD_BITS:
            bit_errors = sum(
                1 for a, b in zip(payload_got, payload) if a != b
            ) + (FRAME_PAYLOAD_BITS - len(payload_got))
        else:
            bit_errors = sum(1 for a, b in zip(payload_got, payload) if a != b)

        passed = (
            (cap_cnt == exp_len)
            and (bit_errors == 0)
            and (locked == 1)
            and (ovf == 0)
        )
        return {
            "drift_pct": drift_pct,
            "jitter_clks": jitter_clks,
            "r_max": r_max,
            "passed": passed,
            "bit_errors": bit_errors,
            "bit_slip": bit_slip,
            "cap_cnt": cap_cnt,
            "exp_cnt": exp_len,
            "locked": locked,
            "eof": eof,
            "ovf": ovf,
            "freq_trim": trim,
            "edge_cnt": edge_cnt,
            "early_cnt": early_cnt,
            "late_cnt": late_cnt,
        }

    async def run_point_manchester(
        drift_pct: float,
        jitter_clks: int,
        seed: int,
        cfg_step: int = 10923,
        kp_shift: int = 0,
        ki_shift: int = 2,
    ) -> Dict[str, object]:
        payload = generate_manchester_frame(seed=seed)
        full_bits = PREAMBLE_BITS + payload
        events, end_cyc = build_manchester_events(
            bits=full_bits,
            nom_bit_clks=6.0,
            drift_pct=drift_pct,
            jitter_clks=jitter_clks,
            seed=seed + 2000,
        )

        # Idle differential 0,0 -> pin_bus = 0x000
        await reset_dpll(idle_pin=0x000)
        await csr_write(1, cfg_step)
        await csr_write(2, (0 << 0) | (1 << 4) | (4 << 8) | (0 << 12))
        ctrl = (
            (1 << 0)           # en
            | (1 << 1)         # manchester=1
            | (1 << 2)         # diff_en=1
            | (3 << 3)         # start_mode=DPLL_START_CARRIER
            | (kp_shift << 5)
            | (1 << 7)         # ki_en=1
            | (ki_shift << 8)
        )
        await csr_write(0, ctrl)
        await ClockCycles(dut.clk, 2)

        cur_cyc = 0
        for ev_cyc, pin_val in events:
            dt = ev_cyc - cur_cyc
            if dt > 0:
                await ClockCycles(dut.clk, dt)
                cur_cyc = ev_cyc
            dut.pin_bus.value = pin_val
        rem = end_cyc - cur_cyc
        if rem > 0:
            await ClockCycles(dut.clk, rem)

        dut.pin_bus.value = 0x000
        await ClockCycles(dut.clk, 16)

        cap_cnt = int(dut.cap_cnt.value)
        cap_bits_int = int(dut.cap_bits.value)
        stat = await csr_read(4)
        trim = _s16(await csr_read(5))
        nudge_cnt = await csr_read(6)

        locked = (stat >> 1) & 1
        eof = (stat >> 2) & 1
        ovf = (stat >> 3) & 1
        edge_cnt = (stat >> 8) & 0xFF

        exp_len = len(full_bits)
        got_bits = [(cap_bits_int >> i) & 1 for i in range(min(cap_cnt, 512))]
        bit_slip = cap_cnt - exp_len
        payload_got = got_bits[len(PREAMBLE_BITS):len(PREAMBLE_BITS) + FRAME_PAYLOAD_BITS]
        if len(payload_got) < FRAME_PAYLOAD_BITS:
            bit_errors = sum(
                1 for a, b in zip(payload_got, payload) if a != b
            ) + (FRAME_PAYLOAD_BITS - len(payload_got))
        else:
            bit_errors = sum(1 for a, b in zip(payload_got, payload) if a != b)

        passed = (
            (cap_cnt == exp_len)
            and (bit_errors == 0)
            and (locked == 1)
            and (ovf == 0)
        )
        return {
            "drift_pct": drift_pct,
            "jitter_clks": jitter_clks,
            "r_max": 1,
            "passed": passed,
            "bit_errors": bit_errors,
            "bit_slip": bit_slip,
            "cap_cnt": cap_cnt,
            "exp_cnt": exp_len,
            "locked": locked,
            "eof": eof,
            "ovf": ovf,
            "freq_trim": trim,
            "edge_cnt": edge_cnt,
            "early_cnt": nudge_cnt & 0xFF,
            "late_cnt": (nudge_cnt >> 8) & 0xFF,
        }

    # Grid 1: Drift x Jitter at fixed R_max = 6 (USB 1.1 LS NRZ @ 1.5 Mbps)
    grid1_cells: List[Dict[str, object]] = []
    for j_idx, jit in enumerate(GRID1_JITTERS):
        for d_idx, drift in enumerate(DRIFT_PCTS):
            res = await run_point_nrz(
                drift_pct=drift,
                jitter_clks=jit,
                r_max=6,
                seed=0x610000 + j_idx * 100 + d_idx,
            )
            grid1_cells.append(res)

    # Grid 2: Drift x R_max at 0 jitter (USB 1.1 LS NRZ @ 1.5 Mbps)
    grid2_cells: List[Dict[str, object]] = []
    for r_idx, rmax in enumerate(GRID2_RMAXS):
        for d_idx, drift in enumerate(DRIFT_PCTS):
            res = await run_point_nrz(
                drift_pct=drift,
                jitter_clks=0,
                r_max=rmax,
                seed=0x620000 + r_idx * 100 + d_idx,
            )
            grid2_cells.append(res)

    # Grid 3: 10BASE-T Manchester @ 10 Mbps (Drift x Jitter)
    grid3_cells: List[Dict[str, object]] = []
    for j_idx, jit in enumerate(GRID3_JITTERS):
        for d_idx, drift in enumerate(DRIFT_PCTS):
            res = await run_point_manchester(
                drift_pct=drift,
                jitter_clks=jit,
                seed=0x630000 + j_idx * 100 + d_idx,
            )
            grid3_cells.append(res)

    raw_payload = {
        "drifts_pct": DRIFT_PCTS,
        "grid1_jitters_clks": GRID1_JITTERS,
        "grid2_rmax_bits": GRID2_RMAXS,
        "grid3_jitters_clks": GRID3_JITTERS,
        "grid1_cells": grid1_cells,
        "grid2_cells": grid2_cells,
        "grid3_cells": grid3_cells,
    }
    out_json.write_text(json.dumps(raw_payload, indent=2) + "\n", encoding="utf-8")
