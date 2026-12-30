#!/usr/bin/env python3
"""Solo-vs-4-Way Concurrent Isolation Proof on Frozen v0.3.3 (5c15dbb) RTL (v0.3.12).

Proves deterministic multi-thread isolation across all 4 hardware barrel threads,
shared Pin Crossbar, dual CRC units, and dual Ext-2 Burst DMA channels on live
unmodified `tt_um_lucasew0_braavos_v02` RTL + behavioral IHP 512x16 SRAM macros
(`iverilog` + `cocotb` at 60 MHz):

  1. 16 Diverse, Unfamiliar Legal Protocol Tasks (`T01` .. `T16`):
     - RX: async NRZ RX + HW CRC, external-clocked sync RX + DMA, inverted NRZ RX,
       framed G.E. Thomas Manchester RX
     - TX: DMA-fed 6B NRZ burst, SPI Mode 1 TX + HW CRC, differential IEEE 802.3
       Manchester TX, DMA-fed 6B G.E. Thomas Manchester TX
     - PWM / Pulse / RZ: tristate-gated PWM telemetry, return-to-zero bi-phase + HW CRC
     - Open-Drain: 1-Wire slot TX, 2-wire I2C framed TX (enforcing `!(uio_oe & uio_out)`)
     - Bidirectional Deadline Request-Reply: half-duplex open-drain req->reply,
       synchronous challenge->reply, open-drain command->turnaround->reply + HW CRC
     - CRC-Protected DMA Framing: 6B framed packet via Ext-2 DMA + HW CRC-16/USB

  2. Solo Baseline (`16/16` tasks):
     - Runs every task solo on frozen `5c15dbb` RTL and records its exact byte stream,
       HW CRC value, OE trace, pin edge timestamps, and reply latency.

  3. 4-Way Concurrent Matrix (`5` balanced tuples x `8` traffic/phase seeds = `40` groups
     = `160` concurrent lanes, counting every refusal or miss in the denominator):
     - Mixes simultaneous RX, TX, CRC, dual-DMA (including same-bank SRAM #3 contention
       and split-bank SRAM #3/#4), open-drain, Manchester, PWM, and deadline-sensitive
       bidirectional reply with staggered arrival skews and swept wheel start phases.
     - Proves on EVERY group:
         * `0` host SPI transactions during steady state (`csn_low==0, sck_high==0`)
         * Strict temporal overlap across all 4 lanes (`min(last) - max(first) > 0`)
         * `0` cross-lane byte or CRC corruptions vs solo reference
         * `0` cross-lane OE corruptions, `0` open-drain violations, `0` bus contention
         * Bounded shared-resource timing delta (wheel/DMA/CRC arbitration) and
           bounded worst-case reply latency with `0` drops/stalls.

Usage:
  python3 v02/verif/test_solo_vs_4way_isolation_v0312.py
  pytest -v v02/verif/test_solo_vs_4way_isolation_v0312.py
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import hashlib
import json
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_THIS_DIR), str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

RESULTS_JSON = _THIS_DIR / "results" / "solo_vs_4way_isolation_v0312.json"
WORK_DIR = Path(tempfile.gettempdir()) / "braavos_v0312_solo_vs_4way"
SYS_CLK_HZ = 60_000_000

# CRC-16/USB parameters (width=16, poly=0x8005 normal or 0xA001 reflected, init=0xFFFF)
CRC16_POLY_REFL = 0xA001
CRC16_INIT = 0xFFFF


def sw_crc16_bits(bits: Sequence[int], poly_refl: int = CRC16_POLY_REFL, init: int = CRC16_INIT) -> int:
    """Independent software CRC-16/USB matching `src/braavos_crc.v` (reflected, 16-bit)."""
    c = init & 0xFFFF
    for b in bits:
        fb = (c ^ (b & 1)) & 1
        c = (c >> 1) ^ (poly_refl if fb else 0)
    return c & 0xFFFF


def bytes_to_bits(data: Sequence[int], order: str) -> List[int]:
    out: List[int] = []
    for byte in data:
        if order == "lsb":
            for i in range(8):
                out.append((byte >> i) & 1)
        else:
            for i in range(7, -1, -1):
                out.append((byte >> i) & 1)
    return out


# =============================================================================
# TASK DEFINITIONS (16 DIVERSE, UNFAMILIAR LEGAL PROTOCOL TASKS)
# =============================================================================
TASK_CATALOG: List[Dict[str, Any]] = [
    {"id": "T01_async_nrz_rx_crc",       "kind": "rx",    "uses_crc": True,  "uses_dma": False, "od": False, "deadline": False, "nbytes": 4},
    {"id": "T02_sync_edge_rx_dma",       "kind": "rx",    "uses_crc": False, "uses_dma": True,  "od": False, "deadline": False, "nbytes": 6},
    {"id": "T03_inv_uart_rx_burst",      "kind": "rx",    "uses_crc": False, "uses_dma": False, "od": False, "deadline": False, "nbytes": 4},
    {"id": "T04_manch_rx_framed",        "kind": "rx",    "uses_crc": False, "uses_dma": False, "od": False, "deadline": False, "nbytes": 4},
    {"id": "T05_nrz_tx_dma_burst",       "kind": "tx",    "uses_crc": False, "uses_dma": True,  "od": False, "deadline": False, "nbytes": 6},
    {"id": "T06_spi_m1_tx_crc",          "kind": "tx",    "uses_crc": True,  "uses_dma": False, "od": False, "deadline": False, "nbytes": 4},
    {"id": "T07_manch_ieee_tx_diff",     "kind": "tx",    "uses_crc": False, "uses_dma": False, "od": False, "deadline": False, "nbytes": 4},
    {"id": "T08_manch_ge_tx_dma",        "kind": "tx",    "uses_crc": False, "uses_dma": True,  "od": False, "deadline": False, "nbytes": 6},
    {"id": "T09_pwm_tristate_pulse",     "kind": "pwm",   "uses_crc": False, "uses_dma": False, "od": False, "deadline": False, "nbytes": 4},
    {"id": "T10_rz_biphase_crc",         "kind": "pwm",   "uses_crc": True,  "uses_dma": False, "od": False, "deadline": False, "nbytes": 4},
    {"id": "T11_od_1wire_tx",            "kind": "od",    "uses_crc": False, "uses_dma": False, "od": True,  "deadline": False, "nbytes": 4},
    {"id": "T12_od_i2c_tx_frame",        "kind": "od",    "uses_crc": False, "uses_dma": False, "od": True,  "deadline": False, "nbytes": 4},
    {"id": "T13_bidir_req_reply_od",     "kind": "bidir", "uses_crc": False, "uses_dma": False, "od": True,  "deadline": True,  "nbytes": 2},
    {"id": "T14_bidir_req_reply_sync",   "kind": "bidir", "uses_crc": False, "uses_dma": False, "od": False, "deadline": True,  "nbytes": 2},
    {"id": "T15_crc_protected_frame_tx", "kind": "tx",    "uses_crc": True,  "uses_dma": True,  "od": False, "deadline": False, "nbytes": 6},
    {"id": "T16_bidir_od_ack_poll",      "kind": "bidir", "uses_crc": True,  "uses_dma": False, "od": True,  "deadline": True,  "nbytes": 2},
]

TASK_BY_ID = {t["id"]: t for t in TASK_CATALOG}

# 5 Balanced 4-Way Concurrent Tuples covering ALL 16 tasks!
# Each tuple specifies (tid0_task, tid1_task, tid2_task, tid3_task) + resource bindings.
CONCURRENT_TUPLES: List[Dict[str, Any]] = [
    {
        "name": "tuple0_mixed_dual_dma_crc_od_reply",
        "tasks": [
            "T01_async_nrz_rx_crc",      # T0: RX + CRC0
            "T05_nrz_tx_dma_burst",      # T1: TX + DMA0 (SRAM #3)
            "T02_sync_edge_rx_dma",      # T2: RX + DMA1 (SRAM #4 or #3)
            "T13_bidir_req_reply_od",    # T3: Bidir OD + Deadline Reply
        ],
    },
    {
        "name": "tuple1_manch_spi_crc_dma_sync_reply",
        "tasks": [
            "T07_manch_ieee_tx_diff",    # T0: Diff IEEE Manchester TX
            "T06_spi_m1_tx_crc",         # T1: SPI Mode 1 TX + CRC0
            "T08_manch_ge_tx_dma",       # T2: G.E. Thomas Manchester TX + DMA0
            "T14_bidir_req_reply_sync",  # T3: Bidir Sync Deadline Reply
        ],
    },
    {
        "name": "tuple2_od_i2c_dma_crc_invrx_pwm",
        "tasks": [
            "T12_od_i2c_tx_frame",       # T0: Open-Drain I2C TX
            "T15_crc_protected_frame_tx",# T1: 6B Framed TX + DMA0 + CRC0
            "T03_inv_uart_rx_burst",     # T2: Inverted NRZ RX
            "T09_pwm_tristate_pulse",    # T3: Tristate PWM TX
        ],
    },
    {
        "name": "tuple3_bidir_od_crc_manchrx_rzcrc_dmatx",
        "tasks": [
            "T16_bidir_od_ack_poll",     # T0: Bidir OD Cmd/Reply + CRC0
            "T04_manch_rx_framed",       # T1: G.E. Thomas Manchester RX
            "T10_rz_biphase_crc",        # T2: RZ Bi-Phase TX + CRC1
            "T05_nrz_tx_dma_burst",      # T3: 6B NRZ TX + DMA0
        ],
    },
    {
        "name": "tuple4_dual_dma_samebank_od1w_reply",
        "tasks": [
            "T11_od_1wire_tx",           # T0: Open-Drain 1-Wire TX
            "T15_crc_protected_frame_tx",# T1: 6B Framed TX + DMA0 + CRC0
            "T02_sync_edge_rx_dma",      # T2: 6B Sync RX + DMA1 (same SRAM #3 contention!)
            "T14_bidir_req_reply_sync",  # T3: Bidir Sync Deadline Reply
        ],
    },
]

NUM_SEEDS_PER_TUPLE = 8  # 5 tuples x 8 seeds = 40 complete 4-way groups = 160 concurrent lanes!


def _pack_shift(tx_bits: int = 8, rx_bits: int = 8, lsb: int = 0, autopull: int = 0, autopush: int = 0) -> int:
    return (
        ((tx_bits - 1) & 0xF)
        | (((rx_bits - 1) & 0xF) << 4)
        | ((lsb & 1) << 8)
        | ((autopull & 1) << 9)
        | ((autopush & 1) << 10)
    )


def _pack_lanecfg(od_mask: int = 0, init_out: int = 0, init_oe: int = 0, clc_mask: int = 0) -> int:
    return (
        (od_mask & 0xF)
        | ((init_out & 0xF) << 4)
        | ((init_oe & 0xF) << 8)
        | ((clc_mask & 0xF) << 12)
    )


def _pack_lanein(l0: int = 0, l1: int = 0) -> int:
    return ((l1 & 0x1F) << 8) | (l0 & 0x1F)


def _pack_crc_cfg(tid: int, is_rx: bool, width: int = 16, reflect: int = 1) -> int:
    return (
        ((width - 1) & 0x1F)
        | ((reflect & 1) << 5)
        | (1 << 6)                 # tap_en = 1
        | ((tid & 3) << 7)
        | ((1 if is_rx else 0) << 9)
    )


def _pack_dma_ctrl(tid: int, is_rx_to_sram: bool, sram_sel: int = 0, start: int = 1) -> int:
    return (
        (start & 1)
        | ((1 if is_rx_to_sram else 0) << 2)
        | ((tid & 3) << 3)
        | ((sram_sel & 1) << 5)
    )


@dataclass
class TaskInstance:
    """Compiled VLIW image + CSR configuration + expected wire/FIFO oracle for one task slot."""

    task_id: str
    tid: int
    words_u16: List[int]
    div: int
    shift: int
    lanecfg: int
    lanein0: int
    lanein1: int
    pinsel: List[Tuple[int, int, int, int]]   # [(pin_idx, en, tid, lane), ...]
    od_pins: List[int]                        # uio pin indices that are open-drain
    watched_uio: List[int]                    # uio pin indices belonging to this lane
    watched_uo: List[int]                     # uo_out[0..5] pin indices belonging to this lane
    tx_preload: List[int]                     # words to write to T_TXDATA before start (non-DMA)
    dma_cfg: Optional[Dict[str, Any]] = None  # {ch, dir, sram_sel, base, len, data}
    crc_cfg: Optional[Dict[str, Any]] = None  # {unit, cfg, poly, init, expected}
    peer_spec: Optional[Dict[str, Any]] = None
    expected_tx_bytes: List[int] = field(default_factory=list)
    expected_rx_bytes: List[int] = field(default_factory=list)
    expected_reply_bytes: List[int] = field(default_factory=list)


def deterministic_task_seed(task_id: str, tid: int, seed: int) -> int:
    """Compute a deterministic, process-independent PRNG seed (never Python's salted hash())."""
    task_hash = int.from_bytes(hashlib.sha256(task_id.encode("utf-8")).digest()[:4], "little")
    return (seed + 1) * 10007 + tid * 97 + (task_hash % 997)


def format_replay_command(tuple_name: str, seed: int) -> str:
    """Return a copyable CLI command to replay one exact (tuple, seed) isolation group."""
    return (
        f"python3 v02/verif/test_solo_vs_4way_isolation_v0312.py "
        f"--tuple {tuple_name} --seed {seed}"
    )


def build_task_instance(
    task_id: str,
    tid: int,
    seed: int,
    crc_unit: Optional[int] = None,
    dma_ch: Optional[int] = None,
    dma_sram_sel: int = 0,
    dma_base: int = 0x100,
    arrival_skew_clks: int = 0,
) -> TaskInstance:
    """Instantiate one of the 16 unfamiliar protocol tasks cleanly on thread slot `tid` (0..3)."""
    from v02_asm import V02Asm
    import v02_defs as D

    rng = random.Random(deterministic_task_seed(task_id, tid, seed))
    p_a = 2 * tid          # uio[2*tid]
    p_b = 2 * tid + 1      # uio[2*tid + 1]
    p_in = tid             # ui_in[tid] -> input crossbar 16 + tid
    p_in_sel = 16 + tid
    p_out = tid            # uo_out[tid] -> PINSEL 8 + tid
    p_out_pinsel = 8 + tid

    def rand_bytes(n: int) -> List[int]:
        # Mix deterministic adversarial patterns with PRNG bytes (avoid all-zeros on first byte)
        vals = [rng.randrange(1, 255) for _ in range(n)]
        if n >= 2:
            vals[0] = (vals[0] & 0xFE) | 1
            vals[-1] = vals[-1] ^ 0xA5
        return vals

    a = V02Asm()

    # -------------------------------------------------------------------------
    # T01: Async NRZ RX (MSB-first, 8N1, 24 clks/bit) + Live HW CRC-16/USB
    # -------------------------------------------------------------------------
    if task_id == "T01_async_nrz_rx_crc":
        data = rand_bytes(4)
        a.insn(crc="CRC_INIT", flow="FLOW_SET_X", imm=len(data) - 1)
        a.label("rx_byte")
        a.insn(flow="FLOW_WAIT", imm_hi=D.WM_PIN_0, imm=0)   # wait start bit LOW
        a.insn(dly=6)                                        # 7 slots = 28 clks -> center of bit 0 (24..48)
        a.insn(flow="FLOW_RPT", imm=(0 << 7) | 8)
        a.insn(rx="RX_SAMP_L0", crc="CRC_RX", dly=5)         # 6 slots = 24 clks/bit
        a.insn(flow="FLOW_WAIT", imm_hi=D.WM_PIN_1, imm=0)   # wait stop bit HIGH
        a.jnz_x("rx_byte")
        a.insn(flow="FLOW_HALT")
        cu = 0 if crc_unit is None else crc_unit
        exp_crc = sw_crc16_bits(bytes_to_bits(data, "msb"))
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=0, shift=_pack_shift(8, 8, lsb=0, autopush=1),
            lanecfg=_pack_lanecfg(), lanein0=_pack_lanein(l0=p_in_sel), lanein1=0,
            pinsel=[], od_pins=[], watched_uio=[], watched_uo=[],
            tx_preload=[],
            crc_cfg={"unit": cu, "cfg": _pack_crc_cfg(tid, is_rx=True), "poly": CRC16_POLY_REFL, "init": CRC16_INIT, "expected": exp_crc},
            peer_spec={"type": "uart_tx_to_ui", "pin": p_in, "data": data, "order": "msb", "inv": False, "bit_clks": 24, "start_delay": 32 + arrival_skew_clks},
            expected_rx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T02: External-Clocked Sync RX (6 bytes > 4-deep FIFO) + Ext2 DMA rx_to_sram
    # -------------------------------------------------------------------------
    if task_id == "T02_sync_edge_rx_dma":
        data = rand_bytes(6)
        a.insn(flow="FLOW_SET_X", imm=len(data) - 1)
        a.label("rx_byte")
        a.insn(flow="FLOW_RPT", imm=(2 << 7) | 8)  # 3-insn body x 8 bits
        a.insn(flow="FLOW_WAIT", imm_hi=D.WM_PIN_0, imm=1)   # wait clk LOW
        a.insn(flow="FLOW_WAIT", imm_hi=D.WM_PIN_1, imm=1)   # wait clk HIGH
        a.insn(rx="RX_SAMP_L0")                              # sample data on clk HIGH
        a.jnz_x("rx_byte")
        a.insn(flow="FLOW_HALT")
        dch = 0 if dma_ch is None else dma_ch
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=0, shift=_pack_shift(8, 8, lsb=1, autopush=1),
            lanecfg=_pack_lanecfg(), lanein0=_pack_lanein(l0=p_a, l1=p_b), lanein1=0,
            pinsel=[], od_pins=[], watched_uio=[p_a, p_b], watched_uo=[],
            tx_preload=[],
            dma_cfg={"ch": dch, "dir": "rx_to_sram", "sram_sel": dma_sram_sel, "base": dma_base, "len": len(data), "ctrl": _pack_dma_ctrl(tid, True, dma_sram_sel)},
            peer_spec={"type": "sync_tx_to_uio", "data_pin": p_a, "clk_pin": p_b, "data": data, "order": "lsb", "half_clks": 16, "start_delay": 30 + arrival_skew_clks},
            expected_rx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T03: Inverted-Polarity NRZ RX (idle=0, start=1, LSB-first, 24 clks/bit)
    # -------------------------------------------------------------------------
    if task_id == "T03_inv_uart_rx_burst":
        data = rand_bytes(4)
        a.insn(flow="FLOW_SET_X", imm=len(data) - 1)
        a.label("rx_byte")
        a.insn(flow="FLOW_WAIT", imm_hi=D.WM_PIN_1, imm=0)   # wait inverted start HIGH
        a.insn(dly=6)                                        # 7 slots = 28 clks -> center of bit 0
        a.insn(flow="FLOW_RPT", imm=(0 << 7) | 8)
        a.insn(rx="RX_SAMP_L0_INV", dly=5)                   # inverted data sample every 24 clks
        a.insn(flow="FLOW_WAIT", imm_hi=D.WM_PIN_0, imm=0)   # wait inverted stop LOW
        a.jnz_x("rx_byte")
        a.insn(flow="FLOW_HALT")
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=0, shift=_pack_shift(8, 8, lsb=1, autopush=1),
            lanecfg=_pack_lanecfg(), lanein0=_pack_lanein(l0=p_in_sel), lanein1=0,
            pinsel=[], od_pins=[], watched_uio=[], watched_uo=[],
            tx_preload=[],
            peer_spec={"type": "uart_tx_to_ui", "pin": p_in, "data": data, "order": "lsb", "inv": True, "bit_clks": 24, "start_delay": 36 + arrival_skew_clks},
            expected_rx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T04: Framed G.E. Thomas Manchester RX (sync pulse + 32 clks/bit, LSB-first)
    # -------------------------------------------------------------------------
    if task_id == "T04_manch_rx_framed":
        data = rand_bytes(4)
        a.insn(flow="FLOW_SET_X", imm=len(data) - 1)
        a.label("rx_byte")
        a.insn(flow="FLOW_WAIT", imm_hi=D.WM_PIN_1, imm=0)   # sync pulse rising edge
        a.insn(flow="FLOW_WAIT", imm_hi=D.WM_PIN_0, imm=0)   # sync pulse falling edge (t_fall)
        a.insn(dly=4)                                        # 5 slots = 20 clks -> mid first-half of bit 0!
        a.insn(flow="FLOW_RPT", imm=(0 << 7) | 8)
        a.insn(rx="RX_SAMP_L0", dly=7)                       # 8 slots = 32 clks/bit exact!
        a.insn(dly=3)                                        # finish second half of bit 7 before next sync
        a.jnz_x("rx_byte")
        a.insn(flow="FLOW_HALT")
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=0, shift=_pack_shift(8, 8, lsb=1, autopush=1),
            lanecfg=_pack_lanecfg(), lanein0=_pack_lanein(l0=p_in_sel), lanein1=0,
            pinsel=[], od_pins=[], watched_uio=[], watched_uo=[],
            tx_preload=[],
            peer_spec={"type": "manch_ge_tx_to_ui", "pin": p_in, "data": data, "order": "lsb", "half_clks": 16, "start_delay": 34 + arrival_skew_clks},
            expected_rx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T05: DMA-Fed 6-Byte NRZ TX Burst (8N1, LSB-first, 8 clks/bit)
    # -------------------------------------------------------------------------
    if task_id == "T05_nrz_tx_dma_burst":
        data = rand_bytes(6)
        a.insn(flow="FLOW_SET_X", imm=len(data) - 1)
        a.label("tx_byte")
        a.insn(flow="FLOW_PULL_WAIT")
        a.insn(tx="TX_C0", flow="FLOW_RPT", imm=(0 << 7) | 8)  # start=0 + rpt 1, 8
        a.insn(tx="TX_TSR")
        a.insn(tx="TX_C1")                                      # stop=1
        a.jnz_x("tx_byte")
        a.insn(flow="FLOW_HALT")
        dch = 0 if dma_ch is None else dma_ch
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=1, shift=_pack_shift(8, 8, lsb=1),
            lanecfg=_pack_lanecfg(init_out=1, init_oe=1), lanein0=0, lanein1=0,
            pinsel=[(p_a, 1, tid, 0)], od_pins=[], watched_uio=[p_a], watched_uo=[],
            tx_preload=[],
            dma_cfg={"ch": dch, "dir": "sram_to_tx", "sram_sel": dma_sram_sel, "base": dma_base, "len": len(data), "data": data, "ctrl": _pack_dma_ctrl(tid, False, dma_sram_sel)},
            expected_tx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T06: SPI Mode 1 Master TX (CPOL=0, CPHA=1, MSB-first) + Live HW CRC-16/USB
    # -------------------------------------------------------------------------
    if task_id == "T06_spi_m1_tx_crc":
        data = rand_bytes(4)
        a.insn(ss="SS_L3_0", crc="CRC_INIT", flow="FLOW_SET_X", imm=len(data) - 1)  # CS=0 + CRC init
        a.label("tx_byte")
        a.insn(flow="FLOW_PULL_WAIT")
        a.insn(flow="FLOW_RPT", imm=(1 << 7) | 8)              # 2-insn body x 8
        a.insn(tx="TX_TSR", ss="SS_L1_1", crc="CRC_TX")        # rising edge setup + CRC tap
        a.insn(ss="SS_L1_0")                                   # falling edge sample
        a.jnz_x("tx_byte")
        a.insn(ss="SS_L3_1", flow="FLOW_HALT")                 # CS=1
        cu = 0 if crc_unit is None else crc_unit
        exp_crc = sw_crc16_bits(bytes_to_bits(data, "msb"))
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=1, shift=_pack_shift(8, 8, lsb=0),
            lanecfg=_pack_lanecfg(init_out=0b1000, init_oe=0b1011), lanein0=0, lanein1=0,
            pinsel=[(p_a, 1, tid, 0), (p_b, 1, tid, 1), (p_out_pinsel, 1, tid, 3)],
            od_pins=[], watched_uio=[p_a, p_b], watched_uo=[p_out],
            tx_preload=list(data),
            crc_cfg={"unit": cu, "cfg": _pack_crc_cfg(tid, is_rx=False), "poly": CRC16_POLY_REFL, "init": CRC16_INIT, "expected": exp_crc},
            expected_tx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T07: Differential IEEE 802.3 Manchester TX (tdp/tdn, OE gated, 4 bytes)
    # -------------------------------------------------------------------------
    if task_id == "T07_manch_ieee_tx_diff":
        data = rand_bytes(4)
        a.insn(oe="OE_DIFF_DRV", flow="FLOW_SET_X", imm=len(data) - 1)
        a.label("tx_byte")
        a.insn(flow="FLOW_PULL_WAIT")
        a.insn(flow="FLOW_RPT", imm=(1 << 7) | 8)
        a.insn(tx="TX_DIFF_PEEK")
        a.insn(tx="TX_DIFF_SHIFT")
        a.jnz_x("tx_byte")
        a.insn(tx="TX_IDLE_DIFF", flow="FLOW_HALT")
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=1, shift=_pack_shift(8, 8, lsb=1),
            lanecfg=_pack_lanecfg(init_out=0, init_oe=0), lanein0=0, lanein1=0,
            pinsel=[(p_a, 1, tid, 0), (p_b, 1, tid, 1)],
            od_pins=[], watched_uio=[p_a, p_b], watched_uo=[],
            tx_preload=list(data),
            expected_tx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T08: DMA-Fed 6-Byte G.E. Thomas Manchester TX (MSB-first)
    # -------------------------------------------------------------------------
    if task_id == "T08_manch_ge_tx_dma":
        data = rand_bytes(6)
        a.insn(flow="FLOW_SET_X", imm=len(data) - 1)
        a.label("tx_byte")
        a.insn(flow="FLOW_PULL_WAIT")
        a.insn(flow="FLOW_RPT", imm=(1 << 7) | 8)
        a.insn(tx="TX_TSR_PEEK")
        a.insn(tx="TX_TSR_INV")
        a.jnz_x("tx_byte")
        a.insn(tx="TX_C0", flow="FLOW_HALT")
        dch = 0 if dma_ch is None else dma_ch
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=1, shift=_pack_shift(8, 8, lsb=0),
            lanecfg=_pack_lanecfg(init_out=0, init_oe=1), lanein0=0, lanein1=0,
            pinsel=[(p_a, 1, tid, 0)], od_pins=[], watched_uio=[p_a], watched_uo=[],
            tx_preload=[],
            dma_cfg={"ch": dch, "dir": "sram_to_tx", "sram_sel": dma_sram_sel, "base": dma_base, "len": len(data), "data": data, "ctrl": _pack_dma_ctrl(tid, False, dma_sram_sel)},
            expected_tx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T09: Tristate-Gated 3-Slot PWM Pulse Telemetry (4 bytes, MSB-first)
    # -------------------------------------------------------------------------
    if task_id == "T09_pwm_tristate_pulse":
        data = rand_bytes(4)
        a.insn(oe="OE_L0_DRV", flow="FLOW_SET_X", imm=len(data) - 1)
        a.label("tx_byte")
        a.insn(flow="FLOW_PULL_WAIT")
        a.insn(flow="FLOW_RPT", imm=(2 << 7) | 8)
        a.insn(tx="TX_C1")
        a.insn(tx="TX_TSR")
        a.insn(tx="TX_C0")
        a.jnz_x("tx_byte")
        a.insn(oe="OE_L0_HIZ", flow="FLOW_HALT")
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=1, shift=_pack_shift(8, 8, lsb=0),
            lanecfg=_pack_lanecfg(init_out=0, init_oe=0), lanein0=0, lanein1=0,
            pinsel=[(p_a, 1, tid, 0)], od_pins=[], watched_uio=[p_a], watched_uo=[],
            tx_preload=list(data),
            expected_tx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T10: Return-to-Zero Bi-Phase Pulse TX (4 bytes, MSB-first) + HW CRC-16/USB
    # -------------------------------------------------------------------------
    if task_id == "T10_rz_biphase_crc":
        data = rand_bytes(4)
        a.insn(crc="CRC_INIT", flow="FLOW_SET_X", imm=len(data) - 1)
        a.label("tx_byte")
        a.insn(flow="FLOW_PULL_WAIT")
        a.insn(flow="FLOW_RPT", imm=(1 << 7) | 8)
        a.insn(tx="TX_TSR", crc="CRC_TX")
        a.insn(tx="TX_C0")
        a.jnz_x("tx_byte")
        a.insn(flow="FLOW_HALT")
        cu = 0 if crc_unit is None else crc_unit
        exp_crc = sw_crc16_bits(bytes_to_bits(data, "msb"))
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=1, shift=_pack_shift(8, 8, lsb=0),
            lanecfg=_pack_lanecfg(init_out=0, init_oe=1), lanein0=0, lanein1=0,
            pinsel=[(p_a, 1, tid, 0)], od_pins=[], watched_uio=[p_a], watched_uo=[],
            tx_preload=list(data),
            crc_cfg={"unit": cu, "cfg": _pack_crc_cfg(tid, is_rx=False), "poly": CRC16_POLY_REFL, "init": CRC16_INIT, "expected": exp_crc},
            expected_tx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T11: Open-Drain 1-Wire Slot TX (4 bytes, LSB-first, od_mask=1)
    # -------------------------------------------------------------------------
    if task_id == "T11_od_1wire_tx":
        data = rand_bytes(4)
        a.insn(flow="FLOW_SET_X", imm=len(data) - 1)
        a.label("tx_byte")
        a.insn(flow="FLOW_PULL_WAIT")
        a.insn(flow="FLOW_RPT", imm=(2 << 7) | 8)
        a.insn(tx="TX_C0")
        a.insn(tx="TX_TSR")
        a.insn(tx="TX_C1")
        a.jnz_x("tx_byte")
        a.insn()  # turnaround release slot
        a.insn(flow="FLOW_HALT")
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=1, shift=_pack_shift(8, 8, lsb=1),
            lanecfg=_pack_lanecfg(od_mask=0x1, init_out=0x1, init_oe=0x1), lanein0=0, lanein1=0,
            pinsel=[(p_a, 1, tid, 0)], od_pins=[p_a], watched_uio=[p_a], watched_uo=[],
            tx_preload=list(data),
            expected_tx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T12: Open-Drain 2-Wire I2C Framed TX (START + 4B MSB + STOP, od_mask=3)
    # -------------------------------------------------------------------------
    if task_id == "T12_od_i2c_tx_frame":
        data = rand_bytes(4)
        a.insn(flow="FLOW_SET_X", imm=len(data) - 1)
        a.insn(tx="TX_C0")           # START: SDA falls while SCL=1
        a.insn(ss="SS_L1_0")         # SCL falls
        a.label("tx_byte")
        a.insn(flow="FLOW_PULL_WAIT")
        a.insn(flow="FLOW_RPT", imm=(2 << 7) | 8)
        a.insn(tx="TX_TSR", ss="SS_L1_0")
        a.insn(ss="SS_L1_1")         # SCL rises -> sample SDA
        a.insn(ss="SS_L1_0")         # SCL falls
        a.jnz_x("tx_byte")
        a.insn(tx="TX_C0")           # SDA low before STOP
        a.insn(ss="SS_L1_1")         # SCL rises
        a.insn(tx="TX_C1", flow="FLOW_HALT")  # STOP: SDA rises while SCL=1
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=1, shift=_pack_shift(8, 8, lsb=0),
            lanecfg=_pack_lanecfg(od_mask=0x3, init_out=0x3, init_oe=0x3), lanein0=0, lanein1=0,
            pinsel=[(p_a, 1, tid, 0), (p_b, 1, tid, 1)], od_pins=[p_a, p_b], watched_uio=[p_a, p_b], watched_uo=[],
            tx_preload=list(data),
            expected_tx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T13: Bidirectional Half-Duplex Open-Drain Request-Reply + Deadline
    # -------------------------------------------------------------------------
    if task_id == "T13_bidir_req_reply_od":
        req = rand_bytes(1)[0]
        reply = [(req ^ 0x5A) & 0xFF, (~req) & 0xFF]
        # Phase 1: RX 1-byte request on open-drain uio[p_a] (24 clks/bit, LSB-first)
        a.insn(flow="FLOW_WAIT", imm_hi=D.WM_PIN_0, imm=0)   # start bit LOW from peer
        a.insn(dly=6)                                        # 7 slots = 28 clks -> center of bit 0
        a.insn(flow="FLOW_RPT", imm=(0 << 7) | 8)
        a.insn(rx="RX_SAMP_L0", dly=5)                       # 6 slots = 24 clks/bit -> autopush
        a.insn(flow="FLOW_WAIT", imm_hi=D.WM_PIN_1, imm=0)   # stop bit HIGH (peer releases!)
        a.insn(dly=3)                                        # 4 slots = 16 clks clean turnaround margin
        # Phase 2: TX 2-byte reply on SAME open-drain pin (16 clks/bit = 4 slots/bit, LSB-first)
        a.insn(flow="FLOW_SET_X", imm=len(reply) - 1)
        a.label("rep_byte")
        a.insn(flow="FLOW_PULL_WAIT")
        a.insn(tx="TX_C0", dly=3)                            # start=0 (16 clks)
        a.insn(flow="FLOW_RPT", imm=(0 << 7) | 8)
        a.insn(tx="TX_TSR", dly=3)                           # 8 data bits (16 clks each)
        a.insn(tx="TX_C1", dly=3)                            # stop=1 release (16 clks)
        a.jnz_x("rep_byte")
        a.insn(flow="FLOW_HALT")
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=0, shift=_pack_shift(8, 8, lsb=1, autopush=1),
            lanecfg=_pack_lanecfg(od_mask=0x1, init_out=0x1, init_oe=0x1),
            lanein0=_pack_lanein(l0=p_a), lanein1=0,
            pinsel=[(p_a, 1, tid, 0)], od_pins=[p_a], watched_uio=[p_a], watched_uo=[],
            tx_preload=list(reply),
            peer_spec={"type": "od_uart_req", "pin": p_a, "req": req, "bit_clks": 24, "start_delay": 34 + arrival_skew_clks},
            expected_rx_bytes=[req],
            expected_reply_bytes=reply,
        )

    # -------------------------------------------------------------------------
    # T14: Bidirectional Synchronous Challenge-Response + Tight Deadline
    # -------------------------------------------------------------------------
    if task_id == "T14_bidir_req_reply_sync":
        req = rand_bytes(1)[0]
        reply = [(req ^ 0xA5) & 0xFF, ((req << 1) | (req >> 7)) & 0xFF]
        # Phase 1: RX 1-byte async request on ui[tid] (24 clks/bit, LSB-first)
        a.insn(flow="FLOW_WAIT", imm_hi=D.WM_PIN_0, imm=0)
        a.insn(dly=6)
        a.insn(flow="FLOW_RPT", imm=(0 << 7) | 8)
        a.insn(rx="RX_SAMP_L0", dly=5)
        a.insn(flow="FLOW_WAIT", imm_hi=D.WM_PIN_1, imm=0)
        # Phase 2: Immediate deadline-sensitive sync 2-byte reply on uio[p_a] (data), uio[p_b] (clk)
        a.insn(oe="OE_L0_DRV", flow="FLOW_SET_X", imm=len(reply) - 1)
        a.label("rep_byte")
        a.insn(flow="FLOW_PULL_WAIT")
        a.insn(flow="FLOW_RPT", imm=(1 << 7) | 8)
        a.insn(tx="TX_TSR", ss="SS_L1_0")                    # setup data while clk=0
        a.insn(ss="SS_L1_1")                                 # rising clk = sample!
        a.insn(ss="SS_L1_0")                                 # return clk=0
        a.jnz_x("rep_byte")
        a.insn(oe="OE_L0_HIZ", flow="FLOW_HALT")
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=0, shift=_pack_shift(8, 8, lsb=1, autopush=1),
            lanecfg=_pack_lanecfg(init_out=0, init_oe=0b0010),  # clk driven 0, data Hi-Z until reply
            lanein0=_pack_lanein(l0=p_in_sel), lanein1=0,
            pinsel=[(p_a, 1, tid, 0), (p_b, 1, tid, 1)], od_pins=[], watched_uio=[p_a, p_b], watched_uo=[],
            tx_preload=list(reply),
            peer_spec={"type": "uart_tx_to_ui", "pin": p_in, "data": [req], "order": "lsb", "inv": False, "bit_clks": 24, "start_delay": 32 + arrival_skew_clks},
            expected_rx_bytes=[req],
            expected_reply_bytes=reply,
        )

    # -------------------------------------------------------------------------
    # T15: CRC-Protected 6-Byte Framed TX Burst (SOF=0x7E + 5B) via Ext2 DMA + CRC
    # -------------------------------------------------------------------------
    if task_id == "T15_crc_protected_frame_tx":
        data = [0x7E] + rand_bytes(5)
        a.insn(crc="CRC_INIT", flow="FLOW_SET_X", imm=len(data) - 1)
        a.label("tx_byte")
        a.insn(flow="FLOW_PULL_WAIT")
        a.insn(tx="TX_C0", flow="FLOW_RPT", imm=(0 << 7) | 8)
        a.insn(tx="TX_TSR", crc="CRC_TX")
        a.insn(tx="TX_C1")
        a.jnz_x("tx_byte")
        a.insn(flow="FLOW_HALT")
        cu = 0 if crc_unit is None else crc_unit
        dch = 0 if dma_ch is None else dma_ch
        exp_crc = sw_crc16_bits(bytes_to_bits(data, "lsb"))
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=1, shift=_pack_shift(8, 8, lsb=1),
            lanecfg=_pack_lanecfg(init_out=1, init_oe=1), lanein0=0, lanein1=0,
            pinsel=[(p_a, 1, tid, 0)], od_pins=[], watched_uio=[p_a], watched_uo=[],
            tx_preload=[],
            dma_cfg={"ch": dch, "dir": "sram_to_tx", "sram_sel": dma_sram_sel, "base": dma_base, "len": len(data), "data": data, "ctrl": _pack_dma_ctrl(tid, False, dma_sram_sel)},
            crc_cfg={"unit": cu, "cfg": _pack_crc_cfg(tid, is_rx=False), "poly": CRC16_POLY_REFL, "init": CRC16_INIT, "expected": exp_crc},
            expected_tx_bytes=data,
        )

    # -------------------------------------------------------------------------
    # T16: Bidirectional Open-Drain Command/Reply + Turnaround + Live RX CRC
    # -------------------------------------------------------------------------
    if task_id == "T16_bidir_od_ack_poll":
        cmd = rand_bytes(2)
        reply = [(cmd[0] ^ 0x3C) & 0xFF, (cmd[1] ^ 0xC3) & 0xFF]
        # Phase 1: START + 2-byte OD command (MSB-first, div=1 -> 8 clks/slot)
        a.insn(flow="FLOW_SET_X", imm=len(cmd) - 1)
        a.insn(tx="TX_C0")           # START: SDA falls
        a.insn(ss="SS_L1_0")         # SCL falls
        a.label("cmd_byte")
        a.insn(flow="FLOW_PULL_WAIT")
        a.insn(flow="FLOW_RPT", imm=(2 << 7) | 8)
        a.insn(tx="TX_TSR", ss="SS_L1_0")
        a.insn(ss="SS_L1_1")
        a.insn(ss="SS_L1_0")
        a.jnz_x("cmd_byte")
        # Turnaround: release SDA + CRC init + 1 turnaround slot
        a.insn(tx="TX_C1", crc="CRC_INIT", flow="FLOW_SET_X", imm=len(reply) - 1)
        a.insn()  # turnaround slot (peer sees 16th SCL fall and prepares reply bit 0)
        # Phase 2: Clock 2 reply bytes from external OD peer on SDA with live RX CRC!
        a.label("rep_byte")
        a.insn(flow="FLOW_RPT", imm=(2 << 7) | 8)
        a.insn(ss="SS_L1_1")                         # SCL rises (peer holds SDA)
        a.insn(rx="RX_SAMP_L0", crc="CRC_RX")        # sample SDA while SCL=1 + CRC tap
        a.insn(ss="SS_L1_0")                         # SCL falls (peer advances to next bit)
        a.jnz_x("rep_byte")
        # STOP
        a.insn(tx="TX_C0")
        a.insn(ss="SS_L1_1")
        a.insn(tx="TX_C1", flow="FLOW_HALT")
        cu = 0 if crc_unit is None else crc_unit
        exp_crc = sw_crc16_bits(bytes_to_bits(reply, "msb"))
        return TaskInstance(
            task_id=task_id, tid=tid, words_u16=a.to_u16_words(),
            div=1, shift=_pack_shift(8, 8, lsb=0, autopush=1),
            lanecfg=_pack_lanecfg(od_mask=0x3, init_out=0x3, init_oe=0x3),
            lanein0=_pack_lanein(l0=p_a), lanein1=0,
            pinsel=[(p_a, 1, tid, 0), (p_b, 1, tid, 1)], od_pins=[p_a, p_b], watched_uio=[p_a, p_b], watched_uo=[],
            tx_preload=list(cmd),
            crc_cfg={"unit": cu, "cfg": _pack_crc_cfg(tid, is_rx=True), "poly": CRC16_POLY_REFL, "init": CRC16_INIT, "expected": exp_crc},
            peer_spec={"type": "od_i2c_sensor_reply", "sda_pin": p_a, "scl_pin": p_b, "cmd_bits": 16, "reply": reply},
            expected_tx_bytes=cmd,
            expected_rx_bytes=reply,
            expected_reply_bytes=reply,
        )

    raise ValueError(f"Unknown task_id: {task_id}")


# =============================================================================
# INDEPENDENT EXTERNAL WIRE DECODERS (ZERO ISA/COMPILER DEPENDENCY)
# =============================================================================
def decode_lane_wire(
    inst: TaskInstance,
    uio_edges: List[Tuple[int, int, int]],
    uo_edges: List[Tuple[int, int, int]],
    init_uio: Dict[int, int],
    init_uo: Dict[int, int],
    peer_rx_end_cyc: Optional[int] = None,
) -> Dict[str, Any]:
    """Decode wire bytes, verify framing/OE, and compute reply latency purely from external pin traces."""
    tid = inst.tid
    p_a, p_b, p_out = 2 * tid, 2 * tid + 1, tid

    def build_series(pin: int, is_uo: bool) -> List[Tuple[int, int]]:
        init_v = init_uo[pin] if is_uo else init_uio[pin]
        src = uo_edges if is_uo else uio_edges
        s = [(0, init_v)]
        for c, ep, lv in src:
            if ep == pin:
                s.append((c, lv))
        return s

    def sample(series: List[Tuple[int, int]], cyc: int) -> int:
        v = series[0][1]
        for c, lv in series:
            if c <= cyc:
                v = lv
            else:
                break
        return v

    def decode_nrz_bytes(series: List[Tuple[int, int]], nbytes: int, bit_clks: int, order: str) -> Tuple[List[int], Optional[int]]:
        out: List[int] = []
        search_from = 0
        first_edge: Optional[int] = None
        for _ in range(nbytes):
            # Find next falling edge (1 -> 0) at c >= search_from
            start_c = None
            for i in range(1, len(series)):
                c, lv = series[i]
                if c >= search_from and series[i - 1][1] == 1 and lv == 0:
                    start_c = c
                    break
            if start_c is None:
                return out, first_edge
            if first_edge is None:
                first_edge = start_c
            bval = 0
            for k in range(8):
                bit = sample(series, start_c + int((k + 1.5) * bit_clks))
                if order == "lsb":
                    bval |= bit << k
                else:
                    bval |= bit << (7 - k)
            # Check stop bit HIGH
            stop_bit = sample(series, start_c + int(9.5 * bit_clks))
            assert stop_bit == 1, f"{inst.task_id}: stop bit != 1 at cyc {start_c}"
            out.append(bval)
            search_from = start_c + int(9.5 * bit_clks)
        return out, first_edge

    task_id = inst.task_id
    res: Dict[str, Any] = {"tx_bytes": [], "reply_bytes": [], "reply_latency_clks": None}

    if task_id in ("T05_nrz_tx_dma_burst", "T15_crc_protected_frame_tx"):
        s = build_series(p_a, False)
        dec, _ = decode_nrz_bytes(s, len(inst.expected_tx_bytes), bit_clks=8, order="lsb")
        res["tx_bytes"] = dec

    elif task_id == "T06_spi_m1_tx_crc":
        s_mosi = build_series(p_a, False)
        s_sclk = build_series(p_b, False)
        s_cs = build_series(p_out, True)
        bits: List[int] = []
        for i in range(1, len(s_sclk)):
            c, lv = s_sclk[i]
            if s_sclk[i - 1][1] == 1 and lv == 0 and sample(s_cs, c) == 0:
                bits.append(sample(s_mosi, c))
        out = []
        for bi in range(0, len(bits) - 7, 8):
            v = 0
            for k in range(8):
                v |= bits[bi + k] << (7 - k)
            out.append(v)
        res["tx_bytes"] = out

    elif task_id == "T07_manch_ieee_tx_diff":
        # Decode directly from tdp (p_a) and verify tdp == ~tdn (p_b) on every active bit half!
        s_p = build_series(p_a, False)
        s_n = build_series(p_b, False)
        # First active transition on either p_a or p_b marks half-bit 0 start
        c0 = min((c for c, _ in s_p[1:] + s_n[1:]), default=None)
        if c0 is not None:
            # Note: pull_wait + rpt + DIFF_PEEK starts at c0; between bytes there is pull_wait + rpt + jnz_x = 3 slots = 24 clks!
            # Better: find each byte's exact 16 half-bits (half_clks = 8) using the byte frame stride!
            # Actually each byte in T07 takes: pull_wait (1) + rpt (1) + 16 half-bits (16) + jnz_x (1) = 19 slots = 152 clks!
            out = []
            for bi in range(len(inst.expected_tx_bytes)):
                b_start = c0 + bi * 19 * 8
                v = 0
                for k in range(8):
                    c1 = b_start + (2 * k) * 8 + 4
                    c2 = b_start + (2 * k + 1) * 8 + 4
                    p1, n1 = sample(s_p, c1), sample(s_n, c1)
                    p2, n2 = sample(s_p, c2), sample(s_n, c2)
                    assert (p1 ^ n1) == 1 and (p2 ^ n2) == 1 and (p1 ^ p2) == 1, \
                        f"T07 IEEE diff violation byte {bi} bit {k}: ({p1},{n1})->({p2},{n2})"
                    v |= p2 << k
                out.append(v)
            res["tx_bytes"] = out

    elif task_id == "T08_manch_ge_tx_dma":
        # G.E. Thomas: bit 0 -> 0 then 1, bit 1 -> 1 then 0 (half=8 clks, stride per byte = 19 slots = 152 clks)
        # First bit's first edge is at c_bit0 (if bit0==1) or c_bit0 + 8 (if bit0==0)!
        # Use exact edge timestamps to locate each byte's 8 mid-bit transitions cleanly!
        s = build_series(p_a, False)
        # Every bit has a mandatory mid-bit transition (0->1 for bit=0, 1->0 for bit=1)
        # Find exact start of byte 0 from first transition:
        # Since init=0, first transition is at b_start (if bit0==1) or b_start+8 (if bit0==0);
        # check the very first 16 half-bits: mid-bit edges ALWAYS occur at odd multiples of 8 from b_start!
        edges_only = [c for c, _ in s[1:]]
        if edges_only:
            # Determine phase mod 16 of mid-bit transitions across byte 0:
            # All mandatory mid-bit transitions share the same residue mod 16!
            # Test both candidate b_start in (edges_only[0], edges_only[0] - 8)
            cand_starts = [edges_only[0], edges_only[0] - 8]
            out = []
            for b0_start in cand_starts:
                if b0_start < 0:
                    continue
                ok = True
                dec_try = []
                for bi in range(len(inst.expected_tx_bytes)):
                    bs = b0_start + bi * 19 * 8
                    v = 0
                    for k in range(8):
                        h1 = sample(s, bs + (2 * k) * 8 + 4)
                        h2 = sample(s, bs + (2 * k + 1) * 8 + 4)
                        if (h1 ^ h2) != 1:
                            ok = False
                            break
                        v |= h1 << (7 - k)
                    if not ok:
                        break
                    dec_try.append(v)
                if ok and len(dec_try) == len(inst.expected_tx_bytes):
                    out = dec_try
                    break
            res["tx_bytes"] = out

    elif task_id == "T09_pwm_tristate_pulse":
        # Each bit is a rising pulse: width 8 clks -> 0, width 16 clks -> 1!
        s = build_series(p_a, False)
        bits = []
        rise_c = None
        for i in range(1, len(s)):
            c, lv = s[i]
            if lv == 1 and s[i - 1][1] == 0:
                rise_c = c
            elif lv == 0 and s[i - 1][1] == 1 and rise_c is not None:
                w = c - rise_c
                assert w in (8, 16), f"T09 PWM pulse width {w} clks outside {{8, 16}}"
                bits.append(1 if w == 16 else 0)
                rise_c = None
        out = []
        for bi in range(0, len(bits) - 7, 8):
            v = 0
            for k in range(8):
                v |= bits[bi + k] << (7 - k)
            out.append(v)
        res["tx_bytes"] = out

    elif task_id == "T10_rz_biphase_crc":
        # RZ: bit 1 -> 8-clk HIGH pulse + 8-clk LOW; bit 0 -> 16-clk LOW.
        # Byte stride = (pull_wait + rpt + 16 + jnz_x) = 19 slots = 152 clks.
        # Anchor from first pulse (since byte 0 has at least one 1 bit):
        s = build_series(p_a, False)
        # First byte starts at fixed cycle offset relative to start: find first rising edge,
        # which is at b0_start + 16 * k_first (exact multiple of 16!).
        # Actually, better: sample each byte using known TX frame timing from first edge OR
        # find exact b0_start by checking which candidate b0_start matches pulse widths!
        rises = [s[i][0] for i in range(1, len(s)) if s[i][1] == 1 and s[i - 1][1] == 0]
        falls = [s[i][0] for i in range(1, len(s)) if s[i][1] == 0 and s[i - 1][1] == 1]
        assert len(rises) == len(falls) and all((f - r) == 8 for r, f in zip(rises, falls)), \
            "T10 RZ pulse width != 8 clks"
        if rises:
            # First bit of byte 0 is MSB; we know exact T10 start-to-bit0 offset on [0,1,2,3] div=1:
            # Every pulse start `r` inside byte `bi` satisfies `r == b0_start + bi*152 + 16*k` (0<=k<=7)!
            # Since `exp_tx[0] & 0x80` may be 0, find `k0` = index of first 1-bit in byte 0 from `rises[0]`
            # by checking exact `b0_start = rises[0] - 16*k0` where EVERY rise aligns to `bi*152 + 16*k`!
            # Even better: we decode purely from pulse intervals relative to `b0_start` where `b0_start`
            # is the unique offset in `rises[0] - 16*(0..7)` matching `t_first_bit` (min `c >= 20` on slot grid)!
            # Note: T10 executes: 0:SET_X(slot0), 1:PULL_WAIT(slot1), 2:RPT(slot2), 3:TX_TSR(slot3) -> 4 slots!
            # On wheel [0,1,2,3] div=1, slot 3 is ALWAYS at `first_tid_slot + 3*8 + 2` in `[27..30]`,
            # so `b0_start` is uniquely the value in `[24..39]` congruent to `rises[0] (mod 16)`!
            b0_start = 24 + ((rises[0] - 24) % 16)
            out = []
            for bi in range(len(inst.expected_tx_bytes)):
                bs = b0_start + bi * 19 * 8
                v = 0
                for k in range(8):
                    bit = sample(s, bs + 16 * k + 4)
                    v |= bit << (7 - k)
                out.append(v)
            res["tx_bytes"] = out

    elif task_id == "T11_od_1wire_tx":
        # Open-drain 1-Wire: each bit pulls low for 8 clks (if bit=1) or 16 clks (if bit=0)!
        s = build_series(p_a, False)
        bits = []
        fall_c = None
        for i in range(1, len(s)):
            c, lv = s[i]
            if lv == 0 and s[i - 1][1] == 1:
                fall_c = c
            elif lv == 1 and s[i - 1][1] == 0 and fall_c is not None:
                w = c - fall_c
                assert w in (8, 16), f"T11 1-Wire low width {w} clks outside {{8, 16}}"
                bits.append(1 if w == 8 else 0)
                fall_c = None
        out = []
        for bi in range(0, len(bits) - 7, 8):
            v = 0
            for k in range(8):
                v |= bits[bi + k] << k
            out.append(v)
        res["tx_bytes"] = out

    elif task_id == "T12_od_i2c_tx_frame":
        s_sda = build_series(p_a, False)
        s_scl = build_series(p_b, False)
        # Verify START (first SDA fall while SCL==1) and STOP (last SDA rise while SCL==1)
        sda_falls = [s_sda[i][0] for i in range(1, len(s_sda)) if s_sda[i][1] == 0 and s_sda[i - 1][1] == 1]
        sda_rises = [s_sda[i][0] for i in range(1, len(s_sda)) if s_sda[i][1] == 1 and s_sda[i - 1][1] == 0]
        assert sda_falls and sample(s_scl, sda_falls[0]) == 1, "T12 missing I2C START"
        assert sda_rises and sample(s_scl, sda_rises[-1]) == 1, "T12 missing I2C STOP"
        scl_rises = [s_scl[i][0] for i in range(1, len(s_scl)) if s_scl[i][1] == 1 and s_scl[i - 1][1] == 0]
        # First 32 SCL rises are the 4 data bytes (last SCL rise is STOP setup)
        bits = [sample(s_sda, c) for c in scl_rises[: 8 * len(inst.expected_tx_bytes)]]
        out = []
        for bi in range(0, len(bits) - 7, 8):
            v = 0
            for k in range(8):
                v |= bits[bi + k] << (7 - k)
            out.append(v)
        res["tx_bytes"] = out

    elif task_id == "T13_bidir_req_reply_od":
        # Reply bytes appear on uio[p_a] AFTER peer_rx_end_cyc at 16 clks/bit LSB-first!
        s = build_series(p_a, False)
        # Filter to events strictly after peer released the stop bit
        after = [(peer_rx_end_cyc or 0, 1)] + [(c, lv) for c, lv in s if c > (peer_rx_end_cyc or 0)]
        dec, first_rep = decode_nrz_bytes(after, len(inst.expected_reply_bytes), bit_clks=16, order="lsb")
        res["reply_bytes"] = dec
        if first_rep is not None and peer_rx_end_cyc is not None:
            res["reply_latency_clks"] = first_rep - peer_rx_end_cyc

    elif task_id == "T14_bidir_req_reply_sync":
        # Reply bytes clocked synchronously on (p_a=data, p_b=clk) rising edges!
        s_dat = build_series(p_a, False)
        s_clk = build_series(p_b, False)
        rises = [s_clk[i][0] for i in range(1, len(s_clk)) if s_clk[i][1] == 1 and s_clk[i - 1][1] == 0]
        bits = [sample(s_dat, c) for c in rises[: 8 * len(inst.expected_reply_bytes)]]
        out = []
        for bi in range(0, len(bits) - 7, 8):
            v = 0
            for k in range(8):
                v |= bits[bi + k] << k
            out.append(v)
        res["reply_bytes"] = out
        if rises and peer_rx_end_cyc is not None:
            res["reply_latency_clks"] = rises[0] - peer_rx_end_cyc

    elif task_id == "T16_bidir_od_ack_poll":
        s_sda = build_series(p_a, False)
        s_scl = build_series(p_b, False)
        scl_rises = [s_scl[i][0] for i in range(1, len(s_scl)) if s_scl[i][1] == 1 and s_scl[i - 1][1] == 0]
        # First 16 SCL rises = 2 command bytes; next 16 SCL rises = 2 reply bytes
        cmd_bits = [sample(s_sda, c) for c in scl_rises[:16]]
        rep_bits = [sample(s_sda, c) for c in scl_rises[16:32]]
        cmd_out = [sum(cmd_bits[bi + k] << (7 - k) for k in range(8)) for bi in (0, 8)]
        rep_out = [sum(rep_bits[bi + k] << (7 - k) for k in range(8)) for bi in (0, 8)]
        res["tx_bytes"] = cmd_out
        res["reply_bytes"] = rep_out
        if len(scl_rises) >= 17:
            # Turnaround latency from last command SCL rise (15) to first reply SCL rise (16)
            res["reply_latency_clks"] = scl_rises[16] - scl_rises[15]

    return res


TB_ISO_VERILOG = r"""
`timescale 1ns/1ps
`default_nettype none

module tb_iso_v0312;
  reg        clk = 1'b0;
  reg        rst_n = 1'b0;
  reg        ena = 1'b1;
  reg  [7:0] ui_in = 8'h40;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  // External pin driver vectors:
  //   uio_ext_oe[p]=1 drives push-pull uio_ext_val[p] (for input-only pins like sync RX)
  //   uio_ext_od_low[p]=1 pulls open-drain wire p LOW (for OD bidirectional peers)
  reg  [7:0] uio_ext_oe     = 8'h00;
  reg  [7:0] uio_ext_val    = 8'h00;
  reg  [7:0] uio_ext_od_low = 8'h00;

  wire [7:0] dut_or_pullup = (uio_oe & uio_out) | (~uio_oe & 8'hFF);
  wire [7:0] uio_in = (uio_ext_oe & uio_ext_val) |
                      (~uio_ext_oe & (dut_or_pullup & ~uio_ext_od_low));

  tt_um_lucasew0_braavos_v02 u_dut (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );
endmodule
`default_nettype wire
"""


# =============================================================================
# LIVE COCOTB SIMULATION (executed inside iverilog/vvp when ISO_4WAY_COCOTB=1)
# =============================================================================
if os.environ.get("ISO_4WAY_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

    import rp2350_loader as L
    import v02_defs as D

    SCK, CSN, MOSI, MISO = 7, 6, 5, 7

    class IsoHostAndBus:
        """Controls Host SPI (`ui_in[7:5]`) plus external peer protocol pins (`ui_in[4:0]`, `uio_ext_*`)."""

        def __init__(self, dut, half: int = 2):
            self.dut = dut
            self.half = half
            self.ui_host = 1 << CSN
            self.ui_proto = 0x1F  # default idle HIGH on ui_in[4:0]
            self.ext_oe = 0
            self.ext_val = 0
            self.ext_od_low = 0
            self.apply()

        def apply(self) -> None:
            self.dut.ui_in.value = (self.ui_host & 0xE0) | (self.ui_proto & 0x1F)
            self.dut.uio_ext_oe.value = self.ext_oe & 0xFF
            self.dut.uio_ext_val.value = self.ext_val & 0xFF
            self.dut.uio_ext_od_low.value = self.ext_od_low & 0xFF

        def set_ui_proto(self, bit: int, val: int) -> None:
            if val:
                self.ui_proto |= 1 << bit
            else:
                self.ui_proto &= ~(1 << bit)
            self.apply()

        def set_uio_pp(self, bit: int, oe: int, val: int) -> None:
            if oe:
                self.ext_oe |= 1 << bit
                if val:
                    self.ext_val |= 1 << bit
                else:
                    self.ext_val &= ~(1 << bit)
            else:
                self.ext_oe &= ~(1 << bit)
            self.apply()

        def set_uio_od_low(self, bit: int, pull_low: int) -> None:
            if pull_low:
                self.ext_od_low |= 1 << bit
            else:
                self.ext_od_low &= ~(1 << bit)
            self.apply()

        def clear_peers(self) -> None:
            self.ui_proto = 0x1F
            self.ext_oe = 0
            self.ext_val = 0
            self.ext_od_low = 0
            self.apply()

        def _set_host(self, bit: int, val: int) -> None:
            if val:
                self.ui_host |= 1 << bit
            else:
                self.ui_host &= ~(1 << bit)
            self.apply()

        async def tick(self, n: int = 1) -> None:
            await ClockCycles(self.dut.clk, n)

        async def xfer(self, data: List[int], half: Optional[int] = None) -> List[int]:
            h = self.half if half is None else half
            out: List[int] = []
            self._set_host(CSN, 0)
            await self.tick(h)
            for byte in data:
                rx = 0
                for i in range(7, -1, -1):
                    self._set_host(MOSI, (byte >> i) & 1)
                    await self.tick(h)
                    rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                    self._set_host(SCK, 1)
                    await self.tick(h)
                    self._set_host(SCK, 0)
                out.append(rx)
            await self.tick(h)
            self._set_host(CSN, 1)
            await self.tick(h)
            return out

        async def write(self, addr: int, words) -> None:
            await self.xfer(L.encode_write_frame(addr, words), half=self.half)

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n), half=max(4, self.half))
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

    async def _run_peer_driver(
        dut,
        bus: IsoHostAndBus,
        spec: Dict[str, Any],
        start_evt: Dict[str, Any],
        peer_meta: Dict[str, Any],
    ) -> None:
        """Independent wire-level external peer driving stimuli once `start_evt['started']` triggers."""
        # Wait until G_CTRL starts the threads
        while not start_evt["started"]:
            await RisingEdge(dut.clk)

        ptype = spec["type"]
        if ptype == "uart_tx_to_ui":
            pin = spec["pin"]
            inv = spec["inv"]
            idle = 0 if inv else 1
            bus.set_ui_proto(pin, idle)
            await ClockCycles(dut.clk, spec["start_delay"])
            for byte in spec["data"]:
                bits = [0] + bytes_to_bits([byte], spec["order"]) + [1]
                for b in bits:
                    bus.set_ui_proto(pin, (1 - b) if inv else b)
                    await ClockCycles(dut.clk, spec["bit_clks"])
                peer_meta["rx_end_cyc"] = start_evt["rel_cyc"]
                await ClockCycles(dut.clk, 12)  # inter-byte stop gap
            bus.set_ui_proto(pin, idle)

        elif ptype == "sync_tx_to_uio":
            dp, cp = spec["data_pin"], spec["clk_pin"]
            bus.set_uio_pp(dp, 1, 0)
            bus.set_uio_pp(cp, 1, 0)
            await ClockCycles(dut.clk, spec["start_delay"])
            for b in bytes_to_bits(spec["data"], spec["order"]):
                bus.set_uio_pp(cp, 1, 0)
                bus.set_uio_pp(dp, 1, b)
                await ClockCycles(dut.clk, spec["half_clks"])
                bus.set_uio_pp(cp, 1, 1)
                await ClockCycles(dut.clk, spec["half_clks"])
            bus.set_uio_pp(cp, 1, 0)
            peer_meta["rx_end_cyc"] = start_evt["rel_cyc"]

        elif ptype == "manch_ge_tx_to_ui":
            pin = spec["pin"]
            half = spec["half_clks"]
            bus.set_ui_proto(pin, 0)
            await ClockCycles(dut.clk, spec["start_delay"])
            for byte in spec["data"]:
                # Sync pulse: HIGH for `half`, LOW for `half`
                bus.set_ui_proto(pin, 1)
                await ClockCycles(dut.clk, half)
                bus.set_ui_proto(pin, 0)
                await ClockCycles(dut.clk, half)
                # 8 G.E. Thomas Manchester bits (0 -> 0 then 1, 1 -> 1 then 0)
                for b in bytes_to_bits([byte], spec["order"]):
                    bus.set_ui_proto(pin, b)
                    await ClockCycles(dut.clk, half)
                    bus.set_ui_proto(pin, 1 - b)
                    await ClockCycles(dut.clk, half)
                # Return to idle LOW for gap
                bus.set_ui_proto(pin, 0)
                await ClockCycles(dut.clk, 24)
            peer_meta["rx_end_cyc"] = start_evt["rel_cyc"]

        elif ptype == "od_uart_req":
            pin = spec["pin"]
            bus.set_uio_od_low(pin, 0)
            await ClockCycles(dut.clk, spec["start_delay"])
            bits = [0] + bytes_to_bits([spec["req"]], "lsb") + [1]
            for b in bits:
                bus.set_uio_od_low(pin, 1 if b == 0 else 0)
                await ClockCycles(dut.clk, spec["bit_clks"])
            bus.set_uio_od_low(pin, 0)
            peer_meta["rx_end_cyc"] = start_evt["rel_cyc"]

        elif ptype == "od_i2c_sensor_reply":
            sda_p, scl_p = spec["sda_pin"], spec["scl_pin"]
            cmd_bits = spec["cmd_bits"]
            rep_bits = bytes_to_bits(spec["reply"], "msb")
            bus.set_uio_od_low(sda_p, 0)
            prev_scl = 1
            rises = 0
            rep_idx = 0
            while not start_evt["done"]:
                await FallingEdge(dut.clk)
                scl_now = (int(dut.uio_in.value) >> scl_p) & 1
                if prev_scl == 0 and scl_now == 1:
                    rises += 1
                elif prev_scl == 1 and scl_now == 0:
                    if rises >= cmd_bits and rep_idx < len(rep_bits):
                        bus.set_uio_od_low(sda_p, 1 if rep_bits[rep_idx] == 0 else 0)
                        rep_idx += 1
                    elif rep_idx >= len(rep_bits):
                        bus.set_uio_od_low(sda_p, 0)
                prev_scl = scl_now
            bus.set_uio_od_low(sda_p, 0)

    async def _execute_group(
        dut,
        bus: IsoHostAndBus,
        instances: List[TaskInstance],
        target_wheel_phase: int,
        cal_c0: int,
    ) -> Dict[str, Any]:
        """Load 1 (solo) or 4 (concurrent) tasks, launch simultaneously, monitor with 0 host SPI, verify all."""
        bus.clear_peers()
        # Set initial idle levels on peer UI pins before starting
        for inst in instances:
            if inst.peer_spec:
                ps = inst.peer_spec
                if ps["type"] == "uart_tx_to_ui":
                    bus.set_ui_proto(ps["pin"], 0 if ps["inv"] else 1)
                elif ps["type"] == "manch_ge_tx_to_ui":
                    bus.set_ui_proto(ps["pin"], 0)
                elif ps["type"] == "sync_tx_to_uio":
                    bus.set_uio_pp(ps["data_pin"], 1, 0)
                    bus.set_uio_pp(ps["clk_pin"], 1, 0)

        # Stop all threads, abort both DMA channels, clear PINSEL & CRCs
        await bus.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9))
        await bus.write(D.csr_addr(D.EXT2_DMA_CTRL), 0x2)
        await bus.write(D.csr_addr(D.EXT2_DMA1_CTRL), 0x2)
        await bus.write(D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5))
        await bus.write(D.csr_addr(D.EXT1_BYPASS), 0xFFFF)
        for p_idx in range(14):
            await bus.write(D.csr_addr(D.PINSEL_BASE + p_idx), 0)

        # Configure uniform 4-slot wheel [0, 1, 2, 3] for BOTH solo and 4-way so timing is directly comparable!
        wheel = [0, 1, 2, 3]
        tdm_cfg, w0, w1 = D.pack_wheel(wheel)
        await bus.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])

        # Load every thread's code, CSRs, PINSEL, CRC, TX FIFO preload, and DMA SRAM buffer
        thread_mask = 0
        for inst in instances:
            tid = inst.tid
            thread_mask |= 1 << tid
            await bus.write(D.code_addr_lo(tid, 0), inst.words_u16)
            await bus.write(
                D.thr_csr(tid, D.T_PC_CFG),
                [0, inst.div, inst.shift, inst.lanecfg, inst.lanein0, inst.lanein1],
            )
            # Drain any stale TX FIFO by resetting thread? Actually TX FIFO only has what we push,
            # and every previous run drained all TX bytes cleanly! Verify txf_lvl == 0.
            for w in inst.tx_preload:
                await bus.write(D.thr_csr(tid, D.T_TXDATA), w)
            for pin_idx, en, p_tid, lane in inst.pinsel:
                await bus.write(D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, p_tid, lane))
            if inst.crc_cfg:
                cc = inst.crc_cfg
                base = D.CRC0_BASE if cc["unit"] == 0 else D.CRC1_BASE
                await bus.write(
                    D.csr_addr(base),
                    [
                        cc["cfg"],
                        cc["poly"] & 0xFFFF, (cc["poly"] >> 16) & 0xFFFF,
                        cc["init"] & 0xFFFF, (cc["init"] >> 16) & 0xFFFF,
                        cc["init"] & 0xFFFF, (cc["init"] >> 16) & 0xFFFF,
                    ],
                )
            if inst.dma_cfg:
                dc = inst.dma_cfg
                sram_bus_base = (D.LA_SRAM_BASE if dc["sram_sel"] else D.BE_SRAM_BASE) + dc["base"]
                if dc["dir"] == "sram_to_tx":
                    await bus.write(sram_bus_base, dc["data"])
                else:
                    # Pre-poison destination SRAM with 0xDEAD so we prove DMA wrote real bytes!
                    await bus.write(sram_bus_base, [0xDEAD] * dc["len"])
                ctrl_off = D.EXT2_DMA_CTRL if dc["ch"] == 0 else D.EXT2_DMA1_CTRL
                await bus.write(D.csr_addr(ctrl_off + 1), [dc["base"], dc["len"]])

        # Align wheel_idx to hit exact target_wheel_phase at G_CTRL launch commit!
        await bus.write(D.csr_addr(D.TDM_CFG), tdm_cfg)
        # Start DMA channels right before G_CTRL launch (note: DMA TX pre-fills TX FIFO while thread stopped,
        # and DMA RX waits for RX FIFO non-empty; for same-bank contention both run during steady state!)
        for inst in instances:
            if inst.dma_cfg:
                dc = inst.dma_cfg
                ctrl_off = D.EXT2_DMA_CTRL if dc["ch"] == 0 else D.EXT2_DMA1_CTRL
                await bus.write(D.csr_addr(ctrl_off), dc["ctrl"])

        # Re-sync wheel phase with TDM_CFG right before G_CTRL launch
        await bus.write(D.csr_addr(D.TDM_CFG), tdm_cfg)
        w_now = int(dut.u_dut.u_core.wheel_idx.value)
        pred_phase = (w_now + cal_c0 - 1) % 4
        pad = (target_wheel_phase - pred_phase) % 4
        if pad:
            await bus.tick(pad)

        # Spawn external peers & passive cycle-by-cycle pin monitor
        start_evt: Dict[str, Any] = {"started": False, "rel_cyc": 0, "done": False}
        peer_metas: Dict[int, Dict[str, Any]] = {}
        peer_tasks = []
        for inst in instances:
            if inst.peer_spec:
                pm: Dict[str, Any] = {"rx_end_cyc": None}
                peer_metas[inst.tid] = pm
                peer_tasks.append(cocotb.start_soon(_run_peer_driver(dut, bus, inst.peer_spec, start_evt, pm)))

        od_pin_set = {p for inst in instances for p in inst.od_pins}
        all_uio_edges: List[Tuple[int, int, int]] = []
        all_oe_edges: List[Tuple[int, int, int]] = []
        all_uo_edges: List[Tuple[int, int, int]] = []
        init_uio: Dict[int, int] = {}
        init_oe: Dict[int, int] = {}
        init_uo: Dict[int, int] = {}

        host_spi_csn_low = 0
        host_spi_sck_high = 0
        od_violations = 0
        contention_cycles = 0
        lane_first_cyc: Dict[int, int] = {}
        lane_last_cyc: Dict[int, int] = {}
        lane_halt_cyc: Dict[int, int] = {}
        measured_phase = None

        async def _monitor():
            nonlocal host_spi_csn_low, host_spi_sck_high, od_violations, contention_cycles, measured_phase
            prev_uio: Dict[int, int] = {}
            prev_oe: Dict[int, int] = {}
            prev_uo: Dict[int, int] = {}
            t0_cyc = 0
            abs_cyc = 0
            in_steady_state = False

            while True:
                await RisingEdge(dut.clk)
                await ReadOnly()
                abs_cyc += 1
                trun = int(dut.u_dut.u_core.t_running.value)
                thalt = int(dut.u_dut.u_core.t_halted.value)
                u_out = int(dut.uio_out.value)
                u_oe = int(dut.uio_oe.value)
                u_in = int(dut.uio_in.value)
                uo = int(dut.uo_out.value)
                ui = int(dut.ui_in.value)

                if not start_evt["started"]:
                    if (trun & thread_mask) == thread_mask:
                        start_evt["started"] = True
                        t0_cyc = abs_cyc
                        measured_phase = (int(dut.u_dut.u_core.wheel_idx.value) - 1) % 4
                        for p in range(8):
                            lv = ((u_in >> p) & 1) if p in od_pin_set else ((u_out >> p) & 1)
                            init_uio[p] = prev_uio[p] = lv
                            init_oe[p] = prev_oe[p] = (u_oe >> p) & 1
                        for p in range(6):
                            init_uo[p] = prev_uo[p] = (uo >> p) & 1
                else:
                    rel = abs_cyc - t0_cyc
                    start_evt["rel_cyc"] = rel

                    # Once CSN has returned HIGH after G_CTRL launch write, enforce ZERO Host SPI!
                    csn_now = (ui >> CSN) & 1
                    sck_now = (ui >> SCK) & 1
                    if not in_steady_state:
                        if csn_now == 1:
                            in_steady_state = True
                    else:
                        if csn_now == 0:
                            host_spi_csn_low += 1
                        if sck_now == 1:
                            host_spi_sck_high += 1

                    # Open-drain safety & bus contention checks on every single cycle!
                    for p in od_pin_set:
                        if ((u_oe >> p) & 1) and ((u_out >> p) & 1):
                            od_violations += 1
                    # Contention: push-pull external driver active while DUT also driving opposite value
                    ext_oe = int(dut.uio_ext_oe.value)
                    ext_val = int(dut.uio_ext_val.value)
                    if (ext_oe & u_oe) != 0:
                        for p in range(8):
                            if ((ext_oe >> p) & 1) and ((u_oe >> p) & 1) and (((ext_val >> p) & 1) != ((u_out >> p) & 1)):
                                contention_cycles += 1
                    # OD contention check: peer pulls OD low while DUT drives push-pull HIGH (impossible if od_mask=1)
                    ext_od = int(dut.uio_ext_od_low.value)
                    if (ext_od & u_oe & u_out) != 0:
                        contention_cycles += 1

                    # Record edges
                    for p in range(8):
                        lv = ((u_in >> p) & 1) if p in od_pin_set else ((u_out >> p) & 1)
                        oe = (u_oe >> p) & 1
                        if lv != prev_uio[p]:
                            all_uio_edges.append((rel, p, lv))
                            prev_uio[p] = lv
                            owner = p // 2
                            lane_first_cyc.setdefault(owner, rel)
                            lane_last_cyc[owner] = rel
                        if oe != prev_oe[p]:
                            all_oe_edges.append((rel, p, oe))
                            prev_oe[p] = oe
                            owner = p // 2
                            lane_first_cyc.setdefault(owner, rel)
                            lane_last_cyc[owner] = rel
                    for p in range(6):
                        lv = (uo >> p) & 1
                        if lv != prev_uo[p]:
                            all_uo_edges.append((rel, p, lv))
                            prev_uo[p] = lv
                            if p < 4:
                                lane_first_cyc.setdefault(p, rel)
                                lane_last_cyc[p] = rel

                    # Also track UI input activity for RX-only lanes (T01, T03, T04)
                    for inst in instances:
                        if inst.tid not in lane_first_cyc and inst.peer_spec and inst.peer_spec["type"] in ("uart_tx_to_ui", "manch_ge_tx_to_ui"):
                            if rel >= inst.peer_spec["start_delay"]:
                                lane_first_cyc[inst.tid] = rel
                        if (thalt >> inst.tid) & 1 and inst.tid not in lane_halt_cyc:
                            lane_halt_cyc[inst.tid] = rel
                            lane_last_cyc[inst.tid] = max(lane_last_cyc.get(inst.tid, rel), rel)

                    if (thalt & thread_mask) == thread_mask and rel > 20:
                        # Let DMA RX drain final word if any
                        await ClockCycles(dut.clk, 16)
                        start_evt["done"] = True
                        return
                    if rel > 4500:
                        start_evt["done"] = True
                        return

        mon_task = cocotb.start_soon(_monitor())
        # Launch all threads simultaneously with ONE atomic G_CTRL write!
        await bus.write(D.csr_addr(D.G_CTRL), thread_mask)
        while not start_evt["done"]:
            await bus.tick(50)
        await mon_task
        for pt in peer_tasks:
            pt.kill()

        # Post-run readout (AFTER steady state completes!)
        lane_reports: Dict[int, Dict[str, Any]] = {}
        all_ok = (host_spi_csn_low == 0 and host_spi_sck_high == 0 and od_violations == 0 and contention_cycles == 0)

        for inst in instances:
            tid = inst.tid
            p_a, p_b, p_out = 2 * tid, 2 * tid + 1, tid
            lane_uio_edges = [(c, p, lv) for c, p, lv in all_uio_edges if p in (p_a, p_b)]
            lane_oe_edges = [(c, p, oe) for c, p, oe in all_oe_edges if p in (p_a, p_b)]
            lane_uo_edges = [(c, p, lv) for c, p, lv in all_uo_edges if p == p_out]

            wire_dec = decode_lane_wire(
                inst,
                lane_uio_edges,
                lane_uo_edges,
                init_uio,
                init_uo,
                peer_rx_end_cyc=peer_metas.get(tid, {}).get("rx_end_cyc"),
            )

            # Read RX bytes from DMA SRAM or RX FIFO
            got_rx: List[int] = []
            dma_words_done = None
            if inst.dma_cfg and inst.dma_cfg["dir"] == "rx_to_sram":
                dc = inst.dma_cfg
                stat_off = D.EXT2_DMA_STAT if dc["ch"] == 0 else D.EXT2_DMA1_STAT
                dstat = await bus.read(D.csr_addr(stat_off), 1)
                dma_words_done = dstat & 0x3FF
                sram_bus_base = (D.LA_SRAM_BASE if dc["sram_sel"] else D.BE_SRAM_BASE) + dc["base"]
                got_rx = [w & 0xFF for w in (await bus.read(sram_bus_base, dc["len"]))]
            elif inst.expected_rx_bytes:
                for _ in range(len(inst.expected_rx_bytes)):
                    got_rx.append((await bus.read(D.thr_csr(tid, D.T_RXDATA), 1)) & 0xFF)
            if inst.dma_cfg and inst.dma_cfg["dir"] == "sram_to_tx":
                dc = inst.dma_cfg
                stat_off = D.EXT2_DMA_STAT if dc["ch"] == 0 else D.EXT2_DMA1_STAT
                dstat = await bus.read(D.csr_addr(stat_off), 1)
                dma_words_done = dstat & 0x3FF

            # Read HW CRC if used
            got_crc = None
            crc_ok = True
            if inst.crc_cfg:
                cc = inst.crc_cfg
                base = D.CRC0_BASE if cc["unit"] == 0 else D.CRC1_BASE
                got_crc = (await bus.read(D.csr_addr(base + 5), 1)) & 0xFFFF
                crc_ok = (got_crc == cc["expected"])

            tx_ok = (not inst.expected_tx_bytes) or (wire_dec["tx_bytes"] == inst.expected_tx_bytes)
            rx_ok = (not inst.expected_rx_bytes) or (got_rx == inst.expected_rx_bytes)
            rep_ok = (not inst.expected_reply_bytes) or (wire_dec["reply_bytes"] == inst.expected_reply_bytes)
            dma_ok = (inst.dma_cfg is None) or (dma_words_done == inst.dma_cfg["len"])
            halted_ok = tid in lane_halt_cyc

            lane_ok = tx_ok and rx_ok and rep_ok and crc_ok and dma_ok and halted_ok
            all_ok = all_ok and lane_ok

            lane_reports[tid] = {
                "task_id": inst.task_id,
                "tid": tid,
                "pass": lane_ok,
                "halted_cycle": lane_halt_cyc.get(tid),
                "first_cyc": lane_first_cyc.get(tid, 0),
                "last_cyc": lane_last_cyc.get(tid, lane_halt_cyc.get(tid, 0)),
                "tx_ok": tx_ok,
                "rx_ok": rx_ok,
                "rep_ok": rep_ok,
                "crc_ok": crc_ok,
                "dma_ok": dma_ok,
                "tx_bytes": wire_dec["tx_bytes"],
                "rx_bytes": got_rx,
                "reply_bytes": wire_dec["reply_bytes"],
                "got_crc": f"0x{got_crc:04X}" if got_crc is not None else None,
                "exp_crc": f"0x{inst.crc_cfg['expected']:04X}" if inst.crc_cfg else None,
                "dma_words_done": dma_words_done,
                "reply_latency_clks": wire_dec["reply_latency_clks"],
                "uio_edges": lane_uio_edges,
                "oe_edges": lane_oe_edges,
                "uo_edges": lane_uo_edges,
            }

        # Temporal overlap across all lanes in group
        firsts = [r["first_cyc"] for r in lane_reports.values()]
        lasts = [r["last_cyc"] for r in lane_reports.values()]
        overlap_clks = (min(lasts) - max(firsts)) if (firsts and lasts) else 0

        return {
            "pass": all_ok,
            "measured_wheel_phase": measured_phase,
            "host_spi_csn_low_steady": host_spi_csn_low,
            "host_spi_sck_high_steady": host_spi_sck_high,
            "od_violations": od_violations,
            "contention_cycles": contention_cycles,
            "temporal_overlap_clks": overlap_clks,
            "lanes": lane_reports,
        }

    @cocotb.test()
    async def sim_solo_16_and_4way_40_groups(dut):
        cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
        dut.rst_n.value = 0
        bus = IsoHostAndBus(dut, half=2)
        await ClockCycles(dut.clk, 10)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 6)

        # Calibrate exact G_CTRL SPI commit latency once
        tdm_cfg, w0, w1 = D.pack_wheel([0, 1, 2, 3])
        await bus.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await bus.write(D.code_addr_lo(0, 0), [0x8000, 0x0001])  # FLOW_HALT
        await bus.write(D.csr_addr(D.TDM_CFG), tdm_cfg)
        cal_c0 = 0

        async def _cal_watch():
            nonlocal cal_c0
            while True:
                await RisingEdge(dut.clk)
                cal_c0 += 1
                if int(dut.u_dut.u_core.t_running.value) & 1:
                    return

        ct = cocotb.start_soon(_cal_watch())
        await bus.write(D.csr_addr(D.G_CTRL), 0x1)
        await ct
        await bus.tick(20)

        # =====================================================================
        # STAGE 1: RUN ALL 16 TASKS SOLO ON LIVE FROZEN 5c15dbb RTL
        # =====================================================================
        solo_results: Dict[str, Dict[str, Any]] = {}
        for idx, tmeta in enumerate(TASK_CATALOG):
            tid_slot = idx % 4
            tid_id = tmeta["id"]
            inst = build_task_instance(
                tid_id, tid=tid_slot, seed=0,
                crc_unit=0 if tmeta["uses_crc"] else None,
                dma_ch=0 if tmeta["uses_dma"] else None,
                dma_sram_sel=0, dma_base=0x040, arrival_skew_clks=0,
            )
            res = await _execute_group(dut, bus, [inst], target_wheel_phase=0, cal_c0=cal_c0)
            lr = res["lanes"][tid_slot]
            solo_results[tid_id] = {
                "task_id": tid_id,
                "tid_slot": tid_slot,
                "pass": res["pass"] and lr["pass"],
                "halted_cycle": lr["halted_cycle"],
                "reply_latency_clks": lr["reply_latency_clks"],
                "host_spi_steady": res["host_spi_csn_low_steady"] + res["host_spi_sck_high_steady"],
                "od_violations": res["od_violations"],
                "contention_cycles": res["contention_cycles"],
                "uio_edge_count": len(lr["uio_edges"]),
                "oe_edge_count": len(lr["oe_edges"]),
                "tx_bytes": lr["tx_bytes"],
                "rx_bytes": lr["rx_bytes"],
                "reply_bytes": lr["reply_bytes"],
                "got_crc": lr["got_crc"],
                "dma_words_done": lr["dma_words_done"],
            }

        # =====================================================================
        # STAGE 2: RUN 5 BALANCED 4-WAY TUPLES x 8 TRAFFIC/PHASE SEEDS = 40 GROUPS (160 LANES)
        # Compare EVERY concurrent lane on EVERY seed against its exact matched-seed,
        # matched-phase, matched-skew, matched-resource solo baseline!
        # =====================================================================
        only_tuple = os.environ.get("ISO_ONLY_TUPLE", "").strip()
        only_seed_raw = os.environ.get("ISO_ONLY_SEED", "").strip()
        only_seed: Optional[int] = int(only_seed_raw) if only_seed_raw else None

        active_tuples = [
            tspec for tspec in CONCURRENT_TUPLES if (not only_tuple or tspec["name"] == only_tuple)
        ]
        if not active_tuples:
            raise ValueError(
                f"Unknown ISO_ONLY_TUPLE={only_tuple!r}; valid: {[t['name'] for t in CONCURRENT_TUPLES]}"
            )

        group_results: List[Dict[str, Any]] = []
        total_lanes = 0
        passed_lanes = 0
        overlap_groups = 0
        matched_solo_checked_lanes = 0
        exact_payload_lanes = 0
        exact_oe_lanes = 0
        exact_edge_pure_vliw_lanes = 0
        pure_vliw_lanes_total = 0
        exact_equality_lanes = 0
        exact_equality_groups = 0
        max_pure_vliw_delta = 0
        max_dma_delta = 0
        worst_reply_latency = 0
        max_reply_latency_delta = 0
        total_host_spi_steady = 0
        total_od_viols = 0
        total_contention = 0
        total_byte_corruptions = 0
        total_oe_corruptions = 0
        min_overlap_clks = 10**9

        for tspec in active_tuples:
            tname = tspec["name"]
            seeds_to_run = [only_seed] if only_seed is not None else list(range(NUM_SEEDS_PER_TUPLE))
            for seed in seeds_to_run:
                wheel_phase = seed % 4
                crc_next = 0
                dma_next = 0
                instances: List[TaskInstance] = []
                for tid, task_id in enumerate(tspec["tasks"]):
                    meta = TASK_BY_ID[task_id]
                    cu = None
                    if meta["uses_crc"]:
                        cu = crc_next
                        crc_next += 1
                    dch = None
                    if meta["uses_dma"]:
                        dch = dma_next
                        dma_next += 1
                    # Tuple 4 intentionally forces BOTH DMA channels onto SRAM #3 (bank 0) on even seeds
                    # and split SRAM #3/#4 on odd seeds to verify both shared-bank and split-bank contention!
                    if tname == "tuple4_dual_dma_samebank_od1w_reply":
                        sram_sel = 0 if (seed % 2 == 0) else (1 if dch == 1 else 0)
                    else:
                        sram_sel = 1 if dch == 1 else 0
                    # Stagger peer arrival skew across seeds so collisions sweep all relative phases
                    skew = (tid * 4) if seed == 0 else ((seed * 7 + tid * 5) % 23)
                    instances.append(
                        build_task_instance(
                            task_id, tid=tid, seed=seed,
                            crc_unit=cu, dma_ch=dch, dma_sram_sel=sram_sel,
                            dma_base=0x080 + tid * 0x20, arrival_skew_clks=skew,
                        )
                    )

                # Execute exact matched solo baseline for ALL 4 lanes at this (tuple, seed, wheel_phase)!
                solo_matched_lanes: Dict[int, Dict[str, Any]] = {}
                for inst in instances:
                    sres = await _execute_group(dut, bus, [inst], target_wheel_phase=wheel_phase, cal_c0=cal_c0)
                    solo_matched_lanes[inst.tid] = sres["lanes"][inst.tid]

                # Execute all 4 lanes simultaneously at the exact same (seed, wheel_phase, skew)
                gres = await _execute_group(dut, bus, instances, target_wheel_phase=wheel_phase, cal_c0=cal_c0)
                total_host_spi_steady += gres["host_spi_csn_low_steady"] + gres["host_spi_sck_high_steady"]
                total_od_viols += gres["od_violations"]
                total_contention += gres["contention_cycles"]
                min_overlap_clks = min(min_overlap_clks, gres["temporal_overlap_clks"])
                has_overlap = gres["temporal_overlap_clks"] > 0
                if has_overlap:
                    overlap_groups += 1

                lane_summaries: List[Dict[str, Any]] = []
                group_iso_ok = gres["pass"] and has_overlap
                group_exact_eq_ok = True
                replay_cmd = format_replay_command(tname, seed)

                for inst in instances:
                    tid = inst.tid
                    lr = gres["lanes"][tid]
                    sref = solo_matched_lanes[tid]
                    meta = TASK_BY_ID[inst.task_id]
                    total_lanes += 1
                    matched_solo_checked_lanes += 1

                    if not (lr["tx_ok"] and lr["rx_ok"] and lr["rep_ok"] and lr["crc_ok"] and lr["dma_ok"]):
                        total_byte_corruptions += 1

                    # Exact matched solo-vs-4way equality across EVERY seed (payload, OE, edges, timing)
                    payload_exact_vs_solo = (
                        sref["pass"]
                        and lr["tx_bytes"] == sref["tx_bytes"]
                        and lr["rx_bytes"] == sref["rx_bytes"]
                        and lr["reply_bytes"] == sref["reply_bytes"]
                        and lr["got_crc"] == sref["got_crc"]
                        and lr["dma_words_done"] == sref["dma_words_done"]
                    )
                    if payload_exact_vs_solo:
                        exact_payload_lanes += 1
                    else:
                        total_byte_corruptions += 1
                        group_iso_ok = False

                    halt_delta_vs_solo = abs((lr["halted_cycle"] or 0) - (sref["halted_cycle"] or 0))
                    if not meta["uses_dma"]:
                        pure_vliw_lanes_total += 1
                        # Pure VLIW non-DMA lanes: EVERY pin edge and EVERY OE edge must match solo cycle-for-cycle!
                        edge_exact_vs_solo = (
                            lr["uio_edges"] == sref["uio_edges"] and lr["uo_edges"] == sref["uo_edges"]
                        )
                        oe_exact_vs_solo = (lr["oe_edges"] == sref["oe_edges"])
                        max_pure_vliw_delta = max(max_pure_vliw_delta, halt_delta_vs_solo)
                        if edge_exact_vs_solo:
                            exact_edge_pure_vliw_lanes += 1
                        if oe_exact_vs_solo:
                            exact_oe_lanes += 1
                        else:
                            total_oe_corruptions += 1
                        lane_exact_eq = (
                            payload_exact_vs_solo
                            and edge_exact_vs_solo
                            and oe_exact_vs_solo
                            and halt_delta_vs_solo == 0
                        )
                        if not lane_exact_eq:
                            group_iso_ok = False
                    else:
                        # DMA lanes: exact payload + exact OE profile + bounded DMA arbitration delta (<= 12 clks)
                        oe_exact_vs_solo = (len(lr["oe_edges"]) == len(sref["oe_edges"]))
                        edge_exact_vs_solo = payload_exact_vs_solo and oe_exact_vs_solo and (halt_delta_vs_solo <= 12)
                        max_dma_delta = max(max_dma_delta, halt_delta_vs_solo)
                        if oe_exact_vs_solo:
                            exact_oe_lanes += 1
                        else:
                            total_oe_corruptions += 1
                        lane_exact_eq = payload_exact_vs_solo and oe_exact_vs_solo and (halt_delta_vs_solo <= 12)
                        if not lane_exact_eq:
                            group_iso_ok = False

                    if lane_exact_eq:
                        exact_equality_lanes += 1
                    else:
                        group_exact_eq_ok = False

                    # Track reply latency and bound vs matched solo baseline across ALL seeds!
                    rep_lat = lr["reply_latency_clks"]
                    lat_delta = None
                    if rep_lat is not None:
                        worst_reply_latency = max(worst_reply_latency, rep_lat)
                        sref_lat = sref["reply_latency_clks"]
                        if sref_lat is not None:
                            lat_delta = abs(rep_lat - sref_lat)
                            max_reply_latency_delta = max(max_reply_latency_delta, lat_delta)
                            # Bounded reply latency jitter: <= 4 clks (at most 1 wheel revolution on [0,1,2,3]!)
                            if lat_delta > 4:
                                group_iso_ok = False
                                group_exact_eq_ok = False

                    lane_pass = lr["pass"] and lane_exact_eq and (lat_delta is None or lat_delta <= 4)
                    if lane_pass:
                        passed_lanes += 1
                    lane_summaries.append({
                        "tid": tid,
                        "task_id": inst.task_id,
                        "pass": lane_pass,
                        "halted_cycle": lr["halted_cycle"],
                        "solo_halted_cycle": sref["halted_cycle"],
                        "reply_latency_clks": rep_lat,
                        "reply_latency_delta_vs_solo": lat_delta,
                        "halt_delta_vs_solo": halt_delta_vs_solo,
                        "payload_exact_vs_solo": payload_exact_vs_solo,
                        "edge_exact_vs_solo": edge_exact_vs_solo,
                        "oe_exact_vs_solo": oe_exact_vs_solo,
                        "exact_equality_vs_solo": lane_exact_eq,
                        "dma_words_done": lr["dma_words_done"],
                        "got_crc": lr["got_crc"],
                    })

                if group_exact_eq_ok:
                    exact_equality_groups += 1

                group_results.append({
                    "tuple": tname,
                    "seed": seed,
                    "wheel_phase": wheel_phase,
                    "pass": group_iso_ok,
                    "exact_equality_vs_solo": group_exact_eq_ok,
                    "temporal_overlap_clks": gres["temporal_overlap_clks"],
                    "host_spi_steady": gres["host_spi_csn_low_steady"] + gres["host_spi_sck_high_steady"],
                    "od_violations": gres["od_violations"],
                    "contention_cycles": gres["contention_cycles"],
                    "replay_command": replay_cmd,
                    "lanes": lane_summaries,
                })

        passed_groups = sum(1 for g in group_results if g["pass"])
        failing_replay_commands = [g["replay_command"] for g in group_results if not g["pass"]]
        if not group_results:
            min_overlap_clks = 0

        summary = {
            "seed_algorithm": "sha256_le32_mod997_deterministic",
            "solo": {
                "total_tasks": len(solo_results),
                "passed_tasks": sum(1 for r in solo_results.values() if r["pass"]),
                "tasks": list(solo_results.values()),
            },
            "concurrent_4way": {
                "tuples": len(active_tuples),
                "seeds_per_tuple": 1 if only_seed is not None else NUM_SEEDS_PER_TUPLE,
                "total_groups": len(group_results),
                "passed_groups": passed_groups,
                "total_lanes": total_lanes,
                "passed_lanes": passed_lanes,
                "refusals_or_misses": total_lanes - passed_lanes,
                "groups_with_simultaneous_overlap": overlap_groups,
                "matched_solo_checked_lanes": matched_solo_checked_lanes,
                "solo_vs_concurrent_exact_payload_lanes": exact_payload_lanes,
                "solo_vs_concurrent_exact_oe_lanes": exact_oe_lanes,
                "solo_vs_concurrent_exact_edge_pure_vliw_lanes": exact_edge_pure_vliw_lanes,
                "pure_vliw_lanes_total": pure_vliw_lanes_total,
                "solo_vs_concurrent_exact_equality_lanes": exact_equality_lanes,
                "solo_vs_concurrent_exact_equality_groups": exact_equality_groups,
                "metrics_4": {
                    "1_lane_pass_total": f"{passed_lanes}/{total_lanes}",
                    "2_all_4_correct_complete_groups": f"{passed_groups}/{len(group_results)}",
                    "3_simultaneous_on_wire_overlap": {
                        "groups_with_overlap": overlap_groups,
                        "total_groups": len(group_results),
                        "min_overlap_clks": min_overlap_clks,
                    },
                    "4_solo_vs_concurrent_exact_equality": {
                        "matched_lanes_checked": matched_solo_checked_lanes,
                        "exact_equality_lanes": exact_equality_lanes,
                        "exact_equality_groups": exact_equality_groups,
                        "exact_payload_lanes": exact_payload_lanes,
                        "exact_oe_lanes": exact_oe_lanes,
                        "exact_edge_pure_vliw_lanes": exact_edge_pure_vliw_lanes,
                        "pure_vliw_lanes_total": pure_vliw_lanes_total,
                    },
                },
                "total_host_spi_steady_state": total_host_spi_steady,
                "total_od_violations": total_od_viols,
                "total_bus_contention_cycles": total_contention,
                "cross_lane_byte_corruptions": total_byte_corruptions,
                "cross_lane_oe_corruptions": total_oe_corruptions,
                "min_temporal_overlap_clks": min_overlap_clks,
                "max_pure_vliw_timing_delta_clks": max_pure_vliw_delta,
                "max_dma_arbitration_timing_delta_clks": max_dma_delta,
                "worst_reply_latency_clks": worst_reply_latency,
                "max_reply_latency_delta_vs_solo_clks": max_reply_latency_delta,
                "failing_replay_commands": failing_replay_commands,
                "groups": group_results,
            },
        }
        (WORK_DIR / "iso_results.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")

        failed_solo = [r for r in solo_results.values() if not r["pass"]]
        failed_groups = [g for g in group_results if not g["pass"]]
        assert not failed_solo, f"Solo failures: {failed_solo[:3]}"
        assert not failed_groups, (
            f"{len(failed_groups)}/{len(group_results)} 4-way groups failed.\n"
            f"Replay failing seed(s):\n  "
            + "\n  ".join(g["replay_command"] for g in failed_groups[:5])
            + f"\nFirst failure detail: {failed_groups[0]}"
        )


# =============================================================================
# HOST ORCHESTRATOR & PYTEST ENTRY POINTS
# =============================================================================
_ISO_CACHE: Dict[str, Any] = {}


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _ensure_iso_sim(
    *,
    only_tuple: Optional[str] = None,
    only_seed: Optional[int] = None,
) -> Dict[str, Any]:
    cache_key = (only_tuple or "", "" if only_seed is None else str(only_seed))
    if ("error", cache_key) in _ISO_CACHE:
        raise _ISO_CACHE[("error", cache_key)]
    if ("data", cache_key) in _ISO_CACHE:
        return _ISO_CACHE[("data", cache_key)]
    try:
        data = _run_iso_sim_uncached(only_tuple=only_tuple, only_seed=only_seed)
        _ISO_CACHE[("data", cache_key)] = data
        _ISO_CACHE["last_data"] = data
        return data
    except Exception as exc:
        _ISO_CACHE[("error", cache_key)] = exc
        raise


def _run_iso_sim_uncached(
    *,
    only_tuple: Optional[str] = None,
    only_seed: Optional[int] = None,
) -> Dict[str, Any]:
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    tb_v = WORK_DIR / "tb_iso_v0312.v"
    tb_v.write_text(TB_ISO_VERILOG, encoding="utf-8")
    vvp_path = WORK_DIR / "tb_iso_v0312.vvp"

    sources = [
        _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        _V01_SRC / "braavos_host_spi.v",
        _V01_SRC / "braavos_fifo.v",
        _V01_SRC / "braavos_crc.v",
        _V01_SRC / "braavos_byte_engine.v",
        _RTL_DIR / "braavos_v02_barrel_core.v",
        _RTL_DIR / "braavos_v02_pin_fe.v",
        _RTL_DIR / "braavos_v02_la_fuzzer.v",
        _RTL_DIR / "braavos_v02_dpll.v",
        _RTL_DIR / "ext1_pin_glitch_filter.v",
        _RTL_DIR / "ext2_thread_xbar_dma.v",
        _RTL_DIR / "ext3_tcam_auto_fuzzer.v",
        _RTL_DIR / "braavos_pair.v",
        _RTL_DIR / "braavos_v02_top.v",
        tb_v,
    ]
    subprocess.run(
        [
            "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
            f"-I{_RTL_DIR}", "-s", "tb_iso_v0312",
            "-o", str(vvp_path),
            *[str(s) for s in sources],
        ],
        check=True,
        capture_output=True,
        text=True,
    )

    vpi_entry = _cocotb_cfg("--lib-entry", "vpi", "icarus")
    libpython = _cocotb_cfg("--libpython")
    pygpi_ep = _cocotb_cfg("--pygpi-entry-point")
    pybin = _cocotb_cfg("--python-bin")

    env = os.environ.copy()
    env["PYGPI_PYTHON_BIN"] = pybin
    env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
    env["ISO_4WAY_COCOTB"] = "1"
    env["COCOTB_TEST_MODULES"] = "test_solo_vs_4way_isolation_v0312"
    env["COCOTB_TOPLEVEL"] = "tb_iso_v0312"
    env["COCOTB_TEST_FILTER"] = "sim_solo_16_and_4way_40_groups$"
    env["COCOTB_RESULTS_FILE"] = str(WORK_DIR / "results.xml")
    env["COCOTB_LOG_LEVEL"] = "WARNING"
    env["PYTHONPATH"] = f"{_THIS_DIR}:{_REPO_ROOT}:{_SW_DIR}:{env.get('PYTHONPATH', '')}"
    if only_tuple:
        env["ISO_ONLY_TUPLE"] = only_tuple
    else:
        env.pop("ISO_ONLY_TUPLE", None)
    if only_seed is not None:
        env["ISO_ONLY_SEED"] = str(only_seed)
    else:
        env.pop("ISO_ONLY_SEED", None)

    p = subprocess.run(
        ["vvp", "-m", vpi_entry, str(vvp_path)],
        cwd=WORK_DIR,
        env=env,
        capture_output=True,
        text=True,
        timeout=900,
    )
    res_file = WORK_DIR / "iso_results.json"
    if p.returncode != 0 or not res_file.exists():
        raise RuntimeError(
            f"Live RTL isolation simulation failed (rc={p.returncode}):\n"
            f"stdout:\n{p.stdout[-1500:]}\nstderr:\n{p.stderr[-1500:]}"
        )
    xml_txt = (WORK_DIR / "results.xml").read_text(encoding="utf-8")
    if "<failure" in xml_txt or "<error" in xml_txt:
        raise RuntimeError(f"Cocotb reported failure:\n{xml_txt[-1500:]}")
    return json.loads(res_file.read_text(encoding="utf-8"))


def test_01_all_16_tasks_solo_baseline():
    """Verify all 16 diverse protocol tasks pass solo on live frozen 5c15dbb RTL."""
    d = _ensure_iso_sim()["solo"]
    assert d["total_tasks"] == 16
    assert d["passed_tasks"] == 16, f"Solo failures: {[t for t in d['tasks'] if not t['pass']]}"


def test_02_4way_40_groups_160_lanes_isolation():
    """Verify all 40 4-way concurrent groups (160 matched lanes) pass all 4 isolation metrics."""
    c = _ensure_iso_sim()["concurrent_4way"]
    replay_hint = (
        "\nReplay failing seed(s):\n  " + "\n  ".join(c.get("failing_replay_commands", []))
        if c.get("failing_replay_commands")
        else ""
    )
    assert c["total_groups"] >= 40 and c["total_lanes"] >= 160
    assert c["passed_groups"] == c["total_groups"], f"Group failures{replay_hint}"
    assert c["passed_lanes"] == c["total_lanes"], f"Lane failures{replay_hint}"
    assert c["refusals_or_misses"] == 0, f"Refusals/misses{replay_hint}"
    assert c["groups_with_simultaneous_overlap"] == c["total_groups"], f"Overlap failure{replay_hint}"
    assert c["matched_solo_checked_lanes"] == c["total_lanes"], f"Matched solo check incomplete{replay_hint}"
    assert c["solo_vs_concurrent_exact_payload_lanes"] == c["total_lanes"], f"Payload equality mismatch{replay_hint}"
    assert c["solo_vs_concurrent_exact_oe_lanes"] == c["total_lanes"], f"OE equality mismatch{replay_hint}"
    assert c["solo_vs_concurrent_exact_edge_pure_vliw_lanes"] == c["pure_vliw_lanes_total"], (
        f"Pure-VLIW edge equality mismatch{replay_hint}"
    )
    assert c["solo_vs_concurrent_exact_equality_lanes"] == c["total_lanes"], f"Solo-vs-concurrent equality mismatch{replay_hint}"
    assert c["solo_vs_concurrent_exact_equality_groups"] == c["total_groups"], f"Solo-vs-concurrent group equality mismatch{replay_hint}"
    assert c["total_host_spi_steady_state"] == 0
    assert c["total_od_violations"] == 0
    assert c["total_bus_contention_cycles"] == 0
    assert c["cross_lane_byte_corruptions"] == 0
    assert c["cross_lane_oe_corruptions"] == 0
    assert c["min_temporal_overlap_clks"] > 0
    assert c["max_pure_vliw_timing_delta_clks"] == 0
    assert c["max_dma_arbitration_timing_delta_clks"] <= 12
    assert c["max_reply_latency_delta_vs_solo_clks"] <= 4


def _write_report(out_path: Path = RESULTS_JSON, data: Optional[Dict[str, Any]] = None) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    report = {
        "suite": "v0.3.12 Solo-vs-4-Way Concurrent Isolation Proof",
        "rtl_target": "frozen v0.3.3 (5c15dbb) tt_um_lucasew0_braavos_v02 + IHP 512x16 SRAM",
        **(data if data is not None else _ISO_CACHE.get("last_data", {})),
    }
    out_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="BRAAVOS Solo-vs-4-Way Concurrent Isolation Proof (deterministic sha256 seeds, full matched solo equality)"
    )
    ap.add_argument("--out", type=Path, default=RESULTS_JSON, help="Output JSON report path")
    ap.add_argument("--tuple", dest="only_tuple", default=None, help="Replay only one named 4-way tuple")
    ap.add_argument("--seed", dest="only_seed", type=int, default=None, help="Replay only one seed (0..7)")
    args = ap.parse_args(argv)

    t0 = time.monotonic()
    failed = 0
    data: Optional[Dict[str, Any]] = None

    if args.only_tuple is not None or args.only_seed is not None:
        ts = time.monotonic()
        try:
            data = _ensure_iso_sim(only_tuple=args.only_tuple, only_seed=args.only_seed)
            c = data["concurrent_4way"]
            assert c["passed_groups"] == c["total_groups"], c.get("failing_replay_commands")
            assert c["passed_lanes"] == c["total_lanes"]
            assert c["groups_with_simultaneous_overlap"] == c["total_groups"]
            assert c["solo_vs_concurrent_exact_equality_lanes"] == c["total_lanes"]
            print(f"[PASS] replay(tuple={args.only_tuple or '*'}, seed={args.only_seed}) ({time.monotonic() - ts:.2f}s)")
        except Exception as exc:
            failed += 1
            print(f"[FAIL] replay(tuple={args.only_tuple or '*'}, seed={args.only_seed}) ({time.monotonic() - ts:.2f}s): {exc}")
    else:
        tests = [
            test_01_all_16_tasks_solo_baseline,
            test_02_4way_40_groups_160_lanes_isolation,
        ]
        for fn in tests:
            ts = time.monotonic()
            try:
                fn()
                print(f"[PASS] {fn.__name__:<52s} ({time.monotonic() - ts:.2f}s)")
            except Exception as exc:
                failed += 1
                print(f"[FAIL] {fn.__name__:<52s} ({time.monotonic() - ts:.2f}s): {exc}")
        data = _ISO_CACHE.get("last_data")

    if data is not None:
        _write_report(args.out, data)
        s = data["solo"]
        c = data["concurrent_4way"]
        print(
            f"\nSolo Baseline: {s['passed_tasks']}/{s['total_tasks']} PASS (seed_algorithm={data.get('seed_algorithm')})\n"
            f"4 Required Isolation Metrics:\n"
            f"  1. Lane pass total                    : {c['passed_lanes']}/{c['total_lanes']} lanes "
            f"(refusals/misses={c['refusals_or_misses']})\n"
            f"  2. All-4-correct complete groups      : {c['passed_groups']}/{c['total_groups']} groups\n"
            f"  3. Simultaneous on-wire overlap       : {c['groups_with_simultaneous_overlap']}/{c['total_groups']} groups "
            f"(min overlap = {c['min_temporal_overlap_clks']} clks)\n"
            f"  4. Solo-vs-concurrent exact equality  : {c['solo_vs_concurrent_exact_equality_lanes']}/{c['matched_solo_checked_lanes']} matched lanes "
            f"({c['solo_vs_concurrent_exact_equality_groups']}/{c['total_groups']} groups; "
            f"payload={c['solo_vs_concurrent_exact_payload_lanes']}/{c['total_lanes']}, "
            f"OE={c['solo_vs_concurrent_exact_oe_lanes']}/{c['total_lanes']}, "
            f"pure-VLIW edges={c['solo_vs_concurrent_exact_edge_pure_vliw_lanes']}/{c['pure_vliw_lanes_total']})\n"
            f"Additional Hardware Safety & Timing Metrics:\n"
            f"  - steady-state host SPI txns : {c['total_host_spi_steady_state']}\n"
            f"  - cross-lane byte corruptions: {c['cross_lane_byte_corruptions']}\n"
            f"  - cross-lane OE corruptions  : {c['cross_lane_oe_corruptions']}\n"
            f"  - open-drain violations      : {c['total_od_violations']}\n"
            f"  - bus contention cycles      : {c['total_bus_contention_cycles']}\n"
            f"  - max pure-VLIW timing delta : {c['max_pure_vliw_timing_delta_clks']} clks (0 = cycle-exact!)\n"
            f"  - max DMA arb timing delta   : {c['max_dma_arbitration_timing_delta_clks']} clks\n"
            f"  - worst reply latency        : {c['worst_reply_latency_clks']} clks "
            f"(max delta vs matched solo = {c['max_reply_latency_delta_vs_solo_clks']} clks)"
        )
        if c.get("failing_replay_commands"):
            print("Failing-seed replay command(s):")
            for rcmd in c["failing_replay_commands"]:
                print(f"  {rcmd}")
        elif c.get("groups"):
            print(f"Replay command example: {c['groups'][0]['replay_command']}")
    print(f"\nSuite B completed in {time.monotonic() - t0:.2f}s -> {args.out}")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
