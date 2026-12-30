#!/usr/bin/env python3
"""Blind Full-Duplex Stateful Bidirectional Protocol Challenge + Matched Hardware Accelerator Ablation (v0.4.1).

Runs an unfamiliar, stateful, bidirectional framed request/response protocol ("AETHER-16")
on unmodified full-chip BRAAVOS v0.4 RTL (`src/braavos_v02_top.v` + IHP 512x16 SRAM
behavioral models) via Verilator at 60 MHz with ZERO host SPI transactions after startup.

Protocol Specification ("AETHER-16"):
  - Full-duplex 1.500 Mbps asynchronous 8N1 serial link (40 clks/bit @ 60 MHz):
      * Ingress RX (`ui_in[0]`): 6-byte request frame
          [SYNC=0xA5, HDR=(seq4<<4)|op4, PAY_LO, PAY_HI, CRC_LO, CRC_HI]
          CRC-16/USB (poly=0xA001 reflected, init=0xFFFF, final XOR 0xFFFF -> magic residue 0xB001)
      * Egress TX (`uo_out[0]`): 6-byte reply frame
          [SYNC=0x5A, RHDR=(seq4<<4)|status4, VAL_LO, VAL_HI, RCRC_LO, RCRC_HI]
      * Downstream Backpressure (`ui_in[1]` = AETHER_CTS_N): active-high egress stall
      * Emergency Pin-Level Reflex (`uio[0]` = FAULT_IN -> `uio[1]` = KILL_OUT)
  - Opcodes (`op4`):
      * 0x1 PING_ECHO        : Echo 16-bit payload unchanged (state preserved)
      * 0x2 ACCUMULATE_STATE : STATE = (STATE + payload16) & 0xFFFF, reply with new STATE
      * 0x3 QUERY_STATE      : Reply with current 16-bit STATE
      * 0x4 EMERGENCY_HALT   : Accompanied by mid-frame FAULT_IN pin rising edge; asserts
                               KILL_OUT immediately before Byte-Engine validation completes,
                               aborts cleanly without mutating STATE, and recovers once clear
  - Concurrent Unrelated Background Protocols (4-slot TDM wheel [0,1,2,3], 15 MHz/thread):
      * Thread 2: Continuous 1.875 MHz SPI Mode 0 telemetry stream on `uio[2..4]`
      * Thread 3: Periodic 1.000 Mbps UART 8N1 beacon `[0xB3, 0x7A]` on `uo_out[1]`

Matched Hardware Accelerator Ablation (exact same seeded hidden adversarial traffic):
  - Config A (Full v0.4 Accelerators ON):
      TCAM reflex + HW CRC0 (live RX bit-tap) + HW CRC1 (TX byte-feed) +
      Ext2 DMA CH0 (RX->SRAM) + Ext2 DMA CH1 (SRAM->TX) + pipelined v0.4 Byte Engine
  - Config B (TCAM Reflex Disabled — Software Polling Fallback):
      TCAM OFF (Byte Engine polls `PIN_OBS` and drives `KILL_OUT` via `PINSEL`),
      HW CRC0/CRC1 & DMA ON -> isolates pin-to-action reflex speedup of hardware TCAM
  - Config C (HW CRC & DMA Disabled — Software Bit-Loop CRC + Manual FIFO Fallback):
      HW CRC0/CRC1 OFF & DMA CH0/CH1 OFF (Byte Engine manually drains RX FIFO, computes
      80-bit reflected CRC-16 in software bit-loop, and manually feeds TX FIFO),
      TCAM ON -> isolates transaction turnaround & throughput speedup of HW CRC + DMA

Usage:
  python3 v02/verif/test_blind_stateful_ablation_v041.py
  pytest -v v02/verif/test_blind_stateful_ablation_v041.py
"""

from __future__ import annotations

import ctypes
import fcntl
import json
import math
import os
from pathlib import Path
import random
import shutil
import statistics
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_V01_SW_DIR = _REPO_ROOT / "sw"
_SRC_DIR = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_THIS_DIR), str(_SW_DIR), str(_V01_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from braavos.byteasm import assemble as byte_assemble  # noqa: E402
import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

SYS_CLK_HZ = 60_000_000
CLK_NS = 1_000_000_000.0 / SYS_CLK_HZ  # 16.6666667 ns
WORK_DIR = Path("/tmp/v041_k4_verilator_shared")
RESULTS_JSON = _THIS_DIR / "results" / "blind_stateful_ablation_v041.json"

# Protocol constants
AETHER_SYNC_REQ = 0xA5
AETHER_SYNC_RSP = 0x5A
OP_PING_ECHO = 0x1
OP_ACCUMULATE_STATE = 0x2
OP_QUERY_STATE = 0x3
OP_EMERGENCY_HALT = 0x4

UART_CLKS_PER_BIT = 40          # 1.500 Mbps @ 60 MHz
BG_UART_CLKS_PER_BIT = 60       # 1.000 Mbps @ 60 MHz
BG_SPI_EXPECTED = [0xA7, 0x5C]
BG_UART_EXPECTED = [0xB3, 0x7A]

CRC16_POLY_REFL = 0xA001
CRC16_INIT = 0xFFFF
CRC16_RESIDUE = 0xB001

# Deterministic hidden adversarial traffic seed
HIDDEN_TRAFFIC_SEED = 0xAE160401

# SRAM #3 layout (512 x 16-bit words)
RX_BUF_ADDR = 0x180     # 6 words
TX_BUF_ADDR = 0x190     # 6 words
STAT_BASE = 0x1A0       # telemetry & persistent state
# Offsets from STAT_BASE:
#   +0: STATE (16-bit running accumulator)
#   +1: VALID_FRAMES
#   +2: BAD_CRC_CNT
#   +3: TRUNC_CNT
#   +4: FAULT_ABORT_CNT
#   +5: LAST_TCAP_LO
#   +6: LAST_TCAP_HI
#   +7: SW_FAULT_LATCH (Config B internal latch)

# Pin map
# ui_in[0] (in idx 16): AETHER_RX (Thread 0 lane 0)
# ui_in[1] (in idx 17): AETHER_CTS_N (Thread 1 lane 1, downstream backpressure)
# uo_out[0] (pinsel[8]): AETHER_TX (Thread 1 lane 0)
# uo_out[1] (pinsel[9]): BG_UART_BEACON (Thread 3 lane 0)
# uio[0]: FAULT_IN (external peer drives emergency fault rising edge)
# uio[1]: KILL_OUT (chip reflex output: TCAM override in Config A/C, SW PINSEL in Config B)
# uio[2]: BG_SPI_MOSI (Thread 2 lane 0)
# uio[3]: BG_SPI_SCLK (Thread 2 lane 1)
# uio[4]: BG_SPI_CSN  (Thread 2 lane 3)

_VERILATOR_SO_CACHE: Optional[Path] = None


def crc16_usb_raw(data: Sequence[int], init: int = CRC16_INIT, poly: int = CRC16_POLY_REFL) -> int:
    """Reflected CRC-16/USB raw shift register matching `src/braavos_crc.v`."""
    c = init & 0xFFFF
    for byte in data:
        b = byte & 0xFF
        for i in range(8):
            fb = (c ^ ((b >> i) & 1)) & 1
            c = (c >> 1) ^ (poly if fb else 0)
    return c & 0xFFFF


def crc16_usb_fcs(data: Sequence[int]) -> int:
    return crc16_usb_raw(data) ^ 0xFFFF


def build_aether_frame(
    sync: int,
    seq: int,
    op_or_status: int,
    val16: int,
    corrupt_crc_xor: int = 0,
) -> List[int]:
    hdr = ((seq & 0xF) << 4) | (op_or_status & 0xF)
    body = [sync & 0xFF, hdr, val16 & 0xFF, (val16 >> 8) & 0xFF]
    fcs = crc16_usb_fcs(body) ^ (corrupt_crc_xor & 0xFFFF)
    return body + [fcs & 0xFF, (fcs >> 8) & 0xFF]


def ensure_verilator_so() -> Path:
    """Compile unmodified full-chip v0.4 RTL + IHP SRAM models into a shared library."""
    global _VERILATOR_SO_CACHE
    if _VERILATOR_SO_CACHE is not None and _VERILATOR_SO_CACHE.is_file():
        return _VERILATOR_SO_CACHE

    WORK_DIR.mkdir(parents=True, exist_ok=True)
    lock_path = WORK_DIR / ".build.lock"
    so_path = WORK_DIR / "libbraavos_v04.so"

    with open(lock_path, "w", encoding="utf-8") as lf:
        fcntl.flock(lf.fileno(), fcntl.LOCK_EX)
        if not so_path.is_file():
            rtl_files = [
                _SRC_DIR / "braavos_v02_top.v",
                _SRC_DIR / "braavos_v02_barrel_core.v",
                _SRC_DIR / "braavos_v02_pin_fe.v",
                _SRC_DIR / "braavos_v02_la_fuzzer.v",
                _SRC_DIR / "braavos_v02_dpll.v",
                _SRC_DIR / "ext1_pin_glitch_filter.v",
                _SRC_DIR / "ext2_thread_xbar_dma.v",
                _SRC_DIR / "ext3_tcam_auto_fuzzer.v",
                _SRC_DIR / "braavos_pair.v",
                _SRC_DIR / "braavos_host_spi.v",
                _SRC_DIR / "braavos_byte_engine.v",
                _SRC_DIR / "braavos_crc.v",
                _SRC_DIR / "braavos_fifo.v",
                _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
                _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            ]
            bridge_cpp = _THIS_DIR / "v03_verilator_bridge.cpp"
            cmd = [
                "verilator",
                "--cc",
                "--build",
                "-j",
                "4",
                "-DFUNCTIONAL",
                "--no-timing",
                "-Wno-STMTDLY",
                "-Wno-WIDTH",
                "-Wno-UNUSED",
                "-Wno-BLKSEQ",
                "-Wno-INITIALDLY",
                "-Wno-CASEINCOMPLETE",
                "-Wno-LATCH",
                "-Wno-COMBDLY",
                "-Wno-PINMISSING",
                "-Wno-TIMESCALEMOD",
                "-Wno-UNOPTFLAT",
                f"-I{_SRC_DIR}",
                "--top-module",
                "tt_um_lucasew0_braavos_v02",
                "--Mdir",
                str(WORK_DIR),
                "--CFLAGS",
                "-fPIC -O2",
                "--LDFLAGS",
                "-shared",
                "--exe",
                str(bridge_cpp),
                "-o",
                "libbraavos_v04.so",
                *[str(p) for p in rtl_files],
            ]
            proc = subprocess.run(cmd, capture_output=True, text=True)
            if proc.returncode != 0:
                raise RuntimeError(
                    f"Verilator build failed (rc={proc.returncode}):\n"
                    f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
                )
        fcntl.flock(lf.fileno(), fcntl.LOCK_UN)

    _VERILATOR_SO_CACHE = so_path
    return so_path


class VerilatorDut:
    """Thin ctypes wrapper over full-chip Verilator simulation of `tt_um_lucasew0_braavos_v02`."""

    def __init__(self, so_path: Path):
        self.lib = ctypes.CDLL(str(so_path))
        self.lib.dut_create.restype = ctypes.c_void_p
        self.lib.dut_destroy.argtypes = [ctypes.c_void_p]
        self.lib.dut_reset.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.dut_step.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
        ]
        self.lib.dut_step.restype = ctypes.c_uint32
        self.lib.dut_step_n.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
        ]
        self.lib.dut_step_n.restype = ctypes.c_uint32
        self.lib.dut_spi_xfer.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
        ]
        self.lib.dut_get_cycles.argtypes = [ctypes.c_void_p]
        self.lib.dut_get_cycles.restype = ctypes.c_uint64
        self.lib.dut_get_contention.argtypes = [ctypes.c_void_p]
        self.lib.dut_get_contention.restype = ctypes.c_uint64

        self.h = self.lib.dut_create()
        self.lib.dut_reset(self.h, 8)
        self.session_active = False
        self.session_host_spi_txns = 0
        self.session_csn_low_cycles = 0
        self.session_sck_rise_edges = 0
        self._prev_sck = 0

    def close(self) -> None:
        if self.h:
            self.lib.dut_destroy(self.h)
            self.h = None

    @property
    def cycles(self) -> int:
        return int(self.lib.dut_get_cycles(self.h))

    @property
    def contention_cycles(self) -> int:
        return int(self.lib.dut_get_contention(self.h))

    def step(
        self,
        ui_in: int = 0x41,
        uio_ext_low: int = 0,
        uio_ext_oe: int = 0,
        uio_ext_val: int = 0,
    ) -> Tuple[int, int, int, int]:
        if self.session_active:
            csn = (ui_in >> 6) & 1
            sck = (ui_in >> 7) & 1
            if csn == 0:
                self.session_csn_low_cycles += 1
            if sck == 1 and self._prev_sck == 0:
                self.session_sck_rise_edges += 1
            self._prev_sck = sck
        obs = self.lib.dut_step(
            self.h,
            ui_in & 0xFF,
            uio_ext_low & 0xFF,
            uio_ext_oe & 0xFF,
            uio_ext_val & 0xFF,
        )
        uo = (obs >> 24) & 0xFF
        oe = (obs >> 16) & 0xFF
        out = (obs >> 8) & 0xFF
        pin_in = obs & 0xFF
        return uo, oe, out, pin_in

    def spi_xfer(self, tx_bytes: Sequence[int], half: int = 2) -> List[int]:
        if self.session_active:
            self.session_host_spi_txns += 1
        n = len(tx_bytes)
        tx_arr = (ctypes.c_uint8 * n)(*tx_bytes)
        rx_arr = (ctypes.c_uint8 * n)()
        self.lib.dut_spi_xfer(self.h, tx_arr, rx_arr, n, half, 0, 0, 0)
        return list(rx_arr)

    def write(self, addr: int, words: Any, half: int = 2) -> None:
        if isinstance(words, int):
            words = [words]
        self.spi_xfer(L.encode_write_frame(addr, list(words)), half=half)

    def read(self, addr: int, n: int = 1, half: int = 4) -> Any:
        rx = self.spi_xfer(L.encode_read_frame(addr, n), half=max(4, half))
        words = L.decode_read_frame(rx, n)
        return words[0] if n == 1 else words


# =============================================================================
# VLIW Programs for All 4 Concurrent Hardware Threads
# =============================================================================
def build_thread0_aether_rx() -> V02Asm:
    """Thread 0: 1.500 Mbps Async UART 8N1 RX (LSB-first, 6-byte frame) + live HW CRC0 tap + bounded inter-byte timeout."""
    asm = V02Asm()
    asm.label("wait_sof")
    asm.wait("PIN_1", 0)
    # Wait for start bit (0), clear RSR, re-init HW CRC0 on start of new frame
    asm.wait("PIN_0", 0, rx="RX_CLR", crc="CRC_INIT")
    asm.set_y(5, dly=7)                      # 8 slots; Y=5 -> 6 bytes
    asm.insn(dly=4)                          # 5 slots -> +1 slot rpt = 14 slots = 56 clks to first sample
    asm.label("rx_byte_bits")
    asm.rpt(2, 8)                            # 1 slot
    asm.insn(rx="SAMP_L0", crc="CRC_RX", dly=4)  # 5 slots (sample + live CRC0 tap; autopush on 8th bit)
    asm.insn(dly=4)                          # 5 slots (10 slots = 40 clks/bit exact)
    asm.jnz_y("next_byte_wait")              # 1 slot (mid-stop-bit)
    asm.irq(0)                               # 6 bytes done -> wake Byte Engine
    asm.jmp("wait_sof")

    asm.label("next_byte_wait")
    # Bounded inter-byte timeout: 40 iters * 2 slots = 80 slots = 320 clks (8 bit-times)
    # Intra-frame gap is ~20 clks; truncated-frame idle gap is >= 900 clks
    asm.set_x(40)
    asm.label("wait_nb_loop")
    asm.jpin(0, 0, "got_nb_start")
    asm.jnz_x("wait_nb_loop")
    # Truncated frame timeout -> alert Byte Engine with partial count and resync cleanly
    asm.insn(rx="RX_CLR", crc="CRC_INIT")
    asm.irq(0)
    asm.jmp("wait_sof")

    asm.label("got_nb_start")
    asm.insn(dly=7)                          # 8 slots
    asm.insn(dly=2)                          # 3 slots -> +1 jmp +1 rpt = 13 slots = 52 clks (center eye)
    asm.jmp("rx_byte_bits")
    return asm


def build_thread1_aether_tx() -> V02Asm:
    """Thread 1: 1.500 Mbps Async UART 8N1 TX (LSB-first) with live hardware CTS_N downstream backpressure."""
    asm = V02Asm()
    asm.label("tx_idle")
    asm.insn(flow="FLOW_PULL_WAIT", tx="TX_C1", oe="OE_L0_DRV")
    # Downstream backpressure: stall cleanly while AETHER_CTS_N (lane 1) == 1
    asm.wait("PIN_0", 1, tx="TX_C1")
    # Start bit (0): exact 10 slots = 40 clks
    asm.insn(tx="TX_C0", dly=7)              # 8 slots
    asm.insn(tx="TX_C0", dly=0)              # 1 slot
    asm.rpt(2, 8)                            # 1 slot -> total 10 slots start bit
    # 8 data bits LSB-first: exact 10 slots = 40 clks/bit
    asm.insn(tx="TX_TSR", dly=4)             # 5 slots
    asm.insn(dly=4)                          # 5 slots
    # Stop bit (1): >=10 slots = >=40 clks
    asm.insn(tx="TX_C1", dly=7)              # 8 slots
    asm.jmp("tx_idle", tx="TX_C1", dly=1)    # 2 slots
    return asm


def build_thread2_bg_spi() -> V02Asm:
    """Thread 2: Autonomous continuous 1.875 MHz SPI Mode 0 telemetry stream `[0xA7, 0x5C]` on uio[2..4]."""
    asm = V02Asm()
    asm.label("spi_loop")
    # Assert CSN=0 (lane 3)
    asm.insn(ss="SS_L3_0", dly=1)
    for byte in BG_SPI_EXPECTED:
        for bit_idx in range(7, -1, -1):
            bit = (byte >> bit_idx) & 1
            asm.insn(tx="TX_C1" if bit else "TX_C0", ss="SS_L1_0", dly=1)  # SCLK=0, 8 clks
            asm.insn(ss="SS_L1_1", dly=1)                                   # SCLK=1, 8 clks
    asm.insn(tx="TX_C0", ss="SS_L1_0", dly=1)
    asm.insn(ss="SS_L3_1", dly=7)            # CSN=1 idle gap
    asm.jmp("spi_loop", dly=7)
    return asm


def build_thread3_bg_uart_beacon() -> V02Asm:
    """Thread 3: Autonomous periodic 1.000 Mbps UART 8N1 beacon `[0xB3, 0x7A]` on uo_out[1]."""
    # 1.000 Mbps = 60 clks/bit = 15 slots/bit (4 clks/slot in 4-slot wheel)
    asm = V02Asm()
    asm.label("beacon_loop")
    for byte in BG_UART_EXPECTED:
        # Start bit (0): 15 slots = dly=7 (8) + dly=6 (7)
        asm.insn(tx="TX_C0", oe="OE_L0_DRV", dly=7)
        asm.insn(tx="TX_C0", dly=6)
        # 8 data bits LSB-first
        for bit_idx in range(8):
            bit = (byte >> bit_idx) & 1
            tx_op = "TX_C1" if bit else "TX_C0"
            asm.insn(tx=tx_op, dly=7)
            asm.insn(tx=tx_op, dly=6)
        # Stop bit (1): 15 slots
        asm.insn(tx="TX_C1", dly=7)
        asm.insn(tx="TX_C1", dly=6)
    # Inter-beacon idle gap: 60 slots = 240 clks (4 bit-times)
    asm.set_x(10, tx="TX_C1")
    asm.label("beacon_gap")
    asm.jnz_x("beacon_gap", tx="TX_C1", dly=4)
    asm.jmp("beacon_loop", tx="TX_C1")
    return asm


# =============================================================================
# Byte Engine Firmware Builders (Matched Config A, Config B, Config C)
# =============================================================================
def _be_common_consts() -> Dict[str, int]:
    return {
        "T0_CTRL": 0x00,
        "T0_RXDATA": 0x08,
        "T1_CTRL": 0x20,
        "T1_TXDATA": 0x27,
        "PINSEL_1": D.PINSEL_BASE + 1,   # uio[1] = KILL_OUT
        "CRC0_VAL_LO": D.CRC0_BASE + 5,
        "CRC1_CFG": D.CRC1_BASE + 0,
        "CRC1_VAL_LO": D.CRC1_BASE + 5,
        "CRC1_FEED": D.CRC1_BASE + 7,
        "TCAP_LO": D.TCAP_LO,
        "TCAP_HI": D.TCAP_HI,
        "PIN_OBS": D.PIN_OBS,
        "TCAM_CTRL": D.TCAM_CTRL,
        "TCAM_STAT": D.TCAM_STAT,
        "RX_BUF": RX_BUF_ADDR,
        "TX_BUF": TX_BUF_ADDR,
        "STAT_BASE": STAT_BASE,
        "DMA_BASE_CSR": 0x8120,
        # Ext2 DMA offsets relative to 0x8120:
        # +3=DMA0_CTRL, +4=DMA0_BASE, +5=DMA0_LEN, +6=DMA0_STAT
        # +8=DMA1_CTRL, +9=DMA1_BASE, +10=DMA1_LEN, +11=DMA1_STAT
        "DMA0_START": D.pack_dma_ctrl(start=1, direction=1, tid=0, sram_sel=0),
        "DMA0_ABORT": D.pack_dma_ctrl(abort=1, direction=1, tid=0, sram_sel=0),
        "DMA1_START": D.pack_dma_ctrl(start=1, direction=0, tid=1, sram_sel=0),
        "PINSEL_KILL_HI": D.pinsel_val(1, 3, 2),  # Thread 3 lane 2 = constant 1
        "PINSEL_KILL_LO": D.pinsel_val(1, 2, 2),  # Thread 2 lane 2 = constant 0
    }


def build_be_firmware_config_a() -> List[int]:
    """Config A: Full v0.4 Accelerators ON (TCAM + HW CRC0/CRC1 + DMA CH0/CH1 + pipelined BE)."""
    src = """
    ; Register conventions:
    ;   r5 = STAT_BASE (0x1A0)
    ;   r6 = DMA_BASE_CSR (0x8120)
    ;   r7 = RX_BUF / scratch
    li r5, STAT_BASE
    li r6, DMA_BASE_CSR
    ; Clear telemetry & state
    st r0, [r5+0]
    st r0, [r5+1]
    st r0, [r5+2]
    st r0, [r5+3]
    st r0, [r5+4]
    st r0, [r5+5]
    st r0, [r5+6]

rearm_rx_dma:
    ; Abort DMA0, flush any residual RX FIFO words, re-arm DMA0 for 6 words -> RX_BUF
    ldi r1, DMA0_ABORT
    st r1, [r6+3]
drain_rxf:
    in r1, T0_CTRL
    andi r1, 0x10           ; bit 4 = rxf_empty
    bne rxf_clear
    in r1, T0_RXDATA
    b drain_rxf
rxf_clear:
    li r1, RX_BUF
    st r1, [r6+4]
    ldi r1, 6
    st r1, [r6+5]
    ldi r1, DMA0_START
    st r1, [r6+3]

main_wait:
    waitev 0x40             ; Sleep until t_irq / clc_fire / dma_done_irq
    in r1, T0_CTRL
    andi r1, 0x40           ; bit 6 = t_irq[0]
    beq main_wait
    ; W1C t_irq[0] while keeping t_running[0]=1
    ldi r1, 0x41
    out r1, T0_CTRL

    ; 1. Check Hardware TCAM Emergency Fault Latch FIRST!
    in r1, TCAM_STAT
    andi r1, 0x3F
    bne handle_fault

    ; 2. Check DMA CH0 words received (must be 6; <6 means truncated-frame timeout!)
    ; Wait briefly if DMA0 is still draining last byte
wait_dma0_settle:
    in r1, T0_CTRL
    andi r1, 0x10           ; rxf_empty?
    beq wait_dma0_settle
    ld r1, [r6+6]           ; DMA0_STAT
    li r2, 0x03FF
    and r1, r2
    cmpi r1, 6
    bne handle_trunc

    ; 3. Check Hardware CRC0 magic residue (0xB001)
    in r1, CRC0_VAL_LO
    li r2, 0xB001
    sub r1, r2
    bne handle_bad_crc

    ; 4. Verify SYNC == 0xA5 and load frame fields before re-arming DMA0
    li r7, RX_BUF
    ld r1, [r7+0]
    cmpi r1, 0xA5
    bne handle_bad_crc
    ld r1, [r7+1]           ; r1 = HDR = (seq4<<4) | op4
    ld r2, [r7+2]           ; r2 = PAY_LO
    ld r3, [r7+3]           ; r3 = PAY_HI
    shli r3, 8
    or r2, r3               ; r2 = payload16

    ; Re-arm DMA CH0 immediately so back-to-back next frame is captured seamlessly
    ldi r4, DMA0_ABORT
    st r4, [r6+3]
    li r4, RX_BUF
    st r4, [r6+4]
    ldi r4, 6
    st r4, [r6+5]
    ldi r4, DMA0_START
    st r4, [r6+3]

    ; Dispatch opcode (op4 = r1 & 0x0F, seq4 = r1 & 0xF0)
    mov r3, r1
    andi r3, 0x0F
    cmpi r3, 1
    beq op_echo
    cmpi r3, 2
    beq op_accum
    cmpi r3, 3
    beq op_query
    ; Unknown or EMERGENCY_HALT without TCAM -> abort safely
    ld r4, [r5+4]
    addi r4, r4, 1
    st r4, [r5+4]
    b main_wait

op_echo:
    ; Reply val = payload16 (already in r2), status = 0x1
    b send_reply

op_accum:
    ld r4, [r5+0]           ; STATE
    add r4, r2              ; STATE = (STATE + payload16) & 0xFFFF
    st r4, [r5+0]
    mov r2, r4
    b send_reply

op_query:
    ld r2, [r5+0]           ; Reply val = STATE

send_reply:
    ; Increment VALID_FRAMES
    ld r4, [r5+1]
    addi r4, r4, 1
    st r4, [r5+1]

    ; Wait for prior DMA CH1 TX transfer to finish before overwriting TX_BUF
wait_dma1_idle:
    ld r4, [r6+11]          ; DMA1_STAT bit 15 = busy
    bmi wait_dma1_idle

    ; Build 6-byte reply in TX_BUF and compute reply CRC-16 via HW CRC1 byte-feed
    li r7, TX_BUF
    li r4, 0xFFFF
    out r4, CRC1_VAL_LO     ; Re-seed CRC1 = 0xFFFF

    ldi r4, 0x5A            ; Byte 0: SYNC_RSP
    st r4, [r7+0]
    out r4, CRC1_FEED

    ; Byte 1: RHDR = (seq4<<4) | op4 (same as r1!)
    st r1, [r7+1]
c1_w1:
    in r4, CRC1_CFG
    bmi c1_w1
    out r1, CRC1_FEED

    ; Byte 2: VAL_LO
    mov r3, r2
    andi r3, 0xFF
    st r3, [r7+2]
c1_w2:
    in r4, CRC1_CFG
    bmi c1_w2
    out r3, CRC1_FEED

    ; Byte 3: VAL_HI
    mov r3, r2
    shri r3, 8
    st r3, [r7+3]
c1_w3:
    in r4, CRC1_CFG
    bmi c1_w3
    out r3, CRC1_FEED

c1_w4:
    in r4, CRC1_CFG
    bmi c1_w4
    in r3, CRC1_VAL_LO
    li r4, 0xFFFF
    xor r3, r4              ; r3 = CRC-16/USB FCS

    mov r4, r3
    andi r4, 0xFF
    st r4, [r7+4]           ; Byte 4: RCRC_LO
    shri r3, 8
    st r3, [r7+5]           ; Byte 5: RCRC_HI

    ; Kick DMA CH1 (TX_BUF -> T1 TX FIFO, len=6)
    li r4, TX_BUF
    st r4, [r6+9]
    ldi r4, 6
    st r4, [r6+10]
    ldi r4, DMA1_START
    st r4, [r6+8]
    jal r0, main_wait

handle_bad_crc:
    ld r4, [r5+2]
    addi r4, r4, 1
    st r4, [r5+2]
    jal r0, rearm_rx_dma

handle_trunc:
    ld r4, [r5+3]
    addi r4, r4, 1
    st r4, [r5+3]
    jal r0, rearm_rx_dma

handle_fault:
    ; Log hardware timestamp & increment FAULT_ABORT_CNT
    in r4, TCAP_LO
    st r4, [r5+5]
    in r4, TCAP_HI
    st r4, [r5+6]
    ld r4, [r5+4]
    addi r4, r4, 1
    st r4, [r5+4]
    ; Wait until external FAULT_IN (PIN_OBS[0]) deasserts
wait_flt_low:
    in r4, PIN_OBS
    andi r4, 1
    bne wait_flt_low
    ; Clear TCAM hold override & sticky hit mask while keeping tcam_en=1 (0x31)
    ldi r4, 0x31
    out r4, TCAM_CTRL
    jal r0, rearm_rx_dma
"""
    words, _ = byte_assemble(src, consts=_be_common_consts())
    assert len(words) < RX_BUF_ADDR, f"Config A BE code too big: {len(words)}"
    return words


def build_be_firmware_config_b() -> List[int]:
    """Config B: TCAM Reflex Disabled — Software Polling Fallback (HW CRC0/CRC1 + DMA ON)."""
    src = """
    li r5, STAT_BASE
    li r6, DMA_BASE_CSR
    st r0, [r5+0]
    st r0, [r5+1]
    st r0, [r5+2]
    st r0, [r5+3]
    st r0, [r5+4]
    st r0, [r5+5]
    st r0, [r5+6]
    st r0, [r5+7]           ; SW_FAULT_LATCH = 0

rearm_rx_dma:
    ldi r1, DMA0_ABORT
    st r1, [r6+3]
drain_rxf:
    in r1, T0_CTRL
    andi r1, 0x10
    bne rxf_clear
    in r1, T0_RXDATA
    b drain_rxf
rxf_clear:
    li r1, RX_BUF
    st r1, [r6+4]
    ldi r1, 6
    st r1, [r6+5]
    ldi r1, DMA0_START
    st r1, [r6+3]

sw_poll_loop:
    ; Software-poll FAULT_IN (PIN_OBS[0]) because hardware TCAM is disabled!
    in r1, PIN_OBS
    andi r1, 1
    beq check_t0_irq
    ; Fault detected in software -> assert KILL_OUT via PINSEL_1 & latch SW_FAULT_LATCH
    ldi r1, PINSEL_KILL_HI
    out r1, PINSEL_1
    ldi r1, 1
    st r1, [r5+7]

check_t0_irq:
    in r1, T0_CTRL
    andi r1, 0x40           ; bit 6 = t_irq[0]
    beq sw_poll_loop
    ldi r1, 0x41
    out r1, T0_CTRL

    ; Check if FAULT_IN is high right now or was latched during frame reception
    in r1, PIN_OBS
    andi r1, 1
    bne sw_assert_and_abort
    ld r1, [r5+7]
    cmpi r1, 0
    bne handle_sw_fault

    ; Normal frame check (identical to Config A: DMA0 count + HW CRC0 + SYNC)
wait_dma0_settle:
    in r1, T0_CTRL
    andi r1, 0x10
    beq wait_dma0_settle
    ld r1, [r6+6]
    li r2, 0x03FF
    and r1, r2
    cmpi r1, 6
    bne handle_trunc

    in r1, CRC0_VAL_LO
    li r2, 0xB001
    sub r1, r2
    bne handle_bad_crc

    li r7, RX_BUF
    ld r1, [r7+0]
    cmpi r1, 0xA5
    bne handle_bad_crc
    ld r1, [r7+1]
    ld r2, [r7+2]
    ld r3, [r7+3]
    shli r3, 8
    or r2, r3

    ldi r4, DMA0_ABORT
    st r4, [r6+3]
    li r4, RX_BUF
    st r4, [r6+4]
    ldi r4, 6
    st r4, [r6+5]
    ldi r4, DMA0_START
    st r4, [r6+3]

    mov r3, r1
    andi r3, 0x0F
    cmpi r3, 1
    beq op_echo
    cmpi r3, 2
    beq op_accum
    cmpi r3, 3
    beq op_query
    ld r4, [r5+4]
    addi r4, r4, 1
    st r4, [r5+4]
    b sw_poll_loop

op_echo:
    b send_reply
op_accum:
    ld r4, [r5+0]
    add r4, r2
    st r4, [r5+0]
    mov r2, r4
    b send_reply
op_query:
    ld r2, [r5+0]

send_reply:
    ld r4, [r5+1]
    addi r4, r4, 1
    st r4, [r5+1]
wait_dma1_idle:
    ld r4, [r6+11]
    bmi wait_dma1_idle

    li r7, TX_BUF
    li r4, 0xFFFF
    out r4, CRC1_VAL_LO
    ldi r4, 0x5A
    st r4, [r7+0]
    out r4, CRC1_FEED
    st r1, [r7+1]
c1_w1:
    in r4, CRC1_CFG
    bmi c1_w1
    out r1, CRC1_FEED
    mov r3, r2
    andi r3, 0xFF
    st r3, [r7+2]
c1_w2:
    in r4, CRC1_CFG
    bmi c1_w2
    out r3, CRC1_FEED
    mov r3, r2
    shri r3, 8
    st r3, [r7+3]
c1_w3:
    in r4, CRC1_CFG
    bmi c1_w3
    out r3, CRC1_FEED
c1_w4:
    in r4, CRC1_CFG
    bmi c1_w4
    in r3, CRC1_VAL_LO
    li r4, 0xFFFF
    xor r3, r4
    mov r4, r3
    andi r4, 0xFF
    st r4, [r7+4]
    shri r3, 8
    st r3, [r7+5]

    li r4, TX_BUF
    st r4, [r6+9]
    ldi r4, 6
    st r4, [r6+10]
    ldi r4, DMA1_START
    st r4, [r6+8]
    jal r0, sw_poll_loop

handle_bad_crc:
    ld r4, [r5+2]
    addi r4, r4, 1
    st r4, [r5+2]
    jal r0, rearm_rx_dma

handle_trunc:
    ld r4, [r5+3]
    addi r4, r4, 1
    st r4, [r5+3]
    jal r0, rearm_rx_dma

sw_assert_and_abort:
    ldi r1, PINSEL_KILL_HI
    out r1, PINSEL_1
handle_sw_fault:
    ld r4, [r5+4]
    addi r4, r4, 1
    st r4, [r5+4]
wait_flt_low:
    in r4, PIN_OBS
    andi r4, 1
    bne wait_flt_low
    ; Deassert KILL_OUT and clear SW fault latch
    ldi r4, PINSEL_KILL_LO
    out r4, PINSEL_1
    st r0, [r5+7]
    jal r0, rearm_rx_dma
"""
    words, _ = byte_assemble(src, consts=_be_common_consts())
    assert len(words) < RX_BUF_ADDR, f"Config B BE code too big: {len(words)}"
    return words


def build_be_firmware_config_c() -> List[int]:
    """Config C: HW CRC0/CRC1 & DMA CH0/CH1 Disabled — Pure Software Bit-Loop CRC + Manual FIFO Polling."""
    src = """
    ; r5 = STAT_BASE (0x1A0)
    li r5, STAT_BASE
    st r0, [r5+0]
    st r0, [r5+1]
    st r0, [r5+2]
    st r0, [r5+3]
    st r0, [r5+4]
    st r0, [r5+5]
    st r0, [r5+6]

reset_rx:
    li r6, RX_BUF           ; r6 = write ptr into RX_BUF
    ldi r7, 0               ; r7 = received byte count

rx_poll_loop:
    ; Manually poll T0 RX FIFO (DMA CH0 disabled!)
    in r1, T0_CTRL
    mov r2, r1
    andi r2, 0x10           ; bit 4 = rxf_empty
    bne check_irq_done
    in r3, T0_RXDATA
    cmpi r7, 6
    bcc rx_poll_loop        ; fc==0 (no borrow) => r7 >= 6, drop extra safely
    st r3, [r6+0]
    addi r6, r6, 1
    addi r7, r7, 1
    b rx_poll_loop

check_irq_done:
    andi r1, 0x40           ; bit 6 = t_irq[0]
    beq rx_poll_loop
    ; Drain any final byte pushed concurrently with irq
drain_tail:
    in r1, T0_CTRL
    andi r1, 0x10
    bne tail_done
    in r3, T0_RXDATA
    cmpi r7, 6
    bcc drain_tail
    st r3, [r6+0]
    addi r6, r6, 1
    addi r7, r7, 1
    b drain_tail

tail_done:
    ; W1C t_irq[0] while keeping t_running[0]=1
    ldi r1, 0x41
    out r1, T0_CTRL

    ; 1. Check TCAM emergency fault latch (TCAM stays ON in Config C)
    in r1, TCAM_STAT
    andi r1, 0x3F
    bne handle_fault

    ; 2. Check byte count == 6
    cmpi r7, 6
    bne handle_trunc

    ; 3. Pure Software Bit-Loop CRC-16/USB over all 6 RX bytes (48 bits!)
    li r1, 0xFFFF           ; r1 = crc accumulator
    li r3, 0xA001           ; r3 = reflected poly
    li r6, RX_BUF
    ldi r7, 6               ; 6 bytes
sw_rx_crc_byte:
    ld r2, [r6+0]
    xor r1, r2              ; XOR byte into low 8 bits of CRC
    ldi r4, 8               ; 8 bits
sw_rx_crc_bit:
    mov r2, r1
    shri r1, 1
    andi r2, 1
    beq sw_rx_no_xor
    xor r1, r3
sw_rx_no_xor:
    addi r4, r4, -1
    bne sw_rx_crc_bit
    addi r6, r6, 1
    addi r7, r7, -1
    bne sw_rx_crc_byte

    li r2, 0xB001
    sub r1, r2
    bne handle_bad_crc

    ; 4. Check SYNC == 0xA5 and unpack request
    li r6, RX_BUF
    ld r1, [r6+0]
    cmpi r1, 0xA5
    bne handle_bad_crc
    ld r1, [r6+1]           ; HDR
    ld r2, [r6+2]           ; PAY_LO
    ld r3, [r6+3]           ; PAY_HI
    shli r3, 8
    or r2, r3               ; payload16

    mov r3, r1
    andi r3, 0x0F
    cmpi r3, 1
    beq op_echo
    cmpi r3, 2
    beq op_accum
    cmpi r3, 3
    beq op_query
    ld r4, [r5+4]
    addi r4, r4, 1
    st r4, [r5+4]
    b reset_rx

op_echo:
    b build_reply
op_accum:
    ld r4, [r5+0]
    add r4, r2
    st r4, [r5+0]
    mov r2, r4
    b build_reply
op_query:
    ld r2, [r5+0]

build_reply:
    ld r4, [r5+1]
    addi r4, r4, 1
    st r4, [r5+1]

    ; Store 4-byte reply header in TX_BUF
    li r6, TX_BUF
    ldi r4, 0x5A
    st r4, [r6+0]
    st r1, [r6+1]
    mov r4, r2
    andi r4, 0xFF
    st r4, [r6+2]
    mov r4, r2
    shri r4, 8
    st r4, [r6+3]

    ; Pure Software Bit-Loop CRC-16/USB over 4 TX bytes (32 bits!)
    li r1, 0xFFFF
    li r3, 0xA001
    li r6, TX_BUF
    ldi r7, 4
sw_tx_crc_byte:
    ld r2, [r6+0]
    xor r1, r2
    ldi r4, 8
sw_tx_crc_bit:
    mov r2, r1
    shri r1, 1
    andi r2, 1
    beq sw_tx_no_xor
    xor r1, r3
sw_tx_no_xor:
    addi r4, r4, -1
    bne sw_tx_crc_bit
    addi r6, r6, 1
    addi r7, r7, -1
    bne sw_tx_crc_byte

    li r4, 0xFFFF
    xor r1, r4              ; final inverted FCS
    li r6, TX_BUF
    mov r4, r1
    andi r4, 0xFF
    st r4, [r6+4]
    shri r1, 8
    st r1, [r6+5]

    ; Manually push 6 reply bytes to T1 TX FIFO (DMA CH1 disabled!)
    li r6, TX_BUF
    ldi r7, 6
tx_push_loop:
    in r4, T1_CTRL
    andi r4, 0x08           ; bit 3 = txf_full
    bne tx_push_loop
    ld r4, [r6+0]
    out r4, T1_TXDATA
    addi r6, r6, 1
    addi r7, r7, -1
    bne tx_push_loop
    jal r0, reset_rx

handle_bad_crc:
    ld r4, [r5+2]
    addi r4, r4, 1
    st r4, [r5+2]
    jal r0, reset_rx

handle_trunc:
    ld r4, [r5+3]
    addi r4, r4, 1
    st r4, [r5+3]
    jal r0, reset_rx

handle_fault:
    in r4, TCAP_LO
    st r4, [r5+5]
    in r4, TCAP_HI
    st r4, [r5+6]
    ld r4, [r5+4]
    addi r4, r4, 1
    st r4, [r5+4]
wait_flt_low:
    in r4, PIN_OBS
    andi r4, 1
    bne wait_flt_low
    ldi r4, 0x31
    out r4, TCAM_CTRL
    jal r0, reset_rx
"""
    words, _ = byte_assemble(src, consts=_be_common_consts())
    assert len(words) < RX_BUF_ADDR, f"Config C BE code too big: {len(words)}"
    return words


# =============================================================================
# Independent External Wire Monitors (External Pins ONLY)
# =============================================================================
class ExternalUartDecoder:
    """Cycle-accurate external async 8N1 LSB-first UART decoder on a single pin."""

    def __init__(self, clks_per_bit: int):
        self.cpb = clks_per_bit
        self.state = "IDLE"
        self.timer = 0
        self.bit_idx = 0
        self.cur_byte = 0
        self.prev_level = 1
        self.rx_bytes: List[Tuple[int, int]] = []  # (byte, end_cycle)
        self.byte_start_cycles: List[int] = []
        self._cur_start = 0

    def sample(self, level: int, cycle: int) -> Optional[int]:
        out = None
        if self.state == "IDLE":
            if self.prev_level == 1 and level == 0:
                self.state = "DATA"
                self._cur_start = cycle
                self.timer = (self.cpb * 3) // 2  # +1.5 bit times to Bit 0 center
                self.bit_idx = 0
                self.cur_byte = 0
        elif self.state == "DATA":
            self.timer -= 1
            if self.timer == 0:
                self.cur_byte |= (level & 1) << self.bit_idx
                self.bit_idx += 1
                if self.bit_idx == 8:
                    self.state = "STOP"
                    self.timer = self.cpb
                else:
                    self.timer = self.cpb
        elif self.state == "STOP":
            self.timer -= 1
            if self.timer == 0:
                # End of stop bit is +0.5 bit time after mid-stop sample
                self.rx_bytes.append((self.cur_byte, cycle + self.cpb // 2))
                self.byte_start_cycles.append(self._cur_start)
                out = self.cur_byte
                self.state = "IDLE"
        self.prev_level = level
        return out


class ExternalSpi0Monitor:
    """External SPI Mode 0 frame decoder on (MOSI, SCLK, CSN)."""

    def __init__(self):
        self.prev_csn = 1
        self.prev_sck = 0
        self.cur_bits: List[int] = []
        self.frames: List[List[int]] = []

    def sample(self, mosi: int, sck: int, csn: int) -> None:
        if csn == 0:
            if self.prev_csn == 1:
                self.cur_bits = []
            if self.prev_sck == 0 and sck == 1:
                self.cur_bits.append(mosi & 1)
        else:
            if self.prev_csn == 0 and self.cur_bits:
                # Pack MSB-first bytes
                if len(self.cur_bits) % 8 == 0:
                    frame: List[int] = []
                    for i in range(0, len(self.cur_bits), 8):
                        b = 0
                        for j in range(8):
                            b = (b << 1) | self.cur_bits[i + j]
                        frame.append(b)
                    self.frames.append(frame)
                self.cur_bits = []
        self.prev_csn = csn
        self.prev_sck = sck


# =============================================================================
# Deterministic Seeded Hidden Adversarial Traffic Generator
# =============================================================================
def generate_hidden_traffic(seed: int = HIDDEN_TRAFFIC_SEED) -> List[Dict[str, Any]]:
    """Generate deterministic, randomized-payload 16-event AETHER-16 adversarial session."""
    rng = random.Random(seed)
    events: List[Dict[str, Any]] = [
        {"idx": 0,  "kind": "valid",     "op": OP_PING_ECHO,        "payload": rng.randrange(0x100, 0xFFFF), "gap_before": 400,  "cts_stall": 0},
        {"idx": 1,  "kind": "valid",     "op": OP_ACCUMULATE_STATE, "payload": rng.randrange(0x100, 0x7FFF), "gap_before": 300,  "cts_stall": 0},
        {"idx": 2,  "kind": "valid",     "op": OP_ACCUMULATE_STATE, "payload": rng.randrange(0x100, 0x7FFF), "gap_before": 300,  "cts_stall": 500},
        {"idx": 3,  "kind": "bad_crc",   "op": OP_ACCUMULATE_STATE, "payload": rng.randrange(0x100, 0xFFFF), "gap_before": 2200, "cts_stall": 0, "crc_xor": 0x0001},
        {"idx": 4,  "kind": "valid",     "op": OP_QUERY_STATE,      "payload": rng.randrange(0x100, 0xFFFF), "gap_before": 2200, "cts_stall": 0},
        {"idx": 5,  "kind": "truncated", "op": OP_ACCUMULATE_STATE, "payload": rng.randrange(0x100, 0xFFFF), "gap_before": 2200, "cts_stall": 0, "trunc_bytes": 3},
        {"idx": 6,  "kind": "valid",     "op": OP_ACCUMULATE_STATE, "payload": rng.randrange(0x100, 0x7FFF), "gap_before": 1100, "cts_stall": 0},
        {"idx": 7,  "kind": "fault",     "op": OP_EMERGENCY_HALT,   "payload": rng.randrange(0x100, 0xFFFF), "gap_before": 2200, "cts_stall": 0, "fault_at_clk": 520,  "fault_dur": 300},
        {"idx": 8,  "kind": "valid",     "op": OP_QUERY_STATE,      "payload": rng.randrange(0x100, 0xFFFF), "gap_before": 3200, "cts_stall": 0},
        {"idx": 9,  "kind": "valid",     "op": OP_ACCUMULATE_STATE, "payload": rng.randrange(0x100, 0x7FFF), "gap_before": 300,  "cts_stall": 800},
        {"idx": 10, "kind": "fault",     "op": OP_EMERGENCY_HALT,   "payload": rng.randrange(0x100, 0xFFFF), "gap_before": 2400, "cts_stall": 0, "fault_at_clk": 1180, "fault_dur": 300},
        {"idx": 11, "kind": "valid",     "op": OP_PING_ECHO,        "payload": rng.randrange(0x100, 0xFFFF), "gap_before": 1500, "cts_stall": 0},
        {"idx": 12, "kind": "bad_crc",   "op": OP_ACCUMULATE_STATE, "payload": rng.randrange(0x100, 0xFFFF), "gap_before": 2200, "cts_stall": 0, "crc_xor": 0x8004, "post_wait": 0},
        {"idx": 13, "kind": "fault",     "op": OP_EMERGENCY_HALT,   "payload": rng.randrange(0x100, 0xFFFF), "gap_before": 40,   "cts_stall": 0, "fault_at_clk": 35,  "fault_dur": 500},
        {"idx": 14, "kind": "valid",     "op": OP_ACCUMULATE_STATE, "payload": rng.randrange(0x100, 0x7FFF), "gap_before": 2000, "cts_stall": 0},
        {"idx": 15, "kind": "valid",     "op": OP_QUERY_STATE,      "payload": rng.randrange(0x100, 0xFFFF), "gap_before": 2000, "cts_stall": 0},
    ]
    # Compute reference golden oracle
    state = 0
    for ev in events:
        ev["seq"] = ev["idx"] & 0xF
        if ev["kind"] == "valid":
            ev["tx_bytes"] = build_aether_frame(AETHER_SYNC_REQ, ev["seq"], ev["op"], ev["payload"])
            if ev["op"] == OP_PING_ECHO:
                rsp_val = ev["payload"]
            elif ev["op"] == OP_ACCUMULATE_STATE:
                state = (state + ev["payload"]) & 0xFFFF
                rsp_val = state
            elif ev["op"] == OP_QUERY_STATE:
                rsp_val = state
            else:
                raise AssertionError(ev["op"])
            ev["expected_reply"] = build_aether_frame(AETHER_SYNC_RSP, ev["seq"], ev["op"], rsp_val)
            ev["expected_state_after"] = state
        elif ev["kind"] == "bad_crc":
            ev["tx_bytes"] = build_aether_frame(
                AETHER_SYNC_REQ, ev["seq"], ev["op"], ev["payload"], corrupt_crc_xor=ev["crc_xor"]
            )
            ev["expected_reply"] = None
            ev["expected_state_after"] = state
        elif ev["kind"] == "truncated":
            full = build_aether_frame(AETHER_SYNC_REQ, ev["seq"], ev["op"], ev["payload"])
            ev["tx_bytes"] = full[: ev["trunc_bytes"]]
            ev["expected_reply"] = None
            ev["expected_state_after"] = state
        elif ev["kind"] == "fault":
            ev["tx_bytes"] = build_aether_frame(AETHER_SYNC_REQ, ev["seq"], ev["op"], ev["payload"])
            ev["expected_reply"] = None
            ev["expected_state_after"] = state
    return events


def _encode_uart_waveform(tx_bytes: Sequence[int], cpb: int = UART_CLKS_PER_BIT) -> List[int]:
    """Expand bytes into cycle-by-cycle 8N1 LSB-first waveform (idle=1)."""
    wf: List[int] = []
    for byte in tx_bytes:
        wf.extend([0] * cpb)  # start bit
        for i in range(8):
            wf.extend([(byte >> i) & 1] * cpb)
        wf.extend([1] * cpb)  # stop bit
    return wf


def _summarize_stats(samples: Sequence[int]) -> Dict[str, Any]:
    if not samples:
        return {"count": 0, "min_clks": None, "mean_clks": None, "p99_clks": None, "max_clks": None}
    s = sorted(samples)
    p99_idx = min(len(s) - 1, int(math.ceil(0.99 * len(s))) - 1)
    mean_v = statistics.mean(s)
    return {
        "count": len(s),
        "min_clks": s[0],
        "mean_clks": round(mean_v, 2),
        "p99_clks": s[p99_idx],
        "max_clks": s[-1],
        "min_ns": round(s[0] * CLK_NS, 2),
        "mean_ns": round(mean_v * CLK_NS, 2),
        "p99_ns": round(s[p99_idx] * CLK_NS, 2),
        "max_ns": round(s[-1] * CLK_NS, 2),
        "min_us": round(s[0] * CLK_NS / 1000.0, 3),
        "mean_us": round(mean_v * CLK_NS / 1000.0, 3),
        "p99_us": round(s[p99_idx] * CLK_NS / 1000.0, 3),
        "max_us": round(s[-1] * CLK_NS / 1000.0, 3),
    }


def _configure_dut(dut: VerilatorDut, config_name: str) -> None:
    """One-time startup configuration via Host SPI BEFORE steady-state session starts."""
    assert dut.read(D.csr_addr(D.G_ID)) == D.CHIP_ID

    # 4-slot TDM wheel [0, 1, 2, 3] -> 15 MHz/thread, 60 MHz aggregate
    tdm_cfg, w0, w1 = D.pack_wheel([0, 1, 2, 3])
    dut.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
    dut.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

    # Load all 4 VLIW thread programs
    t0_asm = build_thread0_aether_rx()
    t1_asm = build_thread1_aether_tx()
    t2_asm = build_thread2_bg_spi()
    t3_asm = build_thread3_bg_uart_beacon()

    def load_thread(tid: int, asm: V02Asm, shift: int, lanecfg: int, lanein0: int) -> None:
        dut.write(D.code_addr_lo(tid, 0), asm.to_u16_words())
        dut.write(
            D.thr_csr(tid, D.T_PC_CFG),
            [0x0000, 0x0000, shift, lanecfg, lanein0, 0x0000],
        )

    # T0: 8-bit RX LSB-first autopush, ui_in[0] (idx 16)
    t0_shift = (7) | (7 << 4) | (1 << 8) | (1 << 10)
    load_thread(0, t0_asm, t0_shift, 0x0000, 16)

    # T1: 8-bit TX LSB-first, lane0 idles HIGH driven, lane1 input = ui_in[1] (idx 17)
    t1_shift = (7) | (7 << 4) | (1 << 8)
    t1_lanecfg = (0x1 << 4) | (0x1 << 8)
    load_thread(1, t1_asm, t1_shift, t1_lanecfg, (17 << 8) | 0)

    # T2: BG SPI Mode 0 (lane0=MOSI, lane1=SCLK, lane2=const 0, lane3=CSN=1)
    t2_lanecfg = (0b1000 << 4) | (0b1111 << 8)
    load_thread(2, t2_asm, 0x0077, t2_lanecfg, 0)

    # T3: BG UART Beacon (lane0=TX=1, lane2=const 1)
    t3_lanecfg = (0b0101 << 4) | (0b0101 << 8)
    load_thread(3, t3_asm, 0x0077, t3_lanecfg, 0)

    # Pin Crossbar routing (zero pin overlap)
    dut.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 2, 2))  # uio[1]=KILL_OUT (defaults 0)
    dut.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 2, 0))  # uio[2]=BG_SPI_MOSI
    dut.write(D.csr_addr(D.PINSEL_BASE + 3), D.pinsel_val(1, 2, 1))  # uio[3]=BG_SPI_SCLK
    dut.write(D.csr_addr(D.PINSEL_BASE + 4), D.pinsel_val(1, 2, 3))  # uio[4]=BG_SPI_CSN
    dut.write(D.csr_addr(D.PINSEL_BASE + 8), D.pinsel_val(1, 1, 0))  # uo_out[0]=AETHER_TX
    dut.write(D.csr_addr(D.PINSEL_BASE + 9), D.pinsel_val(1, 3, 0))  # uo_out[1]=BG_UART_BEACON

    # Configure HW CRC0 (live RX bit-tap on T0) & HW CRC1 (TX byte-feed)
    use_hw_crc = config_name in ("A_full_accel", "B_no_tcam")
    if use_hw_crc:
        # CRC0: width=16 (15), reflect=1, tap_en=1, eng=0, dir_rx=1
        crc0_cfg = 15 | (1 << 5) | (1 << 6) | (0 << 7) | (1 << 9)
        dut.write(D.csr_addr(D.CRC0_BASE + 0), [crc0_cfg, CRC16_POLY_REFL, 0, CRC16_INIT, 0, CRC16_INIT, 0])
        # CRC1: width=16 (15), reflect=1, tap_en=0, feed_lsb_first=1 (bit 10)
        crc1_cfg = 15 | (1 << 5) | (1 << 10)
        dut.write(D.csr_addr(D.CRC1_BASE + 0), [crc1_cfg, CRC16_POLY_REFL, 0, CRC16_INIT, 0, CRC16_INIT, 0])
    else:
        dut.write(D.csr_addr(D.CRC0_BASE + 0), 0)
        dut.write(D.csr_addr(D.CRC1_BASE + 0), 0)

    # Configure Hardware TCAM Rule 0: rising edge on uio[0] (FAULT_IN: prev_uio[0]=0, uio_s2[0]=1)
    # Key layout: {clc_out[1:0], tcam_state[1:0], prev_uio[5:0], uio_s2[5:0]}
    use_tcam = config_name in ("A_full_accel", "C_no_crc_dma")
    if use_tcam:
        tcam_val = 0x0001       # prev_uio[0]=0, uio_s2[0]=1
        tcam_mask = 0x0041      # match bit 6 (prev_uio[0]) and bit 0 (uio_s2[0])
        tcam_act = D.pack_tcam_act(
            pin=1,              # uio[1] = KILL_OUT
            drv_en=1,
            out_val=1,
            oe_val=1,
            hold=1,             # Latch KILL_OUT=1 immediately!
            cap_ts=1,           # Capture 24-bit hardware timestamp
            en=1,
        )
        dut.write(D.tcam_csr(0, 0), [tcam_val, tcam_mask, tcam_act])
        # Enable TCAM, clear any stale status/override
        dut.write(D.csr_addr(D.TCAM_CTRL), 0x0031)
    else:
        dut.write(D.csr_addr(D.TCAM_CTRL), 0x0030)  # tcam_en = 0

    # Load matched Byte Engine firmware into SRAM #3 (0x000..)
    if config_name == "A_full_accel":
        be_words = build_be_firmware_config_a()
    elif config_name == "B_no_tcam":
        be_words = build_be_firmware_config_b()
    elif config_name == "C_no_crc_dma":
        be_words = build_be_firmware_config_c()
    else:
        raise ValueError(config_name)

    dut.write(D.BE_SRAM_BASE, be_words)

    # Start all 4 VLIW threads (bits 3:0) + Byte Engine (bit 8) + Reset 24-bit timer (bit 11)
    dut.write(D.csr_addr(D.G_CTRL), 0x090F)


def run_ablation_config(config_name: str, events: List[Dict[str, Any]]) -> Dict[str, Any]:
    """Run the EXACT hidden adversarial AETHER-16 traffic on one hardware configuration."""
    so_path = ensure_verilator_so()
    dut = VerilatorDut(so_path)
    try:
        _configure_dut(dut, config_name)

        # Let startup settle for 80 cycles before activating zero-SPI session monitor
        for _ in range(80):
            dut.step(ui_in=0x41, uio_ext_low=0, uio_ext_oe=0x01, uio_ext_val=0x00)

        # START AUTONOMOUS SESSION — ZERO HOST SPI TRANSACTIONS FROM HERE ON!
        dut.session_active = True
        session_start_cyc = dut.cycles
        start_contention = dut.contention_cycles

        aether_rx_dec = ExternalUartDecoder(UART_CLKS_PER_BIT)
        bg_uart_dec = ExternalUartDecoder(BG_UART_CLKS_PER_BIT)
        bg_spi_mon = ExternalSpi0Monitor()

        # Tracking arrays
        fault_pin_to_action_clks: List[int] = []
        fault_event_logs: List[Dict[str, Any]] = []
        e2e_txn_clks_all: List[int] = []
        e2e_txn_clks_nobp: List[int] = []
        be_turnaround_clks_nobp: List[int] = []
        frame_logs: List[Dict[str, Any]] = []

        # Helper to step 1 cycle while updating all external monitors
        def tick(aether_rx_bit: int, cts_n: int, fault_in: int) -> Tuple[int, int, int, int]:
            ui = (1 << 6) | ((cts_n & 1) << 1) | (aether_rx_bit & 1)  # CSN=1, SCK=0, MOSI=0
            uo, oe, out, pin_in = dut.step(
                ui_in=ui,
                uio_ext_low=0,
                uio_ext_oe=0x01,                 # External peer drives uio[0] = FAULT_IN
                uio_ext_val=(fault_in & 1),
            )
            cyc = dut.cycles
            aether_rx_dec.sample(uo & 1, cyc)
            bg_uart_dec.sample((uo >> 1) & 1, cyc)
            bg_spi_mon.sample((pin_in >> 2) & 1, (pin_in >> 3) & 1, (pin_in >> 4) & 1)
            return uo, oe, out, pin_in

        for ev in events:
            # Pre-event gap (idle RX=1, CTS_N=0, FAULT_IN=0)
            for _ in range(ev["gap_before"]):
                tick(1, 0, 0)

            wf = _encode_uart_waveform(ev["tx_bytes"], UART_CLKS_PER_BIT)
            replies_before = len(aether_rx_dec.rx_bytes)
            first_start_cyc = dut.cycles + 1  # Exact cycle of first external ingress start bit!
            last_ingress_cyc = first_start_cyc + len(wf) - 1

            fault_rise_cyc: Optional[int] = None
            kill_rise_cyc: Optional[int] = None
            prev_kill = 0

            # Drive request waveform cycle-by-cycle
            for i, bit in enumerate(wf):
                flt = 0
                if ev["kind"] == "fault":
                    if ev["fault_at_clk"] <= i < ev["fault_at_clk"] + ev["fault_dur"]:
                        flt = 1
                uo, oe, out, pin_in = tick(bit, 0, flt)
                cyc = dut.cycles
                kill_now = (out >> 1) & 1 if ((oe >> 1) & 1) else 0
                if flt == 1 and fault_rise_cyc is None:
                    fault_rise_cyc = cyc
                if fault_rise_cyc is not None and kill_rise_cyc is None and kill_now == 1 and prev_kill == 0:
                    kill_rise_cyc = cyc
                prev_kill = kill_now

            # Post-frame window: collect reply (with optional downstream backpressure) or verify clean drop/abort
            if ev["kind"] == "valid":
                cts_rem = ev["cts_stall"]
                cts_armed = cts_rem > 0
                wait_limit = 9000
                for _ in range(wait_limit):
                    got = len(aether_rx_dec.rx_bytes) - replies_before
                    # Trigger downstream backpressure right after Byte 1 of reply starts!
                    cts_now = 0
                    if cts_armed and got >= 1 and cts_rem > 0:
                        cts_now = 1
                        cts_rem -= 1
                    tick(1, cts_now, 0)
                    if len(aether_rx_dec.rx_bytes) - replies_before >= 6:
                        # Drain 60 extra cycles to confirm no extra spurious bytes
                        for _ in range(60):
                            tick(1, 0, 0)
                        break

                got_bytes = [b for b, _ in aether_rx_dec.rx_bytes[replies_before:]]
                assert got_bytes == ev["expected_reply"], (
                    f"[{config_name}] Event {ev['idx']} reply mismatch: got {[hex(x) for x in got_bytes]} "
                    f"expected {[hex(x) for x in ev['expected_reply']]}"
                )
                first_reply_start_cyc = aether_rx_dec.byte_start_cycles[replies_before]
                last_reply_end_cyc = aether_rx_dec.rx_bytes[replies_before + 5][1]
                e2e_clks = last_reply_end_cyc - first_start_cyc
                turnaround_clks = first_reply_start_cyc - last_ingress_cyc
                e2e_txn_clks_all.append(e2e_clks)
                if ev["cts_stall"] == 0:
                    e2e_txn_clks_nobp.append(e2e_clks)
                    be_turnaround_clks_nobp.append(turnaround_clks)
                frame_logs.append({
                    "idx": ev["idx"],
                    "kind": ev["kind"],
                    "op": ev["op"],
                    "seq": ev["seq"],
                    "payload_hex": f"0x{ev['payload']:04X}",
                    "cts_stall_clks": ev["cts_stall"],
                    "first_ingress_cyc": first_start_cyc,
                    "last_ingress_cyc": last_ingress_cyc,
                    "first_egress_cyc": first_reply_start_cyc,
                    "last_egress_cyc": last_reply_end_cyc,
                    "be_turnaround_clks": turnaround_clks,
                    "e2e_txn_clks": e2e_clks,
                    "e2e_txn_us": round(e2e_clks * CLK_NS / 1000.0, 3),
                    "pass": True,
                })
            elif ev["kind"] == "fault":
                # Keep polling post-frame in case SW polling (Config B) responds after frame end,
                # and ensure KILL_OUT releases back to 0 once FAULT_IN clears
                for extra in range(1800):
                    flt = 1 if (len(wf) + extra) < (ev["fault_at_clk"] + ev["fault_dur"]) else 0
                    uo, oe, out, pin_in = tick(1, 0, flt)
                    cyc = dut.cycles
                    kill_now = (out >> 1) & 1 if ((oe >> 1) & 1) else 0
                    if fault_rise_cyc is not None and kill_rise_cyc is None and kill_now == 1 and prev_kill == 0:
                        kill_rise_cyc = cyc
                    prev_kill = kill_now
                assert fault_rise_cyc is not None and kill_rise_cyc is not None, (
                    f"[{config_name}] Event {ev['idx']} failed to assert KILL_OUT! "
                    f"fault_rise={fault_rise_cyc}, kill_rise={kill_rise_cyc}"
                )
                assert prev_kill == 0, f"[{config_name}] Event {ev['idx']} KILL_OUT failed to clear after FAULT_IN=0!"
                assert len(aether_rx_dec.rx_bytes) == replies_before, (
                    f"[{config_name}] Event {ev['idx']} fault frame emitted spurious reply!"
                )
                # Note: fault_rise_cyc is the cycle whose rising edge latches the external pin into uio_s1
                # (external pin transitioned immediately before rising edge of fault_rise_cyc),
                # and kill_rise_cyc is the cycle on which uio_out[1] rises -> latency = kill_rise_cyc - fault_rise_cyc + 1
                reflex_clks = kill_rise_cyc - fault_rise_cyc + 1
                fault_pin_to_action_clks.append(reflex_clks)
                fault_event_logs.append({
                    "idx": ev["idx"],
                    "fault_at_wire_clk": ev["fault_at_clk"],
                    "fault_rise_cyc": fault_rise_cyc,
                    "kill_rise_cyc": kill_rise_cyc,
                    "pin_to_action_clks": reflex_clks,
                    "pin_to_action_ns": round(reflex_clks * CLK_NS, 2),
                    "before_frame_end": kill_rise_cyc < last_ingress_cyc,
                    "kill_cleared_cleanly": True,
                })
                frame_logs.append({
                    "idx": ev["idx"],
                    "kind": "fault",
                    "pin_to_action_clks": reflex_clks,
                    "pin_to_action_ns": round(reflex_clks * CLK_NS, 2),
                    "before_frame_end": kill_rise_cyc < last_ingress_cyc,
                    "spurious_replies": 0,
                    "pass": True,
                })
            else:
                # Malformed frame (bad_crc or truncated): wait for timeout + SW CRC window, verify ZERO reply
                default_wait = 2400 if ev["kind"] == "bad_crc" else 1000
                wait_mal = ev.get("post_wait", default_wait)
                for _ in range(wait_mal):
                    tick(1, 0, 0)
                assert len(aether_rx_dec.rx_bytes) == replies_before, (
                    f"[{config_name}] Malformed event {ev['idx']} ({ev['kind']}) emitted spurious reply!"
                )
                frame_logs.append({
                    "idx": ev["idx"],
                    "kind": ev["kind"],
                    "spurious_replies": 0,
                    "pass": True,
                })

        # END AUTONOMOUS SESSION — capture exact zero-SPI proof before reading post-mortem telemetry
        session_end_cyc = dut.cycles
        session_contention = dut.contention_cycles - start_contention
        dut.session_active = False

        assert dut.session_host_spi_txns == 0, f"Host SPI txns != 0: {dut.session_host_spi_txns}"
        assert dut.session_csn_low_cycles == 0, f"CSN low during session: {dut.session_csn_low_cycles}"
        assert dut.session_sck_rise_edges == 0, f"SCK edges during session: {dut.session_sck_rise_edges}"
        assert session_contention == 0, f"Bus contention cycles != 0: {session_contention}"

        # Post-session telemetry readout via Host SPI
        stats = dut.read(STAT_BASE, 7)
        final_state = stats[0]
        valid_frames_cnt = stats[1]
        bad_crc_cnt = stats[2]
        trunc_cnt = stats[3]
        fault_abort_cnt = stats[4]
        last_tcap = stats[5] | ((stats[6] & 0xFF) << 16)

        expected_final_state = events[-1]["expected_state_after"]
        expected_valid = sum(1 for e in events if e["kind"] == "valid")
        expected_bad_crc = sum(1 for e in events if e["kind"] == "bad_crc")
        expected_trunc = sum(1 for e in events if e["kind"] == "truncated")
        expected_fault = sum(1 for e in events if e["kind"] == "fault")

        assert final_state == expected_final_state, (
            f"[{config_name}] Final state mismatch: got 0x{final_state:04X}, expected 0x{expected_final_state:04X}"
        )
        assert valid_frames_cnt == expected_valid, f"[{config_name}] valid_frames {valid_frames_cnt} != {expected_valid}"
        assert bad_crc_cnt == expected_bad_crc, f"[{config_name}] bad_crc_cnt {bad_crc_cnt} != {expected_bad_crc}"
        assert trunc_cnt == expected_trunc, f"[{config_name}] trunc_cnt {trunc_cnt} != {expected_trunc}"
        assert fault_abort_cnt == expected_fault, f"[{config_name}] fault_abort_cnt {fault_abort_cnt} != {expected_fault}"

        # Verify BOTH concurrent background threads (Thread 2 SPI + Thread 3 UART) bit-exact!
        assert len(bg_spi_mon.frames) >= 100, f"[{config_name}] Too few BG SPI frames: {len(bg_spi_mon.frames)}"
        bg_spi_exact = sum(1 for f in bg_spi_mon.frames if f == BG_SPI_EXPECTED)
        assert bg_spi_exact == len(bg_spi_mon.frames), (
            f"[{config_name}] BG SPI corruption: {bg_spi_exact}/{len(bg_spi_mon.frames)}"
        )

        # BG UART beacon sends repeating [0xB3, 0x7A] pairs; trim any partial pair at boundary
        bg_uart_bytes = [b for b, _ in bg_uart_dec.rx_bytes]
        # Find first 0xB3 sync (in case session started mid-frame)
        sync_idx = bg_uart_bytes.index(BG_UART_EXPECTED[0])
        aligned = bg_uart_bytes[sync_idx:]
        n_beacons = len(aligned) // 2
        assert n_beacons >= 25, f"[{config_name}] Too few BG UART beacons: {n_beacons}"
        bg_uart_exact = sum(
            1 for k in range(n_beacons) if aligned[2 * k : 2 * k + 2] == BG_UART_EXPECTED
        )
        assert bg_uart_exact == n_beacons, (
            f"[{config_name}] BG UART beacon corruption: {bg_uart_exact}/{n_beacons}"
        )

        mean_turnaround_clks = statistics.mean(be_turnaround_clks_nobp)
        # Sustainable frame throughput limited by wire time (2400 clks) + processing turnaround
        # and pure Byte-Engine processing throughput (1 / turnaround)
        be_processing_fps = SYS_CLK_HZ / mean_turnaround_clks
        # Effective full-duplex pipeline frame rate (6-byte wire = 2400 clks vs turnaround)
        sustained_fps = SYS_CLK_HZ / max(2400.0, mean_turnaround_clks)

        return {
            "config": config_name,
            "pass": True,
            "session_cycles": session_end_cyc - session_start_cyc,
            "session_ms": round((session_end_cyc - session_start_cyc) * CLK_NS / 1e6, 4),
            "host_spi_verification": {
                "host_spi_txns_during_session": dut.session_host_spi_txns,
                "csn_low_cycles_during_session": dut.session_csn_low_cycles,
                "sck_rise_edges_during_session": dut.session_sck_rise_edges,
                "bus_contention_cycles": session_contention,
            },
            "stateful_verification": {
                "expected_final_state_hex": f"0x{expected_final_state:04X}",
                "observed_final_state_hex": f"0x{final_state:04X}",
                "valid_frames": valid_frames_cnt,
                "bad_crc_rejected": bad_crc_cnt,
                "truncated_resynced": trunc_cnt,
                "fault_aborts": fault_abort_cnt,
                "last_hw_tcap": last_tcap,
            },
            "background_threads_isolation": {
                "thread2_spi_frames_decoded": len(bg_spi_mon.frames),
                "thread2_spi_bit_exact": bg_spi_exact,
                "thread2_spi_errors": len(bg_spi_mon.frames) - bg_spi_exact,
                "thread3_uart_beacons_decoded": n_beacons,
                "thread3_uart_bit_exact": bg_uart_exact,
                "thread3_uart_errors": n_beacons - bg_uart_exact,
            },
            "pin_to_action_reflex_latency": {
                **_summarize_stats(fault_pin_to_action_clks),
                "events": fault_event_logs,
            },
            "complete_e2e_transaction_latency_all_valid": _summarize_stats(e2e_txn_clks_all),
            "complete_e2e_transaction_latency_no_backpressure": _summarize_stats(e2e_txn_clks_nobp),
            "be_turnaround_latency_no_backpressure": _summarize_stats(be_turnaround_clks_nobp),
            "throughput": {
                "be_processing_frames_per_sec": round(be_processing_fps, 1),
                "sustained_link_frames_per_sec": round(sustained_fps, 1),
            },
            "frame_log": frame_logs,
        }
    finally:
        dut.close()


def run_all_ablations() -> Dict[str, Any]:
    t0 = time.perf_counter()
    events = generate_hidden_traffic(HIDDEN_TRAFFIC_SEED)

    res_a = run_ablation_config("A_full_accel", events)
    res_b = run_ablation_config("B_no_tcam", events)
    res_c = run_ablation_config("C_no_crc_dma", events)

    # Quantitative speedup ratios (Config A vs B for TCAM; Config A vs C for HW CRC + DMA)
    tcam_mean_speedup = res_b["pin_to_action_reflex_latency"]["mean_clks"] / res_a["pin_to_action_reflex_latency"]["mean_clks"]
    tcam_worst_speedup = res_b["pin_to_action_reflex_latency"]["max_clks"] / res_a["pin_to_action_reflex_latency"]["max_clks"]
    crc_dma_turnaround_speedup = (
        res_c["be_turnaround_latency_no_backpressure"]["mean_clks"]
        / res_a["be_turnaround_latency_no_backpressure"]["mean_clks"]
    )
    crc_dma_e2e_speedup = (
        res_c["complete_e2e_transaction_latency_no_backpressure"]["mean_clks"]
        / res_a["complete_e2e_transaction_latency_no_backpressure"]["mean_clks"]
    )
    crc_dma_be_throughput_speedup = (
        res_a["throughput"]["be_processing_frames_per_sec"]
        / res_c["throughput"]["be_processing_frames_per_sec"]
    )

    # Sanity assertions proving real, unambiguous hardware acceleration gains
    assert res_a["pin_to_action_reflex_latency"]["max_clks"] == 3, "TCAM reflex must be exact 3 cycles (50.0 ns)"
    assert tcam_mean_speedup >= 5.0, f"Expected >=5x TCAM reflex speedup, got {tcam_mean_speedup:.2f}x"
    assert tcam_worst_speedup >= 10.0, f"Expected >=10x worst-case TCAM reflex speedup, got {tcam_worst_speedup:.2f}x"
    assert crc_dma_turnaround_speedup >= 4.0, (
        f"Expected >=4x HW CRC+DMA turnaround speedup, got {crc_dma_turnaround_speedup:.2f}x"
    )

    elapsed_s = round(time.perf_counter() - t0, 3)

    report = {
        "benchmark": "AETHER-16 Blind Full-Duplex Stateful Protocol + Matched Hardware Accelerator Ablation (v0.4.1)",
        "rtl_target": "src/braavos_v02_top.v (tt_um_lucasew0_braavos_v02) + IHP RM_IHPSG13_1P_512x16_c2_bm_bist",
        "clock_hz": SYS_CLK_HZ,
        "clk_ns": round(CLK_NS, 4),
        "wall_time_s": elapsed_s,
        "protocol_spec": {
            "name": "AETHER-16",
            "link": "Full-duplex 1.500 Mbps 8N1 async serial (40 clks/bit) + active-high CTS_N backpressure + FAULT_IN/KILL_OUT reflex",
            "request_frame_bytes": 6,
            "reply_frame_bytes": 6,
            "crc": "CRC-16/USB (poly=0xA001 reflected, init=0xFFFF, xorout=0xFFFF, magic residue=0xB001)",
            "opcodes": {
                "0x1": "PING_ECHO",
                "0x2": "ACCUMULATE_STATE",
                "0x3": "QUERY_STATE",
                "0x4": "EMERGENCY_HALT",
            },
            "concurrent_background_protocols": [
                "Thread 2: Continuous 1.875 MHz SPI Mode 0 telemetry [0xA7, 0x5C] on uio[2..4]",
                "Thread 3: Periodic 1.000 Mbps UART 8N1 beacon [0xB3, 0x7A] on uo_out[1]",
            ],
        },
        "hidden_traffic": {
            "seed_hex": f"0x{HIDDEN_TRAFFIC_SEED:08X}",
            "total_events": len(events),
            "valid_frames": sum(1 for e in events if e["kind"] == "valid"),
            "bad_crc_frames": sum(1 for e in events if e["kind"] == "bad_crc"),
            "truncated_frames": sum(1 for e in events if e["kind"] == "truncated"),
            "emergency_fault_events": sum(1 for e in events if e["kind"] == "fault"),
            "backpressure_events": sum(1 for e in events if e["cts_stall"] > 0),
            "expected_final_state_hex": f"0x{events[-1]['expected_state_after']:04X}",
            "sequence": [
                {
                    "idx": e["idx"],
                    "kind": e["kind"],
                    "op": e["op"],
                    "seq": e["seq"],
                    "payload_hex": f"0x{e['payload']:04X}",
                    "gap_before_clks": e["gap_before"],
                    "cts_stall_clks": e["cts_stall"],
                }
                for e in events
            ],
        },
        "engineering_log": {
            "methodology": "Clean-room protocol & firmware implementation against frozen v0.4 RTL with 0 RTL changes and 0 host SPI writes after startup.",
            "first_attempt_outcome": (
                "Attempt 1 hit Byte-Engine 8-bit signed relative branch range (+/-127 words) in firmware assembly; "
                "switched long loop jumps to 9-bit absolute `jal r0, label`. "
                "Attempt 2 passed Config A (Full Accel) and Config B (No TCAM) 100% on the first live RTL run, "
                "and caught inverted unsigned borrow flag (`bcs` vs `bcc` after `cmpi r7, 6`) in Config C's manual RX FIFO loop. "
                "Attempt 3 passed all 3 configs (A, B, C) 100% bit-exact with 0 host SPI transactions and 0 background-thread errors."
            ),
            "hardware_prefetch_disclosure": (
                "On frozen v0.4 RTL, Byte-Engine speculative fetch-ahead (`pf_in_flight`) is always enabled when DMA is idle "
                "(gated only by `dma_sram3_holdoff`). Thus Config C reflects pure HW CRC + DMA removal while retaining v0.4 "
                "Byte-Engine prefetch; disabling prefetch as well would roughly double Config C's software CRC loop (~3400 clks)."
            ),
            "zero_rtl_modifications": True,
            "zero_host_spi_after_startup": True,
        },
        "ablation_summary": {
            "tcam_reflex_mean_speedup_x": round(tcam_mean_speedup, 2),
            "tcam_reflex_worst_case_speedup_x": round(tcam_worst_speedup, 2),
            "hw_crc_dma_turnaround_speedup_x": round(crc_dma_turnaround_speedup, 2),
            "hw_crc_dma_e2e_speedup_x": round(crc_dma_e2e_speedup, 2),
            "hw_crc_dma_be_throughput_speedup_x": round(crc_dma_be_throughput_speedup, 2),
            "config_a_pin_to_action_ns": res_a["pin_to_action_reflex_latency"]["max_ns"],
            "config_b_pin_to_action_mean_ns": res_b["pin_to_action_reflex_latency"]["mean_ns"],
            "config_b_pin_to_action_worst_ns": res_b["pin_to_action_reflex_latency"]["max_ns"],
            "config_a_be_turnaround_mean_us": res_a["be_turnaround_latency_no_backpressure"]["mean_us"],
            "config_c_be_turnaround_mean_us": res_c["be_turnaround_latency_no_backpressure"]["mean_us"],
            "config_a_e2e_nobp_mean_us": res_a["complete_e2e_transaction_latency_no_backpressure"]["mean_us"],
            "config_c_e2e_nobp_mean_us": res_c["complete_e2e_transaction_latency_no_backpressure"]["mean_us"],
        },
        "configs": {
            "A_full_accel": res_a,
            "B_no_tcam": res_b,
            "C_no_crc_dma": res_c,
        },
        "overall_pass": True,
    }

    RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
    RESULTS_JSON.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def test_blind_stateful_aether16_and_matched_ablation() -> None:
    report = run_all_ablations()
    assert report["overall_pass"] is True
    for cname, cfg in report["configs"].items():
        assert cfg["pass"] is True, f"{cname} failed"
        assert cfg["host_spi_verification"]["host_spi_txns_during_session"] == 0
        assert cfg["host_spi_verification"]["csn_low_cycles_during_session"] == 0
        assert cfg["host_spi_verification"]["sck_rise_edges_during_session"] == 0
        assert cfg["host_spi_verification"]["bus_contention_cycles"] == 0
        assert cfg["background_threads_isolation"]["thread2_spi_errors"] == 0
        assert cfg["background_threads_isolation"]["thread3_uart_errors"] == 0


def main() -> int:
    report = run_all_ablations()
    s = report["ablation_summary"]
    print("=" * 78)
    print("AETHER-16 BLIND STATEFUL PROTOCOL + MATCHED HARDWARE ACCELERATOR ABLATION")
    print("=" * 78)
    for cname, cfg in report["configs"].items():
        r = cfg["pin_to_action_reflex_latency"]
        e = cfg["complete_e2e_transaction_latency_no_backpressure"]
        ea = cfg["complete_e2e_transaction_latency_all_valid"]
        t = cfg["be_turnaround_latency_no_backpressure"]
        bg = cfg["background_threads_isolation"]
        print(
            f"  {cname:14s}: PASS | HostSPI=0 | Reflex={r['min_clks']}/{r['mean_clks']}/{r['max_clks']} clks "
            f"({r['min_ns']}/{r['mean_ns']}/{r['max_ns']} ns) | "
            f"Turnaround={t['mean_clks']} clks ({t['mean_us']} us) | "
            f"E2E(noBP)={e['mean_us']} us (all max={ea['max_us']} us) | "
            f"BG SPI={bg['thread2_spi_bit_exact']}/{bg['thread2_spi_frames_decoded']} "
            f"UART={bg['thread3_uart_bit_exact']}/{bg['thread3_uart_beacons_decoded']}"
        )
    print("-" * 78)
    print(
        f"  TCAM Reflex Speedup     : {s['tcam_reflex_mean_speedup_x']}x mean, "
        f"{s['tcam_reflex_worst_case_speedup_x']}x worst-case "
        f"({s['config_a_pin_to_action_ns']} ns vs {s['config_b_pin_to_action_worst_ns']} ns)"
    )
    print(
        f"  HW CRC+DMA Speedup      : {s['hw_crc_dma_turnaround_speedup_x']}x BE turnaround "
        f"({s['config_a_be_turnaround_mean_us']} us vs {s['config_c_be_turnaround_mean_us']} us), "
        f"{s['hw_crc_dma_e2e_speedup_x']}x complete E2E"
    )
    print(f"  Results saved to        : {RESULTS_JSON.relative_to(_REPO_ROOT)}")
    print("=" * 78)
    return 0


if __name__ == "__main__":
    sys.exit(main())
