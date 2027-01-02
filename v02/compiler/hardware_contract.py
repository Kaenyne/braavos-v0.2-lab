"""
BRAAVOS v0.2/v0.4 Canonical Compiler Hardware Contract Constants (A15, L11).

Single source of truth for compiler-shared silicon register offsets (sourced
directly from generated `v02_defs`), extension CSR allowlist & legal bit masks,
hardware revision codes, thread divider limits, and RP2350 board Host SPI limits.
"""

from __future__ import annotations

import os
import sys
from typing import Dict

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_SW_DIR = os.path.join(os.path.dirname(_COMPILER_DIR), "sw")
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402

# L11: Typed v0.4.1 register offsets sourced directly from generated v02_defs
FIFO_DROP_STAT: int = D.FIFO_DROP_STAT
PIN_OD_MASK: int = D.PIN_OD_MASK
HW_REV: int = D.HW_REV

# Supported silicon revision codes (aligned with rp2350_loader.KNOWN_HW_REV_CODES)
KNOWN_HW_REV_CODES: Dict[str, int] = {
    "v0.2": 0x0000,
    "v0.3": 0x0000,
    "v0.4": 0x0400,
    "v0.4.1": 0x0401,
}

# Supported per-thread clock divider range (0..511; matches rp2350_loader.MAX_THREAD_DIV)
MAX_THREAD_DIV: int = 511

# Real RP2350 board Host SPI operating envelope (docs/PHYSICAL_TIMING_AND_PMODS.md)
DEFAULT_HOST_SPI_HZ: float = 5_000_000.0
MAX_BOARD_HOST_SPI_HZ: float = 7_500_000.0

# H1: Strict extension/peripheral CSR allowlist and legal 16-bit write masks.
# Explicitly excludes G_CTRL (0x080), G_ID (0x081), PINSEL* (0x082..0x08F),
# CRC0/1 (0x090..0x0AF), MB/IRQ/BE/TDM/TMR/TCAP/PIN_OBS (0x0B0..0x0BF),
# CLC (0x0C0..0x0CF), TCAM (0x0D0..0x0E9), FIFO_DROP_STAT/HW_REV (0x0F8/0x0FA),
# all per-thread CSRs (0x000..0x07F), and all read-only status registers.
ALLOWED_EXT_CSR_MASKS: Dict[int, int] = {
    PIN_OD_MASK: 0x00FF,
    D.LA_CTRL: 0x007F,
    D.LA_TRIG: 0xFFFF,
    D.EXT1_BYPASS: 0x1FFF,
    D.EXT1_MAJ3_EN: 0x1FFF,
    D.EXT1_DEGL_EN: 0x1FFF,
    D.EXT1_THRESH0: 0x7FFF,
    D.EXT1_THRESH1: 0x7FFF,
    D.EXT1_THRESH2: 0x01FF,
    D.EXT1_GLITCH_CNT: 0x0000,
    D.EXT1_GLITCH_FLG: 0x1FFF,
    D.EXT2_XBAR_ROUTE: 0xFFFF,
    D.EXT2_XBAR_CTRL: 0xFFFF,
    D.EXT2_DMA_CTRL: 0x0FFF,
    D.EXT2_DMA_BASE: 0x01FF,
    D.EXT2_DMA_LEN: 0x03FF,
    D.EXT2_DMA1_CTRL: 0x0FFF,
    D.EXT2_DMA1_BASE: 0x01FF,
    D.EXT2_DMA1_LEN: 0x03FF,
    D.EXT3_CTRL: 0xFFFF,
    D.EXT3_TRIG_MASK: 0x03FF,
    D.EXT3_PIN_MASK: 0xFFFF,
    D.EXT3_DELAY: 0xFFFF,
    D.EXT3_WIDTH: 0xFFFF,
    D.DPLL0_CTRL: 0xFFFF,
    D.DPLL0_STEP: 0xFFFF,
    D.DPLL0_PINS: 0xFFFF,
    D.DPLL0_PHASE: 0xFFFF,
    D.DPLL0_TRIM: 0xFFFF,
    D.DPLL0_NUDGE: 0xFFFF,
    D.DPLL1_CTRL: 0xFFFF,
    D.DPLL1_STEP: 0xFFFF,
    D.DPLL1_PINS: 0xFFFF,
    D.DPLL1_PHASE: 0xFFFF,
    D.DPLL1_TRIM: 0xFFFF,
    D.DPLL1_NUDGE: 0xFFFF,
    D.PAIR_CTRL: 0xFFFF,
}


__all__ = [
    "ALLOWED_EXT_CSR_MASKS",
    "DEFAULT_HOST_SPI_HZ",
    "FIFO_DROP_STAT",
    "HW_REV",
    "KNOWN_HW_REV_CODES",
    "MAX_BOARD_HOST_SPI_HZ",
    "MAX_THREAD_DIV",
    "PIN_OD_MASK",
]
