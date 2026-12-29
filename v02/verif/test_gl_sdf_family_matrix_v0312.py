#!/usr/bin/env python3
"""Expanded Routed Gate-Level & 3-Corner SDF Protocol Family Matrix (v0.3.12).

Carries external wire assertions from frozen `5c15dbb` RTL through:
  1. RTL Golden Reference (`iverilog` behavioral RTL + IHP SRAM models)
  2. Functional Routed Gate-Level (`iverilog` on LibreLane post-PnR netlist + IHP stdcells)
  3. 3-Corner Back-Annotated SDF (`iverilog 13 -gspecify -ginterconnect`):
       - Slow: `nom_slow_1p08V_125C` (1.08 V, 125 C, `-Tmax`)
       - Typ:  `nom_typ_1p20V_25C`   (1.20 V,  25 C, `-Ttyp`)
       - Fast: `nom_fast_1p32V_m40C` (1.32 V, -40 C, `-Tmin`)

Covers 14 full-chip tests (10 positive protocol-family cases + 4 planted negative controls)
partitioned into 3 balanced parallel groups (~25-30k cycles each) with randomized FF
power-up (`POWERUP_SEED=42`), a continuous cycle-by-cycle X/Z leakage watchdog
(`x_leak_cycles == 0`), and picosecond arrival-time instrumentation (`slow > typ > fast`):

  Group G1 (`uart_spi` -- 7 tests: 4 positive + 3 negative):
    F1A_UART_STD_1P5M        -- UART 8N1 1.5 Mbps full-duplex loopback + external start/stop framing check
    N1_NEG_BAD_PAYLOAD       -- Planted external bit-flip mid-byte on UART RX -> payload scoreboard MUST catch
    N2_NEG_BAD_FRAMING       -- Planted external stop-bit pulled low on UART -> external framing monitor MUST catch
    F1B_UART_MIN_PERIOD_3M   -- Compiled .bproto UART 8N1 3.0 Mbps (20 clks/bit) loopback + external wire check
    F2A_SPI_MODE0            -- SPI Mode 0 (CPOL=0, CPHA=0) loopback + external idle-SCLK=0 & 16-edge wire check
    F2B_SPI_MODE3            -- SPI Mode 3 (CPOL=1, CPHA=1) loopback + external idle-SCLK=1 & 16-edge wire check
    N3_NEG_BAD_PHASE         -- SPI Mode 3 (CPOL=1) wire checked against Mode 0 (CPOL=0) phase monitor -> MUST catch

  Group G2 (`i2c_pwm` -- 3 tests: 3 positive):
    F3A_I2C_OD_FULL          -- Full I2C Open-Drain Controller+Target+BE+TCAM ACK+Pin-CLC STOP (0 OD violations)
    F3B_I2C_REPEATED_START   -- Compiled .bproto I2C Open-Drain Repeated-START + external START==2/STOP==1 & byte decode
    F5_PWM_PULSE_TIMING      -- Compiled .bproto PWM pulse-width encoding (300/600 ns) + external cycle-exact decoder

  Group G3 (`manch_dma_tcam` -- 4 tests: 3 positive + 1 negative):
    F4_MANCHESTER_DIFF       -- 10 Mbps Differential Manchester + dual live CRC-32 + complementarity & OE pairing check
    N4_NEG_CORRUPTED_INPUT   -- Planted external common-mode (0,0) fault on diff Manchester -> diff monitor & CRC MUST catch
    F6_DMA_BURST_RESTART     -- Ext2 dual-channel burst DMA + hot DMA restart without chip reset (2 independent bursts)
    F7_TCAM_REFLEX_KILL      -- 1-cycle Wildcard TCAM reflex kill-switch (exact kill_cyc==2, T0 trap, OE hold)

Usage:
  python3 v02/verif/test_gl_sdf_family_matrix_v0312.py
  python3 v02/verif/test_gl_sdf_family_matrix_v0312.py --rtl-only
  python3 v02/verif/test_gl_sdf_family_matrix_v0312.py --gl-func-only
  python3 v02/verif/test_gl_sdf_family_matrix_v0312.py --corners slow
  pytest -v v02/verif/test_gl_sdf_family_matrix_v0312.py
"""

from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
import json
import os
import random
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
for _p in (str(_REPO_ROOT), str(_THIS_DIR), str(_V02_DIR / "sw"), str(_V02_DIR / "examples"), str(_REPO_ROOT / "sw")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import protocols as P  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler import compile_protocol  # noqa: E402
from v02_asm import V02Asm  # noqa: E402
from test_gl_sdf_3corner import (  # noqa: E402
    CORNER_SPECS,
    discover_artifacts,
    discover_iverilog13,
    prepare_bucketed_netlist,
    prepare_corner_sdf,
)

WORK_DIR = Path("/tmp/track_e6/gl_sdf")
DEFAULT_OUT_JSON = Path("/tmp/track_e6/gl_sdf_family_matrix_v0312.json")

SNAPSHOT_CANDIDATES: Dict[str, Tuple[str, Path]] = {
    "frozen_5c15dbb": ("Frozen v0.3.3 tapeout GDS (commit 5c15dbb, run 52182769925)", Path("/tmp/v034_sdf/gds_logs")),
    "v04_52425094987": ("v0.4-exp CI GDS (run 52425094987)", Path("/tmp/v04_ci_52425094987/GDS_logs")),
}

GROUPS = ("G1_uart_spi", "G2_i2c_pwm", "G3_manch_dma_tcam")

GROUP_EXPECTED_COUNTS: Dict[str, Tuple[int, int]] = {
    "G1_uart_spi": (4, 3),        # 4 pos, 3 neg = 7 tests
    "G2_i2c_pwm": (3, 0),         # 3 pos, 0 neg = 3 tests
    "G3_manch_dma_tcam": (3, 1),  # 3 pos, 1 neg = 4 tests
}

POSITIVE_TESTS = [
    "F1A_UART_STD_1P5M",
    "F1B_UART_MIN_PERIOD_3M",
    "F2A_SPI_MODE0",
    "F2B_SPI_MODE3",
    "F3A_I2C_OD_FULL",
    "F3B_I2C_REPEATED_START",
    "F4_MANCHESTER_DIFF",
    "F5_PWM_PULSE_TIMING",
    "F6_DMA_BURST_RESTART",
    "F7_TCAM_REFLEX_KILL",
]

NEGATIVE_TESTS = [
    "N1_NEG_BAD_PAYLOAD",
    "N2_NEG_BAD_FRAMING",
    "N3_NEG_BAD_PHASE",
    "N4_NEG_CORRUPTED_INPUT",
]


# =============================================================================
# Compact `.bproto` Specifications for F1B, F3B, and F5
# =============================================================================
UART_MIN_PERIOD_BPROTO = """
protocol UART_MinPeriod_3M_GL {
    clock 60 MHz;
    bitrate 3 MHz;

    pins {
        tx: uio[0] push_pull init=1;
    }

    thread uart_tx [mode=tx, bits=8, order=lsb, autopull] {
        loop {
            wait_tx;
            pull;
            do {
                drive tx=0;
                repeat 8 {
                    at_rate 3 MHz {
                        shift_out tx;
                    }
                }
                drive tx=1;
            } while tsr_has;
        }
    }

    thread uart_rx [mode=rx, bits=8, order=lsb, autopush, oversample=5] {
        loop {
            wait_low tx;
            delay 6 ticks;
            repeat 8 {
                at_rate 3 MHz {
                    shift_in tx;
                }
            }
            wait_high tx;
        }
    }
}
"""

I2C_RESTART_BPROTO = """
protocol I2C_RepeatedStart_GL {
    clock 60 MHz;
    bitrate 500 kHz;

    pins {
        sda: uio[0] open_drain;
        scl: uio[1] open_drain;
    }

    thread i2c_rs [mode=tx, bits=8, order=msb] {
        release sda; release scl;
        wait_tx;
        pull;
        pulse sda=0 for 400 ns;
        drive scl=0;
        repeat 8 {
            at_rate 500 kHz {
                drive scl=0;
                shift_out sda;
                release scl;
                wait_high scl;
                drive scl=0;
            }
        }
        release sda; drive scl=0; delay 300 ns; release scl; wait_high scl; drive scl=0;
        release sda; delay 300 ns; release scl; wait_high scl; delay 300 ns;
        pulse sda=0 for 400 ns;
        drive scl=0;
        pull;
        repeat 8 {
            at_rate 500 kHz {
                drive scl=0;
                shift_out sda;
                release scl;
                wait_high scl;
                drive scl=0;
            }
        }
        release sda; drive scl=0; delay 300 ns; release scl; wait_high scl; drive scl=0;
        drive sda=0; delay 300 ns; release scl; wait_high scl; delay 300 ns; release sda;
        halt;
    }
}
"""

PWM_PULSE_BPROTO = """
protocol PWM_PulseTiming_GL {
    clock 60 MHz;

    pins {
        pwm: uio[0] push_pull init=0;
    }

    thread pwm_tx [mode=tx, bits=8, order=lsb] {
        drive pwm=0;
        wait_tx;
        pull;
        repeat 8 {
            at_rate 800 ns {
                pulse pwm=1 for 300 ns;
                shift_out pwm for 300 ns;
                pulse pwm=0 for 200 ns;
            }
        }
        drive pwm=0;
        halt;
    }
}
"""


# =============================================================================
# Host SPI Write Serialization Helpers
# =============================================================================
def _emit_bundle_writes(bundle: Any) -> List[Tuple[int, int]]:
    writes: List[Tuple[int, int]] = []
    writes.append((D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9)))
    for pin in range(6):
        writes.append((D.csr_addr(D.PINSEL_BASE + pin), 0))
    writes.append((D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5)))
    for i in range(D.NUM_CLCS):
        writes.append((D.clc_csr(i, 2), 0))

    tdm_cfg, w0, w1 = D.pack_wheel(bundle.wheel)
    writes.append((D.csr_addr(D.TDM_WHEEL0), w0))
    writes.append((D.csr_addr(D.TDM_WHEEL1), w1))
    writes.append((D.csr_addr(D.TDM_CFG), tdm_cfg))

    for tid, tb in sorted(bundle.threads.items()):
        writes.append((D.thr_csr(tid, D.T_CTRL), 0x0018))
        for idx, w in enumerate(tb.words_u16):
            writes.append((D.code_addr_lo(tid, 0) + idx, w))
        writes.append((D.thr_csr(tid, D.T_PC_CFG), ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)))
        writes.append((D.thr_csr(tid, D.T_DIV), tb.div))
        writes.append((D.thr_csr(tid, D.T_SHIFT), tb.shift))
        writes.append((D.thr_csr(tid, D.T_LANECFG), tb.lanecfg))
        writes.append((D.thr_csr(tid, D.T_LANEIN0), tb.lanein0))
        writes.append((D.thr_csr(tid, D.T_LANEIN1), tb.lanein1))

    for pin_idx, en, tid, lane in bundle.pinsel:
        writes.append((D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane)))

    for crc_idx, cfg, poly, init in getattr(bundle, "crcs", ()):
        base = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
        writes.append((D.csr_addr(base + 0), cfg & 0xFFFF))
        writes.append((D.csr_addr(base + 1), poly & 0xFFFF))
        writes.append((D.csr_addr(base + 2), (poly >> 16) & 0xFFFF))
        writes.append((D.csr_addr(base + 3), init & 0xFFFF))
        writes.append((D.csr_addr(base + 4), (init >> 16) & 0xFFFF))
        writes.append((D.csr_addr(base + 5), init & 0xFFFF))
        writes.append((D.csr_addr(base + 6), (init >> 16) & 0xFFFF))

    be_words = getattr(bundle, "be_words", ())
    if be_words:
        writes.append((D.csr_addr(D.G_CTRL), 1 << 10))
        for idx, w in enumerate(be_words):
            writes.append((D.BE_SRAM_BASE + idx, w))

    for idx, lut, in_cfg, cfg in getattr(bundle, "clcs", ()):
        writes.append((D.clc_csr(idx, 0), lut))
        writes.append((D.clc_csr(idx, 1), in_cfg))
        writes.append((D.clc_csr(idx, 2), cfg))

    for rule, val, mask, act in getattr(bundle, "tcam_rules", ()):
        writes.append((D.tcam_csr(rule, 0), val))
        writes.append((D.tcam_csr(rule, 1), mask))
        writes.append((D.tcam_csr(rule, 2), act))

    if getattr(bundle, "tcam_ctrl", None) is not None:
        writes.append((D.csr_addr(D.TCAM_CTRL), bundle.tcam_ctrl))

    for csr_off, csr_val in getattr(bundle, "ext_csr_writes", ()):
        writes.append((D.csr_addr(csr_off), csr_val & 0xFFFF))

    return writes


def _fmt_writes_verilog(writes: List[Tuple[int, int]], indent: str = "    ") -> str:
    lines: List[str] = []
    i, n = 0, len(writes)
    while i < n:
        start_addr = writes[i][0]
        vals = [writes[i][1]]
        j = i + 1
        while j < n and writes[j][0] == start_addr + len(vals):
            vals.append(writes[j][1])
            j += 1
        if len(vals) == 1:
            lines.append(f"{indent}spi_write16(16'h{start_addr:04x}, 16'h{vals[0]:04x});")
        else:
            lines.append(f"{indent}spi_burst_begin(16'h{start_addr:04x});")
            for v in vals:
                lines.append(f"{indent}spi_burst_word(16'h{v:04x});")
            lines.append(f"{indent}spi_burst_end();")
        i = j
    return "\n".join(lines)


def _build_dma_tcam_writes() -> List[Tuple[int, int]]:
    tx_dma = V02Asm()
    tx_dma.label("pull")
    tx_dma.insn(flow="PULL_WAIT", oe="L0_DRV", ss="L1_0")
    tx_dma.label("word")
    tx_dma.rpt(body_len=2, count=16)
    tx_dma.insn(tx="TSR", ss="L1_0")
    tx_dma.insn(ss="L1_1")
    tx_dma.jflag("TSR_HAS", "word")
    tx_dma.jmp("pull", ss="L1_0")
    tx_dma_u16 = tx_dma.to_u16_words()

    rx_dma = V02Asm()
    rx_dma.label("rx")
    rx_dma.wait("EDGE_RISE", 1, rx="SAMP_L0")
    rx_dma.jmp("rx")
    rx_dma_u16 = rx_dma.to_u16_words()

    tcam_t0 = V02Asm()
    tcam_t0.label("tx_loop")
    tcam_t0.insn(tx="C1", oe="L0_DRV")
    tcam_t0.jmp("tx_loop")
    tcam_t0.label("arb_lost")
    tcam_t0.halt(oe="L0_HIZ")
    tcam_t0_u16 = tcam_t0.to_u16_words()
    tcam_trap_pc = tcam_t0.labels["arb_lost"]

    writes: List[Tuple[int, int]] = [
        (D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9)),
        (D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5)),
    ]
    for pin in range(6):
        writes.append((D.csr_addr(D.PINSEL_BASE + pin), 0))
    tdm_cfg4, w0_4, w1_4 = D.pack_wheel([0, 1, 2, 3])
    writes += [
        (D.csr_addr(D.TDM_WHEEL0), w0_4),
        (D.csr_addr(D.TDM_WHEEL1), w1_4),
        (D.csr_addr(D.TDM_CFG), tdm_cfg4),
        (D.BE_SRAM_BASE + 0x060, 0x1234),
        (D.BE_SRAM_BASE + 0x061, 0xABCD),
        (D.BE_SRAM_BASE + 0x062, 0x0000),
        (D.BE_SRAM_BASE + 0x064, 0xCAFE),
        (D.BE_SRAM_BASE + 0x065, 0x55AA),
        (D.BE_SRAM_BASE + 0x066, 0x0000),
        (D.BE_SRAM_BASE + 0x070, 0x0000),
        (D.BE_SRAM_BASE + 0x071, 0x0000),
        (D.BE_SRAM_BASE + 0x072, 0x0000),
        (D.BE_SRAM_BASE + 0x074, 0x0000),
        (D.BE_SRAM_BASE + 0x075, 0x0000),
        (D.BE_SRAM_BASE + 0x076, 0x0000),
        (D.thr_csr(0, D.T_CTRL), 0x0018),
        (D.thr_csr(2, D.T_CTRL), 0x0018),
        (D.thr_csr(3, D.T_CTRL), 0x0018),
    ]
    for idx, w in enumerate(tcam_t0_u16):
        writes.append((D.code_addr_lo(0, 0) + idx, w))
    for idx, w in enumerate(tx_dma_u16):
        writes.append((D.code_addr_lo(2, 0) + idx, w))
    for idx, w in enumerate(rx_dma_u16):
        writes.append((D.code_addr_lo(3, 0) + idx, w))

    r1_val = (0 << 12) | (0 << 3)
    r1_mask = (3 << 12) | (1 << 3)
    r1_act = D.pack_tcam_act(
        pin=0, drv_en=1, out_val=0, oe_val=0, hold=1, next_state=1, upd_state=1,
        trap_en=1, trap_tid=0, cap_ts=1, en=1,
    )
    writes += [
        (D.thr_csr(0, D.T_PC_CFG), (tcam_trap_pc << 8) | 0),
        (D.thr_csr(0, D.T_DIV), 0),
        (D.thr_csr(0, D.T_LANECFG), (1 << 8) | (1 << 4)),
        (D.thr_csr(2, D.T_PC_CFG), 0),
        (D.thr_csr(2, D.T_DIV), 1),
        (D.thr_csr(2, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 9)),
        (D.thr_csr(2, D.T_LANECFG), 0),
        (D.thr_csr(3, D.T_PC_CFG), 0),
        (D.thr_csr(3, D.T_DIV), 0),
        (D.thr_csr(3, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 10)),
        (D.thr_csr(3, D.T_LANECFG), 0),
        (D.thr_csr(3, D.T_LANEIN0), (5 << 8) | 4),
        (D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0)),
        (D.csr_addr(D.PINSEL_BASE + 4), D.pinsel_val(1, 2, 0)),
        (D.csr_addr(D.PINSEL_BASE + 5), D.pinsel_val(1, 2, 1)),
        (D.csr_addr(D.EXT2_DMA_BASE), 0x0060),
        (D.csr_addr(D.EXT2_DMA_LEN), 2),
        (D.csr_addr(D.EXT2_DMA1_BASE), 0x0070),
        (D.csr_addr(D.EXT2_DMA1_LEN), 2),
        (D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (0 << 2) | (2 << 3)),
        (D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (1 << 2) | (3 << 3)),
        (D.tcam_csr(1, 0), r1_val),
        (D.tcam_csr(1, 1), r1_mask),
        (D.tcam_csr(1, 2), r1_act),
        (D.csr_addr(D.TCAM_CTRL), 0x0009),
    ]
    return writes


# =============================================================================
# Per-Group Self-Checking Verilog-2005 Testbench Generator
# =============================================================================
def generate_group_tb(
    group: str,
    out_tb_path: Path,
    flop_paths: List[str],
    u_be_sram_path: Optional[str],
    is_gl: bool = True,
    use_sdf: bool = True,
) -> None:
    """Generate a compact self-checking Verilog-2005 testbench for one balanced family group."""
    def gen_randinit_task(seed: int) -> str:
        if not is_gl or not flop_paths:
            return "  task randinit_seed42; begin repeat (2) @(negedge clk); end endtask\n"
        rng = random.Random(seed)
        forces = [f"      force user_project.{fp}.Q = 1'b{rng.getrandbits(1)};" for fp in flop_paths]
        releases = [f"      release user_project.{fp}.Q;" for fp in flop_paths]
        return (
            "  task randinit_seed42;\n    begin\n"
            + "\n".join(forces)
            + "\n      repeat (2) @(negedge clk);\n"
            + "\n".join(releases)
            + "\n    end\n  endtask\n"
        )

    if is_gl and use_sdf and u_be_sram_path:
        sram_probe = f"""
  realtime sram_min_dly = 1e9, sram_max_dly = 0.0, sram_sum_dly = 0.0;
  integer sram_edges = 0;
  realtime sram_clk_edge = 0.0, d_sram;
  always @(posedge user_project.{u_be_sram_path}.A_CLK) sram_clk_edge = $realtime;
  always @(user_project.{u_be_sram_path}.A_DOUT) begin
    if (measuring && (^user_project.{u_be_sram_path}.A_DOUT !== 1'bx)) begin
      d_sram = $realtime - sram_clk_edge;
      if (d_sram > 0.01 && d_sram < PERIOD) begin
        if (d_sram < sram_min_dly) sram_min_dly = d_sram;
        if (d_sram > sram_max_dly) sram_max_dly = d_sram;
        sram_sum_dly = sram_sum_dly + d_sram;
        sram_edges = sram_edges + 1;
      end
    end
  end
"""
    else:
        sram_probe = """
  realtime sram_min_dly = 0.0, sram_max_dly = 0.0, sram_sum_dly = 0.0;
  integer sram_edges = 0;
"""

    sdf_call = (
        '    $sdf_annotate(`SDF_PATH, user_project);\n    $display("SDF_ANNOTATED_OK");'
        if (is_gl and use_sdf)
        else ('    $display("GL_FUNC_NO_SDF");' if is_gl else '    $display("RTL_NO_SDF");')
    )

    exp_pos, exp_neg = GROUP_EXPECTED_COUNTS[group]
    exp_tot = exp_pos + exp_neg

    if group == "G1_uart_spi":
        uart_1p5m = P.build_uart(baud=1_500_000, tx_pin=0, rx_pin=0)
        uart_3m = compile_protocol(UART_MIN_PERIOD_BPROTO, filename="uart_min_period_3m_gl.bproto")
        spi_m0 = P.build_spi(mode=0, bits=8, clk_div=1, mosi_pin=0, sclk_pin=1, miso_pin=0, cs_pin=3)
        spi_m3 = P.build_spi(mode=3, bits=8, clk_div=1, mosi_pin=0, sclk_pin=1, miso_pin=0, cs_pin=3)
        body = f"""
    // F1A: UART Standard 1.5 Mbps + External Wire Framing Check
{_fmt_writes_verilog(_emit_bundle_writes(uart_1p5m))}
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h0055);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00A3);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0003);
    monitor_uart_byte(40, uw0, uf0);
    monitor_uart_byte(40, uw1, uf1);
    repeat (120) @(posedge clk);
    spi_read16(16'h{D.thr_csr(1, D.T_RXDATA):04x}, u0);
    spi_read16(16'h{D.thr_csr(1, D.T_RXDATA):04x}, u1);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((u0 === 16'h0055) && (u1 === 16'h00A3) && (uw0 === 8'h55) && (uw1 === 8'hA3) && uf0 && uf1)
      pos_pass = pos_pass + 1;
    $display("TEST F1A_UART_STD_1P5M pass=%0d rx=[0x%02x,0x%02x] wire=[0x%02x,0x%02x] frm=[%0d,%0d]",
      ((u0 === 16'h0055) && (u1 === 16'h00A3) && (uw0 === 8'h55) && (uw1 === 8'hA3) && uf0 && uf1),
      u0[7:0], u1[7:0], uw0, uw1, uf0, uf1);

    // N1 (NEGATIVE CONTROL - BAD PAYLOAD): Corrupt bit 4 of 0x55 on UART wire
    spi_write16(16'h{D.thr_csr(0, D.T_CTRL):04x}, 16'h0018);
    spi_write16(16'h{D.thr_csr(1, D.T_CTRL):04x}, 16'h0018);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h0055);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0003);
    w_cnt = 0;
    while ((uio_in[0] === 1'b1) && (w_cnt < 400)) begin @(posedge clk); w_cnt = w_cnt + 1; end
    repeat (5 * 40) @(posedge clk);
    @(negedge clk); uio_ext_low = 8'h01;
    repeat (40) @(posedge clk);
    @(negedge clk); uio_ext_low = 8'h00;
    repeat (250) @(posedge clk);
    spi_read16(16'h{D.thr_csr(1, D.T_RXDATA):04x}, uneg);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((uneg !== 16'h0055) && (uneg === 16'h0045))
      neg_pass = neg_pass + 1;
    $display("TEST N1_NEG_BAD_PAYLOAD pass=%0d exp=0x55 got=0x%02x",
      ((uneg !== 16'h0055) && (uneg === 16'h0045)), uneg[7:0]);

    // N2 (NEGATIVE CONTROL - BAD FRAMING): Pull UART STOP bit LOW on external wire
    spi_write16(16'h{D.thr_csr(0, D.T_CTRL):04x}, 16'h0018);
    spi_write16(16'h{D.thr_csr(1, D.T_CTRL):04x}, 16'h0018);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00A3);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0003);
    fork
      monitor_uart_byte(40, uwn, ufn);
      begin
        w_cnt = 0;
        while ((uio_in[0] === 1'b1) && (w_cnt < 400)) begin @(posedge clk); w_cnt = w_cnt + 1; end
        repeat (9 * 40 + 4) @(posedge clk);
        @(negedge clk); uio_ext_low = 8'h01;
        repeat (32) @(posedge clk);
        @(negedge clk); uio_ext_low = 8'h00;
      end
    join
    repeat (100) @(posedge clk);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((uwn === 8'hA3) && (ufn == 0))
      neg_pass = neg_pass + 1;
    $display("TEST N2_NEG_BAD_FRAMING pass=%0d wire=0x%02x frm_ok=%0d",
      ((uwn === 8'hA3) && (ufn == 0)), uwn, ufn);

    // F1B: UART Min-Period 3.0 Mbps (20 clks/bit) + External Wire Framing Check
{_fmt_writes_verilog(_emit_bundle_writes(uart_3m))}
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00C9);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h0036);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0003);
    monitor_uart_byte(20, uw2, uf2);
    monitor_uart_byte(20, uw3, uf3);
    repeat (100) @(posedge clk);
    spi_read16(16'h{D.thr_csr(1, D.T_RXDATA):04x}, u2);
    spi_read16(16'h{D.thr_csr(1, D.T_RXDATA):04x}, u3);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((u2 === 16'h00C9) && (u3 === 16'h0036) && (uw2 === 8'hC9) && (uw3 === 8'h36) && uf2 && uf3)
      pos_pass = pos_pass + 1;
    $display("TEST F1B_UART_MIN_PERIOD_3M pass=%0d rx=[0x%02x,0x%02x] wire=[0x%02x,0x%02x] frm=[%0d,%0d]",
      ((u2 === 16'h00C9) && (u3 === 16'h0036) && (uw2 === 8'hC9) && (uw3 === 8'h36) && uf2 && uf3),
      u2[7:0], u3[7:0], uw2, uw3, uf2, uf3);

    // F2A: SPI Mode 0 (CPOL=0, CPHA=0) + External Wire Idle/Edge Check
{_fmt_writes_verilog(_emit_bundle_writes(spi_m0))}
    repeat (4) @(posedge clk);
    spi_m0_idle = uio_in[1];
    spi_sclk_rises = 0; spi_prev_sclk = uio_in[1]; spi_mon_en = 1;
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00DE);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00AD);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0001);
    repeat (360) @(posedge clk);
    spi_mon_en = 0;
    spi_read16(16'h{D.thr_csr(0, D.T_RXDATA):04x}, s0);
    spi_read16(16'h{D.thr_csr(0, D.T_RXDATA):04x}, s1);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((s0 === 16'h00DE) && (s1 === 16'h00AD) && (spi_m0_idle == 0) && (spi_sclk_rises == 16))
      pos_pass = pos_pass + 1;
    $display("TEST F2A_SPI_MODE0 pass=%0d rx=[0x%02x,0x%02x] idle_sclk=%0d edges=%0d",
      ((s0 === 16'h00DE) && (s1 === 16'h00AD) && (spi_m0_idle == 0) && (spi_sclk_rises == 16)),
      s0[7:0], s1[7:0], spi_m0_idle, spi_sclk_rises);

    // F2B: SPI Mode 3 (CPOL=1, CPHA=1) + N3 (Bad Phase Negative Control)
{_fmt_writes_verilog(_emit_bundle_writes(spi_m3))}
    repeat (4) @(posedge clk);
    spi_m3_idle = uio_in[1];
    spi_sclk_rises = 0; spi_prev_sclk = uio_in[1]; spi_mon_en = 1;
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h005A);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00C3);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0001);
    repeat (360) @(posedge clk);
    spi_mon_en = 0;
    spi_read16(16'h{D.thr_csr(0, D.T_RXDATA):04x}, s2);
    spi_read16(16'h{D.thr_csr(0, D.T_RXDATA):04x}, s3);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((s2 === 16'h005A) && (s3 === 16'h00C3) && (spi_m3_idle == 1) && (spi_sclk_rises == 16))
      pos_pass = pos_pass + 1;
    $display("TEST F2B_SPI_MODE3 pass=%0d rx=[0x%02x,0x%02x] idle_sclk=%0d edges=%0d",
      ((s2 === 16'h005A) && (s3 === 16'h00C3) && (spi_m3_idle == 1) && (spi_sclk_rises == 16)),
      s2[7:0], s3[7:0], spi_m3_idle, spi_sclk_rises);
    if (spi_m3_idle !== 0)
      neg_pass = neg_pass + 1;
    $display("TEST N3_NEG_BAD_PHASE pass=%0d mode0_expected_idle=0 observed_mode3_idle=%0d",
      (spi_m3_idle !== 0), spi_m3_idle);
"""
    elif group == "G2_i2c_pwm":
        i2c_full = P.build_i2c_full(div=9, sda_pin=0, scl_pin=1, arm_pin=2, target_addr=0x50)
        i2c_rs = compile_protocol(I2C_RESTART_BPROTO, filename="i2c_restart_gl.bproto")
        pwm_proto = compile_protocol(PWM_PULSE_BPROTO, filename="pwm_pulse_gl.bproto")
        body = f"""
    // F3A: Full I2C Open-Drain Controller + Target + BE + TCAM ACK + Pin-CLC STOP
{_fmt_writes_verilog(_emit_bundle_writes(i2c_full))}
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00A0);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00A5);
    od_violations = 0; od_mon_en = 1;
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0103);
    repeat (3400) @(posedge clk);
    od_mon_en = 0;
    spi_read16(16'h{D.csr_addr(D.MB_DATA):04x}, i2c_be0);
    spi_read16(16'h{D.csr_addr(D.MB_DATA):04x}, i2c_be1);
    spi_read16(16'h{D.csr_addr(D.TCAM_STAT):04x}, i2c_tcam);
    spi_read16(16'h{D.csr_addr(D.CLC_STAT):04x}, i2c_clc);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((od_violations == 0) && (i2c_be0 === 16'h00A0) && (i2c_be1 === 16'h00A5) &&
        ((i2c_tcam & 16'h0001) !== 16'h0000))
      pos_pass = pos_pass + 1;
    $display("TEST F3A_I2C_OD_FULL pass=%0d od_vio=%0d rx=[0x%02x,0x%02x] tcam=0x%04x clc=0x%04x",
      ((od_violations == 0) && (i2c_be0 === 16'h00A0) && (i2c_be1 === 16'h00A5) && ((i2c_tcam & 16'h0001) !== 16'h0000)),
      od_violations, i2c_be0[7:0], i2c_be1[7:0], i2c_tcam, i2c_clc);

    // F3B: I2C Open-Drain Repeated-START (.bproto) + External Wire Monitor
{_fmt_writes_verilog(_emit_bundle_writes(i2c_rs))}
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00A0);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h0055);
    od_violations = 0; od_mon_en = 1;
    i2c_prev_sda = 1; i2c_prev_scl = 1; i2c_start_cnt = 0; i2c_stop_cnt = 0;
    i2c_bit_cnt = 0; i2c_bytes_dec = 0; i2c_b0 = 8'h00; i2c_b1 = 8'h00;
    i2c_rs_mon_en = 1;
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0001);
    repeat (2200) @(posedge clk);
    i2c_rs_mon_en = 0; od_mon_en = 0;
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((od_violations == 0) && (i2c_start_cnt == 2) && (i2c_stop_cnt == 1) &&
        (i2c_bytes_dec == 2) && (i2c_b0 === 8'hA0) && (i2c_b1 === 8'h55))
      pos_pass = pos_pass + 1;
    $display("TEST F3B_I2C_REPEATED_START pass=%0d od_vio=%0d starts=%0d stops=%0d wire=[0x%02x,0x%02x]",
      ((od_violations == 0) && (i2c_start_cnt == 2) && (i2c_stop_cnt == 1) && (i2c_bytes_dec == 2) && (i2c_b0 === 8'hA0) && (i2c_b1 === 8'h55)),
      od_violations, i2c_start_cnt, i2c_stop_cnt, i2c_b0, i2c_b1);

    // F5: PWM / Pulse-Width Timing (.bproto) + External Cycle-Exact Pulse Decoder
{_fmt_writes_verilog(_emit_bundle_writes(pwm_proto))}
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00A5);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0001);
    pwm_dec = 8'h00; pwm_ok = 1;
    for (pwm_bi = 0; pwm_bi < 8; pwm_bi = pwm_bi + 1) begin
      pwm_w = 0;
      while ((uio_in[0] === 1'b0) && (pwm_w < 200)) begin @(posedge clk); pwm_w = pwm_w + 1; end
      if (pwm_w >= 200) pwm_ok = 0;
      pwm_hi = 0;
      while ((uio_in[0] === 1'b1) && (pwm_hi < 100)) begin @(posedge clk); pwm_hi = pwm_hi + 1; end
      if ((pwm_hi >= 15) && (pwm_hi <= 21)) pwm_dec[pwm_bi] = 1'b0;
      else if ((pwm_hi >= 33) && (pwm_hi <= 39)) pwm_dec[pwm_bi] = 1'b1;
      else pwm_ok = 0;
    end
    repeat (60) @(posedge clk);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if (pwm_ok && (pwm_dec === 8'hA5))
      pos_pass = pos_pass + 1;
    $display("TEST F5_PWM_PULSE_TIMING pass=%0d dec=0x%02x pwm_ok=%0d", (pwm_ok && (pwm_dec === 8'hA5)), pwm_dec, pwm_ok);
"""
    else:
        eth_fd = P.build_10baset_full_duplex(tdp_pin=0, tdn_pin=1, rdp_pin=0, rdn_pin=1)
        dma_tcam_writes = _build_dma_tcam_writes()
        body = f"""
    // F4: 10 Mbps Differential Manchester + Dual Live CRC-32 + External Diff Monitor
{_fmt_writes_verilog(_emit_bundle_writes(eth_fd))}
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h5555);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'hD555);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'hA53C);
    diff_cm_viols = 0; diff_oe_viols = 0; diff_active_cycs = 0; diff_mon_en = 1;
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0003);
    repeat (420) @(posedge clk);
    diff_mon_en = 0;
    spi_read16(16'h{D.thr_csr(1, D.T_RXDATA):04x}, e0);
    spi_read16(16'h{D.thr_csr(1, D.T_RXDATA):04x}, e1);
    spi_read16(16'h{D.thr_csr(1, D.T_RXDATA):04x}, e2);
    spi_read16(16'h{D.csr_addr(D.CRC0_BASE + 5):04x}, crc0_lo);
    spi_read16(16'h{D.csr_addr(D.CRC0_BASE + 6):04x}, crc0_hi);
    spi_read16(16'h{D.csr_addr(D.CRC1_BASE + 5):04x}, crc1_lo);
    spi_read16(16'h{D.csr_addr(D.CRC1_BASE + 6):04x}, crc1_hi);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((e0 === 16'h5555) && (e1 === 16'hD555) && (e2 === 16'hA53C) &&
        (crc0_lo === crc1_lo) && (crc0_hi === crc1_hi) && (crc0_lo !== 16'hFFFF) &&
        (diff_cm_viols == 0) && (diff_oe_viols == 0) && (diff_active_cycs > 200))
      pos_pass = pos_pass + 1;
    $display("TEST F4_MANCHESTER_DIFF pass=%0d rx=[0x%04x,0x%04x,0x%04x] crc0=0x%04x%04x crc1=0x%04x%04x cm_vio=%0d oe_vio=%0d act=%0d",
      ((e0 === 16'h5555) && (e1 === 16'hD555) && (e2 === 16'hA53C) && (crc0_lo === crc1_lo) && (crc0_hi === crc1_hi) && (crc0_lo !== 16'hFFFF) && (diff_cm_viols == 0) && (diff_oe_viols == 0) && (diff_active_cycs > 200)),
      e0, e1, e2, crc0_hi, crc0_lo, crc1_hi, crc1_lo, diff_cm_viols, diff_oe_viols, diff_active_cycs);

    // N4 (NEGATIVE CONTROL - CORRUPTED INPUT): Inject illegal (0,0) common-mode fault mid-frame
    spi_write16(16'h{D.thr_csr(0, D.T_CTRL):04x}, 16'h0018);
    spi_write16(16'h{D.thr_csr(1, D.T_CTRL):04x}, 16'h0018);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h5555);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'hA53C);
    diff_cm_viols = 0; diff_oe_viols = 0; diff_active_cycs = 0; diff_mon_en = 1;
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0003);
    w_cnt = 0;
    while ((uio_oe[1:0] !== 2'b11) && (w_cnt < 200)) begin @(posedge clk); w_cnt = w_cnt + 1; end
    repeat (60) @(posedge clk);
    @(negedge clk); uio_ext_low = 8'h03;
    repeat (12) @(posedge clk);
    @(negedge clk); uio_ext_low = 8'h00;
    repeat (250) @(posedge clk);
    diff_mon_en = 0;
    spi_read16(16'h{D.csr_addr(D.CRC0_BASE + 5):04x}, ncrc0_lo);
    spi_read16(16'h{D.csr_addr(D.CRC1_BASE + 5):04x}, ncrc1_lo);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((diff_cm_viols >= 10) && (ncrc0_lo !== ncrc1_lo))
      neg_pass = neg_pass + 1;
    $display("TEST N4_NEG_CORRUPTED_INPUT pass=%0d cm_vio=%0d crc0_lo=0x%04x crc1_lo=0x%04x",
      ((diff_cm_viols >= 10) && (ncrc0_lo !== ncrc1_lo)), diff_cm_viols, ncrc0_lo, ncrc1_lo);

    // F6 + F7: Ext2 Dual-Channel DMA Burst + Hot DMA Restart + TCAM 1-Cycle Kill
    uio_ext_oe  = 8'h08;
    uio_ext_val = 8'h08;
{_fmt_writes_verilog(dma_tcam_writes)}
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h000D);
    repeat (20) @(posedge clk);
    @(negedge clk); uio_ext_val = 8'h00;
    kill_cyc = -1;
    for (k = 0; k < 10; k = k + 1) begin
      @(posedge clk);
      #(PERIOD * 0.75);
      if ((uio_oe[0] === 1'b0) && (kill_cyc == -1))
        kill_cyc = k;
    end
    repeat (520) @(posedge clk);
    uio_ext_oe = 8'h00; uio_ext_val = 8'h00;
    spi_read16(16'h{D.BE_SRAM_BASE + 0x070:04x}, d0);
    spi_read16(16'h{D.BE_SRAM_BASE + 0x071:04x}, d1);
    spi_read16(16'h{D.csr_addr(D.TCAM_STAT):04x}, tcam_st);
    spi_read16(16'h{D.thr_csr(0, D.T_CTRL):04x}, t0_ctrl);

    // Hot DMA restart without reset
    spi_write16(16'h{D.csr_addr(D.EXT2_DMA_CTRL):04x}, 16'h0000);
    spi_write16(16'h{D.csr_addr(D.EXT2_DMA1_CTRL):04x}, 16'h0000);
    spi_write16(16'h{D.csr_addr(D.EXT2_DMA_BASE):04x}, 16'h0064);
    spi_write16(16'h{D.csr_addr(D.EXT2_DMA_LEN):04x}, 16'h0002);
    spi_write16(16'h{D.csr_addr(D.EXT2_DMA1_BASE):04x}, 16'h0074);
    spi_write16(16'h{D.csr_addr(D.EXT2_DMA1_LEN):04x}, 16'h0002);
    spi_write16(16'h{D.csr_addr(D.EXT2_DMA_CTRL):04x}, 16'h0011);
    spi_write16(16'h{D.csr_addr(D.EXT2_DMA1_CTRL):04x}, 16'h001D);
    repeat (520) @(posedge clk);
    spi_read16(16'h{D.BE_SRAM_BASE + 0x074:04x}, d2);
    spi_read16(16'h{D.BE_SRAM_BASE + 0x075:04x}, d3);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((d0 === 16'h1234) && (d1 === 16'hABCD) && (d2 === 16'hCAFE) && (d3 === 16'h55AA))
      pos_pass = pos_pass + 1;
    $display("TEST F6_DMA_BURST_RESTART pass=%0d b1=[0x%04x,0x%04x] b2=[0x%04x,0x%04x]",
      ((d0 === 16'h1234) && (d1 === 16'hABCD) && (d2 === 16'hCAFE) && (d3 === 16'h55AA)), d0, d1, d2, d3);
    if ((kill_cyc == 2) && ((tcam_st & 16'h0002) !== 16'h0000) && ((t0_ctrl & 16'h0083) === 16'h0082))
      pos_pass = pos_pass + 1;
    $display("TEST F7_TCAM_REFLEX_KILL pass=%0d kill_cyc=%0d tcam=0x%04x t0ctrl=0x%04x",
      ((kill_cyc == 2) && ((tcam_st & 16'h0002) !== 16'h0000) && ((t0_ctrl & 16'h0083) === 16'h0082)),
      kill_cyc, tcam_st, t0_ctrl);
"""

    tb_v = f"""`timescale 1ns/1ps
module tb_gl_sdf_family_matrix;
  parameter real PERIOD = 16.667;

  reg        clk = 1'b0;
  reg        rst_n = 1'b0;
  reg        ena = 1'b1;
  reg  [7:0] ui_in = 8'h40;
  reg  [7:0] uio_ext_low = 8'h00;
  reg  [7:0] uio_ext_oe  = 8'h00;
  reg  [7:0] uio_ext_val = 8'h00;

  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] chip_drv = (uio_oe & uio_out) | ~uio_oe;
  wire [7:0] ext_drv  = (uio_ext_oe & uio_ext_val) | (~uio_ext_oe & ~uio_ext_low);
  wire [7:0] uio_in   = chip_drv & ext_drv;

  tt_um_lucasew0_braavos_v02 user_project (
    .ui_in  (ui_in),
    .uo_out (uo_out),
    .uio_in (uio_in),
    .uio_out(uio_out),
    .uio_oe (uio_oe),
    .ena    (ena),
    .clk    (clk),
    .rst_n  (rst_n)
  );

  always #(PERIOD/2.0) clk = ~clk;

  integer rst_settle = 0, cycles_checked = 0, x_leak_cycles = 0, measuring = 0;
  integer od_mon_en = 0, od_violations = 0;
  integer spi_mon_en = 0, spi_sclk_rises = 0, spi_prev_sclk = 0;
  integer diff_mon_en = 0, diff_cm_viols = 0, diff_oe_viols = 0, diff_active_cycs = 0;
  integer i2c_rs_mon_en = 0, i2c_prev_sda = 1, i2c_prev_scl = 1;
  integer i2c_start_cnt = 0, i2c_stop_cnt = 0, i2c_bit_cnt = 0, i2c_bytes_dec = 0;
  reg [7:0] i2c_cur_byte = 8'h00, i2c_b0 = 8'h00, i2c_b1 = 8'h00;

  always @(posedge clk) begin
    if (!rst_n) begin
      rst_settle <= 0;
    end else if (rst_settle < 8) begin
      rst_settle <= rst_settle + 1;
    end else begin
      cycles_checked <= cycles_checked + 1;
      if (((^uo_out) === 1'bx) || ((^uio_out) === 1'bx) || ((^uio_oe) === 1'bx)) begin
        if (x_leak_cycles < 8)
          $display("XLEAK cyc=%0d uo=%b uio_out=%b uio_oe=%b", cycles_checked, uo_out, uio_out, uio_oe);
        x_leak_cycles <= x_leak_cycles + 1;
      end
      if (od_mon_en && (((uio_oe & uio_out) & 8'h03) !== 8'h00))
        od_violations <= od_violations + 1;
      if (spi_mon_en) begin
        if (!uio_in[3] && !spi_prev_sclk && uio_in[1])
          spi_sclk_rises <= spi_sclk_rises + 1;
        spi_prev_sclk <= uio_in[1];
      end
      if (diff_mon_en) begin
        if (uio_oe[0] !== uio_oe[1])
          diff_oe_viols <= diff_oe_viols + 1;
        if (uio_oe[0] && uio_oe[1]) begin
          diff_active_cycs <= diff_active_cycs + 1;
          if (uio_in[0] === uio_in[1])
            diff_cm_viols <= diff_cm_viols + 1;
        end
      end
      if (i2c_rs_mon_en) begin
        if (uio_in[1] && i2c_prev_scl && i2c_prev_sda && !uio_in[0]) begin
          i2c_start_cnt <= i2c_start_cnt + 1;
          i2c_bit_cnt <= 0;
        end
        if (uio_in[1] && i2c_prev_scl && !i2c_prev_sda && uio_in[0])
          i2c_stop_cnt <= i2c_stop_cnt + 1;
        if (!i2c_prev_scl && uio_in[1]) begin
          if (i2c_bit_cnt < 8) begin
            i2c_cur_byte <= {{i2c_cur_byte[6:0], uio_in[0]}};
            if (i2c_bit_cnt == 7) begin
              if (i2c_bytes_dec == 0) i2c_b0 <= {{i2c_cur_byte[6:0], uio_in[0]}};
              else if (i2c_bytes_dec == 1) i2c_b1 <= {{i2c_cur_byte[6:0], uio_in[0]}};
              i2c_bytes_dec <= i2c_bytes_dec + 1;
            end
          end
          i2c_bit_cnt <= i2c_bit_cnt + 1;
        end
        i2c_prev_sda <= uio_in[0];
        i2c_prev_scl <= uio_in[1];
      end
    end
  end

  realtime last_clk_edge = 0.0, d_miso, d_uio;
  realtime miso_min_dly = 1e9, miso_max_dly = 0.0, miso_sum_dly = 0.0;
  integer  miso_edges = 0;
  realtime uio_min_dly = 1e9, uio_max_dly = 0.0, uio_sum_dly = 0.0;
  integer  uio_edges = 0;

  always @(posedge clk) last_clk_edge = $realtime;

  always @(uo_out[7]) begin
    if (measuring && (uo_out[7] === 1'b0 || uo_out[7] === 1'b1)) begin
      d_miso = $realtime - last_clk_edge;
      if (d_miso > 0.005 && d_miso < PERIOD) begin
        if (d_miso < miso_min_dly) miso_min_dly = d_miso;
        if (d_miso > miso_max_dly) miso_max_dly = d_miso;
        miso_sum_dly = miso_sum_dly + d_miso;
        miso_edges = miso_edges + 1;
      end
    end
  end

  always @(uio_out or uio_oe) begin
    if (measuring && ((^uio_out) !== 1'bx) && ((^uio_oe) !== 1'bx)) begin
      d_uio = $realtime - last_clk_edge;
      if (d_uio > 0.005 && d_uio < PERIOD) begin
        if (d_uio < uio_min_dly) uio_min_dly = d_uio;
        if (d_uio > uio_max_dly) uio_max_dly = d_uio;
        uio_sum_dly = uio_sum_dly + d_uio;
        uio_edges = uio_edges + 1;
      end
    end
  end
{sram_probe}
  task spi_write_byte(input [7:0] tx);
    integer b;
    begin
      for (b = 7; b >= 0; b = b - 1) begin
        ui_in[5] = tx[b];
        repeat (2) @(negedge clk);
        ui_in[7] = 1'b1;
        repeat (2) @(negedge clk);
        ui_in[7] = 1'b0;
      end
    end
  endtask

  task spi_byte(input [7:0] tx, output [7:0] rx);
    integer b;
    begin
      rx = 8'h00;
      for (b = 7; b >= 0; b = b - 1) begin
        ui_in[5] = tx[b];
        repeat (3) @(negedge clk);
        rx = {{rx[6:0], uo_out[7]}};
        ui_in[7] = 1'b1;
        repeat (3) @(negedge clk);
        ui_in[7] = 1'b0;
      end
    end
  endtask

  task spi_write16(input [15:0] addr, input [15:0] val);
    begin
      ui_in[6] = 1'b0;
      repeat (2) @(negedge clk);
      spi_write_byte(8'h02);
      spi_write_byte(addr[15:8]);
      spi_write_byte(addr[7:0]);
      spi_write_byte(val[15:8]);
      spi_write_byte(val[7:0]);
      repeat (2) @(negedge clk);
      ui_in[6] = 1'b1;
      repeat (2) @(negedge clk);
    end
  endtask

  task spi_burst_begin(input [15:0] addr);
    begin
      ui_in[6] = 1'b0;
      repeat (2) @(negedge clk);
      spi_write_byte(8'h02);
      spi_write_byte(addr[15:8]);
      spi_write_byte(addr[7:0]);
    end
  endtask

  task spi_burst_word(input [15:0] val);
    begin
      spi_write_byte(val[15:8]);
      spi_write_byte(val[7:0]);
    end
  endtask

  task spi_burst_end;
    begin
      repeat (2) @(negedge clk);
      ui_in[6] = 1'b1;
      repeat (2) @(negedge clk);
    end
  endtask

  task spi_read16(input [15:0] addr, output [15:0] val);
    reg [7:0] dmy, hi, lo;
    begin
      ui_in[6] = 1'b0;
      repeat (3) @(negedge clk);
      spi_byte(8'h03, dmy);
      spi_byte(addr[15:8], dmy);
      spi_byte(addr[7:0], dmy);
      spi_byte(8'h00, dmy);
      spi_byte(8'h00, hi);
      spi_byte(8'h00, lo);
      repeat (3) @(negedge clk);
      ui_in[6] = 1'b1;
      repeat (3) @(negedge clk);
      val = {{hi, lo}};
    end
  endtask

  task monitor_uart_byte(input integer bit_clks, output [7:0] dec_byte, output integer frame_ok);
    integer w, bi;
    reg st_bit, sp_bit;
    begin
      dec_byte = 8'h00;
      frame_ok = 0;
      w = 0;
      while ((uio_in[0] === 1'b1) && (w < 600)) begin
        @(posedge clk);
        w = w + 1;
      end
      if (w < 600) begin
        repeat (bit_clks / 2) @(posedge clk);
        st_bit = uio_in[0];
        for (bi = 0; bi < 8; bi = bi + 1) begin
          repeat (bit_clks) @(posedge clk);
          dec_byte[bi] = uio_in[0];
        end
        repeat (bit_clks) @(posedge clk);
        sp_bit = uio_in[0];
        if ((st_bit === 1'b0) && (sp_bit === 1'b1))
          frame_ok = 1;
      end
    end
  endtask

{gen_randinit_task(42)}

  reg [15:0] u0, u1, u2, u3, uneg, s0, s1, s2, s3;
  reg [7:0]  uw0, uw1, uw2, uw3, uwn, pwm_dec;
  integer    uf0, uf1, uf2, uf3, ufn, spi_m0_idle, spi_m3_idle;
  reg [15:0] i2c_be0, i2c_be1, i2c_tcam, i2c_clc;
  reg [15:0] e0, e1, e2, crc0_lo, crc0_hi, crc1_lo, crc1_hi, ncrc0_lo, ncrc1_lo;
  reg [15:0] d0, d1, d2, d3, tcam_st, t0_ctrl;
  integer    pwm_ok, pwm_bi, pwm_hi, pwm_w, kill_cyc, k, w_cnt;
  integer    pos_pass, neg_pass;

  initial begin
{sdf_call}
    pos_pass = 0; neg_pass = 0;
    rst_n = 1'b0; ui_in = 8'h40;
    uio_ext_low = 8'h00; uio_ext_oe = 8'h00; uio_ext_val = 8'h00;
    randinit_seed42();
    repeat (10) @(posedge clk);
    @(negedge clk);
    rst_n = 1'b1;
    repeat (8) @(posedge clk);
    measuring = 1;
{body}
    $display("SUMMARY group={group} period_ns=%.3f pos_pass=%0d pos_total={exp_pos} neg_pass=%0d neg_total={exp_neg} pass_count=%0d total_tests={exp_tot} cycles_checked=%0d x_leak_cycles=%0d miso_edges=%0d miso_min_ns=%.3f miso_max_ns=%.3f miso_avg_ns=%.3f uio_edges=%0d uio_min_ns=%.3f uio_max_ns=%.3f uio_avg_ns=%.3f sram_edges=%0d sram_min_ns=%.3f sram_max_ns=%.3f sram_avg_ns=%.3f",
      PERIOD, pos_pass, neg_pass, (pos_pass + neg_pass), cycles_checked, x_leak_cycles,
      miso_edges, (miso_edges > 0 ? miso_min_dly : 0.0), (miso_edges > 0 ? miso_max_dly : 0.0), (miso_edges > 0 ? miso_sum_dly / miso_edges : 0.0),
      uio_edges, (uio_edges > 0 ? uio_min_dly : 0.0), (uio_edges > 0 ? uio_max_dly : 0.0), (uio_edges > 0 ? uio_sum_dly / uio_edges : 0.0),
      sram_edges, (sram_edges > 0 ? sram_min_dly : 0.0), (sram_edges > 0 ? sram_max_dly : 0.0), (sram_edges > 0 ? sram_sum_dly / sram_edges : 0.0)
    );
    $finish;
  end
endmodule
"""
    out_tb_path.write_text(tb_v, encoding="utf-8")


# =============================================================================
# Output Parser, Aggregation & Cached Runners
# =============================================================================
def _parse_sim_output(stdout: str, stderr: str) -> Dict[str, Any]:
    sdf_errors = [l for l in stdout.splitlines() if "SDF ERROR" in l]
    sdf_warnings = [l for l in stdout.splitlines() if "SDF WARNING" in l]
    sdf_annotated = any("SDF_ANNOTATED_OK" in l for l in stdout.splitlines())

    tests: Dict[str, Dict[str, Any]] = {}
    for line in stdout.splitlines():
        if line.startswith("TEST "):
            toks = line.split()
            tname = toks[1]
            kv = {}
            for t in toks[2:]:
                if "=" in t:
                    k, v = t.split("=", 1)
                    kv[k] = v
            tests[tname] = {"passed": kv.get("pass") == "1", "raw": kv}

    summary: Dict[str, Any] = {}
    for line in stdout.splitlines():
        if line.startswith("SUMMARY "):
            for t in line.split()[1:]:
                if "=" in t:
                    k, v = t.split("=", 1)
                    try:
                        summary[k] = float(v) if "." in v else int(v)
                    except ValueError:
                        summary[k] = v

    return {
        "sdf_annotated": sdf_annotated,
        "sdf_error_count": len(sdf_errors),
        "sdf_warning_count": len(sdf_warnings),
        "sdf_sample_messages": (sdf_errors + sdf_warnings)[:5],
        "tests": tests,
        "summary": summary,
        "stderr_head": stderr.strip()[:300],
    }


def _aggregate_groups(group_results: Dict[str, Dict[str, Any]]) -> Dict[str, Any]:
    """Merge G1, G2, G3 parsed results into a single unified 14-test stage/corner record."""
    tests: Dict[str, Dict[str, Any]] = {}
    pos_pass = neg_pass = pass_count = total_tests = cycles = x_leak = 0
    sdf_err = sdf_warn = 0
    sdf_ann_all = True
    compile_ok_all = True
    rc_ok_all = True
    sim_s_sum = 0.0

    def _wavg(edge_key: str, avg_key: str, min_key: str, max_key: str) -> Tuple[int, float, float, float]:
        tot_e = 0
        w_sum = 0.0
        g_min = 1e9
        g_max = 0.0
        for g in GROUPS:
            s = group_results[g].get("summary", {})
            e = int(s.get(edge_key, 0))
            if e > 0:
                tot_e += e
                w_sum += e * float(s.get(avg_key, 0.0))
                g_min = min(g_min, float(s.get(min_key, 1e9)))
                g_max = max(g_max, float(s.get(max_key, 0.0)))
        if tot_e == 0:
            return 0, 0.0, 0.0, 0.0
        return tot_e, round(g_min, 3), round(g_max, 3), round(w_sum / tot_e, 3)

    for g in GROUPS:
        r = group_results[g]
        tests.update(r.get("tests", {}))
        s = r.get("summary", {})
        pos_pass += int(s.get("pos_pass", 0))
        neg_pass += int(s.get("neg_pass", 0))
        pass_count += int(s.get("pass_count", 0))
        total_tests += int(s.get("total_tests", 0))
        cycles += int(s.get("cycles_checked", 0))
        x_leak += int(s.get("x_leak_cycles", 0))
        sdf_err += int(r.get("sdf_error_count", 0))
        sdf_warn += int(r.get("sdf_warning_count", 0))
        sdf_ann_all = sdf_ann_all and bool(r.get("sdf_annotated", False))
        compile_ok_all = compile_ok_all and bool(r.get("compile_ok", True))
        rc_ok_all = rc_ok_all and (r.get("returncode", 0) == 0)
        sim_s_sum += float(r.get("sim_s", 0.0))

    me, mmin, mmax, mavg = _wavg("miso_edges", "miso_avg_ns", "miso_min_ns", "miso_max_ns")
    ue, umin, umax, uavg = _wavg("uio_edges", "uio_avg_ns", "uio_min_ns", "uio_max_ns")
    se, smin, smax, savg = _wavg("sram_edges", "sram_avg_ns", "sram_min_ns", "sram_max_ns")

    return {
        "compile_ok": compile_ok_all,
        "returncode": 0 if rc_ok_all else 1,
        "sdf_annotated": sdf_ann_all,
        "sdf_error_count": sdf_err,
        "sdf_warning_count": sdf_warn,
        "sim_s_sum": round(sim_s_sum, 2),
        "tests": tests,
        "summary": {
            "pos_pass": pos_pass,
            "pos_total": 10,
            "neg_pass": neg_pass,
            "neg_total": 4,
            "pass_count": pass_count,
            "total_tests": total_tests,
            "cycles_checked": cycles,
            "x_leak_cycles": x_leak,
            "miso_edges": me, "miso_min_ns": mmin, "miso_max_ns": mmax, "miso_avg_ns": mavg,
            "uio_edges": ue, "uio_min_ns": umin, "uio_max_ns": umax, "uio_avg_ns": uavg,
            "sram_edges": se, "sram_min_ns": smin, "sram_max_ns": smax, "sram_avg_ns": savg,
        },
        "groups": {g: group_results[g].get("summary", {}) for g in GROUPS},
    }


def _run_rtl_group(group: str, work_dir: Path) -> Dict[str, Any]:
    tb_rtl = work_dir / f"tb_rtl_{group}.v"
    generate_group_tb(group, tb_rtl, flop_paths=[], u_be_sram_path=None, is_gl=False, use_sdf=False)
    src_dir = _REPO_ROOT / "src"
    sram_dir = _REPO_ROOT / "test/sram_model"
    rtl_files = [
        sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        src_dir / "braavos_v02_top.v",
        src_dir / "braavos_v02_barrel_core.v",
        src_dir / "braavos_v02_pin_fe.v",
        src_dir / "braavos_v02_la_fuzzer.v",
        src_dir / "braavos_v02_dpll.v",
        src_dir / "ext1_pin_glitch_filter.v",
        src_dir / "ext2_thread_xbar_dma.v",
        src_dir / "ext3_tcam_auto_fuzzer.v",
        src_dir / "braavos_pair.v",
        src_dir / "braavos_host_spi.v",
        src_dir / "braavos_byte_engine.v",
        src_dir / "braavos_crc.v",
        src_dir / "braavos_fifo.v",
        src_dir / "sram_bb.v",
        tb_rtl,
    ]
    vvp_out = work_dir / f"sim_rtl_{group}.vvp"
    ivl = shutil.which("iverilog") or "iverilog"
    vvp = shutil.which("vvp") or "vvp"
    t0 = time.monotonic()
    subprocess.run(
        [ivl, "-g2005", "-DFUNCTIONAL", "-DSIM", f"-I{src_dir}", "-o", str(vvp_out)] + [str(f) for f in rtl_files],
        check=True, capture_output=True, text=True,
    )
    t1 = time.monotonic()
    r = subprocess.run([vvp, str(vvp_out)], capture_output=True, text=True, check=True)
    parsed = _parse_sim_output(r.stdout, r.stderr)
    parsed["compile_ok"] = True
    parsed["returncode"] = 0
    parsed["compile_s"] = round(t1 - t0, 2)
    parsed["sim_s"] = round(time.monotonic() - t1, 2)
    return parsed


def _run_gl_func_group(
    group: str,
    ivl_bin: str,
    vvp_bin: str,
    ivl_lib: Optional[str],
    pdk_dir: Path,
    nl_bucketed: Path,
    flop_paths: List[str],
    work_dir: Path,
) -> Dict[str, Any]:
    tb_gl = work_dir / f"tb_gl_func_{group}.v"
    generate_group_tb(group, tb_gl, flop_paths=flop_paths, u_be_sram_path=None, is_gl=True, use_sdf=False)
    tb_hash = hashlib.sha256(tb_gl.read_bytes()).hexdigest()[:16]
    cache_path = work_dir / f"cache_gl_func_{group}.json"
    if cache_path.is_file():
        cached = json.loads(cache_path.read_text(encoding="utf-8"))
        if cached.get("tb_hash") == tb_hash and cached.get("returncode") == 0:
            return cached

    sram_dir = _REPO_ROOT / "test/sram_model"
    vvp_out = work_dir / f"sim_gl_func_{group}.vvp"
    cmd_c = [ivl_bin] + (["-B", ivl_lib] if ivl_lib else []) + [
        "-g2005", "-DSIM", "-DFUNCTIONAL", "-DGL_TEST",
        "-Ptb_gl_sdf_family_matrix.PERIOD=16.667",
        "-o", str(vvp_out),
        str(sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v"),
        str(sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v"),
        str(pdk_dir / "sg13cmos5l_udp.v"),
        str(pdk_dir / "sg13cmos5l_stdcell.v"),
        str(nl_bucketed),
        str(tb_gl),
    ]
    t0 = time.monotonic()
    rc_c = subprocess.run(cmd_c, capture_output=True, text=True)
    compile_s = round(time.monotonic() - t0, 2)
    if rc_c.returncode != 0:
        return {"compile_ok": False, "returncode": rc_c.returncode, "stderr": rc_c.stderr[-500:]}
    cmd_r = [vvp_bin] + (["-M", ivl_lib] if ivl_lib else []) + [str(vvp_out)]
    t1 = time.monotonic()
    rc_r = subprocess.run(cmd_r, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    sim_s = round(time.monotonic() - t1, 2)
    parsed = _parse_sim_output(rc_r.stdout, "")
    res = {"compile_ok": True, "compile_s": compile_s, "sim_s": sim_s, "returncode": rc_r.returncode, "tb_hash": tb_hash, **parsed}
    if rc_r.returncode == 0:
        cache_path.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    return res


def _run_sdf_group(
    corner: str,
    group: str,
    period_ns: float,
    ivl_bin: str,
    vvp_bin: str,
    ivl_lib: Optional[str],
    pdk_dir: Path,
    nl_bucketed: Path,
    sdf_path: Path,
    flop_paths: List[str],
    u_be_sram_path: Optional[str],
    work_dir: Path,
) -> Dict[str, Any]:
    tb_sdf = work_dir / f"tb_sdf_{group}.v"
    generate_group_tb(group, tb_sdf, flop_paths=flop_paths, u_be_sram_path=u_be_sram_path, is_gl=True, use_sdf=True)
    tb_hash = hashlib.sha256(tb_sdf.read_bytes()).hexdigest()[:16]
    cache_path = work_dir / f"cache_sdf_{corner}_{group}.json"
    if cache_path.is_file():
        cached = json.loads(cache_path.read_text(encoding="utf-8"))
        if cached.get("tb_hash") == tb_hash and cached.get("returncode") == 0:
            return cached

    tflag = CORNER_SPECS[corner]["tflag"]
    sram_dir = _REPO_ROOT / "test/sram_model"
    vvp_out = work_dir / f"sim_sdf_{corner}_{group}.vvp"
    cmd_c = [ivl_bin] + (["-B", ivl_lib] if ivl_lib else []) + [
        "-g2005", "-gspecify", "-ginterconnect", tflag,
        "-DSIM", "-DGL_TEST",
        f'-DSDF_PATH="{sdf_path}"',
        f"-Ptb_gl_sdf_family_matrix.PERIOD={period_ns:.3f}",
        "-o", str(vvp_out),
        str(sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v"),
        str(sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v"),
        str(pdk_dir / "sg13cmos5l_udp.v"),
        str(pdk_dir / "sg13cmos5l_stdcell.v"),
        str(nl_bucketed),
        str(tb_sdf),
    ]
    t0 = time.monotonic()
    rc_c = subprocess.run(cmd_c, capture_output=True, text=True)
    compile_s = round(time.monotonic() - t0, 2)
    if rc_c.returncode != 0:
        non_warn = [l for l in rc_c.stderr.splitlines() if "warning:" not in l]
        return {"corner": corner, "group": group, "compile_ok": False, "returncode": rc_c.returncode, "errors": non_warn[:10]}

    cmd_r = [vvp_bin] + (["-M", ivl_lib] if ivl_lib else []) + [str(vvp_out)]
    t1 = time.monotonic()
    rc_r = subprocess.run(cmd_r, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    sim_s = round(time.monotonic() - t1, 2)
    parsed = _parse_sim_output(rc_r.stdout, "")
    res = {
        "corner": corner,
        "group": group,
        "corner_name": CORNER_SPECS[corner]["subdir"],
        "tflag": tflag,
        "period_ns": period_ns,
        "compile_ok": True,
        "compile_s": compile_s,
        "sim_s": sim_s,
        "returncode": rc_r.returncode,
        "tb_hash": tb_hash,
        **parsed,
    }
    if rc_r.returncode == 0:
        cache_path.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    return res


def run_suite(
    snapshot: str = "frozen_5c15dbb",
    artifact_dir: Optional[str] = None,
    pdk_dir: Optional[str] = None,
    work_dir: Path = WORK_DIR,
    out_json: Optional[Path] = DEFAULT_OUT_JSON,
    rtl_only: bool = False,
    gl_func_only: bool = False,
    corners: Optional[Sequence[str]] = None,
    workers: int = 3,
) -> Tuple[bool, Dict[str, Any]]:
    t_start = time.monotonic()
    snap_work = work_dir / snapshot
    snap_work.mkdir(parents=True, exist_ok=True)

    # 1. RTL Golden Reference (3 balanced groups in parallel)
    rtl_groups: Dict[str, Dict[str, Any]] = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=3) as ex:
        futs = {ex.submit(_run_rtl_group, g, snap_work): g for g in GROUPS}
        for f in concurrent.futures.as_completed(futs):
            rtl_groups[futs[f]] = f.result()
    rtl_res = _aggregate_groups(rtl_groups)
    rtl_ok = (
        rtl_res["summary"]["pass_count"] == 14
        and rtl_res["summary"]["pos_pass"] == 10
        and rtl_res["summary"]["neg_pass"] == 4
        and rtl_res["summary"]["x_leak_cycles"] == 0
    )
    print(
        f"  [RTL]  pass={rtl_res['summary']['pass_count']}/14 "
        f"(pos={rtl_res['summary']['pos_pass']}/10 neg={rtl_res['summary']['neg_pass']}/4) | "
        f"x_leak={rtl_res['summary']['x_leak_cycles']} | cyc={rtl_res['summary']['cycles_checked']}",
        flush=True,
    )
    if rtl_only:
        rep = {"snapshot": snapshot, "rtl_golden": rtl_res, "all_pass": rtl_ok}
        if out_json:
            out_json.parent.mkdir(parents=True, exist_ok=True)
            out_json.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")
        return rtl_ok, rep

    # 2. Discover routed netlist, 3-corner SDFs, IHP PDK models, and iverilog 13
    snap_desc, default_dir = SNAPSHOT_CANDIDATES.get(snapshot, (snapshot, Path(artifact_dir or "/tmp/v034_sdf/gds_logs")))
    run_dir, found_pdk = discover_artifacts(artifact_dir or str(default_dir), pdk_dir)
    ivl_tuple = discover_iverilog13()
    if run_dir is None or found_pdk is None or ivl_tuple is None:
        return True, {
            "skipped": True,
            "snapshot": snapshot,
            "rtl_golden": rtl_res,
            "reason": "Missing routed GDS_logs, IHP PDK models, or iverilog >= 13.0",
        }

    ib, vb, lib = ivl_tuple
    metrics_path = run_dir / "final/metrics.json"
    metrics = json.loads(metrics_path.read_text(encoding="utf-8")) if metrics_path.is_file() else {}
    sta_ref = {
        c: {
            "fmax_mhz": round(metrics.get(f"timing__clock__fmax__corner:{spec['subdir']}", 0.0), 3),
            "setup_ws_ns": round(metrics.get(f"timing__setup__ws__corner:{spec['subdir']}", 0.0), 4),
            "hold_ws_ns": round(metrics.get(f"timing__hold__ws__corner:{spec['subdir']}", 0.0), 4),
        }
        for c, spec in CORNER_SPECS.items()
    }

    nl_orig = run_dir / "final/nl/tt_um_lucasew0_braavos_v02.nl.v"
    nl_bucketed = snap_work / "tt_um_lucasew0_braavos_v02.bucketed.nl.v"
    inst_to_bucket, top_inst_set, flop_paths, nl_stats = prepare_bucketed_netlist(
        nl_orig, nl_bucketed, bucket_size=200
    )
    sdf_paths: Dict[str, Path] = {}
    sdf_stats: Dict[str, Dict[str, Any]] = {}
    for cname, spec in CORNER_SPECS.items():
        subdir = spec["subdir"]
        sdf_in = run_dir / f"final/sdf/{subdir}/tt_um_lucasew0_braavos_v02__{subdir}.sdf"
        sdf_out = snap_work / f"{cname}.bucketed.sdf"
        sdf_stats[cname] = prepare_corner_sdf(sdf_in, sdf_out, inst_to_bucket, top_inst_set)
        sdf_paths[cname] = sdf_out

    u_be_sram_path = (
        f"{inst_to_bucket['u_be_sram']}.u_be_sram" if "u_be_sram" in inst_to_bucket else "u_be_sram"
    )

    # 3. Functional Routed Gate-Level (3 parallel groups)
    gl_groups: Dict[str, Dict[str, Any]] = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, min(workers, 3))) as ex:
        futs = {
            ex.submit(_run_gl_func_group, g, ib, vb, lib, found_pdk, nl_bucketed, flop_paths, snap_work): g
            for g in GROUPS
        }
        for f in concurrent.futures.as_completed(futs):
            g = futs[f]
            gl_groups[g] = f.result()
            gs = gl_groups[g].get("summary", {})
            print(
                f"  [GL :{g:<17s}] pass={gs.get('pass_count',0)}/{gs.get('total_tests',0)} | "
                f"x_leak={gs.get('x_leak_cycles',-1)} | cyc={gs.get('cycles_checked',0)} | sim={gl_groups[g].get('sim_s',0)}s",
                flush=True,
            )
    gl_func_res = _aggregate_groups(gl_groups)
    gl_func_ok = (
        gl_func_res["compile_ok"]
        and gl_func_res["returncode"] == 0
        and gl_func_res["summary"]["pass_count"] == 14
        and gl_func_res["summary"]["x_leak_cycles"] == 0
    )
    print(
        f"  [GL ]  TOTAL pass={gl_func_res['summary']['pass_count']}/14 "
        f"(pos={gl_func_res['summary']['pos_pass']}/10 neg={gl_func_res['summary']['neg_pass']}/4) | "
        f"x_leak={gl_func_res['summary']['x_leak_cycles']}",
        flush=True,
    )

    if gl_func_only:
        rep = {
            "snapshot": snapshot,
            "snapshot_description": snap_desc,
            "netlist_stats": nl_stats,
            "rtl_golden": rtl_res,
            "functional_gl": gl_func_res,
            "all_pass": bool(rtl_ok and gl_func_ok),
        }
        if out_json:
            out_json.parent.mkdir(parents=True, exist_ok=True)
            out_json.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")
        return bool(rtl_ok and gl_func_ok), rep

    # 4. Back-Annotated SDF (all 3 corners or requested subset, 3 groups in parallel per corner)
    active_corners = list(corners) if corners else ["slow", "typ", "fast"]
    sdf_results: Dict[str, Dict[str, Any]] = {}
    for c in active_corners:
        c_groups: Dict[str, Dict[str, Any]] = {}
        with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, min(workers, 3))) as ex:
            futs = {
                ex.submit(
                    _run_sdf_group, c, g, 16.667, ib, vb, lib, found_pdk,
                    nl_bucketed, sdf_paths[c], flop_paths, u_be_sram_path, snap_work,
                ): g
                for g in GROUPS
            }
            for f in concurrent.futures.as_completed(futs):
                g = futs[f]
                c_groups[g] = f.result()
                gs = c_groups[g].get("summary", {})
                print(
                    f"  [SDF:{c:4s}:{g:<17s}] pass={gs.get('pass_count',0)}/{gs.get('total_tests',0)} | "
                    f"x_leak={gs.get('x_leak_cycles',-1)} | sdf_err={c_groups[g].get('sdf_error_count',-1)} "
                    f"sdf_warn={c_groups[g].get('sdf_warning_count',-1)} | "
                    f"MISO={gs.get('miso_avg_ns',0):.3f}ns UIO={gs.get('uio_avg_ns',0):.3f}ns "
                    f"SRAM={gs.get('sram_avg_ns',0):.3f}ns | sim={c_groups[g].get('sim_s',0)}s",
                    flush=True,
                )
        agg = _aggregate_groups(c_groups)
        agg["corner"] = c
        agg["corner_name"] = CORNER_SPECS[c]["subdir"]
        agg["voltage_v"] = CORNER_SPECS[c]["voltage_v"]
        agg["temp_c"] = CORNER_SPECS[c]["temp_c"]
        agg["tflag"] = CORNER_SPECS[c]["tflag"]
        sdf_results[c] = agg
        s = agg["summary"]
        print(
            f"  [SDF:{c:4s}] TOTAL pass={s['pass_count']}/14 (pos={s['pos_pass']}/10 neg={s['neg_pass']}/4) | "
            f"x_leak={s['x_leak_cycles']} | sdf_err={agg['sdf_error_count']} sdf_warn={agg['sdf_warning_count']} | "
            f"MISO={s['miso_avg_ns']:.3f}ns UIO={s['uio_avg_ns']:.3f}ns SRAM={s['sram_avg_ns']:.3f}ns",
            flush=True,
        )

    sdf_all_ok = all(
        sdf_results[c]["compile_ok"]
        and sdf_results[c]["returncode"] == 0
        and sdf_results[c]["sdf_annotated"]
        and sdf_results[c]["sdf_error_count"] == 0
        and sdf_results[c]["sdf_warning_count"] == 0
        and sdf_results[c]["summary"]["pass_count"] == 14
        and sdf_results[c]["summary"]["pos_pass"] == 10
        and sdf_results[c]["summary"]["neg_pass"] == 4
        and sdf_results[c]["summary"]["x_leak_cycles"] == 0
        for c in active_corners
    )

    monotonic_checks: Dict[str, Any] = {"evaluated": False}
    monotonic_ok = True
    if all(c in sdf_results for c in ("slow", "typ", "fast")):
        def _d(corner: str, key: str) -> float:
            return float(sdf_results[corner]["summary"][key])

        m_miso = _d("slow", "miso_avg_ns") > _d("typ", "miso_avg_ns") > _d("fast", "miso_avg_ns") > 0.0
        m_uio = _d("slow", "uio_avg_ns") > _d("typ", "uio_avg_ns") > _d("fast", "uio_avg_ns") > 0.0
        m_sram = _d("slow", "sram_avg_ns") > _d("typ", "sram_avg_ns") > _d("fast", "sram_avg_ns") > 0.0
        monotonic_ok = m_miso and m_uio and m_sram
        monotonic_checks = {
            "evaluated": True,
            "miso_slow_gt_typ_gt_fast": m_miso,
            "uio_slow_gt_typ_gt_fast": m_uio,
            "sram_slow_gt_typ_gt_fast": m_sram,
            "all_strictly_monotonic": monotonic_ok,
            "miso_avg_ns": {c: _d(c, "miso_avg_ns") for c in ("slow", "typ", "fast")},
            "uio_avg_ns": {c: _d(c, "uio_avg_ns") for c in ("slow", "typ", "fast")},
            "sram_avg_ns": {c: _d(c, "sram_avg_ns") for c in ("slow", "typ", "fast")},
        }

    all_pass = bool(rtl_ok and gl_func_ok and sdf_all_ok and monotonic_ok)
    report = {
        "suite": "gl_sdf_family_matrix_v0312",
        "snapshot": snapshot,
        "snapshot_description": snap_desc,
        "artifact_dir": str(run_dir),
        "available_snapshots_on_disk": {
            k: {"description": desc, "present": (p / "runs/wokwi/final/nl/tt_um_lucasew0_braavos_v02.nl.v").is_file()}
            for k, (desc, p) in SNAPSHOT_CANDIDATES.items()
        },
        "target_clock_mhz": 60.0,
        "target_period_ns": 16.667,
        "positive_family_cases": POSITIVE_TESTS,
        "negative_control_cases": NEGATIVE_TESTS,
        "netlist_stats": nl_stats,
        "sdf_annotation_stats": sdf_stats,
        "sta_reference": sta_ref,
        "rtl_golden": rtl_res,
        "functional_gl": gl_func_res,
        "sdf_3corner": sdf_results,
        "monotonic_delay_checks": monotonic_checks,
        "verdict": {
            "rtl_golden_ok": rtl_ok,
            "functional_gl_ok": gl_func_ok,
            "sdf_corners_ok": sdf_all_ok,
            "monotonic_delays_ok": monotonic_ok,
            "all_pass": all_pass,
        },
        "wall_s": round(time.monotonic() - t_start, 2),
    }

    if out_json is not None:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return all_pass, report


def test_gl_sdf_family_matrix_v0312():
    """Pytest entrypoint verifying RTL + Functional GL + 3-corner SDF family matrix."""
    ok, rep = run_suite(snapshot="frozen_5c15dbb", out_json=DEFAULT_OUT_JSON)
    if rep.get("skipped"):
        import pytest
        pytest.skip(rep["reason"])
    assert ok, json.dumps(rep.get("verdict"), indent=2)


def main() -> int:
    ap = argparse.ArgumentParser(description="Expanded Routed GL & 3-Corner SDF Family Matrix")
    ap.add_argument("--snapshot", default="frozen_5c15dbb", choices=list(SNAPSHOT_CANDIDATES.keys()))
    ap.add_argument("--artifact-dir", default=None)
    ap.add_argument("--pdk-dir", default=None)
    ap.add_argument("--rtl-only", action="store_true")
    ap.add_argument("--gl-func-only", action="store_true")
    ap.add_argument("--corners", nargs="*", choices=["slow", "typ", "fast"], default=None)
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--out-json", type=Path, default=DEFAULT_OUT_JSON)
    args = ap.parse_args()

    print(f"=== Expanded Routed GL & 3-Corner SDF Family Matrix ({args.snapshot}) ===", flush=True)
    ok, rep = run_suite(
        snapshot=args.snapshot,
        artifact_dir=args.artifact_dir,
        pdk_dir=args.pdk_dir,
        out_json=args.out_json,
        rtl_only=args.rtl_only,
        gl_func_only=args.gl_func_only,
        corners=args.corners,
        workers=args.workers,
    )
    print(f"\nVERDICT: {'PASS' if ok else 'FAIL'} | JSON -> {args.out_json}", flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
