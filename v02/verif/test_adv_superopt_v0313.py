"""
BRAAVOS v0.3 / v0.4 Live Frozen-RTL Verification & Benchmark Suite for
Adversarial Instruction-Structure Superoptimizer + Joint Normalized-Wheel &
Hardware-Offload Synthesizer (`v02/compiler/adv_superopt.py`).

Runs entirely on unmodified frozen `tt_um_lucasew0_braavos_v02` RTL (`5c15dbb`)
with real behavioral IHP 512x16 SRAM macros via Host SPI (`iverilog` + `vvp`):

  1. Clean-Room VLIW Decoder vs Live RTL Cycle-Exactness Check:
     - Additive `div + dly` drain (never multiplied), `ex_dly_flush` on `d=1`/`d=2`,
       `ex_rpt_1inst_flush` on `d=1, div=0`, and 2-FF input synchronizer latency.
  2. 2 Mbaud 4-Way UART RX Boundary Witness (`wheel=[0,1,2,3]`, `T_DIV=0`, `P=30` clks):
     - Certifies guaranteed post-start displacement >= 12.0 clks (vs 6.0 clks uniform
       loop and 10.0 clks nominal), proved by BOTH Z3 UNSAT refutation AND live RTL
       picosecond waveform at +12.0 clks (PASS: reads 0x01) vs +12.25 / +12.125 clks
       (deliberate boundary failure witness: reads 0x00).
     - Also verifies 1.2 Mbaud UART TX (`P=50` clks) <= 2.0 clks absolute edge error
       on live RTL.
  3. 4-Port Simultaneous High-Jitter UART RX Stress (`[30, 50, 15, 40]` clks,
     35% & 45% UI jitter, 24 groups = 96 lanes per tier):
     - Compares `tuned_loop` vs `nominal_unrolled` vs `adversarial_unrolled` vs
       `joint_2dpll_wheel` (2x HW PI-DPLL + 6-slot `d=3` wheel) on live RTL.
  4. SPI Mode-0/1/2/3 Preselected Target RX at 5 clks/half-period (`6 MHz` SCK @ `60 MHz`):
     - Verifies 100% pass across all 4 wheel phases and 8 test bytes on live RTL
       (vs 8 clks/half-period unfused level-polled baseline, which fails at 5 clks).
  5. Joint Normalized-Wheel (`L=4..8`) + 2x-DPLL Offload + Adversarial Synthesis on
     the 40-Group (`160`-Lane) `fastTri` Mixed Benchmark (`ef7ad9...`):
     - Compares fixed `[0,1,2,3]` (no offload & superopt) against joint normalized-wheel
       catalog + 2x-DPLL offload + adversarial structure synthesis on live RTL.
  6. Dual-Hardware RTC Admission Gate (`hw_rev="v0.3"` and `hw_rev="v0.4"`):
     - Verifies clean admission, DMA+BE prefetch-throttle enforcement under `v0.4`,
       overloaded-FIFO rejection, and live RTL execution.
"""

from __future__ import annotations

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import copy
import hashlib
import json
import math
from pathlib import Path
import random
import re
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

_VERIF_DIR = Path(__file__).resolve().parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_RTL_DIR = _V02_DIR / "rtl"
_SW_DIR = _V02_DIR / "sw"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_REPO_ROOT), str(_SW_DIR), str(_VERIF_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    SuperoptConfig,
    compile_protocol,
)
from v02.compiler import adv_superopt as A  # noqa: E402
from v02.compiler import rtc_admission as rtc  # noqa: E402
import bench_fasttri_native_v0312 as FT  # noqa: E402

CLOCK_HZ = 60_000_000.0
CLK_NS = 1e9 / CLOCK_HZ  # 16.6666667 ns
CLK_PS = 16666           # Matches `always #8333 clk = ~clk;` (2 * 8333 = 16666 ps)
_DETERMINISTIC_SO_CFG = SuperoptConfig(time_budget_s=1e9)
_JOINT_MAX_TIME_MS = 10000.0


# =============================================================================
# Reusable Picosecond Live-RTL Testbench (Unmodified Frozen `5c15dbb` RTL)
# =============================================================================
_TB_RAW_VERILOG = r"""
`timescale 1ps/1ps
module tb_adv_superopt_v0313;
  reg clk = 1'b0;
  always #8333 clk = ~clk; // 16666 ps period (~60 MHz)

  reg        rst_n = 1'b0;
  reg        ena   = 1'b1;
  reg  [7:0] ui_spi = 8'h40; // [7]=SCK, [6]=CSN(idle 1), [5]=MOSI
  reg  [4:0] ui_ext = 5'h1F;
  wire [7:0] ui_in  = {ui_spi[7:5], ui_ext[4:0]};

  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  reg  [7:0] uio_ext_oe  = 8'h00;
  reg  [7:0] uio_ext_val = 8'hFF;

  wire [7:0] uio_in = (uio_oe & uio_out) | (~uio_oe & uio_ext_oe & uio_ext_val) | (~uio_oe & ~uio_ext_oe & 8'hFF);

  tt_um_lucasew0_braavos_v02 u_dut (
    .ui_in   (ui_in),
    .uo_out  (uo_out),
    .uio_in  (uio_in),
    .uio_out (uio_out),
    .uio_oe  (uio_oe),
    .ena     (ena),
    .clk     (clk),
    .rst_n   (rst_n)
  );

  task spi_byte_w;
    input [7:0] tx_b;
    integer k;
    begin
      for (k = 7; k >= 0; k = k - 1) begin
        ui_spi[5] = tx_b[k];
        repeat (2) @(posedge clk);
        ui_spi[7] = 1'b1;
        repeat (2) @(posedge clk);
        ui_spi[7] = 1'b0;
      end
    end
  endtask

  task spi_byte_r;
    input  [7:0] tx_b;
    output [7:0] rx_b;
    integer k;
    begin
      rx_b = 8'd0;
      for (k = 7; k >= 0; k = k - 1) begin
        ui_spi[5] = tx_b[k];
        repeat (4) @(posedge clk);
        rx_b = {rx_b[6:0], uo_out[7]};
        ui_spi[7] = 1'b1;
        repeat (4) @(posedge clk);
        ui_spi[7] = 1'b0;
      end
    end
  endtask

  task spi_write16;
    input [15:0] addr;
    input [15:0] data;
    begin
      ui_spi[6] = 1'b0;
      repeat (2) @(posedge clk);
      spi_byte_w(8'h02);
      spi_byte_w(addr[15:8]);
      spi_byte_w(addr[7:0]);
      spi_byte_w(data[15:8]);
      spi_byte_w(data[7:0]);
      repeat (2) @(posedge clk);
      ui_spi[6] = 1'b1;
      repeat (2) @(posedge clk);
    end
  endtask

  task spi_read16;
    input  [15:0] addr;
    output [15:0] data;
    reg [7:0] dmy, hi, lo;
    begin
      ui_spi[6] = 1'b0;
      repeat (4) @(posedge clk);
      spi_byte_r(8'h03, dmy);
      spi_byte_r(addr[15:8], dmy);
      spi_byte_r(addr[7:0], dmy);
      spi_byte_r(8'h00, dmy);
      spi_byte_r(8'h00, hi);
      spi_byte_r(8'h00, lo);
      repeat (4) @(posedge clk);
      ui_spi[6] = 1'b1;
      repeat (4) @(posedge clk);
      data = {hi, lo};
    end
  endtask

  reg [1023:0] init_path, wave_path, read_path, trace_path;
  integer run_clks;
  integer fd_i, fd_w, fd_r, fd_t;
  integer rc;
  reg [15:0] w_addr, w_data, r_data;
  reg [63:0] ev_ps, cur_ps, t_start_ps, clk_cnt;
  reg [7:0]  ev_ui, ev_uoe, ev_uval;
  reg        rec_en;
  reg [7:0]  prev_uout, prev_uoe;
  reg [5:0]  prev_oout;

  initial begin
    rec_en = 1'b0;
    clk_cnt = 0;
    if (!$value$plusargs("INIT_FILE=%s", init_path))   init_path  = "init.txt";
    if (!$value$plusargs("WAVE_FILE=%s", wave_path))   wave_path  = "wave.txt";
    if (!$value$plusargs("READ_FILE=%s", read_path))   read_path  = "read.txt";
    if (!$value$plusargs("TRACE_FILE=%s", trace_path)) trace_path = "trace.txt";
    if (!$value$plusargs("RUN_CLKS=%d", run_clks))     run_clks   = 800;

    // Pre-initialize waveform idle state BEFORE releasing reset
    fd_w = $fopen(wave_path, "r");
    if (fd_w != 0) begin
      rc = $fscanf(fd_w, "%d %h %h %h\n", ev_ps, ev_ui, ev_uoe, ev_uval);
      if (rc == 4 && ev_ps == 0) begin
        ui_ext      = ev_ui[4:0];
        uio_ext_oe  = ev_uoe;
        uio_ext_val = ev_uval;
      end
      $fclose(fd_w);
    end

    rst_n = 1'b0;
    repeat (12) @(posedge clk);
    rst_n = 1'b1;
    repeat (8) @(posedge clk);

    // Load program & CSRs over real Host SPI
    fd_i = $fopen(init_path, "r");
    if (fd_i != 0) begin
      while (!$feof(fd_i)) begin
        rc = $fscanf(fd_i, "%h %h\n", w_addr, w_data);
        if (rc == 2) begin
          spi_write16(w_addr, w_data);
        end
      end
      $fclose(fd_i);
    end

    // Wait 1 posedge after final SPI write (G_CTRL start) and capture epoch
    @(posedge clk);
    t_start_ps = $time;
    fd_t = $fopen(trace_path, "w");
    prev_uout = uio_out;
    prev_oout = uo_out[5:0];
    prev_uoe  = uio_oe;
    if (fd_t != 0) $fwrite(fd_t, "0 %02x %02x %02x\n", uio_out, uo_out[5:0], uio_oe);
    $display("EPOCH start_ps=%0d wheel_idx=%0d", t_start_ps, u_dut.u_core.wheel_idx);
    rec_en = 1'b1;

    // Replay picosecond external waveform
    fd_w = $fopen(wave_path, "r");
    cur_ps = 0;
    if (fd_w != 0) begin
      while (!$feof(fd_w)) begin
        rc = $fscanf(fd_w, "%d %h %h %h\n", ev_ps, ev_ui, ev_uoe, ev_uval);
        if (rc == 4) begin
          if (ev_ps > cur_ps) begin
            #(ev_ps - cur_ps);
            cur_ps = ev_ps;
          end
          ui_ext      = ev_ui[4:0];
          uio_ext_oe  = ev_uoe;
          uio_ext_val = ev_uval;
        end
      end
      $fclose(fd_w);
    end

    repeat (run_clks) @(posedge clk);
    rec_en = 1'b0;
    if (fd_t != 0) $fclose(fd_t);

    // Readback CSRs over real Host SPI
    fd_r = $fopen(read_path, "r");
    if (fd_r != 0) begin
      while (!$feof(fd_r)) begin
        rc = $fscanf(fd_r, "%h\n", w_addr);
        if (rc == 1) begin
          spi_read16(w_addr, r_data);
          $display("READ %04x %04x", w_addr, r_data);
        end
      end
      $fclose(fd_r);
    end

    $finish;
  end

  always @(posedge clk) begin
    if (rec_en) begin
      clk_cnt <= clk_cnt + 1;
      if (uio_out !== prev_uout || uo_out[5:0] !== prev_oout || uio_oe !== prev_uoe) begin
        if (fd_t != 0)
          $fwrite(fd_t, "%0d %02x %02x %02x\n", ($time - t_start_ps), uio_out, uo_out[5:0], uio_oe);
        prev_uout <= uio_out;
        prev_oout <= uo_out[5:0];
        prev_uoe  <= uio_oe;
      end
    end
  end
endmodule
"""

_RAW_VVP_CACHE: Optional[Path] = None


def _get_raw_vvp() -> Path:
    global _RAW_VVP_CACHE
    if _RAW_VVP_CACHE is not None and _RAW_VVP_CACHE.exists():
        return _RAW_VVP_CACHE
    iverilog = shutil.which("iverilog")
    vvp = shutil.which("vvp")
    if not iverilog or not vvp:
        raise RuntimeError("iverilog/vvp not found on PATH")
    h = hashlib.sha256(_TB_RAW_VERILOG.encode("utf-8")).hexdigest()[:12]
    bdir = Path(tempfile.gettempdir()) / "braavos_adv_superopt_v0313"
    bdir.mkdir(parents=True, exist_ok=True)
    tb_p = bdir / f"tb_adv_{h}.v"
    vvp_p = bdir / f"tb_adv_{h}.vvp"
    if not vvp_p.exists():
        tb_p.write_text(_TB_RAW_VERILOG, encoding="utf-8")
        sources = [
            _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            _V01_SRC / "braavos_host_spi.v",
            _V01_SRC / "braavos_fifo.v",
            _V01_SRC / "braavos_crc.v",
            _V01_SRC / "braavos_byte_engine.v",
            _V01_SRC / "sram_bb.v",
            _RTL_DIR / "braavos_v02_barrel_core.v",
            _RTL_DIR / "braavos_v02_pin_fe.v",
            _RTL_DIR / "braavos_v02_la_fuzzer.v",
            _RTL_DIR / "braavos_v02_dpll.v",
            _RTL_DIR / "ext1_pin_glitch_filter.v",
            _RTL_DIR / "ext2_thread_xbar_dma.v",
            _RTL_DIR / "ext3_tcam_auto_fuzzer.v",
            _RTL_DIR / "braavos_pair.v",
            _RTL_DIR / "braavos_v02_top.v",
            tb_p,
        ]
        res = subprocess.run(
            [
                iverilog, "-g2005", "-DFUNCTIONAL", "-DSIM",
                f"-I{_RTL_DIR}", "-o", str(vvp_p), *[str(s) for s in sources],
            ],
            capture_output=True, text=True, check=False,
        )
        if res.returncode != 0:
            raise RuntimeError(f"iverilog failed:\n{res.stdout}\n{res.stderr}")
    _RAW_VVP_CACHE = vvp_p
    return vvp_p


def _run_raw_rtl(
    init_ops: Sequence[Tuple[int, int]],
    wave_lines: Sequence[str],
    read_addrs: Sequence[int],
    run_clks: int = 800,
) -> Dict[str, Any]:
    vvp_p = _get_raw_vvp()
    with tempfile.TemporaryDirectory(prefix="braavos_g1_") as tmp:
        td = Path(tmp)
        init_f = td / "init.txt"
        wave_f = td / "wave.txt"
        read_f = td / "read.txt"
        trace_f = td / "trace.txt"
        init_f.write_text("\n".join(f"{a:04x} {d:04x}" for a, d in init_ops) + "\n", encoding="utf-8")
        wave_f.write_text("\n".join(wave_lines) + "\n", encoding="utf-8")
        read_f.write_text("\n".join(f"{a:04x}" for a in read_addrs) + "\n", encoding="utf-8")

        res = subprocess.run(
            [
                "vvp", str(vvp_p),
                f"+INIT_FILE={init_f}",
                f"+WAVE_FILE={wave_f}",
                f"+READ_FILE={read_f}",
                f"+TRACE_FILE={trace_f}",
                f"+RUN_CLKS={run_clks}",
            ],
            capture_output=True, text=True, check=False,
        )
        if res.returncode != 0:
            raise RuntimeError(f"vvp failed:\n{res.stdout}\n{res.stderr}")

        wheel_idx = 0
        reads: List[Tuple[int, int]] = []
        for line in res.stdout.splitlines():
            p = line.strip().split()
            if not p:
                continue
            if p[0] == "EPOCH":
                for kv in p[1:]:
                    k, v = kv.split("=")
                    if k == "wheel_idx":
                        wheel_idx = int(v)
            elif p[0] == "READ" and len(p) == 3:
                try:
                    rv = int(p[2], 16)
                except ValueError:
                    rv = -1
                reads.append((int(p[1], 16), rv))

        trace: List[Tuple[int, int, int, int]] = []
        if trace_f.exists():
            for line in trace_f.read_text(encoding="utf-8").splitlines():
                p = line.strip().split()
                if len(p) == 4:
                    trace.append((int(p[0]), int(p[1], 16), int(p[2], 16), int(p[3], 16)))
        return {"wheel_idx": wheel_idx, "reads": reads, "trace": trace}


def _pack_thread_init(
    tid: int,
    words32: Sequence[int],
    *,
    div: int = 0,
    shift: int = 0x577,
    lanecfg: int = 0x0FF0,
    lanein0: int = 0,
    lanein1: int = 0,
    tx_words: Sequence[int] = (),
) -> List[Tuple[int, int]]:
    ops: List[Tuple[int, int]] = []
    base = D.code_addr_lo(tid, 0)
    for i, u16 in enumerate(A.words32_to_u16(words32)):
        ops.append((base + i, u16))
    ops.append((D.thr_csr(tid, D.T_PC_CFG), 0))
    ops.append((D.thr_csr(tid, D.T_DIV), div & 0xFFFF))
    ops.append((D.thr_csr(tid, D.T_SHIFT), shift & 0xFFFF))
    ops.append((D.thr_csr(tid, D.T_LANECFG), lanecfg & 0xFFFF))
    ops.append((D.thr_csr(tid, D.T_LANEIN0), lanein0 & 0xFFFF))
    ops.append((D.thr_csr(tid, D.T_LANEIN1), lanein1 & 0xFFFF))
    for w in tx_words:
        ops.append((D.thr_csr(tid, D.T_TXDATA), w & 0xFFFF))
    return ops


def _dpll_csr_writes(unit: int, pin_p: int, cfg: A.DpllOffloadConfig) -> List[Tuple[int, int]]:
    base = D.DPLL0_CTRL if unit == 0 else D.DPLL1_CTRL
    ctrl_val = (
        1
        | ((1 if cfg.manchester else 0) << 1)
        | ((1 if cfg.diff_en else 0) << 2)
        | ((cfg.start_mode & 0x3) << 3)
        | ((cfg.kp_shift & 0x3) << 5)
        | ((1 if cfg.ki_en else 0) << 7)
        | ((cfg.ki_shift & 0x3) << 8)
    )
    pins_val = (pin_p & 0xF) | ((pin_p & 0xF) << 4) | ((cfg.eof_thresh & 0xF) << 8) | ((cfg.win_cfg & 0x3) << 12)
    return [
        (D.csr_addr(base + 0), 0),                    # disable/reset first
        (D.csr_addr(base + 1), cfg.step & 0xFFFF),
        (D.csr_addr(base + 2), pins_val & 0xFFFF),
        (D.csr_addr(base + 0), ctrl_val & 0xFFFF),
    ]


# =============================================================================
# Test 0: Clean-Room Timing Model vs Live RTL (Exact 0-Cycle Equivalence)
# =============================================================================
def run_clean_room_vs_rtl_check() -> Dict[str, Any]:
    """Verify CleanRoomBarrelSim matches unmodified 5c15dbb RTL to 0 clocks on:
      - Separate additive `div + dly` drain (never multiplied!),
      - `ex_dly_flush` on `d = 2` (`[0, 1, 0, 1]`) and `d = 1` (`[0]`),
      - `ex_rpt_1inst_flush` on `d = 1`, `div = 0`, `body_len = 1`.
    """
    cases = [
        # (name, wheel, div, words32)
        (
            "div2_dly3_d4_additive",
            (0, 1, 2, 3),
            2,
            [
                A.encode_word32(tx=A.TX_C0, dly=3),
                A.encode_word32(tx=A.TX_C1, dly=1),
                A.encode_word32(tx=A.TX_C0, dly=0),
                A.encode_word32(tx=A.TX_C1, dly=0),
                A.encode_word32(flow=A.FLOW_HALT),
            ],
        ),
        (
            "ex_dly_flush_d2",
            (0, 1, 0, 1),
            0,
            [
                A.encode_word32(tx=A.TX_C0, dly=2),
                A.encode_word32(tx=A.TX_C1, dly=3),
                A.encode_word32(tx=A.TX_C0, dly=0),
                A.encode_word32(flow=A.FLOW_HALT),
            ],
        ),
        (
            "ex_dly_flush_d1_turbo",
            (0,),
            0,
            [
                A.encode_word32(tx=A.TX_C0, dly=2),
                A.encode_word32(tx=A.TX_C1, dly=1),
                A.encode_word32(tx=A.TX_C0, dly=0),
                A.encode_word32(flow=A.FLOW_HALT),
            ],
        ),
        (
            "ex_rpt_1inst_flush_d1",
            (0,),
            0,
            [
                A.encode_word32(flow=A.FLOW_RPT, imm=(0 << 7) | 4),
                A.encode_word32(tx=A.TX_TOG, dly=0),
                A.encode_word32(flow=A.FLOW_HALT),
            ],
        ),
    ]

    results = []
    all_ok = True
    for name, wheel, div, words in cases:
        # Run live RTL
        tdm_cfg, w0, w1 = D.pack_wheel(wheel)
        init_ops: List[Tuple[int, int]] = [
            (D.csr_addr(D.G_CTRL), 0xF << 4),
            (D.csr_addr(D.TDM_WHEEL0), w0),
            (D.csr_addr(D.TDM_WHEEL1), w1),
            (D.csr_addr(D.TDM_CFG), tdm_cfg),
            (D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0)),
        ]
        init_ops.extend(_pack_thread_init(0, words, div=div, lanecfg=0x0110))  # init_out[0]=1, init_oe[0]=1
        init_ops.append((D.csr_addr(D.G_CTRL), 0x1))
        rtl = _run_raw_rtl(init_ops, ["0 1f 00 ff"], [], run_clks=160)

        # Extract relative edge intervals in clocks from RTL trace on uio[0]
        rtl_edges = []
        last_v = None
        for t_ps, uout, _oout, _uoe in rtl["trace"]:
            v = uout & 1
            if last_v is not None and v != last_v:
                rtl_edges.append(int(round(t_ps / float(CLK_PS))))
            last_v = v
        rtl_deltas = [rtl_edges[i + 1] - rtl_edges[i] for i in range(len(rtl_edges) - 1)]

        # Run clean-room simulator
        sim = A.CleanRoomBarrelSim(words, wheel, tid=0, div=div, init_out=0x1, init_oe=0x1)
        tr = sim.run(200)
        sim_edges = [e[0] for e in tr.tx_edges]
        sim_deltas = [sim_edges[i + 1] - sim_edges[i] for i in range(len(sim_edges) - 1)]

        match = (rtl_deltas == sim_deltas) and (len(rtl_deltas) >= 2)
        if not match:
            all_ok = False
        results.append({
            "case": name,
            "wheel": list(wheel),
            "div": div,
            "rtl_edge_deltas_clks": rtl_deltas,
            "clean_room_edge_deltas_clks": sim_deltas,
            "dly_flushes": tr.dly_flushes,
            "rpt_1inst_flushes": tr.rpt_1inst_flushes,
            "exact_0clk_match": match,
        })
    return {"pass": all_ok, "cases": results}


# =============================================================================
# Test 1: 2 Mbaud 4-Way UART RX Boundary Witness + 1.2 Mbaud TX on Live RTL
# =============================================================================
def run_2mbaud_boundary_witness() -> Dict[str, Any]:
    """Verify 2 Mbaud 4-way UART RX (`P=30`, `[0,1,2,3]`, `T_DIV=0`) achieves >= 12 clks
    guaranteed post-start displacement, confirmed by BOTH Z3 UNSAT/SAT AND live RTL
    waveform (PASS at +12.0 clks, deliberate FAIL witness at +12.25 & +12.125 clks).
    Also verify 1.2 Mbaud (`P=50`) TX <= 2.0 clks absolute edge error on live RTL.
    """
    rx_res = A.synthesize_adversarial_rx(
        period_clks=30.0,
        wheel=(0, 1, 2, 3),
        tid=0,
        div=0,
        n_bits=8,
        idle_level=1,
        lsb_first=True,
        verify_z3=True,
        include_stop_wait=True,
        loop_forever=True,
    )
    tuned = next(c for c in rx_res.candidates_summary if c["structure_kind"] == "tuned_loop")
    nominal = next(c for c in rx_res.candidates_summary if c["structure_kind"] == "nominal_unrolled")

    assert rx_res.guaranteed_displacement_clks >= 12.0, f"Expected >= 12 clks, got {rx_res.guaranteed_displacement_clks}"
    assert rx_res.z3_proof is not None and rx_res.z3_proof.verified, f"Z3 failed: {rx_res.z3_proof}"
    assert rx_res.z3_proof.witness_found, "Z3 did not produce +0.25 clk boundary failure witness"

    # Also test exact 4 Mbaud (P=15) structure progression
    rx15 = A.synthesize_adversarial_rx(15.0, (0, 1, 2, 3), 0, div=0, n_bits=8, verify_z3=True)

    # Probe exact poll cycle on live RTL by locating the exact wheel_idx at epoch
    tdm_cfg, w0, w1 = D.pack_wheel((0, 1, 2, 3))
    base_init: List[Tuple[int, int]] = [
        (D.csr_addr(D.G_CTRL), 0xF << 4),
        (D.csr_addr(D.TDM_WHEEL0), w0),
        (D.csr_addr(D.TDM_WHEEL1), w1),
        (D.csr_addr(D.TDM_CFG), tdm_cfg),
    ]
    # Lane 0 input = uio[0] (sel=0), shift = 0x577 (8b, LSB, autopush)
    base_init.extend(_pack_thread_init(0, rx_res.words32, div=0, shift=rx_res.shift, lanecfg=0x0000, lanein0=0))
    base_init.append((D.csr_addr(D.G_CTRL), 0x1))

    # First quick dry-run to observe `wheel_idx` at epoch so we align external start bit
    # to `63/16` clks before the successful poll (accounting for the 2-FF synchronizer!)
    probe = _run_raw_rtl(base_init, ["0 1f 01 01"], [D.thr_csr(0, D.T_CTRL)], run_clks=40)
    widx_ep = probe["wheel_idx"]
    # After epoch (wheel_idx = widx_ep), tid0 IF fires whenever (widx_ep + c) % 4 == 0,
    # and reaches EX 2 clks later! Pick a poll cycle well past startup (>= 24 clks):
    t_poll_clk = 24
    while ((widx_ep + (t_poll_clk - 2)) % 4) != 0:
        t_poll_clk += 1
    # A signal arriving in (k-1, k] enters s1 at k, s2 at k+1, seen by EX at k+2!
    # Wait: if external drop happens at `t_poll_clk - 2 - 63/16`? Wait:
    # Let's check exact synchronizer phase!
    # - Previous poll EX is at `t_poll_clk - 4`, which reads `s2` captured at `t_poll_clk - 5`
    #   from `s1` captured at `t_poll_clk - 6`!
    # - So if external start bit drops at `t_start = (t_poll_clk - 6) + 1/16` clks:
    #   * Posedge `t_poll_clk - 6` STILL sees idle=1! -> poll at `t_poll_clk - 4` sees 1 (misses by 1/16 clk!)
    #   * Posedge `t_poll_clk - 5` captures 0 into `s1`, `s2` becomes 0 at `t_poll_clk - 4` -> poll at `t_poll_clk` sees 0!
    # - Now sample 0 executes at EX cycle `t_poll_clk + 44`!
    #   It reads `s2` captured from `s1` at posedge `(t_poll_clk + 44) - 2 = t_poll_clk + 42`!
    #   In start-bit-relative time: `(t_poll_clk + 42) - t_start = 48 - 1/16 = 47.9375` clks!!
    # - Sending byte `0x01` (LSB first: bit0=1, bit1..7=0):
    #   * Start bit low: `[t_start, t_start + 30]`
    #   * Bit 0 high: `[t_start + 30, t_start + edge1_clk]` (nominal `edge1_clk = 60.0`)
    #   * Bits 1..7 low: `[t_start + edge1_clk, t_start + 270]`
    #   * Stop bit high: `>= t_start + 270`
    #   When `edge1_clk = 48.0` (displacement = 12.0 clks): `t_start + 48.0 = t_poll_clk + 42 + 1/16`
    #     -> posedge `t_poll_clk + 42` STILL sees bit0 = 1 -> RTL reads `0x01` (PASS)!
    #   When `edge1_clk = 47.875` (displacement = 12.125 clks) or `47.75` (12.25 clks):
    #     `t_start + 47.875 = t_poll_clk + 42 - 1/16` -> posedge `t_poll_clk + 42` captures 0 -> RTL reads `0x00` (FAIL WITNESS)!
    t_start_clks = (t_poll_clk - 6) + (1.0 / 16.0)

    def _run_edge_trial(edge1_clk: float) -> int:
        t0_ps = int(round(t_start_clks * CLK_PS))
        t_b0_ps = int(round((t_start_clks + 30.0) * CLK_PS))
        t_b1_ps = int(round((t_start_clks + edge1_clk) * CLK_PS))
        t_stop_ps = int(round((t_start_clks + 270.0) * CLK_PS))
        wlines = [
            "0 1f 01 01",
            f"{t0_ps} 1f 01 00",
            f"{t_b0_ps} 1f 01 01",
            f"{t_b1_ps} 1f 01 00",
            f"{t_stop_ps} 1f 01 01",
        ]
        r = _run_raw_rtl(
            base_init,
            wlines,
            [D.thr_csr(0, D.T_CTRL), D.thr_csr(0, D.T_RXDATA)],
            run_clks=400,
        )
        ctrl = r["reads"][0][1]
        data = r["reads"][1][1]
        empty = bool((ctrl >> 4) & 1)
        return -1 if empty else (data & 0xFF)

    got_nom = _run_edge_trial(60.0)
    got_pass_12 = _run_edge_trial(48.0)        # exact +12.0 clk displacement boundary -> must read 0x01
    got_fail_12_125 = _run_edge_trial(47.875)  # +12.125 clk displacement -> must read 0x00
    got_fail_12_25 = _run_edge_trial(47.75)    # +12.25 clk displacement -> must read 0x00

    # Also verify 1.2 Mbaud TX (`P=50` clks on `[0,1,2,3]`) on live RTL!
    tx50 = A.synthesize_adversarial_tx(
        period_clks=50.0, wheel=(0, 1, 2, 3), tid=0, n_bits=8, family="async", verify_z3=True
    )
    tx_init: List[Tuple[int, int]] = [
        (D.csr_addr(D.G_CTRL), 0xF << 4),
        (D.csr_addr(D.TDM_WHEEL0), w0),
        (D.csr_addr(D.TDM_WHEEL1), w1),
        (D.csr_addr(D.TDM_CFG), tdm_cfg),
        (D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0)),
    ]
    tx_init.extend(_pack_thread_init(0, tx50.words32, div=tx50.div, shift=tx50.shift, lanecfg=0x0110, tx_words=[0x55]))
    tx_init.append((D.csr_addr(D.G_CTRL), 0x1))
    tx_rtl = _run_raw_rtl(tx_init, ["0 1f 00 ff"], [], run_clks=700)
    tx_edges = []
    last_v = None
    for t_ps, uout, _oout, _uoe in tx_rtl["trace"]:
        v = uout & 1
        if last_v is not None and v != last_v:
            tx_edges.append(int(round(t_ps / float(CLK_PS))))
        last_v = v
    tx_rel = [e - tx_edges[0] for e in tx_edges] if tx_edges else []
    tx_max_abs_err = max((abs(tx_rel[k] - k * 50.0) for k in range(len(tx_rel))), default=999.0)

    ok = (
        rx_res.guaranteed_displacement_clks >= 12.0
        and rx_res.z3_proof.verified
        and rx_res.z3_proof.witness_found
        and got_nom == 0x01
        and got_pass_12 == 0x01
        and got_fail_12_125 == 0x00
        and got_fail_12_25 == 0x00
        and len(tx_rel) == 10
        and tx_max_abs_err <= 2.0
    )
    return {
        "pass": ok,
        "2mbaud_rx": {
            "tuned_loop_disp_clks": tuned["guaranteed_displacement_clks"],
            "nominal_unrolled_disp_clks": nominal["guaranteed_displacement_clks"],
            "adversarial_unrolled_disp_clks": rx_res.guaranteed_displacement_clks,
            "word_count": len(rx_res.words32),
            "words32": rx_res.words32,
            "sample_offsets_clks": rx_res.sample_offsets_by_phase[0],
            "z3_proof": rx_res.z3_proof.to_dict(),
            "live_rtl_nominal_edge60": f"0x{got_nom:02x}",
            "live_rtl_boundary_edge48_disp12_0": f"0x{got_pass_12:02x}",
            "live_rtl_failure_witness_edge47_875_disp12_125": f"0x{got_fail_12_125:02x}",
            "live_rtl_failure_witness_edge47_75_disp12_25": f"0x{got_fail_12_25:02x}",
            "search_time_ms": round(rx_res.search_time_ms, 2),
        },
        "4mbaud_rx_progression": {
            c["structure_kind"]: c["guaranteed_displacement_clks"]
            for c in rx15.candidates_summary
        },
        "1p2mbaud_tx": {
            "structure_kind": tx50.structure_kind,
            "word_count": len(tx50.words32),
            "live_rtl_edge_count": len(tx_rel),
            "live_rtl_edge_offsets_clks": tx_rel,
            "live_rtl_max_abs_edge_err_clks": tx_max_abs_err,
            "z3_verified": tx50.z3_proof.verified if tx50.z3_proof else None,
        },
    }


# =============================================================================
# Test 2: 4-Port Simultaneous High-Jitter UART Stress ([30, 50, 15, 40] clks)
# =============================================================================
def _build_uart4_group_specs(seed: int, jitter_frac: float) -> List[Dict[str, Any]]:
    rng = random.Random(seed)
    periods = (30.0, 50.0, 15.0, 40.0)
    lanes = []
    for idx, p in enumerate(periods):
        byte_val = rng.randint(0, 255)
        t0_off_clks = rng.uniform(28.0, 52.0)
        # Per-edge independent jitter within +/- jitter_frac * P (clamped to prevent edge crossing)
        # Start edge at t0_off_clks, subsequent 9 bit edges jittered
        edge_jit = [0.0] + [rng.uniform(-jitter_frac * p, jitter_frac * p) for _ in range(9)]
        lanes.append({
            "tid": idx,
            "period_clks": p,
            "byte": byte_val,
            "t0_clks": t0_off_clks,
            "edge_jit_clks": edge_jit,
        })
    return lanes


def _eval_uart4_group_worker(args: Tuple[int, float, str, Dict[str, Any]]) -> Dict[str, Any]:
    g_idx, jitter_frac, mode_name, prog_bundle = args
    lanes = _build_uart4_group_specs(seed=31300 + int(jitter_frac * 1000) * 100 + g_idx, jitter_frac=jitter_frac)
    wheel = prog_bundle["wheel"]
    tdm_cfg, w0, w1 = D.pack_wheel(wheel)

    init_ops: List[Tuple[int, int]] = [
        (D.csr_addr(D.G_CTRL), 0xF << 4),
        (D.csr_addr(D.TDM_WHEEL0), w0),
        (D.csr_addr(D.TDM_WHEEL1), w1),
        (D.csr_addr(D.TDM_CFG), tdm_cfg),
    ]
    # Wire 4 UART RX ports to uio[0..3] (pin ids 0..3)
    dpll_map = prog_bundle.get("dpll_cfgs", {})
    for tid in range(4):
        pinfo = prog_bundle["threads"][tid]
        if tid in dpll_map:
            dc: A.DpllOffloadConfig = dpll_map[tid]
            init_ops.extend(_dpll_csr_writes(dc.unit, pin_p=tid, cfg=dc))
            lane_in_sel = D.LANE_DPLL0_BIT if dc.unit == 0 else D.LANE_DPLL1_BIT
        else:
            lane_in_sel = tid
        init_ops.extend(
            _pack_thread_init(
                tid,
                pinfo["words32"],
                div=pinfo["div"],
                shift=pinfo["shift"],
                lanecfg=0x0000,
                lanein0=lane_in_sel & 0x1F,
            )
        )
    init_ops.append((D.csr_addr(D.G_CTRL), 0xF))

    # Build simultaneous 4-port picosecond waveform on uio[0..3] (idle = 1 -> 0x0F)
    raw_ev: List[Tuple[int, int, int]] = []  # (t_ps, pin, val)
    for ln in lanes:
        tid = ln["tid"]
        p = ln["period_clks"]
        b = ln["byte"]
        t0 = ln["t0_clks"]
        ej = ln["edge_jit_clks"]
        frame_bits = [0] + [(b >> k) & 1 for k in range(8)] + [1]
        prev = 1
        prev_t = -1.0
        for bit_i, bv in enumerate(frame_bits):
            if bv != prev:
                t_c = t0 + bit_i * p + ej[bit_i]
                if t_c <= prev_t + 0.5:
                    t_c = prev_t + 0.5
                prev_t = t_c
                raw_ev.append((max(1, int(round(t_c * CLK_PS))), tid, bv))
                prev = bv

    raw_ev.sort(key=lambda x: x[0])
    uval = 0xFF
    wlines = ["0 1f 0f ff"]
    idx = 0
    while idx < len(raw_ev):
        cur = raw_ev[idx][0]
        while idx < len(raw_ev) and raw_ev[idx][0] == cur:
            _, pin, nv = raw_ev[idx]
            if nv:
                uval |= 1 << pin
            else:
                uval &= ~(1 << pin)
            idx += 1
        wlines.append(f"{cur} 1f 0f {uval:02x}")

    read_addrs = []
    for tid in range(4):
        read_addrs.append(D.thr_csr(tid, D.T_CTRL))
        read_addrs.append(D.thr_csr(tid, D.T_RXDATA))

    rtl = _run_raw_rtl(init_ops, wlines, read_addrs, run_clks=700)
    lane_ok = 0
    for tid in range(4):
        ctrl = rtl["reads"][2 * tid][1]
        data = rtl["reads"][2 * tid + 1][1]
        empty = (ctrl < 0) or bool((ctrl >> 4) & 1)
        if (not empty) and data >= 0 and ((data & 0xFF) == lanes[tid]["byte"]):
            lane_ok += 1
    return {"group": g_idx, "lanes_passed": lane_ok, "group_passed": (lane_ok == 4)}


def run_4port_uart_stress(n_groups: int = 24, workers: int = 4) -> Dict[str, Any]:
    """Compare tuned_loop vs nominal_unrolled vs adversarial_unrolled vs joint 2x-DPLL+wheel
    across 24 simultaneous 4-port UART groups (96 lanes) at 35% and 45% UI jitter on live RTL."""
    periods = (30.0, 50.0, 15.0, 40.0)
    # Synthesize the 4 static bundles once
    bundles: Dict[str, Dict[str, Any]] = {}
    for mname in ("tuned_loop", "nominal_unrolled", "adversarial_unrolled"):
        th = {}
        for tid, p in enumerate(periods):
            r = A.synthesize_adversarial_rx(
                p, (0, 1, 2, 3), tid, div=0, n_bits=8, verify_z3=False,
                include_stop_wait=True, loop_forever=False, structure_filter=mname,
            )
            th[tid] = {"words32": r.words32, "div": r.div, "shift": r.shift}
        bundles[mname] = {"wheel": (0, 1, 2, 3), "threads": th, "dpll_cfgs": {}}

    # Joint 2x-DPLL + normalized-wheel + adversarial synthesis!
    specs = [A.LaneSpec("async", "rx", p, rx_jitter_budget=0.35, name=f"u{i}") for i, p in enumerate(periods)]
    jb = A.synthesize_joint_4thread_bundle(
        specs, hw_rev="v0.3", verify_z3=True, max_time_ms=_JOINT_MAX_TIME_MS
    )
    jb_threads = {}
    for tid in range(4):
        tp = jb.thread_programs[tid]
        jb_threads[tid] = {"words32": tp["words32"], "div": tp["div"], "shift": tp["shift"]}
    bundles["joint_2dpll_wheel"] = {
        "wheel": jb.wheel,
        "threads": jb_threads,
        "dpll_cfgs": jb.dpll_assignments,
    }

    tier_results: Dict[str, Any] = {}
    for jfrac in (0.35, 0.45):
        tkey = f"jitter_{int(round(jfrac * 100))}pct"
        tier_results[tkey] = {}
        for mname in ("tuned_loop", "nominal_unrolled", "adversarial_unrolled", "joint_2dpll_wheel"):
            jobs = [(g, jfrac, mname, bundles[mname]) for g in range(n_groups)]
            with ProcessPoolExecutor(max_workers=workers) as pool:
                outs = list(pool.map(_eval_uart4_group_worker, jobs))
            lp = sum(o["lanes_passed"] for o in outs)
            gp = sum(1 for o in outs if o["group_passed"])
            tier_results[tkey][mname] = {
                "lanes_passed": lp,
                "lanes_total": n_groups * 4,
                "lane_pass_pct": round(100.0 * lp / (n_groups * 4), 2),
                "groups_passed": gp,
                "groups_total": n_groups,
                "wheel": list(bundles[mname]["wheel"]),
            }

    ok = (
        tier_results["jitter_35pct"]["adversarial_unrolled"]["lanes_passed"]
        > tier_results["jitter_35pct"]["tuned_loop"]["lanes_passed"]
        and tier_results["jitter_35pct"]["joint_2dpll_wheel"]["lanes_passed"]
        >= tier_results["jitter_35pct"]["adversarial_unrolled"]["lanes_passed"]
        and tier_results["jitter_45pct"]["joint_2dpll_wheel"]["lanes_passed"]
        > tier_results["jitter_45pct"]["tuned_loop"]["lanes_passed"]
    )
    return {
        "pass": ok,
        "periods_clks": list(periods),
        "n_groups_per_tier": n_groups,
        "joint_wheel": list(jb.wheel),
        "joint_dpll_lanes": sorted(jb.dpll_assignments.keys()),
        "joint_search_ms": round(jb.search_time_ms, 2),
        "tiers": tier_results,
    }


# =============================================================================
# Test 3: SPI Mode-0/1/2/3 Preselected Target RX at 5 clks/half-period (6 MHz)
# =============================================================================
def _run_spi_live_rtl_case(
    words32: Sequence[int],
    shift: int,
    wheel: Sequence[int],
    spi_mode: int,
    half_period_clks: int,
    byte_val: int,
    phase_offset_clks: int,
) -> int:
    cpol = (spi_mode >> 1) & 1
    cpha = spi_mode & 1
    tdm_cfg, w0, w1 = D.pack_wheel(wheel)
    init_ops: List[Tuple[int, int]] = [
        (D.csr_addr(D.G_CTRL), 0xF << 4),
        (D.csr_addr(D.TDM_WHEEL0), w0),
        (D.csr_addr(D.TDM_WHEEL1), w1),
        (D.csr_addr(D.TDM_CFG), tdm_cfg),
    ]
    # lane0 = MOSI (uio[0], sel=0), lane1 = SCK (uio[1], sel=1)
    lanein0 = (1 << 8) | 0
    init_ops.extend(_pack_thread_init(0, words32, div=0, shift=shift, lanecfg=0x0000, lanein0=lanein0))
    init_ops.append((D.csr_addr(D.G_CTRL), 0x1))

    bits = [(byte_val >> (7 - k)) & 1 for k in range(8)]
    t0_clks = 24.0 + phase_offset_clks + 0.25  # include fractional sub-clock offset

    # Build exact SPI waveform on uio[1]=SCK, uio[0]=MOSI
    idle_v = (cpol << 1) | 0
    wlines = [f"0 1f 03 {idle_v:02x}"]
    cur_v = idle_v
    for k in range(8):
        b = bits[k]
        if cpha == 0:
            # Set MOSI at start of bit k (2*k*H), active SCK edge at (2*k+1)*H
            t_set = int(round((t0_clks + (2 * k) * half_period_clks) * CLK_PS))
            t_act = int(round((t0_clks + (2 * k + 1) * half_period_clks) * CLK_PS))
            v_set = (cpol << 1) | b
            v_act = ((1 - cpol) << 1) | b
            if v_set != cur_v:
                wlines.append(f"{t_set} 1f 03 {v_set:02x}")
                cur_v = v_set
            wlines.append(f"{t_act} 1f 03 {v_act:02x}")
            cur_v = v_act
        else:
            # CPHA=1: drive active SCK + MOSI at 2*k*H, sample edge back to CPOL at (2*k+1)*H
            t_set = int(round((t0_clks + (2 * k) * half_period_clks) * CLK_PS))
            t_cap = int(round((t0_clks + (2 * k + 1) * half_period_clks) * CLK_PS))
            v_set = ((1 - cpol) << 1) | b
            v_cap = (cpol << 1) | b
            wlines.append(f"{t_set} 1f 03 {v_set:02x}")
            wlines.append(f"{t_cap} 1f 03 {v_cap:02x}")
            cur_v = v_cap
    t_end = int(round((t0_clks + 16 * half_period_clks) * CLK_PS))
    wlines.append(f"{t_end} 1f 03 {idle_v:02x}")

    r = _run_raw_rtl(init_ops, wlines, [D.thr_csr(0, D.T_CTRL), D.thr_csr(0, D.T_RXDATA)], run_clks=260)
    ctrl = r["reads"][0][1]
    data = r["reads"][1][1]
    if ctrl < 0 or data < 0 or ((ctrl >> 4) & 1):
        return -1
    return data & 0xFF


def run_spi_target_rx_5clk_test() -> Dict[str, Any]:
    """Verify SPI Mode-0 preselected target RX at 5 clks/half-period (`6 MHz` SCK @ `60 MHz`)
    achieves 100% pass across all 4 wheel phases & 8 test bytes on live RTL (vs 8 clks baseline)."""
    wheel = (0, 1, 2, 3)
    test_bytes = (0xA5, 0x5A, 0x81, 0x3C, 0xFF, 0x00, 0x01, 0x80)

    spi0 = A.synthesize_spi_target_rx(5.0, wheel=wheel, tid=0, spi_mode=0, preselected=True, verify_z3=True)
    m0_pass = 0
    m0_total = 0
    for ph in range(4):
        for bv in test_bytes:
            m0_total += 1
            got = _run_spi_live_rtl_case(spi0.words32, spi0.shift, wheel, 0, 5, bv, ph)
            if got == bv:
                m0_pass += 1

    # Also verify Modes 1, 2, 3 at H=5 across all 4 phases x 4 bytes
    other_modes: Dict[str, Any] = {}
    other_ok = True
    for mode in (1, 2, 3):
        sm = A.synthesize_spi_target_rx(5.0, wheel=wheel, tid=0, spi_mode=mode, preselected=True, verify_z3=True)
        mp = 0
        mt = 0
        for ph in range(4):
            for bv in (0xA5, 0x5A, 0x81, 0x3C):
                mt += 1
                if _run_spi_live_rtl_case(sm.words32, sm.shift, wheel, mode, 5, bv, ph) == bv:
                    mp += 1
        if mp != mt:
            other_ok = False
        other_modes[f"mode_{mode}"] = {
            "passed": mp, "total": mt, "min_H": sm.min_half_period_clks,
            "z3_verified": sm.z3_proof.verified if sm.z3_proof else None,
        }

    # Non-vacuity control: unfused level-polled baseline fails at H=5 and passes at H=8!
    base_words = [
        A.encode_word32(flow=A.FLOW_RPT, imm=(2 << 7) | 8),
        A.encode_word32(flow=A.FLOW_WAIT, imm=(A.WM_PIN_1 << 7) | 1),
        A.encode_word32(rx=A.RX_SAMP_L0),
        A.encode_word32(flow=A.FLOW_WAIT, imm=(A.WM_PIN_0 << 7) | 1),
        A.encode_word32(flow=A.FLOW_HALT),
    ]
    base_h5_pass = sum(
        1 for ph in range(4)
        if _run_spi_live_rtl_case(base_words, spi0.shift, wheel, 0, 5, 0xA5, ph) == 0xA5
    )
    base_h8_pass = sum(
        1 for ph in range(4)
        if _run_spi_live_rtl_case(base_words, spi0.shift, wheel, 0, 8, 0xA5, ph) == 0xA5
    )

    ok = (
        spi0.min_half_period_clks <= 5
        and spi0.baseline_min_half_period_clks == 8
        and spi0.z3_proof is not None and spi0.z3_proof.verified
        and m0_pass == m0_total
        and other_ok
        and base_h5_pass < 4
        and base_h8_pass == 4
    )
    return {
        "pass": ok,
        "mode_0_h5_live_rtl": {
            "passed": m0_pass,
            "total": m0_total,
            "pass_pct": round(100.0 * m0_pass / m0_total, 2),
            "structure_kind": spi0.structure_kind,
            "word_count": len(spi0.words32),
            "min_half_period_clks": spi0.min_half_period_clks,
            "baseline_min_half_period_clks": spi0.baseline_min_half_period_clks,
            "z3_proof": spi0.z3_proof.to_dict(),
        },
        "other_modes_h5_live_rtl": other_modes,
        "baseline_nonvacuity_control": {
            "level_polled_h5_pass_of_4": base_h5_pass,
            "level_polled_h8_pass_of_4": base_h8_pass,
        },
    }


# =============================================================================
# Test 4: 40-Group (160-Lane) `fastTri` Mixed Benchmark (`ef7ad9...`) on Live RTL
# =============================================================================
def _task_to_lane_spec(t: FT.MixedLaneTask) -> A.LaneSpec:
    p_clks = t.T / CLK_NS
    return A.LaneSpec(
        family=t.fam,
        direction=t.dir,
        period_clks=p_clks,
        shortest_ns=t.feat,
        rx_jitter_budget=max(0.05, (t.jit / t.T) if t.T > 0 else 0.05),
        n_bits=t.W,
        m_words=t.m,
        idle_level=t.idle,
        lsb_first=True,
        pol=getattr(t, "pol", 0),
        spi_mode=0,
        name=t.id,
    )


def _catalog_wheels_for_subset(
    tasks: Sequence[FT.MixedLaneTask],
    active_indices: Sequence[int],
    dpll_used: Dict[int, int],
    *,
    max_candidates: int = 24,
) -> List[List[int]]:
    """Query the full L=k..8 normalized wheel catalog using exact post-offload
    per-lane `(req_d_max, req_d_min)` and urgency weights, strictly enforcing
    DPLL sustained queue drain bounds so DPLL lanes never overflow!"""
    k = len(active_indices)
    cat = A.enumerate_normalized_wheels(num_threads=k, max_len=8)
    specs = [_task_to_lane_spec(tasks[e]) for e in active_indices]
    req_dm = []
    req_dn = []
    weights = []
    dpll_caps = []
    for tid, (e_idx, sp) in enumerate(zip(active_indices, specs)):
        is_dp = e_idx in dpll_used
        dm, dn = A._lane_slot_requirements(sp, offloaded_dpll=is_dp)
        # In `.bproto`, `wait_dpll; shift_in` can take up to 1..2 slots depending on packing;
        # keep DPLL d_max strictly <= floor(period_clks) for multi-bit bursts!
        if is_dp and (sp.n_bits * sp.m_words) > 4:
            dm = max(1, min(8, int(math.floor(sp.period_clks))))
        req_dm.append(dm)
        req_dn.append(dn)
        dpll_caps.append(dm if is_dp else 8)
        weights.append((0.1 / max(1.0, sp.period_clks)) if is_dp else (1.0 / max(1.0, sp.shortest_clks)))

    cands = cat.query(req_dm, req_dn, limit=max_candidates, prefer_d_min_ge3=True, lane_weights=weights)
    if len(cands) < max_candidates:
        # Relax non-DPLL slots slightly while NEVER exceeding DPLL sustained drain caps!
        relaxed = [min(dpll_caps[i], min(8, req_dm[i] + 1)) for i in range(k)]
        cands2 = cat.query(relaxed, [1] * k, limit=max_candidates, prefer_d_min_ge3=False, lane_weights=weights)
        seen = {c[0] for c in cands}
        for c in cands2:
            if c[0] not in seen:
                cands.append(c)
                seen.add(c[0])
    out = [list(c[0]) for c in cands[:max_candidates]]
    unif = list(range(k))
    # If the uniform wheel already satisfies all req_dm (zero wheel jitter!), try it FIRST!
    if all(k <= req_dm[i] for i in range(k)):
        if unif in out:
            out.remove(unif)
        out.insert(0, unif)
    elif unif not in out:
        out.append(unif)
    return out


def _apply_adv_thread_patches(
    compiled: CompiledProtocol,
    tasks: Sequence[FT.MixedLaneTask],
    pin_map: Dict[int, Dict[str, Any]],
    dpll_used: Dict[int, int],
) -> CompiledProtocol:
    """Upgrade eligible RX/TX threads in an admitted `CompiledProtocol` with
    adversarially synthesized VLIW microprograms (latched-edge `sync` RX &
    adversarial unrolled `async` RX) whenever they strictly improve timing margin."""
    cp = copy.deepcopy(compiled)
    wheel = tuple(cp.wheel)
    for e_idx, pinfo in pin_map.items():
        if e_idx in dpll_used:
            continue
        t = tasks[e_idx]
        tid = pinfo["tid"]
        tb = cp.threads.get(tid)
        if tb is None:
            continue
        # 1. Upgrade `sync` RX threads with fused latched-edge `RX_SAMP | FLOW_WAIT(WM_EDGE_*)`!
        if t.fam == "sync" and t.dir == "rx":
            # In translate_group_to_bproto, sync rx uses in_names[0]=data (lane0), in_names[1]=clk (lane1)
            # Check lane assignments from tb.lanein0
            l0_sel = tb.lanein0 & 0x1F
            l1_sel = (tb.lanein0 >> 8) & 0x1F
            if l0_sel == pinfo["in"][0] and l1_sel == pinfo["in"][1]:
                wm_edge = A.WM_EDGE_RISE if t.cap == 1 else A.WM_EDGE_FALL
                fused = A.encode_word32(rx=A.RX_SAMP_L0, flow=A.FLOW_WAIT, imm=(wm_edge << 7) | 1)
                new_w = [
                    A.encode_word32(flow=A.FLOW_RPT, imm=(0 << 7) | (t.n & 0x7F)),
                    fused,
                    A.encode_word32(flow=A.FLOW_HALT),
                ]
                tb.words32 = new_w
                tb.words_u16 = A.words32_to_u16(new_w)
                tb.div = 0
                tb.start_pc = 0
        # 2. Upgrade single-frame `async` RX threads (m == 1) with adversarial minimax unrolled RX!
        elif t.fam == "async" and t.dir == "rx" and t.m == 1:
            l0_sel = tb.lanein0 & 0x1F
            if l0_sel == pinfo["in"][0]:
                try:
                    arx = A.synthesize_adversarial_rx(
                        period_clks=t.T / CLK_NS,
                        wheel=wheel,
                        tid=tid,
                        n_bits=t.W,
                        idle_level=t.idle,
                        lsb_first=True,
                        verify_z3=False,
                        include_stop_wait=False,
                        loop_forever=False,
                    )
                    if arx.guaranteed_displacement_clks > 0.5 and len(arx.words32) <= 128:
                        tb.words32 = arx.words32
                        tb.words_u16 = A.words32_to_u16(arx.words32)
                        tb.div = arx.div
                        tb.shift = arx.shift
                        tb.start_pc = 0
                except Exception:
                    pass
    return cp


def _score_compiled_fasttri(
    cp: CompiledProtocol,
    tasks: Sequence[FT.MixedLaneTask],
    active_indices: Sequence[int],
    dpll_used: Dict[int, int],
) -> Tuple[int, int, int, float, float, float]:
    """Rank an admitted `CompiledProtocol` by DPLL drain safety, two-sided timing,
    zero wheel jitter (preserving clean uniform schedules), wheel jitter, and rate error %."""
    wh = tuple(cp.wheel)
    dpll_ok = 1
    for tid, e_idx in enumerate(active_indices):
        if e_idx in dpll_used:
            t = tasks[e_idx]
            p_clks = t.T / CLK_NS
            gaps = A.wheel_gap_profile(wh, tid)
            if not gaps:
                dpll_ok = 0
                continue
            mean_d = len(wh) / float(len(gaps))
            if (t.W * t.m) > 4 and mean_d > p_clks:
                dpll_ok = 0
    reps = getattr(cp, "timing_reports", ()) or ()
    two_sided = 1 if all(getattr(r, "two_sided_ok", True) for r in reps) else 0
    max_err = max((abs(float(getattr(r, "error_pct", 0.0))) for r in reps), default=0.0)
    sum_err = sum(abs(float(getattr(r, "error_pct", 0.0))) for r in reps)
    sum_jit = sum(float(getattr(r, "wheel_jitter_ns", 0.0)) for r in reps)
    zero_jit = 1 if sum_jit <= 1e-6 else 0
    return (dpll_ok, two_sided, zero_jit, -round(sum_jit, 2), -round(max_err, 3), -round(sum_err, 3))


def _compile_fasttri_subset_adv(
    tasks: Sequence[FT.MixedLaneTask],
    active_indices: Sequence[int],
    *,
    group_name: str,
    mode: str,
) -> Dict[str, Any]:
    """Compile a `fastTri` subset under:
      - `fixed_0123_no_dpll`: forced uniform wheel, no DPLL offload, default compiler
      - `fixed_0123_superopt`: forced uniform wheel, DPLL offload, `--superopt`
      - `joint_catalog_dpll_adv`: full `L=k..8` normalized wheel catalog + 2x-DPLL offload +
        adversarial VLIW structure synthesis (latched-edge sync RX + adversarial async RX)
    """
    use_dpll = (mode != "fixed_0123_no_dpll")
    superopt = (mode != "fixed_0123_no_dpll")
    so_cfg = _DETERMINISTIC_SO_CFG if superopt else None
    trans = FT.translate_group_to_bproto(tasks, active_indices, group_name=group_name, use_dpll=use_dpll)
    if not trans["ok"]:
        return {"admitted": False, "trans": trans, "compiled": None, "wheel": None}

    k = len(active_indices)
    unif = list(range(k))
    if mode in ("fixed_0123_no_dpll", "fixed_0123_superopt"):
        wheels_to_try = [unif]
    else:
        wheels_to_try = _catalog_wheels_for_subset(tasks, active_indices, trans["dpll_used"], max_candidates=16)
        if unif in wheels_to_try:
            wheels_to_try.remove(unif)
        # Always evaluate the uniform wheel [0, 1, ..., k-1] FIRST so joint search
        # deterministically dominates fixed_0123_superopt without discarding clean
        # zero-jitter uniform schedules for jittery asymmetric wheels.
        wheels_to_try.insert(0, unif)

    best_admitted: Optional[Tuple[Tuple[int, int, int, float, float, float], CompiledProtocol]] = None
    for wh in wheels_to_try:
        try:
            cp = compile_protocol(
                trans["source"],
                filename=f"{group_name}.bproto",
                wheel_override=wh,
                superopt=superopt,
                superopt_config=so_cfg,
            )
            if mode != "joint_catalog_dpll_adv":
                return {"admitted": True, "trans": trans, "compiled": cp, "wheel": list(cp.wheel)}
            sc = _score_compiled_fasttri(cp, tasks, active_indices, trans["dpll_used"])
            # For asymmetric rescue wheels (wh != unif), require DPLL-safe, two-sided timing,
            # and sufficient slot rate for sync2_rx siblings so rescuing one lane never breaks another.
            if wh != unif:
                if not (sc[0] == 1 and sc[1] == 1):
                    continue
                wh_t = tuple(cp.wheel)
                sync2_starved = False
                for tid, e_idx in enumerate(active_indices):
                    t_lane = tasks[e_idx]
                    if t_lane.fam == "sync2" and t_lane.dir == "rx":
                        gaps = A.wheel_gap_profile(wh_t, tid)
                        if not gaps or (max(gaps) * 2.0 * CLK_NS > t_lane.feat):
                            sync2_starved = True
                            break
                if sync2_starved:
                    continue
            if best_admitted is None or sc > best_admitted[0]:
                best_admitted = (sc, cp)
            # If the uniform wheel already admitted cleanly (DPLL-safe, zero wheel jitter),
            # keep it immediately so joint search deterministically dominates fixed_0123_superopt.
            if wh == unif and sc[0] == 1:
                break
        except Exception:
            continue

    if best_admitted is not None:
        cp_win = _apply_adv_thread_patches(best_admitted[1], tasks, trans["pin_map"], trans["dpll_used"])
        return {"admitted": True, "trans": trans, "compiled": cp_win, "wheel": list(cp_win.wheel)}

    # If DPLL + catalog failed (e.g. non-DPLL wheel works better), try non-DPLL fallback
    if mode == "joint_catalog_dpll_adv" and trans["dpll_used"]:
        trans_nd = FT.translate_group_to_bproto(tasks, active_indices, group_name=group_name, use_dpll=False)
        if trans_nd["ok"]:
            for wh in _catalog_wheels_for_subset(tasks, active_indices, {}, max_candidates=10):
                try:
                    cp = compile_protocol(
                        trans_nd["source"],
                        filename=f"{group_name}.bproto",
                        wheel_override=wh,
                        superopt=True,
                        superopt_config=_DETERMINISTIC_SO_CFG,
                    )
                    sc = _score_compiled_fasttri(cp, tasks, active_indices, {})
                    if sc[1] != 1:
                        continue
                    cp = _apply_adv_thread_patches(cp, tasks, trans_nd["pin_map"], {})
                    return {"admitted": True, "trans": trans_nd, "compiled": cp, "wheel": list(cp.wheel)}
                except Exception:
                    continue

    return {"admitted": False, "trans": trans, "compiled": None, "wheel": None}


def _eval_fasttri_group_worker(args: Tuple[Dict[str, Any], str]) -> Dict[str, Any]:
    g_rec, mode = args
    tasks: List[FT.MixedLaneTask] = g_rec["tasks"]
    gname = f"G_{g_rec['seed_name']}_{g_rec['group']}"

    # 1. Try full 4-lane admission
    full = _compile_fasttri_subset_adv(tasks, [0, 1, 2, 3], group_name=gname, mode=mode)
    whole_admitted = full["admitted"]
    active_cp = full["compiled"]
    active_pm = full["trans"]["pin_map"]
    admitted_idx = [0, 1, 2, 3] if whole_admitted else []

    if not whole_admitted:
        # Resilient subset admission: find largest feasible concurrent subset
        cand_ok = []
        for e in range(4):
            solo = _compile_fasttri_subset_adv(tasks, [e], group_name=f"{gname}_s{e}", mode=mode)
            if solo["admitted"]:
                cand_ok.append(e)
        subset = list(cand_ok)
        while subset:
            sub = _compile_fasttri_subset_adv(tasks, subset, group_name=f"{gname}_sub", mode=mode)
            if sub["admitted"]:
                active_cp = sub["compiled"]
                active_pm = sub["trans"]["pin_map"]
                admitted_idx = list(subset)
                break
            drop = min(subset, key=lambda idx: tasks[idx].feat)
            subset.remove(drop)

    rtl_verdicts: Dict[int, Dict[str, Any]] = {}
    if active_cp is not None and admitted_idx:
        rtl_verdicts = FT.simulate_group_on_live_rtl(active_cp, tasks, active_pm)

    lanes_passed = sum(1 for e in admitted_idx if rtl_verdicts.get(e, {}).get("ok", False))
    group_pass = whole_admitted and (lanes_passed == 4)
    return {
        "group": g_rec["group"],
        "seed_name": g_rec["seed_name"],
        "whole_admitted": whole_admitted,
        "admitted_lanes": len(admitted_idx),
        "lanes_passed": lanes_passed,
        "group_pass": group_pass,
        "wheel": list(active_cp.wheel) if active_cp is not None else None,
        "dpll_count": len(full["trans"].get("dpll_used", {})) if whole_admitted else 0,
    }


def run_fasttri_40group_benchmark(workers: int = 4) -> Dict[str, Any]:
    """Run all 40 groups (160 lanes) of `fastTri` (`ef7ad9...`) on live frozen RTL."""
    groups, sha = FT.generate_40_groups()
    assert sha == FT.EXPECTED_DESCRIPTOR_SHA256, f"SHA mismatch: {sha}"
    # Warm vvp binary and wheel catalogs before forking
    FT._get_mixed_vvp()
    for nt in (1, 2, 3, 4):
        A.enumerate_normalized_wheels(num_threads=nt, max_len=8)

    modes = ("fixed_0123_no_dpll", "fixed_0123_superopt", "joint_catalog_dpll_adv")
    summary: Dict[str, Any] = {}
    for m in modes:
        t0 = time.perf_counter()
        jobs = [(g, m) for g in groups]
        with ProcessPoolExecutor(max_workers=workers) as pool:
            outs = list(pool.map(_eval_fasttri_group_worker, jobs))
        dt = time.perf_counter() - t0
        summary[m] = {
            "groups_total": len(outs),
            "groups_admitted_4of4": sum(1 for o in outs if o["whole_admitted"]),
            "groups_passed_4of4_rtl": sum(1 for o in outs if o["group_pass"]),
            "lanes_total": len(outs) * 4,
            "lanes_admitted": sum(o["admitted_lanes"] for o in outs),
            "lanes_passed_rtl": sum(o["lanes_passed"] for o in outs),
            "lane_pass_pct": round(100.0 * sum(o["lanes_passed"] for o in outs) / (len(outs) * 4), 2),
            "asymmetric_wheels_used": sum(1 for o in outs if o["wheel"] is not None and o["wheel"] != list(range(len(o["wheel"])))),
            "elapsed_s": round(dt, 2),
        }

    ok = (
        summary["joint_catalog_dpll_adv"]["lanes_admitted"]
        > summary["fixed_0123_no_dpll"]["lanes_admitted"]
        and summary["joint_catalog_dpll_adv"]["lanes_passed_rtl"]
        > summary["fixed_0123_no_dpll"]["lanes_passed_rtl"]
        and summary["joint_catalog_dpll_adv"]["lanes_passed_rtl"]
        >= summary["fixed_0123_superopt"]["lanes_passed_rtl"]
    )
    return {
        "pass": ok,
        "descriptor_sha256": sha,
        "modes": summary,
    }


# =============================================================================
# Test 5: Dual-Hardware RTC Gate Test (`hw_rev="v0.3"` & `"v0.4"`) + Live RTL
# =============================================================================
def run_dual_hw_rev_rtc_test() -> Dict[str, Any]:
    """Verify `synthesize_joint_4thread_bundle` works cleanly for BOTH `hw_rev="v0.3"`
    and `hw_rev="v0.4"`, honoring exact BE rx_drain_loop / TX DMA policies and cliff rejection."""
    # Profile A: Clean 4-thread bundle (0 DMA on SRAM #3) -> v0.3=35 clks, v0.4=26 clks
    specs_clean = [
        A.LaneSpec("async", "rx", 30.0, rx_jitter_budget=0.35, name="uart0"),
        A.LaneSpec("async", "tx", 50.0, name="uart1_tx"),
        A.LaneSpec("spi_target", "rx", 10.0, spi_mode=0, name="spi_rx"),
        A.LaneSpec("async", "rx", 40.0, rx_jitter_budget=0.35, name="uart3"),
    ]
    res_a = {}
    for rev in ("v0.3", "v0.4"):
        jb = A.synthesize_joint_4thread_bundle(
            specs_clean, hw_rev=rev, verify_z3=True, max_time_ms=_JOINT_MAX_TIME_MS
        )
        res_a[rev] = {
            "feasible": jb.feasible,
            "wheel": list(jb.wheel),
            "dpll_lanes": sorted(jb.dpll_assignments.keys()),
            "rtc_admitted": jb.rtc_gate.admitted,
            "be_rx_drain_loop_clks": jb.rtc_gate.be_rx_drain_loop_clks,
            "tx_dma_arb_policy": jb.rtc_gate.tx_dma_arb_policy,
            "search_time_ms": round(jb.search_time_ms, 2),
        }

    # Profile B: DMA active on SRAM #3 + BE rx_drain_loop -> v0.4 MUST enforce 35 clks throttle!
    specs_dma = [
        A.LaneSpec("async", "rx", 30.0, uses_dma=True, dma_ch=0, name="dma_rx0"),
        A.LaneSpec("async", "tx", 50.0, uses_dma=True, dma_ch=1, name="dma_tx1"),
        A.LaneSpec("async", "rx", 20.0, name="rx2"),
        A.LaneSpec("async", "tx", 40.0, name="tx3"),
    ]
    be_prof = rtc.ByteEngineProfile.rx_drain_loop(tid=2, loop_clks=26)
    res_b = {}
    for rev in ("v0.3", "v0.4"):
        jb = A.synthesize_joint_4thread_bundle(
            specs_dma,
            hw_rev=rev,
            verify_z3=False,
            be_profile=be_prof,
            max_time_ms=_JOINT_MAX_TIME_MS,
        )
        res_b[rev] = {
            "feasible": jb.feasible,
            "rtc_admitted": jb.rtc_gate.admitted,
            "be_rx_drain_loop_clks": jb.rtc_gate.be_rx_drain_loop_clks,
            "tx_dma_arb_policy": jb.rtc_gate.tx_dma_arb_policy,
        }

    # Profile C: Overloaded FIFO cliff (4 words arrive before DMA starts -> B_max=4 > safe limit 3!)
    bad_flow = rtc.ThreadFlowSpec(
        tid=0,
        name="overload_rx",
        direction="rx",
        word_bits=8,
        word_period_clks=16.0,
        burst_words=1,
        startup_delay_clks=64,
        service_agent="dma0",
        sram_sel=0,
    )
    heavy_host = rtc.HostSpiTrafficProfile(active=True, spi_half_clks=2)
    res_c = {}
    for rev in ("v0.3", "v0.4"):
        jb = A.synthesize_joint_4thread_bundle(
            specs_clean,
            hw_rev=rev,
            verify_z3=False,
            host_profile=heavy_host,
            extra_dma_flows=[bad_flow],
            max_time_ms=_JOINT_MAX_TIME_MS,
        )
        res_c[rev] = {
            "feasible": jb.feasible,
            "rtc_admitted": jb.rtc_gate.admitted,
            "max_b_max": jb.rtc_gate.max_b_max,
            "violations": list(jb.rtc_gate.violations),
        }

    # Verify live RTL execution of synthesized clean bundle (thread 1 = 1.2 Mbaud async TX)
    jb_live = A.synthesize_joint_4thread_bundle(
        specs_clean, hw_rev="v0.3", verify_z3=True, max_time_ms=_JOINT_MAX_TIME_MS
    )
    tp_tx = jb_live.thread_programs[1]
    tdm_cfg, w0, w1 = D.pack_wheel(jb_live.wheel)
    init_ops: List[Tuple[int, int]] = [
        (D.csr_addr(D.G_CTRL), 0xF << 4),
        (D.csr_addr(D.TDM_WHEEL0), w0),
        (D.csr_addr(D.TDM_WHEEL1), w1),
        (D.csr_addr(D.TDM_CFG), tdm_cfg),
        (D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 1, 0)),
    ]
    init_ops.extend(_pack_thread_init(1, tp_tx["words32"], div=tp_tx["div"], shift=tp_tx["shift"], lanecfg=0x0110, tx_words=[0xA5]))
    init_ops.append((D.csr_addr(D.G_CTRL), 1 << 1))
    rtl_tx = _run_raw_rtl(init_ops, ["0 1f 00 ff"], [], run_clks=650)
    # Count pin transitions on uio[1] for 0xA5 (LSB-first: start=0, 1,0,1,0,0,1,0,1, stop=1 -> 8 transitions)
    n_edges = 0
    lv = None
    for _t, uout, _oo, _oe in rtl_tx["trace"]:
        v = (uout >> 1) & 1
        if lv is not None and v != lv:
            n_edges += 1
        lv = v

    ok = (
        res_a["v0.3"]["feasible"] and res_a["v0.4"]["feasible"]
        and res_a["v0.3"]["be_rx_drain_loop_clks"] == 35
        and res_a["v0.4"]["be_rx_drain_loop_clks"] == 26
        and res_a["v0.3"]["tx_dma_arb_policy"] == "static_ch0_over_ch1_v03"
        and res_a["v0.4"]["tx_dma_arb_policy"] == "fair_rr_v04"
        and res_b["v0.4"]["be_rx_drain_loop_clks"] == 35
        and (not res_c["v0.3"]["rtc_admitted"])
        and (not res_c["v0.4"]["rtc_admitted"])
        and n_edges == 8
    )
    return {
        "pass": ok,
        "clean_no_dma": res_a,
        "dma_sram3_throttle": res_b,
        "overloaded_fifo_cliff_reject": res_c,
        "live_rtl_bundle_tx_edges": n_edges,
    }


# =============================================================================
# Pytest Entry Points
# =============================================================================
def test_clean_room_vs_live_rtl():
    r = run_clean_room_vs_rtl_check()
    assert r["pass"], json.dumps(r, indent=2)


def test_2mbaud_boundary_witness_live_rtl():
    r = run_2mbaud_boundary_witness()
    assert r["pass"], json.dumps(r, indent=2)


def test_spi_target_rx_5clk_live_rtl():
    r = run_spi_target_rx_5clk_test()
    assert r["pass"], json.dumps(r, indent=2)


def test_dual_hw_rev_rtc_gate():
    r = run_dual_hw_rev_rtc_test()
    assert r["pass"], json.dumps(r, indent=2)


def test_4port_uart_high_jitter_live_rtl():
    r = run_4port_uart_stress(n_groups=24, workers=4)
    assert r["pass"], json.dumps(r, indent=2)


def test_fasttri_40group_joint_live_rtl():
    r = run_fasttri_40group_benchmark(workers=4)
    assert r["pass"], json.dumps(r, indent=2)


# =============================================================================
# CLI Runner
# =============================================================================
def main() -> int:
    ap = argparse.ArgumentParser(description="BRAAVOS v0.3/v0.4 Adversarial Superoptimizer Live-RTL Suite")
    ap.add_argument("--out", type=str, default="/tmp/track_g1_adv_superopt_results.json")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--uart-groups", type=int, default=24)
    args = ap.parse_args()

    t_all = time.perf_counter()
    cat4 = A.enumerate_normalized_4thread_wheels(8)
    print(f"[Catalog] {cat4.summary()}")

    t0 = time.perf_counter()
    r0 = run_clean_room_vs_rtl_check()
    print(f"[0/5] Clean-Room vs Live RTL: {'PASS' if r0['pass'] else 'FAIL'} ({time.perf_counter()-t0:.2f}s)")

    t0 = time.perf_counter()
    r1 = run_2mbaud_boundary_witness()
    print(
        f"[1/5] 2 Mbaud Boundary Witness + 1.2M TX: {'PASS' if r1['pass'] else 'FAIL'} "
        f"(disp={r1['2mbaud_rx']['adversarial_unrolled_disp_clks']} clks, "
        f"RTL@48={r1['2mbaud_rx']['live_rtl_boundary_edge48_disp12_0']}, "
        f"RTL@47.875={r1['2mbaud_rx']['live_rtl_failure_witness_edge47_875_disp12_125']}, "
        f"RTL@47.75={r1['2mbaud_rx']['live_rtl_failure_witness_edge47_75_disp12_25']}) ({time.perf_counter()-t0:.2f}s)"
    )

    t0 = time.perf_counter()
    r2 = run_4port_uart_stress(n_groups=args.uart_groups, workers=args.workers)
    j35 = r2["tiers"]["jitter_35pct"]
    j45 = r2["tiers"]["jitter_45pct"]
    print(
        f"[2/5] 4-Port UART Stress ({args.uart_groups}g={args.uart_groups*4}L): {'PASS' if r2['pass'] else 'FAIL'} "
        f"| 35%: tuned={j35['tuned_loop']['lanes_passed']}/{j35['tuned_loop']['lanes_total']}, "
        f"nom={j35['nominal_unrolled']['lanes_passed']}, adv={j35['adversarial_unrolled']['lanes_passed']}, "
        f"joint={j35['joint_2dpll_wheel']['lanes_passed']} "
        f"| 45%: tuned={j45['tuned_loop']['lanes_passed']}, adv={j45['adversarial_unrolled']['lanes_passed']}, "
        f"joint={j45['joint_2dpll_wheel']['lanes_passed']} ({time.perf_counter()-t0:.2f}s)"
    )

    t0 = time.perf_counter()
    r3 = run_spi_target_rx_5clk_test()
    m0 = r3["mode_0_h5_live_rtl"]
    print(
        f"[3/5] SPI Mode-0/1/2/3 Target RX @ 5 clks/half: {'PASS' if r3['pass'] else 'FAIL'} "
        f"(Mode0={m0['passed']}/{m0['total']}, min_H={m0['min_half_period_clks']} vs base={m0['baseline_min_half_period_clks']}, "
        f"ctrl_h5={r3['baseline_nonvacuity_control']['level_polled_h5_pass_of_4']}/4, "
        f"ctrl_h8={r3['baseline_nonvacuity_control']['level_polled_h8_pass_of_4']}/4) ({time.perf_counter()-t0:.2f}s)"
    )

    t0 = time.perf_counter()
    r4 = run_fasttri_40group_benchmark(workers=args.workers)
    fm = r4["modes"]
    print(
        f"[4/5] fastTri 40-Group (160L) Live RTL: {'PASS' if r4['pass'] else 'FAIL'} "
        f"| fixed_no_dpll={fm['fixed_0123_no_dpll']['lanes_passed_rtl']}/160 ({fm['fixed_0123_no_dpll']['groups_passed_4of4_rtl']}/40g) "
        f"| fixed_superopt={fm['fixed_0123_superopt']['lanes_passed_rtl']}/160 ({fm['fixed_0123_superopt']['groups_passed_4of4_rtl']}/40g) "
        f"| joint_adv={fm['joint_catalog_dpll_adv']['lanes_passed_rtl']}/160 ({fm['joint_catalog_dpll_adv']['groups_passed_4of4_rtl']}/40g) "
        f"({time.perf_counter()-t0:.2f}s)"
    )

    t0 = time.perf_counter()
    r5 = run_dual_hw_rev_rtc_test()
    print(
        f"[5/5] Dual-HW RTC Gate (v0.3 & v0.4): {'PASS' if r5['pass'] else 'FAIL'} "
        f"(v0.3 BE={r5['clean_no_dma']['v0.3']['be_rx_drain_loop_clks']}, "
        f"v0.4 BE={r5['clean_no_dma']['v0.4']['be_rx_drain_loop_clks']}, "
        f"v0.4+DMA BE={r5['dma_sram3_throttle']['v0.4']['be_rx_drain_loop_clks']}) ({time.perf_counter()-t0:.2f}s)"
    )

    all_pass = all(x["pass"] for x in (r0, r1, r2, r3, r4, r5))
    report = {
        "all_pass": all_pass,
        "total_elapsed_s": round(time.perf_counter() - t_all, 2),
        "rtl_target": "tt_um_lucasew0_braavos_v02 (unmodified frozen 5c15dbb RTL + IHP 512x16 SRAM models)",
        "wheel_catalog_4thread": cat4.summary(),
        "test0_clean_room_vs_rtl": r0,
        "test1_2mbaud_boundary_witness": r1,
        "test2_4port_uart_stress": r2,
        "test3_spi_target_rx_5clk": r3,
        "test4_fasttri_40group_live_rtl": r4,
        "test5_dual_hw_rev_rtc": r5,
    }
    out_p = Path(args.out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"\nALL_PASS={all_pass} | Total={report['total_elapsed_s']}s | Saved -> {out_p}")
    return 0 if all_pass else 1


if __name__ == "__main__":
    raise SystemExit(main())
