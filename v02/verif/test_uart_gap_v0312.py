"""
BRAAVOS v0.2/v0.3 Live Frozen-RTL Verification Suite — UART Gap Closure (v0.3.12).

Verifies two opt-in compiler specializations directly on unmodified frozen
`tt_um_lucasew0_braavos_v02` + real behavioral IHP SRAM macros (`iverilog` + `vvp`):

  1. Native Full-Duplex 8N1 UART (`uart_fd.bproto`, all 49 integer periods 12..60 clks
     at 60 MHz), in BOTH automatic wheel AND forced `[0, 1, 2, 3]` wheel:
     - Strict single-byte oracle: exact 10 transitions of `0x55` within +/-2 clks
       relative to the first edge (<= 1 clk auto, <= 2 clks forced 0123), valid OE,
       all 8 RX samples strictly inside their external bit windows, exact RX byte.
     - 4-byte back-to-back simultaneous full-duplex burst check across all 49 periods
       in BOTH auto wheel and forced `[0, 1, 2, 3]`.

  2. 4-Way Simultaneous UART RX under Clean / Drift / 35% Jitter / 45% Jitter:
     - 320 random 4-way groups (80 clean / 80 drift / 80 35%-jitter / 80 45%-jitter =
       1,280 lanes) PLUS a fresh unseen 320-group 4-bucket holdout (1,280 lanes).
     - Compares baseline `--superopt` (`[0,1,2,3]`), opt-in `--uart-abs-edge` (forced
       `[0,1,2,3]` and auto pure-barrel), and opt-in `--uart-4rx-dpll` (2x 60 MHz HW
       DPLL + 2x d=3 absolute-index barrel) on live frozen RTL.
     - Strict oracle: ALL 8 physical pin sample instants strictly inside their
       respective external bit windows AND exact expected RX byte from `T_RXDATA`.
"""

from __future__ import annotations

import concurrent.futures
import hashlib
import json
import math
import os
import random
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import pytest

_VERIF_DIR = Path(__file__).resolve().parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"
_SW_DIR = _V02_DIR / "sw"
_EX_DIR = _V02_DIR / "compiler" / "examples"

for _p in (str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    SuperoptConfig,
    compile_file,
    compile_protocol,
)

CLOCK_HZ = 60_000_000.0


# =============================================================================
# Live Frozen-RTL Harness (Real Host SPI + Exact Barrel & DPLL Sample Monitors)
# =============================================================================
_TB_UART_GAP_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_uart_gap_live ();
  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_low;
  reg  [7:0] uio_ext_oe;
  reg  [7:0] uio_ext_val;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_contention;

  wire [7:0] chip_drv = (uio_oe & uio_out) | ~uio_oe;
  wire [7:0] ext_drv  = (uio_ext_oe & uio_ext_val) | (~uio_ext_oe & ~uio_ext_low);

  assign uio_in         = chip_drv & ext_drv;
  assign uio_contention = uio_oe & uio_ext_oe;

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

  // 60 MHz clock (half period = 8.334 ns)
  initial clk = 1'b0;
  always #8.334 clk = ~clk;

  // Real Host SPI Mode 0 tasks matching src/braavos_host_spi.v
  task spi_byte_w;
    input [7:0] tx_b;
    integer bi;
    begin
      for (bi = 7; bi >= 0; bi = bi - 1) begin
        ui_in[5] = tx_b[bi];
        repeat (2) @(posedge clk);
        ui_in[7] = 1'b1;
        repeat (2) @(posedge clk);
        ui_in[7] = 1'b0;
      end
    end
  endtask

  task spi_byte_r;
    input  [7:0] tx_b;
    output [7:0] rx_b;
    integer bi;
    begin
      rx_b = 8'd0;
      for (bi = 7; bi >= 0; bi = bi - 1) begin
        ui_in[5] = tx_b[bi];
        repeat (4) @(posedge clk);
        rx_b = {rx_b[6:0], uo_out[7]};
        ui_in[7] = 1'b1;
        repeat (4) @(posedge clk);
        ui_in[7] = 1'b0;
      end
    end
  endtask

  task spi_write16;
    input [15:0] addr;
    input [15:0] data;
    begin
      ui_in[6] = 1'b0;
      repeat (2) @(posedge clk);
      spi_byte_w(8'h02);
      spi_byte_w(addr[15:8]);
      spi_byte_w(addr[7:0]);
      spi_byte_w(data[15:8]);
      spi_byte_w(data[7:0]);
      repeat (2) @(posedge clk);
      ui_in[6] = 1'b1;
      repeat (2) @(posedge clk);
    end
  endtask

  task spi_read16;
    input  [15:0] addr;
    output [15:0] data;
    reg [7:0] dummy, hi, lo;
    begin
      ui_in[6] = 1'b0;
      repeat (4) @(posedge clk);
      spi_byte_r(8'h03, dummy);
      spi_byte_r(addr[15:8], dummy);
      spi_byte_r(addr[7:0], dummy);
      spi_byte_r(8'h00, dummy);
      spi_byte_r(8'h00, hi);
      spi_byte_r(8'h00, lo);
      repeat (4) @(posedge clk);
      ui_in[6] = 1'b1;
      repeat (4) @(posedge clk);
      data = {hi, lo};
    end
  endtask

  task fast_write16;
    input [15:0] addr;
    input [15:0] data;
    begin
      force user_project.h_req   = 1'b1;
      force user_project.h_we    = 1'b1;
      force user_project.h_spec  = 1'b0;
      force user_project.h_addr  = addr;
      force user_project.h_wdata = data;
      @(posedge clk);
      #1;
      release user_project.h_req;
      release user_project.h_we;
      release user_project.h_spec;
      release user_project.h_addr;
      release user_project.h_wdata;
    end
  endtask

  task fast_read16;
    input  [15:0] addr;
    output [15:0] data;
    begin
      force user_project.h_req   = 1'b1;
      force user_project.h_we    = 1'b0;
      force user_project.h_spec  = 1'b0;
      force user_project.h_addr  = addr;
      force user_project.h_wdata = 16'd0;
      @(posedge clk);
      #1;
      release user_project.h_req;
      release user_project.h_we;
      release user_project.h_spec;
      release user_project.h_addr;
      release user_project.h_wdata;
      @(posedge clk);
      #1;
      data = user_project.bus_rdata;
    end
  endtask

  reg [1023:0] init_file;
  reg [1023:0] wave_file;
  reg [1023:0] read_file;
  reg [1023:0] trace_file;
  reg [1023:0] samp_file;
  integer      run_clks;
  integer      trace_mask;
  integer      fast_bus;

  integer      fd, r, cyc, cont_viol;
  reg [15:0]   cmd_addr, cmd_data, rval;

  integer      ev_cyc [0:4095];
  reg [7:0]    ev_oe  [0:4095];
  reg [7:0]    ev_val [0:4095];
  reg [7:0]    ev_low [0:4095];
  integer      ev_cnt, ev_idx;

  integer      t_ev_cyc, t_oe, t_val, t_low;
  integer      trace_fd, samp_fd;
  reg          tx_mon_en;
  reg          rx_mon_en;
  integer      tx_cyc;
  integer      rx_cyc;
  reg [7:0]    prev_out, prev_oe;

  // Monitor TX pin transitions & contention from G_CTRL start
  always @(posedge clk) begin
    if (tx_mon_en) begin
      #1;
      if (uio_contention != 8'd0)
        cont_viol = cont_viol + 1;
      if (trace_fd != 0 && trace_mask != 0) begin
        if (tx_cyc == 0 || ((uio_out & trace_mask[7:0]) !== prev_out) || ((uio_oe & trace_mask[7:0]) !== prev_oe)) begin
          prev_out = uio_out & trace_mask[7:0];
          prev_oe  = uio_oe  & trace_mask[7:0];
          $fwrite(trace_fd, "%0d %02x %02x\n", tx_cyc, prev_out, prev_oe);
        end
      end
      tx_cyc = tx_cyc + 1;
    end
  end

  // Record exact physical RX sample instants (barrel EX commit & DPLL0/1 do_sample)
  // Sampled right on posedge clk (pre-NBA values == exact inputs latched by the posedge!)
  always @(posedge clk) begin
    if (rx_mon_en && samp_fd != 0) begin
      if (user_project.u_core.ex_commit && user_project.u_core.rx_did_samp) begin
        $fwrite(samp_fd, "B %0d %0d %0d\n", rx_cyc, user_project.u_core.ex_tid, user_project.u_core.rx_samp_bit);
      end
      if (user_project.u_dpll.u_dpll0.do_sample) begin
        $fwrite(samp_fd, "D %0d 0 %0d\n", rx_cyc, user_project.u_dpll.u_dpll0.sig_now);
      end
      if (user_project.u_dpll.u_dpll1.do_sample) begin
        $fwrite(samp_fd, "D %0d 1 %0d\n", rx_cyc, user_project.u_dpll.u_dpll1.sig_now);
      end
    end
  end

  initial begin
    ena         = 1'b1;
    rst_n       = 1'b0;
    ui_in       = 8'h40;
    uio_ext_low = 8'h00;
    uio_ext_oe  = 8'h00;
    uio_ext_val = 8'h00;
    run_clks    = 2000;
    trace_mask  = 0;
    fast_bus    = 1;
    cont_viol   = 0;
    ev_cnt      = 0;
    ev_idx      = 0;
    trace_fd    = 0;
    samp_fd     = 0;
    tx_mon_en   = 1'b0;
    rx_mon_en   = 1'b0;
    tx_cyc      = 0;
    rx_cyc      = 0;

    if (!$value$plusargs("RUN_CLKS=%d", run_clks)) run_clks = 2000;
    if (!$value$plusargs("TRACE_MASK=%h", trace_mask)) trace_mask = 0;
    if (!$value$plusargs("FAST_BUS=%d", fast_bus)) fast_bus = 1;

    if ($value$plusargs("WAVE_FILE=%s", wave_file)) begin
      fd = $fopen(wave_file, "r");
      if (fd != 0) begin
        while (!$feof(fd) && ev_cnt < 4096) begin
          r = $fscanf(fd, "%d %h %h %h\n", t_ev_cyc, t_oe, t_val, t_low);
          if (r == 4) begin
            ev_cyc[ev_cnt] = t_ev_cyc;
            ev_oe[ev_cnt]  = t_oe[7:0];
            ev_val[ev_cnt] = t_val[7:0];
            ev_low[ev_cnt] = t_low[7:0];
            ev_cnt = ev_cnt + 1;
          end
        end
        $fclose(fd);
      end
    end

    if ($value$plusargs("TRACE_FILE=%s", trace_file)) begin
      trace_fd = $fopen(trace_file, "w");
    end
    if ($value$plusargs("SAMP_FILE=%s", samp_file)) begin
      samp_fd = $fopen(samp_file, "w");
    end

    repeat (10) @(posedge clk);
    rst_n = 1'b1;
    repeat (6) @(posedge clk);

    // Apply idle external pin states (ev_cyc <= 0) before loading CSRs & DPLLs
    while (ev_idx < ev_cnt && ev_cyc[ev_idx] <= 0) begin
      uio_ext_oe  = ev_oe[ev_idx];
      uio_ext_val = ev_val[ev_idx];
      uio_ext_low = ev_low[ev_idx];
      ev_idx = ev_idx + 1;
    end
    // Let 2-FF input synchronisers & DPLL prev_sig settle to idle state
    repeat (6) @(posedge clk);

    if ($value$plusargs("INIT_FILE=%s", init_file)) begin
      fd = $fopen(init_file, "r");
      if (fd == 0) begin
        $display("ERROR: cannot open INIT_FILE");
        $finish;
      end
      while (!$feof(fd)) begin
        r = $fscanf(fd, "%h %h\n", cmd_addr, cmd_data);
        if (r == 2) begin
          if (cmd_addr == 16'h8080 && (cmd_data & 16'h000f) != 16'h0000) begin
            if (fast_bus != 0) repeat (3) @(posedge clk);
            tx_mon_en = 1'b1;
          end
          if (fast_bus != 0)
            fast_write16(cmd_addr, cmd_data);
          else
            spi_write16(cmd_addr, cmd_data);
        end
      end
      $fclose(fd);
    end

    tx_mon_en = 1'b1;
    rx_mon_en = 1'b1;

    for (cyc = 1; cyc <= run_clks; cyc = cyc + 1) begin
      rx_cyc = cyc;
      while (ev_idx < ev_cnt && ev_cyc[ev_idx] <= cyc) begin
        uio_ext_oe  = ev_oe[ev_idx];
        uio_ext_val = ev_val[ev_idx];
        uio_ext_low = ev_low[ev_idx];
        ev_idx = ev_idx + 1;
      end
      @(posedge clk);
    end

    rx_mon_en = 1'b0;
    tx_mon_en = 1'b0;
    if (trace_fd != 0) $fclose(trace_fd);
    if (samp_fd != 0) $fclose(samp_fd);

    $display("STAT cont_viol=%0d", cont_viol);

    if ($value$plusargs("READ_FILE=%s", read_file)) begin
      fd = $fopen(read_file, "r");
      if (fd != 0) begin
        while (!$feof(fd)) begin
          r = $fscanf(fd, "%h\n", cmd_addr);
          if (r == 1) begin
            if (fast_bus != 0)
              fast_read16(cmd_addr, rval);
            else
              spi_read16(cmd_addr, rval);
            $display("READ %04x %04x", cmd_addr, rval);
          end
        end
        $fclose(fd);
      end
    end

    $finish;
  end
endmodule
"""

_VVP_CACHE: Optional[Path] = None


def _get_vvp_binary() -> Path:
    global _VVP_CACHE
    if _VVP_CACHE is not None and _VVP_CACHE.exists():
        return _VVP_CACHE
    iverilog = shutil.which("iverilog")
    vvp = shutil.which("vvp")
    if not iverilog or not vvp:
        pytest.skip("iverilog/vvp not installed")
    h = hashlib.sha256(_TB_UART_GAP_VERILOG.encode("utf-8")).hexdigest()[:12]
    bdir = Path(tempfile.gettempdir()) / "braavos_uart_gap_v0312"
    bdir.mkdir(parents=True, exist_ok=True)
    tb_p = bdir / f"tb_uart_gap_{h}.v"
    vvp_p = bdir / f"tb_uart_gap_{h}.vvp"
    if not vvp_p.exists():
        tb_p.write_text(_TB_UART_GAP_VERILOG, encoding="utf-8")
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
        cmd = [
            iverilog,
            "-g2005",
            "-DFUNCTIONAL",
            "-DSIM",
            f"-I{_RTL_DIR}",
            "-o",
            str(vvp_p),
            *[str(s) for s in sources],
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if res.returncode != 0:
            raise RuntimeError(f"iverilog failed:\n{res.stdout}\n{res.stderr}")
    _VVP_CACHE = vvp_p
    return vvp_p


def run_uart_live_rtl(
    proto: CompiledProtocol,
    *,
    run_clks: int,
    tx_prefill: Optional[Dict[int, Sequence[int]]] = None,
    wire_events: Sequence[Tuple[int, int, int, int]] = (),
    read_addrs: Sequence[int] = (),
    trace_mask: int = 0,
    fast_bus: bool = True,
    vvp_path: Optional[Path] = None,
) -> Dict[str, Any]:
    """Execute `CompiledProtocol` on live frozen `tt_um_lucasew0_braavos_v02`."""
    vp = vvp_path if vvp_path is not None else _get_vvp_binary()
    with tempfile.TemporaryDirectory(prefix="braavos_ugap_") as tmp:
        tdir = Path(tmp)
        init_f = tdir / "init.txt"
        wave_f = tdir / "wave.txt"
        read_f = tdir / "read.txt"
        trace_f = tdir / "trace.txt"
        samp_f = tdir / "samp.txt"

        init_ops: List[Tuple[int, int]] = [
            (D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9)),
            (D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5)),
        ]
        tdm_cfg, w0, w1 = D.pack_wheel(proto.wheel)
        init_ops.append((D.csr_addr(D.TDM_WHEEL0), w0 & 0xFFFF))
        init_ops.append((D.csr_addr(D.TDM_WHEEL1), w1 & 0xFFFF))
        init_ops.append((D.csr_addr(D.TDM_CFG), tdm_cfg & 0xFFFF))

        for tid, tb in sorted(proto.threads.items()):
            base_code = D.code_addr_lo(tid, 0)
            for idx_u16, u16 in enumerate(tb.words_u16):
                init_ops.append((base_code + idx_u16, u16 & 0xFFFF))
            pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
            init_ops.append((D.thr_csr(tid, D.T_PC_CFG), pc_cfg))
            init_ops.append((D.thr_csr(tid, D.T_DIV), tb.div & 0xFFFF))
            init_ops.append((D.thr_csr(tid, D.T_SHIFT), tb.shift & 0xFFFF))
            init_ops.append((D.thr_csr(tid, D.T_LANECFG), tb.lanecfg & 0xFFFF))
            init_ops.append((D.thr_csr(tid, D.T_LANEIN0), tb.lanein0 & 0xFFFF))
            init_ops.append((D.thr_csr(tid, D.T_LANEIN1), tb.lanein1 & 0xFFFF))

        for pin_idx, en, tid, lane in proto.pinsel:
            init_ops.append((D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane)))

        for csr_off, csr_val in getattr(proto, "ext_csr_writes", ()):
            init_ops.append((D.csr_addr(csr_off), csr_val & 0xFFFF))

        if tx_prefill:
            for tid, words in sorted(tx_prefill.items()):
                for w in words:
                    init_ops.append((D.thr_csr(tid, D.T_TXDATA), w & 0xFFFF))

        init_ops.append((D.csr_addr(D.G_CTRL), proto.thread_mask))

        init_f.write_text("\n".join(f"{a:04x} {d:04x}" for a, d in init_ops) + "\n", encoding="utf-8")
        wave_f.write_text(
            "\n".join(f"{c} {oe:02x} {val:02x} {low:02x}" for c, oe, val, low in sorted(wire_events)) + "\n",
            encoding="utf-8",
        )
        read_f.write_text("\n".join(f"{a:04x}" for a in read_addrs) + "\n", encoding="utf-8")

        cmd = [
            "vvp",
            str(vp),
            f"+INIT_FILE={init_f}",
            f"+WAVE_FILE={wave_f}",
            f"+READ_FILE={read_f}",
            f"+TRACE_FILE={trace_f}",
            f"+SAMP_FILE={samp_f}",
            f"+RUN_CLKS={run_clks}",
            f"+TRACE_MASK={trace_mask:02x}",
            f"+FAST_BUS={1 if fast_bus else 0}",
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if res.returncode != 0:
            raise RuntimeError(f"vvp failed:\n{res.stdout}\n{res.stderr}")

        cont_viol = -1
        reads: List[Tuple[int, int]] = []
        for line in res.stdout.splitlines():
            line = line.strip()
            if line.startswith("STAT "):
                for tok in line.split()[1:]:
                    k, v = tok.split("=")
                    if k == "cont_viol":
                        cont_viol = int(v)
            elif line.startswith("READ "):
                parts = line.split()
                reads.append((int(parts[1], 16), int(parts[2], 16)))

        trace: List[Tuple[int, int, int]] = []
        if trace_f.exists():
            for line in trace_f.read_text(encoding="utf-8").splitlines():
                p = line.split()
                if len(p) == 3:
                    trace.append((int(p[0]), int(p[1], 16), int(p[2], 16)))

        barrel_samps: Dict[int, List[Tuple[int, int]]] = {0: [], 1: [], 2: [], 3: []}
        dpll_samps: Dict[int, List[Tuple[int, int]]] = {0: [], 1: []}
        if samp_f.exists():
            for line in samp_f.read_text(encoding="utf-8").splitlines():
                p = line.split()
                if len(p) == 4:
                    kind, scyc, idx, bit = p[0], int(p[1]), int(p[2]), int(p[3])
                    if kind == "B":
                        barrel_samps[idx].append((scyc, bit))
                    elif kind == "D":
                        dpll_samps[idx].append((scyc, bit))

        return {
            "cont_viol": cont_viol,
            "reads": reads,
            "trace": trace,
            "barrel_samps": barrel_samps,
            "dpll_samps": dpll_samps,
        }


# =============================================================================
# Waveform Construction & Strict External Bit-Window Oracles
# =============================================================================
def build_exact_uart_rx_channel(
    *,
    pin: int,
    data_bytes: Sequence[int],
    period_clks: float,
    start_cyc: int,
    drift_pct: float = 0.0,
    jitter_pct_ui: float = 0.0,
    jitter_mode: str = "full_edge",
    rng: Optional[random.Random] = None,
) -> Tuple[List[Tuple[int, int, int]], List[List[Tuple[int, int]]], int]:
    """Generate external RX transitions `(cyc, pin, val)` and exact bit windows per byte.

    Returns `(transitions, windows_per_byte, end_cyc)` where `windows_per_byte[b][k]`
    is `(cell_start_cyc, cell_end_cyc)` in external `sim_cyc` coordinates for bit `k`
    of byte `b`.
    """
    p_eff = period_clks * (1.0 + drift_pct / 100.0)
    bit_seq: List[int] = []
    for bv in data_bytes:
        bit_seq.append(0)  # start
        for k in range(8):
            bit_seq.append((bv >> k) & 1)
        bit_seq.append(1)  # stop

    n_bits_total = len(bit_seq)
    edges: List[int] = []
    for idx in range(n_bits_total + 1):
        j = 0.0
        if jitter_pct_ui > 0.0 and rng is not None:
            if jitter_mode == "half_ui":
                # Peak-to-peak edge jitter = jitter_pct_ui % UI (+/- half on every edge)
                j = rng.uniform(-0.5 * jitter_pct_ui / 100.0 * period_clks, 0.5 * jitter_pct_ui / 100.0 * period_clks)
            else:
                # Start edge anchored at idx=0 (or frame starts); interior bit edges +/- jitter_pct_ui % UI
                if (idx % 10) != 0:
                    j = rng.uniform(-jitter_pct_ui / 100.0 * period_clks, jitter_pct_ui / 100.0 * period_clks)
        c = max(1, int(round(start_cyc + idx * p_eff + j)))
        if edges and c <= edges[-1]:
            c = edges[-1] + 1
        edges.append(c)

    transitions: List[Tuple[int, int, int]] = []
    prev_v = 1
    for idx, bv in enumerate(bit_seq):
        if bv != prev_v:
            transitions.append((edges[idx], pin, bv))
            prev_v = bv
    # Return line to idle high at end
    if prev_v != 1:
        transitions.append((edges[-1], pin, 1))

    windows_per_byte: List[List[Tuple[int, int]]] = []
    for b_i in range(len(data_bytes)):
        base = b_i * 10
        wins = [(edges[base + 1 + k], edges[base + 2 + k]) for k in range(8)]
        windows_per_byte.append(wins)

    end_cyc = edges[-1] + int(math.ceil(3.0 * period_clks)) + 60
    return transitions, windows_per_byte, end_cyc


def merge_pin_transitions(
    pins: Sequence[int],
    all_transitions: Sequence[Tuple[int, int, int]],
) -> List[Tuple[int, int, int, int]]:
    """Merge per-pin `(cyc, pin, val)` events into `(cyc, ext_oe, ext_val, ext_low)`."""
    oe_mask = 0
    for p in pins:
        oe_mask |= 1 << p
    cur_val = oe_mask  # idle HIGH
    events: List[Tuple[int, int, int, int]] = [(0, oe_mask, cur_val, 0)]
    sorted_tr = sorted(all_transitions, key=lambda x: x[0])
    i = 0
    while i < len(sorted_tr):
        c = sorted_tr[i][0]
        while i < len(sorted_tr) and sorted_tr[i][0] == c:
            _, pin, val = sorted_tr[i]
            if val:
                cur_val |= 1 << pin
            else:
                cur_val &= ~(1 << pin)
            i += 1
        events.append((c, oe_mask, cur_val, 0))
    return events


def check_tx_0x55_strict(
    trace: Sequence[Tuple[int, int, int]],
    *,
    tx_pin: int,
    period_clks: int,
    max_tol_clks: int = 2,
) -> Tuple[bool, int, str]:
    """Strict oracle: exact 10 transitions of 0x55 within +/-max_tol_clks of first edge + valid OE."""
    if not trace:
        return False, 999, "empty TX trace"
    for cyc, _out_v, oe_v in trace:
        if ((oe_v >> tx_pin) & 1) != 1:
            return False, 999, f"TX OE dropped at cyc={cyc}"
    edges: List[int] = []
    prev_v = (trace[0][1] >> tx_pin) & 1
    if prev_v != 1:
        return False, 999, f"TX did not idle HIGH at start (v={prev_v})"
    for cyc, out_v, _oe_v in trace[1:]:
        v = (out_v >> tx_pin) & 1
        if v != prev_v:
            edges.append(cyc)
            prev_v = v
    if len(edges) != 10:
        return False, 999, f"expected 10 transitions for 0x55, got {len(edges)}"
    e0 = edges[0]
    disps = [abs((edges[k] - e0) - k * period_clks) for k in range(10)]
    max_d = max(disps)
    if max_d > max_tol_clks:
        return False, max_d, f"max TX displacement {max_d} > {max_tol_clks} clks (disps={disps})"
    return True, max_d, "ok"


def decode_and_check_tx_burst(
    trace: Sequence[Tuple[int, int, int]],
    *,
    tx_pin: int,
    period_clks: int,
    expected_bytes: Sequence[int],
    max_tol_clks: int = 2,
) -> Tuple[bool, int, str]:
    """Strict oracle for simultaneous multi-byte back-to-back UART TX burst."""
    if not trace:
        return False, 999, "empty TX trace"
    for cyc, _out_v, oe_v in trace:
        if ((oe_v >> tx_pin) & 1) != 1:
            return False, 999, f"TX OE dropped at cyc={cyc}"

    def _val_at(c: int) -> int:
        v = (trace[0][1] >> tx_pin) & 1
        for cyc, out_v, _ in trace:
            if cyc > c:
                break
            v = (out_v >> tx_pin) & 1
        return v

    # Extract all transitions on tx_pin
    all_edges: List[Tuple[int, int]] = []
    prev_v = (trace[0][1] >> tx_pin) & 1
    for cyc, out_v, _ in trace[1:]:
        v = (out_v >> tx_pin) & 1
        if v != prev_v:
            all_edges.append((cyc, v))
            prev_v = v

    if not all_edges or all_edges[0][1] != 0:
        return False, 999, "no initial start-bit falling edge"

    decoded: List[int] = []
    max_edge_err = 0
    search_from = all_edges[0][0]
    for b_idx, exp_b in enumerate(expected_bytes):
        # Find start-bit falling edge >= search_from
        start_c: Optional[int] = None
        for ec, ev in all_edges:
            if ec >= search_from and ev == 0:
                start_c = ec
                break
        if start_c is None:
            return False, 999, f"missing start bit for byte {b_idx}"

        # Decode 8 data bits at exact mid-bit + stop bit
        val = 0
        for k in range(8):
            sc = int(round(start_c + (1.5 + k) * period_clks))
            val |= (_val_at(sc) & 1) << k
        stop_c = int(round(start_c + 9.5 * period_clks))
        if _val_at(stop_c) != 1:
            return False, 999, f"stop bit framing error on byte {b_idx}"
        decoded.append(val)

        # Verify every transition inside this byte lies within +/-max_tol_clks of ideal k*P
        bits = [0] + [(exp_b >> k) & 1 for k in range(8)] + [1]
        exp_edge_ks = [k for k in range(1, 10) if bits[k] != bits[k - 1]]
        frame_edges = [ec for ec, _ in all_edges if start_c < ec < start_c + int(round(9.6 * period_clks))]
        if len(frame_edges) != len(exp_edge_ks):
            return False, 999, f"byte {b_idx}: expected {len(exp_edge_ks)} internal edges, got {len(frame_edges)}"
        for ec, ek in zip(frame_edges, exp_edge_ks):
            err = abs((ec - start_c) - ek * period_clks)
            max_edge_err = max(max_edge_err, err)
            if err > max_tol_clks:
                return False, max_edge_err, f"byte {b_idx} edge k={ek}: disp={err} > {max_tol_clks}"

        search_from = start_c + int(round(9.5 * period_clks))

    if decoded != list(expected_bytes):
        return False, max_edge_err, f"TX burst mismatch: got {decoded} != {list(expected_bytes)}"
    return True, max_edge_err, "ok"


def check_rx_samples_in_windows(
    sample_cycs: Sequence[int],
    windows_per_byte: Sequence[Sequence[Tuple[int, int]]],
    *,
    sync_latency: int = 2,
    is_dpll: bool = False,
) -> Tuple[bool, str]:
    """Verify every data bit sample instant (in external wire coordinates) is strictly inside its bit window."""
    n_bytes = len(windows_per_byte)
    if is_dpll:
        # DPLL logs 10 samples per contiguous byte: start(0), d0..d7(1..8), stop(9)
        if len(sample_cycs) < n_bytes * 10 - 1:
            return False, f"DPLL sample count {len(sample_cycs)} < expected {n_bytes * 10 - 1}"
        data_cycs: List[int] = []
        for b_i in range(n_bytes):
            data_cycs.extend(sample_cycs[b_i * 10 + 1 : b_i * 10 + 9])
    else:
        if len(sample_cycs) != n_bytes * 8:
            return False, f"barrel sample count {len(sample_cycs)} != expected {n_bytes * 8}"
        data_cycs = list(sample_cycs)

    idx = 0
    for b_i, wins in enumerate(windows_per_byte):
        for k_b, (w_lo, w_hi) in enumerate(wins):
            ext_c = data_cycs[idx] - sync_latency
            if not (w_lo <= ext_c < w_hi):
                return (
                    False,
                    f"byte {b_i} bit {k_b}: ext_sample={ext_c} outside [{w_lo}, {w_hi})",
                )
            idx += 1
    return True, "ok"


# =============================================================================
# Part 1: Native Full-Duplex UART (49 Periods 12..60, Auto & Forced 0123)
# =============================================================================
def _run_one_duplex_period(args: Tuple[int, Optional[List[int]], bool, Path]) -> Dict[str, Any]:
    period_clks, wheel_override, is_burst, vvp_path = args
    br = CLOCK_HZ / float(period_clks)
    cfg = SuperoptConfig(uart_abs_edge=True)
    proto = compile_file(
        str(_EX_DIR / "uart_fd.bproto"),
        bitrate_override=br,
        strict_rate_tol_pct=2.0,
        wheel_override=wheel_override,
        superopt=True,
        superopt_config=cfg,
    )

    if is_burst:
        tx_bytes = [0x55, 0xA3, 0x3C, 0x96]
        rx_bytes = [0xC7, 0x5A, 0x81, 0xE4]
    else:
        tx_bytes = [0x55]
        rx_bytes = [0xA6]

    # Deterministic varied start phase across periods to exercise all wheel alignments
    start_cyc = 40 + (period_clks % 7)
    tr, wins, rx_end = build_exact_uart_rx_channel(
        pin=1,
        data_bytes=rx_bytes,
        period_clks=float(period_clks),
        start_cyc=start_cyc,
    )
    events = merge_pin_transitions([1], tr)
    run_clks = max(rx_end, int(math.ceil((10 * len(tx_bytes) + 6) * period_clks)) + 160)
    read_addrs = [D.thr_csr(1, D.T_RXDATA)] * len(rx_bytes)

    res = run_uart_live_rtl(
        proto,
        run_clks=run_clks,
        tx_prefill={0: tx_bytes},
        wire_events=events,
        read_addrs=read_addrs,
        trace_mask=0x03,
        vvp_path=vvp_path,
    )

    max_tol = 1 if wheel_override is None else 2
    if is_burst:
        tx_ok, max_d, tx_msg = decode_and_check_tx_burst(
            res["trace"],
            tx_pin=0,
            period_clks=period_clks,
            expected_bytes=tx_bytes,
            max_tol_clks=max_tol,
        )
    else:
        tx_ok, max_d, tx_msg = check_tx_0x55_strict(
            res["trace"],
            tx_pin=0,
            period_clks=period_clks,
            max_tol_clks=max_tol,
        )

    # Also verify RX pin OE is never driven by chip (uio_oe[1] == 0)
    rx_oe_ok = all(((oe_v >> 1) & 1) == 0 for _, _, oe_v in res["trace"])
    got_rx = [v & 0xFF for _, v in res["reads"]]
    rx_byte_ok = got_rx == rx_bytes
    rx_samp_cycs = [c for c, _ in res["barrel_samps"][1]]
    rx_win_ok, rx_win_msg = check_rx_samples_in_windows(rx_samp_cycs, wins, is_dpll=False)

    ok = (
        res["cont_viol"] == 0
        and tx_ok
        and rx_oe_ok
        and rx_byte_ok
        and rx_win_ok
    )
    return {
        "period": period_clks,
        "wheel": list(proto.wheel),
        "burst": is_burst,
        "ok": ok,
        "tx_ok": tx_ok,
        "max_tx_disp": max_d,
        "tx_msg": tx_msg,
        "rx_byte_ok": rx_byte_ok,
        "rx_win_ok": rx_win_ok,
        "rx_win_msg": rx_win_msg,
        "got_rx": got_rx,
        "expected_rx": rx_bytes,
    }


def run_duplex_49_sweep(
    *,
    wheel_override: Optional[List[int]] = None,
    is_burst: bool = False,
    max_workers: int = 4,
) -> Dict[str, Any]:
    vvp_path = _get_vvp_binary()
    jobs = [(p, wheel_override, is_burst, vvp_path) for p in range(12, 61)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=max_workers) as pool:
        rows = list(pool.map(_run_one_duplex_period, jobs))
    passed = sum(1 for r in rows if r["ok"])
    max_disp = max(r["max_tx_disp"] for r in rows)
    failures = [r for r in rows if not r["ok"]]
    return {
        "passed": passed,
        "total": len(rows),
        "max_tx_disp": max_disp,
        "failures": failures,
        "rows": rows,
    }


# =============================================================================
# Part 2: 4-Way Simultaneous UART RX Benchmark (Clean / Drift / 35% / 45% Jitter)
# =============================================================================
def make_4way_uart_rx_bproto(periods: Sequence[int]) -> str:
    lines = [
        "protocol UART_4RX {",
        "    clock 60 MHz;",
        "    pins {",
        "        rx0: uio[0] input;",
        "        rx1: uio[1] input;",
        "        rx2: uio[2] input;",
        "        rx3: uio[3] input;",
        "    }",
    ]
    for i, p in enumerate(periods):
        br = CLOCK_HZ / float(p)
        lines.append(f"    thread uart_rx{i} [mode=rx, bits=8, order=lsb, autopush, oversample=10] {{")
        lines.append("        loop {")
        lines.append(f"            wait_low rx{i};")
        lines.append("            delay 13 ticks;")
        lines.append("            repeat 8 {")
        lines.append(f"                at_rate {br:.6f} Hz {{")
        lines.append(f"                    shift_in rx{i};")
        lines.append("                }")
        lines.append("            }")
        lines.append(f"            wait_high rx{i};")
        lines.append("        }")
        lines.append("    }")
    lines.append("}")
    return "\n".join(lines)


def generate_4way_benchmark_groups(
    seeds: Dict[str, int],
    *,
    groups_per_bucket: int = 80,
    period_lo: int = 20,
    period_hi: int = 60,
    drift_max_pct: float = 4.0,
) -> Dict[str, List[Dict[str, Any]]]:
    """Generate deterministic 4-bucket random 4-way UART RX groups (periods, bytes, phases, drift/jitter)."""
    out: Dict[str, List[Dict[str, Any]]] = {}
    bucket_params = {
        "clean": (0.0, 0.0),
        "drift": (drift_max_pct, 0.0),
        "jit35": (0.0, 35.0),
        "jit45": (0.0, 45.0),
    }
    for bname, (dp_max, jp_ui) in bucket_params.items():
        rng = random.Random(seeds[bname])
        groups: List[Dict[str, Any]] = []
        for g_idx in range(groups_per_bucket):
            periods = [rng.randint(period_lo, period_hi) for _ in range(4)]
            data_bytes = [rng.randint(0, 255) for _ in range(4)]
            start_cycs = [40 + rng.randint(0, 23) for _ in range(4)]
            drifts = [
                rng.choice([-1.0, 1.0]) * rng.uniform(0.5 * dp_max, dp_max) if dp_max > 0.0 else 0.0
                for _ in range(4)
            ]
            lane_seeds = [rng.randint(1, 2**31 - 1) for _ in range(4)]
            groups.append(
                {
                    "bucket": bname,
                    "group_idx": g_idx,
                    "periods": periods,
                    "bytes": data_bytes,
                    "start_cycs": start_cycs,
                    "drifts": drifts,
                    "jitter_pct_ui": jp_ui,
                    "lane_seeds": lane_seeds,
                }
            )
        out[bname] = groups
    return out


def _compile_uniform_0123_baseline(src: str) -> CompiledProtocol:
    """Compile optimal centered uniform-bit 4-way RX on equal [0,1,2,3] wheel (100% admitted)."""
    from v02.compiler import backend as _be
    from v02.compiler.frontend import parse_bproto
    from v02.compiler.ir import lower_protocol, validate_pins
    from v02.compiler.lut_synth import synthesize_frontend
    from v02.compiler.superopt import (
        _make_wheel_solution,
        _synthesize_superopt_rx_thread,
        detect_async_rx_pattern,
    )

    ast = parse_bproto(src, "<baseline_4rx>")
    pins = validate_pins(ast, src)
    tids = {td.name: i for i, td in enumerate(ast.threads)}
    fe = synthesize_frontend(ast, pins, tids, src)
    pir = lower_protocol(ast, fe, pins, tids, src)
    wheel = [0, 1, 2, 3]
    wsol = _make_wheel_solution(wheel, {t: 0 for t in range(4)}, [0, 1, 2, 3])
    compiled_threads: Dict[int, Any] = {}
    for tid in range(4):
        tir = pir.threads[tid]
        pat = detect_async_rx_pattern(tir, ast.clock_hz, ast.bitrate_hz)
        assert pat is not None
        p_clks = ast.clock_hz / pat.target_hz
        bs = max(3, int(round(p_clks / 4.0)))
        eps = bs * 4.0 - p_clks
        s_init = max(2, int(round((1.5 * p_clks - 1.5 - 3.5 * eps) / 4.0)))
        st = _synthesize_superopt_rx_thread(
            tir,
            pat,
            wsol,
            div=0,
            bit_slots=bs,
            init_slots=s_init,
            early_stop_rearm=True,
            clock_hz=ast.clock_hz,
        )
        assert st is not None
        compiled_threads[tid] = _be._encode_thread(tir, st, pir)
    return _be._assemble_compiled_protocol(pir, "<baseline_4rx>", wsol, compiled_threads, [])


def _eval_one_4way_group_rtl(args: Tuple[Dict[str, Any], str, Path]) -> Dict[str, Any]:
    grp, mode, vvp_path = args
    periods = grp["periods"]
    data_bytes = grp["bytes"]
    start_cycs = grp["start_cycs"]
    drifts = grp["drifts"]
    jp = grp["jitter_pct_ui"]
    lane_seeds = grp["lane_seeds"]

    src = make_4way_uart_rx_bproto(periods)
    try:
        if mode == "baseline_0123":
            proto = _compile_uniform_0123_baseline(src)
        elif mode == "abs_edge_0123":
            proto = compile_protocol(
                src,
                wheel_override=[0, 1, 2, 3],
                superopt=True,
                superopt_config=SuperoptConfig(uart_abs_edge=True, enable_z3_gate=False, enable_rtc_gate=False),
            )
        elif mode == "abs_edge_auto":
            proto = compile_protocol(
                src,
                superopt=True,
                superopt_config=SuperoptConfig(uart_abs_edge=True, enable_z3_gate=False, enable_rtc_gate=False),
            )
        elif mode == "hybrid_2dpll":
            proto = compile_protocol(
                src,
                superopt=True,
                superopt_config=SuperoptConfig(uart_4rx_dpll=True, enable_z3_gate=False, enable_rtc_gate=False),
            )
        else:
            raise ValueError(f"unknown mode {mode}")
    except Exception as exc:
        return {
            "group_ok": False,
            "lanes_ok": 0,
            "lanes_byte_ok_win_fail": 0,
            "lanes_both_fail": 4,
            "admitted": False,
            "error": str(exc),
        }

    # Build 4 simultaneous external RX waveforms
    all_tr: List[Tuple[int, int, int]] = []
    wins_by_tid: Dict[int, List[List[Tuple[int, int]]]] = {}
    max_end = 400
    for tid in range(4):
        lrng = random.Random(lane_seeds[tid])
        tr, wins, end_c = build_exact_uart_rx_channel(
            pin=tid,
            data_bytes=[data_bytes[tid]],
            period_clks=float(periods[tid]),
            start_cyc=start_cycs[tid],
            drift_pct=drifts[tid],
            jitter_pct_ui=jp,
            jitter_mode="full_edge",
            rng=lrng,
        )
        all_tr.extend(tr)
        wins_by_tid[tid] = wins
        max_end = max(max_end, end_c)

    events = merge_pin_transitions([0, 1, 2, 3], all_tr)
    read_addrs = [D.thr_csr(tid, D.T_RXDATA) for tid in range(4)]

    res = run_uart_live_rtl(
        proto,
        run_clks=max_end,
        wire_events=events,
        read_addrs=read_addrs,
        trace_mask=0,
        vvp_path=vvp_path,
    )

    u_meta = proto.metadata.get("uart_8n1_opt", {})
    dpll_tids: List[int] = list(u_meta.get("dpll_tids", []))
    dpll_unit_by_tid = {tid: u for u, tid in enumerate(dpll_tids)}

    lanes_ok = 0
    lanes_byte_ok_win_fail = 0
    lanes_both_fail = 0
    for tid in range(4):
        got_byte = res["reads"][tid][1] & 0xFF
        byte_ok = got_byte == data_bytes[tid]
        if tid in dpll_unit_by_tid:
            u = dpll_unit_by_tid[tid]
            sc = [c for c, _ in res["dpll_samps"][u]]
            win_ok, _ = check_rx_samples_in_windows(sc, wins_by_tid[tid], is_dpll=True)
        else:
            sc = [c for c, _ in res["barrel_samps"][tid]]
            win_ok, _ = check_rx_samples_in_windows(sc, wins_by_tid[tid], is_dpll=False)
        if byte_ok and win_ok:
            lanes_ok += 1
        elif byte_ok and not win_ok:
            lanes_byte_ok_win_fail += 1
        else:
            lanes_both_fail += 1

    return {
        "group_ok": (lanes_ok == 4) and (res["cont_viol"] == 0),
        "lanes_ok": lanes_ok,
        "lanes_byte_ok_win_fail": lanes_byte_ok_win_fail,
        "lanes_both_fail": lanes_both_fail,
        "admitted": True,
    }


def run_4way_benchmark_live_rtl(
    groups_by_bucket: Dict[str, List[Dict[str, Any]]],
    modes: Sequence[str],
    *,
    max_workers: int = 4,
) -> Dict[str, Dict[str, Any]]:
    vvp_path = _get_vvp_binary()
    results: Dict[str, Dict[str, Any]] = {}
    for mode in modes:
        mode_res: Dict[str, Any] = {"buckets": {}, "total_groups_ok": 0, "total_groups": 0, "total_lanes_ok": 0, "total_lanes": 0}
        for bname, grps in groups_by_bucket.items():
            jobs = [(g, mode, vvp_path) for g in grps]
            with concurrent.futures.ThreadPoolExecutor(max_workers=max_workers) as pool:
                rows = list(pool.map(_eval_one_4way_group_rtl, jobs))
            g_ok = sum(1 for r in rows if r["group_ok"])
            l_ok = sum(r["lanes_ok"] for r in rows)
            l_bwf = sum(r["lanes_byte_ok_win_fail"] for r in rows)
            l_bf = sum(r["lanes_both_fail"] for r in rows)
            n_g = len(rows)
            n_l = n_g * 4
            mode_res["buckets"][bname] = {
                "groups_ok": g_ok,
                "groups_total": n_g,
                "lanes_ok": l_ok,
                "lanes_total": n_l,
                "lanes_byte_ok_win_fail": l_bwf,
                "lanes_both_fail": l_bf,
            }
            mode_res["total_groups_ok"] += g_ok
            mode_res["total_groups"] += n_g
            mode_res["total_lanes_ok"] += l_ok
            mode_res["total_lanes"] += n_l
        results[mode] = mode_res
    return results


# =============================================================================
# Pytest Verification Tests (Live Frozen 5c15dbb RTL)
# =============================================================================
def test_01_duplex_49_periods_auto_wheel_live_rtl():
    """All 49 integer periods (12..60 clks) pass strict TX+RX oracle in automatic wheel."""
    res = run_duplex_49_sweep(wheel_override=None, is_burst=False)
    assert res["passed"] == 49, f"Auto duplex failed: {res['passed']}/49, failures={res['failures'][:3]}"
    assert res["max_tx_disp"] <= 1, f"Auto max TX disp {res['max_tx_disp']} > 1 clk"


def test_02_duplex_49_periods_forced_0123_live_rtl():
    """All 49 integer periods (12..60 clks) pass strict TX+RX oracle on forced [0,1,2,3]."""
    res = run_duplex_49_sweep(wheel_override=[0, 1, 2, 3], is_burst=False)
    assert res["passed"] == 49, f"Forced 0123 duplex failed: {res['passed']}/49, failures={res['failures'][:3]}"
    assert res["max_tx_disp"] <= 2, f"Forced 0123 max TX disp {res['max_tx_disp']} > 2 clks"


def test_03_duplex_49_periods_4byte_burst_both_modes_live_rtl():
    """4-byte simultaneous back-to-back TX/RX burst passes 49/49 in BOTH auto and forced 0123."""
    res_auto = run_duplex_49_sweep(wheel_override=None, is_burst=True)
    assert res_auto["passed"] == 49, f"Auto 4-byte burst failed: {res_auto['passed']}/49, {res_auto['failures'][:3]}"
    assert res_auto["max_tx_disp"] <= 1

    res_0123 = run_duplex_49_sweep(wheel_override=[0, 1, 2, 3], is_burst=True)
    assert res_0123["passed"] == 49, f"Forced 0123 4-byte burst failed: {res_0123['passed']}/49, {res_0123['failures'][:3]}"
    assert res_0123["max_tx_disp"] <= 2


def test_04_4way_uart_rx_jitter_boost_live_rtl():
    """Verify 4-way simultaneous UART RX improvement under 45% jitter & drift on live frozen RTL."""
    seeds = {"clean": 1001, "drift": 1002, "jit35": 1003, "jit45": 1004}
    grps = generate_4way_benchmark_groups(seeds, groups_per_bucket=20, period_lo=20, period_hi=60)
    res = run_4way_benchmark_live_rtl(grps, ["baseline_0123", "abs_edge_0123", "hybrid_2dpll"])

    base_j45 = res["baseline_0123"]["buckets"]["jit45"]["groups_ok"]
    abs_j45 = res["abs_edge_0123"]["buckets"]["jit45"]["groups_ok"]
    dpll_j45 = res["hybrid_2dpll"]["buckets"]["jit45"]["groups_ok"]

    assert res["hybrid_2dpll"]["buckets"]["clean"]["groups_ok"] == 20
    assert res["hybrid_2dpll"]["buckets"]["drift"]["groups_ok"] == 20
    assert res["hybrid_2dpll"]["buckets"]["jit35"]["groups_ok"] == 20
    assert abs_j45 > base_j45, f"abs_edge_0123 ({abs_j45}) did not beat baseline ({base_j45})"
    assert dpll_j45 >= 19, f"hybrid_2dpll jit45 too low: {dpll_j45}/20 (baseline={base_j45}/20)"
    assert res["hybrid_2dpll"]["total_groups_ok"] > res["baseline_0123"]["total_groups_ok"]


def test_05_4way_hybrid_2dpll_2byte_burst_live_rtl():
    """Verify 2-byte back-to-back burst works cleanly on all 4 lanes of hybrid 2x HW-DPLL mode."""
    vvp_path = _get_vvp_binary()
    periods = [14, 19, 29, 43]
    payloads = [[0x55, 0xA3], [0x3C, 0x96], [0xC7, 0x0F], [0xE1, 0x5A]]
    proto = compile_protocol(
        make_4way_uart_rx_bproto(periods),
        superopt=True,
        superopt_config=SuperoptConfig(uart_4rx_dpll=True),
    )
    assert proto.wheel == [2, 3, 0, 2, 3, 1]
    assert len(proto.dplls) == 2

    all_tr: List[Tuple[int, int, int]] = []
    wins_by_tid: Dict[int, List[List[Tuple[int, int]]]] = {}
    max_end = 500
    for tid in range(4):
        tr, wins, end_c = build_exact_uart_rx_channel(
            pin=tid,
            data_bytes=payloads[tid],
            period_clks=float(periods[tid]),
            start_cyc=45 + 5 * tid,
            drift_pct=2.0 if tid % 2 == 0 else -2.0,
            jitter_pct_ui=30.0,
            jitter_mode="half_ui",
            rng=random.Random(700 + tid),
        )
        all_tr.extend(tr)
        wins_by_tid[tid] = wins
        max_end = max(max_end, end_c)

    events = merge_pin_transitions([0, 1, 2, 3], all_tr)
    read_addrs: List[int] = []
    for tid in range(4):
        read_addrs.extend([D.thr_csr(tid, D.T_RXDATA)] * 2)

    # Exercise full bit-banged Host SPI loading & readback on hybrid 2x HW-DPLL image
    res = run_uart_live_rtl(
        proto,
        run_clks=max_end,
        wire_events=events,
        read_addrs=read_addrs,
        fast_bus=False,
        vvp_path=vvp_path,
    )
    assert res["cont_viol"] == 0
    dpll_tids = proto.metadata["uart_8n1_opt"]["dpll_tids"]
    dpll_unit_by_tid = {tid: u for u, tid in enumerate(dpll_tids)}
    for tid in range(4):
        got = [res["reads"][tid * 2][1] & 0xFF, res["reads"][tid * 2 + 1][1] & 0xFF]
        assert got == payloads[tid], f"T{tid} 2-byte burst mismatch: {got} != {payloads[tid]}"
        if tid in dpll_unit_by_tid:
            sc = [c for c, _ in res["dpll_samps"][dpll_unit_by_tid[tid]]]
            ok_w, msg_w = check_rx_samples_in_windows(sc, wins_by_tid[tid], is_dpll=True)
        else:
            sc = [c for c, _ in res["barrel_samps"][tid]]
            ok_w, msg_w = check_rx_samples_in_windows(sc, wins_by_tid[tid], is_dpll=False)
        assert ok_w, f"T{tid} window check failed: {msg_w}"


def test_06_non_uart_unaffected_by_opt_in_flag():
    """Enabling uart_abs_edge on non-UART protocols falls back cleanly with zero regressions."""
    spi_proto = compile_file(
        str(_EX_DIR / "spi_mode0.bproto"),
        superopt=True,
        superopt_config=SuperoptConfig(uart_abs_edge=True),
    )
    assert "uart_8n1_opt" not in spi_proto.metadata
    assert spi_proto.wheel == [0, 1, 2, 3]


# =============================================================================
# Standalone Full 320-Group + 320-Group Holdout Benchmark Runner
# =============================================================================
def run_full_benchmark(save_json: Optional[str] = None) -> Dict[str, Any]:
    t0 = time.perf_counter()
    print("=== Part 1: Native Full-Duplex 8N1 UART (49 Periods 12..60 clks, Live Frozen RTL) ===")
    d_auto = run_duplex_49_sweep(wheel_override=None, is_burst=False)
    d_0123 = run_duplex_49_sweep(wheel_override=[0, 1, 2, 3], is_burst=False)
    b_auto = run_duplex_49_sweep(wheel_override=None, is_burst=True)
    b_0123 = run_duplex_49_sweep(wheel_override=[0, 1, 2, 3], is_burst=True)
    print(f"  Single-byte (0x55) Auto wheel : {d_auto['passed']}/{d_auto['total']} (max TX disp = {d_auto['max_tx_disp']} clk)")
    print(f"  Single-byte (0x55) Forced 0123: {d_0123['passed']}/{d_0123['total']} (max TX disp = {d_0123['max_tx_disp']} clks)")
    print(f"  4-byte burst Auto wheel       : {b_auto['passed']}/{b_auto['total']} (max TX disp = {b_auto['max_tx_disp']} clk)")
    print(f"  4-byte burst Forced 0123      : {b_0123['passed']}/{b_0123['total']} (max TX disp = {b_0123['max_tx_disp']} clks)")

    modes = ["baseline_0123", "abs_edge_0123", "abs_edge_auto", "hybrid_2dpll"]

    print("\n=== Part 2A: 4-Way Simultaneous UART RX — Primary 320 Groups (1,280 Lanes, Live RTL) ===")
    primary_seeds = {"clean": 2026031201, "drift": 2026031202, "jit35": 2026031203, "jit45": 2026031204}
    primary_groups = generate_4way_benchmark_groups(primary_seeds, groups_per_bucket=80, period_lo=20, period_hi=60)
    primary_res = run_4way_benchmark_live_rtl(primary_groups, modes)
    _print_4way_table("Primary 320-group", primary_res, modes)

    print("\n=== Part 2B: 4-Way Simultaneous UART RX — Fresh Unseen Holdout 320 Groups (1,280 Lanes, Live RTL) ===")
    holdout_seeds = {"clean": 17045853267, "drift": 1447639287, "jit35": 770943503, "jit45": 730148751}
    holdout_groups = generate_4way_benchmark_groups(holdout_seeds, groups_per_bucket=80, period_lo=20, period_hi=60)
    holdout_res = run_4way_benchmark_live_rtl(holdout_groups, modes)
    _print_4way_table("Holdout 320-group", holdout_res, modes)

    elapsed = time.perf_counter() - t0
    print(f"\nCompleted full live frozen-RTL verification in {elapsed:.1f}s")

    summary = {
        "duplex_auto": {k: d_auto[k] for k in ("passed", "total", "max_tx_disp")},
        "duplex_0123": {k: d_0123[k] for k in ("passed", "total", "max_tx_disp")},
        "burst4_auto": {k: b_auto[k] for k in ("passed", "total", "max_tx_disp")},
        "burst4_0123": {k: b_0123[k] for k in ("passed", "total", "max_tx_disp")},
        "primary_320": primary_res,
        "holdout_320": holdout_res,
        "elapsed_s": round(elapsed, 2),
    }
    if save_json:
        Path(save_json).write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def _print_4way_table(title: str, res: Dict[str, Dict[str, Any]], modes: Sequence[str]) -> None:
    hdr = f"{'Mode':16s} | {'Clean':9s} | {'Drift':9s} | {'35% Jit':9s} | {'45% Jit':9s} | {'Groups':10s} | {'Lanes':12s}"
    print(f"  [{title}]")
    print("  " + hdr)
    print("  " + "-" * len(hdr))
    for m in modes:
        r = res[m]
        b = r["buckets"]
        print(
            f"  {m:16s} | "
            f"{b['clean']['groups_ok']:2d}/{b['clean']['groups_total']:2d}     | "
            f"{b['drift']['groups_ok']:2d}/{b['drift']['groups_total']:2d}     | "
            f"{b['jit35']['groups_ok']:2d}/{b['jit35']['groups_total']:2d}     | "
            f"{b['jit45']['groups_ok']:2d}/{b['jit45']['groups_total']:2d}     | "
            f"{r['total_groups_ok']:3d}/{r['total_groups']:3d}    | "
            f"{r['total_lanes_ok']:4d}/{r['total_lanes']:4d}"
        )


if __name__ == "__main__":
    out_path = sys.argv[1] if len(sys.argv) > 1 else None
    run_full_benchmark(save_json=out_path)
