"""
BRAAVOS v0.3.8 Bounded Adversarial VLIW Superoptimizer (`--superopt`) Test & Live Frozen-RTL Suite.

Verifies:
  1. Backward compatibility: default `compile_protocol(..., superopt=False)` is 100% unchanged.
  2. Fail-closed safety: already-optimal protocols remain unchanged; OD/OE safety, Dual-Bound
     timing, Z3 QF_BV formal proofs, and whole-chip RTC admission gates are enforced.
  3. Adversarial physical timing gains: RX polling jitter reduction (up to 13x), sample-eye
     centering, early stop-bit re-arming, multi-bundle delay-split duty balancing, and rescue
     of baseline-infeasible standard rates & 4-port concurrent workloads.
  4. Live Frozen-RTL Closed-Loop Proofs (`iverilog` + `vvp` against unmodified
     `tt_um_lucasew0_braavos_v02` + real IHP behavioral SRAM macros via Host SPI pins only):
       - Head-to-head Baseline vs `--superopt` UART 115200 bps continuous back-to-back
         adversarial clock-drift sweep (-5.5% .. +5.5%)
       - Rescued UART 460.8 kbps & 921.6 kbps live RTL reception under drift + jitter
       - Rescued SPI Mode 0 @ 3.0 Mbps on [0,1,2,3] with balanced SCLK duty cycle
       - Live 4-Port Concurrent Heterogeneous UART RX (115.2k + 230.4k + 460.8k + 921.6k)
       - Live 4-Port Concurrent Mixed Industrial Bundle (UART 460.8k + SPI 3.0M + I2C OD 400k + NRZ 1.5M)
       - Live 4-Port Concurrent 4x 1.0 Mbps UART RX under +/-4.0% adversarial drift

Usage:
  pytest -v v02/compiler/test_superopt.py
  python3 v02/compiler/test_superopt.py   # runs full benchmark & updates v02/verif/results/superopt_v038.json
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import functools
import glob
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
from typing import Any, Dict, List, Optional, Sequence, Tuple

import pytest

_COMP_DIR = Path(__file__).resolve().parent
_V02_DIR = _COMP_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_EX_DIR = _COMP_DIR / "examples"
_SW_DIR = _V02_DIR / "sw"
_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"
_RESULTS_JSON = _V02_DIR / "verif" / "results" / "superopt_v038.json"

for _p in (str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    PinSafetyError,
    ResourceError,
    SuperoptConfig,
    TimingError,
    compile_file,
    compile_protocol,
)
from v02.compiler.cli import main as cli_main  # noqa: E402
from v02.compiler.superopt import (  # noqa: E402
    simulate_thread_words,
    superopt_multigear_bitrate_table,
)


# =============================================================================
# Reusable Benchmark `.bproto` Specifications (Single-Port & 4-Port Concurrent)
# =============================================================================
SPI_3MHZ_BPROTO = """
protocol SPI_MODE0_3MHZ {
    clock 60 MHz;
    bitrate 3000000 bps;

    pins {
        mosi: uio[0] push_pull init=0;
        sclk: uio[1] push_pull init=0;
        miso: uio[2] input;
        csn:  uio[3] push_pull init=1;
    }

    thread spi_master [mode=txrx, bits=8, order=msb] {
        drive csn=0;
        do {
            pull;
            repeat 8 {
                at_rate bitrate {
                    drive sclk=0; shift_out mosi;
                    drive sclk=1; shift_in miso;
                }
            }
            drive sclk=0;
            push;
        } while tx_not_empty;
        drive csn=1;
        halt;
    }
}
"""

I2C_400KHZ_BPROTO = """
protocol I2C_OD_400KHZ {
    clock 60 MHz;
    bitrate 400 kHz;

    pins {
        sda: uio[0] open_drain;
        scl: uio[1] open_drain;
    }

    thread i2c_ctrl [mode=txrx, tx_bits=8, rx_bits=1, order=msb] {
        pulse sda=0 for 1 tick; drive scl=0;
        do {
            pull;
            repeat 8 {
                at_rate bitrate { drive scl=0; shift_out sda; release scl; wait_high scl; drive scl=0; }
            }
            release sda; drive scl=0; release scl; wait_high scl;
            shift_in sda;
            drive scl=0; push;
        } while tx_not_empty;
        drive sda=0; drive scl=0; release scl; wait_high scl; release sda; halt;
    }
}
"""

QUAD_UART_HETERO_BPROTO = """
protocol QUAD_UART_HETERO_RX {
    clock 60 MHz;

    pins {
        rx0: uio[0] input;
        rx1: uio[1] input;
        rx2: uio[2] input;
        rx3: uio[3] input;
    }

    thread uart_115k [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop { wait_low rx0; delay 13 ticks; repeat 8 { at_rate 115200 bps { shift_in rx0; } } wait_high rx0; }
    }
    thread uart_230k [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop { wait_low rx1; delay 13 ticks; repeat 8 { at_rate 230400 bps { shift_in rx1; } } wait_high rx1; }
    }
    thread uart_460k [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop { wait_low rx2; delay 13 ticks; repeat 8 { at_rate 460800 bps { shift_in rx2; } } wait_high rx2; }
    }
    thread uart_921k [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop { wait_low rx3; delay 13 ticks; repeat 8 { at_rate 921600 bps { shift_in rx3; } } wait_high rx3; }
    }
}
"""

QUAD_UART_1MBPS_BPROTO = """
protocol QUAD_UART_1MBPS_RX {
    clock 60 MHz;
    bitrate 1000000 bps;

    pins {
        rx0: uio[0] input;
        rx1: uio[1] input;
        rx2: uio[2] input;
        rx3: uio[3] input;
    }

    thread u0 [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop { wait_low rx0; delay 13 ticks; repeat 8 { at_rate bitrate { shift_in rx0; } } wait_high rx0; }
    }
    thread u1 [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop { wait_low rx1; delay 13 ticks; repeat 8 { at_rate bitrate { shift_in rx1; } } wait_high rx1; }
    }
    thread u2 [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop { wait_low rx2; delay 13 ticks; repeat 8 { at_rate bitrate { shift_in rx2; } } wait_high rx2; }
    }
    thread u3 [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop { wait_low rx3; delay 13 ticks; repeat 8 { at_rate bitrate { shift_in rx3; } } wait_high rx3; }
    }
}
"""

MIXED_4PORT_IND_BPROTO = """
protocol MIXED_4PORT_INDUSTRIAL {
    clock 60 MHz;

    pins {
        urx:  uio[0] input;
        mosi: uio[1] push_pull init=0;
        sclk: uio[2] push_pull init=0;
        miso: uio[3] input;
        sda:  uio[4] open_drain;
        scl:  uio[5] open_drain;
        nrz:  uio[6] push_pull init=0;
    }

    thread uart_rx [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop { wait_low urx; delay 13 ticks; repeat 8 { at_rate 460800 bps { shift_in urx; } } wait_high urx; }
    }

    thread spi_m [mode=txrx, bits=8, order=msb] {
        do {
            pull;
            repeat 8 {
                at_rate 3000000 bps {
                    drive sclk=0; shift_out mosi;
                    drive sclk=1; shift_in miso;
                }
            }
            drive sclk=0; push;
        } while tx_not_empty;
        halt;
    }

    thread i2c_m [mode=txrx, tx_bits=8, rx_bits=1, order=msb] {
        pulse sda=0 for 1 tick; drive scl=0;
        do {
            pull;
            repeat 8 {
                at_rate 400 kHz { drive scl=0; shift_out sda; release scl; wait_high scl; drive scl=0; }
            }
            release sda; drive scl=0; release scl; wait_high scl; shift_in sda; drive scl=0; push;
        } while tx_not_empty;
        drive sda=0; drive scl=0; release scl; wait_high scl; release sda; halt;
    }

    thread nrz_tx [mode=tx, bits=8, order=msb] {
        pull;
        repeat 8 {
            at_rate 1500000 bps {
                shift_out nrz;
            }
        }
        halt;
    }
}
"""


# =============================================================================
# Live Frozen-RTL Harness (`iverilog` + `vvp` against `tt_um_lucasew0_braavos_v02`)
# =============================================================================
_TB_LIVE_RTL_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_superopt_live ();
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

  // Host SPI Mode 0 tasks matching src/braavos_host_spi.v (ui_in[7]=SCK, [6]=CSN, [5]=MOSI, uo_out[7]=MISO)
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

  // Dynamic testbench buffers
  reg [1023:0] init_file;
  reg [1023:0] wave_file;
  reg [1023:0] read_file;
  reg [1023:0] trace_file;
  integer      run_clks;
  integer      od_mask;
  integer      trace_mask;

  integer      fd, r, cyc, od_viol, cont_viol;
  reg [15:0]   cmd_addr, cmd_data, rval;

  // Event queue for external wire stimulus (up to 4096 transitions)
  integer      ev_cyc [0:4095];
  reg [7:0]    ev_oe  [0:4095];
  reg [7:0]    ev_val [0:4095];
  reg [7:0]    ev_low [0:4095];
  integer      ev_cnt, ev_idx;

  integer      t_ev_cyc, t_oe, t_val, t_low;
  integer      trace_fd;
  reg          mon_en;
  integer      mon_cyc;
  reg [7:0]    prev_out, prev_oe;

  // Continuous cycle-exact pin, OD-safety, and contention monitor (captures from G_CTRL start)
  always @(posedge clk) begin
    if (mon_en) begin
      #1;
      if (((uio_oe & uio_out) & od_mask[7:0]) != 8'd0)
        od_viol = od_viol + 1;
      if (uio_contention != 8'd0)
        cont_viol = cont_viol + 1;
      if (trace_fd != 0 && trace_mask != 0) begin
        if (mon_cyc == 0 || ((uio_out & trace_mask[7:0]) !== prev_out) || ((uio_oe & trace_mask[7:0]) !== prev_oe)) begin
          prev_out = uio_out & trace_mask[7:0];
          prev_oe  = uio_oe  & trace_mask[7:0];
          $fwrite(trace_fd, "%0d %02x %02x\n", mon_cyc, prev_out, prev_oe);
        end
      end
      mon_cyc = mon_cyc + 1;
    end
  end

  initial begin
    ena         = 1'b1;
    rst_n       = 1'b0;
    ui_in       = 8'h40; // CSN = 1
    uio_ext_low = 8'h00;
    uio_ext_oe  = 8'h00;
    uio_ext_val = 8'h00;
    run_clks    = 2000;
    od_mask     = 0;
    trace_mask  = 0;
    od_viol     = 0;
    cont_viol   = 0;
    ev_cnt      = 0;
    ev_idx      = 0;
    trace_fd    = 0;
    mon_en      = 1'b0;
    mon_cyc     = 0;

    if (!$value$plusargs("RUN_CLKS=%d", run_clks)) run_clks = 2000;
    if (!$value$plusargs("OD_MASK=%h", od_mask)) od_mask = 0;
    if (!$value$plusargs("TRACE_MASK=%h", trace_mask)) trace_mask = 0;

    // Load wire events if provided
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

    // Reset DUT
    repeat (10) @(posedge clk);
    rst_n = 1'b1;
    repeat (6) @(posedge clk);

    // Apply initial external pin state (event at cycle 0) before starting threads
    while (ev_idx < ev_cnt && ev_cyc[ev_idx] <= 0) begin
      uio_ext_oe  = ev_oe[ev_idx];
      uio_ext_val = ev_val[ev_idx];
      uio_ext_low = ev_low[ev_idx];
      ev_idx = ev_idx + 1;
    end

    // Load compiled protocol over real Host SPI interface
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
            mon_en = 1'b1;
          end
          spi_write16(cmd_addr, cmd_data);
        end
      end
      $fclose(fd);
    end
    mon_en = 1'b1;

    // Run live 60 MHz execution, driving wire events every clock
    for (cyc = 1; cyc <= run_clks; cyc = cyc + 1) begin
      while (ev_idx < ev_cnt && ev_cyc[ev_idx] <= cyc) begin
        uio_ext_oe  = ev_oe[ev_idx];
        uio_ext_val = ev_val[ev_idx];
        uio_ext_low = ev_low[ev_idx];
        ev_idx = ev_idx + 1;
      end
      @(posedge clk);
    end

    mon_en = 1'b0;
    if (trace_fd != 0) $fclose(trace_fd);

    $display("STAT od_viol=%0d cont_viol=%0d", od_viol, cont_viol);

    // Readback CSRs / RX FIFOs via real Host SPI
    if ($value$plusargs("READ_FILE=%s", read_file)) begin
      fd = $fopen(read_file, "r");
      if (fd != 0) begin
        while (!$feof(fd)) begin
          r = $fscanf(fd, "%h\n", cmd_addr);
          if (r == 1) begin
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


_VVP_BINARY_CACHE: Optional[Path] = None


def _get_live_rtl_vvp() -> Path:
    """Compile unmodified frozen `tt_um_lucasew0_braavos_v02` + IHP SRAMs once via `iverilog`."""
    global _VVP_BINARY_CACHE
    if _VVP_BINARY_CACHE is not None and _VVP_BINARY_CACHE.exists():
        return _VVP_BINARY_CACHE

    iverilog = shutil.which("iverilog")
    vvp = shutil.which("vvp")
    if not iverilog or not vvp:
        strict = os.environ.get("CI", "").strip().lower() in ("1", "true", "yes") or (
            os.environ.get("BRAAVOS_REQUIRE_RTL", "").strip().lower() in ("1", "true", "yes")
        )
        if strict:
            pytest.fail("FAIL-CLOSED (release/CI requires RTL simulator): iverilog/vvp not installed")
        pytest.skip("iverilog/vvp not installed")

    import hashlib
    tb_hash = hashlib.sha256(_TB_LIVE_RTL_VERILOG.encode("utf-8")).hexdigest()[:12]
    build_dir = Path(tempfile.gettempdir()) / "braavos_superopt_live_rtl_v038"
    build_dir.mkdir(parents=True, exist_ok=True)
    tb_path = build_dir / f"tb_superopt_live_{tb_hash}.v"
    vvp_path = build_dir / f"tb_superopt_live_{tb_hash}.vvp"
    if not vvp_path.exists():
        tb_path.write_text(_TB_LIVE_RTL_VERILOG, encoding="utf-8")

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
            tb_path,
        ]
        cmd = [
            iverilog,
            "-g2005",
            "-DFUNCTIONAL",
            "-DSIM",
            f"-I{_RTL_DIR}",
            "-o",
            str(vvp_path),
            *[str(s) for s in sources],
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if res.returncode != 0:
            raise RuntimeError(f"iverilog failed:\n{res.stdout}\n{res.stderr}")
    _VVP_BINARY_CACHE = vvp_path
    return vvp_path


def run_compiled_on_live_rtl(
    proto: CompiledProtocol,
    *,
    run_clks: int,
    tx_prefill: Optional[Dict[int, Sequence[int]]] = None,
    wire_events: Sequence[Tuple[int, int, int, int]] = (),
    read_addrs: Sequence[int] = (),
    od_mask: int = 0,
    trace_mask: int = 0,
) -> Dict[str, Any]:
    """Load `CompiledProtocol` over real Host SPI onto frozen RTL and execute `run_clks` cycles."""
    vvp_path = _get_live_rtl_vvp()
    with tempfile.TemporaryDirectory(prefix="braavos_so_run_") as tmp:
        tdir = Path(tmp)
        init_f = tdir / "init.txt"
        wave_f = tdir / "wave.txt"
        read_f = tdir / "read.txt"
        trace_f = tdir / "trace.txt"

        # Glitch-free Host SPI load sequence (matches rp2350_loader & test_compiler_rtl.py)
        init_ops: List[Tuple[int, int]] = []
        init_ops.append((D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9)))
        init_ops.append((D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5)))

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

        for crc_idx, cfg, poly, init in proto.crcs:
            cbase = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
            for k, val in enumerate(
                (cfg, poly & 0xFFFF, (poly >> 16) & 0xFFFF, init & 0xFFFF, (init >> 16) & 0xFFFF, init & 0xFFFF, (init >> 16) & 0xFFFF)
            ):
                init_ops.append((D.csr_addr(cbase + k), val & 0xFFFF))

        for idx, lut, in_cfg, cfg in proto.clcs:
            init_ops.append((D.clc_csr(idx, 0), lut & 0xFFFF))
            init_ops.append((D.clc_csr(idx, 1), in_cfg & 0xFFFF))
            init_ops.append((D.clc_csr(idx, 2), cfg & 0xFFFF))

        for rule, val, mask, act in proto.tcam_rules:
            init_ops.append((D.tcam_csr(rule, 0), val & 0xFFFF))
            init_ops.append((D.tcam_csr(rule, 1), mask & 0xFFFF))
            init_ops.append((D.tcam_csr(rule, 2), act & 0xFFFF))
        if proto.tcam_ctrl is not None:
            init_ops.append((D.csr_addr(D.TCAM_CTRL), proto.tcam_ctrl & 0xFFFF))

        for csr_off, csr_val in getattr(proto, "ext_csr_writes", ()):
            init_ops.append((D.csr_addr(csr_off), csr_val & 0xFFFF))

        if tx_prefill:
            for tid, words in sorted(tx_prefill.items()):
                for w in words:
                    init_ops.append((D.thr_csr(tid, D.T_TXDATA), w & 0xFFFF))

        # Start all active threads simultaneously
        init_ops.append((D.csr_addr(D.G_CTRL), proto.thread_mask))

        init_f.write_text("\n".join(f"{a:04x} {d:04x}" for a, d in init_ops) + "\n", encoding="utf-8")
        wave_f.write_text(
            "\n".join(f"{c} {oe:02x} {val:02x} {low:02x}" for c, oe, val, low in sorted(wire_events)) + "\n",
            encoding="utf-8",
        )
        read_f.write_text("\n".join(f"{a:04x}" for a in read_addrs) + "\n", encoding="utf-8")

        cmd = [
            "vvp",
            str(vvp_path),
            f"+INIT_FILE={init_f}",
            f"+WAVE_FILE={wave_f}",
            f"+READ_FILE={read_f}",
            f"+TRACE_FILE={trace_f}",
            f"+RUN_CLKS={run_clks}",
            f"+OD_MASK={od_mask:02x}",
            f"+TRACE_MASK={trace_mask:02x}",
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if res.returncode != 0:
            raise RuntimeError(f"vvp failed:\n{res.stdout}\n{res.stderr}")

        od_viol = -1
        cont_viol = -1
        reads: List[Tuple[int, int]] = []
        for line in res.stdout.splitlines():
            parts = line.strip().split()
            if not parts:
                continue
            if parts[0] == "STAT":
                for kv in parts[1:]:
                    k, v = kv.split("=")
                    if k == "od_viol":
                        od_viol = int(v)
                    elif k == "cont_viol":
                        cont_viol = int(v)
            elif parts[0] == "READ" and len(parts) == 3:
                try:
                    rv = int(parts[2], 16)
                except ValueError:
                    rv = -1  # Empty/uninitialized FIFO readback (X/Z)
                reads.append((int(parts[1], 16), rv))

        trace: List[Tuple[int, int, int]] = []
        if trace_mask and trace_f.exists():
            for line in trace_f.read_text(encoding="utf-8").splitlines():
                p = line.strip().split()
                if len(p) == 3:
                    trace.append((int(p[0]), int(p[1], 16), int(p[2], 16)))

        return {
            "od_viol": od_viol,
            "cont_viol": cont_viol,
            "reads": reads,
            "trace": trace,
        }


def build_uart_rx_wire_events(
    channels: Dict[int, Dict[str, Any]],
    *,
    clock_hz: float = 60_000_000.0,
) -> Tuple[List[Tuple[int, int, int, int]], int]:
    """Generate multi-channel adversarial UART wire events `(cyc, ext_oe, ext_val, ext_low)`.

    Each entry in `channels[pin_idx]` specifies:
      `{"bytes": [...], "baud": ..., "drift_pct": ..., "jitter_clks": ..., "start_cyc": ..., "seed": ...}`
    Supports back-to-back zero-gap streaming with drift & deterministic per-edge jitter.
    """
    oe_mask = 0
    for pin_idx in channels:
        oe_mask |= 1 << pin_idx

    # Collect per-pin transition schedules: (cycle, pin_idx, new_val)
    raw_transitions: List[Tuple[int, int, int]] = []
    max_end = 500
    for pin_idx, cfg in sorted(channels.items()):
        baud = float(cfg["baud"])
        drift_pct = float(cfg.get("drift_pct", 0.0))
        jit_clks = int(cfg.get("jitter_clks", 0))
        start_cyc = int(cfg.get("start_cyc", 120))
        seed = int(cfg.get("seed", 100 + pin_idx))
        data_bytes = list(cfg["bytes"])
        rng = random.Random(seed)

        t_nom = clock_hz / baud
        t_bit = t_nom / (1.0 + drift_pct / 100.0)

        # Build full bit sequence: continuous zero-gap 8N1 frames (start=0, 8 LSB-first, stop=1)
        bit_seq: List[int] = []
        for b in data_bytes:
            bit_seq.append(0)
            for k in range(8):
                bit_seq.append((b >> k) & 1)
            bit_seq.append(1)

        prev_v = 1
        for idx, bv in enumerate(bit_seq):
            if bv != prev_v:
                j = rng.randint(-jit_clks, jit_clks) if jit_clks > 0 else 0
                cyc = max(1, int(round(start_cyc + idx * t_bit)) + j)
                raw_transitions.append((cyc, pin_idx, bv))
                prev_v = bv
        end_cyc = int(math.ceil(start_cyc + (len(bit_seq) + 2) * t_bit)) + 150
        max_end = max(max_end, end_cyc)

    # Merge transitions chronologically into combined 8-bit `ext_val`
    raw_transitions.sort(key=lambda x: x[0])
    cur_val = oe_mask  # all UART RX lines idle HIGH
    events: List[Tuple[int, int, int, int]] = [(0, oe_mask, cur_val, 0)]
    i = 0
    while i < len(raw_transitions):
        c = raw_transitions[i][0]
        while i < len(raw_transitions) and raw_transitions[i][0] == c:
            _, pin_idx, bv = raw_transitions[i]
            if bv:
                cur_val |= 1 << pin_idx
            else:
                cur_val &= ~(1 << pin_idx)
            i += 1
        events.append((c, oe_mask, cur_val, 0))
    return events, max_end


def decode_spi_mode0_from_trace(
    trace: Sequence[Tuple[int, int, int]],
    *,
    mosi_pin: int,
    sclk_pin: int,
    n_bytes: int,
) -> Dict[str, Any]:
    """Decode SPI Mode 0 MOSI bytes, SCLK period, and low/high duty-cycle balance from live RTL pin trace."""
    bits: List[int] = []
    rise_cycs: List[int] = []
    fall_cycs: List[int] = []
    prev_sclk = (trace[0][1] >> sclk_pin) & 1 if trace else 0
    for cyc, out_v, _oe_v in trace[1:]:
        sclk = (out_v >> sclk_pin) & 1
        if sclk == 1 and prev_sclk == 0:
            rise_cycs.append(cyc)
            bits.append((out_v >> mosi_pin) & 1)
        elif sclk == 0 and prev_sclk == 1:
            fall_cycs.append(cyc)
        prev_sclk = sclk

    decoded: List[int] = []
    for k in range(min(n_bytes, len(bits) // 8)):
        val = 0
        for b in range(8):
            val = (val << 1) | bits[k * 8 + b]
        decoded.append(val)

    periods = [rise_cycs[i + 1] - rise_cycs[i] for i in range(len(rise_cycs) - 1)]
    high_widths = []
    low_widths = []
    for i, rc in enumerate(rise_cycs):
        # Next falling edge after rc
        next_f = [fc for fc in fall_cycs if fc > rc]
        if next_f:
            high_widths.append(next_f[0] - rc)
            if i + 1 < len(rise_cycs):
                low_widths.append(rise_cycs[i + 1] - next_f[0])

    return {
        "bytes": decoded,
        "periods": periods,
        "high_widths": high_widths,
        "low_widths": low_widths,
        "min_period": min(periods) if periods else 0,
        "max_period": max(periods) if periods else 0,
    }


def decode_i2c_od_from_trace(
    trace: Sequence[Tuple[int, int, int]],
    *,
    sda_pin: int,
    scl_pin: int,
) -> Dict[str, Any]:
    """Decode open-drain I2C START, data byte, SCL period, and STOP directly from live RTL `uio_oe` pins."""
    # Open-drain bus level: pin is LOW iff chip asserts oe=1 (since chip drives out=0 for OD)
    def _line(oe_v: int, pin: int) -> int:
        return 0 if ((oe_v >> pin) & 1) else 1

    starts = 0
    stops = 0
    bits: List[int] = []
    scl_rises: List[int] = []
    if not trace:
        return {"starts": 0, "stops": 0, "bytes": [], "scl_periods": []}
    prev_sda = _line(trace[0][2], sda_pin)
    prev_scl = _line(trace[0][2], scl_pin)
    for cyc, _out_v, oe_v in trace[1:]:
        sda = _line(oe_v, sda_pin)
        scl = _line(oe_v, scl_pin)
        if prev_scl == 1 and scl == 1:
            if prev_sda == 1 and sda == 0:
                starts += 1
            elif prev_sda == 0 and sda == 1:
                stops += 1
        if prev_scl == 0 and scl == 1:
            scl_rises.append(cyc)
            bits.append(sda)
        prev_sda, prev_scl = sda, scl

    # Every 9 bits = 8 data bits + 1 ACK bit
    decoded = []
    for k in range(len(bits) // 9):
        val = 0
        for b in range(8):
            val = (val << 1) | bits[k * 9 + b]
        decoded.append(val)
    periods = [scl_rises[i + 1] - scl_rises[i] for i in range(min(7, max(0, len(scl_rises) - 1)))]
    return {"starts": starts, "stops": stops, "bytes": decoded, "scl_periods": periods}


# =============================================================================
# 1. Backward Compatibility, CLI, & Fail-Closed Safety Tests
# =============================================================================
def test_default_compile_100pct_unchanged() -> None:
    """Default `compile_file(..., superopt=False)` must remain bit-for-bit unchanged."""
    example_paths = sorted(glob.glob(str(_EX_DIR / "*.bproto")))
    assert len(example_paths) >= 10, f"Required committed .bproto examples missing under {_EX_DIR}"
    for path in example_paths:
        c_default = compile_file(path)
        c_explicit = compile_file(path, superopt=False)
        assert c_default.wheel == c_explicit.wheel
        assert c_default.csr_writes == c_explicit.csr_writes
        assert "superopt" not in c_default.metadata
        for tid in c_default.threads:
            assert c_default.threads[tid].words32 == c_explicit.threads[tid].words32
            assert c_default.threads[tid].div == c_explicit.threads[tid].div


def test_cli_superopt_flag(capsys: pytest.CaptureFixture[str]) -> None:
    """CLI `--superopt --report` must succeed and emit superoptimizer telemetry."""
    rc = cli_main([str(_EX_DIR / "uart_fd.bproto"), "--superopt", "--report"])
    assert rc == 0
    out = capsys.readouterr().out
    assert "Bounded Adversarial Superoptimizer (--superopt)" in out
    assert "IMPROVED" in out


def test_fail_closed_already_optimal_protocols() -> None:
    """Already-optimal protocols must remain unchanged (`improved=False`) with all gates green."""
    for fname in ("eth_10baset_fd.bproto", "ws2812b.bproto", "asym_4thr_wheel.bproto", "spi_mode0.bproto", "i2c_tcam_clc.bproto"):
        p = str(_EX_DIR / fname)
        base = compile_file(p)
        opt = compile_file(p, superopt=True)
        so = opt.metadata["superopt"]
        assert so["improved"] is False, f"expected {fname} to stay fail-closed on optimal baseline"
        assert opt.wheel == base.wheel
        for tid in base.threads:
            assert opt.threads[tid].words32 == base.threads[tid].words32
        gates = so["verification_gates"]
        assert gates["dual_bound_timing_ok"] is True
        assert gates["pin_safety_od_ok"] is True
        assert gates["z3_formal_ok"] is True
        assert gates["rtc_admitted"] is True


# =============================================================================
# 2. Single-Port & Multi-Port Superoptimization Unit + Z3 + RTC Tests
# =============================================================================
def test_uart_115200_eye_centering_and_polling_jitter() -> None:
    """`--superopt` slashes UART RX polling jitter 13x (52 -> 4 clks) and centers the sampling eye."""
    opt = _cached_superopt_uart_file(None, None)
    so = opt.metadata["superopt"]
    assert so["improved"] is True
    assert so["rescued_from_infeasible"] is False

    base_rx = so["baseline_metrics"]["per_thread"]["1"]
    opt_rx = so["selected_metrics"]["per_thread"]["1"]
    assert base_rx["polling_jitter_clks"] == 52
    assert opt_rx["polling_jitter_clks"] == 4
    assert opt_rx["minimax_drift_pct"] > base_rx["minimax_drift_pct"] + 1.0
    assert opt_rx["edge_jitter_margin_pct_ui"] > base_rx["edge_jitter_margin_pct_ui"] + 5.0
    assert abs(opt_rx["eye_bias_clks"]) < abs(base_rx["eye_bias_clks"]) / 5.0
    assert opt_rx["compound_survival_pct"] >= base_rx["compound_survival_pct"]

    gates = so["verification_gates"]
    assert gates["dual_bound_timing_ok"] is True
    assert gates["functional_equiv_ok"] is True
    assert gates["z3_formal_ok"] is True
    assert gates["rtc_admitted"] is True
    assert any("qf_bv_rx_eye_t1" in t for t in gates["z3_details"]["theorems"])


def test_uart_standard_baud_sweep_rescue() -> None:
    """Baseline fails 460.8k & 921.6k under +/-2% tol; `--superopt` rescues 6/6 standard rates."""
    baud_rates = (115200, 230400, 460800, 921600, 1000000, 1500000)
    base_ok = 0
    opt_ok = 0
    rescued = []
    for br in baud_rates:
        try:
            compile_file(str(_EX_DIR / "uart_fd.bproto"), bitrate_override=br, strict_rate_tol_pct=2.0)
            base_ok += 1
        except TimingError:
            pass
        cs = _cached_superopt_uart_file(br, 2.0)
        so = cs.metadata["superopt"]
        assert so["selected_metrics"]["max_rate_err_pct"] <= 2.0 + 1e-6
        assert so["selected_metrics"]["min_adversarial_drift_pct"] >= 4.5
        assert so["verification_gates"]["z3_formal_ok"] is True
        assert so["verification_gates"]["rtc_admitted"] is True
        opt_ok += 1
        if so["rescued_from_infeasible"]:
            rescued.append(br)

    assert base_ok == 4
    assert opt_ok == 6
    assert set(rescued) == {460800, 921600}


def test_spi_3mhz_and_i2c_400khz_delay_split_rescue() -> None:
    """SPI 3.0 Mbps on [0,1,2,3] & I2C OD 400 kHz fail baseline (+/-2%) and are rescued to 0.00% error."""
    # SPI Mode 0 @ 3.0 Mbps on fixed [0,1,2,3]
    with pytest.raises(TimingError):
        compile_protocol(SPI_3MHZ_BPROTO, wheel_override=[0, 1, 2, 3], strict_rate_tol_pct=2.0)

    spi_opt = compile_protocol(
        SPI_3MHZ_BPROTO,
        wheel_override=[0, 1, 2, 3],
        strict_rate_tol_pct=2.0,
        superopt=True,
    )
    so_spi = spi_opt.metadata["superopt"]
    assert so_spi["rescued_from_infeasible"] is True
    assert so_spi["selected_metrics"]["max_rate_err_pct"] == pytest.approx(0.0, abs=1e-6)
    # Balanced 8/12 clks (duty_balance = 8/10 = 0.80) vs naive 4/16 (0.40)!
    assert so_spi["selected_metrics"]["min_duty_balance"] >= 0.79
    assert so_spi["verification_gates"]["z3_formal_ok"] is True
    assert so_spi["verification_gates"]["rtc_admitted"] is True

    # I2C OD @ 400 kHz: baseline picks d=2 flush wheel [0,1,0,2] with +1.33% error;
    # --superopt upgrades to zero-bubble d=3 wheel [0,1,2] with EXACT 0.000% error!
    i2c_base = compile_protocol(I2C_400KHZ_BPROTO, strict_rate_tol_pct=2.0)
    assert abs(i2c_base.timing_reports[0].error_pct) > 1.0
    i2c_opt = compile_protocol(I2C_400KHZ_BPROTO, strict_rate_tol_pct=2.0, superopt=True)
    so_i2c = i2c_opt.metadata["superopt"]
    assert so_i2c["improved"] is True
    assert so_i2c["selected_metrics"]["max_rate_err_pct"] == pytest.approx(0.0, abs=1e-6)
    assert so_i2c["verification_gates"]["pin_safety_od_ok"] is True
    assert so_i2c["verification_gates"]["z3_formal_ok"] is True
    assert so_i2c["verification_gates"]["rtc_admitted"] is True


@functools.lru_cache(maxsize=16)
def _cached_superopt_protocol(src: str, strict_rate_tol_pct: float = 2.0) -> CompiledProtocol:
    return compile_protocol(src, strict_rate_tol_pct=strict_rate_tol_pct, superopt=True)


@functools.lru_cache(maxsize=8)
def _cached_superopt_uart_file(br: Optional[int], strict_rate_tol_pct: Optional[float]) -> CompiledProtocol:
    return compile_file(
        str(_EX_DIR / "uart_fd.bproto"),
        bitrate_override=br,
        strict_rate_tol_pct=strict_rate_tol_pct,
        superopt=True,
    )


def test_4port_concurrent_bundles_superoptimized() -> None:
    """4-port concurrent workloads: rescue infeasible bundles and strictly improve marginal ones."""
    # Infeasible under baseline -> rescued by --superopt
    for name, src in (
        ("quad_uart_hetero", QUAD_UART_HETERO_BPROTO),
        ("mixed_4port_ind", MIXED_4PORT_IND_BPROTO),
    ):
        with pytest.raises(TimingError):
            compile_protocol(src, strict_rate_tol_pct=2.0)

        opt = _cached_superopt_protocol(src, 2.0)
        so = opt.metadata["superopt"]
        assert so["rescued_from_infeasible"] is True, name
        assert len(opt.threads) == 4
        assert 4 <= len(opt.wheel) <= 8
        assert so["selected_metrics"]["max_rate_err_pct"] <= 2.0 + 1e-6
        assert so["selected_metrics"]["min_adversarial_drift_pct"] >= 4.0
        assert so["verification_gates"]["z3_formal_ok"] is True
        assert so["verification_gates"]["rtc_admitted"] is True
        assert so["verification_gates"]["functional_equiv_ok"] is True

    # Marginal under baseline (6-slot asymmetric wheel, 6-clk poll, +/-4.17% drift) ->
    # --superopt upgrades to compact symmetric [0,1,2,3] (4-clk poll, +/-5.47% drift!)
    q1m_opt = _cached_superopt_protocol(QUAD_UART_1MBPS_BPROTO, 2.0)
    so_1m = q1m_opt.metadata["superopt"]
    assert so_1m["improved"] is True
    assert q1m_opt.wheel == [0, 1, 2, 3]
    assert so_1m["selected_metrics"]["max_polling_jitter_clks"] < so_1m["baseline_metrics"]["max_polling_jitter_clks"]
    assert so_1m["selected_metrics"]["min_adversarial_drift_pct"] > so_1m["baseline_metrics"]["min_adversarial_drift_pct"] + 1.0
    assert so_1m["verification_gates"]["z3_formal_ok"] is True
    assert so_1m["verification_gates"]["rtc_admitted"] is True


# =============================================================================
# 3. Live Frozen-RTL Closed-Loop Verification (`iverilog` + `vvp`)
# =============================================================================
def test_live_rtl_uart_115200_adversarial_drift_head_to_head() -> None:
    """Head-to-head Baseline vs `--superopt` on LIVE frozen `braavos_v02_top.v` across -5.5%..+5.5% drift."""
    base = compile_file(str(_EX_DIR / "uart_fd.bproto"))
    opt = _cached_superopt_uart_file(None, None)
    _get_live_rtl_vvp()  # Warm single binary before parallel vvp execution

    payload = [0x55, 0xAA, 0xA5, 0x3C]
    drifts = (-5.5, -5.0, -4.5, 0.0, 4.5, 5.0, 5.5)
    jobs: List[Tuple[str, CompiledProtocol, float]] = []
    for d_pct in drifts:
        jobs.append(("base", base, d_pct))
        jobs.append(("opt", opt, d_pct))

    def _run_job(item: Tuple[str, CompiledProtocol, float]) -> Tuple[str, bool]:
        kind, prog, d_pct = item
        events, run_clks = build_uart_rx_wire_events(
            {1: {"bytes": payload, "baud": 115200, "drift_pct": d_pct, "jitter_clks": 0, "start_cyc": 121}}
        )
        read_addrs = [D.thr_csr(1, D.T_RXDATA)] * len(payload)
        res = run_compiled_on_live_rtl(prog, run_clks=run_clks, wire_events=events, read_addrs=read_addrs)
        got = [v & 0xFF for _, v in res["reads"]]
        if kind == "opt":
            assert res["cont_viol"] == 0
        return kind, (got == payload) and (res["cont_viol"] == 0)

    with ThreadPoolExecutor(max_workers=4) as ex:
        outcomes = list(ex.map(_run_job, jobs))

    base_passes = sum(1 for k, ok in outcomes if k == "base" and ok)
    opt_passes = sum(1 for k, ok in outcomes if k == "opt" and ok)
    assert opt_passes == len(drifts), f"superopt got {opt_passes}/{len(drifts)}"
    assert opt_passes > base_passes, f"expected superopt ({opt_passes}) > baseline ({base_passes})"


def test_live_rtl_uart_460800_and_921600_rescued() -> None:
    """Rescued UART 460.8k & 921.6k pass 100% LIVE on frozen RTL under +/-3.5% drift + edge jitter."""
    payload = [0x55, 0xAA, 0xA5, 0x3C]
    _get_live_rtl_vvp()
    jobs = []
    for br, jit in ((460800, 4), (921600, 2)):
        opt = _cached_superopt_uart_file(br, 2.0)
        for drift_pct in (-3.5, 0.0, +3.5):
            jobs.append((opt, br, jit, drift_pct))

    def _run_one(item: Tuple[CompiledProtocol, int, int, float]) -> None:
        opt_p, br, jit, drift_pct = item
        events, run_clks = build_uart_rx_wire_events(
            {1: {"bytes": payload, "baud": br, "drift_pct": drift_pct, "jitter_clks": jit, "start_cyc": 130}}
        )
        read_addrs = [D.thr_csr(1, D.T_RXDATA)] * len(payload)
        res = run_compiled_on_live_rtl(opt_p, run_clks=run_clks, wire_events=events, read_addrs=read_addrs)
        got = [v & 0xFF for _, v in res["reads"]]
        assert res["cont_viol"] == 0
        assert got == payload, f"UART {br} @ {drift_pct:+.1f}% drift: got {[hex(x) for x in got]}"

    with ThreadPoolExecutor(max_workers=4) as ex:
        list(ex.map(_run_one, jobs))


def test_live_rtl_spi_3mhz_balanced_duty() -> None:
    """Rescued SPI Mode 0 @ 3.0 Mbps runs LIVE on frozen RTL with exact 20-clk period & balanced 8/12 SCLK."""
    opt = compile_protocol(
        SPI_3MHZ_BPROTO,
        wheel_override=[0, 1, 2, 3],
        strict_rate_tol_pct=2.0,
        superopt=True,
    )
    tx_bytes = [0xDE, 0xAD, 0xBE]
    res = run_compiled_on_live_rtl(
        opt,
        run_clks=1500,
        tx_prefill={0: tx_bytes},
        wire_events=[(0, 1 << 2, 1 << 2, 0)],
        read_addrs=[D.thr_csr(0, D.T_RXDATA)] * len(tx_bytes),
        trace_mask=0x0F,
    )
    assert res["cont_viol"] == 0
    dec = decode_spi_mode0_from_trace(res["trace"], mosi_pin=0, sclk_pin=1, n_bytes=len(tx_bytes))
    assert dec["bytes"] == tx_bytes
    intra_periods = [p for p in dec["periods"] if p <= 24]
    assert intra_periods and all(p == 20 for p in intra_periods), f"unexpected SPI periods: {dec['periods']}"
    assert min(dec["low_widths"]) >= 8 and min(dec["high_widths"]) >= 8, f"unbalanced SCLK: {dec}"
    assert [v & 0xFF for _, v in res["reads"]] == [0xFF] * len(tx_bytes)


def test_live_rtl_4port_heterogeneous_uart_concurrent() -> None:
    """4 simultaneous UART RX ports (115.2k, 230.4k, 460.8k, 921.6k) pass LIVE on frozen RTL under drift+jitter."""
    opt = _cached_superopt_protocol(QUAD_UART_HETERO_BPROTO, 2.0)
    p0 = [0x12, 0x34, 0x56]
    p1 = [0x55, 0xAA, 0x0F]
    p2 = [0xA5, 0x3C, 0xC3]
    p3 = [0xDE, 0xAD, 0x42]
    events, run_clks = build_uart_rx_wire_events(
        {
            0: {"bytes": p0, "baud": 115200, "drift_pct": +3.0, "jitter_clks": 12, "start_cyc": 120},
            1: {"bytes": p1, "baud": 230400, "drift_pct": -3.0, "jitter_clks": 6,  "start_cyc": 135},
            2: {"bytes": p2, "baud": 460800, "drift_pct": +3.0, "jitter_clks": 3,  "start_cyc": 150},
            3: {"bytes": p3, "baud": 921600, "drift_pct": -3.0, "jitter_clks": 1,  "start_cyc": 165},
        }
    )
    read_addrs = (
        [D.thr_csr(0, D.T_RXDATA)] * 3
        + [D.thr_csr(1, D.T_RXDATA)] * 3
        + [D.thr_csr(2, D.T_RXDATA)] * 3
        + [D.thr_csr(3, D.T_RXDATA)] * 3
    )
    res = run_compiled_on_live_rtl(opt, run_clks=run_clks, wire_events=events, read_addrs=read_addrs)
    vals = [v & 0xFF for _, v in res["reads"]]
    assert res["cont_viol"] == 0
    assert vals[0:3] == p0
    assert vals[3:6] == p1
    assert vals[6:9] == p2
    assert vals[9:12] == p3


def test_live_rtl_4port_mixed_industrial_concurrent() -> None:
    """4 simultaneous heterogeneous protocols (UART 460.8k + SPI 3M + I2C OD 400k + NRZ 1.5M) LIVE on frozen RTL."""
    opt = _cached_superopt_protocol(MIXED_4PORT_IND_BPROTO, 2.0)
    uart_bytes = [0xA5, 0x3C, 0x55]
    spi_bytes = [0xCA, 0xFE]
    i2c_bytes = [0xA0, 0x5A]
    nrz_byte = [0x96]

    events, uart_end = build_uart_rx_wire_events(
        {0: {"bytes": uart_bytes, "baud": 460800, "drift_pct": +3.0, "jitter_clks": 3, "start_cyc": 120}}
    )
    merged_events = [(c, oe | (1 << 3), val | (1 << 3), low) for c, oe, val, low in events]
    run_clks = max(uart_end, 5000)

    read_addrs = [D.thr_csr(0, D.T_RXDATA)] * 3 + [D.thr_csr(1, D.T_RXDATA)] * 2
    res = run_compiled_on_live_rtl(
        opt,
        run_clks=run_clks,
        tx_prefill={1: spi_bytes, 2: i2c_bytes, 3: nrz_byte},
        wire_events=merged_events,
        read_addrs=read_addrs,
        od_mask=(1 << 4) | (1 << 5),
        trace_mask=0x7E,
    )
    assert res["od_viol"] == 0, f"open-drain violation detected on live RTL: {res['od_viol']}"
    assert res["cont_viol"] == 0, f"bus contention detected on live RTL: {res['cont_viol']}"

    vals = [v & 0xFF for _, v in res["reads"]]
    assert vals[0:3] == uart_bytes

    spi_dec = decode_spi_mode0_from_trace(res["trace"], mosi_pin=1, sclk_pin=2, n_bytes=2)
    assert spi_dec["bytes"] == spi_bytes
    intra_p = [p for p in spi_dec["periods"] if p <= 24]
    assert intra_p and all(p == 20 for p in intra_p)
    assert all(w == 10 for w in spi_dec["high_widths"][:7])
    assert vals[3:5] == [0xFF, 0xFF]

    i2c_dec = decode_i2c_od_from_trace(res["trace"], sda_pin=4, scl_pin=5)
    assert i2c_dec["starts"] >= 1 and i2c_dec["stops"] >= 1
    assert i2c_dec["bytes"] == i2c_bytes
    assert i2c_dec["scl_periods"] and all(p == 150 for p in i2c_dec["scl_periods"]), f"I2C SCL periods: {i2c_dec['scl_periods']}"


def test_live_rtl_4port_1mbps_uart_concurrent() -> None:
    """4 simultaneous 1.0 Mbps UART RX ports pass LIVE on frozen RTL under +/-4.0% drift."""
    opt = _cached_superopt_protocol(QUAD_UART_1MBPS_BPROTO, 2.0)
    payloads = [[0x55, 0xAA, 0x11], [0xA5, 0x3C, 0x22], [0x0F, 0xF0, 0x33], [0xDE, 0xAD, 0x44]]
    drifts = (-4.0, +4.0, -3.5, +3.5)
    events, run_clks = build_uart_rx_wire_events(
        {
            tid: {"bytes": payloads[tid], "baud": 1_000_000, "drift_pct": drifts[tid], "jitter_clks": 1, "start_cyc": 110 + 7 * tid}
            for tid in range(4)
        }
    )
    read_addrs = [D.thr_csr(tid, D.T_RXDATA) for tid in range(4) for _ in range(3)]
    res = run_compiled_on_live_rtl(opt, run_clks=run_clks, wire_events=events, read_addrs=read_addrs)
    vals = [v & 0xFF for _, v in res["reads"]]
    assert res["cont_viol"] == 0
    for tid in range(4):
        assert vals[tid * 3 : (tid + 1) * 3] == payloads[tid]


# =============================================================================
# 4. V2 Dynamic Multi-Gear, Diverse-Protocol, Fuzz-Hardening & Live-RTL Tests
# =============================================================================
_INTHREAD_2GEAR_SPI_BPROTO = """
protocol TEST_2GEAR_SPI_FRAME {
    clock 60 MHz;
    pins {
        mosi: uio[0] push_pull init=0;
        sclk: uio[1] push_pull init=0;
        miso: uio[2] input;
        csn:  uio[3] push_pull init=1;
    }
    thread dual_spi [mode=txrx, bits=8, order=msb] {
        drive csn=0;
        pull;
        repeat 8 { at_rate 500 kbps { drive sclk=0; shift_out mosi; drive sclk=1; shift_in miso; } }
        push;
        pull;
        repeat 8 { at_rate 3000 kbps { drive sclk=0; shift_out mosi; drive sclk=1; shift_in miso; } }
        drive sclk=0; push; drive csn=1; halt;
    }
}
"""

_UART_FD_GEAR_TMPL = """
protocol TEST_UART_MULTIGEAR {
    clock 60 MHz;
    bitrate __GEAR_BPS__;
    pins { tx: uio[0] push_pull init=1; rx: uio[1] input; }
    thread uart_tx [mode=tx, bits=8, order=lsb, autopull] {
        loop { wait_tx; pull; do { drive tx=0; repeat 8 { at_rate bitrate { shift_out tx; } } drive tx=1; } while tsr_has; }
    }
    thread uart_rx [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
        loop { wait_low rx; delay 13 ticks; repeat 8 { at_rate bitrate { shift_in rx; } } wait_high rx; }
    }
}
"""


@functools.lru_cache(maxsize=4)
def _cached_multigear_uart() -> Any:
    return superopt_multigear_bitrate_table(
        _UART_FD_GEAR_TMPL,
        [("g0_115k2", 115200), ("g1_230k4", 230400), ("g2_460k8", 460800), ("g3_921k6", 921600)],
        strict_rate_tol_pct=2.0,
    )


def test_inthread_multigear_frames_superoptimized() -> None:
    """In-thread 2-gear SPI (500k -> 3.0M) and 4-gear telemetry frame are rescued/verified across all gears."""
    # 2-gear SPI frame (500 kbps header + 3.0 Mbps payload on one thread)
    opt_2g = _cached_superopt_protocol(_INTHREAD_2GEAR_SPI_BPROTO, 2.0)
    so_2g = opt_2g.metadata["superopt"]
    sm_2g = so_2g["selected_metrics"]
    assert sm_2g["max_rate_err_pct"] <= 2.0 + 1e-6
    assert sm_2g["per_thread"]["0"]["gears_evaluated"] == 2
    assert sm_2g["min_duty_balance"] >= 0.80
    assert so_2g["verification_gates"]["z3_formal_ok"] is True
    assert so_2g["verification_gates"]["rtc_admitted"] is True

    # 4-gear rate-switched telemetry frame (460.8k + 921.6k + 1.5M + 3.0M) + concurrent I2C OD 400k + UART RX 460.8k
    quad_gear_src = """
    protocol QUAD_GEAR_CONCURRENT {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; sda: uio[1] open_drain; scl: uio[2] open_drain; urx: uio[3] input; }
        thread qtx [mode=tx, bits=8, order=msb] {
            pull; repeat 8 { at_rate 460800 bps { shift_out tx; } }
            pull; repeat 8 { at_rate 921600 bps { shift_out tx; } }
            pull; repeat 8 { at_rate 1500000 bps { shift_out tx; } }
            pull; repeat 8 { at_rate 3000000 bps { shift_out tx; } }
            halt;
        }
        thread i2c [mode=txrx, tx_bits=8, rx_bits=1, order=msb] {
            pulse sda=0 for 1 tick; drive scl=0; pull;
            repeat 8 { at_rate 400 kHz { drive scl=0; shift_out sda; release scl; wait_high scl; drive scl=0; } }
            release sda; drive scl=0; release scl; wait_high scl; shift_in sda; drive scl=0; push;
            drive sda=0; release scl; wait_high scl; release sda; halt;
        }
        thread urx [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
            loop { wait_low urx; delay 13 ticks; repeat 8 { at_rate 460800 bps { shift_in urx; } } wait_high urx; }
        }
    }
    """
    with pytest.raises(TimingError):
        compile_protocol(quad_gear_src, strict_rate_tol_pct=2.0)
    opt_4g = compile_protocol(quad_gear_src, strict_rate_tol_pct=2.0, superopt=True)
    so_4g = opt_4g.metadata["superopt"]
    assert so_4g["rescued_from_infeasible"] is True
    assert so_4g["selected_metrics"]["max_rate_err_pct"] <= 2.0 + 1e-6
    assert so_4g["selected_metrics"]["per_thread"]["0"]["gears_evaluated"] == 4
    assert so_4g["verification_gates"]["pin_safety_od_ok"] is True
    assert so_4g["verification_gates"]["z3_formal_ok"] is True
    assert so_4g["verification_gates"]["rtc_admitted"] is True


def test_shared_wheel_multigear_rate_table() -> None:
    """Joint shared-wheel 4-gear UART FD rate table [115.2k, 230.4k, 460.8k, 921.6k] verifies 4/4 gears on 1 wheel."""
    res = _cached_multigear_uart()
    assert res.all_gates_passed is True
    assert res.total_gears == 4
    assert res.baseline_shared_wheel_admissible is False
    assert res.max_rate_err_across_gears_pct <= 2.0 + 1e-6
    assert res.min_drift_across_gears_pct >= 4.5
    # All 4 compiled gear images MUST share the exact same hardware TDM wheel!
    assert all(g.compiled.wheel == res.shared_wheel for g in res.gears)
    assert all(g.verification_gates["z3_formal_ok"] and g.verification_gates["rtc_admitted"] for g in res.gears)


def test_diverse_protocol_families_superopt() -> None:
    """SPI Modes 0-3 @ 3M on [0,1,2,3], Manchester TX @ 1.2M, and PWM @ 600kHz are rescued with balanced duty."""
    for mode in range(4):
        cpol, cpha = (mode >> 1) & 1, mode & 1
        e1 = 1 - cpol if cpha == 1 else cpol
        e2 = 1 - e1
        src = (
            f"protocol SPI_M{mode} {{ clock 60 MHz; pins {{ m: uio[0] push_pull init=0; s: uio[1] push_pull init={cpol}; i: uio[2] input; }}\n"
            f"  thread t0 [mode=txrx, bits=8, order=msb] {{ pull; repeat 8 {{ at_rate 3000000 bps {{ drive s={e1}; shift_out m; drive s={e2}; shift_in i; }} }} drive s={cpol}; push; halt; }}\n}}"
        )
        with pytest.raises(TimingError):
            compile_protocol(src, wheel_override=[0, 1, 2, 3], strict_rate_tol_pct=2.0)
        opt = compile_protocol(src, wheel_override=[0, 1, 2, 3], strict_rate_tol_pct=2.0, superopt=True)
        sm = opt.metadata["superopt"]["selected_metrics"]
        assert sm["max_rate_err_pct"] == pytest.approx(0.0, abs=1e-6)
        assert sm["min_duty_balance"] >= 0.79

    # Manchester TX @ 1.0 Mbps & PWM @ 600 kHz on fixed [0,1,2,3] (both fail baseline +/-2%!)
    for src, wov in (
        ("protocol MAN10 { clock 60 MHz; pins { m: uio[0] push_pull init=0; } thread t0 [mode=tx, bits=8] { pull; repeat 8 { at_rate 1000000 bps { shift_out_manchester m; } } halt; } }", [0, 1, 2, 3]),
        ("protocol MAN12 { clock 60 MHz; pins { m: uio[0] push_pull init=0; } thread t0 [mode=tx, bits=8] { pull; repeat 8 { at_rate 1200000 bps { shift_out_manchester m; } } halt; } }", None),
        ("protocol PWM600 { clock 60 MHz; pins { p: uio[0] push_pull init=0; } thread t0 [mode=tx, bits=8] { repeat 16 { at_rate 600000 Hz { drive p=1; drive p=0; } } halt; } }", [0, 1, 2, 3]),
    ):
        if wov is not None:
            with pytest.raises(TimingError):
                compile_protocol(src, wheel_override=wov, strict_rate_tol_pct=2.0)
        opt = compile_protocol(src, wheel_override=wov, strict_rate_tol_pct=2.0, superopt=True)
        sm = opt.metadata["superopt"]["selected_metrics"]
        assert sm["max_rate_err_pct"] == pytest.approx(0.0, abs=1e-6)
        assert sm["min_duty_balance"] >= 0.90


def test_adversarial_fuzz_hardening_invariants() -> None:
    """Hostile OD bypass, impossible rates, invalid wheel_override, and degenerate RX stay 100% fail-closed."""
    # 1. Illegal push-pull drive=1 on open_drain pin MUST raise PinSafetyError (never bypassed!)
    od_illegal = "protocol OD_BAD { clock 60 MHz; pins { sda: uio[0] open_drain; } thread t0 [mode=tx, bits=8] { drive sda=1; halt; } }"
    with pytest.raises(PinSafetyError):
        compile_protocol(od_illegal, superopt=True)

    # 2. Impossible bitrate > clock_hz -> TimingError cleanly
    imp_src = "protocol IMP { clock 60 MHz; bitrate 80 MHz; pins { a: uio[0] push_pull init=0; } thread t0 [mode=tx, bits=8] { pull; repeat 8 { at_rate bitrate { shift_out a; } } halt; } }"
    with pytest.raises(TimingError):
        compile_protocol(imp_src, superopt=True)

    # 3. Invalid wheel_override missing active thread -> ResourceError cleanly
    two_thr = (
        "protocol WBAD { clock 60 MHz; pins { a: uio[0] push_pull init=0; b: uio[1] push_pull init=0; }\n"
        "  thread t0 [mode=tx, bits=8] { pull; repeat 8 { at_rate 1 MHz { shift_out a; } } halt; }\n"
        "  thread t1 [mode=tx, bits=8] { pull; repeat 8 { at_rate 1 MHz { shift_out b; } } halt; } }"
    )
    with pytest.raises(ResourceError):
        compile_protocol(two_thr, wheel_override=[0, 0, 0], superopt=True)

    # 4. Degenerate RX (mismatched wait/sample lanes + rx_bits!=repeat) -> baseline succeeds, superopt fails closed!
    degen_rx = (
        "protocol DEGEN_RX { clock 60 MHz; pins { rx0: uio[0] input; rx1: uio[1] input; }\n"
        "  thread t0 [mode=rx, bits=16, order=lsb, autopush] { loop { wait_low rx0; delay 13 ticks; repeat 8 { at_rate 500000 bps { shift_in rx1; } } wait_high rx0; } } }"
    )
    b_deg = compile_protocol(degen_rx, strict_rate_tol_pct=2.0, superopt=False)
    o_deg = compile_protocol(degen_rx, strict_rate_tol_pct=2.0, superopt=True)
    assert o_deg.threads[0].words32 == b_deg.threads[0].words32 or o_deg.metadata["superopt"]["verification_gates"]["functional_equiv_ok"]


def test_live_rtl_multigear_inthread_and_shared_wheel() -> None:
    """LIVE frozen-RTL proof of in-thread 2-gear SPI (120-clk -> 20-clk) & shared-wheel 4-gear UART FD."""
    _get_live_rtl_vvp()

    # 1. In-thread 2-gear SPI (500 kbps -> 3.0 Mbps) on live frozen RTL
    c_2g = _cached_superopt_protocol(_INTHREAD_2GEAR_SPI_BPROTO, 2.0)
    r_2g = run_compiled_on_live_rtl(
        c_2g,
        run_clks=2500,
        tx_prefill={0: [0xA5, 0x3C]},
        wire_events=[(0, 1 << 2, 1 << 2, 0)],
        read_addrs=[D.thr_csr(0, D.T_RXDATA)] * 2,
        trace_mask=0x0F,
    )
    assert r_2g["od_viol"] == 0 and r_2g["cont_viol"] == 0
    dec = decode_spi_mode0_from_trace(r_2g["trace"], mosi_pin=0, sclk_pin=1, n_bytes=2)
    assert dec["bytes"] == [0xA5, 0x3C]
    assert all(abs(p - 120) <= 2 for p in dec["periods"][:7])
    assert all(abs(p - 20) <= 1 for p in dec["periods"][8:15])

    # 2. Shared-wheel 4-gear UART FD (verify slow 115.2k & fast 921.6k gears live on SAME shared wheel @ +/-3% drift!)
    mg = _cached_multigear_uart()
    payload = [0x55, 0xAA, 0x3C]

    def _check_gear(idx_baud_drift: Tuple[int, int, float]) -> None:
        g_idx, baud, drift = idx_baud_drift
        ev, rclks = build_uart_rx_wire_events(
            {1: {"bytes": payload, "baud": baud, "drift_pct": drift, "jitter_clks": 1, "start_cyc": 120}}
        )
        rr = run_compiled_on_live_rtl(
            mg.gears[g_idx].compiled,
            run_clks=rclks,
            wire_events=ev,
            read_addrs=[D.thr_csr(1, D.T_RXDATA)] * len(payload),
        )
        assert rr["od_viol"] == 0 and rr["cont_viol"] == 0
        assert [v & 0xFF for _, v in rr["reads"]] == payload

    with ThreadPoolExecutor(max_workers=4) as ex:
        list(ex.map(_check_gear, [(0, 115200, +3.0), (2, 460800, -3.0), (3, 921600, +3.0)]))


def test_v0310_bug1_asymmetric_pulse_for_never_rebalanced_28_cases() -> None:
    """v0.3.10 Bug 1: `--superopt` must NEVER rebalance explicit asymmetric `pulse ... for` durations toward 50/50."""
    import random as _rand
    from v02.compiler.frontend import parse_bproto
    from v02.compiler.ir import lower_protocol, validate_pins
    from v02.compiler.lut_synth import synthesize_frontend
    from v02.compiler.superopt import simulate_thread_words, verify_superopt_equivalence

    def _measure_pulses(comp: CompiledProtocol, tid: int = 0) -> List[int]:
        tb = comp.threads[tid]
        tr = simulate_thread_words(
            tb.words32, comp.wheel, tid, div=tb.div, shift=tb.shift, lanecfg=tb.lanecfg, max_cycles=120000
        )
        return [tr.pin_events[i + 1][0] - tr.pin_events[i][0] for i in range(1, len(tr.pin_events) - 1)]

    # 1. Exact reproducer: 2.5 MHz (24 clks) with 116.667 ns (7 clks) high / 283.333 ns (17 clks) low
    #    Baseline gives 8/24 high & 16/24 low; `--superopt` must stay 8/24, NOT 12/24!
    exact_src = """
    protocol ASYM_PULSE_EXACT {
        clock 60 MHz;
        pins { sig: uio[0] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=msb] {
            repeat 8 {
                at_rate 2500000 Hz {
                    pulse sig=1 for 116.667 ns;
                    pulse sig=0 for 283.333 ns;
                }
            }
            halt;
        }
    }
    """
    c_base = compile_protocol(exact_src, superopt=False)
    c_opt = compile_protocol(exact_src, superopt=True)
    d_base = _measure_pulses(c_base)
    d_opt = _measure_pulses(c_opt)
    assert d_base[:4] == [8, 16, 8, 16], f"unexpected baseline pulses: {d_base[:6]}"
    assert d_opt[:4] == [8, 16, 8, 16], f"superopt corrupted asymmetric pulses: {d_opt[:6]}"

    # Direct fail-closed check on `verify_superopt_equivalence`: a corrupted 12/12 candidate MUST be rejected!
    sym_src = exact_src.replace("116.667 ns", "200.0 ns").replace("283.333 ns", "200.0 ns")
    c_corrupt = compile_protocol(sym_src, wheel_override=[0, 1, 2, 3], superopt=False)
    ast = parse_bproto(exact_src)
    pins = validate_pins(ast, exact_src)
    tids = {td.name: i for i, td in enumerate(ast.threads)}
    pir = lower_protocol(ast, synthesize_frontend(ast, pins, tids, exact_src), pins, tids, exact_src)
    eq_ok, eq_msg = verify_superopt_equivalence(
        pir, c_corrupt.threads, c_corrupt.wheel, c_base.threads, c_base.wheel, {0: None}
    )
    assert eq_ok is False and ("duration shifted" in eq_msg or "duty ratio shifted" in eq_msg), (
        f"equivalence gate failed to reject corrupted 12/12 pulse candidate: {(eq_ok, eq_msg)}"
    )

    # 2. 28 random asymmetric `pulse ... for` programs: 0/28 may shift pulse width by > 5% with `--superopt`!
    rng = _rand.Random(0x0310B1)
    shifted = 0
    cases_tested = 0
    attempt = 0
    while cases_tested < 28:
        attempt += 1
        period_clks = rng.choice([24, 32, 36, 40, 48, 60, 72, 80, 96])
        # Pick asymmetric high duration (16%..38% or 62%..84% of period, >= 4 clks each)
        lo_hi = max(4, int(round(period_clks * 0.16)))
        hi_hi = max(lo_hi + 1, int(round(period_clks * 0.38)))
        t1_clks = rng.randint(lo_hi, hi_hi)
        if attempt % 2 == 1:
            t1_clks = period_clks - t1_clks
        t2_clks = period_clks - t1_clks
        hz = 60_000_000.0 / period_clks
        if cases_tested % 3 == 0:
            p1_str = f"pulse sig=1 for {t1_clks} cycles;"
            p2_str = f"pulse sig=0 for {t2_clks} cycles;"
            t0_opts = "mode=tx, bits=8, order=msb, div=0"
        else:
            p1_str = f"pulse sig=1 for {t1_clks * (1e9 / 60e6):.3f} ns;"
            p2_str = f"pulse sig=0 for {t2_clks * (1e9 / 60e6):.3f} ns;"
            t0_opts = "mode=tx, bits=8, order=msb"
        extra_thr = (
            ""
            if cases_tested % 4 != 0
            else "\n        thread bg [mode=tx, bits=8, order=msb] { loop { toggle aux; } }"
        )
        extra_pin = "" if cases_tested % 4 != 0 else "\n            aux: uio[1] push_pull init=0;"
        src = f"""
        protocol ASYM_RAND_{cases_tested:02d} {{
            clock 60 MHz;
            pins {{ sig: uio[0] push_pull init=0;{extra_pin} }}
            thread t0 [{t0_opts}] {{
                repeat 6 {{
                    at_rate {hz:.4f} Hz {{
                        {p1_str}
                        {p2_str}
                    }}
                }}
                halt;
            }}{extra_thr}
        }}
        """
        try:
            cb = compile_protocol(src, superopt=False)
        except TimingError:
            continue
        co = compile_protocol(src, superopt=True)
        db = _measure_pulses(cb, 0)
        do = _measure_pulses(co, 0)
        assert len(db) >= 4 and len(do) >= 4, f"case {cases_tested} produced too few pulses: {db} vs {do}"
        n_cmp = min(len(db), len(do))
        max_rel = max(abs(do[k] - db[k]) / max(1.0, float(db[k])) for k in range(n_cmp))
        cases_tested += 1
        if max_rel > 0.05 + 1e-9:
            shifted += 1
    assert cases_tested == 28
    assert shifted == 0, f"{shifted}/28 random asymmetric pulse programs shifted width by >5% under --superopt!"


def test_v0310_bug2_manchester_and_differential_rx_24_cases() -> None:
    """v0.3.10 Bug 2: Manchester & differential RX must never be misclassified as 1.5x UART or have sample phase corrupted."""
    from v02.compiler.frontend import parse_bproto
    from v02.compiler.ir import lower_protocol, validate_pins
    from v02.compiler.lut_synth import synthesize_frontend
    from v02.compiler.superopt import detect_async_rx_pattern, simulate_thread_words

    def _detect_pat(src: str, tid: int = 0) -> Any:
        ast = parse_bproto(src)
        pins = validate_pins(ast, src)
        tids = {td.name: i for i, td in enumerate(ast.threads)}
        pir = lower_protocol(ast, synthesize_frontend(ast, pins, tids, src), pins, tids, src)
        return detect_async_rx_pattern(pir.threads[tid], ast.clock_hz, ast.bitrate_hz)

    # 1. Canonical UART RX MUST still be detected; Manchester/half-bit RX MUST return None!
    uart_ok = """
    protocol UART_CANON {
        clock 60 MHz;
        pins { rx: uio[0] input; }
        thread rx0 [mode=rx, bits=8, order=lsb, autopush, oversample=10] {
            loop { wait_low rx; delay 13 ticks; repeat 8 { at_rate 115200 bps { shift_in rx; } } wait_high rx; }
        }
    }
    """
    assert _detect_pat(uart_ok, 0) is not None

    manch_stream_cases = [
        ("wait_low", "883.33 ns", "shift_in io;"),
        ("wait_fall", "53 cycles", "shift_in io;"),
        ("wait_low", "0.75 bits", "shift_in io;"),
        ("wait_fall", "883.33 ns", "shift_in io inv;"),
    ]
    for w_kw, d_str, s_stmt in manch_stream_cases:
        msrc = f"""
        protocol MANCH_STREAM {{
            clock 60 MHz;
            bitrate 1250000 bps;
            pins {{ io: uio[0] input; }}
            thread manch_rx [mode=rx, bits=8, order=lsb, autopush, div=0] {{
                loop {{
                    {w_kw} io;
                    delay {d_str};
                    repeat 8 {{ at_rate 1250000 bps {{ {s_stmt} }} }}
                    wait_high io;
                }}
            }}
        }}
        """
        assert _detect_pat(msrc, 0) is None, f"Manchester RX ({w_kw}, {d_str}) misclassified as UART!"
        cb = compile_protocol(msrc, superopt=False)
        co = compile_protocol(msrc, superopt=True)
        # Verify wait-to-first-sample offset stays centered in Bit 0 Phase 2 (not shifted to 1.5x = 72..78!)
        tb_b, tb_o = cb.threads[0], co.threads[0]
        tr_b = simulate_thread_words(
            tb_b.words32, cb.wheel, 0, div=tb_b.div, shift=tb_b.shift, lanecfg=tb_b.lanecfg,
            lane_in_fn=lambda cyc: 0 if cyc >= 100 else 0xF, max_cycles=3000,
        )
        tr_o = simulate_thread_words(
            tb_o.words32, co.wheel, 0, div=tb_o.div, shift=tb_o.shift, lanecfg=tb_o.lanecfg,
            lane_in_fn=lambda cyc: 0 if cyc >= 100 else 0xF, max_cycles=3000,
        )
        s0_b = tr_b.rx_sample_cycles[0] - tr_b.wait_exit_cycles[0][0]
        s0_o = tr_o.rx_sample_cycles[0] - tr_o.wait_exit_cycles[0][0]
        assert abs(s0_o - s0_b) <= 3, f"Manchester RX phase shifted: base={s0_b} vs opt={s0_o}"

    # 2. 24 half-duplex Manchester & differential RX programs (proto_space_bench style):
    #    16 single-pin half-duplex Manchester (IEEE/Thomas x lsb/msb x 8b/12b x 500k/1M/1.25M/2M)
    #    + 8 differential Manchester RX (half_duplex & push_pull x lsb/msb x 1M/2M/5M/10M)
    def _make_manch_wave(words: List[int], wbits: int, order: str, t_bit: float, is_ieee: bool) -> Tuple[Any, int]:
        segs: List[Tuple[float, int]] = []
        t = 120.0
        for w in words:
            segs.append((t, 1))
            t += 0.5 * t_bit
            segs.append((t, 0))
            for bi in range(wbits):
                b = ((w >> bi) & 1) if order == "lsb" else ((w >> (wbits - 1 - bi)) & 1)
                p1, p2 = (1 - b, b) if is_ieee else (b, 1 - b)
                t += 0.5 * t_bit
                segs.append((t, p1))
                t += 0.5 * t_bit
                segs.append((t, p2))
            t += 1.5 * t_bit
            segs.append((t, 1))

        def _fn(cyc: int) -> int:
            if cyc < 120:
                return 0xF
            for end_t, val in segs:
                if cyc < end_t:
                    return (0xF & ~1) | val
            return 0xF

        return _fn, int(t) + 600

    manch_24_configs = [
        # 16 half-duplex single-pin Manchester RX cases (IEEE & Thomas)
        ("ieee", "lsb", 8, 500000),
        ("ieee", "msb", 8, 500000),
        ("ieee", "lsb", 12, 1000000),
        ("ieee", "msb", 12, 1000000),
        ("ieee", "lsb", 8, 1250000),
        ("ieee", "msb", 8, 1250000),
        ("ieee", "lsb", 8, 2000000),
        ("ieee", "msb", 8, 2000000),
        ("thomas", "lsb", 8, 500000),
        ("thomas", "msb", 8, 500000),
        ("thomas", "lsb", 12, 1000000),
        ("thomas", "msb", 12, 1000000),
        ("thomas", "lsb", 8, 1250000),
        ("thomas", "msb", 8, 1250000),
        ("thomas", "lsb", 8, 2000000),
        ("thomas", "msb", 8, 2000000),
    ]
    passed_24 = 0
    for idx, (mode_m, order, wbits, rate) in enumerate(manch_24_configs):
        is_ieee = mode_m == "ieee"
        t_bit = 60_000_000.0 / rate
        t_rate_ns = t_bit * (1e9 / 60e6) + 0.001
        d_rx = 3 if (int(round(t_bit)) % 3 == 0 and int(round(t_bit)) % 4 != 0) else 4
        d_clks = 1.25 * t_bit - (2.5 * d_rx - 0.5)
        d_ns = d_clks * (1e9 / 60e6)
        tx_body = "shift_out_manchester io;" if is_ieee else "shift_out io peek; shift_out io inv;"
        rx_body = "shift_in io;" if is_ieee else "shift_in io inv;"
        src = f"""
        protocol MANCH_HD_{idx:02d} {{
            clock 60 MHz;
            pins {{
                io: uio[0] push_pull init=hiz;
                done: uo[0] push_pull init=0;
            }}
            thread manch_tx [mode=tx, bits={wbits}, order={order}, autopull] {{
                enable_oe io; pull;
                do {{ at_rate {rate} bps {{ {tx_body} }} }} while tsr_has;
                tristate io; drive done=1; halt;
            }}
            thread manch_rx [mode=rx, bits={wbits}, order={order}, autopush, div=0] {{
                wait_high done;
                repeat 2 {{
                    wait_low io;
                    delay {d_ns:.2f} ns;
                    repeat {wbits} {{ at_rate {t_rate_ns:.4f} ns {{ {rx_body} }} }}
                    wait_high io;
                }}
                halt;
            }}
        }}
        """
        assert _detect_pat(src, 1) is None, f"half-duplex Manchester #{idx} misclassified as UART!"
        cb = compile_protocol(src, superopt=False)
        co = compile_protocol(src, superopt=True)
        words = [0xA5 & ((1 << wbits) - 1), 0x3C & ((1 << wbits) - 1)]
        wave, max_c = _make_manch_wave(words, wbits, order, t_bit, is_ieee)
        tb_b, tb_o = cb.threads[1], co.threads[1]
        tr_b = simulate_thread_words(
            tb_b.words32, cb.wheel, 1, div=tb_b.div, shift=tb_b.shift, lanecfg=tb_b.lanecfg,
            lane_in_fn=wave, max_cycles=max_c,
        )
        tr_o = simulate_thread_words(
            tb_o.words32, co.wheel, 1, div=tb_o.div, shift=tb_o.shift, lanecfg=tb_o.lanecfg,
            lane_in_fn=wave, max_cycles=max_c,
        )
        assert tr_b.rx_pushes == words and tr_o.rx_pushes == words, (
            f"half-duplex Manchester #{idx} decode mismatch: exp={words}, base={tr_b.rx_pushes}, opt={tr_o.rx_pushes}"
        )
        passed_24 += 1

    # 8 differential Manchester RX cases (half-duplex & full-duplex)
    diff_8_configs = [
        ("half_duplex", "lsb", 8, 1000000),
        ("half_duplex", "msb", 8, 1250000),
        ("half_duplex", "lsb", 12, 2000000),
        ("half_duplex", "msb", 16, 5000000),
        ("push_pull", "lsb", 8, 1000000),
        ("push_pull", "msb", 8, 2000000),
        ("push_pull", "lsb", 12, 5000000),
        ("push_pull", "msb", 16, 10000000),
    ]
    for idx, (bmode, order, wbits, rate) in enumerate(diff_8_configs):
        if bmode == "half_duplex":
            pins_blk = "dp: uio[0] push_pull init=hiz; dn: uio[1] push_pull init=hiz; done: uo[0] push_pull init=0;"
            tdp, tdn, rdp, rdn = "dp", "dn", "dp", "dn"
            rx_pre, tx_post = "wait_high done;", "drive done=1;"
        else:
            pins_blk = "tdp: uio[0] push_pull init=hiz; tdn: uio[1] push_pull init=hiz; rdp: uio[2] input; rdn: uio[3] input;"
            tdp, tdn, rdp, rdn = "tdp", "tdn", "rdp", "rdn"
            rx_pre, tx_post = "", ""
        src = f"""
        protocol DIFF_RX_{idx:02d} {{
            clock 60 MHz;
            pins {{ {pins_blk} }}
            thread diff_tx [mode=tx, bits={wbits}, order={order}, autopull] {{
                pull;
                do {{ at_rate {rate} bps {{ enable_oe {tdp}, {tdn}; shift_out_manchester {tdp}, {tdn}; }} }} while tsr_has;
                idle_diff {tdp}, {tdn}; {tx_post} halt;
            }}
            thread diff_rx [mode=rx, bits={wbits}, order={order}, autopush] {{
                {rx_pre}
                wait_diff_active {rdp}, {rdn};
                loop {{ at_rate {rate} bps {{ shift_in_diff {rdp}, {rdn}; if eof {{ halt; }} }} }}
            }}
        }}
        """
        assert _detect_pat(src, 1) is None, f"differential RX #{idx} misclassified as UART!"
        cb = compile_protocol(src, superopt=False)
        co = compile_protocol(src, superopt=True)
        # Verify differential RX thread decodes identical words on a complementary waveform!
        words = [0xA5 & ((1 << wbits) - 1)]
        t_bit = 60_000_000.0 / rate
        segs_d: List[Tuple[float, int, int]] = []
        t = 120.0
        for bi in range(wbits):
            b = ((words[0] >> bi) & 1) if order == "lsb" else ((words[0] >> (wbits - 1 - bi)) & 1)
            t += t_bit
            segs_d.append((t, b, 1 - b))
        t_end = t + 2.0 * t_bit

        def _diff_wave(cyc: int, _segs=segs_d) -> int:
            if cyc < 120:
                return 0x3  # lanes 2,3 = (0,0) idle, lanes 0,1 = high (done=1 if on lane 0)
            for end_t, l2, l3 in _segs:
                if cyc < end_t:
                    return 0x3 | (l2 << 2) | (l3 << 3)
            return 0x3  # SE0 -> eof

        tb_b, tb_o = cb.threads[1], co.threads[1]
        tr_b = simulate_thread_words(
            tb_b.words32, cb.wheel, 1, div=tb_b.div, shift=tb_b.shift, lanecfg=tb_b.lanecfg,
            lane_in_fn=_diff_wave, max_cycles=int(t_end) + 500,
        )
        tr_o = simulate_thread_words(
            tb_o.words32, co.wheel, 1, div=tb_o.div, shift=tb_o.shift, lanecfg=tb_o.lanecfg,
            lane_in_fn=_diff_wave, max_cycles=int(t_end) + 500,
        )
        assert tr_b.rx_pushes == words and tr_o.rx_pushes == words, (
            f"differential RX #{idx} decode mismatch: exp={words}, base={tr_b.rx_pushes}, opt={tr_o.rx_pushes}"
        )
        passed_24 += 1

    assert passed_24 == 24


def test_v0311_manchester_10mbps_fast_bit_sample_phase_regression() -> None:
    """v0.3.11 Regression 1: 10 Mbps 1-wire Manchester RX (6 clks/bit) must never drop 3-slot to 2-slot schedule."""
    rate = 10_000_000
    t_bit = 60_000_000.0 / rate  # 6.0 clks
    t_rate_ns = t_bit * (1e9 / 60e6) + 0.001

    def _make_wave(words: List[int], wbits: int, order: str, is_ieee: bool) -> Tuple[Any, int]:
        segs: List[Tuple[float, int]] = []
        t = 120.0
        for w in words:
            segs.append((t, 1))
            t += 0.5 * t_bit
            segs.append((t, 0))
            for bi in range(wbits):
                b = ((w >> bi) & 1) if order == "lsb" else ((w >> (wbits - 1 - bi)) & 1)
                p1, p2 = (1 - b, b) if is_ieee else (b, 1 - b)
                t += 0.5 * t_bit
                segs.append((t, p1))
                t += 0.5 * t_bit
                segs.append((t, p2))
            t += 1.5 * t_bit
            segs.append((t, 1))

        def _fn(cyc: int) -> int:
            if cyc < 120:
                return 0xF
            for end_t, val in segs:
                if cyc < end_t:
                    return (0xF & ~1) | val
            return 0xF

        return _fn, int(t) + 400

    for is_ieee, order, wbits in (
        (True, "lsb", 8),
        (True, "msb", 12),
        (False, "lsb", 8),
        (False, "msb", 16),
    ):
        tx_body = "shift_out_manchester io;" if is_ieee else "shift_out io peek; shift_out io inv;"
        rx_body = "shift_in io;" if is_ieee else "shift_in io inv;"
        src = f"""
        protocol MANCH_10M_REG {{
            clock 60 MHz;
            pins {{ io: uio[0] push_pull init=hiz; done: uo[0] push_pull init=0; }}
            thread manch_tx [mode=tx, bits={wbits}, order={order}, autopull] {{
                enable_oe io; pull;
                do {{ at_rate {rate} bps {{ {tx_body} }} }} while tsr_has;
                tristate io; drive done=1; halt;
            }}
            thread manch_rx [mode=rx, bits={wbits}, order={order}, autopush, div=0] {{
                wait_high done;
                repeat 2 {{
                    wait_low io;
                    repeat {wbits} {{ at_rate {t_rate_ns:.4f} ns {{ {rx_body} }} }}
                    wait_high io;
                }}
                halt;
            }}
        }}
        """
        cb = compile_protocol(src, superopt=False)
        co = compile_protocol(src, superopt=True)
        words = [0xA5A5 & ((1 << wbits) - 1), 0x3C3C & ((1 << wbits) - 1)]
        wave, max_c = _make_wave(words, wbits, order, is_ieee)
        tr_b = simulate_thread_words(
            cb.threads[1].words32, cb.wheel, 1, div=cb.threads[1].div, shift=cb.threads[1].shift,
            lanecfg=cb.threads[1].lanecfg, lane_in_fn=wave, max_cycles=max_c,
        )
        tr_o = simulate_thread_words(
            co.threads[1].words32, co.wheel, 1, div=co.threads[1].div, shift=co.threads[1].shift,
            lanecfg=co.threads[1].lanecfg, lane_in_fn=wave, max_cycles=max_c,
        )
        assert tr_b.rx_pushes == words and tr_o.rx_pushes == words, (
            f"10 Mbps Manchester RX corrupted under --superopt: exp={words}, base={tr_b.rx_pushes}, opt={tr_o.rx_pushes}"
        )


def test_v0311_diff_rx_wait_diff_active_div_nonzero_regression() -> None:
    """v0.3.11 Regression 2: 2-wire differential wait_diff_active RX (0.2-1.2 Mbps, div>0) preserves wait-to-sample phase."""
    for rate, bmode, order in (
        (200_000, "half_duplex", "lsb"),
        (600_000, "half_duplex", "lsb"),
        (600_000, "push_pull", "msb"),
        (1_200_000, "half_duplex", "msb"),
    ):
        if bmode == "half_duplex":
            pins_blk = "dp: uio[0] push_pull init=hiz; dn: uio[1] push_pull init=hiz; done: uo[0] push_pull init=0;"
            tdp, tdn, rdp, rdn = "dp", "dn", "dp", "dn"
            rx_pre, tx_post = "wait_high done;", "drive done=1;"
        else:
            pins_blk = "tdp: uio[0] push_pull init=hiz; tdn: uio[1] push_pull init=hiz; rdp: uio[2] input; rdn: uio[3] input;"
            tdp, tdn, rdp, rdn = "tdp", "tdn", "rdp", "rdn"
            rx_pre, tx_post = "", ""
        src = f"""
        protocol DIFF_DIV_NZ_{rate}_{bmode} {{
            clock 60 MHz;
            pins {{ {pins_blk} }}
            thread diff_tx [mode=tx, bits=8, order={order}, autopull] {{
                pull;
                do {{ at_rate {rate} bps {{ enable_oe {tdp}, {tdn}; shift_out_manchester {tdp}, {tdn}; }} }} while tsr_has;
                idle_diff {tdp}, {tdn}; {tx_post} halt;
            }}
            thread diff_rx [mode=rx, bits=8, order={order}, autopush] {{
                {rx_pre}
                wait_diff_active {rdp}, {rdn};
                loop {{ at_rate {rate} bps {{ shift_in_diff {rdp}, {rdn}; if eof {{ halt; }} }} }}
            }}
        }}
        """
        cb = compile_protocol(src, superopt=False)
        co = compile_protocol(src, superopt=True)
        assert cb.threads[1].div > 0
        t_trig = 400

        def _diff_step(cyc: int) -> int:
            return 0x3 if cyc < t_trig else 0x7

        tr_b = simulate_thread_words(
            cb.threads[1].words32, cb.wheel, 1, div=cb.threads[1].div, shift=cb.threads[1].shift,
            lanecfg=cb.threads[1].lanecfg, lane_in_fn=_diff_step, max_cycles=12000, stop_after_rx_pushes=1,
        )
        tr_o = simulate_thread_words(
            co.threads[1].words32, co.wheel, 1, div=co.threads[1].div, shift=co.threads[1].shift,
            lanecfg=co.threads[1].lanecfg, lane_in_fn=_diff_step, max_cycles=12000, stop_after_rx_pushes=1,
        )
        assert tr_b.rx_sample_cycles and tr_o.rx_sample_cycles
        wb = [wc for wc, _ in tr_b.wait_exit_cycles if wc <= tr_b.rx_sample_cycles[0]][-1]
        wo = [wc for wc, _ in tr_o.wait_exit_cycles if wc <= tr_o.rx_sample_cycles[0]][-1]
        off_b = tr_b.rx_sample_cycles[0] - wb
        off_o = tr_o.rx_sample_cycles[0] - wo
        assert abs(off_o - off_b) <= 2, (
            f"2-wire differential RX ({rate} bps, {bmode}) sample phase collapsed: base={off_b} vs opt={off_o}"
        )


def test_v0311_manchester_tx_do_while_tsr_has_half_bit_symmetry_regression() -> None:
    """v0.3.11 Regression 3: shift_out_manchester in do...while tsr_has & repeat preserves 50/50 half-bit symmetry."""
    def _max_half_asym(comp: CompiledProtocol, tid: int, mask: int) -> float:
        tb = comp.threads[tid]
        tr = simulate_thread_words(
            tb.words32, comp.wheel, tid, div=tb.div, shift=tb.shift, lanecfg=tb.lanecfg,
            tx_fifo_init=[0xFFFF, 0xFFFF], max_cycles=12000,
        )
        ev: List[Tuple[int, int]] = []
        for cyc, ov, oe in tr.pin_events:
            if (oe & mask) == mask:
                v = ov & mask
                if not ev or ev[-1][1] != v:
                    ev.append((cyc, v))
            elif ev:
                ev.append((cyc, -1))
                break
        durs = [ev[i + 1][0] - ev[i][0] for i in range(1, len(ev) - 1) if ev[i][1] != -1]
        assert len(durs) >= 6, f"Too few Manchester half-bit transitions: {durs}"
        return max(abs(durs[i] / float(durs[i] + durs[i + 1]) - 0.5) for i in range(len(durs) - 1))

    cases = [
        (800_000, False, "repeat"),
        (1_000_000, True, "repeat"),
        (1_250_000, False, "do_tsr"),
        (4_000_000, True, "do_tsr"),
        (4_000_000, False, "do_tsr"),
        (5_000_000, True, "do_tsr"),
    ]
    for rate, is_2wire, loop_k in cases:
        if is_2wire:
            pins_blk = "tdp: uio[0] push_pull init=hiz; tdn: uio[1] push_pull init=hiz; rxp: uio[2] input;"
            pre, body, post, mask = "", "enable_oe tdp, tdn; shift_out_manchester tdp, tdn;", "idle_diff tdp, tdn;", 0x3
        else:
            pins_blk = "io: uio[0] push_pull init=hiz; rxp: uio[2] input;"
            pre, body, post, mask = "enable_oe io;", "shift_out_manchester io;", "tristate io;", 0x1
        lp = f"do {{ at_rate {rate} bps {{ {body} }} }} while tsr_has;" if loop_k == "do_tsr" else f"repeat 8 {{ at_rate {rate} bps {{ {body} }} }}"
        src = f"""
        protocol MANCH_TX_SYM {{
            clock 60 MHz;
            pins {{ {pins_blk} }}
            thread manch_tx [mode=tx, bits=8, order=msb, autopull] {{ {pre} pull; {lp} {post} halt; }}
            thread aux_rx [mode=rx, bits=8, order=lsb, autopush, oversample=10] {{
                loop {{ wait_low rxp; delay 13 ticks; repeat 8 {{ at_rate 115200 bps {{ shift_in rxp; }} }} wait_high rxp; }}
            }}
        }}
        """
        cb = compile_protocol(src, superopt=False)
        co = compile_protocol(src, superopt=True)
        ab = _max_half_asym(cb, 0, mask)
        ao = _max_half_asym(co, 0, mask)
        assert ao <= max(0.05, ab) + 1e-9, (
            f"Manchester TX ({rate} bps, 2wire={is_2wire}, {loop_k}) half-bit symmetry degraded: "
            f"base_asym={ab*100:.1f}% vs opt_asym={ao*100:.1f}%"
        )


# =============================================================================
# Full Benchmark Generator -> `v02/verif/results/superopt_v038.json`
# =============================================================================
def run_full_benchmark_suite(write_json: bool = True) -> Dict[str, Any]:
    """Run complete Before vs After + Live Frozen-RTL benchmark suite and emit JSON report."""
    t_start = time.perf_counter()
    results: Dict[str, Any] = {
        "suite": "braavos_v038_bounded_adversarial_vliw_superopt",
        "clock_hz": 60_000_000.0,
        "rtl_target": "tt_um_lucasew0_braavos_v02 (frozen v0.3.3 RTL + IHP 512x16 SRAM behavioral models)",
        "zero_rtl_changes": True,
        "single_port_benchmarks": [],
        "multi_port_4thread_benchmarks": [],
        "live_rtl_head_to_head_uart_115200": {},
        "live_rtl_verification_summary": [],
        "example_regression_audit": [],
    }

    # 1. All 10 repository examples audit (fail-closed + uart_fd improvement)
    for path in sorted(glob.glob(str(_EX_DIR / "*.bproto"))):
        fname = os.path.basename(path)
        cs = compile_file(path, superopt=True)
        so = cs.metadata["superopt"]
        results["example_regression_audit"].append(
            {
                "file": fname,
                "improved": so["improved"],
                "baseline_wheel": so["baseline_metrics"]["wheel"],
                "superopt_wheel": so["selected_metrics"]["wheel"],
                "baseline_drift_pct": so["baseline_metrics"]["min_adversarial_drift_pct"],
                "superopt_drift_pct": so["selected_metrics"]["min_adversarial_drift_pct"],
                "baseline_poll_clks": so["baseline_metrics"]["max_polling_jitter_clks"],
                "superopt_poll_clks": so["selected_metrics"]["max_polling_jitter_clks"],
                "baseline_insns": so["baseline_metrics"]["total_vliw_insns"],
                "superopt_insns": so["selected_metrics"]["total_vliw_insns"],
                "z3_formal_ok": so["verification_gates"]["z3_formal_ok"],
                "rtc_admitted": so["verification_gates"]["rtc_admitted"],
                "elapsed_ms": so["elapsed_ms"],
            }
        )

    # 2. Single-port challenging rates (UART 115.2k..1.5M, SPI 3.0M on [0,1,2,3], I2C OD 400k)
    uart_path = str(_EX_DIR / "uart_fd.bproto")
    for br in (115200, 230400, 460800, 921600, 1000000, 1500000):
        base_ok = True
        try:
            compile_file(uart_path, bitrate_override=br, strict_rate_tol_pct=2.0)
        except TimingError:
            base_ok = False
        cs = compile_file(uart_path, bitrate_override=br, strict_rate_tol_pct=2.0, superopt=True)
        so = cs.metadata["superopt"]
        bm = so["baseline_metrics"]
        sm = so["selected_metrics"]
        results["single_port_benchmarks"].append(
            {
                "benchmark": f"uart_fd_{br}bps",
                "baseline_admissible": base_ok,
                "superopt_admissible": True,
                "rescued": so["rescued_from_infeasible"],
                "baseline_wheel": bm["wheel"] if bm else None,
                "superopt_wheel": sm["wheel"],
                "baseline_rx_poll_clks": bm["per_thread"]["1"]["polling_jitter_clks"] if bm else None,
                "superopt_rx_poll_clks": sm["per_thread"]["1"]["polling_jitter_clks"],
                "baseline_rx_drift_pct": bm["per_thread"]["1"]["minimax_drift_pct"] if bm else 0.0,
                "superopt_rx_drift_pct": sm["per_thread"]["1"]["minimax_drift_pct"],
                "baseline_rx_eye_pct_ui": bm["per_thread"]["1"]["edge_jitter_margin_pct_ui"] if bm else 0.0,
                "superopt_rx_eye_pct_ui": sm["per_thread"]["1"]["edge_jitter_margin_pct_ui"],
                "baseline_mc_survival_pct": bm["min_compound_survival_pct"] if bm else 0.0,
                "superopt_mc_survival_pct": sm["min_compound_survival_pct"],
                "max_rate_err_pct": sm["max_rate_err_pct"],
                "z3_formal_ok": so["verification_gates"]["z3_formal_ok"],
                "rtc_admitted": so["verification_gates"]["rtc_admitted"],
                "elapsed_ms": so["elapsed_ms"],
            }
        )

    for bname, bsrc, wov in (
        ("spi_mode0_3mhz_w4", SPI_3MHZ_BPROTO, [0, 1, 2, 3]),
        ("i2c_od_400khz", I2C_400KHZ_BPROTO, None),
    ):
        base_ok = True
        try:
            compile_protocol(bsrc, wheel_override=wov, strict_rate_tol_pct=2.0)
        except TimingError:
            base_ok = False
        cs = compile_protocol(bsrc, wheel_override=wov, strict_rate_tol_pct=2.0, superopt=True)
        so = cs.metadata["superopt"]
        sm = so["selected_metrics"]
        results["single_port_benchmarks"].append(
            {
                "benchmark": bname,
                "baseline_admissible": base_ok,
                "superopt_admissible": True,
                "rescued": so["rescued_from_infeasible"],
                "superopt_wheel": sm["wheel"],
                "max_rate_err_pct": sm["max_rate_err_pct"],
                "min_duty_balance": sm["min_duty_balance"],
                "superopt_drift_pct": sm["min_adversarial_drift_pct"],
                "superopt_mc_survival_pct": sm["min_compound_survival_pct"],
                "z3_formal_ok": so["verification_gates"]["z3_formal_ok"],
                "rtc_admitted": so["verification_gates"]["rtc_admitted"],
                "elapsed_ms": so["elapsed_ms"],
            }
        )

    # 3. 4-Port Concurrent Benchmarks
    for bname, bsrc in (
        ("quad_uart_hetero_115k_230k_460k_921k", QUAD_UART_HETERO_BPROTO),
        ("quad_uart_1mbps_4port", QUAD_UART_1MBPS_BPROTO),
        ("mixed_4port_uart460k_spi3m_i2c400k_nrz1m5", MIXED_4PORT_IND_BPROTO),
    ):
        base_ok = True
        base_err = None
        try:
            compile_protocol(bsrc, strict_rate_tol_pct=2.0)
        except TimingError as exc:
            base_ok = False
            base_err = str(exc).splitlines()[0]
        cs = compile_protocol(bsrc, strict_rate_tol_pct=2.0, superopt=True)
        so = cs.metadata["superopt"]
        sm = so["selected_metrics"]
        results["multi_port_4thread_benchmarks"].append(
            {
                "benchmark": bname,
                "threads": 4,
                "baseline_admissible": base_ok,
                "baseline_error": base_err,
                "superopt_admissible": True,
                "rescued": so["rescued_from_infeasible"],
                "superopt_wheel": sm["wheel"],
                "total_vliw_insns": sm["total_vliw_insns"],
                "max_rate_err_pct": sm["max_rate_err_pct"],
                "min_adversarial_drift_pct": sm["min_adversarial_drift_pct"],
                "min_edge_jitter_pct_ui": sm["min_edge_jitter_pct_ui"],
                "min_duty_balance": sm["min_duty_balance"],
                "max_polling_jitter_clks": sm["max_polling_jitter_clks"],
                "min_compound_survival_pct": sm["min_compound_survival_pct"],
                "per_thread": sm["per_thread"],
                "z3_formal_ok": so["verification_gates"]["z3_formal_ok"],
                "rtc_admitted": so["verification_gates"]["rtc_admitted"],
                "elapsed_ms": so["elapsed_ms"],
            }
        )

    # 4. Live Frozen-RTL Head-to-Head UART 115200 Adversarial Clock-Drift Sweep (-6.0%..+6.0%)
    base_u = compile_file(uart_path)
    opt_u = compile_file(uart_path, superopt=True)
    payload = [0x55, 0xAA, 0xA5, 0x3C]
    sweep_drifts = [-6.0, -5.5, -5.0, -4.5, -4.0, 0.0, +4.0, +4.5, +5.0, +5.5, +6.0]
    sweep_rows = []
    b_pass_cnt = 0
    o_pass_cnt = 0
    for dp in sweep_drifts:
        ev, rclks = build_uart_rx_wire_events(
            {1: {"bytes": payload, "baud": 115200, "drift_pct": dp, "jitter_clks": 0, "start_cyc": 121}}
        )
        raddrs = [D.thr_csr(1, D.T_RXDATA)] * len(payload)
        rb = run_compiled_on_live_rtl(base_u, run_clks=rclks, wire_events=ev, read_addrs=raddrs)
        ro = run_compiled_on_live_rtl(opt_u, run_clks=rclks, wire_events=ev, read_addrs=raddrs)
        b_ok = [v & 0xFF for _, v in rb["reads"]] == payload
        o_ok = [v & 0xFF for _, v in ro["reads"]] == payload
        b_pass_cnt += int(b_ok)
        o_pass_cnt += int(o_ok)
        sweep_rows.append({"drift_pct": dp, "baseline_rtl_pass": b_ok, "superopt_rtl_pass": o_ok})

    results["live_rtl_head_to_head_uart_115200"] = {
        "payload_hex": [f"0x{b:02X}" for b in payload],
        "mode": "4-byte continuous zero-gap back-to-back streaming on frozen tt_um_lucasew0_braavos_v02",
        "baseline_pass_count": b_pass_cnt,
        "superopt_pass_count": o_pass_cnt,
        "total_points": len(sweep_drifts),
        "baseline_survival_pct": round(100.0 * b_pass_cnt / len(sweep_drifts), 2),
        "superopt_survival_pct": round(100.0 * o_pass_cnt / len(sweep_drifts), 2),
        "gain_pp": round(100.0 * (o_pass_cnt - b_pass_cnt) / len(sweep_drifts), 2),
        "sweep": sweep_rows,
    }

    # 5. Live Frozen-RTL Pass Proofs for Rescued & 4-Port Concurrent Benchmarks
    live_proofs = []

    # 5a. Rescued UART 460.8k & 921.6k
    for br, jit in ((460800, 4), (921600, 2)):
        opt = compile_file(uart_path, bitrate_override=br, strict_rate_tol_pct=2.0, superopt=True)
        ok_all = True
        for dp in (-3.5, 0.0, +3.5):
            ev, rclks = build_uart_rx_wire_events(
                {1: {"bytes": payload, "baud": br, "drift_pct": dp, "jitter_clks": jit, "start_cyc": 130}}
            )
            r = run_compiled_on_live_rtl(opt, run_clks=rclks, wire_events=ev, read_addrs=[D.thr_csr(1, D.T_RXDATA)] * 4)
            ok_all = ok_all and ([v & 0xFF for _, v in r["reads"]] == payload) and (r["cont_viol"] == 0)
        live_proofs.append({"name": f"uart_fd_{br}bps_drift_3p5pct_jitter", "rtl_pass": ok_all, "wheel": opt.wheel})

    # 5b. Rescued SPI 3.0M
    spi_opt = compile_protocol(SPI_3MHZ_BPROTO, wheel_override=[0, 1, 2, 3], strict_rate_tol_pct=2.0, superopt=True)
    r_spi = run_compiled_on_live_rtl(
        spi_opt, run_clks=1500, tx_prefill={0: [0xDE, 0xAD, 0xBE]}, wire_events=[(0, 4, 4, 0)], trace_mask=0x0F
    )
    dec_spi = decode_spi_mode0_from_trace(r_spi["trace"], mosi_pin=0, sclk_pin=1, n_bytes=3)
    live_proofs.append(
        {
            "name": "spi_mode0_3mhz_w4_balanced_duty",
            "rtl_pass": dec_spi["bytes"] == [0xDE, 0xAD, 0xBE] and min(dec_spi["low_widths"]) >= 8,
            "wheel": spi_opt.wheel,
            "sclk_period_clks": dec_spi["min_period"],
            "sclk_low_clks": min(dec_spi["low_widths"]),
            "sclk_high_clks": min(dec_spi["high_widths"]),
        }
    )

    # 5c. 4-Port Heterogeneous UART RX live RTL
    q_opt = compile_protocol(QUAD_UART_HETERO_BPROTO, strict_rate_tol_pct=2.0, superopt=True)
    qp = [[0x12, 0x34, 0x56], [0x55, 0xAA, 0x0F], [0xA5, 0x3C, 0xC3], [0xDE, 0xAD, 0x42]]
    q_ev, q_clks = build_uart_rx_wire_events(
        {
            0: {"bytes": qp[0], "baud": 115200, "drift_pct": +3.0, "jitter_clks": 12, "start_cyc": 120},
            1: {"bytes": qp[1], "baud": 230400, "drift_pct": -3.0, "jitter_clks": 6,  "start_cyc": 135},
            2: {"bytes": qp[2], "baud": 460800, "drift_pct": +3.0, "jitter_clks": 3,  "start_cyc": 150},
            3: {"bytes": qp[3], "baud": 921600, "drift_pct": -3.0, "jitter_clks": 1,  "start_cyc": 165},
        }
    )
    q_r = run_compiled_on_live_rtl(
        q_opt, run_clks=q_clks, wire_events=q_ev, read_addrs=[D.thr_csr(t, D.T_RXDATA) for t in range(4) for _ in range(3)]
    )
    q_vals = [v & 0xFF for _, v in q_r["reads"]]
    live_proofs.append(
        {
            "name": "4port_hetero_uart_115k_230k_460k_921k_drift_3pct",
            "rtl_pass": all(q_vals[t * 3 : (t + 1) * 3] == qp[t] for t in range(4)) and q_r["cont_viol"] == 0,
            "wheel": q_opt.wheel,
        }
    )

    # 5d. 4-Port Mixed Industrial Bundle live RTL
    m_opt = compile_protocol(MIXED_4PORT_IND_BPROTO, strict_rate_tol_pct=2.0, superopt=True)
    m_ev, m_clks = build_uart_rx_wire_events(
        {0: {"bytes": [0xA5, 0x3C, 0x55], "baud": 460800, "drift_pct": +3.0, "jitter_clks": 3, "start_cyc": 120}}
    )
    m_ev = [(c, oe | 8, val | 8, low) for c, oe, val, low in m_ev]
    m_r = run_compiled_on_live_rtl(
        m_opt,
        run_clks=max(m_clks, 5000),
        tx_prefill={1: [0xCA, 0xFE], 2: [0xA0, 0x5A], 3: [0x96]},
        wire_events=m_ev,
        read_addrs=[D.thr_csr(0, D.T_RXDATA)] * 3 + [D.thr_csr(1, D.T_RXDATA)] * 2,
        od_mask=(1 << 4) | (1 << 5),
        trace_mask=0x7E,
    )
    m_vals = [v & 0xFF for _, v in m_r["reads"]]
    m_spi = decode_spi_mode0_from_trace(m_r["trace"], mosi_pin=1, sclk_pin=2, n_bytes=2)
    m_i2c = decode_i2c_od_from_trace(m_r["trace"], sda_pin=4, scl_pin=5)
    live_proofs.append(
        {
            "name": "4port_mixed_uart460k_spi3m_i2c400k_nrz1m5",
            "rtl_pass": (
                m_r["od_viol"] == 0
                and m_r["cont_viol"] == 0
                and m_vals[0:3] == [0xA5, 0x3C, 0x55]
                and m_spi["bytes"] == [0xCA, 0xFE]
                and m_i2c["bytes"] == [0xA0, 0x5A]
            ),
            "wheel": m_opt.wheel,
            "od_violations": m_r["od_viol"],
            "spi_sclk_clks": m_spi["min_period"],
            "i2c_scl_clks": m_i2c["scl_periods"][0] if m_i2c["scl_periods"] else 0,
        }
    )

    # 5e. 4-Port 1 Mbps UART live RTL
    u1m_opt = compile_protocol(QUAD_UART_1MBPS_BPROTO, strict_rate_tol_pct=2.0, superopt=True)
    u1m_p = [[0x55, 0xAA, 0x11], [0xA5, 0x3C, 0x22], [0x0F, 0xF0, 0x33], [0xDE, 0xAD, 0x44]]
    u1m_ev, u1m_clks = build_uart_rx_wire_events(
        {t: {"bytes": u1m_p[t], "baud": 1_000_000, "drift_pct": (-4.0 if t % 2 == 0 else +4.0), "jitter_clks": 1, "start_cyc": 110 + 7 * t} for t in range(4)}
    )
    u1m_r = run_compiled_on_live_rtl(
        u1m_opt, run_clks=u1m_clks, wire_events=u1m_ev, read_addrs=[D.thr_csr(t, D.T_RXDATA) for t in range(4) for _ in range(3)]
    )
    u1m_vals = [v & 0xFF for _, v in u1m_r["reads"]]
    live_proofs.append(
        {
            "name": "4port_uart_1mbps_drift_4pct",
            "rtl_pass": all(u1m_vals[t * 3 : (t + 1) * 3] == u1m_p[t] for t in range(4)) and u1m_r["cont_viol"] == 0,
            "wheel": u1m_opt.wheel,
        }
    )

    results["live_rtl_verification_summary"] = live_proofs
    results["summary"] = {
        "single_port_baseline_admissible": sum(1 for x in results["single_port_benchmarks"] if x["baseline_admissible"]),
        "single_port_superopt_admissible": sum(1 for x in results["single_port_benchmarks"] if x["superopt_admissible"]),
        "single_port_total": len(results["single_port_benchmarks"]),
        "multi_port_4thr_baseline_admissible": sum(1 for x in results["multi_port_4thread_benchmarks"] if x["baseline_admissible"]),
        "multi_port_4thr_superopt_admissible": sum(1 for x in results["multi_port_4thread_benchmarks"] if x["superopt_admissible"]),
        "multi_port_4thr_total": len(results["multi_port_4thread_benchmarks"]),
        "live_rtl_proofs_passed": sum(1 for x in live_proofs if x["rtl_pass"]),
        "live_rtl_proofs_total": len(live_proofs),
        "uart_115200_live_rtl_baseline_survival_pct": results["live_rtl_head_to_head_uart_115200"]["baseline_survival_pct"],
        "uart_115200_live_rtl_superopt_survival_pct": results["live_rtl_head_to_head_uart_115200"]["superopt_survival_pct"],
        "uart_115200_live_rtl_gain_pp": results["live_rtl_head_to_head_uart_115200"]["gain_pp"],
        "total_benchmark_elapsed_s": round(time.perf_counter() - t_start, 2),
    }

    if write_json:
        _RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
        _RESULTS_JSON.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")

    return results


def test_abs_edge_bresenham_unroller_and_onewire_manchester() -> None:
    """Verify generalized Bresenham --abs-edge unrolling, packed edge-wait RX, and wheel-aware/DPLL Manchester RX."""
    import random

    # 1. Non-integer slot NRZ TX (`194 ns` = 11.64 clks on d=4 wheel -> uniform drifts badly; Bresenham <= 2 clks!)
    nrz_src = """
    protocol ABS_NRZ_TX {
        clock 60 MHz;
        wheel = [0, 1, 2, 3];
        pins { tx: uo[0] push_pull init=1; }
        thread t0 [mode=tx, bits=10, order=lsb, autopull] {
            pull;
            repeat 20 {
                at_rate 5154639.175 Hz {
                    shift_out tx;
                }
            }
            halt;
        }
    }
    """
    with pytest.raises(TimingError):
        compile_protocol(nrz_src, superopt=False)
    c_ae = compile_protocol(nrz_src, superopt=True, superopt_config=SuperoptConfig(abs_edge=True))
    assert c_ae.metadata.get("abs_edge_opt") is not None
    assert abs(c_ae.timing_reports[0].error_pct) < 0.5, f"expected near-zero mean error, got {c_ae.timing_reports[0].error_pct}"
    # Verify actual wire transition timestamps have <= 2 clks max displacement (zero cumulative drift)
    tr_ae = simulate_thread_words(
        c_ae.threads[0].words32,
        c_ae.wheel,
        0,
        div=c_ae.threads[0].div,
        shift=c_ae.threads[0].shift,
        lanecfg=c_ae.threads[0].lanecfg,
        tx_fifo_init=[0x155, 0x155],
        max_cycles=1000,
    )
    t_bit_ideal = 60_000_000.0 / 5_154_639.175
    edges = [cyc for cyc, ov, _ in tr_ae.pin_events[1:]]
    assert len(edges) >= 16
    t0_e = edges[0]
    max_disp = max(abs((e - t0_e) - k * t_bit_ideal) for k, e in enumerate(edges))
    assert max_disp <= 2.5, f"Bresenham NRZ TX edge drift too high: {max_disp:.2f} clks"

    # 2. `at_rate ... { repeat N { ... } }` form
    ar_rpt_src = """
    protocol ABS_ATRATE_RPT {
        clock 60 MHz;
        wheel = [0, 1, 2, 3];
        pins { tx: uo[0] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=lsb, autopull] {
            pull;
            at_rate 1500.0 ns {
                repeat 8 {
                    shift_out tx;
                }
            }
            halt;
        }
    }
    """
    c_ar = compile_protocol(ar_rpt_src, superopt=True, superopt_config=SuperoptConfig(abs_edge=True))
    assert c_ar.metadata.get("abs_edge_opt") is not None
    assert c_ar.threads[0].insn_count <= 128

    # 3. PWM TX whose sub-segment roundings overshoot under baseline (20420.25 ns, N=56)
    pwm_src = """
    protocol ABS_PWM_BIG {
        clock 60 MHz;
        wheel = [0, 1, 2, 3];
        pins { out0: uo[0] push_pull init=0; }
        thread t0 [mode=tx, bits=14, order=lsb, autopull] {
            pull;
            repeat 56 {
                at_rate 20420.25 ns {
                    pulse out0=1 for 3669.09 ns;
                    shift_out out0 for 9396.94 ns;
                    pulse out0=0 for 7354.22 ns;
                }
            }
            halt;
        }
    }
    """
    c_pwm = compile_protocol(pwm_src, superopt=True, superopt_config=SuperoptConfig(abs_edge=True))
    assert c_pwm.threads[0].insn_count <= 128
    assert abs(c_pwm.timing_reports[0].error_pct) < 1.0

    # 4. Safe `wait_rise` + `shift_in` packing on distinct lanes (clocked receiver)
    sync_rx_src = """
    protocol ABS_SYNC_RX {
        clock 60 MHz;
        wheel = [0, 1, 2, 3];
        pins { d0: ui[0] input; clk_in: ui[1] input; }
        thread t0 [mode=rx, bits=8, order=lsb, autopush] {
            repeat 8 {
                wait_rise clk_in;
                shift_in d0;
            }
            halt;
        }
    }
    """
    c_srx_def = compile_protocol(sync_rx_src, superopt=False)
    c_srx_ae = compile_protocol(sync_rx_src, superopt=True, superopt_config=SuperoptConfig(abs_edge=True))
    assert c_srx_def.threads[0].insn_count == 4  # default scheduler stays conservative!
    assert c_srx_ae.threads[0].insn_count == 3   # packed wait_rise + shift_in into 1 bundle!

    # 5. Wheel-aware one-wire Manchester RX across d=3 AND d=4 with +/-0.5..1% drift over fresh seeds
    for d_rx, wheel_w in [(3, [0, 1, 2]), (4, [0, 1, 2, 3])]:
        for seed in (101, 202, 303):
            rng = random.Random(seed + d_rx * 1000)
            t_bit = 32.0 if d_rx == 4 else 24.0
            t_rate_ns = t_bit * (1e9 / 60e6) + 0.001
            d_clks = 1.25 * t_bit - (2.5 * d_rx - 0.5)
            d_ns = d_clks * (1e9 / 60e6)
            src_m = f"""
            protocol MANCH_D{d_rx}_S{seed} {{
                clock 60 MHz;
                wheel = {wheel_w};
                pins {{ io: uio[0] input; }}
                thread rx0 [mode=rx, bits=12, order=lsb, autopush, div=0] {{
                    repeat 2 {{
                        wait_low io;
                        delay {d_ns:.2f} ns;
                        repeat 12 {{ at_rate {t_rate_ns:.4f} ns {{ shift_in io; }} }}
                        wait_high io;
                    }}
                    halt;
                }}
            }}
            """
            cm = compile_protocol(src_m, superopt=False)
            words = [rng.randrange(1, 1 << 12) for _ in range(2)]
            for drift in (-0.007, 0.0, +0.007):
                t_eff = t_bit * (1.0 + drift)
                segs = []
                t_cur = 120.0
                for w in words:
                    segs.append((t_cur, 1))
                    t_cur += 0.5 * t_eff
                    segs.append((t_cur, 0))
                    for bi in range(12):
                        b = (w >> bi) & 1
                        t_cur += 0.5 * t_eff
                        segs.append((t_cur, 1 - b))
                        t_cur += 0.5 * t_eff
                        segs.append((t_cur, b))
                    t_cur += 1.5 * t_eff
                    segs.append((t_cur, 1))

                def _wfn(cyc: int, _s=segs) -> int:
                    if cyc < 120:
                        return 0xF
                    for end_t, val in _s:
                        if cyc < end_t:
                            return (0xF & ~1) | val
                    return 0xF

                tb = cm.threads[0]
                tr = simulate_thread_words(
                    tb.words32, cm.wheel, 0, div=tb.div, shift=tb.shift, lanecfg=tb.lanecfg,
                    lane_in_fn=_wfn, max_cycles=int(t_cur) + 400,
                )
                assert tr.rx_pushes == words, f"d={d_rx} seed={seed} drift={drift}: {tr.rx_pushes} != {words}"

    # 6. Fast (>= 5 Mbps) single-wire Manchester RX using hardware `wait_dpll` compiles cleanly
    for rate_mbps in (5, 10):
        dpll_src = f"""
        protocol MANCH_FAST_DPLL_{rate_mbps}M {{
            clock 60 MHz;
            pins {{ rx_in: ui[0] input; }}
            dpll dp0 [unit=0] {{
                pin_p = rx_in;
                rate = {rate_mbps} Mbps;
                mode = manchester;
                diff = false;
                start = any;
                kp = 1;
                ki = 1;
                eof_thresh = 15;
            }}
            thread rx0 [mode=rx, bits=16, order=lsb, autopush] {{
                repeat 16 {{
                    wait_dpll dp0;
                    shift_in dp0.bit;
                }}
                halt;
            }}
        }}
        """
        cd = compile_protocol(dpll_src, superopt=True)
        assert len(cd.dplls) == 1
        d_ctrl = int(cd.dplls[0]["ctrl"], 16)
        assert ((d_ctrl >> 1) & 1) == 1 and ((d_ctrl >> 2) & 1) == 0


if __name__ == "__main__":
    report = run_full_benchmark_suite(write_json=True)
    print(json.dumps(report["summary"], indent=2))
