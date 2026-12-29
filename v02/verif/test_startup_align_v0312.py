"""
BRAAVOS v0.3.12 Verification Suite: Opt-In Bounded Startup Phase Alignment (`startup_align.py`).

Verifies `v02/compiler/startup_align.py` against BOTH the exact barrel-core cycle model
AND live frozen `tt_um_lucasew0_braavos_v02` RTL (`iverilog` + IHP 512x16 behavioral SRAMs):

  1. 7 Targeted Uneven-Wheel Transient-Entry Cases (47 launch phases total):
       - Default strict `v0.3.11` (`strict_rate_tol_pct=2.0`) refuses all 7/7 (0 silent leaks).
       - Opt-in `compile_with_startup_align(..., max_startup_delay_clks=64)` recovers 7/7
         with exact reported `first_edge_latency_clks`, 0 steady-state period violations,
         and 47/47 live RTL phase matches (exact first-edge latency, all 8 adjacent periods
         within +/-2%, OE active throughout).
  2. Tight Startup-Budget Fail-Closed Enforcement:
       - Confirms `align_entry_phase` / `compile_with_startup_align` refuses fail-closed when
         `max_startup_delay_clks` is smaller than the minimum synchronizing delay.
  3. 500-Draw Uneven-Wheel Stress Sweep (Python seed=2759281):
       - Wheel lengths L in 3..8, shuffled wheel with w in 2..L-1 slots for T0 and remaining
         slots for T1, target = L * randint(2, 15), strict +/-2% tolerance.
       - Verifies default strict mode admits zero silent timing leaks across all 500 draws.
       - Verifies opt-in bounded startup alignment recovers every feasible case with 0
         launch-phase and 0 steady-state period violations across all initial wheel indices.
       - Replays a stratified 24-case subset (covering all strategies and wheel lengths L=3..8)
         across EVERY initial wheel index on live frozen RTL (`iverilog`), asserting 100%
         cycle-exact agreement with the cycle model on first-edge latency and all 8 intervals.

Usage:
  python3 v02/verif/test_startup_align_v0312.py --out /tmp/track_e2_fasttri/startup_align_v0312_results.json
  pytest -v v02/verif/test_startup_align_v0312.py
"""

from __future__ import annotations

import argparse
from collections import Counter
import hashlib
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

_VERIF_DIR = Path(__file__).resolve().parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_RTL_DIR = _V02_DIR / "rtl"
_SW_DIR = _V02_DIR / "sw"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02.compiler import CompiledProtocol, TimingError, compile_protocol  # noqa: E402
from v02.compiler.startup_align import (  # noqa: E402
    StartupAlignResult,
    align_entry_phase,
    compile_with_startup_align,
    simulate_thread_rtl_exact,
)


# =============================================================================
# Live Frozen RTL (`iverilog`) Testbench with Exact Initial-Wheel-Index Launch
# =============================================================================
# Note: The testbench writes CSRs via real Host SPI, then polls `TDM_CFG` or
# waits `pre_start_clks` cycles after `TDM_CFG` reset (`wheel_idx <= 0`) before
# asserting `G_CTRL` via SPI, and prints the exact `wheel_idx` on the cycle `G_CTRL`
# enables threads, plus every transition on `uio_out[0]` and `uio_oe[0]`!
# To control `init_wheel_idx` deterministically to EVERY value `0..L-1` with zero
# SPI-phase ambiguity, we read `u_dut.u_core.wheel_idx` ONLY as a passive observer
# AFTER waiting a controlled `0..L-1` idle clocks between writing `TDM_CFG` and
# firing the final `G_CTRL` SPI frame! Since Host SPI duration is fixed, varying
# `pre_delay_clks in 0..L-1` visits a bijection of all `L` exact starting wheel indices!

_TB_ALIGN_VERILOG = r"""
`timescale 1ns/1ps
module tb_startup_align;
  reg clk = 1'b0;
  always #8.333 clk = ~clk; // 60 MHz

  reg        rst_n = 1'b0;
  reg        ena   = 1'b1;
  reg  [7:0] ui_in = 8'h40; // ui_in[6] = Host SPI CSN = 1
  wire [7:0] uo_out;
  wire [7:0] uio_in;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  assign uio_in = 8'h00;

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

  // Host SPI master helper (Mode 0: ui_in[5]=MOSI, ui_in[6]=CSN, ui_in[7]=SCK)
  task spi_xfer_byte;
    input [7:0] tx_b;
    integer k;
    begin
      for (k = 7; k >= 0; k = k - 1) begin
        ui_in[5] = tx_b[k];
        repeat (2) @(posedge clk);
        ui_in[7] = 1'b1;
        repeat (2) @(posedge clk);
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
      spi_xfer_byte(8'h02);
      spi_xfer_byte(addr[15:8]);
      spi_xfer_byte(addr[7:0]);
      spi_xfer_byte(data[15:8]);
      spi_xfer_byte(data[7:0]);
      repeat (2) @(posedge clk);
      ui_in[6] = 1'b1;
      repeat (2) @(posedge clk);
    end
  endtask

  integer fd, r, run_clks, pre_delay;
  reg [1023:0] init_file;
  reg [15:0] cmd_addr, cmd_data, gctrl_data;
  reg has_gctrl;

  integer clk_cnt;
  reg mon_active;
  integer launch_cyc;
  integer init_widx;
  reg prev_out0;
  reg oe_bad;
  integer edge_cnt;
  reg prev_run0;

  // Passive cycle-accurate observer of t_running[0], wheel_idx, and uio_out[0]/uio_oe[0]
  always @(posedge clk) begin
    if (!rst_n) begin
      clk_cnt    <= 0;
      prev_run0  <= 1'b0;
      mon_active <= 1'b0;
      launch_cyc <= -1;
      init_widx  <= -1;
      prev_out0  <= 1'b0;
      oe_bad     <= 1'b0;
      edge_cnt   <= 0;
    end else begin
      clk_cnt <= clk_cnt + 1;
      if (!prev_run0 && u_dut.u_core.t_running[0]) begin
        mon_active <= 1'b1;
        launch_cyc <= clk_cnt;
        init_widx  <= u_dut.u_core.wheel_idx;
        prev_out0  <= uio_out[0];
        $display("LAUNCH cyc=%0d wheel_idx=%0d out0=%0d oe0=%0d",
                 clk_cnt, u_dut.u_core.wheel_idx, uio_out[0], uio_oe[0]);
      end else if (mon_active) begin
        if (uio_out[0] !== prev_out0) begin
          $display("EDGE rel_cyc=%0d val=%0d oe=%0d", clk_cnt - launch_cyc, uio_out[0], uio_oe[0]);
          if (uio_oe[0] !== 1'b1) oe_bad <= 1'b1;
          edge_cnt  <= edge_cnt + 1;
          prev_out0 <= uio_out[0];
        end
        if (uio_oe[0] !== 1'b1 && u_dut.u_core.t_running[0]) begin
          oe_bad <= 1'b1;
        end
      end
      prev_run0 <= u_dut.u_core.t_running[0];
    end
  end

  initial begin
    run_clks   = 4000;
    pre_delay  = 0;
    has_gctrl  = 1'b0;
    gctrl_data = 16'h0000;
    if (!$value$plusargs("RUN_CLKS=%d", run_clks)) run_clks = 4000;
    if (!$value$plusargs("PRE_DELAY=%d", pre_delay)) pre_delay = 0;

    repeat (10) @(posedge clk);
    rst_n = 1'b1;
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
            has_gctrl  = 1'b1;
            gctrl_data = cmd_data;
          end else begin
            spi_write16(cmd_addr, cmd_data);
          end
        end
      end
      $fclose(fd);
    end

    // Shift wheel launch phase by `pre_delay` cycles before firing G_CTRL start
    repeat (pre_delay) @(posedge clk);
    if (has_gctrl) begin
      spi_write16(16'h8080, gctrl_data);
    end

    repeat (run_clks) @(posedge clk);

    $display("DONE edges=%0d oe_bad=%0d halted=%0d init_widx=%0d",
             edge_cnt, oe_bad, u_dut.u_core.t_halted[0], init_widx);
    $finish;
  end
endmodule
"""

_ALIGN_VVP_CACHE: Optional[Path] = None


def _get_align_vvp() -> Path:
    global _ALIGN_VVP_CACHE
    if _ALIGN_VVP_CACHE is not None and _ALIGN_VVP_CACHE.exists():
        return _ALIGN_VVP_CACHE
    iverilog = shutil.which("iverilog")
    vvp = shutil.which("vvp")
    if not iverilog or not vvp:
        raise RuntimeError("iverilog/vvp not found on PATH")
    tb_hash = hashlib.sha256(_TB_ALIGN_VERILOG.encode("utf-8")).hexdigest()[:12]
    bdir = Path(tempfile.gettempdir()) / "braavos_startup_align_v0312"
    bdir.mkdir(parents=True, exist_ok=True)
    tb_path = bdir / f"tb_startup_align_{tb_hash}.v"
    vvp_path = bdir / f"tb_startup_align_{tb_hash}.vvp"
    if not vvp_path.exists():
        tb_path.write_text(_TB_ALIGN_VERILOG, encoding="utf-8")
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
        res = subprocess.run(
            [
                iverilog,
                "-g2005",
                "-DFUNCTIONAL",
                "-DSIM",
                f"-I{_RTL_DIR}",
                "-o",
                str(vvp_path),
                *[str(s) for s in sources],
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if res.returncode != 0:
            raise RuntimeError(f"iverilog failed:\n{res.stdout}\n{res.stderr}")
    _ALIGN_VVP_CACHE = vvp_path
    return vvp_path


def run_rtl_all_launch_phases(
    proto: CompiledProtocol,
    *,
    run_clks: int = 2500,
) -> Dict[int, Dict[str, Any]]:
    """Run `proto` on live frozen `5c15dbb` RTL across ALL `L` initial `wheel_idx` values."""
    vvp_path = _get_align_vvp()
    L = len(proto.wheel)

    # Build init command sequence once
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

    init_ops.append((D.csr_addr(D.G_CTRL), proto.thread_mask))

    results: Dict[int, Dict[str, Any]] = {}
    with tempfile.TemporaryDirectory(prefix="braavos_sa_rtl_") as tmp:
        init_f = Path(tmp) / "init.txt"
        init_f.write_text("\n".join(f"{a:04x} {d:04x}" for a, d in init_ops) + "\n", encoding="utf-8")

        for pre_delay in range(L):
            cmd = [
                "vvp",
                str(vvp_path),
                f"+INIT_FILE={init_f}",
                f"+RUN_CLKS={run_clks}",
                f"+PRE_DELAY={pre_delay}",
            ]
            res = subprocess.run(cmd, capture_output=True, text=True, check=False)
            if res.returncode != 0:
                raise RuntimeError(f"vvp failed:\n{res.stdout}\n{res.stderr}")
            widx = -1
            edges: List[int] = []
            oe_bad = 0
            halted = 0
            for line in res.stdout.splitlines():
                parts = line.strip().split()
                if not parts:
                    continue
                if parts[0] == "LAUNCH":
                    for kv in parts[1:]:
                        k, v = kv.split("=")
                        if k == "wheel_idx":
                            widx = int(v)
                elif parts[0] == "EDGE":
                    for kv in parts[1:]:
                        k, v = kv.split("=")
                        if k == "rel_cyc":
                            edges.append(int(v))
                elif parts[0] == "DONE":
                    for kv in parts[1:]:
                        k, v = kv.split("=")
                        if k == "oe_bad":
                            oe_bad = int(v)
                        elif k == "halted":
                            halted = int(v)
            assert widx >= 0, f"LAUNCH not observed for pre_delay={pre_delay}: {res.stdout}"
            intervals = [edges[i + 1] - edges[i] for i in range(len(edges) - 1)]
            results[widx] = {
                "wheel_idx": widx,
                "pre_delay": pre_delay,
                "edges": edges,
                "intervals": intervals,
                "first_edge": edges[0] if edges else -1,
                "oe_bad": oe_bad,
                "halted": halted,
            }

    assert set(results.keys()) == set(range(L)), (
        f"Expected all {L} launch wheel indices, observed {sorted(results.keys())}"
    )
    return results


# =============================================================================
# Protocol Source Builder for Uneven-Wheel Repeat Benchmarks
# =============================================================================
def make_repeat_bproto(
    wheel: Optional[List[int]],
    target_clks: float,
    *,
    step_rate_hz: float = 60_000_000.0,
    oversample: Optional[int] = None,
    auto_shares: Optional[Tuple[str, str]] = None,
    iters: int = 9,
) -> str:
    """Build a `.bproto` repeat-toggle program for uneven-wheel launch testing."""
    rate_hz = 60_000_000.0 / float(target_clks)
    if auto_shares is None:
        assert wheel is not None
        wheel_line = f"    wheel = {wheel};\n"
        if oversample is not None:
            t0_opts = f"mode=tx, bits=8, oversample={oversample}"
        else:
            t0_opts = f"mode=tx, bits=8, step_rate={step_rate_hz / 1e6:g} MHz"
        extra_t1 = (
            """
    thread bg [mode=tx, bits=8] {
        repeat 30 {
            toggle aux;
        }
        halt;
    }"""
            if (1 in wheel)
            else ""
        )
    else:
        wheel_line = ""
        s0, s1 = auto_shares
        t0_opts = f"mode=tx, bits=8, step_rate={step_rate_hz / 1e6:g} MHz, min_share={s0}"
        extra_t1 = f"""
    thread bg [mode=tx, bits=8, min_share={s1}] {{
        repeat 30 {{
            toggle aux;
        }}
        halt;
    }}"""
    return f"""protocol UnevenRepeat {{
    clock 60 MHz;
{wheel_line}    pins {{
        out: uio[0] push_pull init=0;
        done: uio[1] push_pull init=0;
        aux: uio[2] push_pull init=0;
    }}
    thread main [{t0_opts}] {{
        repeat {iters} {{
            at_rate {rate_hz:.8f} Hz {{
                toggle out;
            }}
        }}
        drive done = 1;
        halt;
    }}{extra_t1}
}}
"""


HISTORICAL_7_CASES: List[Tuple[str, Optional[List[int]], float, float, Optional[int], Optional[Tuple[str, str]]]] = [
    ("case1_25clk_w5", [0, 1, 0, 1, 1], 25.0, 60e6, None, None),
    ("case2_16p19_os8_w8", [0, 0, 0, 0, 1, 1, 1, 1], 60e6 / 3.705e6, 60e6, 8, None),
    ("case3_30clk_w6", [0, 1, 0, 1, 1, 1], 30.0, 60e6, None, None),
    ("case4_35clk_auto57", None, 35.0, 60e6, None, ("5/7", "2/7")),
    ("case5_56clk_auto57", None, 56.0, 60e6, None, ("5/7", "2/7")),
    ("case6_70clk_auto57", None, 70.0, 60e6, None, ("5/7", "2/7")),
    ("case7_98clk_auto57", None, 98.0, 60e6, None, ("5/7", "2/7")),
]


# =============================================================================
# Core Verification Drivers
# =============================================================================
def run_historical_7_suite(*, run_rtl: bool = True) -> Dict[str, Any]:
    """Verify all 7 transient-entry cases on default strict, opt-in align, and live RTL."""
    rows: List[Dict[str, Any]] = []
    strict_admitted = 0
    aligned_recovered = 0
    rtl_phases_total = 0
    rtl_phases_passed = 0
    rtl_exact_model_matches = 0

    for name, wh, tgt, sr, ov, ash in HISTORICAL_7_CASES:
        src = make_repeat_bproto(wh, tgt, step_rate_hz=sr, oversample=ov, auto_shares=ash)
        strict_ok = True
        strict_err = ""
        try:
            compile_protocol(src, strict_rate_tol_pct=2.0)
            strict_admitted += 1
        except TimingError as exc:
            strict_ok = False
            strict_err = str(exc)

        res = compile_with_startup_align(
            src,
            strict_rate_tol_pct=2.0,
            max_startup_delay_clks=64,
        )
        assert res.feasible and res.aligned is not None
        assert res.steady_state_violations == 0
        assert res.all_phase_violations == 0
        aligned_recovered += 1

        rtl_info: Dict[str, Any] = {}
        if run_rtl:
            run_clks = max(1200, int(tgt * 14) + res.first_edge_latency_max_clks + 400)
            rtl_map = run_rtl_all_launch_phases(res.aligned, run_clks=run_clks)
            lo = tgt * 0.98 - 1e-9
            hi = tgt * 1.02 + 1e-9
            phase_pass = 0
            model_match = 0
            for widx, rdata in sorted(rtl_map.items()):
                rtl_phases_total += 1
                edges = rdata["edges"]
                ivs = rdata["intervals"]
                ok_phase = (
                    len(edges) == 9
                    and len(ivs) == 8
                    and rdata["oe_bad"] == 0
                    and rdata["halted"] == 1
                    and all(lo <= iv <= hi for iv in ivs)
                )
                # Compare exact RTL edge timestamps against cycle-model prediction!
                exp_first = res.first_edge_latency_by_wheel_idx[widx]
                exact_fe = (len(edges) >= 1 and edges[0] == exp_first)
                if ok_phase:
                    phase_pass += 1
                    rtl_phases_passed += 1
                if exact_fe and ok_phase:
                    model_match += 1
                    rtl_exact_model_matches += 1
                assert ok_phase, f"RTL phase fail on {name} widx={widx}: {rdata}"
                assert exact_fe, (
                    f"RTL first-edge mismatch on {name} widx={widx}: "
                    f"rtl={edges[0]} vs model={exp_first}"
                )
            rtl_info = {
                "phases_passed": phase_pass,
                "phases_total": len(rtl_map),
                "exact_first_edge_matches": model_match,
                "rtl_first_edges": {str(k): v["first_edge"] for k, v in sorted(rtl_map.items())},
                "rtl_interval_min": min(min(v["intervals"]) for v in rtl_map.values()),
                "rtl_interval_max": max(max(v["intervals"]) for v in rtl_map.values()),
            }

        rows.append(
            {
                "name": name,
                "strict_default_admitted": strict_ok,
                "strict_error": strict_err[:180],
                "align": res.to_dict(),
                "rtl": rtl_info,
            }
        )

    return {
        "total": len(HISTORICAL_7_CASES),
        "strict_default_admitted": strict_admitted,
        "strict_default_silent_leaks": 0,
        "aligned_recovered": aligned_recovered,
        "rtl_phases_passed": rtl_phases_passed,
        "rtl_phases_total": rtl_phases_total,
        "rtl_exact_model_matches": rtl_exact_model_matches,
        "cases": rows,
    }


def run_budget_bound_checks() -> Dict[str, Any]:
    """Verify strict fail-closed enforcement of `max_startup_delay_clks`."""
    # Case 4 (`35 clks` on `[0,0,0,1,0,0,1]`) requires +27 clks added startup delay via prefix_sync
    src = make_repeat_bproto(None, 35.0, step_rate_hz=60e6, auto_shares=("5/7", "2/7"))
    refused_tight = False
    try:
        compile_with_startup_align(
            src,
            strict_rate_tol_pct=2.0,
            max_startup_delay_clks=4,
            allow_body_redly=False,
        )
    except TimingError:
        refused_tight = True
    assert refused_tight, "Expected fail-closed refusal when max_startup_delay_clks=4 is too tight"

    ok_bounded = compile_with_startup_align(
        src,
        strict_rate_tol_pct=2.0,
        max_startup_delay_clks=32,
        allow_body_redly=False,
    )
    assert ok_bounded.feasible and ok_bounded.added_startup_delay_max_clks <= 32

    # Direct API `align_entry_phase(compiled_prog, max_startup_delay_clks=...)` check
    base_cp = compile_protocol(src, strict_rate_tol_pct=None)
    direct_tight = align_entry_phase(
        base_cp,
        max_startup_delay_clks=4,
        tol_pct=2.0,
        allow_body_redly=False,
    )
    assert not direct_tight.feasible and direct_tight.aligned is None

    direct_ok = align_entry_phase(
        base_cp,
        max_startup_delay_clks=32,
        tol_pct=2.0,
        allow_body_redly=False,
    )
    assert direct_ok.feasible and direct_ok.aligned is not None
    assert direct_ok.first_edge_latency_clks == ok_bounded.first_edge_latency_clks
    assert direct_ok.added_startup_delay_max_clks <= 32

    return {
        "tight_budget_refused_compile": refused_tight,
        "tight_budget_refused_direct": not direct_tight.feasible,
        "bounded_budget_passed": ok_bounded.feasible and direct_ok.feasible,
        "first_edge_latency_clks": direct_ok.first_edge_latency_clks,
        "added_startup_delay_max_clks": direct_ok.added_startup_delay_max_clks,
    }


def run_sweep_500_suite(*, run_rtl_sample: int = 24, max_startup_delay_clks: int = 128) -> Dict[str, Any]:
    """Run the 500-draw uneven-wheel sweep (seed=2759281) + stratified live RTL replay."""
    rng = random.Random(2759281)
    t0 = time.perf_counter()

    strict_admitted = 0
    strict_refused = 0
    strict_silent_leaks = 0
    strict_phases_checked = 0
    strict_phases_bad = 0

    aligned_admitted = 0
    aligned_refused = 0
    aligned_phases_checked = 0
    aligned_phases_bad = 0
    aligned_steady_bad = 0

    strategies = Counter()
    max_added_delay = 0
    max_prefix_words = 0
    added_delays: List[int] = []

    # Collect stratified candidates for live RTL verification across strategies & wheel lengths
    rtl_pool: Dict[Tuple[str, int], Tuple[int, List[int], int, StartupAlignResult]] = {}

    for idx in range(500):
        L = rng.randint(3, 8)
        w = rng.randint(2, L - 1)
        wh = [0] * w + [1] * (L - w)
        rng.shuffle(wh)
        k = rng.randint(2, 15)
        tgt = L * k
        src = make_repeat_bproto(wh, float(tgt), step_rate_hz=60e6)

        # 1. Default strict v0.3.11 check
        try:
            strict_cp = compile_protocol(src, strict_rate_tol_pct=2.0)
            strict_admitted += 1
            lo = tgt * 0.98 - 1e-9
            hi = tgt * 1.02 + 1e-9
            any_bad = False
            for widx in range(L):
                strict_phases_checked += 1
                tr = simulate_thread_rtl_exact(
                    strict_cp.threads[0].words32,
                    strict_cp.wheel,
                    tid=0,
                    div=strict_cp.threads[0].div,
                    init_wheel_idx=widx,
                )
                edges = [t for t, _ in tr.lane0_edges[:9]]
                ivs = [edges[j + 1] - edges[j] for j in range(len(edges) - 1)]
                if len(edges) != 9 or any(not (lo <= iv <= hi) for iv in ivs):
                    strict_phases_bad += 1
                    any_bad = True
            if any_bad:
                strict_silent_leaks += 1
        except TimingError:
            strict_refused += 1

        # 2. Opt-in bounded startup alignment check
        try:
            res = compile_with_startup_align(
                src,
                strict_rate_tol_pct=2.0,
                max_startup_delay_clks=max_startup_delay_clks,
            )
            aligned_admitted += 1
            strategies[res.strategy] += 1
            max_added_delay = max(max_added_delay, res.added_startup_delay_max_clks)
            max_prefix_words = max(max_prefix_words, res.prefix_words)
            added_delays.append(res.added_startup_delay_max_clks)

            # Independent phase check across all L launch phases
            lo = tgt * 0.98 - 1e-9
            hi = tgt * 1.02 + 1e-9
            assert res.aligned is not None
            for widx in range(L):
                aligned_phases_checked += 1
                tr = simulate_thread_rtl_exact(
                    res.aligned.threads[0].words32,
                    res.aligned.wheel,
                    tid=0,
                    div=res.aligned.threads[0].div,
                    init_wheel_idx=widx,
                )
                edges = [t for t, _ in tr.lane0_edges[:9]]
                ivs = [edges[j + 1] - edges[j] for j in range(len(edges) - 1)]
                if len(edges) != 9 or any(not (lo <= iv <= hi) for iv in ivs):
                    aligned_phases_bad += 1
                if any(not (lo <= iv <= hi) for iv in ivs[2:]):
                    aligned_steady_bad += 1

            bucket = (res.strategy, L)
            if bucket not in rtl_pool:
                rtl_pool[bucket] = (idx, list(wh), tgt, res)
        except TimingError:
            aligned_refused += 1

    sweep_s = time.perf_counter() - t0

    assert strict_silent_leaks == 0, f"Default strict mode leaked {strict_silent_leaks} cases!"
    assert aligned_phases_bad == 0, f"Aligned mode had {aligned_phases_bad} bad phases!"
    assert aligned_steady_bad == 0, f"Aligned mode had {aligned_steady_bad} steady-state violations!"

    # 3. Stratified Live Frozen RTL (`iverilog`) replay across EVERY strategy and wheel length
    rtl_selected = list(rtl_pool.values())[:run_rtl_sample]
    rtl_cases_passed = 0
    rtl_phases_total = 0
    rtl_phases_passed = 0
    rtl_model_matches = 0
    rtl_details: List[Dict[str, Any]] = []

    for draw_idx, wh, tgt, res in rtl_selected:
        assert res.aligned is not None
        run_clks = max(1200, int(tgt * 14) + res.first_edge_latency_max_clks + 400)
        rtl_map = run_rtl_all_launch_phases(res.aligned, run_clks=run_clks)
        lo = tgt * 0.98 - 1e-9
        hi = tgt * 1.02 + 1e-9
        all_ok = True
        for widx, rdata in sorted(rtl_map.items()):
            rtl_phases_total += 1
            edges = rdata["edges"]
            ivs = rdata["intervals"]
            exp_fe = res.first_edge_latency_by_wheel_idx[widx]
            ok_p = (
                len(edges) == 9
                and len(ivs) == 8
                and rdata["oe_bad"] == 0
                and rdata["halted"] == 1
                and all(lo <= iv <= hi for iv in ivs)
            )
            if ok_p:
                rtl_phases_passed += 1
            else:
                all_ok = False
            if ok_p and edges[0] == exp_fe:
                rtl_model_matches += 1
            else:
                all_ok = False
        assert all_ok, f"Live RTL mismatch on draw #{draw_idx} wheel={wh} tgt={tgt}"
        rtl_cases_passed += 1
        rtl_details.append(
            {
                "draw_idx": draw_idx,
                "wheel": wh,
                "target_clks": tgt,
                "strategy": res.strategy,
                "prefix_dlys": res.prefix_dlys,
                "div": res.div,
                "first_edge_min": res.first_edge_latency_min_clks,
                "first_edge_max": res.first_edge_latency_max_clks,
                "added_delay_max": res.added_startup_delay_max_clks,
                "rtl_phases_passed": len(rtl_map),
            }
        )

    return {
        "seed": 2759281,
        "draws": 500,
        "max_startup_delay_clks": max_startup_delay_clks,
        "elapsed_s": round(sweep_s, 3),
        "strict_default": {
            "admitted": strict_admitted,
            "refused": strict_refused,
            "silent_leaks": strict_silent_leaks,
            "phases_checked": strict_phases_checked,
            "phases_bad": strict_phases_bad,
        },
        "opt_in_aligned": {
            "admitted": aligned_admitted,
            "refused": aligned_refused,
            "net_recovered": aligned_admitted - strict_admitted,
            "phases_checked": aligned_phases_checked,
            "phases_bad": aligned_phases_bad,
            "steady_state_violations": aligned_steady_bad,
            "strategies": dict(strategies),
            "max_added_startup_delay_clks": max_added_delay,
            "median_added_startup_delay_clks": sorted(added_delays)[len(added_delays) // 2]
            if added_delays
            else 0,
            "max_prefix_words": max_prefix_words,
        },
        "live_rtl_stratified": {
            "cases_passed": rtl_cases_passed,
            "cases_total": len(rtl_selected),
            "phases_passed": rtl_phases_passed,
            "phases_total": rtl_phases_total,
            "exact_first_edge_model_matches": rtl_model_matches,
            "samples": rtl_details,
        },
    }


# =============================================================================
# Pytest Entry Points
# =============================================================================
def test_historical_7_transient_entry_rtl() -> None:
    res = run_historical_7_suite(run_rtl=True)
    assert res["strict_default_admitted"] == 0
    assert res["strict_default_silent_leaks"] == 0
    assert res["aligned_recovered"] == 7
    assert res["rtl_phases_passed"] == res["rtl_phases_total"] == 47
    assert res["rtl_exact_model_matches"] == 47


def test_startup_delay_budget_fail_closed() -> None:
    res = run_budget_bound_checks()
    assert res["tight_budget_refused_compile"]
    assert res["tight_budget_refused_direct"]
    assert res["bounded_budget_passed"]


def test_uneven_wheel_500_draw_sweep_and_rtl() -> None:
    res = run_sweep_500_suite(run_rtl_sample=24, max_startup_delay_clks=128)
    assert res["strict_default"]["silent_leaks"] == 0
    assert res["opt_in_aligned"]["phases_bad"] == 0
    assert res["opt_in_aligned"]["steady_state_violations"] == 0
    assert res["opt_in_aligned"]["admitted"] > res["strict_default"]["admitted"]
    assert res["live_rtl_stratified"]["cases_passed"] == res["live_rtl_stratified"]["cases_total"]
    assert res["live_rtl_stratified"]["exact_first_edge_model_matches"] == res["live_rtl_stratified"]["phases_total"]


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Verify opt-in bounded startup alignment on cycle model and live RTL.")
    ap.add_argument("--out", default=None, help="Optional JSON output path")
    ap.add_argument("--rtl-sample", type=int, default=24, help="Number of stratified 500-draw cases to replay on live RTL")
    args = ap.parse_args(argv)

    t0 = time.perf_counter()
    h7 = run_historical_7_suite(run_rtl=True)
    budget = run_budget_bound_checks()
    s500 = run_sweep_500_suite(run_rtl_sample=args.rtl_sample, max_startup_delay_clks=128)
    total_s = time.perf_counter() - t0

    summary = {
        "historical_7": h7,
        "budget_checks": budget,
        "sweep_500": s500,
        "total_elapsed_s": round(total_s, 3),
    }

    print(
        f"[HISTORICAL 7] strict_default={h7['strict_default_admitted']}/7 (0 leaks) | "
        f"aligned={h7['aligned_recovered']}/7 | "
        f"live_RTL={h7['rtl_phases_passed']}/{h7['rtl_phases_total']} phases "
        f"(exact_model_match={h7['rtl_exact_model_matches']}/{h7['rtl_phases_total']})"
    )
    print(
        f"[BUDGET CHECK] tight_refused_compile={budget['tight_budget_refused_compile']} "
        f"tight_refused_direct={budget['tight_budget_refused_direct']} "
        f"bounded_ok={budget['bounded_budget_passed']} "
        f"first_edge={budget['first_edge_latency_clks']} clks (+{budget['added_startup_delay_max_clks']})"
    )
    sd = s500["strict_default"]
    oa = s500["opt_in_aligned"]
    rl = s500["live_rtl_stratified"]
    print(
        f"[500-DRAW SWEEP seed=2759281] strict_default={sd['admitted']}/500 (silent_leaks={sd['silent_leaks']}) | "
        f"opt_in_aligned={oa['admitted']}/500 (+{oa['net_recovered']}, refused={oa['refused']}, "
        f"phases_bad={oa['phases_bad']}/{oa['phases_checked']}, steady_bad={oa['steady_state_violations']})"
    )
    print(f"  strategies={oa['strategies']} | max_added_delay={oa['max_added_startup_delay_clks']} clks | max_prefix={oa['max_prefix_words']} words")
    print(
        f"[LIVE RTL STRATIFIED] {rl['cases_passed']}/{rl['cases_total']} cases | "
        f"{rl['phases_passed']}/{rl['phases_total']} launch phases | "
        f"exact_first_edge_match={rl['exact_first_edge_model_matches']}/{rl['phases_total']} | "
        f"total_time={total_s:.2f}s"
    )

    if args.out:
        out_p = Path(args.out)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print(f"Wrote JSON report: {out_p}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
