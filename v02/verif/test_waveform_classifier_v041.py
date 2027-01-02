#!/usr/bin/env python3
"""
BRAAVOS v0.4.1 Verification Suite: Ambiguity Witness & Sparse-Sampling Waveform Classifier.

Verifies `v02/compiler/waveform_classifier.py` across:
  1. Exact Ambiguity Witness refutation (d=0 collision, d=1 adjacent, and d=2 equidistant
     1-flip midpoint such as `000000111111` equidistant from shifted `000001111111` and
     `000000011111`) and fail-closed Erasure/Abstention Guard compilation (`v02_asm` + `.bproto`).
  2. Independent brute-force minimality proof verifying `synthesize_minimal_sample_mask`
     always finds the globally smallest sample subset with inter-class distance >= 3 across
     all legal `+/-1`-tick shifts and boundary bits.
  3. 256-Alphabet Deterministic SHA-256 Analytical Sweep spanning 12-tick and 16-tick
     2-, 3-, and 4-symbol waveform families, reporting exact counts solved with 3 / 4 / 5 / 6+
     sample positions vs explicit ambiguity-witness abstentions and 128-word IMEM + issue-slot
     budget feasibility.
  4. Live unmodified `v0.4.1` RTL simulations (`iverilog` + IHP 512x16 behavioral SRAMs)
     of 6 representative compiled VLIW classifiers & erasure guard under:
       - Clean symbols -> 100% decoded,
       - Single-bit-flipped & `+/-1`-tick shifted symbols -> 100% corrected,
       - Ambiguous/invalid out-of-ball symbols and concrete ambiguity witnesses ->
         100% erased/abstained with 0 silent wrong replies and 0 spurious RX FIFO pushes.
  5. Complete machine-verifiable JSON receipt saved to
     `v02/verif/results/waveform_classifier_v041.json`.

Usage:
  python3 v02/verif/test_waveform_classifier_v041.py
  pytest -v v02/verif/test_waveform_classifier_v041.py
"""

from __future__ import annotations

from collections import Counter
import copy
import hashlib
import itertools
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import pytest

_VERIF_DIR = Path(__file__).resolve().parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_RTL_DIR = _V02_DIR / "rtl"
_SW_DIR = _V02_DIR / "sw"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"
RESULTS_JSON = _VERIF_DIR / "results" / "waveform_classifier_v041.json"

for _p in (str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from v02.compiler.waveform_classifier import (  # noqa: E402
    CompiledWaveformClassifier,
    IMEM_WORD_LIMIT,
    WaveformAlphabet,
    bitstring_to_int,
    compile_waveform_classifier,
    expand_shifted_words,
    hamming_distance,
    project_word,
    synthesize_minimal_sample_mask,
    verify_vliw_classifier_symbolic,
)


# =============================================================================
# 1. Deterministic SHA-256 256-Alphabet Generator (12-tick & 16-tick)
# =============================================================================

SWEEP_SEED_PREFIX = "braavos-v041-wf-sweep"


def _sha256_bytes(tag: str) -> bytes:
    return hashlib.sha256(tag.encode("utf-8")).digest()


def _make_rll_wave(digest: bytes, offset: int, length: int, min_run: int, max_run: int) -> str:
    bits: List[str] = []
    cur = digest[offset % len(digest)] & 1
    idx = offset + 1
    while len(bits) < length:
        span = min_run + (digest[idx % len(digest)] % (max_run - min_run + 1))
        idx += 1
        bits.extend([str(cur)] * span)
        cur ^= 1
    return "".join(bits[:length])


def generate_256_deterministic_alphabets() -> List[Tuple[str, WaveformAlphabet]]:
    """Generate 256 diverse deterministic 12/16-tick waveform alphabets seeded via SHA-256.

    Stratified into four 64-alphabet families:
      - Family A (0..63):   2-symbol 12/16-tick PWM, dual-pulse, and RLL waveforms
      - Family B (64..127): 3-symbol {0, 1, START} 12/16-tick framed waveforms
      - Family C (128..191): 4-symbol {0, 1, START, END} 12/16-tick protocol waveforms
      - Family D (192..255): Mixed 2-symbol & 4-symbol custom RLL & boundary-mode waveforms
    """
    out: List[Tuple[str, WaveformAlphabet]] = []

    # Family A (64 alphabets): 2-symbol PWM, dual-pulse, and RLL waveforms
    for i in range(64):
        d = _sha256_bytes(f"{SWEEP_SEED_PREFIX}-A:{i:03d}")
        L = 12 if (i % 2 == 0) else 16
        if i == 0:
            # Canonical ambiguity witness: 000011111111 (+1->000001111111) vs 000000001111 (-1->000000011111)
            syms = {"0": "000011111111", "1": "000000001111"}
        elif i % 4 == 1:
            w0 = 2 + (d[0] % (L - 5))
            gap = 2 + (d[1] % 6)
            w1 = min(L - 2, w0 + gap)
            if w1 == w0:
                w1 = max(2, w0 - 3)
            syms = {"0": "0" * w0 + "1" * (L - w0), "1": "0" * w1 + "1" * (L - w1)}
        elif i % 4 == 2:
            p1 = 2 + (d[2] % 3)
            p2 = 2 + (d[3] % 2)
            p3 = 2 + (d[4] % 2)
            p4 = 2 + (d[5] % 2)
            rem = max(0, L - (p1 + p2 + p3 + p4))
            w_b = ("0" * p1 + "1" * p2 + "0" * p3 + "1" * p4 + "0" * rem)[:L]
            w_a = "1" * L if (d[6] & 1) else ("1" * (L - 2) + "00")
            if d[7] & 1:
                w_a = "".join("0" if c == "1" else "1" for c in w_a)
                w_b = "".join("0" if c == "1" else "1" for c in w_b)
            syms = {"0": w_a, "1": w_b}
        else:
            min_r = 2 + (d[0] % 2)
            max_r = min_r + 2 + (d[1] % 3)
            w0 = _make_rll_wave(d, 2, L, min_r, max_r)
            w1 = _make_rll_wave(d, 16, L, min_r, max_r)
            if w0 == w1:
                w1 = "".join("0" if c == "1" else "1" for c in w0)
            syms = {"0": w0, "1": w1}
        out.append(("family_A_2sym", WaveformAlphabet.from_dict(f"famA_{i:03d}_{L}t", syms)))

    # Family B (64 alphabets): 3-symbol {0, 1, START}
    for i in range(64):
        d = _sha256_bytes(f"{SWEEP_SEED_PREFIX}-B:{i:03d}")
        L = 12 if (i % 2 == 0) else 16
        if i % 2 == 0:
            codebook_5 = ["00000", "11100", "00111", "11011"]
            perm = [d[0] % 4, (d[0] + 1) % 4, (d[0] + 2) % 4]
            inv_mask = d[1] & 0x1F
            lens = [3, 3, 3, 3, 4] if L == 16 else ([3, 2, 3, 2, 2] if (d[2] & 1) else [2, 3, 2, 3, 2])
            syms = {}
            for s_idx, nm in enumerate(("0", "1", "START")):
                cw = codebook_5[perm[s_idx]]
                w = "".join(
                    str(int(ch) ^ ((inv_mask >> b_idx) & 1)) * lens[b_idx]
                    for b_idx, ch in enumerate(cw)
                )[:L]
                if (d[3 + s_idx] % 3) == 0:
                    pos = 1 + (d[6 + s_idx] % (L - 2))
                    w = w[:pos] + ("0" if w[pos] == "1" else "1") + w[pos + 1:]
                syms[nm] = w
        else:
            min_r = 3 if L == 16 else 2
            syms = {
                "0": _make_rll_wave(d, 0, L, min_r, 5),
                "1": _make_rll_wave(d, 10, L, min_r, 5),
                "START": _make_rll_wave(d, 20, L, min_r, 5),
            }
        out.append(("family_B_3sym", WaveformAlphabet.from_dict(f"famB_{i:03d}_{L}t", syms)))

    # Family C (64 alphabets): 4-symbol {0, 1, START, END}
    for i in range(64):
        d = _sha256_bytes(f"{SWEEP_SEED_PREFIX}-C:{i:03d}")
        L = 16 if (i % 3 != 0) else 12
        codebook_5 = ["00000", "11100", "00111", "11011"]
        inv_mask = d[0] & 0x1F
        rot = d[1] % 5
        lens = [3, 3, 3, 3, 4] if L == 16 else [3, 2, 3, 2, 2]
        lens = lens[rot:] + lens[:rot]
        syms = {}
        for s_idx, nm in enumerate(("0", "1", "START", "END")):
            cw = codebook_5[s_idx]
            cw = cw[rot:] + cw[:rot]
            w = "".join(
                str(int(ch) ^ ((inv_mask >> b_idx) & 1)) * lens[b_idx]
                for b_idx, ch in enumerate(cw)
            )[:L]
            if (d[2 + s_idx] % 4) == 0:
                pos = d[6 + s_idx] % L
                w = w[:pos] + ("0" if w[pos] == "1" else "1") + w[pos + 1:]
            syms[nm] = w
        out.append(("family_C_4sym", WaveformAlphabet.from_dict(f"famC_{i:03d}_{L}t", syms)))

    # Family D (64 alphabets): Mixed 2-symbol & 4-symbol custom waveforms across boundary modes
    for i in range(64):
        d = _sha256_bytes(f"{SWEEP_SEED_PREFIX}-D:{i:03d}")
        L = 12 if (i % 2 == 0) else 16
        bmode = ("any", "idle_low", "idle_high", "clamp")[d[0] % 4]
        if i % 2 == 0:
            base = _make_rll_wave(d, 1, L, 2, 3)
            chars = list(base)
            start = 1 + (d[10] % (L - 6))
            width = 3 + (d[11] % 5)
            for p in range(start, min(L, start + width)):
                chars[p] = "0" if chars[p] == "1" else "1"
            syms = {"S0": base, "S1": "".join(chars)}
        else:
            min_r = 3 if L == 16 else 2
            syms = {
                "S0": _make_rll_wave(d, 0, L, min_r, 6),
                "S1": _make_rll_wave(d, 8, L, min_r, 6),
                "S2": _make_rll_wave(d, 16, L, min_r, 6),
                "S3": _make_rll_wave(d, 24, L, min_r, 6),
            }
        out.append(("family_D_custom", WaveformAlphabet.from_dict(f"famD_{i:03d}_{L}t", syms, boundary_mode=bmode)))

    assert len(out) == 256
    return out


# =============================================================================
# 2. Live Unmodified `v0.4.1` RTL (`iverilog`) Testbench
# =============================================================================

_TB_WF_VERILOG = r"""
`timescale 1ns/1ps
module tb_waveform_classifier_v041;
  reg clk = 1'b0;
  always #8.333 clk = ~clk; // 60 MHz

  reg        rst_n = 1'b0;
  reg        ena   = 1'b1;
  reg  [7:0] ui_in = 8'h40; // ui_in[6] = Host SPI CSN = 1, ui_in[1] = SYM_STROBE = 0, ui_in[0] = WF_IN = 0
  wire [7:0] uo_out;
  wire [7:0] uio_in = 8'h00;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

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

  // Host SPI Mode 0 master (ui_in[5]=MOSI, ui_in[6]=CSN, ui_in[7]=SCK)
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

  integer fd_init, fd_stim, r;
  reg [1023:0] init_file, stim_file;
  reg [15:0] cmd_addr, cmd_data;
  integer clks_per_tick, phase_offset;

  integer sym_idx, tick_len, t, c;
  reg [31:0] word_bits;

  // Passive per-symbol hardware monitor
  reg        mon_win;
  integer    win_cyc;
  reg        seen_valid;
  reg        seen_erasure;
  reg        both_high;
  reg        code_glitch;
  reg [1:0]  latched_code;
  integer    rxf_push_cnt;
  integer    dec_cyc;

  always @(posedge clk) begin
    if (!rst_n || !mon_win) begin
      win_cyc <= 0;
    end else begin
      win_cyc <= win_cyc + 1;
      if (uo_out[2] && uo_out[3]) begin
        both_high <= 1'b1;
      end
      if (uo_out[2]) begin
        if (!seen_valid) begin
          seen_valid   <= 1'b1;
          latched_code <= uo_out[1:0];
          if (dec_cyc < 0) dec_cyc <= win_cyc;
        end else if (uo_out[1:0] !== latched_code) begin
          code_glitch <= 1'b1;
        end
      end
      if (uo_out[3]) begin
        if (!seen_erasure) begin
          seen_erasure <= 1'b1;
          if (dec_cyc < 0) dec_cyc <= win_cyc;
        end
      end
      if (u_dut.u_core.rxf_push[0]) begin
        rxf_push_cnt <= rxf_push_cnt + 1;
      end
    end
  end

  integer clear_bad;
  integer sym_total;

  initial begin
    clks_per_tick = 8;
    phase_offset  = 0;
    mon_win       = 1'b0;
    clear_bad     = 0;
    sym_total     = 0;
    if (!$value$plusargs("CLKS_PER_TICK=%d", clks_per_tick)) clks_per_tick = 8;
    if (!$value$plusargs("PHASE_OFFSET=%d", phase_offset)) phase_offset = 0;

    repeat (10) @(posedge clk);
    rst_n = 1'b1;
    repeat (6) @(posedge clk);

    // 1. Load compiled BRAAVOS v0.4.1 CSR + VLIW IMEM image via Host SPI
    if ($value$plusargs("INIT_FILE=%s", init_file)) begin
      fd_init = $fopen(init_file, "r");
      if (fd_init == 0) begin
        $display("ERROR: cannot open INIT_FILE");
        $finish;
      end
      while (!$feof(fd_init)) begin
        r = $fscanf(fd_init, "%h %h\n", cmd_addr, cmd_data);
        if (r == 2) begin
          spi_write16(cmd_addr, cmd_data);
        end
      end
      $fclose(fd_init);
    end

    // Allow thread 0 to settle on wait_start, then shift by phase_offset (0..3)
    repeat (24 + phase_offset) @(posedge clk);

    // 2. Stream symbols over ui_in[0] (WAVEFORM_IN) & ui_in[1] (SYM_STROBE) with ZERO Host SPI traffic
    if ($value$plusargs("STIM_FILE=%s", stim_file)) begin
      fd_stim = $fopen(stim_file, "r");
      if (fd_stim == 0) begin
        $display("ERROR: cannot open STIM_FILE");
        $finish;
      end
      while (!$feof(fd_stim)) begin
        r = $fscanf(fd_stim, "%d %d %h\n", sym_idx, tick_len, word_bits);
        if (r == 3) begin
          // Reset per-symbol observer before raising SYM_STROBE
          seen_valid   = 1'b0;
          seen_erasure = 1'b0;
          both_high    = 1'b0;
          code_glitch  = 1'b0;
          latched_code = 2'b00;
          rxf_push_cnt = 0;
          dec_cyc      = -1;
          mon_win      = 1'b1;

          // Drive ticks 0..tick_len-1 with SYM_STROBE=1
          for (t = 0; t < tick_len; t = t + 1) begin
            ui_in[1] = 1'b1;
            ui_in[0] = word_bits[t];
            repeat (clks_per_tick) @(posedge clk);
          end

          // Hold SYM_STROBE=1 for 4 extra ticks so even p_{k-1}=L-1 settles cleanly
          ui_in[0] = 1'b0;
          repeat (4 * clks_per_tick) @(posedge clk);

          mon_win = 1'b0;
          $display("SYM idx=%0d valid=%0d erasure=%0d code=%0d both=%0d glitch=%0d rxf_push=%0d dec_cyc=%0d",
                   sym_idx, seen_valid, seen_erasure, latched_code, both_high, code_glitch, rxf_push_cnt, dec_cyc);
          sym_total = sym_total + 1;

          // Drop SYM_STROBE=0 for 4 idle ticks and verify outputs clear cleanly
          ui_in[1] = 1'b0;
          ui_in[0] = 1'b0;
          repeat (4 * clks_per_tick) @(posedge clk);
          if (uo_out[2] !== 1'b0 || uo_out[3] !== 1'b0) begin
            clear_bad = clear_bad + 1;
          end
        end
      end
      $fclose(fd_stim);
    end

    $display("DONE total=%0d clear_bad=%0d halted=%0d rxf_lvl=%0d",
             sym_total, clear_bad, u_dut.u_core.t_halted[0], u_dut.u_core.rxf_lvl[0]);
    $finish;
  end
endmodule
"""

_WF_VVP_CACHE: Optional[Path] = None


def _get_wf_vvp() -> Path:
    """Compile unmodified full-chip `v0.4.1` RTL + IHP SRAM models with `iverilog` (cached)."""
    global _WF_VVP_CACHE
    if _WF_VVP_CACHE is not None and _WF_VVP_CACHE.exists():
        return _WF_VVP_CACHE

    iverilog = shutil.which("iverilog")
    vvp = shutil.which("vvp")
    if not iverilog or not vvp:
        raise RuntimeError("iverilog/vvp not found on PATH")

    tb_hash = hashlib.sha256(_TB_WF_VERILOG.encode("utf-8")).hexdigest()[:12]
    bdir = Path(tempfile.gettempdir()) / "braavos_wf_classifier_v041"
    bdir.mkdir(parents=True, exist_ok=True)
    tb_path = bdir / f"tb_wf_classifier_{tb_hash}.v"
    vvp_path = bdir / f"tb_wf_classifier_{tb_hash}.vvp"

    if not vvp_path.exists():
        tb_path.write_text(_TB_WF_VERILOG, encoding="utf-8")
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

    _WF_VVP_CACHE = vvp_path
    return vvp_path


def run_rtl_waveform_stimulus(
    compiled: CompiledWaveformClassifier,
    stim_words: Sequence[str],
    *,
    phase_offset: int = 0,
) -> Dict[str, Any]:
    """Run `compiled` on live unmodified `v0.4.1` RTL (`iverilog` + `vvp`) over `stim_words`."""
    vvp_path = _get_wf_vvp()
    L = compiled.alphabet.tick_count
    clks_per_tick = compiled.budget.clks_per_tick

    with tempfile.TemporaryDirectory(prefix="braavos_wf_rtl_") as tmp:
        init_f = Path(tmp) / "init.txt"
        stim_f = Path(tmp) / "stim.txt"
        init_f.write_text(
            "\n".join(f"{a:04x} {d:04x}" for a, d in compiled.csr_init_ops) + "\n",
            encoding="utf-8",
        )
        stim_lines = [
            f"{idx} {L} {bitstring_to_int(w):08x}"
            for idx, w in enumerate(stim_words)
        ]
        stim_f.write_text("\n".join(stim_lines) + "\n", encoding="utf-8")

        cmd = [
            "vvp",
            str(vvp_path),
            f"+INIT_FILE={init_f}",
            f"+STIM_FILE={stim_f}",
            f"+CLKS_PER_TICK={clks_per_tick}",
            f"+PHASE_OFFSET={phase_offset}",
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if res.returncode != 0:
            raise RuntimeError(f"vvp failed (rc={res.returncode}):\n{res.stdout}\n{res.stderr}")

        sym_rows: List[Dict[str, int]] = []
        done_meta: Dict[str, int] = {}
        for line in res.stdout.splitlines():
            parts = line.strip().split()
            if not parts:
                continue
            if parts[0] == "SYM":
                row: Dict[str, int] = {}
                for kv in parts[1:]:
                    k, v = kv.split("=")
                    row[k] = int(v)
                sym_rows.append(row)
            elif parts[0] == "DONE":
                for kv in parts[1:]:
                    k, v = kv.split("=")
                    done_meta[k] = int(v)

        assert len(sym_rows) == len(stim_words), (
            f"Expected {len(stim_words)} SYM records, got {len(sym_rows)}\nSTDOUT:\n{res.stdout}"
        )
        return {
            "rows": sym_rows,
            "done": done_meta,
            "phase_offset": phase_offset,
        }


def _flip_bit(word: str, pos: int) -> str:
    return word[:pos] + ("0" if word[pos] == "1" else "1") + word[pos + 1:]


def _build_rtl_test_cases_for_classifier(
    compiled: CompiledWaveformClassifier,
) -> List[Dict[str, Any]]:
    """Build categorized clean, shifted+1flip, and invalid/ambiguous stimulus vectors."""
    alph = compiled.alphabet
    sol = compiled.solution
    L = alph.tick_count
    cases: List[Dict[str, Any]] = []

    if compiled.mode == "ERASURE_ABSTENTION_GUARD":
        # Feed concrete witness, shifted variants, clean templates, single-bit flips, and noise
        if sol.witness is not None:
            cases.append({"category": "ambiguous_invalid", "word": sol.witness.witness_word, "expected": None, "tag": "exact_witness"})
            cases.append({"category": "ambiguous_invalid", "word": sol.witness.variant_a.word, "expected": None, "tag": "witness_shifted_a"})
            cases.append({"category": "ambiguous_invalid", "word": sol.witness.variant_b.word, "expected": None, "tag": "witness_shifted_b"})
        for c_idx, (sym_name, tmpl) in enumerate(alph.symbols):
            cases.append({"category": "ambiguous_invalid", "word": tmpl, "expected": None, "tag": f"clean_{sym_name}"})
            cases.append({"category": "ambiguous_invalid", "word": _flip_bit(tmpl, L // 2), "expected": None, "tag": f"flip_{sym_name}"})
        for idx in range(4):
            d = _sha256_bytes(f"guard-noise:{alph.name}:{idx}")
            w = "".join("1" if ((d[t % len(d)] >> (t % 8)) & 1) else "0" for t in range(L))
            cases.append({"category": "ambiguous_invalid", "word": w, "expected": None, "tag": f"noise_{idx}"})
        return cases

    expanded = expand_shifted_words(alph)
    positions = sol.positions
    k = len(positions)

    # 1. Clean symbols (shift=0, 0 flips)
    for c_idx, (sym_name, tmpl) in enumerate(alph.symbols):
        cases.append({
            "category": "clean",
            "word": tmpl,
            "expected": c_idx,
            "tag": f"clean_{sym_name}",
        })

    # 2. Shifted (+/-1 tick, boundary bits) AND single-sample bit-flipped symbols
    for c_idx, variants in enumerate(expanded):
        sym_name = alph.class_names[c_idx]
        # Include every unique shifted variant (clean shifted) + single-bit flip at every mask position!
        for v_idx, var in enumerate(variants):
            if var.shift != 0:
                cases.append({
                    "category": "shifted_and_1flip",
                    "word": var.word,
                    "expected": c_idx,
                    "tag": f"shift_{sym_name}_{var.shift:+d}_v{v_idx}",
                })
            # Single-bit flip at EVERY sample position (and at shift=0 + shifted variants)
            if var.shift == 0 or v_idx <= 2:
                for p in positions:
                    cases.append({
                        "category": "shifted_and_1flip",
                        "word": _flip_bit(var.word, p),
                        "expected": c_idx,
                        "tag": f"flip_{sym_name}_s{var.shift:+d}_p{p}",
                    })

    # 3. EVERY out-of-ball ambiguous/invalid sample pattern lifted to an L-tick wire word
    for vec in range(1 << k):
        if sol.truth_table[vec] is not None:
            continue
        bits = [((vec + t) & 1) for t in range(L)]
        for i, p in enumerate(positions):
            bits[p] = (vec >> (k - 1 - i)) & 1
        cases.append({
            "category": "ambiguous_invalid",
            "word": "".join(str(b) for b in bits),
            "expected": None,
            "tag": f"erasure_vec_{vec:0{k}b}",
        })

    return cases


def _representative_rtl_alphabets() -> List[WaveformAlphabet]:
    """Six representative alphabets spanning k=3, k=4, k=5 (3-sym & 4-sym), k=6 (12-tick 4-sym), and witness guard."""
    return [
        WaveformAlphabet.from_dict(
            "biphase_12_k3",
            {"0": "111111000000", "1": "000000111111"},
        ),
        WaveformAlphabet.from_dict(
            "dual_pulse_12_k4",
            {"0": "111111111111", "1": "000110011000"},
        ),
        WaveformAlphabet.from_dict(
            "tri_symbol_16_k5",
            {
                "0": "0000000000000000",
                "1": "1111111110000000",
                "START": "0000001111111111",
            },
        ),
        WaveformAlphabet.from_dict(
            "proto4_16_k5",
            {
                "0": "0000000000000000",
                "1": "1111111110000000",
                "START": "0000001111111111",
                "END": "1111110001111111",
            },
        ),
        WaveformAlphabet.from_dict(
            "custom4_12_k6",
            {
                "S0": "000000000000",
                "S1": "111111100000",
                "S2": "000001111111",
                "S3": "111100001111",
            },
        ),
        WaveformAlphabet.from_dict(
            "pwm_witness_12_guard",
            {"0": "000011111111", "1": "000000001111"},
        ),
    ]


# =============================================================================
# 3. Full Verification Runner & Receipt Builder
# =============================================================================

def run_256_alphabet_sweep() -> Dict[str, Any]:
    """Execute the complete 256-alphabet deterministic SHA-256 analytical sweep."""
    t0 = time.monotonic()
    alphabets = generate_256_deterministic_alphabets()

    sample_count_hist: Counter[str] = Counter()
    family_breakdown: Dict[str, Counter[str]] = {}
    mode_counts: Counter[str] = Counter()
    tick_len_counts: Counter[int] = Counter()

    imem_words_feasible: List[int] = []
    imem_over_128 = 0
    symbolic_verified_count = 0
    bproto_compiled_ok = 0
    witness_dist_hist: Counter[int] = Counter()
    example_witnesses: List[Dict[str, Any]] = []
    alphabet_records: List[Dict[str, Any]] = []

    for idx, (family, alph) in enumerate(alphabets):
        # Enable .bproto check on first 24 alphabets to cross-validate declarative frontend without slowing sweep
        c = compile_waveform_classifier(alph, compile_bproto_check=(idx < 24))
        sol = c.solution

        family_breakdown.setdefault(family, Counter())
        tick_len_counts[alph.tick_count] += 1
        mode_counts[c.mode] += 1
        if c.budget.symbolic_verified:
            symbolic_verified_count += 1
        if c.bproto_compiled_words is not None:
            bproto_compiled_ok += 1

        if sol.feasible:
            bucket = f"k={sol.sample_count}"
            sample_count_hist[bucket] += 1
            family_breakdown[family][bucket] += 1

            # Independently verify pairwise distance >= 3 across ALL shifted variants
            expanded = expand_shifted_words(alph)
            min_proj_d = sol.sample_count
            for ca in range(alph.num_classes):
                proj_a = {project_word(v.word, sol.positions) for v in expanded[ca]}
                for cb in range(ca + 1, alph.num_classes):
                    proj_b = {project_word(v.word, sol.positions) for v in expanded[cb]}
                    for pa in proj_a:
                        for pb in proj_b:
                            min_proj_d = min(min_proj_d, hamming_distance(pa, pb))
            assert min_proj_d >= alph.min_distance, (
                f"{alph.name}: projected min distance {min_proj_d} < {alph.min_distance}"
            )
            assert min_proj_d == sol.achieved_min_distance

            if c.budget.imem_feasible:
                imem_words_feasible.append(c.budget.imem_words)
            else:
                imem_over_128 += 1
        else:
            sample_count_hist["abstain_witness"] += 1
            family_breakdown[family]["abstain_witness"] += 1
            w = sol.witness
            assert w is not None, f"{alph.name}: infeasible solution missing concrete AmbiguityWitness"
            assert w.class_a != w.class_b
            assert w.hamming_distance < alph.min_distance
            assert hamming_distance(w.variant_a.word, w.variant_b.word) == w.hamming_distance
            assert hamming_distance(w.witness_word, w.variant_a.word) == w.dist_to_a <= 1
            assert hamming_distance(w.witness_word, w.variant_b.word) == w.dist_to_b <= 1
            assert c.mode == "ERASURE_ABSTENTION_GUARD"
            assert c.budget.imem_words == 4
            witness_dist_hist[w.hamming_distance] += 1
            if len(example_witnesses) < 8:
                example_witnesses.append({
                    "alphabet": alph.name,
                    "family": family,
                    **w.to_dict(),
                })

        alphabet_records.append({
            "index": idx,
            "name": alph.name,
            "family": family,
            "tick_count": alph.tick_count,
            "num_classes": alph.num_classes,
            "boundary_mode": alph.boundary_mode,
            "feasible": sol.feasible,
            "sample_count": sol.sample_count,
            "positions": list(sol.positions),
            "mode": c.mode,
            "imem_words": c.budget.imem_words,
            "imem_feasible": c.budget.imem_feasible,
            "symbolic_verified": c.budget.symbolic_verified,
            "witness_word": sol.witness.witness_word if sol.witness is not None else None,
        })

    elapsed_s = round(time.monotonic() - t0, 3)

    solved_k3 = sample_count_hist["k=3"]
    solved_k4 = sample_count_hist["k=4"]
    solved_k5 = sample_count_hist["k=5"]
    solved_k6_plus = sum(
        cnt for key, cnt in sample_count_hist.items()
        if key.startswith("k=") and int(key.split("=")[1]) >= 6
    )
    abstain_witness = sample_count_hist["abstain_witness"]
    total_feasible = solved_k3 + solved_k4 + solved_k5 + solved_k6_plus
    assert total_feasible + abstain_witness == 256
    assert symbolic_verified_count == 256

    return {
        "seed_scheme": f"SHA-256({SWEEP_SEED_PREFIX}-<A|B|C|D>:<idx:03d>)",
        "total_alphabets": 256,
        "tick_counts": {str(k): v for k, v in sorted(tick_len_counts.items())},
        "solved_total": total_feasible,
        "solved_3_samples": solved_k3,
        "solved_4_samples": solved_k4,
        "solved_5_samples": solved_k5,
        "solved_6plus_samples": solved_k6_plus,
        "abstain_ambiguity_witness": abstain_witness,
        "sample_count_histogram": dict(sorted(sample_count_hist.items())),
        "compiled_modes": dict(sorted(mode_counts.items())),
        "imem_limit_words": IMEM_WORD_LIMIT,
        "imem_feasible_classifiers": len(imem_words_feasible),
        "imem_overflow_fail_closed_guards": imem_over_128,
        "imem_words_min": min(imem_words_feasible) if imem_words_feasible else 0,
        "imem_words_max": max(imem_words_feasible) if imem_words_feasible else 0,
        "bproto_spot_checked_compiled": bproto_compiled_ok,
        "symbolic_verified_total": symbolic_verified_count,
        "witness_distance_histogram": {str(k): v for k, v in sorted(witness_dist_hist.items())},
        "family_breakdown": {fam: dict(sorted(cnt.items())) for fam, cnt in sorted(family_breakdown.items())},
        "example_witnesses": example_witnesses,
        "elapsed_seconds": elapsed_s,
        "alphabets": alphabet_records,
    }


def run_live_rtl_verification_suite() -> Dict[str, Any]:
    """Run live `v0.4.1` RTL (`iverilog`) verification across 6 representative compiled classifiers."""
    t0 = time.monotonic()
    rep_alphs = _representative_rtl_alphabets()

    agg = {
        "clean_total": 0,
        "clean_decoded": 0,
        "shifted_1flip_total": 0,
        "shifted_1flip_corrected": 0,
        "ambiguous_invalid_total": 0,
        "ambiguous_invalid_erased": 0,
        "silent_wrong_replies": 0,
        "spurious_rxf_pushes_on_erasure": 0,
        "output_glitches": 0,
        "both_valid_and_erasure_glitches": 0,
        "clear_failures": 0,
    }
    program_reports: List[Dict[str, Any]] = []

    for alph in rep_alphs:
        compiled = compile_waveform_classifier(alph, compile_bproto_check=True)
        assert compiled.budget.symbolic_verified
        assert compiled.budget.imem_feasible
        assert compiled.budget.issue_slot_feasible

        cases = _build_rtl_test_cases_for_classifier(compiled)
        stim_words = [c["word"] for c in cases]

        # Test all 4 wheel launch phases on k=3 classifier to prove phase invariance,
        # and canonical phase_offset=0 (plus phase_offset=2 on proto4_16_k5) on the rest.
        if alph.name == "biphase_12_k3":
            phases = [0, 1, 2, 3]
        elif alph.name == "proto4_16_k5":
            phases = [0, 2]
        else:
            phases = [0]

        prog_stats = {
            "clean_total": 0,
            "clean_decoded": 0,
            "shifted_1flip_total": 0,
            "shifted_1flip_corrected": 0,
            "ambiguous_invalid_total": 0,
            "ambiguous_invalid_erased": 0,
            "silent_wrong_replies": 0,
            "spurious_rxf_pushes_on_erasure": 0,
            "min_dec_cyc": 10**9,
            "max_dec_cyc": 0,
        }

        for ph in phases:
            rtl = run_rtl_waveform_stimulus(compiled, stim_words, phase_offset=ph)
            done = rtl["done"]
            assert done.get("halted", 1) == 0, f"{alph.name} phase={ph}: thread halted unexpectedly"
            assert done.get("clear_bad", 1) == 0, f"{alph.name} phase={ph}: outputs failed to clear"
            agg["clear_failures"] += done.get("clear_bad", 0)

            for case, row in zip(cases, rtl["rows"]):
                cat = case["category"]
                exp = case["expected"]
                assert row["both"] == 0, f"{alph.name} {case['tag']}: REPLY_VALID and ERASURE both high"
                assert row["glitch"] == 0, f"{alph.name} {case['tag']}: SYM_CODE glitched during REPLY_VALID"
                agg["both_valid_and_erasure_glitches"] += row["both"]
                agg["output_glitches"] += row["glitch"]

                if row["dec_cyc"] >= 0:
                    prog_stats["min_dec_cyc"] = min(prog_stats["min_dec_cyc"], row["dec_cyc"])
                    prog_stats["max_dec_cyc"] = max(prog_stats["max_dec_cyc"], row["dec_cyc"])

                if exp is None:
                    prog_stats["ambiguous_invalid_total"] += 1
                    agg["ambiguous_invalid_total"] += 1
                    if row["valid"] == 0 and row["erasure"] == 1:
                        prog_stats["ambiguous_invalid_erased"] += 1
                        agg["ambiguous_invalid_erased"] += 1
                    else:
                        prog_stats["silent_wrong_replies"] += 1
                        agg["silent_wrong_replies"] += 1
                    if row["rxf_push"] != 0:
                        prog_stats["spurious_rxf_pushes_on_erasure"] += row["rxf_push"]
                        agg["spurious_rxf_pushes_on_erasure"] += row["rxf_push"]
                else:
                    if cat == "clean":
                        prog_stats["clean_total"] += 1
                        agg["clean_total"] += 1
                        if row["valid"] == 1 and row["erasure"] == 0 and row["code"] == exp and row["rxf_push"] == 1:
                            prog_stats["clean_decoded"] += 1
                            agg["clean_decoded"] += 1
                        elif row["valid"] == 1 and row["code"] != exp:
                            prog_stats["silent_wrong_replies"] += 1
                            agg["silent_wrong_replies"] += 1
                    else:
                        prog_stats["shifted_1flip_total"] += 1
                        agg["shifted_1flip_total"] += 1
                        if row["valid"] == 1 and row["erasure"] == 0 and row["code"] == exp and row["rxf_push"] == 1:
                            prog_stats["shifted_1flip_corrected"] += 1
                            agg["shifted_1flip_corrected"] += 1
                        elif row["valid"] == 1 and row["code"] != exp:
                            prog_stats["silent_wrong_replies"] += 1
                            agg["silent_wrong_replies"] += 1

        assert prog_stats["clean_decoded"] == prog_stats["clean_total"]
        assert prog_stats["shifted_1flip_corrected"] == prog_stats["shifted_1flip_total"]
        assert prog_stats["ambiguous_invalid_erased"] == prog_stats["ambiguous_invalid_total"]
        assert prog_stats["silent_wrong_replies"] == 0
        assert prog_stats["spurious_rxf_pushes_on_erasure"] == 0

        program_reports.append({
            "name": alph.name,
            "tick_count": alph.tick_count,
            "num_classes": alph.num_classes,
            "mode": compiled.mode,
            "sample_count": compiled.solution.sample_count,
            "positions": list(compiled.solution.positions),
            "v02_asm_imem_words": compiled.budget.imem_words,
            "bproto_compiled_words": compiled.bproto_compiled_words,
            "clks_per_tick": compiled.budget.clks_per_tick,
            "phases_tested": phases,
            "witness_word": (
                compiled.solution.witness.witness_word
                if compiled.solution.witness is not None
                else None
            ),
            **prog_stats,
        })

    elapsed_s = round(time.monotonic() - t0, 3)
    return {
        "simulator": "iverilog + vvp (unmodified v0.4.1 RTL + IHP 512x16 behavioral SRAMs)",
        "programs_verified": len(program_reports),
        "aggregate": agg,
        "clean_decode_rate_pct": round(100.0 * agg["clean_decoded"] / max(1, agg["clean_total"]), 2),
        "shifted_1flip_correction_rate_pct": round(
            100.0 * agg["shifted_1flip_corrected"] / max(1, agg["shifted_1flip_total"]), 2
        ),
        "ambiguous_invalid_erasure_rate_pct": round(
            100.0 * agg["ambiguous_invalid_erased"] / max(1, agg["ambiguous_invalid_total"]), 2
        ),
        "elapsed_seconds": elapsed_s,
        "programs": program_reports,
    }


def write_receipt_json(sweep: Dict[str, Any], rtl: Dict[str, Any], out_path: Path) -> Path:
    """Persist complete verification receipt JSON to an explicit destination path."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    receipt = {
        "suite": "braavos_v041_waveform_classifier",
        "release_profile": "v0.4.1",
        "module": "v02/compiler/waveform_classifier.py",
        "verification_script": "v02/verif/test_waveform_classifier_v041.py",
        "analytical_sweep_256": sweep,
        "live_rtl_verification": rtl,
    }
    out_path.write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")
    return out_path


_SWEEP_256_FROZEN_JSON: Optional[str] = None
_SWEEP_256_RUN_COUNT: int = 0


def get_cached_256_alphabet_sweep() -> Dict[str, Any]:
    """Run the 256-alphabet sweep at most once per process and return an isolated copy."""
    global _SWEEP_256_FROZEN_JSON, _SWEEP_256_RUN_COUNT
    if _SWEEP_256_FROZEN_JSON is None:
        sweep = run_256_alphabet_sweep()
        _SWEEP_256_FROZEN_JSON = json.dumps(sweep, sort_keys=True)
        _SWEEP_256_RUN_COUNT += 1
    return json.loads(_SWEEP_256_FROZEN_JSON)


@pytest.fixture(scope="module")
def sweep_256_snapshot() -> str:
    """Module-scoped immutable JSON snapshot of the 256-alphabet sweep (runs once per session)."""
    return json.dumps(get_cached_256_alphabet_sweep(), sort_keys=True)


@pytest.fixture()
def sweep_256(sweep_256_snapshot: str) -> Dict[str, Any]:
    """Per-test deep-copied view of the cached 256-alphabet sweep preventing cross-test mutation."""
    return copy.deepcopy(json.loads(sweep_256_snapshot))


# =============================================================================
# 4. Pytest Verification Tests
# =============================================================================

def test_exact_ambiguity_witness_and_erasure_guard() -> None:
    """Exact concrete ambiguity witnesses (d=0, d=1, d=2) emit fail-closed Erasure/Abstention Guards."""
    # Canonical d=2 equidistant 1-flip witness: 000011111111 (+1->000001111111) vs 000000001111 (-1->000000011111)
    pwm = WaveformAlphabet.from_dict("pwm_ambig_12", {
        "0": "000011111111",
        "1": "000000001111",
    })
    c_pwm = compile_waveform_classifier(pwm, compile_bproto_check=True)
    assert not c_pwm.solution.feasible
    assert c_pwm.mode == "ERASURE_ABSTENTION_GUARD"
    assert c_pwm.budget.imem_words == 4
    assert c_pwm.bproto_compiled_words is not None and c_pwm.bproto_compiled_words <= IMEM_WORD_LIMIT
    assert c_pwm.budget.symbolic_verified

    w = c_pwm.solution.witness
    assert w is not None
    assert w.hamming_distance == 2
    assert w.variant_a.word == "000001111111"
    assert w.variant_b.word == "000000011111"
    assert w.witness_word == "000000111111"
    assert w.dist_to_a == 1 and w.dist_to_b == 1
    assert hamming_distance(w.witness_word, w.variant_a.word) == 1
    assert hamming_distance(w.witness_word, w.variant_b.word) == 1

    # Exact d=0 shifted collision witness
    coll = WaveformAlphabet.from_dict("shift_coll_12", {
        "A": "000111111111",
        "B": "000011111111",
    })
    c_coll = compile_waveform_classifier(coll, compile_bproto_check=True)
    assert not c_coll.solution.feasible
    assert c_coll.solution.witness is not None
    assert c_coll.solution.witness.hamming_distance == 0
    assert c_coll.solution.witness.dist_to_a == 0 and c_coll.solution.witness.dist_to_b == 0
    assert c_coll.mode == "ERASURE_ABSTENTION_GUARD"

    # Adjacent d=1 witness
    adj = WaveformAlphabet.from_dict("shift_adj_12", {
        "A": "000111111111",
        "B": "000000111111",
    })
    c_adj = compile_waveform_classifier(adj)
    assert not c_adj.solution.feasible
    assert c_adj.solution.witness is not None
    assert c_adj.solution.witness.hamming_distance == 1
    assert c_adj.solution.witness.dist_to_a <= 1 and c_adj.solution.witness.dist_to_b <= 1
    assert c_adj.mode == "ERASURE_ABSTENTION_GUARD"


def test_exact_minimality_against_bruteforce() -> None:
    """Cross-check exact d-hitting-set solver against brute-force subset enumeration."""
    cases = [
        WaveformAlphabet.from_dict("bf_k3", {"0": "111111000000", "1": "000000111111"}),
        WaveformAlphabet.from_dict("bf_k4", {"0": "111111111111", "1": "000110011000"}),
        WaveformAlphabet.from_dict(
            "bf_k5_4sym",
            {
                "0": "0000000000000000",
                "1": "1111111110000000",
                "START": "0000001111111111",
                "END": "1111110001111111",
            },
        ),
    ]
    expected_k = [3, 4, 5]

    for alph, exp_k in zip(cases, expected_k):
        sol = synthesize_minimal_sample_mask(alph)
        assert sol.feasible
        assert sol.sample_count == exp_k

        # Independently verify NO subset of size (exp_k - 1) achieves distance >= 3
        expanded = expand_shifted_words(alph)
        L = alph.tick_count
        for sub in itertools.combinations(range(L), exp_k - 1):
            ok = True
            for ca in range(alph.num_classes):
                pa = {project_word(v.word, sub) for v in expanded[ca]}
                for cb in range(ca + 1, alph.num_classes):
                    pb = {project_word(v.word, sub) for v in expanded[cb]}
                    for u in pa:
                        for v in pb:
                            if hamming_distance(u, v) < 3:
                                ok = False
                                break
                        if not ok:
                            break
                    if not ok:
                        break
                if not ok:
                    break
            assert not ok, f"{alph.name}: brute-force found smaller valid mask {sub} < k={exp_k}"


def test_imem_and_issue_slot_budget_checks() -> None:
    """Verify 128-word IMEM budget, TDM wheel d_min>=3 issue-slot checks, and symbolic execution."""
    alph = WaveformAlphabet.from_dict(
        "budget_4sym_16",
        {
            "0": "0000000000000000",
            "1": "1111111110000000",
            "START": "0000001111111111",
            "END": "1111110001111111",
        },
    )
    # Feasible default 4-slot wheel [0, 1, 2, 3] (d_min = 4 >= 3)
    c_ok = compile_waveform_classifier(alph, wheel=(0, 1, 2, 3), slots_per_tick=2)
    assert c_ok.mode == "SPARSE_SEC_CLASSIFIER"
    assert c_ok.budget.imem_feasible and c_ok.budget.imem_words <= IMEM_WORD_LIMIT
    assert c_ok.budget.issue_slot_feasible
    assert c_ok.budget.symbolic_verified
    sym = verify_vliw_classifier_symbolic(c_ok)
    assert sym["passed"] and sym["vectors_checked"] == 32
    assert sym["decoded_count"] == 24 and sym["erasure_count"] == 8

    # Infeasible bubble wheel [0, 1, 0, 2] has d_min = 2 < 3 -> fails issue-slot check and falls back fail-closed
    c_bad_wheel = compile_waveform_classifier(alph, wheel=(0, 1, 0, 2), slots_per_tick=2)
    assert not c_bad_wheel.budget.issue_slot_feasible
    assert c_bad_wheel.mode == "ERASURE_ABSTENTION_GUARD"
    assert c_bad_wheel.budget.symbolic_verified


def test_256_alphabet_sha256_analytical_sweep(sweep_256: Dict[str, Any]) -> None:
    """Validate cached 256-alphabet SHA-256 sweep sample counts and ambiguity witnesses."""
    sweep = sweep_256
    assert sweep["total_alphabets"] == 256
    assert sweep["symbolic_verified_total"] == 256
    assert sweep["solved_3_samples"] > 0
    assert sweep["solved_4_samples"] > 0
    assert sweep["solved_5_samples"] > 0
    assert sweep["abstain_ambiguity_witness"] > 0
    assert (
        sweep["solved_3_samples"]
        + sweep["solved_4_samples"]
        + sweep["solved_5_samples"]
        + sweep["solved_6plus_samples"]
        + sweep["abstain_ambiguity_witness"]
        == 256
    )
    assert sweep["imem_words_max"] <= IMEM_WORD_LIMIT


def test_live_v041_rtl_iverilog_and_write_receipt(tmp_path: Path, sweep_256: Dict[str, Any]) -> None:
    """Run live v0.4.1 RTL (iverilog) verification and validate receipt serialization in tmp_path."""
    sweep = sweep_256
    rtl = run_live_rtl_verification_suite()

    agg = rtl["aggregate"]
    assert rtl["programs_verified"] == 6
    assert agg["clean_total"] > 0 and agg["clean_decoded"] == agg["clean_total"]
    assert agg["shifted_1flip_total"] > 0 and agg["shifted_1flip_corrected"] == agg["shifted_1flip_total"]
    assert agg["ambiguous_invalid_total"] > 0 and agg["ambiguous_invalid_erased"] == agg["ambiguous_invalid_total"]
    assert agg["silent_wrong_replies"] == 0
    assert agg["spurious_rxf_pushes_on_erasure"] == 0
    assert agg["output_glitches"] == 0
    assert agg["both_valid_and_erasure_glitches"] == 0
    assert agg["clear_failures"] == 0

    out = write_receipt_json(sweep, rtl, out_path=tmp_path / "waveform_classifier_v041.json")
    assert out.is_file()
    loaded = json.loads(out.read_text(encoding="utf-8"))
    assert loaded["analytical_sweep_256"]["total_alphabets"] == 256
    assert loaded["live_rtl_verification"]["aggregate"]["silent_wrong_replies"] == 0


def main() -> int:
    sweep = run_256_alphabet_sweep()
    rtl = run_live_rtl_verification_suite()
    out = write_receipt_json(sweep, rtl, out_path=RESULTS_JSON)
    agg = rtl["aggregate"]
    print(
        f"256-Alphabet Sweep: k=3:{sweep['solved_3_samples']}, k=4:{sweep['solved_4_samples']}, "
        f"k=5:{sweep['solved_5_samples']}, k>=6:{sweep['solved_6plus_samples']}, "
        f"witness_abstain:{sweep['abstain_ambiguity_witness']} "
        f"(IMEM_ok={sweep['imem_feasible_classifiers']}, IMEM_guard={sweep['imem_overflow_fail_closed_guards']}, "
        f"max_imem={sweep['imem_words_max']}/128, sym={sweep['symbolic_verified_total']}/256)"
    )
    print(
        f"Live v0.4.1 RTL (iverilog, {rtl['programs_verified']} programs): "
        f"clean={agg['clean_decoded']}/{agg['clean_total']} ({rtl['clean_decode_rate_pct']}%), "
        f"shifted+1flip={agg['shifted_1flip_corrected']}/{agg['shifted_1flip_total']} "
        f"({rtl['shifted_1flip_correction_rate_pct']}%), "
        f"ambiguous/invalid_erased={agg['ambiguous_invalid_erased']}/{agg['ambiguous_invalid_total']} "
        f"({rtl['ambiguous_invalid_erasure_rate_pct']}%), "
        f"silent_wrong_replies={agg['silent_wrong_replies']}"
    )
    print(f"Receipt written to: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
