#!/usr/bin/env python3
"""
Phase 2 Engineering Change Register (ECR) Verification & Test Support Suite.

Covers findings:
  - T1, T4: Content-addressed Verilator builder (`v02/verif/support/verilator_build.py`),
            cache reuse, invalidation on RTL/header/wrapper/flags/toolchain changes,
            and parallel build locking.
  - T2:     Consolidated Host SPI inactivity helper (`v02/verif/support/host_inactivity.py`):
            clean capture, CS assertion, single SCK rising/falling edge, Ethernet options.
  - T3:     Shared gate-level SDF infrastructure (`v02/verif/support/gl_sdf_common.py`):
            netlist bucketing, SDF normalization, artifact discovery, write burst formatting,
            and simulator output parsing.
  - T8, T9: Proof freshness comparison, non-mutating pytest runs, formal non-vacuity
            partial-campaign rejection and v0.4.1 labeling.
  - T10:    fastTri verdict evaluator (80 architectural floor vs 84 published baseline,
            0 false admissions, >=2 all-4 groups, 4-way overlap claim guard).
  - T12:    Immutable module-scoped 256-alphabet sweep caching without cross-test mutation.
  - B2:     Removal of unreferenced test helpers.
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import copy
import ctypes
import json
from pathlib import Path
import shutil
import sys

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
VERIF_DIR = REPO_ROOT / "v02" / "verif"
COMPILER_DIR = REPO_ROOT / "v02" / "compiler"

for _p in (str(REPO_ROOT), str(VERIF_DIR), str(COMPILER_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from v02.verif.support import gl_sdf_common as GL  # noqa: E402
from v02.verif.support import host_inactivity as HI  # noqa: E402
from v02.verif.support import verilator_build as VB  # noqa: E402
import test_fasttri_v041_upgrade as fasttri_mod  # noqa: E402
import test_formal_nonvacuity as nonvac_mod  # noqa: E402
import test_v041_top4_compiler as top4_mod  # noqa: E402
import test_waveform_classifier_v041 as wf_mod  # noqa: E402


# =============================================================================
# T1 / T4: Content-Addressed Verilator Builder & Invalidation Tests
# =============================================================================
def _make_disposable_verilator_fixture(base_dir: Path, const_val: int = 0x12, hdr_val: int = 0x05):
    src_dir = base_dir / "rtl"
    src_dir.mkdir(parents=True, exist_ok=True)
    hdr_path = src_dir / "mini_cfg.vh"
    rtl_path = src_dir / "mini_dut.v"
    cpp_path = base_dir / "mini_bridge.cpp"

    hdr_path.write_text(f"`define MINI_HDR_ADD 8'h{hdr_val:02X}\n", encoding="utf-8")
    rtl_path.write_text(
        '`include "mini_cfg.vh"\n'
        "module mini_dut(\n"
        "  input  wire [7:0] a,\n"
        "  output wire [7:0] y\n"
        ");\n"
        f"  assign y = a + 8'h{const_val:02X} + `MINI_HDR_ADD;\n"
        "endmodule\n",
        encoding="utf-8",
    )
    cpp_path.write_text(
        '#include "Vmini_dut.h"\n'
        "#include <cstdint>\n"
        'extern "C" uint32_t mini_eval(uint8_t a) {\n'
        "  Vmini_dut top;\n"
        "  top.a = a;\n"
        "  top.eval();\n"
        "  return static_cast<uint32_t>(top.y);\n"
        "}\n",
        encoding="utf-8",
    )
    return src_dir, hdr_path, rtl_path, cpp_path


def _eval_mini_so(so_path: Path, a: int) -> int:
    lib = ctypes.CDLL(str(so_path))
    lib.mini_eval.argtypes = [ctypes.c_uint8]
    lib.mini_eval.restype = ctypes.c_uint32
    return int(lib.mini_eval(a & 0xFF))


def test_verilator_cache_reuse_and_invalidation_all_inputs(tmp_path: Path) -> None:
    """Confirm cache hit on unchanged rerun and automatic rebuild on RTL/header/wrapper/flag/tool change (T1)."""
    if not shutil.which("verilator") or not shutil.which("g++"):
        pytest.skip("verilator/g++ not installed")

    src_dir, hdr_path, rtl_path, cpp_path = _make_disposable_verilator_fixture(tmp_path / "proj")
    cache_root = tmp_path / "cache"
    common_kwargs = dict(
        rtl_files=(rtl_path,),
        bridge_cpp=cpp_path,
        include_dirs=(src_dir,),
        top_module="mini_dut",
        verilator_flags=("--cc", "--build", "-j", "2", "--no-timing"),
        cflags="-fPIC -O1",
        ldflags="-shared",
        cache_root=cache_root,
        so_name="libmini_dut.so",
    )

    # 1. Cold build
    so1, reused1, key1 = VB.ensure_verilator_so_with_info(**common_kwargs)
    assert not reused1
    assert so1.is_file()
    assert _eval_mini_so(so1, 1) == (1 + 0x12 + 0x05)

    # 2. Unchanged second run -> cache hit (both in-memory and cold process memory)
    so2, reused2, key2 = VB.ensure_verilator_so_with_info(**common_kwargs)
    assert reused2
    assert so2 == so1 and key2 == key1

    VB._SO_PATH_MEM_CACHE.clear()
    so2_disk, reused2_disk, key2_disk = VB.ensure_verilator_so_with_info(**common_kwargs)
    assert reused2_disk
    assert so2_disk == so1 and key2_disk == key1

    # 3. Change included Verilog header -> cache miss + rebuild with new behavior
    hdr_path.write_text("`define MINI_HDR_ADD 8'h09\n", encoding="utf-8")
    so3, reused3, key3 = VB.ensure_verilator_so_with_info(**common_kwargs)
    assert not reused3
    assert key3 != key1 and so3 != so1
    assert _eval_mini_so(so3, 1) == (1 + 0x12 + 0x09)

    # 4. Change RTL source -> cache miss + rebuild with new behavior
    rtl_path.write_text(
        '`include "mini_cfg.vh"\n'
        "module mini_dut(\n"
        "  input  wire [7:0] a,\n"
        "  output wire [7:0] y\n"
        ");\n"
        "  assign y = a + 8'h20 + `MINI_HDR_ADD;\n"
        "endmodule\n",
        encoding="utf-8",
    )
    so4, reused4, key4 = VB.ensure_verilator_so_with_info(**common_kwargs)
    assert not reused4
    assert key4 not in {key1, key3}
    assert _eval_mini_so(so4, 1) == (1 + 0x20 + 0x09)

    # 5. Change C++ wrapper -> cache miss + rebuild with new behavior
    cpp_path.write_text(
        '#include "Vmini_dut.h"\n'
        "#include <cstdint>\n"
        'extern "C" uint32_t mini_eval(uint8_t a) {\n'
        "  Vmini_dut top;\n"
        "  top.a = a;\n"
        "  top.eval();\n"
        "  return static_cast<uint32_t>(top.y) + 100u;\n"
        "}\n",
        encoding="utf-8",
    )
    so5, reused5, key5 = VB.ensure_verilator_so_with_info(**common_kwargs)
    assert not reused5
    assert key5 not in {key1, key3, key4}
    assert _eval_mini_so(so5, 1) == (1 + 0x20 + 0x09 + 100)

    # 6. Change build flags -> new cache key & rebuild
    so6, reused6, key6 = VB.ensure_verilator_so_with_info(**{**common_kwargs, "cflags": "-fPIC -O2"})
    assert not reused6
    assert key6 != key5 and so6 != so5

    # 7. Change tool version metadata -> new cache key
    k_tool_a, _ = VB.compute_verilator_cache_key(
        rtl_files=(rtl_path,),
        bridge_cpp=cpp_path,
        include_dirs=(src_dir,),
        top_module="mini_dut",
        tool_versions={"verilator": "Verilator 5.020", "cxx": "g++ 13.3.0"},
    )
    k_tool_b, _ = VB.compute_verilator_cache_key(
        rtl_files=(rtl_path,),
        bridge_cpp=cpp_path,
        include_dirs=(src_dir,),
        top_module="mini_dut",
        tool_versions={"verilator": "Verilator 5.024", "cxx": "g++ 13.3.0"},
    )
    assert k_tool_a != k_tool_b


def test_verilator_parallel_build_locking(tmp_path: Path) -> None:
    """Concurrent threads building the same cache key synchronize cleanly via fcntl.flock (T1)."""
    if not shutil.which("verilator") or not shutil.which("g++"):
        pytest.skip("verilator/g++ not installed")

    src_dir, _hdr, rtl_path, cpp_path = _make_disposable_verilator_fixture(tmp_path / "par", const_val=0x33)
    cache_root = tmp_path / "par_cache"

    def _build_one(_idx: int) -> Path:
        return VB.ensure_verilator_so(
            rtl_files=(rtl_path,),
            bridge_cpp=cpp_path,
            include_dirs=(src_dir,),
            top_module="mini_dut",
            verilator_flags=("--cc", "--build", "-j", "2", "--no-timing"),
            cflags="-fPIC -O1",
            ldflags="-shared",
            cache_root=cache_root,
            so_name="libmini_par.so",
        )

    with ThreadPoolExecutor(max_workers=4) as ex:
        paths = list(ex.map(_build_one, range(4)))
    assert len(set(paths)) == 1
    assert paths[0].is_file()
    assert _eval_mini_so(paths[0], 2) == (2 + 0x33 + 0x05)


# =============================================================================
# T2: Consolidated Host Inactivity Verification Tests
# =============================================================================
def test_host_inactivity_clean_capture() -> None:
    """Pre-session Host SPI traffic is ignored; clean idle session (CSN=1, SCK=0) passes (T2)."""
    samples = {
        # Pre-session: CSN=0, SCK toggling; Session: CSN=1 (0x40), SCK=0
        "ui_in": [0x00, 0x80, 0x00, 0x40] + [0x40] * 100,
        "session_active": [0, 0, 0, 0] + [1] * 100,
        "uio_contention": [0] * 104,
    }
    stats = HI.assert_host_spi_inactive(
        samples,
        min_session_cycles=100,
        max_contention_cycles=0,
        context="clean_capture",
    )
    assert stats == {
        "session_cycles": 100,
        "host_spi_transactions_during_session": 0,
        "csn_low_cycles_during_session": 0,
        "sck_high_cycles_during_session": 0,
    }


def test_host_inactivity_detects_cs_assertion() -> None:
    """A single cycle with CSN=0 during session must fail assertion (T2)."""
    samples = {
        "ui_in": [0x40, 0x40, 0x00, 0x40, 0x40],  # cycle 2: CSN=0
        "session_active": [1, 1, 1, 1, 1],
    }
    stats = HI.measure_host_spi_inactivity(samples)
    assert stats["host_spi_transactions_during_session"] == 1
    assert stats["csn_low_cycles_during_session"] == 1
    assert stats["sck_high_cycles_during_session"] == 0
    with pytest.raises(AssertionError, match="Host SPI touched bus|Host CSN went low"):
        HI.assert_host_spi_inactive(samples, min_session_cycles=5)


def test_host_inactivity_detects_single_sck_edge() -> None:
    """A single SCK rising or falling edge during session must fail even if CSN stays high (T2)."""
    # Rising edge (0 -> 1) with CSN=1 (0xC0 = SCK=1 | CSN=1)
    samples_rise = {
        "ui_in": [0x40, 0x40, 0xC0, 0x40, 0x40],
        "session_active": [1, 1, 1, 1, 1],
    }
    detailed_rise = HI.measure_host_spi_inactivity_detailed(samples_rise)
    assert detailed_rise["sck_high_cycles_during_session"] == 1
    assert detailed_rise["sck_rise_edges_during_session"] == 1
    assert detailed_rise["csn_low_cycles_during_session"] == 0
    with pytest.raises(AssertionError, match="Host SCK"):
        HI.assert_host_spi_inactive(samples_rise, min_session_cycles=5)

    # Falling edge on first session cycle (pre-session SCK=1 -> session SCK=0)
    samples_fall = {
        "ui_in": [0xC0, 0x40, 0x40, 0x40],
        "session_active": [0, 1, 1, 1],
    }
    detailed_fall = HI.measure_host_spi_inactivity_detailed(samples_fall)
    assert detailed_fall["sck_high_cycles_during_session"] == 0
    assert detailed_fall["sck_fall_edges_during_session"] == 1
    with pytest.raises(AssertionError, match="Host SCK edge"):
        HI.assert_host_spi_inactive(samples_fall, min_session_cycles=3)


def test_host_inactivity_ethernet_parameters() -> None:
    """Ethernet-specific min_session_cycles and contention limit are enforced cleanly (T2)."""
    stats = {
        "session_cycles": 5000,
        "host_spi_transactions_during_session": 0,
        "csn_low_cycles_during_session": 0,
        "sck_high_cycles_during_session": 0,
    }
    with pytest.raises(AssertionError, match="Session too short"):
        HI.assert_host_spi_inactive(stats, min_session_cycles=10_001, context="eth10")

    contended = {
        "ui_in": [0x40] * 20,
        "session_active": [1] * 20,
        "uio_contention": [0] * 19 + [1],
    }
    with pytest.raises(AssertionError, match="Bus contention"):
        HI.assert_host_spi_inactive(contended, min_session_cycles=10, max_contention_cycles=0)


# =============================================================================
# T3: Shared Gate-Level SDF Infrastructure Tests
# =============================================================================
def test_gl_sdf_common_netlist_sdf_and_parser(tmp_path: Path) -> None:
    """Verify bucketed netlist prep, SDF normalization, burst formatting, and sim parser (T3)."""
    nl_orig = tmp_path / "orig.nl.v"
    nl_orig.write_text(
        "module tt_um_lucasew0_braavos_v02 (clk, d, q);\n"
        "  input clk, d;\n"
        "  output q;\n"
        "  wire n1, n2;\n"
        "  sg13cmos5l_fill_2 FILL_0 ();\n"
        "  sg13cmos5l_buf_4 clkbuf_0 (.A(clk), .X(n1));\n"
        "  sg13cmos5l_dfrbpq_1 \\u_core.ff0 (.CLK(n1), .D(d), .Q(n2));\n"
        "  RM_IHPSG13_1P_512x16_c2_bm_bist \\u_core.u_sram (.A_CLK(n1), .A_DOUT(q));\n"
        "endmodule\n",
        encoding="utf-8",
    )
    nl_out = tmp_path / "bucketed.nl.v"
    inst_to_bucket, top_set, flop_paths, stats = GL.prepare_bucketed_netlist(
        nl_orig, nl_out, bucket_size=10
    )
    assert stats["stripped_zero_port_physical_cells"] == 1
    assert stats["top_level_clk_io_cells"] == 1
    assert stats["bucketed_cells"] == 2
    assert "clkbuf_0" in top_set
    assert inst_to_bucket["u_core__ff0"] == "b000"
    assert inst_to_bucket["u_core__u_sram"] == "b000"
    assert flop_paths == ["b000.u_core__ff0"]

    sdf_in = tmp_path / "slow.sdf"
    sdf_in.write_text(
        "(DELAYFILE\n"
        " (VOLTAGE 1.08::1.08)\n"
        " (TEMPERATURE 125.00::125.00)\n"
        " (CELL\n"
        '  (CELLTYPE "tt_um_lucasew0_braavos_v02")\n'
        "  (INSTANCE)\n"
        "  (DELAY\n"
        "   (ABSOLUTE\n"
        "    (INTERCONNECT clk clkbuf_0.A (0.01:0.02:0.03) (0.01:0.02:0.03))\n"
        "    (INTERCONNECT clkbuf_0.X u_core\\.ff0.CLK (0.04:0.05:0.06) (0.04:0.05:0.06))\n"
        "   )\n"
        "  )\n"
        " )\n"
        " (CELL\n"
        '  (CELLTYPE "RM_IHPSG13_1P_512x16_c2_bm_bist")\n'
        "  (INSTANCE u_core\\.u_sram)\n"
        "  (DELAY\n"
        "   (ABSOLUTE\n"
        "    (IOPATH A_CLK A_DOUT[0] (1.100:1.200:1.300) (1.050:1.150:1.250))\n"
        "    (IOPATH A_CLK A_DOUT[1] (1.120:1.250:1.400) (1.080:1.200:1.350))\n"
        "   )\n"
        "  )\n"
        "  (TIMINGCHECK\n"
        "   (SETUP D (posedge A_CLK) (0.2:0.2:0.2))\n"
        "  )\n"
        " )\n"
        ")\n",
        encoding="utf-8",
    )
    sdf_out = tmp_path / "slow_bucketed.sdf"
    sdf_stats = GL.prepare_corner_sdf(sdf_in, sdf_out, inst_to_bucket, top_set)
    sdf_out_txt = sdf_out.read_text(encoding="utf-8")
    assert "(VOLTAGE 1.08:1.08:1.08)" in sdf_out_txt
    assert "(TIMINGCHECK" not in sdf_out_txt
    assert "(INSTANCE b000.u_core__u_sram)" in sdf_out_txt
    assert "(IOPATH (posedge A_CLK) A_DOUT (1.100:1.250:1.400) (1.050:1.200:1.350))" in sdf_out_txt
    assert sdf_stats["annotated_top_clk_io_interconnects"] == 1
    assert sdf_stats["total_orig_interconnects"] == 2

    # Burst coalescing formatter
    verilog = GL.fmt_writes_verilog([(0x0010, 0xAAAA), (0x0011, 0xBBBB), (0x0020, 0xCCCC)])
    assert "spi_burst_begin(16'h0010);" in verilog
    assert "spi_write16(16'h0020, 16'hcccc);" in verilog

    # Simulator diagnostic parser
    parsed = GL.parse_sim_output(
        stdout=(
            "SDF_ANNOTATED_OK\n"
            "SDF WARNING: demo\n"
            "TEST S1_BOOT pass=1 cycles=100\n"
            "TEST S2_FAIL pass=0 err=2\n"
            "SRAM_BIT macro=u_be_sram bit=3 rise_ns=1.234 fall_ns=1.111 rcnt=4 fcnt=5\n"
            "SUMMARY pass_count=1 total=2 miso_avg_ns=2.345\n"
        ),
        stderr="VPI error: sample\n",
        parse_sram_bits=True,
        include_vpi_errors=True,
    )
    assert parsed["sdf_annotated"] is True
    assert parsed["sdf_error_count"] == 0
    assert parsed["sdf_warning_count"] == 1
    assert parsed["vpi_error_count"] == 1
    assert parsed["tests"]["S1_BOOT"]["passed"] is True
    assert parsed["tests"]["S2_FAIL"]["passed"] is False
    assert parsed["summary"]["pass_count"] == 1
    assert parsed["summary"]["miso_avg_ns"] == 2.345
    assert parsed["sram_per_bit_measured"]["u_be_sram"]["sim_measured_rise_ns"][3] == 1.234

    # Artifact path validation
    run_dir = tmp_path / "run_ok"
    (run_dir / "final/nl").mkdir(parents=True)
    (run_dir / "final/nl/tt_um_lucasew0_braavos_v02.nl.v").write_text("module x; endmodule\n")
    assert GL.validate_gl_run_dir(run_dir, require_all_corners=False) is None
    slow_sdf = run_dir / "final/sdf/nom_slow_1p08V_125C/tt_um_lucasew0_braavos_v02__nom_slow_1p08V_125C.sdf"
    slow_sdf.parent.mkdir(parents=True)
    slow_sdf.write_text("(DELAYFILE)\n")
    assert GL.validate_gl_run_dir(run_dir, require_all_corners=False) is not None
    assert GL.validate_gl_run_dir(run_dir, require_all_corners=True) is None


# =============================================================================
# T8, T9, T10, T12, D2, B2 Enforcement Tests
# =============================================================================
def test_formal_nonvacuity_rejects_partial_campaigns_and_uses_v041_labels() -> None:
    """Formal non-vacuity report rejects partial campaigns and carries v0.4.1 target labels (T9, D2)."""
    with pytest.raises(ValueError, match="partial"):
        nonvac_mod.build_formal_nonvacuity_report({"status": "PASS"}, None)
    with pytest.raises(ValueError, match="partial"):
        nonvac_mod.build_formal_nonvacuity_report(None, {"status": "PASS"})

    rep = nonvac_mod.build_formal_nonvacuity_report(
        {"status": "PASS"},
        {"status": "PASS"},
        sandbox_dir=Path("/tmp/scratch"),
    )
    serialized = json.dumps(rep)
    assert "v0.4.1" in rep["suite"]
    assert "v0.4.1" in rep["rtl_target"]
    assert "v0.3.4" not in serialized
    assert "v0.3.3" not in serialized


def test_fasttri_verdict_thresholds_and_overlap_guard() -> None:
    """fastTri verdict enforces 84 baseline vs 80 floor, 0 false admissions, >=2 groups, and 4-way claim guard (T10)."""
    committed = json.loads(Path(fasttri_mod.DEFAULT_RESULTS_PATH).read_text(encoding="utf-8"))

    # Committed 84/160 baseline passes default verdict (>=3 simultaneous active lanes)
    ok, failures = fasttri_mod.evaluate_fasttri_upgrade_verdict(committed)
    assert ok, f"Committed fastTri receipt should pass default verdict: {failures}"

    # Claiming 4-way simultaneous wire overlap on G20/G25 (which have max=3) MUST fail!
    ok_4way, failures_4way = fasttri_mod.evaluate_fasttri_upgrade_verdict(
        committed, require_four_way_overlap=True
    )
    assert not ok_4way
    assert any("max_simultaneous_active_lanes=3 < 4" in f for f in failures_4way)

    # If a group genuinely has 4 simultaneous active lanes, require_four_way_overlap passes
    upgraded_4way = copy.deepcopy(committed)
    for aud in upgraded_4way["winning_4of4_audits"]:
        aud["max_simultaneous_active_lanes"] = 4
    ok_4way_pass, _ = fasttri_mod.evaluate_fasttri_upgrade_verdict(
        upgraded_4way, require_four_way_overlap=True
    )
    assert ok_4way_pass

    # 83/160 passes architectural floor (80) but MUST fail published baseline (84)
    regressed_83 = copy.deepcopy(committed)
    regressed_83["summary"]["lanes_passed_rtl"] = 83
    ok_83, failures_83 = fasttri_mod.evaluate_fasttri_upgrade_verdict(regressed_83)
    assert not ok_83
    assert any("Below published baseline: 83/160 < 84/160" in f for f in failures_83)

    # Non-zero false admission MUST fail
    false_adm = copy.deepcopy(committed)
    false_adm["summary"]["lanes_failed_rtl"] = 1
    ok_fa, failures_fa = fasttri_mod.evaluate_fasttri_upgrade_verdict(false_adm)
    assert not ok_fa
    assert any("false admissions" in f for f in failures_fa)

    # Fewer than 2 all-4 groups MUST fail
    few_groups = copy.deepcopy(committed)
    few_groups["summary"]["groups_passed_4of4_rtl"] = 1
    ok_fg, failures_fg = fasttri_mod.evaluate_fasttri_upgrade_verdict(few_groups)
    assert not ok_fg
    assert any("all-4 groups" in f for f in failures_fg)


def test_top4_compiler_proof_freshness_detects_stale_receipt() -> None:
    """Changing a receipt field relative to live output must be caught by normalized comparison (T8)."""
    committed = json.loads(top4_mod._PROOF_JSON_PATH.read_text(encoding="utf-8"))
    top4_mod.compare_normalized_proof_receipts(committed, copy.deepcopy(committed))

    stale = copy.deepcopy(committed)
    stale["cumulative_pulse_scheduler"]["benchmark_summary"]["cumulative_certified_count"] = 39
    with pytest.raises(AssertionError, match="stale"):
        top4_mod.compare_normalized_proof_receipts(committed, stale)


def test_waveform_sweep_cache_is_immutable_across_callers() -> None:
    """Mutating one caller's 256-alphabet sweep dict must not affect subsequent callers (T12)."""
    s1 = wf_mod.get_cached_256_alphabet_sweep()
    runs_after_first = wf_mod._SWEEP_256_RUN_COUNT
    s1["total_alphabets"] = -999
    s2 = wf_mod.get_cached_256_alphabet_sweep()
    assert s2["total_alphabets"] == 256
    assert wf_mod._SWEEP_256_RUN_COUNT == runs_after_first


def test_b2_dead_helpers_removed() -> None:
    """Confirm unreferenced dead test helpers listed in ECR B2 are absent."""
    bulletproof_src = (REPO_ROOT / "v02/test/test_v04_bulletproof.py").read_text(encoding="utf-8")
    fuzzer_src = (REPO_ROOT / "v02/verif/fuzz_compiler_hostile_cleanroom_v0313.py").read_text(encoding="utf-8")
    assert "_build_tx_to_rx_bridge_prog" not in bulletproof_src
    assert "_build_rx_16b_sender" not in bulletproof_src
    assert "_max_clks_for_k_slots" not in fuzzer_src
