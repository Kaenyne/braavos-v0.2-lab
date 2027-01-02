"""Phase 1 ECR regression tests for the BRAAVOS v0.4.1 compiler core.

Covers compiler-side findings and Appendix A probes:
  H1, H2, H3, H9, H10, M2, M13, M14, M15, L1, L2, L11, B1.
"""

from __future__ import annotations

import copy
import json
import sys
from pathlib import Path

import pytest

_REPO_ROOT = Path(__file__).resolve().parents[2]
_SW_DIR = _REPO_ROOT / "v02" / "sw"
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))
if str(_SW_DIR) not in sys.path:
    sys.path.insert(0, str(_SW_DIR))

import v02_defs as D
import rp2350_loader as L

from v02.compiler import (
    MAX_NESTING_DEPTH,
    cli,
    compile_file,
    compile_protocol,
    compute_execution_image_digest,
    ir,
    rtc_admission as RTC,
    scheduler,
    timing_verifier,
    validate_compiled_pin_safety,
    validate_wheel,
)
from v02.compiler.backend import CompiledProtocol
from v02.compiler.errors import CompilerError, ParseError
from v02.compiler.frontend import parse_bproto as parse_protocol

_EXAMPLES = _REPO_ROOT / "v02" / "compiler" / "examples"


def _source(name: str) -> str:
    return (_EXAMPLES / f"{name}.bproto").read_text(encoding="utf-8")


def _image(name: str, **kwargs) -> CompiledProtocol:
    return compile_protocol(_source(name), **kwargs)


def _raw(name: str, **kwargs) -> dict:
    d = _image(name, **kwargs).to_dict()
    d.pop("csr_writes", None)
    return d


def _as_int(v) -> int:
    return int(v, 0) if isinstance(v, str) else int(v)


# =====================================================================
# H1: Enforce inert staging / ext_csr_writes strict allowlist & masks
# =====================================================================

def test_h1_rejects_g_ctrl_and_core_csrs_in_ext_csr_writes():
    """Appendix A H1 probe: G_CTRL (and core/per-thread CSRs) in ext_csr_writes must fail import."""
    d = _raw("uart_fd")
    d["ext_csr_writes"] = [[L.G_CTRL, 1]]
    with pytest.raises(ValueError, match="ext_csr_writes|allowlist|forbidden|G_CTRL"):
        CompiledProtocol.from_dict(d)

    # Reject TDM_CFG, TDM_WHEEL0/1, PINSEL*, per-thread CSRs (0x00..0x7F, 0xB4..0xB6), RO status CSRs
    forbidden_cases = [
        (D.G_CTRL, 0x01),
        (D.TDM_CFG, 0x03),
        (D.TDM_WHEEL0, 0x00),
        (D.TDM_WHEEL1, 0x00),
        (0x80, 0x01),          # PINSEL0
        (0x8F, 0x01),          # PINSEL7
        (0x00, 0x01),          # T0_CTRL
        (0x7F, 0x01),          # per-thread range end
        (0xB4, 0x01),          # per-thread aux range
        (0xB6, 0x01),          # per-thread aux range
        (D.CHIP_ID, 0x00),     # read-only status
        (D.HW_REV, 0x00),      # read-only status
        (D.FIFO_DROP_STAT, 0), # read-only status
    ]
    for reg, val in forbidden_cases:
        d_bad = _raw("uart_fd")
        d_bad["ext_csr_writes"] = [[reg, val]]
        with pytest.raises(ValueError, match="ext_csr_writes|allowlist|forbidden|disallowed|reserved|mask"):
            CompiledProtocol.from_dict(d_bad)

    # Direct mutation caught by validate()
    c = _image("uart_fd")
    c.ext_csr_writes = [(D.G_CTRL, 1)]
    with pytest.raises(ValueError, match="ext_csr_writes|allowlist|forbidden"):
        c.validate()


def test_h1_rejects_illegal_bit_masks_on_allowed_ext_csrs():
    """Allowed extension CSRs still reject reserved/out-of-mask bits."""
    # PIN_OD_MASK only allows 8-bit mask (0xFF)
    d = _raw("i2c_tcam_clc")
    mutated_od = False
    new_od = []
    for r, v in d["ext_csr_writes"]:
        if _as_int(r) == D.PIN_OD_MASK:
            new_od.append([r, 0x01FF])
            mutated_od = True
        else:
            new_od.append([r, v])
    assert mutated_od
    d["ext_csr_writes"] = new_od
    with pytest.raises(ValueError, match="mask|illegal|mismatch"):
        CompiledProtocol.from_dict(d)

    # Illegal bits in DPLL0_CTRL (bits outside 16-bit range)
    d_dpll = _raw("dpll_eth_rx")
    mutated_dpll = False
    new_dpll = []
    for r, v in d_dpll["ext_csr_writes"]:
        if _as_int(r) == D.DPLL0_CTRL:
            new_dpll.append([r, _as_int(v) | 0x80000000])
            mutated_dpll = True
        else:
            new_dpll.append([r, v])
    assert mutated_dpll
    d_dpll["ext_csr_writes"] = new_dpll
    with pytest.raises(ValueError, match="mask|illegal|range|maximum|65535|0xFFFF|mismatch"):
        CompiledProtocol.from_dict(d_dpll)

    # Reserved high bits in EXT2_DMA_CTRL (legal mask 0x0FFF)
    d_dma = _raw("xbar_dma_bridge")
    mutated_dma = False
    new_dma = []
    for r, v in d_dma["ext_csr_writes"]:
        if _as_int(r) == D.EXT2_DMA_CTRL:
            new_dma.append([r, _as_int(v) | 0xF000])
            mutated_dma = True
        else:
            new_dma.append([r, v])
    assert mutated_dma
    d_dma["ext_csr_writes"] = new_dma
    with pytest.raises(ValueError, match="mask|illegal|mismatch"):
        CompiledProtocol.from_dict(d_dma)


# =====================================================================
# H2: Require programming writes implied by every descriptor
# =====================================================================

@pytest.mark.parametrize(
    "name",
    ["xbar_dma_bridge", "pair_lockstep_rx", "dpll_eth_rx", "i2c_tcam_clc"],
)
def test_h2_rejects_emptied_ext_csr_writes_when_descriptors_exist(name: str):
    """Appendix A H2 probe: setting ext_csr_writes=[] when descriptors exist MUST raise ValueError."""
    d = _raw(name)
    assert len(d["ext_csr_writes"]) > 0
    d["ext_csr_writes"] = []
    with pytest.raises(ValueError, match="ext_csr_writes|descriptor|missing|mismatch|inconsistent"):
        CompiledProtocol.from_dict(d)


def test_h2_rejects_extra_undeclared_and_contradictory_ext_csr_writes():
    """Extra undeclared ext_csr_writes or contradictory values/order MUST raise ValueError."""
    # Extra undeclared DPLL write on uart_fd
    d_extra = _raw("uart_fd")
    d_extra["ext_csr_writes"] = [[D.DPLL0_CTRL, 1]]
    with pytest.raises(ValueError, match="ext_csr_writes|mismatch|inconsistent|undeclared|unexpected"):
        CompiledProtocol.from_dict(d_extra)

    # Extra undeclared PAIR_CTRL write on uart_fd
    d_pair = _raw("uart_fd")
    d_pair["ext_csr_writes"] = [[D.PAIR_CTRL, 1]]
    with pytest.raises(ValueError, match="ext_csr_writes|mismatch|inconsistent|undeclared|unexpected"):
        CompiledProtocol.from_dict(d_pair)

    # Contradictory DMA length write in xbar_dma_bridge
    d_bad_dma = _raw("xbar_dma_bridge")
    mutated = False
    new_writes = []
    for r, v in d_bad_dma["ext_csr_writes"]:
        if _as_int(r) == D.EXT2_DMA_LEN:
            new_writes.append([r, (_as_int(v) ^ 1) & 0x1FF])
            mutated = True
        else:
            new_writes.append([r, v])
    assert mutated
    d_bad_dma["ext_csr_writes"] = new_writes
    with pytest.raises(ValueError, match="ext_csr_writes|mismatch|inconsistent"):
        CompiledProtocol.from_dict(d_bad_dma)


def test_h2_reconstructs_omitted_ext_csr_writes_and_roundtrips_all_examples():
    """When ext_csr_writes and csr_writes are omitted cleanly, from_dict reconstructs exact writes."""
    examples = sorted(_EXAMPLES.glob("*.bproto"))
    assert len(examples) >= 10
    for ex in examples:
        orig = compile_file(str(ex))
        d = orig.to_dict()
        d.pop("csr_writes", None)
        d.pop("ext_csr_writes", None)
        rebuilt = CompiledProtocol.from_dict(d)
        assert rebuilt.ext_csr_writes == orig.ext_csr_writes, ex.name
        assert rebuilt.csr_writes == orig.csr_writes, ex.name


# =====================================================================
# H3: Realistic Host SPI model, --host-spi-hz, typed violation codes
# =====================================================================

def test_h3_realistic_host_spi_overhead_and_spi_mode0_honesty(tmp_path: Path):
    """Appendix A H3 probe: realistic overhead, 5 MHz default, 7.5 MHz max, honest spi_mode0 rejection."""
    assert RTC.DEFAULT_HOST_SPI_HZ == 5_000_000.0
    assert RTC.MAX_BOARD_HOST_SPI_HZ == 7_500_000.0

    # Overhead model check at 5 MHz (half=6) and 7.5 MHz (half=4)
    p5 = RTC.HostSpiTrafficProfile.from_spi_hz(5_000_000.0, clock_hz=60_000_000.0)
    assert p5.spi_half_clks == 6
    # (1+2+1)*8 + 2 CS + 16 data = 50 SCK * 12 clks + 4 contention = 604 clks/word
    assert p5.service_clks_per_word() == 604
    assert abs(p5.effective_words_per_sec(60_000_000.0) - (60_000_000.0 / 604.0)) < 1e-6

    p75 = RTC.HostSpiTrafficProfile.from_spi_hz(7_500_000.0, clock_hz=60_000_000.0)
    assert p75.spi_half_clks == 4
    assert p75.service_clks_per_word() == 404

    # Ideal wire mode explicitly opt-in
    p_ideal = RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2, include_protocol_overhead=False)
    assert p_ideal.service_clks_per_word() == 64

    # Appendix A H3 probe on spi_mode0: rejected at board-deliverable 5 MHz (half=6) and 7.5 MHz (half=4)
    spi_img = _image("spi_mode0")
    for half in (4, 6):
        host = RTC.HostSpiTrafficProfile(active=True, spi_half_clks=half)
        rep = RTC.analyze_compiled_protocol(spi_img, hw_rev="v0.4", host_profile=host)
        assert rep.admitted is False

    # CLI default (5 MHz) and max board rate (7.5 MHz) MUST honestly reject spi_mode0.bproto
    spi_out = tmp_path / "spi.json"
    assert cli.main([str(_EXAMPLES / "spi_mode0.bproto"), "--json", str(spi_out)]) == 1
    assert not spi_out.exists()
    assert cli.main([str(_EXAMPLES / "spi_mode0.bproto"), "--host-spi-hz", "7.5e6", "--json", str(spi_out)]) == 1
    assert not spi_out.exists()

    # CLI rejects --host-spi-hz above documented 7.5 MHz cap or non-positive / non-finite
    uart_out = tmp_path / "uart.json"
    uart_out.write_text("KEEP", encoding="utf-8")
    for bad_hz in ("15e6", "7.6e6", "0", "-1", "nan", "inf"):
        assert cli.main([str(_EXAMPLES / "uart_fd.bproto"), "--host-spi-hz", bad_hz, "--json", str(uart_out)]) == 1
        assert uart_out.read_text(encoding="utf-8") == "KEEP"

    # uart_fd and ws2812b pass cleanly at default 5 MHz and save host_service metadata
    for ok_name in ("uart_fd", "ws2812b"):
        out_p = tmp_path / f"{ok_name}.json"
        rc = cli.main([str(_EXAMPLES / f"{ok_name}.bproto"), "--json", str(out_p)])
        assert rc == 0
        loaded = CompiledProtocol.from_json(out_p.read_text(encoding="utf-8"))
        hs = loaded.metadata.get("host_service")
        assert isinstance(hs, dict)
        assert hs["active"] is True
        assert hs["host_spi_hz"] == 5_000_000.0
        assert hs["spi_half_clks"] == 6
        assert hs["clks_per_word"] == 604
        assert hs["effective_words_per_sec"] == pytest.approx(60_000_000.0 / 604.0, rel=1e-4)
        assert isinstance(hs.get("overhead_model"), dict)
        assert hs["overhead_model"]["mode"] == "framed_csr"


def test_h3_typed_rtc_violation_codes_and_no_cli_substring_matching():
    """RTC emits typed RtcViolationCode values and cli.py never matches English violation text."""
    rep = RTC.analyze_compiled_protocol(_image("uart_fd"))
    assert rep.admitted is False
    assert RTC.RtcViolationCode.NO_CONFIGURED_FIFO_SERVICER.value in rep.violation_codes
    assert any(
        RTC.RtcViolationCode.NO_CONFIGURED_FIFO_SERVICER.value in fr.violation_codes
        for fr in rep.flows
    )
    rep_dict = rep.to_dict()
    assert RTC.RtcViolationCode.NO_CONFIGURED_FIFO_SERVICER.value in rep_dict["violation_codes"]

    cli_src = (_REPO_ROOT / "v02" / "compiler" / "cli.py").read_text(encoding="utf-8")
    assert "no DMA/BE/Host servicer" not in cli_src
    assert "NO_CONFIGURED_FIFO_SERVICER" in cli_src


# =====================================================================
# H9: Reject active threads with no wheel slots across all entry points
# =====================================================================

@pytest.mark.parametrize("name", ["uart_fd", "ws2812b", "xbar_dma_bridge"])
def test_h9_rejects_missing_active_thread_in_wheel(name: str):
    """Appendix A H9 probe: wheel=[3] on protocols using T0 (or T0/T1) MUST raise ValueError."""
    c = _image(name)
    c.wheel = [3]
    with pytest.raises(ValueError, match="wheel|missing|active|thread"):
        RTC.analyze_compiled_protocol(c, host_profile=RTC.HostSpiTrafficProfile(active=True))

    with pytest.raises(ValueError, match="wheel|missing|active|thread"):
        c.validate()

    # JSON entry point must also reject
    d = _raw(name)
    d["wheel"] = [3]
    with pytest.raises(ValueError, match="wheel|missing|active|thread"):
        CompiledProtocol.from_dict(d)


def test_h9_identical_wheel_legality_across_scheduler_backend_rtc():
    """Empty, len>8, bool, float, out-of-range, and missing-thread wheels fail identically."""
    ws_src = _source("ws2812b")
    illegal_wheels = [
        [],
        [0] * 9,
        [True],
        [False],
        [0.0],
        [4],
        [-1],
        [2, 3],  # missing active tid 0
    ]
    for bad in illegal_wheels:
        with pytest.raises((ValueError, CompilerError)):
            validate_wheel(bad, active_tids={0})
        with pytest.raises((ValueError, CompilerError)):
            compile_protocol(ws_src, wheel_override=bad)
        d = _raw("ws2812b")
        d["wheel"] = bad
        with pytest.raises(ValueError):
            CompiledProtocol.from_dict(d)
        with pytest.raises(ValueError):
            prof = RTC.Sram3WorkloadProfile(
                name="bad_wheel",
                flows=(
                    RTC.ThreadFlowSpec(tid=0, name="t0_rx", direction="rx", word_period_clks=640.0, service_agent="host"),
                ),
                wheel=tuple(bad) if isinstance(bad, list) else bad,
            )
            RTC.evaluate_rtc_admission(prof)


# =====================================================================
# H10: Schedule single-thread protocol on final twin wheel [0,1,0,1]
# =====================================================================

def test_h10_cli_lockstep_twins_reschedules_on_twin_wheel_and_verifies(tmp_path: Path):
    """CLI --lockstep-twins schedules on [0,1,0,1], preserves real timing reports, and checks twin RTC."""
    out_json = tmp_path / "ws2812b_twins.json"

    # At default 5 MHz realistic framed SPI (99.3 kw/s), dual streaming WS2812B twins (2*50.7 = 101.4 kw/s)
    # honestly exceed Host SPI capacity and MUST be rejected on the final 2-thread twin image!
    rc_5mhz = cli.main([str(_EXAMPLES / "ws2812b.bproto"), "--lockstep-twins", "--json", str(out_json)])
    assert rc_5mhz == 1
    assert not out_json.exists()

    # At documented max board SPI rate 7.5 MHz (148.5 kw/s > 101.4 kw/s), twin image passes RTC cleanly!
    rc = cli.main([
        str(_EXAMPLES / "ws2812b.bproto"),
        "--lockstep-twins",
        "--host-spi-hz",
        "7.5e6",
        "--json",
        str(out_json),
    ])
    assert rc == 0
    loaded = CompiledProtocol.from_json(out_json.read_text(encoding="utf-8"))
    assert loaded.wheel == [0, 1, 0, 1]
    assert sorted(loaded.threads.keys()) == [0, 1]
    assert loaded.threads[0].wheel_period == 2
    assert loaded.threads[0].step_clks == 2
    assert loaded.threads[1].wheel_period == 2
    assert loaded.threads[1].step_clks == 2
    assert len(loaded.timing_reports) == 2
    for rep in loaded.timing_reports:
        assert rep.status == "PASS"
        assert rep.d_min == 2
        assert rep.d_max == 2
        assert rep.achieved_cycles == 74
        assert abs(rep.error_pct) <= 2.0

    # Proof metadata bound to the final twin image digest
    cp = loaded.metadata["checked_properties"]
    assert cp["valid"] is True
    assert cp["pin_safety_checked"] is True
    assert cp["execution_image_sha256"] == compute_execution_image_digest(loaded)
    assert cp["checks"]["rtc_admission"]["status"] == "passed"
    assert cp["checks"]["rate_timing"]["status"] == "passed"

    # Impossible twin rate tolerance (ws2812b twin is -1.333%) must be rejected cleanly with untouched file
    sentinel = out_json.read_bytes()
    rc_tight = cli.main([
        str(_EXAMPLES / "ws2812b.bproto"),
        "--lockstep-twins",
        "--strict-rate-tol",
        "0.5",
        "--no-rtc",
        "--json",
        str(out_json),
    ])
    assert rc_tight == 1
    assert out_json.read_bytes() == sentinel

    # Multi-thread protocol rejected cleanly with untouched file
    rc_multi = cli.main([
        str(_EXAMPLES / "uart_fd.bproto"),
        "--lockstep-twins",
        "--no-rtc",
        "--json",
        str(out_json),
    ])
    assert rc_multi == 1
    assert out_json.read_bytes() == sentinel


# =====================================================================
# M2: Separate modeled revision from hardware compatibility
# =====================================================================

def test_m2_i2c_tcam_clc_rejected_for_v03_and_pure_od_omits_0x0f9(tmp_path: Path):
    """Appendix A M2 probe: i2c_tcam_clc under --hw-rev v0.3 MUST fail and not write output."""
    legacy_out = tmp_path / "legacy.json"
    rc = cli.main([
        str(_EXAMPLES / "i2c_tcam_clc.bproto"),
        "--hw-rev",
        "v0.3",
        "--no-rtc",
        "--json",
        str(legacy_out),
    ])
    assert rc == 1
    assert not legacy_out.exists()

    # Under v0.4 (default), i2c_tcam_clc emits PIN_OD_MASK (0x0F9) and MUST declare min_hw_rev_code == 0x0401
    v04_out = tmp_path / "i2c_v04.json"
    rc_v04 = cli.main([
        str(_EXAMPLES / "i2c_tcam_clc.bproto"),
        "--hw-rev",
        "v0.4",
        "--no-rtc",
        "--json",
        str(v04_out),
    ])
    assert rc_v04 == 0
    img_v04 = CompiledProtocol.from_json(v04_out.read_text(encoding="utf-8"))
    assert any(r == D.PIN_OD_MASK for r, _ in img_v04.ext_csr_writes)
    assert img_v04.metadata["release_profile"]["min_hw_rev_code"] == 0x0401

    # Pure-thread open-drain protocol WITHOUT TCAM/fuzzer overrides on the OD pin compiles for v0.3
    pure_od_bproto = tmp_path / "pure_od.bproto"
    pure_od_bproto.write_text(
        """
protocol PureOD {
    clock 60MHz;
    pins {
        sda : uio[0] open_drain;
    }
    thread t0 {
        drive sda=0;
        release sda;
        loop {
            drive sda=0;
            release sda;
        }
    }
}
""",
        encoding="utf-8",
    )
    pure_v03_out = tmp_path / "pure_v03.json"
    rc_pure = cli.main([
        str(pure_od_bproto),
        "--hw-rev",
        "v0.3",
        "--no-rtc",
        "--json",
        str(pure_v03_out),
    ])
    assert rc_pure == 0
    img_pure = CompiledProtocol.from_json(pure_v03_out.read_text(encoding="utf-8"))
    assert not any(r == D.PIN_OD_MASK for r, _ in img_pure.ext_csr_writes)
    assert img_pure.metadata["release_profile"]["min_hw_rev_code"] == 0x0000

    # Direct release profile check: transactional DMA bit (ctrl & 0x0F00) requires 0x0401
    txn_img = copy.deepcopy(img_pure)
    txn_img.dmas = [{"channel": 0, "ctrl": 0x0101, "base": 0, "length": 16}]
    prof_txn = ir.build_release_profile(txn_img, hw_rev="v0.3")
    assert prof_txn["min_hw_rev_code"] == 0x0401


# =====================================================================
# M13: Require initialized entry (start_pc) and enabled trap_pc bounds
# =====================================================================

def test_m13_validates_start_pc_and_enabled_trap_pc_bounds():
    """Appendix A M13 probe: start_pc=127 on WS2812B MUST raise ValueError."""
    d = _raw("ws2812b")
    n_words = len(d["threads"]["0"]["words32"])
    assert n_words < 127

    for bad_pc in (127, n_words, -1):
        d_bad = copy.deepcopy(d)
        d_bad["threads"]["0"]["start_pc"] = bad_pc
        with pytest.raises(ValueError, match="start_pc"):
            CompiledProtocol.from_dict(d_bad)

    # Valid last initialized instruction passes
    d_ok = copy.deepcopy(d)
    d_ok["threads"]["0"]["start_pc"] = n_words - 1
    ok_img = CompiledProtocol.from_dict(d_ok)
    assert ok_img.threads[0].start_pc == n_words - 1

    # Out-of-bounds enabled trap_pc when TCAM trap rule references thread 0 must also fail
    d_i2c = _raw("i2c_tcam_clc")
    assert len(d_i2c["tcam_rules"]) > 0
    bad_trap = copy.deepcopy(d_i2c)
    bad_trap["threads"]["0"]["trap_pc"] = 127
    with pytest.raises(ValueError, match="trap_pc"):
        CompiledProtocol.from_dict(bad_trap)


# =====================================================================
# M14: Verify derived timing fields & invalidate proof on tamper
# =====================================================================

def test_m14_checks_derived_timing_fields_and_invalidates_stale_proof(tmp_path: Path):
    """Appendix A M14 probe: step_clks=999 on WS2812B raises ValueError; tampering invalidates proof."""
    d = _raw("ws2812b")
    d["threads"]["0"]["step_clks"] = 999
    with pytest.raises(ValueError, match="step_clks"):
        CompiledProtocol.from_dict(d)

    d_wp = _raw("ws2812b")
    d_wp["threads"]["0"]["wheel_period"] = 7
    with pytest.raises(ValueError, match="wheel_period"):
        CompiledProtocol.from_dict(d_wp)

    # Omitted wheel_period/step_clks reconstruct cleanly
    d_omit = _raw("ws2812b")
    d_omit["threads"]["0"].pop("wheel_period", None)
    d_omit["threads"]["0"].pop("step_clks", None)
    rebuilt = CompiledProtocol.from_dict(d_omit)
    assert rebuilt.threads[0].wheel_period == 3
    assert rebuilt.threads[0].step_clks == 3

    # Tampering with executable words32 invalidates cached checked_properties
    out_p = tmp_path / "ws.json"
    assert cli.main([str(_EXAMPLES / "ws2812b.bproto"), "--json", str(out_p)]) == 0
    data = json.loads(out_p.read_text(encoding="utf-8"))
    assert data["metadata"]["checked_properties"]["valid"] is True
    data.pop("csr_writes", None)
    # Modify last word (serialized as hex string) while keeping valid 32-bit encoding
    last_w = _as_int(data["threads"]["0"]["words32"][-1]) ^ 0x00000001
    data["threads"]["0"]["words32"][-1] = f"0x{last_w:08X}"
    tampered = CompiledProtocol.from_dict(data)
    cp = tampered.metadata["checked_properties"]
    assert cp["valid"] is False
    assert cp["invalidated"] is True
    assert cp["pin_safety_checked"] is False


# =====================================================================
# M15: Attach actual proof results to final image; real pin safety
# =====================================================================

def test_m15_checked_properties_statuses_and_real_pin_safety(tmp_path: Path):
    """Verify checked_properties statuses across modes and real validate_compiled_pin_safety failure."""
    # 1. arm_swd has no timed regions -> rate_timing == "inapplicable"
    swd_out = tmp_path / "arm_swd.json"
    assert cli.main([str(_EXAMPLES / "arm_swd.bproto"), "--no-rtc", "--json", str(swd_out)]) == 0
    swd = CompiledProtocol.from_json(swd_out.read_text(encoding="utf-8"))
    cp_swd = swd.metadata["checked_properties"]
    assert cp_swd["valid"] is True
    assert cp_swd["hw_rev"] == "v0.4"
    assert cp_swd["execution_image_sha256"] == compute_execution_image_digest(swd)
    assert cp_swd["checks"]["rate_timing"]["status"] == "inapplicable"
    assert cp_swd["checks"]["edge_windows"]["status"] == "inapplicable"
    assert cp_swd["checks"]["rtc_admission"]["status"] == "skipped"
    assert cp_swd["checks"]["pin_safety"]["status"] == "passed"
    assert cp_swd["checks"]["hw_rev_compatibility"]["status"] == "passed"

    # 2. ws2812b with RTC enabled -> both rate_timing and rtc_admission passed, region IDs recorded
    ws_out = tmp_path / "ws2812b.json"
    assert cli.main([str(_EXAMPLES / "ws2812b.bproto"), "--json", str(ws_out)]) == 0
    ws = CompiledProtocol.from_json(ws_out.read_text(encoding="utf-8"))
    cp_ws = ws.metadata["checked_properties"]
    assert cp_ws["valid"] is True
    assert cp_ws["checks"]["rate_timing"]["status"] == "passed"
    assert cp_ws["checks"]["rtc_admission"]["status"] == "passed"
    assert len(cp_ws["checked_region_ids"]) >= 1
    assert isinstance(cp_ws["assumptions"], dict)

    # 3. Real pin safety validator catches unguarded OD TCAM override lacking PIN_OD_MASK
    bad_img = _image("i2c_tcam_clc")
    bad_img.ext_csr_writes = [(r, v) for r, v in bad_img.ext_csr_writes if r != D.PIN_OD_MASK]
    bad_img.csr_writes = [(r, v) for r, v in bad_img.csr_writes if r != D.PIN_OD_MASK]
    ps_ok, ps_reasons = validate_compiled_pin_safety(bad_img, hw_rev="v0.4")
    assert ps_ok is False
    assert len(ps_reasons) >= 1

    # build_checked_properties must reflect failure (never hardcode True!)
    cp_bad = ir.build_checked_properties(compiled=bad_img, hw_rev="v0.4", rtc_admitted=None)
    assert cp_bad["pin_safety_checked"] is False
    assert cp_bad["checks"]["pin_safety"]["status"] == "failed"
    assert cp_bad["valid"] is False


# =====================================================================
# L1: Validate derived numeric quantities before round()/int()
# =====================================================================

def test_l1_rejects_overflow_clock_and_tiny_bitrate_cleanly(tmp_path: Path, capsys):
    """Appendix A L1 probe: --clock 1e308 exits 1 with clean error, no traceback, untouched output."""
    out_p = tmp_path / "ws.json"
    out_p.write_text("UNMODIFIED", encoding="utf-8")
    rc = cli.main([str(_EXAMPLES / "ws2812b.bproto"), "--clock", "1e308", "--json", str(out_p)])
    captured = capsys.readouterr()
    assert rc == 1
    assert "Traceback" not in captured.err
    assert "OverflowError" not in captured.err
    assert out_p.read_text(encoding="utf-8") == "UNMODIFIED"

    # Programmatic entry points raise CompilerError, never OverflowError
    ws_src = _source("ws2812b")
    for bad_clk in (1e308, float("inf"), float("nan"), 0.0, -10.0):
        with pytest.raises(CompilerError):
            compile_protocol(ws_src, clock_override=bad_clk)

    uart_src = _source("uart_fd")
    with pytest.raises(CompilerError):
        compile_protocol(uart_src, bitrate_override=1e-305)


# =====================================================================
# L2: Limit parser nesting depth (no RecursionError)
# =====================================================================

def test_l2_parser_nesting_limit_rejects_550_repeats_without_recursion_error():
    """Appendix A L2 probe: 550 nested repeat blocks raise located ParseError, never RecursionError."""
    nested = "repeat 1 {" * 550 + "drive tx=0;" + "}" * 550
    src = _source("uart_fd").replace("drive tx=0;", nested, 1)
    with pytest.raises(ParseError) as exc_info:
        compile_protocol(src)
    assert exc_info.value.loc is not None and exc_info.value.loc.line > 0
    assert "nesting" in str(exc_info.value).lower() or "depth" in str(exc_info.value).lower()

    # Exact boundary test: depth within MAX_NESTING_DEPTH parses cleanly; exceeding raises ParseError
    ok_depth = MAX_NESTING_DEPTH - 2
    ok_nested = "repeat 1 {" * ok_depth + "drive tx=0;" + "}" * ok_depth
    ok_src = _source("uart_fd").replace("drive tx=0;", ok_nested, 1)
    ast = parse_protocol(ok_src)
    assert ast.name == "UART_FD"

    too_deep = MAX_NESTING_DEPTH + 1
    bad_nested = "repeat 1 {" * too_deep + "drive tx=0;" + "}" * too_deep
    bad_src = _source("uart_fd").replace("drive tx=0;", bad_nested, 1)
    with pytest.raises(ParseError):
        parse_protocol(bad_src)


# =====================================================================
# L11 & B1: Direct v02_defs register names and deleted unused helper
# =====================================================================

def test_l11_direct_v02_defs_names_and_b1_unused_helper_removed():
    """L11: ir.py uses D.FIFO_DROP_STAT, D.PIN_OD_MASK, D.HW_REV directly; B1: _compute_region_cycles deleted."""
    assert ir.CSR_FIFO_DROP_STAT == D.FIFO_DROP_STAT
    assert ir.CSR_PIN_OD_MASK == D.PIN_OD_MASK
    assert ir.CSR_HW_REV == D.HW_REV

    ir_src = (_REPO_ROOT / "v02" / "compiler" / "ir.py").read_text(encoding="utf-8")
    assert 'getattr(D, "CSR_' not in ir_src
    assert "getattr(D, 'CSR_" not in ir_src

    assert not hasattr(timing_verifier, "_compute_region_cycles")
    tv_src = (_REPO_ROOT / "v02" / "compiler" / "timing_verifier.py").read_text(encoding="utf-8")
    assert "_compute_region_cycles" not in tv_src


# =====================================================================
# Phase 4 (A3, A5, A15): wheel.py, hardware_contract.py, compile_ast()
# =====================================================================

def test_p4_wheel_canonical_module_and_delegation():
    """A5/A15: wheel.py is the single source of truth for wheel legality and circular gaps."""
    from v02.compiler import (
        backend,
        circular_thread_gaps,
        waveform_classifier as W,
        wheel as WH,
        wheel_gap_bounds,
        wheel_gap_stats,
    )

    assert scheduler.validate_wheel is WH.validate_wheel
    assert backend.validate_wheel is WH.validate_wheel
    assert RTC.validate_wheel is WH.validate_wheel
    assert W.validate_wheel is WH.validate_wheel
    assert validate_wheel is WH.validate_wheel

    assert scheduler.wheel_gap_stats is WH.wheel_gap_stats
    assert backend.wheel_gap_stats is WH.wheel_gap_stats
    assert wheel_gap_stats is WH.wheel_gap_stats
    assert circular_thread_gaps is WH.circular_thread_gaps
    assert wheel_gap_bounds is WH.wheel_gap_bounds

    # Circular gap equivalence across canonical module, scheduler, RTC, and waveform_classifier
    cases = [
        ([0, 1, 2, 0, 1, 2], 0, (3, 3), (3, 3)),
        ([0, 1, 0, 2, 3], 0, (2, 3), (2, 3)),
        ([2, 0, 1], 0, (3,), (3, 3)),
        ([0, 0, 1, 2, 3], 0, (1, 4), (1, 4)),
    ]
    for wh, tid, exp_gaps, exp_bounds in cases:
        assert WH.circular_thread_gaps(wh, tid) == exp_gaps
        assert WH.wheel_gap_bounds(wh, tid) == exp_bounds
        assert scheduler.wheel_gap_stats(wh, tid) == (exp_bounds[0], exp_bounds[1], list(exp_gaps))
        assert RTC._wheel_gaps_for_tid(wh, tid) == exp_bounds
        assert W._compute_circular_issue_gaps(tuple(wh), tid) == exp_gaps

    # Identical rejection of illegal wheels across all delegating helpers
    for bad in ([], [0] * 9, [True], [0.0], [4], [-1], "0123"):
        with pytest.raises(ValueError):
            WH.validate_wheel(bad)
        with pytest.raises(ValueError):
            WH.circular_thread_gaps(bad, 0)
        with pytest.raises(ValueError):
            WH.wheel_gap_bounds(bad, 0)
        with pytest.raises(ValueError):
            RTC._wheel_gaps_for_tid(bad, 0)
        with pytest.raises(ValueError):
            W._validate_wheel_slots(bad)


def test_p4_hardware_contract_single_source_of_truth():
    """A15/L11: hardware_contract.py exports shared constants aliased across compiler modules."""
    from v02.compiler import backend, hardware_contract as HC, waveform_classifier as W

    assert HC.FIFO_DROP_STAT == D.FIFO_DROP_STAT
    assert HC.PIN_OD_MASK == D.PIN_OD_MASK
    assert HC.HW_REV == D.HW_REV

    assert ir.CSR_FIFO_DROP_STAT == HC.FIFO_DROP_STAT
    assert ir.CSR_PIN_OD_MASK == HC.PIN_OD_MASK
    assert ir.CSR_HW_REV == HC.HW_REV
    assert ir.KNOWN_HW_REV_CODES is HC.KNOWN_HW_REV_CODES
    assert HC.KNOWN_HW_REV_CODES == L.KNOWN_HW_REV_CODES

    assert backend._ALLOWED_EXT_CSR_MASKS is HC.ALLOWED_EXT_CSR_MASKS
    assert HC.PIN_OD_MASK in HC.ALLOWED_EXT_CSR_MASKS
    assert D.G_CTRL not in HC.ALLOWED_EXT_CSR_MASKS

    assert HC.MAX_THREAD_DIV == 511
    assert W.MAX_THREAD_DIV == HC.MAX_THREAD_DIV
    assert HC.MAX_THREAD_DIV == L.MAX_THREAD_DIV

    assert HC.DEFAULT_HOST_SPI_HZ == 5_000_000.0
    assert HC.MAX_BOARD_HOST_SPI_HZ == 7_500_000.0
    assert RTC.DEFAULT_HOST_SPI_HZ == HC.DEFAULT_HOST_SPI_HZ
    assert RTC.MAX_BOARD_HOST_SPI_HZ == HC.MAX_BOARD_HOST_SPI_HZ


def test_p4_compile_ast_single_parse_cli_and_equivalence(tmp_path: Path):
    """A3: compile_ast() matches compile_protocol() across all stock examples and CLI parses once."""
    from unittest.mock import patch

    from v02.compiler import backend, compile_ast

    assert compile_ast is backend.compile_ast

    examples = sorted(_EXAMPLES.glob("*.bproto"))
    assert len(examples) >= 10
    for ex in examples:
        src = ex.read_text(encoding="utf-8")
        ast = parse_protocol(src, filename=ex.name)
        from_ast = compile_ast(ast, source=src, filename=ex.name)
        from_src = compile_protocol(src, filename=ex.name)
        assert from_ast.to_dict() == from_src.to_dict(), ex.name
        assert compute_execution_image_digest(from_ast) == compute_execution_image_digest(from_src), ex.name

    # compile_ast(ast) without explicit source/filename inherits ast.loc.filename and never mutates caller AST
    uart_src = _source("uart_fd")
    uart_ast = parse_protocol(uart_src, filename="uart_fd.bproto")
    orig_br = uart_ast.bitrate_hz
    orig_clk = uart_ast.clock_hz
    c_no_src = compile_ast(uart_ast, bitrate_override=115_200.0)
    assert uart_ast.bitrate_hz == orig_br
    assert uart_ast.clock_hz == orig_clk
    assert c_no_src.metadata["source_locations"]["filename"] == "uart_fd.bproto"
    assert c_no_src.to_dict() == compile_protocol(
        uart_src, filename="uart_fd.bproto", bitrate_override=115_200.0
    ).to_dict()

    # CLI must parse the .bproto source exactly ONCE per invocation
    out_p = tmp_path / "ws2812b_single_parse.json"
    with patch("v02.compiler.cli.parse_bproto", wraps=cli.parse_bproto) as cli_parse_spy, patch(
        "v02.compiler.backend.parse_bproto", wraps=backend.parse_bproto
    ) as backend_parse_spy:
        rc = cli.main([str(_EXAMPLES / "ws2812b.bproto"), "--json", str(out_p)])
        assert rc == 0
        assert cli_parse_spy.call_count == 1
        assert backend_parse_spy.call_count == 0
    assert out_p.exists()

